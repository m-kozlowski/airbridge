#include "async_deferred_response.h"

#include <new>
#include <utility>

#include "async_tcp_dispatch.h"

namespace aircannect {

AsyncDeferredResponse::State::~State() { cancel(); }

bool AsyncDeferredResponse::State::publish(
    std::unique_ptr<AsyncWebServerResponse> response) {
    if (cancelled()) return false;
    // Allocation failure must terminate the pending HTTP response, not strand it.
    if (!response) cancel();

    AsyncWebServerResponse *expected = nullptr;
    AsyncWebServerResponse *raw = response.release();
    if (!ready_.compare_exchange_strong(expected, raw)) {
        delete raw;
        return false;
    }

    // Disconnect may have won immediately before publication.
    if (raw && cancelled()) {
        delete ready_.exchange(nullptr);
        return false;
    }

    queue(0);
    return raw != nullptr;
}

void AsyncDeferredResponse::State::arm() {
    waiting_.store(generation_);
}

void AsyncDeferredResponse::State::notify() {
    const uint32_t ticket = waiting_.exchange(0);
    if (ticket && !cancelled()) queue(ticket);
}

void AsyncDeferredResponse::State::queue(uint32_t generation) {
    // Under allocation/queue pressure the existing TCP poll remains a fallback.
    if (auto self = weak_from_this().lock()) {
        auto *queued = new (std::nothrow) Wake{std::move(self), generation};
        if (queued && !ac_async_tcp_dispatch(resume, queued)) delete queued;
    }
}

void AsyncDeferredResponse::State::resume(void *context) {
    std::unique_ptr<Wake> queued(static_cast<Wake *>(context));
    State &state = *queued->state;
    if (!state.owner_ || !state.request_) return;
    if (!queued->generation) {
        state.owner_->start_ready(state.request_);
    } else if (queued->generation == state.generation_ && !state.owner_->_finished()) {
        state.owner_->_ack(state.request_, 0, 0);
    }
}

void AsyncDeferredResponse::State::cancel() {
    cancelled_.store(true);
    delete ready_.exchange(nullptr);
}

std::unique_ptr<AsyncWebServerResponse>
AsyncDeferredResponse::State::take() {
    return std::unique_ptr<AsyncWebServerResponse>(ready_.exchange(nullptr));
}

AsyncDeferredResponse::AsyncDeferredResponse(std::shared_ptr<State> state)
    : state_(std::move(state)) {}

AsyncDeferredResponse::~AsyncDeferredResponse() {
    if (state_) {
        state_->owner_ = nullptr;
        state_->request_ = nullptr;
        state_->cancel();
    }
}

bool AsyncDeferredResponse::_sourceValid() const { return state_ != nullptr; }

bool AsyncDeferredResponse::_started() const {
    return response_ && response_->_started();
}

bool AsyncDeferredResponse::_finished() const {
    return failed_ || (response_ && response_->_finished());
}

bool AsyncDeferredResponse::_failed() const {
    return failed_ || (response_ && response_->_failed());
}

void AsyncDeferredResponse::start_ready(AsyncWebServerRequest *request) {
    if (response_ || !state_ || failed_) return;

    if (state_->cancelled()) {
        failed_ = true;
        if (request && request->client()) request->client()->abort();
        return;
    }

    response_ = state_->take();
    if (!response_) return;

    if (!response_->_sourceValid()) {
        failed_ = true;
        if (request && request->client()) request->client()->abort();
        return;
    }

    _code = response_->code();
    if (state_->ack_idle_ms_) {
        // WebRequest skips its poll callback when TCP has no send space.
        // Keep its refill behavior, but check for stalled ACKs even then.
        last_ack_ms_ = millis();
        request->client()->setAckTimeout(0);
        request->client()->onPoll([](void *context, AsyncClient *client) {
            auto *self = static_cast<AsyncDeferredResponse *>(context);
            auto request = self->state_->request_->shared_from_this();
            if (uint32_t(millis() - self->last_ack_ms_) >= self->state_->ack_idle_ms_) {
                client->abort();
            } else if (client->canSend()) {
                self->_ack(request.get(), 0, 0);
            }
        }, this);
    }
    response_->_respond(request);
}

void AsyncDeferredResponse::_respond(AsyncWebServerRequest *request) {
    if (state_) {
        state_->owner_ = this;
        state_->request_ = request;
    }
    start_ready(request);
}

size_t AsyncDeferredResponse::_ack(AsyncWebServerRequest *request,
                                   size_t len,
                                   uint32_t time) {
    if (!response_) {
        start_ready(request);
        return 0;
    }

    if (len && state_->ack_idle_ms_) last_ack_ms_ = millis();

    // An ACK or poll can drain the buffer ahead of a queued notification.
    state_->waiting_.store(0);
    if (!++state_->generation_) ++state_->generation_;
    return failed_ ? 0 : response_->_ack(request, len, time);
}

}  // namespace aircannect

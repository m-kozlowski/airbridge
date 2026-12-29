#include "export_sync.h"
#include "app_config.h"
#include "work_progress.h"
#include "edf_report.h"

#include "board.h"
#include <string.h>
#include <strings.h>

#if AB_STORAGE_HAS_SDCARD

#include "export_registry.h"
#include "export_publication.h"

#include <algorithm>
#include <atomic>
#include <utility>
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdio.h>
#include <time.h>

#include "air10_clock.h"
#include "airsense_state.h"
#include "debug_log.h"
#include "edf_recorder.h"
#include "edf_source_observations.h"
#include "export_cleanup.h"
#include "memory_manager.h"
#include "uart_arbiter.h"
#include "wifi_setup.h"

namespace ExportSync {
static void validate_backlog(Backlog &, Config::Section, bool (*)(const Backlog &));

namespace Worker {

// Upload callers stay on the stack during TLS certificate verification.
constexpr uint16_t EXPORT_TASK_STACK = 12 * 1024;
static_assert(sizeof(InventoryWalk) <= 3008, "Recheck the suspended inventory memory budget");

static volatile uint32_t abort_generation = 1;

// Producers run under Config::Guard. The worker and therapy start can
// both remove a command. Keep the four-command bound and never allocate
// or free while holding the lock, including when therapy drains the FIFO.
class RequestQueue {
    static constexpr unsigned Capacity = 4;
    struct Command {
        Request request;
        TestSettings test;
        std::unique_ptr<Command> next;
    };
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    std::unique_ptr<Command> head;
    unsigned count = 0;

public:
    unsigned peek(Request *request = nullptr) {
        portENTER_CRITICAL(&mux);
        const auto size = count;
        if (head && request) *request = head->request;
        portEXIT_CRITICAL(&mux);
        return size;
    }

    // Config::Guard excludes other producers through push(). A consumer
    // can only make more room. Publish Pending before making the command
    // visible, even if the worker completes it immediately on the other core.
    bool full() { return peek() == Capacity; }

    std::unique_ptr<Command> prepare(const Request &request, TestSettings test = nullptr) {
        return std::unique_ptr<Command>(new (std::nothrow) Command{request, std::move(test), {}});
    }

    bool push(std::unique_ptr<Command> item) {
        portENTER_CRITICAL(&mux);
        // Therapy may already have drained this queue since prepare().
        if (item->request.generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
            portEXIT_CRITICAL(&mux);
            return false;
        }
        assert(count < Capacity);
        auto *tail = &head;
        while (*tail) tail = &(*tail)->next;
        *tail = std::move(item);
        ++count;
        portEXIT_CRITICAL(&mux);
        return true;
    }

    bool pop(Request &request, bool cancel = false, TestSettings *test = nullptr) {
        std::unique_ptr<Command> removed;
        portENTER_CRITICAL(&mux);
        // A new therapy may have replaced the head since peek().
        if (head && (cancel || head->request.generation == request.generation)) {
            removed = std::move(head);
            head = std::move(removed->next);
            --count;
        }
        portEXIT_CRITICAL(&mux);
        if (!removed) return false;
        request = removed->request;
        if (test) *test = std::move(removed->test);
        return true;
    }
};
static RequestQueue request_queues[size_t(Engine::Count)];
static std::atomic<bool> queues_ready{false};

// Each destination owns its request and unfinished step. Only the chosen
// slot can use the shared SD session or hold the network.
static std::unique_ptr<TransferSlot> transfers[size_t(Engine::Count)];

// Reserve before consuming a command or marking a source window sent.
// Allocation failure leaves the work eligible and lets peers run.
static bool reserve_transfer(Engine id, Action action, uint32_t &wait_ms) {
    auto &slot = transfers[size_t(id)];
    if (slot) return false;
    slot.reset(new (std::nothrow) TransferSlot{});
    if (slot && (action == Action::Check || engine_adapter(id)->work().begin_diagnostics())) {
        // Parking another transfer publishes claims before submit().
        slot->request.engine = Engine::Count;
        return true;
    }
    slot.reset();
    wait_ms = std::min(wait_ms, ExportRetry::HeapCheckMs);
    return false;
}

// Only the dispatcher can inspect the slots. A queued request behind a
// parked transfer must not interrupt another destination's inventory.
static bool commands_waiting(bool all = false) {
    if (!queues_ready) return false;
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        if (!all && transfers[i]) continue;
        if (request_queues[i].peek()) return true;
    }
    return false;
}

static TaskHandle_t export_task_handle = nullptr;
SdStorage::Session storage{SdStorage::FileScope::Receipts};
static uint32_t status_revision = 0;
static bool backlog_refresh = true;
static bool backlog_files_changed = false;

static Coordinator coordinator;

static void publish_activity(Engine engine, const char *phase, const char *wait,
                             const char *file = nullptr);

void note_export_progress(ExportProgress &progress, const char *phase,
                          const char *reason, bool paused,
                          const aircannect::JobProgressPoint *point,
                          const char *file) {
    if (!progress.active) return;
    progress.phase = phase;
    progress.reason = reason;
    publish_activity(progress.engine, phase, reason, file);
    auto event = point ? progress.watch.observe(millis(), *point, paused)
                       : progress.watch.check(millis(), paused);
    using Event = aircannect::JobProgressWatch::Event;
    if (event == Event::None) return;
    Log::logf(log_category(progress.engine), event == Event::Resumed ? LOG_INFO : LOG_WARN,
        "Sync %s task=%lu phase=%.20s wait=%.23s idle=%lus tries=%lu\n",
        event == Event::Resumed ? "resumed" : "stalled",
        (unsigned long)progress.queued_ms,
        phase, reason, (unsigned long)(progress.watch.notice_ms() / 1000),
        (unsigned long)progress.watch.attempts());
}

static ExportProgress &begin_export_progress(const Request &request) {
    auto &progress = engine_adapter(request.engine)->work().diagnostics->progress;
    const bool same = progress.active && progress.config_revision == request.config_revision &&
        progress.action == request.action && !strcmp(progress.from_day, request.from_day) &&
        !strcmp(progress.to_day, request.to_day) &&
        (request.kind == RequestKind::Retry ||
         (progress.generation == request.generation && progress.queued_ms == request.queued_ms));
    if (!same) {
        progress = {};
        progress.active = true;
        progress.engine = request.engine;
        progress.generation = request.generation;
        progress.config_revision = request.config_revision;
        progress.queued_ms = request.queued_ms;
        progress.action = request.action;
        memcpy(progress.from_day, request.from_day, sizeof(progress.from_day));
        memcpy(progress.to_day, request.to_day, sizeof(progress.to_day));
        progress.watch.check(millis(), true);
    }
    progress.network_only = request.network_only;
    return progress;
}

static bool select_export_request(const Request &request, const EngineAdapter &engine,
                                   Request &selected) {
    const auto *rule = engine.operations.find(request.action, request.kind);
    if (!rule) return false;
    selected = request;
    selected.priority = rule->priority;
    selected.network_only = rule->network_only;
    if (request.engine != engine.id) return false;
    const auto *retry = request.kind == RequestKind::Retry ? engine.schedule.job() : nullptr;
    if (destination_keys[size_t(engine.id)].catalog &&
        (request.kind == RequestKind::IdleBackfill || request.kind == RequestKind::Supplement ||
         request.kind == RequestKind::Maintenance || (retry && retry->recent))) {
        selected.history = coordinator.history;
        if (!selected.history.available()) return false;
    }
    // Testing a form needs no live account, even on a disabled destination.
    return selected.test_id ||
        engine.work().backfill.allows(engine.schedule, selected.kind, selected.config_revision, millis());
}

static void check_waiting_exports(const TaskCoordination::Conditions &conditions) {
    for (const auto &engine : engines) {
        auto *runtime = engine.published.runtime();
        if (!runtime || !runtime->diagnostics) continue;
        auto &progress = runtime->diagnostics->progress;
        if (!progress.active || !progress.queued) continue;
        if (progress.config_revision != Config::revision(engine.section)) {
            progress.active = false;
            continue;
        }
        const auto now = millis();
        const bool backoff = !engine.schedule.server_ready(progress.config_revision, now);
        const char *wait = conditions.wait(progress.network_only, nullptr, backoff);
        const auto &slot = transfers[size_t(progress.engine)];
        if (!wait && slot) wait = coordinator.start_blocked(slot->request, conditions, now);
        note_export_progress(progress, "admission", wait ? wait : "export_queue", wait != nullptr);
    }
}

void check_export_progress(RunContext &run, const char *wait_reason,
                           const SdStorage::IoEvent *io_event) {
    auto conditions = TaskCoordination::conditions();
    check_waiting_exports(conditions);
    if (!run.progress) return;
    // The SD owner knows whether this particular operation is waiting on
    // a reader. A loss of Wi-Fi cannot explain a stalled local operation.
    if (io_event) conditions.readers = *io_event == SdStorage::IoEvent::WaitingForReader;
    if (io_event && *io_event == SdStorage::IoEvent::Waiting) conditions.online = true;
    const auto *blocked = run.storage_yielded && run.request
        ? coordinator.resume_blocked(*run.request, conditions, millis()) : nullptr;
    // The address can change while the station remains online.
    if (!wait_reason && run.network_only && run.storage_yielded)
        wait_reason = run.yield_phase ? run.yield_phase : "export_queue";
    const auto *reason = blocked ? blocked : conditions.wait(run.network_only, wait_reason);
    aircannect::JobProgressPoint point;
    const auto *source = run.transfer_progress;
    if (source) point = {run.progress_step + source->checkpoint_step, source->checkpoint_units};
    note_export_progress(*run.progress, source && source->phase ? source->phase : run.progress->phase,
        reason ? reason : run.storage_yielded ? "storage_busy" : "working",
        blocked || conditions.wait(run.network_only), source ? &point : nullptr,
        source ? source->file : nullptr);
}

void advance_export(RunContext &run, uint64_t units, const char *phase,
                     const char *file) {
    if (!run.progress) return;
    const aircannect::JobProgressPoint point{run.progress_step, units};
    note_export_progress(*run.progress, phase, "working", false, &point, file);
}

void publish_change() {
    __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
}

static void set_check(const Request &request, CheckState state, const char *error = "", uint32_t team_id = 0) {
    const auto &engine = *engine_adapter(request.engine);
    const auto &published = engine.published;
    auto &owner = published.owner;
    portENTER_CRITICAL(&owner.mux);
    if (request.generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
        portEXIT_CRITICAL(&owner.mux);
        return;
    }
    CheckResult *result = nullptr;
    if (request.test_id) {
        if (owner.test && (state == CheckState::Pending || owner.test->id == request.test_id)) {
            owner.test->id = request.test_id;
            owner.test->team_id = team_id;
            result = owner.test.get();
            if (state == CheckState::NotRun) {
                state = CheckState::Failed;
                error = Config::revision(engine.section) != request.config_revision
                    ? "configuration_changed" : "preempted";
            }
        }
    } else if (auto *check = published.check()) {
        check->config_revision = request.config_revision;
        result = check;
    }
    if (result) {
        result->state = state;
        snprintf(result->error, sizeof(result->error), "%s", error);
    }
    portEXIT_CRITICAL(&owner.mux);
    if (result) publish_change();
}

static bool generation_aborted(uint32_t generation) {
    return generation !=
               __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE) ||
           AirSenseState::rop() == 1;
}

bool request_aborted(const Request &request) {
    if (generation_aborted(request.generation)) return true;
    if (!request.network_only && request.mount != SdStorage::mount_revision()) return true;
    const auto *engine = engine_adapter(request.engine);
    return !engine || Config::revision(engine->section) != request.config_revision;
}

void copy_text(char *dst, size_t capacity, const char *src) {
    if (!dst || !capacity) return;
    if (!src) src = "";
    strncpy(dst, src, capacity - 1);
    dst[capacity - 1] = 0;
}

static void publish_activity(Engine engine, const char *phase, const char *wait,
                             const char *file) {
    const auto &adapter = *engine_adapter(engine);
    auto &activity = adapter.work().diagnostics->activity;
    auto *mux = &adapter.published.owner.mux;
    const bool file_phase = !strcmp(phase, "upload") || !strcmp(phase, "attach") ||
        !strcmp(phase, "hash") || !strcmp(phase, "root_inventory") ||
        !strcmp(phase, "file_inventory") || !strcmp(phase, "file_complete");
    portENTER_CRITICAL(mux);
    copy_text(activity.phase, sizeof(activity.phase), phase);
    copy_text(activity.wait, sizeof(activity.wait), wait);
    if (!file_phase) activity.file[0] = 0;
    else if (file) copy_text(activity.file, sizeof(activity.file), file);
    portEXIT_CRITICAL(mux);
    publish_change();
}

void EngineAdapter::set_state(State state, const char *error, const Request *pending) const {
    portENTER_CRITICAL(&published.owner.mux);
    auto *status = published.get();
    // Therapy can drain the FIFO before a producer publishes Pending.
    if (!status || (pending && pending->generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE))) {
        portEXIT_CRITICAL(&published.owner.mux);
        return;
    }
    auto &out = *status;
    __atomic_store_n(&out.state, state, __ATOMIC_RELEASE);
    if (state != State::Working) out.maintenance = pending && pending->kind == RequestKind::Maintenance;
    if (state == State::Pending && work().diagnostics) work().diagnostics->activity = {};
    if (error) copy_text(out.last_error, sizeof(out.last_error), error);
    else if (state != State::Error) out.last_error[0] = 0;
    portEXIT_CRITICAL(&published.owner.mux);
    publish_change();
}

static void settle_request(const Request &request) {
    const auto &engine = *engine_adapter(request.engine);
    if (!engine.schedule.retry_pending()) engine.work().end_diagnostics();
    portENTER_CRITICAL(&engine.published.owner.mux);
    engine.published.get()->maintenance = false;
    if (engine.published.get()->state == State::Pending) engine.published.get()->state = State::Idle;
    portEXIT_CRITICAL(&engine.published.owner.mux);
    publish_change();
}

bool run_interrupted(const RunContext &run) {
    if (run.storage_yielded || run.selection_changed() || generation_aborted(run.generation) ||
        (!run.shared_catalog && Config::revision(run.section) != run.config_revision)) return true;
    if (run.network_only) return !AirSenseState::device_standby();
    if (!run.off_card) return !storage.valid();
    return !AirSenseState::device_standby() || (!run.receipt_reserved && !SdStorage::local_access_allowed()) ||
           !SdStorage::mounted() || run.mount != SdStorage::mount_revision() ||
           run.epoch != SdStorage::card_epoch();
}

bool run_aborted(void *context) {
    RunContext *run = static_cast<RunContext *>(context);
    if (!run) return true;
    const bool network_request = run->transfer_progress && run->transfer_progress->network_request;
    if (run->request && (run->network_only || run->off_card || network_request)) {
        const auto state = TaskCoordination::conditions();
        const bool changed = !state.online || state.network_generation != run->network_generation;
        const bool interruptible = !network_request || run->transfer_progress->lookup;
        const char *wait = changed ? state.wait(run->network_only, "network") :
            interruptible ? coordinator.resume_blocked(*run->request, state, millis()) : nullptr;
        if (wait) {
            run->storage_yielded = true;
            run->yield_phase = wait;
        }
    }
    if (!run->storage_yielded && !run->network_only && !run->off_card && !network_request &&
        (TaskCoordination::runtime.activity().foreground(false) ||
         storage.yield_requested(run->trace_sd ? &run->yield_reason : nullptr))) {
        run->storage_yielded = true;
        run->yield_phase = run->sd_phase;
    }
    check_export_progress(*run);
    return run_interrupted(*run);
}

static void export_storage_wait(void *context, SdStorage::IoEvent event, const char *path) {
    if (event == SdStorage::IoEvent::Complete || event == SdStorage::IoEvent::BeforeWrite) return;
    auto &run = *static_cast<RunContext *>(context);
    check_export_progress(run, event == SdStorage::IoEvent::WaitingForReader ? "sd_reader_wait" :
        path ? "sd_write_wait" : "sd_io_wait", &event);
}

// Notifications stay latched across the state check and the wait. Only
// deadlines use a timeout. Every wake rechecks the owner, even a stale hint.
static void wait_for_work(uint32_t delay_ms = UINT32_MAX) {
    if (!delay_ms) return;
    const TickType_t ticks = delay_ms == UINT32_MAX ? portMAX_DELAY :
        TickType_t((uint64_t(delay_ms) * configTICK_RATE_HZ + 999) / 1000);
    ulTaskNotifyTake(pdTRUE, ticks);
}

void *TransferSteps::operator new(size_t size, const std::nothrow_t &) noexcept {
    return aircannect::Memory::alloc_large(size);
}

void TransferSteps::operator delete(void *ptr) noexcept {
    aircannect::Memory::free(ptr);
}

static bool resume_export_storage(const Request *request, RunContext &run, bool committing = false) {
    const auto cancelled = [&] {
        if (request) return request_aborted(*request);
        return TaskCoordination::runtime.activity().background_paused() || commands_waiting() ||
               generation_aborted(run.generation) || Config::revision(run.section) != run.config_revision ||
               !AirSenseState::device_standby();
    };
    if (!run.off_card && !run.awaiting_sd) {
        if (!run.storage_yielded || cancelled() || !storage.valid()) return false;
        run.mount = SdStorage::mount_revision();
        run.epoch = SdStorage::card_epoch();
        storage.end();
    }
    run.awaiting_sd = false;
    const auto current = [&] {
        return !cancelled() && AirSenseState::device_standby() &&
               run.mount == SdStorage::mount_revision() && run.epoch == SdStorage::card_epoch();
    };
    // Only the dispatcher can decide whether a queued command may interrupt
    // this transfer. A routine SD handoff must preserve its writer.
    if (current() && (run.off_card || !request ||
        (committing && !TaskCoordination::runtime.activity().foreground(false)) ||
        !coordinator.resume_blocked(*request, TaskCoordination::conditions(), millis()))) {
        check_export_progress(run);
        if (!storage.valid() && !storage.begin()) {
            run.awaiting_sd = true;
            check_export_progress(run);
            return false;
        }
        if (current()) {
            // Preserve a transport cancellation through SD reacquisition.
            if (run.off_card) TaskCoordination::runtime.export_storage(true);
            else run.storage_yielded = false;
            run.off_card = false;
            run.operation.note_progress(millis());
            check_export_progress(run);
            return true;
        }
    }
    storage.end();
    return false;
}

// Called only on the export worker. A network wait owns neither an SD
// session nor a place in its FIFO. Each source read takes a fresh turn.
bool export_storage_access(void *context, bool acquire) {
    auto &run = *static_cast<RunContext *>(context);
    if (run.network_only) return true;
    if (!acquire) {
        run.mount = SdStorage::mount_revision();
        run.epoch = SdStorage::card_epoch();
        if (!storage.valid()) return false;
        if (run.transfer_progress && run.transfer_progress->needs_receipt) {
            if (!TaskCoordination::runtime.reserve_receipt()) return false;
            run.receipt_reserved = true;
        }
        storage.end();
        run.off_card = true;
        if (run.trace_sd) run.released_at = micros();
        TaskCoordination::runtime.export_storage(false);
        return true;
    }
    if (!run.off_card) return false;
    if (run.trace_sd) run.network_us += uint32_t(micros() - run.released_at);
    if (resume_export_storage(run.request, run)) return true;
    if (!run.awaiting_sd) run.off_card = false;
    else if (run.transfer_progress) run.transfer_progress->waiting_sd = true;
    return false;
}

// Only the worker reads the retry schedules. Publish an absolute wall-clock
// time at the transition, keeping millis() as the sole scheduling clock.
void EngineAdapter::publish_retry() const {
    const auto plan = work().backfill.waiting(schedule, millis());
    const auto epoch = plan.delay_ms ? time(nullptr) : 0;
    const bool queued = plan.ready() && schedule.retry_pending();
    const auto *reason = queued ? "queued" : plan.source;
    const auto due = WiFiSetup::plausible_epoch(epoch) ? uint32_t(epoch) + (plan.delay_ms + 999) / 1000 : 0;
    const bool pending = plan.delay_ms != 0 || queued;

    portENTER_CRITICAL(&published.owner.mux);
    auto &out = *published.get();
    const bool changed = out.retry_pending != pending || out.retry_at_epoch != due ||
        strcmp(out.retry_reason, reason);
    out.retry_reason = reason;
    out.retry_pending = pending;
    out.retry_at_epoch = due;
    portEXIT_CRITICAL(&published.owner.mux);
    if (changed) publish_change();
}

static bool run_check(TransferSlot &slot) {
    const auto &request = slot.request;
    const auto &engine = *engine_adapter(request.engine);
    auto &run = slot.context;
    char error[96]{};
    bool success = false;
    uint32_t team_id = 0;
    if (!slot.cursor) {
        set_check(request, CheckState::Working);
        run.generation = request.generation;
        run.network_only = true;
        run.request = &request;
        run.network_generation = TaskCoordination::conditions().network_generation;
        run.config_revision = request.config_revision;
        run.section = engine.section;
        run.operation.timeout_ms = OPERATION_IDLE_TIMEOUT_MS;
        run.operation.should_abort = run_aborted;
        run.operation.ctx = &run;
    }
    // Waiting for a request credit or another transfer precedes the connection.
    if (!slot.cursor || slot.cursor->deferred()) {
        run.operation.started_ms = millis();
        if (slot.cursor) slot.cursor->wait_ms = 0;
    }
    const auto inputs = TaskCoordination::conditions();
    const auto stop = run.operation.stop_reason(millis());
    if (stop != aircannect::BackgroundOperationStop::None) {
        copy_text(error, sizeof(error), aircannect::background_operation_stop_error(stop));
    } else if (Config::revision(run.section) != request.config_revision) {
        copy_text(error, sizeof(error), "configuration_changed");
    } else if (!inputs.online) {
        copy_text(error, sizeof(error), "wifi_disconnected");
    } else if (!inputs.standby) {
        copy_text(error, sizeof(error), "standby_required");
    } else {
        if (!slot.cursor && (!request.test_id || slot.test)) {
            auto *check = engine.check_connection(run);
            if (check && slot.test) check->draft = &slot.test->values();
            slot.cursor.reset(check);
        }
        if (!slot.cursor) copy_text(error, sizeof(error), "allocation_failed");
        else {
            auto &check = static_cast<ConnectionCheck &>(*slot.cursor);
            const auto result = check.step();
            if (result == Step::Next || result == Step::Paused) return false;
            success = result == Step::Done;
            team_id = check.team_id;
            copy_text(error, sizeof(error), check.error);
        }
    }
    if (request.generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) return true;
    const bool stopped = run_aborted(&run);
    if (run.storage_yielded && request.kind == RequestKind::Startup) {
        set_check(request, CheckState::NotRun);
        return true;
    }
    if (stopped) {
        success = false;
        const bool changed = request.test_id && Config::revision(run.section) != request.config_revision;
        copy_text(error, sizeof(error), changed ? "configuration_changed" : "preempted");
    } else if (!request.test_id) {
        const auto failure = success ? ExportFailure{} : engine.schedule.failure(error, run.attempted, run.failure);
        auto &work = engine.work().backfill;
        const bool denied = work.access.denied();
        work.checked(engine.schedule, request, success,
                     TaskCoordination::conditions().online, failure, millis(), run.confirmed);
        if (success && denied && !work.access.denied()) engine.set_state(State::Idle);
        engine.publish_retry();
    }
    set_check(request, success ? CheckState::Passed : CheckState::Failed,
              success ? "" : error[0] ? error : "check_failed", success ? team_id : 0);
    Log::logf(log_category(request.engine), success ? LOG_INFO : LOG_ERROR, "%s %s%s%s\n",
              request.test_id ? "Settings test" : "Check", success ? "passed" : "failed",
              error[0] ? ": " : "", error);
    return true;
}

static Backlog published_backlog(const EngineAdapter &engine) {
    portENTER_CRITICAL(&engine.published.owner.mux);
    const auto *status = engine.published.get();
    const auto counts = status ? status->backlog : Backlog{};
    portEXIT_CRITICAL(&engine.published.owner.mux);
    return counts;
}

// A source can offer a batch independently of the idle history pass.
// Only the source interprets its window (e.g. a range of queue positions).
static bool supplement_changed(const EngineAdapter &engine, Step inventory) {
    const auto &batch = engine.work().supplement;
    if (engine.schedule.supplement && (batch.expired() ||
        !batch.matches(Config::selection_revision(engine.section), engine.schedule.supplement()))) return true;
    // A paused or failed count can leave an old snapshot. Only a
    // change to the batch itself should interrupt a peer again.
    if (inventory != Step::Done || !engine.inventory_current) return false;
    const auto previous = published_backlog(engine);
    return previous.known && !previous.error[0] && !engine.inventory_current(previous);
}

static bool source_ready(const EngineAdapter &engine, RequestKind kind, const Selection &choice,
                         uint32_t &wait_ms, bool *recount) {
    auto &work = engine.work().backfill;
    const auto settings = engine.settings();
    if ((destination_keys[size_t(engine.id)].catalog && !coordinator.history.available()) ||
        !settings.scheduled() || !work.allows(engine.schedule, kind, settings.revision, millis(), &wait_ms)) return false;
    if (work.recount || ((recount || kind == RequestKind::Supplement) && supplement_changed(engine, work.inventory))) {
        if (recount) {
            if (choice.active || choice.ready) work.recount = true;
            *recount = true;
        }
        return false;
    }
    // A verification may yield to a new batch on the same account.
    // Never submit over its cursor, even when a count is available.
    return choice.verification != engine.id;
}

static void refresh_supplement(const EngineAdapter &engine) {
    if (!engine.schedule.supplement || !engine.published.runtime()) return;
    auto &batch = engine.work().supplement;
    const auto revision = Config::selection_revision(engine.section);
    const auto window = engine.schedule.supplement();
    const bool recount = window != batch.observed || batch.expired();
    if (!batch.matches(revision, window)) engine.work().backfill.source_changed();
    else if (!recount) return;
    // A new window needs its own successful count. Never attach a
    // previous count to it if the new inventory pauses or fails.
    batch = {};
    batch.selection = revision;
    batch.observed = window;
    if (recount && !engine.inventory_current) request_target_count(engine.id, true);
}

static void refresh_supplements(InventoryPlan plan = InventoryPlan()) {
    for (const auto &engine : engines)
        if (plan.includes(engine)) refresh_supplement(engine);
}

static bool occupied(const EngineAdapter &engine, bool manual = false) {
    if (!manual) {
        // Check in handoff order. A night can arrive after the worker
        // checked the FIFO, while the last network error is still visible.
        // RecordingBatch already selected automatic targets. OTA also
        // calls busy() under its lock, so never take Config::Guard here.
        if (engine.receives_recordings() && TaskCoordination::runtime.activity().night_handoff) return true;
        if (queues_ready && request_queues[size_t(engine.id)].peek()) return true;
    }
    portENTER_CRITICAL(&engine.published.owner.mux);
    const auto *status = engine.published.get();
    const auto &test = engine.published.owner.test;
    const bool taken = (status && status->occupied(manual)) || (test && test->active());
    portEXIT_CRITICAL(&engine.published.owner.mux);
    return taken;
}

static Step advance_transfer(TransferSlot &slot) {
    auto &run = slot.context;
    if (request_aborted(slot.request) || (!run.network_only && !run.off_card && !storage.valid()))
        return Step::Failed;
    const bool proceed = run.reply_ready || !run_aborted(&run);
    if (!proceed && !run.storage_yielded) return Step::Failed;
    run.budget = {};
    // A yielded read can succeed on the next turn.
    run.failure = FailureKind::Unclassified;
    const auto result = proceed ? slot.cursor->step() : Step::Paused;
    const bool committing = slot.cursor->durable_state_pending();
    if (!committing) run.release_receipt();
    if (!run.storage_yielded) return result;
    if (run.awaiting_sd) return Step::Next;
    // A routine SD handoff must not turn a pending receipt or an open
    // upload into a checkpoint for a firmware request.
    const bool finish = committing ||
        (TaskCoordination::runtime.firmware_waiting() && !slot.cursor->between_operations());
    if (!run.network_only && !run.off_card && (result == Step::Next || (finish && result != Step::Done))) {
        const bool resumed = resume_export_storage(run.request, run, committing);
        return resumed || run.awaiting_sd ? Step::Next : Step::Paused;
    }
    return result == Step::Failed ? Step::Paused : result;
}

static bool take_supplement(Request &request, uint32_t &wait_ms, InventoryPlan plan = InventoryPlan(),
                            const Selection &choice = Selection(), bool *recount = nullptr) {
    for (size_t index = choice.begin_index(); index < choice.end_index(); ++index) {
        const auto &engine = engines[index];
        if (!plan.includes(engine) || !engine.published.runtime()) continue;
        auto &work = engine.work().backfill;
        auto &batch = engine.work().supplement;
        const auto *rule = engine.operations.find(Action::Sync, RequestKind::Supplement);
        if (!choice.accepts(rule, engine.id) ||
            !coordinator.can_start(*rule, engine.schedule, work.revision, choice.state, millis(), &wait_ms)) continue;
        if ((!recount && !batch.pending) ||
            (choice.verification != engine.id && occupied(engine)) ||
            !source_ready(engine, rule->reason, choice, wait_ms, recount)) continue;
        if (work.inventory != Step::Done || !batch.pending) continue;
        const auto generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        if (batch.sent && batch.generation == generation && !work.retry_supplement) continue;
        if (!reserve_transfer(engine.id, Action::Sync, wait_ms)) continue;
        batch.generation = generation;
        batch.sent = true;
        request = {};
        request.window = batch.observed;
        request.mount = coordinator.mount;
        request.kind = RequestKind::Supplement;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = generation;
        request.config_revision = work.revision;
        request.queued_ms = millis();
        return true;
    }
    return false;
}

static uint32_t backlog_catalog_generation = UINT32_MAX;
static uint32_t backlog_files_revision = UINT32_MAX;

static constexpr auto receipt_layout = registry.receipt_layout();

struct BacklogEntry {
    static constexpr unsigned Words = receipt_layout.words;
    static constexpr unsigned FileMask = (1u << ReceiptLayout::FileBits) - 1;
    static constexpr unsigned Base = RecordingFiles::PerSession / 2;
    static_assert(Base + 1 <= FileMask && unsigned(Receipt::Unknown) == 0);

    uint16_t words[Words];

    uint8_t files() const {
        const auto count = words[0] & FileMask;
        return count ? Base + count - 1 : 0;
    }
    void set_files(unsigned count) {
        assert(!count || (count >= Base && count <= RecordingFiles::PerSession));
        words[0] = (words[0] & ~FileMask) | (count ? count - Base + 1 : 0);
    }

    Receipt at(Engine id) const {
        const auto field = receipt_layout.field(id);
        return Receipt((words[field.word] >> field.shift) & field.mask);
    }
    void set(Engine id, Receipt receipt) {
        const auto field = receipt_layout.field(id);
        assert(unsigned(receipt) <= field.mask);
        auto &word = words[field.word];
        word = (word & ~(field.mask << field.shift)) | (unsigned(receipt) << field.shift);
    }
    void clear_receipts() {
        const auto count = files();
        *this = {};
        set_files(count);
    }
};
static_assert(sizeof(BacklogEntry) == sizeof(uint16_t) * BacklogEntry::Words);
static BacklogEntry *backlog_entries = nullptr;
static uint32_t backlog_entry_count = 0;
static uint32_t backlog_source_revision = UINT32_MAX;
static uint32_t backlog_row_revision = UINT32_MAX;
static uint32_t backlog_session_files_revision = UINT32_MAX;
static uint32_t backlog_revisions[size_t(Engine::Count)]{};
static uint32_t backlog_selections[size_t(Engine::Count)]{};

void invalidate_backlog_entry(uint32_t index, Engine id) {
    if (index < backlog_entry_count) backlog_entries[index].set(id, Receipt::Unknown);
    request_target_count(id);
}

Backlog completed_backlog(Engine id, const RunContext &run, const EdfCatalog::Status &catalog,
                          uint32_t files_revision, uint32_t waiting_sessions) {
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (!current.ready || current.generation != catalog.generation ||
        run.source_revision != EdfCatalog::Sources::revision() ||
        run.session_files_revision != SdStorage::files_revision(SdStorage::FileScope::SessionFiles) ||
        SdStorage::files_revision(SdStorage::FileScope::Export) != files_revision || run_interrupted(run)) return {};

    Backlog completed = {};
    completed.known = true;
    completed.waiting_sessions = waiting_sessions;
    completed.config_revision = run.config_revision;
    completed.selection_revision = run.selection_revision;
    completed.catalog_generation = catalog.generation;
    completed.files_revision = files_revision;
    completed.source_revision = run.source_revision;
    completed.session_files_revision = run.session_files_revision;

    // A full sync may verify an earlier failed marker read without rewriting it.
    // Keep invalid rows invalid until the next count checks their sources.
    for (uint32_t i = 0; i < backlog_entry_count; ++i) {
        const auto receipt = backlog_entries[i].at(id);
        if (receipt != Receipt::Unknown && receipt != Receipt::Waiting) backlog_entries[i].set(id, Receipt::Complete);
    }
    return completed;
}

std::string ox_account(Engine id, uint32_t hash) {
    char dir[32];
    return account_directory(id, hash, dir, sizeof(dir)) ? dir : "";
}

bool skip_complete_month(uint32_t &remaining, uint32_t &first, Engine id,
                         uint32_t account, uint32_t generation,
                         ExportRecords::SessionReceipts &receipts) {
    if (remaining > first) return false;
    ExportRecords::MonthProof proof;
    const bool complete = proof.inspect(storage, id, account, remaining - 1, generation, &receipts);
    first = proof.span.first;
    if (complete) remaining = first + 1;
    return complete;
}

static void log_backlog_result(Engine destination, const Backlog &previous,
                               const Backlog &current) {
    const auto failed = [](const Backlog &value) {
        return value.error[0] &&
            strcmp(value.error, "endpoint_missing") && strcmp(value.error, "credentials_missing");
    };
    if (failed(current) && (!failed(previous) || strcmp(previous.error, current.error)))
        Log::logf(log_category(destination), LOG_WARN, "Backlog failed generation=%lu: %s\n",
            (unsigned long)current.catalog_generation, current.error);
    else if (current.known && !failed(current) && failed(previous))
        Log::logf(log_category(destination), LOG_INFO, "Backlog recovered files=%lu\n",
            (unsigned long)current.files);
}

static void retain_backlog_counts(Backlog &current, const Backlog &previous) {
    if (current.known || !previous.known ||
        current.files_revision != previous.files_revision ||
        current.source_revision != previous.source_revision ||
        current.session_files_revision != previous.session_files_revision ||
        current.catalog_generation != previous.catalog_generation ||
        current.config_revision != previous.config_revision ||
        current.selection_revision != previous.selection_revision) return;

    // A failed redundant scan does not refute the owner's same-source proof.
    // Keep the scan error independent of the still-known queue counts.
    current.known = true;
    current.files = previous.files;
    current.sessions = previous.sessions;
    current.waiting_sessions = previous.waiting_sessions;
}

Receipt CatalogTarget::at(uint32_t i) const { return backlog_entries[i].at(engine.id); }
void CatalogTarget::set(uint32_t i, Receipt value) { backlog_entries[i].set(engine.id, value); }

static void remember_supplement(const EngineAdapter &engine, bool ready, uint32_t files, uint32_t deadline) {
    if (!engine.published.runtime()) return;
    auto &batch = engine.work().supplement;
    batch.counted = ready;
    if (engine.schedule.supplement) {
        batch.pending = ready ? files : 0;
        batch.deadline = ready ? deadline : 0;
    }
}

void publish_inventory(const EngineAdapter &engine, Backlog &total,
                       uint32_t supplement_files, uint32_t deadline) {
    const auto &published = engine.published;
    if (!published.get()) return;
    portENTER_CRITICAL(&published.owner.mux);
    const Backlog previous = published.get()->backlog;
    retain_backlog_counts(total, previous);
    published.get()->backlog = total;
    portEXIT_CRITICAL(&published.owner.mux);
    const bool ready = total.known && !total.error[0];
    remember_supplement(engine, ready, supplement_files, deadline);
    if (ready && engine.supports(Action::Sync, RequestKind::IdleBackfill)) {
        const auto settings = engine.settings();
        auto &work = engine.work().backfill;
        if (settings.scheduled() && settings.revision == total.config_revision && work.revision == settings.revision) {
            const bool outstanding = total.outstanding(supplement_files);
            if (engine.inventory_current) {
                if (engine.inventory_current(total)) work.observe(0, total.files_revision, 0, outstanding);
            } else {
                const auto recordings = SdStorage::files_revision(SdStorage::FileScope::Recording);
                if (total.files_revision == SdStorage::files_revision(SdStorage::FileScope::Export))
                    work.observe(total.catalog_generation, recordings, total.source_revision, outstanding);
            }
        }
    }
    log_backlog_result(engine.id, previous, total);
    if (engine.inventory_current) publish_change();
}

void CatalogTarget::publish() {
    if (!engine.published.runtime()) return;
    // Even an empty queue needs a new count after a transient local
    // failure. Its deadline is independent of any pending upload.
    auto &retry = engine.work().backfill.count_retry;
    if (total.error[0]) {
        const auto failure = engine.schedule.failure(total.error);
        retry.start(RetryPlan::decide(failure, retry.attempts, 0), millis());
    } else retry = {};

    auto deadline = reuse_supplement ? engine.work().supplement.deadline : next_supplement();
    if (automatic && total.known && (total.sessions || total.waiting_sessions || supplement_files)) {
        const auto midnight = (coordinator.today + 1) * 86400;
        if (!deadline || deadline > midnight) deadline = midnight;
    }
    publish_inventory(engine, total, supplement_files, deadline);
    // The recorder can finish checking this mount after the first count.
    // A ready file must then rearm history even with the same catalog.
    if (!recordings_ready) engine.work().backfill.counted = false;
}

void MonthlyTarget::restore(uint32_t index) {
    // ready.chk covers the catalog and receipts, not changes inside DATALOG.
    if (index < proof.span.end ||
        !proof.inspect(storage, engine.id, account, index, total.catalog_generation, &monthly_rows()) ||
        proof.span.end > backlog_entry_count) return;
    for (auto i = index; i < proof.span.end; ++i) set(i, Receipt::Complete);
}

void MonthlyTarget::seal(uint32_t index, bool interrupted) {
    if (index + 1 != proof.span.end || !proof.candidate) return;
    if (interrupted) {
        set(index, Receipt::Unknown);
        return;
    }
    if (!total.known || changes.recount ||
        backlog_files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) return;
    const auto verified = [](uint32_t i, void *owner) {
        return static_cast<MonthlyTarget *>(owner)->at(i) == Receipt::Complete;
    };
    if (storage.run([&](fs::FS &) {
            return EdfCatalog::month_matches(proof.span, total.catalog_generation, journal_dates, verified, this);
        })) proof.save(storage, engine.id, account);
}

static void prepare_backlog(CatalogTargets targets, CatalogPass &pass, const EdfCatalog::Changes &changes,
                            bool incremental, bool rows_changed, uint32_t sources,
                            uint32_t session_files, uint32_t files_revision) {
    const auto &catalog = changes.catalog;
    uint32_t keep_counts = backlog_entry_count;
    if (!incremental || session_files != backlog_session_files_revision) keep_counts = 0;
    else if (sources != backlog_source_revision) keep_counts = EdfCatalog::Sources::retained_prefix(backlog_source_revision);
    if (catalog.entries > backlog_entry_count) {
        void *grown = aircannect::Memory::realloc_large(backlog_entries,
            catalog.entries * sizeof(BacklogEntry), catalog.entries <= 128);
        if (!grown) {
            for (auto *target : targets)
                if (target->total.known) target->fail("backlog_alloc");
            pass.invalidate_row = catalog.entries;
            // Advance the change cursors below even when growing the
            // table failed. The account deadline owns the next attempt.
        } else {
            backlog_entries = static_cast<BacklogEntry *>(grown);
            memset(backlog_entries + backlog_entry_count, 0,
                   (catalog.entries - backlog_entry_count) * sizeof(BacklogEntry));
            backlog_entry_count = catalog.entries;
        }
    }
    bool months_changed = false;
    for (auto *target : targets) {
        target->invalidate = !incremental || rows_changed ||
            target->total.config_revision != backlog_revisions[size_t(target->engine.id)];
        if (target->invalidate) {
            for (uint32_t i = 0; i < backlog_entry_count; ++i) target->set(i, Receipt::Unknown);
        } else {
            if (target->file_versions) {
                for (uint32_t i = keep_counts; i < backlog_entry_count; ++i) target->set(i, Receipt::Unknown);
            }
            months_changed |= target->changes.has_months();
        }
    }
    for (uint32_t i = keep_counts; i < backlog_entry_count; ++i)
        backlog_entries[i].set_files(0);
    for (uint32_t i = 0; i < changes.count; ++i) {
        if (changes.indexes[i] < backlog_entry_count)
            backlog_entries[changes.indexes[i]] = {};
    }
    if (!months_changed) pass.invalidate_row = catalog.entries;
    for (auto *target : targets) {
        const auto i = size_t(target->engine.id);
        backlog_revisions[i] = target->total.config_revision;
        backlog_selections[i] = target->total.selection_revision;
    }
    backlog_catalog_generation = catalog.generation;
    backlog_files_revision = files_revision;
    backlog_source_revision = sources;
    backlog_session_files_revision = session_files;
}

static void count_session(CatalogTargets targets, uint32_t index, SdStorage::Reader &observations, bool recent) {
    auto &row = backlog_entries[index];
    const auto needs_entry = [&](const CatalogTarget &target) {
        if (!target.total.known || (target.automatic && !recent)) return false;
        const auto receipt = target.at(index);
        return receipt == Receipt::Unknown || receipt == Receipt::Partial ||
            (target.recordings_ready && receipt == Receipt::Recording && !target.recording_files(row.files()));
    };
    bool read = false;
    for (auto *target : targets) {
        if (!target->total.known) continue;
        if (target->automatic && !recent) {
            // A narrower pass cannot certify skipped rows in ready.chk.
            target->set(index, Receipt::Unknown);
            continue;
        }
        if (target->at(index) == Receipt::Unknown) target->restore(index);
        read |= needs_entry(*target);
    }
    EdfCatalog::Entry entry{};
    if (read && !storage.run([&](fs::FS &) { return EdfCatalog::read(index, entry); })) {
        for (auto *target : targets)
            if (needs_entry(*target)) target->fail("catalog_read");
    }
    bool observed = false;
    for (auto *target : targets) {
        auto &total = target->total;
        if (!total.known || (target->automatic && !recent)) continue;
        auto receipt = target->at(index);
        // A partial import needs the destination's per-file mask again.
        // The shared file count describes all files on the card.
        if (receipt == Receipt::Unknown || receipt == Receipt::Partial) {
            receipt = entry.recording_ready() ? target->inspect(entry, observations) : Receipt::Waiting;
            target->set(index, receipt);
        }
        // Keep the actual receipt so the shared file can return without
        // changing any session or invalidating a confirmed recording.
        if (!target->recordings_ready && receipt != Receipt::Complete &&
            receipt != Receipt::Ignored && receipt != Receipt::Unknown)
            receipt = Receipt::Waiting;
        switch (receipt) {
            case Receipt::Unknown:
            case Receipt::Ignored:
            case Receipt::Complete: continue;
            case Receipt::Waiting: ++total.waiting_sessions; continue;
            case Receipt::Confirming: ++total.sessions; continue;
            case Receipt::Partial:
            case Receipt::Roots:
            case Receipt::Recording:
                ++total.sessions;
                ++target->uploads;
                break;
        }
        if (receipt != Receipt::Recording) continue;
        if (auto count = target->recording_files(row.files())) {
            total.files += count;
            continue;
        }
        if (!observed) {
            observed = true;
            uint8_t sidecars = 0;
            if (EdfCatalog::Sources::sidecar_count(storage, index, entry, observations, sidecars))
                row.set_files(RecordingFiles::session_count(sidecars));
        }
        // Keep confirmed receipts while the recorder finishes its audit.
        if (!row.files()) target->fail(EdfCatalog::Sources::ready() ? "source_inventory_read" : nullptr);
        total.files += row.files();
    }
}

// A count owns no open file across turns. Only its inputs, partial
// totals and validated month rows survive a voluntary SD handoff.
static Step refresh_catalog(CatalogTargets targets, CatalogPass &pass, RunContext &run) {
    static WorkProgress progress;
    bool enabled = false, requested = false;
    for (auto *target : targets) {
        const auto &engine = target->engine;
        const auto settings = engine.settings();
        enabled |= settings.enabled && engine.published.get();
        if (!pass.active) {
            target->automatic = settings.automatic;
            target->total.config_revision = settings.revision;
            target->total.selection_revision = Config::selection_revision(engine.section);
            target->total.known = settings.enabled && engine.published.get() &&
                (!settings.automatic || coordinator.history.available());
            const auto i = size_t(engine.id);
            const auto *profile = engine.published.runtime();
            const auto *retry = profile ? &profile->backfill.count_retry : nullptr;
            target->requested = target->changes.recount ||
                (retry && retry->delay_ms && retry->remaining(millis()).ready()) ||
                settings.revision != backlog_revisions[i] ||
                target->total.selection_revision != backlog_selections[i];
            requested |= target->requested;
        } else if (!target->current() ||
                   (target->changes.recount && (!pass.rows_done || target->changes.supplement))) {
            target->total.known = false;
        }
    }
    if (!enabled) {
        pass.active = false;
        progress = {};
        __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
        storage.end();
        return Step::Done;
    }
    const auto files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    const auto sources = EdfCatalog::Sources::revision();
    const auto session_files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    EdfCatalog::Changes changes;
    const bool incremental = EdfCatalog::changes_since(backlog_catalog_generation, changes);
    const auto &catalog = changes.catalog;
    const auto interrupted = [&] {
        storage.end();
        pass.active = false;
        request_backlog_refresh();
        return Step::Paused;
    };
    const bool source_change = __atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&backlog_files_changed, __ATOMIC_ACQUIRE) ||
        sources != backlog_source_revision || session_files != backlog_session_files_revision ||
        catalog.generation != backlog_catalog_generation;
    const bool shared_change = source_change || files_revision != backlog_files_revision;
    if (pass.active) {
        if (shared_change || !catalog.ready || pass.generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE))
            return interrupted();
    } else if (!shared_change && !requested) return Step::Done;
    if (commands_waiting() || !catalog.ready ||
        !AirSenseState::device_standby()) return pass.active ? interrupted() : Step::Paused;
    if (!storage.begin()) return Step::Paused;
    if (TaskCoordination::runtime.activity().background_paused()) return interrupted();
    run.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    run.trace_sd = Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG;
    run.sd_phase = "sessions";
    if (!pass.active) {
        pass.generation = run.generation;
        __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
        const auto rows = SdStorage::files_revision(SdStorage::FileScope::ExportRows);
        const bool rows_changed = __atomic_exchange_n(&backlog_files_changed, false, __ATOMIC_ACQ_REL) ||
            rows != backlog_row_revision;
        backlog_row_revision = rows;
        if (rows_changed || files_revision != backlog_files_revision) {
            for (auto *target : targets) target->invalidate_files();
        }

        const bool recordings_ready = EdfRecorder::identification_ready();
        for (auto *target : targets) {
            auto &total = target->total;
            target->recordings_ready = recordings_ready;
            total.catalog_generation = catalog.generation;
            total.files_revision = files_revision;
            total.source_revision = sources;
            total.session_files_revision = session_files;
            target->requested |= shared_change;
            // A CPAP receipt cannot change this account's oximetry count.
            // Consume the request now, but keep the dirty month mask until
            // the entire invalidation has finished.
            const auto &engine = target->engine;
            const auto i = size_t(engine.id);
            if (target->requested && !engine.published.runtime()) {
                target->changes.recount = target->changes.supplement = false;
                continue;
            }
            // Binding a new account can write its owner record. This pass
            // already covers it. Later receipt writes need another count.
            total.known = total.known && target->requested && target->configure();
            if (target->requested) {
                target->reuse_supplement = !source_change && !rows_changed && engine.schedule.supplement &&
                    engine.work().supplement.counted && !target->changes.supplement &&
                    backlog_revisions[i] == total.config_revision &&
                    backlog_selections[i] == total.selection_revision;
                if (target->reuse_supplement) target->supplement_files = engine.work().supplement.pending;
                else engine.work().supplement.counted = false;
                target->changes.recount = target->changes.supplement = false;
            }
        }
        prepare_backlog(targets, pass, changes, incremental, rows_changed, sources, session_files, files_revision);
    }
    const auto more = [&] {
        storage.end();
        pass.active = true;
        return Step::Next;
    };

    // Keep the dirty months until every affected ordinal has been
    // invalidated. An interrupted pass must not lose the suffix.
    if (pass.invalidate_row < catalog.entries) {
        const auto end = std::min(catalog.entries, pass.invalidate_row + run.budget.left);
        if (!EdfCatalog::visit_loaded(catalog.generation, [&](uint32_t i, const EdfCatalog::Entry &entry) {
                for (auto *target : targets)
                    if (!target->invalidate && target->changed(entry)) target->set(i, Receipt::Unknown);
                return true;
            }, pass.invalidate_row, end)) return interrupted();
        run.budget.left -= end - pass.invalidate_row;
        pass.invalidate_row = end;
        if (end < catalog.entries) return more();
    }
    if (!pass.row && backlog_entry_count >= catalog.entries) {
        for (auto *target : targets)
            if (!target->changes.recount) target->changes.clear_months();
    }

    SdStorage::Reader observations;
    const auto counting = [&] {
        return std::any_of(targets.begin(), targets.end(), [](auto *t) { return t->total.known; });
    };
    // No single profile owns the shared rows. Each target validates its
    // own credentials before finishing and again before publication.
    run.shared_catalog = true;
    const auto more_rows = [&] {
        // During the handoff the archive writer can run alongside parked
        // uploads. Share the same allowance across the catalog targets.
        size_t available = run.budget.inventory_bytes;
        for (bool recent : {true, false})
            for (auto *target : targets) target->retain_month(recent, available);
        return more();
    };
    // Test the cutoff against the loaded projection before inspecting a
    // receipt bank or an EDF. Manual-only accounts still count all rows.
    CatalogWindow window;
    const auto history = std::any_of(targets.begin(), targets.end(), [](auto *t) {
        return t->automatic && t->total.known;
    }) ? coordinator.history : History{};
    if (pass.row < catalog.entries &&
        !window.load(history, catalog.generation, pass.row, std::min(catalog.entries, pass.row + run.budget.left)))
        return interrupted();
    for (auto &i = pass.row; i < catalog.entries && counting(); ++i) {
        if (!run.budget.take()) {
            observations.close();
            return more_rows();
        }
        uint32_t rate;
        if (progress.sample(millis(), i, rate))
            Log::logf(CAT_EXPORT, LOG_INFO, "backlog sessions=%u/%u rate=%u sessions/h\n",
                      progress.frontier, catalog.entries, rate);
        if (commands_waiting() || TaskCoordination::runtime.activity().background_paused())
            return interrupted();
        if (run_aborted(&run)) {
            observations.close();
            return run.storage_yielded && storage.valid() ? more_rows() : interrupted();
        }
        count_session(targets, i, observations, window.includes(i));
        const bool aborted = run_aborted(&run);
        if (aborted && !storage.valid()) backlog_entries[i].clear_receipts();
        for (auto *target : targets) target->seal(i, aborted);
        if (aborted) {
            observations.close();
            if (!run.storage_yielded || !storage.valid()) return interrupted();
            ++i;
            return more_rows();
        }
    }
    observations.close();
    run.shared_catalog = false;
    if (!pass.rows_done) {
        pass.rows_done = true;
        for (auto *target : targets) target->release();
    }
    const auto grouping = [](const auto *t) { return t->total.known && t->grouping; };
    if (pass.group_row < catalog.entries && std::any_of(targets.begin(), targets.end(), grouping)) {
        const auto end = std::min(catalog.entries, pass.group_row + run.budget.left);
        if (end > pass.group_row && !EdfCatalog::visit_loaded(catalog.generation,
                [&](uint32_t i, const EdfCatalog::Entry &entry) {
                    for (auto *target : targets)
                        if (grouping(target)) target->group(i, entry);
                    return true;
                }, pass.group_row, end)) return interrupted();
        run.budget.left -= end - pass.group_row;
        pass.group_row = end;
        if (end < catalog.entries) return more();
    }
    // Drop the per-month group counts before the first archive walk.
    for (auto *target : targets) {
        if (!target->grouping) continue;
        target->finish_groups(run.budget);
        if (run.budget.more) return more();
        target->grouping = false;
    }

    for (; pass.target < targets.size(); ++pass.target) {
        auto *target = targets.begin()[pass.target];
        if (!target->total.known || !target->current()) continue;
        run.section = target->engine.section;
        run.config_revision = target->total.config_revision;
        run.history = target->automatic ? coordinator.history : History{};
        target->finish(run, pass.identification_crc);
        if (run.budget.more && storage.valid()) return more();
        if (run.storage_yielded || !storage.valid()) break;
    }
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (!storage.valid() || !current.matches(catalog.generation) ||
        EdfCatalog::Sources::revision() != sources ||
        SdStorage::files_revision(SdStorage::FileScope::SessionFiles) != session_files ||
        SdStorage::files_revision(SdStorage::FileScope::Export) != files_revision) {
        // An interrupted marker read is not evidence that the marker is absent.
        for (uint32_t i = 0; i < backlog_entry_count; ++i)
            backlog_entries[i].clear_receipts();
        for (auto *target : targets) target->invalidate_files();
        return interrupted();
    }
    if (run.storage_yielded) return interrupted();
    storage.end();
    pass.active = false;
    bool retry = false;
    for (auto *target : targets) {
        if (!target->current()) retry = true;
        else if (target->changes.recount) {
            // A status reply can confirm CPAP after the oximetry scan
            // started. Retain its result, never publish the old CPAP total.
            if (target->total.known && !target->reuse_supplement && !target->changes.supplement)
                remember_supplement(target->engine, true, target->supplement_files, target->next_supplement());
            retry = true;
        } else if (target->requested) target->publish();
    }
    if (run.trace_sd) Log::logf(CAT_EXPORT, LOG_DEBUG, "Backlog finished sessions=%u/%u\n", catalog.entries, catalog.entries);
    progress = {};
    publish_change();
    return retry ? Step::Next : Step::Done;
}

template <typename T>
static void publish_run_outcome(const EngineAdapter &engine, T &status, const T &result, bool success) {
    auto *mux = &engine.published.owner.mux;
    auto &finished = status.last_run;
    const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(mux);
    capture_run_outcome(finished, result, success, epoch);
    portEXIT_CRITICAL(mux);
    publish_change();
}

static void record_backfill_outcome(const Request &request, bool success, bool interrupted,
                                    ExportFailure failure, RemoteAccess proof = RemoteAccess::None,
                                    uint32_t recheck_ms = 0) {
    const auto &engine = *engine_adapter(request.engine);
    auto &work = engine.work().backfill;
    const auto settings = engine.settings();
    if (!settings.enabled || settings.revision != request.config_revision) return;
    const auto plan = work.completed(engine.schedule, request, success, interrupted, failure,
                                     millis(), proof, settings.automatic, recheck_ms);
    // Apply the finishing transfer's receipts before selecting a later batch.
    if (success && request.action == Action::Sync && request.covers_history() && work.pending) {
        request_target_count(engine.id);
        work.recount = true;
    }
    if (success || interrupted) return;
    const auto category = log_category(engine.id);
    const auto *error = failure.error;
    Log::logf(category, plan.delay_ms ? LOG_WARN : LOG_ERROR, "Sync %s: %s\n",
              failure.kind == FailureKind::TlsMemory ? "deferred" : "failed",
              !strncmp(error, "local_open:", 11) ? "local_open" : error);
    if (work.access.denied()) Log::logf(category, LOG_WARN, "Backfill blocked: access denied\n");
    if (plan.delay_ms) {
        const auto *job = engine.schedule.job();
        Log::logf(category, LOG_WARN, "retry=%lus source=%s attempt=%u\n",
                  (unsigned long)(plan.delay_ms / 1000), plan.source,
                  unsigned(job ? job->attempt : work.transfer.attempts));
    }
}

bool begin_catalog_transfer(const EngineAdapter &engine, RunContext &run,
                            EdfCatalog::Status &catalog, uint32_t idle_ms) {
    engine.set_state(State::Working);
    advance_export(run, 0, "catalog");
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        engine.set_state(State::Error, "catalog_not_ready");
        return false;
    }

    auto &operation = run.operation;
    operation.started_ms = operation.last_progress_ms = millis();
    operation.timeout_ms = idle_ms;
    operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    operation.should_abort = run_aborted;
    operation.ctx = &run;
    return true;
}

template <typename T>
static RunResult run_logged(TransferSlot &slot, bool (*start)(TransferSlot &),
                            T &status) {
    const auto &request = slot.request;
    auto &context = slot.context;
    const auto category = log_category(request.engine);
    const auto &engine = *engine_adapter(request.engine);
    const auto section = engine.section;
    const uint32_t config_revision = request.config_revision;
    const auto *retry = engine.schedule.retry;
    if (request_aborted(request)) return RunResult::Finished;
    if (!slot.cursor) {
        const bool uses_catalog = destination_keys[size_t(request.engine)].catalog;
        if (uses_catalog && request.scope() != SyncScope::Supplement &&
            !EdfRecorder::identification_ready()) {
            request_target_count(request.engine);
            if (request.scope() == SyncScope::Recording || request.action == Action::Reconcile ||
                !engine.schedule.supplement) {
                if (retry && request.kind == RequestKind::Retry) retry->reset(config_revision);
                return RunResult::Finished;
            }
            slot.request.recordings_deferred = true;
        }
        if (uses_catalog) {
            context.source_revision = EdfCatalog::Sources::revision();
            context.session_files_revision = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        }
        if (request.action == Action::Sync) {
            // A post-therapy request can beat the first inventory. Record its
            // actual inputs now so that counting its receipts cannot restart it.
            auto &work = engine.work().backfill;
            refresh_supplement(engine);
            if (uses_catalog && request.scope() != SyncScope::Supplement) {
                EdfCatalog::Status catalog;
                EdfCatalog::get_status(catalog);
                work.observe_inputs(catalog.generation, SdStorage::files_revision(SdStorage::FileScope::Recording),
                                    context.source_revision);
            }
            work.start_sync(request);
        }
        slot.started = millis();
        Log::logf(category, LOG_INFO, "Sync started reason=%s wait=%lums\n",
                  request.action == Action::Repair ? "repair" : request.kind == RequestKind::Retry ? "retry" :
                  request.kind == RequestKind::PostTherapy ? "post_therapy" :
                  request.kind == RequestKind::Supplement ? "supplement" :
                  request.kind == RequestKind::Maintenance ? "maintenance" :
                  request.action == Action::Reconcile ? "reconcile" :
                  request.kind == RequestKind::IdleBackfill ? "idle_backfill" : "manual",
                  (unsigned long)(slot.started - request.queued_ms));
        context.trace_sd = Log::get_cat_level(category) >= LOG_DEBUG;
        context.generation = request.generation;
        context.request = &request;
        context.history = request.history;
        context.section = section;
        context.config_revision = config_revision;
        context.progress = &begin_export_progress(request);
        context.progress->watch.attempt();
        note_export_progress(*context.progress, "admission", "working");
    }
    if (!context.network_only) storage.set_io_observer(export_storage_wait, &context);
    bool success = slot.cursor || start(slot);
    if (slot.cursor) {
        const auto result = advance_transfer(slot);
        if (result == Step::Next || result == Step::Paused) {
            storage.set_io_observer(nullptr, nullptr);
            return result == Step::Next ? RunResult::Next : RunResult::Yielded;
        }
        success = slot.cursor->finish(result == Step::Done);
        if (!success) slot.cursor->log_partial(millis() - slot.started, run_interrupted(context));
        slot.cursor.reset();
    }
    const auto started = slot.started;
    auto *job = engine.schedule.job();
    if (context.trace_sd)
        Log::logf(category, LOG_DEBUG, "network without SD=%llums attempt=%lums\n",
            (unsigned long long)(context.network_us / 1000), (unsigned long)(millis() - started));
    storage.set_io_observer(nullptr, nullptr);
    check_export_progress(context);
    T result;
    portENTER_CRITICAL(&engine.published.owner.mux);
    result = status;
    portEXIT_CRITICAL(&engine.published.owner.mux);
    const bool interrupted = run_interrupted(context);
    const auto failure = success || interrupted ? ExportFailure{} :
        engine.schedule.failure(result.last_error, context.attempted, context.failure);
    record_backfill_outcome(request, success, interrupted, failure, context.confirmed, context.recheck_ms);
    engine.publish_retry();
    const bool retry_pending = job && job->pending;
    if (!success && !interrupted && result.state == State::Error &&
        !(retry_pending && job->deferred))
        publish_run_outcome(engine, status, result, false);
    if (success && result.state != State::Disabled) {
        context.progress_step = UINT64_MAX;
        advance_export(context, 0, "complete");
    }
    if (retry_pending)
        note_export_progress(*context.progress, context.progress->phase, "retry_backoff", true);
    else if (!context.storage_yielded)
        context.progress->active = false;
    if (!success && (generation_aborted(request.generation) || (!context.network_only && !storage.valid()) ||
                     Config::revision(section) != config_revision)) {
        Log::logf(category, LOG_INFO, "Sync interrupted: %s\n",
                  Config::revision(section) != config_revision ? "configuration changed" :
                  generation_aborted(request.generation) ? "therapy started" : "storage changed");
    } else if (success && result.state == State::Disabled) {
        Log::logf(category, LOG_DEBUG, "Sync skipped: disabled\n");
    } else if (success) {
        char reused[64]{};
        if constexpr (std::is_base_of_v<ImportStatus, T>) {
            if (engine.published.import_fields.current_attachments())
                snprintf(reused, sizeof(reused), "attached=%u present=%u", result.files_attached, result.files_skipped);
        }
        if (!reused[0]) snprintf(reused, sizeof(reused), "skipped=%u", result.files_skipped);
        Log::logf(category, LOG_INFO,
                  "Sync complete uploaded=%u %s bytes=%llu ms=%u\n",
                  result.files_uploaded, reused,
                  (unsigned long long)result.bytes_uploaded, (unsigned)(millis() - started));
    }
    Log::logf(category, LOG_DEBUG, "Worker stack minimum free=%u/%u bytes\n",
              (unsigned)uxTaskGetStackHighWaterMark(nullptr),
              (unsigned)EXPORT_TASK_STACK);
    return RunResult::Finished;
}

static bool refresh_inventories(size_t &next, uint32_t &wait_ms, InventoryPlan plan) {
    LocalBudget budget;
    unsigned parked = 0;
    size_t files = 0;
    for (const auto &slot : transfers) {
        if (!slot || !slot->cursor) continue;
        ++parked;
        files += slot->cursor->retained_file_bytes();
    }
    if (parked > 3) budget.inventory_bytes = LocalBudget::MinInventoryBytes;
    else if (parked == 3) budget.inventory_bytes = 10752;
    budget.inventory_bytes -= std::min<size_t>(files, budget.inventory_bytes - LocalBudget::MinInventoryBytes);
    refresh_supplements(plan);
    bool settled = true, catalog_visited = false;
    for (size_t i = 0; i < engines.size(); ++i) {
        const size_t index = (next + i) % engines.size();
        const auto &engine = engines[index];
        if (!plan.includes(engine)) continue;
        // A parked independent transfer owns its last published revision.
        const bool catalog = destination_keys[index].catalog;
        if (catalog ? catalog_visited : (!engine.published.runtime() || transfers[index])) continue;
        if (!catalog && engine.work().supplement.counted) {
            auto previous = published_backlog(engine);
            validate_backlog(previous, engine.section, engine.inventory_current);
            if (previous.known && !previous.error[0] && !engine.work().backfill.recount) continue;
            engine.work().supplement.counted = false;
        }
        if (!budget.left) {
            // Give the first skipped source the full allowance next turn.
            next = index;
            wait_ms = 0;
            return false;
        }
        budget.more = false;
        bool counting[size_t(Engine::Count)]{};
        const auto step = catalog ? refresh_backlog(budget, counting) : engine.inventory(engine, budget);
        catalog_visited |= catalog;
        // Only catalog targets share a walk. A paused count holds its
        // own work, but gives other ready sources another selection.
        const auto record = [&](Engine id, Step result) {
            auto *account = engine_adapter(id)->published.runtime();
            if (!account) return;
            auto &work = account->backfill;
            const auto &slot = transfers[size_t(id)];
            work.inventory = result;
            if (work.recount && result != Step::Next &&
                (result != Step::Paused || !slot || !slot->cursor || !slot->cursor->wait_for_count)) {
                work.recount = false;
                wait_ms = 0;
            }
        };
        if (catalog) {
            // A receipt recount for a busy account must not make every
            // other destination wait for a new walk of the catalog.
            for (const auto &dest : destination_keys) {
                if (!dest.catalog) continue;
                record(dest.id, step == Step::Next && !counting[size_t(dest.id)] ? Step::Done : step);
            }
        } else record(engine.id, step);
        if (step == Step::Next) {
            wait_ms = 0;
            settled = false;
        }
    }
    return settled;
}

static void refresh_retries(uint32_t *wait_ms = nullptr) {
    for (const auto &engine : engines) {
        if (transfers[size_t(engine.id)]) continue;
        const auto *status = engine.published.get();
        if (status && status->retry_pending) {
            const auto delay = engine.work().backfill.waiting(engine.schedule, millis()).delay_ms;
            if (wait_ms && delay) *wait_ms = std::min(*wait_ms, delay);
            if (!delay) engine.publish_retry();
        }
        const auto *retry = engine.schedule.retry;
        auto *retained = engine.schedule.job();
        if (!retained) continue;
        const auto revision = Config::revision(engine.section);
        auto &job = *retained;
        if (!job.pending && !engine.work().backfill.access.denied() && retry->restore) {
            retry->restore();
            if (job.pending) engine.publish_retry();
        }
        const bool network_only = engine.network_only(job.action, RequestKind::Retry);
        if (job.config_revision != revision ||
            (job.mount != coordinator.mount && !network_only) ||
            (job.selecting && job.selection_revision != Config::selection_revision(engine.section))) {
            engine.work().end_diagnostics();
            const bool failed = job.pending;
            retry->reset(revision);
            job.mount = coordinator.mount;
            engine.publish_retry();
            if (failed && __atomic_load_n(&engine.published.get()->state, __ATOMIC_ACQUIRE) == State::Error)
                engine.set_state(State::Idle, nullptr);
        }
        if (!job.pending || !engine.work().diagnostics) continue;
        auto &progress = engine.work().diagnostics->progress;
        if (!progress.active) continue;
        const uint32_t now = millis();
        const auto due = engine.work().backfill.waiting(engine.schedule, now);
        if (due.needs_change()) {
            engine.work().end_diagnostics();
            continue;
        }
        const bool backoff = due.delay_ms != 0;
        const char *wait = TaskCoordination::conditions().wait(network_only, nullptr, backoff);
        note_export_progress(progress, progress.phase, wait ? wait : "queued", wait != nullptr);
    }
}

static bool take_retry(Request &request, uint32_t &wait_ms,
                       const Selection &choice = Selection()) {
    for (size_t index = choice.begin_index(); index < choice.end_index(); ++index) {
        const auto &engine = engines[index];
        const auto *retained = engine.schedule.job();
        if (!retained || !retained->pending) continue;
        const auto &retry = *engine.schedule.retry;
        const auto &job = *retained;
        if (job.recent && !coordinator.history.available()) continue;
        const auto *rule = engine.operations.find(job.action, RequestKind::Retry);
        if (!choice.accepts(rule, engine.id, job.recent)) continue;
        const auto now = millis();
        if (!engine.work().backfill.allows(engine.schedule, rule->reason, job.config_revision, now, &wait_ms)) continue;
        if ((!rule->network_only && job.mount != SdStorage::mount_revision()) ||
            occupied(engine) ||
            !coordinator.can_start(*rule, engine.schedule, job.config_revision, choice.state, now, &wait_ms))
            continue;
        const auto settings = engine.settings();
        if (!settings.enabled || settings.revision != job.config_revision) continue;
        request = {};
        if (retry.prepare) {
            const uint32_t delay = retry.prepare(request);
            if (delay) {
                engine.publish_retry();
                wait_ms = std::min(wait_ms, delay);
                continue;
            }
        }
        if (!reserve_transfer(engine.id, job.action, wait_ms)) continue;
        request.mount = job.mount;
        request.kind = RequestKind::Retry;
        request.engine = engine.id;
        request.action = job.action;
        request.config_revision = job.config_revision;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.queued_ms = millis();
        return true;
    }
    return false;
}

// Run one cleanup turn. Continue immediately only while work can advance.
static bool retire_legacy_receipts() {
    static char account[48]{};
    static ExportRecords::Retirement *cleanup = nullptr;
    static uint32_t revision = UINT32_MAX, mount = UINT32_MAX;
    static bool done = false, select_next = true;
    const auto current = SdStorage::files_revision(SdStorage::FileScope::Receipts);
    const auto current_mount = SdStorage::mount_revision();
    if (revision != current || mount != current_mount) {
        account[0] = 0; done = false; select_next = true; revision = current; mount = current_mount;
        if (cleanup) *cleanup = {};
    }
    const auto paused = [] {
        return !SdStorage::local_access_allowed() || !AirSenseState::device_standby() ||
            TaskCoordination::runtime.snapshot().at(millis()).tasks.maintenance_paused();
    };
    if (done || paused() || !storage.begin()) return false;
    if (paused() || mount != SdStorage::mount_revision()) {
        storage.end();
        return false;
    }
    if (select_next) {
        char next[sizeof(account)]{};
        SdStorage::Reader root;
        bool complete = false;
        if (root.open(storage, "/airbridge", true)) {
            for (;;) {
                SdStorage::Reader::Entry entry; bool end;
                if (!root.next(entry, end)) break;
                if (end) { complete = true; break; }
                if (!entry.directory || strlen(entry.name) != 12) continue;
                const auto *key = ExportSync::account_key(entry.name);
                if (!key || key->legacy == ExportSync::LegacyReceipts::None ||
                    strspn(entry.name + 4, "0123456789abcdefABCDEF") != 8) continue;
                char candidate[sizeof(account)];
                snprintf(candidate, sizeof(candidate), "/airbridge/%.12s/__import", entry.name);
                if (strcmp(candidate, account) > 0 && (!next[0] || strcmp(candidate, next) < 0))
                    strcpy(next, candidate);
            }
            root.close();
            if (!complete) {
                done = true;
                Log::logf(CAT_EXPORT, LOG_WARN, "Receipt directory listing failed\n");
            } else if (next[0]) { strcpy(account, next); select_next = false; }
            else done = true;
        } else if (root.directory_missing()) done = true;
        else if (storage.valid() && !storage.yield_requested()) {
            storage.end();
            return false;
        }
    }
    if (!done && !select_next) {
        if (!cleanup) {
            void *memory = aircannect::Memory::alloc_large(sizeof(ExportRecords::Retirement));
            if (memory) cleanup = new (memory) ExportRecords::Retirement;
        }
        const auto result = cleanup ? ExportRecords::retire(storage, account, *cleanup)
                                    : SdStorage::CleanupResult::Failed;
        if (result == SdStorage::CleanupResult::Done) select_next = true;
        if (result == SdStorage::CleanupResult::Failed && storage.valid() && !storage.yield_requested()) {
            // Advance past this account for the rest of the pass, just as for retained files.
            select_next = true;
            Log::logf(CAT_EXPORT, LOG_WARN, "Receipt cleanup skipped account: %s\n", account);
        }
    }
    storage.end();
    if ((done || select_next) && cleanup) {
        aircannect::Memory::free(cleanup); cleanup = nullptr;
    }
    return !done;
}

static void release_backlog() {
    if (!backlog_entries && !inventory) return;
    discard_inventory();
    aircannect::Memory::free(backlog_entries);
    backlog_entries = nullptr;
    backlog_entry_count = 0;
    backlog_catalog_generation = UINT32_MAX;
    request_backlog_refresh();
}

static uint32_t schedule_destinations(bool startup = false) {
    // Both the NTP callback and the AirSense fallback wake this worker.
    // Do not mistake an unset clock for permission to upload the entire SD.
    const auto now = time(nullptr);
    const uint32_t today = WiFiSetup::plausible_epoch(now) ? now / 86400 : UINT32_MAX;
    if (coordinator.today != today) {
        const bool changed = coordinator.today != 0;
        coordinator.today = today;
        coordinator.history.first = UINT32_MAX;
        if (today != UINT32_MAX) {
            const time_t first = int64_t(today - History::Days) * 86400;
            tm t{};
            if (gmtime_r(&first, &t))
                coordinator.history.first = (t.tm_year + 1900) * 10000 + (t.tm_mon + 1) * 100 + t.tm_mday;
        }
        if (changed) {
            discard_inventory();
            for (const auto &engine : engines) {
                const auto i = size_t(engine.id);
                if (!destination_keys[i].catalog || !engine.published.get() || !engine.settings().scheduled()) continue;
                // An unchanged card no longer proves the backlog across a
                // date boundary. Do not retain it if the next count fails.
                portENTER_CRITICAL(&engine.published.owner.mux);
                engine.published.get()->backlog = {};
                portEXIT_CRITICAL(&engine.published.owner.mux);
                request_target_count(engine.id, true);
                auto &profile = engine.work();
                profile.backfill.counted = false;
                profile.backfill.recount = true;
                profile.supplement.sent = profile.supplement.counted = false;
            }
        }
    }
    // Includes a USB round trip even if the worker missed the unmount.
    const auto mount = SdStorage::mount_revision();
    const bool remounted = mount != coordinator.mount;
    if (remounted) {
        coordinator.mount = mount;
        coordinator.idle = false;
        request_backlog_refresh(true);
    }
    uint32_t wait_ms = UINT32_MAX;
    bool catalog_enabled = false;
    for (const auto &engine : engines) {
        if (startup) TaskCoordination::watch(engine.section);
        const auto i = size_t(engine.id);
        auto &owner = engine.published.owner;
        auto *runtime = engine.published.runtime();
        const bool changed = owner.revision != Config::revision(engine.section);
        const bool retire = runtime && !runtime->enabled && !transfers[i] && !request_queues[i].peek();
        if (!startup && !changed && !retire && !owner.allocation_failed && (!remounted || !engine.card_inventory)) {
            catalog_enabled |= destination_keys[i].catalog && runtime && runtime->enabled;
            continue;
        }
        if (!startup && engine.release_inventory && (changed || remounted)) engine.release_inventory();
        Config::Guard guard;
        const auto settings = engine.settings();
        owner.revision = settings.revision;
        if (!settings.enabled) {
            owner.allocation_failed = false;
            if (auto *live = engine.published.runtime()) {
                live->enabled = false;
                live->backfill = {};
                live->supplement = {};
            }
            if (!transfers[i] && !request_queues[i].peek() && engine.published.close(settings.revision))
                publish_change();
            continue;
        }
        if (!engine.published.open(true)) {
            if (!owner.allocation_failed) {
                owner.allocation_failed = true;
                publish_change();
            }
            wait_ms = ExportRetry::HeapCheckMs;
            continue;
        }
        if (owner.allocation_failed) {
            owner.allocation_failed = false;
            request_target_count(engine.id, true);
            publish_change();
        }
        catalog_enabled |= destination_keys[i].catalog;
        auto &profile = engine.work();
        profile.enabled = true;
        auto &work = profile.backfill;
        const bool same_profile = !startup && work.revision == settings.revision;
        const auto previous = work.check;
        const auto access = work.access;
        work = {};
        profile.supplement = {};
        work.revision = settings.revision;
        if (same_profile) work.access = access;
        auto &state = engine.published.get()->state;
        if (startup || __atomic_load_n(&state, __ATOMIC_ACQUIRE) == State::Error)
            engine.set_state(State::Idle);
        const auto *rule = settings.scheduled() ? engine.operations.find(Action::Check, RequestKind::Startup) : nullptr;
        work.pending = settings.scheduled() && engine.supports(Action::Sync, RequestKind::IdleBackfill);
        if (rule && rule->network_only && same_profile) work.check = previous;
        else work.check.required = rule != nullptr;
        engine.publish_retry();
        if (startup && settings.scheduled() && !coordinator.startup_until) coordinator.start(millis());
    }
    if (!catalog_enabled) release_backlog();
    return wait_ms;
}

static bool take_startup_check(Request &request, uint32_t &wait_ms,
                               const Selection &choice = Selection()) {
    for (size_t index = choice.begin_index(); index < choice.end_index(); ++index) {
        const auto &engine = engines[index];
        if (!engine.published.runtime()) continue;
        auto &work = engine.work().backfill;
        if (!work.check.required) continue;
        const auto *rule = engine.operations.find(Action::Check, RequestKind::Startup);
        if (!choice.accepts(rule, engine.id) || work.revision != Config::revision(engine.section)) continue;
        if (!work.allows(engine.schedule, rule->reason, work.revision, millis(), &wait_ms)) continue;
        const auto generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        if (!coordinator.can_start(*rule, engine.schedule, work.revision, choice.state, millis(), &wait_ms)) continue;
        // Serialize the pending check with request_manual for this destination.
        Config::Guard guard;
        if (occupied(engine) || generation_aborted(generation)) continue;
        if (!reserve_transfer(engine.id, Action::Check, wait_ms)) continue;
        request = {};
        request.priority = rule->priority;
        request.kind = RequestKind::Startup;
        request.action = Action::Check;
        request.engine = engine.id;
        request.generation = generation;
        request.config_revision = work.revision;
        request.queued_ms = millis();
        set_check(request, CheckState::Pending);
        return true;
    }
    return false;
}

static bool defer_startup_inventory(const TaskCoordination::Activity &tasks, uint32_t &wait_ms,
                                    bool &catalog_deferred) {
    if (!coordinator.startup_until) return false;
    const auto now = millis();
    if (coordinator.defer_inventory(tasks.reports, now, wait_ms)) return true;
    if (!coordinator.startup_until || int32_t(coordinator.startup_until - now) <= 0 ||
        EdfCatalog::Sources::ready() || EdfCatalog::Sources::failed()) return false;
    bool independent = false;
    for (const auto &engine : engines) {
        if (!engine.settings().enabled) continue;
        if (engine.inventory_current) independent = true;
        else catalog_deferred = true;
    }
    if (!catalog_deferred) return false;
    wait_ms = std::min(wait_ms, coordinator.startup_until - now);
    if (!independent) coordinator.idle = false;
    return !independent;
}

static bool take_idle_backfill(Request &request, uint32_t &wait_ms, InventoryPlan plan = InventoryPlan(),
                               const Selection &choice = Selection(), bool *settling = nullptr,
                               bool *recount = nullptr) {
    if (!recount && !coordinator.has_backfill(engines, millis())) return false;
    const auto &state = choice.state;
    const uint32_t now = millis();
    bool eligible = false;
    for (size_t index = choice.begin_index(); index < choice.end_index(); ++index) {
        const auto &engine = engines[index];
        if (!engine.published.runtime()) continue;
        auto &work = engine.work().backfill;
        if (!plan.includes(engine)) continue;
        const bool compare = recount && engine.inventory_current;
        if ((!work.pending || work.counting()) && !compare) continue;
        const auto *rule = engine.operations.find(Action::Sync, RequestKind::IdleBackfill);
        if (!choice.accepts(rule, engine.id) || (choice.verification != engine.id && occupied(engine)) ||
            !coordinator.can_start(*rule, engine.schedule, work.revision, state, now, &wait_ms)) continue;
        // A new revision may have arrived after the last empty count.
        // Compare before waiting for a quiet interval on a busy worker.
        if (compare && !source_ready(engine, rule->reason, choice, wait_ms, recount)) continue;
        if (!work.pending || work.counting()) continue;
        if (rule->priority == Priority::Idle && !eligible && (!choice.rotate || state.tasks.reports.recent_request) &&
            !coordinator.quiet(state.tasks.reports.recent_request, now, wait_ms)) {
            if (settling) *settling = true;
            return false;
        }
        eligible = true;
        if (!compare && !source_ready(engine, rule->reason, choice, wait_ms, recount)) continue;
        auto counts = published_backlog(engine);
        validate_backlog(counts, engine.section, engine.inventory_current);
        if (!counts.known || counts.error[0]) continue;
        if (!counts.outstanding()) {
            work.pending = false;
            engine.publish_retry();
            continue;
        }
        if (!reserve_transfer(engine.id, Action::Sync, wait_ms)) continue;
        request = {};
        request.mount = coordinator.mount;
        request.kind = RequestKind::IdleBackfill;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.config_revision = work.revision;
        request.queued_ms = now;
        coordinator.idle = false;
        return true;
    }
    if (!eligible && !recount && (!choice.round || *choice.round == Priority::Idle)) coordinator.idle = false;
    return false;
}

// A persistent schedule uses the last successful walk on this card.
// Interruptions restart the quiet time.
static bool take_maintenance(Request &request, uint32_t &wait_ms) {
    constexpr uint32_t quiet_ms = 5 * 60 * 1000UL;
    const auto now = millis();
    const auto state = TaskCoordination::conditions();
    for (const auto &engine : engines) {
        if (!engine.published.runtime()) continue;
        const auto *rule = engine.operations.maintenance();
        auto &work = engine.work().backfill;
        const bool quiet_before = work.maintenance_idle;
        work.maintenance_idle = false;
        if (!rule || !coordinator.can_start(*rule, engine.schedule, work.revision, state, now, &wait_ms)) continue;
        const auto cfg = engine.settings();
        if (work.counting() || work.pending || !cfg.scheduled() || occupied(engine) ||
            !work.allows(engine.schedule, rule->reason, cfg.revision, now, &wait_ms)) continue;
        if (engine.schedule.verification) {
            const auto *stamp = engine.schedule.verification();
            if (!stamp->current(cfg.revision, coordinator.mount) ||
                !stamp->due(time(nullptr), rule->interval_ms, wait_ms)) continue;
        } else if (work.maintained) {
            const uint32_t elapsed = now - work.maintained_ms;
            if (elapsed < rule->interval_ms) {
                wait_ms = std::min(wait_ms, rule->interval_ms - elapsed);
                continue;
            }
        }
        work.maintenance_idle = true;
        if (!quiet_before) work.maintenance_since = now;
        const uint32_t quiet = now - work.maintenance_since;
        if (quiet < quiet_ms) {
            wait_ms = std::min(wait_ms, quiet_ms - quiet);
            continue;
        }
        if (!reserve_transfer(engine.id, rule->action, wait_ms)) continue;
        request = {};
        request.mount = coordinator.mount;
        request.kind = rule->reason;
        request.engine = engine.id;
        request.action = rule->action;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.config_revision = cfg.revision;
        request.queued_ms = now;
        return true;
    }
    return false;
}

static uint32_t backlog_wait(uint32_t wait_ms, InventoryPlan plan = InventoryPlan()) {
    for (const auto &engine : engines) {
        if (!plan.includes(engine) || !engine.published.runtime()) continue;
        const auto &work = engine.work().backfill;
        if (work.count_retry.delay_ms && !work.counting())
            wait_ms = std::min(wait_ms, work.count_retry.remaining(millis()).delay_ms);
        const auto deadline = engine.work().supplement.deadline;
        if (!deadline) continue;
        const auto now = time(nullptr);
        if (deadline <= now) return 0;
        wait_ms = std::min<uint64_t>(wait_ms, uint64_t(deadline - now) * 1000);
    }
    return wait_ms;
}

// A command can fan out, but completing one destination never consumes
// another destination's request or resets its retry policy.
struct Dispatcher {
    Engine running = Engine::Count;
    Engine returning = Engine::Count;
    Engine history_owner = Engine::Count;
    uint32_t history_started = 0;
    Grant waiting = Grant::None;
    size_t next = 0, next_inventory = 0;

    void publish_slots(const TaskCoordination::Conditions &state) const {
        TaskCoordination::Runtime::ExportClaims claims;
        const auto now = millis();
        const auto observe = [&](const Request &r, bool started) {
            if (!state.can_sync(r.network_only) ||
                !engine_adapter(r.engine)->schedule.server_ready(r.config_revision, now)) return;
            claims.post |= r.kind == RequestKind::PostTherapy;
            // A parked manual transfer yields the network after its first grant.
            claims.manual |= r.kind == RequestKind::Manual && !started;
        };
        for (const auto &engine : engines) {
            const auto i = size_t(engine.id);
            const auto &slot = transfers[i];
            if (slot && slot->request.engine == engine.id) observe(slot->request, bool(slot->cursor));
            if (!queues_ready) continue;
            // Only the head of each FIFO can run next. All requests on
            // this account share its server deadline.
            Request head;
            if (const auto count = request_queues[i].peek(&head)) {
                claims.queued += count;
                if (!request_aborted(head)) observe(head, false);
            }
        }
        TaskCoordination::runtime.export_claims(claims);
    }

    void submit(const Request &request) {
        const auto &engine = *engine_adapter(request.engine);
        auto &slot = transfers[size_t(engine.id)];
        Request selected;
        if (!select_export_request(request, engine, selected) || request_aborted(selected)) {
            slot.reset();
            if (request.action == Action::Check)
                set_check(request, CheckState::NotRun);
            else settle_request(request);
            return;
        }
        if (engine.inventory_current && selected.action != Action::Check)
            engine.work().supplement.counted = false;
        if (!selected.network_only) request_target_count(engine.id);
        slot->request = selected;
        if (selected.action != Action::Check) {
            auto &published = engine.published;
            portENTER_CRITICAL(&published.owner.mux);
            published.bind_results(selected.config_revision);
            portEXIT_CRITICAL(&published.owner.mux);
            begin_export_progress(selected).queued = true;
            engine.set_state(State::Pending, nullptr, &request);
        }
        const auto state = TaskCoordination::conditions();
        publish_slots(state);
        check_waiting_exports(state);
    }

    void release(Grant pending = Grant::None) {
        publish_slots(TaskCoordination::conditions());
        if (returning != Engine::Count) pending = Grant::Storage;
        if (pending != Grant::Storage) storage.end();
        TaskCoordination::runtime.end_export();
        waiting = pending;
        running = Engine::Count;
    }

    void discard(TransferSlot &slot) {
        const auto &request = slot.request;
        if (history_owner == request.engine) history_owner = Engine::Count;
        slot.context.release_receipt();
        if (returning == request.engine) {
            returning = Engine::Count;
            storage.end();
        }
        if (request.action == Action::Check) {
            set_check(request, CheckState::NotRun);
        } else {
            const auto &adapter = *engine_adapter(request.engine);
            if (slot.cursor) {
                slot.cursor->log_partial(millis() - slot.started, true);
                slot.cursor->release_transport();
                slot.cursor.reset();
                adapter.set_state(State::Idle);
                record_backfill_outcome(request, false, true, {});
            }
            settle_request(request);
        }
        const bool active = running == request.engine || running == Engine::Count;
        transfers[size_t(request.engine)].reset();
        if (active) release();
    }

    void release_media() {
        for (auto &slot : transfers)
            if (slot && !slot->request.network_only) discard(*slot);
        storage.end();
        discard_inventory();
        for (const auto &engine : engines)
            if (engine.card_inventory && engine.release_inventory) engine.release_inventory();
        TaskCoordination::confirm_media_release();
    }

    bool current(const TransferSlot &slot) const {
        if (request_aborted(slot.request) || slot.context.selection_changed()) return false;
        return slot.request.network_only || !slot.cursor ||
            (slot.epoch == SdStorage::card_epoch() && SdStorage::mounted() &&
             (slot.context.receipt_reserved || SdStorage::local_access_allowed()));
    }

    void park(TransferSlot &slot, const char *wait = nullptr) {
        auto &run = slot.context;
        // A voluntary SD handoff is part of the same walk. Foreground
        // work or a higher priority destination ends the quiet interval.
        if (slot.request.kind == RequestKind::Maintenance &&
            (wait || coordinator.resume_blocked(slot.request, TaskCoordination::conditions(), millis())) &&
            (!slot.cursor || !slot.cursor->durable_state_pending())) return discard(slot);
        const bool deferred = slot.cursor->deferred();
        slot.paused_at = millis();
        // A deferred connection check has no open transfer or progress record.
        if (slot.request.action == Action::Check) return release();
        run.storage_yielded = !deferred;
        const bool saved = current(slot) && slot.cursor->pause(deferred || wait);
        if (!saved) return discard(slot);
        if (slot.cursor->wait_for_count) engine_adapter(slot.request.engine)->work().backfill.recount = true;
        release();
        if (!deferred) slot.cursor->release_transport();
        if (deferred || wait) {
            slot.cursor->release_buffers(deferred && !wait);
            note_export_progress(*run.progress, run.progress->phase,
                deferred ? slot.cursor->wait_reason() : wait, true);
        } else {
            check_export_progress(run);
            if (run.network_only) return;
            Log::logf(log_category(slot.request.engine), LOG_DEBUG, "Sync paused for storage phase=%s reason=%s client=%s\n",
                      run.yield_phase ? run.yield_phase : run.progress->phase,
                      run.yield_reason.reason ? run.yield_reason.reason : "-",
                      run.yield_reason.client[0] ? run.yield_reason.client : "-");
        }
    }

    // The recorder and all destinations share the same close deadline.
    bool preparing(TransferSlot &slot, uint32_t &wait_ms) {
        const auto &r = slot.request;
        if (r.kind != RequestKind::PostTherapy || !r.entry.file_prefix[0] || slot.preparation == UINT32_MAX)
            return false;
        const uint32_t elapsed = millis() - r.queued_ms;
        if (elapsed < TaskCoordination::ReportSettleMs &&
            EdfReport::preparation_pending(r.entry.therapy_day, slot.preparation)) {
            wait_ms = std::min(wait_ms, TaskCoordination::ReportSettleMs - elapsed);
            return true;
        }
        for (auto &peer : transfers) {
            if (peer && peer->request.kind == RequestKind::PostTherapy &&
                !strcmp(peer->request.entry.file_prefix, r.entry.file_prefix)) peer->preparation = UINT32_MAX;
        }
        return false;
    }

    const char *blocked(const TransferSlot &slot, const TaskCoordination::Conditions &state,
                        uint32_t &wait_ms) const {
        return slot.cursor ? coordinator.resume_blocked(slot.request, state, millis(), &wait_ms)
                           : coordinator.start_blocked(slot.request, state, millis(), &wait_ms);
    }

    // Re-evaluate the grants after SD answers. A denied ticket stays in
    // the SD queue, without reserving the network or waiting on this stack.
    Grant start(TransferSlot &slot, uint32_t &wait_ms) {
        auto &runtime = TaskCoordination::runtime;
        auto &request = slot.request;
        const auto grant = [&](bool ready) {
            if (!runtime.try_export(ready, request.network_only)) return false;
            // Until the successor actually owns the network, a processing
            // pause can reuse the same HTTPS connection.
            for (auto &peer : transfers) {
                if (peer && peer->cursor && peer->cursor->deferred() && peer.get() != &slot)
                    peer->cursor->release_transport();
            }
            if (!request.shares_turn()) history_owner = Engine::Count;
            else if (history_owner != request.engine) {
                history_owner = request.engine;
                history_started = millis();
            }
            running = request.engine;
            coordinator.idle = false;
            coordinator.interrupt_maintenance(engines);
            return true;
        };
        if (request.action == Action::Check) {
            if (returning == Engine::Count) storage.end();
            if (!grant(TaskCoordination::conditions().can_sync(request.network_only))) return Grant::Network;
            advance();
            return Grant::None;
        }
        auto &run = slot.context;
        run.network_only = request.network_only;
        if (run.network_only) {
            if (returning == Engine::Count) storage.end();
        } else {
            if (slot.cursor) check_export_progress(run);
            else note_export_progress(begin_export_progress(request), "admission", "storage_busy");
            if (!storage.begin()) {
                if (slot.cursor) check_export_progress(run);
                else check_waiting_exports(TaskCoordination::conditions());
                return Grant::Storage;
            }
        }
        const auto admitted = TaskCoordination::conditions();
        if (!current(slot) || blocked(slot, admitted, wait_ms)) {
            if (!run.network_only) storage.end();
            return Grant::None;
        }
        if (!grant(true)) {
            if (!run.network_only) storage.end();
            return Grant::Network;
        }
        if (!run.network_only) {
            // A status poll can yield again without changing a single receipt.
            // The inventory already checks writes and source revisions on resume.
            if (!slot.cursor || !slot.cursor->deferred()) discard_inventory();
            slot.epoch = SdStorage::card_epoch();
        }
        if (slot.cursor && run.network_generation != admitted.network_generation)
            slot.cursor->release_transport();
        run.network_generation = admitted.network_generation;
        if (slot.cursor) {
            slot.cursor->wait_ms = 0;
            slot.cursor->wait_for_count = false;
            run.awaiting_sd = run.storage_yielded = false;
            run.yield_reason = {};
            run.yield_phase = nullptr;
            run.operation.note_progress(millis());
            check_export_progress(run);
        } else begin_export_progress(request).queued = false;
        return Grant::None;
    }

    void advance() {
        auto &slot = *transfers[size_t(running)];
        const auto &adapter = *engine_adapter(running);
        if (slot.request.action == Action::Check) {
            if (run_check(slot)) {
                transfers[size_t(running)].reset();
                release();
            } else if (slot.cursor->deferred()) park(slot);
            else if (slot.context.off_card) wait_for_work(10);
            return;
        }
        auto &run = slot.context;
        if (!current(slot) || (!run.network_only && !run.awaiting_sd && !run.off_card && !storage.valid()))
            return discard(slot);
        if (run.awaiting_sd) {
            const bool reply = run.off_card;
            // Complete the reply on its original medium before switching
            // destinations. The session keeps its place in the SD FIFO.
            if (!resume_export_storage(&slot.request, run, slot.cursor->durable_state_pending())) {
                if (!run.awaiting_sd) {
                    if (!reply && current(slot)) return park(slot, "storage_busy");
                    return discard(slot);
                }
                wait_for_work();
                return;
            }
            if (!reply) return;
            if (run.storage_yielded && !slot.cursor->durable_state_pending()) return park(slot);
            run.reply_ready = true;
        } else if (slot.cursor && !slot.cursor->durable_state_pending()) {
            const auto state = TaskCoordination::conditions();
            if (run.network_generation != state.network_generation)
                return park(slot, state.wait(run.network_only, "network"));
            if (const auto *reason = coordinator.resume_blocked(slot.request, state, millis()))
                return park(slot, reason);
        }
        const auto result = adapter.run(slot);
        run.reply_ready = false;
        switch (result) {
            case RunResult::Next:
                // At a safe boundary the ordinary admission path can resume.
                // A reply already in hand needs the same SD ticket first.
                if (run.awaiting_sd && run.off_card) {
                    returning = running;
                    if (run.receipt_reserved) slot.cursor->release_transport();
                    release(Grant::Storage);
                } else if (run.awaiting_sd && checkpoint(slot)) {
                    slot.cursor->release_transport();
                    release(Grant::Storage);
                } else if (run.off_card && !run.awaiting_sd) wait_for_work(10);
                break;
            case RunResult::Yielded: park(slot); break;
            case RunResult::Finished: discard(slot); break;
        }
    }

    const Operation *checkpoint(const TransferSlot &active) const {
        const auto &run = active.context;
        if (run.off_card || run.reply_ready) return nullptr;
        if (!active.cursor && active.request.kind != RequestKind::Maintenance) return nullptr;
        if (active.cursor && !active.cursor->can_yield_to_peer()) return nullptr;
        return engine_adapter(active.request.engine)->operations.find(active.request.action, active.request.kind);
    }

    // The slot owns the parsed reply and the existing FIFO ticket. It
    // needs neither the network nor a second SD queue while waiting.
    bool resume_reply() {
        auto &slot = *transfers[size_t(returning)];
        if (!current(slot) || !AirSenseState::device_standby()) {
            discard(slot);
            return true;
        }
        check_export_progress(slot.context);
        waiting = Grant::Storage;
        if (!storage.begin()) return false;
        if (!TaskCoordination::runtime.try_export(false, false, true)) {
            storage.end();
            return false;
        }
        running = returning;
        returning = Engine::Count;
        waiting = Grant::None;
        advance();
        return true;
    }

    bool accept_command(const Operation *active, uint32_t &wait_ms) {
        Request command;
        for (const auto &engine : engines) {
            const size_t i = size_t(engine.id);
            auto &queue = request_queues[i];
            auto &slot = transfers[i];
            if (slot && slot->request.kind != RequestKind::Maintenance) continue;
            if (!queue.peek(&command)) continue;
            const auto *incoming = engine.operations.find(command.action, command.kind);
            if (!incoming || (active && !active->yields_to(*incoming))) continue;
            if (slot) {
                const auto *scheduled = checkpoint(*slot);
                if (!scheduled || !scheduled->yields_to(*incoming) ||
                    !coordinator.can_start(*incoming, engine.schedule, command.config_revision,
                                           TaskCoordination::conditions(), millis())) continue;
                // Only maintenance may surrender this account's slot.
                discard(*slot);
            }
            if (!reserve_transfer(engine.id, command.action, wait_ms)) continue;
            if (!queue.pop(command, false, &slot->test)) {
                slot.reset();
                if (command.action != Action::Check && !engine.schedule.retry_pending()) engine.work().end_diagnostics();
                continue;
            }
            submit(command);
            if (command.kind == RequestKind::PostTherapy) TaskCoordination::runtime.dequeue_post();
            if (command.kind == RequestKind::Manual) TaskCoordination::runtime.dequeue_manual();
            return true;
        }
        return false;
    }

    // Choose by the registered priority before consuming a retry or
    // marking a batch sent. Recount an unseen source without the grants.
    bool take_automatic(Request &request, uint32_t &wait_ms, Selection choice, InventoryPlan plan,
                        bool *recount = nullptr, bool *settling = nullptr) const {
        for (const auto rank : {Priority::Interactive, Priority::Urgent, Priority::Normal, Priority::Idle}) {
            const bool rotate = choice.rotate && rank == Priority::Idle;
            if (choice.ready && choice.rank(choice.ready->priority, choice.ready->shares_turn()) <= rank &&
                !(rotate && choice.ready->shares_turn())) break;
            choice.round = &rank;
            for (size_t i = 0; i < (rotate ? engines.size() : 1); ++i) {
                if (rotate) {
                    if (choice.ready && choice.distance(choice.ready->engine) <= i) break;
                    choice.candidate = Engine((size_t(choice.owner) + i + 1) % engines.size());
                }
                if (take_retry(request, wait_ms, choice) || take_startup_check(request, wait_ms, choice)) return true;
                // With no cursor to displace, refresh counts before idle work.
                if (plan.deferred || (rank == Priority::Idle && recount && !choice.active && !choice.ready))
                    continue;
                if (take_supplement(request, wait_ms, plan, choice, recount) ||
                    take_idle_backfill(request, wait_ms, plan, choice, settling, recount)) return true;
            }
            if (recount && *recount) break;
        }
        return false;
    }

    TransferSlot *select_ready(Selection &choice, uint32_t &wait_ms) {
        const auto &state = choice.state;
        const auto *active = choice.active;
        const char *preparing_prefix = nullptr;
        for (size_t i = 0; i < size_t(Engine::Count); ++i) {
            const auto &candidate = transfers[(next + i) % size_t(Engine::Count)];
            if (!candidate) continue;
            auto &slot = *candidate;
            auto &request = slot.request;
            if (choice.off_card && !request.network_only) {
                choice.pending = true;
                continue;
            }
            if (active && (request.engine == running || !current(slot))) continue;
            if (!choice.eligible(engine_adapter(request.engine)->operations.find(request.action, request.kind),
                                 request.engine, request.shares_turn())) continue;
            const auto &policy = engine_adapter(request.engine)->schedule;
            if (!policy.server_ready(request.config_revision, millis(), &wait_ms)) continue;
            const char *reason = blocked(slot, state, wait_ms);
            if (!active && request.action == Action::Check && request.kind == RequestKind::Manual)
                reason = state.tasks.foreground(false) ? "foreground" : nullptr;
            if (!active && reason && (request.kind == RequestKind::Maintenance ||
                (!slot.cursor && (request.kind == RequestKind::IdleBackfill || request.kind == RequestKind::Startup)))) {
                return &slot;
            }
            choice.pending = true;
            if (reason && slot.cursor) slot.cursor->release_buffers();
            if (slot.cursor && slot.cursor->deferred()) {
                if (reason || state.tasks.updating) slot.cursor->release_transport();
                if (slot.cursor->wait_for_count && engine_adapter(request.engine)->work().backfill.recount)
                    continue;
                const uint32_t elapsed = millis() - slot.paused_at;
                if (elapsed < slot.cursor->wait_ms) {
                    wait_ms = std::min(wait_ms, slot.cursor->wait_ms - elapsed);
                    continue;
                }
            }
            if (reason) {
                // A report may outlast the other transfer that first took our turn.
                auto *progress = slot.context.progress;
                if (progress && strcmp(progress->reason, reason))
                    note_export_progress(*progress, progress->phase, reason, true);
                continue;
            }
            // Preparing a report may submit work. Release the old grants first.
            if (!active && request.kind == RequestKind::PostTherapy) {
                const auto *prefix = request.entry.file_prefix;
                if (preparing_prefix && !strcmp(preparing_prefix, prefix)) continue;
                if (preparing(slot, wait_ms)) {
                    preparing_prefix = prefix;
                    continue;
                }
            }
            choice.consider(request);
        }
        return nullptr;
    }

    void yield_to_firmware() {
        if (running != Engine::Count) {
            auto &slot = *transfers[size_t(running)];
            if (!slot.cursor) return release();
            if (!checkpoint(slot)) return advance();
            return park(slot, "firmware");
        }
        // A reply keeps its SD ticket until resume_reply can commit it.
        if (returning == Engine::Count) {
            storage.end();
            waiting = Grant::None;
            discard_inventory();
            for (auto &slot : transfers) {
                if (!slot || !slot->cursor) continue;
                slot->cursor->release_transport();
                slot->cursor->release_buffers();
            }
            TaskCoordination::runtime.exports_quiet();
        }
        wait_for_work();
    }

    void turn() {
        const auto releasing = [] {
            return TaskCoordination::media_release.load() && !TaskCoordination::runtime.receipt_reserved();
        };
        if (releasing()) release_media();
        if (running == Engine::Count && returning != Engine::Count && resume_reply()) {
            if (releasing()) release_media();
            return;
        }
        if (TaskCoordination::runtime.firmware_waiting()) return yield_to_firmware();
        const Operation *active = nullptr;
        if (running != Engine::Count) {
            active = checkpoint(*transfers[size_t(running)]);
            if (!active || (!active->preemptible && active->exclusive) ||
                !current(*transfers[size_t(running)])) return advance();
        }
        uint32_t wait_ms = schedule_destinations();
        refresh_retries(&wait_ms);
        if (!active) {
            for (auto &slot : transfers) {
                if (slot && !current(*slot)) discard(*slot);
            }
        }
        // Dequeuing a command does not make it runnable. Let select_ready
        // compare it with the active transfer at the same checkpoint.
        if (accept_command(active, wait_ms)) return;

        const auto checked = millis();
        Selection choice{active};
        choice.off_card = returning != Engine::Count;
        const auto &state = choice.state;
        if (history_owner != Engine::Count &&
            !blocked(*transfers[size_t(history_owner)], state, wait_ms)) {
            choice.owner = history_owner;
            choice.rotate = checked - history_started >= History::SliceMs;
        }
        if (!active) publish_slots(state);
        if (auto *expired = select_ready(choice, wait_ms)) return discard(*expired);
        check_waiting_exports(state);
        auto *chosen = choice.ready ? transfers[size_t(choice.ready->engine)].get() : nullptr;
        Request request;
        bool catalog_deferred = false;
        const bool startup = defer_startup_inventory(state.tasks, wait_ms, catalog_deferred);
        const auto *walk = active ? transfers[size_t(running)].get() : chosen;
        if (walk && walk->request.kind == RequestKind::Maintenance && checkpoint(*walk))
            choice.verification = walk->request.engine;
        bool changed = false;
        const bool automatic = take_automatic(request, wait_ms, choice,
            {!choice.off_card, !catalog_deferred, startup}, &changed);
        if (changed && !automatic && !active && choice.verification != Engine::Count) return discard(*chosen);
        if (active) {
            if (!chosen && !automatic && !changed) return advance();
            if (!choice.rotate) history_owner = Engine::Count;
            park(*transfers[size_t(running)], "export_queue");
        }
        if (automatic) return submit(request);
        if (active) return;
        if (chosen && !changed) {
            const auto try_start = [&](TransferSlot &slot) {
                const auto id = slot.request.engine;
                waiting = start(slot, wait_ms);
                if (waiting != Grant::None) return false;
                next = (size_t(id) + 1) % engines.size();
                return true;
            };
            if (try_start(*chosen)) return;
            if (waiting == Grant::Storage) {
                // A lower-priority network job may be due but not yet queued.
                choice.ready = choice.network;
                choice.off_card = true;
                if (take_automatic(request, wait_ms, choice, {false, false, true}))
                    return submit(request);
                if (choice.network && try_start(*transfers[size_t(choice.network->engine)])) return;
            }
        } else if (waiting != Grant::None && returning == Engine::Count) {
            release();
        }

        const bool pending = choice.pending;
        const auto plan = coordinator.inventory_plan(state, waiting, startup, catalog_deferred, checked, wait_ms);
        if (plan.deferred || pending) coordinator.interrupt_maintenance(engines);
        if (waiting == Grant::None && (plan.deferred || catalog_deferred)) {
            storage.end();
            if (state.tasks.background_paused()) discard_inventory();
        }
        if (!plan.deferred) {
            const bool settled = refresh_inventories(next_inventory, wait_ms, plan);
            if (commands_waiting() && accept_command(nullptr, wait_ms)) return;
            // A cooperative SD wait may have consumed the reconnect signal.
            Selection idle;
            idle.off_card = !plan.card;
            idle.owner = choice.owner;
            idle.rotate = choice.rotate;
            bool settling = false;
            if (pending && (!state.online || !state.standby) && idle.state.can_sync(true)) return;
            if (take_automatic(request, wait_ms, idle, plan, nullptr, &settling))
                return submit(request);
            if (plan.card && !pending && settled && retire_legacy_receipts()) {
                coordinator.interrupt_maintenance(engines);
                return;
            }
            if (!settled || settling || commands_waiting())
                coordinator.interrupt_maintenance(engines);
            else if (!pending && take_maintenance(request, wait_ms)) return submit(request);
        }
        if (wait_ms != UINT32_MAX) wait_ms -= std::min(wait_ms, uint32_t(millis() - checked));
        wait_for_work(plan.deferred ? wait_ms : backlog_wait(wait_ms, plan));
    }
};

static void export_task(void *) {
    TaskCoordination::subscribe(TaskCoordination::Worker::Exports, [] { xTaskNotifyGive(export_task_handle); });
    storage.set_admission_notify([](void *) { TaskCoordination::changed(); });
    Dispatcher dispatcher;
    for (;;) dispatcher.turn();
}

}  // namespace Worker

using namespace Worker;

const char *state_name(State value) {
    switch (value) {
        case State::Unsupported: return "unsupported";
        case State::Disabled: return "disabled";
        case State::Idle: return "idle";
        case State::Pending: return "pending";
        case State::Working: return "working";
        case State::Error: return "error";
    }
    return "unknown";
}

void init() {
    if (queues_ready) return;
    schedule_destinations(true);
    BaseType_t created = pdFAIL;
    if (aircannect::Memory::psram_available()) {
        created = xTaskCreatePinnedToCoreWithCaps(
            export_task, "export", EXPORT_TASK_STACK, nullptr, 1,
            &export_task_handle, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (created != pdPASS) {
        export_task_handle = nullptr;
        created = xTaskCreatePinnedToCore(
            export_task, "export", EXPORT_TASK_STACK, nullptr, 1,
            &export_task_handle, 0);
    }
    if (created != pdPASS) {
        for (const auto &engine : engines)
            engine.set_state(State::Error, "task_initialization_failed");
        Log::logf(CAT_EXPORT, LOG_ERROR, "Task initialization failed\n");
        return;
    }
    queues_ready = true;
}

void therapy_started() {
    __atomic_add_fetch(&abort_generation, 1, __ATOMIC_ACQ_REL);
    TaskCoordination::runtime.night_handoff(false);
    // Account for each discarded post, including an STR-only request.
    Request dropped;
    if (queues_ready) for (auto &queue : request_queues) {
        while (queue.pop(dropped, true)) {
            if (dropped.kind == RequestKind::PostTherapy) TaskCoordination::runtime.dequeue_post();
            if (dropped.kind == RequestKind::Manual) TaskCoordination::runtime.dequeue_manual();
        }
    }
    TaskCoordination::runtime.export_claims({});
    request_backlog_refresh();
    for (const auto &engine : engines) {
        portENTER_CRITICAL(&engine.published.owner.mux);
        if (auto *status = engine.published.get()) {
            status->maintenance = false;
            if (status->state == State::Pending || status->state == State::Working)
                status->state = State::Idle;
        }
        // The worker can retire a disabled account as soon as its FIFO
        // drains. Its check may already be in the retained result.
        const auto cancel = [](CheckResult *result) {
            if (!result || !result->active()) return;
            result->state = CheckState::Failed;
            copy_text(result->error, sizeof(result->error), "preempted");
        };
        cancel(engine.published.check());
        cancel(engine.published.owner.test.get());
        portEXIT_CRITICAL(&engine.published.owner.mux);
    }
    publish_change();
}

// A segment keeps its original recipients while STR or a full FIFO delays it.
struct PostTargets {
    uint32_t mount = 0, generation = 0, queued_ms = 0;
    std::array<uint32_t, unsigned(Engine::Count)> revision{};
    std::array<bool, unsigned(Engine::Count)> pending{};
    bool selected = false;
    bool any() const { return std::any_of(pending.begin(), pending.end(), [](bool p) { return p; }); }
    bool select(const EdfCatalog::Entry *entry, uint32_t generation);
};

bool PostTargets::select(const EdfCatalog::Entry *entry, uint32_t source_generation) {
    Config::Guard guard;
    const auto current = entry ? SdStorage::mount_revision() : 0;
    if (mount && mount != current) return false;
    mount = current;
    generation = source_generation;
    queued_ms = entry && entry->file_prefix[0] ? EdfReport::preparation_started(entry->therapy_day, millis()) : millis();
    for (const auto &engine : engines) {
        const size_t i = size_t(engine.id);
        pending[i] = engine.accepts_post(entry);
        revision[i] = Config::revision(engine.section);
    }
    selected = true;
    return any();
}

static bool request_post_therapy(const EdfCatalog::Entry *entry, PostTargets &targets) {
    if (AirSenseState::rop() == 1) return false;
    if (!queues_ready) return true;
    if (!targets.selected && !targets.select(entry, __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)))
        return true;
    Config::Guard guard;
    Request request = {};
    request.mount = targets.mount;
    request.generation = targets.generation;
    request.queued_ms = targets.queued_ms;
    request.kind = RequestKind::PostTherapy;
    request.action = Action::Sync;
    if (entry) request.entry = *entry;

    // Reserve all remaining sends before the consumer can finish the first.
    // A full FIFO keeps only its own destination for the recorder's next try.
    for (bool pending : targets.pending) if (pending) TaskCoordination::runtime.queue_post();
    bool complete = true, sent = false;
    for (const auto &engine : engines) {
        const size_t i = size_t(engine.id);
        if (!targets.pending[i]) continue;
        request.engine = engine.id;
        request.network_only = engine.network_only(request.action, request.kind);
        request.config_revision = targets.revision[i];
        auto &queue = request_queues[i];
        if (request_aborted(request)) {
            targets.pending[i] = false;
        } else if (auto item = queue.full() ? nullptr : queue.prepare(request);
                   item && engine.published.open(true)) {
            auto &state = engine.published.get()->state;
            portENTER_CRITICAL(&engine.published.owner.mux);
            if ((state == State::Idle || state == State::Disabled) &&
                request.generation == __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE))
                __atomic_store_n(&state, State::Pending, __ATOMIC_RELEASE);
            portEXIT_CRITICAL(&engine.published.owner.mux);
            targets.pending[i] = false;
            if (queue.push(std::move(item))) {
                sent = true;
                continue;
            }
        }
        TaskCoordination::runtime.dequeue_post();
        if (targets.pending[i]) complete = false;
    }
    if (sent) {
        publish_change();
        TaskCoordination::changed();
    }
    return complete;
}

void therapy_ended() {
    // ROP produces one event per therapy. Its recipients never receive
    // recording or STR posts, and therapy_started drained their FIFOs.
    PostTargets targets{};
    if (!request_post_therapy(nullptr, targets)) request_backlog_refresh();
}

// The recorder owns segments until handoff. A new ROP cancels transfers,
// but STR may still be pending for a closed segment on the same card.
struct RecordingBatch {
    struct Segment {
        EdfCatalog::Entry entry;
        PostTargets targets;
    };
    Segment first{};
    Segment *extra = nullptr;
    size_t count = 0;
    uint32_t generation = 0, mount = 0;
    bool closed = false, summary = false;

    void clear() {
        aircannect::Memory::free(extra);
        *this = {};
        TaskCoordination::runtime.night_handoff(false);
    }

    Segment &at(size_t i) { return i ? extra[i - 1] : first; }

    bool retained() const {
        return mount == SdStorage::mount_revision() &&
            (generation == __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE) ||
             (closed && AirSenseState::rop() == 1));
    }

    void begin() {
        // Only a confirmed recording can adopt unsent prefixes. Keep
        // each destination's original configuration and pending bit.
        const auto media = SdStorage::mount_revision();
        if (!closed || mount != media) clear();
        generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        mount = media;
        for (size_t i = 0; i < count; ++i) at(i).targets.generation = generation;
        if (count) TaskCoordination::runtime.night_handoff(true);
    }

    void close(const EdfCatalog::Entry &entry) {
        closed = true;
        if (!queues_ready || !retained()) return;
        PostTargets targets{mount};
        if (!targets.select(&entry, generation)) return;
        // The report deadline belongs to the recorder's date. The
        // destination can group its uploads across that boundary.
        for (size_t i = 0; i < count; ++i) {
            auto &previous = at(i);
            if (!strcmp(previous.entry.therapy_day, entry.therapy_day))
                previous.targets.queued_ms = targets.queued_ms;
            for (const auto &engine : engines) {
                const auto id = size_t(engine.id);
                if (targets.pending[id] && previous.targets.pending[id] &&
                    previous.targets.revision[id] == targets.revision[id] &&
                    engine.schedule.covers_post(previous.entry, entry)) targets.pending[id] = false;
            }
        }
        if (count && !targets.any()) return;
        if (count) {
            void *memory = aircannect::Memory::realloc_large(extra, count * sizeof(Segment), false);
            if (!memory) {
                request_backlog_refresh();
                Log::logf(CAT_EXPORT, LOG_WARN, "Export %s deferred to history\n", entry.file_prefix);
                return;
            }
            extra = static_cast<Segment *>(memory);
        }
        at(count) = {entry, targets};
        ++count;
        TaskCoordination::runtime.night_handoff(true);
        if (!retained()) clear();
    }

    void changed(const EdfCatalog::Entry &entry) {
        // Called during an SD grant. Coalesce routine STR changes without
        // consulting configuration or replacing a just-closed recording.
        if (closed || (summary && (first.targets.selected || first.entry.file_prefix[0]))) return;
        generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        mount = SdStorage::mount_revision();
        first = {entry, {mount}};
        summary = true;
    }

    void settled() {
        if (summary && !first.targets.selected && !first.targets.select(&first.entry, generation))
            clear();
    }

    void finish(bool have_storage, bool collecting) {
        if (!closed && !summary) return;
        if (!have_storage || !SdStorage::local_access_allowed() || !SdStorage::mounted() ||
            !retained() || !queues_ready) return clear();
        if (summary) {
            if (collecting || !first.targets.selected) return;
            if (request_post_therapy(&first.entry, first.targets)) clear();
            return;
        }
        bool complete = true;
        for (size_t i = 0; i < count; ++i) {
            auto &segment = at(i);
            if (collecting) {
                for (const auto &engine : engines) {
                    const auto id = size_t(engine.id);
                    if (segment.targets.pending[id] &&
                        segment.targets.revision[id] == Config::revision(engine.section)) return;
                }
            } else if (!request_post_therapy(&segment.entry, segment.targets)) complete = false;
        }
        // While collecting keep the batch identity so an STR notification
        // cannot retarget the same recording after all accounts changed.
        if (collecting) TaskCoordination::runtime.night_handoff(false);
        else if (complete) clear();
    }
};
static RecordingBatch recording_batch;

void recording_started() { recording_batch.begin(); }
void recording_closed(const EdfCatalog::Entry &entry) { recording_batch.close(entry); }
void str_changed(const EdfCatalog::Entry &entry) { recording_batch.changed(entry); }
void str_settled() { recording_batch.settled(); }
void recording_progress(bool have_storage, bool collecting) { recording_batch.finish(have_storage, collecting); }

static const char *enqueue_request(Engine id, Action action, const char *from, const char *to,
                                   TestSettings test = nullptr, uint32_t *test_id = nullptr) {
    const auto *engine = engine_adapter(id);
    if (!engine) return "invalid_engine";
    if (!engine->supports(action)) return "unsupported_action";
    const bool check = action == Action::Check;
    if (!queues_ready) return "unavailable";
    if (AirSenseState::rop() == 1) return "not_idle";
    Request request = {};
    request.mount = SdStorage::mount_revision();
    request.kind = RequestKind::Manual;
    request.engine = id;
    request.action = action;
    request.network_only = engine->network_only(action);
    request.generation =
        __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    request.config_revision = Config::revision(engine->section);
    request.queued_ms = millis();
    copy_text(request.from_day, sizeof(request.from_day), from);
    copy_text(request.to_day, sizeof(request.to_day), to);
    auto &queue = request_queues[size_t(id)];
    if (queue.full()) return "queue_full";
    if (test) {
        // Producers hold Config::Guard. Only expose the new id once the
        // FIFO has space and both the command and its result exist.
        static uint32_t serial = 0;
        if (!++serial) ++serial;
        request.test_id = serial;
    }
    auto item = queue.prepare(request, std::move(test));
    if (!item) return "allocation_failed";
    if (request.test_id) {
        if (!engine->published.owner.reserve_test()) return "allocation_failed";
        if (test_id) *test_id = request.test_id;
    } else if (!engine->published.open(Config::get().*engine->enabled)) return "allocation_failed";

    if (check) set_check(request, CheckState::Pending);
    else engine->set_state(State::Pending, nullptr, &request);
    if (generation_aborted(request.generation)) {
        if (request.test_id) set_check(request, CheckState::Failed, "preempted");
        return "not_idle";
    }
    TaskCoordination::runtime.queue_manual();
    if (!queue.push(std::move(item))) {
        TaskCoordination::runtime.dequeue_manual();
        return "not_idle";
    }
    TaskCoordination::changed();
    return nullptr;
}

bool request_manual(Engine engine, Action action, const char *from, const char *to,
                    const char **error) {
    if (!from) from = "";
    if (!to || !to[0]) to = from;
    auto valid = [](const char *day) {
        if (!day[0]) return true;
        if (strlen(day) != 8) return false;
        char dac[9];
        snprintf(dac, sizeof(dac), "%.2s%.2s%.4s", day + 6, day + 4, day);
        Air10Clock::Calendar calendar;
        return Air10Clock::parse_calendar(dac, "000000", calendar);
    };
    Config::Guard guard;
    const auto *adapter = engine_adapter(engine);
    const auto *rule = adapter ? adapter->operations.find(action, RequestKind::Manual) : nullptr;
    const char *reason = !valid(from) || !valid(to) || (!from[0] && to[0]) ||
        strcmp(from, to) > 0 || ((from[0] || to[0]) && (!rule || !rule->accepts_range))
        ? "invalid_day_range" : action_blocked(engine, action);
    if (!reason) reason = enqueue_request(engine, action, from, to);
    if (error) *error = reason;
    return reason == nullptr;
}

void request_backlog_refresh(bool files_changed) {
    if (files_changed) __atomic_store_n(&backlog_files_changed, true, __ATOMIC_RELEASE);
    __atomic_store_n(&backlog_refresh, true, __ATOMIC_RELEASE);
    TaskCoordination::changed();
}

static void validate_backlog(Backlog &out, Config::Section section,
                             bool (*current)(const Backlog &) = nullptr) {
    if ((!current && !SdStorage::mounted()) || out.config_revision != Config::revision(section) ||
        out.selection_revision != Config::selection_revision(section)) {
        out = {};
    } else if (current) {
        if (!current(out)) out = {};
    } else {
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        if (!catalog.ready || out.catalog_generation != catalog.generation ||
            out.source_revision != EdfCatalog::Sources::revision() ||
            out.session_files_revision != SdStorage::files_revision(SdStorage::FileScope::SessionFiles) ||
            out.files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) out = {};
    }
}

uint32_t revision() {
    return __atomic_load_n(&status_revision, __ATOMIC_ACQUIRE);
}

PublicationStamp publication_stamp() {
    const auto state = TaskCoordination::runtime.snapshot().state;
    PublicationStamp stamp{revision(), EdfCatalog::revision(),
        SdStorage::files_revision(SdStorage::FileScope::Export), WiFiSetup::station().generation,
        EdfCatalog::Sources::revision(), SdStorage::files_revision(SdStorage::FileScope::SessionFiles),
        {}, Arbiter::get_state(), AirSenseState::rop(), state.mounted, state.local, state.media_lost,
        __atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE),
        state.tasks.foreground(false)};
    for (const auto &engine : engines)
        stamp.config[size_t(engine.id)] = Config::revision(engine.section) + Config::selection_revision(engine.section);
    return stamp;
}

bool busy() {
    if (commands_waiting(true)) return true;
    for (const auto &engine : engines) if (occupied(engine)) return true;
    return false;
}

static State configured_state(State state, bool enabled) {
    if (state == State::Pending || state == State::Working) return state;
    if (!enabled) return State::Disabled;
    return state == State::Disabled ? State::Idle : state;
}

static void read_status(const EngineAdapter &engine, Status &out, ImportStatus *imports = nullptr,
                        TestStatus *test = nullptr) {
    const auto &published = engine.published;
    out = {true, State::Disabled};
    portENTER_CRITICAL(&published.owner.mux);
    if (published.get()) published.copy(out, imports);
    else if (published.owner.checked) out.check = *published.owner.checked;
    if (test && published.owner.test) *test = *published.owner.test;
    portEXIT_CRITICAL(&published.owner.mux);
    const auto settings = engine.settings();
    if (out.bind_results(settings.revision)) {
        out.activity = {};
        if (imports) *imports = {};
    }
    if (settings.enabled && published.owner.allocation_failed) {
        out.state = State::Error;
        copy_text(out.last_error, sizeof(out.last_error), "allocation_failed");
    }
    out.state = configured_state(out.state, settings.enabled);
    out.has_files = out.state == State::Working || out.last_sync_epoch ||
        out.files_seen || out.files_uploaded || out.files_skipped;
    if (out.check.config_revision != settings.revision) out.check = {};
    published.import_fields.select(out.last_run, imports);
    validate_backlog(out.backlog, engine.section, engine.inventory_current);
}

void get_status(Engine id, Status &out, ImportStatus *imports) {
    if (imports) *imports = {};
    if (const auto *engine = engine_adapter(id)) read_status(*engine, out, imports);
    else out = {};
}

static const char *action_reason(const EngineAdapter &engine, Action action,
                                 const TaskCoordination::Conditions &conditions,
                                 bool enabled, bool configured, bool occupied) {
    if (!engine.supports(action)) return "unsupported_action";
    if (action != Action::Check && !enabled) return "disabled";
    if (auto reason = conditions.blocked(configured, engine.network_only(action))) return reason;
    if (!queues_ready) return "unavailable";
    return occupied ? "busy" : nullptr;
}

const char *action_blocked(Engine id, Action action) {
    const auto *engine = engine_adapter(id);
    if (!engine) return "invalid_engine";
    const auto settings = engine->settings();
    return action_reason(*engine, action, TaskCoordination::conditions(), settings.enabled,
                         settings.configured, occupied(*engine, true));
}

TestSettings prepare_test(Engine id) {
    const auto *engine = engine_adapter(id);
    if (!engine) return {};
    return TestSettings(new (std::nothrow) Config::SectionDraft(engine->section));
}

uint32_t request_test(Engine id, TestSettings settings, const char *&error) {
    const auto *engine = engine_adapter(id);
    if (!engine || !settings || settings->section != engine->section) {
        error = "invalid_test";
        return 0;
    }
    Config::Guard guard;
    const auto &saved = Config::get();
    const auto secret = engine->test_secret ? engine->test_secret(saved, settings->values()) : nullptr;
    if (!settings->inherit_secret(saved, secret)) {
        error = "allocation_failed";
        return 0;
    }

    error = action_reason(*engine, Action::Check, TaskCoordination::conditions(), false,
                          engine->configured(settings->values()), occupied(*engine, true));
    uint32_t test_id = 0;
    if (!error) error = enqueue_request(id, Action::Check, "", "", std::move(settings), &test_id);
    return error ? 0 : test_id;
}

static const char *backlog_state(const Backlog &backlog, bool configured) {
    if (!configured) return "unconfigured";
    if (!backlog.known) return backlog.error[0] ? "error" : "unknown";
    return !backlog.files && backlog.sessions ? "confirming" : "ready";
}

static uint8_t status_changes(const Status &a, const Status &b) {
    uint8_t fields = 0;
    if (a.state != b.state || a.has_files != b.has_files ||
        a.retry_pending != b.retry_pending || a.retry_at_epoch != b.retry_at_epoch ||
        strcmp(a.retry_reason, b.retry_reason) ||
        a.files_uploaded != b.files_uploaded || a.files_skipped != b.files_skipped ||
        a.last_sync_epoch != b.last_sync_epoch ||
        strcmp(a.last_error, b.last_error)) fields |= EXPORT_RUN;
    if (strcmp(a.activity.phase, b.activity.phase) ||
        strcmp(a.activity.wait, b.activity.wait) || strcmp(a.activity.file, b.activity.file))
        fields |= EXPORT_ACTIVITY;
    const auto &x = a.last_run;
    const auto &y = b.last_run;
    if (x.available != y.available || x.success != y.success ||
        x.finished_epoch != y.finished_epoch || x.files_uploaded != y.files_uploaded ||
        x.files_skipped != y.files_skipped || x.files_attached != y.files_attached ||
        x.bytes_uploaded != y.bytes_uploaded || x.import_id != y.import_id ||
        strcmp(x.import_uuid, y.import_uuid) || strcmp(x.import_status, y.import_status) || strcmp(x.error, y.error))
        fields |= EXPORT_LAST_RUN;
    if (a.check.state != b.check.state || strcmp(a.check.error, b.check.error))
        fields |= EXPORT_CHECK;
    if (a.backlog.files != b.backlog.files ||
        a.backlog.sessions != b.backlog.sessions ||
        a.backlog.waiting_sessions != b.backlog.waiting_sessions ||
        strcmp(a.backlog.error, b.backlog.error)) fields |= EXPORT_BACKLOG;
    return fields;
}

static bool import_changes(const ImportStatus &a, const ImportStatus &b) {
    return strcmp(a.import_uuid, b.import_uuid) || strcmp(a.failed_reason, b.failed_reason) ||
        a.failed_root_files != b.failed_root_files || strcmp(a.first_failed_root, b.first_failed_root) ||
        strcmp(a.failed_root_reason, b.failed_root_reason) ||
        strcmp(a.failed_oximetry_reason, b.failed_oximetry_reason) ||
        a.failed_days != b.failed_days || strcmp(a.first_failed_day, b.first_failed_day) ||
        a.invalid_journals != b.invalid_journals || strcmp(a.first_invalid_day, b.first_invalid_day) ||
        a.oximetry_requires_premium != b.oximetry_requires_premium ||
        a.failed_oximetry_files != b.failed_oximetry_files ||
        strcmp(a.first_failed_oximetry_day, b.first_failed_oximetry_day) ||
        a.files_attached != b.files_attached || a.import_id != b.import_id ||
        strcmp(a.import_status, b.import_status);
}

bool Snapshot::capture(Fields *delta) {
    Config::Guard guard;
    const auto &cfg = Config::get();
    // Reserve all new rows before overwriting the last delivered values.
    // A failed refresh must leave the next delta relative to that delivery.
    const auto reserve = [](auto &row, const auto &initial) {
        if (row) return true;
        using T = typename std::decay_t<decltype(row)>::element_type;
        static_assert(std::is_trivially_destructible_v<T>);
        auto *memory = aircannect::Memory::alloc_large(sizeof(T), false);
        if (!memory) return false;
        row.reset(new (memory) T(initial));
        return true;
    };
    for (const auto &engine : engines) {
        const auto &fields = engine.published;
        const bool active = cfg.*engine.enabled || fields.get();
        auto &target = destinations[size_t(engine.id)];
        if (fields.owner.test && !reserve(target.test, TestStatus{})) return false;
        if (!active && !fields.owner.checked) continue;
        if (!reserve(target.run, target.status())) return false;
        if (active && fields.imports && !reserve(target.cloud, target.imports())) return false;
    }
    const auto conditions = TaskCoordination::conditions();
    mounted = conditions.mounted;
    idle = conditions.standby;
    online = conditions.online;
    config_revision = Config::revision();
    for (const auto &engine : engines) {
        ExportSync::Destination target;
        const auto &fields = engine.published;
        target.name = Config::section_label(engine.section);
        target.has_endpoint = fields.endpoint != nullptr;
        target.has_imports = fields.imports != nullptr;
        target.has_team = fields.team != nullptr;
        target.import_fields = fields.import_fields;
        if (fields.endpoint) target.endpoint = fields.endpoint(cfg);
        if (fields.team) target.team = cfg.*fields.team;
        if (fields.device) target.device = cfg.*fields.device;
        Status status{};
        ImportStatus imports{};
        TestStatus test{};
        read_status(engine, status, &imports, &test);
        target.enabled = cfg.*engine.enabled;
        target.automatic = cfg.*engine.automatic;
        target.configured = engine.configured(cfg);
        const bool taken = status.occupied(true) || test.active();
        target.sync_blocked = action_reason(engine, Action::Sync, conditions, target.enabled, target.configured, taken);
        target.check_blocked = action_reason(engine, Action::Check, conditions, target.enabled, target.configured, taken);
        target.backlog_state = backlog_state(status.backlog, target.configured);

        // Keep only one new destination on the stack, regardless of account count.
        const auto i = size_t(engine.id);
        auto &previous = destinations[i];
        if (delta) {
            auto &mask = (*delta)[i];
            mask = status_changes(status, previous.status());
            if (test.id && (previous.test->id != test.id || previous.test->state != test.state ||
                previous.test->team_id != test.team_id || strcmp(previous.test->error, test.error)))
                mask |= EXPORT_TEST;
            if (target.endpoint != previous.endpoint || target.team != previous.team ||
                target.device != previous.device) mask |= EXPORT_META;
            if (target.has_imports && import_changes(imports, previous.imports())) mask |= EXPORT_RUN;
            if (target.sync_blocked != previous.sync_blocked || target.check_blocked != previous.check_blocked)
                mask |= EXPORT_ACTIONS;
            if (target.backlog_state != previous.backlog_state) mask |= EXPORT_BACKLOG;
        }
        if (test.id) {
            target.test = std::move(previous.test);
            *target.test = test;
        }
        const bool active = target.enabled || fields.get();
        if (active || fields.owner.checked) {
            target.run = std::move(previous.run);
            *target.run = status;
            if (active && target.has_imports) {
                target.cloud = std::move(previous.cloud);
                *target.cloud = imports;
            }
        }
        previous = std::move(target);
    }
    return true;
}

bool Publication::refresh() {
    const auto current = publication_stamp();
    if (observed && current == stamp) return true;
    Fields delta{};
    if (!snapshot.capture(&delta)) return false;
    if (!observed || std::any_of(delta.begin(), delta.end(), [](uint8_t mask) { return mask != 0; })) {
        fields = delta;
        if (!++revision) ++revision;
    }
    stamp = current;
    observed = true;
    return true;
}

}  // namespace ExportSync

#else

namespace ExportSync {

const char *action_blocked(Engine, Action) { return "unsupported"; }

const char *state_name(State) { return "unsupported"; }
void init() {}
uint32_t revision() { return 0; }
PublicationStamp publication_stamp() { return {}; }
bool busy() { return false; }
void therapy_started() {}
void therapy_ended() {}
void recording_started() {}
void recording_closed(const EdfCatalog::Entry &) {}
void str_changed(const EdfCatalog::Entry &) {}
void str_settled() {}
void recording_progress(bool, bool) {}
bool request_manual(Engine, Action, const char *, const char *, const char **error) {
    if (error) *error = "unsupported";
    return false;
}
TestSettings prepare_test(Engine) { return {}; }
uint32_t request_test(Engine, TestSettings, const char *&error) {
    error = "unsupported";
    return 0;
}
void request_backlog_refresh(bool) {}

void get_status(Engine, Status &out, ImportStatus *imports) {
    if (imports) *imports = {};
    out = {};
    out.state = State::Unsupported;
}

}  // namespace ExportSync

#endif

const char *ExportSync::engine_name(Engine engine) {
    return engine < Engine::Count ? destination_keys[unsigned(engine)].name : "UNKNOWN";
}

bool ExportSync::parse_engine(const char *name, Engine &engine) {
    if (!name) return false;
    for (unsigned i = 0; i < unsigned(Engine::Count); ++i) {
        const auto candidate = static_cast<Engine>(i);
        if (!strcasecmp(name, engine_name(candidate))) {
            engine = candidate;
            return true;
        }
    }
    return false;
}

const char *ExportSync::check_state_name(CheckState state) {
    switch (state) {
        case CheckState::NotRun: return "not_run";
        case CheckState::Pending: return "pending";
        case CheckState::Working: return "working";
        case CheckState::Passed: return "passed";
        case CheckState::Failed: return "failed";
    }
    return "not_run";
}

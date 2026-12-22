#pragma once

#include <algorithm>
#include <string.h>

#include "export_sync.h"

namespace ExportSync {

enum class RequestKind : uint8_t {
    PostTherapy,
    Manual,
    Startup,
    IdleBackfill,
    Oximetry,
    Retry,
};

struct Request {
    RequestKind kind;
    Engine engine;
    Action action;
    EdfCatalog::Entry entry;
    uint32_t generation;
    uint32_t config_revision;
    uint32_t queued_ms;
    char from_day[9];
    char to_day[9];
};

inline uint32_t export_retry_delay(uint8_t attempt) {
    constexpr uint32_t delays[] = {15 * 60 * 1000UL, 60 * 60 * 1000UL, 6 * 60 * 60 * 1000UL};
    return delays[attempt < 3 ? attempt : 2];
}

// Only export_task mutates retry policy; published timing lives in its status.
struct ExportRetry {
    static constexpr uint32_t HeapCheckMs = 10000;

    uint32_t config_revision;
    uint32_t due_ms;
    uint8_t attempt;
    bool waiting_for_heap;
    bool pending;
    bool blocked;
    bool supplement;
    char therapy_day[9];
    Action action;
    char from_day[9];
    char to_day[9];
};

// A backend can retain a failed operation (including a repair range).
// Backends without this capability only schedule a fresh backlog pass.
struct RetryHooks {
    ExportRetry &job;
    void (*reset)(uint32_t revision);
    void (*postpone)(uint32_t delay_ms);
};

struct Schedule {
    bool standalone_str;
    uint32_t (*retry_delay)(const char *error, uint8_t attempt);
    const char *access_denied = nullptr;
    const RetryHooks *retry = nullptr;
    bool selected_oximetry = false;

    bool retry_pending() const { return retry && retry->job.pending; }
};

// Owned by export_task. The catalog and receipts survive restart.
struct IdleBackfill {
    bool check_on_start = false;
    bool pending = false;
    bool blocked = false;
    uint8_t attempts = 0;
    uint32_t revision = 0;
    uint32_t delay_ms = 0;
    uint32_t since_ms = 0;

    bool due(uint32_t now, uint32_t &wait_ms) const {
        const uint32_t elapsed = now - since_ms;
        if (elapsed >= delay_ms) return true;
        wait_ms = std::min(wait_ms, delay_ms - elapsed);
        return false;
    }

    bool allows(const Schedule &policy, RequestKind kind, uint32_t config) const {
        if (kind == RequestKind::Manual || kind == RequestKind::Retry) return true;
        if (revision == config && blocked) return false;
        if (!policy.retry || policy.retry->job.config_revision != config) return true;
        const auto &job = policy.retry->job;
        // A new recording supersedes a transient retry. Permanent failures
        // need operator intervention or a change of destination.
        return !job.blocked && (!job.pending || kind == RequestKind::PostTherapy);
    }

    void checked(const Schedule &policy, const Request &request, bool success,
                 bool online, const char *error, uint32_t now) {
        if (!check_on_start || revision != request.config_revision) return;
        if (success) {
            check_on_start = blocked = false;
            delay_ms = attempts = 0;
            return;
        }
        if (request.kind != RequestKind::Startup || !online) return;
        const bool heap = !strcmp(error, "tls_heap_guard");
        since_ms = now;
        delay_ms = heap ? ExportRetry::HeapCheckMs : policy.retry_delay(error, attempts);
        blocked = !delay_ms;
        if (!heap && !blocked && attempts < 2) ++attempts;
    }

    void completed(const Schedule &policy, const Request &request, bool success,
                   bool interrupted, bool supplement, const char *error, uint32_t now) {
        const bool full = request.action == Action::Sync && request.kind != RequestKind::PostTherapy &&
            request.kind != RequestKind::Oximetry && !request.entry.therapy_day[0] && !supplement;
        const bool post = request.kind == RequestKind::PostTherapy && request.entry.file_prefix[0];
        if (revision != request.config_revision) *this = {};
        revision = request.config_revision;
        if (interrupted) {
            if (post) pending = true;
            return;
        }
        if (!success && policy.access_denied && !strcmp(error, policy.access_denied)) {
            pending = blocked = true;
            return;
        }
        if (!full && !post) return;
        check_on_start = blocked = false;
        pending = !full || !success;
        since_ms = now;
        if (!success && !policy.retry) {
            delay_ms = policy.retry_delay(error, attempts);
            pending = delay_ms != 0;
            if (pending && attempts < 2) ++attempts;
        } else {
            delay_ms = attempts = 0;
        }
    }
};

// The worker owns these deadlines, independent of how often the board
// wakes it or how many destinations are enabled.
struct Coordinator {
    IdleBackfill backfill[size_t(Engine::Count)]{};
    uint32_t startup_until = 0;
    uint32_t idle_since = 0;
    bool idle = false;

    void start(uint32_t now) {
        startup_until = now + 120000;
        if (!startup_until) startup_until = 1;
    }

    bool foreground_busy(const TaskCoordination::ReportActivity &reports,
                         bool live, bool updating, uint32_t now) const {
        return live || updating ||
            (reports.foreground_pending && (!startup_until || int32_t(startup_until - now) > 0));
    }

    // A report can publish Ready between GC turns. Wait for actual work
    // up to the original deadline, even when a foreground job stalls.
    bool defer_inventory(const TaskCoordination::ReportActivity &reports, bool catalog_ready,
                         uint32_t now, uint32_t &wait_ms) {
        if (!startup_until) return false;
        const auto remaining = int32_t(startup_until - now);
        if (remaining <= 0) {
            if (!reports.foreground_pending) startup_until = 0;
            return false;
        }
        if (!reports.background && !reports.foreground_pending && catalog_ready) return false;
        idle = false;
        wait_ms = std::min(wait_ms, uint32_t(remaining));
        return true;
    }

    bool has_backfill() const {
        for (const auto &work : backfill)
            if (work.pending) return true;
        return false;
    }

    bool quiet(bool eligible, bool recent_reader, uint32_t now, uint32_t &wait_ms) {
        if (!eligible) {
            idle = false;
            return false;
        }
        if (!idle || recent_reader) idle_since = now;
        idle = true;
        const uint32_t elapsed = now - idle_since;
        if (elapsed >= 3000) return true;
        wait_ms = std::min(wait_ms, 3000 - elapsed);
        return false;
    }
};

}  // namespace ExportSync

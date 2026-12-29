#pragma once

#include <algorithm>
#include <stdlib.h>
#include <string.h>

#include "export_sync.h"
#include "wifi_setup.h"

namespace ExportSync {

enum class RequestKind : uint8_t {
    PostTherapy,
    Manual,
    Startup,
    IdleBackfill,
    Supplement,
    Retry,
    Maintenance,
};

// Lower values run first. Recording keeps priority through finalization.
enum class Priority : uint8_t { Interactive, Urgent, Normal, Idle, Maintenance };

struct Operation {
    Action action;
    RequestKind reason;
    Priority priority;
    bool accepts_range = false;
    bool preemptible = false;
    bool exclusive = true;
    uint32_t interval_ms = 0;
    bool network_only = action == Action::Check;

    // Only the startup schedule retries a connection check. A Retry
    // request restores a transfer, never a check or maintenance run.
    static constexpr bool retains_job(Action action, RequestKind reason) {
        return reason != RequestKind::Maintenance && (action == Action::Sync || action == Action::Repair);
    }

    constexpr bool valid() const {
        const bool maintenance = reason == RequestKind::Maintenance;
        if (maintenance != (interval_ms != 0) || maintenance != (priority == Priority::Maintenance)) return false;
        if (accepts_range && (action == Action::Check || action == Action::Reconcile ||
                              (reason != RequestKind::Manual && reason != RequestKind::Retry))) return false;
        switch (reason) {
            case RequestKind::Startup:
                return action == Action::Check && network_only;
            case RequestKind::Manual:
                return action == Action::Sync || action == Action::Repair || action == Action::Reconcile ||
                       (action == Action::Check && network_only);
            case RequestKind::Retry:
                return retains_job(action, reason);
            case RequestKind::Maintenance:
                return preemptible && (action == Action::Sync || action == Action::Reconcile);
            case RequestKind::PostTherapy:
            case RequestKind::Supplement:
            case RequestKind::IdleBackfill:
                return action == Action::Sync;
        }
        return false;
    }

    // Outside history rotation, both operations must opt in to share a priority.
    // The active protocol can still veto a switch until its next checkpoint.
    constexpr bool yields_to(const Operation &incoming) const {
        return (preemptible && incoming.priority < priority) ||
               (incoming.priority == priority && !exclusive && !incoming.exclusive);
    }
};

struct Operations {
    const Operation *rules;
    size_t count;

    template<size_t N>
    constexpr Operations(const Operation (&entries)[N]) : rules(entries), count(N) {}

    constexpr const Operation *find(Action action, RequestKind reason) const {
        for (size_t i = 0; i < count; ++i)
            if (rules[i].action == action && rules[i].reason == reason) return rules + i;
        return nullptr;
    }

    // The retained job identifies the operation by action alone. Every
    // origin of that action must agree with its one retry rule.
    constexpr bool has_retry_pair(const Operation &rule) const {
        for (size_t i = 0; i < count; ++i) {
            const auto &other = rules[i];
            if (other.action != rule.action || !Operation::retains_job(other.action, other.reason)) continue;
            if ((rule.reason == RequestKind::Retry) == (other.reason == RequestKind::Retry)) continue;
            if (other.accepts_range == rule.accepts_range && other.network_only == rule.network_only)
                return true;
        }
        return false;
    }

    // One interval per destination. The backend chooses the operation.
    constexpr const Operation *maintenance() const {
        for (size_t i = 0; i < count; ++i)
            if (rules[i].reason == RequestKind::Maintenance) return rules + i;
        return nullptr;
    }
};

// Next commits a cursor advance. Paused repeats only the unfinished step.
enum class Step : uint8_t { Next, Paused, Done, Failed };

// The data selected for transfer is independent of the requested dates.
enum class SyncScope : uint8_t { Combined, Recording, Supplement };

// Source-defined selection. The worker compares snapshots for equality
// and hands the original one to the transfer, even if more files arrive.
using SourceWindow = std::array<uint32_t, 3>;

// Zero selects the whole archive. A scheduled pass keeps one lower
// bound for both DATALOG and oximetry, even if it runs across midnight.
struct History {
    static constexpr uint32_t Days = 90;
    static constexpr uint32_t SliceMs = 5 * 60 * 1000;

    uint32_t first = 0;
    bool available() const { return first != UINT32_MAX; }

    bool includes(const char *date) const {
        return !first || strtoul(date, nullptr, 10) >= first;
    }

    static bool shared(RequestKind kind, Priority priority, bool recent) {
        return (kind == RequestKind::Retry && recent) ||
            (priority >= Priority::Normal &&
             (kind == RequestKind::IdleBackfill || kind == RequestKind::Supplement));
    }
};

struct Request {
    uint32_t mount;
    RequestKind kind;
    Priority priority;
    Engine engine;
    Action action;
    EdfCatalog::Entry entry;
    uint32_t generation;
    uint32_t config_revision;
    uint32_t queued_ms;
    uint32_t test_id = 0;  // Nonzero only for a Check with unsaved settings.
    char from_day[9];
    char to_day[9];
    bool network_only;
    bool retry_supplement;
    bool recordings_deferred;
    SourceWindow window;
    History history;

    bool shares_turn() const { return History::shared(kind, priority, history.first != 0); }
    bool has_range() const { return from_day[0] || to_day[0]; }
    bool covers_history() const { return !has_range() && scope() == SyncScope::Combined; }

    SyncScope scope() const {
        if (recordings_deferred || kind == RequestKind::Supplement || (kind == RequestKind::Retry && retry_supplement))
            return SyncScope::Supplement;
        if (has_range()) return SyncScope::Combined;
        if ((kind == RequestKind::PostTherapy && !network_only) || entry.therapy_day[0] || entry.file_prefix[0])
            return SyncScope::Recording;
        return SyncScope::Combined;
    }
};

// Compare both admitted and newly due operations before consuming any
// request. A resumed transfer wins ties except at a history handoff.
struct Selection {
    const Operation *active = nullptr;
    const Request *ready = nullptr;
    TaskCoordination::Conditions state = TaskCoordination::conditions();

    const Request *network = nullptr;
    bool pending = false;
    bool off_card = false;
    Engine verification = Engine::Count;
    const Priority *round = nullptr;
    Engine owner = Engine::Count;
    bool rotate = false;
    Engine candidate = Engine::Count;

    size_t begin_index() const { return candidate == Engine::Count ? 0 : size_t(candidate); }
    size_t end_index() const { return candidate == Engine::Count ? size_t(Engine::Count) : size_t(candidate) + 1; }

    // At a handoff, scheduled retries, new batches and history compete in
    // destination order, including peers that have no transfer cursor yet.
    size_t distance(Engine id) const {
        return (size_t(id) + size_t(Engine::Count) - size_t(owner) - 1) % size_t(Engine::Count);
    }

    Priority rank(Priority priority, bool shared) const {
        return rotate && shared ? Priority::Idle : priority;
    }

    bool precedes(Engine id, Priority priority, bool shared, const Request *other) const {
        if (!other) return true;
        if (rotate && shared && other->shares_turn()) return distance(id) < distance(other->engine);
        return rank(priority, shared) < rank(other->priority, other->shares_turn());
    }

    void consider(const Request &request) {
        const bool shared = request.shares_turn();
        if (precedes(request.engine, request.priority, shared, ready)) ready = &request;
        if (request.network_only && precedes(request.engine, request.priority, shared, network)) network = &request;
    }

    bool eligible(const Operation *incoming, Engine id, bool shared) const {
        if (!incoming || (off_card && !incoming->network_only)) return false;
        if (owner != Engine::Count && shared) return id == owner || rotate;
        return !active || active->yields_to(*incoming);
    }

    bool accepts(const Operation *incoming, Engine id, bool recent = false) const {
        if (!incoming) return false;
        const bool shared = History::shared(incoming->reason, incoming->priority, recent);
        // A newly published batch can still preempt running history. A
        // parked batch already had its turn and waits like every other peer.
        const bool fresh = incoming->reason == RequestKind::Supplement && active && !rotate;
        return eligible(incoming, id, shared && !fresh) && (!round || *round == rank(incoming->priority, shared)) &&
            precedes(id, incoming->priority, shared, ready);
    }
};

enum class Grant { None, Storage, Network };

// Only skip sources that need the unavailable resource. Apply the same
// decision when counting a batch and when choosing it for transfer.
struct InventoryPlan {
    bool card = true;
    bool catalog = true;
    bool deferred = false;

    template<class Destination>
    bool includes(const Destination &engine) const {
        return (card || !engine.card_inventory) && (catalog || engine.inventory_current);
    }
};

inline uint32_t export_retry_delay(uint8_t attempt) {
    constexpr uint32_t delays[] = {15 * 60 * 1000UL, 60 * 60 * 1000UL, 6 * 60 * 60 * 1000UL};
    return delays[attempt < 3 ? attempt : 2];
}

// Only export_task mutates retry policy; published timing lives in its status.
struct ExportRetry {
    static constexpr uint32_t HeapCheckMs = 10000;
    uint32_t config_revision;
    uint32_t mount;
    uint32_t due_ms;
    const char *delay_source;
    Action action;
    bool pending;
    bool deferred;
    bool selecting;
    bool recent;
    uint8_t attempt;
    uint32_t selection_revision;

    void delay(uint32_t now, uint32_t ms) {
        pending = ms != 0;
        due_ms = now + ms;
    }
};

// A server limit applies to every operation on this profile, including
// checks. It survives replacing the retry or remounting the card.
struct ServerDelay {
    uint32_t revision = 0, since_ms = 0, delay_ms = 0;

    uint32_t remaining(uint32_t config, uint32_t now) {
        if (revision != config) return 0;
        const uint32_t elapsed = now - since_ms;
        if (elapsed >= delay_ms) delay_ms = 0;
        return delay_ms ? delay_ms - elapsed : 0;
    }
};

// A backend can retain a failed operation (including a repair range).
// Backends without this capability only schedule a fresh backlog pass.
struct RetryHooks {
    ExportRetry *(*job)();
    void (*reset)(uint32_t revision);
    // Build the retained operation, or publish a later due time and
    // return the remaining delay when a local resource is unavailable.
    uint32_t (*prepare)(Request &request) = nullptr;
    void (*restore)() = nullptr;
    ServerDelay *server = nullptr;
};

enum class PostScope : uint8_t { None, Session, SessionAndStr, Day, Therapy };

// Loaded by the destination under its inventory's SD grant. A missing
// receipt is due immediately. Disabled or unreadable schedules stay idle.
struct MaintenanceStamp {
    uint32_t revision = 0, mount = 0, epoch = 0;
    bool loaded = false;

    bool current(uint32_t config, uint32_t media) const {
        return loaded && revision == config && mount == media;
    }

    bool due(int64_t now, uint32_t interval_ms, uint32_t &wait_ms) const {
        if (!WiFiSetup::plausible_epoch(now)) return false;
        const int64_t left = (int64_t(epoch) - now) * 1000 + interval_ms;
        if (!epoch || left <= 0) return true;
        wait_ms = std::min<int64_t>(wait_ms, std::min<int64_t>(left, interval_ms));
        return false;
    }
};

// Let a changing set of recordings settle before selecting files again.
inline constexpr uint32_t RecordingQuietMs = 3000;

enum class RemoteAccess : uint8_t { None, Account, Directory, Write };

enum class FailureKind : uint8_t {
    Interrupted, Network, Storage, Allocation, Throttled, TlsMemory, Account,
    DirectoryDenied, WriteDenied, Changed, Terminal, Unclassified,
};

struct ExportFailure {
    const char *error;
    FailureKind kind;
};

struct RetryPlan {
    uint32_t delay_ms = 0;
    const char *source = "none";

    bool ready() const { return !delay_ms && !*source; }
    bool needs_change() const { return !delay_ms && !ready(); }

    static RetryPlan decide(ExportFailure failure, uint8_t &attempt, uint32_t server,
                            uint32_t recheck_ms = 0) {
        switch (failure.kind) {
            case FailureKind::TlsMemory: return {ExportRetry::HeapCheckMs, "tls_heap"};
            case FailureKind::Changed: return {RecordingQuietMs, "source_changed"};
            case FailureKind::Storage:
            case FailureKind::Allocation:
            case FailureKind::Network:
            case FailureKind::Throttled: break;
            default: return {};
        }
        const uint8_t previous = attempt;
        if (attempt < UINT8_MAX) ++attempt;
        if (server) return {server, "Retry-After"};
        if (!previous && recheck_ms && failure.kind == FailureKind::Network)
            return {recheck_ms, "recheck"};
        return {export_retry_delay(previous), "backoff"};
    }
};

struct Schedule {
    PostScope post;
    FailureKind (*classify)(const char *error, RemoteAccess operation);
    const RetryHooks *retry = nullptr;
    SourceWindow (*supplement)() = nullptr;
    const MaintenanceStamp *(*verification)() = nullptr;
    bool (*post_day)(const EdfCatalog::Entry &, char (&)[9]) = nullptr;

    bool covers_post(const EdfCatalog::Entry &queued, const EdfCatalog::Entry &next) const {
        if (post != PostScope::Day) return false;
        if (!post_day) return !strcmp(queued.therapy_day, next.therapy_day);
        char a[9], b[9];
        return post_day(queued, a) && post_day(next, b) && !strcmp(a, b);
    }

    ExportFailure failure(const char *error, RemoteAccess operation = RemoteAccess::None,
                          FailureKind cause = FailureKind::Unclassified) const {
        if (cause != FailureKind::Unclassified) return {error, cause};
        // Older storage and transport APIs return a diagnostic code only.
        for (const auto *local : {"catalog_not_ready", "storage_unavailable", "catalog_read",
                                  "receipt_read", "receipt_write", "local_read_short",
                                  "source_read_failed", "source_seek_failed", "source_inventory_read",
                                  "oximetry_inventory"})
            if (!strcmp(error, local)) return {error, FailureKind::Storage};
        if (!strncmp(error, "local_missing:", sizeof("local_missing:") - 1))
            return {error, FailureKind::Storage};
        if (!strcmp(error, "invalid_filename") || !strcmp(error, "invalid_import_day"))
            return {error, FailureKind::Terminal};
        if (!strcmp(error, "operation_timeout") || !strcmp(error, "wifi_disconnected"))
            return {error, FailureKind::Network};
        if (!strcmp(error, "backlog_alloc") || !strcmp(error, "allocation_failed") ||
            !strcmp(error, "upload_buffer_alloc") ||
            !strcmp(error, "request_alloc_failed") || !strcmp(error, "response_alloc_failed") ||
            !strcmp(error, "day_inventory_alloc") || !strcmp(error, "hash_buffer_alloc"))
            return {error, FailureKind::Allocation};
        if (!strcmp(error, "preempted") || !strcmp(error, "configuration_changed") ||
            !strcmp(error, "standby_required")) return {error, FailureKind::Interrupted};
        if (!strcmp(error, "source_changed")) return {error, FailureKind::Changed};
        return {error, classify(error, operation)};
    }

    ExportRetry *job() const { return retry ? retry->job() : nullptr; }
    bool retry_pending() const { const auto *r = job(); return r && r->pending; }
    uint32_t server_wait(uint32_t config, uint32_t now) const {
        return retry && retry->server ? retry->server->remaining(config, now) : 0;
    }
    bool server_ready(uint32_t config, uint32_t now, uint32_t *wait_ms = nullptr) const {
        const auto delay = server_wait(config, now);
        if (delay && wait_ms) *wait_ms = std::min(*wait_ms, delay);
        return !delay;
    }
};

struct RetryDelay : RetryPlan {
    uint32_t since_ms = 0;
    uint8_t attempts = 0;

    void start(RetryPlan plan, uint32_t now) {
        static_cast<RetryPlan &>(*this) = plan;
        since_ms = now;
    }

    RetryPlan remaining(uint32_t now) const {
        const uint32_t elapsed = now - since_ms;
        return elapsed < delay_ms ? RetryPlan{delay_ms - elapsed, source} : RetryPlan{0, ""};
    }
};

// The check belongs to the connection profile. The transfer and its
// retries belong to the current card.
struct IdleBackfill {
    struct Access {
        bool credentials = false;
        bool directory = false;
        bool write = false;
        const char *reason() const {
            if (credentials) return "credentials";
            if (directory) return "directory_access";
            if (write) return "write_access";
            return nullptr;
        }
        bool denied() const { return reason() != nullptr; }

        void observe(RemoteAccess proof, FailureKind cause) {
            // A local failure cannot undo a verified upload. A later
            // refusal in the same run supersedes the earlier proof.
            if (proof >= RemoteAccess::Account) credentials = false;
            if (proof >= RemoteAccess::Directory) directory = false;
            if (proof >= RemoteAccess::Write) write = false;
            if (cause == FailureKind::Account) credentials = true;
            if (cause == FailureKind::DirectoryDenied) directory = true;
            if (cause == FailureKind::WriteDenied) write = true;
        }
    } access;
    struct Check : RetryDelay {
        bool required = false;
        bool terminal = false;
    } check;
    RetryDelay transfer;
    RetryDelay count_retry;
    // A transfer can start before its first count. Receipt writes and
    // recounts do not change the source behind a stopped transfer.
    uint32_t catalog = 0, recordings = 0, observations = 0;
    uint32_t revision = 0;
    uint32_t maintained_ms = 0;
    uint32_t maintenance_since = 0;
    bool maintenance_idle = false;
    bool pending = false;
    bool claimed = false;
    bool retry_supplement = false;
    bool maintained = false;
    Step inventory = Step::Done;
    bool recount = false;
    bool counted = false;
    bool stopped = false;
    bool new_inputs = false;

    bool counting() const { return inventory == Step::Next || inventory == Step::Paused; }

    void observe_inputs(uint32_t generation, uint32_t files, uint32_t audit) {
        if (catalog == generation && recordings == files && observations == audit) return;
        source_changed();
        counted = false;
        catalog = generation;
        recordings = files;
        observations = audit;
    }

    void observe(uint32_t generation, uint32_t files, uint32_t audit, bool outstanding) {
        observe_inputs(generation, files, audit);
        if (!stopped && !counted && outstanding) pending = true;
        counted = true;
    }

    void source_changed() {
        if (stopped) counted = false;
        stopped = false;
        new_inputs = true;
    }

    void start_sync(const Request &request) {
        new_inputs = false;
        if (!request.covers_history()) return;
        // Consume only the work selected at start. While the server
        // processes it, a newer count can queue a different revision.
        claimed = pending;
        pending = false;
        counted = true;
    }

    // A nonempty reason without a deadline needs an owner notification.
    // The recorder and explicit requests can precede a pending check.
    RetryPlan hold(const Schedule &policy, RequestKind kind, uint32_t config, uint32_t now) const {
        if (kind == RequestKind::Manual) return {0, ""};
        // A queued recording or retained job carries its own profile.
        // An older profile cannot veto it while the worker switches.
        if (revision == config) {
            if (const auto *reason = access.reason()) return {0, reason};
            if (check.terminal) return {0, "check_failed"};
        }
        if (kind == RequestKind::PostTherapy) return {0, ""};

        const auto *job = policy.job();
        if (job && job->pending && job->config_revision == config) {
            if (kind != RequestKind::Retry) return {0, "retry_backoff"};
            const auto left = int32_t(job->due_ms - now);
            if (left > 0) return {uint32_t(left), job->delay_source ? job->delay_source : "backoff"};
        }
        if (kind == RequestKind::Retry) return {0, ""};
        if (revision != config) return {0, "configuration_changed"};
        if (kind == RequestKind::Startup) return check.remaining(now);
        if (check.required) return {0, "check_pending"};
        if (kind == RequestKind::Maintenance) return {0, ""};
        if (stopped) return {0, "stopped"};
        return transfer.remaining(now);
    }

    bool allows(const Schedule &policy, RequestKind kind, uint32_t config, uint32_t now,
                uint32_t *wait_ms = nullptr) const {
        const auto plan = hold(policy, kind, config, now);
        if (wait_ms && plan.delay_ms) *wait_ms = std::min(*wait_ms, plan.delay_ms);
        return plan.ready();
    }

    void observe_access(RemoteAccess proof, ExportFailure failure) {
        access.observe(proof, failure.kind);
        if (access.denied()) pending = true;
    }

    RetryPlan waiting(const Schedule &policy, uint32_t now) const {
        const auto kind = policy.retry_pending() ? RequestKind::Retry :
            check.required ? RequestKind::Startup : RequestKind::IdleBackfill;
        const auto plan = hold(policy, kind, revision, now);
        if (plan.needs_change()) return plan;
        if (const auto left = policy.server_wait(revision, now)) return {left, "Retry-After"};
        return plan;
    }

    void checked(const Schedule &policy, const Request &request, bool success,
                 bool online, ExportFailure failure, uint32_t now, RemoteAccess proof) {
        if (revision != request.config_revision) return;
        if (!success && (!online || failure.kind == FailureKind::Interrupted)) return;
        observe_access(proof, failure);
        if (success) {
            check = {};
            return;
        }
        if (access.denied() || !check.required || request.kind != RequestKind::Startup) return;
        check.start(RetryPlan::decide(failure, check.attempts, policy.server_wait(revision, now)), now);
        check.terminal = !check.delay_ms;
    }

    RetryPlan completed(const Schedule &policy, const Request &request, bool success,
                        bool interrupted, ExportFailure failure, uint32_t now,
                        RemoteAccess proof = RemoteAccess::None, bool automatic = true,
                        uint32_t recheck_ms = 0) {
        if (revision != request.config_revision) return {};
        const auto scope = request.scope();
        const bool post = scope == SyncScope::Recording;
        const bool supplement = scope == SyncScope::Supplement;
        const bool restore = claimed;
        claimed = false;
        if (interrupted) {
            if (automatic && (post || restore)) pending = true;
            if (automatic && supplement) retry_supplement = true;
            return {};
        }
        observe_access(proof, failure);
        if (success && proof != RemoteAccess::None && !request.has_range()) check = {};

        if (request.kind == RequestKind::Maintenance && !policy.verification) {
            maintained = true;
            maintained_ms = now;
        }
        if (!Operation::retains_job(request.action, request.kind)) return {};

        // An explicitly requested import keeps its own scope and can retry
        // even with automatic history disabled. Shares retry through history.
        auto *job = policy.job();
        RetryPlan plan{};
        if (!success && (job || (automatic && request.action == Action::Sync))) {
            auto &attempts = job ? job->attempt : transfer.attempts;
            plan = RetryPlan::decide(failure, attempts, policy.server_wait(revision, now), recheck_ms);
            if (job) {
                job->config_revision = revision;
                job->mount = request.mount;
                job->action = request.action;
                job->recent = request.history.first != 0;
                job->deferred = failure.kind == FailureKind::TlsMemory;
                job->delay_source = plan.source;
                job->delay(now, plan.delay_ms);
            }
        }
        if (!automatic || access.denied() || request.action != Action::Sync ||
            request.has_range()) return plan;
        if (!success && !job && plan.delay_ms) transfer.start(plan, now);
        else transfer = {};

        // Full sync also recovers the post-therapy and supplement journals.
        // Leave those intact, but do not replay them through another scope.
        stopped = !success && failure.kind == FailureKind::Terminal && !new_inputs;
        if (stopped) {
            pending = retry_supplement = false;
        } else if (supplement) {
            if (policy.supplement && request.window == policy.supplement())
                retry_supplement = plan.delay_ms != 0;
        } else {
            if (post || plan.delay_ms) pending = true;
            if (!post && success) retry_supplement = false;
        }
        return plan;
    }
};

// The worker owns these deadlines, independent of how often the board
// wakes it or how many destinations are enabled.
struct Coordinator {
    History history{};
    uint32_t today = 0;
    uint32_t mount = 0;
    uint32_t startup_until = 0;
    uint32_t idle_since = 0;
    bool idle = false;

    template<class Destinations>
    void interrupt_maintenance(const Destinations &destinations) {
        for (const auto &engine : destinations)
            if (auto *work = engine.published.runtime()) work->backfill.maintenance_idle = false;
    }

    void start(uint32_t now) {
        startup_until = now + TaskCoordination::ReportWaitMs;
        if (!startup_until) startup_until = 1;
    }

    bool foreground_busy(const TaskCoordination::Activity &activity, uint32_t now,
                         uint32_t *wait_ms = nullptr) const {
        const auto &reports = activity.reports;
        if (activity.foreground(false) || reports.reading) return true;
        uint32_t delay = reports.quiet_ms;
        if (reports.foreground_pending) {
            // Startup has one deadline. Later requests inherit the age of
            // the job they joined, even across SD and network handoffs.
            const auto left = startup_until ? int32_t(startup_until - now) :
                int32_t(TaskCoordination::ReportWaitMs) -
                    int32_t(std::min(reports.pending_age_ms, TaskCoordination::ReportWaitMs));
            if (left > 0) delay = std::max(delay, uint32_t(left));
        }
        if (delay && wait_ms) *wait_ms = std::min(*wait_ms, delay);
        return delay != 0;
    }

    InventoryPlan inventory_plan(const TaskCoordination::Conditions &state, Grant waiting,
                                 bool startup, bool catalog_deferred, uint32_t now, uint32_t &wait_ms) const {
        const bool deferred = waiting == Grant::Network || state.tasks.background_paused() || startup ||
            foreground_busy(state.tasks, now, &wait_ms);
        return {waiting == Grant::None && state.local && state.mounted, !catalog_deferred, deferred};
    }

    // A queued report with no reader must not extend the recording's
    // deadline. Keep real readers and recording ahead of it.
    const char *start_blocked(const Request &request, TaskCoordination::Conditions state,
                              uint32_t now, uint32_t *wait_ms = nullptr) const {
        auto &reports = state.tasks.reports;
        if (request.kind == RequestKind::PostTherapy) {
            const uint32_t elapsed = now - request.queued_ms;
            if (reports.reading) return "foreground";
            if (reports.foreground_pending && elapsed < TaskCoordination::ReportSettleMs) {
                if (wait_ms) *wait_ms = std::min(*wait_ms, TaskCoordination::ReportSettleMs - elapsed);
                return "foreground";
            }
            if (reports.quiet_ms) {
                if (wait_ms) *wait_ms = std::min(*wait_ms, reports.quiet_ms);
                return "foreground";
            }
            reports.foreground_pending = false;
        }
        return start_blocked(request.priority, state, now, wait_ms, request.network_only,
                             request.kind == RequestKind::Startup);
    }

    // A receipt download can defer a new pass. Once a transfer has started,
    // SdStorage holds its next grant until the protected file closes. Keep
    // the network operation and the cursor across that wait.
    const char *resume_blocked(const Request &request, TaskCoordination::Conditions state,
                               uint32_t now, uint32_t *wait_ms = nullptr) const {
        state.readers = false;
        return start_blocked(request, state, now, wait_ms);
    }

    // Test a new operation before it consumes a retry or replaces a peer.
    bool can_start(const Operation &rule, const Schedule &schedule, uint32_t revision,
                   const TaskCoordination::Conditions &state, uint32_t now, uint32_t *wait_ms = nullptr) const {
        return schedule.server_ready(revision, now, wait_ms) &&
            !start_blocked(rule.priority, state, now, wait_ms, rule.network_only,
                           rule.reason == RequestKind::Startup);
    }

    // Check at selection and again when the SD owner answers. An explicit
    // request can share the card with report readers. Passive work gives
    // way to OTA, whereas a ready command or retry can interrupt a check.
    const char *start_blocked(Priority priority, const TaskCoordination::Conditions &state,
                              uint32_t now, uint32_t *wait_ms = nullptr, bool network_only = false,
                              bool startup_check = false) const {
        if (const auto *reason = state.blocked(true, network_only)) return reason;
        if (priority == Priority::Interactive) return nullptr;
        constexpr uint32_t settle_ms = 15000;
        const uint32_t delay = startup_check ? state.tasks.clock_wait_ms(now) :
            state.online_ms < settle_ms ? settle_ms - state.online_ms : 0;
        if (delay) {
            if (wait_ms) *wait_ms = std::min(*wait_ms, delay);
            return startup_check ? "queued" : "network";
        }
        if (foreground_busy(state.tasks, now, wait_ms)) return "foreground";
        if (priority == Priority::Urgent) return nullptr;
        if (state.tasks.updating) return "firmware";
        if (priority != Priority::Maintenance && priority != Priority::Idle) return nullptr;
        if (!network_only && state.readers) return "sd_reader_wait";
        const auto &reports = state.tasks.reports;
        if (priority == Priority::Maintenance && (reports.background || reports.recent_request))
            return "storage_busy";
        return nullptr;
    }

    // A report can publish Ready between GC turns. Wait for actual work
    // up to the original deadline, even when a foreground job stalls.
    bool defer_inventory(const TaskCoordination::ReportActivity &reports,
                         uint32_t now, uint32_t &wait_ms) {
        if (!startup_until) return false;
        const auto remaining = int32_t(startup_until - now);
        if (remaining <= 0) {
            if (!reports.foreground_pending) startup_until = 0;
            return false;
        }
        if (!reports.background && !reports.foreground_pending) return false;
        idle = false;
        wait_ms = std::min(wait_ms, uint32_t(remaining));
        return true;
    }

    template<class Destinations>
    bool has_backfill(const Destinations &destinations, uint32_t now) const {
        for (const auto &engine : destinations) {
            if (!engine.published.runtime()) continue;
            const auto &work = engine.work().backfill;
            // Count quiet time while a transfer is backing off.
            if (work.pending && !work.counting() &&
                !work.hold(engine.schedule, RequestKind::IdleBackfill, work.revision, now).needs_change())
                return true;
        }
        return false;
    }

    bool quiet(bool recent_reader, uint32_t now, uint32_t &wait_ms) {
        if (!idle || recent_reader) idle_since = now;
        idle = true;
        const uint32_t elapsed = now - idle_since;
        if (elapsed >= RecordingQuietMs) return true;
        wait_ms = std::min(wait_ms, RecordingQuietMs - elapsed);
        return false;
    }
};

}  // namespace ExportSync

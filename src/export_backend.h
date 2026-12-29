#pragma once

#include <Arduino.h>
#include <array>
#include <atomic>
#include <memory>
#include <type_traits>

#include "app_config.h"
#include "background_operation_control.h"
#include "export_log.h"
#include "export_progress.h"
#include "export_schedule.h"
#include "job_progress_watch.h"
#include "sd_storage.h"

namespace ExportSync::Worker {

using aircannect::BackgroundOperationControl;
using aircannect::BackgroundOperationTimeoutPolicy;

constexpr uint32_t OPERATION_IDLE_TIMEOUT_MS = 60000;

struct ExportProgress {
    aircannect::JobProgressWatch watch;
    uint32_t generation = 0, config_revision = 0, queued_ms = 0;
    Engine engine = Engine::Count;
    Action action = Action::Sync;
    char from_day[9] = {}, to_day[9] = {};
    const char *phase = "admission";
    const char *reason = "queued";
    bool active = false;
    bool queued = false;
    bool network_only = false;
};

struct RunContext {
    uint32_t generation;
    BackgroundOperationControl operation;
    bool network_only;
    RemoteAccess attempted = RemoteAccess::None, confirmed = RemoteAccess::None;
    FailureKind failure = FailureKind::Unclassified;
    uint32_t recheck_ms = 0;
    uint32_t config_revision;
    Config::Section section;
    // Reservation expiry cannot undo cancellation already observed by I/O.
    bool storage_yielded;
    ExportProgress *progress;
    uint64_t progress_step;
    TransferProgress *transfer_progress;
    const Request *request;
    bool off_card;
    bool awaiting_sd = false, reply_ready = false;
    bool receipt_reserved = false;
    uint32_t mount, released_at;
    uint32_t network_generation = 0;
    uint64_t epoch, network_us;
    bool trace_sd;
    SdStorage::Session::YieldReason yield_reason;
    const char *sd_phase, *yield_phase;
    LocalBudget budget{};
    History history;
    uint32_t selection_revision = 0;
    uint32_t source_revision = 0, session_files_revision = 0;
    bool selecting = false, shared_catalog = false;

    Step storage_error(char *out, size_t capacity, const char *code, const char *path = nullptr) {
        failure = FailureKind::Storage;
        snprintf(out, capacity, "%s%s%s", code, path ? ":" : "", path ? path : "");
        return Step::Failed;
    }

    // Later lookups must not discard evidence of a verified upload.
    void confirm(RemoteAccess proof) {
        if (proof > confirmed) confirmed = proof;
    }

    bool selection_changed() const {
        return selecting && selection_revision != Config::selection_revision(section);
    }

    void release_receipt() {
        if (!receipt_reserved) return;
        TaskCoordination::runtime.release_receipt();
        receipt_reserved = false;
    }
};

enum class RunResult : uint8_t { Finished, Next, Yielded };

struct TransferSteps {
    virtual ~TransferSteps() = default;
    virtual Step step() = 0;
    // A peer may take over only between complete operations. Forced
    // suspension and cancellation do not consult this checkpoint.
    virtual bool durable_state_pending() const { return false; }
    virtual bool between_operations() const { return false; }
    bool can_yield_to_peer() const { return !durable_state_pending() && between_operations(); }
    // A suspended job can give its working set to another client.
    // A routine SD handoff continues the same local operation.
    virtual bool pause(bool suspended) = 0;
    // A routine wait for the service may retain the order of the next
    // group. Preemption drops even that reconstructible selection.
    virtual void release_buffers(bool = false) {}
    // Variable file lists that cannot yet be reconstructed from receipts.
    virtual size_t retained_file_bytes() const { return 0; }
    virtual void release_transport() {}
    virtual void log_partial(uint32_t, bool) const {}
    uint32_t wait_ms = 0;
    bool wait_for_count = false;
    bool deferred() const { return wait_ms || wait_for_count; }
    virtual const char *wait_reason() const { return "deferred"; }
    virtual bool finish(bool success) = 0;

    static void *operator new(size_t size, const std::nothrow_t &) noexcept;
    static void operator delete(void *ptr) noexcept;
};

struct ConnectionCheck : TransferSteps {
    RunContext &run;
    char error[96]{};
    const AirBridgeConfig *draft = nullptr;
    uint32_t team_id = 0;

    explicit ConnectionCheck(RunContext &context) : run(context) {}
    bool pause(bool) final { return false; }
    bool finish(bool success) final { return success; }
};

// One stable address per destination. Protocol callbacks can retain the
// context across turns, but the SD observer is installed only while running.
struct TransferSlot {
    Request request{};
    TestSettings test;
    RunContext context{};
    std::unique_ptr<TransferSteps> cursor;
    uint32_t started = 0, preparation = 0, paused_at = 0;
    uint64_t epoch = 0;
};

// These fields have a single writer on the export worker. Selection and
// server deadlines survive a cooperative pause without keeping a client.
struct ProfileRuntime {
    portMUX_TYPE &mux;
    IdleBackfill backfill{};
    struct Supplement {
        SourceWindow observed{};
        uint32_t pending = 0, generation = 0, selection = 0, deadline = 0;
        bool sent = false, counted = false;

        bool matches(uint32_t revision, const SourceWindow &window) const {
            return selection == revision && observed == window;
        }
        bool expired() const { return deadline && time(nullptr) >= deadline; }
    } supplement;
    // Keep diagnostics across a scheduled retry, never the SD context.
    struct Diagnostics {
        ExportProgress progress;
        Activity activity{};
    };
    std::unique_ptr<Diagnostics> diagnostics;
    bool enabled = false;

    bool begin_diagnostics() {
        if (diagnostics) return true;
        std::unique_ptr<Diagnostics> next(new (std::nothrow) Diagnostics{});
        if (!next) return false;
        portENTER_CRITICAL(&mux);
        diagnostics.swap(next);
        portEXIT_CRITICAL(&mux);
        return true;
    }

    void end_diagnostics() {
        if (!diagnostics) return;
        std::unique_ptr<Diagnostics> old;
        portENTER_CRITICAL(&mux);
        diagnostics.swap(old);
        portEXIT_CRITICAL(&mux);
    }
};

struct Registration {
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    std::unique_ptr<CheckStatus> checked;
    std::unique_ptr<TestStatus> test;
    uint32_t revision = 0;
    std::atomic<bool> allocation_failed{false};

    // Config::Guard serializes the first submission. Keep just the latest
    // result for reconnects, independently of opening or retiring the profile.
    bool reserve_test() {
        if (test) return true;
        std::unique_ptr<TestStatus> result(new (std::nothrow) TestStatus{});
        if (!result) return false;
        portENTER_CRITICAL(&mux);
        test.swap(result);
        portEXIT_CRITICAL(&mux);
        return true;
    }
};

// Bind all publication fields and their lock as one unit. Profile data
// is owned by the worker. Other tasks may copy it only under this stable
// lock. Config::Guard serializes activation with command producers.
template<class State>
struct ProfileOwner : Registration {
    std::atomic<State *> data{nullptr};

    ~ProfileOwner() { delete data.load(std::memory_order_relaxed); }

    State *operator->() const { return data.load(std::memory_order_acquire); }
    State &operator*() const { return *operator->(); }

    bool open(bool enabled) {
        const bool retain_check = !enabled;
        if (data && bool(checked) == retain_check) return true;
        std::unique_ptr<State> next;
        std::unique_ptr<CheckStatus> result;
        if (!data) {
            next.reset(new (std::nothrow) State{mux});
            if (!next) return false;
        }
        // A disabled manual check must outlive the temporary account.
        if (retain_check && !checked) {
            result.reset(new (std::nothrow) CheckStatus{});
            if (!result) return false;
        }
        portENTER_CRITICAL(&mux);
        if (next) data.store(next.release(), std::memory_order_release);
        if (result || enabled) checked.swap(result);
        portEXIT_CRITICAL(&mux);
        return true;
    }

    bool close(uint32_t revision) {
        std::unique_ptr<CheckStatus> stale;
        portENTER_CRITICAL(&mux);
        auto *retired = data.exchange(nullptr);
        if (checked) {
            if (retired) *checked = retired->status.check;
            if (checked->config_revision != revision || checked->state == CheckState::NotRun)
                stale = std::move(checked);
        }
        portEXIT_CRITICAL(&mux);
        const bool changed = retired || stale;
        delete retired;
        return changed;
    }
};

struct EndpointStatus {
    using Field = String AirBridgeConfig::*;
    using Address = String (*)(const AirBridgeConfig &);
    Registration &owner;
    bool (*open)(bool enabled);
    bool (*close)(uint32_t revision);
    RunFields *(*get)();
    void (*copy)(Status &out, ImportStatus *imports);
    void (*bind_results)(uint32_t revision);
    ProfileRuntime *(*runtime)();
    ImportStatus *(*imports)();
    Address endpoint;
    Field team, device;
    ImportFields import_fields{};

    constexpr bool valid() const {
        return open && close && get && copy && bind_results && runtime &&
            bool(team) == bool(device) && (imports || !import_fields.needs_imports());
    }

    // Use only under owner.mux. A disabled check can finish as the
    // worker switches from the live profile to its retained result.
    CheckStatus *check() const {
        auto *live = get();
        return live ? &live->check : owner.checked.get();
    }

    template<auto &owner>
    static constexpr EndpointStatus bind(Address address = nullptr,
                                         Field team_id = nullptr, Field device_id = nullptr) {
        EndpointStatus fields{
            owner, [](bool enabled) { return owner.open(enabled); },
            [](uint32_t revision) { return owner.close(revision); },
            []() -> RunFields * { return owner.data ? &owner->status : nullptr; },
            [](Status &out, ImportStatus *imports) {
                auto &state = *owner;
                static_cast<RunFields &>(out) = state.status;
                static_cast<decltype(state.status.last_run) &>(out.last_run) = state.status.last_run;
                if (state.diagnostics) out.activity = state.diagnostics->activity;
                if constexpr (std::is_base_of_v<ImportStatus, decltype(state.status)>)
                    if (imports) *imports = state.status;
            },
            [](uint32_t revision) {
                if (!owner->status.bind_results(revision)) return;
                if constexpr (std::is_base_of_v<ImportStatus, decltype(owner->status)>)
                    static_cast<ImportStatus &>(owner->status) = {};
            },
            []() -> ProfileRuntime * { return owner.data; }, nullptr, address, team_id, device_id};
        if constexpr (std::is_base_of_v<ImportStatus, decltype(owner->status)>)
            fields.imports = []() -> ImportStatus * { return &owner->status; };
        return fields;
    }
};

struct EngineAdapter {
    Engine id;
    Config::Section section;
    Operations operations;
    bool AirBridgeConfig::*enabled;
    bool AirBridgeConfig::*automatic;
    bool (*configured)(const AirBridgeConfig &);
    EndpointStatus published;
    ConnectionCheck *(*check_connection)(RunContext &);
    // Only the protocol knows whether a draft still targets the saved server.
    EndpointStatus::Field (*test_secret)(const AirBridgeConfig &saved, const AirBridgeConfig &draft);
    RunResult (*run)(TransferSlot &);
    Schedule schedule;
    // Use the remaining allowance. Next needs another turn immediately,
    // Paused waits for an owner wake. Keep the cursor until completion.
    Step (*inventory)(const EngineAdapter &, LocalBudget &) = nullptr;
    // Independent inventories supply their own freshness test.
    bool (*inventory_current)(const Backlog &) = nullptr;
    // Independent owners drop any suspended media state synchronously.
    // Called on the worker with no SD grant. Must be idempotent.
    void (*release_inventory)() = nullptr;
    // Independent memory sources keep their cursor and revision across
    // card handoffs. They cannot register operations that access SD.
    bool card_inventory = true;

    ProfileRuntime &work() const { return *published.runtime(); }

    void publish_retry() const;
    void set_state(State state, const char *error = nullptr, const Request *pending = nullptr) const;

    struct Settings {
        uint32_t revision;
        bool enabled, automatic, configured;

        bool scheduled() const { return enabled && automatic && configured; }
    };

    Settings settings() const {
        Config::Guard guard;
        const auto &cfg = Config::get();
        return {Config::revision(section), cfg.*enabled, cfg.*automatic, configured(cfg)};
    }

    bool receives_recordings() const {
        return schedule.post == PostScope::Session || schedule.post == PostScope::SessionAndStr ||
            schedule.post == PostScope::Day;
    }

    bool accepts_post(const EdfCatalog::Entry *entry) const {
        if (!entry) return schedule.post == PostScope::Therapy && settings().scheduled();
        if (!receives_recordings() || (!entry->file_prefix[0] && schedule.post != PostScope::SessionAndStr))
            return false;
        return settings().scheduled();
    }

    constexpr bool supports(Action action, RequestKind kind = RequestKind::Manual) const {
        return operations.find(action, kind) != nullptr;
    }

    constexpr bool network_only(Action action, RequestKind kind = RequestKind::Manual) const {
        const auto *rule = operations.find(action, kind);
        return rule && rule->network_only;
    }

    constexpr bool valid() const {
        // Both checks and transfers classify failures, even without automatic retries.
        if (!operations.count || !operations.rules || !schedule.classify) return false;
        if (!card_inventory && (!inventory_current || schedule.verification)) return false;
        if (schedule.verification && !operations.maintenance()) return false;
        if (supports(Action::Sync, RequestKind::PostTherapy) != (schedule.post != PostScope::None) ||
            supports(Action::Sync, RequestKind::Supplement) != bool(schedule.supplement))
            return false;
        bool check = false, transfer = false, retry = false;
        for (size_t i = 0; i < operations.count; ++i) {
            const auto &rule = operations.rules[i];
            if (!rule.valid() || operations.find(rule.action, rule.reason) != &rule) return false;
            if (!card_inventory && !rule.network_only) return false;
            if (rule.reason == RequestKind::PostTherapy &&
                rule.network_only != (schedule.post == PostScope::Therapy)) return false;
            if (rule.reason == RequestKind::Maintenance && operations.maintenance() != &rule) return false;
            if (schedule.retry && Operation::retains_job(rule.action, rule.reason)) {
                if (!operations.has_retry_pair(rule) || (rule.accepts_range && !schedule.retry->prepare))
                    return false;
            }
            retry |= rule.reason == RequestKind::Retry;
            check |= rule.action == Action::Check;
            transfer |= rule.action != Action::Check;
        }
        return enabled && automatic && configured && check == bool(check_connection) &&
            (!transfer || run) && published.valid() &&
            retry == bool(schedule.retry) && (!retry || (schedule.retry->job && schedule.retry->reset));
    }
};

extern const std::array<EngineAdapter, size_t(Engine::Count)> engines;
inline const EngineAdapter *engine_adapter(Engine id) {
    return id < Engine::Count ? &engines[size_t(id)] : nullptr;
}

// Only the export worker calls backend operations. A request never owns
// the storage session past its turn.
extern SdStorage::Session storage;

void note_export_progress(ExportProgress &progress, const char *phase,
                          const char *reason, bool paused = false,
                          const aircannect::JobProgressPoint *point = nullptr,
                          const char *file = nullptr);
void check_export_progress(RunContext &run, const char *wait_reason = nullptr,
                           const SdStorage::IoEvent *io_event = nullptr);
void advance_export(RunContext &run, uint64_t units, const char *phase,
                     const char *file = nullptr);
bool begin_catalog_transfer(const EngineAdapter &engine, RunContext &run,
                            EdfCatalog::Status &catalog, uint32_t idle_ms);
void publish_change();
// Wake the worker with TaskCoordination::changed() on source changes.
// Advance files_revision for new primary inputs, even at unchanged counts.
// Include supplement_files in total.files. Only a new source window or
// a due deadline rearms those files after a successful transfer.
void publish_inventory(const EngineAdapter &engine, Backlog &total,
                       uint32_t supplement_files = 0, uint32_t deadline = 0);
void copy_text(char *dst, size_t capacity, const char *src);
// The caller holds Config::Guard until all fields have been copied.
template<class Profile, class Target>
bool profile_current(const Profile &profile, Target &out, uint32_t revision,
                     char *error, size_t capacity, bool require_enabled) {
    if (revision != Config::revision(profile.section)) {
        copy_text(error, capacity, "configuration_changed");
        return false;
    }
    out.destination = profile.id;
    return !require_enabled || Config::get().*profile.enabled;
}

bool request_aborted(const Request &request);
bool run_aborted(void *context);
bool run_interrupted(const RunContext &run);
bool export_storage_access(void *context, bool acquire);

}  // namespace ExportSync::Worker

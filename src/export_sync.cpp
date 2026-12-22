#include "export_sync.h"
#include "work_progress.h"
#include "edf_report.h"

#include "board.h"
#include <string.h>
#include <strings.h>

#if AB_STORAGE_HAS_SDCARD

#include "export_schedule.h"
#include "export_publication.h"

#include <algorithm>
#include <atomic>
#include <initializer_list>
#include <utility>
#include <Arduino.h>
#include <FS.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "app_config.h"
#include "background_operation_control.h"
#include "crc.h"
#include "edf_source_observations.h"
#include "export_cleanup.h"
#include "export_month.h"
#include "debug_log.h"
#include "job_progress_watch.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "sleephq_sync.h"
#include "oxi_export.h"
#include "sleephq_oximetry.h"
#include "report_oximetry.h"
#include "oxi_ble.h"
#include "storage_smb_client.h"
#include "tls_memory.h"
#include "uart_arbiter.h"
#include "airsense_state.h"
#include "air10_clock.h"
#include "wifi_setup.h"

namespace ExportSync {
static void validate_backlog(Backlog &, Config::Section);

namespace {

using aircannect::BackgroundOperationControl;
using aircannect::BackgroundOperationTimeoutPolicy;
using aircannect::StorageSmbClient;
using aircannect::StorageSmbOperationResult;
using aircannect::StorageSmbRemoteStat;

constexpr size_t UPLOAD_BUFFER_PSRAM = 16 * 1024;
constexpr size_t UPLOAD_BUFFER_FALLBACK = 4 * 1024;
constexpr uint32_t OPERATION_IDLE_TIMEOUT_MS = 60000;
constexpr uint32_t SLEEPHQ_IDLE_TIMEOUT_MS = 5 * 60 * 1000UL;
constexpr uint32_t DNS_TIMEOUT_MS = 15000;
// Upload callers stay on the stack during TLS certificate verification.
constexpr uint16_t EXPORT_TASK_STACK = 12 * 1024;
static const char *const SESSION_SUFFIXES[] = {"BRP", "PLD", "SAD", "EVE", "CSL"};
static const char *const ROOT_FILES[] = {"/Identification.tgt", "/Identification.crc", "/STR.edf"};

struct ExportProgress {
    aircannect::JobProgressWatch watch;
    uint32_t generation = 0, config_revision = 0, queued_ms = 0;
    Engine engine = Engine::Smb;
    Action action = Action::Sync;
    char from_day[9] = {}, to_day[9] = {};
    const char *phase = "admission";
    const char *reason = "queued";
    bool active = false;
    bool queued = false;
};

struct RunContext {
    uint32_t generation;
    BackgroundOperationControl operation;
    bool network_only;
    uint32_t config_revision;
    Config::Section section;
    // Reservation expiry cannot undo cancellation already observed by I/O.
    bool storage_yielded;
    ExportProgress *progress;
    uint64_t progress_step;
    const SleepHqSync::Progress *sleephq_progress;
    const Request *request;
    bool off_card;
    uint32_t mount, released_at;
    uint64_t epoch, network_us;
    bool trace_sd;
    SdStorage::Session::YieldReason yield_reason;
    const char *sd_phase, *yield_phase;
};

enum class RunResult : uint8_t { Finished, Yielded };

// Bind all publication fields and their lock as one unit. An adapter
// cannot accidentally report a failed run in another destination's slot.
struct EndpointStatus {
    Status &value;
    portMUX_TYPE *mux;
    ImportStatus *imports = nullptr;

    constexpr EndpointStatus(Status &owner, portMUX_TYPE &lock)
        : value(owner), mux(&lock) {}
    constexpr EndpointStatus(SleepHqStatus &owner, portMUX_TYPE &lock)
        : value(owner), mux(&lock), imports(&owner) {}
};

struct EngineAdapter {
    Engine id;
    Config::Section section;
    uint8_t actions;
    bool AirBridgeConfig::*enabled;
    bool AirBridgeConfig::*automatic;
    bool (*configured)(const AirBridgeConfig &);
    EndpointStatus published;
    bool (*check_connection)(RunContext &, char *, size_t);
    RunResult (*run)(const Request &);
    Schedule schedule;
    bool (*inventory)();

    void set_state(State state, const char *error = nullptr) const;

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

    bool accepts_post(const EdfCatalog::Entry &entry, uint32_t *revision = nullptr) const {
        if (!supports(Action::Sync) || schedule.post == PostScope::None ||
            (!entry.file_prefix[0] && schedule.post != PostScope::SessionAndStr)) return false;
        const auto cfg = settings();
        if (revision) *revision = cfg.revision;
        return cfg.scheduled();
    }

    constexpr bool supports(Action action) const {
        return action <= Action::Repair && (actions & (1u << unsigned(action)));
    }
};

extern const EngineAdapter engines[size_t(Engine::Count)];
static const EngineAdapter *engine_adapter(Engine id) {
    return id < Engine::Count ? &engines[size_t(id)] : nullptr;
}

struct SmbConfig {
    char endpoint[161];
    char user[aircannect::AC_STORAGE_SMB_USER_MAX];
    char password[aircannect::AC_STORAGE_SMB_PASSWORD_MAX];
};

static Status status = {true, State::Disabled};
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;
static SleepHqStatus sleephq_status = {{true, State::Disabled}, {}};
static portMUX_TYPE sleephq_status_mux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t request_queue = nullptr;
static TaskHandle_t export_task_handle = nullptr;
static SdStorage::Session storage;
static volatile uint32_t abort_generation = 1;
static uint32_t status_revision = 0;
static bool check_pending = false;
static bool backlog_refresh = true;
static bool backlog_files_changed = false;
static uint32_t backlog_catalog_generation = UINT32_MAX;
static uint32_t backlog_files_revision = UINT32_MAX;
// A receipt is scoped to a destination. Only the observed file count is
// shared. Unknown must remain zero for newly allocated and invalidated rows.
enum class Receipt : uint8_t { Unknown, Waiting, Complete, Confirming, Roots, Recording };
struct BacklogEntry {
    uint8_t recording_files;
    std::array<Receipt, size_t(Engine::Count)> destinations;

    Receipt &at(Engine id) { return destinations[size_t(id)]; }
};
static_assert(sizeof(BacklogEntry) == 1 + size_t(Engine::Count));
static BacklogEntry *backlog_entries = nullptr;
static uint32_t backlog_entry_count = 0;
static uint32_t backlog_source_revision = UINT32_MAX;
static uint32_t backlog_session_files_revision = UINT32_MAX;
static uint32_t backlog_revisions[size_t(Engine::Count)]{};
static bool roots_cached = false;
static uint32_t roots_pending = 0;
static uint32_t roots_endpoint = 0;
static uint32_t roots_catalog_generation = 0;

static ExportRetry sleephq_retry = {};
static Coordinator coordinator;

// Worker-owned diagnostics survive cooperative retries without retaining I/O.
static ExportProgress export_progress[size_t(Engine::Count)];

static void publish_activity(Engine engine, const char *phase, const char *wait,
                             const char *file = nullptr);

static void note_export_progress(ExportProgress &progress, const char *phase,
                                 const char *reason, bool paused = false,
                                 const aircannect::JobProgressPoint *point = nullptr,
                                 const char *file = nullptr) {
    if (!progress.active) return;
    progress.phase = phase;
    progress.reason = reason;
    publish_activity(progress.engine, phase, reason, file);
    auto event = point ? progress.watch.observe(millis(), *point, paused)
                       : progress.watch.check(millis(), paused);
    using Event = aircannect::JobProgressWatch::Event;
    if (event == Event::None) return;
    Log::logf(CAT_EXPORT, event == Event::Resumed ? LOG_INFO : LOG_WARN,
        "[%s] Sync %s task=%lu phase=%.20s wait=%.16s idle=%lus tries=%lu\n",
        engine_name(progress.engine), event == Event::Resumed ? "resumed" : "stalled",
        (unsigned long)progress.queued_ms,
        phase, reason, (unsigned long)(progress.watch.notice_ms() / 1000),
        (unsigned long)progress.watch.attempts());
}

static ExportProgress &begin_export_progress(const Request &request) {
    auto &progress = export_progress[size_t(request.engine)];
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
    return progress;
}

static bool select_export_request(const Request &request, const EngineAdapter &engine,
                                   Request &selected) {
    if (!engine.supports(request.action)) return false;
    selected = request;
    if (request.kind == RequestKind::PostTherapy) {
        if (request.engine != Engine::Count && request.engine != engine.id) return false;
        if (!engine.accepts_post(request.entry, &selected.config_revision)) return false;
    } else if (request.engine != engine.id) return false;
    selected.engine = engine.id;
    return coordinator.backfill[size_t(engine.id)].allows(engine.schedule, selected.kind, selected.config_revision);
}

static TaskCoordination::ExportConditions export_conditions() {
    return {AirSenseState::device_standby(), SdStorage::local_access_allowed(),
            WiFi.status() == WL_CONNECTED, SdStorage::waiting_for_readers(), SdStorage::mounted()};
}

static void check_waiting_exports(const TaskCoordination::ExportConditions &conditions) {
    const char *wait = conditions.wait();
    for (auto &progress : export_progress) {
        if (!progress.active || !progress.queued) continue;
        if (progress.config_revision != Config::revision(engine_adapter(progress.engine)->section)) {
            progress.active = false;
            continue;
        }
        note_export_progress(progress, "admission", wait ? wait : "export_queue", wait != nullptr);
    }
}

static void initialize_export_progress(const Request &request) {
    for (const auto &engine : engines) {
        Request selected;
        if (!select_export_request(request, engine, selected)) continue;
        begin_export_progress(selected).queued = true;
    }
    check_waiting_exports(export_conditions());
}

static void check_export_progress(RunContext &run, const char *wait_reason = nullptr,
                                  const SdStorage::IoEvent *io_event = nullptr) {
    auto conditions = export_conditions();
    check_waiting_exports(conditions);
    if (!run.progress) return;
    // The SD owner knows whether this particular operation is waiting on
    // a reader. A loss of Wi-Fi cannot explain a stalled local operation.
    if (io_event) conditions.readers = *io_event == SdStorage::IoEvent::WaitingForReader;
    if (io_event && *io_event == SdStorage::IoEvent::Waiting) conditions.online = true;
    const auto *reason = conditions.wait(wait_reason);
    aircannect::JobProgressPoint point;
    const auto *source = run.sleephq_progress;
    if (source) point = {run.progress_step + source->checkpoint_step, source->checkpoint_units};
    note_export_progress(*run.progress, source && source->phase ? source->phase : run.progress->phase,
        reason ? reason : run.storage_yielded ? "storage_busy" : "working",
        conditions.wait() != nullptr, source ? &point : nullptr,
        source ? source->file : nullptr);
}

static void advance_export(RunContext &run, uint64_t units, const char *phase,
                            const char *file = nullptr) {
    if (!run.progress) return;
    const aircannect::JobProgressPoint point{run.progress_step, units};
    note_export_progress(*run.progress, phase, "working", false, &point, file);
}

static void publish_change() {
    __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
}

static void set_check(Engine id, uint32_t generation, CheckState state, uint32_t revision,
                      const char *error = "") {
    const auto &engine = *engine_adapter(id);
    portMUX_TYPE *mux = engine.published.mux;
    CheckStatus &check = engine.published.value.check;
    portENTER_CRITICAL(mux);
    if (generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
        portEXIT_CRITICAL(mux);
        return;
    }
    check.state = state;
    check.config_revision = revision;
    snprintf(check.error, sizeof(check.error), "%s", error);
    portEXIT_CRITICAL(mux);
    publish_change();
}

static bool generation_aborted(uint32_t generation) {
    return generation !=
               __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE) ||
           AirSenseState::rop() == 1;
}

static bool request_aborted(const Request &request) {
    if (generation_aborted(request.generation)) return true;
    if (request.kind == RequestKind::PostTherapy && request.engine == Engine::Count) {
        for (const auto &engine : engines) {
            if (engine.accepts_post(request.entry)) return false;
        }
        return true;
    }
    const auto *engine = engine_adapter(request.engine);
    return !engine || Config::revision(engine->section) != request.config_revision;
}

static void invalidate_backlog_entry(uint32_t index, Engine id) {
    if (index < backlog_entry_count) backlog_entries[index].at(id) = Receipt::Unknown;
    request_backlog_refresh();
}

static void copy_text(char *dst, size_t capacity, const char *src) {
    if (!dst || !capacity) return;
    if (!src) src = "";
    strncpy(dst, src, capacity - 1);
    dst[capacity - 1] = 0;
}

static void publish_activity(Engine engine, const char *phase, const char *wait,
                             const char *file) {
    const auto &adapter = *engine_adapter(engine);
    auto &activity = adapter.published.value.activity;
    auto *mux = adapter.published.mux;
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

void EngineAdapter::set_state(State state, const char *error) const {
    auto &out = published.value;
    portENTER_CRITICAL(published.mux);
    __atomic_store_n(&out.state, state, __ATOMIC_RELEASE);
    if (state == State::Pending) out.activity = {};
    if (error) copy_text(out.last_error, sizeof(out.last_error), error);
    else if (state != State::Error) out.last_error[0] = 0;
    portEXIT_CRITICAL(published.mux);
    publish_change();
}

static void settle_request(const Request &request) {
    for (const auto &engine : engines) {
        if (request.engine != Engine::Count && request.engine != engine.id) continue;
        auto &progress = export_progress[size_t(engine.id)];
        if (progress.queued && progress.queued_ms == request.queued_ms &&
            progress.generation == request.generation) {
            progress.queued = false;
            progress.active = false;
        }
        portENTER_CRITICAL(engine.published.mux);
        if (engine.published.value.state == State::Pending) engine.published.value.state = State::Idle;
        portEXIT_CRITICAL(engine.published.mux);
    }
    publish_change();
}

static void publish_sleephq_progress(
    void *context, const SleepHqSync::Progress &progress) {
    portENTER_CRITICAL(&sleephq_status_mux);
    sleephq_status.files_seen = progress.files_seen;
    sleephq_status.files_uploaded = progress.files_uploaded;
    sleephq_status.files_skipped = progress.files_skipped;
    sleephq_status.files_attached = progress.files_attached;
    sleephq_status.bytes_uploaded = progress.bytes_uploaded;
    sleephq_status.import_id = progress.import_id;
    copy_text(sleephq_status.current_day,
              sizeof(sleephq_status.current_day), progress.current_day);
    copy_text(sleephq_status.import_status,
              sizeof(sleephq_status.import_status), progress.import_status);
    portEXIT_CRITICAL(&sleephq_status_mux);
    publish_change();
    auto *run = static_cast<RunContext *>(context);
    if (run && run->progress) {
        run->progress->phase = progress.phase ? progress.phase : "inventory";
        check_export_progress(*run);
    }
}

static bool run_interrupted(const RunContext &run) {
    if (run.storage_yielded || generation_aborted(run.generation) ||
        Config::revision(run.section) != run.config_revision) return true;
    if (run.network_only) return !AirSenseState::device_standby();
    if (!run.off_card) return !storage.valid();
    return !AirSenseState::device_standby() || !SdStorage::local_access_allowed() ||
           !SdStorage::mounted() || run.mount != SdStorage::mount_revision() ||
           run.epoch != SdStorage::card_epoch();
}

static bool run_aborted(void *context) {
    RunContext *run = static_cast<RunContext *>(context);
    if (!run) return true;
    const bool network_request = run->sleephq_progress && run->sleephq_progress->network_request;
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

static bool resume_export_storage(const Request *request, RunContext &run) {
    const auto cancelled = [&] {
        if (request) return request_aborted(*request);
        return TaskCoordination::runtime.activity().background_paused() || uxQueueMessagesWaiting(request_queue) || generation_aborted(run.generation) ||
               Config::revision(run.section) != run.config_revision || !AirSenseState::device_standby();
    };
    if (!run.off_card) {
        if (!run.storage_yielded || cancelled()) return false;
        run.mount = SdStorage::mount_revision();
        run.epoch = SdStorage::card_epoch();
        if (!storage.valid()) return false;
        storage.end();
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Sync paused for storage\n", request ? engine_name(request->engine) : "backlog");
    }
    while (!cancelled() && SdStorage::local_access_allowed()) {
        // Even a lost connection can leave a response to journal locally.
        const bool ready = (run.off_card || (!TaskCoordination::runtime.activity().foreground(false) &&
                           (!request || WiFi.status() == WL_CONNECTED))) && AirSenseState::device_standby();
        if (run.off_card && (!ready || !SdStorage::mounted() ||
            run.mount != SdStorage::mount_revision() || run.epoch != SdStorage::card_epoch())) break;
        if (!ready) storage.end();
        check_export_progress(run);
        if (ready && storage.begin()) {
            if (run.mount != SdStorage::mount_revision() || run.epoch != SdStorage::card_epoch()) {
                storage.end();
                return false;
            }
            if (!run.off_card) run.storage_yielded = false;
            // Admission waiting is not a network operation's idle timeout.
            run.operation.note_progress(millis());
            check_export_progress(run);
            return true;
        }
        wait_for_work();
    }
    return false;
}

// Called only on the export worker. A network wait owns neither an SD
// session nor a place in its FIFO. Each source read takes a fresh turn.
static bool export_storage_access(void *context, bool acquire) {
    auto &run = *static_cast<RunContext *>(context);
    if (run.network_only) return true;
    if (!acquire) {
        run.mount = SdStorage::mount_revision();
        run.epoch = SdStorage::card_epoch();
        if (!storage.valid()) return false;
        storage.end();
        run.off_card = true;
        if (run.trace_sd) run.released_at = micros();
        return true;
    }
    if (!run.off_card) return false;
    if (run.trace_sd) run.network_us += uint32_t(micros() - run.released_at);
    const bool ready = resume_export_storage(run.request, run);
    run.off_card = false;
    if (!ready) storage.end();
    return ready;
}

struct SmbRequestScope {
    RunContext &run;
    explicit SmbRequestScope(RunContext &context) : run(context) {
        export_storage_access(&run, false);
    }
    ~SmbRequestScope() { export_storage_access(&run, true); }
};

struct SmbSource {
    const char *path;
    bool root;
    SdStorage::FileScope scope = SdStorage::FileScope::Export;
    uint64_t size = 0, offset = 0;
    uint32_t files = SdStorage::files_revision(scope), catalog = EdfCatalog::revision();
    SdStorage::Session token = storage;

    bool checkpoint(RunContext &run, SdStorage::Reader *input, bool &changed,
                    char *error, size_t error_size) {
        changed = false;
        if (run_aborted(&run)) {
            if (input) input->close();
            if (!resume_export_storage(run.request, run)) {
                copy_text(error, error_size, "preempted");
                return false;
            }
        }
        changed = files != SdStorage::files_revision(scope) ||
            (root && catalog != EdfCatalog::revision());
        token = storage;
        if (!changed && input && !*input) {
            if (!input->open(storage, path)) {
                copy_text(error, error_size, "source_changed");
                return false;
            }
            changed = input->size() != size;
            if (changed) input->close();
            else if (offset && !input->seek(offset)) {
                copy_text(error, error_size, "source_changed");
                return false;
            }
        }
        return true;
    }
};

static bool wait_resolve(StorageSmbClient &client, RunContext &run,
                         char *error, size_t error_size) {
    advance_export(run, 0, "resolve");
    SmbRequestScope request_scope(run);
    const uint32_t started = millis();
    while (true) {
        const auto stop = run.operation.stop_reason(millis());
        if (stop != aircannect::BackgroundOperationStop::None) {
            copy_text(error, error_size, aircannect::background_operation_stop_error(stop));
            return false;
        }
        const StorageSmbOperationResult result =
            client.resolve_host(error, error_size);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        if (static_cast<uint32_t>(millis() - started) >= DNS_TIMEOUT_MS) {
            copy_text(error, error_size, "dns_timeout");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_connect(StorageSmbClient &client, RunContext &run,
                         char *error, size_t error_size) {
    advance_export(run, 0, "connect");
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result =
            client.step_connect(error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_ensure_directory(StorageSmbClient &client,
                                  const char *path, RunContext &run,
                                  char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    if (!path || !path[0]) return true;
    while (true) {
        const StorageSmbOperationResult result = client.step_ensure_directory(
            path, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_stat(StorageSmbClient &client, const char *path,
                      StorageSmbRemoteStat &stat, RunContext &run,
                      char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result =
            client.step_stat(path, stat, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_open(StorageSmbClient &client, const char *path,
                      RunContext &run, char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result = client.step_open_writer(
            path, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_write(StorageSmbClient &client, const uint8_t *data,
                       size_t size, RunContext &run,
                       char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        size_t written = 0;
        const StorageSmbOperationResult result = client.step_write(
            data, size, written, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready)
            return written == size;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_close(StorageSmbClient &client, RunContext &run,
                       char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result = client.step_close_writer(
            error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void disconnect(StorageSmbClient &client, RunContext &run) {
    // Cleanup may be interrupted too, but cannot change the transfer's outcome.
    SmbRequestScope request_scope(run);
    RunContext cleanup = run;
    cleanup.operation.ctx = &cleanup;
    for (uint16_t i = 0; i < 200; i++) {
        const StorageSmbOperationResult result =
            client.step_disconnect(&cleanup.operation);
        if (result != StorageSmbOperationResult::Waiting) return;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    client.abort_connection();
}

static void note_seen() {
    portENTER_CRITICAL(&status_mux);
    status.files_seen++;
    portEXIT_CRITICAL(&status_mux);
    publish_change();
}

static void note_skipped() {
    portENTER_CRITICAL(&status_mux);
    status.files_skipped++;
    portEXIT_CRITICAL(&status_mux);
    publish_change();
}

static void note_uploaded(uint64_t bytes) {
    portENTER_CRITICAL(&status_mux);
    status.files_uploaded++;
    status.bytes_uploaded += bytes;
    portEXIT_CRITICAL(&status_mux);
    publish_change();
}

static uint32_t endpoint_hash(const SmbConfig &config) {
    uint32_t crc = crc32_ieee_initial();
    crc = crc32_ieee_update(crc,
        reinterpret_cast<const uint8_t *>(config.endpoint),
        strlen(config.endpoint));
    const uint8_t newline = '\n';
    crc = crc32_ieee_update(crc, &newline, 1);
    crc = crc32_ieee_update(crc,
        reinterpret_cast<const uint8_t *>(config.user), strlen(config.user));
    return crc32_ieee_finish(crc);
}

static bool state_marker_path(const SmbConfig &config,
                              const char *name,
                              char *directory, size_t directory_size,
                              char *path, size_t path_size) {
    const uint32_t hash = endpoint_hash(config);
    const int dir_len = snprintf(directory, directory_size,
                                 "/airbridge/smb_%08lx",
                                 static_cast<unsigned long>(hash));
    const int path_len = snprintf(path, path_size, "%s/%s.done",
                                  directory, name);
    return dir_len > 0 && static_cast<size_t>(dir_len) < directory_size &&
           path_len > 0 && static_cast<size_t>(path_len) < path_size;
}

static bool write_smb_marker(const char *, const char *path,
                             const uint8_t *marker, size_t marker_size) {
    return ExportRecords::write(storage, path, marker, marker_size);
}

static bool write_state_marker(const SmbConfig &config,
                               const EdfCatalog::Entry &entry) {
    char directory[48];
    char path[80];
    if (!state_marker_path(config, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return false;
    uint8_t marker[12] = {'A', 'B', 'S', 'M', 1, entry.flags, 0, 0};
    SdStorage::put_le32(marker + 8, entry.finalized_epoch);
    return write_smb_marker(directory, path, marker, sizeof(marker));
}

static bool state_marker_exists(const SmbConfig &config,
                                const EdfCatalog::Entry &entry,
                                ExportRecords::SessionReceipts *receipts = nullptr) {
    char directory[48];
    char path[80];
    if (!state_marker_path(config, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return false;
    uint8_t marker[12]; size_t size = 0;
    const auto result = receipts ? receipts->find(storage, path, marker, sizeof(marker), size)
                                 : ExportRecords::read(storage, path, marker, sizeof(marker), size);
    const bool valid = result == ExportRecords::State::Ready &&
        size == sizeof(marker) &&
        memcmp(marker, "ABSM", 4) == 0 && marker[4] == 1 &&
        marker[5] == entry.flags &&
        (static_cast<uint32_t>(marker[8]) |
         static_cast<uint32_t>(marker[9]) << 8 |
         static_cast<uint32_t>(marker[10]) << 16 |
         static_cast<uint32_t>(marker[11]) << 24) == entry.finalized_epoch;
    return valid;
}

struct RootFileState {
    bool exists = false;
    bool confirmed = false;
    char directory[48];
    char path[80];
    uint8_t marker[20] = {'A', 'B', 'S', 'R', 1};
    uint32_t files_revision = 0, catalog_revision = 0;
    SdStorage::Session source;
};

static bool read_root_state(const SmbConfig &config, const char *path,
                             uint8_t *buffer, size_t buffer_size,
                             RootFileState &out, char *error, size_t error_size,
                             RunContext &run) {
    advance_export(run, 0, "root_inventory", path);
    for (;;) {
        SmbSource source{path, true};
        bool changed = false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) continue;
        out.confirmed = false;
        if (!state_marker_path(config, path + 1, out.directory, sizeof(out.directory),
                               out.path, sizeof(out.path))) return false;
        SdStorage::Reader input;
        out.exists = input.open(storage, path);
        if (!out.exists) {
            if (input.missing() && source.token.valid()) return true;
            snprintf(error, error_size, "local_open:%s", path);
            return false;
        }
        const uint64_t size = input.size();
        source.size = size;
        uint32_t crc = crc32_ieee_initial();
        for (uint64_t remaining = size; remaining;) {
            if (!source.checkpoint(run, &input, changed, error, error_size)) return false;
            if (changed) break;
            const size_t wanted = remaining < buffer_size ? remaining : buffer_size;
            if (input.read(buffer, wanted) != wanted) {
                copy_text(error, error_size, "local_read_short");
                return false;
            }
            crc = crc32_ieee_update(crc, buffer, wanted);
            remaining -= wanted;
            source.offset += wanted;
            advance_export(run, size - remaining, "root_inventory", path);
        }
        input.close();
        if (changed) continue;
        SdStorage::put_le32(out.marker + 8, static_cast<uint32_t>(size));
        SdStorage::put_le32(out.marker + 12, static_cast<uint32_t>(size >> 32));
        SdStorage::put_le32(out.marker + 16, crc32_ieee_finish(crc));

        uint8_t saved[sizeof(out.marker)]; size_t saved_size = 0;
        out.confirmed = ExportRecords::read(storage, out.path, saved, sizeof(saved), saved_size) == ExportRecords::State::Ready &&
            saved_size == sizeof(saved) && !memcmp(saved, out.marker, sizeof(saved));
        out.files_revision = source.files;
        out.catalog_revision = source.catalog;
        out.source = source.token;
        return source.token.valid();
    }
}

static bool sync_smb_file(StorageSmbClient &client, const char *local_path,
                          const RootFileState *root, uint8_t *buffer,
                          size_t buffer_size, RunContext &run,
                          char *error, size_t error_size, const SmbConfig *config = nullptr,
                          const char *archive_path = nullptr, bool optional_crc = false) {
    bool counted = false;
    if (root && !root->source.valid()) {
        copy_text(error, error_size, "source_changed");
        return false;
    }
    RootFileState refreshed;
    bool rewrite = false;
    for (;;) {
        const auto scope = archive_path ? SdStorage::FileScope::OximetryExport : SdStorage::FileScope::Export;
        SmbSource source{local_path, root != nullptr, scope};
        bool changed = false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (root && (rewrite || root->files_revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
                     root->catalog_revision != EdfCatalog::revision())) {
            if (!config) { copy_text(error, error_size, "source_changed"); return false; }
            if (!read_root_state(*config, local_path, buffer, buffer_size, refreshed,
                                 error, error_size, run)) return false;
            root = &refreshed;
            rewrite = false;
            if (!root->exists) return true;
        }
        source = SmbSource{local_path, root != nullptr, scope};
        advance_export(run, 0, "file_inventory", local_path);
        SdStorage::Reader input;
        if (!input.open(storage, local_path)) {
            if (optional_crc && input.missing() && source.token.valid()) return true;
            snprintf(error, error_size, "local_open:%s", local_path);
            return false;
        }
        if (!counted) {
            note_seen();
            counted = true;
        }
        const uint64_t local_size = input.size();
        source.size = local_size;
        char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
        if (!client.make_remote_path(archive_path ? archive_path : local_path, remote, sizeof(remote))) {
            input.close();
            copy_text(error, error_size, "remote_path_too_long");
            return false;
        }

        input.close();
        StorageSmbRemoteStat remote_stat;
        if (!wait_stat(client, remote, remote_stat, run, error, error_size)) return false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) continue;
        if (!rewrite && !archive_path && (!root || root->confirmed) && remote_stat.exists && !remote_stat.directory &&
            remote_stat.size == local_size) {
            note_skipped();
            advance_export(run, UINT64_MAX, "file_complete");
            return true;
        }

        char parent[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
        copy_text(parent, sizeof(parent), remote);
        char *slash = strrchr(parent, '/');
        if (slash) {
            *slash = 0;
            if (!wait_ensure_directory(client, parent, run, error, error_size)) return false;
        }
        // A failed overwrite must not leave confirmation of the previous contents.
        if (root) roots_cached = false;
        if (root && !ExportRecords::erase(storage, root->path)) {
            copy_text(error, error_size, "state_marker_remove");
            return false;
        }
        advance_export(run, 0, "upload", local_path);
        if (!wait_open(client, remote, run, error, error_size)) return false;

        uint64_t sent = 0;
        bool success = true;
        while (sent < local_size) {
            if (!source.checkpoint(run, &input, changed, error, error_size)) {
                success = false;
                break;
            }
            if (changed) break;
            const size_t remaining = static_cast<size_t>(local_size - sent);
            const size_t wanted = min(buffer_size, remaining);
            const size_t read = input.read(buffer, wanted);
            input.close();
            if (read != wanted ||
                !wait_write(client, buffer, read, run, error, error_size)) {
                if (read != wanted) copy_text(error, error_size, "local_read_short");
                success = false;
                break;
            }
            sent += read;
            source.offset = sent;
            run.operation.note_progress(millis());
            advance_export(run, sent, "upload", local_path);
            taskYIELD();
        }
        input.close();
        if (changed && success) {
            if (!wait_close(client, run, error, error_size)) return false;
            rewrite = true;
            continue;
        }
        if (success) success = wait_close(client, run, error, error_size);
        if (!success) {
            SmbRequestScope request_scope(run);
            client.abort_connection();
            return false;
        }

        if (!wait_stat(client, remote, remote_stat, run, error, error_size)) return false;
        if (!remote_stat.exists || remote_stat.directory || remote_stat.size != local_size) {
            copy_text(error, error_size, "remote_verify_failed");
            return false;
        }
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) {
            rewrite = true;
            continue;
        }
        note_uploaded(sent);
        if (root && !write_smb_marker(root->directory, root->path,
                                      root->marker, sizeof(root->marker))) {
            copy_text(error, error_size, "state_marker_write");
            return false;
        }
        Log::logf(CAT_EXPORT, LOG_DEBUG,
                  "[SMB] uploaded %s bytes=%llu\n", local_path,
                  static_cast<unsigned long long>(sent));
        advance_export(run, UINT64_MAX, "file_complete");
        return true;
    }
}

static bool sync_session_files(StorageSmbClient &client,
                               const EdfCatalog::Entry &entry,
                               uint8_t *buffer, size_t buffer_size,
                               RunContext &run,
                               char *error, size_t error_size) {
    char path[128];
    for (const char *suffix : SESSION_SUFFIXES) {
        ++run.progress_step;
        snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.edf",
                 entry.therapy_day, entry.file_prefix, suffix);
        if (!sync_smb_file(client, path, nullptr, buffer, buffer_size,
                           run, error, error_size)) return false;
        snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.crc",
                 entry.therapy_day, entry.file_prefix, suffix);
        ++run.progress_step;
        if (!sync_smb_file(client, path, nullptr, buffer, buffer_size,
                           run, error, error_size, nullptr, nullptr, true)) return false;
    }
    return true;
}

static bool sync_root_files(StorageSmbClient &client, const SmbConfig &config,
                            uint8_t *buffer, size_t buffer_size,
                            RunContext &run,
                            char *error, size_t error_size) {
    for (const char *path : ROOT_FILES) {
        ++run.progress_step;
        RootFileState state;
        if (!read_root_state(config, path, buffer, buffer_size, state, error, error_size, run))
            return false;
        ++run.progress_step;
        if (!state.exists) continue;
        if (!sync_smb_file(client, path, &state, buffer, buffer_size,
                           run, error, error_size, &config)) return false;
    }
    return true;
}

static bool snapshot_smb_config(SmbConfig &out,
                                uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (revision != Config::revision(Config::Section::Smb)) {
        copy_text(error, error_size, "configuration_changed");
        return false;
    }
    const AirBridgeConfig &config = Config::get();
    if (require_enabled && !config.smb_enabled) return false;
    if (config.smb_endpoint.isEmpty()) {
        copy_text(error, error_size, "endpoint_missing");
        return false;
    }
    if (config.smb_endpoint.length() >= sizeof(out.endpoint) ||
        config.smb_user.length() >= sizeof(out.user) ||
        config.smb_password.length() >= sizeof(out.password)) {
        copy_text(error, error_size, "configuration_too_long");
        return false;
    }
    copy_text(out.endpoint, sizeof(out.endpoint), config.smb_endpoint.c_str());
    copy_text(out.user, sizeof(out.user), config.smb_user.c_str());
    copy_text(out.password, sizeof(out.password), config.smb_password.c_str());
    return true;
}

template <typename T>
static void capture_run_outcome(RunOutcome &finished, const T &result,
                                bool success, uint32_t epoch) {
    finished = {};
    finished.available = true;
    finished.success = success;
    finished.finished_epoch = epoch;
    finished.files_uploaded = result.files_uploaded;
    finished.files_skipped = result.files_skipped;
    finished.bytes_uploaded = result.bytes_uploaded;
    if (!success) copy_text(finished.error, sizeof(finished.error), result.last_error);
    if constexpr (std::is_same<T, SleepHqStatus>::value) {
        finished.files_attached = result.files_attached;
        finished.import_id = result.import_id;
        copy_text(finished.import_status, sizeof(finished.import_status), result.import_status);
    }
}

static Backlog completed_backlog(Engine id, const RunContext &run, const EdfCatalog::Status &catalog,
                                 uint32_t files_revision, uint32_t waiting_sessions) {
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (!current.ready || current.generation != catalog.generation ||
        SdStorage::files_revision(SdStorage::FileScope::Export) != files_revision || run_interrupted(run)) return {};

    Backlog completed = {};
    completed.known = true;
    completed.waiting_sessions = waiting_sessions;
    completed.config_revision = run.config_revision;
    completed.catalog_generation = catalog.generation;
    completed.files_revision = files_revision;

    // A full sync may verify an earlier failed marker read without rewriting it.
    // Keep invalid rows invalid until the next count checks their sources.
    for (uint32_t i = 0; i < backlog_entry_count; ++i) {
        auto &receipt = backlog_entries[i].at(id);
        if (receipt != Receipt::Unknown && receipt != Receipt::Waiting) receipt = Receipt::Complete;
    }
    return completed;
}

static std::string ox_account(bool smb, uint32_t hash) {
    char dir[32];
    snprintf(dir, sizeof(dir), "/airbridge/%s_%08lx", smb ? "smb" : "shq", (unsigned long)hash);
    return dir;
}

template<class Visit>
static bool walk_smb_recordings(uint32_t endpoint, bool count_only, Visit visit, RunContext &run,
                                char *error, size_t error_size, uint32_t &pending) {
    const auto account = ox_account(true, endpoint);
    for (;;) {
        const auto scope = SdStorage::FileScope::OximetryExport;
        const uint32_t files = SdStorage::files_revision(scope);
        bool stale = false;
        const auto current = [&] {
            stale = files != SdStorage::files_revision(scope);
            return !stale;
        };
        const auto stop = [&] {
            SmbSource checkpoint{nullptr, false, scope};
            bool changed;
            return !checkpoint.checkpoint(run, nullptr, changed, error, error_size) || !current();
        };
        pending = 0;
        if (OxiExport::walk_smb(storage, account, count_only, [&](const OxiExport::File &file) {
            if (!visit(file) || !current()) return false;
            ++pending;
            return true;
        }, stop)) return true;
        if (!stale || !storage.valid() || run_interrupted(run)) return false;
        // Re-list changed recordings, not the CPAP files or the NAS connection.
    }
}

static bool smb_oximetry(const SmbConfig &config, StorageSmbClient &client, uint8_t *buffer,
                         size_t capacity, RunContext &run, char *error, size_t error_size) {
    uint32_t pending;
    return walk_smb_recordings(endpoint_hash(config), false,
        [&](const OxiExport::File &f) {
            const auto remote = "/Oximetry/" + f.relative;
            return sync_smb_file(client, f.local.c_str(), nullptr, buffer, capacity, run,
                                 error, error_size, nullptr, remote.c_str());
        }, run, error, error_size, pending);
}

// A hit advances over a contiguous catalog span. Late imports can make a
// month noncontiguous; the same proof covers every span of that month.
static bool skip_complete_month(uint32_t &remaining, uint32_t &first, bool smb,
                                uint32_t account, uint32_t generation,
                                ExportRecords::SessionReceipts &receipts) {
    if (remaining > first) return false;
    ExportRecords::MonthProof proof;
    const bool complete = proof.inspect(storage, smb, account, remaining - 1, generation, &receipts);
    first = proof.span.first;
    if (complete) remaining = first + 1;
    return complete;
}

static bool run_smb(const Request &request, RunContext &run) {
    const auto &engine = *engine_adapter(request.engine);
    portENTER_CRITICAL(&status_mux);
    status.files_seen = 0;
    status.files_uploaded = 0;
    status.files_skipped = 0;
    status.bytes_uploaded = 0;
    copy_text(status.current_day, sizeof(status.current_day),
              request.kind == RequestKind::PostTherapy
                  ? request.entry.therapy_day : "");
    portEXIT_CRITICAL(&status_mux);
    publish_change();

    char error[64] = {};
    SmbConfig config = {};
    if (!snapshot_smb_config(config, run.config_revision, error, sizeof(error))) {
        engine.set_state(error[0] ? State::Error : State::Disabled, error[0] ? error : nullptr);
        return !error[0];
    }
    engine.set_state(State::Working);
    advance_export(run, 0, "catalog");

    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        engine.set_state(State::Error, "catalog_not_ready");
        return false;
    }

    size_t buffer_size = UPLOAD_BUFFER_PSRAM;
    uint8_t *buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size, false));
    if (!buffer) {
        buffer_size = UPLOAD_BUFFER_FALLBACK;
        buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size));
    }
    if (!buffer) {
        engine.set_state(State::Error, "upload_buffer_alloc");
        return false;
    }

    run.operation.started_ms = millis();
    run.operation.last_progress_ms = run.operation.started_ms;
    run.operation.timeout_ms = OPERATION_IDLE_TIMEOUT_MS;
    run.operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;

    StorageSmbClient client;
    bool success = client.configure(config.endpoint, config.user,
                                    config.password, error, sizeof(error)) &&
                   wait_resolve(client, run, error, sizeof(error)) &&
                   wait_connect(client, run, error, sizeof(error));
    if (success) run.operation.note_progress(millis());

    uint32_t waiting_sessions = 0;
    run.sd_phase = "sessions";
    if (success && request.kind != RequestKind::Oximetry) {
        ExportRecords::SessionReceipts receipts;
        const bool single = request.kind == RequestKind::PostTherapy;
        uint32_t first = catalog.entries;
        const uint32_t candidates = single ? unsigned(request.entry.file_prefix[0] != 0) : catalog.entries;
        for (uint32_t i = candidates; success && i > 0; i--) {
            SmbSource checkpoint{nullptr, false};
            bool changed = false;
            if (!checkpoint.checkpoint(run, nullptr, changed, error, sizeof(error))) {
                success = false;
                break;
            }
            if (!single && skip_complete_month(i, first, true, endpoint_hash(config),
                                               catalog.generation, receipts)) continue;
            uint32_t ordinal = i - 1;
            EdfCatalog::Entry entry = {};
            run.progress_step = uint64_t(single ? 1 : catalog.entries - i + 1) << 32;
            if (!storage.run([&](fs::FS &) {
                if (!single) return EdfCatalog::read(ordinal, entry);
                // USB may have removed the queued session; still check the shared roots.
                return EdfCatalog::lookup(request.entry.file_prefix, &entry, &ordinal) != EdfCatalog::Lookup::Unavailable;
            })) {
                copy_text(error, sizeof(error), "catalog_read");
                success = false;
                break;
            }
            advance_export(run, 0, "catalog");
            if (!entry.recording_ready()) {
                ++waiting_sessions;
                continue;
            }
            if (state_marker_exists(config, entry, single ? nullptr : &receipts)) continue;
            invalidate_backlog_entry(ordinal, request.engine);
            portENTER_CRITICAL(&status_mux);
            copy_text(status.current_day, sizeof(status.current_day), entry.therapy_day);
            portEXIT_CRITICAL(&status_mux);
            publish_change();
            success = sync_session_files(client, entry, buffer, buffer_size,
                                         run, error, sizeof(error));
            if (success && files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) {
                copy_text(error, sizeof(error), "source_changed");
                success = false;
            }
            if (success && !write_state_marker(config, entry)) {
                copy_text(error, sizeof(error), "state_marker_write");
                success = false;
            }
        }
        receipts.clear();
        if (success) {
            run.sd_phase = "smb_roots";
            run.progress_step = uint64_t(catalog.entries + 1) << 32;
            success = sync_root_files(client, config, buffer, buffer_size, run,
                                      error, sizeof(error));
        }
    }

    if (success && request.kind != RequestKind::PostTherapy) {
        run.sd_phase = "smb_oximetry";
        success = smb_oximetry(config, client, buffer, buffer_size, run, error, sizeof(error));
    }
    if (client.connected()) disconnect(client, run);
    else client.abort_connection();
    heap_caps_free(buffer);
    if (!success || run_interrupted(run)) {
        if (run_interrupted(run)) engine.set_state(State::Idle);
        else engine.set_state(State::Error, error[0] ? error : "smb_sync_failed");
        return false;
    }

    const Backlog completed = request.kind == RequestKind::Oximetry || request.kind == RequestKind::PostTherapy ? Backlog{} :
        completed_backlog(request.engine, run, catalog, files_revision, waiting_sessions);
    const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(&status_mux);
    status.last_sync_epoch = epoch;
    status.current_day[0] = 0;
    status.backlog = completed;
    capture_run_outcome(status.last_run, status, true, epoch);
    __atomic_store_n(&status.state, State::Idle, __ATOMIC_RELEASE);
    status.last_error[0] = 0;
    portEXIT_CRITICAL(&status_mux);
    if (request.kind != RequestKind::Oximetry) {
        roots_pending = 0;
        roots_cached = completed.known;
        roots_endpoint = endpoint_hash(config);
        roots_catalog_generation = catalog.generation;
    }
    publish_change();
    return true;
}

static bool snapshot_sleephq_config(SleepHqSync::Config &out,
                                    uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (revision != Config::revision(Config::Section::SleepHq)) {
        copy_text(error, error_size, "configuration_changed");
        return false;
    }
    const AirBridgeConfig &config = Config::get();
    if (require_enabled && !config.sleephq_enabled) return false;
    if (config.sleephq_client_id.isEmpty() ||
        config.sleephq_client_secret.isEmpty()) {
        copy_text(error, error_size, "credentials_missing");
        return false;
    }
    if (config.sleephq_client_id.length() >= sizeof(out.client_id) ||
        config.sleephq_client_secret.length() >= sizeof(out.client_secret) ||
        config.sleephq_team_id.length() >= sizeof(out.team_id) ||
        config.sleephq_device_id.length() >= sizeof(out.device_id) ||
        config.sleephq_oximetry_source.length() >= sizeof(out.oximetry_source)) {
        copy_text(error, error_size, "configuration_too_long");
        return false;
    }
    copy_text(out.client_id, sizeof(out.client_id),
              config.sleephq_client_id.c_str());
    copy_text(out.client_secret, sizeof(out.client_secret),
              config.sleephq_client_secret.c_str());
    copy_text(out.team_id, sizeof(out.team_id),
              config.sleephq_team_id.c_str());
    copy_text(out.device_id, sizeof(out.device_id),
              config.sleephq_device_id.c_str());
    out.prefer_bin = config.sleephq_prefer_bin;
    copy_text(out.oximetry_source, sizeof(out.oximetry_source), config.sleephq_oximetry_source.c_str());
    return true;
}

static uint32_t sleephq_retry_delay(const char *error, uint8_t attempt) {
    bool retryable = false;
    if (strncmp(error, "http_", 5) == 0) {
        unsigned code = 0;
        char extra = 0;
        retryable = sscanf(error, "http_%u%c", &code, &extra) == 1 &&
            (code == 404 || code == 408 || code == 429 || (code >= 500 && code <= 599));
    } else {
        static const char *const transient[] = {
            "connect_failed", "write_failed", "response_header_failed",
            "response_incomplete", "operation_timeout", "import_process_timeout",
            "import_missing", "import_closed_before_upload",
            "http_client_alloc_failed", "request_alloc_failed", "token_alloc_failed",
            "request_header_alloc_failed", "response_alloc_failed", "upload_buffer_alloc",
            "catalog_not_ready", "catalog_read", "storage_unavailable", "state_directory",
            "local_open", "local_read_short", "inflight_write", "inflight_remove",
            "done_marker_write", "source_changed", "source_read_failed", "day_not_ready",
            "remote_inventory_changed", "hash_buffer_alloc", "day_inventory_alloc", "file_list_item_alloc",
        };
        for (const char *value : transient)
            if (strcmp(error, value) == 0) { retryable = true; break; }
    }
    return retryable ? export_retry_delay(attempt) : 0;
}

static void set_sleephq_retry(uint32_t delay_ms = 0) {
    sleephq_retry.pending = delay_ms != 0;
    sleephq_retry.due_ms = millis() + delay_ms;
    const uint32_t retry_at = delay_ms
        ? static_cast<uint32_t>(time(nullptr)) + delay_ms / 1000 : 0;
    portENTER_CRITICAL(&sleephq_status_mux);
    sleephq_status.retry_pending = delay_ms != 0;
    sleephq_status.retry_at_epoch = retry_at;
    portEXIT_CRITICAL(&sleephq_status_mux);
    publish_change();
}

static void reset_sleephq_retry(uint32_t revision) {
    if (sleephq_retry.config_revision != revision) {
        portENTER_CRITICAL(&sleephq_status_mux);
        sleephq_status.failed_days = 0;
        sleephq_status.first_failed_day[0] = 0;
        sleephq_status.invalid_journals = 0;
        sleephq_status.first_invalid_day[0] = 0;
        sleephq_status.failed_oximetry_files = 0;
        sleephq_status.first_failed_oximetry_day[0] = 0;
        portEXIT_CRITICAL(&sleephq_status_mux);
    }
    sleephq_retry = {};
    sleephq_retry.config_revision = revision;
    set_sleephq_retry();
}

static void sleephq_failed(const char *error, const SleepHqSync::Progress &progress = {},
                           const char *request = "") {
    sleephq_retry.waiting_for_heap = !strcmp(error, "tls_heap_guard");
    const uint32_t delay_ms = sleephq_retry.waiting_for_heap
        ? ExportRetry::HeapCheckMs : sleephq_retry_delay(error, sleephq_retry.attempt);
    if (delay_ms && !sleephq_retry.waiting_for_heap && sleephq_retry.attempt < UINT8_MAX)
        ++sleephq_retry.attempt;
    sleephq_retry.blocked = !delay_ms;
    auto &diagnostics = export_progress[size_t(Engine::SleepHq)];
    if (diagnostics.active)
        note_export_progress(diagnostics, progress.phase ? progress.phase : "admission",
                             delay_ms ? "retry_backoff" : "failed", delay_ms != 0);
    engine_adapter(Engine::SleepHq)->set_state(State::Error, error);
    set_sleephq_retry(delay_ms);
    Log::logf(CAT_EXPORT, delay_ms ? LOG_WARN : LOG_ERROR,
              "[SLEEPHQ] Sync %s: %s phase=%s import=%lu retry=%lus request=%s file=%s\n",
              sleephq_retry.waiting_for_heap ? "deferred" : "failed", error,
              progress.phase ? progress.phase : "admission",
              (unsigned long)progress.import_id, (unsigned long)(delay_ms / 1000),
              request[0] ? request : "-", progress.file[0] ? progress.file : "-");
}

static time_t ox_deadline = 0;

template<class Visit>
static bool selected_oximetry(const std::string &account, const char *preference, const char *from,
                         const char *to, bool prefer_bin, bool count_only, Visit visit, RunContext &run,
                         char *error = nullptr, size_t error_size = 0,
                         const SleepHqOximetry::CheckUpload &check_upload = {}) {
    if (!*preference) {
        if (count_only) ox_deadline = 0;
        return true;
    }
    time_t deadline;
    bool ready;
    const auto policy = OxiBle::recordings_revision();
    const auto ok = SleepHqOximetry::sync(storage, account, preference, from, to, count_only, visit,
        [&] { return OxiBle::recordings_revision() != policy ||
                     (run_aborted(&run) && !resume_export_storage(run.request, run)); },
        OxiBle::recordings_enabled, time(nullptr), deadline, ready, prefer_bin, policy, check_upload);
    if (!ready && error) copy_text(error, error_size, "catalog_not_ready");
    if (ok && count_only) ox_deadline = deadline;
    return ok;
}

static bool shq_oximetry(const SleepHqSync::Config &config, SleepHqSync::Run &sync,
                         const Request &request, RunContext &run, SleepHqSync::Progress &progress,
                         char *error, size_t error_size) {
    using SleepHqOximetry::VisitResult;
    // A resumed SD lease walks the pending files again.
    progress.failed_oximetry_files = 0;
    progress.first_failed_oximetry_day[0] = 0;
    return selected_oximetry(ox_account(false, SleepHqSync::account_hash(config)),
        config.oximetry_source, request.from_day, request.to_day, config.prefer_bin, false, [&](const OxiExport::File &f) {
            const auto journal = f.receipt + ".import";
            if (!storage.ensure_parent(journal.c_str(), false)) return VisitResult::Error;
            if (sync.sync_oximetry_file(storage, f.local.c_str(), f.ring_number, f.csv_local_start,
                    f.size, journal.c_str(), f.stamp.modified, f.stamp.prefix, run.operation, progress,
                    publish_sleephq_progress, &run, error, error_size, request.action == Action::Repair))
                return VisitResult::Confirmed;
            if (strcmp(error, "import_failed")) return VisitResult::Error;
            if (!progress.failed_oximetry_files)
                copy_text(progress.first_failed_oximetry_day, sizeof(progress.first_failed_oximetry_day), progress.current_day);
            ++progress.failed_oximetry_files;
            Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] Oximetry pending: %s import=%lu\n",
                      f.relative.c_str(), (unsigned long)progress.import_id);
            error[0] = 0;
            return VisitResult::Rejected;
        }, run, error, error_size, [&](const char *name, const auto &prior, bool &found) {
            return sync.oximetry_uploaded(name, prior, found, run.operation, progress, error, error_size);
        });
}

static bool run_sleephq(const Request &request, RunContext &run) {
    const auto &engine = *engine_adapter(request.engine);
    portENTER_CRITICAL(&sleephq_status_mux);
    sleephq_status.files_seen = 0;
    sleephq_status.files_uploaded = 0;
    sleephq_status.files_skipped = 0;
    sleephq_status.files_attached = 0;
    sleephq_status.bytes_uploaded = 0;
    sleephq_status.import_id = 0;
    sleephq_status.import_status[0] = 0;
    copy_text(sleephq_status.current_day,
              sizeof(sleephq_status.current_day),
              request.entry.therapy_day);
    portEXIT_CRITICAL(&sleephq_status_mux);
    publish_change();

    const uint32_t config_revision = run.config_revision;
    if (request.kind == RequestKind::Manual ||
        (request.kind == RequestKind::PostTherapy && sleephq_retry.pending) ||
        sleephq_retry.config_revision != config_revision)
        reset_sleephq_retry(config_revision);
    sleephq_retry.waiting_for_heap = false;
    sleephq_retry.action = request.action;
    sleephq_retry.supplement = request.kind == RequestKind::Oximetry ||
        (request.kind == RequestKind::Retry && sleephq_retry.supplement);
    copy_text(sleephq_retry.from_day, sizeof(sleephq_retry.from_day), request.from_day);
    copy_text(sleephq_retry.to_day, sizeof(sleephq_retry.to_day), request.to_day);
    const bool single_day = request.kind == RequestKind::PostTherapy ||
        (request.kind == RequestKind::Retry && request.entry.therapy_day[0]);
    copy_text(sleephq_retry.therapy_day, sizeof(sleephq_retry.therapy_day),
              single_day ? request.entry.therapy_day : "");
    set_sleephq_retry();
    char error[96] = {};
    SleepHqSync::Config config = {};
    if (!snapshot_sleephq_config(config, run.config_revision, error, sizeof(error))) {
        if (error[0]) sleephq_failed(error);
        else engine.set_state(State::Disabled);
        return !error[0];
    }
    if (!aircannect::TlsMemory::status().installed) {
        sleephq_failed("tls_allocator_install");
        return false;
    }

    engine.set_state(State::Working);
    advance_export(run, 0, "catalog");

    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        sleephq_failed("catalog_not_ready");
        return false;
    }

    run.operation.started_ms = millis();
    run.operation.last_progress_ms = run.operation.started_ms;
    run.operation.timeout_ms = SLEEPHQ_IDLE_TIMEOUT_MS;
    run.operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;

    SleepHqSync::Progress progress = {};
    run.sleephq_progress = &progress;
    ExportRecords::SessionReceipts receipts;
    SleepHqSync::Run sync(config, export_storage_access, &run, single_day ? nullptr : &receipts);
    SleepHqSync::BacklogChanges changes = {};
    auto step = [&](auto &&action) {
        for (;;) {
            if (action()) return true;
            if (sync.refresh_pending() && !run.storage_yielded &&
                storage.valid() && !request_aborted(request)) {
                sync.clear_refresh();
                error[0] = 0;
                continue;
            }
            if (!run.storage_yielded || !sync.pause_for_yield(storage) ||
                !resume_export_storage(&request, run)) return false;
            error[0] = 0;
        }
    };
    const bool supplement = sleephq_retry.supplement;
    const bool full_catalog = !supplement && !single_day && !request.from_day[0];
    const auto includes = [&](const char *day) {
        if (single_day) return !strcmp(day, request.entry.therapy_day);
        return full_catalog || (strcmp(day, request.from_day) >= 0 && strcmp(day, request.to_day) <= 0);
    };
    char first_failed_day[9]{}, first_invalid_day[9]{};
    bool processing_pending = false;
    uint32_t failed_days = 0, invalid_journals = 0;
    auto continue_after_date = [&](bool ok) {
        if (ok) return true;
        if (single_day && !strcmp(error, "day_not_found")) {
            error[0] = 0;
            return true;
        }
        if (!strcmp(error, "import_still_processing")) {
            processing_pending = true;
            error[0] = 0;
            return true;
        }
        if (!strcmp(error, "day_journal_invalid")) {
            ++invalid_journals;
            if (!first_invalid_day[0]) copy_text(first_invalid_day, sizeof(first_invalid_day), progress.current_day);
        } else if (!strcmp(error, "import_failed")) {
            ++failed_days;
            if (!first_failed_day[0]) copy_text(first_failed_day, sizeof(first_failed_day), progress.current_day);
        } else return false;
        Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] Day %s pending: %s\n", progress.current_day, error);
        error[0] = 0;
        return true;
    };
    bool success = single_day || supplement || request.action == Action::Repair || continue_after_date(step([&] {
        return sync.resume(storage, run.operation, progress,
            publish_sleephq_progress, &run, error, sizeof(error), &changes);
    }));
    bool backlog_changed = changes.other_entries;
    auto sync_date = [&](const char *day) {
        return continue_after_date(step([&] {
            const bool ok = sync.sync_day(storage, day, request.action == Action::Repair,
                run.operation, progress, publish_sleephq_progress, &run, error, sizeof(error), &changes);
            backlog_changed |= changes.other_entries;
            return ok;
        }));
    };
    if (single_day) success = sync_date(request.entry.therapy_day);
    const auto account = SleepHqSync::account_hash(config);
    uint32_t selected_days = 0, waiting_sessions = 0;
    uint32_t first = catalog.entries;
    for (uint32_t i = supplement || single_day ? 0 : catalog.entries; success && i > 0; i--) {
        if (!step([&] { return !run_aborted(&run); })) {
            success = false;
            break;
        }
        if (request.action != Action::Repair && skip_complete_month(i, first, false,
                account, catalog.generation, receipts)) continue;
        EdfCatalog::Entry entry;
        if (!storage.run([&](fs::FS &) { return EdfCatalog::read(i - 1, entry); })) {
            copy_text(error, sizeof(error), "catalog_read");
            success = false;
            break;
        }
        if (!entry.recording_ready()) {
            ++waiting_sessions;
            continue;
        }
        if (!includes(entry.therapy_day)) continue;
        if (sync.visited(i - 1)) continue;
        run.progress_step = uint64_t(catalog.entries - i + 1) << 32;
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        advance_export(run, 0, "day_inventory");
        if (request.action != Action::Repair) {
            SleepHqSync::PendingFiles files;
            bool incomplete;
            if (!SleepHqSync::pending_files(storage, config, entry, files, incomplete,
                                            error, sizeof(error), &receipts)) {
                success = false;
                break;
            }
            if (!incomplete) continue;
        }
        ++selected_days;
        success = sync_date(entry.therapy_day);
    }
    receipts.clear();
    if (success && !single_day) success = step([&] {
        return shq_oximetry(config, sync, request, run, progress, error, sizeof(error));
    });
    const bool pending_dates = failed_days || invalid_journals || processing_pending || progress.failed_oximetry_files;
    if (backlog_changed || pending_dates) {
        portENTER_CRITICAL(&sleephq_status_mux);
        sleephq_status.backlog = {};
        portEXIT_CRITICAL(&sleephq_status_mux);
        request_backlog_refresh();
        publish_change();
    }

    if (success && request.action == Action::Repair && !selected_days && !progress.files_seen) {
        copy_text(error, sizeof(error), "day_not_found");
        success = false;
    }

    if (!success || run_interrupted(run)) {
        if (run_interrupted(run)) engine.set_state(State::Idle);
        else sleephq_failed(error[0] ? error : "sleephq_sync_failed",
                            progress, sync.last_request());
        run.sleephq_progress = nullptr;
        return false;
    }

    // A range repair proves only its selected days, never the global queue.
    const Backlog completed = pending_dates || !full_catalog ? Backlog{} :
        completed_backlog(request.engine, run, catalog, files_revision, waiting_sessions);
    const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(&sleephq_status_mux);
    sleephq_status.last_sync_epoch = epoch;
    sleephq_status.current_day[0] = 0;
    if (!request.from_day[0] && !pending_dates) sleephq_status.backlog = completed;
    if (!single_day && (!request.from_day[0] || progress.failed_oximetry_files ||
        (sleephq_status.failed_oximetry_files == 1 && includes(sleephq_status.first_failed_oximetry_day)))) {
        sleephq_status.failed_oximetry_files = progress.failed_oximetry_files;
        copy_text(sleephq_status.first_failed_oximetry_day, sizeof(sleephq_status.first_failed_oximetry_day),
                  progress.first_failed_oximetry_day);
    }
    if (!supplement) {
        // A successful partial run can clear a warning only if it covered the sole affected date.
        const auto update_dates = [&](uint32_t &count, char (&first_day)[9], uint32_t found, const char *day) {
            if (found || full_catalog || (count == 1 && includes(first_day))) {
                count = found;
                copy_text(first_day, sizeof(first_day), day);
            }
        };
        update_dates(sleephq_status.failed_days, sleephq_status.first_failed_day, failed_days, first_failed_day);
        update_dates(sleephq_status.invalid_journals, sleephq_status.first_invalid_day, invalid_journals, first_invalid_day);
    }
    sleephq_status.last_error[0] = 0;
    capture_run_outcome(sleephq_status.last_run, sleephq_status, true, epoch);
    __atomic_store_n(&sleephq_status.state, State::Idle, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&sleephq_status_mux);
    publish_change();
    reset_sleephq_retry(config_revision);
    run.sleephq_progress = nullptr;
    return true;
}

static bool check_smb(RunContext &run, char *error, size_t error_size) {
    SmbConfig config = {};
    StorageSmbClient client;
    char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
    StorageSmbRemoteStat stat;
    bool success = snapshot_smb_config(config, run.config_revision, error, error_size, false) &&
        client.configure(config.endpoint, config.user, config.password, error, error_size) &&
        wait_resolve(client, run, error, error_size) &&
        wait_connect(client, run, error, error_size) &&
        client.make_remote_path("/", remote, sizeof(remote)) &&
        wait_stat(client, remote, stat, run, error, error_size);
    if (success && (!stat.exists || !stat.directory)) {
        success = false;
        copy_text(error, error_size, "directory_missing");
    }
    if (client.connected()) disconnect(client, run);
    else client.abort_connection();
    return success;
}

static bool check_sleephq(RunContext &run, char *error, size_t error_size) {
    SleepHqSync::Config config = {};
    if (!aircannect::TlsMemory::status().installed) {
        copy_text(error, error_size, "tls_allocator_install");
        return false;
    }
    return snapshot_sleephq_config(config, run.config_revision, error, error_size, false) &&
        SleepHqSync::check_account(config, run.operation, error, error_size);
}

static bool smb_transport_failure(const char *error) {
    for (const char *prefix : {"dns_", "connect:", "poll:", "service:", "socket_"})
        if (!strncmp(error, prefix, strlen(prefix))) return true;
    return !strcmp(error, "smb_transport") || !strcmp(error, "operation_timeout") || !strcmp(error, "not_connected") ||
           !strcmp(error, "host_not_resolved");
}

static uint32_t smb_retry_delay(const char *error, uint8_t attempt) {
    return smb_transport_failure(error) ? export_retry_delay(attempt) : 0;
}

static void run_check(const Request &request) {
    const auto &engine = *engine_adapter(request.engine);
    char error[96] = {};
    bool success = false;
    set_check(request.engine, request.generation, CheckState::Working, request.config_revision);
    RunContext run = {};
    run.generation = request.generation;
    run.network_only = true;
    run.config_revision = request.config_revision;
    run.section = engine.section;
    run.operation.started_ms = request.queued_ms;
    run.operation.timeout_ms = OPERATION_IDLE_TIMEOUT_MS;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;

    if (run.operation.stop_reason(millis()) != aircannect::BackgroundOperationStop::None) {
        copy_text(error, sizeof(error), "preempted_or_timed_out");
    } else if (Config::revision(run.section) != request.config_revision) {
        copy_text(error, sizeof(error), "configuration_changed");
    } else if (WiFi.status() != WL_CONNECTED) {
        copy_text(error, sizeof(error), "wifi_disconnected");
    } else if (!AirSenseState::device_standby()) {
        copy_text(error, sizeof(error), "standby_required");
    } else {
        success = engine.check_connection(run, error, sizeof(error));
    }
    if (request.generation != __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) return;
    if (run_aborted(&run)) {
        success = false;
        copy_text(error, sizeof(error), "preempted");
    } else {
        coordinator.backfill[size_t(engine.id)].checked(engine.schedule, request, success,
                                             WiFi.status() == WL_CONNECTED, error, millis());
    }
    set_check(request.engine, request.generation, success ? CheckState::Passed : CheckState::Failed,
              request.config_revision, success ? "" : error[0] ? error : "check_failed");
    __atomic_store_n(&check_pending, false, __ATOMIC_RELEASE);
    Log::logf(CAT_EXPORT, success ? LOG_INFO : LOG_ERROR, "[%s] Check %s%s%s\n",
              engine_name(request.engine), success ? "passed" : "failed",
              error[0] ? ": " : "", error);
}

static void log_backlog_result(const char *destination, const Backlog &previous,
                               const Backlog &current) {
    const auto failed = [](const Backlog &value) {
        return value.error[0] &&
            strcmp(value.error, "endpoint_missing") && strcmp(value.error, "credentials_missing");
    };
    if (failed(current) && (!failed(previous) || strcmp(previous.error, current.error)))
        Log::logf(CAT_EXPORT, LOG_WARN, "[%s] Backlog failed generation=%lu: %s\n",
            destination, (unsigned long)current.catalog_generation, current.error);
    else if (current.known && !failed(current) && failed(previous))
        Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Backlog recovered files=%lu\n",
            destination, (unsigned long)current.files);
}

static void retain_backlog_counts(Backlog &current, const Backlog &previous) {
    if (current.known || !previous.known ||
        current.files_revision != previous.files_revision ||
        current.catalog_generation != previous.catalog_generation ||
        current.config_revision != previous.config_revision) return;

    // A failed redundant scan does not refute the owner's same-source proof.
    // Keep the scan error independent of the still-known queue counts.
    current.known = true;
    current.files = previous.files;
    current.sessions = previous.sessions;
    current.waiting_sessions = previous.waiting_sessions;
}

// Owned by the export task. A recording publication does not invalidate
// cached EDF receipts or wake an endpoint configured for manual sync.
struct OximetryQueue {
    static constexpr auto Count = size_t(Engine::Count);
    uint32_t observed = 0, pending[Count]{}, requested[Count]{}, config[Count]{}, generation[Count]{};
    uint32_t report = 0, devices = 0;
    bool sent[Count]{};
    bool changed() {
        const auto archive = ReportOximetry::export_identity().version;
        const auto policies = OxiBle::recordings_revision();
        bool sources = archive != report || devices != policies;
        report = archive;
        devices = policies;
        if (ox_deadline && time(nullptr) >= ox_deadline) {
            ox_deadline = 0;
            sources = true;
        }
        if (sources) {
            for (const auto &engine : engines)
                if (engine.schedule.oximetry == OximetryScope::Selected) sent[size_t(engine.id)] = false;
        }
        const auto now = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
        if (now == observed) return sources;
        observed = now;
        return true;
    }
};
static OximetryQueue ox_queue;

static bool foreground_busy() {
    return coordinator.foreground_busy(TaskCoordination::runtime.activity(EdfReport::activity()), millis());
}

static bool take_oximetry_request(Request &request, uint32_t &wait_ms) {
    if (!export_conditions().can_sync() || foreground_busy()) return false;
    for (const auto &engine : engines) {
        const auto i = size_t(engine.id);
        auto &work = coordinator.backfill[i];
        if (!engine.supports(Action::Sync) || engine.schedule.oximetry == OximetryScope::None ||
            work.check_on_start || !ox_queue.pending[i]) continue;
        const auto settings = engine.settings();
        const auto config = settings.revision;
        if (!settings.scheduled() || !work.allows(engine.schedule, RequestKind::Oximetry, config)) continue;
        const auto generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        const bool same = ox_queue.sent[i] && ox_queue.requested[i] == ox_queue.observed &&
            ox_queue.config[i] == config && ox_queue.generation[i] == generation;
        if (same && !work.retry_oximetry) continue;
        if (work.revision == config && !work.due(millis(), wait_ms)) continue;
        ox_queue.generation[i] = generation;
        ox_queue.requested[i] = ox_queue.observed;
        ox_queue.config[i] = config;
        ox_queue.sent[i] = true;
        request = {};
        request.kind = RequestKind::Oximetry;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = generation;
        request.config_revision = config;
        request.queued_ms = millis();
        return true;
    }
    return false;
}

static uint32_t backlog_receipt_writes = 0;

// These objects live for a single catalog walk. Each destination provides
// its receipt lookup and counts files outside the session. A destination
// without monthly banks can participate without fabricating a bank path.
struct CatalogTarget {
    const EngineAdapter &engine;
    Backlog total{};
    uint32_t oximetry_files = 0, uploads = 0;
    ExportRecords::ChangedMonths *const changes;
    const bool journal_dates;
    bool invalidate = false;

    explicit CatalogTarget(Engine id, ExportRecords::ChangedMonths *months = nullptr, bool journal = false)
        : engine(*engine_adapter(id)), changes(months), journal_dates(journal) {}
    virtual bool configure() = 0;
    virtual Receipt inspect(const EdfCatalog::Entry &) = 0;
    virtual void finish(RunContext &, int &) {}
    virtual void restore(uint32_t) {}
    virtual void seal(uint32_t, bool) {}
    virtual void release() {}

    bool changed(const EdfCatalog::Entry &entry) const {
        return changes && (changes->contains(entry.file_prefix) ||
                           (journal_dates && changes->contains(entry.therapy_day)));
    }

    Receipt &at(uint32_t i) const { return backlog_entries[i].at(engine.id); }

    void fail(const char *error) {
        total.known = false;
        if (error) copy_text(total.error, sizeof(total.error), error);
    }

    void publish() {
        const auto &published = engine.published;
        portENTER_CRITICAL(published.mux);
        const Backlog previous = published.value.backlog;
        retain_backlog_counts(total, previous);
        published.value.backlog = total;
        portEXIT_CRITICAL(published.mux);
        ox_queue.pending[size_t(engine.id)] = total.known ? oximetry_files : 0;
        log_backlog_result(engine_name(engine.id), previous, total);
    }
};

// The two existing bank layouts use different catalog keys. The journal
// date can precede the file month for recordings started before noon.
struct MonthlyTarget : CatalogTarget {
    const bool smb;
    uint32_t account = 0;
    ExportRecords::MonthProof proof;
    ExportRecords::SessionReceipts receipts;

    MonthlyTarget(Engine id, ExportRecords::ChangedMonths &months, bool journal)
        : CatalogTarget(id, &months, journal), smb(!journal) {}

    void restore(uint32_t index) override {
        if (index < proof.span.end ||
            !proof.inspect(storage, smb, account, index, total.catalog_generation, &receipts) ||
            proof.span.end > backlog_entry_count) return;
        for (auto i = index; i < proof.span.end; ++i) at(i) = Receipt::Complete;
    }

    void seal(uint32_t index, bool interrupted) override {
        if (index + 1 != proof.span.end || !proof.candidate) return;
        if (interrupted) {
            at(index) = Receipt::Unknown;
            return;
        }
        if (!total.known || ExportRecords::writes != backlog_receipt_writes ||
            backlog_files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) return;
        const auto verified = [](uint32_t i, void *owner) {
            return static_cast<MonthlyTarget *>(owner)->at(i) == Receipt::Complete;
        };
        if (storage.run([&](fs::FS &) {
                return EdfCatalog::month_matches(proof.span, total.catalog_generation, !smb, verified, this);
            })) proof.save(storage, smb, account);
    }

    void release() override { receipts.clear(); }
};

struct SmbInventory final : MonthlyTarget {
    SmbConfig config{};
    SmbInventory() : MonthlyTarget(Engine::Smb, ExportRecords::smb_changes, false) {}

    bool configure() override {
        if (!snapshot_smb_config(config, total.config_revision, total.error, sizeof(total.error), false)) return false;
        account = endpoint_hash(config);
        return true;
    }

    Receipt inspect(const EdfCatalog::Entry &entry) override {
        return state_marker_exists(config, entry, &receipts) ? Receipt::Complete : Receipt::Recording;
    }

    bool roots(RunContext &run, int &identification_crc) {
        if (roots_cached && roots_endpoint == account && roots_catalog_generation == total.catalog_generation)
            return true;
        run.sd_phase = "smb_roots";
        auto *buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
        if (!buffer) {
            fail("backlog_alloc");
            return false;
        }
        uint32_t pending = 0;
        for (const char *path : ROOT_FILES) {
            RootFileState state{};
            total.known = read_root_state(config, path, buffer, SdStorage::READ_CHUNK_BYTES,
                                          state, total.error, sizeof(total.error), run);
            if (!total.known) break;
            if (!strcmp(path, "/Identification.crc")) identification_crc = state.exists;
            if (state.exists && !state.confirmed) ++pending;
        }
        aircannect::Memory::free(buffer);
        roots_cached = total.known && !run_interrupted(run);
        if (roots_cached) {
            roots_pending = pending;
            roots_endpoint = account;
            roots_catalog_generation = total.catalog_generation;
        }
        return roots_cached;
    }

    void finish(RunContext &run, int &identification_crc) override {
        if (!roots(run, identification_crc)) return;
        total.files += roots_pending;
        run.sd_phase = "smb_oximetry";
        if (!walk_smb_recordings(account, true, [](const OxiExport::File &) { return true; },
                                 run, total.error, sizeof(total.error), oximetry_files))
            fail("oximetry_inventory");
        total.files += oximetry_files;
    }
};

struct SleepHqInventory final : MonthlyTarget {
    SleepHqSync::Config config{};
    SleepHqInventory() : MonthlyTarget(Engine::SleepHq, ExportRecords::shq_changes, true) {}

    bool configure() override {
        if (!snapshot_sleephq_config(config, total.config_revision, total.error, sizeof(total.error), false)) return false;
        account = SleepHqSync::account_hash(config);
        return true;
    }

    Receipt inspect(const EdfCatalog::Entry &entry) override {
        bool incomplete = false;
        SleepHqSync::PendingFiles files{};
        total.known = SleepHqSync::pending_files(storage, config, entry, files, incomplete,
                                                total.error, sizeof(total.error), &receipts);
        if (!total.known) return Receipt::Unknown;
        if (!incomplete) return Receipt::Complete;
        if (files == SleepHqSync::PendingFiles::Recording) return Receipt::Recording;
        return files == SleepHqSync::PendingFiles::Roots ? Receipt::Roots : Receipt::Confirming;
    }

    void finish(RunContext &run, int &identification_crc) override;
};

// Catalog ordinals can move when a session is retired. Group by the same
// therapy date as sync_day, even if sessions are not adjacent in the catalog.
static bool count_root_dates(uint32_t generation, uint32_t &count, Backlog &shq) {
    if (count < 2) return true;
    auto *dates = static_cast<uint32_t *>(aircannect::Memory::alloc_large(
        count * sizeof(uint32_t), count <= 128));
    if (!dates) {
        copy_text(shq.error, sizeof(shq.error), "backlog_alloc");
        return false;
    }
    auto *next = dates;
    const auto *end = dates + count;
    const bool ok = EdfCatalog::visit_loaded(generation, [&next, end](uint32_t i, const EdfCatalog::Entry &entry) {
        const auto receipt = backlog_entries[i].at(Engine::SleepHq);
        if (receipt != Receipt::Recording && receipt != Receipt::Roots) return true;
        if (next == end) return false;
        *next++ = strtoul(entry.therapy_day, nullptr, 10);
        return true;
    }) && next == end;
    if (ok) {
        std::sort(dates, next);
        count = std::unique(dates, next) - dates;
    } else {
        copy_text(shq.error, sizeof(shq.error), "catalog_read");
    }
    aircannect::Memory::free(dates);
    return ok;
}

void SleepHqInventory::finish(RunContext &run, int &identification_crc) {
    if (!count_root_dates(total.catalog_generation, uploads, total)) {
        total.known = false;
        return;
    }
    if (uploads && identification_crc < 0) {
        SdStorage::Reader root;
        identification_crc = root.open(storage, "/Identification.crc");
        if (!identification_crc && !root.missing()) {
            fail("local_open:/Identification.crc");
            return;
        }
    }
    total.files += uploads * (2 + identification_crc);
    run.sd_phase = "sleephq_oximetry";
    auto pending = [&](const OxiExport::File &) {
        ++oximetry_files;
        return SleepHqOximetry::VisitResult::Confirmed;
    };
    if (!selected_oximetry(ox_account(false, account), config.oximetry_source, "", "",
                            config.prefer_bin, true, pending, run)) fail("oximetry_inventory");
    total.files += oximetry_files;
}

using CatalogTargets = std::initializer_list<CatalogTarget *>;

static bool prepare_backlog(CatalogTargets targets, const EdfCatalog::Changes &changes,
                            bool incremental, bool files_changed, uint32_t sources,
                            uint32_t session_files, uint32_t files_revision) {
    const auto &catalog = changes.catalog;
    uint32_t keep_counts = backlog_entry_count;
    if (!incremental || session_files != backlog_session_files_revision) keep_counts = 0;
    else if (sources != backlog_source_revision) keep_counts = EdfCatalog::Sources::retained_prefix(backlog_source_revision);
    if (catalog.entries > backlog_entry_count) {
        void *grown = aircannect::Memory::realloc_large(backlog_entries,
            catalog.entries * sizeof(BacklogEntry), catalog.entries <= 128);
        if (!grown) {
            for (auto *target : targets) target->fail("backlog_alloc");
            return true;
        }
        backlog_entries = static_cast<BacklogEntry *>(grown);
        memset(backlog_entries + backlog_entry_count, 0,
               (catalog.entries - backlog_entry_count) * sizeof(BacklogEntry));
        backlog_entry_count = catalog.entries;
    }
    bool months_changed = false;
    for (auto *target : targets) {
        target->invalidate = !incremental || files_changed ||
            target->total.config_revision != backlog_revisions[size_t(target->engine.id)];
        if (target->invalidate) {
            for (uint32_t i = 0; i < backlog_entry_count; ++i) target->at(i) = Receipt::Unknown;
        } else if (target->changes) {
            months_changed |= target->changes->months.any();
        }
    }
    for (uint32_t i = keep_counts; i < backlog_entry_count; ++i)
        backlog_entries[i].recording_files = 0;
    for (uint32_t i = 0; i < changes.count; ++i) {
        if (changes.indexes[i] < backlog_entry_count)
            backlog_entries[changes.indexes[i]] = {};
    }
    // One pass over loaded catalog rows regardless of destination count.
    if (months_changed && !EdfCatalog::visit_loaded(catalog.generation,
            [&](uint32_t i, const EdfCatalog::Entry &entry) {
                for (auto *target : targets)
                    if (!target->invalidate && target->changed(entry)) target->at(i) = Receipt::Unknown;
                return true;
            })) return false;

    for (auto *target : targets) {
        if (target->changes) target->changes->months.reset();
        backlog_revisions[size_t(target->engine.id)] = target->total.config_revision;
    }
    backlog_receipt_writes = ExportRecords::writes;
    backlog_catalog_generation = catalog.generation;
    backlog_files_revision = files_revision;
    backlog_source_revision = sources;
    backlog_session_files_revision = session_files;
    return true;
}

static void count_session(CatalogTargets targets, uint32_t index, SdStorage::Reader &observations) {
    auto &files = backlog_entries[index].recording_files;
    bool read = false;
    for (auto *target : targets) {
        if (!target->total.known) continue;
        auto &receipt = target->at(index);
        if (receipt == Receipt::Unknown) target->restore(index);
        read |= receipt == Receipt::Unknown || (receipt == Receipt::Recording && !files);
    }
    EdfCatalog::Entry entry{};
    if (read && !storage.run([&](fs::FS &) { return EdfCatalog::read(index, entry); })) {
        for (auto *target : targets)
            if (target->total.known) target->fail("catalog_read");
        return;
    }
    bool observed = false;
    for (auto *target : targets) {
        auto &total = target->total;
        if (!total.known) continue;
        auto &receipt = target->at(index);
        if (receipt == Receipt::Unknown)
            receipt = entry.recording_ready() ? target->inspect(entry) : Receipt::Waiting;
        switch (receipt) {
            case Receipt::Unknown:
            case Receipt::Complete: continue;
            case Receipt::Waiting: ++total.waiting_sessions; continue;
            case Receipt::Confirming: ++total.sessions; continue;
            case Receipt::Roots:
            case Receipt::Recording:
                ++total.sessions;
                ++target->uploads;
                break;
        }
        if (receipt == Receipt::Roots) continue;
        if (!files && !observed) {
            observed = true;
            uint8_t sidecars = 0;
            if (EdfCatalog::Sources::sidecar_count(storage, index, entry, observations, sidecars))
                files = EdfCatalog::SESSION_FILE_COUNT + sidecars;
        }
        // Keep confirmed receipts while the recorder finishes its audit.
        if (!files) target->fail(EdfCatalog::Sources::ready() ? "source_inventory_read" : nullptr);
        total.files += files;
    }
}

// A pending turn keeps the worker's SD ticket for the count, ahead of
// receipt cleanup. An interrupted count requests another turn explicitly.
static bool refresh_catalog(CatalogTargets targets) {
    static WorkProgress progress;
    bool enabled = false, settings_changed = false;
    for (auto *target : targets) {
        const auto &engine = target->engine;
        const auto settings = engine.settings();
        enabled |= settings.enabled;
        target->total.config_revision = settings.revision;
        target->total.known = settings.enabled;
        settings_changed |= target->total.config_revision != backlog_revisions[size_t(engine.id)];
    }
    if (!enabled) {
        progress = {};
        ox_deadline = 0;
        __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
        storage.end();
        return true;
    }
    if (ox_queue.changed()) request_backlog_refresh();
    const auto files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    const auto sources = EdfCatalog::Sources::revision();
    const auto session_files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    EdfCatalog::Changes changes;
    const bool incremental = EdfCatalog::changes_since(backlog_catalog_generation, changes);
    const auto &catalog = changes.catalog;
    if (!__atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE) && !settings_changed &&
        sources == backlog_source_revision && session_files == backlog_session_files_revision &&
        catalog.generation == backlog_catalog_generation &&
        files_revision == backlog_files_revision && backlog_receipt_writes == ExportRecords::writes) return true;
    if (uxQueueMessagesWaiting(request_queue) || !catalog.ready ||
        !AirSenseState::device_standby()) return true;
    if (!storage.begin()) return false;
    const auto interrupted = [] {
        storage.end();
        request_backlog_refresh();
        return false;
    };
    RunContext run{};
    run.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    run.trace_sd = Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG;
    run.sd_phase = "sessions";
    __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
    const bool files_changed = __atomic_exchange_n(&backlog_files_changed, false, __ATOMIC_ACQ_REL) ||
        files_revision != backlog_files_revision;
    if (files_changed) roots_cached = false;

    for (auto *target : targets) {
        auto &total = target->total;
        total.catalog_generation = catalog.generation;
        total.files_revision = files_revision;
        total.known = total.known && target->configure();
        if (total.known) {
            run.section = target->engine.section;
            run.config_revision = total.config_revision;
        }
    }
    if (!prepare_backlog(targets, changes, incremental, files_changed, sources, session_files, files_revision))
        return interrupted();

    SdStorage::Reader observations;
    const auto counting = [&] {
        return std::any_of(targets.begin(), targets.end(), [](auto *t) { return t->total.known; });
    };
    for (uint32_t i = 0; i < catalog.entries && counting(); ++i) {
        uint32_t rate;
        if (progress.sample(millis(), i, rate))
            Log::logf(CAT_EXPORT, LOG_INFO, "backlog sessions=%u/%u rate=%u sessions/h\n",
                      progress.frontier, catalog.entries, rate);
        if (uxQueueMessagesWaiting(request_queue) || TaskCoordination::runtime.activity().background_paused() ||
            run_aborted(&run)) return interrupted();
        count_session(targets, i, observations);
        const bool aborted = run_aborted(&run);
        if (aborted && !storage.valid()) backlog_entries[i].destinations = {};
        for (auto *target : targets) target->seal(i, aborted);
        if (aborted) return interrupted();
    }
    observations.close();
    for (auto *target : targets) target->release();
    int identification_crc = -1;
    for (auto *target : targets) {
        if (!target->total.known) continue;
        run.section = target->engine.section;
        run.config_revision = target->total.config_revision;
        target->finish(run, identification_crc);
        if (run.storage_yielded || !storage.valid()) break;
    }
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    const bool stale = std::any_of(targets.begin(), targets.end(), [](const auto *target) {
        return Config::revision(target->engine.section) != target->total.config_revision;
    });
    if (!storage.valid() || !current.ready || current.generation != catalog.generation ||
        EdfCatalog::Sources::revision() != sources ||
        SdStorage::files_revision(SdStorage::FileScope::SessionFiles) != session_files ||
        SdStorage::files_revision(SdStorage::FileScope::Export) != files_revision || stale) {
        // An interrupted marker read is not evidence that the marker is absent.
        for (uint32_t i = 0; i < backlog_entry_count; ++i)
            backlog_entries[i].destinations = {};
        roots_cached = false;
        return interrupted();
    }
    if (run.storage_yielded) return interrupted();
    storage.end();
    for (auto *target : targets) target->publish();
    if (run.trace_sd) Log::logf(CAT_EXPORT, LOG_DEBUG, "Backlog finished sessions=%u/%u\n", catalog.entries, catalog.entries);
    progress = {};
    publish_change();
    return true;
}

static bool refresh_backlog() {
    SmbInventory smb;
    SleepHqInventory shq;
    return refresh_catalog({&smb, &shq});
}

template <typename T>
static void publish_run_outcome(const EngineAdapter &engine, const T &result, bool success) {
    auto *mux = engine.published.mux;
    auto &finished = engine.published.value.last_run;
    const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(mux);
    capture_run_outcome(finished, result, success, epoch);
    portEXIT_CRITICAL(mux);
    publish_change();
}

static void record_backfill_outcome(const Request &request, bool success, bool interrupted,
                                    bool supplement, const char *error) {
    auto &work = coordinator.backfill[size_t(request.engine)];
    const auto &engine = *engine_adapter(request.engine);
    const auto settings = engine.settings();
    if (!settings.automatic || !settings.enabled || settings.revision != request.config_revision) return;
    work.completed(engine.schedule, request, success, interrupted, supplement, error, millis());
    if (!success && !interrupted && !work.blocked && (work.pending || work.retry_oximetry) && work.delay_ms)
        Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Backfill deferred %lus: %s\n",
                  engine_name(engine.id), (unsigned long)(work.delay_ms / 1000), error);
}

template <typename T>
static RunResult run_logged(const Request &request,
                             bool (*run)(const Request &, RunContext &),
                             void (*snapshot)(T &), bool generic_error = true) {
    const char *name = engine_name(request.engine);
    const auto &engine = *engine_adapter(request.engine);
    const auto section = engine.section;
    const uint32_t config_revision = request.config_revision;
    if (request_aborted(request)) {
        return RunResult::Finished;
    }
    const uint32_t started = millis();
    Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Sync started reason=%s wait=%lums\n", name,
              request.action == Action::Repair ? "repair" : request.kind == RequestKind::Retry ? "retry" :
              request.kind == RequestKind::PostTherapy ? "post_therapy" :
              request.kind == RequestKind::Oximetry ? "oximetry" :
              request.kind == RequestKind::IdleBackfill ? "idle_backfill" : "manual",
              (unsigned long)(started - request.queued_ms));
    RunContext context = {};
    context.trace_sd = Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG;
    context.generation = request.generation;
    context.request = &request;
    context.section = section;
    context.config_revision = config_revision;
    context.progress = &begin_export_progress(request);
    context.progress->watch.attempt();
    note_export_progress(*context.progress, "admission", "working");
    storage.set_io_observer(export_storage_wait, &context);
    const auto *retry = engine.schedule.retry;
    const bool supplement = request.kind == RequestKind::Retry && retry && retry->job.supplement;
    const bool success = run(request, context);
    if (Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG)
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] network without SD=%llums attempt=%lums\n",
            name, (unsigned long long)(context.network_us / 1000), (unsigned long)(millis() - started));
    storage.set_io_observer(nullptr, nullptr);
    check_export_progress(context);
    T result;
    snapshot(result);
    record_backfill_outcome(request, success, run_interrupted(context), supplement, result.last_error);
    const bool retry_pending = retry && retry->job.pending;
    if (!success && !run_interrupted(context) && result.state == State::Error &&
        !(retry_pending && retry->job.waiting_for_heap))
        publish_run_outcome(engine, result, false);
    if (success && result.state != State::Disabled) {
        context.progress_step = UINT64_MAX;
        advance_export(context, 0, "complete");
    }
    if (retry_pending)
        note_export_progress(*context.progress, context.progress->phase, "retry_backoff", true);
    else if (!context.storage_yielded)
        context.progress->active = false;
    if (!success && (generation_aborted(request.generation) || !storage.valid() ||
                     Config::revision(section) != config_revision)) {
        Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Sync interrupted: %s\n", name,
                  Config::revision(section) != config_revision ? "configuration changed" :
                  generation_aborted(request.generation) ? "therapy started" : "storage changed");
    } else if (!success && context.storage_yielded) {
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Restarting sync attempt phase=%s reason=%s client=%s queued_ms=%lu\n",
            name, context.yield_phase ? context.yield_phase : context.progress->phase,
            context.yield_reason.reason ? context.yield_reason.reason : "-",
            context.yield_reason.client[0] ? context.yield_reason.client : "-", (unsigned long)request.queued_ms);
    } else if (!success) {
        if (generic_error)
            Log::logf(CAT_EXPORT, LOG_ERROR, "[%s] Sync failed: %s\n", name, result.last_error);
    } else if (result.state == State::Disabled) {
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Sync skipped: disabled\n", name);
    } else {
        char reused[64];
        if constexpr (std::is_same<T, SleepHqStatus>::value)
            snprintf(reused, sizeof(reused), "attached=%u present=%u", result.files_attached, result.files_skipped);
        else
            snprintf(reused, sizeof(reused), "skipped=%u", result.files_skipped);
        Log::logf(CAT_EXPORT, LOG_INFO,
                  "[%s] Sync complete uploaded=%u %s bytes=%llu elapsed=%ums\n",
                  name, result.files_uploaded, reused,
                  (unsigned long long)result.bytes_uploaded, (unsigned)(millis() - started));
    }
    Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Worker stack minimum free=%u/%u bytes\n",
              name, (unsigned)uxTaskGetStackHighWaterMark(nullptr),
              (unsigned)EXPORT_TASK_STACK);
    return !success && context.storage_yielded ? RunResult::Yielded : RunResult::Finished;
}

constexpr RetryHooks sleephq_hooks{sleephq_retry, reset_sleephq_retry, set_sleephq_retry};
constexpr uint8_t SYNC_CHECK_ACTIONS = (1u << unsigned(Action::Sync)) |
                                      (1u << unsigned(Action::Check));
constexpr EngineAdapter engines[] = {
    {Engine::Smb, Config::Section::Smb, SYNC_CHECK_ACTIONS,
     &AirBridgeConfig::smb_enabled, &AirBridgeConfig::smb_auto_after_therapy,
     [](const auto &cfg) { return !cfg.smb_endpoint.isEmpty(); },
     {status, status_mux}, check_smb,
     [](const Request &request) { return run_logged(request, run_smb, get_status); },
     {PostScope::SessionAndStr, smb_retry_delay, "smb_access_denied", nullptr, OximetryScope::All}, refresh_backlog},
    {Engine::SleepHq, Config::Section::SleepHq,
     SYNC_CHECK_ACTIONS | (1u << unsigned(Action::Repair)),
     &AirBridgeConfig::sleephq_enabled, &AirBridgeConfig::sleephq_auto_after_therapy,
     [](const auto &cfg) { return !cfg.sleephq_client_id.isEmpty() && !cfg.sleephq_client_secret.isEmpty(); },
     {sleephq_status, sleephq_status_mux}, check_sleephq,
     [](const Request &request) {
         return run_logged(request, run_sleephq, get_sleephq_status, false);
     },
     {PostScope::Session, sleephq_retry_delay, nullptr, &sleephq_hooks, OximetryScope::Selected}, refresh_backlog},
};
static_assert([] {
    for (size_t i = 0; i < size_t(Engine::Count); ++i)
        if (size_t(engines[i].id) != i ||
            engines[i].supports(Action::Check) != bool(engines[i].check_connection)) return false;
    return true;
}(), "Register each export destination once in Engine order");

// SMB and SleepHQ count in the same catalog pass. A destination with
// a different source can supply its own inventory without a new worker.
static bool refresh_inventories() {
    for (const auto &engine : engines) {
        const bool shared = std::any_of(std::begin(engines), &engine,
            [&](const auto &prior) { return prior.inventory == engine.inventory; });
        if (!shared && !engine.inventory()) return false;
    }
    return true;
}

static void refresh_retries() {
    for (const auto &engine : engines) {
        const auto *retry = engine.schedule.retry;
        if (!retry) continue;
        const auto revision = Config::revision(engine.section);
        const auto &job = retry->job;
        auto &progress = export_progress[size_t(engine.id)];
        if (job.config_revision != revision) {
            progress.active = false;
            const bool failed = job.pending || job.blocked;
            retry->reset(revision);
            if (failed && __atomic_load_n(&engine.published.value.state, __ATOMIC_ACQUIRE) == State::Error)
                engine.set_state(State::Idle, nullptr);
        }
        if (!progress.active || !job.pending) continue;
        const bool backoff = int32_t(job.due_ms - millis()) > 0;
        const char *wait = export_conditions().wait(nullptr, backoff);
        note_export_progress(progress, progress.phase, wait ? wait : "queued", wait != nullptr);
    }
}

static bool take_retry(Request &request, uint32_t &wait_ms) {
    for (const auto &engine : engines) {
        if (!engine.schedule.retry_pending()) continue;
        const auto &retry = *engine.schedule.retry;
        const auto &job = retry.job;
        const auto remaining = int32_t(job.due_ms - millis());
        if (remaining > 0) {
            wait_ms = std::min(wait_ms, uint32_t(remaining));
            continue;
        }
        const auto settings = engine.settings();
        if (!engine.supports(job.action) || !settings.enabled || settings.revision != job.config_revision ||
            !export_conditions().can_sync() || busy() || foreground_busy()) continue;
        if (job.waiting_for_heap && !aircannect::TlsMemory::admission().available) {
            retry.postpone(ExportRetry::HeapCheckMs);
            wait_ms = std::min(wait_ms, ExportRetry::HeapCheckMs);
            continue;
        }
        request = {};
        request.kind = RequestKind::Retry;
        request.engine = engine.id;
        request.action = job.action;
        copy_text(request.entry.therapy_day, sizeof(request.entry.therapy_day), job.therapy_day);
        copy_text(request.from_day, sizeof(request.from_day), job.from_day);
        copy_text(request.to_day, sizeof(request.to_day), job.to_day);
        request.config_revision = job.config_revision;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.queued_ms = millis();
        engine.set_state(State::Pending, nullptr);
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
    if (done || !SdStorage::local_access_allowed() || !AirSenseState::device_standby()) return false;
    if (!storage.begin()) return false;
    if (select_next) {
        char next[sizeof(account)]{};
        SdStorage::Reader root;
        bool complete = false;
        if (root.open(storage, "/airbridge", true)) {
            for (;;) {
                SdStorage::Reader::Entry entry; bool end;
                if (!root.next(entry, end)) break;
                if (end) { complete = true; break; }
                if (!entry.directory || strlen(entry.name) != 12 ||
                    (strncmp(entry.name, "smb_", 4) && strncmp(entry.name, "shq_", 4)) ||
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

static void schedule_destinations(bool startup = false) {
    for (const auto &engine : engines) {
        if (startup) TaskCoordination::watch(engine.section);
        auto &work = coordinator.backfill[size_t(engine.id)];
        if (!startup && work.revision == Config::revision(engine.section)) continue;
        const auto settings = engine.settings();
        work = {};
        work.revision = settings.revision;
        if (startup || __atomic_load_n(&engine.published.value.state, __ATOMIC_ACQUIRE) == State::Error)
            engine.set_state(settings.enabled ? State::Idle : State::Disabled);
        if (!settings.scheduled() || !engine.supports(Action::Sync)) continue;
        work.pending = true;
        work.check_on_start = engine.supports(Action::Check);
        if (startup && !coordinator.startup_until) coordinator.start(millis());
    }
}

static bool take_startup_check(Request &request, uint32_t &wait_ms) {
    for (const auto &engine : engines) {
        auto &work = coordinator.backfill[size_t(engine.id)];
        if (!work.check_on_start) continue;
        if (work.revision != Config::revision(engine.section)) continue;
        if (work.blocked || !work.due(millis(), wait_ms)) continue;
        const auto generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        if (!export_conditions().can_sync() || busy() || foreground_busy() || TaskCoordination::runtime.updating()) return false;
        if (__atomic_exchange_n(&check_pending, true, __ATOMIC_ACQ_REL)) return false;
        if (generation_aborted(generation)) {
            __atomic_store_n(&check_pending, false, __ATOMIC_RELEASE);
            return false;
        }
        request = {};
        request.kind = RequestKind::Startup;
        request.action = Action::Check;
        request.engine = engine.id;
        request.generation = generation;
        request.config_revision = work.revision;
        request.queued_ms = millis();
        set_check(engine.id, request.generation, CheckState::Pending, request.config_revision);
        return true;
    }
    return false;
}

static bool defer_startup_inventory(uint32_t &wait_ms) {
    if (!coordinator.startup_until) return false;
    const bool ready = EdfCatalog::Sources::ready() || EdfCatalog::Sources::failed();
    return coordinator.defer_inventory(EdfReport::activity(), ready, millis(), wait_ms);
}

static bool take_idle_backfill(Request &request, uint32_t &wait_ms) {
    if (!coordinator.has_backfill()) return false;
    const auto conditions = export_conditions();
    const auto reports = EdfReport::activity();
    const uint32_t now = millis();
    const bool eligible = conditions.can_sync() && !conditions.readers && !busy() &&
        !conditions.tasks.updating && !coordinator.foreground_busy(TaskCoordination::runtime.activity(reports), now);
    if (!coordinator.quiet(eligible, reports.recent_request, now, wait_ms)) return false;
    for (const auto &engine : engines) {
        auto &work = coordinator.backfill[size_t(engine.id)];
        if (!work.pending || work.check_on_start) continue;
        const auto settings = engine.settings();
        if (!settings.scheduled() || !engine.supports(Action::Sync)) continue;
        const uint32_t revision = settings.revision;
        if (work.revision != revision) continue;
        if (!work.allows(engine.schedule, RequestKind::IdleBackfill, revision)) continue;
        if (!work.due(now, wait_ms)) continue;
        portENTER_CRITICAL(engine.published.mux);
        Backlog counts = engine.published.value.backlog;
        portEXIT_CRITICAL(engine.published.mux);
        validate_backlog(counts, engine.section);
        if (!counts.known || counts.error[0]) {
            // An unavailable catalog or a pending SD turn will wake us.
            if (counts.error[0]) {
                request_backlog_refresh();
                work.since_ms = now;
                work.delay_ms = export_retry_delay(0);
                wait_ms = std::min(wait_ms, work.delay_ms);
            }
            continue;
        }
        if (!counts.files) {
            work.pending = false;
            continue;
        }
        request = {};
        request.kind = RequestKind::IdleBackfill;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.config_revision = revision;
        request.queued_ms = now;
        coordinator.idle = false;
        return true;
    }
    return false;
}

static bool claim_transfer() {
    return TaskCoordination::runtime.try_export(export_conditions().network_ready());
}

static uint32_t backlog_wait(uint32_t wait_ms) {
    if (!ox_deadline) return wait_ms;
    const auto now = time(nullptr);
    if (ox_deadline <= now) return 0;
    return std::min<uint64_t>(wait_ms, uint64_t(ox_deadline - now) * 1000);
}

// One priority order for all destinations. Every wait returns here before
// another turn of cleanup. A freshly queued command wins over inventory.
static bool next_request(Request &request) {
    schedule_destinations();
    refresh_retries();
    uint32_t wait_ms = UINT32_MAX;
    const uint32_t checked = millis();
    if (xQueueReceive(request_queue, &request, 0) == pdTRUE ||
        take_startup_check(request, wait_ms) || take_retry(request, wait_ms)) return true;

    // A network check wakes us on release. Queued requests and a due retry
    // above still preempt a scheduled check at its next HTTPS checkpoint.
    if (TaskCoordination::runtime.activity().background_paused()) {
        storage.end();
        wait_for_work(wait_ms);
        return false;
    }
    const bool deferred = defer_startup_inventory(wait_ms) || foreground_busy();
    if (deferred) storage.end();
    const bool can_retire = !deferred && refresh_inventories();
    if (uxQueueMessagesWaiting(request_queue)) return false;
    if (!deferred && (take_oximetry_request(request, wait_ms) || take_idle_backfill(request, wait_ms))) return true;
    if (can_retire && retire_legacy_receipts()) return false;
    if (wait_ms != UINT32_MAX) wait_ms -= std::min(wait_ms, uint32_t(millis() - checked));
    wait_for_work(deferred ? wait_ms : backlog_wait(wait_ms));
    return false;
}

static void export_task(void *) {
    TaskCoordination::notify_worker.store([] { xTaskNotifyGive(export_task_handle); });
    storage.set_admission_notify([](void *) { TaskCoordination::changed(); });

    while (true) {
        Request request;
        if (!next_request(request)) continue;
        storage.end(); // Withdraw any pending maintenance ticket before network/report waits.
        coordinator.idle = false;
        if (request.generation !=
            __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
            continue;
        }
        if (request.action == Action::Check) {
            while (!generation_aborted(request.generation)) {
                if (request.kind == RequestKind::Startup && (foreground_busy() || !export_conditions().can_sync())) {
                    set_check(request.engine, request.generation, CheckState::NotRun, request.config_revision);
                    __atomic_store_n(&check_pending, false, __ATOMIC_RELEASE);
                    break;
                }
                if (claim_transfer()) {
                    run_check(request);
                    break;
                }
                wait_for_work();
            }
            TaskCoordination::runtime.end_export();
            continue;
        }
        const auto offline = [&] {
            return (WiFi.status() != WL_CONNECTED || AirSenseState::rop() < 0) && !request_aborted(request);
        };
        if (request.kind != RequestKind::IdleBackfill && offline()) {
            do {
                const bool blocked = TaskCoordination::runtime.activity().background_paused() || foreground_busy();
                if (blocked) storage.end();
                else refresh_inventories();
                // Counting can itself wait for SD and consume the network hint.
                if (offline()) wait_for_work(blocked ? UINT32_MAX : backlog_wait(UINT32_MAX));
            } while (offline());
            storage.end();
        }
        if (request_aborted(request)) {
            settle_request(request);
            continue;
        }

        if (request.kind == RequestKind::PostTherapy && request.entry.file_prefix[0]) {
            uint32_t preparation = 0;
            const uint32_t started = millis();
            while (!request_aborted(request) && uint32_t(millis() - started) < 60000 &&
                   EdfReport::preparation_pending(request.entry.therapy_day, preparation)) {
                const uint32_t elapsed = millis() - started;
                if (elapsed < 60000) wait_for_work(60000 - elapsed);
            }
        }
        if (request_aborted(request)) {
            settle_request(request);
            continue;
        }
        request_backlog_refresh();

        initialize_export_progress(request);
        for (const auto &engine : engines) {
            if (generation_aborted(request.generation)) break;
            Request selected;
            if (!select_export_request(request, engine, selected)) continue;
            auto &progress = begin_export_progress(selected);
            progress.queued = false;
            while (!request_aborted(selected)) {
                const auto conditions = export_conditions();
                const bool ready = conditions.network_ready() &&
                    (selected.kind == RequestKind::Manual || !foreground_busy());
                check_waiting_exports(conditions);
                const char *wait = conditions.wait();
                note_export_progress(progress, "admission", wait ? wait : "storage_busy", wait != nullptr);
                if (selected.kind == RequestKind::IdleBackfill &&
                    (!conditions.can_sync() || conditions.readers ||
                     uxQueueMessagesWaiting(request_queue) || !ready)) break;
                if (!ready) storage.end();
                if (!ready || !storage.begin()) {
                    wait_for_work();
                    continue;
                }
                if (selected.kind != RequestKind::Manual && foreground_busy()) {
                    storage.end();
                    continue;
                }
                if (!claim_transfer()) {
                    storage.end();
                    const bool idle = selected.kind == RequestKind::IdleBackfill;
                    if (!idle) {
                        do {
                            wait_for_work();
                        } while (!request_aborted(selected) && export_conditions().can_sync() &&
                                 TaskCoordination::runtime.updating());
                    }
                    TaskCoordination::runtime.end_export();
                    if (idle) break;
                    continue;
                }
                const RunResult result = engine.run(selected);
                TaskCoordination::runtime.end_export();
                const bool yielded = result == RunResult::Yielded && storage.valid() &&
                    !request_aborted(selected);
                storage.end();
                if (!yielded) break;
            }
            storage.end();
            if (request_aborted(selected) && !engine.schedule.retry_pending()) progress.active = false;
        }
        settle_request(request);
    }
}

}  // namespace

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
    if (request_queue || !SdStorage::mounted()) return;
    request_queue = xQueueCreate(4, sizeof(Request));
    schedule_destinations(true);
    BaseType_t created = pdFAIL;
    if (request_queue && aircannect::Memory::psram_available()) {
        created = xTaskCreatePinnedToCoreWithCaps(
            export_task, "export", EXPORT_TASK_STACK, nullptr, 1,
            &export_task_handle, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (request_queue && created != pdPASS) {
        export_task_handle = nullptr;
        created = xTaskCreatePinnedToCore(
            export_task, "export", EXPORT_TASK_STACK, nullptr, 1,
            &export_task_handle, 0);
    }
    if (!request_queue || created != pdPASS) {
        for (const auto &engine : engines)
            engine.set_state(State::Error, "task_initialization_failed");
        Log::logf(CAT_EXPORT, LOG_ERROR, "Task initialization failed\n");
        return;
    }
}

void therapy_started() {
    const uint32_t generation = __atomic_add_fetch(&abort_generation, 1, __ATOMIC_ACQ_REL);
    if (request_queue) xQueueReset(request_queue);
    request_backlog_refresh();
    const bool checking = __atomic_exchange_n(&check_pending, false, __ATOMIC_ACQ_REL);
    for (const auto &engine : engines) {
        portENTER_CRITICAL(engine.published.mux);
        const CheckStatus check = engine.published.value.check;
        if (engine.published.value.state == State::Pending || engine.published.value.state == State::Working)
            engine.published.value.state = State::Idle;
        portEXIT_CRITICAL(engine.published.mux);
        if (checking && (check.state == CheckState::Pending || check.state == CheckState::Working))
            set_check(engine.id, generation, CheckState::Failed, check.config_revision, "preempted");
    }
    publish_change();
}

bool request_post_therapy(const EdfCatalog::Entry &entry) {
    if (!request_queue || AirSenseState::rop() == 1) return false;
    Config::Guard guard;
    Request request = {};
    request.kind = RequestKind::PostTherapy;
    request.engine = Engine::Count;
    request.action = Action::Sync;
    request.entry = entry;
    request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    request.queued_ms = millis();

    // A worker on the other core can finish before xQueueSend returns.
    // Stage Pending first, leaving live transfers and errors untouched.
    std::array<State, size_t(Engine::Count)> previous;
    previous.fill(State::Unsupported);
    size_t targets = 0;
    for (const auto &engine : engines) {
        if (!engine.accepts_post(entry)) continue;
        ++targets;
        if (!entry.file_prefix[0] && targets == 1) {
            request.engine = engine.id;
            request.config_revision = Config::revision(engine.section);
        }
        auto &state = engine.published.value.state;
        portENTER_CRITICAL(engine.published.mux);
        if ((state == State::Idle || state == State::Disabled) &&
            request.generation == __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
            previous[size_t(engine.id)] = state;
            __atomic_store_n(&state, State::Pending, __ATOMIC_RELEASE);
        }
        portEXIT_CRITICAL(engine.published.mux);
    }
    if (!targets) return true;
    if (targets > 1) request.engine = Engine::Count;
    if (!request_aborted(request) && xQueueSend(request_queue, &request, 0) == pdTRUE) {
        publish_change();
        TaskCoordination::changed();
        return true;
    }

    for (const auto &engine : engines) {
        const auto prior = previous[size_t(engine.id)];
        if (prior == State::Unsupported) continue;
        auto &state = engine.published.value.state;
        portENTER_CRITICAL(engine.published.mux);
        if (state == State::Pending &&
            request.generation == __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE))
            __atomic_store_n(&state, prior, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(engine.published.mux);
    }
    publish_change();
    return false;
}

static const char *enqueue_request(Engine id, Action action,
                                   const char *from, const char *to) {
    const auto *engine = engine_adapter(id);
    if (!engine) return "invalid_engine";
    if (!engine->supports(action)) return "unsupported_action";
    const bool check = action == Action::Check;
    if (!request_queue) return "unavailable";
    if (AirSenseState::rop() == 1) return "not_idle";
    if (__atomic_load_n(&check_pending, __ATOMIC_ACQUIRE)) return "busy";
    if (check && __atomic_exchange_n(&check_pending, true, __ATOMIC_ACQ_REL))
        return "busy";
    Request request = {};
    request.kind = RequestKind::Manual;
    request.engine = id;
    request.action = action;
    request.generation =
        __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    request.config_revision = Config::revision(engine->section);
    request.queued_ms = millis();
    copy_text(request.from_day, sizeof(request.from_day), from);
    copy_text(request.to_day, sizeof(request.to_day), to);
    if (check) set_check(id, request.generation, CheckState::Pending, request.config_revision);
    else engine->set_state(State::Pending, nullptr);
    if (xQueueSend(request_queue, &request, 0) != pdTRUE) {
        if (check) {
            set_check(id, request.generation, CheckState::NotRun, request.config_revision);
            __atomic_store_n(&check_pending, false, __ATOMIC_RELEASE);
        } else engine->set_state(State::Error, "queue_full");
        return "queue_full";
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
    const char *reason = !valid(from) || !valid(to) || (!from[0] && to[0]) ||
        strcmp(from, to) > 0 || (action != Action::Repair && (from[0] || to[0]))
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

static void validate_backlog(Backlog &out, Config::Section section) {
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready || !SdStorage::mounted() ||
        out.config_revision != Config::revision(section) ||
        out.catalog_generation != catalog.generation ||
        out.files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) out = {};
}

uint32_t revision() {
    return __atomic_load_n(&status_revision, __ATOMIC_ACQUIRE);
}

PublicationStamp publication_stamp() {
    PublicationStamp stamp{revision(), EdfCatalog::revision(),
        SdStorage::files_revision(SdStorage::FileScope::Export), WiFiSetup::revision(),
        {}, Arbiter::get_state(), AirSenseState::rop(), SdStorage::mounted(), SdStorage::local_access_allowed(),
        __atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE),
        __atomic_load_n(&check_pending, __ATOMIC_ACQUIRE), TaskCoordination::runtime.activity().foreground(false)};
    for (const auto &engine : engines)
        stamp.config[size_t(engine.id)] = Config::revision(engine.section);
    return stamp;
}

bool busy() {
    if (request_queue && uxQueueMessagesWaiting(request_queue)) return true;
    if (__atomic_load_n(&check_pending, __ATOMIC_ACQUIRE)) return true;
    for (const auto &engine : engines) {
        const State state = __atomic_load_n(&engine.published.value.state, __ATOMIC_ACQUIRE);
        if (state == State::Pending || state == State::Working) return true;
    }
    return false;
}

static State configured_state(State state, bool enabled) {
    if (state == State::Pending || state == State::Working) return state;
    if (!enabled) return State::Disabled;
    return state == State::Disabled ? State::Idle : state;
}

static void read_status(const EngineAdapter &engine, Status &out, ImportStatus *imports = nullptr) {
    const auto &published = engine.published;
    portENTER_CRITICAL(published.mux);
    out = published.value;
    if (imports && published.imports) *imports = *published.imports;
    portEXIT_CRITICAL(published.mux);
    const auto settings = engine.settings();
    out.state = configured_state(out.state, settings.enabled);
    out.has_files = out.state == State::Working || out.last_sync_epoch ||
        out.files_seen || out.files_uploaded || out.files_skipped;
    if (out.check.config_revision != settings.revision) out.check = {};
    validate_backlog(out.backlog, engine.section);
}

void get_status(Status &out) {
    read_status(*engine_adapter(Engine::Smb), out);
}

void get_sleephq_status(SleepHqStatus &out) {
    read_status(*engine_adapter(Engine::SleepHq), out, &out);
}

static const char *action_reason(const EngineAdapter &engine, Action action,
                                 const TaskCoordination::ExportConditions &conditions,
                                 bool enabled, bool configured, bool occupied) {
    if (!engine.supports(action)) return "unsupported_action";
    if (action != Action::Check && !enabled) return "disabled";
    if (auto reason = conditions.blocked(configured)) return reason;
    if (!request_queue) return "unavailable";
    return occupied ? "busy" : nullptr;
}

const char *action_blocked(Engine id, Action action) {
    const auto *engine = engine_adapter(id);
    if (!engine) return "invalid_engine";
    const auto settings = engine->settings();
    return action_reason(*engine, action, export_conditions(), settings.enabled, settings.configured, busy());
}

static const char *backlog_state(const Backlog &backlog, bool configured) {
    if (!configured) return "unconfigured";
    if (!backlog.known) return backlog.error[0] ? "error" : "unknown";
    return !backlog.files && backlog.sessions ? "confirming" : "ready";
}

void Snapshot::capture() {
    Config::Guard guard;
    const auto &cfg = Config::get();
    const auto conditions = export_conditions();
    const bool occupied = busy();
    mounted = conditions.mounted;
    idle = conditions.standby;
    online = conditions.online;
    config_revision = Config::revision();
    endpoint = cfg.smb_endpoint;
    team = cfg.sleephq_team_id;
    device = cfg.sleephq_device_id;
    for (const auto &engine : engines) {
        auto &target = destinations[size_t(engine.id)];
        read_status(engine, target.status, &imports);
        target.enabled = cfg.*engine.enabled;
        target.automatic = cfg.*engine.automatic;
        target.configured = engine.configured(cfg);
        target.sync_blocked = action_reason(engine, Action::Sync, conditions, target.enabled, target.configured, occupied);
        target.check_blocked = action_reason(engine, Action::Check, conditions, target.enabled, target.configured, occupied);
        target.backlog_state = backlog_state(target.status.backlog, target.configured);
    }
}

static uint8_t status_changes(const Status &a, const Status &b) {
    uint8_t fields = 0;
    if (a.state != b.state || a.has_files != b.has_files ||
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
        strcmp(x.import_status, y.import_status) || strcmp(x.error, y.error))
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
    return a.failed_days != b.failed_days || strcmp(a.first_failed_day, b.first_failed_day) ||
        a.invalid_journals != b.invalid_journals || strcmp(a.first_invalid_day, b.first_invalid_day) ||
        a.failed_oximetry_files != b.failed_oximetry_files ||
        strcmp(a.first_failed_oximetry_day, b.first_failed_oximetry_day) ||
        a.files_attached != b.files_attached || a.import_id != b.import_id ||
        strcmp(a.import_status, b.import_status) || a.retry_pending != b.retry_pending ||
        a.retry_at_epoch != b.retry_at_epoch;
}

void Publication::refresh() {
    const auto current = publication_stamp();
    if (observed && current == stamp) return;
    Snapshot next;
    next.capture();
    Fields delta{};
    if (next.endpoint != snapshot.endpoint) delta[size_t(Engine::Smb)] |= EXPORT_META;
    if (next.team != snapshot.team || next.device != snapshot.device) delta[size_t(Engine::SleepHq)] |= EXPORT_META;
    if (import_changes(next.imports, snapshot.imports)) delta[size_t(Engine::SleepHq)] |= EXPORT_RUN;
    bool changed = false;
    for (size_t i = 0; i < delta.size(); ++i) {
        const auto &a = next.destinations[i];
        const auto &b = snapshot.destinations[i];
        delta[i] |= status_changes(a.status, b.status);
        if (a.sync_blocked != b.sync_blocked || a.check_blocked != b.check_blocked) delta[i] |= EXPORT_ACTIONS;
        if (a.backlog_state != b.backlog_state) delta[i] |= EXPORT_BACKLOG;
        changed |= delta[i] != 0;
    }
    if (changed || !observed) {
        snapshot = std::move(next);
        fields = delta;
        if (!++revision) ++revision;
    }
    stamp = current;
    observed = true;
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
bool request_post_therapy(const EdfCatalog::Entry &) { return false; }
bool request_manual(Engine, Action, const char *, const char *, const char **error) {
    if (error) *error = "unsupported";
    return false;
}
void request_backlog_refresh(bool) {}

void get_status(Status &out) {
    out = {};
    out.state = State::Unsupported;
}

void get_sleephq_status(SleepHqStatus &out) {
    out = {};
    out.state = State::Unsupported;
}

}  // namespace ExportSync

#endif

const char *ExportSync::engine_name(Engine engine) {
    static constexpr const char *names[] = {"SMB", "SLEEPHQ"};
    static_assert(sizeof(names) / sizeof(*names) == unsigned(Engine::Count),
                  "Every destination needs a CLI name and HTTP route");
    return engine < Engine::Count ? names[unsigned(engine)] : "UNKNOWN";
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

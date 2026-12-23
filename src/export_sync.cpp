#include "export_sync.h"
#include "work_progress.h"
#include "edf_report.h"

#include "board.h"
#include <string.h>
#include <strings.h>

#if AB_STORAGE_HAS_SDCARD

#include <algorithm>
#include <atomic>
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
#include "edf_recorder.h"
#include "edf_source_observations.h"
#include "export_cleanup.h"
#include "export_month.h"
#include "debug_log.h"
#include "job_progress_watch.h"
#include "live_stream.h"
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
#include "airbridge_ota.h"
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
    uint32_t retry_after_ms;
    uint32_t config_revision;
    Config::Section section;
    // Reservation expiry cannot undo cancellation already observed by I/O.
    bool storage_yielded;
    ExportProgress *progress;
    uint64_t progress_step;
    uint32_t smb_days;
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

struct EngineAdapter {
    Engine id;
    Config::Section section;
    uint8_t actions;
    bool AirBridgeConfig::*enabled;
    bool AirBridgeConfig::*automatic;
    bool (*configured)();
    State *state;
    CheckStatus *check;
    portMUX_TYPE *mux;
    void (*set_state)(State, const char *);
    bool (*check_connection)(RunContext &, char *, size_t);
    RunResult (*run)(const Request &);

    bool supports(Action action) const {
        return action <= Action::Repair && (actions & (1u << unsigned(action)));
    }
};

extern const EngineAdapter engines[];
static const EngineAdapter *engine_adapter(Engine id) {
    for (size_t i = 0; i < size_t(Engine::Count); ++i)
        if (engines[i].id == id) return &engines[i];
    return nullptr;
}

struct SmbConfig {
    char endpoint[161];
    char user[aircannect::AC_STORAGE_SMB_USER_MAX];
    char password[aircannect::AC_STORAGE_SMB_PASSWORD_MAX];
};

static Status status = {true, State::Disabled};
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;
static SleepHqStatus sleephq_status = {true, State::Disabled};
static portMUX_TYPE sleephq_status_mux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t request_queue = nullptr;
static TaskHandle_t export_task_handle = nullptr;
static SdStorage::Session storage;
static volatile uint32_t abort_generation = 1;
static uint32_t status_revision = 0;
static bool check_pending = false;
static bool backlog_refresh = true;
static bool backlog_files_changed = false;
static uint32_t backlog_smb_revision = UINT32_MAX;
static uint32_t backlog_shq_revision = UINT32_MAX;
static uint32_t backlog_catalog_generation = UINT32_MAX;
static uint32_t backlog_files_revision = UINT32_MAX;
enum : uint8_t { SMB_VALID = 1, SHQ_VALID = 2, WAITING = 4, SHQ_PENDING = 8, SMB_PENDING = 16 };
struct BacklogEntry {
    uint8_t recording_files;
    SleepHqSync::PendingFiles shq;
    uint8_t flags;

    void clear_pending(bool smb) {
        flags &= ~(smb ? SMB_PENDING : SHQ_PENDING);
        if (!smb) shq = SleepHqSync::PendingFiles::None;
    }
};
static BacklogEntry *backlog_entries = nullptr;
static uint32_t backlog_entry_count = 0;
static uint32_t backlog_source_revision = UINT32_MAX;
static uint32_t backlog_session_files_revision = UINT32_MAX;
static bool roots_cached = false;
static uint32_t roots_pending = 0;
static uint32_t roots_endpoint = 0;
static uint32_t roots_catalog_generation = 0;

// Only export_task mutates retry policy; published timing lives in its status.
struct SleepHqRetry {
    static constexpr uint32_t HeapCheckMs = 10000;

    uint32_t config_revision;
    uint32_t due_ms;
    uint8_t attempt;
    const char *delay_source;
    bool waiting_for_heap;
    bool pending;
    bool blocked;
    bool supplement;
    char therapy_day[9];
    Action action;
    char from_day[9];
    char to_day[9];
};
static SleepHqRetry sleephq_retry = {};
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
};
static IdleBackfill backfill[size_t(Engine::Count)];
static bool backfill_idle = false;
static uint32_t startup_until = 0;

// Worker-owned diagnostics survive cooperative retries without retaining I/O.
static ExportProgress export_progress[size_t(Engine::Count)];

// Only the export worker advances this state. A queued request alone has
// no claim on the network while it waits for standby, a report or the card.
enum class Transfer : uint8_t { Waiting, Ready, Active };
static std::atomic<Transfer> transfer{Transfer::Waiting};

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
    if (request.kind == RequestKind::PostTherapy) {
        if (request.engine != Engine::Count && request.engine != engine.id) return false;
        if (!(Config::get().*engine.enabled && Config::get().*engine.automatic)) return false;
    } else if (request.engine != engine.id) return false;
    selected = request;
    selected.engine = engine.id;
    if (request.kind == RequestKind::PostTherapy)
        selected.config_revision = Config::revision(engine.section);
    if (engine.id == Engine::Smb && selected.kind != RequestKind::Manual &&
        backfill[size_t(Engine::Smb)].blocked &&
        backfill[size_t(Engine::Smb)].revision == selected.config_revision) return false;
    // A therapy stop takes priority over backoff. Permanent errors still need manual intervention.
    return engine.id != Engine::SleepHq || selected.kind == RequestKind::Manual ||
        selected.kind == RequestKind::Retry ||
        sleephq_retry.config_revision != selected.config_revision ||
        (!sleephq_retry.blocked && (!sleephq_retry.pending || selected.kind == RequestKind::PostTherapy));
}

static void check_waiting_exports() {
    const bool standby = AirSenseState::device_standby();
    const bool local = SdStorage::local_access_allowed();
    const bool network = WiFi.status() == WL_CONNECTED;
    const bool readers = SdStorage::waiting_for_readers();
    for (auto &progress : export_progress) {
        if (!progress.active || !progress.queued) continue;
        if (progress.config_revision != Config::revision(engine_adapter(progress.engine)->section)) {
            progress.active = false;
            continue;
        }
        note_export_progress(progress, "admission",
            !standby ? "standby" : !local ? "usb" : !network ? "network" : readers ? "sd_reader_wait" : "export_queue",
            !standby || !local || !network || readers);
    }
}

static void initialize_export_progress(const Request &request) {
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        const auto &engine = engines[i];
        Request selected;
        if (!select_export_request(request, engine, selected)) continue;
        begin_export_progress(selected).queued = true;
    }
    check_waiting_exports();
}

static void check_export_progress(RunContext &run, const char *wait_reason = nullptr,
                                  const SdStorage::IoEvent *io_event = nullptr) {
    check_waiting_exports();
    if (!run.progress) return;
    const bool standby = AirSenseState::device_standby();
    const bool local = SdStorage::local_access_allowed();
    const bool network = WiFi.status() == WL_CONNECTED;
    const bool actual_sd_wait = io_event && *io_event == SdStorage::IoEvent::Waiting;
    // A queued request's cause is more precise than another reader's wait or
    // the network state observed while this local SD operation is blocked.
    const bool readers = io_event ? *io_event == SdStorage::IoEvent::WaitingForReader : SdStorage::waiting_for_readers();
    aircannect::JobProgressPoint point;
    const auto *source = run.sleephq_progress;
    if (source) point = {run.progress_step + source->checkpoint_step, source->checkpoint_units};
    note_export_progress(*run.progress, source && source->phase ? source->phase : run.progress->phase,
        !standby ? "standby" : !local ? "usb" : wait_reason ? wait_reason :
        !network ? "network" : readers ? "sd_reader_wait" : run.storage_yielded ? "storage_busy" : "working",
        !standby || !local || readers || (!network && !actual_sd_wait), source ? &point : nullptr,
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
    portMUX_TYPE *mux = engine.mux;
    CheckStatus &check = *engine.check;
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

static bool automatic_export_enabled() {
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        const auto &engine = engines[i];
        if (Config::get().*engine.enabled && Config::get().*engine.automatic) return true;
    }
    return false;
}

static bool request_aborted(const Request &request) {
    if (generation_aborted(request.generation)) return true;
    if (request.kind == RequestKind::PostTherapy && request.engine == Engine::Count)
        return !automatic_export_enabled();
    const auto *engine = engine_adapter(request.engine);
    return !engine || Config::revision(engine->section) != request.config_revision;
}

static void invalidate_backlog_entry(uint32_t index, uint8_t mask) {
    if (index < backlog_entry_count) backlog_entries[index].flags &= ~mask;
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
    auto &activity = engine == Engine::Smb ? status.activity : sleephq_status.activity;
    auto *mux = engine == Engine::Smb ? &status_mux : &sleephq_status_mux;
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

static void set_state(State state, const char *error = nullptr) {
    portENTER_CRITICAL(&status_mux);
    __atomic_store_n(&status.state, state, __ATOMIC_RELEASE);
    if (state == State::Pending) status.activity = {};
    if (error) copy_text(status.last_error, sizeof(status.last_error), error);
    else if (state != State::Error) status.last_error[0] = 0;
    portEXIT_CRITICAL(&status_mux);
    publish_change();
}

static void set_sleephq_state(State state, const char *error = nullptr) {
    portENTER_CRITICAL(&sleephq_status_mux);
    __atomic_store_n(&sleephq_status.state, state, __ATOMIC_RELEASE);
    if (state == State::Pending) sleephq_status.activity = {};
    if (error) {
        copy_text(sleephq_status.last_error,
                  sizeof(sleephq_status.last_error), error);
    } else if (state != State::Error) {
        sleephq_status.last_error[0] = 0;
    }
    portEXIT_CRITICAL(&sleephq_status_mux);
    publish_change();
}

static void settle_request(const Request &request) {
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        const auto &engine = engines[i];
        if (request.engine != Engine::Count && request.engine != engine.id) continue;
        auto &progress = export_progress[i];
        if (progress.queued && progress.queued_ms == request.queued_ms &&
            progress.generation == request.generation) {
            progress.queued = false;
            progress.active = false;
        }
        portENTER_CRITICAL(engine.mux);
        if (*engine.state == State::Pending) *engine.state = State::Idle;
        portEXIT_CRITICAL(engine.mux);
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
        storage.yield_requested(run->trace_sd ? &run->yield_reason : nullptr)) {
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
        return uxQueueMessagesWaiting(request_queue) || generation_aborted(run.generation) ||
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
        const bool ready = (run.off_card || !request || WiFi.status() == WL_CONNECTED) &&
                           AirSenseState::device_standby();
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

static bool transfer_smb_file(StorageSmbClient &client, const char *local_path,
                              const RootFileState *root, uint8_t *buffer,
                              size_t buffer_size, RunContext &run,
                              char *error, size_t error_size, const SmbConfig *config,
                              const char *archive_path, bool optional_crc,
                              char (&remote)[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX]) {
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
        if (!client.make_remote_path(archive_path ? archive_path : local_path, remote, sizeof(remote))) {
            remote[0] = 0;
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
        // 84 path bytes leave room for a 20-digit size and both terminators.
        if (strlen(local_path) <= 84) {
            Log::logf(CAT_EXPORT, LOG_DEBUG, "[SMB] uploaded %s bytes=%llu\n",
                      local_path, static_cast<unsigned long long>(sent));
        } else {
            aircannect::log_smb_field(LOG_DEBUG, "uploaded", local_path);
            Log::logf(CAT_EXPORT, LOG_DEBUG, "[SMB] bytes=%llu\n", static_cast<unsigned long long>(sent));
        }
        advance_export(run, UINT64_MAX, "file_complete");
        return true;
    }
}

static bool sync_smb_file(StorageSmbClient &client, const char *local_path,
                          const RootFileState *root, uint8_t *buffer,
                          size_t buffer_size, RunContext &run,
                          char *error, size_t error_size, const SmbConfig *config = nullptr,
                          const char *archive_path = nullptr, bool optional_crc = false) {
    char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX] = {};
    const bool ok = transfer_smb_file(client, local_path, root, buffer, buffer_size, run,
                                      error, error_size, config, archive_path, optional_crc, remote);
    if (!ok && remote[0] && !run_interrupted(run))
        aircannect::log_smb_field(LOG_ERROR, "remote", remote);
    return ok;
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
                                char *error, size_t error_size, bool require_enabled = true) {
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

static Backlog completed_backlog(const RunContext &run, const EdfCatalog::Status &catalog,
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
    const bool smb = run.section == Config::Section::Smb;
    for (uint32_t i = 0; i < backlog_entry_count; ++i)
        backlog_entries[i].clear_pending(smb);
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
    run.smb_days = 0;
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
    if (!snapshot_smb_config(config, error, sizeof(error))) {
        set_state(error[0] ? State::Error : State::Disabled,
                  error[0] ? error : nullptr);
        return !error[0];
    }
    set_state(State::Working);
    advance_export(run, 0, "catalog");

    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        set_state(State::Error, "catalog_not_ready");
        return false;
    }

    size_t buffer_size = UPLOAD_BUFFER_PSRAM;
    uint8_t *buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size, false));
    if (!buffer) {
        buffer_size = UPLOAD_BUFFER_FALLBACK;
        buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size));
    }
    if (!buffer) {
        set_state(State::Error, "upload_buffer_alloc");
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
        EdfCatalog::DayIndex days;
        bool group_days = !single;
        auto confirmed = [&](const EdfCatalog::Entry &entry, uint32_t ordinal) {
            if (!days.visited(ordinal)) return;
            ++run.smb_days;
            Log::logf(CAT_EXPORT, LOG_INFO, "[SMB] DATALOG day complete day=%s\n", entry.therapy_day);
        };
        uint32_t first = catalog.entries;
        const uint32_t candidates = single ? unsigned(request.entry.file_prefix[0] != 0) : catalog.entries;
        for (uint32_t i = candidates; success && i > 0; i--) {
            SmbSource checkpoint{nullptr, false};
            bool changed = false;
            if (!checkpoint.checkpoint(run, nullptr, changed, error, sizeof(error))) {
                success = false;
                break;
            }
            const uint32_t end = i;
            if (!single && skip_complete_month(i, first, true, endpoint_hash(config),
                                               catalog.generation, receipts)) {
                if (days.empty()) continue;
                // A late session can belong to a day ending in a sealed month.
                for (uint32_t j = end; j >= i; --j) {
                    if (!days.visited(j - 1)) continue;
                    EdfCatalog::Entry saved;
                    if (storage.run([&](fs::FS &) { return EdfCatalog::read(j - 1, saved); }))
                        confirmed(saved, j - 1);
                }
                continue;
            }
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
            if (state_marker_exists(config, entry, single ? nullptr : &receipts)) {
                confirmed(entry, ordinal);
                continue;
            }
            invalidate_backlog_entry(ordinal, SMB_VALID);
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
            if (success) {
                if (group_days) group_days = days.mark_first_ready(entry.therapy_day, catalog.generation);
                if (group_days) confirmed(entry, ordinal);
                else Log::logf(CAT_EXPORT, LOG_INFO, "[SMB] DATALOG session complete day=%s session=%s\n",
                               entry.therapy_day, entry.file_prefix);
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
        advance_export(run, 0, "oximetry");
        success = smb_oximetry(config, client, buffer, buffer_size, run, error, sizeof(error));
    }
    if (client.connected()) disconnect(client, run);
    else client.abort_connection();
    heap_caps_free(buffer);
    if (!success || run_interrupted(run)) {
        if (run_interrupted(run)) set_state(State::Idle);
        else set_state(State::Error,
                       error[0] ? error : "smb_sync_failed");
        return false;
    }

    const Backlog completed = request.kind == RequestKind::Oximetry || request.kind == RequestKind::PostTherapy ? Backlog{} :
        completed_backlog(run, catalog, files_revision, waiting_sessions);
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
                                    char *error, size_t error_size, bool require_enabled = true) {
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

static uint32_t export_retry_delay(uint8_t attempt) {
    constexpr uint32_t delays[] = {15 * 60 * 1000UL, 60 * 60 * 1000UL, 6 * 60 * 60 * 1000UL};
    return delays[attempt < 3 ? attempt : 2];
}

static uint32_t sleephq_retry_delay(const char *error, uint8_t attempt, uint32_t retry_after_ms,
                                    const char **source = nullptr) {
    if (retry_after_ms && !strcmp(error, "http_429")) {
        if (source) *source = "Retry-After";
        return retry_after_ms;
    }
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
    if (source) *source = retryable ? "backoff" : "none";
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
                           const char *request = "", uint32_t retry_after_ms = 0) {
    sleephq_retry.waiting_for_heap = !strcmp(error, "tls_heap_guard");
    sleephq_retry.delay_source = "tls_heap";
    const uint32_t delay_ms = sleephq_retry.waiting_for_heap ? SleepHqRetry::HeapCheckMs :
        sleephq_retry_delay(error, sleephq_retry.attempt, retry_after_ms, &sleephq_retry.delay_source);
    if (delay_ms && !sleephq_retry.waiting_for_heap && sleephq_retry.attempt < UINT8_MAX)
        ++sleephq_retry.attempt;
    sleephq_retry.blocked = !delay_ms;
    auto &diagnostics = export_progress[size_t(Engine::SleepHq)];
    if (diagnostics.active)
        note_export_progress(diagnostics, progress.phase ? progress.phase : "admission",
                             delay_ms ? "retry_backoff" : "failed", delay_ms != 0);
    set_sleephq_state(State::Error, error);
    set_sleephq_retry(delay_ms);
    const auto level = delay_ms ? LOG_WARN : LOG_ERROR;
    Log::logf(CAT_EXPORT, level, "[SLEEPHQ] Sync %s: %s\n",
              sleephq_retry.waiting_for_heap ? "deferred" : "failed", error);
    Log::logf(CAT_EXPORT, level, "[SLEEPHQ] day=%s phase=%s import=%lu retry=%lus source=%s attempt=%u\n",
              progress.current_day[0] ? progress.current_day : "-",
              progress.phase ? progress.phase : "admission",
              (unsigned long)progress.import_id, (unsigned long)(delay_ms / 1000),
              sleephq_retry.delay_source, unsigned(sleephq_retry.attempt));
    if (*request) Log::logf(CAT_EXPORT, level, "[SLEEPHQ] request=%s\n", request);
    if (progress.file[0]) Log::logf(CAT_EXPORT, level, "[SLEEPHQ] file=%s\n", progress.file);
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
    if (!snapshot_sleephq_config(config, error, sizeof(error))) {
        if (error[0]) sleephq_failed(error);
        else set_sleephq_state(State::Disabled);
        return !error[0];
    }
    if (!aircannect::TlsMemory::status().installed) {
        sleephq_failed("tls_allocator_install");
        return false;
    }

    set_sleephq_state(State::Working);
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
    uint32_t confirmed_days = 0, failed_days = 0, invalid_journals = 0;
    auto continue_after_date = [&](bool ok) {
        if (ok) {
            if (changes.day_confirmed) {
                ++confirmed_days;
                sleephq_retry.attempt = 0;
            }
            return true;
        }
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
    auto sync_date = [&](const char *day, bool overlap = false) {
        return continue_after_date(step([&] {
            const bool ok = sync.sync_day(storage, day, request.action == Action::Repair,
                run.operation, progress, publish_sleephq_progress, &run, error, sizeof(error), &changes, overlap);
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
        success = sync_date(entry.therapy_day, true);
        if (success && sync.waiting_to_submit()) {
            success = sync_date(sync.processing_day()) && sync_date(entry.therapy_day, true);
        }
    }
    if (success && sync.processing_day()) success = sync_date(sync.processing_day());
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
        if (run_interrupted(run)) set_sleephq_state(State::Idle);
        else sleephq_failed(error[0] ? error : "sleephq_sync_failed",
                            progress, sync.last_request(), sync.retry_after_ms());
        Log::logf(CAT_EXPORT, run.storage_yielded ? LOG_DEBUG : LOG_INFO,
                  "[SLEEPHQ] Partial days=%u uploaded=%u attached=%u present=%u bytes=%llu\n",
                  confirmed_days, progress.files_uploaded, progress.files_attached,
                  progress.files_skipped, (unsigned long long)progress.bytes_uploaded);
        run.sleephq_progress = nullptr;
        return false;
    }

    // A range repair proves only its selected days, never the global queue.
    const Backlog completed = pending_dates || !full_catalog ? Backlog{} :
        completed_backlog(run, catalog, files_revision, waiting_sessions);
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
    bool success = snapshot_smb_config(config, error, error_size, false) &&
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
    return snapshot_sleephq_config(config, error, error_size, false) &&
        SleepHqSync::check_account(config, run.operation, error, error_size, run.retry_after_ms);
}

static bool smb_transport_failure(const char *error) {
    for (const char *prefix : {"dns_", "connect:", "poll:", "service:", "socket_"})
        if (!strncmp(error, prefix, strlen(prefix))) return true;
    return !strcmp(error, "smb_transport") || !strcmp(error, "operation_timeout") || !strcmp(error, "not_connected") ||
           !strcmp(error, "host_not_resolved");
}

static void finish_startup_check(const Request &request, bool success, const char *error,
                                 uint32_t retry_after_ms) {
    auto &work = backfill[size_t(request.engine)];
    if (!work.check_on_start || work.revision != request.config_revision) return;
    if (success) {
        work.check_on_start = work.blocked = false;
        work.delay_ms = work.attempts = 0;
        return;
    }
    if (request.kind != RequestKind::Startup || WiFi.status() != WL_CONNECTED) return;
    const bool heap = !strcmp(error, "tls_heap_guard");
    work.since_ms = millis();
    if (heap) work.delay_ms = SleepHqRetry::HeapCheckMs;
    else if (request.engine == Engine::Smb)
        work.delay_ms = smb_transport_failure(error) ? export_retry_delay(work.attempts) : 0;
    else work.delay_ms = sleephq_retry_delay(error, work.attempts, retry_after_ms);
    work.blocked = !work.delay_ms;
    if (!heap && !work.blocked && work.attempts < 2) ++work.attempts;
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
    } else finish_startup_check(request, success, error, run.retry_after_ms);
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
    uint32_t observed = 0, pending[Count]{}, requested[Count]{}, config[Count]{};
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
        if (sources) sent[size_t(Engine::SleepHq)] = false;
        const auto now = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
        if (now == observed) return sources;
        observed = now;
        return true;
    }
};
static OximetryQueue ox_queue;

static void count_oximetry(Backlog &b, Engine engine, uint32_t account, const char *preference, bool prefer_bin,
                           RunContext &run) {
    const bool smb = engine == Engine::Smb;
    uint32_t count = 0;
    auto pending = [&](const OxiExport::File &) { ++count; return SleepHqOximetry::VisitResult::Confirmed; };
    b.known = smb ? walk_smb_recordings(account, true, [](const OxiExport::File &) { return true; },
                                        run, b.error, sizeof(b.error), count) :
                    selected_oximetry(ox_account(false, account), preference, "", "", prefer_bin, true, pending, run);
    ox_queue.pending[size_t(engine)] = b.known ? count : 0;
    if (!b.known) copy_text(b.error, sizeof(b.error), "oximetry_inventory");
    b.files += count;
}

static bool take_oximetry_request(Request &request) {
    if (!AirSenseState::device_standby()) return false;
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        const auto &engine = engines[i];
        const auto config = Config::revision(engine.section);
        if (backfill[i].check_on_start || !ox_queue.pending[i] ||
            (ox_queue.sent[i] && ox_queue.requested[i] == ox_queue.observed && ox_queue.config[i] == config) ||
            !(Config::get().*engine.enabled && Config::get().*engine.automatic)) continue;
        if (engine.id == Engine::SleepHq && (sleephq_retry.pending || sleephq_retry.blocked)) continue;
        ox_queue.requested[i] = ox_queue.observed;
        ox_queue.config[i] = config;
        ox_queue.sent[i] = true;
        request = {};
        request.kind = RequestKind::Oximetry;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.config_revision = config;
        request.queued_ms = millis();
        return true;
    }
    return false;
}

static uint32_t backlog_receipt_writes = 0;

static bool month_receipts_complete(uint32_t index, void *owner) {
    const bool smb = *static_cast<const bool *>(owner);
    const auto &entry = backlog_entries[index];
    const uint8_t valid = smb ? SMB_VALID : SHQ_VALID;
    return (entry.flags & (valid | WAITING)) == valid &&
        !(entry.flags & (smb ? SMB_PENDING : SHQ_PENDING));
}

static void restore_month(ExportRecords::MonthProof &proof, ExportRecords::SessionReceipts &receipts,
                          uint32_t ordinal, bool smb, uint32_t account, uint32_t generation) {
    if (ordinal < proof.span.end || !proof.inspect(storage, smb, account, ordinal, generation, &receipts)) return;
    if (proof.span.end > backlog_entry_count) return;
    for (uint32_t i = ordinal; i < proof.span.end; ++i) {
        auto &row = backlog_entries[i];
        row.clear_pending(smb);
        row.flags = (row.flags & ~WAITING) | (smb ? SMB_VALID : SHQ_VALID);
    }
}

static void finish_month(const ExportRecords::MonthProof &proof, uint32_t end, bool smb,
                         uint32_t account, uint32_t generation) {
    if (end != proof.span.end || !proof.candidate || ExportRecords::writes != backlog_receipt_writes ||
        backlog_files_revision != SdStorage::files_revision(SdStorage::FileScope::Export))
        return;
    if (storage.run([&](fs::FS &) {
            return EdfCatalog::month_matches(proof.span, generation, !smb, month_receipts_complete, &smb);
        })) proof.save(storage, smb, account);
}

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
        const auto &row = backlog_entries[i];
        if ((row.flags & WAITING) || row.shq == SleepHqSync::PendingFiles::None) return true;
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

// A pending turn keeps the worker's SD ticket for the count, ahead of
// receipt cleanup. An interrupted count requests another turn explicitly.
static bool refresh_backlog() {
    static WorkProgress progress;
    const auto &config = Config::get();
    if (!config.smb_enabled && !config.sleephq_enabled) {
        progress = {};
        ox_deadline = 0;
        __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
        storage.end(); // Also withdraw a previous unsuccessful admission.
        return true;
    }
    if (ox_queue.changed()) request_backlog_refresh();
    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    const auto sources = EdfCatalog::Sources::revision();
    const auto session_files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    EdfCatalog::Changes changes;
    const bool incremental = EdfCatalog::changes_since(backlog_catalog_generation, changes);
    const auto &catalog = changes.catalog;
    const uint32_t smb_revision = Config::revision(Config::Section::Smb);
    const uint32_t shq_revision = Config::revision(Config::Section::SleepHq);
    if (!__atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE) &&
        sources == backlog_source_revision && session_files == backlog_session_files_revision &&
        catalog.generation == backlog_catalog_generation &&
        files_revision == backlog_files_revision && backlog_receipt_writes == ExportRecords::writes &&
        smb_revision == backlog_smb_revision && shq_revision == backlog_shq_revision) return true;
    if (uxQueueMessagesWaiting(request_queue) || !catalog.ready ||
        !AirSenseState::device_standby()) return true;
    if (!storage.begin()) return false;
    RunContext run = {};
    run.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    run.section = Config::Section::Smb;
    run.config_revision = smb_revision;
    run.trace_sd = Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG;
    run.sd_phase = "sessions";
    __atomic_store_n(&backlog_refresh, false, __ATOMIC_RELEASE);
    const bool files_changed = __atomic_exchange_n(&backlog_files_changed, false, __ATOMIC_ACQ_REL) ||
        files_revision != backlog_files_revision;
    if (files_changed) roots_cached = false;

    Backlog smb = {}, shq = {};
    smb.config_revision = smb_revision;
    shq.config_revision = shq_revision;
    smb.catalog_generation = shq.catalog_generation = catalog.generation;
    smb.files_revision = shq.files_revision = files_revision;
    SmbConfig smb_config = {};
    SleepHqSync::Config shq_config = {};
    smb.known = config.smb_enabled && snapshot_smb_config(smb_config, smb.error, sizeof(smb.error), false);
    shq.known = config.sleephq_enabled && snapshot_sleephq_config(shq_config, shq.error, sizeof(shq.error), false);

    uint32_t keep_counts = backlog_entry_count;
    if (!incremental || session_files != backlog_session_files_revision) keep_counts = 0;
    else if (sources != backlog_source_revision) keep_counts = EdfCatalog::Sources::retained_prefix(backlog_source_revision);
    bool cache_ready = true;
    if (catalog.entries > backlog_entry_count) {
        // Three bytes per session; large catalogs require PSRAM.
        void *grown = aircannect::Memory::realloc_large(backlog_entries,
            catalog.entries * sizeof(BacklogEntry), catalog.entries <= 128);
        cache_ready = grown != nullptr;
        if (cache_ready) {
            backlog_entries = static_cast<BacklogEntry *>(grown);
            memset(backlog_entries + backlog_entry_count, 0,
                   (catalog.entries - backlog_entry_count) * sizeof(BacklogEntry));
            backlog_entry_count = catalog.entries;
        }
    }
    uint8_t invalidate = 0;
    if (!incremental || files_changed) invalidate = SMB_VALID | SHQ_VALID;
    if (smb_revision != backlog_smb_revision) invalidate |= SMB_VALID;
    if (shq_revision != backlog_shq_revision) invalidate |= SHQ_VALID;
    for (uint32_t i = 0; i < backlog_entry_count; ++i) {
        backlog_entries[i].flags &= ~invalidate;
        if (i >= keep_counts) backlog_entries[i].recording_files = 0;
    }
    for (uint32_t i = 0; i < changes.count; ++i) {
        if (changes.indexes[i] < backlog_entry_count)
            backlog_entries[changes.indexes[i]] = {};
    }
    if (cache_ready) {
        auto &smb_changes = ExportRecords::smb_changes;
        auto &shq_changes = ExportRecords::shq_changes;
        const bool check_smb = !(invalidate & SMB_VALID) && smb_changes.months.any();
        const bool check_shq = !(invalidate & SHQ_VALID) && shq_changes.months.any();
        // Catalog ordinals need not be adjacent. SleepHQ also needs the
        // journal for the therapy date, which can precede the file month.
        if ((check_smb || check_shq) && !EdfCatalog::visit_loaded(catalog.generation,
                [&](uint32_t i, const EdfCatalog::Entry &entry) {
                    auto &flags = backlog_entries[i].flags;
                    if (check_smb && smb_changes.contains(entry.file_prefix)) flags &= ~SMB_VALID;
                    if (check_shq && (shq_changes.contains(entry.file_prefix) ||
                                      shq_changes.contains(entry.therapy_day))) flags &= ~SHQ_VALID;
                    return true;
                })) {
            storage.end();
            request_backlog_refresh();
            return false;
        }
        smb_changes.months.reset();
        shq_changes.months.reset();
        backlog_receipt_writes = ExportRecords::writes;
        backlog_catalog_generation = catalog.generation;
        backlog_files_revision = files_revision;
        backlog_source_revision = sources;
        backlog_session_files_revision = session_files;
        backlog_smb_revision = smb_revision;
        backlog_shq_revision = shq_revision;
    } else {
        smb.known = shq.known = false;
        copy_text(smb.error, sizeof(smb.error), "backlog_alloc");
        copy_text(shq.error, sizeof(shq.error), "backlog_alloc");
    }

    SdStorage::Reader observations;
    uint32_t shq_root_sets = 0;
    int identification_crc = -1;
    ExportRecords::MonthProof smb_month, shq_month;
    ExportRecords::SessionReceipts smb_receipts, shq_receipts;
    const auto smb_account = endpoint_hash(smb_config);
    const auto shq_account = SleepHqSync::account_hash(shq_config);
    for (uint32_t i = 0; i < catalog.entries && (smb.known || shq.known); ++i) {
        uint32_t rate;
        if (progress.sample(millis(), i, rate))
            Log::logf(CAT_EXPORT, LOG_INFO, "backlog sessions=%u/%u rate=%u sessions/h\n",
                      progress.frontier, catalog.entries, rate);
        if (uxQueueMessagesWaiting(request_queue) || run_aborted(&run)) {
            storage.end();
            request_backlog_refresh();
            return false;
        }
        auto &cached = backlog_entries[i];
        if (smb.known && !(cached.flags & SMB_VALID))
            restore_month(smb_month, smb_receipts, i, true, smb_account, catalog.generation);
        if (shq.known && !(cached.flags & SHQ_VALID))
            restore_month(shq_month, shq_receipts, i, false, shq_account, catalog.generation);
        const bool read_smb = smb.known && !(cached.flags & SMB_VALID);
        const bool read_shq = shq.known && !(cached.flags & SHQ_VALID);
        EdfCatalog::Entry entry = {};
        const bool need_recording = (smb.known && (cached.flags & SMB_PENDING)) ||
            (shq.known && cached.shq == SleepHqSync::PendingFiles::Recording);
        if ((read_smb || read_shq || (need_recording && !cached.recording_files)) &&
            !storage.run([&](fs::FS &) { return EdfCatalog::read(i, entry); })) {
            smb.known = shq.known = false;
            copy_text(smb.error, sizeof(smb.error), "catalog_read");
            copy_text(shq.error, sizeof(shq.error), "catalog_read");
            break;
        }
        if (read_smb || read_shq) {
            if (entry.recording_ready()) cached.flags &= ~WAITING;
            else cached.flags |= WAITING;
        }
        if (cached.flags & WAITING) {
            cached.flags |= SMB_VALID | SHQ_VALID;
            ++smb.waiting_sessions;
            ++shq.waiting_sessions;
            continue;
        }
        if (read_smb) {
            const bool pending = !state_marker_exists(smb_config, entry, &smb_receipts);
            cached.flags = (cached.flags & ~SMB_PENDING) | SMB_VALID | (pending ? SMB_PENDING : 0);
        }
        if (read_shq) {
            bool incomplete = false;
            shq.known = SleepHqSync::pending_files(storage, shq_config, entry,
                cached.shq, incomplete, shq.error, sizeof(shq.error), &shq_receipts);
            if (shq.known)
                cached.flags = (cached.flags & ~SHQ_PENDING) | SHQ_VALID | (incomplete ? SHQ_PENDING : 0);
        }
        const bool smb_details = smb.known && (cached.flags & SMB_PENDING);
        const bool shq_details = shq.known && cached.shq == SleepHqSync::PendingFiles::Recording;
        if ((smb_details || shq_details) && !cached.recording_files) {
            uint8_t sidecars = 0;
            if (EdfCatalog::Sources::sidecar_count(storage, i, entry, observations, sidecars)) {
                cached.recording_files = EdfCatalog::SESSION_FILE_COUNT + sidecars;
            } else {
                // Receipt proofs stay cached while the recorder finishes its audit.
                if (smb_details) smb.known = false;
                if (shq_details) shq.known = false;
                if (EdfCatalog::Sources::ready()) {
                    if (smb_details) copy_text(smb.error, sizeof(smb.error), "source_inventory_read");
                    if (shq_details) copy_text(shq.error, sizeof(shq.error), "source_inventory_read");
                }
            }
        }
        if (smb_details) {
            smb.files += cached.recording_files;
            ++smb.sessions;
        }
        if (shq_details) shq.files += cached.recording_files;
        if (shq.known && cached.shq != SleepHqSync::PendingFiles::None) ++shq_root_sets;
        if (cached.flags & SHQ_PENDING) ++shq.sessions;
        if (run_aborted(&run)) {
            if (!storage.valid()) cached.flags = 0;
            // Keep the last lookup pending when handoff precedes sealing.
            if (smb_month.candidate && i + 1 == smb_month.span.end) cached.flags &= ~SMB_VALID;
            if (shq_month.candidate && i + 1 == shq_month.span.end) cached.flags &= ~SHQ_VALID;
            storage.end();
            request_backlog_refresh();
            return false;
        }
        if (smb.known) finish_month(smb_month, i + 1, true, smb_account, catalog.generation);
        if (shq.known) finish_month(shq_month, i + 1, false, shq_account, catalog.generation);
    }
    observations.close();
    smb_receipts.clear();
    shq_receipts.clear();
    if (smb.known && (!roots_cached || roots_endpoint != endpoint_hash(smb_config) ||
                      roots_catalog_generation != catalog.generation)) {
        run.sd_phase = "smb_roots";
        uint8_t *buffer = static_cast<uint8_t *>(
            aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
        uint32_t pending = 0;
        smb.known = buffer != nullptr;
        if (!buffer) copy_text(smb.error, sizeof(smb.error), "backlog_alloc");
        for (const char *path : ROOT_FILES) {
            if (!smb.known) break;
            RootFileState state;
            smb.known = read_root_state(smb_config, path, buffer,
                SdStorage::READ_CHUNK_BYTES, state, smb.error, sizeof(smb.error), run);
            if (smb.known && !strcmp(path, "/Identification.crc")) identification_crc = state.exists;
            if (state.exists && !state.confirmed) ++pending;
        }
        aircannect::Memory::free(buffer);
        roots_cached = smb.known && !run_interrupted(run);
        if (roots_cached) {
            roots_pending = pending;
            roots_endpoint = endpoint_hash(smb_config);
            roots_catalog_generation = catalog.generation;
        }
    }
    if (shq.known) shq.known = count_root_dates(catalog.generation, shq_root_sets, shq);
    if (shq.known && shq_root_sets) {
        if (identification_crc < 0) {
            SdStorage::Reader root;
            identification_crc = root.open(storage, "/Identification.crc");
            if (!identification_crc && !root.missing()) {
                shq.known = false;
                copy_text(shq.error, sizeof(shq.error), "local_open:/Identification.crc");
            }
        }
        shq.files += shq_root_sets * (2 + identification_crc);
    }
    if (smb.known) smb.files += roots_pending;
    if (smb.known) {
        run.sd_phase = "smb_oximetry";
        count_oximetry(smb, Engine::Smb, endpoint_hash(smb_config), "auto", false, run);
    }
    if (shq.known) {
        run.sd_phase = "sleephq_oximetry";
        count_oximetry(shq, Engine::SleepHq, SleepHqSync::account_hash(shq_config),
                       shq_config.oximetry_source, shq_config.prefer_bin, run);
    }
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (!storage.valid() || !current.ready || current.generation != catalog.generation ||
        EdfCatalog::Sources::revision() != sources ||
        SdStorage::files_revision(SdStorage::FileScope::SessionFiles) != session_files ||
        SdStorage::files_revision(SdStorage::FileScope::Export) != files_revision ||
        Config::revision(Config::Section::Smb) != smb_revision ||
        Config::revision(Config::Section::SleepHq) != shq_revision) {
        // An interrupted marker read is not evidence that the marker is absent.
        for (uint32_t i = 0; i < backlog_entry_count; ++i)
            backlog_entries[i].flags = 0;
        roots_cached = false;
        storage.end();
        request_backlog_refresh();
        return false;
    }
    if (run.storage_yielded) {
        storage.end();
        request_backlog_refresh();
        return false;
    }
    storage.end();
    Backlog previous_smb, previous_shq;
    portENTER_CRITICAL(&status_mux);
    previous_smb = status.backlog;
    retain_backlog_counts(smb, previous_smb);
    status.backlog = smb;
    portEXIT_CRITICAL(&status_mux);
    portENTER_CRITICAL(&sleephq_status_mux);
    previous_shq = sleephq_status.backlog;
    retain_backlog_counts(shq, previous_shq);
    sleephq_status.backlog = shq;
    portEXIT_CRITICAL(&sleephq_status_mux);
    log_backlog_result("SMB", previous_smb, smb);
    log_backlog_result("SleepHQ", previous_shq, shq);
    if (run.trace_sd) Log::logf(CAT_EXPORT, LOG_DEBUG, "Backlog finished sessions=%u/%u\n", catalog.entries, catalog.entries);
    progress = {};
    publish_change();
    return true;
}

template <typename T>
static void publish_run_outcome(const T &result, bool success) {
    constexpr bool shq = std::is_same<T, SleepHqStatus>::value;
    auto *mux = shq ? &sleephq_status_mux : &status_mux;
    auto &finished = shq ? sleephq_status.last_run : status.last_run;
    const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(mux);
    capture_run_outcome(finished, result, success, epoch);
    portEXIT_CRITICAL(mux);
    publish_change();
}

static void record_backfill_outcome(const Request &request, bool success, bool interrupted,
                                    bool supplement, const char *error) {
    auto &work = backfill[size_t(request.engine)];
    const auto &engine = *engine_adapter(request.engine);
    if (!(Config::get().*engine.enabled && Config::get().*engine.automatic)) return;
    const bool full = request.action == Action::Sync && request.kind != RequestKind::PostTherapy &&
        request.kind != RequestKind::Oximetry && !request.entry.therapy_day[0] &&
        !supplement;
    const bool post = request.kind == RequestKind::PostTherapy && request.entry.file_prefix[0];
    if (work.revision != request.config_revision) work = {};
    work.revision = request.config_revision;
    if (interrupted) {
        if (post) work.pending = true;
        return;
    }
    if (request.engine == Engine::Smb && !success && !strcmp(error, "smb_access_denied")) {
        work.pending = true;
        work.blocked = true;
        Log::logf(CAT_EXPORT, LOG_WARN, "[SMB] Backfill blocked: access denied\n");
        return;
    }
    if (!full && !post) return;
    work.check_on_start = false;
    work.pending = !full || !success;
    work.blocked = false;
    if (request.engine == Engine::Smb && !success) {
        if (!smb_transport_failure(error)) {
            work.pending = false;
            return;
        }
        work.delay_ms = export_retry_delay(work.attempts);
        if (work.attempts < UINT8_MAX) ++work.attempts;
        Log::logf(CAT_EXPORT, LOG_WARN, "[SMB] Backfill retry=%lus attempt=%u\n",
                  (unsigned long)(work.delay_ms / 1000), unsigned(work.attempts));
    } else {
        work.delay_ms = 0;
        work.attempts = 0;
    }
    work.since_ms = millis();
}

template <typename T>
static RunResult run_logged(const Request &request,
                             bool (*run)(const Request &, RunContext &),
                             void (*snapshot)(T &), bool generic_error = true) {
    const char *name = engine_name(request.engine);
    const auto section = engine_adapter(request.engine)->section;
    const uint32_t config_revision = Config::revision(section);
    if (request_aborted(request)) {
        return RunResult::Finished;
    }
    const uint32_t started = millis();
    char retry[48] = {};
    if (request.kind == RequestKind::Retry && request.engine == Engine::SleepHq && sleephq_retry.delay_source)
        snprintf(retry, sizeof(retry), " attempt=%u source=%s",
                 unsigned(sleephq_retry.attempt), sleephq_retry.delay_source);
    Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Sync started reason=%s%s wait=%lums\n", name,
              request.action == Action::Repair ? "repair" : request.kind == RequestKind::Retry ? "retry" :
              request.kind == RequestKind::PostTherapy ? "post_therapy" :
              request.kind == RequestKind::Oximetry ? "oximetry" :
              request.kind == RequestKind::IdleBackfill ? "idle_backfill" : "manual",
              retry, (unsigned long)(started - request.queued_ms));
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
    const bool supplement = request.kind == RequestKind::Retry && sleephq_retry.supplement;
    const bool success = run(request, context);
    if (Log::get_cat_level(CAT_EXPORT) >= LOG_DEBUG)
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] network without SD=%llums attempt=%lums\n",
            name, (unsigned long long)(context.network_us / 1000), (unsigned long)(millis() - started));
    storage.set_io_observer(nullptr, nullptr);
    check_export_progress(context);
    T result;
    snapshot(result);
    const bool stopped = run_interrupted(context);
    const bool retry_pending = request.engine == Engine::SleepHq && sleephq_retry.pending;
    if (!success && !stopped && result.state == State::Error &&
        !(retry_pending && sleephq_retry.waiting_for_heap))
        publish_run_outcome(result, false);
    if (success && result.state != State::Disabled) {
        context.progress_step = UINT64_MAX;
        advance_export(context, 0, "complete");
    }
    if (retry_pending)
        note_export_progress(*context.progress, context.progress->phase, "retry_backoff", true);
    else if (!context.storage_yielded)
        context.progress->active = false;
    const bool interrupted = !success && (generation_aborted(request.generation) ||
        !storage.valid() || Config::revision(section) != config_revision);
    if (interrupted) {
        Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Sync interrupted: %s\n", name,
                  Config::revision(section) != config_revision ? "configuration changed" :
                  generation_aborted(request.generation) ? "therapy started" : "storage changed");
    } else if (!success && context.storage_yielded) {
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Restarting sync attempt phase=%s reason=%s client=%s queued_ms=%lu\n",
            name, context.yield_phase ? context.yield_phase : context.progress->phase,
            context.yield_reason.reason ? context.yield_reason.reason : "-",
            context.yield_reason.client[0] ? context.yield_reason.client : "-", (unsigned long)request.queued_ms);
    } else if (!success) {
        if (generic_error) {
            const char *error = !strncmp(result.last_error, "local_open:", 11) ?
                "local_open" : result.last_error;
            Log::logf(CAT_EXPORT, LOG_ERROR, "[%s] Sync failed: %s\n", name, error);
        }
    } else if (result.state == State::Disabled) {
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Sync skipped: disabled\n", name);
    } else {
        const unsigned elapsed = millis() - started;
        if constexpr (std::is_same<T, SleepHqStatus>::value) {
            Log::logf(CAT_EXPORT, LOG_INFO,
                      "[%s] Sync complete uploaded=%u attached=%u present=%u bytes=%llu ms=%u\n",
                      name, result.files_uploaded, result.files_attached, result.files_skipped,
                      (unsigned long long)result.bytes_uploaded, elapsed);
        } else {
            Log::logf(CAT_EXPORT, LOG_INFO, "[%s] Sync complete uploaded=%u skipped=%u bytes=%llu elapsed=%ums\n",
                      name, result.files_uploaded, result.files_skipped, (unsigned long long)result.bytes_uploaded, elapsed);
        }
    }
    if constexpr (std::is_same<T, Status>::value) {
        if (!success && (interrupted || !context.storage_yielded)) {
            const auto level = interrupted ? LOG_INFO : LOG_ERROR;
            Log::logf(CAT_EXPORT, level, "[SMB] phase=%s elapsed=%lums seen=%u\n",
                      result.activity.phase, (unsigned long)(millis() - started), result.files_seen);
            if (result.activity.file[0])
                aircannect::log_smb_field(level, "local", result.activity.file);
            Log::logf(CAT_EXPORT, level, "[SMB] Partial days=%u uploaded=%u skipped=%u bytes=%llu\n",
                      context.smb_days, result.files_uploaded, result.files_skipped,
                      (unsigned long long)result.bytes_uploaded);
        }
    }
    record_backfill_outcome(request, success, stopped, supplement, result.last_error);
    Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] Worker stack minimum free=%u/%u bytes\n",
              name, (unsigned)uxTaskGetStackHighWaterMark(nullptr),
              (unsigned)EXPORT_TASK_STACK);
    return !success && context.storage_yielded ? RunResult::Yielded : RunResult::Finished;
}

constexpr uint8_t SYNC_CHECK_ACTIONS = (1u << unsigned(Action::Sync)) |
                                      (1u << unsigned(Action::Check));
const EngineAdapter engines[] = {
    {Engine::Smb, Config::Section::Smb, SYNC_CHECK_ACTIONS,
     &AirBridgeConfig::smb_enabled, &AirBridgeConfig::smb_auto_after_therapy,
     [] { return !Config::get().smb_endpoint.isEmpty(); },
     &status.state, &status.check, &status_mux, set_state, check_smb,
     [](const Request &request) { return run_logged(request, run_smb, get_status); }},
    {Engine::SleepHq, Config::Section::SleepHq,
     SYNC_CHECK_ACTIONS | (1u << unsigned(Action::Repair)),
     &AirBridgeConfig::sleephq_enabled, &AirBridgeConfig::sleephq_auto_after_therapy,
     [] { return !Config::get().sleephq_client_id.isEmpty() &&
                 !Config::get().sleephq_client_secret.isEmpty(); },
     &sleephq_status.state, &sleephq_status.check, &sleephq_status_mux, set_sleephq_state, check_sleephq,
     [](const Request &request) {
         return run_logged(request, run_sleephq, get_sleephq_status, false);
     }},
};
static_assert(sizeof(engines) / sizeof(engines[0]) == size_t(Engine::Count),
              "Every export engine needs an adapter");

static bool take_sleephq_retry(Request &request) {
    if (!sleephq_retry.pending ||
        static_cast<int32_t>(millis() - sleephq_retry.due_ms) < 0 ||
        !Config::get().sleephq_enabled || !AirSenseState::device_standby() ||
        WiFi.status() != WL_CONNECTED || !SdStorage::mounted() ||
        !SdStorage::local_access_allowed() || busy()) return false;
    if (sleephq_retry.waiting_for_heap && !aircannect::TlsMemory::admission().available) {
        set_sleephq_retry(SleepHqRetry::HeapCheckMs);
        return false;
    }

    request = {};
    request.kind = RequestKind::Retry;
    request.engine = Engine::SleepHq;
    request.action = sleephq_retry.action;
    copy_text(request.entry.therapy_day, sizeof(request.entry.therapy_day), sleephq_retry.therapy_day);
    copy_text(request.from_day, sizeof(request.from_day), sleephq_retry.from_day);
    copy_text(request.to_day, sizeof(request.to_day), sleephq_retry.to_day);
    request.config_revision = sleephq_retry.config_revision;
    request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    request.queued_ms = millis();
    set_sleephq_state(State::Pending);
    return true;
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

static void schedule_startup() {
    const auto &cfg = Config::get();
    const uint32_t deadline = millis() + 120000;
    for (const auto &engine : engines) {
        engine.set_state(cfg.*engine.enabled ? State::Idle : State::Disabled, nullptr);
        if (!(cfg.*engine.enabled && cfg.*engine.automatic && engine.configured())) continue;
        auto &work = backfill[size_t(engine.id)];
        work.check_on_start = work.pending = true;
        work.revision = Config::revision(engine.section);
        startup_until = deadline ? deadline : 1;
    }
}

static bool network_ready() {
    return AirSenseState::device_standby() && WiFi.status() == WL_CONNECTED;
}

static bool foreground_busy() {
    if (OtaManager::esp_busy() || LiveStream::is_active()) return true;
    // A stalled startup job may still have a consumer. Fresh requests
    // restart the quiet interval even after the startup deadline.
    return (!startup_until || int32_t(startup_until - millis()) > 0) &&
        EdfReport::activity().foreground_pending;
}

static bool take_startup_check(Request &request, uint32_t &wait_ms) {
    for (const auto &engine : engines) {
        auto &work = backfill[size_t(engine.id)];
        if (!work.check_on_start) continue;
        if (work.revision != Config::revision(engine.section)) {
            work = {};
            continue;
        }
        if (work.blocked || !work.due(millis(), wait_ms)) continue;
        const auto generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        if (!network_ready() || !SdStorage::local_access_allowed() || !SdStorage::mounted() ||
            busy() || foreground_busy()) return false;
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

// A report can publish Ready between GC turns. Wait for the owner's actual
// activity, but never extend the startup budget on an unrelated wake.
static bool defer_startup_inventory(uint32_t &wait_ms) {
    if (!startup_until) return false;
    const auto remaining = int32_t(startup_until - millis());
    const auto reports = EdfReport::activity();
    if (remaining <= 0) {
        if (!reports.foreground_pending) startup_until = 0;
        return false;
    }
    if (!reports.background && !reports.foreground_pending &&
        (EdfCatalog::Sources::ready() || EdfCatalog::Sources::failed())) return false;
    storage.end(); // Withdraw any outstanding request for an SD turn.
    backfill_idle = false;
    wait_ms = std::min(wait_ms, uint32_t(remaining));
    return true;
}

static bool take_idle_backfill(Request &request, uint32_t &wait_ms) {
    static uint32_t idle_since = 0;
    if (!backfill[0].pending && !backfill[1].pending) return false;
    if (!network_ready() || !SdStorage::local_access_allowed() || !SdStorage::mounted() ||
        SdStorage::waiting_for_readers() || busy() || foreground_busy()) {
        backfill_idle = false;
        return false;
    }
    const uint32_t now = millis();
    if (!backfill_idle || EdfReport::activity().recent_request) idle_since = now;
    backfill_idle = true;
    const uint32_t quiet = now - idle_since;
    if (quiet < 3000) {
        wait_ms = std::min(wait_ms, 3000 - quiet);
        return false;
    }
    for (const auto &engine : engines) {
        auto &work = backfill[size_t(engine.id)];
        if (!work.pending || work.check_on_start) continue;
        if (!(Config::get().*engine.enabled && Config::get().*engine.automatic)) continue;
        const uint32_t revision = Config::revision(engine.section);
        if (work.revision != revision) {
            work = {};
            work.pending = true;
            work.revision = revision;
        }
        if (work.blocked || (engine.id == Engine::SleepHq &&
            (sleephq_retry.pending || sleephq_retry.blocked))) continue;
        if (!work.due(now, wait_ms)) continue;
        Backlog counts = engine.id == Engine::Smb ? status.backlog : sleephq_status.backlog;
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
            work = {};
            continue;
        }
        request = {};
        request.kind = RequestKind::IdleBackfill;
        request.engine = engine.id;
        request.action = Action::Sync;
        request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
        request.config_revision = revision;
        request.queued_ms = now;
        backfill_idle = false;
        return true;
    }
    return false;
}

static bool claim_transfer() {
    // Let a scheduled check yield without claiming an active transfer.
    // A connection test can also reach this point to report lost standby.
    const auto intent = network_ready() ? Transfer::Ready : Transfer::Waiting;
    transfer = intent;
    if (OtaManager::esp_busy()) return false;

    // A manual update can still start between the check and the reservation.
    transfer = Transfer::Active;
    if (!OtaManager::esp_busy()) return true;
    transfer = intent;
    return false;
}

static uint32_t backlog_wait(uint32_t wait_ms) {
    if (!ox_deadline) return wait_ms;
    const auto now = time(nullptr);
    if (ox_deadline <= now) return 0;
    return std::min<uint64_t>(wait_ms, uint64_t(ox_deadline - now) * 1000);
}

static void export_task(void *) {
    notify_worker.store([] { xTaskNotifyGive(export_task_handle); });
    storage.set_admission_notify([](void *) { wake(); });

    while (true) {
        const uint32_t shq_revision = Config::revision(Config::Section::SleepHq);
        if (sleephq_retry.config_revision != shq_revision) {
            export_progress[size_t(Engine::SleepHq)].active = false;
            const bool failed = sleephq_retry.pending || sleephq_retry.blocked;
            reset_sleephq_retry(shq_revision);
            if (failed && __atomic_load_n(&sleephq_status.state, __ATOMIC_ACQUIRE) == State::Error)
                set_sleephq_state(State::Idle);
        }
        auto &retry_progress = export_progress[size_t(Engine::SleepHq)];
        if (retry_progress.active && sleephq_retry.pending) {
            const bool backoff = static_cast<int32_t>(millis() - sleephq_retry.due_ms) < 0;
            const bool standby = AirSenseState::device_standby();
            const bool local = SdStorage::local_access_allowed();
            const bool network = WiFi.status() == WL_CONNECTED;
            const bool readers = SdStorage::waiting_for_readers();
            note_export_progress(retry_progress, retry_progress.phase,
                !standby ? "standby" : !local ? "usb" : !network ? "network" :
                backoff ? "retry_backoff" : readers ? "sd_reader_wait" : "queued",
                !standby || !local || !network || backoff || readers);
        }
        Request request;
        uint32_t wait_ms = UINT32_MAX;
        const uint32_t checked = millis();
        // Read before dequeue: the recorder clears its flag only after
        // queuing the night. A concurrent handoff leaves a wake pending.
        const bool wait_for_night = EdfRecorder::session_export_pending() && automatic_export_enabled();
        if (xQueueReceive(request_queue, &request, 0) != pdTRUE &&
            (wait_for_night || (!take_startup_check(request, wait_ms) && !take_sleephq_retry(request)))) {
            const bool deferred = defer_startup_inventory(wait_ms);
            const bool can_retire = !deferred && refresh_backlog();
            if (uxQueueMessagesWaiting(request_queue)) continue;
            if (wait_for_night || deferred ||
                (!take_oximetry_request(request) && !take_idle_backfill(request, wait_ms))) {
                if (can_retire && retire_legacy_receipts()) continue;
                if (sleephq_retry.pending && int32_t(sleephq_retry.due_ms - checked) > 0)
                    wait_ms = std::min(wait_ms, sleephq_retry.due_ms - checked);
                if (wait_ms != UINT32_MAX) wait_ms -= std::min(wait_ms, uint32_t(millis() - checked));
                wait_for_work(deferred ? wait_ms : backlog_wait(wait_ms));
                continue;
            }
        }
        storage.end(); // Withdraw any pending maintenance ticket before network/report waits.
        backfill_idle = false;
        if (request.generation !=
            __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE)) {
            continue;
        }
        if (request.action == Action::Check) {
            while (!generation_aborted(request.generation)) {
                if (claim_transfer()) {
                    run_check(request);
                    break;
                }
                wait_for_work();
            }
            transfer = Transfer::Waiting;
            continue;
        }
        const auto offline = [&] {
            return (WiFi.status() != WL_CONNECTED || AirSenseState::rop() < 0) && !request_aborted(request);
        };
        if (request.kind != RequestKind::IdleBackfill && offline()) {
            do {
                refresh_backlog();
                // Counting can itself wait for SD and consume the network hint.
                if (offline()) wait_for_work(backlog_wait(UINT32_MAX));
            } while (offline());
            storage.end();
        }
        if (request_aborted(request)) {
            settle_request(request);
            continue;
        }

        if (request.kind == RequestKind::PostTherapy && request.engine == Engine::Count) {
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
                const bool ready = network_ready();
                const bool local = SdStorage::local_access_allowed();
                const bool readers = SdStorage::waiting_for_readers();
                check_waiting_exports();
                note_export_progress(progress, "admission",
                    !AirSenseState::device_standby() ? "standby" : !local ? "usb" :
                    !ready ? "network" : readers ? "sd_reader_wait" : "storage_busy", !ready || !local || readers);
                if (selected.kind == RequestKind::IdleBackfill &&
                    (!ready || !local || readers || !SdStorage::mounted() ||
                     uxQueueMessagesWaiting(request_queue) || foreground_busy())) break;
                if (!ready) storage.end();
                if (!ready || !storage.begin()) {
                    wait_for_work();
                    continue;
                }
                if (!claim_transfer()) {
                    storage.end();
                    const bool idle = selected.kind == RequestKind::IdleBackfill;
                    if (!idle) {
                        do {
                            wait_for_work();
                        } while (!request_aborted(selected) && network_ready() &&
                                 SdStorage::local_access_allowed() && SdStorage::mounted() &&
                                 OtaManager::esp_busy());
                    }
                    transfer = Transfer::Waiting;
                    if (idle) break;
                    continue;
                }
                const RunResult result = engine.run(selected);
                transfer = Transfer::Waiting;
                const bool yielded = result == RunResult::Yielded && storage.valid() &&
                    !request_aborted(selected);
                storage.end();
                if (!yielded) break;
            }
            storage.end();
            if (request_aborted(selected) && !sleephq_retry.pending) progress.active = false;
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
    schedule_startup();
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
        portENTER_CRITICAL(engine.mux);
        const CheckStatus check = *engine.check;
        if (*engine.state == State::Pending || *engine.state == State::Working)
            *engine.state = State::Idle;
        portEXIT_CRITICAL(engine.mux);
        if (checking && (check.state == CheckState::Pending || check.state == CheckState::Working))
            set_check(engine.id, generation, CheckState::Failed, check.config_revision, "preempted");
    }
    publish_change();
}

bool request_post_therapy(const EdfCatalog::Entry &entry) {
    if (!request_queue || AirSenseState::rop() == 1) return false;
    Request request = {};
    request.kind = RequestKind::PostTherapy;
    // A standalone STR update has roots for SMB but no SleepHQ session day.
    request.engine = entry.file_prefix[0] ? Engine::Count : Engine::Smb;
    if (request.engine == Engine::Smb) {
        if (!Config::get().smb_enabled || !Config::get().smb_auto_after_therapy) return true;
        request.config_revision = Config::revision(Config::Section::Smb);
    }
    request.action = Action::Sync;
    request.entry = entry;
    request.generation = __atomic_load_n(&abort_generation, __ATOMIC_ACQUIRE);
    if (request_aborted(request)) return false;
    request.queued_ms = millis();
    if (xQueueSend(request_queue, &request, 0) != pdTRUE) return false;
    for (const auto &engine : engines) {
        if (request.engine != Engine::Count && request.engine != engine.id) continue;
        if (!(Config::get().*engine.enabled && Config::get().*engine.automatic)) continue;
        portENTER_CRITICAL(engine.mux);
        if (*engine.state != State::Error) *engine.state = State::Pending;
        portEXIT_CRITICAL(engine.mux);
    }
    publish_change();
    wake();
    return true;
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
    wake();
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
    wake();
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
    return {revision(), Config::revision(Config::Section::Smb),
        Config::revision(Config::Section::SleepHq), EdfCatalog::revision(), SdStorage::files_revision(SdStorage::FileScope::Export),
        WiFiSetup::revision(), Arbiter::get_state(), AirSenseState::rop(),
        SdStorage::mounted(), SdStorage::local_access_allowed(),
        __atomic_load_n(&backlog_refresh, __ATOMIC_ACQUIRE),
        __atomic_load_n(&check_pending, __ATOMIC_ACQUIRE)};
}

bool work_ready() {
    return transfer.load() != Transfer::Waiting;
}

bool transfer_active() {
    return transfer.load() == Transfer::Active;
}

bool busy() {
    if (__atomic_load_n(&check_pending, __ATOMIC_ACQUIRE)) return true;
    for (const auto &engine : engines) {
        const State state = __atomic_load_n(engine.state, __ATOMIC_ACQUIRE);
        if (state == State::Pending || state == State::Working) return true;
    }
    return false;
}

static State configured_state(State state, bool enabled) {
    if (state == State::Pending || state == State::Working) return state;
    if (!enabled) return State::Disabled;
    return state == State::Disabled ? State::Idle : state;
}

void get_status(Status &out) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    portEXIT_CRITICAL(&status_mux);
    out.state = configured_state(out.state, Config::get().smb_enabled);
    out.has_files = out.state == State::Working || out.last_sync_epoch ||
        out.files_seen || out.files_uploaded || out.files_skipped;
    if (out.check.config_revision != Config::revision(Config::Section::Smb)) out.check = {};
    validate_backlog(out.backlog, Config::Section::Smb);
}

void get_sleephq_status(SleepHqStatus &out) {
    portENTER_CRITICAL(&sleephq_status_mux);
    out = sleephq_status;
    portEXIT_CRITICAL(&sleephq_status_mux);
    out.state = configured_state(out.state, Config::get().sleephq_enabled);
    out.has_files = out.state == State::Working || out.last_sync_epoch ||
        out.files_seen || out.files_uploaded || out.files_skipped;
    if (out.check.config_revision != Config::revision(Config::Section::SleepHq)) out.check = {};
    validate_backlog(out.backlog, Config::Section::SleepHq);
}

const char *action_blocked(Engine id, Action action) {
    const auto *engine = engine_adapter(id);
    if (!engine) return "invalid_engine";
    if (!engine->supports(action)) return "unsupported_action";
    const auto &cfg = Config::get();
    if (action != Action::Check && !(cfg.*engine->enabled)) return "disabled";
    if (!SdStorage::local_access_allowed()) return "usb_storage_active";
    if (!SdStorage::mounted()) return "sd_unavailable";
    if (!engine->configured()) return "not_configured";
    if (!AirSenseState::device_standby()) return "not_idle";
    if (WiFi.status() != WL_CONNECTED) return "offline";
    if (!request_queue) return "unavailable";
    if (busy()) return "busy";
    return nullptr;
}

const char *backlog_state(const Backlog &backlog, bool smb) {
    const auto &cfg = Config::get();
    if (smb ? cfg.smb_endpoint.isEmpty() :
        cfg.sleephq_client_id.isEmpty() || cfg.sleephq_client_secret.isEmpty())
        return "unconfigured";
    if (!backlog.known) return backlog.error[0] ? "error" : "unknown";
    return !backlog.files && backlog.sessions ? "confirming" : "ready";
}

}  // namespace ExportSync

#else

namespace ExportSync {

const char *action_blocked(Engine, Action) { return "unsupported"; }
const char *backlog_state(const Backlog &, bool) { return "unsupported"; }

const char *state_name(State) { return "unsupported"; }
void init() {}
uint32_t revision() { return 0; }
PublicationStamp publication_stamp() { return {}; }
bool busy() { return false; }
bool work_ready() { return false; }
bool transfer_active() { return false; }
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
    switch (engine) {
        case Engine::Smb: return "SMB";
        case Engine::SleepHq: return "SLEEPHQ";
        case Engine::Count: break;
    }
    return "UNKNOWN";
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

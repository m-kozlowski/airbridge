#include "airbridge_ota.h"
#include "task_coordination.h"
#include "sd_storage.h"

#include "app_config.h"
#include "build_info.h"
#include "debug_log.h"
#include "export_sync.h"
#include "ota_release_manifest.h"
#include "ota_url_client.h"
#include "tls_memory.h"
#include "resmed_ota.h"
#include "oxi_arbiter.h"
#include "oxi_ble.h"
#include "uart_arbiter.h"
#include "airsense_state.h"
#include "live_stream.h"

#include <algorithm>
#include <atomic>
#include <string_view>
#include <esp_heap_caps.h>
#include <esp_freertos_hooks.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace OtaManager {
namespace {

static constexpr size_t MANIFEST_MAX_BYTES = 4 * 1024;
static constexpr size_t RELEASE_NOTES_MAX_BYTES = 32 * 1024;
static constexpr size_t RELEASE_NOTES_INTERNAL_BYTES = 4 * 1024;
static constexpr uint32_t INITIAL_CHECK_DELAY_MS = 60 * 1000;
static constexpr uint32_t CHECK_INTERVAL_MS = 24UL * 60 * 60 * 1000;
static constexpr uint32_t RETRY_INTERVAL_MS = 60UL * 60 * 1000;
static constexpr uint32_t HEAP_RETRY_MS = 10000;
static constexpr uint32_t POST_THERAPY_MS = 60000;
static constexpr uint32_t REBOOT_DELAY_MS = 1500;
static constexpr uint32_t TASK_STACK_BYTES = 8192;
static constexpr uint32_t BLE_PAUSE_TIMEOUT_MS = 5000;

enum Operation : uint8_t {
    OP_NONE,
    OP_CHECK,
    OP_INSTALL,
    OP_MANUAL,
    OP_RESMED,
};
enum class UpdateTarget { Bridge, UploadedImage, ResmedStaging, ResmedFlash };

struct RuntimeStatus {
    bool initialized = false;
    bool enabled = false;
    uint32_t boot_id = 0;
    const char *running_partition = "";
    State result = State::Idle;
    bool reboot_pending = false;
    bool (*reboot_prepare)() = nullptr;
    size_t bytes = 0;
    size_t total_size = 0;
    uint32_t last_check_ms = 0;
    uint32_t next_check_ms = 0;
    uint32_t report_wait_since_ms = 0;
    uint32_t manual_since_ms = 0;
    uint32_t firmware_deadline_ms = 0;
    bool therapy_active = false;
    uint32_t resume_checks_ms = 0;
    uint32_t reboot_at_ms = 0;
    bool manual_image_started = false;
    bool upload_preparing = false, upload_prepared = false;
    uint32_t upload_activity_ms = 0;
    uint32_t last_upload_id = 0;
    Upload upload = {};
    bool resmed_staging = false;
    Operation operation = OP_NONE;
    char update_version[OtaRelease::VERSION_MAX] = {};
    char error[64] = {};
    bool version_comparable = true;
    uint32_t release_notes_id = 0;
};

static RuntimeStatus runtime;
static std::atomic<uint32_t> status_revision{0};
static const char *last_blocked = nullptr;
static const char *last_upload_blocked = nullptr;
static const char *last_check_blocked = nullptr;
static SemaphoreHandle_t mutex = nullptr;
static char work_url[OtaRelease::URL_MAX] = {};
static OtaRelease::Artifact available_artifact;
static OtaImage::Writer image_writer;

// Only the check worker advances the trace between dispatch and suspension.
struct CheckTiming {
    const char *phase = nullptr;
    uint32_t started = 0, entered = 0;

    void enter(const char *next, bool done = false) {
        if (Log::get_cat_level(CAT_OTA) < LOG_DEBUG) {
            phase = nullptr;
            return;
        }
        if (phase && !strcmp(phase, next)) return;
        const uint32_t now = millis();
        if (!phase) started = entered = now;
        Log::logf(CAT_OTA, LOG_DEBUG, "check phase=%s previous=%s ms=%u total_ms=%u\n",
                  next, phase ? phase : "queued", unsigned(now - entered), unsigned(now - started));
        entered = now;
        phase = done ? nullptr : next;
    }
};

static CheckTiming check_timing;

struct ReleaseCheck {
    TaskHandle_t task = nullptr;
    uint32_t generation = 0;
    bool manual = false;
    bool external_stack = false;
    bool interrupted = false;
    bool deferred = false;
    bool comparable = true;
    bool available = false;
    char version[OtaRelease::VERSION_MAX] = {};
    char error[OtaRelease::ERROR_MAX] = {};
    char migration[OtaRelease::URL_MAX] = {};
    OtaRelease::Artifact artifact;
    std::shared_ptr<ReleaseNotes> notes;
};

static std::unique_ptr<ReleaseCheck> check;
static std::atomic<bool> check_done{false};
static uint32_t check_generation = 0;
static uint32_t notes_generation = 0;
static std::shared_ptr<const ReleaseNotes> published_notes;
// A slow HTTP reader may retain one older publication, never unbounded history.
static std::weak_ptr<const ReleaseNotes> notes_slots[2];

static std::atomic<uint32_t> idle0_generation{0};

bool observe_idle0() {
    idle0_generation.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool esp_busy_locked() {
    return runtime.reboot_pending || runtime.operation == OP_INSTALL ||
        runtime.operation == OP_CHECK || (runtime.operation == OP_MANUAL && !runtime.resmed_staging);
}

bool lock(TickType_t timeout = portMAX_DELAY) {
    return !mutex || xSemaphoreTakeRecursive(mutex, timeout) == pdTRUE;
}

void unlock(bool changed = false) {
    if (changed) status_revision.fetch_add(1);
    if (!esp_busy_locked()) TaskCoordination::runtime.end_update();
    if (mutex) xSemaphoreGiveRecursive(mutex);
}

uint8_t progress_percent(size_t bytes, size_t total) {
    return total ? (uint8_t)min((size_t)100, bytes * 100 / total) : 0;
}

void set_error_locked(const char *error) {
    runtime.result = State::Error;
    snprintf(runtime.error, sizeof(runtime.error), "%s", error ? error : "error");
}

bool deadline_due(uint32_t now, uint32_t deadline) {
    return deadline && (int32_t)(now - deadline) >= 0;
}

const char *reboot_image_blocked() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    if (!running) return "running_image_unavailable";
    if (!boot) return "boot_image_unavailable";
    return running->address != boot->address ? "different_boot_image_selected" : nullptr;
}

// Never move the original deadline on interruption or a TLS memory retry.
// A stalled report must not hide an update that could fix it.
const char *automatic_delay_locked(bool starting) {
    const bool within_budget = !runtime.report_wait_since_ms ||
        uint32_t(millis() - runtime.report_wait_since_ms) < TaskCoordination::ReportWaitMs;
    return TaskCoordination::conditions().tasks.check_delay(
        within_budget, starting && !runtime.last_check_ms);
}

// Observe transitions from the main loop even while HTTPS is blocked in a read.
bool check_interrupted_locked() {
    const bool therapy = Arbiter::get_state() == SYS_THERAPY;
    if (runtime.therapy_active && !therapy) {
        runtime.resume_checks_ms = millis() + POST_THERAPY_MS;
        if (!runtime.resume_checks_ms) runtime.resume_checks_ms = 1;
    }
    runtime.therapy_active = therapy;
    if (!check) return false;
    if (therapy || (!check->manual && automatic_delay_locked(false)))
        check->interrupted = true;
    return check->interrupted;
}

bool automatic_check_due_locked(const char *blocked = nullptr) {
    check_interrupted_locked();
    const uint32_t now = millis();
    if (runtime.resume_checks_ms && deadline_due(now, runtime.resume_checks_ms))
        runtime.resume_checks_ms = 0;
    if (!runtime.enabled || runtime.manual_since_ms || runtime.operation != OP_NONE || runtime.reboot_pending ||
        !deadline_due(now, runtime.next_check_ms)) return false;
    if (!runtime.report_wait_since_ms) runtime.report_wait_since_ms = runtime.next_check_ms;
    if (runtime.therapy_active) blocked = "waiting_therapy";
    else if (runtime.resume_checks_ms) blocked = "waiting_post_therapy";
    else if (!blocked) blocked = automatic_delay_locked(true);
    if (blocked) check_timing.enter(blocked);
    return !blocked;
}

bool operation_allowed(void *context) {
    if (!lock(pdMS_TO_TICKS(50))) return false;
    bool allowed = runtime.operation == OP_CHECK &&
                   *static_cast<uint32_t *>(context) == check_generation &&
                   !check_interrupted_locked();
    unlock();
    return allowed;
}

std::shared_ptr<ReleaseNotes> fetch_release_notes(const char *manifest_url,
                                                const OtaRelease::Manifest &manifest,
                                                uint32_t &generation) {
    if (!operation_allowed(&generation)) return {};
    char url[OtaRelease::URL_MAX];
    if (!OtaRelease::resolve_release_notes_url(manifest_url, manifest, AB_OTA_RELEASE_TARGET,
                                               url, sizeof(url))) return {};
    std::shared_ptr<ReleaseNotes> notes;
    if (!lock()) return {};
    for (auto &slot : notes_slots) {
        if (!slot.expired()) continue;
        notes.reset(new(std::nothrow) ReleaseNotes);
        if (notes) {
            if (++notes_generation == 0) ++notes_generation;
            notes->id = notes_generation;
            slot = notes;
        }
        break;
    }
    unlock();
    if (!notes) return {};

    OtaUrl::Error error;
    check_timing.enter("release_notes");
    if (!OtaUrl::fetch(url, notes->text, RELEASE_NOTES_MAX_BYTES, notes->size,
                       error, operation_allowed, &generation, RELEASE_NOTES_INTERNAL_BYTES)) {
        Log::logf(CAT_OTA, LOG_DEBUG, "Release notes unavailable: %s\n", error.code);
        return {};
    }
    return notes;
}

bool fetch_manifest(const char *url, uint32_t &generation, OtaRelease::Manifest &manifest,
                    char error[OtaRelease::ERROR_MAX], char (*migration)[OtaRelease::URL_MAX] = nullptr) {
    uint8_t *buffer = nullptr;
    size_t length = 0;
    OtaUrl::Error transport_error;
    check_timing.enter(migration ? "manifest" : "migration_probe");
    bool ok = OtaUrl::fetch(url, buffer, MANIFEST_MAX_BYTES, length, transport_error,
                            operation_allowed, &generation);
    if (ok) {
        check_timing.enter("parse");
        ok = OtaRelease::parse_manifest(reinterpret_cast<char *>(buffer), length,
                                        AB_OTA_RELEASE_TARGET, manifest, error, url, migration);
    } else {
        snprintf(error, OtaRelease::ERROR_MAX, "%s",
                 transport_error.code[0] ? transport_error.code : "manifest_fetch_failed");
    }
    heap_caps_free(buffer);
    return ok;
}

std::string_view url_for_log(std::string_view url) {
    url = url.substr(0, url.find_first_of("?#"));
    const size_t authority = url.find("://") + 3;
    const size_t path = url.find('/', authority);
    const size_t at = url.rfind('@', path);
    return at == url.npos ? url : url.substr(at + 1);
}

bool usable_destination(const char *url, uint32_t &generation) {
    std::unique_ptr<OtaRelease::Manifest> probe(new(std::nothrow) OtaRelease::Manifest);
    char error[OtaRelease::ERROR_MAX];
    if (!probe || !fetch_manifest(url, generation, *probe, error)) return false;
    char resolved[OtaRelease::URL_MAX];
    return OtaRelease::resolve_artifact_url(url, probe->artifact.url, resolved, sizeof(resolved));
}

void read_release(ReleaseCheck &result) {
    auto &generation = result.generation;
    OtaRelease::Manifest manifest;
    if (!fetch_manifest(work_url, generation, manifest, result.error, &result.migration)) return;
    result.artifact = manifest.artifact;
    snprintf(result.version, sizeof(result.version), "%s", manifest.version);
    if (!OtaRelease::resolve_artifact_url(work_url, manifest.artifact.url,
                                         result.artifact.url, sizeof(result.artifact.url))) {
        strcpy(result.error, "artifact_url_invalid");
        return;
    }
    if (result.migration[0] && !usable_destination(result.migration, generation))
        result.migration[0] = 0;
    bool newer = false;
    result.comparable = OtaRelease::is_newer(airbridge_version(), manifest.version, newer);
    result.available = newer || !result.comparable;
    result.notes = fetch_release_notes(work_url, manifest, generation);
}

void check_release(ReleaseCheck &result) {
    if (!operation_allowed(&result.generation)) {
        strcpy(result.error, "url_cancelled");
        return;
    }

    // Pico needs the idle BLE stack's memory before the TLS check can pass.
    check_timing.enter("worker_started");
    const bool pause = !result.external_stack;
    if (pause && !OxiBle::release_memory(BLE_PAUSE_TIMEOUT_MS)) {
        strcpy(result.error, "ble_memory_busy");
        return;
    }
    const bool https = !strncasecmp(work_url, "https://", 8);
#if AB_TLS_PROFILE_ENABLED
    aircannect::TlsMemory::Measurement tls_measurement;
    if (https) tls_measurement.start("ota_check");
#endif
    if (pause && https && !aircannect::TlsMemory::admission().available) {
        if (result.manual) strcpy(result.error, "tls_heap_guard");
        else result.deferred = true;
    } else {
        read_release(result);
    }

    if (pause && !OxiBle::restore_memory(BLE_PAUSE_TIMEOUT_MS)) {
        if (result.notes) {
            result.notes.reset();
            if (OxiBle::restore_memory(BLE_PAUSE_TIMEOUT_MS)) return;
        }
        result.deferred = false;
        strcpy(result.error, "ble_restore_failed");
    }
}

void check_task(void *argument) {
    check_release(*static_cast<ReleaseCheck *>(argument));
    check_timing.enter("worker_done");
    check_done.store(true, std::memory_order_release);
    vTaskSuspend(nullptr);
}

// Called with the OTA mutex held and OP_CHECK reserved.
const char *launch_check(bool manual) {
    using Op = TaskCoordination::Runtime::Operation;
    if ((!manual && automatic_delay_locked(true)) ||
        !TaskCoordination::runtime.try_update(manual ? Op::ManualCheck : Op::ScheduledCheck))
        return "background_work_active";
    check_timing.enter(manual ? "manual" : "scheduled");
    const auto tls = aircannect::TlsMemory::status();
    const bool external = tls.installed && tls.psram_enabled;
    if (external && !strncasecmp(work_url, "https://", 8) &&
        !aircannect::TlsMemory::admission().available) {
        check_timing.enter("waiting_tls_heap", manual);
        return "tls_heap_guard";
    }

    check.reset(new(std::nothrow) ReleaseCheck);
    if (!check) {
        check_timing.enter("allocation_failed", true);
        return "update_task_alloc_failed";
    }
    check->generation = ++check_generation;
    check->manual = manual;
    check->external_stack = external;
    const auto caps = external ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL;
    check_timing.enter("task_dispatch");
    if (xTaskCreatePinnedToCoreWithCaps(check_task, "ota_check", TASK_STACK_BYTES,
            check.get(), tskIDLE_PRIORITY, &check->task, 0, caps | MALLOC_CAP_8BIT) != pdPASS) {
        check.reset();
        check_timing.enter("task_failed", true);
        return "update_task_alloc_failed";
    }
    return nullptr;
}

void finish_check() {
    if (!check_done.load(std::memory_order_acquire) || !lock()) return;
    if (eTaskGetState(check->task) != eSuspended) {
        unlock();
        return;
    }
    check_interrupted_locked();
    auto result = std::move(check);
    check_done.store(false, std::memory_order_relaxed);
    unlock();
    vTaskDeleteWithCaps(result->task);
    check_timing.enter("publish");

    // Keep OP_CHECK until cleanup. NVS writes need the loop's internal stack.
    if (!result->interrupted && !result->error[0] && result->migration[0]) {
        Config::Guard guard;
        if (operation_allowed(&result->generation) && Config::get().update_url == work_url) {
            if (Config::migrate_update_url(work_url, result->migration)) {
                config_changed();
                const auto from = url_for_log(work_url);
                const auto to = url_for_log(result->migration);
                Log::logf(CAT_OTA, LOG_INFO, "update URL migrated from=%.*s to=%.*s\n",
                          static_cast<int>(from.size()), from.data(),
                          static_cast<int>(to.size()), to.data());
            } else {
                Log::logf(CAT_OTA, LOG_WARN, "could not save migrated update URL\n");
            }
        }
    }

    if (!lock()) return;
    runtime.operation = OP_NONE;
    if (result->generation != check_generation || result->deferred ||
        (result->interrupted && strcmp(result->error, "ble_restore_failed"))) {
        if (result->generation == check_generation) {
            check_timing.enter(result->deferred ? "waiting_tls_heap" : "interrupted");
            runtime.next_check_ms = millis() + (result->deferred ? HEAP_RETRY_MS : 0);
            if (!runtime.next_check_ms) runtime.next_check_ms = 1;
        } else check_timing.enter("invalidated", true);
        unlock(true);
        return;
    }
    if (!result->error[0]) {
        const auto *partition = esp_ota_get_next_update_partition(nullptr);
        if (!partition || result->artifact.image_size > partition->size)
            strcpy(result->error, "artifact_too_large");
    }
    const bool failed = result->error[0];
    runtime.result = result->available ? State::Available : State::Current;
    runtime.last_check_ms = millis();
    runtime.report_wait_since_ms = 0;
    runtime.next_check_ms = runtime.last_check_ms + (failed ? RETRY_INTERVAL_MS : CHECK_INTERVAL_MS);
    available_artifact = failed ? OtaRelease::Artifact{} : result->artifact;
    snprintf(runtime.update_version, sizeof(runtime.update_version), "%s", result->version);
    runtime.version_comparable = result->comparable;
    published_notes = failed ? nullptr : std::move(result->notes);
    runtime.release_notes_id = published_notes ? published_notes->id : 0;
    runtime.error[0] = 0;
    if (failed) set_error_locked(result->error);
    check_timing.enter(failed ? "failed" : "finished", true);
    unlock(true);
    if (failed) {
        Log::logf(CAT_OTA, LOG_WARN, "Release check failed: %s\n", result->error);
    } else {
        Log::logf(CAT_OTA, result->available ? LOG_INFO : LOG_DEBUG, "Release check: latest=%s available=%d\n",
                  result->version, result->available);
    }
}

void abort_install(const char *error) {
    abort_image();

    if (lock()) {
        runtime.operation = OP_NONE;
        runtime.reboot_pending = false;
        runtime.reboot_at_ms = 0;
        set_error_locked(error);
        unlock(true);
    }
    Arbiter::set_state(SYS_IDLE);
    Log::logf(CAT_OTA, LOG_ERROR, "Firmware install failed: %s\n",
              error ? error : "install_failed");
}

bool install_continue(void *) {
    if (!lock(pdMS_TO_TICKS(50))) return false;
    bool allowed = runtime.operation == OP_INSTALL &&
                   Arbiter::get_state() == SYS_OTA_ESP;
    unlock();
    return allowed;
}

bool install_write(void *context, size_t offset, const uint8_t *data, size_t len) {
    if (!lock(pdMS_TO_TICKS(100))) return false;
    if (runtime.operation == OP_INSTALL && !runtime.total_size && context)
        runtime.total_size = *static_cast<size_t *>(context);
    bool expected = runtime.operation == OP_INSTALL && offset == runtime.bytes &&
                    runtime.bytes <= runtime.total_size &&
                    len <= runtime.total_size - runtime.bytes;
    unlock();
    if (!expected) return false;

    if (!write_image(offset, data, len)) return false;

    if (lock()) {
        uint8_t before = progress_percent(runtime.bytes, runtime.total_size);
        runtime.bytes += len;
        unlock(before != progress_percent(runtime.bytes, runtime.total_size));
    }
    return true;
}

bool prepare_image(size_t wire_size, size_t image_size, OtaImage::Encoding encoding,
                   const char *&error) {
    const uint32_t started = millis();
    error = "stream_suspend_failed";
    if (!LiveStream::suspend_for_ota()) return false;
    error = "prepare_timeout";
    if (millis() - started >= UploadIdleSeconds * 1000) return false;
    // Keep the hook for the process lifetime; it never retains worker state.
    static const esp_err_t idle_hook_result =
        esp_register_freertos_idle_hook_for_cpu(observe_idle0, 0);
    if (idle_hook_result != ESP_OK) {
        error = "prepare_idle_hook_failed";
        return false;
    }
    if (!image_writer.prepare(wire_size, image_size, encoding)) {
        error = image_writer.status().error;
        return false;
    }
    bool done = false;
    bool erased = false;
    uint32_t erase_idle_generation = 0;
    uint32_t erase_ms = 0, max_erase_ms = 0, steps = 0;
    while (!done) {
        if (millis() - started >= UploadIdleSeconds * 1000) break;
        // A delay alone does not prove IDLE0 ran under competing load.
        if (erased && idle0_generation.load(std::memory_order_relaxed) ==
                          erase_idle_generation) {
            vTaskDelay(1);
            continue;
        }
        const uint32_t step_started = millis();
        const bool ok = image_writer.prepare_step(done);
        const uint32_t step_ms = millis() - step_started;
        erase_ms += step_ms;
        max_erase_ms = std::max(max_erase_ms, step_ms);
        ++steps;
        if (!ok) {
            error = image_writer.status().error;
            break;
        }
        erased = true;
        erase_idle_generation = idle0_generation.load(std::memory_order_relaxed);
        if (!done) vTaskDelay(1);
    }
    Log::logf(CAT_OTA, LOG_INFO,
        "Prepare result=%s steps=%u erase_ms=%u max_erase_ms=%u elapsed_ms=%u\n",
        done ? "ready" : error, unsigned(steps), unsigned(erase_ms),
        unsigned(max_erase_ms), unsigned(millis() - started));
    if (!done) return false;
    error = nullptr;
    return true;
}

void prepare_upload_task(void *) {
    vTaskDelay(pdMS_TO_TICKS(100));
    const char *error = nullptr;
    auto &upload = runtime.upload;
    const bool ok = prepare_image(upload.wire_size, upload.size, upload.encoding, error);
    if (lock()) {
        runtime.upload_preparing = false;
        runtime.upload_prepared = ok;
        runtime.upload_activity_ms = millis();
        if (ok) {
            snprintf(upload.partition, sizeof(upload.partition), "%s", image_writer.status().partition);
        } else {
            image_writer.abort();
            runtime.operation = OP_NONE;
            set_error_locked(error ? error : "prepare_timeout");
            Arbiter::set_state(SYS_IDLE);
        }
        unlock(true);
    }
    vTaskDelete(nullptr);
}

void install_task(void *) {
    OtaRelease::Artifact artifact;
    bool direct_url = false;
    if (lock()) {
        direct_url = work_url[0];
        if (direct_url) {
            artifact = {};
            snprintf(artifact.url, sizeof(artifact.url), "%s", work_url);
        } else artifact = available_artifact;
        unlock();
    }

    // Let the main loop suspend live streams after entering the OTA state.
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!install_continue(nullptr)) {
        abort_install("install_cancelled");
        vTaskDelete(nullptr);
        return;
    }

    const char *prepare_error = nullptr;
    if (!prepare_image(artifact.size, artifact.image_size,
                       direct_url ? OtaImage::Encoding::Auto :
                       artifact.zlib ? OtaImage::Encoding::Zlib : OtaImage::Encoding::Plain,
                       prepare_error)) {
        abort_install(prepare_error);
        vTaskDelete(nullptr);
        return;
    }
    if (!begin_image(artifact.size, artifact.image_size,
                     direct_url ? OtaImage::Encoding::Auto :
                     artifact.zlib ? OtaImage::Encoding::Zlib : OtaImage::Encoding::Plain)) {
        abort_install(image_status().error);
        vTaskDelete(nullptr);
        return;
    }

    OtaUrl::Error transport_error;
    size_t response_size = artifact.size;
    if (!OtaUrl::stream(artifact.url, artifact.size, install_write,
                        install_continue, &response_size, transport_error, &response_size)) {
        abort_install(image_status().error ? image_status().error :
                      transport_error.code[0] ? transport_error.code
                                              : "firmware_fetch_failed");
        vTaskDelete(nullptr);
        return;
    }

    if (!finish_image()) {
        abort_install(image_status().error);
        vTaskDelete(nullptr);
        return;
    }

    char partition_name[17] = {};
    snprintf(partition_name, sizeof(partition_name), "%s",
             image_status().partition);
    if (lock()) {
        runtime.operation = OP_NONE;
        runtime.reboot_pending = true;
        runtime.reboot_at_ms = millis() + REBOOT_DELAY_MS;
        runtime.error[0] = '\0';
        unlock(true);
    }
    Log::logf(CAT_OTA, LOG_INFO,
              "Firmware installed to '%s', rebooting\n", partition_name);
    vTaskDelete(nullptr);
}

bool start_worker(TaskFunction_t function, const char *name, void *argument = nullptr) {
    BaseType_t result = xTaskCreatePinnedToCore(
        function, name, TASK_STACK_BYTES, argument, 1, nullptr, 0);
    return result == pdPASS;
}

const char *update_blocked_locked(UpdateTarget target = UpdateTarget::Bridge, Operation expected = OP_NONE,
                                  const TaskCoordination::Conditions &state = TaskCoordination::conditions()) {
    const bool flash = target == UpdateTarget::ResmedFlash;
    const bool resmed = flash || target == UpdateTarget::ResmedStaging;
    const TaskCoordination::UpdateConditions inputs{
        runtime.initialized && (!flash || mutex),
        runtime.operation != expected || runtime.reboot_pending != (target == UpdateTarget::UploadedImage),
        flash ? AirSenseState::system_idle() : AirSenseState::esp_update_allowed(),
        ResmedOta::is_active(), OxiArbiter::is_feeding(), resmed && ExportSync::busy()
    };
    return inputs.blocked(state, !resmed);
}

const char *start_blocked(const char **upload_reason = nullptr, Operation expected = OP_NONE) {
    const auto state = TaskCoordination::conditions();
    const auto *upload = update_blocked_locked(UpdateTarget::Bridge, expected, state);
    if (upload_reason) *upload_reason = upload;
    if (upload) return upload;
    return state.online ? nullptr : "network_unavailable";
}

const char *cached_start_blocked() {
    const char *upload;
    const auto *blocked = start_blocked(&upload);
    const auto *manual = runtime.manual_since_ms ? "ota_busy" : blocked;
    if (blocked != last_blocked || upload != last_upload_blocked || manual != last_check_blocked) {
        last_check_blocked = manual;
        status_revision.fetch_add(1);
        last_upload_blocked = upload;
        last_blocked = blocked;
    }
    return blocked;
}

// Pending requests own the OTA slot, not the UART, flash or network.
// Recheck the device before starting a writer or booting an uploaded image.
const char *dispatch_firmware_locked() {
    // Installing supersedes a queued check, including on failure.
    runtime.manual_since_ms = 0;
    const bool install = runtime.operation == OP_INSTALL;
    const bool reboot = runtime.operation == OP_NONE;
    const char *error = reboot ? update_blocked_locked(UpdateTarget::UploadedImage) :
        install ? start_blocked(nullptr, OP_INSTALL) : update_blocked_locked(UpdateTarget::Bridge, OP_MANUAL);
    if (!error && install && !work_url[0] && !available_artifact.size) error = "update_not_available";
    if (!error && TaskCoordination::runtime.firmware_waiting()) {
        if (!runtime.firmware_deadline_ms)
            runtime.firmware_deadline_ms = std::max<uint32_t>(1, millis() + UploadIdleSeconds * 1000);
        if (!deadline_due(millis(), runtime.firmware_deadline_ms)) return nullptr;
        error = "background_work_active";
    }
    runtime.firmware_deadline_ms = 0;
    if (reboot) {
        if (!error) return nullptr;
        runtime.reboot_pending = false;
    } else if (!error) {
        Arbiter::set_state(SYS_OTA_ESP);
        if (start_worker(install ? install_task : prepare_upload_task,
                         install ? "ota_install" : "ota_prepare")) return nullptr;
        Arbiter::set_state(SYS_IDLE);
        error = install ? "install_task_alloc_failed" : "prepare_task_alloc_failed";
    }
    runtime.upload_preparing = false;
    runtime.operation = OP_NONE;
    set_error_locked(error);
    return error;
}

}  // namespace

ReleaseNotes::~ReleaseNotes() { heap_caps_free(text); }

std::shared_ptr<const ReleaseNotes> release_notes(uint32_t id) {
    if (!id || !lock(pdMS_TO_TICKS(50))) return {};
    auto result = published_notes && published_notes->id == id ? published_notes : nullptr;
    unlock();
    return result;
}

void init() {
    Config::Guard guard;
    auto &cfg = Config::get();
    esp_ota_mark_app_valid_cancel_rollback();
    if (!mutex) mutex = xSemaphoreCreateRecursiveMutex();
    if (!mutex || !lock()) return;
    runtime = {};
    do { runtime.boot_id = esp_random(); } while (!runtime.boot_id);
    runtime.last_upload_id = runtime.boot_id;
    const auto *running = esp_ota_get_running_partition();
    if (running) runtime.running_partition = running->label;
    runtime.initialized = cfg.wifi_mode != WIFI_MODE_OFF;
    runtime.enabled = runtime.initialized && cfg.update_url.length() > 0;
    runtime.next_check_ms = millis() + INITIAL_CHECK_DELAY_MS;
    unlock(true);

    if (!runtime.initialized) return;
    Log::logf(CAT_OTA, LOG_DEBUG,
              "Ready, release target=%s\n", AB_OTA_RELEASE_TARGET);
}

bool request_reboot(bool (*prepare)()) {
    if ((prepare && !mutex) || !lock()) {
        if (prepare) Log::logf(CAT_OTA, LOG_WARN, "Prepared reboot refused: ota_unavailable\n");
        return false;
    }
    const char *rejected = nullptr;
    if (!SdStorage::local_access_allowed()) rejected = "usb_storage_active";
    if (!rejected && prepare) {
        if (runtime.operation != OP_NONE || ResmedOta::is_active()) rejected = "ota_busy";
        else if (runtime.reboot_pending) rejected = "reboot_pending";
        else rejected = reboot_image_blocked();
    }
    // A client may stage the file without rebooting. An export can resume
    // between upload confirmation and the separate activation request.
    const bool activate = !prepare && !runtime.reboot_pending && runtime.operation == OP_NONE && runtime.upload.ready;
    if (!rejected && activate && !TaskCoordination::runtime.request_firmware())
        rejected = "background_work_active";
    if (rejected) {
        unlock();
        Log::logf(CAT_OTA, LOG_WARN, "Prepared reboot refused: %s\n", rejected);
        return false;
    }
    const bool changed = !runtime.reboot_pending;
    if (changed) {
        runtime.reboot_pending = true;
        runtime.reboot_at_ms = millis() + REBOOT_DELAY_MS;
        runtime.reboot_prepare = prepare;
        if (activate) rejected = dispatch_firmware_locked();
        else TaskCoordination::runtime.reboot_pending();
    }
    unlock(changed);
    return !rejected;
}

void expire_upload_locked() {
    if (runtime.operation == OP_MANUAL && !runtime.resmed_staging &&
        !runtime.upload_preparing &&
        (runtime.upload_prepared || runtime.manual_image_started) &&
        millis() - runtime.upload_activity_ms >= UploadIdleSeconds * 1000) {
        const char *error = runtime.upload_prepared ? "prepare_expired" : "upload_timeout";
        image_writer.abort();
        runtime.upload_prepared = false;
        runtime.manual_image_started = false;
        runtime.operation = OP_NONE;
        set_error_locked(error);
        status_revision.fetch_add(1);
        Arbiter::set_state(SYS_IDLE);
        Log::logf(CAT_OTA, LOG_ERROR, "%s\n", error);
    }
}

static bool manual_report_wait(uint32_t since) {
    const auto tasks = TaskCoordination::conditions().tasks;
    return tasks.exporting ||
        tasks.reports.delay(!since || uint32_t(millis() - since) < TaskCoordination::ReportWaitMs, false);
}

static bool start_check(bool manual, const char **error, bool resume = false) {
    Config::Guard guard;
    auto &cfg = Config::get();
    if (error) *error = nullptr;
    if (!mutex || !lock()) {
        if (error) *error = "ota_unavailable";
        return false;
    }
    const char *rejected = start_blocked();
    if (resume != bool(runtime.manual_since_ms)) rejected = "ota_busy";
    if (!runtime.enabled) rejected = "update_check_disabled";
    else if (cfg.update_url.length() >= sizeof(work_url) ||
             !OtaUrl::supported(cfg.update_url.c_str()))
        rejected = "update_url_invalid";
    if (!rejected) {
        const bool wait = manual && manual_report_wait(runtime.manual_since_ms);
        if (!wait) {
            runtime.operation = OP_CHECK;
            snprintf(work_url, sizeof(work_url), "%s", cfg.update_url.c_str());
            rejected = launch_check(manual);
            if (!rejected) {
                runtime.manual_since_ms = 0;
                unlock(true);
                return true;
            }
            runtime.operation = OP_NONE;
        }

        // A transfer can win the network between the check and the claim.
        if (wait || (manual && !strcmp(rejected, "background_work_active"))) {
            if (!resume) runtime.manual_since_ms = std::max<uint32_t>(1, millis());
            unlock(!resume);
            return true;
        }
        runtime.manual_since_ms = 0;
        const bool temporary = !strcmp(rejected, "tls_heap_guard") ||
            !strcmp(rejected, "background_work_active");
        if (!manual && temporary) runtime.next_check_ms = millis() + HEAP_RETRY_MS;
        else if (!temporary || resume) {
            set_error_locked(rejected);
            status_revision.fetch_add(1);
        }
    }
    unlock();
    if (error) *error = rejected;
    return false;
}

void handle() {
    finish_check();
    bool initialized = false;
    bool reboot = false;
    bool (*prepare)() = nullptr;
    bool auto_check = false, manual_check = false;
    if (lock(pdMS_TO_TICKS(10))) {
        expire_upload_locked();
        if (runtime.firmware_deadline_ms) {
            dispatch_firmware_locked();
            if (!runtime.firmware_deadline_ms) status_revision.fetch_add(1);
        }
        initialized = runtime.initialized;
        reboot = runtime.operation == OP_NONE && runtime.reboot_pending && !runtime.firmware_deadline_ms &&
                 deadline_due(millis(), runtime.reboot_at_ms);
        if (reboot) prepare = runtime.reboot_prepare;
        const auto *blocked = cached_start_blocked();
        auto_check = automatic_check_due_locked(blocked);
        manual_check = runtime.manual_since_ms && !blocked && !manual_report_wait(runtime.manual_since_ms);
        unlock();
    }
    if (reboot) {
        // Keep reboot_pending reserved while preparation runs outside the lock.
        const char *image_blocked = prepare ? reboot_image_blocked() : nullptr;
        if (prepare && (image_blocked || !prepare())) {
            if (lock()) {
                runtime.reboot_pending = false;
                runtime.reboot_at_ms = 0;
                runtime.reboot_prepare = nullptr;
                unlock(true);
            }
            Log::logf(CAT_OTA, LOG_ERROR,
                      "Prepared reboot cancelled: %s\n",
                      image_blocked ? image_blocked : "preparation_failed");
            return;
        }
        delay(50);
        ESP.restart();
        return;
    }
    if (!initialized) return;
    if (manual_check) start_check(true, nullptr, true);
    else if (auto_check) {
        if (!start_check(false, nullptr) && lock(pdMS_TO_TICKS(10))) {
            if (automatic_check_due_locked(start_blocked()))
                runtime.next_check_ms = millis() + RETRY_INTERVAL_MS;
            unlock();
        }
    }
}

bool request_check(const char **error) {
    return start_check(true, error);
}

bool request_install(const char **error, const char *url) {
    if (error) *error = nullptr;
    if (!mutex || !lock()) {
        if (error) *error = "ota_unavailable";
        return false;
    }
    const char *rejected = start_blocked();
    if (!rejected && url && (strlen(url) >= sizeof(work_url) || !OtaUrl::supported(url)))
        rejected = "update_url_invalid";
    if (!rejected && !url && ((runtime.result != State::Available && runtime.result != State::Current) ||
                     !available_artifact.size))
        rejected = "update_not_available";
    if (!rejected && !TaskCoordination::runtime.request_firmware())
        rejected = "background_work_active";
    if (!rejected) {
        snprintf(work_url, sizeof(work_url), "%s", url ? url : "");
        runtime.operation = OP_INSTALL;
        runtime.upload = {};
        runtime.bytes = 0;
        runtime.total_size = url ? 0 : available_artifact.size;
        runtime.error[0] = '\0';
        rejected = dispatch_firmware_locked();
        unlock(true);
        if (error) *error = rejected;
        return !rejected;
    }
    unlock();
    if (error) *error = rejected;
    return false;
}

void config_changed() {
    Config::Guard guard;
    auto &cfg = Config::get();
    if (!lock()) return;
    // Keep the worker's lease until it exits; invalidation cancels its fetch.
    ++check_generation;
    runtime.manual_since_ms = 0;
    runtime.enabled = runtime.initialized && cfg.update_url.length() > 0;
    runtime.result = State::Idle;
    runtime.update_version[0] = '\0';
    runtime.error[0] = '\0';
    runtime.version_comparable = true;
    published_notes.reset();
    runtime.release_notes_id = 0;
    available_artifact = {};
    runtime.report_wait_since_ms = 0;
    runtime.next_check_ms = millis() + INITIAL_CHECK_DELAY_MS;
    unlock(true);
}

uint32_t revision() { return status_revision.load(); }

const char *state_name(State state) {
    switch (state) {
    case State::Disabled: return "disabled";
    case State::Idle: return "idle";
    case State::Checking: return "checking";
    case State::Current: return "current";
    case State::Available: return "available";
    case State::Installing: return "installing";
    case State::Rebooting: return "rebooting";
    case State::Busy: return "busy";
    case State::Error: return "error";
    }
    return "error";
}

bool get_status(Status &status) {
    memset(&status, 0, sizeof(status));
    if (!lock(pdMS_TO_TICKS(50))) return false;
    status.blocked = cached_start_blocked();
    status.upload_blocked = last_upload_blocked;
    status.check_blocked = last_check_blocked;
    status.revision = status_revision.load();
    status.boot_id = runtime.boot_id;
    status.running_partition = runtime.running_partition;
    status.upload = runtime.upload;
    status.upload_preparing = runtime.upload_preparing;
    status.upload_prepared = runtime.upload_prepared;
    status.waiting_for_export = runtime.firmware_deadline_ms != 0;
    status.state = runtime.reboot_pending ? State::Rebooting :
        runtime.operation == OP_CHECK ? State::Checking :
        runtime.operation == OP_INSTALL ? State::Installing :
        runtime.operation != OP_NONE ? State::Busy :
        runtime.manual_since_ms ? State::Checking :
        runtime.result == State::Error ? State::Error :
        !runtime.enabled ? State::Disabled : runtime.result;
    status.bytes = runtime.bytes;
    status.total_size = runtime.total_size;
    status.progress = progress_percent(runtime.bytes, runtime.total_size);
    status.last_check_age_ms = runtime.last_check_ms
        ? millis() - runtime.last_check_ms : 0;
    status.version_comparable = runtime.version_comparable;
    status.release_installable = available_artifact.size &&
        (runtime.result == State::Available || runtime.result == State::Current);
    status.release_notes_id = runtime.release_notes_id;
    snprintf(status.update_version, sizeof(status.update_version), "%s",
             runtime.update_version);
    if (status.state == State::Error)
        snprintf(status.error, sizeof(status.error), "%s", runtime.error);
    unlock();
    return true;
}

bool request_upload_prepare(size_t wire_size, size_t image_size,
                            OtaImage::Encoding encoding, const char **error) {
    if (!wire_size) { if (error) *error = "invalid_upload_size"; return false; }
    if (!lock()) return false;
    if (!begin_manual_upload(error)) { unlock(); return false; }
    if (!++runtime.last_upload_id) ++runtime.last_upload_id;
    runtime.upload.id = runtime.last_upload_id;
    runtime.upload.wire_size = wire_size;
    runtime.upload.size = image_size;
    runtime.upload.encoding = encoding;
    runtime.upload_preparing = true;
    runtime.upload_prepared = false;
    runtime.error[0] = 0;
    runtime.result = State::Idle;
    const auto *rejected = dispatch_firmware_locked();
    unlock(true);
    if (error) *error = rejected;
    return !rejected;
}

bool owns_upload(uint32_t lease) {
    if (!lock()) return false;
    const bool owned = runtime.operation == OP_MANUAL && runtime.manual_image_started &&
        runtime.upload.id == lease;
    unlock();
    return owned;
}

bool claim_prepared_upload(uint32_t &lease, const char **error, uint32_t expected) {
    if (!lock()) return false;
    const bool ready = runtime.operation == OP_MANUAL && runtime.upload_prepared &&
        (!expected || expected == runtime.upload.id) &&
        millis() - runtime.upload_activity_ms < UploadIdleSeconds * 1000;
    if (!ready) { if (error) *error = "prepare_required"; unlock(); return false; }
    runtime.upload_prepared = false;
    runtime.manual_image_started = true;
    const auto &upload = runtime.upload;
    lease = upload.id;
    runtime.upload_activity_ms = millis();
    const bool ok = image_writer.begin(upload.wire_size, upload.size, upload.encoding);
    if (!ok) {
        const char *reason = image_writer.status().error;
        if (error) *error = reason;
        runtime.manual_image_started = false;
        runtime.operation = OP_NONE;
        set_error_locked(reason);
        Arbiter::set_state(SYS_IDLE);
    }
    unlock(true);
    return ok;
}

bool begin_manual_upload(const char **error, bool resmed_staging) {
    if (error) *error = "ota_unavailable";
    if (!lock()) return false;
    const char *blocked = update_blocked_locked(resmed_staging ? UpdateTarget::ResmedStaging : UpdateTarget::Bridge);
    if (!blocked && !resmed_staging && !TaskCoordination::runtime.request_firmware())
        blocked = "background_work_active";
    const bool allowed = !blocked;
    if (allowed) {
        runtime.operation = OP_MANUAL;
        // A new writer may erase the previous upload's target partition.
        runtime.upload = {};
        runtime.resmed_staging = resmed_staging;
        runtime.manual_image_started = false;
        runtime.bytes = 0;
        runtime.total_size = 0;
    }
    unlock(allowed);
    if (error) *error = blocked;
    return allowed;
}

void end_manual_upload(bool success, const char *error) {
    if (!lock()) return;
    bool ended = runtime.operation == OP_MANUAL;
    const bool image_started = ended && runtime.manual_image_started;
    const OtaImage::Status image = image_started ? image_writer.status() : OtaImage::Status{};
    if (image_started && success) {
        runtime.upload.ready = true;
        runtime.upload.size = image.bytes;
        runtime.upload.wire_size = image.wire_bytes;
        runtime.upload.encoding = image.encoding;
    }
    if (ended && !success) set_error_locked(image.error ? image.error : error);
    if (ended) {
        image_writer.abort();
        runtime.firmware_deadline_ms = 0;
        runtime.upload_prepared = runtime.upload_preparing = false;
        runtime.manual_image_started = false;
        runtime.operation = OP_NONE;
    }
    unlock(ended);
    if (ended && !success) {
        if (image_started)
            Log::logf(CAT_OTA, LOG_ERROR,
                "HTTP upload failed stage=%s bytes=%u wire=%u: %s\n",
                image.error_stage ? image.error_stage : "transport",
                unsigned(image.bytes), unsigned(image.wire_bytes),
                image.error ? image.error : error ? error : "upload_failed");
        else
            Log::logf(CAT_OTA, LOG_ERROR, "HTTP upload failed: %s\n", error ? error : "upload_failed");
    }
}

bool begin_image(size_t wire_size, size_t image_size, OtaImage::Encoding encoding) {
    if (!lock()) return false;
    const bool owned = runtime.operation == OP_INSTALL;
    unlock();
    return owned && image_writer.begin(wire_size, image_size, encoding);
}

bool write_image(size_t index, const uint8_t *data, size_t len) {
    if (!lock()) return false;
    const bool owned = runtime.operation == OP_INSTALL ||
        (runtime.operation == OP_MANUAL && runtime.manual_image_started);
    const bool ok = owned && image_writer.write(index, data, len);
    if (ok && runtime.operation == OP_MANUAL) runtime.upload_activity_ms = millis();
    unlock();
    return ok;
}

bool finish_image() {
    if (!lock()) return false;
    const bool owned = runtime.operation == OP_INSTALL ||
        (runtime.operation == OP_MANUAL && runtime.manual_image_started);
    const bool ok = owned && image_writer.finish();
    unlock();
    return ok;
}
void abort_image() { if (lock()) { image_writer.abort(); unlock(); } }
const OtaImage::Status &image_status() { return image_writer.status(); }

const char *resmed_flash_blocked(bool from_manual_upload) {
    if (!lock(pdMS_TO_TICKS(20))) return "ota_busy";
    const auto *blocked = update_blocked_locked(UpdateTarget::ResmedFlash, from_manual_upload ? OP_MANUAL : OP_NONE);
    unlock();
    return blocked;
}

bool begin_resmed_flash(const char **error, bool from_manual_upload) {
    if (error) *error = "ota_unavailable";
    if (!lock()) return false;
    const char *blocked = resmed_flash_blocked(from_manual_upload);
    const bool allowed = !blocked;
    if (allowed) {
        runtime.operation = OP_RESMED;
    }
    unlock(allowed);
    if (error) *error = blocked;
    return allowed;
}

void end_resmed_flash() {
    if (!lock()) return;
    const bool ended = runtime.operation == OP_RESMED;
    if (ended) runtime.operation = OP_NONE;
    unlock(ended);
}

void cancel_resmed_flash_claim() {
    // Compatibility for old admission callers; an active worker owns cleanup.
    if (!ResmedOta::is_active()) end_resmed_flash();
}

bool busy() {
    if (!lock(pdMS_TO_TICKS(20))) return true;
    bool result = runtime.operation != OP_NONE || runtime.reboot_pending;
    unlock();
    return result;
}

}  // namespace OtaManager

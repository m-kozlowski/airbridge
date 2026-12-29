#include "sd_storage.h"
#include "task_coordination.h"
#include "oxi_export_path.h"
#include "export_destination.h"
#if AB_STORAGE_HAS_SDCARD
#include "fatfs_cursor.h"
#endif

#include <Arduino.h>
#include <algorithm>
#include <errno.h>
#include <string.h>

#include "board.h"
#include "debug_log.h"
#include "oxi_restart_probe.h"
#include "usb_storage.h"

#if AB_STORAGE_HAS_SDCARD
#include <iterator>
#include <limits>
#include <ctime>
#include <new>
#include <unistd.h>
#include <FS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#if AB_STORAGE_SPI_SD_ENABLED
#include "sd_spi_card.h"
#include "sd_spi_hooks.h"
#else
#include <SD_MMC.h>
#include <driver/sdmmc_host.h>
#include <driver/sdmmc_defs.h>
#include <esp_memory_utils.h>
#include <sdmmc_cmd.h>
#endif
#include <esp_vfs_fat.h>
#include <ff.h>
#include <diskio_impl.h>
#if !AB_STORAGE_SPI_SD_ENABLED
#include <diskio_sdmmc.h>
#endif
#include <esp_heap_caps.h>
#include "sd_card_epoch.h"
#include "sd_upload_restore.h"
#include "storage_cleanup.h"
#include "sd_oxi_intent.h"
#include "memory_manager.h"
#include "uart_arbiter.h"
#include "airsense_state.h"
#include "airbridge_ota.h"
#include "resmed_ota.h"
#endif

namespace SdStorage {

static Status status = {
    AB_STORAGE_HAS_SDCARD != 0,
    false,
    0,
    0,
    0,
    "",
};
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t file_mutation_revision[size_t(FileScope::Count)] = {};
static void (*session_file_change)(const char *, const char *, uint32_t) = nullptr;

void observe_session_files(void (*changed)(const char *, const char *, uint32_t)) {
    portENTER_CRITICAL(&status_mux);
    session_file_change = changed;
    portEXIT_CRITICAL(&status_mux);
}

static uint32_t mount_generation = 0;
static uint32_t directory_generation = 0;

namespace {
bool paths_overlap(const char *left, const char *right) {
    if (!left || !*left || !right || !*right) return false;
    size_t a = strlen(left), b = strlen(right);
    while (a > 1 && left[a - 1] == '/') --a;
    while (b > 1 && right[b - 1] == '/') --b;
    const size_t common = std::min(a, b);
    if (strncasecmp(left, right, common)) return false;
    return a == b || common == 1 || (a < b ? right[a] : left[b]) == '/';
}

uint32_t file_scope_mask(const char *path) {
    constexpr uint32_t all = (1u << unsigned(FileScope::Count)) - 1;
    if (!path || path[0] != '/') return all;
    constexpr uint32_t recording = 1u << unsigned(FileScope::Recording);
    constexpr uint32_t reports = 1u << unsigned(FileScope::Reports);
    constexpr uint32_t exports = 1u << unsigned(FileScope::Export);
    // A card-wide file can change without altering any session's receipt.
    constexpr uint32_t rows = exports | (1u << unsigned(FileScope::ExportRows));
    constexpr uint32_t catalog = rows | (1u << unsigned(FileScope::Catalog));
    constexpr uint32_t receipts = rows | (1u << unsigned(FileScope::Receipts));
    constexpr uint32_t firmware = 1u << unsigned(FileScope::Firmware);
    constexpr uint32_t sessions = 1u << unsigned(FileScope::SessionFiles);
    constexpr uint32_t str = exports | (1u << unsigned(FileScope::Str));
    constexpr uint32_t sources = recording | reports;
    constexpr uint32_t identification = recording | exports | (1u << unsigned(FileScope::Identification));
    static constexpr struct { const char *path; uint32_t scopes; } roots[] = {
        {"/DATALOG", sources | rows | sessions},
        {"/STR.edf", sources | str}, {"/STR.edf.part", sources | str},
        {"/STR.edf.bak", sources | str},
        {"/Identification.tgt", identification}, {"/Identification.crc", identification},
        {"/Identification.tgt.part", identification}, {"/Identification.crc.part", identification},
        {"/Identification.tgt.bak", identification}, {"/Identification.crc.bak", identification},
        {"/airbridge/catalog", catalog | sources},
        {"/airbridge/catalog.bin", catalog | sources},
        {"/airbridge/catalog.bin.part", catalog | sources},
        {"/airbridge/catalog.bin.bak", catalog | sources},
        {"/airbridge/sources.bin", reports | sessions},
        {"/airbridge/sources.part", reports | sessions},
        {"/airbridge/pending", recording},
        {"/airbridge/strjobs", recording | (1u << unsigned(FileScope::PendingBanks))},
        {"/airbridge/exports", receipts | (1u << unsigned(FileScope::ReceiptBanks))},
        {"/airbridge/oxi-index/count.tmp", 1u << unsigned(FileScope::Receipts)},
        {"/airbridge/report", reports},
        {"/airbridge/report-v2", reports},
        {"/airbridge/report-v2-gc.bin", reports},
        {"/airbridge/report-v2-gc.part", reports},
        {"/airbridge/resmed-firmware", firmware},
    };
    uint32_t mask = 1u << unsigned(FileScope::All);
    // Any path component may be a short FAT alias; its owner is unknown.
    if (strchr(path + 1, '~')) return all;
    for (const auto &root : roots)
        if (paths_overlap(path, root.path)) mask |= root.scopes;
    if (paths_overlap(path, "/airbridge/oxidata")) {
        const char *ext = strrchr(strrchr(path, '/'), '.');
        if (!ext || !strcasecmp(ext, ".bin") || !strcasecmp(ext, ".csv") || !strcasecmp(ext, ".rev"))
            mask |= 1u << unsigned(FileScope::OximetryExport);
        if (!ext || !strcasecmp(ext, ".bin") || !strcasecmp(ext, ".json"))
            mask |= 1u << unsigned(FileScope::Oximetry);
        // Creating clock/YYYY/MM before the first observation in a new month
        // does not touch any BIN in the source's recording directories.
        constexpr char prefix[] = "/airbridge/oxidata/";
        const char *sub = !strncasecmp(path, prefix, sizeof(prefix) - 1)
            ? strchr(path + sizeof(prefix) - 1, '/') : nullptr;
        const bool clock = sub && !strncasecmp(sub, "/clock", 6) && (!sub[6] || sub[6] == '/');
        if (!clock && !*oximetry_folder(path).day)
            mask |= 1u << unsigned(FileScope::OximetryExportUnknown);
        if (!clock && (!ext || !strcasecmp(ext, ".bin"))) mask |= 1u << unsigned(FileScope::RingSamples);
        if (!ext || (!strcasecmp(ext, ".csv") && !strncasecmp(strrchr(path, '/') + 1, "live-", 5)))
            mask |= 1u << unsigned(FileScope::LiveOximetry);
    }
    // Receipt directories are account-specific; the roots above cover ancestors.
    if (!strncasecmp(path, "/airbridge/", 11) && ExportSync::account_key(path + 11)) mask |= receipts;
    return mask;
}
}  // namespace

#if AB_STORAGE_HAS_SDCARD
namespace {
bool init_started = false;
bool formatting = false;
#if AB_STORAGE_SPI_SD_ENABLED
SdSpi::Card storage_card;
uint32_t spi_mount_clock_khz = 0;
char spi_mount_error[96] = {};
bool spi_power_cycle_required = false;
SpiError pending_spi;
uint32_t spi_started_ms = 0;
uint8_t spi_command = 0xff;
uint32_t spi_argument = 0;
bool spi_active = false;
#else
auto &storage_card = SD_MMC;
TaskHandle_t mount_caller = nullptr;
bool mount_driver_called = false;
esp_err_t mount_result = ESP_OK;
sdmmc_card_t *mount_card_info = nullptr;
sdmmc_card_t *mounted_sdmmc = nullptr; // Valid while the local FAT drive is registered.

// FatFs serializes transfers on the local volume, including direct leases.
constexpr size_t SECTOR_BYTES = 512;
BYTE *dma_buffer = nullptr;
UINT dma_sectors = 0;

void reserve_dma_buffer() {
    if (!mounted_sdmmc || mounted_sdmmc->csd.sector_size != SECTOR_BYTES) return;
    for (size_t bytes : {READ_CHUNK_BYTES, SECTOR_BYTES}) {
        dma_buffer = static_cast<BYTE *>(heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        if (dma_buffer) {
            dma_sectors = bytes / SECTOR_BYTES;
            break;
        }
    }
    if (!dma_buffer) Log::logf(CAT_STORAGE, LOG_WARN, "SDMMC DMA buffer unavailable, using SDK allocation\n");
}
#endif

// Caller holds status_mux. Only copy initialization results, never query the bus.
void clear_bus_status() {
    status.bus_active = false;
    status.bus_width = 0;
    status.sdmmc_dma_bytes = 0;
    status.bus_clock_khz = 0;
    status.card_type = CardType::Unknown;
#if AB_STORAGE_SPI_SD_ENABLED
    status.bus = Bus::Spi;
    status.bus_clock_limit_khz = AB_SPI_SD_FREQ_HZ / 1000;
#else
    status.bus = Bus::Sdmmc;
    status.bus_clock_limit_khz = AB_SDMMC_FREQ_KHZ;
#endif
}

#if AB_STORAGE_SPI_SD_ENABLED
void set_spi_bus_status(uint32_t clock_khz, sdcard_type_t type) {
    clear_bus_status();
    status.bus_active = type != CARD_NONE;
    status.bus_width = status.bus_active ? 1 : 0;
    status.bus_clock_khz = clock_khz;
    status.card_type = type == CARD_SDHC ? CardType::Sdhc : type == CARD_SD ? CardType::Sd :
        type == CARD_MMC ? CardType::Mmc : CardType::Unknown;
}
#else
void set_bus_status(const sdmmc_card_t *card) {
    clear_bus_status();
    status.bus_active = card != nullptr;
    status.sdmmc_dma_bytes = dma_sectors * SECTOR_BYTES;
    // IDF narrows log_bus_width during initialization; get_bus_width is the slot limit.
    status.bus_width = card && (card->log_bus_width == 0 ||
        card->log_bus_width == 2 || card->log_bus_width == 3)
        ? (1u << card->log_bus_width) : 0;
    status.bus_clock_khz = card && card->real_freq_khz > 0 ? card->real_freq_khz : 0;
    status.bus_clock_limit_khz = AB_SDMMC_FREQ_KHZ;
    status.card_type = !card ? CardType::Unknown : card->is_mmc ? CardType::Mmc :
        card->is_sdio ? CardType::Sdio :
        (card->ocr & SD_OCR_SDHC_CAP) ? CardType::Sdhc : CardType::Sd;
}
#endif

struct Request {
    enum Kind { Run, Acquire, Record, TryAcquire, Release, Close, Begin, End, Mount, UsbIo } kind;
    bool idle_only;
    uint16_t report_before;
    bool (*operation)(fs::FS &, void *);
    void *context;
    uint32_t generation;
    SemaphoreHandle_t done;
    bool success;
    TaskHandle_t caller;
    uint32_t file_id;
    Access access;
    FileScope writes = FileScope::Count;
    const char *path;
    const char *destination;
    Session::AdmissionNotify admission_notify;
    void *admission_context;
    Session::IoObserver observer;
    void *observer_context;
    bool waiting_for_reader;
};

void mount_card(bool known_usb_return = false);
void advance_usb();

QueueHandle_t recording_requests = nullptr;
QueueHandle_t requests = nullptr;
QueueHandle_t interactive_requests = nullptr;
QueueHandle_t background_requests = nullptr;
unsigned interactive_streak = 0;
uint32_t generation = 1;
struct Lease {
    uint32_t generation = 0;
    uint16_t report_before = 0;
    Access access = Access::Background;
    FileScope writes = FileScope::Count;
    char read_root[256] = {};
    uint32_t read_scopes = 0;

    void protect(const char *path) {
        snprintf(read_root, sizeof(read_root), "%s", path ? path : "");
        read_scopes = *read_root ? file_scope_mask(read_root) : 0;
    }
};
// Slot zero is the sole background/exclusive owner; the other slots are readers.
Lease sessions[3];
uint64_t background_write_floor = 0;
uint32_t active_sessions = 0;
uint32_t exclusive_waiter = 0;
// A yielded owner retries within 1 s. Reserve its next turn without keeping an
// abandoned request alive forever; its resumed session gets to finish once.
constexpr uint32_t BACKGROUND_RESUME_MS = 1500;
constexpr uint32_t BACKGROUND_TURN_MS = 100;
struct BackgroundWaiter {
    uint32_t token = 0;
    uint32_t requested_ms = 0;
    Session::AdmissionNotify notify = nullptr;
    void *context = nullptr;
    char client[16] = {};
    bool request_yield = false;
    FileScope writes = FileScope::Count;
};
// Report, export, ring archive, live CSV, recorder audit and EDF metadata.
BackgroundWaiter background_waiters[6];
bool background_queue_full = false;
bool background_send_blocked = false;
char first_background_client[16] = {};
uint32_t first_background_waiter = 0;
uint32_t first_background_waiter_at = 0;
uint32_t background_turn_at = 0;
bool background_resume_pending = false;
uint32_t background_resume_at = 0;
uint32_t protected_background = 0;
bool reader_blocked_write = false;
uint32_t recorder_waiting = 0;
TaskHandle_t maintenance_waiter = nullptr;
bool maintenance_granted = false;
TaskHandle_t worker = nullptr;
#ifdef AB_OXI_RESTART_PROBE
TaskHandle_t executing_for = nullptr; // Only accessed by sd_io.
#endif
TaskHandle_t direct_owner = nullptr;
TaskHandle_t recording_owner = nullptr;
uint16_t first_recording_day = 0;
#if AB_USB_MSC_ENABLED
#if AB_STORAGE_SPI_SD_ENABLED
uint32_t usb_sectors = 0;
#else
sdmmc_card_t usb_card = {};
#endif
bool usb_host_started = false;
bool usb_io_pending = false;
bool usb_write_started = false;
uint64_t usb_before_epoch = 0;
bool usb_media_uncertain = false;
struct {
    Request request;
    bool write;
    uint32_t sector;
    uint8_t *buffer;
    size_t size;
    void (*done)(bool);
} usb_io = {};
#endif

void wake_worker() {
    if (worker) xTaskNotifyGive(worker);
}

#if !AB_STORAGE_SPI_SD_ENABLED
void configure_host(sdmmc_host_t &host, sdmmc_slot_config_t &slot) {
    host.flags = AB_SDMMC_WIDTH == 1 ? SDMMC_HOST_FLAG_1BIT : SDMMC_HOST_FLAG_4BIT;
    host.max_freq_khz = AB_SDMMC_FREQ_KHZ;
    slot.width = AB_SDMMC_WIDTH;
    slot.clk = static_cast<gpio_num_t>(AB_SDMMC_CLK_GPIO);
    slot.cmd = static_cast<gpio_num_t>(AB_SDMMC_CMD_GPIO);
    slot.d0 = static_cast<gpio_num_t>(AB_SDMMC_D0_GPIO);
    slot.d1 = static_cast<gpio_num_t>(AB_SDMMC_WIDTH == 1 ? -1 : AB_SDMMC_D1_GPIO);
    slot.d2 = static_cast<gpio_num_t>(AB_SDMMC_WIDTH == 1 ? -1 : AB_SDMMC_D2_GPIO);
    slot.d3 = static_cast<gpio_num_t>(AB_SDMMC_WIDTH == 1 ? -1 : AB_SDMMC_D3_GPIO);
}
#endif

uint8_t local_fat_drive = FF_DRV_NOT_USED;
CardEpoch::Id local_card_id = {};
uint64_t local_epoch = 0;  // Protected by status_mux.
uint64_t recorder_checked_epoch = 0;
bool media_lost = false;
bool loss_notified = false;
#if AB_USB_MSC_ENABLED
bool oxi_usb_pending = false; // Owned by the SD worker, including the registry seal operation.
uint64_t oxi_usb_origin = 0;
#endif

bool select_epoch(bool force) {
    const auto result = CardEpoch::mount(local_card_id, force);
#if AB_USB_MSC_ENABLED
    oxi_usb_pending = CardEpoch::usb_write_pending(local_card_id,
        result.source != CardEpoch::Source::Temporary ? result.value : 0, oxi_usb_origin);
#endif
    const bool temporary = result.source == CardEpoch::Source::Temporary;
    const char *action = temporary ? "temporary" :
        result.source == CardEpoch::Source::Saved ? "saved" : "reused";
    portENTER_CRITICAL(&status_mux);
    local_epoch = result.value;
    status.epoch_action = action;
    portEXIT_CRITICAL(&status_mux);
    Log::logf(CAT_STORAGE, temporary ? LOG_WARN : LOG_INFO, "SD epoch: %s\n", action);
    return result.source == CardEpoch::Source::Reused;
}

// One sequential background transfer can resume across grants. Only sd_io
// touches this hint. Another file can evict it without affecting correctness.
struct FilePosition {
    DirectoryCursor cursor;
    char path[64] = {};
    uint32_t handle = 0, first = 0, size = 0, revision = 0;
    FileScope scope = FileScope::SessionFiles;

    bool valid() const {
        return cursor.valid() && revision == files_revision(scope);
    }

    void bind(uint32_t id, const char *name, FIL &file) {
        const bool str = !strcmp(name, "/STR.edf");
        if ((!str && strncmp(name, "/DATALOG/", 9)) || strlen(name) >= sizeof(path) ||
            f_size(&file) > UINT32_MAX) return;
        if (strcmp(path, name) || size != f_size(&file) || first != file.obj.sclust || !valid()) {
            cursor.reset();
            strcpy(path, name);
            first = file.obj.sclust;
            size = f_size(&file);
            scope = str ? FileScope::Str : FileScope::SessionFiles;
            revision = files_revision(scope);
        }
        handle = id;
    }
} last_read;

struct OpenFile {
    fs::File file;
    uint32_t id = 0;
    uint32_t owner = 0;
    FF_DIR *directory = nullptr;
    FIL *input = nullptr;
    bool readable() { return input || (file && !file.isDirectory()); }
    bool seek(uint32_t offset) {
        if (!input) return file.seek(offset);
        const bool resume = id == last_read.handle && offset && offset == last_read.cursor.offset &&
                            last_read.valid();
        if (id == last_read.handle) last_read.cursor.offset = 0;
        const auto result = resume
            ? f_lseek_cursor(input, offset, last_read.first, last_read.cursor.cluster)
            : f_lseek(input, offset);
        return result == FR_OK && f_tell(input) == offset;
    }
    size_t read(uint8_t *out, size_t size, bool &ok, Reader::ReadStatus *status = nullptr) {
        ok = true;
        if (!input) return file.read(out, size);
        UINT count = 0;
        const auto result = f_read(input, out, size, &count);
        ok = result == FR_OK;
        if (id == last_read.handle) {
            last_read.cursor.offset = ok && count && count == size ? f_tell(input) : 0;
            if (last_read.cursor.offset) last_read.cursor.cluster = input->clust;
        }
        if (status) *status = {int(result), f_tell(input) == f_size(input)};
        return count;
    }
    void close() {
        if (directory) {
            f_closedir(directory);
            delete directory;
            directory = nullptr;
        }
        if (input) {
            const auto closed = f_close(input);
            if (id == last_read.handle) {
                last_read.handle = 0;
                if (closed != FR_OK) last_read.cursor.offset = 0;
            }
            delete input;
            input = nullptr;
        }
        file.close();
        id = owner = 0;
    }
};
// Background parsing needs two inputs; each browser producer needs one.
// Four readers + writer leave three of the mount's eight handles for callbacks.
OpenFile readers[4];
OpenFile writer;
char writer_path[256] = {};
uint32_t next_file = 0;

void close_files(uint32_t owner = 0) {
    for (OpenFile &reader : readers)
        if (!owner || reader.owner == owner) reader.close();
    if (!owner || writer.owner == owner) writer.close();
}

void revoke_sessions(bool preserve_waiters = false) {
    close_files();
    for (Lease &session : sessions)
        __atomic_store_n(&session.generation, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&active_sessions, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&exclusive_waiter, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&protected_background, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&reader_blocked_write, false, __ATOMIC_RELEASE);
    if (!preserve_waiters) {
        const bool revoked = background_waiters[0].token;
        for (auto &waiting : background_waiters) waiting = {};
        if (revoked) TaskCoordination::changed();
        background_queue_full = false;
        __atomic_store_n(&first_background_waiter, 0, __ATOMIC_RELEASE);
    }
    background_resume_pending = false;
}

bool reader_conflict(FileScope writes) {
    if (writes == FileScope::Count) return false;
    for (size_t i = 1; i < std::size(sessions); ++i)
        if (sessions[i].generation && (sessions[i].read_scopes & (1u << unsigned(writes)))) return true;
    return false;
}

// USB closes ordinary admission immediately. Only the export lease can
// finish a receipt reserved while the original card was still local.
bool receipt_handoff() {
    return __atomic_load_n(&status.mode, __ATOMIC_ACQUIRE) == Mode::ToUsb &&
        TaskCoordination::runtime.receipt_reserved() && !__atomic_load_n(&media_lost, __ATOMIC_ACQUIRE);
}

BackgroundWaiter *refresh_background_waiters(uint32_t remove = 0) {
    size_t next = 0;
    bool expired = false;
    BackgroundWaiter *ready = nullptr;
    const BackgroundWaiter *peer = nullptr;
    const bool closing = receipt_handoff();
    for (const auto &waiting : background_waiters) {
        if (waiting.token && waiting.token != remove &&
            (!closing || waiting.writes == FileScope::Receipts) &&
            uint32_t(millis() - waiting.requested_ms) < BACKGROUND_RESUME_MS) {
            auto &slot = background_waiters[next++];
            slot = waiting;
            // A blocked writer keeps its order without making unrelated
            // work yield or taking the only background lease.
            if (reader_conflict(slot.writes)) continue;
            if (!ready) ready = &slot;
            if (!peer && slot.request_yield) peer = &slot;
        } else if (waiting.token && waiting.token != remove) expired = true;
    }
    const bool space = background_queue_full && next < std::size(background_waiters);
    if (space) background_queue_full = false;
    while (next < sizeof(background_waiters) / sizeof(background_waiters[0]))
        background_waiters[next++] = {};
    portENTER_CRITICAL(&status_mux);
    if (peer) memcpy(first_background_client, peer->client, sizeof(first_background_client));
    else first_background_client[0] = 0;
    first_background_waiter_at = peer ? peer->requested_ms : 0;
    __atomic_store_n(&first_background_waiter, ready ? ready->token : 0, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    // Expired callbacks no longer own their context. The export task has
    // process lifetime and can safely retry after losing a ticket.
    if (expired || space) TaskCoordination::changed();
    return ready;
}

bool request_background_turn(Request &request) {
    for (auto &waiting : background_waiters) {
        if (waiting.token && waiting.token != request.generation) continue;
        if (!waiting.token) {
            if (++generation == 0) ++generation;
            waiting.token = request.generation = generation;
            snprintf(waiting.client, sizeof(waiting.client), "%s", pcTaskGetName(request.caller));
        }
        waiting.request_yield = request.access != Access::BackgroundOnRelease;
        waiting.writes = request.writes;
        waiting.requested_ms = millis();
        waiting.notify = request.admission_notify;
        waiting.context = request.admission_context;
        const auto *ready = refresh_background_waiters();
        return ready && ready->token == request.generation;
    }
    if (!background_queue_full) {
        background_queue_full = true;
        Log::logf(CAT_STORAGE, LOG_WARN, "SD background queue full; waiting client=%s\n",
                  pcTaskGetName(request.caller));
    }
    return false;
}

bool idle_acquire_allowed() {
    if (__atomic_load_n(&recorder_waiting, __ATOMIC_ACQUIRE) || maintenance_pending()) return false;
    if (!worker) return true;
    refresh_background_waiters();
    Request *pending = nullptr;
    return !exclusive_waiter && !first_background_waiter &&
        !(background_resume_pending && uint32_t(millis() - background_resume_at) < BACKGROUND_RESUME_MS) &&
        xQueuePeek(requests, &pending, 0) != pdTRUE &&
        xQueuePeek(interactive_requests, &pending, 0) != pdTRUE &&
        xQueuePeek(background_requests, &pending, 0) != pdTRUE;
}

OpenFile *find_file(uint32_t id) {
    for (OpenFile &reader : readers)
        if (reader.id == id) return &reader;
    return writer.id == id ? &writer : nullptr;
}

uint32_t retain_file(OpenFile &slot, const fs::File &file, uint32_t owner) {
    if (++next_file == 0) ++next_file;
    slot.id = next_file;
    slot.file = file;
    slot.owner = owner;
    return slot.id;
}

ExclusiveBlock local_block() {
    if (__atomic_load_n(&media_lost, __ATOMIC_ACQUIRE)) return ExclusiveBlock::Unmounted;
    return __atomic_load_n(&status.mode, __ATOMIC_ACQUIRE) == Mode::Local
        ? ExclusiveBlock::None : ExclusiveBlock::Usb;
}

ExclusiveBlock background_block(bool recording_active, FileScope writes = FileScope::Count) {
    const auto block = local_block();
    if (block != ExclusiveBlock::None &&
        !(block == ExclusiveBlock::Usb && writes == FileScope::Receipts && receipt_handoff())) return block;
    if (!mounted()) return ExclusiveBlock::Unmounted;
    if (recording_active || __atomic_load_n(&recorder_waiting, __ATOMIC_ACQUIRE))
        return ExclusiveBlock::Recording;
    return AirSenseState::local_background_allowed() ? ExclusiveBlock::None : ExclusiveBlock::DeviceNotIdle;
}

bool background_allowed() {
    return exclusive_block() == ExclusiveBlock::None;
}

bool firmware_allowed() {
    const auto state = Arbiter::get_state();
    return local_access_allowed() && !__atomic_load_n(&recording_owner, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&recorder_waiting, __ATOMIC_ACQUIRE) &&
        ResmedOta::is_active() && (state == SYS_IDLE || state == SYS_OTA_AIRSENSE);
}

bool background_slot(Access access) {
    return access == Access::Background || access == Access::LiveOximetry || access == Access::BackgroundOnRelease;
}

bool access_allowed(Access access, uint16_t before, FileScope writes) {
    if (before) return access == Access::ReadOnly && before == recording_before() &&
        local_access_allowed() && !__atomic_load_n(&recorder_waiting, __ATOMIC_ACQUIRE);
    if (access == Access::Firmware) return firmware_allowed();
    if (access == Access::LiveOximetry)
        return local_access_allowed() && !__atomic_load_n(&recorder_waiting, __ATOMIC_ACQUIRE) &&
               AirSenseState::live_oximetry_allowed();
    return background_block(__atomic_load_n(&recording_owner, __ATOMIC_ACQUIRE) != nullptr, writes)
        == ExclusiveBlock::None;
}

bool background_allowed(uint32_t expected) {
    if (!expected) return false;
    for (const Lease &session : sessions)
        if (expected == __atomic_load_n(&session.generation, __ATOMIC_ACQUIRE))
            return access_allowed(session.access, session.report_before, session.writes);
    return false;
}

void notify_background_waiter() {
    if (!background_waiters[0].token) return;
    auto *waiting = refresh_background_waiters();
    if (!waiting || !access_allowed(Access::Background, 0, waiting->writes) ||
        (maintenance_pending() && !receipt_handoff()) ||
        direct_owner || exclusive_waiter || sessions[0].generation) return;
    const auto notify = waiting->notify;
    waiting->notify = nullptr;
    if (notify) notify(waiting->context);
}

bool mutation_blocked(Request &request) {
    bool blocked = false;
    if (request.path && background_allowed(request.generation)) {
        for (size_t i = 1; i < 3; ++i) {
            const Lease &session = sessions[i];
            if (session.generation && (paths_overlap(request.path, session.read_root) ||
                                      paths_overlap(request.destination, session.read_root))) {
                blocked = true;
                break;
            }
        }
    }
    __atomic_store_n(&request.waiting_for_reader, blocked, __ATOMIC_RELEASE);
    if (blocked) __atomic_store_n(&protected_background, request.generation, __ATOMIC_RELEASE);
    return blocked;
}

bool read_blocked(const char *root, bool starting = false) {
    if (!root || !*root) return false;
    if (writer.id && paths_overlap(root, writer_path)) return true;
    const auto covers = [&](FileScope writes) {
        return writes != FileScope::Count && (file_scope_mask(root) & (1u << unsigned(writes)));
    };
    if (sessions[0].generation && covers(sessions[0].writes)) return true;
    // New downloads cannot starve the writer. An admitted ZIP must
    // still be able to finish when an exclusive operation is queued.
    if (starting)
        for (const auto &waiting : background_waiters)
            if (waiting.token && covers(waiting.writes)) return true;
    return false;
}

void process_request(Request &value) {
    Request *request = &value;
    request->success = false;
    if (request->kind == Request::Record) {
        // A stop can race a USB handoff or media loss. The recorder still
        // has to close its descriptors before we can unmount.
        if (recording_owner && recording_owner == request->caller)
            request->success = request->operation(storage_card, request->context);
    } else if (request->kind == Request::Mount) {
        if (local_access_allowed() && !direct_owner && !recording_owner && !active_sessions) mount_card();
        request->success = mounted();
#if AB_USB_MSC_ENABLED
    } else if (request->kind == Request::UsbIo) {
        // Already-admitted writes finish even if the host ejects/disconnects meanwhile.
#if AB_STORAGE_SPI_SD_ENABLED
        const bool valid = usb_host_started && usb_io.size && !(usb_io.size % 512) &&
            uint64_t(usb_io.sector) + usb_io.size / 512 <= usb_sectors;
#else
        const bool valid = usb_host_started && usb_io.size && !(usb_io.size % 512) &&
            uint64_t(usb_io.sector) + usb_io.size / 512 <= usb_card.csd.capacity;
#endif
        // The raw write must not reach the card before NVS can survive a reset.
        if (valid && usb_io.write && !usb_write_started)
            usb_write_started = CardEpoch::mark_usb_write(local_card_id, usb_before_epoch);
        const bool allowed = valid && (!usb_io.write || usb_write_started);
#if AB_STORAGE_SPI_SD_ENABLED
        const esp_err_t result = !allowed ? ESP_ERR_INVALID_STATE : usb_io.write
            ? storage_card.write_sectors(usb_io.buffer, usb_io.sector, usb_io.size / 512)
            : storage_card.read_sectors(usb_io.buffer, usb_io.sector, usb_io.size / 512);
#else
        const esp_err_t result = !allowed ? ESP_ERR_INVALID_STATE : usb_io.write
            ? sdmmc_write_sectors(&usb_card, usb_io.buffer, usb_io.sector, usb_io.size / 512)
            : sdmmc_read_sectors(&usb_card, usb_io.buffer, usb_io.sector, usb_io.size / 512);
#endif
        if (allowed && result != ESP_OK && !usb_write_started && !usb_media_uncertain) {
            usb_media_uncertain = true;
            if (!CardEpoch::mark_uncertain())
                Log::logf(CAT_STORAGE, LOG_WARN, "Could not persist uncertain USB media\n");
        }
        if (result != ESP_OK)
            Log::logf(CAT_STORAGE, LOG_WARN, "USB %s sector=%lu bytes=%u failed: %s\n",
                      usb_io.write ? "write" : "read", (unsigned long)usb_io.sector,
                      unsigned(usb_io.size), esp_err_to_name(result));
        const auto done = usb_io.done;
        __atomic_store_n(&usb_io_pending, false, __ATOMIC_RELEASE);
        done(result == ESP_OK);
#endif
    } else if (request->kind == Request::Begin) {
        refresh_background_waiters();
        if (!mounted() || !access_allowed(request->access, request->report_before, request->writes)) return;
        const bool background = background_slot(request->access);
        const bool background_turn = background &&
            request_background_turn(*request);
        if (maintenance_pending() && !receipt_handoff()) return;
        if (request->access == Access::Exclusive || request->access == Access::Firmware) {
            if (!exclusive_waiter) {
                if (protected_background || (background_resume_pending &&
                    uint32_t(millis() - background_resume_at) < BACKGROUND_RESUME_MS)) return;
                background_resume_pending = false;
                if (++generation == 0) ++generation;
                __atomic_store_n(&exclusive_waiter, generation, __ATOMIC_RELEASE);
                request->generation = generation;
            }
            if (exclusive_waiter != request->generation || active_sessions || direct_owner) return;
        } else if (direct_owner || exclusive_waiter) {
            if (exclusive_waiter && background) {
                background_resume_pending = true;
            }
            return;
        }

        Lease *slot = nullptr;
        if (request->access == Access::ReadOnly) {
            Request *pending = nullptr;
            if (protected_background || (background_resume_pending &&
                uint32_t(millis() - background_resume_at) < BACKGROUND_RESUME_MS) ||
                xQueuePeek(background_requests, &pending, 0) == pdTRUE) return;
            if (read_blocked(request->path, true)) return;
            for (size_t i = 1; i < 3; ++i)
                if (!sessions[i].generation) { slot = &sessions[i]; break; }
        } else if (background) {
            if (!background_turn || sessions[0].generation) return;
            slot = &sessions[0];
            refresh_background_waiters(request->generation);
        } else if (!sessions[0].generation) slot = &sessions[0];
        if (!slot) return;
        if (request->path && strlen(request->path) >= sizeof(slot->read_root)) return;
        if (request->access != Access::Exclusive && request->access != Access::Firmware) {
            if (++generation == 0) ++generation;
            request->generation = generation;
        }
        slot->protect(request->path);
        slot->access = request->access;
        slot->writes = request->writes;
        slot->report_before = request->report_before;
        __atomic_store_n(&slot->generation, request->generation, __ATOMIC_RELEASE);
        __atomic_add_fetch(&active_sessions, 1, __ATOMIC_RELEASE);
        if (background) {
            background_write_floor = 0;
            __atomic_store_n(&background_turn_at, millis(), __ATOMIC_RELEASE);
            if (background_resume_pending &&
                uint32_t(millis() - background_resume_at) < BACKGROUND_RESUME_MS)
                __atomic_store_n(&protected_background, request->generation, __ATOMIC_RELEASE);
            background_resume_pending = false;
        }
        request->success = true;
    } else if (request->kind == Request::End) {
        refresh_background_waiters(request->generation);
        for (Lease &session : sessions) {
            if (!request->generation || session.generation != request->generation) continue;
            if (&session == &sessions[0] && request->generation != exclusive_waiter && exclusive_waiter)
                background_resume_pending = true;
            close_files(request->generation);
            __atomic_store_n(&session.generation, 0, __ATOMIC_RELEASE);
            __atomic_sub_fetch(&active_sessions, 1, __ATOMIC_RELEASE);
        }
        if (protected_background == request->generation)
            __atomic_store_n(&protected_background, 0, __ATOMIC_RELEASE);
        if (exclusive_waiter == request->generation) {
            __atomic_store_n(&exclusive_waiter, 0, __ATOMIC_RELEASE);
            background_resume_at = millis();
        }
        request->success = true;
    } else if (request->kind == Request::Acquire || request->kind == Request::TryAcquire) {
        const bool idle = request->kind == Request::TryAcquire && request->idle_only;
        if (local_access_allowed() && mounted() && !direct_owner && !recording_owner &&
            (request->kind == Request::Acquire || !active_sessions) &&
            (!idle || idle_acquire_allowed())) {
            // Maintenance must leave queued peers registered for release wakeups.
            // Therapy acquisition, USB and card loss still revoke their demand.
            if (!idle) revoke_sessions(request->kind == Request::TryAcquire && background_allowed());
            auto &owner = request->kind == Request::Acquire ? recording_owner : direct_owner;
            __atomic_store_n(&owner, request->caller, __ATOMIC_RELEASE);
            if (request->kind == Request::Acquire)
                __atomic_store_n(&first_recording_day, request->report_before, __ATOMIC_RELEASE);
            request->success = true;
        }
    } else if (request->kind == Request::Close) {
        OpenFile *file = find_file(request->file_id);
        if (file) file->close();
        request->success = true;
    } else if (request->kind == Request::Release) {
        auto &owner = recording_owner ? recording_owner : direct_owner;
        if (owner == request->caller) {
            __atomic_store_n(&first_recording_day, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&owner, nullptr, __ATOMIC_RELEASE);
            request->success = true;
        }
    } else if (!direct_owner && background_allowed(request->generation) && mounted()) {
        // A reader may have repopulated the day lookup while the edit waited.
        if (request->path) invalidate_directory_cursor(request->path);
        if (request->destination) invalidate_directory_cursor(request->destination);
#ifdef AB_OXI_RESTART_PROBE
        executing_for = request->caller;
#endif
        request->success = request->operation(storage_card, request->context);
#ifdef AB_OXI_RESTART_PROBE
        executing_for = nullptr;
#endif
    }
}

Request *next_request() {
    Request *request = nullptr;
    if (xQueueReceive(recording_requests, &request, 0) == pdTRUE) return request;
    if (xQueueReceive(requests, &request, 0) == pdTRUE) return request;
    Request *background = nullptr;
    const bool background_pending = xQueuePeek(background_requests, &background, 0) == pdTRUE;
    const bool blocked = background_pending && mutation_blocked(*background);
    __atomic_store_n(&reader_blocked_write, blocked, __ATOMIC_RELEASE);
    const bool background_ready = background_pending && !blocked;
    if (interactive_streak < 3 || !background_ready) {
        if (xQueueReceive(interactive_requests, &request, 0) == pdTRUE) {
            if (interactive_streak < 3) ++interactive_streak;
            return request;
        }
    }
    if (background_ready && xQueueReceive(background_requests, &request, 0) == pdTRUE) {
        interactive_streak = 0;
        return request;
    }
    return nullptr;
}

void end_local_card() {
    storage_card.end();
    local_fat_drive = FF_DRV_NOT_USED;
#if AB_STORAGE_SDMMC_ENABLED
    mounted_sdmmc = nullptr;
    heap_caps_free(dma_buffer);
    dma_buffer = nullptr;
    dma_sectors = 0;
#endif
}

void release_lost_card() {
    if (!__atomic_load_n(&media_lost, __ATOMIC_ACQUIRE)) return;
    if (!loss_notified) {
        loss_notified = true;
        if (!CardEpoch::mark_uncertain())
            Log::logf(CAT_STORAGE, LOG_ERROR, "cannot save SD removal in NVS\n");
        notify_files_changed();
        revoke_sessions();
    }
    if (direct_owner || recording_owner) return;
    portENTER_CRITICAL(&status_mux);
    clear_bus_status();
    local_epoch = 0;
    __atomic_store_n(&status.mounted, false, __ATOMIC_RELEASE);
    TaskCoordination::runtime.mounted(false);
    portEXIT_CRITICAL(&status_mux);
    end_local_card();
    loss_notified = false;
    __atomic_store_n(&media_lost, false, __ATOMIC_RELEASE);
    TaskCoordination::runtime.media_lost(false);
}

// Includes recording startup and the verified catalog commit at close.
constexpr size_t IO_TASK_STACK = 8192;

void io_task(void *) {
    bool local = false, readers = false;
    uint32_t mount = 0;
    uint32_t logged_stack_minimum = UINT32_MAX;
    while (true) {
        release_lost_card();
        advance_usb();
        notify_background_waiter();
        Request *request = next_request();
        if (__atomic_load_n(&background_send_blocked, __ATOMIC_ACQUIRE) &&
            uxQueueSpacesAvailable(background_requests)) {
            __atomic_store_n(&background_send_blocked, false, __ATOMIC_RELEASE);
            TaskCoordination::changed();
        }
        const bool available = local_access_allowed() && mounted() && !recording_owner;
        // Pause the export progress clock for a protected receipt even
        // before the writer has a ticket, and across ticket expiry.
        const bool blocked = waiting_for_readers() || reader_conflict(FileScope::Receipts);
        const auto revision = mount_revision();
        const bool changed = available != local || mount != revision;
        if (changed || blocked != readers) {
            local = available;
            readers = blocked;
            TaskCoordination::runtime.waiting_for_readers(blocked);
            mount = revision;
            using TaskCoordination::Change;
            TaskCoordination::changed(changed ? Change::Card : Change::Export);
        }
        if (!request) {
            if (Log::get_cat_level(CAT_STORAGE) >= LOG_DEBUG) {
                const auto minimum = uxTaskGetStackHighWaterMark(nullptr);
                if (minimum < logged_stack_minimum) {
                    logged_stack_minimum = minimum;
                    Log::logf(CAT_STORAGE, LOG_DEBUG,
                        "Worker stack minimum free=%u/%u bytes\n",
                        unsigned(minimum), unsigned(IO_TASK_STACK));
                }
            }
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        process_request(*request);
        if (request->done) xSemaphoreGive(request->done);
    }
}

bool init_worker() {
    if (worker) return true;
    if (!recording_requests) recording_requests = xQueueCreate(1, sizeof(Request *));
    if (!requests) requests = xQueueCreate(4, sizeof(Request *));
    if (!interactive_requests) interactive_requests = xQueueCreate(4, sizeof(Request *));
    if (!background_requests) background_requests = xQueueCreate(4, sizeof(Request *));
    if (!recording_requests || !requests || !interactive_requests || !background_requests) return false;
    BaseType_t created = pdFAIL;
    if (aircannect::Memory::psram_available())
        created = xTaskCreatePinnedToCoreWithCaps(io_task, "sd_io", IO_TASK_STACK,
            nullptr, 1, &worker, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (created != pdPASS)
        created = xTaskCreatePinnedToCore(io_task, "sd_io", IO_TASK_STACK,
            nullptr, 1, &worker, 0);
    if (created != pdPASS) worker = nullptr;
    return worker != nullptr;
}

bool direct_request(Request &request) {
    // Recorder-only fallback when the executor could not be created.
    if (request.kind != Request::Acquire && request.kind != Request::TryAcquire &&
        request.kind != Request::Record && request.kind != Request::Release) return false;
    process_request(request);
    if (request.success && request.kind == Request::Release) release_lost_card();
    return request.success;
}

bool dispatch(Request &request, bool control) {
    request.caller = xTaskGetCurrentTaskHandle();
    if (!worker) return direct_request(request);
    if (request.caller == worker) return false;
    StaticSemaphore_t done_state;
    request.done = xSemaphoreCreateBinaryStatic(&done_state);
    request.success = false;
    Request *pointer = &request;
    // Only the recorder submits records, and it waits for each completion.
    QueueHandle_t queue = request.kind == Request::Record ? recording_requests :
        control ? requests : background_slot(request.access)
        ? background_requests : interactive_requests;
    const bool queued = xQueueSend(queue, &pointer, control ? portMAX_DELAY : 0) == pdTRUE;
    if (!queued && queue == background_requests && request.kind == Request::Begin) {
        // No FIFO ticket yet. Recheck on the executor even if it freed a
        // slot between the refused send and registering this interest.
        __atomic_store_n(&background_send_blocked, true, __ATOMIC_RELEASE);
        wake_worker();
    }
    if (queued) {
        wake_worker();
        // Keep the queued request and its stack context alive. Observation does
        // not cancel an in-flight filesystem call or replay a pending mutation.
        while (xSemaphoreTake(request.done, request.observer
                   ? pdMS_TO_TICKS(250) : portMAX_DELAY) != pdTRUE) {
            request.observer(request.observer_context,
                __atomic_load_n(&request.waiting_for_reader, __ATOMIC_ACQUIRE)
                    ? IoEvent::WaitingForReader : IoEvent::Waiting, request.path);
        }
    }
    vSemaphoreDelete(request.done);
    if (queued && request.success && request.kind == Request::Run && request.observer)
        request.observer(request.observer_context, IoEvent::Complete, request.path);
    return queued && request.success;
}

void close_handle(uint32_t handle, Session::IoObserver observer = nullptr, void *context = nullptr) {
    if (!handle) return;
    Request request = {};
    request.kind = Request::Close;
    request.file_id = handle;
    request.observer = observer;
    request.observer_context = context;
    (void)dispatch(request, true);
}
}  // namespace

#ifdef AB_OXI_RESTART_PROBE
void *diagnostic_caller() {
    auto task = xTaskGetCurrentTaskHandle();
    return task == worker ? executing_for : task;
}
#endif

// These are synchronous FatFs disk transfers, not a timer or a card-detect pin.
// Confirm a final transfer failure with one status command before declaring loss.
static DRESULT check_media(BYTE drive, DRESULT result) {
    if ((result != RES_ERROR && result != RES_NOTRDY) ||
        drive != local_fat_drive || !mounted() || (!local_access_allowed() && !receipt_handoff())) return result;
#if AB_STORAGE_SPI_SD_ENABLED
    if (!(disk_status(drive) & (STA_NODISK | STA_NOINIT))) return result;
#else
    if (mounted_sdmmc && sdmmc_get_status(mounted_sdmmc) == ESP_OK) return result;
#endif
    __atomic_store_n(&media_lost, true, __ATOMIC_RELEASE);
    TaskCoordination::runtime.media_lost(true);
    wake_worker();
    return result;
}

#if AB_STORAGE_SDMMC_ENABLED
// Only the synchronous FatFs call on this task owns the driver results.
// Raw USB transfers and the separate card-removal probe have no such scope.
static thread_local SdmmcError *active_transfer;
static SdmmcErrors sdmmc_errors = {};

void get_diagnostics(Status &out, SdmmcErrors &errors) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    errors = sdmmc_errors;
    portEXIT_CRITICAL(&status_mux);
}

void format_sdmmc_error(char *line, size_t capacity, const SdmmcError &error) {
    snprintf(line, capacity,
             "ms=%lu op=%s lba=%lu count=%lu driver=0x%x cmd13=0x%x largest_dma=%lu",
             (unsigned long)error.occurred_ms, error.write ? "write" : "read",
             (unsigned long)error.lba, (unsigned long)error.count,
             (unsigned)error.driver_error, (unsigned)error.cmd13_error,
             (unsigned long)error.largest_dma);
}

static void record_sdmmc_error(SdmmcError &error) {
    error.occurred_ms = millis();
    error.largest_dma = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);

    portENTER_CRITICAL(&status_mux);
    auto &history = sdmmc_errors;
    if (!history.total) history.first = error;
    const size_t used = std::min<size_t>(history.total, std::size(history.recent) - 1);
    memmove(history.recent + 1, history.recent, used * sizeof(error));
    history.recent[0] = error;
    if (history.total < UINT32_MAX) ++history.total;
    portEXIT_CRITICAL(&status_mux);

    char line[160];
    format_sdmmc_error(line, sizeof(line), error);
    Log::logf(CAT_STORAGE, LOG_ERROR, "[SDMMC] %s\n", line);
}

extern "C" esp_err_t __real_sdmmc_read_sectors(sdmmc_card_t *, void *, size_t, size_t);
extern "C" esp_err_t __real_sdmmc_write_sectors(sdmmc_card_t *, const void *, size_t, size_t);
extern "C" esp_err_t __real_sdmmc_wait_for_idle(sdmmc_card_t *, uint32_t);

extern "C" esp_err_t __wrap_sdmmc_read_sectors(sdmmc_card_t *card, void *data, size_t lba, size_t count) {
    const auto result = __real_sdmmc_read_sectors(card, data, lba, count);
    if (active_transfer && result != ESP_OK) active_transfer->driver_error = result;
    return result;
}

extern "C" esp_err_t __wrap_sdmmc_write_sectors(sdmmc_card_t *card, const void *data, size_t lba, size_t count) {
    const auto result = __real_sdmmc_write_sectors(card, data, lba, count);
    if (active_transfer && result != ESP_OK) active_transfer->driver_error = result;
    return result;
}

extern "C" esp_err_t __wrap_sdmmc_wait_for_idle(sdmmc_card_t *card, uint32_t card_status) {
    // IDF can return the data command's success despite a failed CMD13.
    const auto result = __real_sdmmc_wait_for_idle(card, card_status);
    if (active_transfer && result != ESP_OK) active_transfer->cmd13_error = result;
    return result;
}

static bool needs_dma_buffer(const void *data, LBA_t sector, UINT count) {
    if (!dma_buffer || !count || uint64_t(sector) + count > mounted_sdmmc->csd.capacity) return false;
#if !SOC_SDMMC_PSRAM_DMA_CAPABLE
    if (esp_ptr_external_ram(data)) return true;
#endif
    return !sdmmc_host_check_buffer_alignment(SDMMC_HOST_SLOT_1, data, size_t(count) * SECTOR_BYTES);
}
#endif

template<class Buffer, class Transfer>
static DRESULT disk_transfer(BYTE drive, Buffer *data, LBA_t sector, UINT count, Transfer transfer) {
    if (__atomic_load_n(&media_lost, __ATOMIC_ACQUIRE) && drive == local_fat_drive) return RES_NOTRDY;
#if AB_STORAGE_SDMMC_ENABLED
    if (drive != local_fat_drive &&
        __atomic_load_n(&mount_caller, __ATOMIC_ACQUIRE) != xTaskGetCurrentTaskHandle())
        return transfer(drive, data, sector, count);

    constexpr bool write = std::is_const_v<Buffer>;
    const bool stage = needs_dma_buffer(data, sector, count);
    do {
        const UINT chunk = stage ? std::min(count, dma_sectors) : count;
        const size_t bytes = size_t(chunk) * SECTOR_BYTES;
        if constexpr (write) {
            if (stage) memcpy(dma_buffer, data, bytes);
        }

        SdmmcError error = {};
        active_transfer = &error;
        auto result = transfer(drive, stage ? dma_buffer : data, sector, chunk);
        active_transfer = nullptr;
        // Never copy an unconfirmed chunk or issue the next one after a failed wait.
        if (result != RES_OK || error.driver_error != ESP_OK || error.cmd13_error != ESP_OK) {
            error.lba = sector;
            error.count = chunk;
            error.write = write;
            record_sdmmc_error(error);
            if (result == RES_OK) result = RES_ERROR;
            return check_media(drive, result);
        }

        if (!stage) break;
        if constexpr (!write) memcpy(data, dma_buffer, bytes);
        data += bytes;
        sector += chunk;
        count -= chunk;
    } while (count);
    return RES_OK;
#else
    return check_media(drive, transfer(drive, data, sector, count));
#endif
}

extern "C" DRESULT __real_ff_disk_read(BYTE, BYTE *, LBA_t, UINT);
extern "C" DRESULT __real_ff_disk_write(BYTE, const BYTE *, LBA_t, UINT);
extern "C" DRESULT __wrap_ff_disk_read(BYTE drive, BYTE *data, LBA_t sector, UINT count) {
    return disk_transfer(drive, data, sector, count, __real_ff_disk_read);
}
extern "C" DRESULT __wrap_ff_disk_write(BYTE drive, const BYTE *data, LBA_t sector, UINT count) {
    return disk_transfer(drive, data, sector, count, __real_ff_disk_write);
}

#if !AB_STORAGE_SPI_SD_ENABLED
extern "C" esp_err_t __real_esp_vfs_fat_sdmmc_mount(
    const char *, const sdmmc_host_t *, const sdmmc_slot_config_t *,
    const esp_vfs_fat_mount_config_t *, sdmmc_card_t **);

// SD_MMC.begin() discards the result and hides the card. Capture both only for
// the owning attempt. Only a successful begin supplies a mounted card handle.
extern "C" esp_err_t __wrap_esp_vfs_fat_sdmmc_mount(
    const char *path, const sdmmc_host_t *host, const sdmmc_slot_config_t *slot,
    const esp_vfs_fat_mount_config_t *config, sdmmc_card_t **card) {
    const esp_err_t result = __real_esp_vfs_fat_sdmmc_mount(path, host, slot, config, card);
    const TaskHandle_t caller = __atomic_load_n(&mount_caller, __ATOMIC_ACQUIRE);
    if (caller && xTaskGetCurrentTaskHandle() == caller) {
        mount_driver_called = true;
        mount_result = result;
        mount_card_info = result == ESP_OK && card ? *card : nullptr;
    }
    return result;
}
#else
// The storage lease serializes disk operations; only completed faults are published.
void spi_io_begin(uint8_t drive, uint32_t sector, uint32_t count, bool write) {
    portENTER_CRITICAL(&status_mux);
    spi_active = !status.spi_error.valid;
    portEXIT_CRITICAL(&status_mux);
    if (!spi_active) return;
    pending_spi = {};
    pending_spi.drive = drive;
    pending_spi.sector = sector;
    pending_spi.count = count;
    pending_spi.write = write;
    spi_command = 0xff;
    spi_argument = 0;
    spi_started_ms = millis();
}

void spi_io_command(uint8_t command, uint32_t argument) {
    if (!spi_active) return;
    spi_command = command;
    spi_argument = argument;
}

void spi_io_fault(const char *phase, int response) {
    if (!spi_active || pending_spi.valid) return;
    const int saved_errno = errno;
    pending_spi.valid = true;
    pending_spi.occurred_ms = millis();
    pending_spi.command = spi_command;
    pending_spi.argument = spi_argument;
    pending_spi.response = response;
    snprintf(pending_spi.phase, sizeof(pending_spi.phase), "%s", phase);
    errno = saved_errno;
}

void spi_io_end(int disk_result) {
    if (!spi_active) return;
    if (disk_result != 0) spi_io_fault("disk_result", disk_result);
    if (pending_spi.valid) {
        pending_spi.disk_result = disk_result;
        pending_spi.elapsed_ms = millis() - spi_started_ms;
        portENTER_CRITICAL(&status_mux);
        status.spi_error = pending_spi;
        portEXIT_CRITICAL(&status_mux);
    }
    spi_active = false;
}

void spi_init_event(uint32_t requested_hz, uint32_t attempt_hz,
                    uint32_t actual_hz, bool selected, const char *reason,
                    bool power_cycle_required) {
    const int saved_errno = errno;
    spi_power_cycle_required |= power_cycle_required;
    spi_mount_clock_khz = selected ? actual_hz / 1000 : 0;
    snprintf(spi_mount_error, sizeof(spi_mount_error), "%s", selected ? "" : reason);
    Log::logf(CAT_STORAGE, selected ? LOG_INFO : LOG_WARN,
        "SPI SD init requested_hz=%lu attempt_hz=%lu actual_hz=%lu result=%s reason=%s\n",
        (unsigned long)requested_hz, (unsigned long)attempt_hz, (unsigned long)actual_hz,
        selected ? "selected" : "failed", reason);
    errno = saved_errno;
}
#endif

bool write_exact(fs::File &file, const uint8_t *data, size_t size) {
    return file && file.write(data, size) == size;
}

static void mount_error(const char *message) {
    portENTER_CRITICAL(&status_mux);
    strncpy(status.error, message, sizeof(status.error) - 1);
    status.error[sizeof(status.error) - 1] = 0;
    portEXIT_CRITICAL(&status_mux);
}
#endif

bool factory_format() {
#if AB_STORAGE_HAS_SDCARD
    portENTER_CRITICAL(&status_mux);
    const bool allowed = !init_started && !formatting && !status.mounted &&
        !__atomic_load_n(&direct_owner, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&active_sessions, __ATOMIC_ACQUIRE);
    if (allowed) formatting = true;
    portEXIT_CRITICAL(&status_mux);
    if (!allowed) {
        mount_error("format requires pre-init boot");
        Log::logf(CAT_STORAGE, LOG_WARN, "format requires pre-init boot\n");
        return false;
    }
    if (!CardEpoch::mark_uncertain()) {
        mount_error("cannot mark SD uncertain before format");
        portENTER_CRITICAL(&status_mux);
        status.format_result = FormatResult::Failed;
        snprintf(status.format_error, sizeof(status.format_error), "SD validity marker unavailable");
        formatting = false;
        portEXIT_CRITICAL(&status_mux);
        return false;
    }

    constexpr size_t work_bytes = 4096;
    static_assert(FF_MAX_SS <= work_bytes, "SD format work buffer too small");
#if !AB_STORAGE_SPI_SD_ENABLED
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    configure_host(host, slot);

    sdmmc_card_t card = {};
#endif
    uint32_t sectors = 0;
    BYTE pdrv = FF_DRV_NOT_USED;
    PARTITION previous_partition = {};
    void *work = nullptr;
    bool host_started = false;
    bool disk_registered = false;
    const char *step = "host state";
    int result = ESP_OK;
    const bool formatted = [&]() {
#if !AB_STORAGE_SPI_SD_ENABLED
        sdmmc_host_state_t host_state = {};
        result = sdmmc_host_get_state(&host_state);
        if (result != ESP_OK) return false;
        if (host_state.host_initialized) {
            result = ESP_ERR_INVALID_STATE;
            return false;
        }
#endif

        // DMA-capable internal memory avoids card-sized allocation and bounce I/O.
        step = "buffer";
        work = heap_caps_malloc(work_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!work) { result = ESP_ERR_NO_MEM; return false; }
#if AB_STORAGE_SPI_SD_ENABLED
        step = "SPI init";
        if (spi_power_cycle_required) { result = ESP_ERR_INVALID_STATE; return false; }
        if (!storage_card.begin_raw()) { result = ESP_FAIL; return false; }
        host_started = true;
        pdrv = storage_card.drive();
        step = "card type";
        if (storage_card.cardType() != CARD_SD && storage_card.cardType() != CARD_SDHC) {
            result = ESP_ERR_NOT_SUPPORTED;
            return false;
        }
        step = "card geometry";
        sectors = storage_card.numSectors();
        if (storage_card.sectorSize() != 512 || sectors < 2) {
            result = ESP_ERR_NOT_SUPPORTED;
            return false;
        }
#else
        step = "drive";
        result = ff_diskio_get_drive(&pdrv);
        if (result != ESP_OK) return false;
        step = "host init";
        result = sdmmc_host_init();
        if (result != ESP_OK) return false;
        host_started = true;
        step = "slot init";
        result = sdmmc_host_init_slot(host.slot, &slot);
        if (result != ESP_OK) return false;
        step = "card init";
        result = sdmmc_card_init(&host, &card);
        if (result != ESP_OK) return false;
        step = "card type";
        // MMC can trigger a whole-volume trim in the SDK diskio formatter path.
        if (card.is_mmc || card.is_sdio) {
            result = ESP_ERR_NOT_SUPPORTED;
            return false;
        }
        step = "card geometry";
        if (card.csd.sector_size != 512 || card.csd.capacity < 2) {
            result = ESP_ERR_NOT_SUPPORTED;
            return false;
        }

        ff_diskio_register_sdmmc(pdrv, &card);
        sectors = card.csd.capacity;
#endif
        disk_registered = true;
        previous_partition = VolToPart[pdrv];
        VolToPart[pdrv] = {pdrv, 1};
        const char drive[] = {static_cast<char>('0' + pdrv), ':', 0};
        const LBA_t partitions[] = {100, 0, 0, 0};
        step = "partition";
        result = f_fdisk(pdrv, partitions, work);
        if (result != FR_OK) return false;
        // f_fdisk writes only the MBR; invalidate old GPT headers without a full erase.
        memset(work, 0, 512);
        step = "GPT headers";
#if AB_STORAGE_SPI_SD_ENABLED
        result = storage_card.write_sectors(static_cast<const uint8_t *>(work), 1, 1);
        if (result != ESP_OK) return false;
        result = storage_card.write_sectors(static_cast<const uint8_t *>(work), sectors - 1, 1);
#else
        result = sdmmc_write_sectors(&card, work, 1, 1);
        if (result != ESP_OK) return false;
        result = sdmmc_write_sectors(&card, work, sectors - 1, 1);
#endif
        if (result != ESP_OK) return false;
        // Force partition 1 of the new table, never an old detected volume or SFD.
        const MKFS_PARM options = {FM_FAT32, 2, 0, 0, 0};
        step = "FAT32";
        result = f_mkfs(drive, &options, work, work_bytes);
        return result == FR_OK;
    }();

    if (disk_registered) {
        VolToPart[pdrv] = previous_partition;
#if !AB_STORAGE_SPI_SD_ENABLED
        ff_diskio_unregister(pdrv);
#endif
    }
    bool success = formatted;
    if (host_started) {
#if AB_STORAGE_SPI_SD_ENABLED
        const esp_err_t shutdown = storage_card.end_raw();
#else
        const esp_err_t shutdown = sdmmc_host_deinit();
#endif
        if (shutdown != ESP_OK) {
            Log::logf(CAT_STORAGE, LOG_ERROR, "format host shutdown failed (%d)\n", shutdown);
            if (success) { step = "host shutdown"; result = shutdown; }
            success = false;
        }
    }
    heap_caps_free(work);

    char error[sizeof(status.format_error)] = {};
    if (!success) snprintf(error, sizeof(error), "format %s failed (%d)", step, result);
    mount_error(error);
    portENTER_CRITICAL(&status_mux);
    status.format_result = success ? FormatResult::Succeeded : FormatResult::Failed;
    memcpy(status.format_error, error, sizeof(status.format_error));
    formatting = false;
    portEXIT_CRITICAL(&status_mux);
    Log::logf(CAT_STORAGE, success ? LOG_INFO : LOG_ERROR,
              success ? "new SD partition table and empty FAT32 created\n" : "%s\n", error);
    return success;
#else
    return false;
#endif
}

void init() {
#if AB_STORAGE_HAS_SDCARD
    portENTER_CRITICAL(&status_mux);
    const bool busy = formatting;
    if (!busy) init_started = true;
    if (!status.bus_active) clear_bus_status();
    portEXIT_CRITICAL(&status_mux);
    if (busy) {
        Log::logf(CAT_STORAGE, LOG_WARN, "mount deferred during factory format\n");
        return;
    }
    if (mounted() || !local_access_allowed()) return;
    if (!init_worker()) {
        Log::logf(CAT_STORAGE, LOG_WARN, "auxiliary I/O unavailable; recorder only\n");
        mount_card();
        return;
    }
#if AB_USB_MSC_ENABLED
    portENTER_CRITICAL(&status_mux);
    status.usb_supported = true;
    portEXIT_CRITICAL(&status_mux);
#endif
    Request request = {};
    request.kind = Request::Mount;
    dispatch(request, true);
#endif
}

#if AB_STORAGE_HAS_SDCARD
namespace {
void mount_card(bool known_usb_return) {
    if (mounted()) return;

    portENTER_CRITICAL(&status_mux);
    clear_bus_status();
    portEXIT_CRITICAL(&status_mux);
#if AB_STORAGE_SPI_SD_ENABLED
    // The driver object is freed after failed mount; uncertainty survives it.
    if (spi_power_cycle_required) {
        mount_error("mount failed: SPI card power cycle required");
        return;
    }
    spi_mount_clock_khz = 0;
    spi_mount_error[0] = 0;
    const bool success = storage_card.begin();
    if (!success || storage_card.cardType() == CARD_NONE) {
        storage_card.end();
        char error[sizeof(status.error)];
        snprintf(error, sizeof(error), "mount failed: SPI %.70s",
                 spi_mount_error[0] ? spi_mount_error : "pin/bus/card setup");
        mount_error(error);
        Log::logf(CAT_STORAGE, LOG_ERROR, "%s\n", error);
        return;
    }
    const sdcard_type_t type = storage_card.cardType();
#else
    mount_card_info = nullptr;

    bool pins_ok;
    if (AB_SDMMC_WIDTH == 1) {
        pins_ok = SD_MMC.setPins(AB_SDMMC_CLK_GPIO, AB_SDMMC_CMD_GPIO,
                                 AB_SDMMC_D0_GPIO);
    } else {
        pins_ok = SD_MMC.setPins(AB_SDMMC_CLK_GPIO, AB_SDMMC_CMD_GPIO,
                                 AB_SDMMC_D0_GPIO, AB_SDMMC_D1_GPIO,
                                 AB_SDMMC_D2_GPIO, AB_SDMMC_D3_GPIO);
    }
    if (!pins_ok) {
        mount_error("pin configuration failed");
        Log::logf(CAT_STORAGE, LOG_ERROR, "pin configuration failed\n");
        return;
    }

    const bool one_bit = AB_SDMMC_WIDTH == 1;
    mount_driver_called = false;
    mount_result = ESP_OK;
    __atomic_store_n(&mount_caller, xTaskGetCurrentTaskHandle(), __ATOMIC_RELEASE);
    const bool success = SD_MMC.begin("/sdcard", one_bit, false, AB_SDMMC_FREQ_KHZ, 8);
    __atomic_store_n(&mount_caller, nullptr, __ATOMIC_RELEASE);
    if (!success || SD_MMC.cardType() == CARD_NONE) {
        mount_card_info = nullptr;
        if (success) SD_MMC.end();
        char error[sizeof(status.error)];
        if (mount_driver_called && mount_result != ESP_OK) {
            snprintf(error, sizeof(error), "mount failed: %s (0x%x)",
                     esp_err_to_name(mount_result), static_cast<unsigned>(mount_result));
        } else if (success) {
            snprintf(error, sizeof(error), "no card");
        } else {
            snprintf(error, sizeof(error), "mount failed: SDMMC %s",
                     mount_driver_called ? "pin registration" : "pin/bus setup");
        }
        mount_error(error);
        Log::logf(CAT_STORAGE, success && mount_result == ESP_OK ? LOG_WARN : LOG_ERROR,
                  "%s\n", error);
        return;
    }
#endif

    const uint64_t card_bytes = storage_card.cardSize();
    const uint64_t total_bytes = storage_card.totalBytes();
    const uint64_t used_bytes = storage_card.usedBytes();
#if AB_STORAGE_SPI_SD_ENABLED
    local_fat_drive = storage_card.drive();
    if (!spi_read_cid(local_fat_drive, local_card_id)) memset(local_card_id, 0, sizeof(local_card_id));
#else
    local_fat_drive = mount_card_info ? ff_diskio_get_pdrv_card(mount_card_info) : FF_DRV_NOT_USED;
    mounted_sdmmc = mount_card_info;
    reserve_dma_buffer();
    memset(local_card_id, 0, sizeof(local_card_id));
    if (mount_card_info) {
        const auto &cid = mount_card_info->cid;
        local_card_id[0] = cid.mfg_id;
        put_le16(local_card_id + 1, cid.oem_id);
        memcpy(local_card_id + 3, cid.name, 5);
        local_card_id[8] = cid.revision;
        put_le32(local_card_id + 9, cid.serial);
        put_le16(local_card_id + 13, cid.date);
    }
#endif
    if (!recover_upload(storage_card))
        Log::logf(CAT_STORAGE, LOG_WARN, "Cannot recover SD upload; keeping recovery files\n");
    const bool same_card = select_epoch(mount_revision() != 0 && !known_usb_return);
#if AB_USB_MSC_ENABLED
    // The first raw write already rotated the persisted epoch. Still wake file consumers.
    known_usb_return &= !usb_write_started;
#endif
    portENTER_CRITICAL(&status_mux);
    status.card_bytes = card_bytes;
    status.total_bytes = total_bytes;
    status.used_bytes = used_bytes;
    status.error[0] = 0;
#if AB_STORAGE_SPI_SD_ENABLED
    set_spi_bus_status(spi_mount_clock_khz, type);
#else
    set_bus_status(mount_card_info);
#endif
    // Also covers a USB round trip missed by consumers observing mounted=true.
    __atomic_add_fetch(&mount_generation, 1u, __ATOMIC_RELEASE);
    for (size_t i = 0; i < size_t(FileScope::Count); ++i) {
        const auto scope = FileScope(i);
        if (known_usb_return && same_card && (scope == FileScope::SessionFiles ||
            scope == FileScope::Oximetry || scope == FileScope::LiveOximetry ||
            scope == FileScope::RingSamples || scope == FileScope::OximetryExport ||
            scope == FileScope::OximetryExportUnknown)) continue;
        ++file_mutation_revision[i];
    }
    __atomic_store_n(&status.mounted, true, __ATOMIC_RELEASE);
    TaskCoordination::runtime.mounted(true);
    portEXIT_CRITICAL(&status_mux);
#if !AB_STORAGE_SPI_SD_ENABLED
    mount_card_info = nullptr;
#endif
    Status published;
    get_status(published);
    char width[12] = "unavailable", frequency[24] = "unavailable";
    if (published.bus_width) snprintf(width, sizeof(width), "%u", published.bus_width);
    if (published.bus_clock_khz)
        snprintf(frequency, sizeof(frequency), "%ukHz", published.bus_clock_khz);
    Log::logf(CAT_STORAGE, LOG_INFO,
              "mounted bus=%s width=%s freq=%s limit=%ukHz type=%s size=%lluMiB\n",
              bus_name(published.bus), width, frequency, published.bus_clock_limit_khz,
              card_type_name(published.card_type),
              static_cast<unsigned long long>(card_bytes / (1024 * 1024)));
}

#if AB_USB_MSC_ENABLED
void publish_mode(Mode mode) {
    if (mode == Mode::ToUsb) TaskCoordination::runtime.local_access(false);
    __atomic_store_n(&status.mode, mode, __ATOMIC_RELEASE);
    if (mode != Mode::ToUsb) TaskCoordination::runtime.local_access(mode == Mode::Local);
    if (mode == Mode::ToUsb) TaskCoordination::request_media_release(wake_worker);
}
#endif

void advance_usb() {
#if AB_USB_MSC_ENABLED
    bool usb_failed = false;
    const Mode mode = __atomic_load_n(&status.mode, __ATOMIC_ACQUIRE);
    if (mode == Mode::ToUsb) {
        if (TaskCoordination::runtime.receipt_reserved()) {
            // An existing receipt grant can be between two journal writes.
            // Evict unrelated readers, including a stalled receipt download.
            if (!sessions[0].generation || sessions[0].writes != FileScope::Receipts) {
                if (active_sessions || exclusive_waiter) revoke_sessions();
            }
            return;
        }
        revoke_sessions();
        if (direct_owner || recording_owner) return;
        // ToUsb becomes visible before request_usb finishes registering
        // the export hold. Check it after acquiring the publisher's lock.
        portENTER_CRITICAL(&status_mux);
        const bool releasing = TaskCoordination::media_release.load();
        const bool recording_closed = local_epoch && local_epoch == recorder_checked_epoch;
        portEXIT_CRITICAL(&status_mux);
        if (releasing) return;
        // Covers an update/reboot admitted just before the handoff request.
        if (OtaManager::busy()) {
            mount_error("update or reboot active");
            publish_mode(Mode::Local);
            return;
        }
        if (!recording_closed) {
            mount_error("EDF recovery pending");
            publish_mode(Mode::Local);
            return;
        }
        if (!AirSenseState::local_background_allowed()) {
            mount_error("device_not_idle");
            publish_mode(Mode::Local);
            return;
        }
        if (__atomic_load_n(&media_lost, __ATOMIC_ACQUIRE) || !mounted()) {
            mount_error("SD unavailable for USB");
            publish_mode(Mode::Local);
            return;
        }
        usb_write_started = false;
        usb_media_uncertain = false;
        portENTER_CRITICAL(&status_mux);
        usb_before_epoch = local_epoch;
        local_epoch = 0;
        clear_bus_status();
        __atomic_store_n(&status.mounted, false, __ATOMIC_RELEASE);
        TaskCoordination::runtime.mounted(false);
        portEXIT_CRITICAL(&status_mux);
        end_local_card();
#if AB_STORAGE_SPI_SD_ENABLED
        esp_err_t result = spi_power_cycle_required ? ESP_ERR_INVALID_STATE :
            storage_card.begin_raw() ? ESP_OK : ESP_FAIL;
        usb_host_started = result == ESP_OK;
        usb_sectors = result == ESP_OK ? storage_card.numSectors() : 0;
        if (result == ESP_OK && (storage_card.sectorSize() != 512 || !usb_sectors))
            result = ESP_ERR_NOT_SUPPORTED;
        const uint32_t clock_khz = result == ESP_OK ? storage_card.frequency_khz() : 0;
        const auto type = result == ESP_OK ? storage_card.cardType() : CARD_NONE;
#else
        sdmmc_host_t host = SDMMC_HOST_DEFAULT();
        sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
        configure_host(host, slot);
        esp_err_t result = sdmmc_host_init();
        usb_host_started = result == ESP_OK;
        if (result == ESP_OK) result = sdmmc_host_init_slot(host.slot, &slot);
        if (result == ESP_OK) result = sdmmc_card_init(&host, &usb_card);
        if (result == ESP_OK && (usb_card.csd.sector_size != 512 || !usb_card.csd.capacity))
            result = ESP_ERR_NOT_SUPPORTED;
#endif
        if (result == ESP_OK) {
            portENTER_CRITICAL(&status_mux);
#if AB_STORAGE_SPI_SD_ENABLED
            set_spi_bus_status(clock_khz, type);
#else
            set_bus_status(&usb_card);
#endif
            publish_mode(Mode::Usb);
            portEXIT_CRITICAL(&status_mux);
#if AB_STORAGE_SPI_SD_ENABLED
            result = UsbStorage::expose(usb_sectors);
#else
            result = UsbStorage::expose(usb_card.csd.capacity);
#endif
        }
        if (result == ESP_OK) {
            Log::logf(CAT_STORAGE, LOG_INFO, "SD shared over USB; local recording paused\n");
            if (__atomic_load_n(&status.mode, __ATOMIC_ACQUIRE) == Mode::Usb) return;
        } else {
            Log::logf(CAT_STORAGE, LOG_ERROR, "USB handoff failed: %s\n", esp_err_to_name(result));
            usb_failed = true;
            publish_mode(Mode::ToLocal);
        }
    }
    if (__atomic_load_n(&status.mode, __ATOMIC_ACQUIRE) == Mode::ToLocal) {
        portENTER_CRITICAL(&status_mux);
        const bool failed = status.error[0] != 0;
        portEXIT_CRITICAL(&status_mux);
        // Keep admission closed after failure until request_usb(false) retries.
        if (failed) return;
        if (__atomic_load_n(&usb_io_pending, __ATOMIC_ACQUIRE)) return;
        portENTER_CRITICAL(&status_mux);
        clear_bus_status();
        portEXIT_CRITICAL(&status_mux);
        const esp_err_t stopped = UsbStorage::stop();
        if (stopped != ESP_OK) {
            mount_error("USB shutdown failed");
            Log::logf(CAT_STORAGE, LOG_ERROR, "USB shutdown failed: %s\n", esp_err_to_name(stopped));
            return;
        }
        if (usb_host_started) {
#if AB_STORAGE_SPI_SD_ENABLED
            const esp_err_t result = storage_card.end_raw();
#else
            const esp_err_t result = sdmmc_host_deinit();
#endif
            if (result != ESP_OK) {
                mount_error("USB card shutdown failed");
                Log::logf(CAT_STORAGE, LOG_ERROR, "USB card shutdown failed: %s\n", esp_err_to_name(result));
                return;
            }
            usb_host_started = false;
#if AB_STORAGE_SPI_SD_ENABLED
            usb_sectors = 0;
#endif
        }
        mount_card(!usb_media_uncertain && !usb_failed);
        if (!mounted()) {
            if (!usb_write_started && !usb_media_uncertain) CardEpoch::mark_uncertain();
            usb_media_uncertain = true;
            Log::logf(CAT_STORAGE, LOG_ERROR, "SD remount after USB failed\n");
            return;
        }
        if (usb_failed) mount_error("USB handoff failed");
        publish_mode(Mode::Local);
        Log::logf(CAT_STORAGE, LOG_INFO, "SD returned from USB\n");
    }
#endif
}
}  // namespace
#endif

bool local_access_allowed() {
#if AB_STORAGE_HAS_SDCARD
    return local_block() == ExclusiveBlock::None;
#else
    return __atomic_load_n(&status.mode, __ATOMIC_ACQUIRE) == Mode::Local;
#endif
}

ExclusiveBlock exclusive_block() {
#if AB_STORAGE_HAS_SDCARD
    return background_block(__atomic_load_n(&recording_owner, __ATOMIC_ACQUIRE) != nullptr);
#else
    return ExclusiveBlock::Unmounted;
#endif
}

bool request_usb(bool enabled, const char **error) {
    const char *rejected = nullptr;
#if AB_USB_MSC_ENABLED
    if (enabled && OtaManager::busy()) rejected = "update or reboot active";
    portENTER_CRITICAL(&status_mux);
    if (!rejected && !status.usb_supported) rejected = "USB storage unavailable";
    if (!rejected) {
        if (enabled && status.mode == Mode::Local) {
            if (!status.mounted) rejected = "SD card unavailable";
            else if (!AirSenseState::local_background_allowed()) rejected = "device_not_idle";
            else if (!local_epoch || local_epoch != recorder_checked_epoch) rejected = "EDF recovery pending";
            else {
                status.error[0] = 0;
                publish_mode(Mode::ToUsb);
            }
        } else if (!enabled && status.mode == Mode::Usb) {
            publish_mode(Mode::ToLocal);
        } else if (!enabled && status.mode == Mode::ToLocal && status.error[0]) {
            status.error[0] = 0;
        } else if ((enabled && status.mode != Mode::Usb) ||
                   (!enabled && status.mode != Mode::Local)) rejected = "USB handoff in progress";
    }
    portEXIT_CRITICAL(&status_mux);
    if (!rejected) {
        if (enabled) TaskCoordination::changed(TaskCoordination::Change::Card);
        wake_worker();
    }
#else
    (void)enabled;
    rejected = "USB storage unsupported";
#endif
    if (error) *error = rejected;
    return !rejected;
}

void usb_ejected() {
#if AB_USB_MSC_ENABLED
    portENTER_CRITICAL(&status_mux);
    if (status.mode == Mode::Usb)
        publish_mode(Mode::ToLocal);
    portEXIT_CRITICAL(&status_mux);
    wake_worker();
#endif
}

bool usb_transfer(bool write, uint32_t sector, uint8_t *buffer, size_t size,
                  void (*done)(bool)) {
#if AB_USB_MSC_ENABLED
    portENTER_CRITICAL(&status_mux);
    const bool admitted = status.mode == Mode::Usb && worker && !usb_io_pending;
    if (admitted) __atomic_store_n(&usb_io_pending, true, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    if (!admitted) return false;
    usb_io.write = write;
    usb_io.sector = sector;
    usb_io.buffer = buffer;
    usb_io.size = size;
    usb_io.done = done;
    usb_io.request.kind = Request::UsbIo;
    Request *pointer = &usb_io.request;
    if (xQueueSend(requests, &pointer, 0) == pdTRUE) { wake_worker(); return true; }
    __atomic_store_n(&usb_io_pending, false, __ATOMIC_RELEASE);
    wake_worker();
    return false;
#else
    (void)write; (void)sector; (void)buffer; (void)size; (void)done;
    return false;
#endif
}

bool mounted() {
    return __atomic_load_n(&status.mounted, __ATOMIC_ACQUIRE);
}

uint32_t mount_revision() {
    return __atomic_load_n(&mount_generation, __ATOMIC_ACQUIRE);
}

uint64_t card_epoch() {
#if AB_STORAGE_HAS_SDCARD
    portENTER_CRITICAL(&status_mux);
    const uint64_t value = status.mounted && (local_access_allowed() || receipt_handoff()) ? local_epoch : 0;
    portEXIT_CRITICAL(&status_mux);
    return value;
#else
    return 0;
#endif
}

bool card_identity(uint8_t (&out)[16]) {
    memset(out, 0, sizeof(out));
#if AB_STORAGE_HAS_SDCARD
    if (!mounted() || !local_access_allowed()) return false;
    memcpy(out, local_card_id, sizeof(out));
    for (uint8_t byte : out) if (byte) return true;
#endif
    return false;
}

bool oximetry_needs_reconciliation(uint64_t &origin) {
#if AB_USB_MSC_ENABLED
    origin = oxi_usb_pending ? oxi_usb_origin : 0;
    return oxi_usb_pending;
#else
    origin = 0;
    return false;
#endif
}

void oximetry_reconciled() {
#if AB_USB_MSC_ENABLED
    if (!oxi_usb_pending) return;
    if (CardEpoch::clear_usb_write()) oxi_usb_pending = false;
    else Log::logf(CAT_STORAGE, LOG_WARN, "Could not clear USB write marker\n");
#endif
}

void recorder_usb_ready(uint64_t epoch) {
#if AB_STORAGE_HAS_SDCARD
    portENTER_CRITICAL(&status_mux);
    recorder_checked_epoch = epoch;
    portEXIT_CRITICAL(&status_mux);
#else
    (void)epoch;
#endif
}

bool Session::reserve_free_bytes(uint64_t bytes) const {
#if AB_STORAGE_HAS_SDCARD
    return access_ == Access::Background && run([&](fs::FS &) {
        background_write_floor = bytes;
        return true;
    });
#else
    (void)bytes;
    return false;
#endif
}

#if AB_STORAGE_HAS_SDCARD
// A create or rename may extend the parent's directory as well. Keep two
// clusters for the final directory entry and its verified publication.
static bool can_extend(uint32_t lease, uint64_t bytes) {
    if (!background_write_floor || sessions[0].access != Access::Background || sessions[0].generation != lease) return true;
    uint64_t free = 0;
    uint32_t cluster = 0;
    return allocation_space(free, cluster) && free >= background_write_floor &&
        free - background_write_floor >= ((bytes + cluster - 1) / cluster + 2) * cluster;
}
#endif

bool Session::invalidate_card() const {
#if AB_STORAGE_HAS_SDCARD
    if (access_ == Access::ReadOnly) return false;
    return run([](fs::FS &) {
        select_epoch(true);
        notify_files_changed();
        return true;
    });
#else
    return false;
#endif
}

fs::FS *filesystem() {
#if AB_STORAGE_HAS_SDCARD
    return mounted() ? &storage_card : nullptr;
#else
    return nullptr;
#endif
}

bool allocation_space(uint64_t &free_bytes, uint32_t &cluster_bytes) {
    free_bytes = cluster_bytes = 0;
#if AB_STORAGE_HAS_SDCARD
    char native[258]; FATFS *volume = nullptr; DWORD clusters = 0;
    if (!mounted() || !fat_path("/", native) || f_getfree(native, &clusters, &volume) != FR_OK || !volume)
        return false;
#if FF_MAX_SS != FF_MIN_SS
    cluster_bytes = uint32_t(volume->csize) * volume->ssize;
#else
    cluster_bytes = uint32_t(volume->csize) * FF_MIN_SS;
#endif
    free_bytes = uint64_t(clusters) * cluster_bytes;
    return cluster_bytes != 0;
#else
    return false;
#endif
}

void refresh_usage() {
#if AB_STORAGE_HAS_SDCARD
    if (!mounted()) return;
    const uint64_t total_bytes = storage_card.totalBytes();
    const uint64_t used_bytes = storage_card.usedBytes();
    portENTER_CRITICAL(&status_mux);
    status.total_bytes = total_bytes;
    status.used_bytes = used_bytes;
    portEXIT_CRITICAL(&status_mux);
#endif
}

void get_status(Status &out) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    portEXIT_CRITICAL(&status_mux);
}

const char *state_name(const Status &value) {
    if (!value.supported) return "unsupported";
    switch (value.mode) {
    case Mode::ToUsb: return "usb_starting";
    case Mode::Usb: return "usb";
    case Mode::ToLocal: return "usb_stopping";
    default: return value.mounted ? "mounted" : "unavailable";
    }
}

const char *format_result_name(FormatResult result) {
    switch (result) {
    case FormatResult::Succeeded: return "succeeded";
    case FormatResult::Failed: return "failed";
    default: return "none";
    }
}

const char *card_type_name(CardType type) {
    switch (type) {
    case CardType::Sd: return "SD";
    case CardType::Sdhc: return "SDHC";
    case CardType::Mmc: return "MMC";
    case CardType::Sdio: return "SDIO";
    default: return "unknown";
    }
}

const char *bus_name(Bus bus) {
    switch (bus) {
    case Bus::Sdmmc: return "SDMMC";
    case Bus::Spi: return "SPI";
    default: return "none";
    }
}

uint32_t files_revision(FileScope scope) {
    portENTER_CRITICAL(&status_mux);
    const uint32_t revision = file_mutation_revision[size_t(scope)];
    portEXIT_CRITICAL(&status_mux);
    return revision;
}

OximetryChange oximetry_folder(const char *path) {
    OximetryChange folder;
    constexpr char prefix[] = "/airbridge/oxidata/";
    if (!path || strncasecmp(path, prefix, sizeof(prefix) - 1)) return folder;
    const char *source = path + sizeof(prefix) - 1;
    const auto n = strcspn(source, "/");
    if (!n || n >= sizeof(folder.source) || memchr(source, '~', n)) return folder;
    memcpy(folder.source, source, n);
    if (source[n]) {
        const auto *calendar = source + n + 1;
        if (strlen(calendar) < 16 || calendar[4] != '/' || calendar[7] != '/') return folder;
        const auto *day = calendar + 8;
        if (strncmp(calendar,day,4) || strncmp(calendar+5,day+4,2)) return folder;
        if (strspn(day, "0123456789") == 8 && (!day[8] || day[8] == '/')) {
            memcpy(folder.day, day, 8);
            if (day[8]) {
                const char *file = day + 9;
                const auto len = strcspn(file, "/~");
                if (len && len < sizeof(folder.file) && !file[len]) memcpy(folder.file, file, len);
            }
        }
    }
    return folder;
}

void invalidate_directory_cursor(const char *path) {
    if (!path || paths_overlap(path, "/DATALOG") || strchr(path, '~'))
        __atomic_add_fetch(&directory_generation, 1u, __ATOMIC_ACQ_REL);
}

void DirectoryCursor::reset() {
    *this = {};
    epoch = card_epoch();
    mount = mount_revision();
    revision = __atomic_load_n(&directory_generation, __ATOMIC_ACQUIRE);
}

bool DirectoryCursor::valid() const {
    return epoch && epoch == card_epoch() && mount == mount_revision() &&
        revision == __atomic_load_n(&directory_generation, __ATOMIC_ACQUIRE);
}

void notify_files_changed(const char *path, const char *destination) {
    invalidate_directory_cursor(path);
    if (destination) invalidate_directory_cursor(destination);
    const uint32_t mask = file_scope_mask(path) |
        (destination ? file_scope_mask(destination) : 0);
    portENTER_CRITICAL(&status_mux);
    for (size_t i = 0; i < size_t(FileScope::Count); ++i)
        if (mask & (1u << i)) ++file_mutation_revision[i];
    const auto changed = session_file_change;
    const auto revision = file_mutation_revision[size_t(FileScope::SessionFiles)];
    portEXIT_CRITICAL(&status_mux);
    if (changed && (mask & (1u << unsigned(FileScope::SessionFiles))))
        changed(path, destination, revision);
    if (mask & ((1u << unsigned(FileScope::SessionFiles)) | (1u << unsigned(FileScope::Export)) |
                (1u << unsigned(FileScope::OximetryExport)))) TaskCoordination::changed();
}

void notify_str_changed() {
    portENTER_CRITICAL(&status_mux);
    ++file_mutation_revision[size_t(FileScope::Str)];
    portEXIT_CRITICAL(&status_mux);
}

uint16_t recording_before() {
#if AB_STORAGE_HAS_SDCARD
    if (Arbiter::get_state() == SYS_THERAPY)
        return __atomic_load_n(&first_recording_day, __ATOMIC_ACQUIRE);
#endif
    return 0;
}

bool acquire(uint16_t first_day) {
#if AB_STORAGE_HAS_SDCARD
    __atomic_add_fetch(&recorder_waiting, 1, __ATOMIC_ACQ_REL);
    Request request = {};
    request.kind = Request::Acquire;
    request.report_before = first_day;
    const bool taken = dispatch(request, true);
    cancel_acquire();
    __atomic_sub_fetch(&recorder_waiting, 1, __ATOMIC_ACQ_REL);
    if (!taken) TaskCoordination::changed();
    return taken;
#else
    (void)first_day;
    return false;
#endif
}

bool record(bool (*operation)(fs::FS &, void *), void *context) {
#if AB_STORAGE_HAS_SDCARD
    if (!operation || __atomic_load_n(&recording_owner, __ATOMIC_ACQUIRE) != xTaskGetCurrentTaskHandle())
        return false;
    Request request = {};
    request.kind = Request::Record;
    request.operation = operation;
    request.context = context;
    return dispatch(request, true);
#else
    return false;
#endif
}

static bool try_acquire_impl(bool reserve_next, bool idle_only) {
#if AB_STORAGE_HAS_SDCARD
    const TaskHandle_t caller = xTaskGetCurrentTaskHandle();
    const TaskHandle_t waiting = __atomic_load_n(&maintenance_waiter, __ATOMIC_ACQUIRE);
    if (waiting && waiting != caller) return false;
    if (reserve_next) {
        TaskHandle_t expected = nullptr;
        if (!__atomic_compare_exchange_n(&maintenance_waiter, &expected, caller,
            false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) && expected != caller) return false;
    }
    Request request = {};
    request.kind = Request::TryAcquire;
    request.idle_only = idle_only;
    // An idle admission probe must not sit behind a reader-blocked mutation.
    if (idle_only) request.access = Access::ReadOnly;
    const bool taken = dispatch(request, false);
    if (taken && __atomic_load_n(&maintenance_waiter, __ATOMIC_ACQUIRE) == caller)
        __atomic_store_n(&maintenance_granted, true, __ATOMIC_RELEASE);
    if (!local_access_allowed() || !mounted()) cancel_acquire();
    return taken;
#else
    (void)reserve_next;
    (void)idle_only;
    return false;
#endif
}

bool try_acquire(bool reserve_next) { return try_acquire_impl(reserve_next, false); }
bool try_acquire_idle() { return try_acquire_impl(false, true); }

void finish_maintenance() {
#if AB_STORAGE_HAS_SDCARD
    if (__atomic_load_n(&maintenance_granted, __ATOMIC_ACQUIRE)) cancel_acquire();
#endif
}

void cancel_acquire() {
#if AB_STORAGE_HAS_SDCARD
    TaskHandle_t expected = xTaskGetCurrentTaskHandle();
    if (__atomic_load_n(&maintenance_waiter, __ATOMIC_ACQUIRE) != expected) return;
    __atomic_store_n(&maintenance_granted, false, __ATOMIC_RELEASE);
    if (__atomic_compare_exchange_n(&maintenance_waiter, &expected, nullptr,
        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) wake_worker();
#endif
}

bool maintenance_pending() {
#if AB_STORAGE_HAS_SDCARD
    return __atomic_load_n(&maintenance_waiter, __ATOMIC_ACQUIRE) != nullptr;
#else
    return false;
#endif
}

bool waiting_for_readers() {
#if AB_STORAGE_HAS_SDCARD
    const bool readers = __atomic_load_n(&sessions[1].generation, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&sessions[2].generation, __ATOMIC_ACQUIRE);
    return readers && (maintenance_pending() ||
        __atomic_load_n(&exclusive_waiter, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&reader_blocked_write, __ATOMIC_ACQUIRE));
#else
    return false;
#endif
}

bool maintenance_ready() {
#if AB_STORAGE_HAS_SDCARD
    const TaskHandle_t waiting = __atomic_load_n(&maintenance_waiter, __ATOMIC_ACQUIRE);
    return !waiting || (waiting == xTaskGetCurrentTaskHandle() &&
        !__atomic_load_n(&active_sessions, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&direct_owner, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&recording_owner, __ATOMIC_ACQUIRE));
#else
    return false;
#endif
}

void release() {
#if AB_STORAGE_HAS_SDCARD
    Request request = {};
    request.kind = Request::Release;
    if (!dispatch(request, true)) {
        Log::logf(CAT_STORAGE, LOG_ERROR, "release by non-owner\n");
    }
#endif
}

bool Session::begin(Access access, const char *read_root, uint16_t before) {
#if AB_STORAGE_HAS_SDCARD
    if (valid()) return access == access_ && report_before_ == before;
    if (generation_ && access != access_) end();
    Request request = {};
    request.kind = Request::Begin;
    request.report_before = before;
    request.access = access;
    request.path = read_root;
    request.generation = generation_;
    request.admission_notify = admission_notify_;
    request.admission_context = admission_context_;
    if (access == Access::Background) request.writes = writes_;
    // This only registers a FIFO ticket. Do not queue it behind a mutation
    // already waiting for a download. The actual I/O stays in its own queue.
    const bool admitted = dispatch(request, request.writes != FileScope::Count);
    generation_ = request.generation;
    access_ = access;
    report_before_ = before;
    return admitted;
#else
    (void)access; (void)read_root; (void)before;
    return false;
#endif
}

uint32_t Session::admission_retry_ms() const {
#if AB_STORAGE_HAS_SDCARD
    return !worker ? 0 : generation_ ? 1000 : 100;
#else
    return 0;
#endif
}

void Session::end() {
#if AB_STORAGE_HAS_SDCARD
    if (!generation_) return;
    Request request = {};
    request.kind = Request::End;
    request.generation = generation_;
    if (valid()) {
        request.observer = io_observer_;
        request.observer_context = io_context_;
    }
    (void)dispatch(request, true);
    generation_ = 0;
#endif
}

bool Session::valid() const {
#if AB_STORAGE_HAS_SDCARD
    return worker && mounted() && background_allowed(generation_);
#else
    return false;
#endif
}

bool Session::yield_requested(YieldReason *observed) const {
#if AB_STORAGE_HAS_SDCARD
    if (!background_slot(access_) || !valid()) return false;
    portENTER_CRITICAL(&status_mux);
    const auto now = millis();
    const bool peer = first_background_client[0] && __atomic_load_n(&first_background_waiter, __ATOMIC_ACQUIRE) &&
        uint32_t(now - first_background_waiter_at) < BACKGROUND_RESUME_MS &&
        uint32_t(now - __atomic_load_n(&background_turn_at, __ATOMIC_ACQUIRE)) >= BACKGROUND_TURN_MS;
    const bool maintenance = maintenance_pending();
    const char *reason = maintenance ? "recorder_maintenance" : peer ? "background" :
        __atomic_load_n(&exclusive_waiter, __ATOMIC_ACQUIRE) &&
        generation_ != __atomic_load_n(&protected_background, __ATOMIC_ACQUIRE) ? "exclusive" : nullptr;
    if (observed) {
        if (reason) {
            observed->reason = reason;
            memcpy(observed->client, first_background_client, sizeof(observed->client));
            if (!peer || maintenance) observed->client[0] = 0;
        }
    }
    portEXIT_CRITICAL(&status_mux);
    return reason != nullptr;
#else
    (void)observed;
    return false;
#endif
}

bool Session::protect_read(const char *path) {
#if AB_STORAGE_HAS_SDCARD
    if (access_ != Access::ReadOnly || (path && strlen(path) >= sizeof(sessions[1].read_root))) return false;
    return run([&](fs::FS &) {
        if (read_blocked(path)) return false;
        for (const auto &reader : readers)
            if (reader.id && reader.owner == generation_) return false;
        for (size_t i = 1; i < 3; ++i) {
            auto &session = sessions[i];
            if (session.generation != generation_) continue;
            session.protect(path);
            return true;
        }
        return false;
    });
#else
    (void)path;
    return false;
#endif
}

bool Session::run(bool (*operation)(fs::FS &, void *), void *context) const {
#if AB_STORAGE_HAS_SDCARD
    if (!operation || !valid() || xTaskGetCurrentTaskHandle() == worker) return false;
    Request request = {};
    request.kind = Request::Run;
    request.operation = operation;
    request.context = context;
    request.generation = generation_;
    request.access = access_;
    request.observer = io_observer_;
    request.observer_context = io_context_;
    return dispatch(request, false);
#else
    return false;
#endif
}

bool Session::mutate(const char *path, const char *destination,
                     bool (*operation)(fs::FS &, void *), void *context) const {
#if AB_STORAGE_HAS_SDCARD
    if (!path || !*path || access_ == Access::ReadOnly || !operation || !valid() ||
        xTaskGetCurrentTaskHandle() == worker) return false;
    if (io_observer_) {
        io_observer_(io_context_, IoEvent::BeforeWrite, path);
        if (destination) io_observer_(io_context_, IoEvent::BeforeWrite, destination);
    }
    Request request = {};
    request.kind = Request::Run;
    request.operation = operation;
    request.context = context;
    request.generation = generation_;
    request.access = access_;
    request.path = path;
    request.destination = destination;
    request.observer = io_observer_;
    request.observer_context = io_context_;
    return dispatch(request, false);
#else
    return false;
#endif
}

bool valid_path(const char *path) {
    if (!path || path[0] != '/' || strlen(path) >= 256) return false;
    if (!path[1]) return true;
    const char *segment = path + 1;
    for (const char *p = segment;; p++) {
        if (*p && (uint8_t(*p) < 32 || *p == '\\' || *p == 127)) return false;
        if (!*p || *p == '/') {
            const size_t size = p - segment;
            if (!size || (size == 1 && segment[0] == '.') ||
                (size == 2 && segment[0] == '.' && segment[1] == '.')) return false;
            if (!*p) return true;
            segment = p + 1;
        }
    }
}

bool valid_write_path(const char *path) {
    if (!valid_path(path) || !path[1]) return false;
    for (const char *p = path + 1; *p; ++p) {
        if (strchr("\\:*?\"<>|", *p)) return false;
        if ((!p[1] || p[1] == '/') && (*p == '.' || *p == ' ')) return false;
    }
    return true;
}

#if AB_STORAGE_HAS_SDCARD
static void set_upload_recovery(const char *path) {
    portENTER_CRITICAL(&status_mux);
    strlcpy(status.upload_recovery, path, sizeof(status.upload_recovery));
    portEXIT_CRITICAL(&status_mux);
}

bool recover_upload(fs::FS &fs, const char *create_only) {
    // Only this worker writes the cached path; status readers copy it under status_mux.
    if (create_only && !paths_overlap(create_only, status.upload_recovery)) return true;
    char pending[sizeof(status.upload_recovery)];
    const bool ok = UploadRestore::recover(fs, pending);
    set_upload_recovery(ok ? "" : pending);
    return ok || (create_only && !paths_overlap(create_only, pending));
}

uint32_t oximetry_scope_mask(const char *path) {
    const auto scopes = file_scope_mask(path);
    return unsigned(bool(scopes & (1u << unsigned(FileScope::Oximetry)))) |
           (unsigned(bool(scopes & (1u << unsigned(FileScope::LiveOximetry)))) << 1);
}

static bool record_edit(fs::FS &fs, OxiIntent::Op op, const char *path,
                        const char *destination = nullptr, uint32_t target_revision = 0) {
    if (OxiIntent::reserved(path) || OxiIntent::reserved(destination)) return false;
    return (!(file_scope_mask(path) & (1u << unsigned(FileScope::OximetryExport))) &&
            !oximetry_scope_mask(path) && (!destination ||
            (!(file_scope_mask(destination) & (1u << unsigned(FileScope::OximetryExport))) &&
             !oximetry_scope_mask(destination)))) ||
           OxiIntent::append(fs, op, path, destination, 0, target_revision);
}

bool path_present(fs::FS &fs, const char *path, bool &present) {
    // Arduino FS::exists opens regular files. A directory-entry lookup must
    // neither open the original nor confuse an I/O failure with absence.
    const char *mount = fs.mountpoint();
    if (!mount || !*mount) return false;
    const auto native = std::string(mount) + path;
    struct stat st;
    present = ::stat(native.c_str(), &st) == 0;
    return present || errno == ENOENT || errno == ENOTDIR;
}

#if AB_STORAGE_HAS_SDCARD
bool fat_path(const char *path, char (&native)[258]) {
    if (!path || local_fat_drive >= FF_VOLUMES || path[0] != '/' ||
        strlen(path) >= sizeof(native) - 2) return false;
    snprintf(native, sizeof(native), "%u:%s", unsigned(local_fat_drive), path);
    return true;
}

int64_t fat_modified(uint16_t date, uint16_t time) {
    tm value{};
    value.tm_year = ((date >> 9) & 127) + 80;
    value.tm_mon = ((date >> 5) & 15) - 1;
    value.tm_mday = date & 31;
    value.tm_hour = time >> 11;
    value.tm_min = (time >> 5) & 63;
    value.tm_sec = (time & 31) * 2;
    value.tm_isdst = -1;
    return mktime(&value);
}
#endif

bool file_info(const char *path, FileInfo &out) {
    out = {};
#if AB_STORAGE_HAS_SDCARD
    char native[258];
    if (!fat_path(path, native)) return false;
    FILINFO info{};
    const auto result = f_stat(native, &info);
    if (result == FR_NO_FILE || result == FR_NO_PATH) return true;
    if (result != FR_OK) return false;
    out.present = true;
    out.directory = (info.fattrib & AM_DIR) != 0;
    out.size = out.directory ? 0 : info.fsize;
    out.fdate = info.fdate;
    out.ftime = info.ftime;
    return true;
#else
    (void)path;
    return false;
#endif
}

#if AB_STORAGE_HAS_SDCARD
extern "C" FRESULT f_unlink_known(const TCHAR *path, const TCHAR *const *peers, UINT count);
#endif

bool remove_file(const char *path, const char *const *peers, size_t count) {
#if AB_STORAGE_HAS_SDCARD
    invalidate_directory_cursor(path);
    char native[258];
    if (!fat_path(path, native) || count > 16 || (count && !peers)) return false;
    const auto result = f_unlink_known(native, peers, static_cast<UINT>(count));
    return result == FR_OK || result == FR_NO_FILE || result == FR_NO_PATH;
#else
    (void)path; (void)peers; (void)count;
    return false;
#endif
}

#if AB_STORAGE_HAS_SDCARD
bool cleanup_select(CleanupBatch &batch, const FIL &verified) {
    auto &plan = batch.plan;
    if (plan.phase || plan.count == FF_DELETE_BATCH_MAX || !verified.obj.fs) return false;
    if (!plan.count) {
        batch.files = files_revision(); batch.mount = mount_revision();
    }
    if (batch.files != files_revision() || batch.mount != mount_revision()) return false;
    const auto slot = verified.dir_ptr - verified.obj.fs->win;
    for (unsigned i = 0; i < plan.count; ++i)
        if (plan.files[i].sector == verified.dir_sect && plan.files[i].slot == slot) return false;
    auto &item = plan.files[plan.count++];
    item.sector = verified.dir_sect; item.slot = slot;
    item.cluster = verified.obj.sclust; item.bytes = verified.obj.objsize;
    return true;
}

CleanupResult cleanup_step(const char *directory, CleanupBatch &batch,
                           const char *const *peers, size_t count, bool all) {
    char native[258];
    if (all && !batch.plan.phase && !batch.plan.count) {
        batch.files = files_revision(); batch.mount = mount_revision();
    }
    if (!fat_path(directory, native) || count > 16 || (count && !peers) ||
        batch.files != files_revision() || batch.mount != mount_revision()) {
        batch.plan.phase = 4;
        return CleanupResult::Failed;
    }
    struct Turn { uint32_t started; const FF_DELETE_BATCH *plan; unsigned removed; };
    Turn turn{millis(), &batch.plan, batch.plan.removed};
    auto stop = [](void *context) -> int {
        const auto &turn = *static_cast<Turn *>(context);
        // A slow path lookup must not prevent all progress forever. Therapy
        // always interrupts; the time budget interrupts after one removal.
        return !background_allowed() || (turn.plan->removed != turn.removed &&
            uint32_t(millis() - turn.started) >= BACKGROUND_TURN_MS);
    };
    if (f_delete_batch_run(native, peers, count, &batch.plan, all, stop, &turn) != FR_OK)
        return CleanupResult::Failed;
    return batch.plan.phase == 3 ? CleanupResult::Done : CleanupResult::More;
}
#endif

bool before_file_edit(fs::FS &fs, const char *path, const char *destination) {
    if (OxiIntent::reserved(path) || OxiIntent::reserved(destination)) return false;
    if (!((file_scope_mask(path) | (destination ? file_scope_mask(destination) : 0)) &
          (1u << unsigned(FileScope::OximetryExport))) &&
        !oximetry_scope_mask(path) && (!destination || !oximetry_scope_mask(destination))) return true;
    auto bin = [](const char *p) {
        const char *ext = p ? strrchr(p,'.') : nullptr;
        return ext && !strcasecmp(ext,".bin") && (oximetry_scope_mask(p) & 1);
    };
    const unsigned pair = (bin(path) ? OxiIntent::FromBin : 0) | (bin(destination) ? OxiIntent::ToBin : 0);
    return OxiIntent::append(fs,destination ? OxiIntent::Op::Rename : OxiIntent::Op::Remove,path,destination,pair);
}

bool file_edited(fs::FS &fs, const char *path, const char *destination, bool changed) {
    if (changed) notify_files_changed(path, destination);
    if ((oximetry_scope_mask(path) || (destination && oximetry_scope_mask(destination))) &&
        !OxiIntent::settle_marker(fs)) return false;
    if (!changed || !status.upload_recovery[0]) return changed;
    auto relevant = [](const char *p) {
        return p && (!strncasecmp(p, "/.upload-", 9) || paths_overlap(p, status.upload_recovery));
    };
    if (relevant(path) || relevant(destination)) recover_upload(fs);
    return true;
}
#endif

const char *Session::publish_file(const char *temporary, const char *path,
                                  bool overwrite, const char *backup, uint32_t upload_id) const {
#if AB_STORAGE_HAS_SDCARD
    const char *error = "publish_failed";
    const bool published = mutate(temporary, path, [&](fs::FS &fs) {
        const bool exists = fs.exists(path);
        if (exists) {
            fs::File file = fs.open(path);
            if (!file || file.isDirectory()) { error = "destination_not_file"; return false; }
            file.close();
            if (!overwrite) { error = "file_exists"; return false; }
            if (fs.exists(backup)) { error = "backup_exists"; return false; }
        }
        uint32_t target_revision = 0;
        const std::string_view name(path);
        const bool replace_bin = exists && name.size() >= 4 && name.substr(name.size() - 4) == ".bin" &&
                                 !OxiExport::day_path(name).empty();
        if (replace_bin) {
            // All BIN replacements use the existing upload recovery transaction.
            // Do not start a replacement that cannot be recovered after reset.
            if (!upload_id || !UploadRestore::revision(fs, path, target_revision) || target_revision == UINT32_MAX) {
                error = "bin_revision_unavailable";
                return false;
            }
            ++target_revision;
        }
        if (!record_edit(fs, exists ? OxiIntent::Op::Replace : OxiIntent::Op::Create, path, nullptr, target_revision)) {
            error = "oximetry_intent_failed";
            return false;
        }
        if (!O2Ring::before_install(fs, path, exists)) return false;
        if (!OxiExport::before_publish(fs, path)) { error = "day_revision_write"; return false; }
        if (exists && upload_id && !UploadRestore::arm(fs, upload_id, path, target_revision)) {
            recover_upload(fs);
            return false;
        }
        const bool moved = !exists || fs.rename(path, backup);
        const bool installed = moved && fs.rename(temporary, path);
        if (!installed && exists && moved && !fs.rename(backup, path)) {
            error = "replace_restore_failed";
            notify_files_changed(path);
        }
        bool revision_ready = !installed || UploadRestore::install_revision(fs, path, target_revision);
        if (exists) {
            const char *peers[] = {path, temporary};
            const bool cleaned = installed && revision_ready && remove_file(backup, peers, 2);
            if (upload_id && (!cleaned || !UploadRestore::clear(fs)) && recover_upload(fs)) revision_ready = true;
        }
        if (!installed) return false;
        if (!revision_ready) {
            error = "bin_revision_write";
            notify_files_changed(path);
            return false;
        }
        notify_files_changed(path);
        return true;
    });
    return published ? nullptr : error;
#else
    (void)temporary; (void)path; (void)overwrite; (void)backup; (void)upload_id;
    return "unsupported";
#endif
}

bool Session::ensure_parent(const char *path, bool notify) const {
#if AB_STORAGE_HAS_SDCARD
    char parent[256];
    if (!path || path[0] != '/' || strlen(path) >= sizeof(parent)) return false;
    strcpy(parent, path);
    char *end = strrchr(parent, '/');
    if (!end[1]) return false;
    if (end == parent) return valid();
    *end = 0;
    if (access_ == Access::ReadOnly) return false;
    char *missing = nullptr;
    for (char *p = end; p > parent;) {
        const char saved = *p;
        *p = 0;
        FileInfo directory;
        const bool ok = run([&](fs::FS &) { return file_info(parent, directory); });
        *p = saved;
        if (!ok) return false;
        if (directory.present) {
            if (!directory.directory) return false;
            break;
        }
        missing = p;
        do { --p; } while (p > parent && *p != '/');
    }
    // A read elsewhere under /airbridge can run while we create this branch.
    // Only missing directories require a mutation and its reader exclusion.
    for (char *p = missing; p;) {
        const char saved = *p;
        *p = 0;
        const bool ok = mutate(parent, [&](fs::FS &fs) {
            if (!can_extend(generation_, 1) || !fs.mkdir(parent)) return false;
            if (notify) notify_files_changed(parent);
            return true;
        });
        *p = saved;
        if (!ok) return false;
        if (!saved) break;
        do { ++p; } while (*p && *p != '/');
    }
    return valid();
#else
    (void)path; (void)notify;
    return false;
#endif
}

#if AB_STORAGE_HAS_SDCARD
static FRESULT open_input(FIL *input, const char *path, const char *native) {
    // Only sd_io uses this position. A new grant can reuse the directory
    // cluster, but each file still gets a fresh name lookup and handle.
    if (strncmp(path, "/DATALOG/", 9) || strspn(path + 9, "0123456789") != 8 ||
        path[17] != '/' || !path[18] || strpbrk(path + 18, "/\\:") || path[18] == '.')
        return f_open(input, native, FA_READ);

    static struct {
        DirectoryCursor directory;
        char day[8];
    } last{};
    if (!last.directory.valid() || memcmp(last.day, path + 9, sizeof(last.day))) {
        last.directory.reset();
        memcpy(last.day, path + 9, sizeof(last.day));
    }
    const auto result = f_open_sibling(input, native, path + 18, &last.directory.cluster);
    if (result != FR_OK) last.directory.cluster = 0;
    return result;
}
#endif

bool Reader::open(const Session &session, const char *path, bool directory, bool read_modified,
                  DirectoryCursor *position) {
    close();
    missing_directory_ = missing_ = false;
#if AB_STORAGE_HAS_SDCARD
    if (!path || (position && (!directory || !position->valid() ||
        (strcmp(path, "/DATALOG") && strncmp(path, "/DATALOG/", 9))))) return false;
#ifdef AB_OXI_RESTART_PROBE
    auto *probe = OxiRestartProbe::current();
    if (probe) probe->opening(path, directory);
#endif
    const bool opened = session.run([&](fs::FS &fs) {
        OpenFile *slot = nullptr;
        unsigned held = 0;
        for (OpenFile &reader : readers) {
            if (reader.owner == session.generation_) ++held;
            if (!slot && !reader.id) slot = &reader;
        }
        if (held >= (session.access_ == Access::ReadOnly ? 1u : 2u)) return false;
        if (!slot) return false;
        if (directory) {
            char native[258];
            if (!fat_path(path, native)) return false;
            auto *cursor = new (std::nothrow) FF_DIR{};
            if (!cursor) return false;
#ifdef AB_OXI_RESTART_PROBE
            const uint32_t start = probe ? micros() : 0;
#endif
            if (position && !position->valid()) { delete cursor; return false; }
            FRESULT result;
            if (position && position->cluster) {
                char volume[4];
                snprintf(volume, sizeof(volume), "%u:/", unsigned(local_fat_drive));
                int replaced = 0;
                result = f_opendir_cursor(cursor, volume, native, position->cluster,
                                          position->parent, position->offset, &replaced);
                position->replaced = replaced;
            } else {
                // A prioritized day can already have been popped from the root
                // listing. Resolve its fresh position by name under that root.
                if (position && (position->offset || (strcmp(path, "/DATALOG") &&
                    (!position->parent || strchr(path + 9, '/'))))) { delete cursor; return false; }
                result = f_opendir(cursor, native);
                if (result == FR_OK && position) position->cluster = cursor->obj.sclust;
            }
#ifdef AB_OXI_RESTART_PROBE
            if (probe) probe->dir_us += uint32_t(micros() - start);
#endif
            if (result != FR_OK) {
                missing_directory_ = missing_ = result == FR_NO_FILE || result == FR_NO_PATH;
                delete cursor;
                return false;
            }
            slot->directory = cursor;
            handle_ = retain_file(*slot, {}, session.generation_);
            size_ = modified_ = fat_stamp_ = 0;
            return true;
        }
        char native[258];
        if (!fat_path(path, native)) return false;
        auto *input = new (std::nothrow) FIL{};
        if (!input) return false;
        const auto result = open_input(input, path, native);
        if (result != FR_OK) {
            if (!strcmp(last_read.path, path)) last_read.cursor.offset = 0;
            missing_ = result == FR_NO_FILE || result == FR_NO_PATH;
            delete input;
            return false;
        }
        modified_ = fat_stamp_ = 0;
        if (read_modified) {
            FILINFO info{};
            if (f_stat(native, &info) != FR_OK) { f_close(input); delete input; return false; }
            fat_stamp_ = uint32_t(info.fdate) << 16 | info.ftime;
            modified_ = fat_modified(info.fdate, info.ftime);
        }
        size_ = f_size(input);
        slot->input = input;
        handle_ = retain_file(*slot, {}, session.generation_);
        if (session.access_ == Access::Background) last_read.bind(handle_, path, *input);
        physical_offset_ = 0;
        return true;
    });
    if (!opened) return false;
#ifdef AB_OXI_RESTART_PROBE
    if (directory && probe) OxiRestartProbe::during(*probe);
#endif
    session_ = session;
    return true;
#else
    return false;
#endif
}

bool Reader::next(Entry &entry, bool &end, DirectoryCursor *position) {
    end = false;
#if AB_STORAGE_HAS_SDCARD
    if (!handle_) return false;
    return session_.run([&](fs::FS &) {
        OpenFile *reader = find_file(handle_);
        if (!reader || !reader->directory || (position && !position->valid())) return false;
        if (position && (position->cluster != reader->directory->obj.sclust ||
            position->offset != (reader->directory->sect ? reader->directory->dptr : UINT32_MAX))) {
            position->epoch = 0;
            return false;
        }
        FILINFO info;
        DWORD cluster = 0;
        if (f_readdir_cluster(reader->directory, &info, &cluster) != FR_OK) return false;
        entry.cluster = cluster;
        if (position) position->offset = reader->directory->sect ? reader->directory->dptr : UINT32_MAX;
        if (!info.fname[0]) { end = true; return true; }
        if (strlen(info.fname) >= sizeof(entry.name)) return false;
        strcpy(entry.name, info.fname);
        entry.directory = (info.fattrib & AM_DIR) != 0;
        entry.size = entry.directory ? 0 : info.fsize;
        entry.fdate = info.fdate;
        entry.ftime = info.ftime;
        // Match the local FAT timestamp returned by the ESP-IDF VFS stat().
        entry.modified = fat_modified(info.fdate, info.ftime);
        return true;
    });
#else
    return false;
#endif
}

bool Reader::seek(uint64_t offset) {
#if AB_STORAGE_HAS_SDCARD
    if (!handle_ || offset > size_ || offset > UINT32_MAX) return false;
    const bool sought = session_.run([&](fs::FS &) {
        OpenFile *reader = find_file(handle_);
        if (!reader || !reader->readable()) return false;
        physical_offset_ = UINT64_MAX;
        if (!reader->seek(static_cast<uint32_t>(offset))) return false;
        physical_offset_ = offset;
        return true;
    });
    if (!sought) return false;
    offset_ = offset;
    return true;
#else
    return false;
#endif
}

bool Reader::read_at(uint64_t offset, uint8_t *data, size_t length, ReadStatus *status) {
    if (status) *status = {};
#if AB_STORAGE_HAS_SDCARD
    if (!handle_ || (!data && length) || length > READ_CHUNK_BYTES ||
        offset > UINT32_MAX || offset > size_ || length > size_ - offset) return false;
    bool positioned = false;
    size_t count = 0;
    const bool complete = session_.run([&](fs::FS &) {
        OpenFile *reader = find_file(handle_);
        if (!reader || !reader->readable()) return false;
        if (physical_offset_ != offset) {
            physical_offset_ = UINT64_MAX;
            if (!reader->seek(static_cast<uint32_t>(offset))) return false;
            physical_offset_ = offset;
        }
        positioned = true;
        bool ok = true;
        if (length) count = reader->read(data, length, ok, status);
        physical_offset_ = ok && count == length ? offset + count : UINT64_MAX;
        return ok && count == length;
    });
    if (positioned) offset_ = offset + count;
    return complete && session_.valid();
#else
    return false;
#endif
}

size_t Reader::read(uint8_t *data, size_t length) {
    size_t total = 0;
#if AB_STORAGE_HAS_SDCARD
    if (!*this || !data) return 0;
    while (total < length && offset_ < size_) {
        const size_t count = std::min<size_t>(READ_CHUNK_BYTES,
            std::min<uint64_t>(length - total, size_ - offset_));
        const bool read = session_.run([&](fs::FS &) {
            OpenFile *reader = find_file(handle_);
            if (!reader) return false;
            bool ok = true;
            const size_t consumed = reader->read(data + total, count, ok);
            if (physical_offset_ != UINT64_MAX)
                physical_offset_ = ok && consumed == count ? physical_offset_ + consumed : UINT64_MAX;
            return ok && consumed == count;
        });
        if (!read) break;
        total += count;
        offset_ += count;
    }
#endif
    return total;
}

void Reader::close() {
#if AB_STORAGE_HAS_SDCARD
    close_handle(handle_, session_.valid() ? session_.io_observer_ : nullptr, session_.io_context_);
#endif
    handle_ = 0;
    size_ = offset_ = 0;
    physical_offset_ = UINT64_MAX;
}

bool Writer::open(const Session &session, const char *path, uint64_t append_at,
                  bool truncate_tail, Mode mode, bool (*cancelled)(void *), void *context) {
    close();
#if AB_STORAGE_HAS_SDCARD
    if (!path || strlen(path) >= sizeof(writer_path) || append_at > UINT32_MAX ||
        (truncate_tail && path[0] != '/') ||
        !session.mutate(path, [&](fs::FS &fs) {
        if (writer.id || (cancelled && cancelled(context))) return false;

        if (truncate_tail) {
            fs::File prefix = fs.open(path, FILE_READ);
            if (!prefix || prefix.isDirectory() || prefix.size() < append_at) {
                prefix.close();
                return false;
            }
            const bool has_tail = prefix.size() > append_at;
            prefix.close();
            if (has_tail) {
                // Arduino File has no truncate API; use the mounted FAT VFS
                // only here on the executor, after rejecting short files.
                const char *mount = fs.mountpoint();
                char native_path[sizeof(writer_path) + 32];
                if (!mount || !*mount ||
                    append_at > uint64_t(std::numeric_limits<off_t>::max())) return false;
                const int length = snprintf(native_path, sizeof(native_path), "%s%s", mount, path);
                if (length < 0 || size_t(length) >= sizeof(native_path) ||
                    ::truncate(native_path, static_cast<off_t>(append_at)) != 0) return false;
            }
        }

        if (!append_at && !truncate_tail) {
            if (!can_extend(session.generation_, 0)) return false;
            char native[258];
            if (!fat_path(path, native)) return false;
            auto *output = new (std::nothrow) FIL{};
            if (!output) return false;
            const BYTE flags = FA_WRITE | FA_CREATE_NEW | (mode == Mode::Readback ? FA_READ : 0);
            auto result = f_open(output, native, flags);
            if (result == FR_EXIST && remove_file(path)) result = f_open(output, native, flags);
            if (result != FR_OK) { delete output; return false; }
            writer.input = output;
            handle_ = retain_file(writer, {}, session.generation_);
            strcpy(writer_path, path);
            return true;
        }
        fs::File file = mode == Mode::Readback
            ? fs.open(path, append_at || truncate_tail ? "r+" : "w+")
            : fs.open(path, append_at || truncate_tail ? FILE_APPEND : FILE_WRITE);
        if (!file || file.isDirectory() || ((append_at || truncate_tail) && file.size() != append_at) ||
            (mode == Mode::Readback && append_at && !file.seek(static_cast<uint32_t>(append_at)))) {
            file.close();
            return false;
        }
        handle_ = retain_file(writer, file, session.generation_);
        strcpy(writer_path, path);
        return true;
    })) return false;
    session_ = session;
    size_ = append_at;
    mode_ = mode;
    return true;
#else
    return false;
#endif
}

bool Writer::write(const uint8_t *data, size_t length) {
#if AB_STORAGE_HAS_SDCARD
    if (!handle_ || (!data && length) || length > UINT32_MAX - size_) return false;
    for (size_t at = 0; at < length;) {
        const size_t take = std::min(length - at, WRITE_CHUNK_BYTES);
        if (!session_.run([&](fs::FS &) {
            OpenFile *file = find_file(handle_);
            if (!file) return false;
            if (!can_extend(session_.generation_, take)) return false;
            if (!file->input) return write_exact(file->file, data + at, take);
            UINT written = 0;
            return f_write(file->input, data + at, take, &written) == FR_OK && written == take;
        })) {
            close();
            return false;
        }
        at += take;
        size_ += take;
    }
    return session_.valid();
#else
    return false;
#endif
}

bool Writer::read_at(uint64_t offset, uint8_t *data, size_t length) {
#if AB_STORAGE_HAS_SDCARD
    if (!handle_ || mode_ != Mode::Readback || (!data && length) ||
        length > READ_CHUNK_BYTES || offset > size_ || length > size_ - offset) return false;
    bool restored = true;
    const bool complete = session_.run([&](fs::FS &) {
        OpenFile *file = find_file(handle_);
        if (!file || !file->readable()) return false;
        bool ok = true;
        const bool read = file->seek(static_cast<uint32_t>(offset)) &&
            (!length || (file->read(data, length, ok) == length && ok));
        restored = file->seek(static_cast<uint32_t>(size_));
        if (!restored) file->close();
        return read && restored;
    });
    if (!restored) {
        handle_ = 0;
        size_ = 0;
        mode_ = Mode::Sequential;
    }
    return complete && session_.valid();
#else
    return false;
#endif
}

bool Writer::flush(uint64_t expected_size) {
#if AB_STORAGE_HAS_SDCARD
    return handle_ && size_ == expected_size && session_.run([&](fs::FS &) {
        OpenFile *file = find_file(handle_);
        if (!file) return false;
        if (file->input) return f_sync(file->input) == FR_OK && f_size(file->input) == expected_size;
        file->file.flush();
        return file->file.size() == expected_size;
    });
#else
    return false;
#endif
}

bool Writer::finish(uint64_t expected_size) {
    const bool complete = flush(expected_size);
    close();
    return complete;
}

void Writer::close() {
#if AB_STORAGE_HAS_SDCARD
    close_handle(handle_, session_.valid() ? session_.io_observer_ : nullptr, session_.io_context_);
#endif
    handle_ = 0;
    size_ = 0;
    mode_ = Mode::Sequential;
}

}  // namespace SdStorage

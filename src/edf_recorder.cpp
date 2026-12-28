#include "edf_recorder.h"
#include "work_progress.h"
#include "oxi_live.h"
#include "air10_stream.h"
#include "hex_util.h"

#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include <Arduino.h>
#include <FS.h>
#include <algorithm>
#include <atomic>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "air10_edf.h"
#include "air10_stored.h"
#include "air10_str_timeline.h"
#include "air10_clock.h"
#include "edf_pending.h"
#include "edf_report.h"
#include "edf_pending_store.h"
#include "edf_sample_clock.h"
#include "crc.h"
#include "debug_log.h"
#include "edf_catalog.h"
#include "edf_source_observations.h"
#include "export_sync.h"
#include "local_work.h"
#include "live_stream.h"
#include "memory_manager.h"
#include "oxi_arbiter.h"
#include "qframe.h"
#include "sd_storage.h"
#include "uart_arbiter.h"
#include "airsense_state.h"

namespace EdfRecorder {
namespace {

constexpr uint16_t RAW_QUEUE_CAPACITY_PSRAM = 128;
constexpr uint16_t RAW_QUEUE_CAPACITY_FALLBACK = 48;
constexpr uint16_t RAW_PAYLOAD_MAX = 64;
constexpr uint8_t STREAM_COUNT = Air10Stream::SCHEMA_COUNT;
constexpr uint16_t RECORDER_STACK = 8192;
constexpr uint16_t POLL_TIMEOUT_MS = 200;
constexpr uint8_t PBT_SAMPLE_COUNT = 4;
constexpr uint8_t BRH_SAMPLE_COUNT = 4;
constexpr uint16_t PBT_SAMPLE_WINDOW_MS = 200;
constexpr uint16_t PLD_SAMPLE_WINDOW_MS = 500;
constexpr uint32_t SESSION_WARN_MS = 5000;
constexpr uint32_t STR_REFRESH_WARN_MS = 15000;
constexpr uint16_t MKP_WINDOW_MS = 10000;
// Ten seconds at 25 Hz, plus one PLD collection window and boundary samples.
constexpr uint16_t MKP_HISTORY_COUNT = (MKP_WINDOW_MS + 2 * PLD_SAMPLE_WINDOW_MS) / 40 + 2;
constexpr uint16_t RECORDING_STATE_POLL_MS = 1000;
constexpr uint16_t STORED_TIMEOUT_MS = 2000;
constexpr uint8_t STORED_TRANSFER_ATTEMPTS = 3;
constexpr uint16_t STR_GENERATION_POLL_MS = 1000;
constexpr uint32_t STR_RETRY_MIN_MS = 5000;
constexpr uint32_t STR_RETRY_MAX_MS = 60000;
constexpr int16_t EDF_MISSING = -1;
constexpr size_t RECOVERY_HEADER_MAX = 8192;
constexpr size_t RECOVERY_BUFFER_SIZE = 4096;
constexpr size_t IDENTIFICATION_BUFFER_SIZE = 1024;

const char *const MONTH_NAMES[] = {
    "JAN", "FEB", "MAR", "APR", "MAY", "JUN",
    "JUL", "AUG", "SEP", "OCT", "NOV", "DEC",
};

struct RawFrame {
    uint32_t captured_ms;
    uint16_t len;
    uint8_t payload[RAW_PAYLOAD_MAX];
};

enum class ControlKind : uint8_t {
    Start,
    Stop,
};

struct ControlEvent {
    ControlKind kind;
    uint32_t captured_ms;
};

using StreamSchema = Air10Stream::Schema;
using DecodedFrame = Air10Stream::Frame;
using Air10Stream::schema_has_field;
using Air10Stream::decoded_value;
using Air10Stream::decoded_value32;

struct TimedFrame {
    uint32_t received_ms;
    DecodedFrame frame;
};

struct PressureSample {
    uint32_t sample_ms;
    int16_t value;
};

struct OutputFile {
    int fd = -1;
    uint8_t *fixed;
    const Air10Edf::Schema *schema;
    uint32_t records;
    uint32_t rest_crc;
    bool created;
    bool failed;
    bool open;
};

struct Accumulator {
    OutputFile output;
    int16_t *samples;
    size_t sample_count;
    uint32_t current_record;
    bool initialized;
};

struct WaveClock {
    bool initialized;
    uint8_t last_sequence;
    uint32_t relative_ms;
    uint32_t pending_mkp_ms;

    int32_t residual_sum;
    int16_t residual_ms;
    uint8_t frames;
    bool warned;

    // Two consecutive seconds displaced by at least half a frame. A
    // persistent UART delay can look like a missed capture, so report
    // the offset without inserting or deleting samples.
    bool check_drift(int32_t residual) {
        residual_sum += residual;
        if (++frames != 25) return false;
        const int16_t previous = residual_ms;
        residual_ms = residual_sum / frames;
        residual_sum = frames = 0;
        const bool shifted = (previous >= 20 && residual_ms >= 20) ||
                             (previous <= -20 && residual_ms <= -20);
        if (warned || !shifted) return false;
        warned = true;
        return true;
    }
};

static Status status = {true};
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;

static QueueHandle_t raw_queue = nullptr;
static QueueHandle_t control_queue = nullptr;
static StaticQueue_t raw_queue_state;
static uint8_t *raw_queue_storage = nullptr;
static uint16_t raw_queue_capacity = 0;
static TaskHandle_t recorder_task_handle = nullptr;
static TaskHandle_t metadata_task_handle = nullptr;
static std::atomic<bool> metadata_enabled{false};
static uart_frame_listener_t frame_listener = -1;
static volatile bool capture_active = false;
static volatile bool therapy_start_pending = false;
static volatile bool therapy_wanted = false;
static uint32_t therapy_on_capture_ms = 0;
static uint32_t recording_therapy_on_ms = 0;
static ControlEvent latest_stop = {};
static uint32_t next_start_ms = 0;
static uint32_t next_recording_state_ms = 0;
static std::atomic<bool> storage_ready{false};
static bool journals_deferred = false;
static uint32_t journal_retry_ms = 0, journal_retry_at = 0;
static uint32_t next_storage_ms = 0;

static fs::FS *storage = nullptr;
static bool recording_storage_owned = false;
static uint32_t next_pending_ms = 0;
static uint32_t pending_retry_delay_ms = 0;
static uint32_t pending_retry_device = 0, pending_retry_files = 0, pending_retry_clock = 0;
static bool pending_scanned = false;
static bool clock_write_active = false;
static uint32_t clock_write_generation = 0;
static bool routine_processing = false;
static bool post_processing_yielded = false;
static const char *pending_scan_error = nullptr;
static uint32_t synced_device_generation = 0;
static uint32_t synced_str_generation = 0;
static uint32_t synced_files_revision = 0;
static uint16_t synced_saved_day = 0;
static bool have_synced_generation = false;
static char pending_cursor[16] = {};
static StreamSchema stream_schemas[STREAM_COUNT];
static LiveStream::internal_handle_t stream_leases[STREAM_COUNT];
static constexpr char wave_tag[] = "TCE";

static Accumulator brp;
static Accumulator pld;
static Accumulator sad;
static Air10Edf::SignalSpec pld_signals[Air10Edf::PLD_MAX_SIGNALS];
static Air10Edf::Schema pld_layout;
static OutputFile eve;
static OutputFile csl;
static uint8_t *header_buffer = nullptr;
static size_t header_capacity = 0;

static uint32_t segment_duration_ms = 0;
// Recorder task only. The session still owns the UART leases and SD reservation.
static bool waiting_for_day = false;
static Air10Clock::Anchor session_clock;
static WiFiSetup::WallTime session_esp_start{};
static Air10Clock::PhaseAnchor session_phase;
static uint16_t session_native_day = 0;
static char recording_id[81] = {};
static char start_date[9] = {};
static char start_time[9] = {};
static char session_directory[40] = {};
static AirSenseState::Identity recording_identity;
static uint32_t identification_revision = UINT32_MAX;
static bool identification_verified = false;
static uint32_t identification_device = 0;
static uint64_t identification_epoch = 0;
static uint32_t identification_mount = 0, identification_files = 0;
static uint32_t identification_crc = 0;

static WaveClock wave_clock = {};
static SampleClock sample_clock;
static SampleClock::Probe latest_stk;
static TimedFrame pbt_samples[PBT_SAMPLE_COUNT];
static uint8_t pbt_sample_count = 0;
static uint8_t pbt_next_sample = 0;
static TimedFrame brh_samples[BRH_SAMPLE_COUNT];
static uint8_t brh_sample_count = 0;
static uint8_t brh_next_sample = 0;
static PressureSample *mkp_history = nullptr;
static uint16_t mkp_count = 0, mkp_next = 0;
static constexpr struct {
    const char *label;
    const char *tag;
    bool pbt = false;
} pld_sources[] = {
    {"Press.2s", "MKI"},
    {"EprPress.2s", "MKE"},  {"Leak.2s", "LKF", true},
    {"RespRate.2s", "RRR", true}, {"TidVol.2s", "TDD"},
    {"IERatio.2s", "IER"},  {"B5ITime.2s", "IN5"},
    {"B5ETime.2s", "EX5"},  {"MinVent.2s", "MV5", true},
    {"TgtVent.2s", "TGT", true},
    {"AlvMinVent.2s", "AAV", true},
    {"Snore.2s", "SNI"},    {"FlowLim.2s", "FFL"},
    {"CLRatio.2s", "RCR"},
    {"TRRatio.2s", "RTR"},
};

struct PldRow {
    uint16_t slot;
    int16_t values[sizeof(pld_sources) / sizeof(pld_sources[0])];
};
static_assert(sizeof(PldRow) <= RAW_PAYLOAD_MAX, "PLD result fits the recorder queue");

// The recorder sets a new axis before starting acquisition for each segment.
static uint32_t pld_origin, pld_duration;
static bool pld_running, pld_has_pbt;
static TaskHandle_t pld_task_handle;
static StaticSemaphore_t pld_done_storage;
static SemaphoreHandle_t pld_done;
static portMUX_TYPE pbt_mux = portMUX_INITIALIZER_UNLOCKED;
static RawFrame pbt_input[PBT_SAMPLE_COUNT];
static uint32_t pbt_written, pbt_consumed;
static uint32_t last_pld_slot = UINT32_MAX;
static uint32_t last_oxi_slot = UINT32_MAX;

static void status_error(const char *message, const char *file = nullptr) {
    portENTER_CRITICAL(&status_mux);
    status.write_errors++;
    strncpy(status.last_error, message ? message : "error",
            sizeof(status.last_error) - 1);
    status.last_error[sizeof(status.last_error) - 1] = 0;
    portEXIT_CRITICAL(&status_mux);
    Log::logf(CAT_EDF, LOG_ERROR, "%s%s%s\n",
              file ? file : "", file ? ": " : "", message ? message : "error");
}

static bool post_error_active = false;

static void post_error(const char *message) {
    portENTER_CRITICAL(&status_mux);
    bool changed = !post_error_active || strcmp(status.last_error, message ? message : "post-processing error") != 0;
    post_error_active = true;
    status.post_errors++;
    strncpy(status.last_error, message ? message : "post-processing error",
            sizeof(status.last_error) - 1);
    status.last_error[sizeof(status.last_error) - 1] = 0;
    portEXIT_CRITICAL(&status_mux);
    Log::logf(CAT_EDF, changed ? LOG_ERROR : LOG_DEBUG, "%s\n",
              message ? message : "post-processing error");
}

static bool routine_str_paused() {
    const auto inputs = TaskCoordination::runtime.snapshot();
    const auto now = millis();
    const auto tasks = inputs.at(now).tasks;
    return tasks.clock_wait_ms(now) || tasks.maintenance_paused() ||
        Air10Clock::background_work_pending() || Air10Stream::requested_pending();
}

static bool post_processing_cancelled() {
    const bool cancelled = !SdStorage::local_access_allowed() || !AirSenseState::device_standby() ||
           (routine_processing && routine_str_paused()) ||
           __atomic_load_n(&therapy_start_pending, __ATOMIC_ACQUIRE) ||
           __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE);
    post_processing_yielded |= cancelled;
    return cancelled;
}

static bool parse_hex_value(const char *text, size_t width, uint32_t &value) {
    return aircannect::parse_hex(text, width, value);
}

static bool parse_decimal_field(const uint8_t *text, size_t width,
                                uint32_t &value) {
    value = 0;
    bool found_digit = false;
    for (size_t i = 0; i < width; i++) {
        if (text[i] == ' ') continue;
        if (text[i] < '0' || text[i] > '9') return false;
        const uint32_t digit = text[i] - '0';
        if (value > (UINT32_MAX - digit) / 10) return false;
        value = value * 10 + digit;
        found_digit = true;
    }
    return found_digit;
}

static bool has_suffix(const char *text, const char *suffix) {
    if (!text || !suffix) return false;
    const size_t text_len = strlen(text);
    const size_t suffix_len = strlen(suffix);
    return text_len >= suffix_len &&
           strcmp(text + text_len - suffix_len, suffix) == 0;
}

// Only the recorder writes these slots, while it owns the card. Keep the
// previous slot intact until the newer state has reached the medium.
struct SegmentState {
    uint64_t epoch;
    uint32_t format, sequence;
    char day[9], prefix[16];
    uint8_t audit, reserved[2];
    uint32_t checksum;
};
static_assert(offsetof(SegmentState, checksum) == 44);
// Stored after the open marker, one slot per EDF. Never infer an old
// recording's signal layout from the firmware currently running.
struct SegmentTemplate {
    uint32_t sequence, index, header_size, record_size;
    uint8_t sector[512];
    uint32_t checksum;
};
static SegmentState segment_state{};
static const char *const segment_states[] = {
    "/airbridge/recorder.0", "/airbridge/recorder.1",
};

static int open_segment_file(const char *path, int flags);
static bool write_synced(int fd, const uint8_t *bytes, size_t size);

static bool segment_name_valid(const SegmentState &s) {
    if (!s.prefix[0]) return !s.day[0];
    if (s.prefix[15] || s.day[8] || s.prefix[8] != '_') return false;
    for (size_t i = 0; i < 15; ++i) {
        if (i < 8 && (s.day[i] < '0' || s.day[i] > '9')) return false;
        if (i != 8 && (s.prefix[i] < '0' || s.prefix[i] > '9')) return false;
    }
    return true;
}

static bool load_segment_state(uint64_t epoch) {
    segment_state = {};
    segment_state.epoch = epoch;
    segment_state.audit = 1;
    bool found = false;
    for (const char *path : segment_states) {
        int fd = open_segment_file(path, O_RDONLY);
        if (fd < 0) {
            if (errno != ENOENT) return false;
            continue;
        }
        SegmentState s{};
        const ssize_t n = ::read(fd, &s, sizeof(s));
        ::close(fd);
        if (n < 0) return false;
        if (n != sizeof(s) || s.format != 2 ||
            s.checksum != crc32_ieee(reinterpret_cast<const uint8_t *>(&s),
                                     offsetof(SegmentState, checksum)) ||
            !segment_name_valid(s)) continue;
        if (!found || int32_t(s.sequence - segment_state.sequence) > 0) segment_state = s;
        found = true;
    }
    // Removal or REINDEX invalidates the scan, not the interrupted recording
    // described by the marker and templates on the card we just mounted.
    if (segment_state.epoch != epoch) {
        segment_state.audit = 1;
        segment_state.epoch = epoch;
    }
    return true;
}

static bool save_segment_state(const char *day, const char *prefix, bool audit) {
    SegmentState s{};
    s.epoch = segment_state.epoch;
    s.sequence = segment_state.sequence + 1;
    s.format = 2;
    s.audit = audit;
    snprintf(s.day, sizeof(s.day), "%s", day);
    snprintf(s.prefix, sizeof(s.prefix), "%s", prefix);
    const auto *bytes = reinterpret_cast<const uint8_t *>(&s);
    s.checksum = crc32_ieee(bytes, offsetof(SegmentState, checksum));
    int fd = open_segment_file(segment_states[s.sequence & 1], O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) return false;
    const bool saved = write_synced(fd, bytes, sizeof(s));
    if (::close(fd) != 0 || !saved) return false;
    segment_state = s;
    SdStorage::recorder_usb_ready(s.prefix[0] ? 0 : s.epoch);
    return true;
}

static bool command_value(const char *command, char *out, size_t capacity,
                          uint16_t timeout_ms = POLL_TIMEOUT_MS) {
    if (!command || !out || capacity < 2) return false;
    char response[160] = {};
    uint16_t response_len = sizeof(response);
    if (!Arbiter::send_cmd(command, CMD_SRC_INTERNAL, CMD_PRIO_LOW,
                           response, &response_len, timeout_ms)) {
        return false;
    }
    const char *value = qframe_response_value(response);
    if (!value) return false;
    strncpy(out, value, capacity - 1);
    out[capacity - 1] = 0;
    return true;
}

static bool read_stored_value(const char *tag, uint16_t epoch_day,
                              Air10Stored::Value &value,
                              uint8_t attempts = STORED_TRANSFER_ATTEMPTS) {
    for (uint8_t attempt = 0; attempt < attempts; attempt++) {
        if (post_processing_cancelled()) return false;
        auto result = Air10Stored::read(tag, epoch_day, value, STORED_TIMEOUT_MS, true);
        if (result != Air10Stored::ReadResult::Failed) return true;
        if (attempt + 1 < attempts) {
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "STR retry %s day=%04X attempt=%u/%u\n",
                      tag, epoch_day, attempt + 2, attempts);
        }
    }
    return false;
}

static bool read_numeric_variable(const char *name, int16_t &value,
                                  uint32_t slot, uint32_t target_ms,
                                  uint8_t &queries) {
    const int32_t offset = static_cast<int32_t>(millis() - target_ms);
    Arbiter::VarReadTrace trace;
    trace.outcome = "skipped";
    if (offset < PLD_SAMPLE_WINDOW_MS) {
        uint32_t parsed = 0;
        queries++;
        const uint16_t remaining_ms = PLD_SAMPLE_WINDOW_MS - offset;
        const auto result = Arbiter::read_var_hex(name, CMD_SRC_INTERNAL, CMD_PRIO_LOW,
                                                  parsed, POLL_TIMEOUT_MS, &trace, remaining_ms);
        if (result == Arbiter::VarResult::Ok) {
            const int32_t tx = int32_t(trace.sent_ms - target_ms);
            const int32_t rx = int32_t(trace.received_ms - target_ms);
            if (parsed > INT16_MAX) trace.outcome = "out_of_range";
            else if (tx < -int32_t(PLD_SAMPLE_WINDOW_MS) || rx > PLD_SAMPLE_WINDOW_MS)
                trace.outcome = "outside_window";
            else {
                value = static_cast<int16_t>(parsed);
                return true;
            }
        }
    }

    Log::logf(CAT_EDF, LOG_WARN,
              "PLD #%s result=%s queue=%lums sent=%u wait=%lums t=%lu slot=%lu left=%ldms\n",
              name, trace.outcome, (unsigned long)trace.queue_ms, unsigned(trace.sent),
              (unsigned long)trace.wait_ms, millis(), (unsigned long)slot,
              (long)PLD_SAMPLE_WINDOW_MS - offset);
    return false;
}

static bool read_u32_variable(const char *name, uint32_t &value) {
    return Arbiter::read_var_hex(name, CMD_SRC_INTERNAL, CMD_PRIO_LOW,
                                 value, POLL_TIMEOUT_MS) == Arbiter::VarResult::Ok;
}

static StreamSchema *find_schema(const char *tag) {
    for (StreamSchema &schema : stream_schemas) {
        if (schema.field_count && memcmp(schema.tag, tag, 3) == 0)
            return &schema;
    }
    return nullptr;
}

static void epoch_day_to_civil(uint16_t epoch_day, int &year,
                               unsigned &month, unsigned &day) {
    int z = static_cast<int>(epoch_day) + 719468;
    const int era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned day_of_era = static_cast<unsigned>(z - era * 146097);
    const unsigned year_of_era =
        (day_of_era - day_of_era / 1460 + day_of_era / 36524 -
         day_of_era / 146096) / 365;
    year = static_cast<int>(year_of_era) + era * 400;
    const unsigned day_of_year =
        day_of_era - (365 * year_of_era + year_of_era / 4 -
                      year_of_era / 100);
    const unsigned month_prime = (5 * day_of_year + 2) / 153;
    day = day_of_year - (153 * month_prime + 2) / 5 + 1;
    month = month_prime + (month_prime < 10 ? 3 : -9);
    year += month <= 2;
}

static bool publish_single_file(const char *partial_path,
                                const char *final_path,
                                const char *backup_path) {
    if (storage->exists(backup_path) && !SdStorage::remove_file(backup_path))
        return false;

    const bool had_final = storage->exists(final_path);
    if (had_final && !storage->rename(final_path, backup_path)) return false;
    const bool published = storage->rename(partial_path, final_path);
    if (!published && had_final) (void)storage->rename(backup_path, final_path);
    // Invalidate at the filesystem operation, even if rollback or later catalog
    // publication fails. Pending journal replacements do not change root STR.
    if ((published || had_final) && !strcmp(final_path, "/STR.edf"))
        SdStorage::notify_str_changed();
    if (!published) return false;
    if (had_final && !SdStorage::remove_file(backup_path)) {
        Log::logf(CAT_EDF, LOG_WARN,
                  "could not remove metadata backup %s\n", backup_path);
    }
    return true;
}

static void pending_path(const char *prefix, char *path, size_t size) {
    snprintf(path, size, "/airbridge/pending/%s.str", prefix);
}

enum class PendingRead { Ready, Missing, Invalid, Unavailable };

static PendingRead read_legacy_pending(const char *path, EdfPending::Record &record) {
    errno = 0;
    fs::File file = storage->open(path, FILE_READ);
    if (!file) return errno == ENOENT ? PendingRead::Missing : PendingRead::Unavailable;
    if (file.isDirectory()) return PendingRead::Invalid;
    uint8_t bytes[EdfPending::WIRE_SIZE];
    const size_t size = file.size();
    if (size != EdfPending::V3_SIZE && size != sizeof(bytes)) return PendingRead::Invalid;
    if (file.read(bytes, size) != size) return PendingRead::Unavailable;
    return EdfPending::decode(bytes, size, record)
        ? PendingRead::Ready : PendingRead::Invalid;
}

static PendingRead read_pending(const char *path, EdfPending::Record &record) {
    const char *name = strrchr(path, '/');
    char prefix[16];
    if (!name || strlen(++name) < 15) return PendingRead::Invalid;
    memcpy(prefix, name, 15); prefix[15] = 0;
    const auto result = EdfPending::Store::read(*storage, prefix, record);
    if (result == StorageMonths::State::Ready) return PendingRead::Ready;
    if (result == StorageMonths::State::Invalid) return PendingRead::Invalid;
    if (result == StorageMonths::State::Failed) return PendingRead::Unavailable;
    StorageMonths::Owned<EdfPending::Store::Table> work;
    if (!work.value) return PendingRead::Unavailable;
    if (EdfPending::Store::imported(*storage, *work.value)) return PendingRead::Missing;
    return read_legacy_pending(path, record);
}

static bool write_pending(const EdfPending::Record &record) {
    return EdfPending::Store::write(*storage, record);
}

static bool reject_pending(const char *path) {
    const char *name = strrchr(path, '/');
    if (!name || strlen(name + 1) < 15 || !EdfPending::Store::import(*storage)) return false;
    char prefix[16]; memcpy(prefix, name + 1, 15); prefix[15] = 0;
    EdfPending::Record record;
    const auto stored = EdfPending::Store::read(*storage, prefix, record);
    if (stored == StorageMonths::State::Missing) return true; // Import quarantined it already.
    if (stored == StorageMonths::State::Failed) return false;
    return EdfPending::Store::reject(*storage, prefix);
}

static bool save_pending(const AirSenseState::Identity &identity,
                          const char *prefix = nullptr, const char *day = nullptr) {
    EdfPending::Record pending;
    if (!prefix) pending.esp_start = session_esp_start;
    pending.native_day = session_native_day;
    pending.mid = identity.mid; pending.vid = identity.vid;
    memcpy(pending.srn, identity.srn, sizeof(pending.srn));
    memcpy(pending.prefix, prefix ? prefix : status.file_prefix, sizeof(pending.prefix));
    memcpy(pending.day, day ? day : status.therapy_day, sizeof(pending.day));
    if (!write_pending(pending)) {
        post_error("STR pending journal write failed");
        return false;
    }
    EdfCatalog::Sources::pending_str_added(pending.native_day, !status.pending_str);
    portENTER_CRITICAL(&status_mux);
    status.pending_str++;
    portEXIT_CRITICAL(&status_mux);
    return true;
}

static bool recover_pending() {
    {
        StorageMonths::Owned<EdfPending::Store::Table> work;
        if (!work.value) return false;
        if (EdfPending::Store::imported(*storage, *work.value)) return true;
    }
    return EdfPending::Store::import(*storage);
}

// Every mount and every external edit of the pair advances this revision.
// Only the recorder publishes it, while it has access to the card.
static void publish_identification(bool ready) {
    const auto revision = SdStorage::files_revision(SdStorage::FileScope::Identification);
    portENTER_CRITICAL(&status_mux);
    const bool changed = identification_revision != revision || status.identification_ready != ready;
    identification_revision = revision;
    status.identification_ready = ready;
    portEXIT_CRITICAL(&status_mux);
    if (changed) ExportSync::request_backlog_refresh();
}

static void recover_identification_files() {
    constexpr const char *TARGET = "/Identification.tgt";
    constexpr const char *CRC = "/Identification.crc";
    constexpr const char *TARGET_PART = "/Identification.tgt.part";
    constexpr const char *CRC_PART = "/Identification.crc.part";
    constexpr const char *TARGET_BAK = "/Identification.tgt.bak";
    constexpr const char *CRC_BAK = "/Identification.crc.bak";

    const bool target = storage->exists(TARGET);
    const bool crc = storage->exists(CRC);
    const bool backup_target = storage->exists(TARGET_BAK);
    const bool backup_crc = storage->exists(CRC_BAK);
    bool recovered = true;
    if (backup_target && !(target && crc)) {
        // The backup can itself be an imported target without a sidecar.
        // Before the second backup rename, the old CRC still has its final name.
        if ((target && !SdStorage::remove_file(TARGET)) ||
            (backup_crc && crc && !SdStorage::remove_file(CRC)) ||
            (backup_crc && !storage->rename(CRC_BAK, CRC)) ||
            !storage->rename(TARGET_BAK, TARGET)) {
            status_error("Identification recovery failed");
            recovered = false;
        }
    } else {
        if (backup_target) SdStorage::remove_file(TARGET_BAK);
        if (backup_crc) SdStorage::remove_file(CRC_BAK);
        if (!target && crc) SdStorage::remove_file(CRC);
    }
    if (recovered) {
        if (storage->exists(TARGET_PART)) SdStorage::remove_file(TARGET_PART);
        if (storage->exists(CRC_PART)) SdStorage::remove_file(CRC_PART);
    }

    identification_verified = false;
    publish_identification(recovered && storage->exists(TARGET));
}

static void recover_str_file() {
    constexpr const char *FINAL = "/STR.edf";
    constexpr const char *PART = "/STR.edf.part";
    constexpr const char *BACKUP = "/STR.edf.bak";

    if (!storage->exists(FINAL) && storage->exists(BACKUP)) {
        if (!storage->rename(BACKUP, FINAL))
            status_error("STR recovery failed");
        else
            SdStorage::notify_str_changed();
    } else if (storage->exists(FINAL) && storage->exists(BACKUP)) {
        SdStorage::remove_file(BACKUP);
    }
    if (storage->exists(PART)) SdStorage::remove_file(PART);

    uint32_t records = 0;
    fs::File file = storage->open(FINAL, FILE_READ);
    uint8_t fixed[256];
    if (file && file.read(fixed, sizeof(fixed)) == sizeof(fixed)) {
        (void)parse_decimal_field(fixed + 236, 8, records);
    }
    if (file) file.close();
    portENTER_CRITICAL(&status_mux);
    status.str_records = records;
    portEXIT_CRITICAL(&status_mux);
}

static bool publish_identification_pair() {
    constexpr const char *TARGET = "/Identification.tgt";
    constexpr const char *CRC = "/Identification.crc";
    constexpr const char *TARGET_PART = "/Identification.tgt.part";
    constexpr const char *CRC_PART = "/Identification.crc.part";
    constexpr const char *TARGET_BAK = "/Identification.tgt.bak";
    constexpr const char *CRC_BAK = "/Identification.crc.bak";

    const bool had_target = storage->exists(TARGET);
    const bool had_crc = storage->exists(CRC);
    if (!SdStorage::remove_file(TARGET_BAK) || !SdStorage::remove_file(CRC_BAK)) return false;
    if (had_target && !storage->rename(TARGET, TARGET_BAK)) return false;
    if ((had_crc && !storage->rename(CRC, CRC_BAK)) ||
        !storage->rename(TARGET_PART, TARGET) || !storage->rename(CRC_PART, CRC)) {
        recover_identification_files();
        return false;
    }
    if (had_target) SdStorage::remove_file(TARGET_BAK);
    if (had_crc) SdStorage::remove_file(CRC_BAK);
    return true;
}

static bool collect_identification(const AirSenseState::Identity &identity,
                                   uint8_t *&content, size_t &content_len) {
    static const char *const tags[] = {
        "IMF", "VIR", "RIR", "PVR", "PVD", "CID", "RID", "VID",
        "SRN", "SID", "PNA", "PCD", "PCB", "MID", "FGT", "BID",
    };
    if (!identity.valid || !identity.pna[0]) return false;
    content = static_cast<uint8_t *>(
        aircannect::Memory::alloc_large(IDENTIFICATION_BUFFER_SIZE));
    if (!content) {
        post_error("Identification buffer allocation failed");
        return false;
    }

    content_len = 0;
    bool built = true;
    bool cancelled = false;
    const char *failed_tag = "";
    Arbiter::VarReadTrace trace;
    for (const char *tag : tags) {
        failed_tag = tag;
        trace = {};
        if (post_processing_cancelled()) {
            cancelled = true;
            built = false;
            break;
        }
        char response[128] = {};
        const char *value = nullptr;
        if (!strcmp(tag, "SRN")) value = identity.srn;
        else if (!strcmp(tag, "MID")) value = identity.mid_text;
        else if (!strcmp(tag, "VID")) value = identity.vid_text;
        else if (!strcmp(tag, "PNA")) value = identity.pna;
        else {
            value = response;
            if (Arbiter::read_var(tag, CMD_SRC_INTERNAL, CMD_PRIO_LOW,
                                  response, sizeof(response), 1000, &trace) !=
                Arbiter::VarResult::Ok) {
                built = false;
                break;
            }
        }
        if (strchr(value, '\r') || strchr(value, '\n')) {
            trace.outcome = "invalid_text";
            built = false;
            break;
        }
        const int line_len = snprintf(
            reinterpret_cast<char *>(content + content_len),
            IDENTIFICATION_BUFFER_SIZE - content_len,
            "\r\n#%s %s\n", tag, value);
        if (line_len <= 0 ||
            static_cast<size_t>(line_len) >=
                IDENTIFICATION_BUFFER_SIZE - content_len) {
            trace.outcome = "buffer_full";
            built = false;
            break;
        }
        content_len += static_cast<size_t>(line_len);
    }
    if (!built) {
        if (!cancelled) {
            char error[160];
            snprintf(error, sizeof(error),
                     "Identification #%s result=%s queue=%lums sent=%u wait=%lums",
                     failed_tag, trace.outcome, (unsigned long)trace.queue_ms,
                     unsigned(trace.sent), (unsigned long)trace.wait_ms);
            post_error(error);
        }
        return false;
    }
    return !post_processing_cancelled();
}

static bool write_identification(const uint8_t *content, size_t content_len) {
    const uint32_t crc = crc32_ieee(content, content_len);
    bool unchanged = false;
    fs::File old_crc = storage->open("/Identification.crc", FILE_READ);
    fs::File old_target = storage->open("/Identification.tgt", FILE_READ);
    uint8_t old_crc_value[4];
    if (old_crc && old_target && old_target.size() == content_len &&
        old_crc.read(old_crc_value, sizeof(old_crc_value)) ==
            sizeof(old_crc_value)) {
        unchanged = SdStorage::get_le32(old_crc_value) == crc;
    }
    if (old_crc) old_crc.close();
    if (old_target) old_target.close();
    if (unchanged) {
        publish_identification(true);
        return true;
    }

    if (!SdStorage::remove_file("/Identification.tgt.part") ||
        !SdStorage::remove_file("/Identification.crc.part")) return false;
    fs::File target = storage->open("/Identification.tgt.part", FILE_WRITE);
    fs::File crc_file = storage->open("/Identification.crc.part", FILE_WRITE);
    uint8_t crc_bytes[4];
    SdStorage::put_le32(crc_bytes, crc);
    const bool written = target && crc_file &&
                         SdStorage::write_exact(target, content, content_len) &&
                         SdStorage::write_exact(crc_file, crc_bytes, sizeof(crc_bytes));
    if (target) {
        target.flush();
        target.close();
    }
    if (crc_file) {
        crc_file.flush();
        crc_file.close();
    }
    if (!written || !publish_identification_pair()) {
        SdStorage::remove_file("/Identification.tgt.part");
        SdStorage::remove_file("/Identification.crc.part");
        post_error("Identification publish failed");
        return false;
    }

    SdStorage::notify_files_changed("/Identification.tgt");
    publish_identification(true);
    return true;
}

struct StrReadCursor {
    Air10Stored::Value date = {}, mask_events = {}, duration = {};
    bool date_read = false, mask_events_read = false, duration_read = false;
    bool compared = false, unchanged = false;
    int16_t *samples = nullptr;
    size_t offset = 0;
    uint8_t signal = 0;
};

struct StrReadTrace {
    const char *result = "identity_failed";
    uint32_t started_ms = 0, checked_ms = 0;
    uint32_t generation = 0;
    uint16_t probes = 0;
    bool generation_read = false;
    // A committed change survives a yield before journal cleanup.
    bool ready_changed = false;
    bool content_changed = false, file_changed = false;

    bool changed() const {
        return ready_changed || content_changed || file_changed;
    }

    bool check_generation(uint32_t expected, bool required) {
        generation_read = read_u32_variable("ZEN", generation);
        if (!generation_read) {
            // A missed intermediate probe leaves the final check mandatory.
            if (required) result = "ZEN_read_failed";
            return !required;
        }
        if (generation == expected) return true;
        result = "ZEN_changed";
        return false;
    }
};

static bool fetch_str_record(uint8_t *record, size_t capacity, StrReadCursor &cursor,
                             StrReadTrace &trace, uint32_t generation,
                             const Air10Stored::Value *date = nullptr,
                             const Air10Stored::Value *mask_events = nullptr) {
    const Air10Edf::Schema &schema = Air10Edf::str_schema();
    const size_t sample_count = Air10Edf::numeric_sample_count(schema);
    auto &samples = cursor.samples;
    if (!samples) {
        samples = static_cast<int16_t *>(aircannect::Memory::alloc_large(sample_count * sizeof(int16_t)));
        if (samples) memset(samples, 0xFF, sample_count * sizeof(int16_t));
    }
    if (!samples) {
        post_error("STR sample allocation failed");
        return false;
    }
    auto &therapy_duration = cursor.duration;
    if (!cursor.duration_read)
        cursor.duration_read = read_stored_value("THD", session_native_day, therapy_duration);
    if (!cursor.duration_read ||
        !therapy_duration.present || therapy_duration.sample_count != 1) {
        cursor.duration_read = false;
        if (!post_processing_yielded && !post_processing_cancelled()) post_error("STR duration unavailable");
        return false;
    }

    auto &offset = cursor.offset;
    bool complete = true;
    const char *failed_tag = "";
    const char *failure = "render failed";
    for (auto &signal = cursor.signal; signal + 1 < schema.signal_count; signal++) {
        if (post_processing_cancelled()) return false;
        if (millis() - trace.checked_ms >= 1000) {
            ++trace.probes;
            if (!trace.check_generation(generation, false)) return false;
            trace.checked_ms = millis();
        }
        const char *tag = Air10Edf::str_signal_tag(signal);
        failed_tag = tag;
        Air10Stored::Value value = {};
        if (strcmp(tag, "THD") == 0) {
            value = therapy_duration;
        } else if (date && !strcmp(tag, "LSD")) {
            value = *date;
        } else if (mask_events && !strcmp(tag, "MSE")) {
            value = *mask_events;
        } else if (!read_stored_value(tag, session_native_day, value)) {
            if (post_processing_yielded) return false;
            failure = "read failed";
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "STR read failed for %s day=%04X\n",
                      tag, session_native_day);
            complete = false;
            break;
        }
        const uint16_t expected = schema.signals[signal].samples_per_record;
        if (offset + expected > sample_count) {
            failure = "schema exceeds record";
            complete = false;
            break;
        }
        if (!value.present) {
            if (strcmp(tag, "LSD") == 0 || strcmp(tag, "THD") == 0) {
                failure = "required value missing";
                Log::logf(CAT_EDF, LOG_DEBUG,
                          "required STR value missing for %s day=%04X\n",
                          tag, session_native_day);
                complete = false;
                break;
            }
            offset += expected;
            continue;
        }
        if (value.sample_count != expected) {
            failure = "unexpected sample count";
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "STR value invalid for %s day=%04X count=%u\n",
                      tag, session_native_day, value.sample_count);
            complete = false;
            break;
        }
        if (strcmp(tag, "LSD") == 0 &&
            static_cast<uint16_t>(value.samples[0]) != session_native_day) {
            failure = "date mismatch";
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "STR date mismatch wanted=%04X got=%04X\n",
                      session_native_day,
                      static_cast<uint16_t>(value.samples[0]));
            complete = false;
            break;
        }
        memcpy(samples + offset, value.samples,
               expected * sizeof(int16_t));
        offset += expected;
    }

    size_t written = 0;
    const bool rendered = complete && offset == sample_count &&
        Air10Edf::render_numeric_record(schema, samples, sample_count,
                                        record, capacity, written) &&
        written == Air10Edf::record_size(schema);
    if (!rendered && !post_processing_cancelled() && !post_processing_yielded) {
        char error[96];
        snprintf(error, sizeof(error), "STR day=%04X tag=%s: %s",
                 session_native_day, failed_tag, failure);
        post_error(error);
    }
    return rendered;
}

static bool render_str_header(uint16_t first_day, uint32_t records,
                              uint8_t *header, size_t capacity,
                              const AirSenseState::Identity &identity) {
    int year = 0;
    unsigned month = 0;
    unsigned day = 0;
    epoch_day_to_civil(first_day, year, month, day);
    if (month < 1 || month > 12) return false;

    char str_recording[81];
    char str_date[9];
    snprintf(str_recording, sizeof(str_recording),
             "Startdate %02u-%s-%04d X X X SRN=%s  MID=%u  VID=%u",
             day, MONTH_NAMES[month - 1], year, identity.srn,
             identity.mid, identity.vid);
    snprintf(str_date, sizeof(str_date), "%02u.%02u.%02u",
             day, month, year % 100);
    Air10Edf::HeaderInfo info = {
        str_recording,
        str_date,
        "12.00.00",
        records,
    };
    size_t written = 0;
    return Air10Edf::render_header(Air10Edf::str_schema(), info,
                                   header, capacity, written) &&
           written == Air10Edf::header_size(Air10Edf::str_schema());
}

static bool valid_str_record(const uint8_t *record, size_t size) {
    return record && size >= 4 &&
           SdStorage::get_le16(record + size - 2) == crc16_ccitt(record, size - 2);
}

static bool valid_str_record(const uint8_t *record, size_t size,
                             uint16_t expected_day) {
    return record && SdStorage::get_le16(record) == expected_day &&
           valid_str_record(record, size);
}

static bool parse_edf_start_day(const uint8_t *text, uint16_t &epoch_day) {
    if (!text || text[2] != '.' || text[5] != '.') return false;
    const uint8_t digit_offsets[] = {0, 1, 3, 4, 6, 7};
    for (uint8_t offset : digit_offsets)
        if (text[offset] < '0' || text[offset] > '9') return false;

    const unsigned day = (text[0] - '0') * 10 + text[1] - '0';
    const unsigned month = (text[3] - '0') * 10 + text[4] - '0';
    const unsigned short_year = (text[6] - '0') * 10 + text[7] - '0';
    const int year = short_year >= 85 ? 1900 + short_year
                                      : 2000 + short_year;
    const int32_t parsed = Air10Clock::civil_epoch_day(year, month, day);
    int check_year = 0;
    unsigned check_month = 0;
    unsigned check_day = 0;
    if (month < 1 || month > 12 || day < 1 || day > 31 || parsed < 0 ||
        parsed >= UINT16_MAX) {
        return false;
    }
    epoch_day_to_civil(parsed, check_year, check_month, check_day);
    if (check_year != year || check_month != month || check_day != day)
        return false;
    epoch_day = static_cast<uint16_t>(parsed);
    return true;
}

static bool parse_therapy_day(const char *text, uint16_t &epoch_day) {
    if (!text || strlen(text) != 8) return false;
    for (size_t i = 0; i < 8; i++)
        if (text[i] < '0' || text[i] > '9') return false;
    const int year = (text[0] - '0') * 1000 + (text[1] - '0') * 100 +
                     (text[2] - '0') * 10 + text[3] - '0';
    const unsigned month = (text[4] - '0') * 10 + text[5] - '0';
    const unsigned day = (text[6] - '0') * 10 + text[7] - '0';
    if (month < 1 || month > 12 || day < 1 || day > 31) return false;
    const int32_t parsed = Air10Clock::civil_epoch_day(year, month, day);
    if (parsed < 0 || parsed > UINT16_MAX) return false;
    epoch_day = static_cast<uint16_t>(parsed);
    return true;
}

static bool str_contains_day(const char *therapy_day) {
    uint16_t wanted_day = 0;
    if (!parse_therapy_day(therapy_day, wanted_day)) return false;

    const Air10Edf::Schema &schema = Air10Edf::str_schema();
    const size_t header_size = Air10Edf::header_size(schema);
    const size_t record_size = Air10Edf::record_size(schema);
    fs::File file = storage->open("/STR.edf", FILE_READ);
    uint8_t fixed[256];
    uint32_t stored_header_size = 0;
    uint32_t records = 0;
    uint32_t signal_count = 0;
    if (!file || file.read(fixed, sizeof(fixed)) != sizeof(fixed) ||
        !parse_decimal_field(fixed + 184, 8, stored_header_size) ||
        !parse_decimal_field(fixed + 236, 8, records) ||
        !parse_decimal_field(fixed + 252, 4, signal_count) || records == 0 ||
        stored_header_size != header_size ||
        signal_count != schema.signal_count ||
        file.size() != header_size + records * record_size) {
        if (file) file.close();
        return false;
    }

    uint8_t *record = static_cast<uint8_t *>(aircannect::Memory::alloc_large(record_size));
    bool present = false;
    if (record && file.seek(header_size) &&
        file.read(record, record_size) == record_size) {
        const uint16_t first_day = SdStorage::get_le16(record);
        const uint32_t offset = wanted_day >= first_day
            ? static_cast<uint32_t>(wanted_day - first_day) : UINT32_MAX;
        if (valid_str_record(record, record_size, first_day) &&
            offset < records &&
            file.seek(header_size + static_cast<size_t>(offset) * record_size) &&
            file.read(record, record_size) == record_size) {
            present = valid_str_record(record, record_size, wanted_day);
        }
    }
    aircannect::Memory::free(record);
    file.close();
    return present;
}

enum class LocalStrRead : uint8_t { Missing, Ready, Failed, Cancelled };

// A proof belongs to one routine pass and one mounted version of root STR.
// Keep only validated bounds; individual records are still checked on read.
struct StrValidation {
    uint64_t epoch = 0;
    uint32_t mount = 0, revision = 0, records = 0;
    uint16_t first = 0, last = 0, gap = UINT16_MAX;
    bool valid = false;

    bool current() const {
        return valid && epoch == SdStorage::card_epoch() &&
            mount == SdStorage::mount_revision() &&
            revision == SdStorage::files_revision(SdStorage::FileScope::Str);
    }
};
static StrValidation str_validation;

static uint16_t str_scalar(const uint8_t *record, const char *tag) {
    const auto &schema = Air10Edf::str_schema();
    size_t offset = 0;
    for (uint8_t i = 0; i + 1 < schema.signal_count; ++i) {
        if (!strcmp(Air10Edf::str_signal_tag(i), tag)) return SdStorage::get_le16(record + offset);
        offset += schema.signals[i].samples_per_record * 2;
    }
    return UINT16_MAX;
}

static LocalStrRead read_str_header(fs::File &file, uint8_t *header,
                                    uint8_t *work, uint32_t &records,
                                    uint16_t &first) {
    const auto &schema = Air10Edf::str_schema();
    const size_t header_size = Air10Edf::header_size(schema);
    const size_t record_size = Air10Edf::record_size(schema);
    uint8_t fixed[256];
    uint32_t bytes = 0, signals = 0;
    if (!header || !work || file.read(fixed, sizeof(fixed)) != sizeof(fixed) ||
        !parse_decimal_field(fixed + 184, 8, bytes) || bytes != header_size ||
        !parse_decimal_field(fixed + 236, 8, records) || records > Air10StrTimeline::RECORD_LIMIT ||
        !parse_decimal_field(fixed + 252, 4, signals) || signals != schema.signal_count ||
        !parse_edf_start_day(fixed + 168, first) ||
        uint32_t(first) + records > UINT16_MAX ||
        file.size() != header_size + records * record_size) return LocalStrRead::Failed;

    // Metadata belongs to this file, never to the currently connected device.
    char saved_recording[81] = {}, saved_date[9] = {};
    memcpy(saved_recording, fixed + 88, 80);
    memcpy(saved_date, fixed + 168, 8);
    const Air10Edf::HeaderInfo info = {saved_recording, saved_date, "12.00.00", records};
    size_t written = 0;
    if (!Air10Edf::render_header(schema, info, header, header_size, written) ||
        memcmp(fixed, header, sizeof(fixed)))
        return LocalStrRead::Failed;
    for (size_t offset = sizeof(fixed); offset < header_size;) {
        if (post_processing_cancelled()) return LocalStrRead::Cancelled;
        const size_t length = min(record_size, header_size - offset);
        if (file.read(work, length) != length || memcmp(work, header + offset, length))
            return LocalStrRead::Failed;
        offset += length;
    }
    return LocalStrRead::Ready;
}

// Read the persisted source, not catalog readiness: STR also has days without EDF.
// The caller owns SD. Unknown layouts and damaged records are preserved.
static LocalStrRead read_local_str(uint16_t wanted, uint8_t *record,
                                   uint16_t &last, uint16_t &gap) {
    last = 0;
    gap = UINT16_MAX;
    errno = 0;
    fs::File file = storage->open("/STR.edf", FILE_READ);
    if (!file) {
        str_validation = {};
        return errno == ENOENT ? LocalStrRead::Missing : LocalStrRead::Failed;
    }
    const auto &schema = Air10Edf::str_schema();
    const size_t header_size = Air10Edf::header_size(schema);
    const size_t record_size = Air10Edf::record_size(schema);
    if (routine_processing && str_validation.current()) {
        const auto proof = str_validation;
        last = proof.last;
        gap = proof.gap <= wanted ? proof.gap : UINT16_MAX;
        if (file.size() != header_size + proof.records * record_size) {
            str_validation = {};
            file.close();
            return LocalStrRead::Failed;
        }
        if (!record) { file.close(); return LocalStrRead::Ready; }
        if (wanted < proof.first || uint32_t(wanted - proof.first) >= proof.records) {
            file.close();
            return LocalStrRead::Missing;
        }
        const bool cancelled = post_processing_cancelled();
        const bool valid = !cancelled &&
            file.seek(header_size + uint32_t(wanted - proof.first) * record_size) &&
            file.read(record, record_size) == record_size &&
            valid_str_record(record, record_size, wanted);
        file.close();
        if (!valid) {
            str_validation = {};
            return cancelled ? LocalStrRead::Cancelled : LocalStrRead::Failed;
        }
        return str_scalar(record, "THD") != UINT16_MAX ? LocalStrRead::Ready : LocalStrRead::Missing;
    }
    str_validation = {};
    StrValidation proof;
    proof.epoch = SdStorage::card_epoch();
    proof.mount = SdStorage::mount_revision();
    proof.revision = SdStorage::files_revision(SdStorage::FileScope::Str);
    uint32_t records = 0;
    uint16_t first = 0;
    uint8_t *header = static_cast<uint8_t *>(aircannect::Memory::alloc_large(header_size));
    uint8_t *work = static_cast<uint8_t *>(aircannect::Memory::alloc_large(record_size));
    LocalStrRead result = read_str_header(file, header, work, records, first);
    bool valid = result == LocalStrRead::Ready && records;
    bool found = false;
    for (uint32_t i = 0; valid && i < records; ++i) {
        if (post_processing_cancelled()) { result = LocalStrRead::Cancelled; valid = false; break; }
        const uint16_t day = first + i;
        valid = file.read(work, record_size) == record_size && valid_str_record(work, record_size, day);
        if (!valid) break;
        const bool filled = str_scalar(work, "THD") != UINT16_MAX;
        if (filled) last = day;
        else if (proof.gap == UINT16_MAX) proof.gap = day;
        if (record && day == wanted && filled) { memcpy(record, work, record_size); found = true; }
    }
    aircannect::Memory::free(header);
    aircannect::Memory::free(work);
    file.close();
    if (!valid) return result == LocalStrRead::Cancelled ? result : LocalStrRead::Failed;
    gap = proof.gap <= wanted ? proof.gap : UINT16_MAX;
    proof.first = first;
    proof.last = last;
    proof.records = records;
    proof.valid = true;
    if (routine_processing && proof.current()) str_validation = proof;
    return !record || found ? LocalStrRead::Ready : LocalStrRead::Missing;
}

static bool set_str_record_day(uint16_t epoch_day, uint8_t *record,
                               size_t size) {
    if (!record || size < 4 || epoch_day == UINT16_MAX) return false;
    record[0] = static_cast<uint8_t>(epoch_day);
    record[1] = static_cast<uint8_t>(epoch_day >> 8);
    const uint16_t crc = crc16_ccitt(record, size - 2);
    record[size - 2] = static_cast<uint8_t>(crc);
    record[size - 1] = static_cast<uint8_t>(crc >> 8);
    return true;
}

static bool render_empty_str_record(uint16_t epoch_day, uint8_t *record,
                                    size_t size) {
    if (!record || size < 4) return false;
    memset(record, 0xFF, size);
    return set_str_record_day(epoch_day, record, size);
}

static bool update_str_file(const uint8_t *incoming_record,
                            const EdfCatalog::Entry &latest,
                            const AirSenseState::Identity &identity,
                            bool *changed = nullptr) {
    if (changed) *changed = false;
    constexpr const char *FINAL = "/STR.edf";
    constexpr const char *PART = "/STR.edf.part";
    constexpr const char *BACKUP = "/STR.edf.bak";
    const Air10Edf::Schema &schema = Air10Edf::str_schema();
    const size_t header_size = Air10Edf::header_size(schema);
    const size_t record_size = Air10Edf::record_size(schema);
    if (post_processing_cancelled()) return false;
    if (!valid_str_record(incoming_record, record_size,
                          session_native_day)) {
        post_error("incoming STR record invalid");
        return false;
    }
    uint8_t *header = static_cast<uint8_t *>(aircannect::Memory::alloc_large(header_size));
    uint8_t *work = static_cast<uint8_t *>(aircannect::Memory::alloc_large(record_size));
    if (!header || !work) {
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        post_error("STR rewrite buffer allocation failed");
        return false;
    }

    fs::File input;
    fs::File output;
    uint32_t existing_records = 0;
    bool valid = true;
    bool cancelled = false;
    bool same_record = false;
    Air10StrTimeline::Scan scan;
    if (storage->exists(FINAL)) {
        input = storage->open(FINAL, FILE_READ);
        uint16_t header_start_day = 0;
        const auto result = input ? read_str_header(input, header, work, existing_records, header_start_day)
                                  : LocalStrRead::Failed;
        cancelled = result == LocalStrRead::Cancelled;
        valid = result == LocalStrRead::Ready &&
            Air10StrTimeline::begin(header_start_day, existing_records, scan);
        for (uint32_t i = 0; valid && i < existing_records; i++) {
            if (post_processing_cancelled()) {
                valid = false;
                cancelled = true;
                break;
            }
            if (input.read(work, record_size) != record_size) {
                valid = false;
                break;
            }
            if (!valid_str_record(work, record_size) ||
                !Air10StrTimeline::scan_record(scan, i, SdStorage::get_le16(work))) {
                valid = false;
            }
            if (valid && SdStorage::get_le16(work) == session_native_day)
                same_record = memcmp(work, incoming_record, record_size) == 0;
        }
        if (!valid) {
            input.close();
            aircannect::Memory::free(header);
            aircannect::Memory::free(work);
            if (!cancelled) post_error("existing STR validation failed");
            return false;
        }
    } else if (!Air10StrTimeline::begin(session_native_day, 0, scan)) {
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        post_error("STR timeline initialization failed");
        return false;
    }

    Air10StrTimeline::Plan plan;
    if (!Air10StrTimeline::make_plan(scan, session_native_day, plan)) {
        if (input) input.close();
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        post_error("STR timeline range invalid");
        return false;
    }

    if (same_record && scan.continuous &&
        plan.start_day == scan.header_start_day && plan.record_count == existing_records) {
        input.close();
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        return true;
    }

    if (input) {
        if (plan.start_day != scan.header_start_day) {
            int year = 0;
            unsigned month = 0, day = 0;
            epoch_day_to_civil(plan.start_day, year, month, day);
            char date[9];
            snprintf(date, sizeof(date), "%02u.%02u.%02u", day, month, year % 100);
            memcpy(header + 168, date, 8);
            if (!memcmp(header + 88, "Startdate ", 10)) {
                char recording_date[12];
                snprintf(recording_date, sizeof(recording_date), "%02u-%s-%04d",
                         day, MONTH_NAMES[month - 1], year);
                memcpy(header + 98, recording_date, 11);
            }
        }
        valid = Air10Edf::update_record_count(header, header_size, plan.record_count);
    } else {
        valid = render_str_header(plan.start_day, plan.record_count, header, header_size, identity);
    }

    const size_t timeline_size =
        static_cast<size_t>(plan.record_count) * record_size;
    // Canonical files stream one record at a time, including multi-year history.
    // The old sparse-layout repair stays bounded to its original 365-day format.
    const bool repair = !scan.continuous && plan.record_count <= 365;
    uint8_t *timeline = repair ? static_cast<uint8_t *>(aircannect::Memory::alloc_large(timeline_size)) : nullptr;
    uint8_t *present = repair ? static_cast<uint8_t *>(aircannect::Memory::alloc_large(plan.record_count)) : nullptr;
    if ((!scan.continuous && (!repair || !timeline || !present)) || post_processing_cancelled()) {
        if (input) input.close();
        aircannect::Memory::free(timeline);
        aircannect::Memory::free(present);
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        if (!post_processing_cancelled())
            post_error("STR timeline allocation failed");
        return false;
    }
    if (present) memset(present, 0, plan.record_count);
    Air10StrTimeline::Buffer timeline_buffer = {
        timeline, present, plan.record_count,
    };
    Air10StrTimeline::BuildStats build_stats;

    if (repair && input && !input.seek(header_size)) valid = false;
    for (uint32_t i = 0; repair && valid && i < existing_records; i++) {
        if (post_processing_cancelled()) {
            valid = false;
            cancelled = true;
            break;
        }
        uint16_t day = 0;
        if (input.read(work, record_size) != record_size ||
            !valid_str_record(work, record_size) ||
            !Air10StrTimeline::record_day(scan, i, SdStorage::get_le16(work), day) ||
            !set_str_record_day(day, work, record_size) ||
            !Air10StrTimeline::place_record(plan, timeline_buffer, day, work,
                                            record_size, build_stats)) {
            valid = false;
        }
    }
    if (repair && valid &&
        (!Air10StrTimeline::place_record(
             plan, timeline_buffer, session_native_day, incoming_record,
             record_size, build_stats) ||
         !Air10StrTimeline::fill_missing(
             plan, timeline_buffer, record_size, render_empty_str_record,
             build_stats))) {
        valid = false;
    }

    if (repair && input) input.close();
    if (post_processing_cancelled()) {
        if (input) input.close();
        aircannect::Memory::free(timeline);
        aircannect::Memory::free(present);
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        return false;
    }
    if (!SdStorage::remove_file(PART)) valid = false;
    if (valid) output = storage->open(PART, FILE_WRITE);
    if (!valid || !output || !SdStorage::write_exact(output, header, header_size))
        valid = false;

    for (uint32_t i = 0; valid && i < plan.record_count; i++) {
        if (post_processing_cancelled()) {
            valid = false;
            cancelled = true;
            break;
        }
        const uint16_t day = plan.start_day + i;
        const uint8_t *record = repair ? timeline + static_cast<size_t>(i) * record_size : work;
        if (!repair) {
            if (day == session_native_day) {
                record = incoming_record;
                if (input && day >= scan.header_start_day &&
                    uint32_t(day - scan.header_start_day) < existing_records)
                    build_stats.replaced_records++;
            } else if (input && day >= scan.header_start_day &&
                       uint32_t(day - scan.header_start_day) < existing_records) {
                valid = input.seek(header_size + size_t(day - scan.header_start_day) * record_size) &&
                    input.read(work, record_size) == record_size && valid_str_record(work, record_size, day);
            } else {
                valid = render_empty_str_record(day, work, record_size);
                if (valid) build_stats.filler_records++;
            }
            if (!valid) break;
        }
        if (!SdStorage::write_exact(output, record, record_size)) valid = false;
    }
    if (output) {
        output.flush();
        output.close();
    }
    if (input) input.close();

    if (cancelled) {
        SdStorage::remove_file(PART);
        aircannect::Memory::free(timeline);
        aircannect::Memory::free(present);
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        return false;
    }

    // Preserve the day across a reset between STR publication and catalog commit.
    char pending[80];
    if (latest.file_prefix[0]) {
        pending_path(latest.file_prefix, pending, sizeof(pending));
        if (valid) {
            EdfPending::Record saved;
            const auto state = read_pending(pending, saved);
            if (state == PendingRead::Missing) valid = save_pending(identity, latest.file_prefix, latest.therapy_day);
            else valid = state == PendingRead::Ready;
        }
    }
    if (!valid || !publish_single_file(PART, FINAL, BACKUP)) {
        SdStorage::remove_file(PART);
        aircannect::Memory::free(timeline);
        aircannect::Memory::free(present);
        aircannect::Memory::free(header);
        aircannect::Memory::free(work);
        post_error("STR publish failed");
        return false;
    }
    Log::logf(CAT_EDF, LOG_DEBUG,
              "STR timeline %04X-%04X records=%u fillers=%u "
              "replaced=%u discarded=%u\n",
              plan.start_day, plan.end_day, plan.record_count,
              build_stats.filler_records, build_stats.replaced_records,
              build_stats.discarded_records);
    aircannect::Memory::free(timeline);
    aircannect::Memory::free(present);
    aircannect::Memory::free(header);
    aircannect::Memory::free(work);
    portENTER_CRITICAL(&status_mux);
    status.str_records = plan.record_count;
    portEXIT_CRITICAL(&status_mux);
    if (changed) *changed = true;
    return true;
}

// A successful UART observation is reusable only within the same device history.
// Mount/file revisions deliberately do not bind this cache: accepted local bytes
// are checked again after USB. The separate StrValidation still validates the file.
struct StrResultCache {
    static constexpr unsigned DAYS = 365, MAP_BYTES = (DAYS + 7) / 8;
    struct Records {
        uint32_t digest[DAYS];
        uint8_t known[MAP_BYTES], present[MAP_BYTES];
    };
    enum class State : uint8_t { Unknown, Absent, Accepted };
    Records *records = nullptr;
    uint32_t device = 0, generation = 0;
    uint16_t saved_day = 0;

    void clear() {
        aircannect::Memory::free(records);
        records = nullptr;
        device = generation = saved_day = 0;
    }
    bool current(uint32_t identity, uint32_t zen) const {
        return records && device == identity && generation == zen;
    }
    void bind(uint32_t identity, uint32_t zen, uint16_t ssd) {
        if (current(identity, zen) && saved_day == ssd) return;
        clear();
        if (ssd < 0x1000 || ssd == UINT16_MAX) return;
        records = static_cast<Records *>(aircannect::Memory::alloc_large(sizeof(Records), false));
        if (!records) return; // Optional acceleration; the original path remains usable.
        memset(records, 0, sizeof(Records));
        device = identity;
        generation = zen;
        saved_day = ssd;
    }
    unsigned slot(uint16_t day) const { return unsigned(saved_day) - day; }
    State state(uint16_t day) const {
        const unsigned i = slot(day);
        if (!records || i >= DAYS || !(records->known[i / 8] & (1u << (i % 8))))
            return State::Unknown;
        return records->present[i / 8] & (1u << (i % 8)) ? State::Accepted : State::Absent;
    }
    void forget(uint16_t day) {
        const unsigned i = slot(day);
        if (records && i < DAYS) records->known[i / 8] &= uint8_t(~(1u << (i % 8)));
    }
    void remember(uint16_t day, const uint8_t *record, size_t size) {
        const unsigned i = slot(day);
        if (!records || i >= DAYS) return;
        const uint8_t bit = uint8_t(1u << (i % 8));
        records->known[i / 8] |= bit;
        if (record) {
            records->present[i / 8] |= bit;
            records->digest[i] = crc32_ieee(record, size);
        } else records->present[i / 8] &= uint8_t(~bit);
    }
    bool matches(uint16_t day, const uint8_t *record, size_t size) const {
        return state(day) == State::Accepted && records->digest[slot(day)] == crc32_ieee(record, size);
    }
};
static_assert(sizeof(StrResultCache::Records) == 1552, "bounded STR result cache");
static StrResultCache str_results;

static bool collect_str_summary(uint8_t *&record, uint32_t generation,
                                StrReadTrace &trace, StrReadCursor &cursor, bool compare_saved) {
    trace.result = "read_failed";
    auto &date = cursor.date;
    if (!cursor.date_read) {
        trace.started_ms = trace.checked_ms = millis();
        cursor.date_read = read_stored_value("LSD", session_native_day, date);
    }
    if (!cursor.date_read) return false;
    if (date.present) {
        if (date.sample_count != 1 || uint16_t(date.samples[0]) != session_native_day) {
            cursor.date_read = false;
            trace.result = "date_mismatch";
            return false;
        }
        const size_t record_size =
            Air10Edf::record_size(Air10Edf::str_schema());
        if (!record) record = static_cast<uint8_t *>(aircannect::Memory::alloc_large(record_size));
        if (!record) {
            trace.result = "no_memory";
            post_error("STR record allocation failed");
            return false;
        }
        auto &mask_events = cursor.mask_events;
        auto &duration = cursor.duration;
        auto &unchanged = cursor.unchanged;
        if (compare_saved && !cursor.compared) {
            if (!cursor.mask_events_read)
                cursor.mask_events_read = read_stored_value("MSE", session_native_day, mask_events);
            if (!cursor.mask_events_read) return false;
            if (!SdStorage::try_acquire(true)) {
                trace.result = "storage_busy";
                post_processing_yielded = true;
                return false;
            }
            uint16_t last = 0, gap = 0;
            const auto local = read_local_str(session_native_day, record, last, gap);
            SdStorage::release();
            SdStorage::finish_maintenance();
            if (local == LocalStrRead::Cancelled) return false;
            if (local == LocalStrRead::Failed) {
                if (!post_processing_cancelled()) post_error("existing STR validation failed");
                return false;
            }
            // Saturated or odd MSE cannot confirm a completed unchanged day.
            unchanged = local == LocalStrRead::Ready && mask_events.present &&
                mask_events.sample_count == 1 && uint16_t(mask_events.samples[0]) < 255 &&
                !(mask_events.samples[0] & 1) && str_scalar(record, "THD") != UINT16_MAX &&
                str_scalar(record, "MSE") == uint16_t(mask_events.samples[0]);
            // EEPROM keeps settings on zero-therapy days with missing MSE.
            // A filler has missing THD too; never mistake it for that record.
            if ((!mask_events.present || (mask_events.sample_count == 1 &&
                    uint16_t(mask_events.samples[0]) == UINT16_MAX)) &&
                local == LocalStrRead::Ready && str_scalar(record, "THD") == 0 &&
                str_scalar(record, "MSE") == UINT16_MAX) {
                if (!cursor.duration_read)
                    cursor.duration_read = read_stored_value("THD", session_native_day, duration);
                if (!cursor.duration_read) return false;
                unchanged = duration.present && duration.sample_count == 1 && duration.samples[0] == 0;
            }
            cursor.compared = true;
        }
        if (!unchanged && !fetch_str_record(record, record_size, cursor, trace, generation, &date,
                                             compare_saved ? &mask_events : nullptr)) return false;
        if (unchanged) trace.result = "unchanged";
    }
    if (!trace.check_generation(generation, true)) return false;
    if (post_processing_cancelled()) {
        trace.result = "interrupted";
        return false;
    }
    if (strcmp(trace.result, "unchanged")) trace.result = date.present ? "ready" : "absent";
    return true;
}

static bool session_files_complete_at(const char *directory,
                                      const char *file_prefix, bool closing = false) {
    if (!closing && !strcmp(segment_state.prefix, file_prefix)) return false;
    char path[128];
    for (const char *suffix : EdfCatalog::SESSION_SUFFIXES) {
        snprintf(path, sizeof(path), "%s/%s_%s.edf",
                 directory, file_prefix, suffix);
        if (!storage->exists(path)) return false;
        if (!closing) continue;
        snprintf(path, sizeof(path), "%s/%s_%s.crc",
                 directory, file_prefix, suffix);
        if (!storage->exists(path)) return false;
    }
    return true;
}

static bool session_files_complete() {
    return session_files_complete_at(session_directory, status.file_prefix, true);
}

static void check_closed_session(const EdfCatalog::Entry &entry);

static bool commit_session_catalog(EdfCatalog::Entry &entry) {
    if (!session_files_complete()) {
        post_error("session file set is incomplete");
        return false;
    }
    entry = {};
    strncpy(entry.therapy_day, status.therapy_day,
            sizeof(entry.therapy_day) - 1);
    strncpy(entry.file_prefix, status.file_prefix,
            sizeof(entry.file_prefix) - 1);
    entry.flags = EdfCatalog::ENTRY_LIVE_COMPLETE;
    entry.finalized_epoch = static_cast<uint32_t>(time(nullptr));
    entry.esp_start = session_esp_start;
    if (!EdfCatalog::commit(entry)) {
        EdfCatalog::Sources::invalidate();
        post_error("session catalog commit failed");
        return false;
    }
    check_closed_session(entry);
    return true;
}

struct LegacyCopy {
    uint32_t copied = 0, rest_crc = 0;
    bool published = false;
};

static bool recover_partial_output(const char *partial_path, LegacyCopy &copy) {
    if (!partial_path || !has_suffix(partial_path, ".edf.part")) return false;
    SdStorage::invalidate_directory_cursor(partial_path);

    char final_path[128];
    char crc_path[128];
    char crc_partial_path[128];
    char edf_recovery_path[128];
    char crc_recovery_path[128];
    const size_t partial_len = strlen(partial_path);
    if (partial_len >= sizeof(final_path) || partial_len <= 5) return false;
    memcpy(final_path, partial_path, partial_len - 5);
    final_path[partial_len - 5] = 0;
    const size_t final_len = strlen(final_path);
    if (final_len < 4 || !has_suffix(final_path, ".edf")) return false;
    memcpy(crc_path, final_path, final_len + 1);
    memcpy(crc_path + final_len - 3, "crc", 4);
    if (snprintf(crc_partial_path, sizeof(crc_partial_path),
                 "%s.part", crc_path) >=
            static_cast<int>(sizeof(crc_partial_path)) ||
        snprintf(edf_recovery_path, sizeof(edf_recovery_path),
                 "%s.recover", final_path) >=
            static_cast<int>(sizeof(edf_recovery_path)) ||
        snprintf(crc_recovery_path, sizeof(crc_recovery_path),
                 "%s.recover", crc_path) >=
            static_cast<int>(sizeof(crc_recovery_path))) {
        return false;
    }
    if (storage->exists(final_path)) {
        Log::logf(CAT_EDF, LOG_WARN,
                  "keeping partial with final-file collision: %s\n",
                  partial_path);
        copy = {};
        return true;
    }
    // A sidecar without its EDF is an interrupted final rename from this
    // recorder. Recovery recalculates it from the complete records.
    if (!SdStorage::remove_file(crc_path) || !SdStorage::remove_file(crc_partial_path) ||
        !SdStorage::remove_file(crc_recovery_path)) return false;

    fs::File input = storage->open(partial_path, FILE_READ);
    int output = -1;
    uint8_t *header = nullptr;
    uint8_t *buffer = nullptr;
    uint32_t records = 0;
    bool recovered = false;

    do {
        uint8_t fixed_header[256];
        if (!input || input.size() < sizeof(fixed_header) ||
            input.read(fixed_header, sizeof(fixed_header)) !=
                sizeof(fixed_header)) {
            break;
        }

        uint32_t header_size = 0;
        uint32_t signal_count = 0;
        if (!parse_decimal_field(fixed_header + 184, 8, header_size) ||
            !parse_decimal_field(fixed_header + 252, 4, signal_count) ||
            signal_count == 0 || header_size > RECOVERY_HEADER_MAX ||
            header_size != 256 + signal_count * 256 ||
            input.size() < header_size) {
            break;
        }

        header = static_cast<uint8_t *>(aircannect::Memory::alloc_large(header_size));
        buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(RECOVERY_BUFFER_SIZE));
        if (!header || !buffer) break;
        memcpy(header, fixed_header, sizeof(fixed_header));
        if (input.read(header + sizeof(fixed_header),
                       header_size - sizeof(fixed_header)) !=
            header_size - sizeof(fixed_header)) {
            break;
        }

        const size_t samples_offset = 256 + signal_count * 216;
        uint32_t samples_per_record = 0;
        for (uint32_t i = 0; i < signal_count; i++) {
            uint32_t samples = 0;
            if (!parse_decimal_field(header + samples_offset + i * 8,
                                     8, samples) ||
                samples_per_record > UINT32_MAX - samples) {
                samples_per_record = 0;
                break;
            }
            samples_per_record += samples;
        }
        const uint32_t record_size = samples_per_record * 2;
        if (samples_per_record == 0 || record_size / 2 != samples_per_record ||
            record_size > 65536)
            break;

        const size_t data_bytes = input.size() - header_size;
        records = data_bytes / record_size;
        const size_t complete_bytes = static_cast<size_t>(records) * record_size;
        if (!Air10Edf::update_record_count(header, header_size, records))
            break;

        output = open_segment_file(edf_recovery_path,
            copy.copied ? O_WRONLY : O_WRONLY | O_CREAT | O_TRUNC);
        if (output < 0 || copy.copied > complete_bytes) break;
        if (copy.copied) {
            const off_t at = header_size + copy.copied;
            if (::lseek(output, 0, SEEK_END) != at || !input.seek(at)) break;
        } else {
            if (::write(output, header, header_size) != static_cast<ssize_t>(header_size)) break;
            copy.rest_crc = crc32_ieee_update(crc32_ieee_initial(), header + 256, header_size - 256);
        }
        size_t remaining = complete_bytes - copy.copied;
        for (unsigned i = 0; remaining && i < 8; ++i) {
            const size_t chunk = remaining < RECOVERY_BUFFER_SIZE
                                     ? remaining : RECOVERY_BUFFER_SIZE;
            if (input.read(buffer, chunk) != chunk ||
                ::write(output, buffer, chunk) != static_cast<ssize_t>(chunk)) {
                remaining = SIZE_MAX;
                break;
            }
            copy.rest_crc = crc32_ieee_update(copy.rest_crc, buffer, chunk);
            copy.copied += chunk;
            remaining -= chunk;
        }
        if (remaining == SIZE_MAX || ::fsync(output) != 0) break;
        const int closed = ::close(output);
        output = -1;
        if (closed != 0) break;
        if (remaining) {
            aircannect::Memory::free(header);
            aircannect::Memory::free(buffer);
            return true; // The next standby turn resumes this same partial.
        }

        uint8_t sidecar[8];
        SdStorage::put_le32(sidecar, crc32_ieee(header, 256));
        SdStorage::put_le32(sidecar + 4, crc32_ieee_finish(copy.rest_crc));
        const int fd = open_segment_file(crc_recovery_path, O_WRONLY | O_CREAT | O_TRUNC);
        if (fd < 0) break;
        const bool synced = write_synced(fd, sidecar, sizeof(sidecar));
        if (::close(fd) != 0 || !synced) break;

        if (!storage->rename(crc_recovery_path, crc_path)) break;
        if (!storage->rename(edf_recovery_path, final_path)) {
            SdStorage::remove_file(crc_path);
            break;
        }
        if (!SdStorage::remove_file(partial_path)) {
            Log::logf(CAT_EDF, LOG_WARN,
                      "recovered but could not remove %s\n", partial_path);
        }
        recovered = true;
    } while (false);

    if (input) input.close();
    if (output >= 0) ::close(output);
    copy = {};
    aircannect::Memory::free(header);
    aircannect::Memory::free(buffer);
    if (!recovered) {
        SdStorage::remove_file(edf_recovery_path);
        SdStorage::remove_file(crc_recovery_path);
        status_error("partial EDF recovery failed");
        return false;
    }

    copy.published = true;
    Log::logf(CAT_EDF, LOG_INFO,
              "recovered %s (%u records)\n", final_path, records);
    return true;
}

static bool parse_brp_file_prefix(const char *path, char *prefix,
                                  size_t prefix_size) {
    if (!path || !prefix || prefix_size < 16) return false;
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    if (strlen(name) != 23 || strcmp(name + 15, "_BRP.edf") != 0 ||
        name[8] != '_') {
        return false;
    }
    for (size_t i = 0; i < 15; i++) {
        if (i == 8) continue;
        if (name[i] < '0' || name[i] > '9') return false;
    }
    memcpy(prefix, name, 15);
    prefix[15] = 0;
    return true;
}

struct DeferredSession {
    char day[9], prefix[16];
    uint32_t modified;
    DeferredSession *next;
};
static DeferredSession *deferred_sessions = nullptr;

enum class CatalogRecovery { Done, WaitForJournal, Failed };

static CatalogRecovery recover_catalog_entry(const char *day, const char *prefix,
                                             uint32_t modified, bool journals_recovered,
                                             const char *retry_dir = nullptr) {
    char path[80];
    pending_path(prefix, path, sizeof(path));
    if (!journals_recovered) {
        char copy[88];
        for (const char *suffix : {".part", ".bak"}) {
            snprintf(copy, sizeof(copy), "%s%s", path, suffix);
            errno = 0;
            fs::File f = storage->open(copy, FILE_READ);
            if (f ? !f.isDirectory() : errno && errno != ENOENT)
                return CatalogRecovery::WaitForJournal;
        }
    }
    EdfCatalog::Entry entry{};
    strncpy(entry.therapy_day, day, sizeof(entry.therapy_day) - 1);
    strncpy(entry.file_prefix, prefix, sizeof(entry.file_prefix) - 1);
    entry.flags = EdfCatalog::ENTRY_LIVE_COMPLETE;
    EdfPending::Record intent;
    const auto pending = read_pending(path, intent);
    const bool have_intent = pending == PendingRead::Ready && !strcmp(intent.prefix, prefix) && !strcmp(intent.day, day);
    if (pending == PendingRead::Unavailable ||
        (pending != PendingRead::Missing && !have_intent && !reject_pending(path))) {
        post_error("cannot recover session journal");
        return CatalogRecovery::WaitForJournal;
    }
    if (have_intent) entry.esp_start = intent.esp_start;
    if (retry_dir) {
        errno = 0;
        if (!session_files_complete_at(retry_dir, prefix))
            return errno && errno != ENOENT ? CatalogRecovery::Failed : CatalogRecovery::Done;
    }
    if (!have_intent && str_contains_day(day)) entry.flags |= EdfCatalog::ENTRY_STR_READY;
    entry.finalized_epoch = modified ? modified : static_cast<uint32_t>(time(nullptr));
    if (!EdfCatalog::commit(entry)) return CatalogRecovery::Failed;
    Log::logf(CAT_EDF, LOG_INFO, "catalog recovered %s/%s\n", day, prefix);
    return CatalogRecovery::Done;
}

static bool retry_catalog_entries(bool journals_recovered) {
    auto link = &deferred_sessions;
    while (auto *s = *link) {
        char dir[40];
        snprintf(dir, sizeof(dir), "/DATALOG/%s", s->day);
        const auto known = EdfCatalog::lookup(s->prefix);
        if (known == EdfCatalog::Lookup::Unavailable ||
            (known == EdfCatalog::Lookup::Missing &&
             recover_catalog_entry(s->day, s->prefix, s->modified, journals_recovered, dir) != CatalogRecovery::Done)) {
            link = &s->next;
            continue;
        }
        if (known == EdfCatalog::Lookup::Missing) EdfCatalog::Sources::invalidate();
        *link = s->next;
        aircannect::Memory::free(s);
    }
    return !deferred_sessions;
}

struct AuditItem {
    AuditItem *next;
    union { uint32_t modified; uint32_t cluster; };
    char name[32];
};

constexpr uint32_t AUDIT_SOURCE_BATCH = 8;
static_assert(AUDIT_SOURCE_BATCH * sizeof(EdfCatalog::Sources::Observation) <= 1024,
              "source observations must leave room for the verification bitmap");

struct CatalogAudit {
    enum class Maintenance : uint8_t { None, Import, Finish };
    Maintenance maintenance = Maintenance::None;
    bool import_checked = false, full_listing = false;
    struct Summary {
        uint32_t started_ms = 0, days = 0, sessions = 0, turns = 0;
        uint32_t denied_begin = 0, denied_idle = 0, found_days = 0;
        uint32_t admission_ms = 0, retry_gap_ms = 0, refused_at = 0;
        bool awaiting_retry = false;
        WorkProgress log;
    } summary;
    bool acquire(bool idle = false) {
        const uint32_t start = millis();
        if (summary.awaiting_retry) summary.retry_gap_ms += start - summary.refused_at;
        bool ok;
        if (maintenance != Maintenance::None) {
            ok = SdStorage::maintenance_ready() && SdStorage::try_acquire(true);
        } else {
            ok = idle ? SdStorage::try_acquire_idle() : lease.begin();
            if (!ok) ++(idle ? summary.denied_idle : summary.denied_begin);
        }
        const uint32_t end = millis();
        summary.admission_ms += end - start;
        summary.awaiting_retry = !ok;
        summary.refused_at = end;
        return ok;
    }

    SdStorage::Session lease;
    SdStorage::Reader reader;
    LegacyCopy copy;
    EdfCatalog::Sources::Observation *observations = nullptr;
    uint32_t source_at = 0, observation_count = 0;
    char source_after[16] = {};
    bool sources_started = false, source_more = false, sources_finished = false;
    uint32_t progress = 0;
    AuditItem *days = nullptr, *partials = nullptr, *sessions = nullptr;
    char dir[40] = "/DATALOG";
    SdStorage::DirectoryCursor cursor;
    bool root_done = false, listed = false, identity_restarted = false;
    uint32_t retry_at = 0, revision = 0, mount = 0;
    uint64_t epoch = 0;
};
static CatalogAudit audit;

static void end_audit_read(bool abandon = true) {
    EdfCatalog::Sources::close_reader();
    audit.reader.close();
    // A refused begin owns a FIFO ticket, not a lease. Retain its place
    // between turns; cancellation and invalidation still abandon it.
    if (abandon && audit.summary.awaiting_retry) {
        audit.summary.retry_gap_ms += millis() - audit.summary.refused_at;
        audit.summary.awaiting_retry = false;
    }
    if (abandon || audit.lease.valid()) audit.lease.end();
}

static void pop_item(AuditItem *&head) {
    auto *item = head;
    head = item->next;
    aircannect::Memory::free(item);
}

static void reset_audit() {
    if (audit.maintenance != CatalogAudit::Maintenance::None) SdStorage::cancel_acquire();
    audit.maintenance = CatalogAudit::Maintenance::None;
    audit.import_checked = audit.full_listing = false;
    end_audit_read();
    audit.copy = {};
    audit.summary = {};
    EdfCatalog::Sources::reset();
    aircannect::Memory::free(audit.observations);
    audit.observations = nullptr;
    audit.source_at = audit.observation_count = 0;
    audit.source_after[0] = 0;
    audit.sources_started = audit.source_more = audit.sources_finished = false;
    for (auto list : {&audit.days, &audit.partials, &audit.sessions})
        while (*list) pop_item(*list);
    strcpy(audit.dir, "/DATALOG");
    audit.root_done = audit.listed = audit.identity_restarted = false;
    audit.cursor.reset();
    audit.retry_at = 0;
    audit.revision = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    audit.mount = SdStorage::mount_revision();
    audit.epoch = SdStorage::card_epoch();
}

static bool push_item(AuditItem *&list, const char *name, uint32_t value, bool directory = false) {
    auto *item = static_cast<AuditItem *>(aircannect::Memory::alloc_large(sizeof(AuditItem)));
    if (!item) return false;
    item->next = list;
    strcpy(item->name, name);
    if (directory) item->cluster = value;
    else item->modified = value;
    list = item;
    return true;
}

static bool audit_catalog_entry(const char *day, const char *directory,
                                const char *prefix, uint32_t modified) {
    const auto known = EdfCatalog::lookup(prefix);
    if (known == EdfCatalog::Lookup::Unavailable) return false;
    if (known == EdfCatalog::Lookup::Found) return true;
    errno = 0;
    if (!session_files_complete_at(directory, prefix)) return !errno || errno == ENOENT;
    const auto result = recover_catalog_entry(day, prefix, modified, !journals_deferred);
    if (result != CatalogRecovery::WaitForJournal) return result == CatalogRecovery::Done;
    auto *s = static_cast<DeferredSession *>(aircannect::Memory::alloc_large(sizeof(DeferredSession)));
    if (!s) return false;
    memcpy(s->day, day, sizeof(s->day));
    memcpy(s->prefix, prefix, sizeof(s->prefix));
    s->modified = modified;
    s->next = deferred_sessions;
    deferred_sessions = s;
    journals_deferred = true;
    if (!journal_retry_ms) journal_retry_ms = 5000;
    journal_retry_at = millis() + journal_retry_ms;
    return true;
}

static void check_closed_session(const EdfCatalog::Entry &entry) {
    const auto parent = audit.cursor.parent;
    uint16_t day;
    if (!parent || (segment_state.audit && audit.full_listing) || audit.partials || audit.sessions ||
        audit.maintenance != CatalogAudit::Maintenance::None || !parse_therapy_day(entry.therapy_day, day) ||
        !EdfCatalog::Sources::resume_append(entry, day)) {
        EdfCatalog::Sources::invalidate();
        return;
    }
    // A recording invalidates the FAT cursor, not the other pending days.
    // Restart the interrupted directory with an empty observation batch.
    if (!segment_state.audit) audit.summary = {};
    auto **link = &audit.days;
    while (*link && strcmp((*link)->name, entry.therapy_day)) link = &(*link)->next;
    if (!*link) {
        if (!push_item(*link, entry.therapy_day, 0, true)) {
            EdfCatalog::Sources::invalidate();
            return;
        }
        ++audit.summary.found_days;
    }
    audit.full_listing = false;
    audit.sources_started = audit.root_done = true;
    audit.listed = audit.sources_finished = audit.import_checked = audit.source_more = false;
    audit.source_at = audit.observation_count = 0;
    audit.source_after[0] = 0;
    audit.cursor.reset();
    audit.cursor.parent = parent;
    snprintf(audit.dir, sizeof(audit.dir), "/DATALOG/%.8s", audit.days->name);
    segment_state.audit = true;
}

static bool observe_source(const SdStorage::Reader::Entry &entry) {
    if (entry.directory || strlen(entry.name) < 23 || entry.name[15] != '_') return true;
    const bool crc = !strncasecmp(entry.name + 19, ".crc", 4);
    if (!crc && strncasecmp(entry.name + 19, ".edf", 4)) return true;
    const char *tail = entry.name + 23;
    if (*tail && strcasecmp(tail, ".part") && strcasecmp(tail, ".recover")) return true;
    size_t file = 0;
    for (; file < EdfCatalog::SESSION_FILE_COUNT; ++file)
        if (!strncasecmp(entry.name + 16, EdfCatalog::SESSION_SUFFIXES[file], 3)) break;
    if (file == EdfCatalog::SESSION_FILE_COUNT) return true;
    char brp[24], prefix[16];
    snprintf(brp, sizeof(brp), "%.15s_BRP.edf", entry.name);
    if (!parse_brp_file_prefix(brp, prefix, sizeof(prefix))) return true;
    if (entry.size > UINT32_MAX) return false;
    if (strcmp(prefix, audit.source_after) <= 0) return true;
    if (!audit.observations) {
        audit.observations = static_cast<EdfCatalog::Sources::Observation *>(
            aircannect::Memory::alloc_large(sizeof(*audit.observations) * AUDIT_SOURCE_BATCH, true));
        if (!audit.observations) return false;
    }
    auto *item = audit.observations;
    uint32_t slot = 0, greatest = 0;
    for (; slot < audit.observation_count; ++slot) {
        if (!strcmp(item[slot].prefix, prefix)) break;
        if (strcmp(item[slot].prefix, item[greatest].prefix) > 0) greatest = slot;
    }
    if (slot == audit.observation_count) {
        if (slot == AUDIT_SOURCE_BATCH) {
            audit.source_more = true;
            if (strcmp(prefix, item[greatest].prefix) >= 0) return true;
            slot = greatest;
        } else ++audit.observation_count;
        item[slot] = {};
        strcpy(item[slot].prefix, prefix);
    }
    item += slot;
    if (*tail) {
        if (!crc && !strcasecmp(tail, ".part")) item->partial |= 1u << file;
        return true;
    }
    if (!crc && file == 0) item->brp_modified = entry.modified;
    if (crc) file += EdfCatalog::SESSION_FILE_COUNT;
    item->present |= 1u << file;
    item->sizes[file] = entry.size;
    item->modified[file] = uint32_t(entry.fdate) << 16 | entry.ftime;
    return true;
}

static bool audit_item(const SdStorage::Reader::Entry &entry) {
    if (!audit.root_done) {
        uint16_t day;
        if (!entry.directory || !parse_therapy_day(entry.name, day)) return true;
        if (!push_item(audit.days, entry.name, entry.cluster, true)) return false;
        ++audit.summary.found_days;
        return true;
    }
    if (entry.directory) return true;
    if (!observe_source(entry)) return false;
    char prefix[16];
    if (parse_brp_file_prefix(entry.name, prefix, sizeof(prefix))) return true;
    if (audit.source_after[0]) return true;
    if (!has_suffix(entry.name, ".edf.part") || strlen(entry.name) != 28) return true;
    if (entry.size < 256) {
        Log::logf(CAT_EDF, LOG_WARN, "keeping short legacy EDF header: %s/%s\n", audit.dir, entry.name);
        return true;
    }
    char brp_name[24];
    snprintf(brp_name, sizeof(brp_name), "%.15s_BRP.edf", entry.name);
    if (!parse_brp_file_prefix(brp_name, prefix, sizeof(prefix))) return true;
    for (const char *suffix : EdfCatalog::SESSION_SUFFIXES) {
        if (entry.name[15] != '_' || strncmp(entry.name + 16, suffix, 3)) continue;
        return push_item(audit.partials, entry.name, 0) &&
            (strcmp(suffix, "BRP") || push_item(audit.sessions, prefix, entry.modified));
    }
    return true;
}

static bool audit_can_continue() {
    return TaskCoordination::local_scan() == TaskCoordination::Scan::Ready &&
        !EdfCatalog::Sources::remainder_paused() &&
        !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&therapy_start_pending, __ATOMIC_ACQUIRE) &&
        !uxQueueMessagesWaiting(raw_queue) && !uxQueueMessagesWaiting(control_queue);
}

static bool audit_slice() {
    if (audit.maintenance != CatalogAudit::Maintenance::None) {
        // Retry this exact recorder-owned write, without reacquiring a
        // background lease or letting STR consume its reservation.
        if (!audit.acquire()) return true;
        bool ok;
        if (audit.maintenance == CatalogAudit::Maintenance::Import) {
            const auto &observed = audit.observations[audit.source_at];
            ok = audit_catalog_entry(audit.days->name, audit.dir,
                                     observed.prefix, observed.brp_modified);
            audit.import_checked = ok;
        } else {
            using Result = EdfCatalog::Sources::Retirement;
            const auto retirement = !audit.cursor.valid() ? Result::Rescan : EdfCatalog::Sources::retire_missing();
            if (retirement != Result::Done) {
                SdStorage::release();
                SdStorage::finish_maintenance();
                if (retirement == Result::Rescan) reset_audit();
                else if (retirement == Result::More) ++audit.progress;
                return retirement != Result::Failed;
            }
            ok = save_segment_state("", "", false);
            if (ok) {
                aircannect::Memory::free(audit.observations);
                audit.observations = nullptr;
            }
        }
        SdStorage::release();
        SdStorage::finish_maintenance();
        audit.maintenance = CatalogAudit::Maintenance::None;
        if (ok) ++audit.progress;
        return ok;
    }
    if (!audit.sources_started) {
        if (!audit.lease.valid() && !audit.acquire()) return true;
        const auto step = EdfCatalog::Sources::begin(audit.lease);
        end_audit_read();
        if (step == EdfCatalog::Sources::Step::Error) return false;
        audit.sources_started = step == EdfCatalog::Sources::Step::Ready;
        ++audit.progress;
        return true;
    }
    // Directory reads are separate executor requests. A recording revokes the
    // reader; a waiting background client gets the next turn after eight names.
    if (!audit.listed) {
        if (audit.lease.yield_requested()) { end_audit_read(); return true; }
        if (!audit.lease.valid()) {
            if (audit.reader) end_audit_read();
            if (!audit.acquire()) return true;
        }
        if (!audit.reader && !audit.reader.open(audit.lease, audit.dir, true, false, &audit.cursor)) {
            const bool missing = audit.reader.directory_missing();
            end_audit_read();
            if (!audit.cursor.valid()) { reset_audit(); return true; }
            if (audit.cursor.replaced) {
                if (audit.identity_restarted) return false;
                reset_audit();
                audit.identity_restarted = true;
                return true;
            }
            if (!missing) return false;
            if (!audit.acquire(true)) return true;
            errno = 0;
            bool absent = !storage->exists(audit.dir) && errno == ENOENT;
            SdStorage::release();
            if (!absent) return false;
            if (audit.days && audit.root_done && audit.days->cluster) { reset_audit(); return true; }
            audit.listed = true;
        }
        // A position is credited only after the owner accepts the entry.
        // Every resumed open checks the namespace stamp and . / .. identity.
        for (int i = 0; !audit.listed && i < 8;) {
            if (!audit_can_continue()) { end_audit_read(); return true; }
            SdStorage::Reader::Entry entry{};
            bool end = false;
            auto next = audit.cursor;
            if (!audit.reader.next(entry, end, &next)) {
                end_audit_read();
                if (!next.valid()) { reset_audit(); return true; }
                return false;
            }
            if (end) {
                if (!audit.root_done) audit.full_listing = true;
                // Recovery needs direct access. Otherwise use the rest of
                // this bounded turn for the observations and next directory.
                if (audit.partials || audit.sessions) end_audit_read();
                else audit.reader.close();
                audit.listed = true;
                ++audit.progress;
                break;
            }
            if (!audit_item(entry)) return false;
            audit.cursor = next;
            ++audit.progress;
            ++i;
        }
        return true;
    }
    if (audit.root_done && (audit.partials || audit.sessions)) {
        if (!audit.acquire(true)) return true;
        bool ok, recovered_partial = false;
        if (auto *p = audit.partials) {
            char path[96];
            snprintf(path, sizeof(path), "%s/%s", audit.dir, p->name);
            ok = recover_partial_output(path, audit.copy);
            if (ok && !audit.copy.copied) { pop_item(audit.partials); recovered_partial = audit.copy.published; ++audit.progress; }
        } else {
            const auto *entry = audit.sessions;
            ok = audit_catalog_entry(audit.days->name, audit.dir, entry->name, entry->modified);
            if (ok) { pop_item(audit.sessions); ++audit.progress; }
        }
        SdStorage::release();
        if (recovered_partial) reset_audit(); // Finalized paths were not in this listing.
        return ok;
    }
    if (audit.root_done && audit.days) {
        if (audit.source_at < audit.observation_count) {
            const auto &observed = audit.observations[audit.source_at];
            if (audit.lease.yield_requested()) { end_audit_read(); return true; }
            if (!audit.lease.valid() && !audit.acquire()) return true;
            EdfCatalog::Entry entry;
            auto found = EdfCatalog::Lookup::Unavailable;
            uint32_t ordinal = 0;
            if (!audit.lease.run([&](fs::FS &) {
                found = EdfCatalog::lookup(observed.prefix, &entry, &ordinal);
                return found != EdfCatalog::Lookup::Unavailable;
            })) return false;
            if (found == EdfCatalog::Lookup::Missing && (observed.present & 1) && !audit.import_checked) {
                bool complete = false;
                if (!audit.lease.run([&](fs::FS &) {
                    errno = 0;
                    complete = session_files_complete_at(audit.dir, observed.prefix);
                    return complete || !errno || errno == ENOENT;
                })) return false;
                if (complete) {
                    end_audit_read();
                    audit.maintenance = CatalogAudit::Maintenance::Import;
                    ++audit.progress;
                    return true;
                }
            }
            // Copies in another day cannot describe the catalogued sources.
            if (found == EdfCatalog::Lookup::Found) {
                if (observed.present && !strcmp(entry.therapy_day, audit.days->name)) {
                    EdfCatalog::Sources::Coverage coverage;
                    if (!EdfCatalog::Sources::record(audit.lease, entry, &observed, coverage)) return false;
                    if (!(observed.partial & ~observed.present))
                        EdfCatalog::observe_session(ordinal, entry, observed.present, observed.sizes,
                                                    coverage.start, coverage.end);
                } else if (!EdfCatalog::Sources::preserve(ordinal)) return false;
            }
            audit.import_checked = false;
            ++audit.summary.sessions;
            ++audit.source_at;
            ++audit.progress;
            return true;
        }
        EdfCatalog::Sources::close_reader();
        if (audit.source_more) {
            for (uint32_t i = 0; i < audit.observation_count; ++i)
                if (strcmp(audit.observations[i].prefix, audit.source_after) > 0)
                    strcpy(audit.source_after, audit.observations[i].prefix);
            audit.source_at = audit.observation_count = 0;
            audit.source_more = false;
            audit.cursor.offset = 0;
            audit.listed = false;
            ++audit.progress;
            return true;
        }
        audit.source_at = audit.observation_count = 0;
        audit.source_after[0] = 0;
        ++audit.summary.days;
        if (!EdfCatalog::Sources::finish_day(audit.days->name)) return false;
        pop_item(audit.days);
        ++audit.progress;
    }
    if (!audit.root_done) audit.cursor.parent = audit.cursor.cluster;
    audit.root_done = true;
    const uint32_t wanted = EdfCatalog::Sources::wanted_day();
    if (wanted && !EdfCatalog::Sources::ready(wanted)) {
        char date[16];
        snprintf(date, sizeof(date), "%08lu", static_cast<unsigned long>(wanted));
        auto **link = &audit.days;
        while (*link && strcmp((*link)->name, date)) link = &(*link)->next;
        if (*link) {
            auto *item = *link;
            *link = item->next;
            item->next = audit.days;
            audit.days = item;
        } else if (!push_item(audit.days, date, 0, true)) return false;
    }
    if (!audit.days) {
        if (!audit.sources_finished) {
            if (!audit.lease.valid() && !audit.acquire()) return true;
            audit.sources_finished = EdfCatalog::Sources::finish(audit.lease, audit.full_listing);
            end_audit_read();
            if (!audit.sources_finished) return false;
        }
        audit.maintenance = CatalogAudit::Maintenance::Finish;
        ++audit.progress;
        return true;
    }
    snprintf(audit.dir, sizeof(audit.dir), "/DATALOG/%.8s", audit.days->name);
    audit.cursor.cluster = audit.days->cluster;
    audit.cursor.offset = 0;
    audit.listed = false;
    ++audit.progress;
    return true;
}

static void reconcile_in_standby() {
    if (segment_state.prefix[0]) return;
    if (!segment_state.audit && EdfCatalog::Sources::ready()) return;
    if (!segment_state.audit) {
        reset_audit();
        segment_state.audit = true;
    }
    if (!audit_can_continue()) {
        if (audit.maintenance != CatalogAudit::Maintenance::None) {
            // Leave STR free to reserve the card after recording. The cursor
            // still points at the observation or final commit to retry.
            SdStorage::cancel_acquire();
            audit.maintenance = CatalogAudit::Maintenance::None;
        }
        end_audit_read();
        return;
    }
    if (audit.retry_at && int32_t(millis() - audit.retry_at) < 0) return;
    audit.retry_at = 0;
    if (audit.revision != SdStorage::files_revision(SdStorage::FileScope::SessionFiles) ||
        audit.mount != SdStorage::mount_revision() || audit.epoch != SdStorage::card_epoch() ||
        EdfCatalog::Sources::stale())
        reset_audit();
    if (!audit.summary.turns) audit.summary.started_ms = millis();
    ++audit.summary.turns;
    const uint32_t started = millis();
    uint32_t rate;
    auto &s = audit.summary;
    if (s.log.sample(started, audit.root_done ? s.days : 0, rate)) {
        if (audit.root_done)
            Log::logf(CAT_EDF, LOG_INFO, "card scan days=%u/%u rate=%u days/h sessions=%u\n",
                      s.days, s.found_days, rate, s.sessions);
        else Log::logf(CAT_EDF, LOG_INFO, "card scan listing DATALOG found=%u total=unknown\n", s.found_days);
    }
    // Useful work gets one bounded turn, then STR and frame/control handling
    // run in the existing recorder loop. Denial ends the turn immediately.
    for (unsigned steps = 0; steps < 32 && uint32_t(millis() - started) < 100; ++steps) {
        if (!audit_can_continue()) break;
        const uint32_t before = audit.progress;
        if (!audit_slice()) {
            if (EdfCatalog::Sources::stale()) {
                reset_audit();
                break;
            }
            if (audit_can_continue()) {
                EdfCatalog::Sources::fail();
                audit.retry_at = millis() + 5000;
                post_error("recorder card scan deferred");
            }
            break;
        }
        if (audit.progress == before || !segment_state.audit) break;
    }
    end_audit_read(audit.retry_at != 0);
    if (!segment_state.audit) {
        const auto &s = audit.summary;
        const uint32_t wait_ms = s.admission_ms + s.retry_gap_ms;
        Log::logf(CAT_EDF, LOG_INFO,
                  "recorder card scan complete days=%u sessions=%u turns=%u elapsed_ms=%u wait_ms=%u\n",
                  s.days, s.sessions, s.turns, uint32_t(millis() - s.started_ms), wait_ms);
        if (AB_EDF_PROFILE_ENABLED || s.denied_begin || s.denied_idle || wait_ms >= 100)
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "card scan admission denied_begin=%u idle=%u calls_ms=%u retry_gap_ms=%u stack_free=%u\n",
                      s.denied_begin, s.denied_idle, s.admission_ms, s.retry_gap_ms,
                      unsigned(uxTaskGetStackHighWaterMark(nullptr)));
    }
}

static bool render_output_header(OutputFile &output, uint32_t records,
                                 size_t &written) {
    Air10Edf::HeaderInfo info = {
        recording_id,
        start_date,
        start_time,
        records,
    };
    return Air10Edf::render_header(*output.schema, info, header_buffer,
                                   header_capacity, written);
}

static void output_path(const OutputFile &output, const char *extension,
                         char (&path)[128]) {
    snprintf(path, sizeof(path), "%s/%s_%s.%s", session_directory,
             status.file_prefix, output.schema->suffix, extension);
}

static int open_segment_file(const char *path, int flags) {
    if (flags & (O_WRONLY | O_RDWR | O_CREAT)) SdStorage::invalidate_directory_cursor(path);
    char native[192];
    const char *mount = storage->mountpoint();
    if (!mount || !*mount || snprintf(native, sizeof(native), "%s%s", mount, path)
            >= static_cast<int>(sizeof(native))) return -1;
    return ::open(native, flags, 0666);
}

static bool write_synced(int fd, const uint8_t *bytes, size_t size) {
    return ::write(fd, bytes, size) == static_cast<ssize_t>(size) && ::fsync(fd) == 0;
}

static bool segment_template(size_t index, SegmentTemplate &t, bool save) {
    if (!segment_state.prefix[0] || index >= EdfCatalog::SESSION_FILE_COUNT) return false;
    const off_t at = sizeof(SegmentState) + index * sizeof(t);
    auto *bytes = reinterpret_cast<uint8_t *>(&t);
    const int fd = open_segment_file(segment_states[segment_state.sequence & 1],
                                     save ? O_WRONLY : O_RDONLY);
    if (fd < 0) return false;
    bool ok = ::lseek(fd, at, SEEK_SET) == at;
    if (ok && save) {
        t.sequence = segment_state.sequence;
        t.index = index;
        t.checksum = crc32_ieee(bytes, offsetof(SegmentTemplate, checksum));
        ok = write_synced(fd, bytes, sizeof(t));
    } else if (ok) {
        ok = ::read(fd, bytes, sizeof(t)) == sizeof(t) &&
            t.sequence == segment_state.sequence && t.index == index &&
            t.checksum == crc32_ieee(bytes, offsetof(SegmentTemplate, checksum));
    }
    return ::close(fd) == 0 && ok;
}

// The open-segment marker is the authority to repair this file. A final EDF
// found on an unfamiliar card is not sufficient evidence of ownership.
static bool repair_segment_file(const char *path, const char *crc_path, size_t index, bool &missing) {
    missing = false;
    int fd = open_segment_file(path, O_RDWR);
    if (fd < 0) {
        missing = errno == ENOENT;
        return missing;
    }
    SegmentTemplate t{};
    uint8_t *header = nullptr, *record = nullptr;
    uint32_t corrected = 0;
    bool ok = false;
    do {
        const off_t size = ::lseek(fd, 0, SEEK_END);
        if (size < 0 || ::lseek(fd, 0, SEEK_SET) != 0) break;
        if (!segment_template(index, t, false)) break;
        const uint32_t h = t.header_size, bytes = t.record_size;
        if (h < sizeof(t.sector) || h > RECOVERY_HEADER_MAX || bytes <= 2 || bytes > 65536) break;
        if (size < static_cast<off_t>(h)) { missing = ok = true; break; }
        // The old count is diagnostic only. Even a read error in sector zero
        // must not prevent seeking directly to the intact signal headers.
        char old_count[9]{};
        if (::lseek(fd, 236, SEEK_SET) != 236 || ::read(fd, old_count, 8) != 8) {
            old_count[0] = 0;
            ::close(fd);
            fd = open_segment_file(path, O_RDWR);
            if (fd < 0) break;
        }
        for (char &c : old_count) if (c && (c < ' ' || c > '~')) c = '?';
        if (::lseek(fd, sizeof(t.sector), SEEK_SET) != sizeof(t.sector)) break;
        header = static_cast<uint8_t *>(aircannect::Memory::alloc_large(h));
        if (!header) break;
        memcpy(header, t.sector, sizeof(t.sector));
        if (::read(fd, header + sizeof(t.sector), h - sizeof(t.sector)) !=
            static_cast<ssize_t>(h - sizeof(t.sector))) break;
        uint32_t signal_crc = 0;
        if (!parse_hex_value(reinterpret_cast<char *>(header + 21), 4, signal_crc) ||
            signal_crc != crc16_ccitt(header + 256, h - 256)) break;
        const size_t full = (size - h) / bytes;
        record = static_cast<uint8_t *>(aircannect::Memory::alloc_large(bytes));
        if (!record) break;
        uint32_t rest = crc32_ieee_update(crc32_ieee_initial(), header + 256, h - 256);
        off_t end = h;
        uint32_t records = 0;
        bool readable = true;
        while (size - end >= static_cast<off_t>(bytes)) {
            if (::read(fd, record, bytes) != static_cast<ssize_t>(bytes)) {
                readable = false;
                break;
            }
            const uint16_t expected = crc16_ccitt(record, bytes - 2);
            if (SdStorage::get_le16(record + bytes - 2) != expected) {
                if (records + 1 == full) break;
                record[bytes - 2] = expected & 255;
                record[bytes - 1] = expected >> 8;
                const off_t at = end + bytes - 2;
                if (::lseek(fd, at, SEEK_SET) != at ||
                    ::write(fd, record + bytes - 2, 2) != 2) { readable = false; break; }
                ++corrected;
            }
            rest = crc32_ieee_update(rest, record, bytes);
            end += bytes;
            ++records;
        }
        if (!readable || (end != size && ::ftruncate(fd, end) != 0) || ::fsync(fd) != 0 ||
            !Air10Edf::set_fixed_record_count(header, records) ||
            ::lseek(fd, 0, SEEK_SET) != 0 || !write_synced(fd, header, sizeof(t.sector))) break;
        uint8_t sidecar[8];
        SdStorage::put_le32(sidecar, crc32_ieee(header, 256));
        SdStorage::put_le32(sidecar + 4, crc32_ieee_finish(rest));
        int crc_fd = open_segment_file(crc_path, O_WRONLY | O_CREAT | O_TRUNC);
        if (crc_fd < 0) break;
        ok = write_synced(crc_fd, sidecar, sizeof(sidecar));
        ok = ::close(crc_fd) == 0 && ok;
        if (ok) {
            char partial[128];
            snprintf(partial, sizeof(partial), "%s.part", crc_path);
            if (storage->exists(partial)) ok = SdStorage::remove_file(partial);
        }
        if (ok) Log::logf(CAT_EDF, LOG_INFO, "%s: recovered %u records (header: %.8s)\n",
                          path, unsigned(records), old_count);
    } while (false);
    aircannect::Memory::free(record);
    aircannect::Memory::free(header);
    if (corrected) Log::logf(CAT_EDF, LOG_WARN, "%s: repaired %u record CRCs; payload unchanged\n",
                             path, unsigned(corrected));
    return ::close(fd) == 0 && ok;
}

static bool recover_open_segment() {
    if (!segment_state.prefix[0]) return true;
    bool complete = true;
    for (size_t index = 0; index < EdfCatalog::SESSION_FILE_COUNT; ++index) {
        const char *suffix = EdfCatalog::SESSION_SUFFIXES[index];
        char path[96], crc[96];
        snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.edf", segment_state.day,
                 segment_state.prefix, suffix);
        strcpy(crc, path);
        strcpy(crc + strlen(crc) - 3, "crc");
        bool missing;
        if (!repair_segment_file(path, crc, index, missing)) {
            status_error("open EDF recovery failed", path);
            return false;
        }
        complete &= !missing;
    }
    if (complete) {
        const auto known = EdfCatalog::lookup(segment_state.prefix);
        if (known == EdfCatalog::Lookup::Unavailable ||
            (known == EdfCatalog::Lookup::Missing &&
             recover_catalog_entry(segment_state.day, segment_state.prefix, 0, !journals_deferred)
                 != CatalogRecovery::Done)) return false;
    } else {
        Log::logf(CAT_EDF, LOG_WARN, "incomplete file set for %s, not catalogued\n", segment_state.prefix);
    }
    return save_segment_state("", "", segment_state.audit);
}

static bool open_output(OutputFile &output, const Air10Edf::Schema &schema) {
    output = {};
    output.schema = &schema;

    char path[128];
    output.fixed = static_cast<uint8_t *>(aircannect::Memory::alloc_large(256));
    if (!output.fixed) return false;
    output_path(output, "edf", path);
    size_t header_len = 0;
    if (!render_output_header(output, 0, header_len) ||
        !Air10Edf::set_fixed_record_count(header_buffer, -1)) return false;
    size_t index = 0;
    while (index < EdfCatalog::SESSION_FILE_COUNT &&
           strcmp(EdfCatalog::SESSION_SUFFIXES[index], schema.suffix)) ++index;
    SegmentTemplate t{};
    t.header_size = header_len;
    t.record_size = Air10Edf::record_size(schema);
    memcpy(t.sector, header_buffer, sizeof(t.sector));
    if (!SdStorage::record([&] {
        if (!segment_template(index, t, true)) return false;
        output.fd = open_segment_file(path, O_WRONLY | O_CREAT | O_EXCL);
        if (output.fd < 0) return false;
        output.created = true;
        return write_synced(output.fd, header_buffer, header_len);
    })) return false;
    memcpy(output.fixed, header_buffer, 256);
    output.rest_crc = crc32_ieee_update(
        crc32_ieee_initial(), header_buffer + 256, header_len - 256);
    output.open = true;
    return true;
}

static void trace_recorder_step(uint32_t &started, const char *operation, bool include_standby = false,
                                uint32_t warn_ms = PLD_SAMPLE_WINDOW_MS) {
    const uint32_t now = millis();
    const uint32_t elapsed = now - started;
    if (elapsed >= PLD_SAMPLE_WINDOW_MS &&
        (include_standby || __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE))) {
        if (elapsed >= warn_ms)
            Log::logf(CAT_EDF, LOG_WARN, "EDF recorder slow op=%s from=%lu elapsed=%lums\n",
                      operation, (unsigned long)started, (unsigned long)elapsed);
#if AB_EDF_PROFILE_ENABLED
        else
            Log::logf(CAT_EDF, LOG_DEBUG, "EDF recorder op=%s from=%lu elapsed=%lums\n",
                      operation, (unsigned long)started, (unsigned long)elapsed);
#endif
    }
    started = now;
}

static bool append_output_record(OutputFile &output,
                                 const uint8_t *data, size_t len) {
    if (output.failed || !output.open) return false;
    uint32_t started = millis();
    const off_t offset = Air10Edf::header_size(*output.schema) + output.records * len;
    // Keep the sample buffer until both the payload and count are durable.
    const bool saved = SdStorage::record([&] {
        if (::lseek(output.fd, offset, SEEK_SET) == offset &&
            write_synced(output.fd, data, len) &&
            Air10Edf::set_fixed_record_count(output.fixed, output.records + 1) &&
            ::lseek(output.fd, 0, SEEK_SET) == 0 &&
            write_synced(output.fd, output.fixed, 256)) return true;
        ::close(output.fd);
        output.fd = -1;
        return false;
    });
    if (!saved) {
        output.failed = true;
        output.open = false;
        status_error("SD record write failed", output.schema->suffix);
        return false;
    }
    output.rest_crc = crc32_ieee_update(output.rest_crc, data, len);
    output.records++;
    trace_recorder_step(started, output.schema->suffix);
    return true;
}

static bool finalize_output(OutputFile &output) {
    if (output.failed || !output.open) return false;
    const bool counted = output.records || (Air10Edf::set_fixed_record_count(output.fixed, 0) &&
        ::lseek(output.fd, 0, SEEK_SET) == 0 && write_synced(output.fd, output.fixed, 256));
    const int closed = ::close(output.fd);
    output.fd = -1;
    output.open = false;
    if (!counted || closed != 0) {
        status_error("EDF header finalization failed", output.schema->suffix);
        return false;
    }

    uint8_t sidecar[8];
    SdStorage::put_le32(sidecar, crc32_ieee(output.fixed, 256));
    SdStorage::put_le32(sidecar + 4, crc32_ieee_finish(output.rest_crc));
    char partial_path[128], final_path[128];
    output_path(output, "crc.part", partial_path);
    output_path(output, "crc", final_path);
    const int fd = open_segment_file(partial_path, O_CREAT | O_EXCL | O_WRONLY);
    const bool saved = fd >= 0 && write_synced(fd, sidecar, sizeof(sidecar));
    if (fd < 0 || ::close(fd) != 0 || !saved) {
        status_error("CRC sidecar write failed", output.schema->suffix);
        return false;
    }
    if (!storage->rename(partial_path, final_path)) {
        status_error("CRC sidecar rename failed", output.schema->suffix);
        return false;
    }
    return true;
}

static void close_output(OutputFile &output, bool remove_partial) {
    if (output.fd >= 0 || (remove_partial && output.created)) {
        SdStorage::record([&] {
            if (output.fd >= 0) ::close(output.fd);
            if (!remove_partial || !output.created) return true;
            char path[128];
            output_path(output, "edf", path);
            return SdStorage::remove_file(path);
        });
    }
    aircannect::Memory::free(output.fixed);
    output = {};
}

static bool initialize_accumulator(Accumulator &accumulator,
                                   const Air10Edf::Schema &schema) {
    accumulator = {};
    accumulator.sample_count = Air10Edf::numeric_sample_count(schema);
    accumulator.samples = static_cast<int16_t *>(
        aircannect::Memory::alloc_large((accumulator.sample_count + 1) * sizeof(int16_t)));
    if (!accumulator.samples) return false;
    memset(accumulator.samples, 0xFF,
           accumulator.sample_count * sizeof(int16_t));
    accumulator.initialized = true;
    return open_output(accumulator.output, schema);
}

static void release_accumulator(Accumulator &accumulator, bool remove_partial) {
    close_output(accumulator.output, remove_partial);
    aircannect::Memory::free(accumulator.samples);
    accumulator = {};
}

static bool write_current_record(Accumulator &accumulator) {
    static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
                  "EDF accumulator writes require little-endian samples");
    if (!accumulator.initialized) return false;
    const size_t bytes = accumulator.sample_count * sizeof(int16_t);
    uint8_t *record = reinterpret_cast<uint8_t *>(accumulator.samples);
    const uint16_t crc = crc16_ccitt(record, bytes);
    memcpy(record + bytes, &crc, sizeof(crc));
    if (!append_output_record(accumulator.output, record, bytes + sizeof(crc)))
        return false;
    memset(accumulator.samples, 0xFF,
           accumulator.sample_count * sizeof(int16_t));
    return true;
}

static bool advance_record(Accumulator &accumulator, uint32_t target) {
    if (!accumulator.initialized || target < accumulator.current_record)
        return false;
    if (target - accumulator.current_record > 1440) {
        status_error("record timeline jump too large");
        return false;
    }
    while (accumulator.current_record < target) {
        if (!write_current_record(accumulator)) return false;
        accumulator.current_record++;
    }
    return true;
}

static size_t signal_sample_offset(const Air10Edf::Schema &schema,
                                   uint8_t signal) {
    size_t offset = 0;
    for (uint8_t i = 0; i < signal; i++)
        offset += schema.signals[i].samples_per_record;
    return offset;
}

static int signal_index(const Air10Edf::Schema &schema, const char *label) {
    for (uint8_t i = 0; i + 1 < schema.signal_count; i++)
        if (strcmp(schema.signals[i].label, label) == 0) return i;
    return -1;
}

static void store_sample(Accumulator &accumulator, const char *label,
                         uint32_t record, uint16_t slot, int16_t value) {
    if (!advance_record(accumulator, record)) return;
    const Air10Edf::Schema &schema = *accumulator.output.schema;
    const int signal = signal_index(schema, label);
    if (signal < 0 || slot >= schema.signals[signal].samples_per_record) return;
    accumulator.samples[signal_sample_offset(schema, signal) + slot] = value;
}

static uint32_t relative_ms(uint32_t captured_ms) {
    return static_cast<uint32_t>(captured_ms - session_clock.captured_ms);
}

static bool advance_segment(uint32_t captured_ms);

static bool mean_mkp(uint32_t target_ms, int16_t &value) {
    if (!mkp_history) return false;
    uint32_t end = target_ms;
    int64_t weighted = 0;
    for (uint16_t i = 0; i < mkp_count; i++) {
        const auto &sample = mkp_history[(mkp_next + MKP_HISTORY_COUNT - 1 - i) %
                                          MKP_HISTORY_COUNT];
        const int32_t age = int32_t(target_ms - sample.sample_ms);
        if (age < 0) continue;
        // Bound sample-and-hold to two nominal periods; never bridge a stall.
        if (end - sample.sample_ms > 80) return false;
        const uint32_t begin = age >= MKP_WINDOW_MS
            ? target_ms - MKP_WINDOW_MS : sample.sample_ms;
        weighted += int64_t(sample.value) * (end - begin);
        if (age >= MKP_WINDOW_MS) {
            value = weighted / MKP_WINDOW_MS;
            return true;
        }
        end = begin;
    }
    return false;
}

static void store_mask_pressure() {
    // PLD can arrive before the last BRP slot in [target - 10 s, target).
    // At most one target can wait: BRP resyncs at 400 ms, PLD rows are 2 s apart.
    const uint32_t target = wave_clock.pending_mkp_ms;
    if (!target || wave_clock.relative_ms + 40 < target) return;
    wave_clock.pending_mkp_ms = 0;
    int16_t value = EDF_MISSING;
    (void)mean_mkp(session_clock.captured_ms + target, value);
    store_sample(pld, "MaskPress.2s", target / 60000, target % 60000 / 2000, value);
}

static void process_wave(const RawFrame &raw, const StreamSchema &schema,
                         const DecodedFrame &decoded) {
    const int32_t delay = sample_clock.delay_ms();
    const uint32_t sample_ms = relative_ms(raw.captured_ms) - delay;
    if (!wave_clock.initialized) {
        Log::logf(CAT_EDF, LOG_DEBUG,
                  "BRP first seq=%u rx=%lu relative=%lu payload=%.*s\n",
                  unsigned(decoded.sequence), (unsigned long)raw.captured_ms,
                  (unsigned long)sample_ms, int(raw.len), raw.payload);
        wave_clock.initialized = true;
        wave_clock.relative_ms = sample_ms;
    } else {
        const uint8_t delta = static_cast<uint8_t>(
            decoded.sequence - wave_clock.last_sequence);
        const uint32_t predicted = wave_clock.relative_ms +
                                   static_cast<uint32_t>(delta) * 40;
        const int32_t drift = static_cast<int32_t>(sample_ms - predicted);
        if (delta == 0) return;
        if (delta != 1) {
            portENTER_CRITICAL(&status_mux);
            const bool first = status.sequence_gaps++ == 0;
            portEXIT_CRITICAL(&status_mux);
            if (first) Log::logf(CAT_EDF, LOG_WARN,
                "BRP sequence discontinuity previous=%u current=%u delta=%u\n",
                unsigned(wave_clock.last_sequence), unsigned(decoded.sequence), unsigned(delta));
        }
        if (delta > 32 || drift > 400 || drift < -400) {
            Log::logf(CAT_EDF, LOG_DEBUG,
                      "BRP resync seq=%u delta=%u rx=%lu drift=%ld stk_ms=%ld\n",
                      unsigned(decoded.sequence), unsigned(delta),
                      (unsigned long)raw.captured_ms, (long)drift, (long)delay);
            wave_clock = {};
            wave_clock.initialized = true;
            wave_clock.relative_ms = sample_ms;
            mkp_count = mkp_next = 0;
        } else {
            if (wave_clock.check_drift(drift))
                Log::logf(CAT_EDF, LOG_WARN,
                          "TCE phase shift seq=%u rx=%lu residual_ms=%d stk_ms=%ld\n",
                          unsigned(decoded.sequence), (unsigned long)raw.captured_ms,
                          int(wave_clock.residual_ms), (long)delay);
            wave_clock.relative_ms = predicted;
        }
    }
    wave_clock.last_sequence = decoded.sequence;
    if (wave_clock.relative_ms >= segment_duration_ms) {
        if (sample_ms >= segment_duration_ms) return;
        wave_clock.relative_ms = sample_ms;
    }

    const uint32_t record = wave_clock.relative_ms / 60000;
    const uint16_t slot = (wave_clock.relative_ms % 60000) / 40;
    if (!slot && record && record % 5 == 0)
        Log::logf(CAT_EDF, LOG_DEBUG,
                  "TCE minute=%lu rx=%lu stk_ms=%ld residual_ms=%d\n",
                  (unsigned long)record, (unsigned long)raw.captured_ms,
                  (long)delay, int(wave_clock.residual_ms));
    int16_t value;
    if (decoded_value(schema, decoded, "RFL", value))
        store_sample(brp, "Flow.40ms", record, slot, value);
    if (decoded_value(schema, decoded, "MKP", value)) {
        store_sample(brp, "Press.40ms", record, slot, value);
        if (mkp_history && value >= 0) {
            const uint32_t position = session_clock.captured_ms + record * 60000 + slot * 40;
            bool replaced = false;
            if (mkp_count) {
                auto &last = mkp_history[(mkp_next + MKP_HISTORY_COUNT - 1) % MKP_HISTORY_COUNT];
                if (position == last.sample_ms) {
                    last.value = value;
                    replaced = true;
                } else if (int32_t(position - last.sample_ms) < 0) {
                    mkp_count = mkp_next = 0;
                }
            }
            if (!replaced) {
                mkp_history[mkp_next] = {position, value};
                mkp_next = (mkp_next + 1) % MKP_HISTORY_COUNT;
                if (mkp_count < MKP_HISTORY_COUNT) mkp_count++;
            }
        }
    }
    store_mask_pressure();
    if (decoded_value(schema, decoded, "TCV", value))
        store_sample(brp, "TrigCycEvt.40ms", record, slot, value);
}

static const TimedFrame *nearest_pbt(uint32_t target_ms) {
    const TimedFrame *nearest = nullptr;
    uint32_t distance = PBT_SAMPLE_WINDOW_MS + 1;
    for (uint8_t i = 0; i < pbt_sample_count; i++) {
        const int32_t offset = static_cast<int32_t>(pbt_samples[i].received_ms - target_ms);
        if (offset < -int32_t(PBT_SAMPLE_WINDOW_MS) ||
            offset > int32_t(PBT_SAMPLE_WINDOW_MS)) continue;
        const uint32_t candidate = offset < 0 ? -offset : offset;
        if (candidate < distance) {
            nearest = &pbt_samples[i];
            distance = candidate;
        }
    }
    return nearest;
}

static bool brh_inspiration(uint32_t target_ms, int16_t &value) {
    const StreamSchema *schema = stream_leases[4] >= 0 ? find_schema("BRH") : nullptr;
    if (!schema) return false;
    const TimedFrame *latest = nullptr;
    for (uint8_t i = 0; i < brh_sample_count; i++) {
        const auto &sample = brh_samples[i];
        if (int32_t(target_ms - sample.received_ms) < 0) continue;
        if (!latest || int32_t(sample.received_ms - latest->received_ms) > 0)
            latest = &sample;
    }
    if (!latest) return false;
    int16_t inspiration;
    if (!decoded_value(*schema, latest->frame, "INT", inspiration) || inspiration < 0)
        return false;
    // BRH is event-driven: a longer next breath does not invalidate the last INT.
    value = inspiration;
#if AB_EDF_PROFILE_ENABLED
    Log::logf(CAT_EDF, LOG_DEBUG, "PLD #INT target=%lu raw=%d brh_rx=%lu age=%lu\n",
              (unsigned long)target_ms, int(value), (unsigned long)latest->received_ms,
              (unsigned long)(target_ms - latest->received_ms));
#endif
    return true;
}

static bool decode_recording_frame(const RawFrame &raw, const char *tag,
                                   const StreamSchema *schema, DecodedFrame &decoded) {
    if (!schema || !Air10Stream::decode_frame(raw.payload, raw.len, *schema, decoded)) {
        portENTER_CRITICAL(&status_mux);
        const bool first = status.decode_errors++ == 0;
        portEXIT_CRITICAL(&status_mux);
        if (first) Log::logf(CAT_EDF, LOG_WARN,
            "Stream rejected tag=%s bytes=%u reason=%s\n",
            tag, unsigned(raw.len), schema ? "decode_failed" : "schema_missing");
        return false;
    }
    return true;
}

// RX only copies PBT. A slow card cannot delay the burst's choice of frame.
static void receive_pld_frames(TickType_t wait) {
    if (wait) vTaskDelay(wait);
    const auto *schema = find_schema("PBT");
    if (!schema) return;
    for (unsigned i = 0; i < PBT_SAMPLE_COUNT; ++i) {
        RawFrame raw;
        portENTER_CRITICAL(&pbt_mux);
        const uint32_t available = pbt_written - pbt_consumed;
        if (available) {
            if (available > PBT_SAMPLE_COUNT) pbt_consumed = pbt_written - PBT_SAMPLE_COUNT;
            raw = pbt_input[pbt_consumed % PBT_SAMPLE_COUNT];
            ++pbt_consumed;
        }
        portEXIT_CRITICAL(&pbt_mux);
        if (!available) break;
        DecodedFrame decoded;
        if (int32_t(raw.captured_ms - pld_origin) >= 0 &&
            decode_recording_frame(raw, "PBT", schema, decoded)) {
            pbt_samples[pbt_next_sample] = {raw.captured_ms, decoded};
            pbt_next_sample = (pbt_next_sample + 1) % PBT_SAMPLE_COUNT;
            if (pbt_sample_count < PBT_SAMPLE_COUNT) ++pbt_sample_count;
        }
    }
}

static void queue_pld_row(uint32_t target_ms, const PldRow &row) {
    // UART frames have at least a three-byte tag. Length zero is an internal
    // sample, ordered with BRP/BRH frames already received for this target.
    RawFrame raw{};
    raw.captured_ms = target_ms;
    memcpy(raw.payload, &row, sizeof(row));
    if (xQueueSend(raw_queue, &raw, 0) != pdTRUE) {
        portENTER_CRITICAL(&status_mux);
        ++status.raw_dropped;
        portEXIT_CRITICAL(&status_mux);
        Log::logf(CAT_EDF, LOG_WARN, "PLD row queue full target=%lu\n", (unsigned long)target_ms);
    }
}

static void sample_pld() {
    if (!__atomic_load_n(&pld_running, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) return;
    const uint32_t started_ms = millis();
    const uint32_t next = last_pld_slot == UINT32_MAX ? 1 : last_pld_slot + 1;
    const uint32_t lead_ms = PLD_SAMPLE_WINDOW_MS;
    const uint32_t elapsed_ms = started_ms - pld_origin;
    // The fallback sampler runs on every writer turn. Only apply a new
    // phase correction at the start of a burst, as in the dedicated task.
    if (elapsed_ms >= pld_duration ||
        elapsed_ms + lead_ms < next * 2000 + sample_clock.delay_ms()) return;

    portENTER_CRITICAL(&status_mux);
    const auto probe = latest_stk;
    portEXIT_CRITICAL(&status_mux);
    sample_clock.observe(probe);
    const int32_t delay = sample_clock.delay_ms();
    const uint32_t elapsed = elapsed_ms - delay;
    const uint32_t absolute_slot = (elapsed + lead_ms) / 2000;
    // A positive correction can move the start of this window one tick ahead.
    if (absolute_slot < next || absolute_slot * 2000 >= pld_duration ||
        absolute_slot * 2000 + delay >= pld_duration) return;
    if (absolute_slot > next)
        Log::logf(CAT_EDF, LOG_WARN, "PLD missed slots=%lu..%lu before slot=%lu elapsed=%lums\n",
                  (unsigned long)next, (unsigned long)(absolute_slot - 1),
                  (unsigned long)absolute_slot, (unsigned long)elapsed);
    last_pld_slot = absolute_slot;
    const uint32_t target_ms = pld_origin + absolute_slot * 2000 + delay;
    const StreamSchema *pbt_schema = __atomic_load_n(&pld_has_pbt, __ATOMIC_ACQUIRE)
        ? find_schema("PBT") : nullptr;
    TimedFrame selected_pbt = {};
    const TimedFrame *pbt = nullptr;
    bool pbt_after_target = false;
    auto collect_frames = [&](TickType_t wait = 0) {
        receive_pld_frames(wait);
        if (!__atomic_load_n(&pld_running, __ATOMIC_ACQUIRE) ||
            !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) {
            Log::logf(CAT_EDF, LOG_DEBUG, "PLD series slot=%lu interrupted\n",
                      (unsigned long)absolute_slot);
            return false;
        }
        if (int32_t(millis() - target_ms) >= 2000) {
            Log::logf(CAT_EDF, LOG_WARN, "PLD missed slot=%lu stalled_ms=%lu\n",
                      (unsigned long)absolute_slot, (unsigned long)(millis() - started_ms));
            return false;
        }
        for (uint8_t i = 0; pbt_schema && i < pbt_sample_count; i++) {
            const int32_t offset = int32_t(pbt_samples[i].received_ms - target_ms);
            if (offset >= 0 && offset <= PBT_SAMPLE_WINDOW_MS)
                pbt_after_target = true;
        }
        const TimedFrame *candidate = pbt_schema ? nearest_pbt(target_ms) : nullptr;
        if (candidate && (!pbt || abs(int32_t(candidate->received_ms - target_ms)) <
                                 abs(int32_t(pbt->received_ms - target_ms)))) {
            selected_pbt = *candidate;
            pbt = &selected_pbt;
        }
        return true;
    };

    constexpr size_t count = sizeof(pld_sources) / sizeof(pld_sources[0]);
    PldRow row;
    row.slot = absolute_slot;
    auto &values = row.values;
    uint32_t deferred = 0, polled = 0;
    uint8_t poll_count = 0;
    uint8_t queries = 0;
    [[maybe_unused]] uint8_t streamed = 0;
    if (!collect_frames()) return;
    for (size_t i = 0; i < count; i++) {
        values[i] = EDF_MISSING;
        const auto &source = pld_sources[i];
        if (signal_index(pld_layout, source.label) < 0) continue;
        if (source.pbt && pbt_schema && schema_has_field(*pbt_schema, source.tag)) {
            deferred |= uint32_t(1) << i;
            continue;
        }
        polled |= uint32_t(1) << i;
        poll_count++;
    }

    // Center fast reads where possible. Leave room before the deadline for
    // 80 ms replies, one interleaved health read and the 10 ms frame wait.
    const uint32_t spacing_ms = poll_count
        ? min(uint32_t(40), uint32_t(2 * PLD_SAMPLE_WINDOW_MS) / poll_count) : 0;
    constexpr int32_t slow_reply_ms = 80;
    const int32_t needed_lead = (poll_count + 1) * slow_reply_ms + 10 - PLD_SAMPLE_WINDOW_MS;
    const int32_t lead = min(int32_t(PLD_SAMPLE_WINDOW_MS),
                             std::max(int32_t(poll_count * spacing_ms / 2), needed_lead));
    uint32_t not_before = target_ms - lead;
    if (poll_count) {
        const uint32_t defer_at = not_before - Arbiter::AcquisitionWindow::lead_ms();
        Arbiter::AcquisitionWindow acquisition(target_ms + PLD_SAMPLE_WINDOW_MS, defer_at);
        for (size_t i = 0; i < count; i++) {
            if (!(polled & (uint32_t(1) << i))) continue;
            while (int32_t(millis() - not_before) < 0) {
                if (!collect_frames(pdMS_TO_TICKS(10))) return;
            }
            not_before += spacing_ms;
            const auto &source = pld_sources[i];
            (void)read_numeric_variable(source.tag, values[i], absolute_slot, target_ms, queries);
            if (!collect_frames()) return;
        }
    }

    // Bracket the PBT target before choosing nearest, even after a fast burst.
    // A stalled stream cannot hold the worker beyond its freshness window.
    while (int32_t(millis() - target_ms) < 0 ||
           (deferred && !pbt_after_target &&
            int32_t(millis() - target_ms) < PBT_SAMPLE_WINDOW_MS)) {
        if (!collect_frames(pdMS_TO_TICKS(20))) return;
    }

    // Freeze one frame for all covered fields; only failed fields need late G S.
    for (size_t i = 0; i < count; i++) {
        if (!(deferred & (uint32_t(1) << i))) continue;
        const auto &source = pld_sources[i];
        if (pbt && decoded_value(*pbt_schema, pbt->frame, source.tag, values[i]) &&
            values[i] >= 0) {
            streamed++;
        } else {
            values[i] = EDF_MISSING;
            Arbiter::AcquisitionWindow acquisition(target_ms + PLD_SAMPLE_WINDOW_MS);
            (void)read_numeric_variable(source.tag, values[i], absolute_slot, target_ms, queries);
            receive_pld_frames(0);
            if (!__atomic_load_n(&pld_running, __ATOMIC_ACQUIRE) ||
                !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) return;
        }
    }
    const uint32_t finished_ms = millis();
#if AB_EDF_PROFILE_ENABLED
    Log::logf(CAT_EDF, LOG_DEBUG,
              "PLD series slot=%lu target=%lu start=%lu end=%lu queries=%u pbt=%u pbt_rx=%lu\n",
              (unsigned long)absolute_slot, (unsigned long)target_ms,
              (unsigned long)started_ms, (unsigned long)finished_ms,
              unsigned(queries), unsigned(streamed),
              (unsigned long)(streamed ? pbt->received_ms : 0));
#endif
    // Do not publish an obsolete burst into a previous slot after a long stall.
    if (int32_t(finished_ms - target_ms) >= 2000) {
        Log::logf(CAT_EDF, LOG_WARN, "PLD missed slot=%lu before queue\n", (unsigned long)absolute_slot);
        return;
    }
    if (__atomic_load_n(&pld_running, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) queue_pld_row(target_ms, row);
}

static void store_pld_row(const RawFrame &raw) {
    // Queue latency may span another correction. MaskPress follows BRP
    // slots, while BRH arrivals use the burst's original ESP deadline.
    PldRow row;
    memcpy(&row, raw.payload, sizeof(row));
    const uint32_t elapsed = uint32_t(row.slot) * 2000;
    if (!elapsed || elapsed >= segment_duration_ms) return;
    const uint32_t record = row.slot / 30;
    const uint16_t slot = row.slot % 30;
    for (size_t i = 0; i < sizeof(pld_sources) / sizeof(pld_sources[0]); i++)
        store_sample(pld, pld_sources[i].label, record, slot, row.values[i]);
    wave_clock.pending_mkp_ms = elapsed;
    store_mask_pressure();
    int16_t inspiration = EDF_MISSING;
    (void)brh_inspiration(raw.captured_ms, inspiration);
    store_sample(pld, "Ti.2s", record, slot, inspiration);
}

static bool append_annotation(OutputFile &output, uint32_t onset,
                              uint32_t duration, const char *label) {
    uint8_t record[40];
    size_t written = 0;
    if (!Air10Edf::render_annotation_record(
            *output.schema, onset, duration, label,
            record, sizeof(record), written)) {
        status_error("annotation encoding failed");
        return false;
    }
    return append_output_record(output, record, written);
}

static void process_apnea(const RawFrame &raw, const StreamSchema &schema,
                          const DecodedFrame &decoded) {
    int16_t event_type = 0;
    int16_t duration = 0;
    if (!decoded_value(schema, decoded, "AET", event_type) || event_type == 0)
        return;
    (void)decoded_value(schema, decoded, "DUR", duration);
    const char *label = nullptr;
    switch (event_type) {
        case 1: label = "Hypopnea"; break;
        case 2: label = "Central Apnea"; break;
        case 3: label = "Obstructive Apnea"; break;
        case 4: label = "Apnea"; break;
        case 5: label = "Arousal"; break;
        default: return;
    }
    const uint32_t onset = relative_ms(raw.captured_ms) / 1000;
    const uint32_t safe_duration = duration > 0 ? duration : 0;
    Log::logf(CAT_EDF, LOG_DEBUG, "APN rx=%lu type=%d duration=%lu onset=%lu\n",
              (unsigned long)raw.captured_ms, int(event_type),
              (unsigned long)safe_duration, (unsigned long)onset);
    // Native EVE timestamps the reported event, without subtracting DUR.
    append_annotation(eve, onset, safe_duration, label);
}

static uint32_t csr_onset(const RawFrame &raw, int32_t event_time) {
    const uint32_t arrival = relative_ms(raw.captured_ms) / 1000;
    if (!session_clock.native_valid || event_time < 0 || event_time >= 86400)
        return arrival;
    // CET counts seconds from noon; the calendar anchor starts at midnight.
    int32_t candidate = static_cast<int32_t>(event_time) -
                        static_cast<int32_t>((session_clock.native_start + 43200) % 86400);
    while (candidate < 0) candidate += 86400;
    while (candidate + 43200 < static_cast<int32_t>(arrival)) candidate += 86400;
    while (candidate > static_cast<int32_t>(arrival) + 43200) candidate -= 86400;
    return candidate >= 0 ? static_cast<uint32_t>(candidate) : arrival;
}

static void process_csr(const RawFrame &raw, const StreamSchema &schema,
                        const DecodedFrame &decoded) {
    int16_t event_type = 0;
    int32_t event_time = -1;
    if (!decoded_value(schema, decoded, "CSR", event_type)) return;
    (void)decoded_value32(schema, decoded, "CET", event_time);
    const char *label = event_type == 1 ? "CSR Start" :
                        event_type == 2 ? "CSR End" : nullptr;
    if (label) append_annotation(csl, csr_onset(raw, event_time), 0, label);
}

static void process_raw_frame(const RawFrame &raw) {
    if (!status.active || !advance_segment(raw.captured_ms)) return;
    if (!raw.len) {
        store_pld_row(raw);
        return;
    }
    if (raw.len < 3) return;
    if (int32_t(raw.captured_ms - session_clock.captured_ms) < 0) {
        portENTER_CRITICAL(&status_mux);
        status.raw_dropped++;
        portEXIT_CRITICAL(&status_mux);
        return;
    }
    char tag[4] = {
        static_cast<char>(raw.payload[0]),
        static_cast<char>(raw.payload[1]),
        static_cast<char>(raw.payload[2]),
        0,
    };
    StreamSchema *schema = find_schema(tag);
    DecodedFrame decoded = {};
    if (!decode_recording_frame(raw, tag, schema, decoded)) return;

    if (strcmp(tag, wave_tag) == 0) process_wave(raw, *schema, decoded);
    else if (strcmp(tag, "APN") == 0) process_apnea(raw, *schema, decoded);
    else if (strcmp(tag, "CSN") == 0) process_csr(raw, *schema, decoded);
    else if (strcmp(tag, "BRH") == 0) {
        brh_samples[brh_next_sample] = {raw.captured_ms, decoded};
        brh_next_sample = (brh_next_sample + 1) % BRH_SAMPLE_COUNT;
        if (brh_sample_count < BRH_SAMPLE_COUNT) brh_sample_count++;
    }
}

static void drain_raw_frames(TickType_t wait) {
    RawFrame raw;
    if (xQueueReceive(raw_queue, &raw, wait) != pdTRUE) return;
    uint16_t processed = 0;
    do {
        if (status.active) process_raw_frame(raw);
    } while (++processed < raw_queue_capacity &&
             __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE) &&
             xQueueReceive(raw_queue, &raw, 0) == pdTRUE);
}

static void sample_oximetry() {
    if (!status.active) return;
    const uint32_t now = millis();
    const int32_t delay = sample_clock.delay_ms();
    const uint32_t elapsed = min(relative_ms(now) - delay, segment_duration_ms);
    const uint32_t last_slot = min(elapsed / 1000, (segment_duration_ms - 1) / 1000);
    uint32_t first_slot = last_oxi_slot == UINT32_MAX ? 0 : last_oxi_slot + 1;
    // Bounded catch-up after worker stalls; never rewrite a closed minute.
    first_slot = max(first_slot, max(sad.current_record * 60,
                                     last_slot > 2 ? last_slot - 2 : 0));
    for (uint32_t absolute_slot = first_slot; absolute_slot <= last_slot; absolute_slot++) {
        last_oxi_slot = absolute_slot;
        const uint32_t target_ms = session_clock.captured_ms + absolute_slot * 1000 + delay;
        oxi_reading_t reading;
        if (!OxiArbiter::snapshot_at(target_ms, reading) || !reading.valid ||
            int32_t(reading.timestamp_ms - session_clock.captured_ms) < 0 ||
            target_ms - reading.timestamp_ms > 2000) continue;
        // State at the boundary, not a future reading rounded down into this slot.
        const uint32_t record = absolute_slot / 60;
        const uint16_t slot = absolute_slot % 60;
        store_sample(sad, "Pulse.1s", record, slot, reading.pulse_bpm);
        store_sample(sad, "SpO2.1s", record, slot, reading.spo2);
    }
    (void)advance_record(sad, elapsed / 60000);
}

static bool frame_sink(const qframe_t *frame, void *) {
    if (!frame || frame->type != QFRAME_TYPE_L ||
        frame->payload_len < 3 || frame->payload_len > RAW_PAYLOAD_MAX) {
        return true;
    }

    if (!memcmp("PBT", frame->payload, 3)) {
        portENTER_CRITICAL(&pbt_mux);
        if (__atomic_load_n(&pld_has_pbt, __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&pld_running, __ATOMIC_ACQUIRE)) {
            auto &raw = pbt_input[pbt_written++ % PBT_SAMPLE_COUNT];
            raw.captured_ms = millis();
            raw.len = frame->payload_len;
            memcpy(raw.payload, frame->payload, raw.len);
        }
        portEXIT_CRITICAL(&pbt_mux);
        return true;
    }
    if (!capture_active) return true;
    const bool wanted = memcmp(wave_tag, frame->payload, 3) == 0 ||
                        (stream_leases[1] >= 0 && memcmp("APN", frame->payload, 3) == 0) ||
                        (stream_leases[2] >= 0 && memcmp("CSN", frame->payload, 3) == 0) ||
                        (stream_leases[4] >= 0 && memcmp("BRH", frame->payload, 3) == 0);
    if (!wanted) return true;

    RawFrame raw = {};
    raw.captured_ms = millis();
    raw.len = frame->payload_len;
    memcpy(raw.payload, frame->payload, frame->payload_len);
    if (xQueueSend(raw_queue, &raw, 0) != pdTRUE) {
        portENTER_CRITICAL(&status_mux);
        status.raw_dropped++;
        portEXIT_CRITICAL(&status_mux);
    }
    return true;
}

static void pld_task(void *) {
    for (;;) {
        sample_pld();
        const uint32_t elapsed = millis() - pld_origin;
        const uint32_t next = last_pld_slot == UINT32_MAX ? 1 : last_pld_slot + 1;
        const uint32_t target = next * 2000 + sample_clock.delay_ms();
        TickType_t delay = portMAX_DELAY;
        if (next * 2000 < pld_duration && target < pld_duration && elapsed < pld_duration &&
            __atomic_load_n(&pld_running, __ATOMIC_ACQUIRE)) {
            const uint32_t due = target - PLD_SAMPLE_WINDOW_MS;
            delay = due > elapsed ? std::max<TickType_t>(1, pdMS_TO_TICKS(due - elapsed)) : 1;
        }
        if (ulTaskNotifyTake(pdTRUE, delay)) break;
    }
    xSemaphoreGive(pld_done);
    vTaskSuspend(nullptr);
}

static void start_pld() {
    pld_origin = session_clock.captured_ms;
    sample_clock.start(pld_origin);
    pld_duration = Air10Clock::milliseconds_to_noon(session_clock.native_start);
    last_pld_slot = UINT32_MAX;
    pbt_sample_count = pbt_next_sample = 0;
    portENTER_CRITICAL(&pbt_mux);
    pbt_consumed = pbt_written;
    portEXIT_CRITICAL(&pbt_mux);
    __atomic_store_n(&pld_has_pbt, stream_leases[3] >= 0, __ATOMIC_RELEASE);
    if (!pld_done) pld_done = xSemaphoreCreateBinaryStatic(&pld_done_storage);
    for (const auto cap : {MALLOC_CAP_SPIRAM, MALLOC_CAP_INTERNAL}) {
        if (xTaskCreatePinnedToCoreWithCaps(pld_task, "edf_pld", 4096, nullptr, 3,
                &pld_task_handle, 1, cap | MALLOC_CAP_8BIT) == pdPASS) return;
    }
    pld_task_handle = nullptr;
    Log::logf(CAT_EDF, LOG_WARN, "PLD task unavailable; sampling on EDF writer\n");
}

static void stop_pld() {
    __atomic_store_n(&pld_running, false, __ATOMIC_RELEASE);
    __atomic_store_n(&pld_has_pbt, false, __ATOMIC_RELEASE);
    if (!pld_task_handle) return;
    xTaskNotifyGive(pld_task_handle);
    xSemaphoreTake(pld_done, portMAX_DELAY);
    Log::logf(CAT_EDF, LOG_INFO, "PLD sampler stack free=%u/4096\n",
              unsigned(uxTaskGetStackHighWaterMark(pld_task_handle)));
    vTaskDeleteWithCaps(pld_task_handle);
    pld_task_handle = nullptr;
}

static void release_streams(const ControlEvent *stop = nullptr) {
    stop_pld();
    if (stop) {
        // Finish queued rows with the segment's BRH lease and original stop boundary.
        RawFrame raw;
        while (xQueueReceive(raw_queue, &raw, 0) == pdTRUE) {
            if (int32_t(raw.captured_ms - stop->captured_ms) < 0)
                process_raw_frame(raw);
        }
    }
    for (LiveStream::internal_handle_t &lease : stream_leases) {
        if (lease >= 0) LiveStream::release_internal(lease);
        lease = -1;
    }
}

static void acquire_stream(uint8_t slot, const char *tag) {
    StreamSchema *schema = find_schema(tag);
    if (!schema || !schema->field_count) return;
    stream_leases[slot] = LiveStream::acquire_internal(tag);
    if (stream_leases[slot] < 0)
        Log::logf(CAT_EDF, LOG_WARN, "%s subscribe failed\n", tag);
}

static bool acquire_streams() {
    for (LiveStream::internal_handle_t &lease : stream_leases) lease = -1;
    acquire_stream(0, "TCE");
    if (stream_leases[0] < 0) return false;
    acquire_stream(1, "APN");
    acquire_stream(2, "CSN");
    acquire_stream(3, "PBT");
    __atomic_store_n(&pld_has_pbt, stream_leases[3] >= 0, __ATOMIC_RELEASE);
    acquire_stream(4, "BRH");
    return true;
}

static void clear_session_memory(bool remove_partial) {
    // Even failed unlink can leave new names before the saved directory cursor.
    if (remove_partial) {
        EdfCatalog::Sources::invalidate();
        SdStorage::invalidate_directory_cursor("/DATALOG");
    }
    release_accumulator(brp, remove_partial);
    release_accumulator(pld, remove_partial);
    release_accumulator(sad, remove_partial);
    close_output(eve, remove_partial);
    close_output(csl, remove_partial);
    aircannect::Memory::free(header_buffer);
    header_buffer = nullptr;
    header_capacity = 0;
    aircannect::Memory::free(mkp_history);
    mkp_history = nullptr;
    mkp_count = mkp_next = 0;
}

static bool anchor_session_clock(const ControlEvent &event) {
    session_clock = {};
    session_phase = {};
    session_clock.captured_ms = event.captured_ms;
    Air10Clock::Calendar native_now;
    uint32_t clock_ms = 0;
    session_clock.native_valid = Air10Clock::read(native_now, POLL_TIMEOUT_MS, &clock_ms);
    if (!session_clock.native_valid) {
        status_error("native clock unavailable");
        return false;
    }
    session_clock.native_start = Air10Clock::civil_seconds(native_now) -
        static_cast<uint32_t>(clock_ms - event.captured_ms) / 1000;
    if (Air10Clock::phase_anchor(session_phase)) {
        const int64_t start_ms = session_phase.native_at_ms(event.captured_ms);
        session_clock.native_start = start_ms / 1000;
        // Map the full-second header to the same monotonic origin for every file.
        const uint32_t fraction_ms = static_cast<uint32_t>(start_ms % 1000);
        session_clock.captured_ms = event.captured_ms - fraction_ms;
        Log::logf(CAT_EDF, LOG_DEBUG,
                  "clock phase offset=%lums uncertainty=%ums age=%lums\n",
                  (unsigned long)fraction_ms, unsigned(session_phase.uncertainty_ms),
                  (unsigned long)(clock_ms - session_phase.captured_ms));
    } else {
        Log::logf(CAT_EDF, LOG_DEBUG, "clock phase unavailable; using whole-second read\n");
    }
    Log::logf(CAT_EDF, LOG_DEBUG,
              "anchor start_ms=%lu clock_ms=%lu tic=%02d:%02d:%02d native=%lld\n",
              (unsigned long)event.captured_ms, (unsigned long)clock_ms,
              native_now.hour, native_now.minute, native_now.second,
              (long long)session_clock.native_start);
    const int64_t day = (session_clock.native_start - 43200) / 86400;
    if (day < 0x1000 || day >= 0xffff) {
        status_error("therapy day is outside Air10 range");
        return false;
    }
    session_native_day = static_cast<uint16_t>(day);
    return true;
}

static bool make_paths_and_metadata(const ControlEvent &event,
                                    uint16_t &mid, uint16_t &vid,
                                    bool rollover = false) {
    if (!rollover && !AirSenseState::identity(recording_identity)) {
        AirSenseState::request_refresh();
        status_error("device identity not ready");
        return false;
    }
    if (!rollover && !Air10Stream::snapshot(recording_identity.generation, stream_schemas)) {
        status_error("stream schemas not ready");
        return false;
    }
    if (!rollover && !anchor_session_clock(event)) return false;
    session_esp_start = WiFiSetup::wall_time_at(session_clock.captured_ms);
    const time_t civil = static_cast<time_t>(session_clock.native_start);
    struct tm start_tm;
    gmtime_r(&civil, &start_tm);
    snprintf(start_date, sizeof(start_date), "%02d.%02d.%02d",
             start_tm.tm_mday, start_tm.tm_mon + 1,
             (start_tm.tm_year + 1900) % 100);
    snprintf(start_time, sizeof(start_time), "%02d.%02d.%02d",
             start_tm.tm_hour, start_tm.tm_min, start_tm.tm_sec);

    const time_t day_civil = int64_t(Air10Clock::therapy_day(civil)) * 86400;
    struct tm therapy_tm;
    gmtime_r(&day_civil, &therapy_tm);
    char therapy_day[9];
    snprintf(therapy_day, sizeof(therapy_day), "%04d%02d%02d",
             therapy_tm.tm_year + 1900, therapy_tm.tm_mon + 1,
             therapy_tm.tm_mday);
    char prefix[16];
    snprintf(prefix, sizeof(prefix), "%04d%02d%02d_%02d%02d%02d",
             start_tm.tm_year + 1900, start_tm.tm_mon + 1, start_tm.tm_mday,
             start_tm.tm_hour, start_tm.tm_min, start_tm.tm_sec);

    snprintf(session_directory, sizeof(session_directory),
             "/DATALOG/%s", therapy_day);

    portENTER_CRITICAL(&status_mux);
    strncpy(status.therapy_day, therapy_day, sizeof(status.therapy_day));
    strncpy(status.file_prefix, prefix, sizeof(status.file_prefix));
    portEXIT_CRITICAL(&status_mux);

    mid = recording_identity.mid;
    vid = recording_identity.vid;
    snprintf(recording_id, sizeof(recording_id),
             "Startdate %02d-%s-%04d X X X SRN=%s  MID=%u  VID=%u",
             start_tm.tm_mday, MONTH_NAMES[start_tm.tm_mon],
             start_tm.tm_year + 1900, recording_identity.srn, mid, vid);
    return true;
}

static bool allocate_session_buffers(const Air10Edf::Schema &brp_schema,
                                     const Air10Edf::Schema &pld_schema) {
    header_capacity = Air10Edf::header_size(pld_schema);
    const size_t brp_header = Air10Edf::header_size(brp_schema);
    if (brp_header > header_capacity) header_capacity = brp_header;
    header_buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(header_capacity));

    if (!header_buffer) return false;

    mkp_history = static_cast<PressureSample *>(aircannect::Memory::alloc_large(
        MKP_HISTORY_COUNT * sizeof(PressureSample)));
    if (!mkp_history) return false;

    if (!initialize_accumulator(brp, brp_schema) ||
        !initialize_accumulator(pld, pld_schema) ||
        !initialize_accumulator(sad, Air10Edf::sad_schema()) ||
        !open_output(eve, Air10Edf::eve_schema()) ||
        !open_output(csl, Air10Edf::csl_schema())) {
        return false;
    }
    return append_annotation(eve, 0, 0, "Recording starts") &&
           append_annotation(csl, 0, 0, "Recording starts");
}

static void discard_pending() {
    bool removed = false;
    if (EdfPending::Store::erase(*storage, status.file_prefix, removed) && removed) {
        portENTER_CRITICAL(&status_mux);
        if (status.pending_str) status.pending_str--;
        portEXIT_CRITICAL(&status_mux);
    }
}

static bool claim_segment() {
    SdStorage::invalidate_directory_cursor("/DATALOG");
    if (!storage->exists("/DATALOG") && !storage->mkdir("/DATALOG")) {
        status_error("cannot create DATALOG");
        return false;
    }
    if (!storage->exists(session_directory) &&
        !storage->mkdir(session_directory)) {
        status_error("cannot create therapy-day directory");
        return false;
    }

    char path[80], part[88], backup[88];
    pending_path(status.file_prefix, path, sizeof(path));
    snprintf(part, sizeof(part), "%s.part", path);
    snprintf(backup, sizeof(backup), "%s.bak", path);
    if (storage->exists(path) || storage->exists(part) || storage->exists(backup)) return false;
    if (!EdfPending::Store::prepare_recording(*storage, status.file_prefix)) return false;
    EdfPending::Record previous;
    if (EdfPending::Store::read(*storage, status.file_prefix, previous) != StorageMonths::State::Missing)
        return false;
    if (segment_state.prefix[0] ||
        EdfCatalog::lookup(status.file_prefix) != EdfCatalog::Lookup::Missing) return false;
    // Check the entire group before claiming this prefix, not one file at a time.
    for (const char *suffix : EdfCatalog::SESSION_SUFFIXES) {
        for (const char *ext : {"edf", "crc", "edf.part", "crc.part"}) {
            snprintf(path, sizeof(path), "%s/%s_%s.%s", session_directory,
                     status.file_prefix, suffix, ext);
            errno = 0;
            if (storage->exists(path) || (errno && errno != ENOENT)) return false;
        }
    }
    if (!save_segment_state(status.therapy_day, status.file_prefix, segment_state.audit))
        return false;
    // Persist intent before any EDF can be recovered and catalogued after reset.
    if (!save_pending(recording_identity)) {
        discard_pending();
        (void)save_segment_state("", "", segment_state.audit);
        return false;
    }
    return true;
}

static void abandon_segment() {
    clear_session_memory(true);
    SdStorage::record([] {
        discard_pending();
        return save_segment_state("", "", segment_state.audit);
    });
}

static bool begin_segment_files(const Air10Edf::Schema &brp_schema,
                                const Air10Edf::Schema &pld_schema) {
    if (!SdStorage::record([] { return claim_segment(); })) return false;
    if (allocate_session_buffers(brp_schema, pld_schema)) return true;
    abandon_segment();
    return false;
}

static void reset_session_state() {
    segment_duration_ms = Air10Clock::milliseconds_to_noon(session_clock.native_start);
    wave_clock = {};
    brh_sample_count = 0;
    brh_next_sample = 0;
    mkp_count = mkp_next = 0;
    last_oxi_slot = UINT32_MAX;
    xQueueReset(raw_queue);
}

static EdfCatalog::SessionMetadata session_metadata(uint8_t finalized_mask = 0) {
    EdfCatalog::SessionMetadata metadata = {};
    memcpy(metadata.therapy_day, status.therapy_day, sizeof(metadata.therapy_day));
    memcpy(metadata.file_prefix, status.file_prefix, sizeof(metadata.file_prefix));
    metadata.start_seconds = session_clock.native_start;
    metadata.esp_start = session_esp_start;
    uint32_t coverage = 0;
    size_t i = 0;
    for (const OutputFile *output : {&brp.output, &pld.output, &sad.output, &eve, &csl}) {
        const uint8_t bit = 1u << i;
        if (output->created && output->schema) {
            uint32_t size = Air10Edf::header_size(*output->schema) +
                output->records * Air10Edf::record_size(*output->schema);
            if (!output->open && !(finalized_mask & bit)) {
                // A failed write can leave a short tail; report the remaining
                // file rather than pretending it has only complete records.
                char path[128];
                output_path(*output, "edf", path);
                if (!SdStorage::record([&] {
                    fs::File file = storage->open(path, FILE_READ);
                    if (!file || file.isDirectory()) return false;
                    size = file.size();
                    file.close();
                    return true;
                })) { ++i; continue; }
            }
            metadata.files_mask |= bit;
            metadata.file_sizes[i] = size;
            if (i < 3) coverage = max(coverage,
                output->records * output->schema->record_duration_seconds);
        }
        ++i;
    }
    constexpr uint8_t all_files = (1u << EdfCatalog::SESSION_FILE_COUNT) - 1;
    metadata.closed = finalized_mask == all_files && metadata.files_mask == all_files;
    if (metadata.closed)
        metadata.end_seconds = metadata.start_seconds + coverage;
    return metadata;
}

static void start_session(const ControlEvent &event, bool rollover = false) {
    __atomic_store_n(&therapy_start_pending, false, __ATOMIC_RELEASE);
    if (rollover ? !waiting_for_day : status.active) return;
    next_start_ms = millis() + 5000;
    if (!SdStorage::local_access_allowed() || !storage_ready ||
        !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE) ||
        Arbiter::get_state() != SYS_THERAPY || AirSenseState::rop() != 1) return;
    portENTER_CRITICAL(&status_mux);
    const uint32_t mask_on_ms = therapy_on_capture_ms;
    portEXIT_CRITICAL(&status_mux);
    if (int32_t(event.captured_ms - mask_on_ms) < 0) return;
    uint16_t mid = 0;
    uint16_t vid = 0;
    portENTER_CRITICAL(&status_mux);
    status.last_error[0] = 0;
    portEXIT_CRITICAL(&status_mux);
    uint32_t started = millis();
    if (rollover) {
        // Keep the original civil/monotonic mapping. Start all channels at
        // the second of the confirmed ZLE, even when it is several seconds late.
        const uint32_t seconds = relative_ms(event.captured_ms) / 1000;
        session_clock.captured_ms += seconds * 1000;
        session_clock.native_start += seconds;
        session_native_day = Air10Clock::therapy_day(session_clock.native_start);
    }
    if (!make_paths_and_metadata(event, mid, vid, rollover)) return;
    trace_recorder_step(started, "session_clock", false, SESSION_WARN_MS);
    const StreamSchema *tce_schema = find_schema("TCE");
    const bool tcv = tce_schema && schema_has_field(*tce_schema, "TCV");
    const Air10Edf::Schema &brp_layout = Air10Edf::brp_schema(tcv);
    const StreamSchema *brh_schema = find_schema("BRH");
    pld_layout = Air10Edf::pld_schema(
        brh_schema && schema_has_field(*brh_schema, "INT"),
        brh_schema && schema_has_field(*brh_schema, "EXT"), pld_signals);

    reset_session_state();
    portENTER_CRITICAL(&status_mux);
    const bool start_current = mask_on_ms == therapy_on_capture_ms &&
        __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE);
    latest_stk = {0, session_clock.captured_ms};
    __atomic_store_n(&pld_running, start_current, __ATOMIC_RELEASE);
    if (start_current) status.raw_dropped = status.decode_errors = 0;
    portEXIT_CRITICAL(&status_mux);
    if (!start_current) return;
    // At noon the streams are already subscribed. Queue the new segment's
    // frames while the SD worker creates its files.
    if (rollover) capture_active = true;
    start_pld();
    if (!rollover && !SdStorage::acquire(session_native_day)) {
        stop_pld();
        if (SdStorage::local_access_allowed()) status_error("storage busy at recording start");
        return;
    }
    recording_storage_owned = true;
    if (!rollover && !acquire_streams()) {
        release_streams();
        status_error("TCE subscription failed");
        recording_storage_owned = false;
        SdStorage::release();
        return;
    }
    trace_recorder_step(started, "card_and_streams", false, SESSION_WARN_MS);
    const bool opened = begin_segment_files(brp_layout, pld_layout);
    if (!opened) status_error("session buffer or file initialization failed");
    trace_recorder_step(started, "segment_files", false, SESSION_WARN_MS);
    portENTER_CRITICAL(&status_mux);
    const bool same_therapy = mask_on_ms == therapy_on_capture_ms;
    portEXIT_CRITICAL(&status_mux);
    if (!opened || !same_therapy || !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE) ||
        Arbiter::get_state() != SYS_THERAPY || AirSenseState::rop() != 1) {
        capture_active = false;
        if (rollover) {
            // The session still owns both resources. Its stop releases them once.
            request_stop();
        } else {
            release_streams();
        }
        if (opened) abandon_segment();
        if (!rollover) {
            recording_storage_owned = false;
            SdStorage::release();
        }
        return;
    }

    portENTER_CRITICAL(&status_mux);
    recording_therapy_on_ms = mask_on_ms;
    status.active = true;
    status.post_processing = false;
    status.sequence_gaps = 0;
    status.write_errors = 0;
    status.post_errors = 0;
    status.brp_records = 0;
    status.pld_records = 0;
    status.sad_records = 0;
    status.eve_records = 1;
    status.csl_records = 1;
    portEXIT_CRITICAL(&status_mux);

    waiting_for_day = false;
    if (!rollover) {
        TaskCoordination::runtime.recording(true);
        ExportSync::recording_started();
    }
    capture_active = true;
    OxiLive::start_segment(session_clock.captured_ms, session_clock.native_start, session_esp_start);
    EdfCatalog::publish_session(session_metadata());
    Log::logf(CAT_EDF, LOG_INFO,
              "%s %s/%s MID=%u VID=%u\n", rollover ? "noon rollover" : "recording",
              status.therapy_day, status.file_prefix, mid, vid);
}

static void update_record_status() {
    portENTER_CRITICAL(&status_mux);
    const bool changed = status.brp_records != brp.output.records ||
        status.pld_records != pld.output.records || status.sad_records != sad.output.records ||
        status.eve_records != eve.records || status.csl_records != csl.records;
    status.brp_records = brp.output.records;
    status.pld_records = pld.output.records;
    status.sad_records = sad.output.records;
    status.eve_records = eve.records;
    status.csl_records = csl.records;
    portEXIT_CRITICAL(&status_mux);
    if (changed) EdfCatalog::publish_session(session_metadata());
}

static void close_segment(uint32_t captured_ms) {
    // Count complete sampling minutes. At a boundary a BRP frame can
    // already have committed a minute just before the stop reply.
    const uint32_t elapsed = relative_ms(captured_ms) - sample_clock.delay_ms();
    const uint32_t records = std::max({min(elapsed, segment_duration_ms) / 60000,
        brp.output.records, pld.output.records, sad.output.records});
    bool complete = advance_record(brp, records);
    complete = advance_record(pld, records) && complete;
    complete = advance_record(sad, records) && complete;
    update_record_status();

    // Attempt every finalization even after an earlier output failed.
    uint8_t finalized_mask = 0, bit = 1;
    for (OutputFile *output : {&brp.output, &pld.output, &sad.output, &eve, &csl}) {
        if (SdStorage::record([&] { return finalize_output(*output); })) finalized_mask |= bit;
        else complete = false;
        bit <<= 1;
    }
    const EdfCatalog::SessionMetadata metadata = session_metadata(finalized_mask);
    Status finished;
    portENTER_CRITICAL(&status_mux);
    finished = status;
    portEXIT_CRITICAL(&status_mux);
    complete = complete && !finished.write_errors;
    clear_session_memory(false);

    EdfCatalog::Entry catalog_entry;
    complete = complete && SdStorage::record([&] {
        return commit_session_catalog(catalog_entry) &&
            save_segment_state("", "", segment_state.audit);
    });
    auto published = metadata;
    published.closed = complete;
    if (!complete) published.end_seconds = 0;
    EdfCatalog::publish_session(published);
    if (complete) {
        EdfReport::session_closed(session_native_day);
        ExportSync::recording_closed(catalog_entry);
    } else storage_ready = false;
    const bool gaps = finished.raw_dropped || finished.decode_errors || finished.sequence_gaps;
    Log::logf(CAT_EDF, !complete ? LOG_ERROR : gaps ? LOG_WARN : LOG_INFO,
              "%s %s drops=%u decode=%u seq_gaps=%u\n",
              !complete ? "incomplete" : gaps ? "complete with gaps" : "complete",
              finished.file_prefix, finished.raw_dropped, finished.decode_errors,
              finished.sequence_gaps);
    Log::logf(CAT_EDF, LOG_DEBUG, "records BRP=%u PLD=%u SAD=%u EVE=%u CSL=%u"
              " stk_probes=%u stk_ms=%ld tce_residual_ms=%d\n",
              finished.brp_records, finished.pld_records,
              finished.sad_records, finished.eve_records, finished.csl_records,
              sample_clock.probes(), (long)sample_clock.delay_ms(), int(wave_clock.residual_ms));
}

static bool advance_segment(uint32_t captured_ms) {
    if (waiting_for_day) return false;
    if (int32_t(captured_ms - session_clock.captured_ms) < 0) return true;
    if (relative_ms(captured_ms) < segment_duration_ms) return true;

    // A stop can arrive while the writer waits for a frame. Let stop_session
    // close at the earlier of that timestamp and noon, also during its drain.
    if (!capture_active || !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) return false;
    capture_active = false;
    stop_pld();
    const uint32_t boundary = session_clock.captured_ms + segment_duration_ms;
    close_segment(boundary);
    OxiLive::end_segment(boundary);
    waiting_for_day = true;
    next_recording_state_ms = 0;
    if (segment_state.prefix[0]) request_stop();  // Keep the failed close for recovery.
    return false;
}

static void stop_session(const ControlEvent &event) {
    if (!status.active) return;
    uint32_t started = millis();
    capture_active = false;
    release_streams(waiting_for_day ? nullptr : &event);
    trace_recorder_step(started, "release_streams", true);
    if (!waiting_for_day) {
        const uint32_t elapsed = min(relative_ms(event.captured_ms), segment_duration_ms);
        const uint32_t end = session_clock.captured_ms + elapsed;
        close_segment(end);
        OxiLive::end_segment(end);
    }
    waiting_for_day = false;
    trace_recorder_step(started, "close_segment", true, SESSION_WARN_MS);

    portENTER_CRITICAL(&status_mux);
    status.active = false;
    // Keep clock synchronization out of the gap before the first STR check.
    status.post_processing = true;
    portEXIT_CRITICAL(&status_mux);
    if (recording_storage_owned) {
        SdStorage::record([] { SdStorage::refresh_usage(); return true; });
        SdStorage::release();
    }
    recording_storage_owned = false;
    next_pending_ms = 0;
    pending_retry_delay_ms = 0;
    next_start_ms = 0;
    trace_recorder_step(started, "release_storage", true);
}

struct StrCollected {
    uint16_t day = 0;
    uint32_t device = 0, generation = 0, files = 0;
    uint32_t clock = 0;
    uint8_t *record = nullptr;
    StrReadTrace trace;
    StrReadCursor cursor;
    bool ready = false;
    bool cache_checked = false, cache_hit = false, force_full_read = false;
    bool published = false, generation_checked = false, metadata_pending = false;
    uint64_t epoch = 0;
    uint32_t mount = 0, str_revision = 0, catalog_generation = 0;
    uint8_t *identification = nullptr;
    size_t identification_size = 0;
    char pending_prefix[16] = {};

    bool current(const AirSenseState::Identity &identity) const {
        return day && device == identity.generation &&
            device == AirSenseState::identity_generation() &&
            epoch == SdStorage::card_epoch() && mount == SdStorage::mount_revision() &&
            files == SdStorage::files_revision(SdStorage::FileScope::Recording) &&
            str_revision == SdStorage::files_revision(SdStorage::FileScope::Str) &&
            clock == __atomic_load_n(&clock_write_generation, __ATOMIC_ACQUIRE);
    }
};
static StrCollected str_collected;

static void clear_str_collection() {
    aircannect::Memory::free(str_collected.identification);
    aircannect::Memory::free(str_collected.record);
    aircannect::Memory::free(str_collected.cursor.samples);
    str_collected = {};
}

static bool ensure_identification(const AirSenseState::Identity &identity) {
    auto &collected = str_collected;
    if (identification_verified && identification_device == identity.generation &&
        identification_epoch == SdStorage::card_epoch() &&
        identification_mount == SdStorage::mount_revision() &&
        identification_files == SdStorage::files_revision(SdStorage::FileScope::Recording)) return true;
    if (!collected.identification) {
        if (!SdStorage::try_acquire(true)) { post_processing_yielded = true; return false; }
        const bool current = identification_verified && identification_device == identity.generation &&
            storage->exists("/Identification.tgt") && storage->exists("/Identification.crc");
        if (current) {
            identification_epoch = SdStorage::card_epoch();
            identification_mount = SdStorage::mount_revision();
            identification_files = SdStorage::files_revision(SdStorage::FileScope::Recording);
        }
        SdStorage::release();
        SdStorage::finish_maintenance();
        if (current) return true;
        if (!collect_identification(identity, collected.identification, collected.identification_size)) {
            aircannect::Memory::free(collected.identification);
            collected.identification = nullptr;
            return false;
        }
    }
    if (post_processing_cancelled() || !collected.current(identity)) return false;
    if (!SdStorage::try_acquire(true)) { post_processing_yielded = true; return false; }
    const bool success = !post_processing_cancelled() && collected.current(identity) &&
        write_identification(collected.identification, collected.identification_size);
    if (success) {
        identification_epoch = SdStorage::card_epoch();
        identification_mount = SdStorage::mount_revision();
        identification_files = SdStorage::files_revision(SdStorage::FileScope::Recording);
        collected.files = identification_files;
    }
    SdStorage::release();
    SdStorage::finish_maintenance();
    if (success) {
        identification_device = identity.generation;
        identification_crc = crc32_ieee(collected.identification, collected.identification_size);
        identification_verified = true;
    }
    aircannect::Memory::free(collected.identification);
    collected.identification = nullptr;
    collected.identification_size = 0;
    return success;
}

static bool refresh_str_day(uint16_t day, uint32_t generation,
                             const AirSenseState::Identity &identity,
                             bool required, const char *reason, bool compare_saved = false) {
    const time_t civil = int64_t(day) * 86400;
    struct tm date;
    gmtime_r(&civil, &date);
    char day_text[9];
    snprintf(day_text, sizeof(day_text), "%04d%02d%02d",
             date.tm_year + 1900, date.tm_mon + 1, date.tm_mday);
    if (str_collected.day && (str_collected.day != day ||
        str_collected.generation != generation || !str_collected.current(identity))) {
        clear_str_collection();
        SdStorage::cancel_acquire();
    }
    if (!str_collected.day) {
        str_collected.day = day;
        str_collected.device = identity.generation;
        str_collected.generation = generation;
        str_collected.files = SdStorage::files_revision(SdStorage::FileScope::Recording);
        str_collected.str_revision = SdStorage::files_revision(SdStorage::FileScope::Str);
        str_collected.epoch = SdStorage::card_epoch();
        str_collected.mount = SdStorage::mount_revision();
        str_collected.clock = __atomic_load_n(&clock_write_generation, __ATOMIC_ACQUIRE);
    }
    session_native_day = day;
    auto &trace = str_collected.trace;
    auto &record = str_collected.record;
    const uint32_t read_started = millis();
    if (!ensure_identification(identity)) {
        if (!post_processing_yielded) str_results.clear();
        return false;
    }
    if (!str_results.current(identity.generation, generation)) str_results.clear();
    if (!str_collected.cache_checked) {
        const auto cached = str_results.state(day);
        if (cached == StrResultCache::State::Accepted) {
            const size_t size = Air10Edf::record_size(Air10Edf::str_schema());
            if (!record) record = static_cast<uint8_t *>(aircannect::Memory::alloc_large(size));
            if (!record) { str_results.clear(); return false; }
            if (!SdStorage::try_acquire(true)) { post_processing_yielded = true; return false; }
            uint16_t last = 0, gap = UINT16_MAX;
            const auto local = read_local_str(day, record, last, gap);
            SdStorage::release();
            SdStorage::finish_maintenance();
            if (local == LocalStrRead::Cancelled) {
                if (!AirSenseState::device_standby()) str_results.clear();
                return false;
            }
            str_collected.cache_hit = local == LocalStrRead::Ready && str_results.matches(day, record, size);
            if (!str_collected.cache_hit) {
                str_collected.force_full_read = true;
                if (local == LocalStrRead::Failed) str_results.clear();
                else str_results.forget(day);
                aircannect::Memory::free(record);
                record = nullptr;
            }
        } else str_collected.cache_hit = cached == StrResultCache::State::Absent;
        str_collected.cache_checked = true;
        if (str_collected.cache_hit) {
            str_collected.ready = true;
            str_collected.cursor.unchanged = record != nullptr;
            trace.result = record ? "cached" : "cached_absent";
            trace.generation = generation;
            // Routine cache hits are bracketed by the pass's ZEN reads. Pending
            // journals still require their existing post-publication check.
            str_collected.generation_checked = !required && !status.pending_str;
        }
    }
    if (!str_collected.ready && !str_collected.metadata_pending) {
        str_collected.ready = collect_str_summary(record, generation, trace,
            str_collected.cursor, compare_saved && !required && !str_collected.force_full_read);
        if (post_processing_yielded && !strcmp(trace.result, "read_failed"))
            trace.result = "interrupted";
        if ((required && AB_EDF_PROFILE_ENABLED) ||
            (!str_collected.ready && (required || !post_processing_yielded))) {
            const bool observed = trace.generation_read && (str_collected.ready ||
                !strcmp(trace.result, "ZEN_changed") || !strcmp(trace.result, "interrupted"));
            Log::logf(CAT_EDF, LOG_DEBUG,
                "STR %s read day=%s result=%s ZEN=%lu->%lld yielded=%u elapsed_ms=%lu probes=%u\n",
                reason, day_text, trace.result, (unsigned long)generation,
                observed ? static_cast<long long>(trace.generation) : -1LL, unsigned(post_processing_yielded),
                (unsigned long)(millis() - trace.started_ms), unsigned(trace.probes));
        }
        if (!str_collected.ready && !post_processing_yielded) str_results.clear();
    }
    if (!str_collected.ready) {
        if (trace.generation_read && trace.generation != generation) {
            clear_str_collection();
            post_processing_yielded = true;
            return false;
        }
        if (post_processing_yielded) return false;
        str_collected.metadata_pending = true;
    }
    // A denied write resumes here with its bytes and pre-write ZEN intact.
    // Never consume its reservation for a preliminary snapshot or UART probe.
    if (post_processing_cancelled()) return false;
    const uint32_t read_ms = millis() - read_started;
    uint32_t sd_ms = 0;
    bool success = true, summary_ready = str_collected.ready;
    bool file_changed = false;
    if (!str_collected.published) {
        const uint32_t publish_started = millis();
        if (!SdStorage::try_acquire(true)) { post_processing_yielded = true; return false; }
        if (!str_collected.current(identity) || post_processing_cancelled()) {
            SdStorage::release();
            SdStorage::finish_maintenance();
            clear_str_collection();
            post_processing_yielded = true;
            return false;
        }
        EdfCatalog::Entry *entries = nullptr;
        uint32_t count = 0;
        const bool valid = EdfCatalog::snapshot_day(day_text, entries, count);
        if (!valid || (required && !count)) {
            aircannect::Memory::free(entries);
            SdStorage::release();
            SdStorage::finish_maintenance();
            if (valid) post_error("STR pending recording missing from catalog");
            return false;
        }
        uint32_t latest_index = 0;
        for (uint32_t i = 1; i < count; ++i)
            if (strcmp(entries[i].file_prefix, entries[latest_index].file_prefix) > 0) latest_index = i;
        EdfCatalog::Entry standalone = {};
        memcpy(standalone.therapy_day, day_text, sizeof(day_text));
        EdfCatalog::Entry &latest = count ? entries[latest_index] : standalone;
        uint32_t digest = 0;
        bool catalog_changed = false;
        if (summary_ready && record) {
            // unchanged means the collected bytes came directly from this
            // validated file version, not merely an equal digest.
            bool unchanged = str_collected.cursor.unchanged && str_validation.current();
            if (!unchanged && str_validation.current()) {
                const size_t size = Air10Edf::record_size(Air10Edf::str_schema());
                auto *saved = static_cast<uint8_t *>(aircannect::Memory::alloc_large(size));
                uint16_t last = 0, gap = UINT16_MAX;
                const auto local = saved ? read_local_str(day, saved, last, gap) : LocalStrRead::Failed;
                unchanged = local == LocalStrRead::Ready && !memcmp(saved, record, size);
                summary_ready = local == LocalStrRead::Ready || local == LocalStrRead::Missing;
                aircannect::Memory::free(saved);
            }
            if (summary_ready && !unchanged) {
                str_results.forget(day);
                const uint32_t started = AB_EDF_PROFILE_ENABLED ? millis() : 0;
                summary_ready = update_str_file(record, latest, identity, &file_changed);
                trace.file_changed |= file_changed;
                if (AB_EDF_PROFILE_ENABLED)
                    Log::logf(CAT_EDF, LOG_DEBUG, "STR timeline day=%s elapsed_ms=%lu\n",
                              day_text, (unsigned long)(millis() - started));
                if (summary_ready) str_results.remember(day, record,
                    Air10Edf::record_size(Air10Edf::str_schema()));
            }
            if (!summary_ready) trace.result = "publish_failed";
            // A content token survives retries after STR was published but the
            // catalog was not. Consumers compare digests, never order them.
            uint8_t identification[4];
            SdStorage::put_le32(identification, identification_crc);
            uint32_t crc = crc32_ieee_update(crc32_ieee_initial(), record,
                Air10Edf::record_size(Air10Edf::str_schema()));
            digest = crc32_ieee_finish(crc32_ieee_update(crc, identification, sizeof(identification)));
        }
        for (uint32_t i = 0; success && i < count; i++) {
            success = !post_processing_cancelled();
            if (!success) {
                trace.result = "interrupted";
                break;
            }
            EdfCatalog::Entry &entry = entries[i];
            const uint8_t old_flags = entry.flags;
            const uint32_t old_digest = entry.str_digest;
            if (summary_ready && record) {
                entry.flags |= EdfCatalog::ENTRY_STR_READY;
                // An old token may include older Identification metadata.
                // Do not invalidate reports/exports merely by checking a day.
                // Pending intent still repairs a reset between STR and catalog.
                if (i == latest_index && (file_changed || required ||
                    !(old_flags & EdfCatalog::ENTRY_STR_READY))) entry.str_digest = digest;
            }
            if (old_flags != entry.flags || old_digest != entry.str_digest) {
                success = EdfCatalog::commit(entry);
                if (success) {
                    EdfCatalog::Sources::str_committed(day);
                    catalog_changed = true;
                    trace.ready_changed |= !(old_flags & EdfCatalog::ENTRY_STR_READY) &&
                        (entry.flags & EdfCatalog::ENTRY_STR_READY);
                    trace.content_changed |= old_digest != entry.str_digest;
                } else {
                    trace.result = "catalog_failed";
                }
            }
        }
        if (success && summary_ready && !required && !catalog_changed && !file_changed)
            str_collected.generation_checked = true;
        if (success && summary_ready && (catalog_changed || file_changed))
            ExportSync::str_changed(latest);
        aircannect::Memory::free(entries);
        str_collected.str_revision = SdStorage::files_revision(SdStorage::FileScope::Str);
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        str_collected.catalog_generation = catalog.generation;
        if (file_changed && !count) SdStorage::notify_files_changed("/STR.edf");
        str_collected.files = SdStorage::files_revision(SdStorage::FileScope::Recording);
        SdStorage::release();
        SdStorage::finish_maintenance();
        sd_ms += millis() - publish_started;
        if (file_changed && !count) ExportSync::request_backlog_refresh(true);
        if (success) str_collected.metadata_pending = false;
        if (!success || !summary_ready) {
            if (str_collected.ready && !post_processing_yielded)
                Log::logf(CAT_EDF, LOG_DEBUG, "STR %s day=%s result=%s\n", reason, day_text, trace.result);
            return false;
        }
        str_collected.published = true;
    }
    if (!str_collected.generation_checked) {
        trace.generation_read = read_u32_variable("ZEN", trace.generation);
        if (!trace.generation_read) {
            Log::logf(CAT_EDF, LOG_DEBUG, "STR %s day=%s result=ZEN_read_failed\n", reason, day_text);
            str_results.clear();
            return false;
        }
        if (trace.generation != generation || !str_collected.current(identity)) {
            Log::logf(CAT_EDF, LOG_DEBUG, "STR %s day=%s result=%s ZEN=%lu->%lu\n", reason, day_text,
                trace.generation != generation ? "ZEN_changed" : "context_changed",
                (unsigned long)generation, (unsigned long)trace.generation);
            str_results.clear();
            clear_str_collection();
            post_processing_yielded = true;
            return false;
        }
        str_collected.generation_checked = true;
    }
    // A routine no-change pass has no journal to clean. save_pending updates
    // the count before publication, including a journal created in this turn.
    if (required || status.pending_str) {
        // Preserve durable pending work until the post-publication ZEN agrees.
        const uint32_t cleanup_started = millis();
        if (!SdStorage::try_acquire(true)) { post_processing_yielded = true; return false; }
        if (!str_collected.current(identity) || post_processing_cancelled()) {
            SdStorage::release();
            SdStorage::finish_maintenance();
            clear_str_collection();
            post_processing_yielded = true;
            return false;
        }
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        if (!catalog.ready || catalog.generation != str_collected.catalog_generation) {
            str_collected.published = str_collected.generation_checked = false;
            SdStorage::release();
            SdStorage::finish_maintenance();
            post_processing_yielded = true;
            return false;
        }
        EdfCatalog::Entry *entries = nullptr;
        uint32_t count = 0;
        success = EdfCatalog::snapshot_day(day_text, entries, count);
        bool pending_resolved = false;
        for (uint32_t i = 0; success && summary_ready && i < count; i++) {
            bool removed = false;
            success = EdfPending::Store::erase(*storage, entries[i].file_prefix, removed);
            if (success && removed) {
                pending_resolved = true;
                portENTER_CRITICAL(&status_mux);
                if (status.pending_str) status.pending_str--;
                portEXIT_CRITICAL(&status_mux);
            } else if (!success) trace.result = "journal_failed";

        }
        if (success && pending_resolved && count) {
            uint32_t latest = 0;
            for (uint32_t i = 1; i < count; ++i)
                if (strcmp(entries[i].file_prefix, entries[latest].file_prefix) > 0) latest = i;
            ExportSync::str_changed(entries[latest]);
        }
        aircannect::Memory::free(entries);
        SdStorage::release();
        SdStorage::finish_maintenance();
        sd_ms += millis() - cleanup_started;
    }
    if (AB_EDF_PROFILE_ENABLED || required || !success || trace.changed())
        Log::logf(CAT_EDF, LOG_DEBUG,
            "STR refresh %s %s %s ZEN=%lu->%lu read=%lums sd=%lums%s%s%s\n",
            day_text, reason, success ? trace.result : "journal_failed",
            (unsigned long)generation, (unsigned long)trace.generation,
            (unsigned long)read_ms, (unsigned long)sd_ms,
            trace.ready_changed ? " ready+" : "", trace.content_changed ? " rev+" : "", trace.file_changed ? " file" : "");
    if (success && summary_ready && str_results.current(identity.generation, generation))
        str_results.remember(day, record, Air10Edf::record_size(Air10Edf::str_schema()));
    if (success && post_error_active) {
        post_error_active = false;
        Log::logf(CAT_EDF, LOG_INFO, "STR processing recovered for %s\n", day_text);
    }
    return success;
}

// Caller holds storage access. This inventory does not depend on the catalog or UART.
static bool scan_pending(EdfPending::Record *selected = nullptr) {
    if (selected) *selected = {};
    uint32_t count = 0;
    EdfDaySet days;
    const bool complete = EdfPending::Store::inventory(*storage, pending_cursor, selected, count, &days);
    if (!complete) days.full = true;
    EdfCatalog::Sources::pending_str_days(days);
    const char *error = complete ? nullptr : "STR pending journal read failed";
    portENTER_CRITICAL(&status_mux);
    if (complete) status.pending_str = count;
    pending_scanned = complete;
    const bool new_error = error && error != pending_scan_error;
    pending_scan_error = error;
    portEXIT_CRITICAL(&status_mux);
    if (new_error) post_error(error);
    return complete;
}

static void finish_recording(bool have_storage) {
    if (status.active) return;
    auto &runtime = TaskCoordination::runtime;
    const auto tasks = runtime.activity();
    // Only a failed STR attempt sets a retry delay. A yield or ZEN change
    // continues collection. Release the recorder after reserving the queues.
    const bool collecting = status.pending_str && !pending_retry_delay_ms;
    ExportSync::recording_progress(have_storage, collecting);
    if (tasks.recording && (!have_storage || !collecting || !tasks.night_handoff ||
                            !AirSenseState::device_standby()))
        runtime.recording(false);
}

struct RoutineStrPass {
    bool active = false;
    bool compare_saved = false;
    uint32_t device = 0, generation = 0, files = 0;
    uint16_t next_day = 0, saved_day = 0;
    bool selected = false;
    uint16_t retry_day = UINT16_MAX;
    uint32_t started_ms = 0;
    uint16_t days = 0, absent = 0, changed = 0, cached = 0;

    void log_summary() const {
        if (!days) return;
        auto date = [](uint16_t value) {
            int year;
            unsigned month, day;
            epoch_day_to_civil(value, year, month, day);
            return year * 10000u + month * 100u + day;
        };
        Log::logf(CAT_EDF, LOG_DEBUG,
            "STR catch_up %u-%u days=%u absent=%u unchanged=%u changed=%u cached=%u ZEN=%lu elapsed_ms=%lu\n",
            date(saved_day - days + 1), date(saved_day), unsigned(days), unsigned(absent),
            unsigned(days - absent - changed), unsigned(changed), unsigned(cached),
            (unsigned long)generation, (unsigned long)(millis() - started_ms));
    }
};
static RoutineStrPass routine_str;

enum class PendingResult : uint8_t { Idle, More, Deferred, Failed };

static PendingResult sync_pending() {
    AirSenseState::Identity identity;
    if (!AirSenseState::identity(identity)) {
        str_results.clear();
        EdfReport::str_attempt_finished(0);
        return PendingResult::Deferred;
    }
    if (str_results.records && str_results.device != identity.generation) str_results.clear();
    if (str_collected.day && (!str_collected.current(identity) ||
        (status.pending_str && !str_collected.pending_prefix[0]))) {
        clear_str_collection();
        SdStorage::cancel_acquire();
    }
    EdfPending::Record selected;
    if (str_collected.pending_prefix[0]) {
        memcpy(selected.prefix, str_collected.pending_prefix, sizeof(selected.prefix));
        selected.native_day = str_collected.day;
    } else if (!str_collected.day && (!pending_scanned || status.pending_str)) {
        if (!SdStorage::try_acquire(true)) return PendingResult::Deferred;
        const bool scanned = scan_pending(&selected);
        SdStorage::release();
        SdStorage::finish_maintenance();
        if (!scanned) return PendingResult::Failed;
        if (!status.pending_str) EdfReport::str_attempt_finished(0);
    }
    if (selected.prefix[0]) {
        uint32_t generation = 0;
        const bool known = str_collected.day != 0;
        if (known) generation = str_collected.generation;
        if (known || read_u32_variable("ZEN", generation)) {
            // Bind before the journal publishes its verified bytes. A missing
            // SSD disables reuse but must not prevent durable journal recovery.
            if (!known) {
                uint32_t ssd = 0;
                if (read_u32_variable("SSD", ssd))
                    str_results.bind(identity.generation, generation, min(ssd, uint32_t(UINT16_MAX)));
                else str_results.clear();
            }
            const bool complete = refresh_str_day(selected.native_day, generation, identity, true, "pending");
            if (complete) {
                EdfReport::str_attempt_finished(selected.native_day);
                memcpy(pending_cursor, selected.prefix, sizeof(pending_cursor));
                clear_str_collection();
                return PendingResult::More;
            }
            if (str_collected.day)
                memcpy(str_collected.pending_prefix, selected.prefix, sizeof(selected.prefix));
        } else str_results.clear();
        return PendingResult::Failed;
    } else if (status.pending_str) {
        const bool had_cursor = pending_cursor[0];
        pending_cursor[0] = 0;
        return had_cursor || !pending_scan_error ? PendingResult::More : PendingResult::Failed;
    }
    // Journals above can supply STR to the fresh report. Older days cannot.
    if (EdfReport::closed_session_pending()) {
        SdStorage::cancel_acquire();
        return PendingResult::Deferred;
    }
    routine_processing = true;
    if (post_processing_cancelled()) {
        if (!AirSenseState::device_standby()) str_results.clear();
        return PendingResult::Deferred;
    }

    const uint32_t device = identity.generation;
    uint32_t generation = 0, saved_day = 0, after = 0;
    if (str_collected.day) generation = str_collected.generation;
    else if ((routine_str.active || routine_str.selected) &&
             str_results.current(device, routine_str.generation)) generation = routine_str.generation;
    else if (!read_u32_variable("ZEN", generation)) { str_results.clear(); return PendingResult::Failed; }
    if (!str_results.current(device, generation)) str_results.clear();
    if (device != AirSenseState::identity_generation()) { str_results.clear(); return PendingResult::Deferred; }
    if ((routine_str.active || routine_str.selected) && (routine_str.device != device ||
        routine_str.generation != generation || routine_str.files != SdStorage::files_revision(SdStorage::FileScope::Recording))) {
        const uint16_t retry = routine_str.active ? routine_str.next_day : routine_str.retry_day;
        routine_str = {};
        routine_str.retry_day = retry;
        clear_str_collection();
        SdStorage::cancel_acquire();
    }
    const bool same_device = have_synced_generation && device == synced_device_generation &&
        synced_files_revision == SdStorage::files_revision(SdStorage::FileScope::Recording);
    if (!routine_str.active && !routine_str.selected && same_device && generation == synced_str_generation) {
        return PendingResult::Idle;
    }
    if (!routine_str.active) {
        if (!routine_str.selected) {
            if (!read_u32_variable("SSD", saved_day) ||
                !read_u32_variable("ZEN", after)) { str_results.clear(); return PendingResult::Failed; }
            if (after != generation) { str_results.clear(); return PendingResult::Deferred; }
            str_results.bind(device, generation, saved_day < UINT16_MAX ? saved_day : UINT16_MAX);
            routine_str.device = device;
            routine_str.generation = generation;
            routine_str.files = SdStorage::files_revision(SdStorage::FileScope::Recording);
            routine_str.saved_day = saved_day < UINT16_MAX ? saved_day : UINT16_MAX;
            routine_str.selected = true;
        }
        saved_day = routine_str.saved_day;
        if (saved_day >= 0x1000 && saved_day < UINT16_MAX) {
            if (!SdStorage::try_acquire(true)) return PendingResult::Deferred;
            str_validation = {};
            uint16_t last = 0, gap = UINT16_MAX;
            const auto local = read_local_str(saved_day, nullptr, last, gap);
            SdStorage::release();
            SdStorage::finish_maintenance();
            if (local == LocalStrRead::Cancelled) return PendingResult::Deferred;
            if (local == LocalStrRead::Failed) {
                str_results.clear();
                if (!post_processing_cancelled()) post_error("existing STR validation failed");
                return PendingResult::Failed;
            }
            const uint16_t oldest = max(uint32_t(0x1000), saved_day - min(saved_day, uint32_t(364)));
            uint16_t first = same_device ? min(uint32_t(synced_saved_day), saved_day)
                : last ? min(uint32_t(last), saved_day) : oldest;
            if (!same_device && gap != UINT16_MAX) first = min(first, gap);
            if (same_device && (saved_day != synced_saved_day ||
                uint32_t(generation - synced_str_generation) != 1)) first = min(first, uint16_t(saved_day - 1));
            first = max(min(first, routine_str.retry_day), oldest);
            routine_str = {true, !same_device, device, generation,
                           SdStorage::files_revision(SdStorage::FileScope::Recording), first, uint16_t(saved_day)};
            routine_str.started_ms = millis();
        }
    }
    if (routine_str.active) {
        if (!refresh_str_day(routine_str.next_day, generation, identity, false,
                             "catch_up", routine_str.compare_saved ||
                             uint32_t(routine_str.next_day) + 1 < routine_str.saved_day)) return PendingResult::Failed;
        ++routine_str.days;
        if (str_collected.trace.changed()) ++routine_str.changed;
        else if (!str_collected.record) ++routine_str.absent;
        if (str_collected.cache_hit) ++routine_str.cached;
        routine_str.files = str_collected.files;
        clear_str_collection();
        if (routine_str.next_day++ < routine_str.saved_day) return PendingResult::More;
        saved_day = routine_str.saved_day;
        routine_str.active = false;
    }
    uint32_t final_day = 0;
    if (!read_u32_variable("SSD", final_day) || !read_u32_variable("ZEN", after)) {
        Log::logf(CAT_EDF, LOG_DEBUG, "STR catch_up final check failed days=%u\n", unsigned(routine_str.days));
        str_results.clear();
        return PendingResult::Failed;
    }
    if (min(final_day, uint32_t(UINT16_MAX)) == saved_day && after == generation && device == AirSenseState::identity_generation() &&
        routine_str.files == SdStorage::files_revision(SdStorage::FileScope::Recording) &&
        !post_processing_cancelled()) {
        synced_str_generation = generation;
        synced_device_generation = device;
        synced_saved_day = saved_day;
        synced_files_revision = routine_str.files;
        have_synced_generation = true;
        routine_str.log_summary();
        routine_str = {};
        clear_str_collection();
        return PendingResult::Idle;
    }
    if (after != generation || final_day != saved_day)
        Log::logf(CAT_EDF, LOG_DEBUG, "STR catch_up discarded days=%u SSD=%lu->%lu ZEN=%lu->%lu\n",
                  unsigned(routine_str.days), (unsigned long)saved_day, (unsigned long)final_day,
                  (unsigned long)generation, (unsigned long)after);
    str_results.clear();
    return PendingResult::Deferred;
}

static void process_pending() {
    post_processing_yielded = false;
    if (pending_retry_delay_ms &&
        (pending_retry_device != AirSenseState::identity_generation() ||
         pending_retry_files != SdStorage::files_revision(SdStorage::FileScope::Recording) ||
         pending_retry_clock != __atomic_load_n(&clock_write_generation, __ATOMIC_ACQUIRE))) {
        pending_retry_delay_ms = 0;
        next_pending_ms = 0;
    }
    if (status.active || post_processing_cancelled() ||
        (next_pending_ms && int32_t(millis() - next_pending_ms) < 0) ||
        !SdStorage::maintenance_ready()) return;
    portENTER_CRITICAL(&status_mux);
    if (clock_write_active) {
        portEXIT_CRITICAL(&status_mux);
        return;
    }
    status.post_processing = true;
    portEXIT_CRITICAL(&status_mux);
    routine_processing = false;
    const uint16_t previous_day = str_collected.day;
    const uint8_t previous_signal = str_collected.cursor.signal;
    const bool previous_ready = str_collected.ready;
    auto result = sync_pending();
    if (post_processing_cancelled() || post_processing_yielded) result = PendingResult::Deferred;
    SdStorage::finish_maintenance();
    routine_processing = false;
    if (result == PendingResult::Idle) ExportSync::str_settled();
    if (result == PendingResult::Failed) {
        // A yield or ZEN change continues the attempt. Only an actual
        // failure releases the night while the journal backs off.
        EdfReport::str_attempt_finished(0);
        // A bad file/transfer must not repeatedly preempt every SD consumer.
        SdStorage::cancel_acquire();
        if (str_collected.day && (str_collected.day != previous_day ||
            str_collected.cursor.signal > previous_signal || (str_collected.ready && !previous_ready)))
            pending_retry_delay_ms = 0;
        pending_retry_delay_ms = min(STR_RETRY_MAX_MS,
            pending_retry_delay_ms ? pending_retry_delay_ms * 2 : STR_RETRY_MIN_MS);
        pending_retry_device = AirSenseState::identity_generation();
        pending_retry_files = SdStorage::files_revision(SdStorage::FileScope::Recording);
        pending_retry_clock = __atomic_load_n(&clock_write_generation, __ATOMIC_ACQUIRE);
        next_pending_ms = millis() + pending_retry_delay_ms;
    } else {
        if (result != PendingResult::Deferred) pending_retry_delay_ms = 0;
        next_pending_ms = result == PendingResult::More || result == PendingResult::Deferred
            ? 0 : millis() + STR_GENERATION_POLL_MS;
    }
    portENTER_CRITICAL(&status_mux);
    status.post_processing = false;
    portEXIT_CRITICAL(&status_mux);
}

static void cleanup_pending_import() {
    static EdfPending::Store::Cleanup *work = nullptr;
    static uint32_t files = UINT32_MAX, mount = UINT32_MAX;
    static bool finished = false;
    const uint32_t current_files = SdStorage::files_revision();
    const uint32_t current_mount = SdStorage::mount_revision();
    if (files != current_files || mount != current_mount) {
        if (work) { work->~Cleanup(); aircannect::Memory::free(work); work = nullptr; }
        files = current_files; mount = current_mount; finished = false;
    }
    if (finished || journals_deferred || !audit_can_continue()) return;
    const auto tasks = TaskCoordination::runtime.snapshot().at(millis()).tasks;
    if (tasks.exporting || tasks.maintenance_paused() || !SdStorage::try_acquire_idle()) return;
    if (!work) {
        void *memory = aircannect::Memory::alloc_large(sizeof(EdfPending::Store::Cleanup));
        if (memory) work = new (memory) EdfPending::Store::Cleanup;
    }
    const auto result = work ? EdfPending::Store::cleanup(*storage, *work) : SdStorage::CleanupResult::Failed;
    SdStorage::release();
    if (result != SdStorage::CleanupResult::More) {
        if (work) { work->~Cleanup(); aircannect::Memory::free(work); work = nullptr; }
        finished = true;
        if (result == SdStorage::CleanupResult::Failed) post_error("STR journal cleanup deferred");
    }
}

static bool prepare_storage() {
    if (!SdStorage::local_access_allowed()) return false;
    if (!SdStorage::mounted() || segment_state.epoch != SdStorage::card_epoch())
        storage_ready = false;
    if (storage_ready) {
        if (identification_revision != SdStorage::files_revision(SdStorage::FileScope::Identification)) {
            identification_verified = false;
            if (!status.active && SdStorage::try_acquire()) {
                publish_identification(storage->exists("/Identification.tgt"));
                SdStorage::release();
            }
        }
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        if (catalog.ready) {
            if (journals_deferred && Arbiter::get_state() == SYS_IDLE &&
                int32_t(millis() - journal_retry_at) >= 0 && SdStorage::try_acquire()) {
                journals_deferred = !recover_pending();
                (void)scan_pending();
                if (!retry_catalog_entries(!journals_deferred)) journals_deferred = true;
                journal_retry_ms = journals_deferred ? std::min<uint32_t>(300000, journal_retry_ms * 2) : 0;
                journal_retry_at = millis() + journal_retry_ms;
                SdStorage::release();
            }
            return true;
        }
        if (next_storage_ms && int32_t(millis() - next_storage_ms) < 0) return false;
        if (!SdStorage::try_acquire()) return false;
        next_storage_ms = millis() + 5000;
        EdfCatalog::init();
        EdfCatalog::get_status(catalog);
        SdStorage::release();
        return catalog.ready;
    }
    if (next_storage_ms && int32_t(millis() - next_storage_ms) < 0) return false;
    const system_state_t state = Arbiter::get_state();
    if (state != SYS_IDLE && state != SYS_ERROR && state != SYS_THERAPY) return false;
    if (!SdStorage::mounted()) {
        SdStorage::init();
        if (!SdStorage::mounted()) {
            next_storage_ms = millis() + 5000;
            return false;
        }
    }
    end_audit_read();
    if (!SdStorage::try_acquire()) return false;
    next_storage_ms = millis() + 5000;
    storage = SdStorage::filesystem();
    if (storage) {
        const uint32_t started_us = micros();
        journals_deferred = !recover_pending();
        if (journals_deferred) post_error("STR journal recovery deferred");
        (void)scan_pending();
        recover_identification_files();
        recover_str_file();
        EdfCatalog::init();
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        if (catalog.ready) {
            reset_audit();
            while (deferred_sessions) {
                auto *s = deferred_sessions;
                deferred_sessions = s->next;
                aircannect::Memory::free(s);
            }
            storage_ready = load_segment_state(SdStorage::card_epoch()) && recover_open_segment();
            if (storage_ready) {
                segment_state.audit = true;
                SdStorage::recorder_usb_ready(segment_state.epoch);
                Log::logf(CAT_EDF, LOG_INFO, "SD prepared in %lu us; /DATALOG scan %s\n",
                          static_cast<unsigned long>(micros() - started_us),
                          segment_state.audit ? "scheduled" : "skipped");
            }
            if (journals_deferred) {
                journal_retry_ms = 5000;
                journal_retry_at = millis() + journal_retry_ms;
            }
        }
    }
    SdStorage::release();
    return storage_ready;
}

static void retry_recording() {
    if (status.active || !storage_ready ||
        !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE) ||
        Arbiter::get_state() != SYS_THERAPY || AirSenseState::rop() != 1 ||
        (next_start_ms && int32_t(millis() - next_start_ms) < 0)) return;
    const ControlEvent event = {ControlKind::Start, millis()};
    start_session(event);
}

static void request_stop_at(uint32_t captured_ms) {
    ControlEvent event = {ControlKind::Stop, captured_ms};
    portENTER_CRITICAL(&status_mux);
    if (!__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) {
        portEXIT_CRITICAL(&status_mux);
        return;
    }
    latest_stop = event;
    __atomic_store_n(&pld_running, false, __ATOMIC_RELEASE);
    __atomic_store_n(&therapy_start_pending, false, __ATOMIC_RELEASE);
    __atomic_store_n(&therapy_wanted, false, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    if (!status.ready || !control_queue) return;
    if (xQueueSend(control_queue, &event, 0) != pdTRUE)
        status_error("control queue full at therapy stop");
}

static void poll_recording_state() {
    const bool wanted = __atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE);
    if (Arbiter::get_state() != SYS_THERAPY || AirSenseState::rop() != 1) {
        next_recording_state_ms = 0;
        if (wanted) request_stop();
        return;
    }
    if (next_recording_state_ms && int32_t(millis() - next_recording_state_ms) < 0)
        return;
    if (status.active && !wanted) return;  // A queued stop owns the boundary.
    // With independent sampling, an ordinary ZLE poll can now fall inside a burst.
    if (wanted && Arbiter::AcquisitionWindow::active()) return;
    next_recording_state_ms = millis() + RECORDING_STATE_POLL_MS;
    if (status.active && session_phase.generation &&
        !Air10Clock::phase_unchanged(session_phase)) {
        session_phase = {};
        // Changing one channel's origin here would disagree with existing headers.
        Log::logf(CAT_EDF, LOG_WARN, "clock phase invalidated; keeping recording timeline\n");
    }
    if (waiting_for_day) {
        // Air10 resets ZLE before publishing the new DSD. Never reuse a
        // pre-noon high or require seeing the short low between two polls.
        uint32_t day = 0;
        if (!read_u32_variable("DSD", day) || day != uint32_t(session_native_day) + 1 ||
            day >= 0xffff || !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) return;
    }
    uint32_t zle = 0;
    if (!read_u32_variable("ZLE", zle) || zle > 1) return;
    // ROP may have changed while the queued read was in flight.
    if (Arbiter::get_state() != SYS_THERAPY || AirSenseState::rop() != 1)
        return;
    if (waiting_for_day) {
        if (zle) start_session({ControlKind::Start, millis()}, true);
    } else if (zle && !wanted) {
        therapy_started();
    } else if (!zle && wanted) {
        const uint32_t stop = millis();
        if (status.active) {
            // The read can straddle noon. With a whole-second clock anchor
            // the device can also roll over just before our last poll.
            const uint32_t elapsed = relative_ms(stop);
            if (elapsed >= segment_duration_ms) return;
            if (segment_duration_ms - elapsed <= RECORDING_STATE_POLL_MS) {
                uint32_t day = 0;
                if (!read_u32_variable("DSD", day) || day != session_native_day) return;
            }
        }
        request_stop_at(stop);
    }
}

static bool metadata_allowed() {
    portENTER_CRITICAL(&status_mux);
    const bool idle = !status.active && !__atomic_load_n(&therapy_start_pending, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE);
    portEXIT_CRITICAL(&status_mux);
    return idle && storage_ready && TaskCoordination::local_scan() == TaskCoordination::Scan::Ready &&
        !Air10Clock::background_work_pending() && !Air10Stream::requested_pending() &&
        (EdfCatalog::Sources::ready() || EdfCatalog::Sources::failed());
}

static void metadata_task(void *) {
    SdStorage::Session session;
    session.set_admission_notify([](void *task) { xTaskNotifyGive(static_cast<TaskHandle_t>(task)); },
                                 xTaskGetCurrentTaskHandle());
    uint32_t started = 0, turns = 0, opens = 0;
    for (;;) {
        if (!metadata_enabled || !metadata_allowed()) {
            metadata_enabled = false;
            session.end();
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        if (!started) started = millis();
        const auto wait = EdfCatalog::refresh_metadata(session, &opens);
        if (!wait) {
            ++turns;
            continue;
        }
        if (wait == UINT32_MAX) {
            session.end();
            if (turns) {
                Log::logf(CAT_EDF, LOG_DEBUG,
                          "metadata scan turns=%lu elapsed_ms=%lu uptime_ms=%lu stack_free=%u edf_opens=%lu\n",
                          static_cast<unsigned long>(turns), static_cast<unsigned long>(millis() - started),
                          static_cast<unsigned long>(millis()), unsigned(uxTaskGetStackHighWaterMark(nullptr)),
                          static_cast<unsigned long>(opens));
            }
            started = turns = opens = 0;
        }
        ulTaskNotifyTake(pdTRUE, wait == UINT32_MAX ? portMAX_DELAY : std::max<TickType_t>(1, pdMS_TO_TICKS(wait)));
    }
}

static void recorder_task(void *) {
    while (true) {
        if (post_processing_cancelled() || (!status.pending_str && routine_str_paused()))
            SdStorage::cancel_acquire();
        if (!AirSenseState::device_standby()) {
            clear_str_collection();
            str_results.clear();
            if (status.pending_str && AirSenseState::local_background_allowed())
                EdfReport::str_attempt_finished(0);
        }
        if (!SdStorage::local_access_allowed()) {
            clear_str_collection();
            routine_str = {};
            have_synced_generation = false;
            request_stop();
            if (status.active) {
                ControlEvent stop;
                portENTER_CRITICAL(&status_mux);
                stop = latest_stop;
                portEXIT_CRITICAL(&status_mux);
                stop_session(stop);
            }
            portENTER_CRITICAL(&status_mux);
            status.post_processing = false;
            portEXIT_CRITICAL(&status_mux);
            finish_recording(false);
            // No normal work or automatic remount while the host owns the card.
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        uint32_t step_started = millis();
        const bool have_storage = prepare_storage();
        trace_recorder_step(step_started, "prepare_storage");
        if (have_storage) poll_recording_state();
        trace_recorder_step(step_started, "poll_recording_state");
        ControlEvent control;
        while (xQueueReceive(control_queue, &control, 0) == pdTRUE) {
            if (control.kind == ControlKind::Start) {
                if (have_storage) start_session(control);
            }
            else stop_session(control);
        }

        // The latest desired state survives a full control queue.
        if (status.active && !__atomic_load_n(&therapy_wanted, __ATOMIC_ACQUIRE)) {
            portENTER_CRITICAL(&status_mux);
            control = latest_stop;
            portEXIT_CRITICAL(&status_mux);
            stop_session(control);
        }
        if (status.active) {
            portENTER_CRITICAL(&status_mux);
            const bool restarted = recording_therapy_on_ms != therapy_on_capture_ms;
            control = latest_stop;
            portEXIT_CRITICAL(&status_mux);
            if (restarted) stop_session(control);
        }
        if (!SdStorage::local_access_allowed()) continue;
        if (have_storage) retry_recording();

        trace_recorder_step(step_started, "session_control", false, SESSION_WARN_MS);
        drain_raw_frames(pdMS_TO_TICKS(20));
        trace_recorder_step(step_started, "process_frames");
        if (waiting_for_day) continue;
        if (uxQueueMessagesWaiting(raw_queue) == 0) {
            if (status.active && !advance_segment(millis())) continue;
            if (status.active && !pld_task_handle) sample_pld();
            sample_oximetry();
            trace_recorder_step(step_started, "advance_and_sample");
        }
        if (status.active) {
            update_record_status();
            trace_recorder_step(step_started, "record_status");
        } else if (have_storage) {
            step_started = millis();
            reconcile_in_standby();
            trace_recorder_step(step_started, "audit_turn", true);
            if (audit.maintenance == CatalogAudit::Maintenance::None) {
                if (pending_scanned && !status.pending_str &&
                    (TaskCoordination::runtime.activity().night_handoff ||
                     EdfCatalog::Sources::remainder_paused() || routine_str_paused()))
                    SdStorage::cancel_acquire();
                else process_pending();
            }
            trace_recorder_step(step_started, "str_refresh", true, STR_REFRESH_WARN_MS);
            cleanup_pending_import();
            trace_recorder_step(step_started, "pending_cleanup", true);
        }
        finish_recording(have_storage);
    }
}

}  // namespace

void tick_metadata() {
    if (!metadata_task_handle) return;
    static uint32_t catalog = 0, files = 0, str = 0, audit = 0;
    const bool allowed = metadata_allowed();
    const bool changed = metadata_enabled.exchange(allowed) != allowed;
    if (allowed) {
        const auto revision = EdfCatalog::revision();
        const auto sessions = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        const auto summary = SdStorage::files_revision(SdStorage::FileScope::Str);
        const auto sources = EdfCatalog::Sources::revision();
        if (!changed && catalog == revision && files == sessions && str == summary && audit == sources)
            return;
        catalog = revision;
        files = sessions;
        str = summary;
        audit = sources;
    } else if (!changed) return;
    xTaskNotifyGive(metadata_task_handle);
}

static void start_metadata_task() {
    if (metadata_task_handle) return;
    for (const auto cap : {MALLOC_CAP_SPIRAM, MALLOC_CAP_INTERNAL}) {
        if (xTaskCreatePinnedToCoreWithCaps(metadata_task, "edf_meta", 4096, nullptr, 1,
                &metadata_task_handle, 1, cap | MALLOC_CAP_8BIT) == pdPASS) return;
    }
    metadata_task_handle = nullptr;
    Log::logf(CAT_EDF, LOG_WARN, "metadata task allocation failed\n");
}

void init() {
    if (status.ready) {
        start_metadata_task();
        return;
    }
    raw_queue_capacity = RAW_QUEUE_CAPACITY_PSRAM;
    raw_queue_storage = static_cast<uint8_t *>(aircannect::Memory::alloc_large(
        sizeof(RawFrame) * raw_queue_capacity, false));
    if (!raw_queue_storage) {
        raw_queue_capacity = RAW_QUEUE_CAPACITY_FALLBACK;
        raw_queue_storage = static_cast<uint8_t *>(aircannect::Memory::alloc_large(
            sizeof(RawFrame) * raw_queue_capacity));
    }
    if (!raw_queue_storage) {
        status_error("raw queue allocation failed");
        return;
    }

    raw_queue = xQueueCreateStatic(raw_queue_capacity, sizeof(RawFrame),
                                   raw_queue_storage, &raw_queue_state);
    control_queue = xQueueCreate(4, sizeof(ControlEvent));
    if (!raw_queue || !control_queue) {
        status_error("queue initialization failed");
        if (raw_queue) vQueueDelete(raw_queue);
        if (control_queue) vQueueDelete(control_queue);
        raw_queue = control_queue = nullptr;
        aircannect::Memory::free(raw_queue_storage);
        raw_queue_storage = nullptr;
        return;
    }
    for (LiveStream::internal_handle_t &lease : stream_leases) lease = -1;
    frame_listener = Arbiter::add_frame_listener(QFRAME_MASK_L,
                                                  frame_sink, nullptr);
    if (frame_listener < 0) {
        status_error("UART listener allocation failed");
        vQueueDelete(raw_queue); vQueueDelete(control_queue);
        raw_queue = control_queue = nullptr;
        aircannect::Memory::free(raw_queue_storage);
        raw_queue_storage = nullptr;
        return;
    }
    BaseType_t created = xTaskCreatePinnedToCoreWithCaps(
        recorder_task, "edf_rec", RECORDER_STACK, nullptr, 2,
        &recorder_task_handle, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (created != pdPASS)
        created = xTaskCreatePinnedToCore(recorder_task, "edf_rec", RECORDER_STACK,
                                         nullptr, 2, &recorder_task_handle, 1);
    if (created != pdPASS) {
        Arbiter::remove_frame_listener(frame_listener);
        frame_listener = -1;
        status_error("task creation failed");
        vQueueDelete(raw_queue); vQueueDelete(control_queue);
        raw_queue = control_queue = nullptr;
        aircannect::Memory::free(raw_queue_storage);
        raw_queue_storage = nullptr;
        return;
    }

    portENTER_CRITICAL(&status_mux);
    status.ready = true;
    portEXIT_CRITICAL(&status_mux);
    start_metadata_task();
    Log::logf(CAT_EDF, LOG_DEBUG,
              "recorder ready queue=%u (%s)\n",
              raw_queue_capacity,
              raw_queue_capacity == RAW_QUEUE_CAPACITY_PSRAM ? "PSRAM" : "internal");
}

void observe_stk(uint32_t ticks, uint32_t received_ms) {
    portENTER_CRITICAL(&status_mux);
    if (__atomic_load_n(&pld_running, __ATOMIC_ACQUIRE))
        latest_stk = {ticks, received_ms};
    portEXIT_CRITICAL(&status_mux);
}

void therapy_started() {
    const uint32_t captured_ms = millis();
    portENTER_CRITICAL(&status_mux);
    therapy_on_capture_ms = captured_ms;
    __atomic_store_n(&therapy_wanted, true, __ATOMIC_RELEASE);
    __atomic_store_n(&therapy_start_pending, true, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    if (!status.ready || !control_queue) return;
    ControlEvent event = {ControlKind::Start, captured_ms};
    if (xQueueSend(control_queue, &event, 0) != pdTRUE) {
        status_error("control queue full at therapy start");
    }
}

void request_stop() {
    request_stop_at(millis());
}

bool begin_clock_write(const char **reason) {
    const bool mounted = SdStorage::mounted();
    portENTER_CRITICAL(&status_mux);
    const char *blocked = status.active ? "EDF recording active" :
        mounted && pending_scan_error ? pending_scan_error :
        mounted && !pending_scanned ? "STR pending journal not checked" :
        status.pending_str ? "STR pending" :
        status.post_processing ? "STR collection in progress" :
        clock_write_active ? "clock write already active" : nullptr;
    if (!blocked) clock_write_active = true;
    portEXIT_CRITICAL(&status_mux);
    if (reason) *reason = blocked;
    return !blocked;
}

void end_clock_write() {
    portENTER_CRITICAL(&status_mux);
    __atomic_add_fetch(&clock_write_generation, 1, __ATOMIC_RELEASE);
    clock_write_active = false;
    portEXIT_CRITICAL(&status_mux);
}

void get_status(Status &out) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    const auto revision = identification_revision;
    portEXIT_CRITICAL(&status_mux);
    out.identification_ready &= SdStorage::mounted() &&
        revision == SdStorage::files_revision(SdStorage::FileScope::Identification);
}

bool identification_ready() {
    Status current;
    get_status(current);
    return current.identification_ready;
}

}  // namespace EdfRecorder

#else

namespace EdfRecorder {

void init() {}
void tick_metadata() {}
void observe_stk(uint32_t, uint32_t) {}
void therapy_started() {}
void request_stop() {}
bool begin_clock_write(const char **reason) {
    if (reason) *reason = nullptr;
    return true;
}
void end_clock_write() {}
bool identification_ready() { return false; }

void get_status(Status &out) {
    out = {};
    out.supported = false;
}

}  // namespace EdfRecorder

#endif

#include "edf_catalog.h"
#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "air10_clock.h"
#include "edf_clock_stamp.h"
#include "edf_session_name.h"
#include "edf_source_observations.h"
#include "crc.h"
#include "memory_manager.h"
#include "report_edf.h"
#include "sd_storage.h"

namespace EdfCatalog {
namespace Metadata { bool rebuild_projection(); }
namespace {

constexpr uint32_t MAX_SESSIONS = 4096;
constexpr uint8_t ALL_FILES = (1u << SESSION_FILE_COUNT) - 1;
constexpr size_t STR_READ_BYTES = 4096;

struct Row {
    SessionMetadata value;
    uint8_t scanned = 0;
    bool numeric_start = false, catalog_closed = false;
    uint8_t io_backoff = 0;
    uint32_t retry_at = 0;

    void checked(uint8_t bit) {
        scanned |= bit;
        io_backoff = 0;
        retry_at = 0;
    }
};

struct LivePublication {
    SessionMetadata value;
    uint32_t revision = 0, files_revision = 0;
    bool present = false;
};

static portMUX_TYPE live_mux = portMUX_INITIALIZER_UNLOCKED;
static LivePublication live;
static uint32_t reload_revision = 0;
static SemaphoreHandle_t metadata_mutex = nullptr;
static Row *rows = nullptr;
static uint32_t row_count = 0, catalog_generation = 0;
// Walk backwards once. Revisit deferred rows when the first retry falls due.
static uint32_t cursor = 0, retry_cursor = 0, retry_at = 0;
static uint32_t files_revision = 0;
static bool history_ready = false;
static uint32_t alignment_notice = 0;
static void signal_alignment() { __atomic_add_fetch(&alignment_notice, 1, __ATOMIC_RELEASE); }

static StrMetadata str_metadata;
static uint32_t str_files_revision = 0;
static bool str_known = false;
static uint32_t str_retry_at = 0;
// Only the idle worker advances the STR read between SD turns.
static uint32_t str_crc = 0;
static uint8_t *str_buffer = nullptr;
static uint64_t str_offset = 0;
static StrMetadata pending_str;

static LivePublication live_snapshot() {
    portENTER_CRITICAL(&live_mux);
    const auto result = live;
    portEXIT_CRITICAL(&live_mux);
    return result;
}

static bool valid_day(const char *day) {
    if (!day || strnlen(day, 9) != 8) return false;
    const char native[] = {day[6], day[7], day[4], day[5],
                           day[0], day[1], day[2], day[3], 0};
    Air10Clock::Calendar calendar;
    return Air10Clock::parse_calendar(native, "000000", calendar) && calendar.year >= 1970;
}

static bool parse_prefix(const char *prefix, int64_t &seconds) {
    if (!EdfSessionName::prefix({prefix, strnlen(prefix, 16)})) return false;
    const char date[] = {prefix[6], prefix[7], prefix[4], prefix[5],
                         prefix[0], prefix[1], prefix[2], prefix[3], 0};
    Air10Clock::Calendar calendar;
    if (!Air10Clock::parse_calendar(date, prefix + 9, calendar)) return false;
    seconds = Air10Clock::civil_seconds(calendar);
    return true;
}

static void reset_str_read() {
    aircannect::Memory::free(str_buffer);
    str_buffer = nullptr;
    str_offset = 0;
    pending_str = {};
}

static bool resize_rows(uint32_t count) {
    if (count > MAX_SESSIONS) return false;
    if (count != row_count) {
        const size_t bytes = size_t(count) * sizeof(Row);
        auto *next = bytes ? static_cast<Row *>(
            aircannect::Memory::alloc_large(bytes, bytes <= 4096)) : nullptr;
        if (bytes && !next) return false;
        if (bytes) memset(next, 0, bytes);
        if (rows && next) memcpy(next, rows, size_t(std::min(row_count, count)) * sizeof(Row));
        aircannect::Memory::free(rows);
        rows = next;
        row_count = count;
    }
    return true;
}

static void clear_files(Row &row) {
    auto &value = row.value;
    value.start_seconds = value.end_seconds = 0;
    parse_prefix(value.file_prefix, value.start_seconds);
    value.files_mask = value.part_mask = 0;
    memset(value.file_sizes, 0, sizeof(value.file_sizes));
    value.closed = row.catalog_closed;
    row.scanned = 0;
    row.numeric_start = false;
    row.retry_at = 0;
    row.io_backoff = 0;
}

static void set_entry(Row &row, const Entry &entry, bool reset) {
    const bool closed = (entry.flags & ENTRY_LIVE_COMPLETE) != 0;
    reset |= closed != row.catalog_closed;
    row.catalog_closed = closed;
    if (reset || strcmp(row.value.file_prefix, entry.file_prefix) ||
        strcmp(row.value.therapy_day, entry.therapy_day)) {
        memcpy(row.value.therapy_day, entry.therapy_day, sizeof(entry.therapy_day));
        memcpy(row.value.file_prefix, entry.file_prefix, sizeof(entry.file_prefix));
        clear_files(row);
    }
    row.value.esp_start = entry.esp_start;
}

struct FileRead { SdStorage::Reader &file; bool failed = false; };

static bool read_fixed(void *context, uint64_t offset, uint8_t *out, size_t size) {
    auto &input = *static_cast<FileRead *>(context);
    const bool ok = input.file.read_at(offset, out, size);
    input.failed |= !ok;
    return ok;
}

static Row retry_io(Row row) {
    constexpr uint32_t delays_ms[] = {1000, 60000, 300000, 1800000, 3600000};
    row.retry_at = millis() + delays_ms[row.io_backoff];
    if (row.io_backoff + 1u < sizeof(delays_ms) / sizeof(delays_ms[0])) ++row.io_backoff;
    return row;
}

static Row inspect_file(const SdStorage::Session &session, Row row, uint32_t *opens) {
    uint8_t slot = 0;
    while (slot < SESSION_FILE_COUNT && (row.scanned & (1u << slot))) ++slot;
    if (slot == SESSION_FILE_COUNT) return row;
    const uint8_t bit = 1u << slot;
    char path[96];
    snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.edf", row.value.therapy_day,
             row.value.file_prefix, SESSION_SUFFIXES[slot]);
    bool partial = false;
    SdStorage::Reader file;
    if (opens) ++*opens;
    if (!file.open(session, path)) {
        if (file.missing()) {
            strcat(path, ".part");
            partial = true;
            if (opens) ++*opens;
            if (!file.open(session, path) && file.missing()) {
                row.checked(bit);
                return row;
            }
        }
        if (!file) return retry_io(row);
    }
    const Row before = row;
    row.value.files_mask |= bit;
    if (partial) {
        row.value.part_mask |= bit;
        row.value.closed = false;
    }
    row.value.file_sizes[slot] = file.size();
    if (slot < 3) {
        ReportEdf::Layout layout;
        FileRead input{file};
        const ReportEdf::Reader reader = {read_fixed, &input, file.size()};
        if (ReportEdf::read_layout(reader, layout)) {
            if (!row.numeric_start || layout.start_seconds < row.value.start_seconds)
                row.value.start_seconds = layout.start_seconds;
            row.numeric_start = true;
            if (!partial) {
                const size_t bytes = layout.signal_count * sizeof(ReportEdf::Signal);
                auto *signals = static_cast<ReportEdf::Signal *>(
                    aircannect::Memory::alloc_large(bytes, bytes <= 4096));
                if (!signals) { Row retry = before; retry.retry_at = millis() + 1000; return retry; }
                const bool complete = ReportEdf::read_signals(reader, layout, signals, layout.signal_count);
                aircannect::Memory::free(signals);
                const double duration = layout.records * layout.record_seconds;
                if (complete && std::isfinite(duration) && duration >= 0 && duration <= INT32_MAX)
                    row.value.end_seconds = std::max(row.value.end_seconds,
                        layout.start_seconds + static_cast<int64_t>(duration));
            }
        }
        if (input.failed) return retry_io(before);
    }
    row.checked(bit);
    return row;
}

// One open file and at most 4 KiB of source bytes per worker turn.
enum class StrRead { Pending, Ready, Failed };

static StrRead read_str_turn(const SdStorage::Session &session, StrMetadata &result) {
    SdStorage::Reader file;
    if (!file.open(session, "/STR.edf", false, true)) {
        if (!file.missing()) return StrRead::Failed;
        reset_str_read();
        result = {};
        return StrRead::Ready;
    }
    if (!str_buffer) {
        pending_str.present = true;
        pending_str.size = file.size();
        pending_str.modified = file.modified();
        str_crc = crc32_ieee_initial();
        if (pending_str.size) {
            str_buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(
                std::min<uint64_t>(STR_READ_BYTES, pending_str.size)));
            if (!str_buffer) return StrRead::Failed;
        }
    }
    if (file.size() != pending_str.size || file.modified() != pending_str.modified) {
        reset_str_read();
        return StrRead::Pending;
    }
    const size_t count = std::min<uint64_t>(STR_READ_BYTES, pending_str.size - str_offset);
    if (count) {
        if (!file.read_at(str_offset, str_buffer, count)) return StrRead::Failed;
        str_crc = crc32_ieee_update(str_crc, str_buffer, count);
        str_offset += count;
    }
    if (str_offset != pending_str.size) return StrRead::Pending;
    result = pending_str;
    snprintf(result.etag, sizeof(result.etag), "\"%08lx\"",
             static_cast<unsigned long>(crc32_ieee_finish(str_crc)));
    reset_str_read();
    return StrRead::Ready;
}

// A known local edit touches only its session or day. Short FAT names and
// raw sector writes do not identify a session.
static bool affects_session(const char *path, const SessionMetadata &value) {
    if (!path || *path != '/' || !strcmp(path, "/")) return true;
    if (!strcasecmp(path, "/DATALOG")) return true;
    if (strncasecmp(path, "/DATALOG/", 9)) return strchr(path, '~') != nullptr;
    const char *day = path + 9;
    if (!*day || memchr(day, '~', strcspn(day, "/"))) return true;
    if (strncmp(day, value.therapy_day, 8) || (day[8] && day[8] != '/')) return false;
    if (!day[8] || !day[9]) return true;
    const char *name = day + 9;
    if (strchr(name, '~')) return true;
    if (strncasecmp(name, value.file_prefix, 15) || name[15] != '_') return false;
    const char *ext = strchr(name + 16, '.');
    return ext && (!strcasecmp(ext, ".edf") || !strcasecmp(ext, ".edf.part"));
}

static void files_changed(const char *path, const char *destination, uint32_t revision) {
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return;
    if (files_revision + 1 == revision) {
        const auto affected = [&](const SessionMetadata &value) {
            return affects_session(path, value) || (destination && affects_session(destination, value));
        };
        for (uint32_t i = 0; i < row_count; ++i) {
            if (affected(rows[i].value)) {
                clear_files(rows[i]);
                cursor = std::max(cursor, i + 1);
            }
        }
        portENTER_CRITICAL(&live_mux);
        if (live.present && live.files_revision == files_revision) {
            if (affected(live.value)) live.present = false;
            else live.files_revision = revision;
            ++live.revision;
        }
        portEXIT_CRITICAL(&live_mux);
        files_revision = revision;
        signal_alignment();
    }
    xSemaphoreGive(metadata_mutex);
}

}  // namespace

namespace Metadata {
// Catalog calls these while holding its mutex, after publishing validated RAM.
// The supplied accessor cannot perform I/O or acquire the catalog mutex again.
void catalog_reloaded(uint32_t count, uint32_t generation, bool (*read_entry)(uint32_t, Entry &)) {
    if (!metadata_mutex) metadata_mutex = xSemaphoreCreateMutex();
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return;
    SdStorage::observe_session_files(files_changed);
    const auto revision = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    const bool reset = revision != files_revision;
    // Retirement moves the last catalog entry into the discarded ordinal.
    const Row tail = row_count == count + 1 && !reset ? rows[count] : Row{};
    ++reload_revision;
    history_ready = resize_rows(count);
    cursor = row_count;
    retry_cursor = 0;
    for (uint32_t i = 0; history_ready && i < count; ++i) {
        Entry entry;
        history_ready = read_entry(i, entry);
        if (history_ready) {
            if (tail.value.file_prefix[0] && !strcmp(tail.value.file_prefix, entry.file_prefix))
                rows[i] = tail;
            set_entry(rows[i], entry, reset);
        }
    }
    if (history_ready) files_revision = revision;
    catalog_generation = generation;
    signal_alignment();
    portENTER_CRITICAL(&live_mux);
    if (live.present && (live.value.closed || live.files_revision != files_revision)) {
        live.present = false;
        live.value = {};
        ++live.revision;
    }
    portEXIT_CRITICAL(&live_mux);
    xSemaphoreGive(metadata_mutex);
}

void catalog_committed(uint32_t index, const Entry &entry, uint32_t count, uint32_t generation) {
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return;
    ++reload_revision;
    if (history_ready && files_revision == SdStorage::files_revision(SdStorage::FileScope::SessionFiles)) {
        history_ready = resize_rows(count) && index < row_count;
        if (history_ready) {
            set_entry(rows[index], entry, false);
            cursor = std::max(cursor, index + 1);
        }
    } else history_ready = false;
    catalog_generation = generation;
    signal_alignment();
    xSemaphoreGive(metadata_mutex);
}
}

void publish_session(const SessionMetadata &session) {
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    // Preserve a closed segment before a noon rollover replaces the live value.
    // Readers hold this mutex only for a bounded RAM copy, never for network I/O.
    if (session.closed && metadata_mutex && xSemaphoreTake(metadata_mutex, portMAX_DELAY) == pdTRUE) {
        if (history_ready && files_revision == files) {
            for (uint32_t i = 0; i < row_count; ++i) {
                if (strcmp(rows[i].value.file_prefix, session.file_prefix)) continue;
                rows[i].value = session;
                rows[i].checked(ALL_FILES);
                rows[i].numeric_start = true;
                signal_alignment();
                break;
            }
        }
        xSemaphoreGive(metadata_mutex);
    }
    portENTER_CRITICAL(&live_mux);
    live.value = session;
    live.value.therapy_day[8] = 0;
    live.value.file_prefix[15] = 0;
    live.files_revision = files;
    live.present = true;
    ++live.revision;
    portEXIT_CRITICAL(&live_mux);
}

void observe_session(uint32_t index, const Entry &entry, uint8_t present,
                     const uint32_t *sizes, uint32_t start, uint32_t end) {
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return;
    if (history_ready && index < row_count &&
        files_revision == SdStorage::files_revision(SdStorage::FileScope::SessionFiles) &&
        !strcmp(rows[index].value.file_prefix, entry.file_prefix) &&
        !strcmp(rows[index].value.therapy_day, entry.therapy_day)) {
        Row &row = rows[index];
        clear_files(row);
        row.value.files_mask = present & ALL_FILES;
        memcpy(row.value.file_sizes, sizes, sizeof(row.value.file_sizes));
        // Only BRP, PLD and SAD contribute to the recorded time interval.
        row.scanned = ALL_FILES & ~(present & 7);
        if (start && end >= start) {
            row.value.start_seconds = start;
            row.value.end_seconds = end;
            row.numeric_start = true;
            row.scanned = ALL_FILES;
        }
        cursor = std::max(cursor, index + 1);
        signal_alignment();
    }
    xSemaphoreGive(metadata_mutex);
}

uint32_t refresh_metadata(SdStorage::Session &session, uint32_t *edf_opens) {
    Status catalog;
    get_status(catalog);
    if (!catalog.ready || !SdStorage::mounted() || !SdStorage::local_access_allowed()) return 1000;

    bool rebuild = !metadata_mutex;
    if (metadata_mutex && xSemaphoreTake(metadata_mutex, portMAX_DELAY) == pdTRUE) {
        rebuild = !history_ready || catalog_generation != catalog.generation ||
            files_revision != SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        xSemaphoreGive(metadata_mutex);
    }
    // Retry an optional allocation failure without rereading the persisted catalog.
    if (rebuild && !Metadata::rebuild_projection()) return 1000;
    if (!metadata_mutex) return 1000;
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    const uint32_t str_files = SdStorage::files_revision(SdStorage::FileScope::Str);
    if (xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return 1000;
    if (!history_ready || files_revision != files) { xSemaphoreGive(metadata_mutex); return 1000; }
    const uint32_t reload = reload_revision;
    if (str_files_revision != str_files) {
        str_known = false;
        str_retry_at = 0;
        str_files_revision = str_files;
        reset_str_read();
    }
    const uint32_t now = millis();
    const bool read_str = !str_known && (!str_retry_at || int32_t(now - str_retry_at) >= 0);
    if (retry_cursor && int32_t(now - retry_at) >= 0) {
        cursor = std::max(cursor, retry_cursor);
        retry_cursor = 0;
    }
    while (!read_str && cursor) {
        const Row &row = rows[cursor - 1];
        if (row.scanned != ALL_FILES) {
            if ((!row.retry_at && !row.io_backoff) || int32_t(now - row.retry_at) >= 0) break;
            if (!retry_cursor || int32_t(row.retry_at - retry_at) < 0) retry_at = row.retry_at;
            retry_cursor = std::max(retry_cursor, cursor);
        }
        --cursor;
    }
    if (!read_str && !cursor) {
        const uint32_t wait = std::min(str_known ? UINT32_MAX : str_retry_at - now,
                                       retry_cursor ? retry_at - now : UINT32_MAX);
        xSemaphoreGive(metadata_mutex);
        return wait;
    }
    const uint32_t selected = read_str ? row_count : cursor - 1;
    Row selected_row;
    if (!read_str) selected_row = rows[selected];
    xSemaphoreGive(metadata_mutex);

    if (!session.begin(SdStorage::Access::BackgroundOnRelease)) {
        const auto retry = session.admission_retry_ms();
        return retry ? retry : UINT32_MAX;
    }
    if (read_str) {
        StrMetadata result;
        const auto step = read_str_turn(session, result);
        const bool valid = session.valid();
        session.end();
        if (!valid) {
            reset_str_read();
            return 0;
        }
        if (step == StrRead::Failed) {
            reset_str_read();
            str_retry_at = millis() + 1000;
        }
        if (str_files != SdStorage::files_revision(SdStorage::FileScope::Str)) {
            reset_str_read();
            return 0;
        }
        if (step == StrRead::Ready && xSemaphoreTake(metadata_mutex, portMAX_DELAY) == pdTRUE) {
            str_metadata = result;
            str_known = true;
            str_retry_at = 0;
            xSemaphoreGive(metadata_mutex);
        }
    } else {
        const Row result = inspect_file(session, selected_row, edf_opens);
        if (result.scanned == ALL_FILES && result.numeric_start && session.valid())
            Sources::save_coverage(session, selected, result.value);
        const bool valid = session.valid();
        session.end();
        if (!valid) return 0;
        if (xSemaphoreTake(metadata_mutex, portMAX_DELAY) == pdTRUE) {
            if (reload == reload_revision && selected < row_count && rows[selected].scanned != ALL_FILES &&
                files == SdStorage::files_revision(SdStorage::FileScope::SessionFiles)) {
                rows[selected] = result;
                if (result.scanned == ALL_FILES) signal_alignment();
            }
            xSemaphoreGive(metadata_mutex);
        }
    }
    return 0;
}

static bool project(const Row &row, int64_t anchor, Alignment &out) {
    out = {};
    if (row.scanned != ALL_FILES) return false;
    int64_t native;
    if (parse_prefix(row.value.file_prefix, native)) {
        out.offset = native - anchor;
        out.anchor = anchor;
        out.first = row.value.start_seconds - out.offset;
        out.end = row.value.end_seconds - out.offset;
    }
    return true;
}

AlignmentState alignment(uint32_t generation, uint32_t index, Alignment &out, AlignmentWait &wait) {
    wait = {generation, index, __atomic_load_n(&alignment_notice, __ATOMIC_ACQUIRE)};
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return AlignmentState::Pending;
    wait.notice = __atomic_load_n(&alignment_notice, __ATOMIC_RELAXED);
    out = {};
    const bool ready = history_ready && catalog_generation == generation && index < row_count &&
        files_revision == SdStorage::files_revision(SdStorage::FileScope::SessionFiles) &&
        (rows[index].value.esp_start.source == WiFiSetup::ClockSource::Unknown ||
         project(rows[index], EdfClockStamp::first_second(rows[index].value.esp_start), out));
    xSemaphoreGive(metadata_mutex);
    if (ready) wait = {};
    return ready ? AlignmentState::Ready : AlignmentState::Pending;
}

bool AlignmentWait::signalled() {
    if (!pending() || notice == __atomic_load_n(&alignment_notice, __ATOMIC_ACQUIRE)) return false;
    Alignment out;
    return alignment(generation,index,out,*this) != AlignmentState::Pending;
}

bool clock_window(int64_t utc, ClockWindow &out, uint32_t samples, uint32_t interval) {
    if (!samples || !interval) return false;
    if (!metadata_mutex || xSemaphoreTake(metadata_mutex, portMAX_DELAY) != pdTRUE) return false;
    out = {};
    bool ready = history_ready && files_revision == SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    int64_t selected = -1;
    int64_t winner = INT64_MAX;
    const int64_t limit = utc + int64_t(samples) * interval;
    for (uint32_t i = 0; ready && i < row_count; ++i) {
        const auto &row = rows[i];
        const auto &v = row.value;
        if (v.esp_start.source == WiFiSetup::ClockSource::Unknown) continue;
        const int64_t start = EdfClockStamp::first_second(v.esp_start);
        if (start > utc) out.until = std::min(out.until,start);
        if (start >= limit) continue;
        Alignment a;
        if (!project(row,start,a)) { ready = false; break; }
        if (!a.anchor && !a.first && !a.end) continue;
        const auto first = a.first, end = a.end, native = start + a.offset;
        if (end > utc && end > first && first < limit) {
            const auto lo = std::max(first, utc) - utc, hi = std::min(end, limit) - utc;
            const uint32_t covered = (hi + interval - 1) / interval - (lo + interval - 1) / interval;
            if (covered && (covered > out.covered_samples || (covered == out.covered_samples && native < winner))) {
                out.covered_samples = covered;
                out.recording_offset = native - start;
                winner = native;
            }
        }
        if (utc < first) { out.until = std::min(out.until,first); continue; }
        if (utc < end && start >= selected) {
            selected = start;
            out.offset = native - start;
            out.until = std::min(out.until,end);
            out.paired = true;
        }
    }
    xSemaphoreGive(metadata_mutex);
    return ready;
}

void release_page(Page &page) {
    aircannect::Memory::free(page.sessions);
    page = {};
}

PageResult copy_page(const char *since, Page &out, const char *cursor, uint32_t limit,
                     bool descending) {
    if (out.sessions) return PageResult::Busy;
    out = {};
    if (since && !valid_day(since)) return PageResult::InvalidDay;
    if (!limit || limit > MAX_PAGE_SIZE) return PageResult::InvalidLimit;
    Row after;
    if (cursor) {
        if (strnlen(cursor, sizeof(out.next_cursor)) != sizeof(out.next_cursor) - 1 || cursor[8] != '/')
            return PageResult::InvalidCursor;
        memcpy(after.value.therapy_day, cursor, 8);
        memcpy(after.value.file_prefix, cursor + 9, 15);
        if (!valid_day(after.value.therapy_day) ||
            !parse_prefix(after.value.file_prefix, after.value.start_seconds))
            return PageResult::InvalidCursor;
    }
    if (!metadata_mutex || !SdStorage::mounted() || !SdStorage::local_access_allowed())
        return PageResult::Unavailable;
    if (xSemaphoreTake(metadata_mutex, 0) != pdTRUE) return PageResult::Busy;
    const auto copy = [&]() -> PageResult {
        Status catalog;
        get_status(catalog);
        const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        const auto publication = live_snapshot();
        if (!catalog.ready || !history_ready || catalog_generation != catalog.generation ||
            files_revision != files || !str_known ||
            str_files_revision != SdStorage::files_revision(SdStorage::FileScope::Str))
            return PageResult::Unavailable;
        const bool live_selected = publication.present && publication.files_revision == files;
        Row live_row;
        live_row.value = publication.value;
        live_row.scanned = ALL_FILES;
        const Row *selected[MAX_PAGE_SIZE];
        uint32_t count = 0, matches = 0;
        const auto before = [descending](const Row *a, const Row *b) {
            const int day = strcmp(a->value.therapy_day, b->value.therapy_day);
            const int key = day ? day : strcmp(a->value.file_prefix, b->value.file_prefix);
            return descending ? key > 0 : key < 0;
        };
        // Retain only the requested page, regardless of the catalog's stored order.
        const auto consider = [&](const Row &row) {
            if ((since && strcmp(row.value.therapy_day, since) < 0) ||
                (cursor && !before(&after, &row))) return;
            ++matches;
            if (count < limit) {
                selected[count++] = &row;
                std::push_heap(selected, selected + count, before);
            } else if (before(&row, selected[0])) {
                std::pop_heap(selected, selected + count, before);
                selected[count - 1] = &row;
                std::push_heap(selected, selected + count, before);
            }
        };
        bool merged = false;
        for (uint32_t i = 0; i < row_count; ++i) {
            const bool current = live_selected && !strcmp(rows[i].value.file_prefix, publication.value.file_prefix);
            merged |= current;
            consider(current ? live_row : rows[i]);
        }
        if (live_selected && !merged) consider(live_row);
        std::sort_heap(selected, selected + count, before);
        for (uint32_t i = 0; i < count; ++i)
            if (selected[i]->scanned != ALL_FILES) return PageResult::Unavailable;
        const size_t bytes = size_t(count) * sizeof(SessionMetadata);
        out.sessions = bytes ? static_cast<SessionMetadata *>(
            aircannect::Memory::alloc_large(bytes, bytes <= 4096)) : nullptr;
        if (bytes && !out.sessions) return PageResult::Unavailable;
        for (uint32_t i = 0; i < count; ++i) out.sessions[out.count++] = selected[i]->value;
        if (matches > count) {
            const auto &last = out.sessions[count - 1];
            snprintf(out.next_cursor, sizeof(out.next_cursor), "%s/%s", last.therapy_day, last.file_prefix);
        }
        out.str = str_metadata;
        const auto latest = live_snapshot();
        Status current;
        get_status(current);
        if (!current.ready || current.generation != catalog_generation ||
            latest.revision != publication.revision ||
            files != SdStorage::files_revision(SdStorage::FileScope::SessionFiles) ||
            str_files_revision != SdStorage::files_revision(SdStorage::FileScope::Str) ||
            !SdStorage::mounted() || !SdStorage::local_access_allowed()) {
            release_page(out);
            return PageResult::Unavailable;
        }
        return PageResult::Ready;
    };
    const auto result = copy();
    xSemaphoreGive(metadata_mutex);
    return result;
}

}  // namespace EdfCatalog

#else

namespace EdfCatalog {
void publish_session(const SessionMetadata &) {}
void observe_session(uint32_t, const Entry &, uint8_t, const uint32_t *, uint32_t, uint32_t) {}
uint32_t refresh_metadata(SdStorage::Session &, uint32_t *) { return UINT32_MAX; }
bool clock_window(int64_t, ClockWindow &, uint32_t, uint32_t) { return false; }
AlignmentState alignment(uint32_t, uint32_t, Alignment &, AlignmentWait &wait) { wait = {}; return AlignmentState::Unsupported; }
bool AlignmentWait::signalled() { return false; }
void release_page(Page &page) { page = {}; }
PageResult copy_page(const char *, Page &out, const char *, uint32_t, bool) {
    out = {};
    return PageResult::Unavailable;
}
}

#endif

#include "sleephq_sync.h"
#include "sd_storage.h"
#include <FS.h>

#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <esp_rom_md5.h>
#include <stdlib.h>
#include <new>
#include <memory>
#include <algorithm>
#include <string_view>

#include "air10_clock.h"
#include "air10_edf.h"
#include "crc.h"
#include "edf_session_name.h"
#include "export_files.h"
#include "export_records.h"
#include "export_upload.h"
#include "hex_util.h"
#include "debug_log.h"
#include "sleephq_client.h"
#include "string_util.h"
#include "memory_manager.h"
#include "large_text_buffer.h"

namespace SleepHqSync {
namespace {

constexpr auto SleepHqLog = log_category(ExportSync::Engine::SleepHq);

using ExportSync::RecordingFiles;
using aircannect::BackgroundOperationControl;
using aircannect::BackgroundOperationStop;
using aircannect::SleepHqClient;
using aircannect::SleepHqImportInfo;
using aircannect::SleepHqImportStatusKind;
using aircannect::SleepHqUploadRequest;
using aircannect::ExportUploadResult;
using aircannect::copy_cstr;
using aircannect::sleephq_classify_import_status;

constexpr uint8_t JOURNAL_VERSION = 1;
constexpr size_t JOURNAL_SIZE = 64;
constexpr size_t JOURNAL_CRC_OFFSET = JOURNAL_SIZE - 4;
constexpr size_t DAY_JOURNAL_SIZE = 64;
constexpr size_t MARKER_SIZE = 20;
constexpr size_t FILE_COUNT = 13;
static_assert(RecordingFiles::RootCount + RecordingFiles::PerSession == FILE_COUNT);
constexpr const char *STR_NAME = RecordingFiles::Roots[RecordingFiles::Str] + 1;
constexpr uint8_t PHASE_UPLOADING = 1;
constexpr uint8_t PHASE_PROCESSING = 2;
constexpr uint32_t IMPORT_POLL_INTERVAL_MS = 5000;
constexpr uint32_t IMPORT_POLL_TIMEOUT_MS = 15 * 60 * 1000UL;

// Traversal order for diagnostics, not a persisted format or control state.
enum class WorkStage : uint8_t {
    Hash = 1, ExistingImport, Discovery, Compare, Destination, Target,
    Files, Verify, Process, Confirm,
};

static void checkpoint(Progress &progress, WorkStage stage, const char *phase,
                        uint32_t index = 0) {
    progress.phase = phase;
    progress.checkpoint_step = (uint32_t(stage) << 24) + index;
    progress.checkpoint_units = 0;
}

struct Journal {
    uint8_t phase;
    uint8_t flags;
    uint16_t uploaded_mask;
    uint32_t import_id;
    uint32_t team_id;
    uint32_t finalized_epoch;
    uint32_t str_digest;
    char therapy_day[9];
    char file_prefix[16];
};

enum class JournalLoad : uint8_t {
    Unavailable,
    Missing,
    Valid,
    Invalid,
    MalformedDay,
};

struct StatePaths {
    char directory[48];
    char journal[80];
};

using FileReader = ExportSync::FileReader<Progress>;

static void set_error(char *out, size_t out_size, const char *error) {
    copy_cstr(out, out_size, error ? error : "sleephq_sync_failed");
}

static bool operation_allows(const BackgroundOperationControl &operation,
                             char *error, size_t error_size) {
    const BackgroundOperationStop stop = operation.stop_reason(millis());
    if (stop == BackgroundOperationStop::None) return true;
    set_error(error, error_size,
              aircannect::background_operation_stop_error(stop));
    return false;
}

template <typename F>
static bool network_request(Progress &progress, BackgroundOperationControl &operation, F &&request,
                            bool *uncertain = nullptr, bool lookup = false) {
    progress.issued = true;
    bool resumed;
    const bool ok = ExportSync::with_network(progress, operation, request, lookup, resumed, uncertain);
    auto *run = progress.transfer;
    if (run && run->take_client_step()) {
        if (uncertain) *uncertain = false;
        if (resumed) return progress.again();
        return false;
    }
    return ok;
}

static bool create_destination(SleepHqClient &client, uint32_t team, SleepHqImportInfo &info,
                               BackgroundOperationControl &operation, Progress &progress, bool oximetry) {
    progress.needs_receipt = true;
    const bool created = network_request(progress, operation, [&] {
        return client.create_import(team, info, &operation, oximetry);
    });
    progress.needs_receipt = false;
    return created;
}

static void publish(const Progress &progress, ProgressCallback callback,
                    void *context) {
    if (callback) callback(context, progress);
}

static uint32_t config_hash(const Config &config) {
    uint32_t crc = crc32_ieee_initial();
    const char *values[] = {
        config.client_id, config.team_id, config.device_id,
    };
    for (const char *value : values) {
        crc = crc32_ieee_update(
            crc, reinterpret_cast<const uint8_t *>(value), strlen(value));
        const uint8_t separator = '\n';
        crc = crc32_ieee_update(crc, &separator, 1);
    }
    return crc32_ieee_finish(crc);
}

static bool build_state_paths(ExportSync::ReceiptAccount account, StatePaths &paths) {
    if (!ExportSync::account_directory(account.destination, account.hash, paths.directory, sizeof(paths.directory)))
        return false;
    const int journal_length = snprintf(
        paths.journal, sizeof(paths.journal), "%s/inflight.bin",
        paths.directory);
    return journal_length > 0 &&
           static_cast<size_t>(journal_length) < sizeof(paths.journal);
}

static bool build_state_paths(const Config &config, StatePaths &paths) {
    return build_state_paths({config.destination, config_hash(config)}, paths);
}

static bool valid_digits(const char *text, size_t length) {
    for (size_t i = 0; i < length; i++)
        if (text[i] < '0' || text[i] > '9') return false;
    return true;
}

static bool decode_journal(const uint8_t *data, Journal &journal) {
    if (memcmp(data, "ABSQ", 4) != 0 || data[4] != JOURNAL_VERSION ||
        (data[5] != PHASE_UPLOADING && data[5] != PHASE_PROCESSING) ||
        SdStorage::get_le16(data + 10) != FILE_COUNT || !SdStorage::get_le32(data + 12) ||
        !SdStorage::get_le32(data + 16) ||
        SdStorage::get_le32(data + JOURNAL_CRC_OFFSET) !=
            crc32_ieee(data, JOURNAL_CRC_OFFSET) ||
        !EdfSessionName::day({reinterpret_cast<const char *>(data + 24), 8}) ||
        !EdfSessionName::prefix({reinterpret_cast<const char *>(data + 32), 15})) {
        return false;
    }

    memset(&journal, 0, sizeof(journal));
    journal.phase = data[5];
    journal.flags = data[6];
    journal.uploaded_mask = SdStorage::get_le16(data + 8);
    journal.import_id = SdStorage::get_le32(data + 12);
    journal.team_id = SdStorage::get_le32(data + 16);
    journal.finalized_epoch = SdStorage::get_le32(data + 20);
    journal.str_digest = SdStorage::get_le32(data + 48);
    memcpy(journal.therapy_day, data + 24, 8);
    memcpy(journal.file_prefix, data + 32, 15);
    return true;
}

static JournalLoad load_journal(SdStorage::Session &access, const StatePaths &paths,
                                Journal &journal, ExportRecords::SessionReceipts *receipts) {
    uint8_t data[JOURNAL_SIZE]; size_t size = 0;
    const auto result = receipts ? receipts->find(access, paths.journal, data, sizeof(data), size)
                                 : ExportRecords::read(access, paths.journal, data, sizeof(data), size);
    if (result == ExportRecords::State::Failed) return JournalLoad::Unavailable;
    if (result == ExportRecords::State::Missing) return JournalLoad::Missing;
    return result == ExportRecords::State::Ready && size == sizeof(data) && decode_journal(data, journal)
        ? JournalLoad::Valid : JournalLoad::Invalid;
}

static bool remove_journal(SdStorage::Session &access, const StatePaths &paths) {
    return ExportRecords::erase(access, paths.journal);
}

static bool marker_path(const StatePaths &paths,
                        const EdfCatalog::Entry &entry,
                        char *path, size_t path_size) {
    const int length = snprintf(path, path_size, "%s/%s.done", paths.directory, entry.file_prefix);
    return length > 0 && static_cast<size_t>(length) < path_size;
}

static void encode_marker(const EdfCatalog::Entry &entry, uint8_t *data, bool external_details = false) {
    memset(data, 0, MARKER_SIZE);
    memcpy(data, "ABSD", 4);
    data[4] = JOURNAL_VERSION;
    data[5] = entry.flags;
    data[6] = external_details; // STR digest observed locally; no shared roots were delivered.
    SdStorage::put_le32(data + 8, entry.finalized_epoch);
    SdStorage::put_le32(data + 12, entry.str_digest);
    SdStorage::put_le32(data + 16, crc32_ieee(data, 16));
}

static bool marker_valid(SdStorage::Session &storage, const StatePaths &paths,
                         const EdfCatalog::Entry &entry, bool include_str = true,
                         bool *str_changed = nullptr, bool *read_failed = nullptr,
                         ExportRecords::SessionReceipts *receipts = nullptr) {
    char path[80];
    if (!marker_path(paths, entry, path, sizeof(path))) return false;
    uint8_t data[MARKER_SIZE];
    size_t size = 0;
    const auto result = receipts ? receipts->find(storage, path, data, sizeof(data), size)
                                 : ExportRecords::read(storage, path, data, sizeof(data), size);
    if (read_failed) *read_failed = result == ExportRecords::State::Failed;
    const bool valid = result == ExportRecords::State::Ready &&
        (size == sizeof(data) || size == 16) &&
        memcmp(data, "ABSD", 4) == 0 && data[4] == JOURNAL_VERSION &&
        ((data[5] ^ entry.flags) & ~EdfCatalog::ENTRY_STR_READY) == 0 &&
        SdStorage::get_le32(data + 8) == entry.finalized_epoch &&
        SdStorage::get_le32(data + size - 4) == crc32_ieee(data, size - 4);
    const bool changed = valid && (data[5] != entry.flags ||
        (size == 16 ? 0 : SdStorage::get_le32(data + 12)) != entry.str_digest);
    if (str_changed) *str_changed = changed;
    return valid && (!include_str || !changed);
}

// snapshot_day sorts by file prefix. Stream one calendar month's slice
// directly into the bank writer without allocating a second session list.
struct SessionMarkers {
    const EdfCatalog::Entry *first, *last;
    bool external;

    bool write(SdStorage::Session &storage, const char *path,
               const uint8_t *journal = nullptr, size_t size = 0) {
        using Row = ExportRecords::Table::Row;
        auto keep = [](const Row &row, void *ctx) {
            const auto &s = *static_cast<SessionMarkers *>(ctx);
            const auto prefix = ExportRecords::session_key(row.key, strlen(row.key));
            if (prefix.size() != 15) return true;
            const auto *match = std::lower_bound(s.first, s.last, prefix,
                [](const auto &entry, std::string_view key) { return entry.file_prefix < key; });
            return match == s.last || match->file_prefix != prefix;
        };
        auto append = [](uint32_t index, Row &row, void *ctx) {
            const auto &s = *static_cast<SessionMarkers *>(ctx);
            const auto &entry = s.first[index];
            snprintf(row.key, sizeof(row.key), "%s.done", entry.file_prefix);
            row.present = true;
            row.size = MARKER_SIZE;
            encode_marker(entry, row.data, s.external);
            return true;
        };
        return ExportRecords::confirm_month(storage, path, journal, size, keep, this, append, last - first);
    }
};

static bool status_needs_process(const char *status) {
    return !status || !status[0] || strcasecmp(status, "created") == 0 ||
           strcasecmp(status, "new") == 0 ||
           strcasecmp(status, "ready") == 0 ||
           strcasecmp(status, "uploaded") == 0 ||
           strcasecmp(status, "uploading") == 0;
}

static bool day_confirmed(SdStorage::Session &storage, const StatePaths &account,
                          const char *day, ExportRecords::SessionReceipts *receipts);

}  // namespace

bool configured(const Config &config) {
    return config.client_id[0] && config.client_secret[0];
}

bool AccountCheck::step(const Config &config, BackgroundOperationControl &operation,
                        char *error, size_t error_size, bool &done) {
    done = false;
    if (!initialized) {
        if ((config.team_id[0] && (!aircannect::parse_uint32_decimal(config.team_id, team) || !team)) ||
            (config.device_id[0] && (!aircannect::parse_uint32_decimal(config.device_id, device) || !device))) {
            set_error(error, error_size, "invalid_team_or_device_id");
            return false;
        }
        if (!client.configure(config)) {
            set_error(error, error_size, client.last_error());
            return false;
        }
        initialized = true;
    }
    if (!page) {
        if (client.resolve_team_id(team, &operation)) {
            page = 1;
            return true;
        }
    } else {
        struct Selection { uint32_t id; bool found; } selection{device, false};
        size_t count = 0;
        bool more = false;
        if (client.list_team_machines(team, page, device ? 25 : 1,
            [](void *ctx, const aircannect::SleepHqMachine &machine) {
                auto &selected = *static_cast<Selection *>(ctx);
                if (machine.id == selected.id) selected.found = true;
                return true;
            }, &selection, count, more, &operation)) {
            done = !device || selection.found;
            if (done || more) {
                ++page;
                return true;
            }
            set_error(error, error_size, "device_not_in_team");
            return false;
        }
    }
    if (client.take_next_step()) return true;
    set_error(error, error_size, client.last_error());
    return false;
}

bool complete(SdStorage::Session &storage, const Config &config,
              const EdfCatalog::Entry &entry) {
    PendingFiles files;
    bool incomplete;
    char error[32];
    return pending_files(storage, config, entry, files, incomplete, error, sizeof(error)) && !incomplete;
}

bool pending_files(SdStorage::Session &storage, const Config &config,
                   const EdfCatalog::Entry &entry, PendingFiles &files,
                   bool &incomplete, char *error, size_t error_size,
                   ExportRecords::SessionReceipts *receipts) {
    if (!configured(config)) {
        files = PendingFiles::None;
        incomplete = false;
        set_error(error, error_size, "not_configured");
        return false;
    }
    return pending_receipts(storage, {config.destination, config_hash(config)}, entry,
                            files, incomplete, error, error_size, receipts);
}

bool pending_receipts(SdStorage::Session &storage, ExportSync::ReceiptAccount account,
                      const EdfCatalog::Entry &entry, PendingFiles &files,
                      bool &incomplete, char *error, size_t error_size,
                      ExportRecords::SessionReceipts *receipts) {
    files = PendingFiles::None;
    incomplete = false;
    StatePaths paths = {};
    if (!build_state_paths(account, paths)) {
        set_error(error, error_size, "not_configured");
        return false;
    }
    bool changed = false;
    const bool marked = marker_valid(storage, paths, entry, true, &changed, nullptr, receipts);
    if (marked && day_confirmed(storage, paths, entry.therapy_day, receipts)) return true;
    incomplete = true;
    files = marked ? PendingFiles::None : changed ? PendingFiles::Roots : PendingFiles::Recording;
    Journal journal = {};
    const auto loaded = load_journal(storage, paths, journal, receipts);
    if (loaded == JournalLoad::Unavailable || loaded == JournalLoad::Invalid) {
        set_error(error, error_size, loaded == JournalLoad::Invalid
            ? "inflight_invalid" : "storage_unavailable");
        return false;
    }
    return true;
}

Run::Run(const Config &config, StorageAccessCallback access, void *access_context,
         ExportRecords::SessionReceipts *receipts)
    : account_{config.destination, config_hash(config)}, access_(access), access_context_(access_context),
      receipts_(receipts) {
    client_.configure(config);
}

uint32_t account_hash(const Config &config) { return config_hash(config); }

bool Run::resume(SdStorage::Session &storage, BackgroundOperationControl &operation,
                 Progress &progress, ProgressCallback callback, void *context,
                 char *error, size_t error_size, BacklogChanges *changes) {
    progress.poll_delay_ms = 0;
    refresh_pending_ = false;
    if (changes) *changes = {};
    StatePaths paths;
    if (!build_state_paths(account_, paths)) return false;
    Journal legacy = {};
    if (progress.next_step) {
        copy_cstr(legacy.therapy_day, sizeof(legacy.therapy_day), progress.current_day);
        return sync_day(storage, legacy.therapy_day, false, operation, progress,
                        callback, context, error, error_size, changes);
    }
    const auto loaded = load_journal(storage, paths, legacy, receipts_);
    if (loaded == JournalLoad::Missing) return true;
    if (loaded != JournalLoad::Valid) {
        set_error(error, error_size, loaded == JournalLoad::Invalid
            ? "inflight_invalid" : "storage_unavailable");
        return false;
    }
    return sync_day(storage, legacy.therapy_day, false, operation, progress,
                    callback, context, error, error_size, changes);
}


namespace {

using aircannect::Memory::free;
using aircannect::SleepHqRemoteFile;

// One day's inventory; large or unusual days require PSRAM, not internal heap.
enum class FileMatch : uint8_t { Missing, NameOnly, SameSize, Candidate, Multiple, Recorded, Exact };

struct DayFile {
    char name[RecordingFiles::NameSize] = {};
    // While deferred this slot can hold a remote candidate, never a local proof.
    char hash[33] = {};
    uint64_t size = 0;
    uint32_t source_epoch = 0;
    uint8_t root_bit = 0;
    bool optional_crc = false, missing = false, deferred = false;
    bool present = false;
    bool processed = false, keep_processed = false;
    bool seen = false;
    bool counted = false;
    FileMatch page_match = FileMatch::Missing, remote_match = FileMatch::Missing;

    bool is_str() const { return root_bit == RecordingFiles{RecordingFiles::Str}.root_bit(); }
    bool covered() const { return present || keep_processed; }

    FileMatch compare(const SleepHqRemoteFile &remote) {
        if (remote.size != size) return FileMatch::NameOnly;
        if (!remote.content_hash[0]) return FileMatch::SameSize;
        if (!deferred) return strcmp(remote.content_hash, hash) ? FileMatch::SameSize : FileMatch::Exact;
        if (!hash[0]) copy_cstr(hash, sizeof(hash), remote.content_hash);
        return strcmp(remote.content_hash, hash) ? FileMatch::Multiple : FileMatch::Candidate;
    }
};

struct DayFiles {
    static constexpr size_t Limit = 4096;
    DayFile *items = nullptr;
    size_t count = 0, capacity = 0;
    ~DayFiles() { clear(); }

    void clear() {
        free(items);
        items = nullptr;
        count = capacity = 0;
    }

    void swap(DayFiles &other) {
        std::swap(items, other.items);
        std::swap(count, other.count);
        std::swap(capacity, other.capacity);
    }

    void sort() {
        qsort(items, count, sizeof(DayFile), [](const void *a, const void *b) {
            return strcmp(static_cast<const DayFile *>(a)->name, static_cast<const DayFile *>(b)->name);
        });
    }

    // Once processing starts only the root hashes (next day) and their
    // presence mask (rejection) are still needed. Confirmation uses entries.
    void retain_roots() {
        if (!count) return;
        count = std::remove_if(items, items + count,
            [](const DayFile &file) { return !file.root_bit; }) - items;
        if (count == capacity) return;
        if (!count) {
            clear();
        } else if (auto *smaller = aircannect::Memory::realloc_large(items, count * sizeof(DayFile))) {
            items = static_cast<DayFile *>(smaller);
            capacity = count;
        }
    }

    uint8_t root_mask() const {
        uint8_t mask = 0;
        for (size_t i = 0; i < count; ++i) mask |= items[i].root_bit;
        return mask;
    }

    DayFile *find(const char *name) {
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(items[i].name, name)) return &items[i];
        return nullptr;
    }

    bool reserve(uint32_t sessions, char *error, size_t error_size) {
        if (items) return true;
        if (sessions > (Limit - RecordingFiles::RootCount) / RecordingFiles::PerSession) {
            set_error(error, error_size, "request_too_large");
            return false;
        }
        capacity = RecordingFiles::RootCount + sessions * RecordingFiles::PerSession;
        const auto bytes = capacity * sizeof(DayFile);
        items = static_cast<DayFile *>(aircannect::Memory::alloc_large(bytes, bytes <= 8192));
        if (!items) {
            set_error(error, error_size, "day_inventory_alloc");
            return false;
        }
        return true;
    }
};

// Bump only when changed CPAP submissions warrant retrying a rejected import.
// Zero keeps the fingerprint of existing ABHD v1 rejections.
static constexpr uint32_t CpapSubmissionVersion = 0;

struct DaySnapshot {
    EdfCatalog::Entry *entries = nullptr;
    uint32_t count = 0;
    DayFiles files;
    ~DaySnapshot() { free(entries); }

    // SleepHQ replaces the graph for a mask interval when it processes
    // any recording in it. Keep every member of an affected interval.
    // Exclude files only after matching the entire date.
    void select_attachments(SdStorage::Session &storage, bool submitted) {
        if (count < 2) return;
        bool affected = false, reusable = false;
        for (size_t i = 0; i < files.count; ++i) {
            const auto &file = files.items[i];
            if (file.root_bit) continue;
            // After a lost process reply the whole date may now be
            // processed. The verified submission identifies its members.
            affected |= !file.processed || (submitted && file.present);
            reusable |= file.processed && !file.present;
        }
        // A correction to STR alone has no known subset of affected EDFs.
        if (!reusable || !affected) return;

        Air10Clock::Calendar calendar;
        if (!Air10Clock::parse_file_time(entries[0].therapy_day, "120000", calendar)) return;
        const auto noon = Air10Clock::civil_seconds(calendar);
        const auto day = noon / 86400;
        if (day < 0 || day >= UINT16_MAX) return;
        Air10Edf::StrRecord record;
        Air10Edf::StrRecord::Intervals masks;
        SdStorage::Reader reader;
        if (!reader.open(storage, RecordingFiles::Roots[RecordingFiles::Str]) ||
            !record.read(reader, day, &masks)) return;

        // Both arrays are sorted by prefix. Missing sidecars were removed,
        // so find each recording's actual file range in a single pass.
        const auto &sad = Air10Edf::sad_schema();
        struct Group { uint16_t end = 0; bool changed = false; };
        Group groups[Air10Edf::StrRecord::MaskCount];
        unsigned mask = 0;
        size_t pos = 0;
        for (uint32_t i = 0; i < count; ++i) {
            const auto &entry = entries[i];
            const auto &prefix = entry.file_prefix;
            if (!(entry.flags & EdfCatalog::ENTRY_STR_READY) ||
                !EdfSessionName::valid(entry.therapy_day, prefix) ||
                !Air10Clock::parse_file_time(prefix, prefix + 9, calendar)) return;
            const auto seconds = Air10Clock::civil_seconds(calendar) - noon;
            if (seconds < 0 || seconds >= 86400) return;
            const auto minute = seconds / 60;
            while (mask < Air10Edf::StrRecord::MaskCount && minute >= masks[mask].off) ++mask;
            if (mask == Air10Edf::StrRecord::MaskCount || minute < masks[mask].on) return;
            auto &group = groups[mask];
            const size_t first = pos;
            while (pos < files.count && !strncmp(files.items[pos].name, prefix, sizeof(prefix) - 1)) {
                const auto &file = files.items[pos++];
                // SAD has a fixed layout and one record per complete minute.
                // Its known size can disprove a match without reopening it.
                if (!strcmp(file.name + sizeof(prefix), "SAD.edf") &&
                    file.size > Air10Edf::header_size(sad) +
                                (masks[mask].off - minute) * Air10Edf::record_size(sad)) return;
                group.changed |= !file.processed || file.remote_match != FileMatch::Missing;
            }
            if (first == pos) return;
            group.end = pos;
        }
        if (pos < files.count && !files.items[pos].root_bit) return;
        pos = 0;
        for (const auto &group : groups) {
            while (pos < group.end) files.items[pos++].keep_processed = !group.changed;
        }
    }

    SessionMarkers markers(const char *month, bool external) const {
        const auto end = entries + count;
        const auto first = std::lower_bound(entries, end, month,
            [](const auto &entry, const char *date) { return strncmp(entry.file_prefix, date, 6) < 0; });
        const auto last = std::upper_bound(first, end, month,
            [](const char *date, const auto &entry) { return strncmp(date, entry.file_prefix, 6) < 0; });
        return {first, last, external};
    }

    uint32_t catalog_fingerprint(uint32_t version = CpapSubmissionVersion) const {
        uint32_t crc = crc32_ieee_initial() ^ version;
        for (uint32_t i = 0; i < count; ++i) {
            // snapshot_day sorts by prefix, the key of each session marker.
            const auto &entry = entries[i];
            uint8_t marker[MARKER_SIZE];
            encode_marker(entry, marker);
            crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(entry.file_prefix),
                                    strlen(entry.file_prefix) + 1);
            crc = crc32_ieee_update(crc, marker, sizeof(marker) - sizeof(uint32_t));
        }
        return crc32_ieee_finish(crc);
    }

    void swap(DaySnapshot &other) {
        std::swap(entries, other.entries);
        std::swap(count, other.count);
        files.swap(other.files);
    }
};

enum class ProcessResult : uint8_t { None = 0, TimedOut = 2, Rejected = 3 };

struct DayState {
    // Record the destination before any upload and the full date proof
    // before STR. Only a shared ID needs splitting.
    static constexpr uint8_t Joined = 3, Submitted = 4;
    uint32_t import_id = 0, team_id = 0, fingerprint = 0;
    uint8_t phase = 0; // 0 confirmed, 1 preparing files, 2 process submitted/unknown
    ProcessResult result = ProcessResult::None;
    uint8_t rejected_roots = 0; // Older ABHD v1 records left byte 7 zero.
    bool single = false; // Phases 1/2 with a date proof, or a one-date month in phase 4.
    // ABHD bytes 20..51. Before submission there is no processing timestamp,
    // so the owner can store the intended STR hash and length instead.
    uint8_t revision[32] = {};

    bool grouped() const { return phase == Joined || phase == Submitted; }
    bool submitted() const { return phase == PHASE_PROCESSING || phase == Submitted; }
    bool has_str_proof() const { return phase == Joined ? str_size() != 0 : phase == PHASE_UPLOADING && single; }

    const char *processed_at() const { return has_str_proof() ? "" : reinterpret_cast<const char *>(revision); }

    void set_processed_at(const char *timestamp) {
        memset(revision, 0, sizeof(revision));
        copy_cstr(reinterpret_cast<char *>(revision), sizeof(revision), timestamp);
    }

    bool retains_str(FileMatch match, uint32_t proof) const {
        if (grouped() || proof != fingerprint || match == FileMatch::Missing || match == FileMatch::Exact)
            return false;
        // An upload must match the saved object. After verification (also
        // when retrying a rejection) the date proof replaces its hash.
        return !has_str_proof() || match == FileMatch::Recorded;
    }

    bool select_files(uint32_t proof, const DayFile *str, bool shared, char *error, size_t error_size) {
        if (str && retains_str(str->remote_match, proof)) return true;
        size_t bytes;
        memset(revision, 0, sizeof(revision));
        if (!str || !aircannect::hex_decode(str->hash, 32, revision, 16, bytes)) {
            set_error(error, error_size, "source_changed");
            return false;
        }
        phase = shared ? Joined : PHASE_UPLOADING;
        single = !shared;
        fingerprint = proof;
        SdStorage::put_le32(revision + 16, uint32_t(str->size));
        SdStorage::put_le32(revision + 20, uint32_t(str->size >> 32));
        return true;
    }

    uint64_t str_size() const {
        return SdStorage::get_le32(revision + 16) | (uint64_t(SdStorage::get_le32(revision + 20)) << 32);
    }

    void str_hash(char (&out)[33]) const {
        aircannect::hex_encode(revision, 16, out, sizeof(out), aircannect::HexCase::Lower);
    }
};

static bool day_paths(const StatePaths &account, const char *day, StatePaths &paths) {
    if (!day || !EdfSessionName::day(day)) return false;
    paths = account;
    const int n = snprintf(paths.journal, sizeof(paths.journal), "%s/day_%s.bin", paths.directory, day);
    return n > 0 && static_cast<size_t>(n) < sizeof(paths.journal);
}

static JournalLoad load_day(SdStorage::Session &storage, const StatePaths &paths,
                            const char *day, DayState &state, ExportRecords::SessionReceipts *receipts = nullptr) {
    // Read the whole row so an oversized payload is distinct from a broken bank.
    uint8_t b[sizeof(ExportRecords::Table::Row::data)]; size_t size = 0;
    const auto loaded = receipts ? receipts->find(storage, paths.journal, b, sizeof(b), size)
                                 : ExportRecords::read(storage, paths.journal, b, sizeof(b), size);
    if (loaded == ExportRecords::State::Failed) return JournalLoad::Unavailable;
    if (loaded == ExportRecords::State::Missing) return JournalLoad::Missing;
    if (loaded != ExportRecords::State::Ready) return JournalLoad::Invalid;
    if (size != DAY_JOURNAL_SIZE) return JournalLoad::MalformedDay;
    const auto result = static_cast<ProcessResult>(b[6]);
    const bool valid = !memcmp(b, "ABHD", 4) && b[4] == 1 && b[5] <= DayState::Submitted &&
        (b[5] < DayState::Joined || (SdStorage::get_le32(b + 8) && SdStorage::get_le32(b + 12))) &&
        (result == ProcessResult::None ||
         ((result == ProcessResult::TimedOut || result == ProcessResult::Rejected) &&
          b[5] && SdStorage::get_le32(b + 8) && SdStorage::get_le32(b + 12))) &&
        !memcmp(b + 52, day, 8) && b[51] == 0 &&
        SdStorage::get_le32(b + 60) == crc32_ieee(b, 60);
    if (valid) {
        state.phase = b[5];
        state.result = result;
        state.rejected_roots = result == ProcessResult::Rejected ? b[7] : 0;
        state.single = result != ProcessResult::Rejected && b[7] == 1;
        state.import_id = SdStorage::get_le32(b + 8);
        state.team_id = SdStorage::get_le32(b + 12);
        state.fingerprint = SdStorage::get_le32(b + 16);
        memcpy(state.revision, b + 20, sizeof(state.revision));
    }
    return valid ? JournalLoad::Valid : JournalLoad::MalformedDay;
}

static bool day_confirmed(SdStorage::Session &storage, const StatePaths &account,
                          const char *day, ExportRecords::SessionReceipts *receipts) {
    StatePaths paths;
    DayState state;
    return day_paths(account, day, paths) &&
        load_day(storage, paths, day, state, receipts) == JournalLoad::Valid &&
        state.phase == 0 && state.team_id;
}

static void encode_day(const char *day, const DayState &state, uint8_t (&b)[DAY_JOURNAL_SIZE]) {
    memset(b, 0, sizeof(b));
    memcpy(b, "ABHD", 4);
    b[4] = 1;
    b[5] = state.phase;
    b[6] = uint8_t(state.result);
    if (state.result == ProcessResult::Rejected) b[7] = state.rejected_roots;
    else if (state.phase) b[7] = state.single;
    SdStorage::put_le32(b + 8, state.import_id);
    SdStorage::put_le32(b + 12, state.team_id);
    SdStorage::put_le32(b + 16, state.fingerprint);
    memcpy(b + 20, state.revision, sizeof(state.revision));
    memcpy(b + 52, day, 8);
    SdStorage::put_le32(b + 60, crc32_ieee(b, 60));
}

static bool save_day(SdStorage::Session &storage, const StatePaths &paths,
                      const char *day, const DayState &state, const char *note = nullptr) {
    uint8_t b[DAY_JOURNAL_SIZE];
    encode_day(day, state, b);
    return ExportRecords::write(storage, paths.journal, b, sizeof(b), true, note);
}

static void file_path(const char *day, const DayFile &file, char *out, size_t size) {
    RecordingFiles::path(day, file.root_bit, file.name, out, size);
}

struct HashCursor : ExportSync::PayloadHash {
    char name[RecordingFiles::NameSize] = {};
    uint64_t size = 0;
};

static bool hash_file(SdStorage::Session &storage, const char *day, DayFile &file,
                      BackgroundOperationControl &operation, Progress &progress,
                      char *error, size_t error_size, HashCursor *saved = nullptr,
                      bool size_only = false) {
    char path[128];
    file_path(day, file, path, sizeof(path));
    copy_cstr(progress.file, sizeof(progress.file), path);
    SdStorage::Reader reader;
    if (!reader.open(storage, path)) {
        if (file.optional_crc && reader.missing() && storage.valid()) {
            if (saved) saved->name[0] = 0;
            file.missing = true;
            return true;
        }
        if (reader.missing()) snprintf(error, error_size, "local_missing:%s", path);
        else set_error(error, error_size, "source_read_failed");
        return false;
    }
    if (file.deferred && reader.size() != file.size) {
        set_error(error, error_size, "source_changed");
        return false;
    }
    file.size = reader.size();
    // Reader reuses the DATALOG date directory even for a size-only lookup.
    if (size_only) {
        file.deferred = true;
        return true;
    }
    HashCursor local;
    HashCursor &cursor = saved ? *saved : local;
    if (strcmp(cursor.name, file.name) || cursor.size != file.size) {
        copy_cstr(cursor.name, sizeof(cursor.name), file.name);
        cursor.size = file.size;
        cursor.start();
    }
    uint8_t digest[16];
    const auto result = cursor.read(reader, file.name, operation, progress, saved ? &progress.budget : nullptr, digest);
    if (result) {
        if (!*result) return progress.again();
        set_error(error, error_size, result);
        return false;
    }
    cursor.name[0] = 0;
    file.deferred = false;
    return aircannect::hex_encode(digest, sizeof(digest), file.hash,
                                  sizeof(file.hash), aircannect::HexCase::Lower);
}

static bool snapshot_day(SdStorage::Session &storage, const char *day,
                          DaySnapshot &snapshot, EdfCatalog::DayIndex *index,
                          char *error, size_t error_size) {
    if (!storage.run([&](fs::FS &) {
            return EdfCatalog::snapshot_day(day, snapshot.entries, snapshot.count, index);
        })) {
        set_error(error, error_size, storage.valid() ? "catalog_read" : "storage_unavailable");
        return false;
    }
    if (!snapshot.count) {
        set_error(error, error_size, "day_not_found");
        return false;
    }
    qsort(snapshot.entries, snapshot.count, sizeof(EdfCatalog::Entry),
        [](const void *a, const void *b) {
            return strcmp(static_cast<const EdfCatalog::Entry *>(a)->file_prefix,
                          static_cast<const EdfCatalog::Entry *>(b)->file_prefix);
        });
    for (uint32_t i = 0; i < snapshot.count; ++i) {
        const auto &entry = snapshot.entries[i];
        if (!entry.recording_ready()) {
            set_error(error, error_size, "day_not_ready");
            return false;
        }
    }
    return true;
}

static const char *relative_remote_path(const char *path) {
    if (*path == '.' && (path[1] == '/' || !path[1])) ++path;
    return *path == '/' ? path + 1 : path;
}

static bool import_has_file(SleepHqClient &client, const SleepHqUploadRequest &file, bool &found, uint32_t &page,
                            BackgroundOperationControl &operation, Progress &progress,
                            char *error, size_t error_size) {
    struct Match { const SleepHqUploadRequest &file; bool found; } match{file, false};
    auto visit = [](void *ctx, const SleepHqRemoteFile &f) {
        auto &m = *static_cast<Match *>(ctx);
        m.found |= m.file.size == f.size && !strcmp(m.file.name, f.name) &&
            !strcasecmp(relative_remote_path(m.file.path), relative_remote_path(f.path)) &&
            (!m.file.content_hash || !strcmp(m.file.content_hash, f.content_hash));
        return true;
    };
    bool more = true;
    size_t count = 0;
    if (!network_request(progress, operation, [&] {
        return client.list_import_files(file.import_id, page, visit, &match, count, more, &operation);
    }, nullptr, true)) {
        set_error(error, error_size, client.last_error());
        return false;
    }
    operation.note_progress(millis());
    if (more && !match.found) {
        ++page;
        return progress.again();
    }
    page = 1;
    found = match.found;
    return true;
}

// A lost POST reply is not a rejection. Check this import on the new connection.
static bool send_file(SleepHqClient &client, SleepHqUploadRequest file, ExportUploadResult &result, uint32_t &page,
                      BackgroundOperationControl &operation, Progress &progress,
                      char *error, size_t error_size, bool *uncertain = nullptr,
                      bool *hash_rejected = nullptr) {
    if (!page) {
        result = {};
        bool lost = false;
        if (!network_request(progress, operation, [&] {
            const bool ok = file.read ? client.upload_file(file, result) :
                client.attach_file({file.import_id, file.name, file.path, file.content_hash}, result, &operation);
            if (ok) return true;
            if (client.reply_lost()) {
                lost = true;
                return true;
            }
            const char *reason = client.last_error();
            if (hash_rejected && (!strcmp(reason, "http_400") || !strcmp(reason, "http_406") ||
                                  !strcmp(reason, "http_422"))) {
                *hash_rejected = true;
                return true;
            }
            return false;
        }, uncertain)) {
            set_error(error, error_size, client.last_error());
            return false;
        }
        if (lost) {
            // Resume the receipt lookup even if we park before its first page.
            if (uncertain) *uncertain = false;
            page = 1;
            return progress.again();
        }
    } else {
        if (!file.content_hash) file.content_hash = result.content_hash;
        bool found = false;
        if (!import_has_file(client, file, found, page, operation, progress, error, error_size)) return false;
        page = 0;
        if (!found) {
            set_error(error, error_size, "response_header_failed");
            return false;
        }
    }
    if (uncertain) *uncertain = false;
    return true;
}

// wait_import checks the server generation in both cases. Never replay a
// process request just because its acknowledgement was lost.
static bool submit_process(SleepHqClient &client, uint32_t id, BackgroundOperationControl &operation) {
    return client.process_import(id, &operation) || client.reply_lost();
}

static bool missing_import(const SleepHqClient &client) {
    const char *request = client.last_request();
    const char *id = request + (strlen(request) < 20 ? strlen(request) : 20);
    return client.last_http_status() == 404 &&
        !strcmp(client.last_error(), "http_404") &&
        !strncmp(request, "GET /api/v1/imports/", 20) &&
        id[0] && valid_digits(id, strlen(id));
}

static const char *log_rejection(const SleepHqClient &client, const SleepHqImportInfo &info) {
    const char *reason = info.failed_reason ? info.failed_reason.get() : "";
    // Keep the rejection text and import ID within the 128-byte log records.
    constexpr size_t line = 80;
    char message[2 * line + 1];
    const auto length = client.rejection_text(message, reason);
    const auto split = aircannect::ImportMessage::prefix(message, line);
    Log::logf(SleepHqLog, LOG_WARN, "import=%lu failed_reason=%.*s\n",
              (unsigned long)info.id, int(split), message);
    if (length > split)
        Log::logf(SleepHqLog, LOG_WARN, "import=%lu continued=%.*s\n",
                  (unsigned long)info.id, int(length - split), message + split);
    return reason;
}

// A delayed SD grant can separate the GET from its journal update.
// Consume the parsed status only for the import which requested it.
static bool read_import(SleepHqClient &client, uint32_t id, SleepHqImportInfo &info,
                        BackgroundOperationControl &operation, Progress &progress) {
    auto &reply = progress.pending_status;
    if (reply.id != id) {
        reply = {};
        if (!network_request(progress, operation, [&] { return client.get_import(id, reply, &operation); }, nullptr, true)) {
            reply = {};
            return false;
        }
        if (progress.waiting_sd && reply.id == id) return progress.again();
    }
    info = reply;
    reply = {};
    return true;
}

static bool wait_import(SleepHqClient &client, uint32_t id,
                         BackgroundOperationControl &operation, SleepHqImportInfo &info,
                         const char *previous, Progress &progress, ProgressCallback callback,
                         void *context, char *error, size_t error_size,
                         bool &recheck, uint32_t &deadline) {
    const bool first = !deadline;
    const bool retry = sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Failure;
    if (first) {
        deadline = millis() + IMPORT_POLL_TIMEOUT_MS;
        if (!deadline) deadline = 1;
    }
    if (!operation_allows(operation, error, error_size)) return false;
    if (!read_import(client, id, info, operation, progress)) {
        if (first && progress.next_step) deadline = 0;
        set_error(error, error_size, client.last_error());
        return false;
    }
    operation.note_progress(millis());
    copy_cstr(progress.import_status, sizeof(progress.import_status), info.status);
    publish(progress, callback, context);
    const auto kind = aircannect::sleephq_classify_import_status(info.status);
    if (kind == SleepHqImportStatusKind::Failure) {
        if (!previous) return true; // An idle failed import can be repaired.
        // A repeated old failure gets one status check next pass. After a
        // status transition, failed is conclusive even without a timestamp.
        recheck = retry && !strcmp(previous, info.processed_at);
        if (!first || !recheck) {
            set_error(error, error_size, "import_failed");
            return false;
        }
    }
    if (kind == SleepHqImportStatusKind::Success &&
        (!previous || (info.processed_at[0] && strcmp(previous, info.processed_at))))
        return true;
    if (!previous && status_needs_process(info.status)) return true;
    if (int32_t(millis() - deadline) >= 0) {
        set_error(error, error_size, "import_process_timeout");
        return false;
    }
    progress.poll_delay_ms = IMPORT_POLL_INTERVAL_MS;
    return false;
}

static uint32_t manifest_fingerprint(const DayFiles &files, const DaySnapshot *member = nullptr,
                                     size_t count = SIZE_MAX) {
    uint32_t crc = crc32_ieee_initial();
    for (size_t i = 0; i < std::min(files.count, count); ++i) {
        const auto &f = files.items[i];
        crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(f.name), strlen(f.name) + 1);
        if (member && f.is_str()) {
            // A new therapy rewrites the cumulative file. Only this date's
            // records and STR readiness belong to the proof of its delivery.
            uint8_t digest[4];
            SdStorage::put_le32(digest, member->catalog_fingerprint(0));
            crc = crc32_ieee_update(crc, digest, sizeof(digest));
        } else crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(f.hash), 32);
    }
    return crc32_ieee_finish(crc);
}

static bool verify_source(const SdStorage::Session &storage,
                           BackgroundOperationControl &operation,
                           char *error, size_t error_size) {
    // The day token is rebound only after validation on each new SD turn.
    if (!storage.valid()) {
        set_error(error, error_size, "source_changed");
        return false;
    }
    return operation_allows(operation, error, error_size);
}

}  // namespace

struct Run::DayWork {
    enum class Phase : uint8_t {
        Plan, Start, Hash, Existing, Probe, Destination, WaitTarget, Target, Files,
        Verify, Generation, Process, RecoverProcess, WaitProcess, Confirm, Done,
    };
    DaySnapshot snapshot;
    DayFiles previous;
    bool reuse_roots = false, reuse_details = false, keep_hash = false;
    EdfCatalog::DayIndex days;
    SdStorage::Session source;
    HashCursor hash;
    char day[9] = {};
    uint32_t catalog_revision = 0, files_revision = 0;
    Phase phase = Phase::Start;
    DayState state;
    Journal legacy = {};
    aircannect::SleepHqImportInfo info;
    bool resuming_target = false, grouping = false, shared_roots = false, sealing = false;
    bool changed_submission = false, rechecked = false;
    uint32_t wait_deadline = 0;
    uint32_t remote_page = 1, fingerprint = 0, confirm_index = 0;
    size_t file_index = 0;
    uint32_t uploaded_before = 0, present_before = 0, attached_before = 0;
    bool migrating = false;
    bool upload_unknown = false, process_unknown = false;
    ExportUploadResult ack{};
    uint32_t ack_page = 0;
    bool hash_rejected = false, pending_manifest = false;
    bool finished = false, matched = false, destination_pending = false;
    uint16_t counted_prefix = 0, seen_prefix = 0;

    void update_fingerprint() {
        const auto &files = snapshot.files;
        pending_manifest = std::any_of(files.items, files.items + files.count,
            [](const DayFile &file) { return file.deferred; });
        fingerprint = pending_manifest ? 0 : manifest_fingerprint(files, &snapshot);
    }

    // Outside a short SD handoff the next owner needs the working set.
    // Only the journal and remote inventory prove that a file was sent.
    // These prefixes prevent double counting when replaying the same list.
    void release_buffers() {
        if (!snapshot.entries || destination_pending) return;
        free(snapshot.entries);
        snapshot.entries = nullptr;
        previous.clear();
        if (finished || sealing || phase >= Phase::Generation) {
            snapshot.files.retain_roots();
            return;
        }
        if (phase >= Phase::Existing) {
            seen_prefix = counted_prefix = 0;
            while (seen_prefix < snapshot.files.count && snapshot.files.items[seen_prefix].seen)
                ++seen_prefix;
            while (counted_prefix < seen_prefix && snapshot.files.items[counted_prefix].counted)
                ++counted_prefix;
            // Later hashes may not exist yet. Only replay counters for
            // the completed prefix, under the same source revisions.
            fingerprint = manifest_fingerprint(snapshot.files, nullptr, counted_prefix);
        }
        snapshot.files.clear();
    }

    void advance(Phase next) {
        phase = next;
        confirm_index = 0;
        matched = false;
        ack_page = 0;
        hash_rejected = false;
        wait_deadline = 0;
        remote_page = 1;
    }

    void retry_individually() {
        // Keep the old ID on disk until the new destination is known.
        state = {};
        grouping = shared_roots = false;
        resuming_target = true;
        advance(Phase::Probe);
    }

    bool stage(Month &month, char *error, size_t error_size) {
        const unsigned d = unsigned(day[6] - '0') * 10 + unsigned(day[7] - '0');
        if (!d || d > 31) {
            set_error(error, error_size, "invalid_day_or_config");
            return false;
        }
        month.id = state.import_id;
        month.roots = snapshot.files.root_mask();
        month.catalog = catalog_revision;
        month.files = files_revision;
        copy_cstr(month.date, sizeof(month.date), day);
        month.days |= 1u << (d - 1);
        if (state.submitted()) month.step = Month::Step::Submit;
        finished = true;
        advance(Phase::Done);
        return true;
    }

    // Only the local manifest is retained. Publish matches from a page after
    // the complete response, so a failed page can be retried under a new lease.
    bool match_page(SleepHqClient &client, uint32_t team, BackgroundOperationControl &operation,
                    Progress &progress) {
        if (matched) return true;
        const bool date_search = phase == Phase::Probe;
        char path[20];
        snprintf(path, sizeof(path), "DATALOG/%s/", day);
        bool more = false;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            auto &file = snapshot.files.items[i];
            file.page_match = FileMatch::Missing;
            if (remote_page == 1) {
                file.present = shared_roots && file.root_bit;
                file.remote_match = FileMatch::Missing;
            }
            if (file.deferred && file.remote_match < FileMatch::Candidate) file.hash[0] = 0;
        }
        struct Page {
            DayWork &work;
            const char *path;
            Progress &progress;
            uint32_t received;
        } page{*this, path, progress, 0};
        auto match = [](void *ctx, const SleepHqRemoteFile &remote) {
            auto &p = *static_cast<Page *>(ctx);
            p.progress.checkpoint_units = (uint64_t(p.work.remote_page) << 32) | ++p.received;
            auto *file = p.work.snapshot.files.find(remote.name);
            if (file) {
                const char *dir = relative_remote_path(remote.path);
                if (file->root_bit ? !*dir && p.work.phase != Phase::Probe : !strcasecmp(dir, p.path)) {
                    auto match = file->compare(remote);
                    const auto &prior = p.work.state;
                    if (match != FileMatch::Exact && file->is_str() && prior.has_str_proof() &&
                        remote.size == prior.str_size()) {
                        char saved[33];
                        prior.str_hash(saved);
                        if (!strcmp(remote.content_hash, saved)) match = FileMatch::Recorded;
                    }
                    file->page_match = std::max(file->page_match, match);
                }
            }
            return true;
        };
        size_t count = 0;
        if (!network_request(progress, operation, [&] {
            if (date_search || shared_roots || sealing)
                return client.list_day_files(team, remote_page, match, &page, count, more,
                                             &operation, sealing ? "./" : path, date_search ? 0 : state.import_id);
            return client.list_import_files(state.import_id, remote_page, match, &page,
                                            count, more, &operation);
        }, nullptr, true)) return false;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            auto &f = snapshot.files.items[i];
            f.remote_match = std::max(f.remote_match, f.page_match);
            f.present = (shared_roots && f.root_bit) || f.remote_match == FileMatch::Exact ||
                (f.is_str() && !pending_manifest && state.retains_str(f.remote_match, fingerprint));
        }
        progress.checkpoint_units = (uint64_t(remote_page++) << 32) | UINT32_MAX;
        operation.note_progress(millis());
        matched = !more;
        return (matched && !progress.waiting_sd) || progress.again();
    }

    bool match_files(SdStorage::Session &storage, SleepHqClient &client, uint32_t team,
                     BackgroundOperationControl &operation, Progress &progress, char *error, size_t error_size) {
        if (!match_page(client, team, operation, progress)) {
            if (!progress.next_step)
                set_error(error, error_size, storage.valid() ? client.last_error() : "source_changed");
            return false;
        }
        if (!pending_manifest) return true;

        auto &files = snapshot.files;
        while (file_index < files.count) {
            auto &file = files.items[file_index];
            // After an interrupted POST even an unlisted object may be
            // attachable by hash. Later, untouched EDFs still stream once.
            if (!file.deferred || (!file.hash[0] && !file.seen)) {
                ++file_index;
                continue;
            }
            char candidate[sizeof(file.hash)];
            copy_cstr(candidate, sizeof(candidate), file.hash);
            checkpoint(progress, WorkStage::Compare, "hash", file_index + 1);
            if (!hash_file(storage, day, file, operation, progress, error, error_size, &hash)) return false;
            if (!strcmp(candidate, file.hash)) {
                file.remote_match = FileMatch::Exact;
                file.present = true;
            } else if (file.remote_match == FileMatch::Candidate) {
                file.remote_match = FileMatch::SameSize;
            }
            ++file_index;
            return progress.again();
        }
        file_index = 0;
        // Several versions of a corrected EDF can have the same size.
        // Compare all of them with the local digest without caching a list.
        for (size_t i = 0; i < files.count; ++i) {
            if (files.items[i].remote_match != FileMatch::Multiple) continue;
            advance(phase);
            return progress.again();
        }
        if (phase == Phase::Probe) update_fingerprint();
        return true;
    }

    bool plan(Progress &progress, char *error, size_t error_size) {
        auto &files = snapshot.files;
        if (!files.reserve(snapshot.count, error, error_size)) return false;
        RecordingFiles cursor{unsigned(files.count)};
        while (!cursor.done(snapshot.count)) {
            if (!progress.budget.take()) return progress.again();
            const auto &entry = snapshot.entries[cursor.session_index()];
            DayFile file;
            if (!cursor.name(entry, file.name)) {
                set_error(error, error_size, "invalid_filename");
                return false;
            }
            file.root_bit = cursor.root_bit();
            file.optional_crc = cursor.optional_crc();
            file.source_epoch = entry.finalized_epoch;
            const auto *old = (file.root_bit ? reuse_roots : reuse_details) ? previous.find(file.name) : nullptr;
            if (old && (file.root_bit || old->source_epoch == file.source_epoch)) {
                if (!old->deferred) copy_cstr(file.hash, sizeof(file.hash), old->hash);
                else file.deferred = !old->seen;
                file.size = old->size;
                file.seen = reuse_details && old->seen;
                file.counted = reuse_details && old->counted;
                keep_hash |= !strcmp(file.name, hash.name);
            }
            files.items[files.count++] = file;
            ++cursor.index;
        }
        if (!keep_hash) hash.name[0] = 0;
        previous.clear();
        advance(Phase::Start);
        return true;
    }

    bool refresh(SdStorage::Session &storage, const char *selected, bool reuse, bool continuing,
                 bool catalog_pass, char *error, size_t error_size) {
        EdfCatalog::Status published;
        EdfCatalog::get_status(published);
        const bool same_day = continuing && !strcmp(day, selected);
        const bool unchanged = same_day && published.ready &&
            catalog_revision == EdfCatalog::revision() &&
            files_revision == SdStorage::files_revision(SdStorage::FileScope::Export);
        if (unchanged && (snapshot.entries || sealing || phase == Phase::WaitTarget || phase >= Phase::Generation)) {
            source = storage;
            return true;
        }
        if (!unchanged) {
            seen_prefix = counted_prefix = 0;
            rechecked = false;
        }
        DaySnapshot fresh;
        if (!snapshot_day(storage, selected, fresh, catalog_pass ? &days : nullptr, error, error_size)) return false;
        const uint32_t catalog = EdfCatalog::revision();
        const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Export);
        const bool same_files = reuse && files_revision == files;
        // A second revision during planning cannot promote a partially
        // assembled list to the source of a saved MD5 prefix.
        const bool planning = phase == Phase::Plan;
        reuse_roots = same_files && catalog_revision == catalog && (!planning || reuse_roots);
        reuse_details = same_files && same_day && (!planning || reuse_details);
        keep_hash = false;
        snapshot.swap(fresh);
        if (!planning && (reuse_roots || reuse_details)) {
            previous.swap(fresh.files);
            if (!reuse_details) previous.retain_roots();
        }
        source = storage;
        copy_cstr(day, sizeof(day), selected);
        catalog_revision = catalog;
        files_revision = files;
        advance(Phase::Plan);
        state = {};
        legacy = {};
        info = {};
        resuming_target = grouping = shared_roots = sealing = false;
        pending_manifest = false;
        file_index = 0;
        upload_unknown = process_unknown = false;
        finished = false;
        return true;
    }
};

bool Run::storage_access(bool acquire, bool detail) {
    if (!access_) return true;
    if (!access_(access_context_, acquire)) return false;
    if (!acquire) return true;
    if (!day_storage_) {
        refresh_pending_ = oximetry_revision_ != SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
        return !refresh_pending_;
    }

    auto &work = *day_;
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    const bool same_files = catalog.ready &&
        work.files_revision == SdStorage::files_revision(SdStorage::FileScope::Export);
    if (same_files && work.catalog_revision == EdfCatalog::revision()) {
        work.source = *day_storage_;
        return true;
    }
    checkpointed_ = refresh_pending_ = true;
    // Finish an unchanged detail across STR maintenance. A newly
    // created import must also reach its journal before we refresh.
    return (detail && same_files) || work.phase == DayWork::Phase::Destination;
}

const char *Run::closing_day(const char *next) {
    // Once the first date of the next month is staged (or skipped), finish
    // the previous import before allowing another date to start.
    if (parked_.step == Month::Step::Waiting && strcmp(month_.date, next))
        std::swap(month_, parked_);
    if (!month_.days) return nullptr;
    if (month_.step == Month::Step::Upload) {
        if (!strncmp(month_.date, next, 6)) return nullptr;
        month_.step = Month::Step::Submit;
    }
    const unsigned d = 32 - __builtin_clz(month_.days);
    month_.date[6] = '0' + d / 10;
    month_.date[7] = '0' + d % 10;
    return month_.date;
}

bool Run::overlap_month(const char *next, Progress &progress) {
    if (month_.step != Month::Step::Submit || !*next || !strncmp(month_.date, next, 6) ||
        day_->phase != DayWork::Phase::WaitProcess || parked_.days) return false;
    // The submitter's journal already holds the baseline. Reacquire its
    // entries from the catalog when the upload returns the day workspace.
    month_.step = Month::Step::Waiting;
    std::swap(month_, parked_);
    copy_cstr(month_.date, sizeof(month_.date), next);
    poll_at_ = millis() + progress.poll_delay_ms;
    process_deadline_ = day_->wait_deadline;
    progress.poll_delay_ms = 0;
    day_->finished = true;
    return true;
}

bool Run::finish_closing_day() {
    month_.days &= ~(1u << (31 - __builtin_clz(month_.days)));
    if (month_.days) return false;
    month_ = parked_;
    parked_ = {};
    return true;
}

bool Run::confirming() const {
    // One completed import may still need receipts for several dates.
    return month_.step == Month::Step::Check ||
           (day_ && !day_->finished && day_->phase == DayWork::Phase::Confirm);
}

void Run::release_buffers() {
    if (day_ && !client_.upload_active()) day_->release_buffers();
}

// Commit a newly created destination before reselecting a source or
// parking for another command. The worker checked the card and mount.
bool Run::resume_reply(SdStorage::Session &storage, Progress &progress, char *error, size_t error_size) {
    if (progress.waiting_sd) {
        progress.waiting_sd = false;
        checkpointed_ = true;
    }
    if (!ox_check_.journal.empty()) {
        auto &ox = ox_check_;
        if (!ox.destination.save(storage, ox.journal.c_str(), ox.replacing ? "" : nullptr)) {
            set_error(error, error_size, "oximetry_journal_write");
            return false;
        }
        ox.journal.clear();
        ox.id = ox.destination.id;
        ox.phase = OximetryWork::Phase::Upload;
    }
    if (day_ && day_->destination_pending) {
        auto &work = *day_;
        StatePaths paths, base;
        if (!build_state_paths(account_, base) || !day_paths(base, work.day, paths) ||
            !save_day(storage, paths, work.day, work.state, work.changed_submission ? "" : nullptr)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        work.destination_pending = false;
        work.advance(work.shared_roots && !work.resuming_target ?
                     DayWork::Phase::Target : DayWork::Phase::WaitTarget);
    }
    return true;
}

bool Run::pause_for_yield(const SdStorage::Session &storage) {
    if (!storage.valid() || (day_storage_ && !day_->source.valid() &&
        !checkpointed_)) return false;
    if (day_ && day_->upload_unknown) {
        day_->upload_unknown = false;
        day_->advance(day_->sealing ? DayWork::Phase::Target : DayWork::Phase::Existing);
        day_->file_index = 0;
    }
    if (day_ && day_->process_unknown) day_->phase = DayWork::Phase::RecoverProcess;
    checkpointed_ = true;
    return true;
}

Run::~Run() {
    if (access_ && client_.has_transport()) {
        const bool released = access_(access_context_, false);
        client_.disconnect();
        if (released) access_(access_context_, true);
    }
    if (day_) {
        day_->~DayWork();
        free(day_);
    }
}

using OximetryName = char[sizeof("O2Ring 0000_YYYYMMDDhhmmss.csv")];

static const char *oximetry_name(const char *name, const SleepHqOximetry::Journal &previous,
                                 OximetryName &upload_name) {
    const char *extension = strrchr(name, '.');
    const bool original = extension && !strcmp(extension, ".bin");
    if (previous.ring_number && previous.ring_number <= 10000) {
        const auto number = unsigned(previous.ring_number - 1);
        if (original) {
            snprintf(upload_name, sizeof(upload_name), "%.14s-%04u", name, number);
            name = upload_name;
        } else if (previous.csv_local_start) {
            const time_t wall = previous.csv_local_start;
            tm local{};
            char stamp[15];
            if (gmtime_r(&wall, &local) && strftime(stamp, sizeof(stamp), "%Y%m%d%H%M%S", &local) == 14) {
                snprintf(upload_name, sizeof(upload_name), "O2Ring %04u_%s.csv", number, stamp);
                name = upload_name;
            }
        }
    }
    return name;
}

bool Run::oximetry_uploaded(const char *name, const SleepHqOximetry::Journal &previous, bool &found,
                            BackgroundOperationControl &operation, Progress &progress,
                            char *error, size_t error_size) {
    progress.next_step = false;
    progress.poll_delay_ms = 0;
    refresh_pending_ = false;
    progress.transfer = this;
    day_storage_ = nullptr;
    oximetry_revision_ = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    found = false;
    if (!team_id_) {
        if (!network_request(progress, operation, [&] {
                return client_.resolve_team_id(team_id_, &operation);
            }, nullptr, true)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        return progress.again();
    }
    if (reservation_id_ != previous.id) {
        reservation_ready_ = false;
        reservation_id_ = previous.id;
        reservation_page_ = 1;
    }
    if (previous.team != team_id_) return true;
    OximetryName upload_name;
    SleepHqUploadRequest file{{oximetry_name(name, previous, upload_name), "./", nullptr, previous.bytes},
                              previous.id};
    if (!reservation_ready_ &&
        !import_has_file(client_, file, reservation_found_, reservation_page_, operation, progress, error, error_size))
        return false;
    reservation_ready_ = progress.waiting_sd;
    if (reservation_ready_) return progress.again();
    found = reservation_found_;
    return true;
}

bool Run::sync_oximetry_file(SdStorage::Session &storage, const char *path, uint16_t ring_number, int64_t csv_local_start, uint64_t size,
                   const char *journal, int64_t modified, uint32_t prefix,
                   BackgroundOperationControl &operation, Progress &progress,
                   ProgressCallback callback, void *context, char *error, size_t error_size, bool repair) {
    progress.next_step = false;
    progress.poll_delay_ms = 0;
    refresh_pending_ = false;
    progress.transfer = this;
    day_storage_ = nullptr;
    oximetry_revision_ = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    const char *name = strrchr(path, '/') + 1;
    memcpy(progress.current_day, name - 9, 8);
    progress.current_day[8] = 0;
    copy_cstr(progress.file, sizeof(progress.file), path);
    progress.budget = {};
    progress.phase = "oximetry";
    progress.import_id = 0;
    progress.import_status[0] = 0;
    publish(progress, callback, context);
    auto request = [&](auto call, bool lookup = false) {
        if (!network_request(progress, operation, call, nullptr, lookup)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        operation.note_progress(millis());
        return true;
    };
    SleepHqOximetry::Journal previous{};
    const auto saved = previous.read(storage, journal);
    if (saved != ExportRecords::State::Missing && saved != ExportRecords::State::Ready) {
        set_error(error, error_size, saved == ExportRecords::State::Invalid
            ? "oximetry_journal_invalid" : "oximetry_journal_read");
        return false;
    }
    const bool same = previous.matches(size, modified, prefix);
    using Phase = OximetryWork::Phase;
    auto &work = ox_check_;
    if (work.id && (!same || work.id != previous.id || previous.team != team_id_)) work = {};
    if (work.phase == Phase::Select) {
        ++progress.files_seen;
        work.phase = Phase::Destination;
    }
    if (same && previous.rejected && !repair && (!team_id_ || previous.team == team_id_)) {
        work = {};
        progress.import_id = previous.id;
        copy_cstr(progress.import_status, sizeof(progress.import_status), "failed");
        set_error(error, error_size, "import_failed");
        return false;
    }
    if (!team_id_) {
        if (!request([&] { return client_.resolve_team_id(team_id_, &operation); }, true)) return false;
        return progress.again();
    }
    const bool resume = previous.team == team_id_ && same;
    aircannect::SleepHqImportInfo info{};
    if (!resume) {
        const bool created = create_destination(client_, team_id_, info, operation, progress, true);
        if (created) operation.note_progress(millis());
        else {
            set_error(error, error_size, client_.last_error());
            if (!(refresh_pending_ && info.id && storage.valid())) return false;
        }
        work.replacing = previous.rejected;
        work.destination = {size, modified, prefix, team_id_, info.id, ring_number, 0, csv_local_start};
        work.journal = journal;
        if (progress.waiting_sd) return progress.again();
        if (!resume_reply(storage, progress, error, error_size) || !created) return false;
        return progress.again();
    }
    if (!work.id) {
        Log::logf(SleepHqLog, LOG_INFO, "Oximetry %s resuming import=%lu phase=check_file files=1\n",
                  progress.current_day, (unsigned long)previous.id);
        work.id = previous.id;
        work.phase = Phase::Inventory;
    }
    progress.import_id = previous.id;
    auto reject = [&] {
        previous.rejected = 1;
        const bool saved = previous.save(storage, journal, log_rejection(client_, info));
        work = {};
        set_error(error, error_size, saved ? "import_failed" : "oximetry_journal_write");
        return false;
    };
    if (work.phase == Phase::Inventory) {
        if (!oximetry_uploaded(name, previous, work.found, operation, progress, error, error_size)) return false;
        if (work.found) ++progress.files_skipped;
        work.phase = work.found ? Phase::Status : Phase::Upload;
        return progress.again();
    }
    if (work.phase == Phase::Upload) {
        OximetryName upload_name;
        name = oximetry_name(name, previous, upload_name);
        FileReader reader(progress);
        reader.storage = &storage;
        reader.size = size;
        copy_cstr(reader.path, sizeof(reader.path), path);
        SleepHqUploadRequest upload{{name, "./", nullptr, size, FileReader::read, &reader,
                                     &operation, &reader.offset}, previous.id, FileReader::reset};
        if (!send_file(client_, upload, work.ack, work.page, operation, progress, error, error_size)) return false;
        operation.note_progress(millis());
        ++progress.files_uploaded;
        progress.bytes_uploaded += work.ack.bytes;
        work.phase = Phase::Status;
        return progress.again();
    }
    if (work.phase == Phase::Status || work.phase == Phase::Recheck) {
        if (!read_import(client_, previous.id, info, operation, progress)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        operation.note_progress(millis());
        const bool found = work.found;
        if (found && work.phase == Phase::Status && status_needs_process(info.status)) {
            work.phase = Phase::Recheck;
            progress.poll_delay_ms = IMPORT_POLL_INTERVAL_MS;
            return false;
        }
        const auto kind = sleephq_classify_import_status(info.status);
        // The response to process_import may have been lost before we saw the rejection.
        if (found && kind == SleepHqImportStatusKind::Failure && !repair) return reject();
        if (previous.rejected) {
            // A lost REPAIR response must resume this ID, even after a reboot.
            previous.rejected = 0;
            if (!previous.save(storage, journal, "")) {
                set_error(error, error_size, "oximetry_journal_write");
                return false;
            }
        }
        if (found && kind == SleepHqImportStatusKind::Success) {
            ox_check_ = {};
            return true;
        }
        const bool idle = info.status[0] && status_needs_process(info.status);
        work.phase = !found || idle || kind == SleepHqImportStatusKind::Failure ? Phase::Process : Phase::Wait;
        copy_cstr(work.prior, sizeof(work.prior), info.processed_at);
        work.failed = kind == SleepHqImportStatusKind::Failure;
        return progress.again();
    }
    if (work.phase == Phase::Process) {
        if (!request([&] { return submit_process(client_, previous.id, operation); })) return false;
        work.phase = Phase::Wait;
        return progress.again();
    }
    if (work.failed) copy_cstr(info.status, sizeof(info.status), "failed");
    bool recheck = false;
    const bool accepted = wait_import(client_, previous.id, operation, info, ox_check_.prior,
                                      progress, callback, context, error, error_size, recheck, ox_check_.deadline);
    if (progress.next_step) return false;
    if (progress.poll_delay_ms) {
        ox_check_.failed = recheck;
        return false;
    }
    ox_check_ = {};
    if (!accepted && !strcmp(error, "import_failed") && !recheck) return reject();
    return accepted;
}

bool Run::sync_day(SdStorage::Session &storage, const char *day, bool repair,
                  BackgroundOperationControl &operation,
                  Progress &progress, ProgressCallback callback, void *context,
                  char *error, size_t error_size, BacklogChanges *changes, bool history) {
    progress.budget = {};
    const bool continuing = (progress.next_step || checkpointed_) && day_ && !day_->finished;
    progress.next_step = false;
    progress.poll_delay_ms = 0;
    refresh_pending_ = false;
    if (changes) *changes = {};
    // Keep same-day resume context, but never attribute preparation to the previous day.
    if (!day_ || !day || strcmp(day_->day, day)) {
        if (month_.step != Month::Step::Check) {
            progress.import_id = 0;
            progress.import_status[0] = 0;
        }
        progress.file[0] = 0;
        copy_cstr(progress.current_day, sizeof(progress.current_day), day ? day : "");
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        publish(progress, callback, context);
    }
    if (!operation_allows(operation, error, error_size)) return false;
    StatePaths paths, legacy_paths;
    if (!client_.configured() || !build_state_paths(account_, legacy_paths) ||
        !day_paths(legacy_paths, day, paths)) {
        set_error(error, error_size, "invalid_day_or_config");
        return false;
    }
    if (day_ && day_->day[0] && !day_->source.valid() && !checkpointed_) {
        set_error(error, error_size, "source_changed");
        return false;
    }
    if (!day_) {
        void *memory = aircannect::Memory::alloc_large(sizeof(DayWork));
        if (!memory) { set_error(error, error_size, "day_inventory_alloc"); return false; }
        day_ = new (memory) DayWork;
    }
    if (!day_->refresh(storage, day, continuing || day_->finished, continuing,
                       receipts_ != nullptr, error, error_size))
        return false;
    checkpointed_ = false;
    progress.transfer = this;
    day_storage_ = &storage;
    const SdStorage::Session &source = day_->source;
    auto &snapshot = day_->snapshot;
    auto &work = *day_;
    auto &state = work.state;
    auto &legacy = work.legacy;
    auto &info = work.info;
    using Phase = DayWork::Phase;
    using Step = Month::Step;
    const bool resuming_month = month_.step == Step::Waiting;
    const bool submitting = month_.step == Step::Submit || resuming_month;
    const auto &batch = month_.id ? month_ : parked_;
    if (batch.id && (batch.catalog != work.catalog_revision || batch.files != work.files_revision)) {
        if (history && changes) {
            // The journals still own the import IDs. Discard only the in-memory
            // proof that these dates can be confirmed together.
            auto *out = changes->recheck;
            for (auto *month : {&month_, &parked_}) {
                if (month->days) {
                    copy_cstr(out->date, sizeof(out->date), month->date);
                    out->days = month->days;
                    ++out;
                }
                *month = {};
            }
            if (client_.upload_active()) client_.disconnect();
            progress.pending_status = {};
            // refresh() already reset the day plan. Keep its revision-aware index.
            work.day[0] = 0;
            work.previous.clear();
            changes->other_entries = true;
        }
        set_error(error, error_size, "source_changed");
        return false;
    }
    auto need_entries = [&] {
        return snapshot.entries ||
            snapshot_day(storage, day, snapshot, receipts_ ? &work.days : nullptr, error, error_size);
    };
    auto processing_previous = [&] {
        return !submitting && state.phase == PHASE_PROCESSING && state.fingerprint != work.fingerprint;
    };
    auto reprobe = [&] {
        // A park during processing may have released the current file list.
        work.changed_submission = true;
        if (snapshot.entries) work.retry_individually();
        else work.finished = true;
        return progress.again();
    };
    auto remember_result = [&](ProcessResult result, const char *reason) {
        if (result == ProcessResult::Rejected && processing_previous()) {
            log_rejection(client_, info);
            return reprobe();
        }
        if (result == ProcessResult::Rejected && submitting && state.grouped() && !state.single) {
            // A failed batch says nothing about which date was rejected.
            // Reconcile each member before attempting it on its own.
            log_rejection(client_, info);
            month_.step = Step::Split;
            work.finished = true;
            return progress.again();
        }
        if (result == ProcessResult::Rejected && !need_entries()) return false;
        state.result = result;
        if (result == ProcessResult::Rejected) {
            state.fingerprint = snapshot.catalog_fingerprint();
            if (state.grouped()) state.phase = PHASE_PROCESSING;
            state.rejected_roots = submitting ? month_.roots : snapshot.files.root_mask();
        }
        const char *note = result == ProcessResult::Rejected ? log_rejection(client_, info) : nullptr;
        const bool saved = save_day(storage, paths, day, state, note);
        if (changes && saved) changes->other_entries = true;
        set_error(error, error_size, saved ? reason : "inflight_write");
        return false;
    };
    auto wait_for_day = [&](const char *previous) {
        bool recheck = false;
        if (wait_import(client_, state.import_id, operation, info, previous,
                        progress, callback, context, error, error_size, recheck, work.wait_deadline)) return true;
        if (progress.poll_delay_ms) {
            if (!source.valid()) {
                progress.poll_delay_ms = 0;
                set_error(error, error_size, "source_changed");
            }
            return false;
        }
        if (!strcmp(error, "import_failed"))
            return remember_result(recheck ? ProcessResult::TimedOut : ProcessResult::Rejected, "import_failed");
        if (!strcmp(error, "import_process_timeout"))
            return remember_result(ProcessResult::TimedOut, "import_process_timeout");
        return false;
    };
    const bool closing = submitting || month_.step == Step::Check;
    if (work.phase == Phase::Plan) {
        if (closing) {
            // The final STR uses the roots retained across dates.
            snapshot.files.swap(work.previous);
            work.advance(Phase::Start);
        } else if (!work.plan(progress, error, error_size)) return false;
    }
    if (work.phase == Phase::Start) {
        const auto loaded = load_day(storage, paths, day, state, receipts_);
        const auto old = load_journal(storage, legacy_paths, legacy, receipts_);
        if (loaded == JournalLoad::Invalid || old == JournalLoad::Invalid) {
            set_error(error, error_size, "inflight_invalid");
            return false;
        }
        if (loaded == JournalLoad::Unavailable || old == JournalLoad::Unavailable) {
            set_error(error, error_size, "storage_unavailable");
            return false;
        }
        if (loaded == JournalLoad::MalformedDay) {
            // Even REPAIR cannot safely replace a possibly unprocessed import.
            ExportRecords::changes_for(account_.destination).mark(ExportRecords::ChangedMonths::index(day));
            set_error(error, error_size, "day_journal_invalid");
            return false;
        }
        work.migrating = old == JournalLoad::Valid && !strcmp(legacy.therapy_day, day);
        if (closing) {
            const bool waiting = submitting && state.submitted() &&
                (resuming_month || month_.str == Month::Str::Pending);
            const bool expected = waiting || (!resuming_month && state.grouped());
            if (!expected || state.import_id != month_.id || state.team_id != team_id_) {
                set_error(error, error_size, "source_changed");
                return false;
            }
            // Every bit in days was verified against this import with the
            // same catalog and file revisions. No second EDF read is needed.
            progress.import_id = month_.id;
            work.fingerprint = state.fingerprint;
            if (waiting) {
                progress.phase = "import_status";
                work.advance(Phase::WaitProcess);
                if (!resuming_month) return progress.again();
                work.wait_deadline = process_deadline_;
                const auto left = int32_t(poll_at_ - millis());
                if (left > 0) {
                    progress.poll_delay_ms = left;
                    return false;
                }
            } else if (submitting && month_.str == Month::Str::Pending) {
                // A failed previous month can have released all cached roots.
                auto &files = snapshot.files;
                if (!files.reserve(0, error, error_size)) return false;
                auto *str = files.find(STR_NAME);
                if (!str) {
                    files.count = 1;
                    str = files.items;
                }
                *str = {};
                str->root_bit = RecordingFiles{RecordingFiles::Str}.root_bit();
                copy_cstr(str->name, sizeof(str->name), STR_NAME);
                state.str_hash(str->hash);
                str->size = state.str_size();
                work.sealing = true;
                work.advance(Phase::Files);
            } else {
                if (!submitting) copy_cstr(info.processed_at, sizeof(info.processed_at), processed_at_);
                work.advance(submitting ? Phase::Generation : Phase::Confirm);
            }
            return progress.again();
        }
        work.grouping = history && month_.step == Step::Upload && !work.migrating &&
            (!state.phase || !state.import_id || state.grouped());
        if (work.grouping && state.grouped() && month_.id && state.import_id != month_.id) {
            // A newer date may have opened a different batch since a restart.
            // Drain it before resuming the older ID with all of its members.
            month_.step = Step::Submit;
            work.finished = true;
            return progress.again();
        }
        if (!repair && state.result == ProcessResult::Rejected && state.rejected_roots &&
            state.fingerprint == snapshot.catalog_fingerprint()) {
            uint8_t roots = 0;
            if (!storage.run([&](fs::FS &) {
                for (size_t i = 0; i < snapshot.files.count && snapshot.files.items[i].root_bit; ++i) {
                    const auto &file = snapshot.files.items[i];
                    char path[128];
                    file_path(day, file, path, sizeof(path));
                    SdStorage::FileInfo info;
                    if (!SdStorage::file_info(path, info)) return false;
                    if (info.present && !info.directory) roots |= file.root_bit;
                }
                return true;
            })) {
                set_error(error, error_size, "source_read_failed");
                return false;
            }
            if (roots == state.rejected_roots) {
                set_error(error, error_size, "import_failed");
                return false;
            }
        }
        bool confirmed = !repair && !work.migrating && loaded == JournalLoad::Valid &&
            state.phase == 0 && state.team_id;
        for (auto &i = work.confirm_index; confirmed && i < snapshot.count; ++i) {
            if (!progress.budget.take()) return progress.again();
            confirmed = marker_valid(storage, legacy_paths, snapshot.entries[i], true,
                                     nullptr, nullptr, receipts_);
        }
        if (confirmed) { work.finished = true; return true; }
        if (!work.seen_prefix) {
            work.uploaded_before = progress.files_uploaded;
            work.present_before = progress.files_skipped;
            work.attached_before = progress.files_attached;
        }
        copy_cstr(progress.current_day, sizeof(progress.current_day), day);
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        publish(progress, callback, context);
        work.advance(Phase::Hash);
    }
    if (work.phase == Phase::Hash) {
        const bool unfinished = state.phase != 0;
        auto &files = snapshot.files;
        // Finish a retained detail prefix before new roots reuse the MD5 cursor.
        const auto *partial = work.hash.name[0] ? files.find(work.hash.name) : nullptr;
        while (work.file_index < files.count) {
            const auto &file = files.items[work.file_index];
            if (!file.hash[0] && !file.missing && !file.deferred) break;
            ++work.file_index;
        }
        if (partial || work.file_index < files.count) {
            const size_t i = partial ? size_t(partial - files.items) : work.file_index;
            auto &file = files.items[i];
            // A saved import may already contain the file, even after a
            // lost reply. Rebuild its local proof before inspecting it.
            const bool size_only = !partial && !work.migrating && !(unfinished && state.import_id) &&
                                   !file.root_bit && !file.optional_crc;
            checkpoint(progress, WorkStage::Hash, size_only ? "day_inventory" : "hash", i + 1);
            if (!hash_file(storage, day, file, operation, progress,
                           error, error_size, &work.hash, size_only)) return false;
            progress.checkpoint_units = UINT64_MAX;
            return progress.again();
        }
        work.file_index = 0;
        files.count = std::remove_if(files.items, files.items + files.count,
            [](const DayFile &file) { return file.missing; }) - files.items;
        files.sort();
        if (work.seen_prefix && work.fingerprint == manifest_fingerprint(files, nullptr, work.counted_prefix)) {
            for (size_t i = 0; i < work.seen_prefix && i < files.count; ++i) {
                files.items[i].seen = true;
                files.items[i].counted = i < work.counted_prefix;
            }
        }
        work.seen_prefix = work.counted_prefix = 0;
        work.update_fingerprint();
        const bool rejected = state.result == ProcessResult::Rejected;
        // Public ABHD v1 submissions covered the entire STR. Recover a lost
        // process reply only when that exact manifest is still available.
        if (!rejected && state.phase == PHASE_PROCESSING && !state.single &&
            state.fingerprint == manifest_fingerprint(files)) {
            state.fingerprint = work.fingerprint;
            state.single = true;
        }
        work.changed_submission = rejected || ((state.submitted() || state.has_str_proof()) &&
                                               state.fingerprint != work.fingerprint);
        // A known rejection needs a new processing attempt, even if only catalog flags changed.
        if (rejected) {
            if (state.fingerprint == snapshot.catalog_fingerprint()) state.fingerprint = work.fingerprint;
            state.phase = PHASE_UPLOADING;
        }
        if (repair || rejected) state.result = ProcessResult::None;
        // A confirmed destination can have been deleted. New sessions use
        // their own import; only an interrupted write resumes its saved target.
        if (!unfinished) {
            state = {};
            state.phase = PHASE_UPLOADING;
        }
        if (!unfinished && !save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        if (changes && !unfinished) changes->other_entries = true;
        work.advance(Phase::Existing);
    }
    auto select_team = [&] {
        if (!team_id_) {
            if (!network_request(progress, operation, [&] {
                    return client_.resolve_team_id(team_id_, &operation);
                }, nullptr, true)) {
                set_error(error, error_size, client_.last_error());
                return false;
            }
            return progress.again();
        }
        if (state.import_id && state.team_id != team_id_) {
            set_error(error, error_size, "import_team_changed");
            return false;
        }
        return true;
    };
    auto closed_group = [&] {
        // A shared import may have processed only part of the month. Probe
        // the date, and never append to a closed batch to repair one day.
        if (!state.grouped()) return false;
        const auto kind = sleephq_classify_import_status(info.status);
        // A post-therapy request or REPAIR owns just this date. Neither
        // may append a new STR to an open history import.
        const bool individual = !history && status_needs_process(info.status);
        if (kind != SleepHqImportStatusKind::Success && kind != SleepHqImportStatusKind::Failure &&
            month_.step != Step::Split && !individual) return false;
        work.retry_individually();
        return true;
    };
    if (work.phase == Phase::Existing) {
        checkpoint(progress, WorkStage::ExistingImport, "existing_import");
        if (state.result != ProcessResult::TimedOut && !select_team()) return false;
        if (!state.import_id && work.migrating && legacy.team_id == team_id_) {
            state.import_id = legacy.import_id;
            state.team_id = legacy.team_id;
            state.phase = 1;
        }
        if (month_.step == Step::Split && state.import_id == month_.id && closed_group())
            return progress.again();
        if (state.import_id) {
            if (!read_import(client_, state.import_id, info, operation, progress)) {
                if (!missing_import(client_)) {
                    set_error(error, error_size, client_.last_error());
                    return false;
                }
                state = {};
                state.phase = PHASE_UPLOADING;
            } else if (info.id != state.import_id || info.team_id != state.team_id ||
                       (team_id_ && team_id_ != state.team_id)) {
                set_error(error, error_size, "import_team_changed");
                return false;
            }
        }
        // After an interruption only a new month or an open upload can
        // proceed alongside the earlier import. Drain it before recovery
        // that could itself process or retry a date.
        if (parked_.step == Step::Waiting && (!work.grouping ||
            (state.import_id && (state.phase != DayState::Joined || !status_needs_process(info.status))))) {
            std::swap(month_, parked_);
            work.finished = true;
            return progress.again();
        }
        // A short Retry-After can expire before an accepted submission
        // leaves "created". Check once more before reusing its destination.
        if (state.import_id && state.submitted() && state.result == ProcessResult::None &&
            !work.rechecked && status_needs_process(info.status)) {
            work.rechecked = true;
            progress.import_id = state.import_id;
            progress.phase = "import_status";
            progress.poll_delay_ms = IMPORT_POLL_INTERVAL_MS;
            return false;
        }
        if (state.import_id)
            Log::logf(SleepHqLog, LOG_INFO, "Day %s resuming import=%lu phase=%s files=%u\n",
                      day, (unsigned long)state.import_id, state.submitted() ? "process" : "files",
                      unsigned(snapshot.files.count));
        const auto kind = sleephq_classify_import_status(info.status);
        const bool timed_out = state.result == ProcessResult::TimedOut;
        const bool active = kind == SleepHqImportStatusKind::Transient && !status_needs_process(info.status);
        // A queued or running job still owns the processing slot.
        // After a timeout, one status GET is enough to renew the backoff.
        if (state.submitted() && active) {
            if (timed_out) {
                set_error(error, error_size, "import_process_timeout");
                return false;
            }
            // Rejoin a verified submission after a restart or 429. Only
            // this date is proven. Its peers still reconcile by path.
            if (history && !month_.id && !work.migrating && state.fingerprint == work.fingerprint) {
                if (!verify_source(source, operation, error, error_size)) return false;
                return work.stage(month_, error, error_size);
            }
        }
        if (state.grouped() && !repair) {
            // Only the submitter owns the processing wait. Its peers must
            // not each start another 15-minute wait for the same import.
            const bool submitted = state.phase == DayState::Submitted;
            const bool stale = !info.processed_at[0] ||
                (submitted && !strcmp(info.processed_at, state.processed_at()));
            const bool waiting = submitted ? timed_out : !status_needs_process(info.status);
            if (kind == SleepHqImportStatusKind::Success ? stale :
                kind != SleepHqImportStatusKind::Failure && waiting) {
                set_error(error, error_size, "import_still_processing");
                return false;
            }
        }
        if (state.import_id && closed_group()) return progress.again();
        if (state.import_id && !repair) {
            const bool same = state.fingerprint == work.fingerprint;
            const bool newer = info.processed_at[0] && strcmp(state.processed_at(), info.processed_at);
            if (kind == SleepHqImportStatusKind::Failure && same && (timed_out || state.phase == 2))
                return remember_result(ProcessResult::Rejected, "import_failed");
            if (timed_out) {
                const bool success = kind == SleepHqImportStatusKind::Success;
                // Phase 2 was saved after verifying the entire submission.
                const bool finished = state.phase == 2 ? success && newer :
                    success || status_needs_process(info.status);
                if (kind != SleepHqImportStatusKind::Failure && !finished) {
                    set_error(error, error_size, "import_still_processing");
                    return false;
                }
                if (state.phase == 2 && success && same) work.advance(Phase::Confirm);
            }
        }
        state.result = ProcessResult::None;
        work.resuming_target = state.import_id != 0;
        if (state.grouped()) work.shared_roots = state.import_id == month_.id;
        if (work.phase == Phase::Existing) work.advance(Phase::Probe);
        return progress.again();
    }

    if (work.phase == Phase::Probe) {
        if (!team_id_ && !select_team()) return false;
        checkpoint(progress, WorkStage::Discovery, "day_files");
        if (!work.match_files(storage, client_, team_id_, operation, progress, error, error_size)) return false;
        size_t details = 0;
        bool complete = !state.import_id && !work.changed_submission;
        const char *reason = "submission_changed";
        const char *filename = nullptr;
        for (size_t i = 0; complete && i < snapshot.files.count; ++i) {
            const auto &file = snapshot.files.items[i];
            if (!file.root_bit) {
                ++details;
                complete = file.present;
                if (!complete) {
                    filename = file.name;
                    reason = "remote_file_missing";
                    if (file.remote_match == FileMatch::NameOnly) reason = "remote_file_size_changed";
                    if (file.remote_match == FileMatch::SameSize) reason = "remote_file_hash_changed";
                }
            }
        }
        // A processed detail file cannot confirm a later revision of STR.
        for (auto &i = work.confirm_index; complete && i < snapshot.count; ++i) {
            if (!progress.budget.take()) return progress.again();
            bool changed = false, failed = false;
            marker_valid(storage, legacy_paths, snapshot.entries[i], false, &changed, &failed, receipts_);
            if (failed) {
                set_error(error, error_size, "storage_unavailable");
                return false;
            }
            complete = !changed;
            if (changed) {
                filename = STR_NAME;
                reason = "str_revision_changed";
            }
        }
        if (complete) {
            state.team_id = team_id_;
            progress.files_seen += details;
            progress.files_skipped += details;
        } else if (work.grouping && month_.id && !state.import_id) {
            state.import_id = month_.id;
            work.shared_roots = true;
        } else if (!state.import_id) {
            Log::logf(SleepHqLog, LOG_DEBUG, "Day %s creating import reason=%s%s%s\n",
                      day, reason, filename ? " file=" : "", filename ? filename : "");
        }
        // The date listing proves processing, not membership in this
        // import. A new member of an open month skips the target GET.
        for (size_t i = 0; !complete && i < snapshot.files.count; ++i) {
            auto &file = snapshot.files.items[i];
            file.processed = file.present;
            file.present = file.keep_processed = false;
            file.remote_match = FileMatch::Missing;
        }
        work.advance(complete ? Phase::Confirm : Phase::Destination);
        return progress.again();
    }
    if (work.phase == Phase::Destination) {
        checkpoint(progress, WorkStage::Destination, "destination");
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!state.import_id) {
            progress.phase = "create_import";
            if (!create_destination(client_, team_id_, info, operation, progress, false)) {
                set_error(error, error_size, client_.last_error());
                return false;
            }
            state.import_id = info.id;
            state.phase = 1;
        }
        state.team_id = team_id_;
        // On resume keep the old proof until the target listing resolves a
        // possible lost STR acknowledgement.
        if (!work.resuming_target) {
            if (work.pending_manifest) state.phase = work.grouping ? DayState::Joined : PHASE_UPLOADING;
            else if (!state.select_files(work.fingerprint, snapshot.files.find(STR_NAME),
                                         work.grouping, error, error_size)) return false;
        }
        if (changes) changes->other_entries = true;
        progress.import_id = state.import_id;
        publish(progress, callback, context);
        // Persist the destination before adding any files. A lost ACK is recovered
        // from its remote inventory, rather than from an optimistic local bit mask.
        work.destination_pending = true;
        if (progress.waiting_sd) return progress.again();
        if (!resume_reply(storage, progress, error, error_size) || refresh_pending_) return false;
        return progress.again();
    }
    if (work.phase == Phase::WaitTarget) {
        progress.phase = "import_status";
        if (!wait_for_day(nullptr)) return false;
        // A processing destination can outlive the local file list.
        // Preserve the poll deadline until it is safe to resume uploads.
        if (snapshot.entries && closed_group()) return progress.again();
        work.advance(snapshot.entries ? Phase::Target : Phase::Plan);
        return progress.again();
    }
    auto save_selection = [&](const DayFile &str) {
        if (!state.select_files(work.fingerprint, &str, work.grouping, error, error_size)) return false;
        if (save_day(storage, paths, day, state)) return true;
        set_error(error, error_size, "inflight_write");
        return false;
    };
    if (work.phase == Phase::Target) {
        checkpoint(progress, WorkStage::Target, "target_inventory");
        if ((!work.shared_roots || work.resuming_target) &&
            !work.match_files(storage, client_, team_id_, operation, progress, error, error_size)) return false;
        auto *str = snapshot.files.find(STR_NAME);
        if (!str) {
            set_error(error, error_size, "source_changed");
            return false;
        }
        // A same-name file alone cannot prove that the selected STR arrived.
        const bool has_str = !work.shared_roots && str->remote_match != FileMatch::Missing;
        const bool wrong_str = state.has_str_proof() && str->remote_match < FileMatch::Recorded;
        if (has_str && (work.pending_manifest || wrong_str)) {
            set_error(error, error_size, "remote_inventory_changed");
            return false;
        }
        if (work.sealing) {
            work.advance(Phase::Files);
            return progress.again();
        }
        snapshot.select_attachments(storage, state.submitted() && state.fingerprint == work.fingerprint);
        bool changed = false;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            const auto &file = snapshot.files.items[i];
            if (!file.is_str()) changed |= !file.covered();
        }
        if (has_str && work.grouping && state.phase == DayState::Joined && str->present && !changed) {
            // This open import already has the current files. Verify the
            // remaining dates against it and skip the final STR upload.
            month_.str = Month::Str::Attached;
        } else if (has_str && work.grouping) {
            // A prior run reached the last file. Finish that upload before
            // reconciling dates which may have changed since then.
            if (!verify_source(source, operation, error, error_size) ||
                !work.stage(month_, error, error_size)) return false;
            month_.step = Step::Submit;
            month_.str = changed || work.changed_submission || str->remote_match < FileMatch::Recorded ?
                Month::Str::Recheck : Month::Str::Attached;
            return true;
        } else if (has_str && !str->present) {
            // This import already contains the last file of a different
            // selection. Finish it before sending the correction separately.
            if (!status_needs_process(info.status)) return reprobe();
            work.advance(Phase::Generation);
            return progress.again();
        }
        const bool recovered = state.phase == PHASE_PROCESSING && state.fingerprint == work.fingerprint &&
            sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Success &&
            info.processed_at[0] && strcmp(info.processed_at, state.processed_at()) && !changed && str->present;
        if (!recovered && work.resuming_target && !work.pending_manifest && !save_selection(*str)) return false;
        work.advance(recovered ? Phase::Confirm : Phase::Files);
        return progress.again();
    }
    if (work.phase == Phase::Files) {
        for (size_t &i = work.file_index; i < snapshot.files.count; ++i) {
            if (!progress.budget.take()) return progress.again();
            auto &f = snapshot.files.items[i];
            // STR sorts last. Seal each date before its STR can reach
            // SleepHQ, including dates sharing the month's final STR.
            if (f.is_str() && work.pending_manifest) {
                if (!verify_source(source, operation, error, error_size)) return false;
                work.fingerprint = manifest_fingerprint(snapshot.files, &snapshot);
                if (!save_selection(f)) return false;
                work.pending_manifest = false;
            }
            if ((work.shared_roots && f.root_bit) || (work.grouping && f.is_str()) ||
                (work.sealing && !f.is_str())) continue;
            if (!operation_allows(operation, error, error_size)) return false;
            const bool counted = f.counted;
            if (!f.seen) ++progress.files_seen;
            f.seen = true;
            file_path(day, f, progress.file, sizeof(progress.file));
            checkpoint(progress, WorkStage::Files, "attach", (i + 1) * 4);
            if (f.covered()) {
                if (!counted) ++progress.files_skipped;
                f.counted = true;
                ++progress.checkpoint_step;
                progress.checkpoint_units = UINT64_MAX;
                continue;
            }
            char remote_path[32];
            snprintf(remote_path, sizeof(remote_path), f.root_bit ? "./" : "./DATALOG/%s/", day);
            progress.phase = "attach";
            publish(progress, callback, context);
            SleepHqUploadRequest upload{{f.name, remote_path, f.deferred ? nullptr : f.hash, f.size}, state.import_id};
            upload.operation = &operation;
            auto &result = work.ack;
            ++progress.checkpoint_step;
            progress.checkpoint_units = 0;
            // The date probe found reusable details. Probe shared roots by
            // hash, including in repair, to avoid listing years of STR files.
            // After a lost acknowledgement an unprocessed object may exist
            // outside the destination. Try its hash before repeating the body.
            const bool speculative = !f.processed && (f.root_bit || (work.resuming_target && !f.deferred));
            bool attached = false;
            if (f.processed || (speculative && !work.hash_rejected)) {
                if (!send_file(client_, upload, result, work.ack_page, operation, progress, error, error_size,
                               &work.upload_unknown, speculative ? &work.hash_rejected : nullptr)) return false;
                if (work.hash_rejected) return progress.again();
                attached = true;
            }
            if (attached) ++progress.files_attached;
            else {
                FileReader reader(progress);
                reader.storage = &storage;
                reader.size = f.size;
                reader.detail = !f.root_bit;
                file_path(day, f, reader.path, sizeof(reader.path));
                upload.read = FileReader::read;
                upload.reset = FileReader::reset;
                upload.large_blocks = true;
                upload.ctx = &reader;
                upload.offset = &reader.offset;
                progress.phase = "upload";
                const bool sent = send_file(client_, upload, result, work.ack_page, operation, progress,
                                            error, error_size, &work.upload_unknown);
                // The digest belongs to the closed EDF even if STR changed
                // before we could reclaim SD. A pending lookup owns its copy.
                if (f.deferred && !work.ack_page && result.content_hash[0]) {
                    copy_cstr(f.hash, sizeof(f.hash), result.content_hash);
                    f.deferred = false;
                }
                if (!sent) return false;
                if (f.deferred) {
                    set_error(error, error_size, "source_read_failed");
                    return false;
                }
                ++progress.files_uploaded;
                progress.bytes_uploaded += result.bytes;
            }
            work.hash_rejected = false;
            operation.note_progress(millis());
            progress.checkpoint_units = UINT64_MAX;
            f.present = f.counted = true;
            publish(progress, callback, context);
            if (refresh_pending_) return false;
            ++i;
            return progress.again();
        }
        work.advance(Phase::Verify);
    }
    if (work.phase == Phase::Verify) {
        checkpoint(progress, WorkStage::Verify, "verify_inventory");
        if (!work.match_files(storage, client_, team_id_, operation, progress, error, error_size)) return false;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            const auto &file = snapshot.files.items[i];
            if (!file.covered() && !(work.grouping && file.is_str() && month_.str == Month::Str::Pending)) {
                set_error(error, error_size, "remote_inventory_changed");
                return false;
            }
        }
        if (!verify_source(source, operation, error, error_size)) return false;
        if (work.grouping) {
            if (!work.stage(month_, error, error_size)) return false;
            Log::logf(SleepHqLog, LOG_DEBUG, "Day %s staged import=%lu uploaded=%u attached=%u present=%u\n",
                      day, (unsigned long)state.import_id, progress.files_uploaded - work.uploaded_before,
                      progress.files_attached - work.attached_before, progress.files_skipped - work.present_before);
            return true;
        }
        work.advance(Phase::Generation);
        return progress.again();
    }
    if (work.phase == Phase::Generation) {
        // Capture the server's generation, not the ESP wall clock.
        if (!read_import(client_, state.import_id, info, operation, progress)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        state.set_processed_at(info.processed_at);
        if (!submitting) state.single |= state.fingerprint == work.fingerprint;
        else if (month_.str == Month::Str::Pending)
            state.single = !(month_.days & (month_.days - 1));
        state.phase = submitting ? DayState::Submitted : PHASE_PROCESSING;
        if (!save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        work.advance(Phase::Process);
        return progress.again();
    }
    if (work.phase == Phase::RecoverProcess) {
        if (!read_import(client_, state.import_id, info, operation, progress)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        const auto kind = sleephq_classify_import_status(info.status);
        if (kind == SleepHqImportStatusKind::Failure)
            return remember_result(ProcessResult::Rejected, "import_failed");
        const bool completed = kind == SleepHqImportStatusKind::Success &&
            info.processed_at[0] && strcmp(info.processed_at, state.processed_at());
        work.process_unknown = false;
        work.advance(completed ? Phase::Confirm : status_needs_process(info.status) ||
            kind == SleepHqImportStatusKind::Success
                ? Phase::Process : Phase::WaitProcess);
        return progress.again();
    }
    if (work.phase == Phase::Process) {
        checkpoint(progress, WorkStage::Process, "process_import");
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!network_request(progress, operation,
            [&] { return submit_process(client_, state.import_id, operation); },
            &work.process_unknown)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        work.process_unknown = false;
        work.advance(Phase::WaitProcess);
        return progress.again();
    }
    if (work.phase == Phase::WaitProcess) {
        if (!processing_previous()) snapshot.files.retain_roots();
        if (!wait_for_day(state.processed_at())) return false;
        work.advance(Phase::Confirm);
        return progress.again();
    }
    if (processing_previous()) return reprobe();
    if (submitting) {
        if (month_.str == Month::Str::Recheck) {
            month_.step = Step::Split;
            work.finished = true;
            return progress.again();
        }
        month_.step = Step::Check;
        copy_cstr(processed_at_, sizeof(processed_at_), info.processed_at);
    }
    if (!verify_source(source, operation, error, error_size) || !need_entries()) return false;
    for (uint32_t &i = work.confirm_index; i < snapshot.count; ++i) {
        if (!progress.budget.take()) return progress.again();
        checkpoint(progress, WorkStage::Confirm, "confirm", i + 1);
        if (!verify_source(source, operation, error, error_size)) return false;
        // A session after midnight can belong to the next calendar month.
        // Commit each such group before the bank that confirms the date.
        const auto &entry = snapshot.entries[i];
        if (!strncmp(entry.file_prefix, day, 6) ||
            (i + 1 < snapshot.count && !strncmp(entry.file_prefix, snapshot.entries[i + 1].file_prefix, 6)))
            continue;
        char path[80];
        auto group = snapshot.markers(entry.file_prefix, !state.import_id);
        if (changes) changes->other_entries = true;
        if (!marker_path(legacy_paths, entry, path, sizeof(path)) || !group.write(storage, path)) {
            set_error(error, error_size, "done_marker_write");
            return false;
        }
    }
    if (!verify_source(source, operation, error, error_size)) return false;
    state.phase = 0;
    state.fingerprint = work.fingerprint;
    state.set_processed_at(state.import_id ? info.processed_at : "");
    auto group = snapshot.markers(day, !state.import_id);
    uint8_t journal[DAY_JOURNAL_SIZE];
    encode_day(day, state, journal);
    if (changes) changes->other_entries = true;
    if (!group.write(storage, paths.journal, journal, sizeof(journal))) {
        set_error(error, error_size, "inflight_write");
        return false;
    }
    if (work.migrating && !remove_journal(storage, legacy_paths)) {
        set_error(error, error_size, "inflight_remove");
        return false;
    }
    if (changes) changes->day_confirmed = true;
    if (closing)
        Log::logf(SleepHqLog, LOG_INFO, "Day %s synchronized sessions=%lu import=%lu\n",
                  day, (unsigned long)snapshot.count, (unsigned long)state.import_id);
    else
        Log::logf(SleepHqLog, LOG_INFO,
                  "Day %s synchronized sessions=%lu import=%lu uploaded=%u attached=%u present=%u\n",
                  day, (unsigned long)snapshot.count, (unsigned long)state.import_id,
                  progress.files_uploaded - work.uploaded_before, progress.files_attached - work.attached_before,
                  progress.files_skipped - work.present_before);
    progress.file[0] = 0;
    progress.current_day[0] = 0;
    publish(progress, callback, context);
    day_->finished = true;
    work.advance(Phase::Done);
    return true;
}

}  // namespace SleepHqSync

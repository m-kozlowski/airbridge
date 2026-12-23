#include "sleephq_sync.h"
#include "sleephq_oximetry_journal.h"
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

#include "crc.h"
#include "export_records.h"
#include "hex_util.h"
#include "debug_log.h"
#include "sleephq_client.h"
#include "string_util.h"
#include "memory_manager.h"
#include "large_text_buffer.h"

namespace SleepHqSync {
namespace {

using aircannect::BackgroundOperationControl;
using aircannect::BackgroundOperationStop;
using aircannect::SleepHqClient;
using aircannect::SleepHqImportInfo;
using aircannect::SleepHqImportStatusKind;
using aircannect::SleepHqUploadRequest;
using aircannect::SleepHqUploadResult;
using aircannect::copy_cstr;
using aircannect::sleephq_classify_import_status;

constexpr uint8_t JOURNAL_VERSION = 1;
constexpr size_t JOURNAL_SIZE = 64;
constexpr size_t JOURNAL_CRC_OFFSET = JOURNAL_SIZE - 4;
constexpr size_t DAY_JOURNAL_SIZE = 64;
constexpr size_t MARKER_SIZE = 20;
constexpr size_t FILE_COUNT = 13;
constexpr uint8_t PHASE_UPLOADING = 1;
constexpr uint8_t PHASE_PROCESSING = 2;
constexpr uint32_t IMPORT_POLL_INTERVAL_MS = 5000;
constexpr uint32_t IMPORT_POLL_TIMEOUT_MS = 15 * 60 * 1000UL;

// Traversal order for diagnostics, not a persisted format or control state.
enum class WorkStage : uint8_t {
    Hash = 1, ExistingImport, Discovery, Destination, Target,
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

struct FileSpec {
    char local_path[128];
    char remote_path[64];
    char name[80];
    bool optional_crc;
};

struct FileReader {
    explicit FileReader(Progress &p) : progress(p) {}
    SdStorage::Session *storage;
    SdStorage::Reader file;
    char path[128];
    uint64_t size;
    Progress &progress;
    uint64_t offset = 0;
    bool detail = false;

    bool open() {
        file.close();
        if (!storage || !file.open(*storage, path) || file.size() != size ||
            (offset && !file.seek(offset))) {
            file.close();
            return false;
        }
        return true;
    }

    static bool read(void *context, uint8_t *out, size_t length,
                     size_t &read_size) {
        auto *reader = static_cast<FileReader *>(context);
        read_size = 0;
        if (!reader || !out) return false;
        auto &progress = reader->progress;
        auto *run = progress.transfer;
        if (run && !run->storage_access(true, reader->detail)) {
            run->storage_access(false);
            return false;
        }
        if (reader->open()) read_size = reader->file.read(out, length);
        reader->file.close();
        if (run && !run->storage_access(false, reader->detail)) return false;
        if (read_size != length) return false;
        reader->offset += read_size;
        progress.checkpoint_units = reader->offset;
        return true;
    }

    static bool reset(void *context) {
        auto *reader = static_cast<FileReader *>(context);
        if (!reader) return false;
        reader->offset = reader->progress.checkpoint_units = 0;
        return true;
    }
};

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
                            bool *uncertain = nullptr) {
    // Observe a pending yield before the bounded response begins. Once latched,
    // the client's normal abort path rejects it without starting another request.
    const auto stop = operation.stop_reason(millis());
    const bool previous = progress.network_request;
    progress.network_request = true;
    // A rejected preflight cannot leave an unknown remote write to reconcile.
    if (uncertain && stop == BackgroundOperationStop::None) *uncertain = true;
    auto *run = progress.transfer;
    const bool handoff = run && !previous && stop == BackgroundOperationStop::None;
    const bool released = !handoff || run->storage_access(false);
    const bool ok = released && request();
    const bool resumed = released && (!handoff || run->storage_access(true));
    progress.network_request = previous;
    return ok && resumed;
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

static bool build_state_paths(const Config &config, StatePaths &paths) {
    const uint32_t hash = config_hash(config);
    const int directory_length = snprintf(
        paths.directory, sizeof(paths.directory), "/airbridge/shq_%08lx",
        static_cast<unsigned long>(hash));
    const int journal_length = snprintf(
        paths.journal, sizeof(paths.journal), "%s/inflight.bin",
        paths.directory);
    return directory_length > 0 &&
           static_cast<size_t>(directory_length) < sizeof(paths.directory) &&
           journal_length > 0 &&
           static_cast<size_t>(journal_length) < sizeof(paths.journal);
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
        !valid_digits(reinterpret_cast<const char *>(data + 24), 8) ||
        !valid_digits(reinterpret_cast<const char *>(data + 32), 8) ||
        data[40] != '_' ||
        !valid_digits(reinterpret_cast<const char *>(data + 41), 6)) {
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

static bool write_marker(SdStorage::Session &access, const StatePaths &paths,
                         const EdfCatalog::Entry &entry, bool external_details) {
    char path[80];
    if (!marker_path(paths, entry, path, sizeof(path))) return false;
    uint8_t data[MARKER_SIZE];
    encode_marker(entry, data, external_details);
    return ExportRecords::write(access, path, data, sizeof(data));
}

static bool build_file_spec(size_t index, const Journal &journal,
                            FileSpec &file) {
    memset(&file, 0, sizeof(file));
    if (index == 0) {
        copy_cstr(file.local_path, sizeof(file.local_path),
                  "/Identification.tgt");
        copy_cstr(file.name, sizeof(file.name), "Identification.tgt");
        copy_cstr(file.remote_path, sizeof(file.remote_path), "./");
        return true;
    }
    if (index == 1) {
        copy_cstr(file.local_path, sizeof(file.local_path),
                  "/Identification.crc");
        copy_cstr(file.name, sizeof(file.name), "Identification.crc");
        copy_cstr(file.remote_path, sizeof(file.remote_path), "./");
        file.optional_crc = true;
        return true;
    }
    if (index == 2) {
        copy_cstr(file.local_path, sizeof(file.local_path), "/STR.edf");
        copy_cstr(file.name, sizeof(file.name), "STR.edf");
        copy_cstr(file.remote_path, sizeof(file.remote_path), "./");
        return true;
    }
    if (index >= FILE_COUNT) return false;

    static const char *const suffixes[] = {
        "BRP", "PLD", "SAD", "EVE", "CSL",
    };
    const size_t session_index = index - 3;
    const char *suffix = suffixes[session_index / 2];
    const char *extension = (session_index & 1u) ? "crc" : "edf";
    const int path_length = snprintf(
        file.local_path, sizeof(file.local_path), "/DATALOG/%s/%s_%s.%s",
        journal.therapy_day, journal.file_prefix, suffix, extension);
    const int name_length = snprintf(file.name, sizeof(file.name), "%s_%s.%s",
                                     journal.file_prefix, suffix, extension);
    const int remote_length = snprintf(
        file.remote_path, sizeof(file.remote_path), "./DATALOG/%s/",
        journal.therapy_day);
    file.optional_crc = session_index & 1u;
    return path_length > 0 &&
           static_cast<size_t>(path_length) < sizeof(file.local_path) &&
           name_length > 0 &&
           static_cast<size_t>(name_length) < sizeof(file.name) &&
           remote_length > 0 &&
           static_cast<size_t>(remote_length) < sizeof(file.remote_path);
}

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

bool check_account(const Config &config, BackgroundOperationControl &operation,
                   char *error, size_t error_size, uint32_t &retry_after_ms) {
    retry_after_ms = 0;
    uint32_t team_id = 0;
    struct Selection { uint32_t id; bool found; } selection = {};
    if ((config.team_id[0] && (!aircannect::parse_uint32_decimal(config.team_id, team_id) || !team_id)) ||
        (config.device_id[0] && (!aircannect::parse_uint32_decimal(config.device_id, selection.id) || !selection.id))) {
        set_error(error, error_size, "invalid_team_or_device_id");
        return false;
    }
    SleepHqClient client;
    bool success = client.configure(config) &&
        client.resolve_team_id(team_id, &operation);
    bool more = true;
    for (uint32_t page = 1; success && more && !selection.found; ++page) {
        size_t count = 0;
        success = client.list_team_machines(team_id, page, selection.id ? 25 : 1,
            [](void *ctx, const aircannect::SleepHqMachine &machine) {
                auto &selected = *static_cast<Selection *>(ctx);
                if (machine.id == selected.id) selected.found = true;
                return true;
            }, &selection, count, more, &operation);
        if (!selection.id) break;
    }
    if (!success) {
        retry_after_ms = client.retry_after_ms();
        set_error(error, error_size, client.last_error());
    } else if (selection.id && !selection.found) {
        success = false;
        set_error(error, error_size, "device_not_in_team");
    }
    client.disconnect();
    return success;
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
    files = PendingFiles::None;
    incomplete = false;
    StatePaths paths = {};
    if (!configured(config) || !build_state_paths(config, paths)) {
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
    : config_(config), access_(access), access_context_(access_context), receipts_(receipts) {
    client_.configure(config_);
}

uint32_t account_hash(const Config &config) { return config_hash(config); }

bool Run::resume(SdStorage::Session &storage, BackgroundOperationControl &operation,
                 Progress &progress, ProgressCallback callback, void *context,
                 char *error, size_t error_size, BacklogChanges *changes) {
    refresh_pending_ = false;
    if (changes) *changes = {};
    StatePaths paths;
    if (!build_state_paths(config_, paths)) return false;
    Journal legacy = {};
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
enum class FileMatch : uint8_t { Missing, NameOnly, SameSize, Exact };

struct DayFile {
    char name[80] = {};
    char hash[33] = {};
    uint64_t size = 0;
    uint32_t source_epoch = 0;
    uint8_t root_bit = 0; // Bit in the day journal, by root index in build_file_spec.
    bool optional_crc = false, missing = false;
    bool present = false;
    bool available = false;
    bool seen = false;
    bool counted = false;
    FileMatch page_match = FileMatch::Missing, remote_match = FileMatch::Missing;
};

struct DayFiles {
    static constexpr size_t Limit = 4096;
    DayFile *items = nullptr;
    size_t count = 0, capacity = 0;
    ~DayFiles() { free(items); }

    DayFile *find(const char *name) {
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(items[i].name, name)) return &items[i];
        return nullptr;
    }

    bool append(const DayFile &file) {
        if (count == capacity) {
            const size_t next = capacity ? capacity * 2 : 16;
            if (next > Limit) return false;
            void *grown = aircannect::Memory::realloc_large(
                items, next * sizeof(DayFile), next * sizeof(DayFile) <= 8192);
            if (!grown) return false;
            items = static_cast<DayFile *>(grown);
            capacity = next;
        }
        items[count++] = file;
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
        swap_files(other);
    }

    void swap_files(DaySnapshot &other) {
        std::swap(files.items, other.files.items);
        std::swap(files.count, other.files.count);
        std::swap(files.capacity, other.files.capacity);
    }
};

enum class ProcessResult : uint8_t { None = 0, TimedOut = 2, Rejected = 3 };

struct DayState {
    uint32_t import_id = 0, team_id = 0, fingerprint = 0;
    uint8_t phase = 0; // 0 confirmed, 1 preparing files, 2 process submitted/unknown
    ProcessResult result = ProcessResult::None;
    uint8_t rejected_roots = 0; // Older ABHD v1 records left byte 7 zero.
    char processed_at[32] = {};
};

static bool day_paths(const StatePaths &account, const char *day, StatePaths &paths) {
    if (!day || strlen(day) != 8 || !valid_digits(day, 8)) return false;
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
    const bool valid = !memcmp(b, "ABHD", 4) && b[4] == 1 && b[5] <= 2 &&
        (result == ProcessResult::None ||
         ((result == ProcessResult::TimedOut || result == ProcessResult::Rejected) &&
          b[5] && SdStorage::get_le32(b + 8) && SdStorage::get_le32(b + 12))) &&
        !memcmp(b + 52, day, 8) && b[51] == 0 &&
        SdStorage::get_le32(b + 60) == crc32_ieee(b, 60);
    if (valid) {
        state.phase = b[5];
        state.result = result;
        state.rejected_roots = b[7];
        state.import_id = SdStorage::get_le32(b + 8);
        state.team_id = SdStorage::get_le32(b + 12);
        state.fingerprint = SdStorage::get_le32(b + 16);
        memcpy(state.processed_at, b + 20, sizeof(state.processed_at));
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

static bool save_day(SdStorage::Session &storage, const StatePaths &paths,
                      const char *day, const DayState &state, const char *note = nullptr) {
    uint8_t b[DAY_JOURNAL_SIZE] = {};
    memcpy(b, "ABHD", 4);
    b[4] = 1;
    b[5] = state.phase;
    b[6] = uint8_t(state.result);
    if (state.result == ProcessResult::Rejected) b[7] = state.rejected_roots;
    SdStorage::put_le32(b + 8, state.import_id);
    SdStorage::put_le32(b + 12, state.team_id);
    SdStorage::put_le32(b + 16, state.fingerprint);
    memcpy(b + 20, state.processed_at, sizeof(state.processed_at));
    memcpy(b + 52, day, 8);
    SdStorage::put_le32(b + 60, crc32_ieee(b, 60));
    return ExportRecords::write(storage, paths.journal, b, sizeof(b), true, note);
}

static void file_path(const char *day, const DayFile &file, char *out, size_t size) {
    if (file.root_bit) snprintf(out, size, "/%s", file.name);
    else snprintf(out, size, "/DATALOG/%s/%s", day, file.name);
}

struct HashCursor {
    char name[80] = {};
    uint64_t offset = 0, size = 0;
    md5_context_t md5;
};

static bool hash_file(SdStorage::Session &storage, const char *day, DayFile &file,
                      BackgroundOperationControl &operation, Progress &progress,
                      char *error, size_t error_size, HashCursor *saved = nullptr) {
    char path[128];
    file_path(day, file, path, sizeof(path));
    copy_cstr(progress.file, sizeof(progress.file), path);
    SdStorage::Reader reader;
    if (!reader.open(storage, path)) {
        if (file.optional_crc && reader.missing() && storage.valid()) {
            file.missing = true;
            return true;
        }
        if (reader.missing()) snprintf(error, error_size, "local_missing:%s", path);
        else set_error(error, error_size, "source_read_failed");
        return false;
    }
    file.size = reader.size();
    HashCursor local;
    HashCursor &cursor = saved ? *saved : local;
    if (strcmp(cursor.name, file.name) || cursor.size != file.size) {
        copy_cstr(cursor.name, sizeof(cursor.name), file.name);
        cursor.offset = 0;
        cursor.size = file.size;
        esp_rom_md5_init(&cursor.md5);
    }
    if (cursor.offset && !reader.seek(cursor.offset)) {
        set_error(error, error_size, "source_seek_failed");
        return false;
    }
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(
        static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES)),
        aircannect::Memory::free);
    if (!buffer) {
        set_error(error, error_size, "hash_buffer_alloc");
        return false;
    }
    uint64_t remaining = file.size - cursor.offset;
    progress.checkpoint_units = cursor.offset;
    while (remaining) {
        if (!operation_allows(operation, error, error_size)) return false;
        const size_t n = remaining < SdStorage::READ_CHUNK_BYTES ? remaining : SdStorage::READ_CHUNK_BYTES;
        if (reader.read(buffer.get(), n) != n) {
            set_error(error, error_size, "source_read_failed");
            return false;
        }
        esp_rom_md5_update(&cursor.md5, buffer.get(), n);
        remaining -= n;
        cursor.offset += n;
        progress.checkpoint_units = cursor.offset;
        operation.note_progress(millis());
    }
    reader.close();
    esp_rom_md5_update(&cursor.md5, reinterpret_cast<const uint8_t *>(file.name), strlen(file.name));
    uint8_t digest[16];
    esp_rom_md5_final(digest, &cursor.md5);
    cursor.name[0] = 0;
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
        Journal legacy = {};
        copy_cstr(legacy.therapy_day, sizeof(legacy.therapy_day), day);
        copy_cstr(legacy.file_prefix, sizeof(legacy.file_prefix), entry.file_prefix);
        legacy.flags = entry.flags;
        for (size_t index = i ? 3 : 0; index < FILE_COUNT; ++index) {
            FileSpec spec;
            if (!build_file_spec(index, legacy, spec)) return false;
            DayFile file;
            copy_cstr(file.name, sizeof(file.name), spec.name);
            file.root_bit = index < 3 ? uint8_t(1u << index) : 0;
            file.optional_crc = spec.optional_crc;
            file.source_epoch = entry.finalized_epoch;
            if (!snapshot.files.append(file)) {
                set_error(error, error_size,
                          snapshot.files.count == DayFiles::Limit ? "request_too_large" : "day_inventory_alloc");
                return false;
            }
        }
    }
    return true;
}

static const char *relative_remote_path(const char *path) {
    if (*path == '.' && (path[1] == '/' || !path[1])) ++path;
    return *path == '/' ? path + 1 : path;
}

static bool import_has_file(SleepHqClient &client, const SleepHqUploadRequest &file, bool &found,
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
    for (uint32_t page = 1; more && !match.found; ++page) {
        size_t count = 0;
        if (!network_request(progress, operation, [&] {
            return client.list_import_files(file.import_id, page, visit, &match, count, more, &operation);
        })) {
            set_error(error, error_size, client.last_error());
            return false;
        }
        operation.note_progress(millis());
    }
    found = match.found;
    return true;
}

// A lost POST reply is not a rejection. Check this import on the new
// connection. An existing STR association cannot prove a later reattach.
static bool send_file(SleepHqClient &client, SleepHqUploadRequest file, SleepHqUploadResult &result,
                      BackgroundOperationControl &operation, Progress &progress,
                      char *error, size_t error_size, bool *uncertain = nullptr,
                      bool *hash_rejected = nullptr, bool already_present = false) {
    bool lost = false;
    if (!network_request(progress, operation, [&] {
        const bool ok = file.read ? client.upload_file(file, result) :
            client.attach_file({file.import_id, file.name, file.path, file.content_hash}, result, &operation);
        if (ok) return true;
        if (client.reply_lost()) {
            lost = true;
            return !already_present;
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
        if (!file.content_hash) file.content_hash = result.content_hash;
        bool found = false;
        if (!import_has_file(client, file, found, operation, progress, error, error_size)) return false;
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

static const char *log_rejection(const SleepHqImportInfo &info) {
    const char *reason = info.failed_reason ? info.failed_reason.get() : "";
    const size_t length = std::min<size_t>(160, strcspn(reason, "\r\n"));
    // Keep the rejection text and import ID within the 128-byte log records.
    size_t split = std::min<size_t>(80, length);
    while (split && split < length && (reason[split] & 0xc0) == 0x80) --split;
    Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] import=%lu failed_reason=%.*s\n",
              (unsigned long)info.id, int(split), reason);
    if (length > split)
        Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] import=%lu continued=%.*s\n",
                  (unsigned long)info.id, int(length - split), reason + split);
    return reason;
}

static bool wait_for_next_import_check(Progress &progress, BackgroundOperationControl &operation,
                                       char *error, size_t error_size) {
    return network_request(progress, operation, [&] {
        const uint32_t started = millis();
        while (static_cast<uint32_t>(millis() - started) < IMPORT_POLL_INTERVAL_MS) {
            if (!operation_allows(operation, error, error_size)) return false;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return true;
    });
}

static bool wait_import(SleepHqClient &client, uint32_t id,
                         BackgroundOperationControl &operation, SleepHqImportInfo &info,
                         const char *previous, Progress &progress, ProgressCallback callback,
                         void *context, char *error, size_t error_size,
                         bool &recheck, uint32_t *retained_deadline = nullptr) {
    // The first GET after REPAIR can still show the previous rejection.
    bool retry = sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Failure;
    bool first = true;
    uint32_t local_deadline = 0;
    uint32_t &deadline = retained_deadline ? *retained_deadline : local_deadline;
    if (!deadline) {
        deadline = millis() + IMPORT_POLL_TIMEOUT_MS;
        if (!deadline) deadline = 1;
    }
    for (;;) {
        if (!operation_allows(operation, error, error_size)) return false;
        if (!network_request(progress, operation, [&] { return client.get_import(id, info, &operation); })) {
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
        } else retry = false;
        if (kind == SleepHqImportStatusKind::Success &&
            (!previous || (info.processed_at[0] && strcmp(previous, info.processed_at))))
            return true;
        if (!previous && status_needs_process(info.status)) return true;
        first = false;
        if (int32_t(millis() - deadline) >= 0) {
            set_error(error, error_size, "import_process_timeout");
            return false;
        }
        if (!wait_for_next_import_check(progress, operation, error, error_size)) return false;
    }
}

static uint32_t manifest_fingerprint(DayFiles &files) {
    qsort(files.items, files.count, sizeof(DayFile), [](const void *a, const void *b) {
        return strcmp(static_cast<const DayFile *>(a)->name, static_cast<const DayFile *>(b)->name);
    });
    uint32_t crc = crc32_ieee_initial();
    for (size_t i = 0; i < files.count; ++i) {
        const auto &f = files.items[i];
        crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(f.name), strlen(f.name) + 1);
        crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(f.hash), 32);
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
        Start, Hash, Existing, Probe, Destination, Target, Files,
        Verify, Process, RecoverProcess, WaitProcess, Confirm, Done,
    };
    DaySnapshot snapshot;
    SdStorage::Session source;
    HashCursor hash;
    char day[9] = {};
    uint32_t catalog_revision = 0, files_revision = 0;
    Phase phase = Phase::Start;
    DayState state;
    Journal legacy = {};
    aircannect::SleepHqImportInfo info;
    bool resuming_target = false;
    bool changed_submission = false;
    bool remote_done = false;
    uint32_t wait_deadline = 0;
    uint32_t remote_page = 1, fingerprint = 0, confirm_index = 0;
    size_t file_index = 0;
    uint32_t uploaded = 0, present = 0, attached = 0;
    bool migrating = false;
    bool upload_unknown = false, process_unknown = false;
    bool hash_rejected = false;
    bool finished = false;
    bool deferred = false;
    uint8_t root_mask = 0;

    static DayWork *allocate(bool allow_internal) {
        void *memory = aircannect::Memory::alloc_large(sizeof(DayWork), allow_internal);
        return memory ? new (memory) DayWork : nullptr;
    }

    void advance(Phase next) {
        phase = next;
        hash_rejected = false;
        wait_deadline = 0;
        remote_page = 1;
        remote_done = false;
    }

    // Only the local manifest is retained. Publish matches from a page after
    // the complete response, so a failed page can be retried under a new lease.
    bool match_files(SleepHqClient &client, uint32_t team, BackgroundOperationControl &operation,
                     Progress &progress) {
        const bool date_search = phase == Phase::Probe;
        char path[20];
        snprintf(path, sizeof(path), "DATALOG/%s/", day);
        while (!remote_done) {
            bool more = false;
            for (size_t i = 0; i < snapshot.files.count; ++i) {
                auto &file = snapshot.files.items[i];
                file.page_match = FileMatch::Missing;
                if (remote_page == 1) {
                    file.present = false;
                    file.remote_match = FileMatch::Missing;
                }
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
                        FileMatch match = FileMatch::NameOnly;
                        if (remote.size == file->size)
                            match = strcmp(remote.content_hash, file->hash) ? FileMatch::SameSize : FileMatch::Exact;
                        file->page_match = std::max(file->page_match, match);
                    }
                }
                return true;
            };
            size_t count = 0;
            if (!network_request(progress, operation, [&] {
                if (date_search)
                    return client.list_processed_day_files(team, remote_page, match, &page,
                                                           count, more, &operation, path);
                return client.list_import_files(state.import_id, remote_page, match, &page,
                                                count, more, &operation);
            })) return false;
            for (size_t i = 0; i < snapshot.files.count; ++i) {
                auto &f = snapshot.files.items[i];
                f.remote_match = std::max(f.remote_match, f.page_match);
                f.present = f.remote_match == FileMatch::Exact;
                if (date_search) f.available |= f.present;
            }
            remote_done = !more;
            progress.checkpoint_units = (uint64_t(remote_page++) << 32) | UINT32_MAX;
            operation.note_progress(millis());
        }
        return true;
    }

    bool refresh(SdStorage::Session &storage, const char *selected, bool reuse, bool continuing,
                 EdfCatalog::DayIndex *index, char *error, size_t error_size) {
        EdfCatalog::Status published;
        EdfCatalog::get_status(published);
        if (continuing && !strcmp(day, selected) && published.ready &&
            catalog_revision == EdfCatalog::revision() &&
            files_revision == SdStorage::files_revision(SdStorage::FileScope::Export)) {
            source = storage;
            return true;
        }
        // A submitted manifest must never certify a newer local snapshot.
        if (deferred) {
            set_error(error, error_size, "source_changed");
            return false;
        }
        DaySnapshot fresh;
        if (!snapshot_day(storage, selected, fresh, index, error, error_size)) return false;
        const uint32_t catalog = EdfCatalog::revision();
        const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Export);
        const bool same_day = !strcmp(day, selected);
        const bool external_change = files_revision != files;
        const bool roots_changed = external_change || catalog_revision != catalog;
        bool keep_hash = false;
        for (size_t i = 0; i < fresh.files.count; ++i) {
            auto &file = fresh.files.items[i];
            const auto *old = snapshot.files.find(file.name);
            if (!reuse || !old || external_change ||
                (file.root_bit ? roots_changed : !same_day || old->source_epoch != file.source_epoch))
                continue;
            copy_cstr(file.hash, sizeof(file.hash), old->hash);
            file.size = old->size;
            file.seen = continuing && same_day && old->seen;
            file.counted = continuing && same_day && old->counted;
            keep_hash |= !strcmp(file.name, hash.name);
        }
        if (!keep_hash) hash.name[0] = 0;
        snapshot.swap(fresh);
        source = storage;
        copy_cstr(day, sizeof(day), selected);
        catalog_revision = catalog;
        files_revision = files;
        advance(Phase::Start);
        state = {};
        legacy = {};
        info = {};
        resuming_target = false;
        file_index = confirm_index = 0;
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

bool Run::visited(uint32_t ordinal) const {
    return days_.visited(ordinal);
}

const char *Run::processing_day() const {
    return parked_ && parked_->deferred ? parked_->day : nullptr;
}

bool Run::waiting_to_submit() const {
    return processing_day() && day_->phase == DayWork::Phase::Verify;
}

bool Run::defer_confirmation() {
    // Without room for a second date, finish the first one synchronously.
    if (!parked_) parked_ = DayWork::allocate(false);
    if (!parked_) return false;

    // Confirmation needs the session identities, not the file list. Hand the
    // list to the next date so it can reuse the hashes of the shared roots.
    parked_->snapshot.swap_files(day_->snapshot);
    parked_->catalog_revision = day_->catalog_revision;
    parked_->files_revision = day_->files_revision;
    parked_->source = day_->source;
    parked_->day[0] = 0;
    parked_->finished = true;
    day_->wait_deadline = millis() + IMPORT_POLL_TIMEOUT_MS;
    day_->deferred = true;
    std::swap(day_, parked_);
    return true;
}

bool Run::pause_for_yield(const SdStorage::Session &storage) {
    if (!storage.valid() || (day_storage_ && !day_->source.valid() &&
        !checkpointed_)) return false;
    if (day_ && day_->upload_unknown) {
        day_->upload_unknown = false;
        day_->advance(DayWork::Phase::Existing);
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
    release_days();
}

void Run::release_days() {
    for (auto *work : {day_, parked_}) {
        if (!work) continue;
        work->~DayWork();
        free(work);
    }
    day_ = parked_ = nullptr;
    day_storage_ = nullptr;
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
    refresh_pending_ = false;
    progress.transfer = this;
    if (day_) release_days();
    oximetry_revision_ = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    found = false;
    if (!team_id_ && !network_request(progress, operation, [&] {
            return client_.resolve_team_id(team_id_, &operation);
        })) {
        set_error(error, error_size, client_.last_error());
        return false;
    }
    if (previous.team != team_id_) return true;
    OximetryName upload_name;
    SleepHqUploadRequest file{previous.id, oximetry_name(name, previous, upload_name),
                               "./", nullptr, previous.bytes};
    return import_has_file(client_, file, found, operation, progress, error, error_size);
}

bool Run::sync_oximetry_file(SdStorage::Session &storage, const char *path, uint16_t ring_number, int64_t csv_local_start, uint64_t size,
                   const char *journal, int64_t modified, uint32_t prefix,
                   BackgroundOperationControl &operation, Progress &progress,
                   ProgressCallback callback, void *context, char *error, size_t error_size, bool repair) {
    refresh_pending_ = false;
    progress.transfer = this;
    if (day_) release_days();
    oximetry_revision_ = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    const char *name = strrchr(path, '/') + 1;
    memcpy(progress.current_day, name - 9, 8);
    progress.current_day[8] = 0;
    copy_cstr(progress.file, sizeof(progress.file), path);
    progress.phase = "oximetry";
    progress.import_id = 0;
    progress.import_status[0] = 0;
    ++progress.files_seen;
    publish(progress, callback, context);
    auto request = [&](auto call) {
        if (!network_request(progress, operation, call)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        operation.note_progress(millis());
        return true;
    };
    SleepHqOximetry::Journal previous{};
    const auto saved = previous.read(storage, journal);
    if (saved != ExportRecords::State::Missing && saved != ExportRecords::State::Ready) {
        set_error(error, error_size, "oximetry_journal_read"); return false;
    }
    const bool same = previous.matches(size, modified, prefix);
    if (same && previous.rejected && !repair && (!team_id_ || previous.team == team_id_)) {
        progress.import_id = previous.id;
        copy_cstr(progress.import_status, sizeof(progress.import_status), "failed");
        set_error(error, error_size, "import_failed");
        return false;
    }
    if (!team_id_ && !request([&] { return client_.resolve_team_id(team_id_, &operation); })) return false;
    const bool resume = previous.team == team_id_ && same;
    aircannect::SleepHqImportInfo info{};
    if (!resume) {
        const bool created = request([&] { return client_.create_import(team_id_, info, &operation, true); });
        if (!created && !(refresh_pending_ && info.id && storage.valid())) return false;
        const bool replacing_rejection = previous.rejected;
        previous = {size, modified, prefix, team_id_, info.id, ring_number, 0, csv_local_start};
        if (!previous.save(storage, journal, replacing_rejection ? "" : nullptr)) {
            set_error(error, error_size, "oximetry_journal_write"); return false;
        }
        if (!created) return false;
    }
    progress.import_id = previous.id;
    bool found = false;
    if (resume)
        Log::logf(CAT_EXPORT, LOG_INFO, "[SLEEPHQ] Oximetry %s resuming import=%lu phase=check_file files=1\n",
                  progress.current_day, (unsigned long)previous.id);
    if (resume && !oximetry_uploaded(name, previous, found, operation, progress, error, error_size)) return false;
    if (!found) {
        OximetryName upload_name;
        name = oximetry_name(name, previous, upload_name);
        FileReader reader(progress);
        reader.storage = &storage;
        reader.size = size;
        copy_cstr(reader.path, sizeof(reader.path), path);
        SleepHqUploadRequest upload{previous.id, name, "./", nullptr, size, FileReader::read,
                                    FileReader::reset, &reader, &operation};
        SleepHqUploadResult result;
        if (!send_file(client_, upload, result, operation, progress, error, error_size)) return false;
        operation.note_progress(millis());
        ++progress.files_uploaded;
        progress.bytes_uploaded += result.bytes;
    } else {
        ++progress.files_skipped;
    }

    auto read_status = [&] { return client_.get_import(previous.id, info, &operation); };
    if (!request(read_status)) return false;

    // A resumed file can still show "created" after SleepHQ accepted process_files.
    // Confirm that the import is idle before submitting it again.
    if (found && status_needs_process(info.status)) {
        if (!wait_for_next_import_check(progress, operation, error, error_size) ||
            !request(read_status)) return false;
    }

    const auto kind = sleephq_classify_import_status(info.status);
    auto reject = [&] {
        previous.rejected = 1;
        const bool saved = previous.save(storage, journal, log_rejection(info));
        set_error(error, error_size, saved ? "import_failed" : "oximetry_journal_write");
        return false;
    };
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
    if (found && kind == SleepHqImportStatusKind::Success) return true;
    char prior[sizeof(info.processed_at)]{};
    copy_cstr(prior, sizeof(prior), info.processed_at);
    const bool idle = info.status[0] && status_needs_process(info.status);
    if ((!found || idle || kind == SleepHqImportStatusKind::Failure) &&
        !request([&] { return submit_process(client_, previous.id, operation); })) return false;
    bool recheck = false;
    if (wait_import(client_, previous.id, operation, info, prior, progress, callback, context,
                    error, error_size, recheck)) return true;
    if (strcmp(error, "import_failed") || recheck) return false;
    return reject();
}

bool Run::sync_day(SdStorage::Session &storage, const char *day, bool repair,
                  BackgroundOperationControl &operation,
                  Progress &progress, ProgressCallback callback, void *context,
                  char *error, size_t error_size, BacklogChanges *changes, bool overlap) {
    refresh_pending_ = false;
    if (changes) *changes = {};
    if (day_ && !day_->source.valid() && !checkpointed_) {
        set_error(error, error_size, "source_changed");
        return false;
    }
    if (parked_ && day && !strcmp(parked_->day, day) &&
        (parked_->deferred || parked_->phase == DayWork::Phase::Verify)) {
        std::swap(day_, parked_);
        checkpointed_ = true;
        progress.import_id = day_->state.import_id;
        copy_cstr(progress.import_status, sizeof(progress.import_status), day_->info.status);
        copy_cstr(progress.current_day, sizeof(progress.current_day), day);
        progress.file[0] = 0;
        checkpoint(progress, day_->deferred ? WorkStage::Process : WorkStage::Verify,
                   day_->deferred ? "process_import" : "verify_inventory");
        publish(progress, callback, context);
    }
    // Keep same-day resume context, but never attribute preparation to the previous day.
    if (!day_ || !day || strcmp(day_->day, day)) {
        progress.import_id = 0;
        progress.import_status[0] = 0;
        progress.file[0] = 0;
        copy_cstr(progress.current_day, sizeof(progress.current_day), day ? day : "");
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        publish(progress, callback, context);
    }
    if (!operation_allows(operation, error, error_size)) return false;
    StatePaths paths, legacy_paths;
    if (!configured(config_) || !build_state_paths(config_, legacy_paths) ||
        !day_paths(legacy_paths, day, paths)) {
        set_error(error, error_size, "invalid_day_or_config");
        return false;
    }
    if (!day_) {
        day_ = DayWork::allocate(true);
        if (!day_) { set_error(error, error_size, "day_inventory_alloc"); return false; }
    }
    if (!day_->refresh(storage, day, checkpointed_ || day_->finished, checkpointed_,
                       receipts_ ? &days_ : nullptr, error, error_size))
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
    auto remember_result = [&](ProcessResult result, const char *reason) {
        state.result = result;
        state.fingerprint = result == ProcessResult::Rejected ?
            snapshot.catalog_fingerprint() : work.fingerprint;
        if (result == ProcessResult::Rejected) state.rejected_roots = work.root_mask;
        const char *note = result == ProcessResult::Rejected ? log_rejection(info) : nullptr;
        const bool saved = save_day(storage, paths, day, state, note);
        if (changes && saved) changes->other_entries = true;
        if (saved) work.deferred = false;
        set_error(error, error_size, saved ? reason : "inflight_write");
        return false;
    };
    auto wait_for_day = [&](const char *previous) {
        bool recheck = false;
        if (wait_import(client_, state.import_id, operation, info, previous,
                        progress, callback, context, error, error_size, recheck, &work.wait_deadline)) return true;
        if (!strcmp(error, "import_failed"))
            return remember_result(recheck ? ProcessResult::TimedOut : ProcessResult::Rejected, "import_failed");
        if (!strcmp(error, "import_process_timeout"))
            return remember_result(ProcessResult::TimedOut, "import_process_timeout");
        return false;
    };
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
            ExportRecords::shq_changes.mark(ExportRecords::ChangedMonths::index(day));
            set_error(error, error_size, "day_journal_invalid");
            return false;
        }
        work.migrating = old == JournalLoad::Valid && !strcmp(legacy.therapy_day, day);
        if (!repair && state.result == ProcessResult::Rejected && state.rejected_roots &&
            state.fingerprint == snapshot.catalog_fingerprint()) {
            uint8_t roots = 0;
            if (!storage.run([&](fs::FS &) {
                // snapshot_day puts the shared roots before the first session.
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
        for (uint32_t i = 0; confirmed && i < snapshot.count; ++i)
            confirmed = marker_valid(storage, legacy_paths, snapshot.entries[i], true,
                                     nullptr, nullptr, receipts_);
        if (confirmed) { work.finished = true; return true; }
        work.uploaded = work.present = work.attached = 0;
        copy_cstr(progress.current_day, sizeof(progress.current_day), day);
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        publish(progress, callback, context);
        work.advance(Phase::Hash);
    }
    if (work.phase == Phase::Hash) {
        const bool unfinished = state.phase != 0;
        auto hash_one = [&](size_t i) {
            if (snapshot.files.items[i].hash[0] || snapshot.files.items[i].missing) return true;
            checkpoint(progress, WorkStage::Hash, "hash", i + 1);
            if (!hash_file(storage, day, snapshot.files.items[i], operation, progress,
                           error, error_size, &day_->hash))
                return false;
            progress.checkpoint_units = UINT64_MAX;
            return true;
        };
        // Finish a retained detail prefix before new roots reuse the MD5 cursor.
        const auto *partial = snapshot.files.find(work.hash.name);
        if (partial && !hash_one(partial - snapshot.files.items)) return false;
        for (size_t i = 0; i < snapshot.files.count; ++i)
            if (!hash_one(i)) return false;
        auto &files = snapshot.files;
        files.count = std::remove_if(files.items, files.items + files.count,
            [](const DayFile &file) { return file.missing; }) - files.items;
        work.root_mask = 0;
        for (size_t i = 0; i < files.count; ++i) work.root_mask |= files.items[i].root_bit;
        work.fingerprint = manifest_fingerprint(files);
        const bool rejected = state.result == ProcessResult::Rejected;
        work.changed_submission = rejected || (state.phase == 2 && state.fingerprint != work.fingerprint);
        // A known rejection needs a new processing attempt, even if only catalog flags changed.
        if (rejected) state.phase = 1;
        if (repair || rejected) state.result = ProcessResult::None;
        // A confirmed destination can have been deleted. New sessions use
        // their own import; only an interrupted write resumes its saved target.
        if (!unfinished) {
            state.import_id = 0;
            state.phase = 1;
        }
        if (!unfinished && !save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        if (changes && !unfinished) changes->other_entries = true;
        work.advance(Phase::Existing);
    }
    auto select_team = [&] {
        if (!team_id_ && !network_request(progress, operation, [&] {
                return client_.resolve_team_id(team_id_, &operation);
            })) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        if (state.import_id && state.team_id != team_id_) {
            set_error(error, error_size, "import_team_changed");
            return false;
        }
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
        if (state.import_id) {
            if (!network_request(progress, operation, [&] {
                    return client_.get_import(state.import_id, info, &operation);
                })) {
                if (!missing_import(client_)) {
                    set_error(error, error_size, client_.last_error());
                    return false;
                }
                state.import_id = 0;
                state.phase = 1;
            } else if (info.id != state.import_id || info.team_id != state.team_id ||
                       (team_id_ && team_id_ != state.team_id)) {
                set_error(error, error_size, "import_team_changed");
                return false;
            }
        }
        if (state.import_id)
            Log::logf(CAT_EXPORT, LOG_INFO, "[SLEEPHQ] Day %s resuming import=%lu phase=%s files=%u\n",
                      day, (unsigned long)state.import_id, state.phase == 2 ? "process" : "files",
                      unsigned(snapshot.files.count));
        if (state.import_id && !repair) {
            const auto kind = sleephq_classify_import_status(info.status);
            const bool same = state.fingerprint == work.fingerprint;
            const bool timed_out = state.result == ProcessResult::TimedOut;
            const bool newer = info.processed_at[0] && strcmp(state.processed_at, info.processed_at);
            if (kind == SleepHqImportStatusKind::Failure && same && (timed_out || state.phase == 2))
                return remember_result(ProcessResult::Rejected, "import_failed");
            const bool active = kind == SleepHqImportStatusKind::Transient &&
                !status_needs_process(info.status);
            if (timed_out) {
                const bool success = kind == SleepHqImportStatusKind::Success;
                // Phase 2 was saved after verifying the entire submission.
                const bool finished = state.phase == 2 ? success && newer :
                    success || status_needs_process(info.status);
                if (kind != SleepHqImportStatusKind::Failure && !finished) {
                    // A queued or running import still owns the processing slot.
                    set_error(error, error_size, active ? "import_process_timeout" : "import_still_processing");
                    return false;
                }
                if (state.phase == 2 && success && same) work.advance(Phase::Confirm);
            } else if (active && same && state.phase == PHASE_PROCESSING && !processing_day()) {
                // Rejoin a verified submission after an interrupted pass.
                work.advance(Phase::WaitProcess);
            }
        }
        state.result = ProcessResult::None;
        work.resuming_target = state.import_id != 0;
        if (work.phase == Phase::Existing) work.advance(Phase::Probe);
    }

    if (work.phase == Phase::Probe) {
        if (!team_id_ && !select_team()) return false;
        checkpoint(progress, WorkStage::Discovery, "day_files");
        if (!work.match_files(client_, team_id_, operation, progress)) {
            set_error(error, error_size, storage.valid() ? client_.last_error() : "source_changed");
            return false;
        }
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
        for (uint32_t i = 0; complete && i < snapshot.count; ++i) {
            bool changed = false, failed = false;
            marker_valid(storage, legacy_paths, snapshot.entries[i], false, &changed, &failed, receipts_);
            if (failed) {
                set_error(error, error_size, "storage_unavailable");
                return false;
            }
            complete = !changed;
            if (changed) {
                filename = "STR.edf";
                reason = "str_revision_changed";
            }
        }
        if (complete) {
            state.team_id = team_id_;
            progress.files_seen += details;
            progress.files_skipped += details;
            work.present += details;
        } else if (!state.import_id) {
            Log::logf(CAT_EXPORT, LOG_DEBUG, "[SLEEPHQ] Day %s creating import reason=%s%s%s\n",
                      day, reason, filename ? " file=" : "", filename ? filename : "");
        }
        work.advance(complete ? Phase::Confirm : Phase::Destination);
    }
    if (work.phase == Phase::Destination) {
        checkpoint(progress, WorkStage::Destination, "destination");
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!state.import_id) {
            progress.phase = "create_import";
            if (!network_request(progress, operation, [&] { return client_.create_import(team_id_, info, &operation); })) {
                set_error(error, error_size, client_.last_error());
                return false;
            }
            state.import_id = info.id;
            state.phase = 1;
        }
        state.team_id = team_id_;
        if (changes) changes->other_entries = true;
        progress.import_id = state.import_id;
        publish(progress, callback, context);
        // Persist the destination before adding any files. A lost ACK is recovered
        // from its remote inventory, rather than from an optimistic local bit mask.
        if (!save_day(storage, paths, day, state, work.changed_submission ? "" : nullptr)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }

        if (refresh_pending_) return false;
        progress.phase = "import_status";
        // A short Retry-After can expire while an accepted POST still shows "created".
        if (state.phase == PHASE_PROCESSING && status_needs_process(info.status) &&
            !wait_for_next_import_check(progress, operation, error, error_size)) return false;
        if (!wait_for_day(nullptr)) return false;
        work.advance(Phase::Target);
    }
    if (work.phase == Phase::Target) {
        checkpoint(progress, WorkStage::Target, "target_inventory");
        if (!work.match_files(client_, team_id_, operation, progress)) {
            set_error(error, error_size, storage.valid() ? client_.last_error() : "source_changed");
            return false;
        }
        bool changed = false;
        for (size_t i = 0; i < snapshot.files.count; ++i)
            changed |= !snapshot.files.items[i].present;
        const bool recovered = state.phase == 2 && state.fingerprint == work.fingerprint &&
            sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Success &&
            info.processed_at[0] && strcmp(info.processed_at, state.processed_at) && !changed;
        if (!recovered) {
            // Reattach the desired STR last even if an older association with this
            // hash exists alongside other STR revisions in the remote import.
            if (auto *str = snapshot.files.find("STR.edf")) str->present &= str->counted;
            state.phase = 1;
            state.fingerprint = work.fingerprint;
            if (!save_day(storage, paths, day, state)) {
                set_error(error, error_size, "inflight_write");
                return false;
            }
            work.advance(Phase::Files);
        } else work.advance(Phase::Confirm);
    }
    if (work.phase == Phase::Files) {
        for (size_t &i = work.file_index; i < snapshot.files.count; ++i) {
            auto &f = snapshot.files.items[i];
            if (!operation_allows(operation, error, error_size)) return false;
            const bool counted = f.counted;
            if (!f.seen) ++progress.files_seen;
            f.seen = true;
            file_path(day, f, progress.file, sizeof(progress.file));
            checkpoint(progress, WorkStage::Files, "attach", (i + 1) * 4);
            if (f.present) {
                if (!counted) {
                    ++progress.files_skipped;
                    ++work.present;
                }
                f.counted = true;
                ++progress.checkpoint_step;
                progress.checkpoint_units = UINT64_MAX;
                continue;
            }
            char remote_path[32];
            snprintf(remote_path, sizeof(remote_path), f.root_bit ? "./" : "./DATALOG/%s/", day);
            progress.phase = "attach";
            publish(progress, callback, context);
            SleepHqUploadRequest upload{state.import_id, f.name, remote_path, f.hash, f.size};
            upload.operation = &operation;
            SleepHqUploadResult result;
            ++progress.checkpoint_step;
            progress.checkpoint_units = 0;
            // The date probe found reusable details. Probe shared roots by
            // hash, including in repair, to avoid listing years of STR files.
            // After a lost acknowledgement an unprocessed object may exist
            // outside the destination. Try its hash before repeating the body.
            const bool speculative = !f.available && (f.root_bit || work.resuming_target);
            bool attached = false;
            if (f.available || (speculative && !work.hash_rejected)) {
                if (!send_file(client_, upload, result, operation, progress, error, error_size,
                               &work.upload_unknown, speculative ? &work.hash_rejected : nullptr,
                               f.remote_match == FileMatch::Exact)) return false;
                attached = !work.hash_rejected;
            }
            if (attached) {
                ++progress.files_attached;
                ++work.attached;
            } else {
                FileReader reader(progress);
                reader.storage = &storage;
                reader.size = f.size;
                reader.detail = !f.root_bit;
                file_path(day, f, reader.path, sizeof(reader.path));
                upload.read = FileReader::read;
                upload.reset = FileReader::reset;
                upload.ctx = &reader;
                progress.phase = "upload";
                if (!send_file(client_, upload, result, operation, progress, error, error_size,
                               &work.upload_unknown, nullptr, f.remote_match == FileMatch::Exact)) return false;
                ++progress.files_uploaded;
                ++work.uploaded;
                progress.bytes_uploaded += result.bytes;
            }
            work.hash_rejected = false;
            f.available = true;
            operation.note_progress(millis());
            progress.checkpoint_units = UINT64_MAX;
            f.present = f.counted = true;
            publish(progress, callback, context);
            if (refresh_pending_) return false;
        }
        work.advance(Phase::Verify);
    }
    if (work.phase == Phase::Verify) {
        // Keep this journal in the upload phase until the prior import settles.
        if (processing_day()) return true;
        checkpoint(progress, WorkStage::Verify, "verify_inventory");
        if (!work.match_files(client_, team_id_, operation, progress)) {
            set_error(error, error_size, storage.valid() ? client_.last_error() : "source_changed");
            return false;
        }
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            if (!snapshot.files.items[i].present) {
                set_error(error, error_size, "remote_inventory_changed");
                return false;
            }
        }
        if (!verify_source(source, operation, error, error_size)) return false;
        // Capture the server's generation, not the ESP wall clock.
        if (!network_request(progress, operation, [&] { return client_.get_import(state.import_id, info, &operation); })) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        copy_cstr(state.processed_at, sizeof(state.processed_at), info.processed_at);
        state.phase = 2;
        if (!save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        work.advance(Phase::Process);
    }
    if (work.phase == Phase::RecoverProcess) {
        if (!network_request(progress, operation, [&] { return client_.get_import(state.import_id, info, &operation); })) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        const auto kind = sleephq_classify_import_status(info.status);
        if (kind == SleepHqImportStatusKind::Failure)
            return remember_result(ProcessResult::Rejected, "import_failed");
        const bool completed = kind == SleepHqImportStatusKind::Success &&
            info.processed_at[0] && strcmp(info.processed_at, state.processed_at);
        work.process_unknown = false;
        work.advance(completed ? Phase::Confirm : status_needs_process(info.status) ||
            kind == SleepHqImportStatusKind::Success
                ? Phase::Process : Phase::WaitProcess);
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
    }
    if (work.phase == Phase::WaitProcess) {
        if (overlap && !work.deferred && !work.migrating && defer_confirmation()) return true;
        if (!wait_for_day(state.processed_at)) return false;
        work.advance(Phase::Confirm);
    }
    if (!verify_source(source, operation, error, error_size)) return false;
    for (uint32_t &i = work.confirm_index; i < snapshot.count; ++i) {
        checkpoint(progress, WorkStage::Confirm, "confirm", i + 1);
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!write_marker(storage, legacy_paths, snapshot.entries[i], !state.import_id)) {
            set_error(error, error_size, "done_marker_write");
            return false;
        }
    }
    if (changes) changes->other_entries = true;
    state.phase = 0;
    state.fingerprint = work.fingerprint;
    copy_cstr(state.processed_at, sizeof(state.processed_at), state.import_id ? info.processed_at : "");
    if (!save_day(storage, paths, day, state)) {
        set_error(error, error_size, "inflight_write");
        return false;
    }
    if (work.migrating && !remove_journal(storage, legacy_paths)) {
        set_error(error, error_size, "inflight_remove");
        return false;
    }
    if (changes) changes->day_confirmed = true;
    work.deferred = false;
    Log::logf(CAT_EXPORT, LOG_INFO,
              "[SLEEPHQ] Day %s synchronized sessions=%lu import=%lu uploaded=%u attached=%u present=%u\n",
              day, (unsigned long)snapshot.count, (unsigned long)state.import_id,
              work.uploaded, work.attached, work.present);
    progress.file[0] = 0;
    progress.current_day[0] = 0;
    publish(progress, callback, context);
    day_->finished = true;
    work.advance(Phase::Done);
    return true;
}

}  // namespace SleepHqSync

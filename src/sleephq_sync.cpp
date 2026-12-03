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
};

struct StatePaths {
    char directory[48];
    char journal[80];
    char journal_part[88];
    char journal_backup[88];
};

struct FileSpec {
    char local_path[128];
    char remote_path[64];
    char name[80];
    bool required;
};

struct FileReader {
    explicit FileReader(Progress &p) : progress(p) {}
    SdStorage::Session *storage;
    SdStorage::Reader file;
    char path[128];
    uint64_t size;
    Progress &progress;
    uint64_t offset = 0;
    StorageYieldCallback checkpoint = nullptr;
    void *checkpoint_context = nullptr;

    bool open() {
        offset = 0;
        progress.checkpoint_units = 0;
        if (file) file.close();
        if (!storage) return false;
        if (!file.open(*storage, path) || file.size() != size) {
            if (file) file.close();
            return false;
        }
        return true;
    }

    static bool read(void *context, uint8_t *out, size_t length,
                     size_t &read_size) {
        FileReader *reader = static_cast<FileReader *>(context);
        read_size = 0;
        if (!reader || !reader->file || !out) return false;
        auto &progress = reader->progress;
        Log::ScopedMicros source(progress.source_us, progress.network_sd_us && progress.network_request);
        if (reader->storage->yield_requested() && reader->checkpoint) {
            reader->file.close();
            if (!reader->checkpoint(reader->checkpoint_context) ||
                !reader->file.open(*reader->storage, reader->path) ||
                reader->file.size() != reader->size || !reader->file.seek(reader->offset))
                return false;
        }
        read_size = reader->file.read(out, length);
        if (read_size == length) {
            reader->offset += read_size;
            progress.checkpoint_units = reader->offset;
        }
        return read_size == length;
    }

    static bool reset(void *context) {
        FileReader *reader = static_cast<FileReader *>(context);
        if (!reader) return false;
        auto &progress = reader->progress;
        Log::ScopedMicros source(progress.source_us, progress.network_sd_us && progress.network_request);
        return reader->open();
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
    const bool measure = progress.network_sd_us && !previous;
    const auto started = measure ? micros() : 0;
    const auto local_before = progress.source_us;
    const bool ok = request();
    if (measure) *progress.network_sd_us += uint32_t(micros() - started) - (progress.source_us - local_before);
    progress.network_request = previous;
    return ok;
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
    const int part_length = snprintf(
        paths.journal_part, sizeof(paths.journal_part), "%s.part",
        paths.journal);
    const int backup_length = snprintf(
        paths.journal_backup, sizeof(paths.journal_backup), "%s.bak",
        paths.journal);
    return directory_length > 0 &&
           static_cast<size_t>(directory_length) < sizeof(paths.directory) &&
           journal_length > 0 &&
           static_cast<size_t>(journal_length) < sizeof(paths.journal) &&
           part_length > 0 &&
           static_cast<size_t>(part_length) < sizeof(paths.journal_part) &&
           backup_length > 0 &&
           static_cast<size_t>(backup_length) < sizeof(paths.journal_backup);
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
                                Journal &journal, bool = true) {
    uint8_t data[JOURNAL_SIZE]; size_t size = 0;
    const auto result = ExportRecords::read(access, paths.journal, data, sizeof(data), size);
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
                        char *path, size_t path_size,
                        char *part = nullptr, size_t part_size = 0,
                        char *backup = nullptr, size_t backup_size = 0) {
    const int path_length = snprintf(path, path_size, "%s/%s.done",
                                     paths.directory, entry.file_prefix);
    if (path_length <= 0 || static_cast<size_t>(path_length) >= path_size)
        return false;
    if (part) {
        const int part_length = snprintf(part, part_size, "%s.part", path);
        if (part_length <= 0 ||
            static_cast<size_t>(part_length) >= part_size) return false;
    }
    if (backup) {
        const int backup_length = snprintf(backup, backup_size, "%s.bak",
                                           path);
        if (backup_length <= 0 ||
            static_cast<size_t>(backup_length) >= backup_size) return false;
    }
    return true;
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
                         bool *str_changed = nullptr, bool *read_failed = nullptr) {
    char path[80];
    if (!marker_path(paths, entry, path, sizeof(path))) return false;
    uint8_t data[MARKER_SIZE];
    size_t size = 0;
    const auto result = ExportRecords::read(storage, path, data, sizeof(data), size);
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
    char part[88];
    char backup[88];
    if (!marker_path(paths, entry, path, sizeof(path), part, sizeof(part),
                     backup, sizeof(backup))) return false;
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
        file.required = true;
        return true;
    }
    if (index == 1) {
        copy_cstr(file.local_path, sizeof(file.local_path),
                  "/Identification.crc");
        copy_cstr(file.name, sizeof(file.name), "Identification.crc");
        copy_cstr(file.remote_path, sizeof(file.remote_path), "./");
        file.required = true;
        return true;
    }
    if (index == 2) {
        copy_cstr(file.local_path, sizeof(file.local_path), "/STR.edf");
        copy_cstr(file.name, sizeof(file.name), "STR.edf");
        copy_cstr(file.remote_path, sizeof(file.remote_path), "./");
        file.required = (journal.flags & EdfCatalog::ENTRY_STR_READY) != 0;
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
    file.required = true;
    return path_length > 0 &&
           static_cast<size_t>(path_length) < sizeof(file.local_path) &&
           name_length > 0 &&
           static_cast<size_t>(name_length) < sizeof(file.name) &&
           remote_length > 0 &&
           static_cast<size_t>(remote_length) < sizeof(file.remote_path);
}

static bool delay_with_abort(BackgroundOperationControl &operation,
                             uint32_t delay_ms,
                             char *error, size_t error_size) {
    const uint32_t started = millis();
    while (static_cast<uint32_t>(millis() - started) < delay_ms) {
        if (!operation_allows(operation, error, error_size)) return false;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return true;
}

static bool status_needs_process(const char *status) {
    return !status || !status[0] || strcasecmp(status, "created") == 0 ||
           strcasecmp(status, "new") == 0 ||
           strcasecmp(status, "ready") == 0 ||
           strcasecmp(status, "uploaded") == 0 ||
           strcasecmp(status, "uploading") == 0;
}

static bool day_confirmed(SdStorage::Session &storage, const Config &config,
                          const char *day);

}  // namespace

bool configured(const Config &config) {
    return config.client_id[0] && config.client_secret[0];
}

bool check_account(const Config &config, BackgroundOperationControl &operation,
                   char *error, size_t error_size) {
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
    if (!success) set_error(error, error_size, client.last_error());
    else if (selection.id && !selection.found) {
        success = false;
        set_error(error, error_size, "device_not_in_team");
    }
    client.disconnect();
    return success;
}

bool complete(SdStorage::Session &storage, const Config &config,
              const EdfCatalog::Entry &entry) {
    StatePaths paths = {};
    return configured(config) && build_state_paths(config, paths) &&
           marker_valid(storage, paths, entry) && day_confirmed(storage, config, entry.therapy_day);
}

bool pending_files(SdStorage::Session &storage, const Config &config,
                   const EdfCatalog::Entry &entry, uint32_t &files,
                   bool &incomplete, char *error, size_t error_size) {
    files = 0;
    incomplete = false;
    StatePaths paths = {};
    if (!configured(config) || !build_state_paths(config, paths)) {
        set_error(error, error_size, "not_configured");
        return false;
    }
    if (complete(storage, config, entry)) return true;
    incomplete = true;
    Journal journal = {};
    const auto loaded = load_journal(storage, paths, journal, false);
    if (loaded == JournalLoad::Unavailable || loaded == JournalLoad::Invalid) {
        set_error(error, error_size, loaded == JournalLoad::Invalid
            ? "inflight_invalid" : "storage_unavailable");
        return false;
    }
    files = marker_valid(storage, paths, entry) ? 0 :
        marker_valid(storage, paths, entry, false) ? 3 : FILE_COUNT;
    return true;
}

Run::Run(const Config &config, StorageYieldCallback yield, void *yield_context)
    : config_(config), yield_(yield), yield_context_(yield_context) {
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
    const auto loaded = load_journal(storage, paths, legacy);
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
struct DayFile {
    char name[80] = {};
    char hash[33] = {};
    uint64_t size = 0;
    uint32_t source_epoch = 0;
    bool root = false;
    bool local = false;
    bool present = false;
    bool available = false;
    bool seen = false;
    bool counted = false;
    bool processed = false, conflict = false, machine_session = false, in_target = false;
    bool pending_source = false;
};

struct DayFiles {
    DayFile *items = nullptr;
    size_t count = 0, capacity = 0;
    ~DayFiles() { free(items); }

    DayFile *find(const char *name, const char *hash = nullptr) {
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(items[i].name, name) &&
                (!hash || !strcmp(items[i].hash, hash))) return &items[i];
        return nullptr;
    }

    bool append(const DayFile &file) {
        if (count == capacity) {
            const size_t next = capacity ? capacity * 2 : 16;
            if (next > 4096) return false;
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

struct DaySnapshot {
    EdfCatalog::Entry *entries = nullptr;
    uint32_t count = 0;
    DayFiles files;
    ~DaySnapshot() { free(entries); }

    void swap(DaySnapshot &other) {
        std::swap(entries, other.entries);
        std::swap(count, other.count);
        std::swap(files.items, other.files.items);
        std::swap(files.count, other.files.count);
        std::swap(files.capacity, other.files.capacity);
    }
};

struct DayState {
    uint32_t import_id = 0, team_id = 0, fingerprint = 0;
    uint8_t phase = 0; // 0 confirmed, 1 preparing files, 2 process submitted/unknown
    char processed_at[32] = {};
    uint8_t held_source[16] = {};
    bool held = false;
};

static bool day_paths(const Config &config, const char *day, StatePaths &paths) {
    if (!day || strlen(day) != 8 || !valid_digits(day, 8) ||
        !build_state_paths(config, paths)) return false;
    snprintf(paths.journal, sizeof(paths.journal), "%s/day_%s.bin", paths.directory, day);
    snprintf(paths.journal_part, sizeof(paths.journal_part), "%s.part", paths.journal);
    snprintf(paths.journal_backup, sizeof(paths.journal_backup), "%s.bak", paths.journal);
    return true;
}

static JournalLoad load_day(SdStorage::Session &storage, const StatePaths &paths,
                            const char *day, DayState &state, bool = true) {
    uint8_t b[80]; size_t size = 0;
    const auto loaded = ExportRecords::read(storage, paths.journal, b, sizeof(b), size);
    if (loaded == ExportRecords::State::Failed) return JournalLoad::Unavailable;
    if (loaded == ExportRecords::State::Missing) return JournalLoad::Missing;
    const bool valid = loaded == ExportRecords::State::Ready &&
        ((size == 64 && b[4] == 1) || (size == 80 && b[4] == 2)) &&
        !memcmp(b, "ABHD", 4) && b[5] <= 2 &&
        !memcmp(b + 52, day, 8) && b[51] == 0 &&
        SdStorage::get_le32(b + size - 4) == crc32_ieee(b, size - 4);
    if (valid) {
        state.phase = b[5];
        state.held = size == 80;
        if (state.held) memcpy(state.held_source, b + 60, sizeof(state.held_source));
        state.import_id = SdStorage::get_le32(b + 8);
        state.team_id = SdStorage::get_le32(b + 12);
        state.fingerprint = SdStorage::get_le32(b + 16);
        memcpy(state.processed_at, b + 20, sizeof(state.processed_at));
    }
    return valid ? JournalLoad::Valid : JournalLoad::Invalid;
}

static bool day_confirmed(SdStorage::Session &storage, const Config &config,
                          const char *day) {
    StatePaths paths;
    DayState state;
    return day_paths(config, day, paths) &&
        load_day(storage, paths, day, state, false) == JournalLoad::Valid &&
        state.phase == 0 && !state.held && state.team_id;
}

static bool save_day(SdStorage::Session &storage, const StatePaths &paths,
                      const char *day, const DayState &state) {
    uint8_t b[80] = {};
    const size_t size = state.held ? 80 : 64;
    memcpy(b, "ABHD", 4);
    b[4] = state.held ? 2 : 1;
    b[5] = state.phase;
    SdStorage::put_le32(b + 8, state.import_id);
    SdStorage::put_le32(b + 12, state.team_id);
    SdStorage::put_le32(b + 16, state.fingerprint);
    memcpy(b + 20, state.processed_at, sizeof(state.processed_at));
    memcpy(b + 52, day, 8);
    if (state.held) memcpy(b + 60, state.held_source, sizeof(state.held_source));
    SdStorage::put_le32(b + size - 4, crc32_ieee(b, size - 4));
    return ExportRecords::write(storage, paths.journal, b, size);
}

static void file_path(const char *day, const DayFile &file, char *out, size_t size) {
    if (file.root) snprintf(out, size, "/%s", file.name);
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
        snprintf(error, error_size, "local_missing:%s", path);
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
                          DaySnapshot &snapshot, char *error, size_t error_size) {
    if (!storage.run([&](fs::FS &) {
            return EdfCatalog::snapshot_day(day, snapshot.entries, snapshot.count);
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
            file.root = index < 3;
            file.local = true;
            file.source_epoch = entry.finalized_epoch;
            if (!snapshot.files.append(file)) {
                set_error(error, error_size, "day_inventory_alloc");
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

struct RemoteDay {
    const char *day;
    DayFiles files;
    bool other_day = false;
    bool has_day = false, has_identity = false;
    bool overflow = false;
    bool invalid = false;

    bool lost_membership(const SleepHqImportInfo &info) const {
        return !has_day && (info.processed_at[0] ||
            sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Success);
    }

    static bool receive(void *ctx, const SleepHqRemoteFile &remote) {
        auto &self = *static_cast<RemoteDay *>(ctx);
        const char *path = relative_remote_path(remote.path);
        const bool root = !*path;
        const bool root_file = root && (!strcmp(remote.name, "Identification.tgt") ||
            !strcmp(remote.name, "Identification.crc") || !strcmp(remote.name, "STR.edf"));
        const bool detail = strlen(path) == 17 && !strncasecmp(path, "DATALOG/", 8) &&
            valid_digits(path + 8, 8) && path[16] == '/';
        const bool selected = detail && !strncmp(path + 8, self.day, 8);
        if (!strncasecmp(path, "DATALOG/", 8) && !selected) self.other_day = true;
        if (!root_file && !selected) return true;
        if (selected) self.has_day = true;
        const bool valid = remote.name[0] && strlen(remote.name) < sizeof(DayFile::name) &&
            !strpbrk(remote.name, "/\\") && strcmp(remote.name, ".") &&
            strcmp(remote.name, "..") && remote.id &&
            aircannect::hex_text_valid(remote.content_hash, 32);
        if (!valid && (selected || root)) { self.invalid = true; return false; }
        DayFile file;
        copy_cstr(file.name, sizeof(file.name), remote.name);
        copy_cstr(file.hash, sizeof(file.hash), remote.content_hash);
        file.size = remote.size;
        file.root = root;
        file.available = valid;
        if (root && !strcmp(file.name, "Identification.tgt")) self.has_identity = true;
        if ((root || selected) && !self.files.append(file)) { self.overflow = true; return false; }
        return true;
    }
};

static bool read_remote(SleepHqClient &client, uint32_t id, RemoteDay &remote,
                         BackgroundOperationControl &operation, Progress &progress,
                         uint32_t &next_page) {
    bool more = true;
    for (uint32_t page = next_page; more; ++page) {
        size_t count = 0;
        const size_t before = remote.files.count;
        const bool had_day = remote.has_day, had_other = remote.other_day;
        const bool identity = remote.has_identity;
        struct Page {
            RemoteDay *remote; Progress *progress; uint32_t page, received;
        } cursor{&remote, &progress, page, 0};
        if (!network_request(progress, operation, [&] { return client.list_import_files(id, page,
            [](void *ctx, const SleepHqRemoteFile &file) {
                auto &cursor = *static_cast<Page *>(ctx);
                if (!RemoteDay::receive(cursor.remote, file)) return false;
                cursor.progress->checkpoint_units = (uint64_t(cursor.page) << 32) | ++cursor.received;
                return true;
            }, &cursor, count, more, &operation); })) {
            // An interrupted response may already have delivered some records.
            remote.files.count = before;
            remote.has_identity = identity;
            remote.has_day = had_day;
            remote.other_day = had_other;
            return false;
        }
        next_page = page + 1;
        progress.checkpoint_units = (uint64_t(page) << 32) | UINT32_MAX;
        operation.note_progress(millis());
    }
    return true;
}

static bool same_device(const RemoteDay &remote, DayFiles &local) {
    const DayFile *ident = local.find("Identification.tgt");
    for (size_t i = 0; i < remote.files.count; ++i) {
        const auto &file = remote.files.items[i];
        if (ident && file.root && !strcmp(file.name, ident->name) &&
            !strcmp(file.hash, ident->hash)) return true;
    }
    return false;
}

static bool merge_remote(DayFiles &desired, const DayFiles &remote,
                          char *error, size_t error_size) {
    for (size_t i = 0; i < remote.count; ++i) {
        const auto &file = remote.items[i];
        DayFile *known = desired.find(file.name);
        if (known && !strcmp(known->hash, file.hash) && known->size == file.size)
            known->available = true;
        if (file.root) continue;
        if (known && known->local) continue; // Local snapshot selects the current version.
        if (known && strcmp(known->hash, file.hash)) {
            set_error(error, error_size, "remote_file_conflict");
            return false;
        }
        if (!known && !desired.append(file)) {
            set_error(error, error_size, "day_inventory_alloc");
            return false;
        }
    }
    return true;
}

static bool missing_import(const SleepHqClient &client) {
    const char *request = client.last_request();
    const char *id = request + (strlen(request) < 20 ? strlen(request) : 20);
    return client.last_http_status() == 404 &&
        !strcmp(client.last_error(), "http_404") &&
        !strncmp(request, "GET /api/v1/imports/", 20) &&
        id[0] && valid_digits(id, strlen(id));
}

static bool wait_import(SleepHqClient &client, uint32_t id,
                         BackgroundOperationControl &operation, SleepHqImportInfo &info,
                         const char *previous, Progress &progress, ProgressCallback callback,
                         void *context, char *error, size_t error_size) {
    const uint32_t started = millis();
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
            if (strcmp(previous, info.processed_at)) {
                set_error(error, error_size, "import_failed");
                return false;
            }
        }
        if (kind == SleepHqImportStatusKind::Success &&
            (!previous || (info.processed_at[0] && strcmp(previous, info.processed_at))))
            return true;
        if (!previous && status_needs_process(info.status)) return true;
        if (millis() - started >= IMPORT_POLL_TIMEOUT_MS) {
            set_error(error, error_size, "import_process_timeout");
            return false;
        }
        if (!delay_with_abort(operation, IMPORT_POLL_INTERVAL_MS, error, error_size)) return false;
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
    // Read-only sessions may coexist, but source mutation needs this lease to end.
    if (!storage.valid()) {
        set_error(error, error_size, "source_changed");
        return false;
    }
    return operation_allows(operation, error, error_size);
}

}  // namespace

struct Run::DayWork {
    enum class Phase : uint8_t {
        Start, Existing, Probe, Processed, Machine, Sessions, Destination, Target, Files,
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
    RemoteDay remote{day};
    char serial[aircannect::AC_SLEEPHQ_SERIAL_MAX] = {};
    uint32_t machine = 0;
    aircannect::SleepHqMachineDate machine_day;
    uint8_t local_signature[16] = {};
    bool any_objects = false, machines_done = false;
    bool uncertain_session = false;
    uint32_t remote_page = 1, fingerprint = 0, confirm_index = 0;
    size_t file_index = 0;
    uint32_t uploaded_before = 0, present_before = 0, attached_before = 0;
    bool migrating = false, info_loaded = false;
    bool remote_loaded = false;
    bool upload_unknown = false, process_unknown = false;
    bool finished = false;

    void advance(Phase next) {
        phase = next;
        free(remote.files.items);
        remote.files.items = nullptr;
        remote.files.count = remote.files.capacity = 0;
        remote.other_day = remote.has_identity = remote.has_day = remote.overflow = remote.invalid = false;
        remote_page = 1;
        remote_loaded = false;
    }

    bool probe_day(SleepHqClient &client, uint32_t team, bool processed,
                   BackgroundOperationControl &operation, Progress &progress) {
        char path[20];
        snprintf(path, sizeof(path), "DATALOG/%s/", day);
        struct Page { DayWork &work; const char *path; bool processed; } page{*this, path, processed};
        bool more = true;
        while (more) {
            size_t count = 0;
            if (!network_request(progress, operation, [&] {
                return client.list_team_files(team, remote_page, 100,
                    [](void *ctx, const SleepHqRemoteFile &f) {
                        auto &page = *static_cast<Page *>(ctx);
                        if (strcasecmp(relative_remote_path(f.path), page.path)) return true;
                        auto &w = page.work;
                        w.any_objects = true;
                        auto *local = w.snapshot.files.find(f.name);
                        if (!local || local->root) return true;
                        if (!f.id || f.size == UINT64_MAX || !aircannect::hex_text_valid(f.content_hash, 32)) {
                            w.remote.invalid = true;
                            return false;
                        }
                        if (strcmp(local->hash, f.content_hash) || local->size != f.size)
                            local->conflict = true;
                        else {
                            local->available = true;
                            local->processed |= page.processed;
                            local->pending_source |= !page.processed && f.origin_import &&
                                f.origin_import != w.state.import_id;
                        }
                        return true;
                    }, &page, count, more, &operation, path, processed);
            })) return false;
            progress.checkpoint_units = uint64_t(remote_page++) << 32;
            operation.note_progress(millis());
        }
        return true;
    }

    bool read_serial(SdStorage::Session &storage, char *error, size_t error_size) {
        SdStorage::Reader reader;
        if (!reader.open(storage, "/Identification.tgt")) {
            set_error(error, error_size, "source_read_failed");
            return false;
        }
        char value[sizeof(serial)]{};
        char line[5 + sizeof(serial)];
        size_t used = 0;
        bool ambiguous = false;
        auto finish_line = [&] {
            if (used >= 5 && !memcmp(line, "#SRN ", 5)) {
                if (value[0] || used == 5 || used == sizeof(line)) ambiguous = true;
                else memcpy(value, line + 5, used - 5);
            }
            used = 0;
        };
        uint8_t block[128];
        for (uint64_t left = reader.size(); left;) {
            const size_t n = std::min<uint64_t>(left, sizeof(block));
            if (reader.read(block, n) != n) {
                set_error(error, error_size, "source_read_failed");
                return false;
            }
            for (size_t i = 0; i < n; ++i) {
                if (!block[i]) ambiguous = true;
                if (block[i] == '\n' || block[i] == '\r') finish_line();
                else if (used < sizeof(line)) line[used++] = char(block[i]);
            }
            left -= n;
        }
        finish_line();
        if (!ambiguous) copy_cstr(serial, sizeof(serial), value);
        return true;
    }

    // Only the local session's native start and its ten exact processed
    // objects together prove that the correct machine received the session.
    bool select_details(SdStorage::Session &storage, const StatePaths &paths,
                        Progress &progress, bool &read_failed) {
        bool all_processed = true;
        for (uint32_t j = 0; j < snapshot.count; ++j) {
            const char *prefix = snapshot.entries[j].file_prefix;
            unsigned processed = 0;
            bool matched = false;
            for (size_t i = 0; i < snapshot.files.count; ++i) {
                const auto &f = snapshot.files.items[i];
                if (strncmp(f.name, prefix, 15) || f.name[15] != '_') continue;
                if (f.conflict || (f.pending_source && !f.processed && !f.in_target))
                    return false;
                processed += f.processed;
                matched |= f.machine_session;
            }
            all_processed &= processed == FILE_COUNT - 3;
            if ((processed && (processed != FILE_COUNT - 3 || !matched)) ||
                (matched && !processed) || (!matched && uncertain_session)) return false;
        }
        // A later STR correction is a separate obligation. The processed file
        // list cannot prove delivery of a changed (cumulative) STR.
        for (uint32_t i = 0; all_processed && !state.import_id && i < snapshot.count; ++i) {
            bool changed = false;
            marker_valid(storage, paths, snapshot.entries[i], false, &changed, &read_failed);
            if (read_failed) return false;
            if (changed) return true;
        }
        size_t keep = 0;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            const auto &f = snapshot.files.items[i];
            if (!f.processed || f.in_target) snapshot.files.items[keep++] = f;
            else if (!f.counted) {
                ++progress.files_seen;
                ++progress.files_skipped;
            }
        }
        snapshot.files.count = keep;
        return true;
    }

    bool read_membership(SleepHqClient &client, BackgroundOperationControl &operation,
                         Progress &progress) {
        if (remote_loaded) return true;
        remote_loaded = read_remote(client, state.import_id, remote, operation, progress, remote_page);
        return remote_loaded;
    }

    bool refresh(SdStorage::Session &storage, const char *selected, bool reuse, bool continuing,
                 char *error, size_t error_size) {
        EdfCatalog::Status published;
        EdfCatalog::get_status(published);
        if (continuing && !strcmp(day, selected) && published.ready &&
            catalog_revision == EdfCatalog::revision() &&
            files_revision == SdStorage::files_revision(SdStorage::FileScope::Export)) {
            source = storage;
            return true;
        }
        DaySnapshot fresh;
        if (!snapshot_day(storage, selected, fresh, error, error_size)) return false;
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
                (file.root ? roots_changed : !same_day || old->source_epoch != file.source_epoch))
                continue;
            copy_cstr(file.hash, sizeof(file.hash), old->hash);
            file.size = old->size;
            file.available = old->available;
            file.seen = continuing && same_day && old->seen;
            file.counted = continuing && same_day && old->counted;
            keep_hash |= !strcmp(file.name, hash.name);
        }
        if (!keep_hash) hash.name[0] = 0;
        if (continuing && same_day && !external_change) {
            for (size_t i = 0; i < snapshot.files.count; ++i) {
                const auto &file = snapshot.files.items[i];
                if (!file.local && !fresh.files.append(file)) {
                    set_error(error, error_size, "day_inventory_alloc");
                    return false;
                }
            }
        }
        snapshot.swap(fresh);
        source = storage;
        copy_cstr(day, sizeof(day), selected);
        catalog_revision = catalog;
        files_revision = files;
        advance(Phase::Start);
        state = {};
        legacy = {};
        info = {};
        info_loaded = any_objects = machines_done = uncertain_session = false;
        machine = 0;
        machine_day = {};
        serial[0] = 0;
        file_index = confirm_index = 0;
        upload_unknown = process_unknown = false;
        finished = false;
        return true;
    }
};

bool Run::pause_for_yield(const SdStorage::Session &storage) {
    if (!storage.valid() || (day_ && day_->day[0] && !day_->source.valid() &&
        !checkpointed_)) return false;
    if (day_ && day_->upload_unknown) {
        day_->upload_unknown = false;
        day_->info_loaded = false;
        day_->advance(DayWork::Phase::Existing);
        day_->file_index = 0;
    }
    if (day_ && day_->process_unknown) day_->phase = DayWork::Phase::RecoverProcess;
    checkpointed_ = true;
    return true;
}

Run::~Run() {
    if (day_) {
        day_->~DayWork();
        free(day_);
    }

}

bool Run::sync_csv(SdStorage::Session &storage, const char *path, uint64_t size,
                   const char *journal, int64_t modified, uint32_t prefix,
                   BackgroundOperationControl &operation, Progress &progress,
                   ProgressCallback callback, void *context, char *error, size_t error_size) {
    const char *name = strrchr(path, '/') + 1;
    const std::string directory = "." + std::string(path, name - path);
    memcpy(progress.current_day, name - 9, 8);
    progress.current_day[8] = 0;
    copy_cstr(progress.file, sizeof(progress.file), path);
    progress.phase = "oximetry";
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
    if (!team_id_ && !request([&] { return client_.resolve_team_id(team_id_, &operation); })) return false;

    struct Saved { uint64_t bytes; int64_t modified; uint32_t prefix, team, id, reserved; };
    Saved previous{};
    size_t saved_size = 0;
    const auto saved = ExportRecords::read(storage, journal, reinterpret_cast<uint8_t *>(&previous), sizeof(previous), saved_size);
    if (saved != ExportRecords::State::Missing &&
        (saved != ExportRecords::State::Ready || saved_size != sizeof(previous))) {
        set_error(error, error_size, "oximetry_journal_read"); return false;
    }
    const bool resume = previous.id && previous.team == team_id_ && previous.bytes == size &&
                        previous.modified == modified && previous.prefix == prefix;
    aircannect::SleepHqImportInfo info{};
    if (!resume) {
        if (!request([&] { return client_.create_import(team_id_, info, &operation, true); })) return false;
        previous = {size, modified, prefix, team_id_, info.id, 0};
        if (!ExportRecords::write(storage, journal, reinterpret_cast<const uint8_t *>(&previous), sizeof(previous))) {
            set_error(error, error_size, "oximetry_journal_write"); return false;
        }
    }
    progress.import_id = previous.id;
    struct Match { const char *name, *path; uint64_t size; bool found; };
    Match match{name, directory.c_str(), size, false};
    if (resume) {
        bool more = true;
        for (uint32_t page = 1; more && !match.found; ++page) {
            size_t count = 0;
            if (!request([&] { return client_.list_import_files(previous.id, page,
                [](void *ctx, const aircannect::SleepHqRemoteFile &f) {
                    auto &m = *static_cast<Match *>(ctx);
                    m.found |= !strcmp(m.name, f.name) && !strcmp(m.path, f.path) && m.size == f.size;
                    return true;
                }, &match, count, more, &operation); })) return false;
        }
    }
    if (!match.found) {
        FileReader reader(progress);
        reader.storage = &storage;
        reader.size = size;
        struct Yield {
            Run &run;
            uint32_t revision;
        } y{*this, SdStorage::files_revision(SdStorage::FileScope::OximetryExport)};
        if (yield_) {
            reader.checkpoint_context = &y;
            reader.checkpoint = [](void *ctx) {
                auto &y = *static_cast<Yield *>(ctx);
                return y.run.yield_(y.run.yield_context_) &&
                    y.revision == SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
            };
        }
        copy_cstr(reader.path, sizeof(reader.path), path);
        if (!reader.open()) { set_error(error, error_size, "source_changed"); return false; }
        SleepHqUploadRequest upload{previous.id, name, directory.c_str(), nullptr, size, FileReader::read,
                                    FileReader::reset, &reader, &operation};
        SleepHqUploadResult result;
        if (!request([&] { return client_.upload_file(upload, result); })) return false;
        ++progress.files_uploaded;
        progress.bytes_uploaded += result.bytes;
    } else {
        ++progress.files_skipped;
    }
    if (!request([&] { return client_.get_import(previous.id, info, &operation); })) return false;
    if (match.found && sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Success)
        return true;
    char prior[sizeof(info.processed_at)]{};
    copy_cstr(prior, sizeof(prior), info.processed_at);
    if ((!match.found || status_needs_process(info.status) ||
        sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Failure) &&
        !request([&] { return client_.process_import(previous.id, &operation); })) return false;
    return wait_import(client_, previous.id, operation, info, prior, progress, callback, context,
                       error, error_size);
}

bool Run::sync_day(SdStorage::Session &storage, const char *day, bool repair,
                  BackgroundOperationControl &operation,
                  Progress &progress, ProgressCallback callback, void *context,
                  char *error, size_t error_size, BacklogChanges *changes) {
    refresh_pending_ = false;
    if (changes) *changes = {};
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
    if (!configured(config_) || !day_paths(config_, day, paths) ||
        !build_state_paths(config_, legacy_paths)) {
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
    if (!day_->refresh(storage, day, checkpointed_ || day_->finished, checkpointed_, error, error_size))
        return false;
    checkpointed_ = false;
    const SdStorage::Session &source = day_->source;
    auto &snapshot = day_->snapshot;
    auto &work = *day_;
    auto &state = work.state;
    auto &legacy = work.legacy;
    auto &info = work.info;
    using Phase = DayWork::Phase;
    if (work.phase == Phase::Start) {

        const auto loaded = load_day(storage, paths, day, state);
        const auto old = load_journal(storage, legacy_paths, legacy);
        if (loaded == JournalLoad::Invalid || old == JournalLoad::Invalid) {
            set_error(error, error_size, "inflight_invalid");
            return false;
        }
        if (loaded == JournalLoad::Unavailable || old == JournalLoad::Unavailable) {
            set_error(error, error_size, "storage_unavailable");
            return false;
        }
        work.migrating = old == JournalLoad::Valid && !strcmp(legacy.therapy_day, day);
        const bool unfinished = loaded == JournalLoad::Valid && state.phase != 0;
        bool confirmed = loaded == JournalLoad::Valid && state.phase == 0 && state.team_id && !state.held;
        for (uint32_t i = 0; confirmed && i < snapshot.count; ++i)
            confirmed = marker_valid(storage, legacy_paths, snapshot.entries[i]);
        if (confirmed && !repair && !work.migrating) { work.finished = true; return true; }
        work.uploaded_before = progress.files_uploaded;
        work.present_before = progress.files_skipped;
        work.attached_before = progress.files_attached;
        copy_cstr(progress.current_day, sizeof(progress.current_day), day);
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        publish(progress, callback, context);
        auto hash_one = [&](size_t i) {
            if (!snapshot.files.items[i].local || snapshot.files.items[i].hash[0]) return true;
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
        md5_context_t signature;
        esp_rom_md5_init(&signature);
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            const auto &f = snapshot.files.items[i];
            if (strcmp(f.name, "STR.edf"))
                esp_rom_md5_update(&signature, reinterpret_cast<const uint8_t *>(f.hash), 32);
        }
        for (uint32_t i = 0; i < snapshot.count; ++i) {
            const auto &entry = snapshot.entries[i];
            const uint32_t version[] = {entry.finalized_epoch, entry.str_digest, entry.flags};
            esp_rom_md5_update(&signature, reinterpret_cast<const uint8_t *>(version), sizeof(version));
        }
        esp_rom_md5_final(work.local_signature, &signature);
        if (!repair && state.held && !memcmp(state.held_source, work.local_signature, 16)) {
            set_error(error, error_size, "remote_membership_unverified");
            return false;
        }
        state.held = false;
        // A confirmed destination can have been deleted. New sessions use
        // their own import; only an interrupted write resumes its saved target.
        if (!unfinished) {
            state.import_id = 0;
            state.phase = 1;
        }
        if (!save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }
        if (changes) changes->other_entries = true;
        work.advance(Phase::Existing);
    }
    auto hold_date = [&]() {
        state.held = true;
        memcpy(state.held_source, work.local_signature, sizeof(state.held_source));
        const bool saved = save_day(storage, paths, day, state);
        if (saved && changes) changes->other_entries = true;
        set_error(error, error_size, saved ? "remote_membership_unverified" : "inflight_write");
        return false;
    };
    if (work.phase == Phase::Existing) {
        checkpoint(progress, WorkStage::ExistingImport, "existing_import");
        if (!team_id_ && !network_request(progress, operation, [&] { return client_.resolve_team_id(team_id_, &operation); })) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        if (state.import_id && state.team_id != team_id_) {
            set_error(error, error_size, "import_team_changed");
            return false;
        }
        if (!state.import_id && work.migrating && legacy.team_id == team_id_) {
            state.import_id = legacy.import_id;
            state.phase = 1;
        }
        if (state.import_id) {
            if (!work.info_loaded && !network_request(progress, operation, [&] {
                    return client_.get_import(state.import_id, info, &operation);
                })) {
                if (!missing_import(client_)) {
                    set_error(error, error_size, client_.last_error());
                    return false;
                }

                state.import_id = 0;
                state.phase = 1;
            } else {
                work.info_loaded = true;
                if (info.id != state.import_id || info.team_id != team_id_) {
                    set_error(error, error_size, "import_team_changed");
                    return false;
                }
                const bool processed = sleephq_classify_import_status(info.status) == SleepHqImportStatusKind::Success;
                if (state.phase != 2 && processed) {
                    state.import_id = 0;
                    work.info_loaded = false;
                } else {
                    auto &remote = work.remote;
                    if (!work.read_membership(client_, operation, progress)) {
                        if (remote.invalid) return hold_date();
                        set_error(error, error_size, client_.last_error());
                        return false;
                    }
                    if (remote.other_day || (remote.has_identity && !same_device(remote, snapshot.files)))
                        return hold_date();
                    if (remote.lost_membership(info)) {
                        state.import_id = 0;
                        work.info_loaded = false;
                    } else {
                        for (size_t i = 0; i < snapshot.files.count; ++i) {
                            auto &f = snapshot.files.items[i];
                            f.in_target = remote.files.find(f.name, f.hash) != nullptr;
                        }
                    }
                }
            }
        }
        work.advance(Phase::Probe);
    }

    if (work.phase == Phase::Probe || work.phase == Phase::Processed) {
        checkpoint(progress, WorkStage::Discovery, "day_files");
        for (;;) {
            const bool processed = work.phase == Phase::Processed;
            if (!work.probe_day(client_, team_id_, processed, operation, progress)) {
                if (work.remote.invalid) return hold_date();
                set_error(error, error_size, client_.last_error());
                return false;
            }
            if (processed || !work.any_objects) break;
            work.advance(Phase::Processed);
        }
        // Even if all original file objects were purged, a processed machine
        // session at the same native start precludes silently uploading it again.
        work.advance(Phase::Machine);
    }
    if (work.phase == Phase::Machine) {
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!work.serial[0] && !work.read_serial(storage, error, error_size)) return false;
        if (!work.serial[0]) return hold_date();
        bool more = !work.machines_done;
        while (more) {
            size_t count = 0;
            if (!network_request(progress, operation, [&] {
                return client_.list_team_machines(team_id_, work.remote_page, 8,
                    [](void *ctx, const aircannect::SleepHqMachine &m) {
                        auto &w = *static_cast<DayWork *>(ctx);
                        if (!strcmp(m.serial_number, w.serial)) {
                            if (w.machine && w.machine != m.id) w.uncertain_session = true;
                            w.machine = m.id;
                        }
                        return true;
                    }, &work, count, more, &operation);
            })) { set_error(error, error_size, client_.last_error()); return false; }
            ++work.remote_page;
        }
        work.machines_done = true;
        if (work.uncertain_session) return hold_date();
        if (work.machine) {
            char iso[11];
            snprintf(iso, sizeof(iso), "%.4s-%.2s-%.2s", day, day + 4, day + 6);
            if (!network_request(progress, operation, [&] {
                return client_.get_machine_date(work.machine, iso, work.machine_day, &operation);
            })) {
                if (!strcmp(client_.last_error(), "machine_date_missing") ||
                    !strcmp(client_.last_error(), "machine_date_incomplete")) return hold_date();
                set_error(error, error_size, client_.last_error());
                return false;
            }
            if (work.machine_day.id && (work.machine_day.machine_id != work.machine ||
                                       strcmp(work.machine_day.date, iso)))
                return hold_date();
        }
        work.advance(Phase::Sessions);
    }
    if (work.phase == Phase::Sessions) {
        bool more = work.machine_day.id;
        while (more) {
            size_t count = 0;
            if (!network_request(progress, operation, [&] {
                return client_.list_sessions(work.machine_day.id, work.remote_page,
                    [](void *ctx, const aircannect::SleepHqSession &row) {
                        auto &w = *static_cast<DayWork *>(ctx);
                        if (row.machine != w.machine || row.date != w.machine_day.id) {
                            w.uncertain_session = true; return true;
                        }
                        time_t start = row.native_start;
                        tm civil{};
                        char name[32];
                        if (!start || !gmtime_r(&start, &civil) ||
                            !strftime(name, sizeof(name), "%Y%m%d_%H%M%S_BRP.edf", &civil)) {
                            w.uncertain_session |= row.active;
                            return true;
                        }
                        if (auto *file = w.snapshot.files.find(name)) {
                            if (row.active) file->machine_session = true;
                            else file->conflict = true;
                        }
                        return true;
                    }, &work, count, more, &operation);
            })) {
                if (!strcmp(client_.last_error(), "session_list_invalid")) return hold_date();
                set_error(error, error_size, client_.last_error());
                return false;
            }
            ++work.remote_page;
        }
        bool read_failed = false;
        if (work.uncertain_session || !work.select_details(storage, legacy_paths, progress, read_failed)) {
            if (!read_failed) return hold_date();
            set_error(error, error_size, "storage_unavailable");
            return false;
        }
        if (!state.import_id && snapshot.files.count == 3) {
            state.team_id = team_id_;
            work.advance(Phase::Confirm);
        } else work.advance(Phase::Destination);
    }
    if (work.phase == Phase::Destination) {
        checkpoint(progress, WorkStage::Destination, "destination");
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
        if (!save_day(storage, paths, day, state)) {
            set_error(error, error_size, "inflight_write");
            return false;
        }

        progress.phase = "import_status";
        if (!wait_import(client_, state.import_id, operation, info, nullptr,
                         progress, callback, context, error, error_size)) return false;
        work.advance(Phase::Target);
    }
    if (work.phase == Phase::Target) {
        auto &target = work.remote;
        checkpoint(progress, WorkStage::Target, "target_inventory");
        if (!work.read_membership(client_, operation, progress)) {
            if (target.invalid) return hold_date();
            set_error(error, error_size, client_.last_error());
            return false;
        }
        if (target.lost_membership(info) || target.other_day ||
            (target.has_identity && !same_device(target, snapshot.files))) return hold_date();
        if (!merge_remote(snapshot.files, target.files, error, error_size)) {
            if (error && !strcmp(error, "remote_file_conflict")) return hold_date();
            return false;
        }
        bool changed = false;
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            auto &f = snapshot.files.items[i];
            const auto *remote = target.files.find(f.name, f.hash);
            f.present = remote && remote->size == f.size && remote->root == f.root;
            f.available |= f.present;
            changed |= !f.present;
        }
        work.fingerprint = manifest_fingerprint(snapshot.files);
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
                if (!counted) ++progress.files_skipped;
                f.counted = true;
                ++progress.checkpoint_step;
                progress.checkpoint_units = UINT64_MAX;
                continue;
            }
            char remote_path[32];
            snprintf(remote_path, sizeof(remote_path), f.root ? "./" : "./DATALOG/%s/", day);
            progress.phase = "attach";
            publish(progress, callback, context);
            aircannect::SleepHqAttachRequest attach;
            attach.import_id = state.import_id;
            attach.name = f.name;
            attach.path = remote_path;
            attach.content_hash = f.hash;
            SleepHqUploadResult result;
            ++progress.checkpoint_step;
            progress.checkpoint_units = 0;
            // The date probe found reusable details. Probe shared roots by
            // hash, including in repair, to avoid listing years of STR files.
            const bool try_root = f.root && !f.available;
            bool attached = false;
            if (f.available || try_root) {
                attached = network_request(progress, operation, [&] {
                    return client_.attach_file(attach, result, &operation);
                }, &work.upload_unknown);
                if (!attached) {
                    const char *reason = client_.last_error();
                    // Only a completed rejection of a speculative attachment
                    // permits sending the bytes. A lost response is ambiguous.
                    if (!try_root || (strcmp(reason, "http_400") && strcmp(reason, "http_406") &&
                                     strcmp(reason, "http_422"))) {
                        set_error(error, error_size, reason);
                        return false;
                    }
                }
                work.upload_unknown = false;
            }
            if (attached) ++progress.files_attached;
            else {
                struct YieldContext {
                    Run *run; SdStorage::Session *storage;
                    SdStorage::Session token;
                    bool root;
                } yielding{this, &storage, storage, f.root};
                FileReader reader(progress);
                reader.storage = &storage;
                reader.size = f.size;
                if (yield_) {
                    reader.checkpoint_context = &yielding;
                    reader.checkpoint = [](void *context) {
                        auto &checkpoint = *static_cast<YieldContext *>(context);
                        auto &run = *checkpoint.run;
                        auto &work = *run.day_;
                        if (!checkpoint.token.valid()) return false;
                        run.checkpointed_ = true;
                        if (!run.yield_(run.yield_context_)) return false;
                        checkpoint.token = *checkpoint.storage;
                        EdfCatalog::Status catalog;
                        EdfCatalog::get_status(catalog);
                        if (catalog.ready && work.catalog_revision == EdfCatalog::revision() &&
                            work.files_revision == SdStorage::files_revision(SdStorage::FileScope::Export)) {
                            work.source = *checkpoint.storage;
                            run.checkpointed_ = false;
                            return true;
                        }
                        run.refresh_pending_ = true;
                        // STR can change without changing a finalized detail.
                        // Finish that HTTP body, then refresh roots before any
                        // verification or processing of the day's manifest.
                        if (catalog.ready && !checkpoint.root &&
                            work.files_revision == SdStorage::files_revision(SdStorage::FileScope::Export)) return true;
                        return false;
                    };
                }
                file_path(day, f, reader.path, sizeof(reader.path));
                if (!reader.open()) { set_error(error, error_size, "source_changed"); return false; }
                SleepHqUploadRequest upload;
                upload.import_id = state.import_id;
                upload.name = f.name;
                upload.path = remote_path;
                upload.content_hash = f.hash;
                upload.size = f.size;
                upload.read = FileReader::read;
                upload.reset = FileReader::reset;
                upload.ctx = &reader;
                upload.operation = &operation;
                progress.phase = "upload";
                const bool ok = network_request(progress, operation,
                    [&] { return client_.upload_file(upload, result); }, &work.upload_unknown);
                reader.file.close();
                if (!ok) { set_error(error, error_size, client_.last_error()); return false; }
                work.upload_unknown = false;
                ++progress.files_uploaded;
                progress.bytes_uploaded += result.bytes;
            }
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
        auto &target = work.remote;
        checkpoint(progress, WorkStage::Verify, "verify_inventory");
        if (!work.read_membership(client_, operation, progress)) {
            if (target.invalid) return hold_date();
            set_error(error, error_size, client_.last_error());
            return false;
        }
        if (target.other_day) return hold_date();
        for (size_t i = 0; i < snapshot.files.count; ++i) {
            const auto &file = snapshot.files.items[i];
            const auto *remote = target.files.find(file.name, file.hash);
            if (!remote || remote->size != file.size ||
                remote->root != file.root) {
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
        const bool completed = kind == SleepHqImportStatusKind::Success &&
            info.processed_at[0] && strcmp(info.processed_at, state.processed_at);
        work.process_unknown = false;
        work.advance(completed ? Phase::Confirm : status_needs_process(info.status) ||
            kind == SleepHqImportStatusKind::Success || kind == SleepHqImportStatusKind::Failure
                ? Phase::Process : Phase::WaitProcess);
    }
    if (work.phase == Phase::Process) {
        checkpoint(progress, WorkStage::Process, "process_import");
        if (!verify_source(source, operation, error, error_size)) return false;
        if (!network_request(progress, operation,
            [&] { return client_.process_import(state.import_id, &operation); }, &work.process_unknown)) {
            set_error(error, error_size, client_.last_error());
            return false;
        }
        work.process_unknown = false;
        work.advance(Phase::WaitProcess);
    }
    if (work.phase == Phase::WaitProcess) {
        if (!wait_import(client_, state.import_id, operation, info, state.processed_at,
                         progress, callback, context, error, error_size)) return false;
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
    Log::logf(CAT_EXPORT, LOG_INFO,
              "[SLEEPHQ] Day %s synchronized sessions=%lu import=%lu uploaded=%u attached=%u present=%u\n",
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

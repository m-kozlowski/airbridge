#include "edf_catalog.h"
#include "task_coordination.h"

#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include <Arduino.h>
#include <FS.h>
#include <algorithm>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdio.h>
#include <string.h>

#include "crc.h"
#include "edf_clock_stamp.h"
#include "edf_session_name.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "storage_bank_file.h"
#include "storage_month.h"

namespace EdfCatalog {
namespace Metadata {
void catalog_reloaded(uint32_t count, uint32_t generation, bool (*read)(uint32_t, Entry &));
void catalog_committed(uint32_t index, const Entry &entry, uint32_t count, uint32_t generation);
}
namespace {

constexpr const char *CATALOG_DIR = "/airbridge";
constexpr const char *CATALOG_PATH = "/airbridge/catalog.bin";
constexpr const char *CATALOG_PART = "/airbridge/catalog.bin.part";
constexpr const char *CATALOG_BACKUP = "/airbridge/catalog.bin.bak";
constexpr uint16_t CATALOG_VERSION = 2;
constexpr uint16_t HEADER_SIZE = 24;
constexpr uint16_t V1_ENTRY_SIZE = 32;
constexpr uint16_t ENTRY_SIZE = V1_ENTRY_SIZE + EdfClockStamp::SIZE;
constexpr uint32_t MAX_ENTRIES = 4096;
constexpr size_t PrefixOffset = 8;
static_assert(MAX_ENTRIES <= UINT16_MAX);

struct Header {
    uint32_t count;
    uint32_t generation;
    uint32_t entries_crc;
    uint16_t stride = ENTRY_SIZE;
};

static Status status = {true};
static uint32_t status_revision = 0;
static portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t changed_indexes[32] = {};
static uint32_t change_count = 0;
static SemaphoreHandle_t mutex = nullptr;
static fs::FS *storage = nullptr;
// Keep the on-card representation; v1 expands only on the next commit.
static uint8_t *entries = nullptr;
static uint16_t entry_stride = ENTRY_SIZE;
static uint32_t validated_files_revision = 0;
static bool initialized = false;

static void set_error(const char *message) {
    portENTER_CRITICAL(&status_mux);
    status.ready = false;
    strncpy(status.error, message ? message : "catalog error",
            sizeof(status.error) - 1);
    status.error[sizeof(status.error) - 1] = 0;
    __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    TaskCoordination::changed();
    Log::logf(CAT_EDF, LOG_ERROR, "catalog: %s\n",
              message ? message : "catalog error");
}

static bool valid_entry(const Entry &entry) {
    return EdfSessionName::valid(entry.therapy_day, entry.file_prefix);
}

static void encode_header(const Header &header, uint8_t *out) {
    memcpy(out, "ABEC", 4);
    SdStorage::put_le16(out + 4, CATALOG_VERSION);
    SdStorage::put_le16(out + 6, HEADER_SIZE);
    SdStorage::put_le16(out + 8, ENTRY_SIZE);
    SdStorage::put_le16(out + 10, 0);
    SdStorage::put_le32(out + 12, header.count);
    SdStorage::put_le32(out + 16, header.generation);
    SdStorage::put_le32(out + HEADER_SIZE - 4, header.entries_crc);
}

static bool decode_header(const uint8_t *data, Header &header) {
    const uint16_t version = SdStorage::get_le16(data + 4);
    header.stride = SdStorage::get_le16(data + 8);
    if (memcmp(data, "ABEC", 4) != 0 || SdStorage::get_le16(data + 6) != HEADER_SIZE ||
        !((version == 1 && header.stride == V1_ENTRY_SIZE) ||
          (version == CATALOG_VERSION && header.stride == ENTRY_SIZE))) {
        return false;
    }
    header.count = SdStorage::get_le32(data + 12);
    header.generation = SdStorage::get_le32(data + 16);
    header.entries_crc = SdStorage::get_le32(data + HEADER_SIZE - 4);
    return header.count <= MAX_ENTRIES;
}

static void encode_entry(const Entry &entry, uint8_t *out) {
    memset(out, 0, ENTRY_SIZE);
    memcpy(out, entry.therapy_day, 8);
    memcpy(out + 8, entry.file_prefix, 15);
    out[23] = entry.flags;
    SdStorage::put_le32(out + 24, entry.finalized_epoch);
    SdStorage::put_le32(out + 28, entry.str_digest);
    EdfClockStamp::encode(entry.esp_start, out + V1_ENTRY_SIZE);
}

static bool decode_entry(const uint8_t *data, uint16_t stride, Entry &entry) {
    memset(&entry, 0, sizeof(entry));
    memcpy(entry.therapy_day, data, 8);
    memcpy(entry.file_prefix, data + PrefixOffset, 15);
    entry.flags = data[23];
    entry.finalized_epoch = SdStorage::get_le32(data + 24);
    entry.str_digest = SdStorage::get_le32(data + 28);
    return valid_entry(entry) && (stride == V1_ENTRY_SIZE ||
        EdfClockStamp::decode(data + V1_ENTRY_SIZE, entry.esp_start));
}

// The caller holds the catalog mutex; this accessor never loads or touches SD.
static bool metadata_entry(uint32_t index, Entry &entry) {
    if (index >= status.entries ||
        !decode_entry(entries + size_t(index) * entry_stride, entry_stride, entry)) return false;
    entry.ordinal = index;
    return true;
}

static bool read_header(fs::File &file, Header &header) {
    uint8_t bytes[HEADER_SIZE];
    if (!file || file.size() < HEADER_SIZE ||
        file.read(bytes, sizeof(bytes)) != sizeof(bytes) ||
        !decode_header(bytes, header) ||
        file.size() != HEADER_SIZE + header.count * header.stride) {
        return false;
    }

    return true;
}

static bool read_valid_entries(fs::File &file, const Header &header, uint8_t *destination = nullptr) {
    const size_t length = size_t(header.count) * header.stride;
    const size_t block_size = std::min(length,
        SdStorage::READ_CHUNK_BYTES / header.stride * header.stride);
    auto *scratch = !destination && block_size ? static_cast<uint8_t *>(
        aircannect::Memory::alloc_large(block_size)) : nullptr;
    if (!destination && block_size && !scratch) return false;
    uint32_t crc = crc32_ieee_initial();
    bool valid = true;
    for (size_t at = 0; valid && at < length; at += block_size) {
        const size_t count = std::min(block_size, length - at);
        uint8_t *block = destination ? destination + at : scratch;
        valid = file.read(block, count) == count;
        if (!valid) break;
        crc = crc32_ieee_update(crc, block, count);
        for (size_t i = 0; valid && i < count; i += header.stride) {
            Entry decoded;
            valid = decode_entry(block + i, header.stride, decoded);
        }
    }
    aircannect::Memory::free(scratch);
    return valid && crc32_ieee_finish(crc) == header.entries_crc;
}

static bool read_valid_header(fs::File &file, Header &header) {
    return read_header(file, header) && read_valid_entries(file, header);
}

// Called only under the catalog mutex and the caller's SD ownership.
static bool load_legacy_catalog(const char *path) {
    const uint32_t revision = SdStorage::files_revision(SdStorage::FileScope::Catalog);
    if (status.ready && validated_files_revision == revision) return true;
    storage = SdStorage::filesystem();
    if (!storage) return false;
    fs::File file = storage->open(path, FILE_READ);
    Header header;
    if (!read_header(file, header)) {
        set_error("validation failed");
        return false;
    }
    const size_t bytes = size_t(header.count) * header.stride;
    auto *loaded = bytes ? static_cast<uint8_t *>(
        aircannect::Memory::alloc_large(bytes, header.count <= 128)) : nullptr;
    if (bytes && !loaded) {
        set_error("catalog allocation failed");
        return false;
    }
    if (!read_valid_entries(file, header, loaded) ||
        revision != SdStorage::files_revision(SdStorage::FileScope::Catalog)) {
        aircannect::Memory::free(loaded);
        set_error("validation failed");
        return false;
    }
    aircannect::Memory::free(entries);
    entries = loaded;
    entry_stride = header.stride;
    portENTER_CRITICAL(&status_mux);
    status.ready = false;
    initialized = true;
    validated_files_revision = revision;
    change_count = 0;
    status.entries = header.count;
    status.generation = header.generation;
    status.error[0] = 0;
    portEXIT_CRITICAL(&status_mux);
    return true;
}

using Months = StorageMonths::Table<ENTRY_SIZE + 8, 16, StorageBanks::FileIo, SdStorage::FileScope::Catalog>;
constexpr const char *MONTHS_ROOT = "/airbridge/catalog";
constexpr const char *IMPORT_PREFIX = "/airbridge/catalog/import";

using MonthWork = StorageMonths::Owned<Months>;

// A deletion can touch two different months. Keep the two identities and
// their old positions in the manifest until both bank updates are durable.
constexpr size_t RETIRE_INTENT = 44, RETIRE_COMPLETE = 12;
static bool complete_manifest(Months::Work &work, uint32_t count, uint32_t generation,
                              bool retirement = false) {
    uint8_t proof[RETIRE_COMPLETE];
    SdStorage::put_le32(proof, count);
    SdStorage::put_le32(proof + 4, generation);
    memcpy(proof + 8, "DEL1", 4);
    return Months::put(*storage, IMPORT_PREFIX, "complete", proof,
                       retirement ? RETIRE_COMPLETE : 8, true, work);
}

static bool finish_retirement(Months::Work &work, const uint8_t *intent) {
    const uint32_t count = SdStorage::get_le32(intent), gen = SdStorage::get_le32(intent + 4);
    const uint32_t ordinal = SdStorage::get_le32(intent + 8);
    const char *victim = reinterpret_cast<const char *>(intent + 12);
    const char *tail = victim + 16;
    if (!count || count > MAX_ENTRIES || ordinal >= count || !gen || gen == UINT32_MAX ||
        victim[15] || tail[15] || !EdfSessionName::prefix(victim) || !EdfSessionName::prefix(tail) ||
        (ordinal == count - 1) != !strcmp(victim, tail)) return false;
    char path[160], tail_path[160];
    if (!Months::path(MONTHS_ROOT, victim, path) || !Months::path(MONTHS_ROOT, tail, tail_path))
        return false;
    Months::Row removed{}, moved{};
    auto load = [&](const char *where, const char *key, Months::Row &row) {
        const auto result = Months::get(*storage, where, key, work, row);
        Entry entry;
        if (result == StorageMonths::State::Ready && (!row.present || row.size != ENTRY_SIZE + 8 ||
            !decode_entry(row.data, ENTRY_SIZE, entry) || strcmp(entry.file_prefix, key)))
            return StorageMonths::State::Invalid;
        return result;
    };
    const auto found = load(path, victim, removed);
    if (found != StorageMonths::State::Missing && (found != StorageMonths::State::Ready ||
        SdStorage::get_le32(removed.data + ENTRY_SIZE) != ordinal ||
        SdStorage::get_le32(removed.data + ENTRY_SIZE + 4) > gen)) return false;
    const bool relocate = ordinal != count - 1;
    bool already_moved = false;
    if (relocate) {
        if (load(tail_path, tail, moved) != StorageMonths::State::Ready) return false;
        const auto at = SdStorage::get_le32(moved.data + ENTRY_SIZE);
        const auto version = SdStorage::get_le32(moved.data + ENTRY_SIZE + 4);
        already_moved = at == ordinal && version == gen + 1;
        if (!already_moved && (at != count - 1 || version > gen)) return false;
        SdStorage::put_le32(moved.data + ENTRY_SIZE, ordinal);
        SdStorage::put_le32(moved.data + ENTRY_SIZE + 4, gen + 1);
    }
    const bool together = relocate && !strcmp(path, tail_path);
    struct Keys { const char *victim, *tail; } keys{victim, together ? tail : nullptr};
    if (found == StorageMonths::State::Ready && !Months::rewrite(*storage, path, work,
        [](const Months::Row &row, void *ctx) {
            const auto &k = *static_cast<Keys *>(ctx);
            return strcmp(k.victim, row.key) && (!k.tail || strcmp(k.tail, row.key));
        }, &keys, together ? &moved : nullptr)) return false;
    if (relocate && !already_moved && (!together || found == StorageMonths::State::Missing) &&
        !Months::put(*storage, tail_path, tail, moved.data, moved.size, true, work)) return false;
    return complete_manifest(work, count - 1, gen + 1, true);
}

static void sort_ordinals(uint16_t *rows, uint32_t count, size_t offset, size_t width) {
    std::sort(rows, rows + count, [=](uint16_t a, uint16_t b) {
        const int cmp = memcmp(entries + size_t(a) * entry_stride + offset,
                               entries + size_t(b) * entry_stride + offset, width);
        return cmp ? cmp < 0 : a < b;
    });
}

static bool import_catalog(Months::Work &work, uint32_t &import_generation, uint32_t &import_count, bool &retired, bool recover) {
    Months::Row marker;
    const auto found = Months::get(*storage, IMPORT_PREFIX, "complete", work, marker);
    if (found == StorageMonths::State::Ready) {
        import_count = SdStorage::get_le32(marker.data);
        import_generation = SdStorage::get_le32(marker.data + 4);
        if (marker.present && marker.size == RETIRE_INTENT) {
            if (!recover || !finish_retirement(work, marker.data)) return false;
            --import_count;
            ++import_generation;
            retired = true;
            return true;
        }
        retired = marker.size == RETIRE_COMPLETE && !memcmp(marker.data + 8, "DEL1", 4);
        return marker.present && (retired || marker.size == 8) && import_generation &&
            SdStorage::get_le32(marker.data) <= MAX_ENTRIES;
    }
    if (found != StorageMonths::State::Missing) return false;
    errno = 0;
    const char *legacy = CATALOG_PATH;
    bool exists = storage->exists(legacy);
    if (!exists && (!errno || errno == ENOENT)) {
        errno = 0; legacy = CATALOG_BACKUP; exists = storage->exists(legacy);
    }
    if (!exists && errno && errno != ENOENT) return false;
    if (exists) {
        if (!load_legacy_catalog(legacy)) return false;
    } else {
        if (initialized) return false;
        status.entries = 0; status.generation = 1;
    }
    const uint32_t count = status.entries, generation = status.generation;
    import_generation = generation; import_count = count;
    // Sort only row indexes: public catalog indexes and legacy bytes stay put.
    // The scratch is bounded by MAX_ENTRIES and released before loading banks.
    struct Order {
        uint16_t *rows;
        ~Order() { aircannect::Memory::free(rows); }
    } order{count ? static_cast<uint16_t *>(aircannect::Memory::alloc_large(
        size_t(count) * sizeof(uint16_t), count <= 128)) : nullptr};
    if (count && !order.rows) return false;
    for (uint32_t i = 0; i < count; ++i) order.rows[i] = i;
    if (count) sort_ordinals(order.rows, count, PrefixOffset, 6);
    struct MonthImport {
        const uint16_t *rows;
        char date[7]{};
        uint32_t generation, count = 0, seen = 0;
    } month{nullptr, {}, generation};
    for (uint32_t i = 0; i < count;) {
        month.rows = order.rows + i;
        memcpy(month.date, entries + size_t(order.rows[i]) * entry_stride + 8, 6);
        month.count = month.seen = 0;
        do { ++i; ++month.count; }
        while (i < count && !memcmp(entries + size_t(order.rows[i]) * entry_stride + 8, month.date, 6));
        char prefix[160];
        if (!Months::path(MONTHS_ROOT, month.date, prefix)) return false;
        const auto verified = Months::scan(*storage, prefix, work, [](const Months::Row &row, void *context) {
            auto &m = *static_cast<MonthImport *>(context);
            if (!row.present || row.size != ENTRY_SIZE + 8 || memcmp(row.key, m.date, 6)) return false;
            const uint32_t index = SdStorage::get_le32(row.data + ENTRY_SIZE);
            Entry original;
            if (!metadata_entry(index, original)) return false;
            uint8_t expected[ENTRY_SIZE]; encode_entry(original, expected);
            if (strcmp(row.key, original.file_prefix) || memcmp(row.data, expected, ENTRY_SIZE) ||
                SdStorage::get_le32(row.data + ENTRY_SIZE + 4) != m.generation) return false;
            ++m.seen; return true;
        }, &month);
        if (verified == StorageMonths::State::Failed || verified == StorageMonths::State::Invalid) return false;
        if (verified == StorageMonths::State::Ready && month.seen == month.count) continue;
        if (!Months::directory(*storage, prefix) || !Months::rewrite(*storage, prefix, work,
            [](const Months::Row &, void *) { return false; }, &month, nullptr,
            [](uint32_t ordinal, Months::Row &row, void *context) {
                const auto &m = *static_cast<MonthImport *>(context);
                if (ordinal >= m.count) return false;
                const uint32_t index = m.rows[ordinal];
                Entry entry;
                if (!metadata_entry(index, entry)) return false;
                row = {}; strcpy(row.key, entry.file_prefix); row.present = true; row.size = ENTRY_SIZE + 8;
                encode_entry(entry, row.data);
                SdStorage::put_le32(row.data + ENTRY_SIZE, index);
                SdStorage::put_le32(row.data + ENTRY_SIZE + 4, m.generation);
                return true;
            }, month.count)) return false;
    }
    return complete_manifest(work, count, generation);
}

static bool load_catalog(bool recover = false) {
    const uint32_t revision = SdStorage::files_revision(SdStorage::FileScope::Catalog);
    if (status.ready && validated_files_revision == revision) return true;
    storage = SdStorage::filesystem();
    if (!storage) return false;
    MonthWork owned;
    if (!owned.value) { set_error("catalog allocation failed"); return false; }
    auto &work = *owned.value;
    uint32_t import_generation = 0, import_count = 0;
    bool retired = false;
    if (!import_catalog(work, import_generation, import_count, retired, recover)) { set_error("catalog import failed"); return false; }
    struct Scan {
        uint32_t count = 0, generation = 1, seen = 0, capacity = 0;
        uint8_t *bytes = nullptr;
    } scan;
    scan.generation = 1;
    auto visit = [](const Months::Row &row, void *context) {
        auto &s = *static_cast<Scan *>(context);
        Entry entry;
        if (!row.present || row.size != ENTRY_SIZE + 8 ||
            !decode_entry(row.data, ENTRY_SIZE, entry) || strcmp(row.key, entry.file_prefix)) return false;
        const uint32_t index = SdStorage::get_le32(row.data + ENTRY_SIZE);
        const uint32_t generation = SdStorage::get_le32(row.data + ENTRY_SIZE + 4);
        if (index >= MAX_ENTRIES || !generation) return false;
        if (index >= s.capacity) {
            const uint32_t capacity = std::min<uint32_t>(MAX_ENTRIES,
                std::max<uint32_t>(index + 1, std::max<uint32_t>(128, s.capacity * 2)));
            auto *grown = static_cast<uint8_t *>(aircannect::Memory::realloc_large(
                s.bytes, size_t(capacity) * ENTRY_SIZE, capacity <= 128));
            if (!grown) return false;
            memset(grown + size_t(s.capacity) * ENTRY_SIZE, 0,
                   size_t(capacity - s.capacity) * ENTRY_SIZE);
            s.bytes = grown; s.capacity = capacity;
        }
        if (s.bytes[size_t(index) * ENTRY_SIZE]) return false;
        memcpy(s.bytes + size_t(index) * ENTRY_SIZE, row.data, ENTRY_SIZE);
        s.count = std::max(s.count, index + 1);
        s.generation = std::max(s.generation, generation);
        ++s.seen;
        return true;
    };
    if (!Months::each(*storage, MONTHS_ROOT, work, visit, &scan) || scan.seen != scan.count ||
        scan.count < import_count || (scan.count && scan.generation < import_generation &&
        !(retired && scan.count == import_count)) ||
        revision != SdStorage::files_revision(SdStorage::FileScope::Catalog)) {
        aircannect::Memory::free(scan.bytes);
        set_error("catalog validation failed"); return false;
    }
    if (scan.count && scan.capacity != scan.count) {
        auto *trimmed = static_cast<uint8_t *>(aircannect::Memory::realloc_large(
            scan.bytes, size_t(scan.count) * ENTRY_SIZE, scan.count <= 128));
        if (!trimmed) {
            aircannect::Memory::free(scan.bytes);
            set_error("catalog allocation failed"); return false;
        }
        scan.bytes = trimmed;
    }
    scan.generation = std::max(scan.generation, import_generation);
    aircannect::Memory::free(entries);
    entries = scan.bytes; entry_stride = ENTRY_SIZE;
    initialized = true; validated_files_revision = revision; change_count = 0;
    portENTER_CRITICAL(&status_mux);
    status.ready = false; status.entries = scan.count; status.generation = scan.generation;
    status.error[0] = 0;
    portEXIT_CRITICAL(&status_mux);
    Metadata::catalog_reloaded(status.entries, status.generation, metadata_entry);
    portENTER_CRITICAL(&status_mux);
    status.ready = true; __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    TaskCoordination::changed();
    return true;
}

}  // namespace

void init() {
    if (status.ready && validated_files_revision == SdStorage::files_revision(SdStorage::FileScope::Catalog)) return;
    portENTER_CRITICAL(&status_mux);
    status.error[0] = 0;
    __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    TaskCoordination::changed();
    storage = SdStorage::filesystem();
    if (!storage) return;
    if (!mutex) mutex = xSemaphoreCreateMutex();
    if (!mutex) {
        set_error("mutex allocation failed");
        return;
    }
    if (xSemaphoreTake(mutex, pdMS_TO_TICKS(2000)) != pdTRUE) return;
    if (!storage->exists(CATALOG_DIR) && !storage->mkdir(CATALOG_DIR)) {
        set_error("directory creation failed");
        xSemaphoreGive(mutex);
        return;
    }
    if (!load_catalog(true)) {
        xSemaphoreGive(mutex);
        return;
    }
    xSemaphoreGive(mutex);
    Log::logf(CAT_EDF, LOG_INFO,
              "catalog ready entries=%u generation=%u\n",
              status.entries, status.generation);
}

bool commit(const Entry &entry) {
    if (!mutex || !valid_entry(entry) ||
        xSemaphoreTake(mutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
        return false;
    }
    if (!load_catalog()) { xSemaphoreGive(mutex); return false; }
    uint32_t changed_index = status.entries;
    for (uint32_t i = 0; i < status.entries; ++i) {
        if (!memcmp(entries + i * entry_stride + 8, entry.file_prefix, 15)) {
            changed_index = i;
            break;
        }
    }
    if (status.generation == UINT32_MAX || status.entries >= MAX_ENTRIES && changed_index == status.entries) {
        xSemaphoreGive(mutex); return false;
    }
    const uint32_t count = status.entries + (changed_index == status.entries ? 1 : 0);
    auto *next = static_cast<uint8_t *>(aircannect::Memory::realloc_large(entries,
        size_t(count) * ENTRY_SIZE, count <= 128));
    if (!next) { xSemaphoreGive(mutex); return false; }
    entries = next;
    MonthWork work;
    char prefix[160];
    uint8_t bytes[ENTRY_SIZE + 8];
    encode_entry(entry, bytes);
    SdStorage::put_le32(bytes + ENTRY_SIZE, changed_index);
    SdStorage::put_le32(bytes + ENTRY_SIZE + 4, status.generation + 1);
    bool success = work.value && Months::path(MONTHS_ROOT, entry.file_prefix, prefix) &&
        Months::put(*storage, prefix, entry.file_prefix, bytes, sizeof(bytes), true, *work.value);
    // Even a failed control read can follow a durable new generation.
    if (!success) set_error("catalog month write failed");
    if (success) {
        success = complete_manifest(*work.value, count, status.generation + 1);
        // A committed month may be newer than its manifest after a cut. Reload
        // that version before another commit, instead of reusing its generation.
        if (!success) set_error("catalog manifest write failed");
    }
    if (success) {
        memcpy(entries + size_t(changed_index) * ENTRY_SIZE, bytes, ENTRY_SIZE);
        portENTER_CRITICAL(&status_mux);
        status.entries = count;
        ++status.generation;
        changed_indexes[status.generation % 32] = changed_index;
        if (change_count < 32) ++change_count;
        __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&status_mux);
        TaskCoordination::changed();
        Metadata::catalog_committed(changed_index, entry, status.entries, status.generation);
        Log::logf(CAT_EDF, LOG_DEBUG,
                  "catalog commit %s entries=%u generation=%u\n",
                  entry.file_prefix, status.entries, status.generation);
    }
    xSemaphoreGive(mutex);
    return success;
}

bool retire_absent(uint32_t ordinal, uint32_t generation) {
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(2000)) != pdTRUE) return false;
    bool ok = status.ready && validated_files_revision == SdStorage::files_revision(SdStorage::FileScope::Catalog) &&
        generation == status.generation && generation != UINT32_MAX && ordinal < status.entries;
    if (ok) {
        MonthWork work;
        const auto last = status.entries - 1;
        uint8_t intent[RETIRE_INTENT] = {};
        SdStorage::put_le32(intent, status.entries);
        SdStorage::put_le32(intent + 4, generation);
        SdStorage::put_le32(intent + 8, ordinal);
        memcpy(intent + 12, entries + ordinal * entry_stride + 8, 15);
        memcpy(intent + 28, entries + last * entry_stride + 8, 15);
        ok = work.value && Months::put(*storage, IMPORT_PREFIX, "complete", intent,
                                       sizeof(intent), true, *work.value) &&
             finish_retirement(*work.value, intent);
        if (!ok) set_error("catalog retirement interrupted");
        else {
            if (ordinal != last)
                memcpy(entries + ordinal * entry_stride, entries + last * entry_stride, entry_stride);
            portENTER_CRITICAL(&status_mux);
            status.ready = false;
            status.entries = last;
            ++status.generation;
            change_count = 0;
            portEXIT_CRITICAL(&status_mux);
            Metadata::catalog_reloaded(last, status.generation, metadata_entry);
            portENTER_CRITICAL(&status_mux);
            status.ready = true;
            __atomic_add_fetch(&status_revision, 1, __ATOMIC_RELEASE);
            portEXIT_CRITICAL(&status_mux);
            TaskCoordination::changed();
            Log::logf(CAT_EDF, LOG_INFO, "retired missing session %.15s entries=%u\n",
                      reinterpret_cast<const char *>(intent + 12), last);
        }
    }
    xSemaphoreGive(mutex);
    return ok;
}

bool visit_loaded(uint32_t generation, EntryVisitor visit, uint32_t first, uint32_t end) {
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    Status loaded;
    get_status(loaded);
    bool ok = loaded.matches(generation);
    Entry entry;
    for (uint32_t i = first; ok && i < loaded.entries && i < end; ++i)
        ok = metadata_entry(i, entry) && visit(i, entry);
    xSemaphoreGive(mutex);
    return ok;
}

bool read(uint32_t index, Entry &entry) {
    if (!mutex ||
        xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return false;
    }
    const bool success = load_catalog() && metadata_entry(index, entry);
    xSemaphoreGive(mutex);
    return success;
}

// Both receipt formats require a ready recording. SleepHQ additionally
// consults a day journal whose bank follows therapy_day, not file_prefix.
static bool receipt_in_month(const uint8_t *row, bool day_journal) {
    return (row[23] & ENTRY_LIVE_COMPLETE) && (!day_journal || !memcmp(row, row + 8, 6));
}

bool month_span(uint32_t ordinal, uint32_t catalog_generation, bool day_journal, MonthSpan &out) {
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    bool ok = load_catalog() && status.generation == catalog_generation && ordinal < status.entries &&
        receipt_in_month(entries + size_t(ordinal) * entry_stride, day_journal);
    if (ok) {
        memcpy(out.date, entries + size_t(ordinal) * entry_stride + 8, 6);
        const auto member = [&](uint32_t i) {
            const auto *row = entries + size_t(i) * entry_stride;
            return !memcmp(row + 8, out.date, 6) && receipt_in_month(row, day_journal);
        };
        out.first = ordinal;
        out.end = ordinal + 1;
        while (out.first && member(out.first - 1)) --out.first;
        while (out.end < status.entries && member(out.end)) ++out.end;
        MonthWork owned;
        char path[160];
        ok = owned.value && Months::path(MONTHS_ROOT, out.date, path);
        if (ok) {
            StorageBanks::FileIo::Session access{owned.value->reader.reader};
            ok = Months::select_on(access, path, *owned.value) == StorageMonths::State::Ready &&
                Months::certain(*owned.value);
            if (ok) {
                const auto &engine = owned.value->engine;
                const auto &bank = engine.banks[engine.newest];
                out.generation = bank.generation;
                memcpy(out.digest, bank.digest, sizeof(out.digest));
            }
        }
    }
    xSemaphoreGive(mutex);
    return ok;
}

bool month_matches(const MonthSpan &month, uint32_t catalog_generation, bool day_journal,
                   bool (*accepted)(uint32_t, void *), void *context) {
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    bool ok = load_catalog() && status.generation == catalog_generation;
    for (uint32_t i = 0; ok && i < status.entries; ++i) {
        const auto *row = entries + size_t(i) * entry_stride;
        if (!memcmp(row + 8, month.date, 6) && receipt_in_month(row, day_journal))
            ok = accepted(i, context);
    }
    xSemaphoreGive(mutex);
    return ok;
}

Lookup lookup(const char *file_prefix, Entry *entry, uint32_t *index) {
    if (!mutex || !file_prefix ||
        strlen(file_prefix) != 15 ||
        xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return Lookup::Unavailable;
    }

    Lookup result = Lookup::Unavailable;
    if (load_catalog()) {
        result = Lookup::Missing;
        for (uint32_t i = 0; i < status.entries; i++) {
            const auto *bytes = entries + size_t(i) * entry_stride;
            if (!memcmp(bytes + 8, file_prefix, 15)) {
                if (index) *index = i;
                result = !entry || metadata_entry(i, *entry)
                    ? Lookup::Found : Lookup::Unavailable;
                break;
            }
        }
    }
    xSemaphoreGive(mutex);
    return result;
}

bool find(const char *file_prefix, Entry &entry) {
    return lookup(file_prefix, &entry) == Lookup::Found;
}

DayIndex::~DayIndex() {
    aircannect::Memory::free(ends_);
}

// Append order normally gives one sorted range. Removing a recording
// can move the tail into its place, and the clock can move backwards.
// Mark changes of direction so each range can be searched in place.
// A retired prefix can leave a whole run of newest-first entries.
bool DayIndex::prepare() {
    const auto n = status.entries;
    if (count_ == n && revision_ == revision()) return true;
    // The usual single run needs only first_end_, even for a long history.
    aircannect::Memory::free(ends_);
    ends_ = nullptr;
    count_ = 0;
    first_end_ = n;
    int direction = 0;
    for (uint32_t i = 1; i < n; ++i) {
        const auto *next = entries + size_t(i) * entry_stride;
        const int cmp = memcmp(next - entry_stride, next, 8);
        if (!cmp) continue;
        if (!direction) direction = cmp;
        if ((direction < 0) == (cmp < 0)) continue;
        if (!ends_) {
            const auto bytes = ((n + 31) / 32) * sizeof(*ends_);
            ends_ = static_cast<uint32_t *>(aircannect::Memory::alloc_large(bytes, n <= 128));
            if (!ends_) return false;
            memset(ends_, 0, bytes);
            first_end_ = i;
        }
        ends_[(i - 1) / 32] |= 1u << ((i - 1) % 32);
        direction = 0;
    }
    count_ = n;
    revision_ = revision();
    return true;
}

uint32_t DayIndex::run_end(uint32_t first) const {
    if (!first) return first_end_;
    uint32_t i = first / 32;
    auto ends = ends_[i] & (UINT32_MAX << (first % 32));
    while (!ends && ++i * 32 < count_) ends = ends_[i];
    return ends ? i * 32 + __builtin_ctz(ends) + 1 : count_;
}

Lookup DayIndex::newest(uint32_t generation, uint32_t first_date, const Entry &cursor,
                        uint32_t &index, bool &ordered) {
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return Lookup::Unavailable;
    const auto row = [](uint32_t i) { return entries + size_t(i) * entry_stride; };
    const auto select = [&] {
        // Tie-break equal dates by run, then by position within that run.
        // No array of ordinals, or second snapshot of the session list.
        uint32_t best = count_;
        for (uint32_t first = 0, end; first < count_; first = end) {
            end = run_end(first);
            const bool reverse = memcmp(row(first), row(end - 1), 8) > 0;
            const auto ordinal = [&](uint32_t n) { return reverse ? first + n : end - 1 - n; };
            const auto size = end - first;
            uint32_t lo = 0, hi = size;
            if (*cursor.therapy_day) {
                if (cursor.ordinal >= first && cursor.ordinal < end) {
                    lo = reverse ? cursor.ordinal - first + 1 : end - cursor.ordinal;
                } else while (lo < hi) {
                    const auto mid = (lo + hi) / 2;
                    const int cmp = memcmp(row(ordinal(mid)), cursor.therapy_day, 8);
                    if (cmp > 0 || (!cmp && first > cursor.ordinal)) lo = mid + 1;
                    else hi = mid;
                }
            }
            if (lo == size) continue;
            const auto candidate = ordinal(lo);
            if (best == count_ || memcmp(row(candidate), row(best), 8) >= 0) best = candidate;
        }
        return best;
    };
    Lookup result = Lookup::Unavailable;
    Status loaded;
    get_status(loaded);
    if (loaded.matches(generation) && index < loaded.entries && prepare()) {
        ordered = !ends_ && memcmp(row(0), row(count_ - 1), 8) <= 0;
        if (!ordered) index = select();
        if (index < count_) {
            char date[9]{};
            memcpy(date, row(index), 8);
            result = !first_date || strtoul(date, nullptr, 10) >= first_date ? Lookup::Found : Lookup::Missing;
        }
    }
    xSemaphoreGive(mutex);
    return result;
}

bool snapshot_day(const char *day, Entry *&out, uint32_t &count) {
    return snapshot_day(day, out, count, nullptr);
}

template<class Visit>
bool DayIndex::for_day(DayIndex *index, const char *day, Visit visit) {
    const auto row = [](uint32_t i) { return entries + size_t(i) * entry_stride; };
    for (uint32_t i = 0; i < status.entries;) {
        const auto end = index ? index->run_end(i) : status.entries;
        if (index) {
            const bool reverse = memcmp(row(i), row(end - 1), 8) > 0;
            auto high = end;
            while (i < high) {
                const auto mid = i + (high - i) / 2;
                const int cmp = memcmp(row(mid), day, 8);
                if (reverse ? cmp > 0 : cmp < 0) i = mid + 1;
                else high = mid;
            }
        }
        for (; i < end; ++i) {
            const auto *bytes = row(i);
            if (memcmp(bytes, day, 8)) {
                if (index) break;
                continue;
            }
            if (!visit(i)) return false;
        }
        i = end;
    }
    return true;
}

template<class T>
static bool append_day_row(T *&out, uint32_t &count, uint32_t &capacity, const T &value) {
    if (count == capacity) {
        const uint32_t next = capacity ? capacity * 2 : 4;
        void *grown = aircannect::Memory::realloc_large(out, next * sizeof(T), next <= 32);
        if (!grown) return false;
        out = static_cast<T *>(grown);
        capacity = next;
    }
    out[count++] = value;
    return true;
}

DayIndex::Order::~Order() { clear(); }

void DayIndex::Order::clear() {
    aircannect::Memory::free(positions);
    positions = nullptr;
    count = capacity = generation = 0;
}

bool DayIndex::Order::read(uint32_t i, Entry &entry) const {
    if (i >= count) return false;
    const auto ordinal = positions[i];
    bool found = false;
    return visit_loaded(generation, [&](uint32_t, const Entry &row) {
        entry = row;
        found = true;
        return true;
    }, ordinal, ordinal + 1) && found;
}

bool DayIndex::order(uint32_t generation, std::initializer_list<const char *> dates, Order &out,
                     const Include &include, bool newest_first) {
    out.clear();
    if (!mutex || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    Status loaded;
    get_status(loaded);
    bool ok = loaded.matches(generation) && (!loaded.entries || prepare());
    for (const char *day : dates) {
        if (!ok) break;
        ok = day && EdfSessionName::day(day) && for_day(this, day, [&](uint32_t i) {
            if (include) {
                char prefix[16]{};
                memcpy(prefix, entries + size_t(i) * entry_stride + PrefixOffset, 15);
                if (!include(day, prefix)) return true;
            }
            return append_day_row(out.positions, out.count, out.capacity, uint16_t(i));
        });
    }
    if (ok && newest_first && out.count > 1) {
        sort_ordinals(out.positions, out.count, PrefixOffset, 15);
        std::reverse(out.positions, out.positions + out.count);
    }
    xSemaphoreGive(mutex);
    if (ok) out.generation = generation;
    else out.clear();
    return ok;
}

bool snapshot_day(const char *day, Entry *&out, uint32_t &count, DayIndex *index) {
    out = nullptr;
    count = 0;
    if (!mutex || !day || !EdfSessionName::day(day) ||
        xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

    uint32_t capacity = 0;
    const bool success = load_catalog() && (!index || !status.entries || index->prepare()) &&
        DayIndex::for_day(index, day, [&](uint32_t i) {
            Entry entry;
            return metadata_entry(i, entry) && append_day_row(out, count, capacity, entry);
        });
    xSemaphoreGive(mutex);
    if (!success) {
        aircannect::Memory::free(out);
        out = nullptr;
        count = 0;
    }
    return success;
}

void get_status(Status &out) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    out.revision = status_revision;
    out.ready &= validated_files_revision == SdStorage::files_revision(SdStorage::FileScope::Catalog);
    portEXIT_CRITICAL(&status_mux);
}

namespace Metadata {
bool rebuild_projection() {
    if (!mutex || xSemaphoreTake(mutex, 0) != pdTRUE) return false;
    const bool ready = status.ready && validated_files_revision ==
        SdStorage::files_revision(SdStorage::FileScope::Catalog);
    if (ready) catalog_reloaded(status.entries, status.generation, metadata_entry);
    xSemaphoreGive(mutex);
    return ready;
}
}

uint32_t revision() {
    return __atomic_load_n(&status_revision, __ATOMIC_ACQUIRE);
}

bool changes_since(uint32_t generation, Changes &out) {
    portENTER_CRITICAL(&status_mux);
    out.catalog = status;
    out.catalog.revision = status_revision;
    out.catalog.ready &= validated_files_revision == SdStorage::files_revision(SdStorage::FileScope::Catalog);
    const uint32_t distance = status.generation - generation;
    const bool complete = out.catalog.ready && distance <= change_count;
    out.count = complete ? distance : 0;
    for (uint32_t i = 0; i < out.count; ++i)
        out.indexes[i] = changed_indexes[(generation + i + 1) % 32];
    portEXIT_CRITICAL(&status_mux);
    return complete;
}

}  // namespace EdfCatalog

#else

namespace EdfCatalog {

void init() {}
uint32_t revision() { return 0; }
bool commit(const Entry &) { return false; }
bool retire_absent(uint32_t, uint32_t) { return false; }
bool changes_since(uint32_t, Changes &out) { out = {}; return false; }
bool visit_loaded(uint32_t, EntryVisitor, uint32_t, uint32_t) { return false; }
bool read(uint32_t, Entry &) { return false; }
bool find(const char *, Entry &) { return false; }
Lookup lookup(const char *, Entry *, uint32_t *) { return Lookup::Unavailable; }
bool snapshot_day(const char *, Entry *&out, uint32_t &count) {
    out = nullptr;
    count = 0;
    return false;
}

void get_status(Status &out) {
    out = {};
    out.supported = false;
}

}  // namespace EdfCatalog

#endif

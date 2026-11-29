#include "edf_source_observations.h"
#include "board.h"

#include <cstring>

namespace EdfCatalog::Sources {
bool Key::operator==(const Key &other) const {
    return present == other.present && checksums == other.checksums &&
        !memcmp(sizes, other.sizes, sizeof(sizes)) &&
        !memcmp(modified, other.modified, sizeof(modified)) &&
        !memcmp(sidecars, other.sidecars, sizeof(sidecars));
}
}

#if AB_STORAGE_HAS_SDCARD
#include <FS.h>
#include <Arduino.h>
#include <algorithm>
#include "crc.h"

namespace EdfCatalog::Sources {
namespace {
constexpr const char *PATH = "/airbridge/sources.bin";
constexpr const char *PART = "/airbridge/sources.part";
constexpr size_t HEADER = 64, ROW = 160;
constexpr uint32_t LIMIT = 4096;
struct Scan {
    uint64_t epoch = 0;
    uint32_t mount = 0, files = 0, catalog_files = 0, force = 0, request = 0, initialized = 0, count = 0;
    uint8_t cid[16] = {};
    bool active = false, old_valid = false;
};
Scan scan;
uint32_t forced = 0, completed = 0, requested = 0;
uint64_t verified_epoch = 0;
uint32_t verified_mount = 0, verified_files = 0, verified_catalog_files = 0, verified_force = 0, verified_request = 0;
uint32_t verified_count = 0;
bool verified = false, scan_failed = false;
portMUX_TYPE publication_mux = portMUX_INITIALIZER_UNLOCKED;

bool current() {
    return scan.active && scan.epoch == SdStorage::card_epoch() &&
        scan.mount == SdStorage::mount_revision() &&
        scan.files == SdStorage::files_revision(SdStorage::FileScope::SessionFiles) &&
        scan.catalog_files == SdStorage::files_revision(SdStorage::FileScope::Catalog) &&
        scan.force == __atomic_load_n(&forced, __ATOMIC_ACQUIRE) &&
        scan.request == __atomic_load_n(&requested, __ATOMIC_ACQUIRE);
}
void seal(uint8_t *bytes, size_t size) {
    SdStorage::put_le32(bytes + size - 4, crc32_ieee(bytes, size - 4));
}
bool intact(const uint8_t *bytes, size_t size) {
    return SdStorage::get_le32(bytes + size - 4) == crc32_ieee(bytes, size - 4);
}
bool matches(const uint8_t *row, const Entry &entry) {
    return intact(row, ROW) && !memcmp(row, entry.therapy_day, 8) &&
        !memcmp(row + 8, entry.file_prefix, 15);
}
bool load(const SdStorage::Session &session, const char *path, uint64_t at,
          uint8_t *bytes, size_t size, bool &missing) {
    SdStorage::Reader reader;
    if (!reader.open(session, path)) {
        missing = reader.missing();
        return missing;
    }
    missing = at + size > reader.size();
    return missing || reader.read_at(at, bytes, size);
}
bool store(const SdStorage::Session &session, uint64_t at,
           const uint8_t *bytes, size_t size, bool create = false) {
    return session.mutate(PART, [&](fs::FS &fs) {
        auto file = fs.open(PART, create ? "w+" : "r+");
        if (!file || !file.seek(at)) return false;
        const bool written = SdStorage::write_exact(file, bytes, size);
        file.flush();
        return written && !file.getWriteError();
    });
}
}

void reset() {
    scan = {};
    portENTER_CRITICAL(&publication_mux);
    verified = false;
    portEXIT_CRITICAL(&publication_mux);
    __atomic_store_n(&scan_failed, false, __ATOMIC_RELEASE);
}
void invalidate() { __atomic_add_fetch(&requested, 1u, __ATOMIC_ACQ_REL); }
void force_recheck() {
    __atomic_add_fetch(&forced, 1u, __ATOMIC_ACQ_REL);
}
bool stale() { return scan.active && !current(); }
bool failed() { return __atomic_load_n(&scan_failed, __ATOMIC_ACQUIRE); }
void fail() {
    __atomic_store_n(&scan_failed, true, __ATOMIC_RELEASE);
    __atomic_add_fetch(&completed, 1u, __ATOMIC_ACQ_REL);
}
bool ready() {
    const uint64_t epoch = SdStorage::card_epoch();
    const uint32_t mount = SdStorage::mount_revision();
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    const uint32_t catalog_files = SdStorage::files_revision(SdStorage::FileScope::Catalog);
    portENTER_CRITICAL(&publication_mux);
    const bool result = verified && verified_epoch == epoch && verified_mount == mount &&
        verified_files == files && verified_catalog_files == catalog_files && verified_force == __atomic_load_n(&forced, __ATOMIC_ACQUIRE) &&
        verified_request == __atomic_load_n(&requested, __ATOMIC_ACQUIRE);
    portEXIT_CRITICAL(&publication_mux);
    return result;
}
uint32_t revision() { return __atomic_load_n(&completed, __ATOMIC_ACQUIRE) + __atomic_load_n(&requested, __ATOMIC_ACQUIRE); }

Step begin(const SdStorage::Session &session) {
    if (!scan.active) {
        reset();
        Status catalog;
        get_status(catalog);
        if (!catalog.ready || catalog.entries > LIMIT) return Step::Error;
        scan.epoch = SdStorage::card_epoch();
        scan.mount = SdStorage::mount_revision();
        scan.files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        scan.catalog_files = SdStorage::files_revision(SdStorage::FileScope::Catalog);
        scan.force = __atomic_load_n(&forced, __ATOMIC_ACQUIRE);
        scan.count = catalog.entries;
        scan.request = __atomic_load_n(&requested, __ATOMIC_ACQUIRE);
        const bool cid = session.run([&](fs::FS &) { return SdStorage::card_identity(scan.cid); });
        uint8_t header[HEADER] = {};
        bool missing = false;
        if (!load(session, PATH, 0, header, sizeof(header), missing)) return Step::Error;
        scan.old_valid = cid && scan.force == verified_force && !missing && intact(header, HEADER) &&
            !memcmp(header, "ABSO", 4) && SdStorage::get_le16(header + 4) == 1 &&
            SdStorage::get_le16(header + 6) == ROW &&
            !memcmp(header + 8, scan.cid, sizeof(scan.cid));
        memset(header, 0, sizeof(header)); // Never a committed header until EOF.
        if (!session.ensure_parent(PART, false) || !store(session, 0, header, sizeof(header), true)) return Step::Error;
        scan.active = true;
    }
    if (!current()) return Step::Error;
    if (scan.initialized < scan.count) {
        uint8_t empty[ROW * 4] = {};
        const uint32_t count = std::min<uint32_t>(4, scan.count - scan.initialized);
        if (!store(session, HEADER + uint64_t(scan.initialized) * ROW, empty, count * ROW))
            return Step::Error;
        scan.initialized += count;
        return Step::More;
    }
    return Step::Ready;
}

bool record(const SdStorage::Session &session, const Entry &entry,
            const Observation *observed) {
    if (!current()) return false;
    uint32_t index = 0;
    Entry candidate;
    if (!session.run([&](fs::FS &) {
        return EdfCatalog::lookup(entry.file_prefix, &candidate, &index) == Lookup::Found &&
            !strcmp(candidate.therapy_day, entry.therapy_day);
    }) || index >= LIMIT) return false;
    uint8_t row[ROW] = {}, old[ROW] = {};
    bool missing = true;
    if (scan.old_valid && !load(session, PATH, HEADER + uint64_t(index) * ROW,
                               old, sizeof(old), missing)) return false;
    const bool reuse = !missing && matches(old, entry);
    memcpy(row, entry.therapy_day, 8);
    memcpy(row + 8, entry.file_prefix, 15);
    const uint16_t present = observed ? observed->present : 0;
    SdStorage::put_le16(row + 24, present);
    for (size_t i = 0; i < 10; ++i) {
        SdStorage::put_le32(row + 28 + i * 8, observed ? observed->sizes[i] : 0);
        SdStorage::put_le32(row + 32 + i * 8, observed ? observed->modified[i] : 0);
    }
    for (size_t i = 0; i < 5; ++i) {
        const size_t file = i + 5;
        if (!(present & (1u << file)) || observed->sizes[file] != 8) continue;
        uint8_t *value = row + 108 + i * 8;
        if (reuse && (old[26] & (1u << i)) &&
            !memcmp(row + 28 + file * 8, old + 28 + file * 8, 8)) {
            memcpy(value, old + 108 + i * 8, 8);
        } else {
            char path[96];
            snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.crc",
                     entry.therapy_day, entry.file_prefix, SESSION_SUFFIXES[i]);
            SdStorage::Reader reader;
            // It was present in this scan: even ENOENT means the scan raced a change.
            if (!reader.open(session, path) || reader.size() != 8 ||
                !reader.read_at(0, value, 8)) return false;
        }
        row[26] |= 1u << i;
    }
    seal(row, ROW);
    if (!store(session, HEADER + uint64_t(index) * ROW, row, ROW)) return false;
    scan.count = std::max(scan.count, index + 1);
    return current();
}

bool finish(const SdStorage::Session &session) {
    if (!current()) return false;
    Status catalog;
    get_status(catalog);
    if (!catalog.ready || catalog.entries != scan.count) return false;
    uint8_t header[HEADER] = {};
    memcpy(header, "ABSO", 4);
    SdStorage::put_le16(header + 4, 1);
    SdStorage::put_le16(header + 6, ROW);
    memcpy(header + 8, scan.cid, sizeof(scan.cid));
    SdStorage::put_le32(header + 24, scan.count);
    seal(header, HEADER);
    if (!store(session, 0, header, HEADER) || !current()) return false;
    // FAT rename cannot replace an existing path. Only derived data is removed;
    // a cut between remove/rename loses reuse, never strict verification.
    if (!session.mutate(PART, PATH, [&](fs::FS &fs) {
        if (fs.exists(PATH) && !fs.remove(PATH)) return false;
        return fs.rename(PART, PATH);
    }))
        return false;
    portENTER_CRITICAL(&publication_mux);
    verified_epoch = scan.epoch;
    verified_mount = scan.mount;
    verified_files = scan.files;
    verified_catalog_files = scan.catalog_files;
    verified_force = scan.force;
    verified_request = scan.request;
    verified_count = scan.count;
    __atomic_add_fetch(&completed, 1u, __ATOMIC_ACQ_REL);
    verified = true;
    portEXIT_CRITICAL(&publication_mux);
    scan.active = false;
    return true;
}

bool read(const SdStorage::Session &session, uint32_t index,
          const Entry &entry, Key &key) {
    const uint32_t version = revision();
    if (!ready()) return false;
    portENTER_CRITICAL(&publication_mux);
    const uint32_t count = verified_count;
    portEXIT_CRITICAL(&publication_mux);
    if (index >= count) return false;
    uint8_t row[ROW] = {};
    bool missing = false;
    if (!load(session, PATH, HEADER + uint64_t(index) * ROW, row, ROW, missing) || missing)
        return false;
    key = {};
    bool empty = true;
    for (auto byte : row) empty &= byte == 0;
    if (empty) return ready() && version == revision(); // Absent day after a completed root inventory.
    if (!matches(row, entry)) return false;
    key.present = SdStorage::get_le16(row + 24) & 31;
    key.checksums = row[26];
    for (size_t i = 0; i < 5; ++i) {
        key.sizes[i] = SdStorage::get_le32(row + 28 + i * 8);
        key.modified[i] = SdStorage::get_le32(row + 32 + i * 8);
        memcpy(key.sidecars[i], row + 108 + i * 8, 8);
    }
    return ready() && version == revision();
}
}
#else
namespace EdfCatalog::Sources {
void reset() {}
Step begin(const SdStorage::Session &) { return Step::Error; }
bool record(const SdStorage::Session &, const Entry &, const Observation *) { return false; }
bool finish(const SdStorage::Session &) { return false; }
bool ready() { return false; }
bool stale() { return false; }
bool failed() { return false; }
void fail() {}
uint32_t revision() { return 0; }
void force_recheck() {}
void invalidate() {}
bool read(const SdStorage::Session &, uint32_t, const Entry &, Key &) { return false; }
}
#endif

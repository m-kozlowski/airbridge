#include "edf_source_observations.h"
#include "task_coordination.h"
#include "board.h"

#include <algorithm>
#include <cstring>
#include <iterator>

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
#include "crc.h"
#include "memory_manager.h"
#include "debug_log.h"

namespace EdfCatalog::Sources {
namespace {
constexpr const char *PATH = "/airbridge/sources.bin";
constexpr size_t HEADER = 64, ROW = 160;
constexpr size_t START = 148, END = 152;
static_assert(END + 8 == ROW);
constexpr uint32_t LIMIT = 4096;
struct Scan {
    uint64_t epoch = 0;
    uint32_t mount = 0, files = 0, catalog_files = 0, force = 0, request = 0, count = 0;
    uint32_t write_attempts = 0, written_bytes = 0;
    uint16_t preserved[8] = {};
    uint8_t preserved_count = 0;
    bool preserve_overflow = false, active = false, old_valid = false;

    bool protects(uint32_t ordinal) const {
        const auto *end = preserved + preserved_count;
        return std::find(preserved, end, ordinal) != end;
    }
};
Scan scan;
SdStorage::Reader table_reader;
uint8_t *seen = nullptr;
uint32_t retired = 0, proof_generation = 0, remaining = 0;
uint32_t forced = 0, completed = 0, requested = 0;
uint64_t verified_epoch = 0;
uint64_t coverage_epoch = 0;
uint32_t verified_mount = 0, verified_files = 0, verified_catalog_files = 0, verified_force = 0, verified_request = 0;
uint32_t verified_count = 0;
// Only resume_append carries evidence for earlier ordinals across an audit.
uint32_t append_base = 0, unchanged_prefix = 0, append_generation = 0;
uint32_t append_latest = 0, append_end = 0;
EdfDaySet changed_days;
EdfDaySet pending_days{{}, 0, true};
uint32_t pending_mount = 0, pending_files = 0;
uint32_t last_full_force = 0;
uint32_t focus_dates[MAX_FOCUS_DAYS] = {};
uint16_t focus_count = 0, checked_dates = 0;
static_assert(MAX_FOCUS_DAYS <= 16);
bool full_eof = false, verified = false, scan_failed = false, pause_scan = false;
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
Coverage numeric_coverage(const uint8_t *row) {
    return {SdStorage::get_le32(row + START), SdStorage::get_le32(row + END)};
}
bool load(const SdStorage::Session &session, uint64_t at,
          uint8_t *bytes, size_t size, bool &missing, SdStorage::Reader &reader) {
    if (!reader && !reader.open(session, PATH)) {
        missing = reader.missing();
        return missing;
    }
    missing = at + size > reader.size();
    return missing || reader.read_at(at, bytes, size);
}
bool write_at(const SdStorage::Session &session, uint64_t at,
              const uint8_t *bytes, size_t size, bool create = false) {
    return session.mutate(PATH, [&](fs::FS &fs) {
        auto file = fs.open(PATH, create ? "w+" : "r+");
        if (!file || !file.seek(at)) return false;
        const bool written = SdStorage::write_exact(file, bytes, size);
        file.flush();
        return written && !file.getWriteError();
    });
}
bool store(const SdStorage::Session &session, uint64_t at,
           const uint8_t *bytes, size_t size, bool create = false) {
    table_reader.close();
    ++scan.write_attempts;
    const bool ok = write_at(session, at, bytes, size, create);
    if (ok) scan.written_bytes += size;
    return ok;
}
}

void close_reader() { table_reader.close(); }
size_t scratch_bytes() { return seen ? (LIMIT + 7) / 8 : 0; }
void reset() {
    close_reader();
    scan = {};
    retired = proof_generation = remaining = 0;
    portENTER_CRITICAL(&publication_mux);
    unchanged_prefix = append_end = 0;
    full_eof = verified = false;
    checked_dates = 0;
    auto *previous = seen;
    seen = nullptr;
    portEXIT_CRITICAL(&publication_mux);
    aircannect::Memory::free(previous);
    __atomic_store_n(&scan_failed, false, __ATOMIC_RELEASE);
}
void invalidate() {
    __atomic_add_fetch(&requested, 1u, __ATOMIC_ACQ_REL);
    TaskCoordination::changed();
}
void force_recheck() {
    __atomic_add_fetch(&forced, 1u, __ATOMIC_ACQ_REL);
}
bool stale() { return scan.active && !current(); }
bool failed() { return __atomic_load_n(&scan_failed, __ATOMIC_ACQUIRE); }
void fail() {
    __atomic_store_n(&scan_failed, true, __ATOMIC_RELEASE);
    __atomic_add_fetch(&completed, 1u, __ATOMIC_ACQ_REL);
    TaskCoordination::changed();
}
// Called with publication_mux held. Each bit certifies EOF for one directory.
static uint16_t date_bit(uint32_t date) {
    for (size_t i = 0; i < focus_count; ++i)
        if (focus_dates[i] == date) return uint16_t(1u << i);
    return 0;
}
// Sample storage before taking the source publication lock.
struct SourceStorage {
    uint64_t epoch = SdStorage::card_epoch();
    uint32_t mount = SdStorage::mount_revision();
    uint32_t files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    uint32_t catalog_files = SdStorage::files_revision(SdStorage::FileScope::Catalog);

    bool matches_verified() const {
        return verified_epoch == epoch && verified_mount == mount && verified_files == files &&
            verified_catalog_files == catalog_files && verified_force == __atomic_load_n(&forced, __ATOMIC_ACQUIRE) &&
            verified_request == __atomic_load_n(&requested, __ATOMIC_ACQUIRE);
    }
};
static bool inventory_ready(const uint32_t *dates, size_t count, bool prioritize, bool require_eof = false) {
    Status catalog;
    get_status(catalog);
    const SourceStorage storage;
    portENTER_CRITICAL(&publication_mux);
    const bool same = catalog.entries == verified_count && storage.matches_verified();
    bool result = same && verified && (!require_eof || (catalog.ready && full_eof));
    if (count && !result) {
        uint16_t retained = 0;
        if (same && catalog.ready) {
            for (size_t i = 0; i < count; ++i)
                if (checked_dates & date_bit(dates[i])) retained |= uint16_t(1u << i);
        }
        result = retained == uint16_t((1u << count) - 1);
        if (!result && prioritize) {
            memcpy(focus_dates, dates, count * sizeof(*dates));
            focus_count = count;
            checked_dates = retained;
        }
    }
    portEXIT_CRITICAL(&publication_mux);
    return result;
}
bool fully_audited() { return inventory_ready(nullptr, 0, false, true); }
bool ready(uint32_t date) { return inventory_ready(&date, date ? 1 : 0, false); }
bool focus(const uint32_t *dates, size_t count) {
    return count && count <= MAX_FOCUS_DAYS && inventory_ready(dates, count, true);
}
uint32_t revision() { return __atomic_load_n(&completed, __ATOMIC_ACQUIRE) + __atomic_load_n(&requested, __ATOMIC_ACQUIRE); }

Step begin(const SdStorage::Session &session) {
    if (scan.active) return current() ? Step::Ready : Step::Error;
    reset();
    Status catalog;
    get_status(catalog);
    if (!catalog.ready || catalog.entries > LIMIT) return Step::Error;
    if (!seen) seen = static_cast<uint8_t *>(aircannect::Memory::alloc_large((LIMIT + 7) / 8, true));
    if (!seen) return Step::Error;
    memset(seen, 0, (LIMIT + 7) / 8);
    scan.epoch = SdStorage::card_epoch();
    scan.mount = SdStorage::mount_revision();
    scan.files = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
    scan.catalog_files = SdStorage::files_revision(SdStorage::FileScope::Catalog);
    scan.force = __atomic_load_n(&forced, __ATOMIC_ACQUIRE);
    scan.count = catalog.entries;
    scan.request = __atomic_load_n(&requested, __ATOMIC_ACQUIRE);
    uint8_t card_id[16] = {};
    const bool cid = session.run([&](fs::FS &) { return SdStorage::card_identity(card_id); });
    uint8_t header[HEADER] = {};
    bool missing = false;
    if (!load(session, 0, header, sizeof(header), missing, table_reader)) return Step::Error;
    memcpy(&coverage_epoch, header + 24, sizeof(coverage_epoch));
    const bool valid = cid && !missing && intact(header, HEADER) &&
        !memcmp(header, "ABSO", 4) && SdStorage::get_le16(header + 4) == 2 &&
        SdStorage::get_le16(header + 6) == ROW &&
        !memcmp(header + 8, card_id, sizeof(card_id));
    scan.old_valid = valid && scan.force == last_full_force;
    if (!valid) {
        coverage_epoch = 0;
        memset(header, 0, sizeof(header));
        memcpy(header, "ABSO", 4);
        SdStorage::put_le16(header + 4, 2);
        SdStorage::put_le16(header + 6, ROW);
        memcpy(header + 8, card_id, sizeof(card_id));
        seal(header, HEADER);
        if (!session.ensure_parent(PATH, false) || !store(session, 0, header, HEADER, true)) return Step::Error;
    }
    scan.active = true;
    return Step::Ready;
}

uint32_t retained_prefix(uint32_t version) {
    portENTER_CRITICAL(&publication_mux);
    const uint32_t retained = version == append_base ? unchanged_prefix : 0;
    portEXIT_CRITICAL(&publication_mux);
    return retained;
}

void pending_str_days(const EdfDaySet &days) {
    const auto mount = SdStorage::mount_revision();
    const auto files = SdStorage::files_revision(SdStorage::FileScope::PendingBanks);
    portENTER_CRITICAL(&publication_mux);
    pending_mount = mount;
    pending_files = files;
    pending_days = days;
    portEXIT_CRITICAL(&publication_mux);
}

void pending_str_added(uint16_t day, bool first) {
    portENTER_CRITICAL(&publication_mux);
    if (first && !pending_days.full) pending_days = {};
    pending_days.add(day);
    portEXIT_CRITICAL(&publication_mux);
}

// A successful STR commit only changes metadata for this therapy date.
// A gap in generations leaves the scope unknown until the recorder reaches EOF.
void str_committed(uint16_t day) {
    Status catalog;
    get_status(catalog);
    portENTER_CRITICAL(&publication_mux);
    if (unchanged_prefix && catalog.ready && catalog.generation == append_latest + 1) {
        changed_days.add(day);
        append_latest = catalog.generation;
    }
    portEXIT_CRITICAL(&publication_mux);
}

uint32_t append_dates(uint32_t version, size_t count, uint32_t generation, EdfDaySet &dates) {
    Status catalog;
    get_status(catalog);
    const SourceStorage storage;
    const auto journals = SdStorage::files_revision(SdStorage::FileScope::PendingBanks);
    portENTER_CRITICAL(&publication_mux);
    // Recorder appends and STR commits must account for every generation.
    const bool valid = count && count == unchanged_prefix && version == append_base &&
        generation + 1 == append_generation && catalog.generation == append_latest &&
        catalog.ready && catalog.entries == append_end && full_eof && !failed() &&
        storage.matches_verified() && pending_mount == storage.mount && pending_files == journals && !pending_days.full;
    if (valid) {
        dates = pending_days;
        if (changed_days.full) dates.full = true;
        for (size_t i = 0; i < changed_days.count; ++i) dates.add(changed_days.dates[i]);
    }
    portEXIT_CRITICAL(&publication_mux);
    return valid && !dates.full ? catalog.generation : 0;
}

bool resume_append(const Entry &entry, uint16_t day) {
    // A quick restart of therapy can leave earlier closes waiting for STR
    // or part way through a directory. Only extend a proven recorder tail.
    const bool continuing = scan.active;
    const auto next = continuing ? append_end : scan.count;
    if (!seen || !full_eof || failed() || next >= LIMIT ||
        (continuing ? !append_end || !current() : !verified)) return false;
    Status catalog;
    get_status(catalog);
    uint32_t ordinal;
    if (!catalog.ready || catalog.entries != next + 1 ||
        (continuing && catalog.generation != append_latest + 1) ||
        lookup(entry.file_prefix, nullptr, &ordinal) != Lookup::Found || ordinal != next)
        return false;
    if (!continuing) {
        scan.active = true;
        if (!current()) { scan.active = false; return false; }
        scan.preserved_count = 0;
        scan.preserve_overflow = false;
        scan.written_bytes = scan.write_attempts = 0;
    }
    portENTER_CRITICAL(&publication_mux);
    if (!continuing) {
        changed_days = {};
        append_generation = catalog.generation;
        append_base = revision();
        unchanged_prefix = ordinal;
    }
    changed_days.add(day);
    append_latest = catalog.generation;
    append_end = catalog.entries;
    verified = false;
    checked_dates = 0;
    portEXIT_CRITICAL(&publication_mux);
    return !changed_days.full;
}

bool record(const SdStorage::Session &session, const Entry &entry,
            const Observation *observed, Coverage &coverage) {
    coverage = {};
    if (!current()) return false;
    uint32_t index = 0;
    Entry candidate;
    if (!session.run([&](fs::FS &) {
        return EdfCatalog::lookup(entry.file_prefix, &candidate, &index) == Lookup::Found &&
            !strcmp(candidate.therapy_day, entry.therapy_day);
    }) || index >= LIMIT) return false;
    // Directory order can differ from close order. An unrelated audit
    // import must never bridge a gap in the catalog.
    if (index > scan.count && index >= append_end) { invalidate(); return false; }
    uint8_t row[ROW] = {}, old[ROW] = {};
    bool missing = true;
    if (!load(session, HEADER + uint64_t(index) * ROW,
              old, sizeof(old), missing, table_reader)) return false;
    // A bit retained by a recorder append also proves that this row was
    // validated on this mount, even if the table was originally created here.
    const auto bit = uint8_t(1u << (index % 8));
    const bool reuse = (scan.old_valid || (index < unchanged_prefix && (seen[index / 8] & bit))) &&
        !missing && matches(old, entry);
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
    // The final eight reserved bytes contain the numeric EDF time bounds.
    // Compare the entire source identity before carrying them across boots.
    if (reuse && coverage_epoch == scan.epoch && !memcmp(row, old, START)) {
        coverage = numeric_coverage(old);
        memcpy(row + START, old + START, 8);
    }
    seal(row, ROW);
    const bool changed = missing || memcmp(row, old, ROW);
    portENTER_CRITICAL(&publication_mux);
    if ((changed || !(seen[index / 8] & bit)) && index < unchanged_prefix)
        unchanged_prefix = index;
    portEXIT_CRITICAL(&publication_mux);
    if (changed && !store(session, HEADER + uint64_t(index) * ROW, row, ROW)) return false;
    portENTER_CRITICAL(&publication_mux);
    seen[index / 8] |= bit;
    portEXIT_CRITICAL(&publication_mux);
    if (index == scan.count) {
        ++scan.count;
        while (scan.count < append_end && (seen[scan.count / 8] & (1u << (scan.count % 8))))
            ++scan.count;
    }
    return current();
}

void pause_remainder(bool paused) { __atomic_store_n(&pause_scan, paused, __ATOMIC_RELEASE); }
bool remainder_paused() { return __atomic_load_n(&pause_scan, __ATOMIC_ACQUIRE); }
uint32_t wanted_day() {
    portENTER_CRITICAL(&publication_mux);
    uint32_t wanted = 0;
    for (size_t i = 0; i < focus_count; ++i) {
        if (checked_dates & (1u << i)) continue;
        wanted = focus_dates[i];
        break;
    }
    portEXIT_CRITICAL(&publication_mux);
    return wanted;
}
static void publish_inventory(uint32_t date) {
    portENTER_CRITICAL(&publication_mux);
    const auto bit = date_bit(date);
    if (date && !bit) {
        portEXIT_CRITICAL(&publication_mux);
        return;
    }
    if (verified_count != scan.count) checked_dates = 0;
    verified_epoch = scan.epoch;
    verified_mount = scan.mount;
    verified_files = scan.files;
    verified_catalog_files = scan.catalog_files;
    verified_force = scan.force;
    verified_request = scan.request;
    verified_count = scan.count;
    checked_dates |= bit;
    if (!date) focus_count = checked_dates = 0;
    verified = date == 0;
    portEXIT_CRITICAL(&publication_mux);
}
bool finish_day(const char *day) {
    const uint32_t date = strtoul(day, nullptr, 10);
    if (date != wanted_day()) return true;
    if (!current()) return false;
    publish_inventory(date);
    return true;
}
static bool missing(uint32_t ordinal) {
    const auto bit = uint8_t(1u << (ordinal % 8));
    return !(seen[ordinal / 8] & bit) && !scan.protects(ordinal);
}
bool finish(const SdStorage::Session &session, bool full_listing) {
    if (!current()) return false;
    Status catalog;
    get_status(catalog);
    if (!catalog.ready || catalog.entries > LIMIT) return false;
    if (catalog.entries != scan.count) { invalidate(); return false; }
    close_reader();
    // Rows are hints even after a successful write. Only this RAM bitmap and
    // completed inventory authorize their use during the current mount.
    remaining = full_listing && !scan.preserve_overflow ? scan.count : 0;
    while (remaining && !missing(remaining - 1)) --remaining;
    proof_generation = catalog.generation;
    if (!remaining) {
        portENTER_CRITICAL(&publication_mux);
        full_eof = !scan.preserve_overflow && (full_listing || full_eof);
        portEXIT_CRITICAL(&publication_mux);
        publish_inventory(0);
    }
    last_full_force = scan.force;
    __atomic_add_fetch(&completed, 1u, __ATOMIC_ACQ_REL);
    scan.active = false;
    __atomic_store_n(&scan_failed, false, __ATOMIC_RELEASE);
    TaskCoordination::changed();
    Log::logf(CAT_EDF, LOG_DEBUG,
        "Source observations verified sessions=%lu write_attempts=%lu completed_bytes=%lu\n",
        (unsigned long)catalog.entries, (unsigned long)scan.write_attempts,
        (unsigned long)scan.written_bytes);
    return true;
}

bool preserve(uint32_t ordinal) {
    if (!current() || ordinal >= LIMIT) return false;
    if (!scan.preserve_overflow && !scan.protects(ordinal)) {
        if (scan.preserved_count < std::size(scan.preserved)) {
            scan.preserved[scan.preserved_count++] = static_cast<uint16_t>(ordinal);
        } else {
            scan.preserve_overflow = true;
            Log::logf(CAT_EDF, LOG_INFO, "card scan: too many misplaced or unfinished sessions; keeping all catalog entries\n");
        }
    }
    return true;
}

Retirement retire_missing() {
    if (!remaining && !retired) return Retirement::Done;
    Status catalog;
    get_status(catalog);
    if (!catalog.ready || !seen || catalog.generation != proof_generation ||
        catalog.entries != scan.count || scan.epoch != SdStorage::card_epoch() ||
        scan.mount != SdStorage::mount_revision() ||
        scan.files != SdStorage::files_revision(SdStorage::FileScope::SessionFiles) ||
        scan.catalog_files != SdStorage::files_revision(SdStorage::FileScope::Catalog) ||
        scan.request != __atomic_load_n(&requested, __ATOMIC_ACQUIRE) ||
        scan.force != __atomic_load_n(&forced, __ATOMIC_ACQUIRE)) return Retirement::Rescan;
    while (remaining) {
        const auto i = remaining - 1;
        if (missing(i)) {
            // Higher ordinals were already examined. A surviving tail moved
            // here needs no further decision, but source rows must be rebound.
            portENTER_CRITICAL(&publication_mux);
            verified = false;
            checked_dates = 0;
            portEXIT_CRITICAL(&publication_mux);
            if (!retire_absent(i, proof_generation)) return Retirement::Failed;
            ++proof_generation;
            --scan.count;
            --remaining;
            ++retired;
            return Retirement::More;
        }
        --remaining;
    }
    return retired ? Retirement::Rescan : Retirement::Done;
}

static bool read_row(const SdStorage::Session &session, uint32_t index, const Entry &entry,
                     uint8_t (&row)[ROW], SdStorage::Reader &reader, uint32_t date, bool *absent) {
    const uint32_t version = revision();
    if ((date && date != strtoul(entry.therapy_day, nullptr, 10)) || !ready(date)) return false;
    portENTER_CRITICAL(&publication_mux);
    const bool valid = (verified || (checked_dates & date_bit(date))) && seen && index < verified_count;
    const bool observed = valid && (seen[index / 8] & (1u << (index % 8)));
    portEXIT_CRITICAL(&publication_mux);
    if (!valid) return false;
    if (absent) *absent = !observed;
    if (!observed)
        return ready(date) && version == revision();
    bool missing = false;
    if (!load(session, HEADER + uint64_t(index) * ROW, row, ROW, missing, reader) || missing)
        return false;
    return matches(row, entry) && ready(date) && version == revision();
}

bool file_versions(const SdStorage::Session &session, const Entry &entry,
                   SdStorage::Reader &reader, Observation &out) {
    uint8_t row[ROW] = {};
    if (!read_row(session, entry.ordinal, entry, row, reader, strtoul(entry.therapy_day, nullptr, 10), nullptr))
        return false;
    out.present = SdStorage::get_le16(row + 24);
    for (size_t i = 0; i < std::size(out.sizes); ++i) {
        out.sizes[i] = SdStorage::get_le32(row + 28 + i * 8);
        out.modified[i] = SdStorage::get_le32(row + 32 + i * 8);
    }
    return true;
}

bool sidecar_count(const SdStorage::Session &session, uint32_t index, const Entry &entry,
                   SdStorage::Reader &reader, uint8_t &count) {
    uint8_t row[ROW] = {};
    if (!read_row(session, index, entry, row, reader, 0, nullptr)) return false;
    // The export copies existing sidecars, including ones unsuitable as CRC proof.
    count = __builtin_popcount((SdStorage::get_le16(row + 24) >> SESSION_FILE_COUNT) & 31u);
    return true;
}

void save_coverage(const SdStorage::Session &session, uint32_t index,
                   const SessionMetadata &metadata) {
    // Only one background lease can run. Never patch a row during an audit
    // or after the underlying session, card or mount changed.
    if (metadata.part_mask || metadata.start_seconds <= 0 ||
        metadata.end_seconds < metadata.start_seconds || metadata.end_seconds > UINT32_MAX ||
        !fully_audited()) return;
    Entry entry{};
    memcpy(entry.therapy_day, metadata.therapy_day, sizeof(entry.therapy_day));
    memcpy(entry.file_prefix, metadata.file_prefix, sizeof(entry.file_prefix));
    SdStorage::Reader reader;
    uint8_t row[ROW] = {};
    bool absent = false;
    if (!read_row(session, index, entry, row, reader, 0, &absent) || absent ||
        (row[24] & 31) != metadata.files_mask) return;
    for (size_t i = 0; i < SESSION_FILE_COUNT; ++i)
        if (SdStorage::get_le32(row + 28 + i * 8) != metadata.file_sizes[i]) return;

    const auto epoch = SdStorage::card_epoch();
    if (coverage_epoch == epoch && SdStorage::get_le32(row + START) == metadata.start_seconds &&
        SdStorage::get_le32(row + END) == metadata.end_seconds) return;
    if (coverage_epoch != epoch) {
        uint8_t header[HEADER];
        bool missing = false;
        if (!load(session, 0, header, HEADER, missing, reader) || missing || !intact(header, HEADER)) return;
        reader.close();
        memcpy(header + 24, &epoch, sizeof(epoch));
        seal(header, HEADER);
        if (!write_at(session, 0, header, HEADER)) { invalidate(); return; }
        coverage_epoch = epoch;
    }
    reader.close();
    SdStorage::put_le32(row + START, metadata.start_seconds);
    SdStorage::put_le32(row + END, metadata.end_seconds);
    seal(row, ROW);
    if (!write_at(session, HEADER + uint64_t(index) * ROW, row, ROW)) invalidate();
}

bool read(const SdStorage::Session &session, uint32_t index,
          const Entry &entry, Key &key, SdStorage::Reader *shared, uint32_t date, bool *absent,
          Coverage *coverage) {
    uint8_t row[ROW] = {};
    SdStorage::Reader local;
    if (!read_row(session, index, entry, row, shared ? *shared : local, date, absent)) return false;
    if (coverage) *coverage = numeric_coverage(row);
    key.present = SdStorage::get_le16(row + 24) & 31;
    key.checksums = row[26];
    for (size_t i = 0; i < 5; ++i) {
        key.sizes[i] = SdStorage::get_le32(row + 28 + i * 8);
        key.modified[i] = SdStorage::get_le32(row + 32 + i * 8);
        memcpy(key.sidecars[i], row + 108 + i * 8, 8);
    }
    return true;
}
}
#else
namespace EdfCatalog::Sources {
void reset() {}
void close_reader() {}
size_t scratch_bytes() { return 0; }
Step begin(const SdStorage::Session &) { return Step::Error; }
bool record(const SdStorage::Session &, const Entry &, const Observation *, Coverage &) { return false; }
void save_coverage(const SdStorage::Session &, uint32_t, const SessionMetadata &) {}
bool finish(const SdStorage::Session &, bool) { return false; }
bool fully_audited() { return false; }
bool preserve(uint32_t) { return false; }
Retirement retire_missing() { return Retirement::Failed; }
bool ready(uint32_t) { return false; }
void pause_remainder(bool) {}
bool remainder_paused() { return false; }
bool focus(const uint32_t *, size_t) { return false; }
uint32_t wanted_day() { return 0; }
bool finish_day(const char *) { return false; }
bool stale() { return false; }
bool failed() { return false; }
void fail() {}
uint32_t revision() { return 0; }
void force_recheck() {}
void invalidate() {}
bool resume_append(const Entry &, uint16_t) { return false; }
void pending_str_days(const EdfDaySet &) {}
void pending_str_added(uint16_t, bool) {}
void str_committed(uint16_t) {}
uint32_t append_dates(uint32_t, size_t, uint32_t, EdfDaySet &) { return 0; }
uint32_t retained_prefix(uint32_t) { return 0; }
bool sidecar_count(const SdStorage::Session &, uint32_t, const Entry &, SdStorage::Reader &, uint8_t &) { return false; }
bool file_versions(const SdStorage::Session &, const Entry &, SdStorage::Reader &, Observation &) { return false; }
bool read(const SdStorage::Session &, uint32_t, const Entry &, Key &, SdStorage::Reader *,
          uint32_t, bool *, Coverage *) { return false; }
}
#endif

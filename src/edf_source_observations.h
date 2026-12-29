#pragma once

#include "edf_catalog.h"
#include "edf_day_set.h"
#include "sd_storage.h"

namespace EdfCatalog::Sources {

struct Key {
    uint64_t sizes[5] = {};
    uint32_t modified[5] = {};
    uint8_t sidecars[5][8] = {};
    uint8_t present = 0, checksums = 0;
    bool operator==(const Key &other) const;
};

// One day's unfinished observations belong to the recorder's existing audit.
struct Observation {
    char prefix[16] = {};
    uint32_t sizes[10] = {}, modified[10] = {};
    uint16_t present = 0;
    uint8_t partial = 0;
    uint32_t brp_modified = 0;
};

struct Coverage {
    uint32_t start = 0, end = 0;
};

enum class Step : uint8_t { Ready, Error };
// The recorder owns the audit. Only the metadata worker fills missing
// coverage, under a background lease after the audit has finished.
void reset();
void close_reader();
size_t scratch_bytes();
Step begin(const SdStorage::Session &session);
bool record(const SdStorage::Session &session, const Entry &entry,
            const Observation *observed, Coverage &coverage);
void save_coverage(const SdStorage::Session &session, uint32_t index,
                   const SessionMetadata &metadata);
bool finish(const SdStorage::Session &session, bool full_listing);
bool fully_audited();
// Recorder only. A copy in another day or an unfinished recovery file
// protects the catalog entry without supplying a report source.
bool preserve(uint32_t ordinal);
enum class Retirement { Done, More, Rescan, Failed };
Retirement retire_missing();
// These publications contain no I/O. A forced REINDEX also forbids CRC reuse.
bool ready(uint32_t date = 0);
// Enqueue the missing YYYYMMDD directories in the recorder's current scan.
constexpr size_t MAX_FOCUS_DAYS = 14;
bool focus(const uint32_t *dates, size_t count);
uint32_t wanted_day();
bool finish_day(const char *day);
// Only while a foreground report uses its already-audited dates.
void pause_remainder(bool paused);
bool remainder_paused();
bool stale();
bool failed();
void fail();
uint32_t revision();
void force_recheck();
void invalidate();
// Recorder holds SD ownership after appending one new catalog ordinal.
bool resume_append(const Entry &entry, uint16_t day);
// Recorder publications. Unknown STR inventory conservatively covers all days.
void pending_str_days(const EdfDaySet &days);
void pending_str_added(uint16_t day, bool first);
void str_committed(uint16_t day);
// Returns the covered catalog generation (zero for unknown) and excluded dates.
uint32_t append_dates(uint32_t version, size_t count, uint32_t generation, EdfDaySet &dates);
// The recorder retained both rows and presence for [0, count) from version.
// Readiness and card revisions still gate consumption of the completed inventory.
uint32_t retained_prefix(uint32_t version);
inline bool retains_prefix(uint32_t version, size_t count) {
    return count && count <= retained_prefix(version);
}
bool sidecar_count(const SdStorage::Session &session, uint32_t index, const Entry &entry,
                   SdStorage::Reader &reader, uint8_t &count);
// All ten directory entries, including sidecars unsuitable as CRC proof.
bool file_versions(const SdStorage::Session &session, const Entry &entry,
                   SdStorage::Reader &reader, Observation &out);
bool read(const SdStorage::Session &session, uint32_t index,
          const Entry &entry, Key &key, SdStorage::Reader *shared = nullptr, uint32_t date = 0,
          bool *absent = nullptr, Coverage *coverage = nullptr);

}  // namespace EdfCatalog::Sources

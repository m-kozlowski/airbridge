#pragma once

#include <functional>
#include <stddef.h>
#include <stdint.h>

#include "json_cursor.h"
#include "wifi_setup.h"

namespace SdStorage { class Session; }

namespace EdfCatalog {

enum EntryFlags : uint8_t {
    ENTRY_LIVE_COMPLETE = 1u << 0,
    ENTRY_IDENTIFICATION_READY = 1u << 1,
    ENTRY_STR_READY = 1u << 2,
};

struct Entry {
    char therapy_day[9];
    char file_prefix[16];
    uint8_t flags;
    uint32_t finalized_epoch;
    uint32_t str_digest;
    WiFiSetup::WallTime esp_start;

    bool recording_ready() const {
        constexpr uint8_t required = ENTRY_LIVE_COMPLETE |
            ENTRY_IDENTIFICATION_READY;
        return (flags & required) == required;
    }
};

struct Status {
    bool supported;
    bool ready;
    uint32_t entries;
    uint32_t generation;
    char error[48];
    uint32_t revision;
};

struct Changes {
    Status catalog;
    uint32_t indexes[32];
    uint32_t count;
};

constexpr size_t SESSION_FILE_COUNT = 5;
constexpr const char *SESSION_SUFFIXES[SESSION_FILE_COUNT] = {"BRP", "PLD", "SAD", "EVE", "CSL"};
constexpr uint32_t DEFAULT_PAGE_SIZE = 32;
constexpr uint32_t MAX_PAGE_SIZE = 64;

struct SessionMetadata {
    char therapy_day[9] = {};
    char file_prefix[16] = {};
    int64_t start_seconds = 0, end_seconds = 0;
    WiFiSetup::WallTime esp_start{};
    uint32_t file_sizes[SESSION_FILE_COUNT] = {};
    uint8_t files_mask = 0, part_mask = 0;
    bool closed = false;
};

struct StrMetadata {
    bool present = false;
    uint64_t size = 0;
    int64_t modified = 0;
    char etag[11] = {};
};

struct Page {
    SessionMetadata *sessions = nullptr;
    uint32_t count = 0;
    StrMetadata str;
    char next_cursor[25] = {};
};

enum class PageResult { Ready, Busy, Unavailable, InvalidDay, InvalidCursor, InvalidLimit };

// RAM-only, inclusive native therapy-day floor (YYYYMMDD), or nullptr for all.
// A successful snapshot, including an empty one, must be released exactly once.
// Cursor is the exclusive last day/file_prefix in the selected direction.
// Limits apply before allocation.
PageResult copy_page(const char *since, Page &out, const char *cursor = nullptr,
                     uint32_t limit = DEFAULT_PAGE_SIZE, bool descending = false);
void release_page(Page &page);
// Live updates copy a fixed-size value; closing also updates the historical row.
void publish_session(const SessionMetadata &session);
// Apply a listing from this session's own therapy directory. Unknown times
// leave only the listed numeric headers for the standby worker.
void observe_session(uint32_t index, const Entry &entry, uint8_t present,
                     const uint32_t *sizes, uint32_t start, uint32_t end);
// One EDF or STR chunk per turn. Zero continues immediately, UINT32_MAX
// waits for changed inputs. Keep the same session for an SD admission retry.
uint32_t refresh_metadata(SdStorage::Session &session, uint32_t *edf_opens = nullptr);

// EDF civil seconds minus ESP seconds for this instant. When no recorded
// session covers it, the caller uses its local timezone, not a guessed anchor.
struct ClockWindow {
    int64_t offset = 0, until = INT64_MAX;
    bool paired = false;
    uint32_t covered_samples = 0;
    int64_t recording_offset = 0;
};
bool clock_window(int64_t esp_seconds, ClockWindow &out, uint32_t samples = 1, uint32_t interval = 1);
// The same clock projection as clock_window, for one row of a specific
// catalogue generation. Empty coverage is distinct from not yet inspected.
struct Alignment {
    int64_t anchor = 0, first = 0, end = 0, offset = 0;
};
enum class AlignmentState { Ready, Pending, Unsupported };
struct AlignmentWait {
    uint32_t generation = 0, index = UINT32_MAX, notice = 0;
    bool pending() const { return index != UINT32_MAX; }
    bool signalled();
};
AlignmentState alignment(uint32_t generation, uint32_t index, Alignment &out, AlignmentWait &wait);

// Recorder/storage worker only, with SD ownership. Reloads after a filesystem
// revision (including remount); does not reconstruct a missing existing catalog.
void init();
// Data APIs also require SD ownership: stale snapshots reload before access.
bool commit(const Entry &entry);
// Recorder maintenance only, after the full current DATALOG audit.
bool retire_absent(uint32_t ordinal, uint32_t generation);
// Enumerate a single already-loaded generation. The callback only copies RAM.
using EntryVisitor = std::function<bool(uint32_t, const Entry &)>;
bool visit_loaded(uint32_t generation, EntryVisitor visit);
bool read(uint32_t index, Entry &entry);
struct MonthSpan {
    char date[7]{};
    uint32_t first = 0, end = 0, generation = 0;
    uint8_t digest[32]{};
};
// Same-prefix contiguous ordinals, backed by the verified month bank. A day
// journal in a different month needs ordinary per-session checks.
bool month_span(uint32_t ordinal, uint32_t catalog_generation, bool day_journal, MonthSpan &out);
bool month_matches(const MonthSpan &month, uint32_t catalog_generation, bool day_journal,
                   bool (*accepted)(uint32_t, void *), void *context);
enum class Lookup { Found, Missing, Unavailable };
Lookup lookup(const char *file_prefix, Entry *entry = nullptr,
              uint32_t *index = nullptr);
bool find(const char *file_prefix, Entry &entry);
// Caller releases the matching entries with Memory::free, including on errors.
bool snapshot_day(const char *day, Entry *&out, uint32_t &count);

// One catalog pass. Index only on the first requested day. A catalog
// revision invalidates both the ordering and the visited ordinals.
class DayIndex {
public:
    DayIndex() = default;
    ~DayIndex();
    DayIndex(const DayIndex &) = delete;
    DayIndex &operator=(const DayIndex &) = delete;
    bool visited(uint32_t ordinal) const;
    bool empty() const { return !count_; }
    // For descending walks, mark only the last ordinal reached for a day
    // whose sessions are all ready. Uses the loaded catalog without SD I/O.
    bool mark_first_ready(const char *day, uint32_t generation);

private:
    friend bool snapshot_day(const char *, Entry *&, uint32_t &, DayIndex *);
    enum : uint8_t { Marked = 1, Incomplete = 2 };
    bool prepare();
    uint32_t lower_bound(const char *day) const;

    uint16_t *order_ = nullptr;
    uint8_t *visited_ = nullptr;
    uint32_t count_ = 0, revision_ = 0;
};
bool snapshot_day(const char *day, Entry *&out, uint32_t &count, DayIndex *index);

// Memory-only publication; ready is false until a changed filesystem is loaded.
void get_status(Status &out);
uint32_t revision();
// False requires a full snapshot (startup or the change history was exceeded).
bool changes_since(uint32_t generation, Changes &out);

class PageCursor : private JsonCursor {
public:
    size_t read(const Page &page, char *out, size_t capacity);

private:
    bool next(const Page &page);
    uint32_t row_ = 0;
    uint8_t field_ = 0, file_ = 0;
    bool entries_ = false, files_ = false, done_ = false;
    char text_[96] = {};
};

}  // namespace EdfCatalog

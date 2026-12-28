#pragma once

#include "oxi_export_changes.h"
#include <cstddef>
#include <cstdint>
#include <type_traits>

// Private disk format of the day registry. These objects are never sent to
// HTTP clients. Both the ESP and the host tools use little-endian integers.
namespace OxiDayRegistry::V6 {
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
constexpr unsigned PageBytes = 4096, SectorBytes = 512, RowsPerLeaf = 25;
enum class Kind : uint16_t {
    Root = 1, Month, Day, DayContinuation, Blocks, Recordings, RecordingRefs,
    Bindings, PathIndex, UtcIndex, ClockIndex, EdfWindows, DayIds, UtcLeaves
};

struct Ref {
    uint32_t address = 0, generation = 0;
};
struct Envelope {
    char magic[4];
    Kind kind;
    uint16_t count;
    Ref self;
};
static_assert(sizeof(Envelope) == 16);
constexpr size_t PayloadBytes = PageBytes - sizeof(Envelope) - sizeof(uint32_t);

struct Page {
    alignas(8) uint8_t bytes[PageBytes];
    Kind invalid{}; // Scratch diagnostic, never part of the disk image.
    void init(Kind kind, Ref self, uint16_t count);
    bool put(uint16_t offset, const void *data, size_t size);
    bool get(uint16_t offset, void *data, size_t size) const;
    void finish();
    bool valid(Kind kind, Ref self) const;
    Envelope header() const;
};

// EDF days may overlap. The other day references the same immutable leaf
// and selects its own rows; it never stores another copy of those rows.
struct LeafSelection {
    Ref leaf;
    uint32_t rows;
    uint16_t owner_month;
    uint16_t reserved;
};
struct BlockRow {
    int64_t start_ms, end_ms, utc_start_ms, offset_s;
    uint32_t id, version, first, bytes, file_size, step_ms;
    uint32_t local_id, identity_key, folder_date;
    uint16_t hold_ms;
    uint8_t stride;
    char source[33], filename[41];
    uint8_t reserved[15];
};
static_assert(sizeof(BlockRow) == 160 && offsetof(BlockRow, source) == 71);
static_assert(sizeof(BlockRow) * RowsPerLeaf <= PayloadBytes);
struct RecordingRef {
    uint32_t block_id;
    uint16_t day;
    uint16_t reserved;
};
enum class RecordingType : uint8_t { Bin = 1, Live = 2, ClockFile = 3, ClockFact = 4, ExportDay = 5 };
struct RecordingRow {
    int64_t utc_start_ms, utc_end_ms;
    Ref refs;
    uint32_t file_size, folder_date, identity_key, count, bin_revision;
    uint16_t fdate, ftime;
    RecordingType type;
    char source[33], filename[41];
    uint8_t content_crc_le[4], crc_valid;
    bool same_content(const RecordingRow &b) const;
};
struct PathKey {
    uint32_t folder_date;
    char source[33], filename[41];
    uint8_t reserved[2];
    void restore(RecordingRow &row) const;
};
PathKey path_key(const RecordingRow &row);
struct MonthEntry {
    Ref month;
    uint32_t occupied_days;
    uint16_t number;
    uint16_t reserved;
};
struct Month {
    Ref day[31];
    uint16_t number, reserved;
};
struct Day {
    Ref next, id_index;
    uint16_t edf_day, selections, ids, reserved;
};
struct IdSlot {
    uint32_t id;
    uint16_t selection;
    uint8_t row, reserved;
};
struct DayIds {
    uint16_t edf_day, level;
};
struct Fence { uint32_t last_id; Ref page; };
struct IdAddress {
    uint32_t id;
    Ref leaf;
    uint16_t month;
    uint8_t row, reserved;
};
static_assert(sizeof(RecordingRef) == 8 && sizeof(RecordingRow) == 128);
static_assert(offsetof(RecordingRow, bin_revision) == 40);
static_assert(offsetof(RecordingRow, content_crc_le) == 123 && offsetof(RecordingRow, crc_valid) == 127);
constexpr unsigned RecordingsPerLeaf = PayloadBytes / sizeof(RecordingRow);
static_assert(RecordingsPerLeaf == 31);
static_assert(sizeof(MonthEntry) == 16 && sizeof(Month) == 252 && sizeof(Day) == 24);
static_assert(sizeof(LeafSelection) == 16 && sizeof(IdSlot) == 8);
static_assert(sizeof(DayIds) == 4 && sizeof(Fence) == 12 && sizeof(IdAddress) == 16);
// Incremental assembly of one segment, also for leaves shared across noon.
// A full segment is sealed and continued, not truncated.
class DaySegment {
public:
    explicit DaySegment(Page &page) : page_(page) {}
    void begin(uint16_t edf_day, Ref ref, bool continuation);
    // Reopen a CRC-checked segment in its spare slot. finish() must receive
    // the new continuation/index links if this segment belongs to a chain.
    bool edit(uint16_t edf_day, Ref current, Ref target);
    bool copy_to_unused(uint16_t edf_day, Ref current, Ref target);
    // Reopen only the spare slot already chosen for this transaction.
    bool resume(uint16_t edf_day, Ref staged, Ref published, Ref previous, uint32_t generation);
    // Drop this day's reference only. Other dates may still select the row.
    bool remove(uint32_t id);
    bool redirect(uint16_t owner_month, Ref old, const Page &blocks);
    bool tail(LeafSelection &s) const;
    enum class Added { Ok, Full, Invalid };
    Added append(const LeafSelection &s, const Page &blocks);
    bool finish(Ref next = {}, Ref id_index = {});
private:
    bool unpack(uint16_t edf_day, Ref current, Ref target);
    Page &page_;
    Day day_{};
    bool open_ = false;
};
struct Root {
    uint64_t epoch, archive_id, applied_intent;
    uint32_t version, high_id, edf_generation, month_count;
    Ref bindings, paths, utc, clocks, edf_windows;
    MonthEntry months[128];
    Ref clock_files; // Separate path tree; clock observations do not have sample blocks.
    // 1/2 described the retired flat oximetry tree. Never reuse its
    // metadata proof for the monthly originals namespace.
    enum : uint32_t { DirectoryEntries = 3, IndexedClocks = 4 };
    uint32_t inventory_format, zone_crc, csv_rules;
    Ref export_days;
    // Tail of the same on-disk root page, not part of each in-memory root.
    static constexpr unsigned ExportChangesOffset = 2160;
    enum class Install { Stored, OutsideWindow, Invalid };
    Install set_month(MonthEntry entry);
    const MonthEntry *month(uint16_t number) const;
};
static_assert(std::is_trivially_copyable_v<Root> && offsetof(Root, clock_files) == 2128 &&
              offsetof(Root,csv_rules) == 2144 && sizeof(Root) == Root::ExportChangesOffset &&
              Root::ExportChangesOffset + sizeof(OxiExport::Changes) <= PayloadBytes);

// Slot numbers refer to physical pages in this file, never global block
// ordinals. Generation modulo three is not a slot selector for sparse edits.
bool spare(uint32_t logical, uint32_t generation, Ref current, Ref previous, Ref &out);
bool write_page(int fd, const Page &page);
bool read_page(int fd, Kind kind, Ref ref, Page &page, bool *invalid = nullptr);
// Writer-side lookup by the original path. The tree lives in one index file;
// the only visible head is Root::paths. Scratch pages belong to ring_csv.
class RecordingIndex {
public:
    RecordingIndex(Page &node, Page &split, bool *capacity = nullptr)
        : node_(node), split_(split), capacity_(capacity) {}
    enum class Lookup { Found, Missing, Error };
    Lookup find(int fd, Ref head, RecordingRow &key, bool *cached = nullptr) const;
    // Nearest key strictly before or after the supplied key.
    static Lookup adjacent(int fd, Ref head, RecordingRow &key, bool earlier, Page &page, bool &cached);
    // 7,300 recording rows at the five-year workload: up to two branch
    // levels, followed by a leaf. Do not publish a tree the cursor cannot walk.
    static constexpr unsigned BranchLevels = 2;
    template<unsigned Levels> struct Ancestors {
        struct Parent { Ref ref; unsigned slot; } parents[Levels];
        unsigned depth = 0;
    };
    using Trail = Ancestors<BranchLevels>;
    struct LeafCursor {
        struct Level { Ref children[46]; uint8_t at, count; } levels[BranchLevels];
        Ref root{};
        unsigned depth = 0;
        void reset() { root = {}; depth = 0; }
    };
    // First call seeks strictly after key. At each leaf end pass its last
    // key. Only unvisited child addresses survive a yield, never a file handle.
    Lookup next_leaf(int fd, Ref head, const RecordingRow &key, LeafCursor &cursor, unsigned &slot) const;
    static int compare(const RecordingRow &a, const RecordingRow &b);
    bool store(int fd, Ref published, uint32_t generation, Ref &staging, const RecordingRow &row);
    // With source_tail, remove this source's remaining rows on the same leaf.
    bool erase(int fd, Ref published, uint32_t generation, Ref &staging, const RecordingRow &key,
               bool source_tail = false, const RecordingRow *before = nullptr);
    // Links are emitted in original block order and then EDF day order.
    using NextLink = bool (*)(void *, RecordingRef &);
    bool store_links(int fd, uint32_t generation, const RecordingRow *prior, RecordingRow &row,
                     NextLink next, void *context);
    bool read_links(int fd, const RecordingRow &row, uint32_t offset, Page &page) const;
    static constexpr unsigned LinksPerPage = (PayloadBytes - sizeof(Ref)) / sizeof(RecordingRef);
private:
    Page &node_, &split_;
    bool *capacity_;
};

// UTC entries identify originals, not chart blocks. The link group is
// unique to a recording within a sealed generation, including equal starts.
struct Interval {
    int64_t start, end;
    uint32_t token, folder_date, binding;
    RecordingType type;
    char source[33], filename[41];
    uint8_t reserved;
    static Interval from(const RecordingRow &row);
};
static_assert(sizeof(Interval) == 104);
class UtcIndex {
public:
    using Lookup = RecordingIndex::Lookup;
    static constexpr unsigned Levels = 7;
    struct Position {
        int64_t previous_end = INT64_MIN, next_start = INT64_MAX;
        Ref page{}, root{};
    };
    struct Cursor : Position {
        // Keep the fences within the existing cursor budget by packing the
        // resume slots separately from the page references.
        Ref parents[Levels]{};
        uint8_t slots[Levels]{}, depth = 0, slot = 0;
        bool fresh = true, ended = false, reload = false, leaf = false;

        // Start another interval, even after an early match. Set reload
        // if the scratch page was released between calls.
        void restart() { fresh = true; ended = false; }
        Position saved_leaf() const {
            if (leaf) return *this;
            return {};
        }
        void resume_leaf(const Position &saved, bool resident) {
            *this = Cursor{saved};
            leaf = page.generation != 0;
            reload = !resident;
        }
    };
    static_assert(sizeof(Cursor) <= 112);
    struct Reader {
        int fd;
        int (*open)(void *) = nullptr;
        void *context = nullptr;
    };
    UtcIndex(Page &page, Page &split) : page_(page), split_(split) {}
    bool update(int fd, uint32_t generation, Ref &head, const Interval &value, bool remove);
    // The caller closes reader.fd if a page read opened it.
    static Lookup next(Reader &reader, Ref head, int64_t start, int64_t end, Cursor &cursor, Page &page, Interval &out);
private:
    Page &page_, &split_;
};
// Update the staging root only. All date changes in one month share its
// spare slot until the caller syncs the month file and publishes the root.
Root::Install stage_day_link(int fd, const Root &current, const Root &previous, Root &staging,
                             uint32_t generation, uint16_t month, unsigned day, Ref head, Page &scratch);

// Edit one canonical leaf. The caller supplies the references reachable
// from G and G-1, including selections by a neighbouring EDF day.
// Existing row slots never move; a new ID goes in the next unused slot.
class BlockLeaf {
public:
    explicit BlockLeaf(Page &page) : page_(page) {}
    bool open(int fd, uint32_t logical, uint32_t generation, Ref current, Ref previous);
    // Extend an already checked tail. A page from this transaction is
    // private; a published tail must move away from both pinned copies.
    bool extend_loaded(Ref tail, uint32_t generation, Ref previous);
    bool put(unsigned slot, const BlockRow &row);
    bool finish(int fd, Ref &out);
private:
    Page &page_;
    Ref current_{}, target_{};
    bool dirty_ = false;
};

struct Seal {
    uint64_t epoch = 0, archive = 0;
    Ref root;
    uint32_t root_crc = 0;
};
enum class Open { Ready, Missing, Error };
// Missing includes a torn first publication; I/O errors are never evidence
// that a previously referenced slot is free to overwrite.
Open read_seals(int fd, Seal &latest, Seal &previous);
bool read_root(int fd, const Seal &seal, Page &page);
// Caller supplies its two page buffers; no page-sized automatic allocation
// or open directory handle lives in the HTTP, scanner or SD worker stack.
using LoadPage = bool (*)(void *, uint16_t month, Ref ref, Kind kind, Page &out);
using VisitBlock = bool (*)(void *, const BlockRow &row);
struct DayReader {
    Page &directory, &leaf;
    LoadPage load;
    void *storage;
    bool visit(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
               VisitBlock emit, void *context) const;
    enum class Lookup { Found, Missing, Error };
    struct MonthView { uint32_t generation; MonthEntry entry; };
    // Bound to the same sealed root and scratch pages for its entire walk.
    struct Cursor {
        Ref segment{};
        Day header{};
        uint32_t remaining = 0;
        uint16_t selection = 0, date = 0;
        bool started = false;
    };
    Lookup next(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
                Cursor &cursor, BlockRow &row) const;
    Lookup next(const MonthView &month, unsigned date, uint16_t day, Cursor &cursor, BlockRow &row) const;
    Lookup find(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
                uint32_t id, BlockRow &row) const;
    Lookup find(const MonthView &month, unsigned date, uint16_t day, uint32_t id, BlockRow &row) const;
private:
    Lookup locate(const Page &root, uint16_t month, MonthView &out) const;
    Lookup open_day(const MonthView &month, unsigned date, Ref &ref) const;
    bool fetch(uint32_t generation, uint16_t owner, Ref ref, Kind kind, Page &out) const;
};
// The writer has finished staging all month files. It must sync those files
// before this function writes the root and then the alternate seal sector.
using SyncChildren = bool (*)(void *);
bool publish(int root_fd, int seal_fd, const Seal &next, const Page &root,
             SyncChildren sync_children, void *context);
}

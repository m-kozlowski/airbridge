#pragma once

#include "report_oximetry.h"
#include "oxi_registry_pages.h"

namespace ReportOximetry { void index_damaged(Identity archive, OxiDayRegistry::V6::Kind kind); }
namespace EdfCatalog { struct Status; struct AlignmentWait; }
namespace O2Ring { struct Recording; }

namespace OxiDayRegistry {
enum class Scratch { Clocks, Inventory, ExportCount };
bool scratch_io(const SdStorage::Session &sd, Scratch table, bool write,
                uint64_t offset, void *data, size_t bytes, bool truncate_first = true);
bool clear_scratch(const SdStorage::Session &sd);
bool clear_count_scratch(const SdStorage::Session &sd);

// Private to a scan, never reopened across boots. Short inputs stay in the
// first page. Spilled pages can be reread after yielding the SD session.
template<class T, size_t N> struct ScanPage {
    T data[N]{};
    size_t base = 0, used = 0, count = 0;
    bool dirty = false;

    bool flush(const SdStorage::Session &sd, Scratch table) {
        if (dirty && !scratch_io(sd, table, true, offset(base), data, used * sizeof(T))) return false;
        dirty = false;
        return true;
    }
    bool append(const SdStorage::Session &sd, Scratch table, const T *p, size_t n) {
        // A lookup can leave the cursor before a partially filled tail page.
        if (n && base + used != count && count % N) {
            T tail{};
            if (!read(sd, table, count - 1, &tail, 1)) return false;
        }
        while (n) {
            if (used == N) {
                if (!flush(sd, table)) return false;
                base = count; used = 0;
            }
            const size_t take = std::min(n, N - used);
            std::copy_n(p, take, data + used);
            used += take; count += take; p += take; n -= take; dirty = true;
        }
        return true;
    }
    bool read(const SdStorage::Session &sd, Scratch table, size_t index, T *out, size_t n) {
        if (index > count || n > count - index) return false;
        while (n) {
            if (index < base || index >= base + used) {
                if (!flush(sd, table)) return false;
                const auto first = index / N * N, size = std::min(N, count - first);
                used = 0;
                if (!scratch_io(sd, table, false, offset(first), data, size * sizeof(T))) return false;
                base = first; used = size;
            }
            const size_t take = std::min(n, base + used - index);
            std::copy_n(data + (index - base), take, out);
            index += take; out += take; n -= take;
        }
        return true;
    }
private:
    static uint64_t offset(size_t index) { return uint64_t(index / N) * (sizeof(data) + sizeof(uint32_t)); }
};

// One result of the archive's identity rules per distinct ring identity.
// The wire fields are zero-padded strings; no per-block alias is persisted.
struct DeviceBinding {
    char source[33]{}, peer[17]{}, serial[33]{}, device[39]{};
    template<class Key> int compare(const Key &key) const {
        if (int c = strcmp(source, key.source)) return c;
        if (int c = strcmp(peer, key.peer)) return c;
        return strcmp(serial, key.serial);
    }
};

// Read the prior descriptor from a canonical day, never by scan ordinal.
using PriorBlock = bool (*)(void *, V6::RecordingRef, V6::BlockRow &);
bool stage_recording_index(V6::RecordingIndex &index, int fd, const V6::Root &published, uint32_t generation,
                           V6::Root &staging, ReportOximetry::Parts &parts, uint32_t identity_key,
                           bool samples_changed, V6::Page &links_page, PriorBlock load, void *context,
                           V6::RecordingRow *replaced = nullptr, bool *unchanged = nullptr,
                           const V6::RecordingRow *walked = nullptr, V6::RecordingRow *stored = nullptr,
                           bool reconstruct = false);
bool stage_block(V6::BlockLeaf &leaf, unsigned slot, const ReportOximetry::Part &part, uint32_t identity_key);
bool restore_block(const V6::BlockRow &row, const DeviceBinding *binding, ReportOximetry::Part &out);

struct PageDamage {
    V6::Kind kind{};
    uint16_t day = 0;
    bool rebuild() const {
        return kind == V6::Kind::PathIndex || kind == V6::Kind::RecordingRefs || kind == V6::Kind::Bindings;
    }
};
class ReportDay {
public:
    PageDamage damage{};
    V6::DayReader::Lookup read(const SdStorage::Session &sd, const V6::DayReader::MonthView &month,
                               V6::Ref bindings, unsigned date, uint16_t day, uint32_t id,
                               ReportOximetry::Part &out);
    static unsigned month_number(uint16_t day, unsigned &date);
private:
    V6::Page directory_, leaf_, bindings_;
    V6::DayReader::Cursor cursor_{};
};

class ExportCatalog {
public:
    using Lookup = V6::RecordingIndex::Lookup;
    struct FreePage { void operator()(V6::Page *p) const { aircannect::Memory::free(p); } };
    using PagePtr = std::unique_ptr<V6::Page, FreePage>;
    bool open(const SdStorage::Session &sd, ReportOximetry::Identity expected);
    void release_pages(V6::UtcIndex::Cursor &cursor);
    void swap_utc_page(PagePtr &page) { utc_page_.swap(page); }
    // Resume with the last returned original. Order matches the export
    // receipts: source ascending, folder date descending, filename ascending.
    // Stop before crossing a source that still has older dates to visit.
    Lookup after(const SdStorage::Session &sd, V6::RecordingRow &key, ReportOximetry::Original &out,
                 uint32_t first = 0, uint32_t last = UINT32_MAX, const char *through_source = nullptr);
    Lookup in_day(const SdStorage::Session &sd, const OxiExport::Day &day,
                  V6::RecordingRow &key, ReportOximetry::Original &out);
    Lookup overlap(const SdStorage::Session &sd, V6::UtcIndex::Cursor &cursor, int64_t from, int64_t to,
                   ReportOximetry::Original &out, uint32_t &token);
private:
    static bool ensure_page(PagePtr &page);
    bool resolve(fs::FS &fs, const V6::Interval &interval, ReportOximetry::Original &out);
    PagePtr path_page_, utc_page_;
    V6::Ref paths_{}, utc_{}, bindings_{};
    ReportOximetry::Identity archive_{};
    DeviceBinding binding_{};
    uint32_t binding_key_ = 0;
    bool cached_path_ = false;
};

struct SourceUsage {
    char source[33]{};
    uint16_t ring_number = 0;
    uint32_t binding = 0, recordings = 0, newest_count = 0;
    int64_t newest = 0;
};

struct ClockSource {
    bool serial, conflicting_peers = false, candidates_complete = false, tied = false;
    char peer[18]{};
};
struct ClockChoice {
    int64_t when = 0, delta = 0;
    char peer[18]{};
};
struct Append;
// A borrowed view of ring_csv's transaction, with no page buffers of its own.
struct RingClocks {
    Append &tx;
    using Select = ReportOximetry::ClockSelection;
    uint8_t *json_buffer(size_t length);
    bool source(const char *name, ClockSource &value, bool &found, bool write);
    bool forget(const char *source);
    bool erase_source(const char *source);
    bool listed(const char *source, size_t count, const std::function<const char *(size_t)> &name,
                const std::function<void(size_t,const ClockChoice &)> &apply);
    bool observe(OxiArchive::Turn &sd, const char *source, ClockSource &identity,
                 const ClockChoice &fact, std::string_view ids);
    bool choose(const char *source, const char *id, int64_t local, int64_t wall, ClockChoice &out,
                bool &listed, bool *first_in_time=nullptr);
    bool candidates(const char *source,size_t count,const std::function<const O2Ring::Recording *(size_t)> &at);
    bool first_selection(const SdStorage::Session &sd, const char *source, std::string_view file, bool &first);
    bool select(OxiArchive::Turn &sd, const char *source, const ClockChoice &fact,
                std::string_view ids, const Select &visit);
};

// Fold the original traversal into two ordered key ranges. Older FileLists
// can repeat or arrive out of order; only the earliest listed winner counts.
struct ClockFold {
    RingClocks &index;
    const char *source;
    ClockSource &identity;
    struct Entry {
        ClockChoice fact;
        // A 14-digit ID or millisecond timestamp leaves a byte for the
        // original position and group. Keep all 96 rows within 4608 bytes.
        uint64_t key : 56;
        uint64_t order : 7;
        uint64_t listed : 1;
    };
    Entry rows[96];
    static_assert(sizeof(Entry) <= 48 && sizeof(rows) / sizeof(Entry) <= 128);
    unsigned used=0;
    uint64_t high[2]{UINT64_MAX,UINT64_MAX};
    bool observe(OxiArchive::Turn &sd, const ClockChoice &fact, std::string_view ids);
    bool flush(OxiArchive::Turn &sd, bool finish);
};

// ring_csv's transaction. Only commit() publishes the staged paths and dates.
struct Append {
    V6::Root current{}, previous{}, next{};
    V6::Seal seal{}, older{};
    V6::Page node, split, leaf;
    V6::DayReader::Cursor checked_day{};
    // Month numbers start at 1970; a uint16_t EDF day spans <180 years.
    uint8_t dirty_months[180 * 12 / 8]{};
    OxiArchive::Items<DeviceBinding> bindings;
    OxiArchive::Items<SourceUsage> usage;
    bool recount = false, intent_full = false, verified_epoch = false, usb_pending = false;
    struct Scope : SdStorage::OximetryChange {
        uint8_t mask;
        bool remove_tree = false;
        bool reset_clocks = false;
        bool clock_file() const { return strlen(day)==6; }
        int16_t move = 0; // Paired offsets in the unapplied suffix: from (-), to (+).
    };
    OxiArchive::Items<Scope> forced;
    bool force(Scope scope);
    bool new_clock_entry(const Scope &scope, bool &added);
    bool renamed_timestamp(const ReportOximetry::Recording &file, bool &mismatch);
    enum class Difference { Added, Changed, Removed };
    bool inventory(bool clocks, const char *source,
                   const std::function<bool(const V6::RecordingRow &, Difference)> &changed,
                   bool exports = false, const char *only_day = "");
    // With candidates, compare sealed and current clock windows and collect
    // intersecting BINs. Without it, initialize the map after a full scan.
    bool clock_windows(const EdfCatalog::Status &catalog, ScanPage<Scope,8> *candidates);
    EdfCatalog::AlignmentWait *metadata_wait = nullptr;
    bool *capacity_failed = nullptr;
    OxiExport::Changes published_changes, export_changes;
    bool export_full = false, exports_inventoried = false, export_projection_failed = false;
    uint32_t export_files = 0, export_unknown = 0, export_inventory_files = 0;
    void export_path(const char *path);
    bool finish_exports(bool cold);
    bool note(const char *source, uint32_t binding, int64_t utc, bool add);
    bool finish_usage(OxiArchive::Turn &sd);
    PageDamage failure() const;
    bool bindings_dirty = false, utc_dirty = false;
    PageDamage damage{}, repairing{};
    const V6::RecordingRow *repair_row = nullptr;
    using Reparse = std::function<bool(const V6::RecordingRow &, const ReportOximetry::VisitRecording &)>;
    bool repair(OxiArchive::Turn &sd, PageDamage fault, const Reparse &parse);
    bool covers(uint16_t day) const;
    struct Sweep {
        V6::RecordingRow cursor{};
        V6::RecordingIndex::LeafCursor walk{};
        V6::Page page;
        unsigned slot = 0, count = 0;
        bool positioned = false, ended = false;
        void reset(const SdStorage::OximetryChange &after = {}) {
            walk.reset(); cursor = {}; count = slot = 0; positioned = ended = false;
            strlcpy(cursor.source,after.source,sizeof(cursor.source));
            cursor.folder_date = strtoul(after.day,nullptr,10);
        }
    } sweep[2];
    bool reconcile(OxiArchive::Turn &sd, unsigned kind, const SdStorage::OximetryChange &scope,
                   const ReportOximetry::Recording *next_recording, bool *retained_by_entry = nullptr,
                   const V6::RecordingRow **matched = nullptr);
    bool start(const SdStorage::Session &sd, ReportOximetry::Identity expected, bool *capacity_failed,
               PageDamage requested = {}, uint64_t request_archive = 0);
    bool rebind_ring(const SdStorage::Session &sd, const V6::RecordingRow &prior,
                     const ReportOximetry::Recording &clock, ReportOximetry::Parts &parts);
    bool add(const SdStorage::Session &sd, ReportOximetry::Parts &parts, uint32_t binding, bool changed,
             const V6::RecordingRow *walked);
    bool write_blocks(fs::FS &fs, ReportOximetry::Parts &parts, uint32_t binding);
    bool erase(const SdStorage::Session &sd, const SdStorage::OximetryChange &file);
    bool commit(const SdStorage::Session &sd, uint32_t ring_files, uint32_t live_files,
                const uint32_t *edf_revision, ReportOximetry::Identity &result);
};
}
namespace ReportOximetry {
OxiDayRegistry::RingClocks *scan_clocks();
}

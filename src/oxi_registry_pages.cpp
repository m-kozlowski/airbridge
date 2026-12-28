#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_registry_pages.h"
#include "oxi_restart_probe.h"
#include "crc.h"
#include <algorithm>
#include <climits>
#include <cstring>
#include <initializer_list>
#include <sys/stat.h>
#include <unistd.h>

namespace OxiDayRegistry::V6 {
namespace {
struct Sector {
    char magic[8];
    uint64_t epoch, archive;
    Ref root;
    uint32_t root_crc;
    uint8_t reserved[SectorBytes - 40];
    uint32_t crc;
};
static_assert(sizeof(Sector) == SectorBytes && offsetof(Sector, crc) == SectorBytes - 4);

bool position(int fd, uint64_t offset) {
    return offset <= INT32_MAX && ::lseek(fd, off_t(offset), SEEK_SET) == off_t(offset);
}
uint32_t checksum(const Page &page) {
    uint32_t crc;
    memcpy(&crc, page.bytes + PageBytes - sizeof(crc), sizeof(crc));
    return crc;
}
bool same(Ref a, Ref b) {
    return a.address == b.address && a.generation == b.generation;
}
bool valid_block(const BlockRow &row) {
    return row.id && row.version && row.end_ms > row.start_ms &&
           memchr(row.source, 0, sizeof(row.source)) && memchr(row.filename, 0, sizeof(row.filename));
}
template<class T> unsigned page_lower_bound(const Page &page, unsigned offset, unsigned count,
                                            uint32_t id, uint32_t T::*key, T &entry) {
    if (offset > PayloadBytes || count > (PayloadBytes - offset) / sizeof(T)) return count + 1;
    unsigned lo = 0, hi = count;
    while (lo < hi) {
        const auto mid = lo + (hi - lo) / 2;
        page.get(offset + mid * sizeof(T), &entry, sizeof(T));
        if (entry.*key < id) lo = mid + 1;
        else hi = mid;
    }
    if (lo != count) page.get(offset + lo * sizeof(T), &entry, sizeof(T));
    return lo;
}
bool root_fields(const Page &page, const Seal &seal) {
    uint64_t epoch, archive;
    uint32_t months;
    return page.get(offsetof(Root, epoch), &epoch, sizeof(epoch)) && epoch == seal.epoch &&
           page.get(offsetof(Root, archive_id), &archive, sizeof(archive)) && archive == seal.archive &&
           page.get(offsetof(Root, month_count), &months, sizeof(months)) && months <= 128 &&
           months == page.header().count;
}
}

Root::Install Root::set_month(MonthEntry e) {
    if (!e.month.generation || (e.occupied_days >> 31) || month_count > 128) return Install::Invalid;
    auto *end = months + month_count;
    auto *pos = std::lower_bound(months, end, e.number,
                                 [](const MonthEntry &m, uint16_t key) { return m.number < key; });
    if (pos != end && pos->number == e.number) {
        *pos = e;
        return Install::Stored;
    }
    if (month_count == 128) {
        if (pos == months) return Install::OutsideWindow;
        std::move(months + 1, pos, months);
        pos[-1] = e;
    } else {
        std::move_backward(pos, end, end + 1);
        *pos = e;
        ++month_count;
    }
    return Install::Stored;
}
const MonthEntry *Root::month(uint16_t number) const {
    if (month_count > 128) return nullptr;
    const auto *end = months + month_count;
    const auto *p = std::lower_bound(months, end, number,
                                     [](const MonthEntry &m, uint16_t n) { return m.number < n; });
    return p != end && p->number == number ? p : nullptr;
}

Envelope Page::header() const {
    Envelope e;
    memcpy(&e, bytes, sizeof(e));
    return e;
}
void Page::init(Kind kind, Ref self, uint16_t count) {
    invalid = {};
    memset(bytes, 0, sizeof(bytes));
    Envelope e{{'O','X','P','6'}, kind, count, self};
    memcpy(bytes, &e, sizeof(e));
}
bool Page::put(uint16_t offset, const void *data, size_t size) {
    if (offset > PayloadBytes || size > PayloadBytes - offset) return false;
    memcpy(bytes + sizeof(Envelope) + offset, data, size);
    return true;
}
bool Page::get(uint16_t offset, void *data, size_t size) const {
    if (offset > PayloadBytes || size > PayloadBytes - offset) return false;
    memcpy(data, bytes + sizeof(Envelope) + offset, size);
    return true;
}
void Page::finish() {
    const auto crc = crc32_ieee(bytes, PageBytes - 4);
    memcpy(bytes + PageBytes - 4, &crc, sizeof(crc));
}
bool Page::valid(Kind kind, Ref self) const {
    const auto e = header();
    return self.generation && same(e.self, self) && e.kind == kind && !memcmp(e.magic, "OXP6", 4) &&
           checksum(*this) == crc32_ieee(bytes, PageBytes - 4);
}

void DaySegment::begin(uint16_t edf_day, Ref ref, bool continuation) {
    day_ = {};
    day_.edf_day = edf_day;
    page_.init(continuation ? Kind::DayContinuation : Kind::Day, ref, 0);
    open_ = ref.generation != 0;
}
bool DaySegment::edit(uint16_t edf_day, Ref current, Ref target) {
    return current.address / 3 == target.address / 3 && copy_to_unused(edf_day, current, target);
}
bool DaySegment::copy_to_unused(uint16_t edf_day, Ref current, Ref target) {
    open_ = false;
    return target.generation > current.generation && current.address != target.address &&
           unpack(edf_day, current, target);
}
bool DaySegment::resume(uint16_t edf_day, Ref staged, Ref published, Ref previous, uint32_t generation) {
    open_ = false;
    Ref expected;
    return spare(staged.address / 3, generation, published, previous, expected) &&
           same(expected, staged) && unpack(edf_day, staged, staged);
}
bool DaySegment::unpack(uint16_t edf_day, Ref current, Ref target) {
    open_ = false;
    auto h = page_.header();
    if ((h.kind != Kind::Day && h.kind != Kind::DayContinuation) ||
        !page_.valid(h.kind, current) || !page_.get(0, &day_, sizeof(day_)) ||
        day_.edf_day != edf_day || day_.selections != h.count) return false;
    const size_t end = sizeof(day_) + day_.selections * sizeof(LeafSelection);
    const size_t bytes = day_.ids * sizeof(IdSlot);
    if (end + bytes > PayloadBytes) return false;
    auto *payload = page_.bytes + sizeof(h);
    memmove(payload + PayloadBytes - bytes, payload + end, bytes);
    h.self = target;
    memcpy(page_.bytes, &h, sizeof(h));
    open_ = true;
    return true;
}

bool DaySegment::remove(uint32_t id) {
    if (!open_ || !id) return false;
    auto *payload = page_.bytes + sizeof(Envelope);
    auto *ids = payload + PayloadBytes - day_.ids * sizeof(IdSlot);
    IdSlot slot{};
    const auto lo = page_lower_bound(page_, ids - payload, day_.ids, id, &IdSlot::id, slot);
    if (lo >= day_.ids || slot.id != id) return false;
    LeafSelection s;
    const auto off = sizeof(Day) + slot.selection * sizeof(s);
    if (slot.selection >= day_.selections || slot.row >= RowsPerLeaf ||
        !page_.get(off, &s, sizeof(s)) || !(s.rows & (1u << slot.row))) {
        open_ = false;
        return false;
    }
    memmove(ids + sizeof(slot), ids, lo * sizeof(slot));
    ids += sizeof(slot);
    --day_.ids;
    s.rows &= ~(1u << slot.row);
    if (s.rows) return page_.put(off, &s, sizeof(s));

    memmove(payload + off, payload + off + sizeof(s), (day_.selections-slot.selection-1) * sizeof(s));
    --day_.selections;
    for (unsigned i = 0; i < day_.ids; ++i) {
        IdSlot other;
        auto *pos = ids + i * sizeof(other);
        memcpy(&other, pos, sizeof(other));
        if (other.selection == slot.selection) { open_ = false; return false; }
        if (other.selection > slot.selection) {
            --other.selection;
            memcpy(pos, &other, sizeof(other));
        }
    }
    return true;
}

bool DaySegment::tail(LeafSelection &s) const {
    s = {};
    return open_ && (!day_.selections ||
        page_.get(sizeof(Day) + (day_.selections - 1) * sizeof(s), &s, sizeof(s)));
}

bool DaySegment::redirect(uint16_t owner_month, Ref old, const Page &blocks) {
    const auto h = blocks.header();
    if (!open_ || !old.generation || h.kind != Kind::Blocks || !h.count || h.count > RowsPerLeaf ||
        h.self.generation != page_.header().self.generation || h.self.generation <= old.generation ||
        h.self.address / 3 != old.address / 3 || h.self.address == old.address) return false;
    bool found = false;
    for (unsigned i = 0; i < day_.selections; ++i) {
        const auto offset = sizeof(Day) + i * sizeof(LeafSelection);
        LeafSelection s;
        if (!page_.get(offset, &s, sizeof(s))) return false;
        if (s.owner_month != owner_month || !same(s.leaf, old)) continue;
        if (!s.rows || s.rows >> h.count) { open_ = false; return false; }
        uint32_t checked = 0;
        for (unsigned j = 0; j < day_.ids; ++j) {
            IdSlot slot;
            page_.get(PayloadBytes - (day_.ids - j) * sizeof(slot), &slot, sizeof(slot));
            if (slot.selection != i) continue;
            uint32_t id;
            if (slot.row >= h.count || !blocks.get(slot.row * sizeof(BlockRow) + offsetof(BlockRow, id), &id, sizeof(id)) ||
                !slot.id || slot.id != id) { open_ = false; return false; }
            checked |= uint32_t(1) << slot.row;
        }
        if (checked != s.rows) { open_ = false; return false; }
        s.leaf = h.self;
        page_.put(offset, &s, sizeof(s));
        found = true;
    }
    return found;
}
DaySegment::Added DaySegment::append(const LeafSelection &s, const Page &blocks) {
    const auto e = blocks.header();
    if (!open_ || !s.rows || !s.leaf.generation || s.leaf.generation > page_.header().self.generation ||
        e.kind != Kind::Blocks || !same(s.leaf, e.self) ||
        e.count > RowsPerLeaf || s.rows >> e.count) return Added::Invalid;
    const auto count = __builtin_popcount(s.rows);
    LeafSelection last{};
    const bool join = day_.selections &&
        page_.get(sizeof(Day) + (day_.selections - 1) * sizeof(s), &last, sizeof(last)) &&
        last.owner_month == s.owner_month && same(last.leaf, s.leaf) &&
        last.rows < (s.rows & -s.rows);
    const auto selection = uint16_t(day_.selections - unsigned(join));
    const auto front = sizeof(Day) + (selection + 1) * sizeof(s);
    if (front + (day_.ids + count) * sizeof(IdSlot) > PayloadBytes) return Added::Full;
    auto *payload = page_.bytes + sizeof(Envelope);
    for (uint32_t bits = s.rows; bits; bits &= bits - 1) {
        const unsigned row = __builtin_ctz(bits);
        uint32_t id;
        if (!blocks.get(row * sizeof(BlockRow) + offsetof(BlockRow, id), &id, sizeof(id)) || !id) {
            open_ = false;
            return Added::Invalid;
        }
        auto *tail = payload + PayloadBytes - day_.ids * sizeof(IdSlot);
        IdSlot slot;
        const auto lo = page_lower_bound(page_, tail - payload, day_.ids, id, &IdSlot::id, slot);
        if (lo > day_.ids || (lo < day_.ids && slot.id == id)) { open_ = false; return Added::Invalid; }
        IdSlot put{id, selection, uint8_t(row), 0};
        memmove(tail - sizeof(put), tail, lo * sizeof(put));
        memcpy(tail - sizeof(put) + lo * sizeof(put), &put, sizeof(put));
        ++day_.ids;
    }
    LeafSelection combined = s;
    if (join) combined.rows |= last.rows;
    page_.put(front - sizeof(s), &combined, sizeof(combined));
    if (!join) ++day_.selections;
    return Added::Ok;
}
bool DaySegment::finish(Ref next, Ref id_index) {
    if (!open_) return false;
    open_ = false;
    const auto h = page_.header();
    if ((day_.next.generation && !next.generation) ||
        (day_.id_index.generation && id_index.generation != h.self.generation) ||
        next.generation > h.self.generation || id_index.generation > h.self.generation ||
        (next.generation && next.address / 3 <= h.self.address / 3) ||
        (next.generation && !id_index.generation && h.kind == Kind::Day)) return false;
    day_.next = next; day_.id_index = id_index;
    auto *payload = page_.bytes + sizeof(Envelope);
    const auto end = sizeof(day_) + day_.selections * sizeof(LeafSelection);
    const auto bytes = day_.ids * sizeof(IdSlot);
    memmove(payload + end, payload + PayloadBytes - bytes, bytes);
    memset(payload + end + bytes, 0, PayloadBytes - end - bytes);
    page_.put(0, &day_, sizeof(day_));
    memcpy(page_.bytes + offsetof(Envelope, count), &day_.selections, sizeof(day_.selections));
    page_.finish();
    return true;
}

bool spare(uint32_t logical, uint32_t generation, Ref current, Ref previous, Ref &out) {
    const uint64_t base = uint64_t(logical) * 3;
    if (!generation || (base + 3) * PageBytes > INT32_MAX) return false;
    for (auto ref : {current, previous}) {
        if (ref.generation && (ref.address / 3 != logical || ref.generation >= generation)) return false;
    }
    for (uint32_t slot = base; slot < base + 3; ++slot) {
        if ((current.generation && slot == current.address) ||
            (previous.generation && slot == previous.address)) continue;
        out = {slot, generation};
        return true;
    }
    return false;
}
bool write_page(int fd, const Page &page) {
    const auto ref = page.header().self;
    return ref.generation && position(fd, uint64_t(ref.address) * PageBytes) &&
           ::write(fd, page.bytes, PageBytes) == PageBytes;
}
template<class Check>
static bool checked_read(int fd, Kind kind, Ref ref, Page &page, Check check) {
    page.invalid = {};
    if (!position(fd, uint64_t(ref.address) * PageBytes)) return false;
    const auto n = ::read(fd, page.bytes, PageBytes);
#ifdef AB_OXI_RESTART_PROBE
    if (auto *p = OxiRestartProbe::current(); p && n > 0) p->bytes += n;
#endif
    if (n < 0) return false;
    if (n == PageBytes && check()) return true;
    page.invalid = kind;
    return false;
}
bool read_page(int fd, Kind kind, Ref ref, Page &page, bool *invalid) {
    const bool ok = checked_read(fd,kind,ref,page,[&] { return page.valid(kind,ref); });
    if (invalid) *invalid = page.invalid != Kind{};
    return ok;
}

PathKey path_key(const RecordingRow &r) {
    PathKey key{};
    key.folder_date = r.folder_date;
    memcpy(key.source, r.source, sizeof(key.source));
    memcpy(key.filename, r.filename, sizeof(key.filename));
    return key;
}

void PathKey::restore(RecordingRow &row) const {
    row = {};
    row.folder_date = folder_date;
    memcpy(row.source, source, sizeof(source));
    memcpy(row.filename, filename, sizeof(filename));
}

namespace {
struct PathBranch {
    PathKey lower;
    Ref child;
};
static_assert(sizeof(PathKey) == 80 && sizeof(PathBranch) == 88);
constexpr unsigned PriorOffset = PayloadBytes - sizeof(Ref);
static_assert(RecordingsPerLeaf == PriorOffset / sizeof(RecordingRow));

template<class A, class B> int path_order(const A &a, const B &b) {
    if (int n = strncmp(a.source, b.source, sizeof(a.source))) return n;
    if (a.folder_date != b.folder_date) return a.folder_date < b.folder_date ? -1 : 1;
    return strncmp(a.filename, b.filename, sizeof(a.filename));
}
const PathKey &path_key(const PathBranch &b) { return b.lower; }

bool load_path(int fd, Ref ref, Page &page) {
    return ref.generation && checked_read(fd,Kind::PathIndex,ref,page,[&] {
        const auto h = page.header();
        const unsigned width = h.kind == Kind::Recordings ? sizeof(RecordingRow) : sizeof(PathBranch);
        return (h.kind == Kind::Recordings || h.kind == Kind::PathIndex) && h.count && h.count <= PriorOffset / width &&
               page.valid(h.kind, ref);
    });
}

template<class T, class Compare> unsigned lower_slot(const Page &p, T &row, Compare compare, bool &equal, unsigned lo=0) {
    unsigned hi = p.header().count;
    while (lo < hi) {
        const unsigned mid = lo + (hi-lo)/2;
        p.get(mid * sizeof(row), &row, sizeof(row));
        if (compare(row) < 0) lo = mid+1;
        else hi = mid;
    }
    equal = lo < p.header().count && p.get(lo * sizeof(row), &row, sizeof(row)) &&
            !compare(row);
    return lo;
}

template<class T> unsigned path_slot(const Page &p, const PathKey &key, T &row, bool &equal) {
    return lower_slot(p, row, [&](const T &value) { return path_order(path_key(value), key); }, equal);
}

bool path_child(const Page &page, const PathKey &key, unsigned &slot, PathBranch &b) {
    bool equal;
    // The parent supplies this subtree's lower fence. After dropping its
    // leftmost child, the stored first key can exceed a later insertion.
    slot = lower_slot(page,b,[&](const PathBranch &v) { return path_order(v.lower,key); },equal,1);
    if (!equal && slot) --slot;
    return page.get(slot * sizeof(b), &b, sizeof(b)) && b.child.generation &&
           b.child.generation <= page.header().self.generation;
}

using PathTrail = RecordingIndex::Trail;
bool descend_path(PathTrail &t, int fd, Ref &ref, const PathKey &key, Page &node, bool *capacity = nullptr) {
    while (load_path(fd, ref, node)) {
        if (node.header().kind == Kind::Recordings) return true;
        PathBranch b;
        unsigned slot;
        if (t.depth == RecordingIndex::BranchLevels) {
            if (capacity) *capacity = true;
            break;
        }
        if (!path_child(node, key, slot, b)) break;
        t.parents[t.depth++] = {ref, slot};
        ref = b.child;
    }
    return false;
}

bool new_path_slot(int fd, uint32_t generation, Ref &out) {
    struct stat st{};
    if (::fstat(fd, &st) || st.st_size < 0 || uint64_t(st.st_size) >= INT32_MAX) return false;
    constexpr unsigned group = 3 * PageBytes;
    return spare((uint64_t(st.st_size) + group-1) / group, generation, {}, {}, out);
}

bool edit_path_page(Page &p, uint32_t generation) {
    auto h = p.header();
    if (h.self.generation == generation) return true; // Already private to this transaction.
    const auto old = h.self;
    Ref prior;
    if (!p.get(PriorOffset, &prior, sizeof(prior)) || (!prior.generation && prior.address) ||
        (prior.generation && (prior.generation >= old.generation || prior.address == old.address)) ||
        !spare(old.address / 3, generation, old, prior, h.self)) return false;
    memcpy(p.bytes, &h, sizeof(h));
    return p.put(PriorOffset, &old, sizeof(old));
}

template<class T> void insert_path_row(Page &page, unsigned i, const T &row) {
    auto h = page.header();
    auto *at = page.bytes + sizeof(Envelope) + i * sizeof(T);
    memmove(at + sizeof(T), at, (h.count-i) * sizeof(T));
    memcpy(at, &row, sizeof(T));
    ++h.count;
    memcpy(page.bytes, &h, sizeof(h));
}
bool flush_path(int fd, Page &p) {
    p.finish();
    return write_page(fd, p);
}

// The right half gets a fresh logical address; the left half keeps its
// address group even when a new key sorts before the entire old leaf.
template<class T> bool insert_split(int fd, Page &left, Page &right, unsigned i,
                                   const T &row, Ref &ref) {
    auto h = left.header();
    if (h.count < PriorOffset / sizeof(T)) {
        insert_path_row(left, i, row);
        ref = {};
        return flush_path(fd, left);
    }
    const unsigned cut = h.count / 2;
    if (!new_path_slot(fd, h.self.generation, ref)) return false;
    right.init(h.kind, ref, h.count-cut);
    right.put(0, left.bytes + sizeof(Envelope) + cut*sizeof(T), (h.count-cut)*sizeof(T));
    h.count = cut;
    memcpy(left.bytes, &h, sizeof(h));
    if (i < cut) insert_path_row(left, i, row);
    else insert_path_row(right, i-cut, row);
    return flush_path(fd, left) && flush_path(fd, right);
}
template<class T> bool path_insert(int fd, Page &left, Page &right, unsigned i,
                                   const T &row, PathBranch &sibling) {
    Ref right_ref;
    if (!insert_split(fd, left, right, i, row, right_ref)) return false;
    sibling = {};
    if (!right_ref.generation) return true;
    T first;
    if (!right.get(0, &first, sizeof(first))) return false;
    sibling = {path_key(first), right_ref};
    return true;
}
}

RecordingIndex::Lookup RecordingIndex::find(int fd, Ref head, RecordingRow &row, bool *cached) const {
    if (!head.generation) return head.address ? Lookup::Error : Lookup::Missing;
    const auto key = path_key(row);
    PathTrail trail;
    if (cached && *cached) {
        RecordingRow edge;
        *cached=node_.get(0,&edge,sizeof(edge)) && path_order(edge,key)<=0 &&
                node_.get((node_.header().count-1)*sizeof(edge),&edge,sizeof(edge)) && path_order(edge,key)>=0;
    }
    if ((!cached || !*cached) && !descend_path(trail, fd, head, key, node_, capacity_)) return Lookup::Error;
    if (cached) *cached=true;
    RecordingRow found;
    bool equal;
    path_slot(node_, key, found, equal);
    if (!equal) return Lookup::Missing;
    row = found;
    return Lookup::Found;
}

RecordingIndex::Lookup RecordingIndex::adjacent(int fd, Ref head, RecordingRow &row, bool earlier,
                                               Page &page, bool &cached) {
    if (!head.generation) return head.address ? Lookup::Error : Lookup::Missing;
    auto key = path_key(row);
    auto nearest = [&] {
        bool equal;
        RecordingRow temp;
        unsigned i = path_slot(page, key, temp, equal);
        if (earlier) { if (!i) return false; --i; }
        else i += unsigned(equal);
        return i < page.header().count && page.get(i*sizeof(row), &row, sizeof(row));
    };
    if (cached) {
        RecordingRow lo,hi;
        page.get(0,&lo,sizeof(lo));
        page.get((page.header().count-1)*sizeof(hi),&hi,sizeof(hi));
        if (path_order(lo,key) <= 0 && path_order(key,hi) <= 0 && nearest()) return Lookup::Found;
    }
    cached = false;
    Trail trail;
    if (!descend_path(trail,fd,head,key,page)) return Lookup::Error;
    if (nearest()) { cached = true; return Lookup::Found; }
    while (trail.depth) {
        auto parent = trail.parents[--trail.depth];
        if (!load_path(fd,parent.ref,page)) return Lookup::Error;
        if (earlier ? !parent.slot : parent.slot+1 >= page.header().count) continue;
        unsigned slot = earlier ? parent.slot-1 : parent.slot+1;
        while (page.header().kind == Kind::PathIndex) {
            PathBranch b;
            if (!page.get(slot*sizeof(b),&b,sizeof(b)) || b.child.generation > page.header().self.generation ||
                !load_path(fd,b.child,page) || ++trail.depth > sizeof(trail.parents)/sizeof(trail.parents[0]))
                return Lookup::Error;
            slot = earlier ? page.header().count-1 : 0;
        }
        cached = page.get(slot*sizeof(row),&row,sizeof(row));
        return cached ? Lookup::Found : Lookup::Error;
    }
    return Lookup::Missing;
}

bool RecordingIndex::read_links(int fd, const RecordingRow &row, uint32_t offset, Page &page) const {
    if (!row.refs.generation || offset >= row.count || offset % LinksPerPage) return false;
    const uint64_t addr = row.refs.address + 3ull * (offset / LinksPerPage);
    return addr <= UINT32_MAX && read_page(fd, Kind::RecordingRefs, {uint32_t(addr), row.refs.generation}, page) &&
           page.header().count == std::min<uint32_t>(row.count-offset, LinksPerPage);
}

int RecordingIndex::compare(const RecordingRow &a, const RecordingRow &b) {
    return path_order(a, b);
}

bool RecordingRow::same_content(const RecordingRow &b) const {
    return crc_valid == 1 && b.crc_valid == 1 && !memcmp(content_crc_le, b.content_crc_le, 4);
}

RecordingIndex::Lookup RecordingIndex::next_leaf(int fd, Ref head, const RecordingRow &row, LeafCursor &cursor,
                                                  unsigned &slot) const {
    if (!head.generation) return head.address ? Lookup::Error : Lookup::Missing;
    const auto key = path_key(row);
    bool seek = !cursor.root.generation;
    if (!seek && !same(cursor.root, head)) return Lookup::Error;
    Ref ref = seek ? head : Ref{};
    cursor.root = head;
    for (;;) {
        if (!ref.generation) {
            while (cursor.depth) {
                auto &l = cursor.levels[cursor.depth-1];
                if (l.at < l.count) { ref = l.children[l.at++]; break; }
                --cursor.depth;
            }
            if (!ref.generation) return Lookup::Missing;
        }
        if (!load_path(fd, ref, node_)) return Lookup::Error;
        const auto h = node_.header();
        if (h.kind == Kind::Recordings) {
            RecordingRow next;
            slot = 0;
            if (seek) {
                bool equal;
                slot = path_slot(node_, key, next, equal);
                if (equal) ++slot;
            }
            if (slot < h.count) return node_.get(slot*sizeof(next), &next, sizeof(next)) &&
                path_order(next,key) > 0 ? Lookup::Found : Lookup::Error;
            ref = {}; seek = false;
            continue;
        }
        if (cursor.depth == BranchLevels) {
            if (capacity_) *capacity_ = true;
            return Lookup::Error;
        }
        auto &l = cursor.levels[cursor.depth++];
        static_assert(sizeof(l.children)/sizeof(Ref) == PriorOffset / sizeof(PathBranch));
        PathBranch b;
        unsigned begin = 0;
        if (seek && !path_child(node_, key, begin, b)) return Lookup::Error;
        l.at = 0; l.count = 0;
        for (unsigned i = begin; i < h.count; ++i) {
            if (!node_.get(i*sizeof(b), &b,sizeof(b)) || !b.child.generation ||
                b.child.generation > h.self.generation) return Lookup::Error;
            l.children[l.count++] = b.child;
        }
        ref = {};
    }
}

bool RecordingIndex::store_links(int fd, uint32_t generation, const RecordingRow *prior, RecordingRow &row,
                                 NextLink next, void *context) {
    if (!next || !row.count || !generation || (prior && (!prior->count || !prior->refs.generation ||
        prior->refs.generation >= generation))) return false;
    const uint32_t pages = 1 + (row.count-1) / LinksPerPage;
    const uint32_t old_pages = prior ? 1 + (prior->count-1) / LinksPerPage : 0;
    Ref target{};
    if (prior && pages <= old_pages) {
        Ref older;
        if (!read_links(fd, *prior, 0, node_) || !node_.get(PriorOffset, &older, sizeof(older)) ||
            !spare(prior->refs.address/3, generation, prior->refs, older, target)) return false;
    } else if (!new_path_slot(fd, generation, target)) return false;
    if ((uint64_t(target.address) + 3ull * (pages-1) + 1) * PageBytes > INT32_MAX) return false;
    bool identical = prior && prior->count == row.count;
    bool written = false;
    uint32_t offset = 0;
    for (unsigned i = 0; i < pages; ++i) {
        const unsigned n = std::min<uint32_t>(row.count-offset, LinksPerPage);
        const Ref ref{target.address + 3*i, generation};
        split_.init(Kind::RecordingRefs, ref, n);
        if (prior && pages <= old_pages) {
            const Ref old{prior->refs.address + 3*i, prior->refs.generation};
            split_.put(PriorOffset, &old, sizeof(old));
        }
        for (unsigned j = 0; j < n; ++j) {
            RecordingRef link{};
            if (!next(context, link) || !link.block_id || link.reserved ||
                !split_.put(j * sizeof(link), &link, sizeof(link))) return false;
        }
        if (identical) {
            if (i && !read_links(fd, *prior, offset, node_)) return false;
            identical = !memcmp(node_.bytes + sizeof(Envelope), split_.bytes + sizeof(Envelope),
                                n * sizeof(RecordingRef));
        }
        // Delay the first writes until a difference is known. If the suffix
        // changes, copy the identical prefix into the same new generation.
        if (!identical) {
            if (i && !written) {
                for (unsigned j = 0; j < i; ++j) {
                    if (!read_links(fd, *prior, j * LinksPerPage, node_) || !edit_path_page(node_, generation) ||
                        node_.header().self.address != target.address + 3*j || !flush_path(fd, node_)) return false;
                }
            }
            if (!flush_path(fd, split_)) return false;
            written = true;
        }
        offset += n;
    }
    row.refs = identical ? prior->refs : target;
    return true;
}

bool RecordingIndex::store(int fd, Ref published, uint32_t generation, Ref &head, const RecordingRow &row) {
    if (!generation || published.generation >= generation || (head.generation && head.generation != generation && !same(head, published)) ||
        &node_ == &split_ || (row.type != RecordingType::ClockFact &&
        (((row.type == RecordingType::ClockFile || row.type == RecordingType::ExportDay) ? (row.count || row.refs.generation || row.refs.address)
                                              : (!row.count || !row.refs.generation)) ||
         row.refs.generation > generation)) || !*row.source || !*row.filename ||
        row.source[sizeof(row.source)-1] || row.filename[sizeof(row.filename)-1]) return false;
    const auto key = path_key(row);
    Ref ref = head;
    PathTrail trail;
    if (!ref.generation) {
        if (ref.address || !new_path_slot(fd, generation, ref)) return false;
        node_.init(Kind::Recordings, ref, 0);
    } else if (!descend_path(trail, fd, ref, key, node_, capacity_)) return false;
    RecordingRow old;
    bool equal;
    const unsigned i = path_slot(node_, key, old, equal);
    if (equal && !memcmp(&old, &row, sizeof(old))) return true;
    if (!edit_path_page(node_, generation)) return false;
    PathBranch sibling{};
    if (equal) {
        if (!node_.put(i * sizeof(row), &row, sizeof(row)) || !flush_path(fd, node_)) return false;
    } else if (!path_insert(fd, node_, split_, i, row, sibling)) return false;
    Ref next = node_.header().self;
    const auto depth = trail.depth;
    while (trail.depth) {
        const auto parent = trail.parents[--trail.depth];
        if (!sibling.child.generation && ref.address == next.address && ref.generation == next.generation) return true;
        ref = parent.ref;
        if (!load_path(fd, ref, node_) || !edit_path_page(node_, generation)) return false;
        const auto offset = parent.slot * sizeof(PathBranch) + offsetof(PathBranch, child);
        if (!node_.put(offset, &next, sizeof(next))) return false;
        if (sibling.child.generation) {
            const auto insert = sibling;
            if (!path_insert(fd, node_, split_, parent.slot + 1, insert, sibling)) return false;
        } else if (!flush_path(fd, node_)) return false;
        next = node_.header().self;
    }
    if (sibling.child.generation) {
        if (depth == BranchLevels) {
            if (capacity_) *capacity_ = true;
            return false;
        }
        Ref top;
        if (!new_path_slot(fd, generation, top)) return false;
        node_.init(Kind::PathIndex, top, 2);
        const PathBranch first{{},next};
        node_.put(0, &first, sizeof(first)); node_.put(sizeof(first), &sibling, sizeof(sibling));
        if (!flush_path(fd, node_)) return false;
        next = top;
    }
    head = next;
    return true;
}

bool RecordingIndex::erase(int fd, Ref published, uint32_t generation, Ref &head, const RecordingRow &row,
                           bool source_tail, const RecordingRow *before) {
    if (generation <= published.generation || (head.generation && head.generation != generation && !same(head, published))) return false;
    if (!head.generation) return !head.address;
    Ref ref = head;
    PathTrail trail;
    const auto key = path_key(row);
    if (!descend_path(trail, fd, ref, key, node_)) return false;
    bool equal;
    RecordingRow prior;
    unsigned i = path_slot(node_, key, prior, equal);
    if (!equal) return true;
    unsigned n=1;
    if (source_tail) {
        while (i+n<node_.header().count) {
            if (!node_.get((i+n)*sizeof(prior),&prior,sizeof(prior))) return false;
            if (strcmp(prior.source,row.source) || (before && compare(prior,*before)>=0)) break;
            ++n;
        }
    }
    bool remove = true;
    Ref child{};
    for (;;) {
        auto h = node_.header();
        if (!remove || h.count > n) {
            if (!edit_path_page(node_, generation)) return false;
            h = node_.header();
            if (remove) {
                const unsigned width = h.kind == Kind::Recordings ? sizeof(RecordingRow) : sizeof(PathBranch);
                auto *start = node_.bytes + sizeof(Envelope) + i*width;
                // The remaining first branch inherits the old lower fence.
                const unsigned keep = !i && h.kind == Kind::PathIndex ? sizeof(PathKey) : 0;
                memmove(start+keep, start+n*width+keep, (h.count-i-n)*width-keep);
                memset(start+(h.count-i-n)*width, 0, n*width);
                h.count-=n;
                memcpy(node_.bytes, &h, sizeof(h));
            } else node_.put(i*sizeof(PathBranch)+offsetof(PathBranch,child), &child, sizeof(child));
            if (!flush_path(fd,node_)) return false;
            child = h.self;
            if (same(ref,child)) return true;
        } else child = {};
        if (!trail.depth) { head = child; return true; }
        const auto p = trail.parents[--trail.depth];
        n=1;
        ref = p.ref; i = p.slot; remove = !child.generation;
        if (!load_path(fd,ref,node_)) return false;
    }
}

Interval Interval::from(const RecordingRow &r) {
    Interval v{};
    v.start = r.utc_start_ms; v.end = r.utc_end_ms; v.token = r.refs.address / 3;
    v.folder_date = r.folder_date; v.binding = r.identity_key; v.type = r.type;
    memcpy(v.source, r.source, sizeof(v.source));
    memcpy(v.filename, r.filename, sizeof(v.filename));
    return v;
}

namespace {
// The lower fence is the first (start, token) in the subtree; end is the
// greatest exclusive end, not necessarily the end of that first interval.
struct UtcBranch { int64_t start, end; uint32_t token, reserved; Ref child; };
static_assert(PriorOffset / sizeof(UtcBranch) <= UINT8_MAX && PriorOffset / sizeof(Interval) <= UINT8_MAX);
template<class T> unsigned utc_lower(const Page &p, const Interval &key, bool &equal) {
    T entry;
    return lower_slot(p, entry, [&](const T &v) {
        if (v.start != key.start) return v.start < key.start ? -1 : 1;
        return int(v.token > key.token) - int(v.token < key.token);
    }, equal);
}
bool utc_load(int fd, Ref ref, Page &p) {
    return ref.generation && checked_read(fd,Kind::UtcIndex,ref,p,[&] {
        const auto h = p.header();
        const unsigned width = h.kind == Kind::UtcLeaves ? sizeof(Interval) : sizeof(UtcBranch);
        return (h.kind == Kind::UtcLeaves || h.kind == Kind::UtcIndex) &&
               h.count && h.count <= PriorOffset/width && p.valid(h.kind,ref);
    });
}
template<class T> UtcBranch utc_bounds(const Page &p) {
    T first;
    p.get(0, &first, sizeof(first));
    UtcBranch b{first.start, first.end, first.token, 0, p.header().self};
    for (unsigned i = 1; i < p.header().count; ++i) {
        T v;
        p.get(i*sizeof(T), &v, sizeof(v));
        b.end = std::max(b.end, v.end);
    }
    return b;
}
template<class T> void remove_utc(Page &page, unsigned slot) {
    auto h = page.header();
    auto *at = page.bytes + sizeof(Envelope) + slot*sizeof(T);
    memmove(at, at+sizeof(T), (h.count-slot-1)*sizeof(T));
    memset(at+(h.count-slot-1)*sizeof(T), 0, sizeof(T));
    --h.count;
    memcpy(page.bytes, &h, sizeof(h));
}
}

bool UtcIndex::update(int fd, uint32_t gen, Ref &head, const Interval &v, bool remove) {
    if (!gen || head.generation > gen || !*v.source || !*v.filename || v.end < v.start) return false;
    RecordingIndex::Ancestors<Levels> t;
    Ref ref = head;
    if (!ref.generation) {
        if (ref.address || remove || !new_path_slot(fd, gen, ref)) return false;
        page_.init(Kind::UtcLeaves, ref, 0);
    } else for (;;) {
        if (!utc_load(fd, ref, page_)) return false;
        if (page_.header().kind == Kind::UtcLeaves) break;
        bool eq;
        auto i = utc_lower<UtcBranch>(page_, v, eq);
        if (!eq && i) --i;
        UtcBranch b;
        if (t.depth == sizeof(t.parents)/sizeof(t.parents[0]) ||
            !page_.get(i*sizeof(b), &b, sizeof(b)) || !b.child.generation || b.child.generation > ref.generation)
            return false;
        t.parents[t.depth++] = {ref, i};
        ref = b.child;
    }
    bool eq;
    const auto i = utc_lower<Interval>(page_, v, eq);
    if (remove && !eq) return false;
    if (!edit_path_page(page_, gen)) return false;
    Ref split;
    if (remove) remove_utc<Interval>(page_, i);
    else if (eq) page_.put(i*sizeof(v), &v, sizeof(v));
    else if (!insert_split(fd, page_, split_, i, v, split)) return false;
    if ((remove || eq) && page_.header().count && !flush_path(fd, page_)) return false;
    UtcBranch left{}, right{};
    if (page_.header().count) left = utc_bounds<Interval>(page_);
    if (split.generation) right = utc_bounds<Interval>(split_);
    while (t.depth) {
        const auto parent = t.parents[--t.depth];
        if (!utc_load(fd, parent.ref, page_)) return false;
        UtcBranch original;
        if (!page_.get(parent.slot*sizeof(original), &original, sizeof(original))) return false;
        if (!right.child.generation && !memcmp(&left, &original, sizeof(left))) return true;
        if (!edit_path_page(page_, gen)) return false;
        if (!left.child.generation) remove_utc<UtcBranch>(page_, parent.slot);
        else page_.put(parent.slot*sizeof(left), &left, sizeof(left));
        if (right.child.generation) {
            if (!insert_split(fd, page_, split_, parent.slot+1, right, split)) return false;
        } else {
            split = {};
            if (page_.header().count && !flush_path(fd, page_)) return false;
        }
        left = page_.header().count ? utc_bounds<UtcBranch>(page_) : UtcBranch{};
        right = split.generation ? utc_bounds<UtcBranch>(split_) : UtcBranch{};
    }
    if (right.child.generation) {
        if (!new_path_slot(fd, gen, ref)) return false;
        page_.init(Kind::UtcIndex, ref, 2);
        page_.put(0, &left, sizeof(left)); page_.put(sizeof(left), &right, sizeof(right));
        if (!flush_path(fd, page_)) return false;
        head = ref;
    } else head = left.child;
    return true;
}

UtcIndex::Lookup UtcIndex::next(Reader &reader, Ref head, int64_t start, int64_t end,
                                Cursor &c, Page &p, Interval &out) {
    if (end < start || (!head.generation && head.address)) return Lookup::Error;
    if (c.ended || !head.generation || end == start) return Lookup::Missing;
    auto load = [&](Ref ref) {
        if (reader.fd < 0 && reader.open) reader.fd = reader.open(reader.context);
        c.page = ref;
        c.reload = reader.fd < 0 || !utc_load(reader.fd, ref, p);
        c.leaf = !c.reload && p.header().kind == Kind::UtcLeaves;
        return !c.reload;
    };
    if (c.fresh) {
        // The first and last starts in the leaf alone cannot exclude a
        // longer recording in an earlier subtree, or equal starts in the next.
        c.depth = c.slot = 0;
        c.fresh = false;
        if (!c.leaf || !same(head,c.root) || start < c.previous_end || end > c.next_start) {
            c.root = c.page = head;
            c.previous_end = INT64_MIN;
            c.next_start = INT64_MAX;
            c.reload = true;
        }
    } else if (!same(head,c.root)) return Lookup::Error;
    if (c.reload && !load(c.page)) return Lookup::Error;

    for (;;) {
        const auto h = p.header();
        if (!same(h.self,c.page) || p.invalid != Kind{}) return Lookup::Error;
        if (c.slot < h.count && h.kind == Kind::UtcLeaves) {
            p.get(c.slot++ * sizeof(out), &out, sizeof(out));
            if (out.start >= end) break;
            if (out.start < out.end && out.end > start) return Lookup::Found;
            continue;
        }
        if (c.slot < h.count) {
            UtcBranch b;
            p.get(c.slot++ * sizeof(b), &b, sizeof(b));
            if (b.start >= end) break;
            if (b.end <= start) {
                c.previous_end = std::max(c.previous_end,b.end);
                continue;
            }
            if (!b.child.generation || b.child.generation > h.self.generation || c.depth == Levels)
                return Lookup::Error;
            if (c.slot < h.count) {
                UtcBranch next;
                p.get(c.slot * sizeof(next), &next, sizeof(next));
                c.next_start = next.start;
            }
            c.parents[c.depth] = h.self;
            c.slots[c.depth++] = c.slot;
            c.slot = 0;
            if (!load(b.child)) return Lookup::Error;
            continue;
        }
        if (!c.depth || end <= c.next_start) break;
        c.slot = c.slots[--c.depth];
        if (!load(c.parents[c.depth])) return Lookup::Error;
        // Include the entire subtree just visited in the left fence.
        // Below the root the right fence is unknown until another split.
        UtcBranch previous;
        p.get((c.slot-1) * sizeof(previous), &previous, sizeof(previous));
        c.previous_end = std::max(c.previous_end,previous.end);
        c.next_start = c.depth ? INT64_MIN : INT64_MAX;
    }
    c.ended = true;
    return Lookup::Missing;
}

Root::Install stage_day_link(int fd, const Root &current, const Root &previous, Root &staging,
                             uint32_t generation, uint16_t number, unsigned day, Ref head, Page &scratch) {
    using Result = Root::Install;
    if (!generation || !day || day > 31 || head.generation > generation || (!head.generation && head.address) ||
        current.month_count > 128 || previous.month_count > 128 || staging.month_count > 128 ||
        &current == &staging || &previous == &staging) return Result::Invalid;
    const auto *entry = staging.month(number);
    if (!entry && staging.month_count == 128 && number < staging.months[0].number)
        return Result::OutsideWindow;
    uint32_t mask = 0;
    Month image{};
    image.number = number;
    if (entry) {
        if (!entry->month.generation || entry->month.generation > generation ||
            !read_page(fd, Kind::Month, entry->month, scratch) || !scratch.get(0, &image, sizeof(image)) ||
            image.number != number) return Result::Invalid;
        for (unsigned i = 0; i < 31; ++i) {
            if (image.day[i].generation > entry->month.generation) return Result::Invalid;
            if (image.day[i].generation) mask |= 1u << i;
        }
        if (entry->occupied_days != mask) return Result::Invalid;
    }
    if (same(image.day[day-1], head)) return Result::Stored;
    image.day[day-1] = head;
    const auto bit = 1u << (day-1);
    mask = head.generation ? mask | bit : mask & ~bit;
    if (!mask) {
        const auto pos = entry - staging.months;
        std::move(staging.months + pos + 1, staging.months + staging.month_count, staging.months + pos);
        staging.months[--staging.month_count] = {};
        return Result::Stored;
    }
    const auto *a = current.month(number), *b = previous.month(number);
    Ref target;
    if (!spare(0, generation, a ? a->month : Ref{}, b ? b->month : Ref{}, target) ||
        (entry && entry->month.generation == generation && !same(entry->month, target))) return Result::Invalid;
    scratch.init(Kind::Month, target, __builtin_popcount(mask));
    if (!scratch.put(0, &image, sizeof(image))) return Result::Invalid;
    scratch.finish();
    if (!write_page(fd, scratch)) return Result::Invalid;
    return staging.set_month({target, mask, number, 0});
}

bool BlockLeaf::open(int fd, uint32_t logical, uint32_t generation, Ref current, Ref previous) {
    target_ = {};
    Ref target;
    if (!spare(logical, generation, current, previous, target)) return false;
    if (current.generation) {
        if (!read_page(fd, Kind::Blocks, current, page_) || page_.header().count > RowsPerLeaf) return false;
    } else page_.init(Kind::Blocks, target, 0);
    current_ = current; target_ = target; dirty_ = false;
    return true;
}

bool BlockLeaf::put(unsigned slot, const BlockRow &row) {
    auto h = page_.header();
    if (!target_.generation || slot >= RowsPerLeaf || slot > h.count || !valid_block(row)) return false;
    if (slot < h.count) {
        BlockRow old;
        if (!page_.get(slot * sizeof(old), &old, sizeof(old)) || old.id != row.id) return false;
        if (!memcmp(&old, &row, sizeof(old))) return true;
    } else {
        for (unsigned i = 0; i < h.count; ++i) {
            uint32_t id;
            if (!page_.get(i * sizeof(row) + offsetof(BlockRow, id), &id, sizeof(id)) || id == row.id)
                return false;
        }
        ++h.count;
    }
    h.self = target_;
    memcpy(page_.bytes, &h, sizeof(h));
    dirty_ = true;
    return page_.put(slot * sizeof(row), &row, sizeof(row));
}

bool BlockLeaf::extend_loaded(Ref tail, uint32_t generation, Ref previous) {
    if (!tail.generation || tail.generation > generation || !page_.valid(Kind::Blocks, tail)) return false;
    current_ = tail;
    dirty_ = false;
    if (tail.generation < generation)
        return spare(tail.address / 3, generation, tail, previous, target_);
    target_ = tail;
    return true;
}

bool BlockLeaf::finish(int fd, Ref &out) {
    if (!target_.generation || !page_.header().count) return false;
    if (dirty_) {
        page_.finish();
        if (!write_page(fd, page_)) return false;
    }
    out = dirty_ ? target_ : current_;
    target_ = {};
    return true;
}

Open read_seals(int fd, Seal &latest, Seal &previous) {
    latest = previous = {};
    struct stat st{};
    if (::fstat(fd, &st) || !position(fd, 0)) return Open::Error;
    for (unsigned i = 0; i != 2; ++i) {
        if (st.st_size < off_t((i + 1) * SectorBytes)) break;
        Sector s;
        const auto n = ::read(fd, &s, sizeof(s));
#ifdef AB_OXI_RESTART_PROBE
        if (auto *p = OxiRestartProbe::current(); p && n > 0) p->bytes += n;
#endif
        if (n != sizeof(s)) return Open::Error;
        if (memcmp(s.magic, "ABOXSL06", 8) || !s.root.generation || (s.root.generation & 1) != i ||
            s.root.address >= 3 || !s.epoch || !s.archive ||
            s.crc != crc32_ieee(reinterpret_cast<const uint8_t *>(&s), offsetof(Sector, crc))) continue;
        Seal found{s.epoch, s.archive, s.root, s.root_crc};
        if (s.root.generation > latest.root.generation) { previous = latest; latest = found; }
        else previous = found;
    }
    return latest.root.generation ? Open::Ready : Open::Missing;
}
bool read_root(int fd, const Seal &seal, Page &page) {
    return read_page(fd, Kind::Root, seal.root, page) && checksum(page) == seal.root_crc &&
           root_fields(page, seal);
}
bool DayReader::fetch(uint32_t generation, uint16_t owner, Ref ref, Kind kind, Page &out) const {
    return ref.generation && ref.generation <= generation && load(storage, owner, ref, kind, out);
}
DayReader::Lookup DayReader::locate(const Page &root, uint16_t month, MonthView &out) const {
    if (&root == &directory || &root == &leaf) return Lookup::Error;
    const auto head = root.header();
    if (head.kind != Kind::Root || head.count > 128) return Lookup::Error;
    unsigned lo = 0, hi = head.count;
    MonthEntry e{};
    while (lo < hi) {
        const auto mid = lo + (hi - lo) / 2;
        if (!root.get(offsetof(Root, months) + mid * sizeof(e), &e, sizeof(e))) return Lookup::Error;
        if (e.number < month) lo = mid + 1;
        else hi = mid;
    }
    if (lo == head.count) return Lookup::Missing;
    if (!root.get(offsetof(Root, months) + lo * sizeof(e), &e, sizeof(e))) return Lookup::Error;
    if (e.number != month) return Lookup::Missing;
    out = {head.self.generation, e};
    return Lookup::Found;
}
DayReader::Lookup DayReader::open_day(const MonthView &month, unsigned month_day, Ref &ref) const {
    if (!load || &directory == &leaf || month_day < 1 || month_day > 31) return Lookup::Error;
    const auto &e = month.entry;
    if (!(e.occupied_days & (1u << (month_day - 1)))) return Lookup::Missing;
    Month m;
    if (!fetch(month.generation, e.number, e.month, Kind::Month, directory) ||
        !directory.get(0, &m, sizeof(m)) || m.number != e.number) return Lookup::Error;
    ref = m.day[month_day - 1];
    return Lookup::Found;
}
DayReader::Lookup DayReader::next(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
                                  Cursor &c, BlockRow &row) const {
    MonthView view;
    const auto found = locate(root, month, view);
    return found == Lookup::Found ? next(view, month_day, edf_day, c, row) : found;
}
DayReader::Lookup DayReader::next(const MonthView &view, unsigned month_day, uint16_t edf_day,
                                  Cursor &c, BlockRow &row) const {
    const auto generation = view.generation;
    const auto month = view.entry.number;
    Kind kind = Kind::Day;
    bool load_segment = !c.started || c.date != edf_day;
    if (load_segment) {
        c = {};
        const auto opened = open_day(view, month_day, c.segment);
        if (opened != Lookup::Found) return opened;
        c.date = edf_day; c.started = true;
    }
    for (;;) {
        if (load_segment) {
            auto &d = c.header;
            if (!fetch(generation, month, c.segment, kind, directory) || !directory.get(0, &d, sizeof(d)) ||
                d.edf_day != edf_day || d.selections != directory.header().count ||
                sizeof(d) + d.selections*sizeof(LeafSelection) + d.ids*sizeof(IdSlot) > PayloadBytes) return Lookup::Error;
            c.selection = 0;
            load_segment = false;
        }
        if (c.remaining) {
            const auto slot = __builtin_ctz(c.remaining);
            c.remaining &= c.remaining - 1;
            return leaf.get(slot*sizeof(row), &row, sizeof(row)) && valid_block(row) ? Lookup::Found : Lookup::Error;
        }
        if (c.selection < c.header.selections) {
            LeafSelection s;
            if (!directory.get(sizeof(Day) + c.selection++ * sizeof(s), &s, sizeof(s)) || !s.rows ||
                !fetch(generation, s.owner_month, s.leaf, Kind::Blocks, leaf)) return Lookup::Error;
            const auto n = leaf.header().count;
            if (n > RowsPerLeaf || s.rows >> n) return Lookup::Error;
            c.remaining = s.rows;
            continue;
        }
        if (!c.header.next.generation) return Lookup::Missing;
        if (c.header.next.address / 3 <= c.segment.address / 3) return Lookup::Error;
        c.segment = c.header.next;
        kind = Kind::DayContinuation;
        load_segment = true;
    }
}

bool DayReader::visit(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
                      VisitBlock emit, void *context) const {
    if (!emit) return false;
    Cursor cursor;
    BlockRow row;
    Lookup found;
    while ((found = next(root, month, month_day, edf_day, cursor, row)) == Lookup::Found)
        if (!emit(context, row)) return false;
    return found == Lookup::Missing;
}

DayReader::Lookup DayReader::find(const Page &root, uint16_t month, unsigned month_day, uint16_t edf_day,
                                  uint32_t id, BlockRow &row) const {
    MonthView view;
    const auto found = locate(root, month, view);
    return found == Lookup::Found ? find(view, month_day, edf_day, id, row) : found;
}
DayReader::Lookup DayReader::find(const MonthView &view, unsigned month_day, uint16_t edf_day,
                                  uint32_t id, BlockRow &row) const {
    Ref ref;
    const auto opened = open_day(view, month_day, ref);
    if (opened != Lookup::Found) return opened;
    const auto generation = view.generation;
    const auto month = view.entry.number;
    Day d;
    if (!fetch(generation, month, ref, Kind::Day, directory) || !directory.get(0, &d, sizeof(d)) ||
        d.edf_day != edf_day || d.selections != directory.header().count) return Lookup::Error;
    IdAddress match{};
    if (d.id_index.generation) {
        ref = d.id_index;
        unsigned expected = UINT_MAX;
        for (;;) {
            DayIds index;
            if (!fetch(generation, month, ref, Kind::DayIds, directory) ||
                !directory.get(0, &index, sizeof(index)) || index.edf_day != edf_day ||
                (expected != UINT_MAX && expected != index.level) || index.level > 31) return Lookup::Error;
            const auto count = directory.header().count;
            if (!index.level) {
                const auto i = page_lower_bound(directory, sizeof(index), count, id, &IdAddress::id, match);
                if (i > count) return Lookup::Error;
                if (i == count || match.id != id) return Lookup::Missing;
                break;
            }
            Fence fence;
            const auto i = page_lower_bound(directory, sizeof(index), count, id, &Fence::last_id, fence);
            if (i > count) return Lookup::Error;
            if (i == count) return Lookup::Missing;
            expected = index.level-1;
            ref = fence.page;
        }
    } else {
        if (d.next.generation) return Lookup::Error; // All segments must be reachable by ID.
        const unsigned offset = sizeof(d) + d.selections * sizeof(LeafSelection);
        IdSlot slot;
        const auto i = page_lower_bound(directory, offset, d.ids, id, &IdSlot::id, slot);
        if (i > d.ids) return Lookup::Error;
        if (i == d.ids || slot.id != id) return Lookup::Missing;
        LeafSelection s;
        if (slot.selection >= d.selections || slot.row >= RowsPerLeaf ||
            !directory.get(sizeof(d) + slot.selection * sizeof(s), &s, sizeof(s)) ||
            !(s.rows & (1u << slot.row))) return Lookup::Error;
        match = {id, s.leaf, s.owner_month, slot.row, 0};
    }
    if (match.row >= RowsPerLeaf || !fetch(generation, match.month, match.leaf, Kind::Blocks, leaf) ||
        match.row >= leaf.header().count || !leaf.get(match.row * sizeof(row), &row, sizeof(row)) ||
        row.id != id || !valid_block(row)) return Lookup::Error;
    return Lookup::Found;
}
bool publish(int root_fd, int seal_fd, const Seal &next, const Page &root,
             SyncChildren sync_children, void *context) {
    Seal current, previous;
    Ref target;
    if (read_seals(seal_fd, current, previous) == Open::Error ||
        current.root.generation + 1 != next.root.generation ||
        !spare(0, next.root.generation, current.root, previous.root, target) || !same(target, next.root) ||
        !next.epoch || !next.archive || !root.valid(Kind::Root, target) || !root_fields(root, next) ||
        !sync_children || !sync_children(context) || !write_page(root_fd, root) || ::fsync(root_fd))
        return false;
    Sector s{};
    memcpy(s.magic, "ABOXSL06", 8);
    s.epoch = next.epoch; s.archive = next.archive; s.root = next.root; s.root_crc = checksum(root);
    s.crc = crc32_ieee(reinterpret_cast<const uint8_t *>(&s), offsetof(Sector, crc));
    return position(seal_fd, (next.root.generation & 1) * SectorBytes) &&
           ::write(seal_fd, &s, sizeof(s)) == sizeof(s) && !::fsync(seal_fd);
}
}
#endif

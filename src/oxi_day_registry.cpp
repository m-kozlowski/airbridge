#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_day_registry.h"
#include "oxi_restart_probe.h"
#include "oxi_export_path.h"
#include "edf_catalog.h"
#include "o2ring_csv.h"
#include "air10_clock.h"
#include "crc.h"
#include "debug_log.h"
#include <FS.h>
#include "sd_oxi_intent.h"
#include <algorithm>
#include <cerrno>
#include <climits>
#include <ctime>
#include <fcntl.h>
#include <esp_random.h>
#include <sys/stat.h>
#include <unistd.h>

namespace OxiDayRegistry {
namespace {
using namespace SdStorage;
using namespace ReportOximetry;
constexpr char ScratchFiles[][36] = {"/airbridge/oxi-index/clocks.tmp", "/airbridge/oxi-index/inventory.tmp",
                                     "/airbridge/oxi-index/count.tmp"};
static_assert(sizeof(DeviceBinding) == 122);

// The ring UTC axis is continuous across EDF clock changes. For live rows,
// display freshness above the default hold is not SleepHQ overlap time.
int64_t recording_end(int64_t utc, int64_t start, int64_t end, int64_t offset,
                      uint8_t stride, uint16_t hold) {
    return stride ? utc + (end - start) : end - offset * 1000 - (int(hold) - DefaultHold);
}

bool original(Original &out, bool live, const char *source, const char *name,
              const char *device, const char *serial, int64_t start, int64_t end) {
    if (end < start) return false;
    const auto n = strlcpy(out.name, name, sizeof(out.name));
    if (!n || n >= sizeof(out.name)) return false;
    if (!live) {
        if (n < 4 || strcmp(out.name + n - 4, ".bin")) return false;
        memcpy(out.name + n - 3, "csv", 3);
    }
    strlcpy(out.source, source, sizeof(out.source));
    strlcpy(out.device, live ? source : device, sizeof(out.device));
    strlcpy(out.serial, serial, sizeof(out.serial));
    out.live = live; out.start = start; out.end = end;
    return true;
}

using NativePath = char[128]; // Mount prefix plus the longest monthly bank filename.
bool native(fs::FS &fs, const char *file, NativePath &path) {
    const auto *mount = fs.mountpoint();
    if (!mount || !*mount || snprintf(path, sizeof(path), "%s%s", mount, file) >= int(sizeof(path))) {
        errno = EINVAL;
        return false;
    }
    return true;
}
int open_file(fs::FS &fs, const char *file, int flags) {
    NativePath path;
    return native(fs, file, path) ? ::open(path, flags, 0666) : -1;
}
bool at(int fd, uint32_t pos) { return ::lseek(fd, pos, SEEK_SET) == off_t(pos); }
unsigned month_of(uint16_t day, unsigned *month_day = nullptr) {
    const time_t t = int64_t(day) * 86400;
    tm date{};
    gmtime_r(&t, &date);
    if (month_day) *month_day = date.tm_mday;
    return unsigned(date.tm_year - 70) * 12 + date.tm_mon;
}
}

bool scratch_io(const Session &sd, Scratch table, bool write, uint64_t offset, void *data, size_t bytes,
                bool truncate_first) {
    const char *path = ScratchFiles[static_cast<unsigned>(table)];
    if (offset + bytes + sizeof(uint32_t) > INT32_MAX) return false;
    auto io = [&](fs::FS &fs) {
        const int fd = open_file(fs, path, write ? O_RDWR | (!offset && truncate_first ? O_TRUNC | O_CREAT : 0) : O_RDONLY);
        if (fd < 0) return false;
        bool ok = at(fd, offset) && (write ? ::write(fd, data, bytes) : ::read(fd, data, bytes)) == ssize_t(bytes);
        if (ok) {
            auto crc = crc32_ieee(static_cast<const uint8_t *>(data), bytes);
            uint32_t stored;
            ok = write ? ::write(fd, &crc, sizeof(crc)) == sizeof(crc) :
                 ::read(fd, &stored, sizeof(stored)) == sizeof(stored) && crc == stored;
        }
        return !::close(fd) && ok;
    };
    return write ? (offset || sd.ensure_parent(path, false)) && sd.mutate(path, io) : sd.run(io);
}
static bool remove_scratch(const Session &sd, unsigned first, unsigned last) {
    return sd.mutate(ScratchFiles[first], [&](fs::FS &fs) {
        for (unsigned i = first; i <= last; ++i) {
            if (!SdStorage::remove_file(ScratchFiles[i])) return false;
        }
        return true;
    });
}
bool clear_scratch(const Session &sd) {
    return remove_scratch(sd, 0, unsigned(Scratch::Inventory));
}
bool clear_count_scratch(const Session &sd) {
    return remove_scratch(sd, unsigned(Scratch::ExportCount), unsigned(Scratch::ExportCount));
}

namespace {
bool binding_for(const DeviceBinding *binding, const char *source) {
    return binding && !binding->source[sizeof(binding->source)-1] && !binding->peer[sizeof(binding->peer)-1] &&
           !binding->serial[sizeof(binding->serial)-1] && !binding->device[sizeof(binding->device)-1] &&
           !strcmp(binding->source, source) && *binding->device;
}
bool sample_span(uint32_t size, uint32_t first, uint32_t bytes, uint8_t stride, uint32_t step) {
    return first <= size && bytes && bytes <= size-first &&
           (!stride || ((stride == 3 || stride == 5) && step && bytes % stride == 0));
}
template<class Row> bool recording_key(const Recording &r, Row &row, uint32_t identity_key) {
    const std::string_view path(r.path), day = OxiExport::day_path(path);
    if (day.empty()) return false;
    const auto name = path.substr(day.size() + 1);
    const auto date = day.substr(day.size() - 8);
    constexpr size_t prefix = sizeof(OximetryCsv::Root);
    if (day.substr(prefix, day.size() - 17 - prefix) != r.source ||
        (r.stride ? name.substr(name.size() - 4) != ".bin" :
                    (!OximetryCsv::live_file(name) || r.bin_revision))) return false;

    row.identity_key = identity_key;
    row.file_size = r.size;
    row.utc_start_ms = r.utc_start_ms;
    for (const char c : date) row.folder_date = 10 * row.folder_date + unsigned(c - '0');
    strlcpy(row.source, r.source, sizeof(row.source));
    name.copy(row.filename, sizeof(row.filename) - 1);
    return true;
}
}

bool stage_block(V6::BlockLeaf &leaf, unsigned slot, const Part &p, uint32_t identity_key) {
    V6::BlockRow row{};
    if (!sample_span(p.size, p.first, p.bytes, p.stride, p.step) ||
        !recording_key(p, row, identity_key)) return false;
    row.start_ms = p.start; row.end_ms = p.end; row.offset_s = p.offset;
    row.first = p.first; row.bytes = p.bytes; row.step_ms = p.step;
    row.id = p.id; row.version = p.version; row.local_id = p.local_id;
    row.hold_ms = p.hold_ms; row.stride = p.stride;
    return leaf.put(slot, row);
}

bool restore_block(const V6::BlockRow &row, const DeviceBinding *binding, Part &out) {
    if (!row.id || !row.version || row.end_ms <= row.start_ms ||
        row.source[sizeof(row.source)-1] || row.filename[sizeof(row.filename)-1] ||
        !sample_span(row.file_size, row.first, row.bytes, row.stride, row.step_ms) ||
        (row.stride && !binding_for(binding, row.source))) return false;
    char day[9];
    if (snprintf(day, sizeof(day), "%08u", unsigned(row.folder_date)) != 8 ||
        OxiExport::recording(row.source, day, row.filename) != (row.stride ? OxiExport::Kind::Bin : OxiExport::Kind::Csv) ||
        (!row.stride && !OximetryCsv::live_file(row.filename))) return false;
    out = {};
    const int length = snprintf(out.path, sizeof(out.path), "%s/%s", OximetryCsv::source_day(row.source, day).c_str(), row.filename);
    if (length < 0 || size_t(length) >= sizeof(out.path)) return false;
    strlcpy(out.source, row.source, sizeof(out.source));
    if (row.stride) {
        strlcpy(out.device, binding->device, sizeof(out.device));
        strlcpy(out.peer, binding->peer, sizeof(out.peer));
        strlcpy(out.serial, binding->serial, sizeof(out.serial));
    }
    out.utc_start_ms = row.utc_start_ms; out.offset = row.offset_s;
    out.start = row.start_ms; out.end = row.end_ms;
    out.first = row.first; out.bytes = row.bytes; out.size = row.file_size;
    out.step = row.step_ms; out.hold_ms = row.hold_ms; out.stride = row.stride;
    out.id = row.id; out.version = row.version; out.local_id = row.local_id;
    return true;
}

namespace {
std::pair<uint16_t, uint16_t> block_days(const Extent &b) {
    return {Air10Clock::therapy_day(b.start / 1000), Air10Clock::therapy_day((b.end - 1) / 1000)};
}
bool describe_recording(const Parts &parts, uint32_t identity_key, V6::RecordingRow &row) {
    if (parts.recordings.count != 1 || !parts.count) return false;
    const auto &r = parts.recordings.p[0];
    row = {};
    if (!recording_key(r, row, identity_key)) return false;
    row.type = r.stride ? V6::RecordingType::Bin : V6::RecordingType::Live;
    row.bin_revision = r.bin_revision;
    put_le32(row.content_crc_le, r.content_crc);
    row.crc_valid = r.crc_valid;
    row.fdate = r.fdate;
    row.ftime = r.ftime;
    row.utc_end_ms = row.utc_start_ms;
    for (size_t i = 0; i < parts.count; ++i) {
        const auto &b = parts.p[i];
        if (b.recording || b.end <= b.start || b.first > r.size || b.bytes > r.size - b.first) return false;
        const auto [first, last] = block_days(b);
        const uint32_t days = uint32_t(last) - first + 1;
        if (last < first || days > UINT32_MAX - row.count) return false;
        row.count += days;
        row.utc_end_ms = recording_end(row.utc_end_ms, b.start, b.end, r.offset, r.stride, r.hold_ms);
    }
    return row.utc_end_ms >= row.utc_start_ms;
}

bool same_samples(const V6::RecordingRow &r, const V6::RecordingRow &old, bool changed) {
    if (r.type != old.type) return false;
    if (r.type == V6::RecordingType::Bin &&
        (old.bin_revision != r.bin_revision || old.file_size != r.file_size ||
         old.fdate != r.fdate || old.ftime != r.ftime)) return false;
    if (r.crc_valid && (old.crc_valid || r.type == V6::RecordingType::Live)) return r.same_content(old);
    return !changed;
}

bool same_layout(const V6::BlockRow &old, const Recording &r, const Extent &b) {
    return old.file_size == r.size && old.stride == r.stride && old.offset_s == r.offset &&
           old.step_ms == r.step && old.hold_ms == r.hold_ms && old.utc_start_ms == r.utc_start_ms &&
           old.first == b.first && old.bytes == b.bytes && old.start_ms == b.start && old.end_ms == b.end;
}
}

bool stage_recording_index(V6::RecordingIndex &index, int fd, const V6::Root &published, uint32_t generation,
                           V6::Root &staging, Parts &parts, uint32_t identity_key, bool samples_changed,
                           V6::Page &links_page, PriorBlock load, void *context, V6::RecordingRow *replaced,
                           bool *unchanged, const V6::RecordingRow *walked, V6::RecordingRow *stored,
                           bool reconstruct) {
    V6::RecordingRow row;
    if (generation <= published.version || generation <= published.paths.generation ||
        staging.high_id < published.high_id || &published == &staging || !describe_recording(parts, identity_key, row))
        return false;
    V6::RecordingRow old = walked ? *walked : row;
    const auto found = walked ? V6::RecordingIndex::Lookup::Found : index.find(fd, published.paths, old);
    if (found == V6::RecordingIndex::Lookup::Error) return false;
    const bool matched = found == V6::RecordingIndex::Lookup::Found;
    if (matched && replaced) *replaced = old;
    if (reconstruct && !matched) return false;
    if (matched && !load && !reconstruct) return false;
    const auto &r = parts.recordings.p[0];
    uint32_t high = staging.high_id, pos = 0;
    V6::BlockRow prior{};
    bool have = false;
    bool kept = matched && !reconstruct;
    if (reconstruct) {
        // Links are in original block order, repeated for each EDF day.
        // A changed original cannot prove that ordinal N is the old extent N.
        const bool same_original = row.type == old.type && row.file_size == old.file_size &&
            row.fdate == old.fdate && row.ftime == old.ftime &&
            row.utc_start_ms == old.utc_start_ms && row.utc_end_ms == old.utc_end_ms &&
            (row.type == V6::RecordingType::Live ? row.same_content(old) : same_samples(row, old, false));
        // For a replacement only a single, unambiguous link can stand in for
        // the lost byte offset. Never reuse a multi-block layout on size alone.
        bool mapped = row.count == old.count && (same_original || parts.count == 1);
        for (size_t i = 0; mapped && i < parts.count; ++i) {
            const auto range = block_days(parts.p[i]);
            for (unsigned d = range.first; d <= range.second; ++d, ++pos) {
                const auto slot = pos % index.LinksPerPage;
                if (!slot && !index.read_links(fd, old, pos, links_page)) return false;
                V6::RecordingRef link;
                if (!links_page.get(slot*sizeof(link), &link, sizeof(link)) || !link.block_id ||
                    link.block_id > published.high_id || link.reserved) return false;
                if (d == range.first) parts.p[i].id = link.block_id;
                if (link.day != d || link.block_id != parts.p[i].id) { mapped = false; break; }
            }
        }
        for (size_t i = 0; i < parts.count; ++i) {
            if (!mapped) {
                if (high == UINT32_MAX) return false;
                parts.p[i].id = ++high;
            }
            parts.p[i].version = generation;
        }
    }
    for (size_t i = 0; !reconstruct && i < parts.count; ++i) {
        auto &b = parts.p[i];
        if (i && b.first <= parts.p[i-1].first) return false;
        while (matched && (!have || prior.first < b.first) && pos < old.count) {
            const auto at = pos % index.LinksPerPage;
            if (!at && !index.read_links(fd, old, pos, links_page)) return false;
            V6::RecordingRef link;
            if (!links_page.get(at*sizeof(link), &link, sizeof(link)) || !link.block_id || link.reserved) return false;
            ++pos;
            if (link.block_id == prior.id) continue; // One block may be selected by two EDF days.
            const auto first = prior.first;
            if (!load || !load(context, link, prior) || prior.id != link.block_id || !prior.version ||
                prior.id > published.high_id || prior.version > published.version ||
                prior.folder_date != row.folder_date || memcmp(prior.source, row.source, sizeof(row.source)) ||
                memcmp(prior.filename, row.filename, sizeof(row.filename)) || (have && prior.first <= first)) return false;
            have = true;
        }
        if (have && prior.first == b.first) {
            const bool keep = same_samples(row, old, samples_changed) && same_layout(prior, r, b);
            b.id = prior.id;
            b.version = keep ? prior.version : generation;
            kept &= keep;
            if (keep) b.local_id = prior.local_id;
        } else {
            kept = false;
            if (high == UINT32_MAX) return false;
            b.id = ++high;
            b.version = generation;
        }
    }
    if (unchanged && kept) {
        row.refs = old.refs;
        if (!memcmp(&row, &old, sizeof(row))) {
            *unchanged = true;
            return true;
        }
    }
    struct Links {
        const Parts &parts;
        size_t i = 0;
        uint32_t day = 1, last = 0;
    } links{parts};
    const auto next = [](void *ctx, V6::RecordingRef &link) {
        auto &s = *static_cast<Links *>(ctx);
        if (s.i >= s.parts.count) return false;
        const auto &b = s.parts.p[s.i];
        if (s.day > s.last) {
            const auto dates = block_days(b);
            s.day = dates.first; s.last = dates.second;
        }
        link = {b.id, uint16_t(s.day++), 0};
        if (s.day > s.last) ++s.i;
        return b.id != 0;
    };
    if (!index.store_links(fd, generation, matched ? &old : nullptr, row, next, &links) ||
        !index.store(fd, published.paths, generation, staging.paths, row)) return false;
    staging.high_id = high;
    if (stored) *stored = row;
    return true;
}

namespace {
constexpr char PageRoot[] = "/airbridge/oxi-index/root.v6";
constexpr char PageSeal[] = "/airbridge/oxi-index/seal.v6";
constexpr char PagePaths[] = "/airbridge/oxi-index/paths.v6";
constexpr char PageUtc[] = "/airbridge/oxi-index/utc.v6";
constexpr char PageBindings[] = "/airbridge/oxi-index/bind.v6";
constexpr char PageWindows[] = "/airbridge/oxi-index/edf.v6";
constexpr unsigned BindingsPerPage = V6::PayloadBytes / sizeof(DeviceBinding);

int open_index(fs::FS &fs, const char *path, int flags) {
#ifdef AB_OXI_RESTART_PROBE
    if (auto *p = OxiRestartProbe::current()) ++p->opens;
#endif
    return open_file(fs, path, flags);
}
template<class F> bool with_file(fs::FS &fs, const char *path, int flags, F op) {
    int fd = open_index(fs, path, flags);
    if (fd < 0) return false;
    const bool ok = op(fd);
    return !::close(fd) && ok;
}
V6::UtcIndex::Lookup next_interval(fs::FS &fs, V6::Ref utc, int64_t from, int64_t to,
                                   V6::UtcIndex::Cursor &cursor, V6::Page &page, V6::Interval &out) {
    V6::UtcIndex::Reader reader{-1, [](void *ctx) {
        return open_index(*static_cast<fs::FS *>(ctx), PageUtc, O_RDONLY);
    }, &fs};
    const auto result = V6::UtcIndex::next(reader,utc,from,to,cursor,page,out);
    if (reader.fd >= 0 && ::close(reader.fd)) return V6::UtcIndex::Lookup::Error;
    return result;
}

template<class F> bool with_month(fs::FS &fs, unsigned number, int flags, F op) {
    char path[48];
    snprintf(path, sizeof(path), "/airbridge/oxi-index/m%04u.v6", number);
    return with_file(fs, path, flags, op);
}

bool day_page(int fd, V6::Kind kind, V6::Ref ref, V6::Page &buf, uint16_t day, PageDamage &damage) {
    bool invalid = false;
    const bool ok = V6::read_page(fd, kind, ref, buf, &invalid);
    if (invalid) damage = {kind, day};
    return ok;
}

bool day_head(int fd, const V6::Root &root, unsigned month, unsigned day, V6::Page &buf, V6::Ref &ref,
              uint16_t edf_day, PageDamage &damage) {
    ref = {};
    const auto *entry = root.month(month);
    if (!entry || !(entry->occupied_days & (1u << (day - 1)))) return true;
    V6::Month m;
    if (!day_page(fd, V6::Kind::Month, entry->month, buf, edf_day, damage) ||
        !buf.get(0, &m, sizeof(m)) || m.number != month) return false;
    ref = m.day[day - 1];
    return ref.generation && ref.generation <= entry->month.generation;
}

bool unused_month_group(int fd, uint32_t &logical) {
    struct stat st{};
    if (::fstat(fd, &st) || st.st_size < 0) return false;
    constexpr unsigned group = 3 * V6::PageBytes;
    const auto end = std::max<uint64_t>(32, (uint64_t(st.st_size) + group - 1) / group);
    if (end > UINT32_MAX) return false;
    logical = uint32_t(end);
    return true;
}

template<class Edit>
bool edit_day(Append &tx, int fd, unsigned month, unsigned date, uint16_t day, Edit edit) {
    using namespace V6;
    Ref active, prev, staged, target;
    const auto gen = tx.next.version;
    bool unknown = tx.repairing.rebuild() || (tx.repairing.kind == Kind::Month && tx.covers(day));
    if (!unknown && !day_head(fd, tx.current, month, date, tx.node, active, day, tx.damage)) return false;
    auto head = [&](const Root &r, Ref &out, PageDamage &fault) {
        const auto *a = tx.current.month(month), *b = r.month(month);
        if (a && b && a->month.address == b->month.address && a->month.generation == b->month.generation) {
            out = active;
            return true;
        }
        return day_head(fd, r, month, date, tx.node, out, day, fault);
    };
    PageDamage previous_error{};
    if (!head(tx.previous, prev, previous_error)) {
        if (previous_error.kind != Kind::Month) return false;
        unknown = true;
    }
    if (!head(tx.next, staged, tx.damage)) return false;
    const bool fresh = unknown && staged.generation != gen;
    uint32_t logical = staged.generation ? staged.address/3 : active.generation ? active.address/3 : date;
    if (fresh && !unused_month_group(fd,logical)) return false;
    const Ref pin = active.address/3 == logical ? active : Ref{};
    const Ref prior_pin = prev.address/3 == logical ? prev : Ref{};
    if (!spare(logical, gen, pin, prior_pin, target)) return false;
    DaySegment segment(tx.node);
    if (fresh) {
        // Reserve above EOF before an edit can allocate a block leaf there.
        tx.node.init(Kind::Day,target,0);
        tx.node.finish();
        if (!write_page(fd,tx.node)) return false;
    }
    if (!staged.generation) segment.begin(day, target, false);
    else {
        if (!day_page(fd, Kind::Day, staged, tx.node, day, tx.damage)) return false;
        if (staged.generation == gen) {
            if (!segment.resume(day, staged, pin, prior_pin, gen)) return false;
        } else if (!segment.copy_to_unused(day, staged, target)) return false;
    }
    if (!edit(segment, staged, active, prev, !unknown) || !segment.finish()) return false;
    if (!tx.node.header().count) target = {};
    else if (!write_page(fd, tx.node)) return false;
    if (month >= sizeof(tx.dirty_months) * 8 ||
        stage_day_link(fd, tx.current, tx.previous, tx.next, gen, month, date, target, tx.node) != Root::Install::Stored)
        return false;
    tx.dirty_months[month / 8] |= 1u << (month % 8);
    return true;
}

struct DayAccess { fs::FS &fs; uint16_t day; PageDamage &damage; };
bool read_month_page(void *ctx, uint16_t month, V6::Ref ref, V6::Kind kind, V6::Page &p) {
    auto &a = *static_cast<DayAccess *>(ctx);
    return with_month(a.fs, month, O_RDONLY, [&](int fd) { return day_page(fd, kind, ref, p, a.day, a.damage); });
}

bool update_interval(Append &tx, fs::FS &fs, const V6::RecordingRow *before, const V6::RecordingRow *after) {
    using namespace V6;
    const Interval old = before ? Interval::from(*before) : Interval{};
    const Interval added = after ? Interval::from(*after) : Interval{};
    for (const auto *row : {before,after}) if (row) {
        OxiExport::Day day{};
        strcpy(day.source,row->source); day.date=row->folder_date;
        tx.export_changes.add(day,tx.next.version,row->utc_start_ms,row->utc_end_ms);
    }
    if (!tx.recount && !(before && after && old.start == added.start && old.binding == added.binding &&
                         !strcmp(old.source, added.source))) {
        if (before && !tx.note(old.source, old.binding, old.start, false)) return false;
        if (after && !tx.note(added.source, added.binding, added.start, true)) return false;
    }
    if (!tx.current.utc.generation) before = nullptr; // Empty or pre-index seal.
    if ((!after && !before) || (before && after && !memcmp(&old,&added,sizeof(old)))) return true;
    tx.checked_day = {};
    tx.utc_dirty = true;
    return with_file(fs, PageUtc, O_RDWR | O_CREAT, [&](int fd) {
        UtcIndex index(tx.node,tx.split);
        auto &head = tx.next.utc;
        const bool moved = !after || old.start != added.start || old.token != added.token;
        return (!before || !moved || index.update(fd, tx.next.version, head, old, true)) &&
               (!after || index.update(fd, tx.next.version, head, added, false));
    });
}

bool unlink_blocks(Append &tx, fs::FS &fs, int paths, const V6::RecordingRow &old) {
    V6::RecordingIndex index(tx.node, tx.split);
    for (uint32_t i = 0; i < old.count; ++i) {
        const unsigned slot = i % index.LinksPerPage;
        if (!slot && !index.read_links(paths, old, i, tx.leaf)) return false;
        V6::RecordingRef link;
        if (!tx.leaf.get(slot * sizeof(link), &link, sizeof(link)) || !link.block_id || link.reserved) return false;
        if (tx.repair_row && tx.covers(link.day)) continue;
        unsigned date;
        const auto month = month_of(link.day, &date);
        if (!with_month(fs, month, O_RDWR, [&](int fd) {
                return edit_day(tx, fd, month, date, link.day, [&](V6::DaySegment &s, auto...) {
                    return s.remove(link.block_id);
                });
            })) return false;
    }
    return true;
}

// Pack only leaves owned exclusively by this EDF day. A leaf shared
// across noon has other selectors which must not be redirected here.
bool write_leaf(Append &tx, int fd, unsigned owner, uint16_t day, const Parts &parts,
                size_t first, size_t end, uint32_t binding, V6::DaySegment *segment,
                V6::Ref active, V6::Ref previous, V6::LeafSelection &selection) {
    using namespace V6;
    const unsigned n = end - first;
    LeafSelection tail{};
    if (segment && !segment->tail(tail)) return false;
    BlockLeaf blocks(tx.leaf);
    unsigned offset = 0;
    const auto gen = tx.next.version;
    if (tail.rows && tail.owner_month == owner && tail.rows < (1u << (RowsPerLeaf - n))) {
        if (!day_page(fd, Kind::Blocks, tail.leaf, tx.leaf, day, tx.damage)) return false;
        const auto count = tx.leaf.header().count;
        if (count > RowsPerLeaf || (tail.rows >> count)) return false;
        bool local = count + n <= RowsPerLeaf;
        for (unsigned i = 0; local && i < count; ++i) {
            BlockRow b;
            if (!tx.leaf.get(i * sizeof(b), &b, sizeof(b))) return false;
            local = Air10Clock::therapy_day(b.start_ms / 1000) == day &&
                    Air10Clock::therapy_day((b.end_ms - 1) / 1000) == day;
            for (size_t j = first; local && j < end; ++j) local = parts.p[j].id != b.id;
        }
        if (local) {
            Ref pinned{};
            if (tail.leaf.generation < gen && previous.generation) {
                if (previous.address == active.address && previous.generation == active.generation) pinned = tail.leaf;
                else {
                    bool invalid = false;
                    if (!read_page(fd, Kind::Day, previous, tx.split, &invalid) && !invalid) return false;
                    // Without G-1's selector we cannot prove any old leaf slot is spare.
                    if (invalid) local = false;
                    for (unsigned i = 0; local && i < tx.split.header().count; ++i) {
                        LeafSelection s;
                        if (!tx.split.get(sizeof(Day) + i * sizeof(s), &s, sizeof(s))) return false;
                        if (s.owner_month == owner && s.leaf.address / 3 == tail.leaf.address / 3) pinned = s.leaf;
                    }
                }
            }
            if (pinned.address == tail.leaf.address && pinned.generation != tail.leaf.generation && pinned.generation)
                return false;
            if (local) {
                if (!blocks.extend_loaded(tail.leaf, gen, pinned)) return false;
                offset = count;
            }
        }
    }
    if (!offset) {
        uint32_t logical;
        if (!unused_month_group(fd, logical) || !blocks.open(fd, logical, gen, {}, {})) return false;
    }
    for (size_t i = first; i < end; ++i)
        if (!stage_block(blocks, offset + i - first, parts.at(i), binding)) return false;
    Ref data;
    if (!blocks.finish(fd, data) || (offset && data.address != tail.leaf.address &&
        !segment->redirect(owner, tail.leaf, tx.leaf))) return false;
    selection = {data, ((1u << n) - 1) << offset, uint16_t(owner), 0};
    return true;
}
}

unsigned ReportDay::month_number(uint16_t day, unsigned &date) { return month_of(day, &date); }

namespace {
template<class Load>
bool read_binding(V6::Ref head, uint32_t key, V6::Page &page, DeviceBinding &out, Load load) {
    if (!key || !head.generation) return false;
    const auto index = key - 1;
    const uint64_t addr = head.address + 3ull * (index / BindingsPerPage);
    if (addr > UINT32_MAX) return false;
    head.address = addr;
    if (!load(head, page)) return false;
    const auto slot = index % BindingsPerPage;
    return slot < page.header().count && page.get(slot * sizeof(out), &out, sizeof(out));
}
bool load_binding(fs::FS &fs, V6::Ref head, V6::Page &page) {
    return with_file(fs, PageBindings, O_RDONLY, [&](int fd) { return V6::read_page(fd, V6::Kind::Bindings, head, page); });
}
}

V6::DayReader::Lookup ReportDay::read(const Session &sd, const V6::DayReader::MonthView &month,
                                      V6::Ref bindings, unsigned date, uint16_t day, uint32_t id, Part &out) {
    using Lookup = V6::DayReader::Lookup;
    struct Read { const Session &sd; uint16_t day; PageDamage &damage; } request{sd, day, damage};
    auto load = [](void *ctx, uint16_t number, V6::Ref ref, V6::Kind kind, V6::Page &page) {
        auto &r = *static_cast<Read *>(ctx);
        return r.sd.run([&](fs::FS &fs) {
            DayAccess a{fs,r.day,r.damage};
            return read_month_page(&a, number, ref, kind, page);
        });
    };
    V6::DayReader reader{directory_, leaf_, load, &request};
    V6::BlockRow row;
    const auto result = id ? reader.find(month, date, day, id, row) : reader.next(month, date, day, cursor_, row);
    if (result != Lookup::Found) return result;
    DeviceBinding b;
    if (row.stride && !read_binding(bindings, row.identity_key, bindings_, b, [&](V6::Ref ref, V6::Page &page) {
            const auto h = page.header();
            if (h.kind == V6::Kind::Bindings && h.self.address == ref.address && h.self.generation == ref.generation)
                return true;
            return sd.run([&](fs::FS &fs) { return load_binding(fs, ref, page); });
        })) {
        if (bindings_.invalid == V6::Kind::Bindings) damage = {bindings_.invalid,0};
        return Lookup::Error;
    }
    return restore_block(row, row.stride ? &b : nullptr, out) ? Lookup::Found : Lookup::Error;
}

bool ExportCatalog::ensure_page(PagePtr &page) {
    if (page) return true;
    auto *memory = aircannect::Memory::alloc_large(sizeof(V6::Page), false);
    if (!memory) return false;
    page.reset(new (memory) V6::Page);
    return true;
}

void ExportCatalog::release_pages(V6::UtcIndex::Cursor &cursor) {
    path_page_.reset();
    utc_page_.reset();
    cached_path_ = false;
    cursor.reload = true;
}

bool ExportCatalog::open(const Session &sd, Identity expected) {
    using namespace V6;
    if (!expected.id || !expected.sequence || !ensure_page(path_page_)) return false;
    archive_ = expected;
    cached_path_ = false;
    binding_key_ = 0;
    return sd.run([&](fs::FS &fs) {
        V6::Seal now, older;
        if (!with_file(fs, PageSeal, O_RDONLY, [&](int fd) { return read_seals(fd, now, older) == Open::Ready; }) ||
            now.archive != expected.id || now.root.generation != expected.sequence || now.epoch != card_epoch()) return false;
        return with_file(fs, PageRoot, O_RDONLY, [&](int fd) {
            return read_root(fd, now, *path_page_) && path_page_->get(offsetof(Root, paths), &paths_, sizeof(paths_)) &&
                   path_page_->get(offsetof(Root, utc), &utc_, sizeof(utc_)) &&
                   path_page_->get(offsetof(Root, bindings), &bindings_, sizeof(bindings_)) &&
                   paths_.generation <= expected.sequence && utc_.generation <= expected.sequence &&
                   bindings_.generation <= expected.sequence && bool(paths_.generation) == bool(utc_.generation);
        });
    });
}

bool ExportCatalog::resolve(fs::FS &fs, const V6::Interval &v, Original &out) {
    using namespace V6;
    const bool live = v.type == RecordingType::Live;
    if ((!live && v.type != RecordingType::Bin) || !*v.source || v.source[sizeof(v.source)-1] ||
        v.filename[sizeof(v.filename)-1] || live != !v.binding) return false;
    if (v.binding && v.binding != binding_key_) {
        cached_path_ = false;
        if (!read_binding(bindings_, v.binding, *path_page_, binding_, [&](V6::Ref ref, V6::Page &page) {
            return load_binding(fs, ref, page);
        })) return false;
        binding_key_ = v.binding;
    }
    return (live || binding_for(&binding_, v.source)) &&
           original(out,live,v.source,v.filename,live ? v.source : binding_.device,
                    live ? "" : binding_.serial,v.start,v.end);
}

ExportCatalog::Lookup ExportCatalog::after(const Session &sd, V6::RecordingRow &key, Original &out,
                                          uint32_t first, uint32_t last, const char *through_source, Order order) {
    if (!paths_.generation) return Lookup::Missing;
    const bool newest = order == Order::Newest;
    if (newest && *key.source && key.folder_date < first) return Lookup::Missing;
    if (through_source && key.folder_date < first && !strcmp(key.source, through_source))
        return Lookup::Missing;
    if (!ensure_page(path_page_)) return Lookup::Error;
    Lookup result = Lookup::Error;
    const bool ok = sd.run([&](fs::FS &fs) {
        return with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
            auto row = key;
            auto seek = [&](bool earlier) {
                result = V6::RecordingIndex::adjacent(fd, paths_, row, earlier, *path_page_, cached_path_);
                return result == Lookup::Found;
            };
            bool found = false;
            if (*key.source && key.folder_date >= first) {
                if (seek(false) && !strcmp(row.source,key.source) && row.folder_date == key.folder_date) found = true;
                if (result == Lookup::Error) return false;
                if (!found && !newest && key.folder_date > first) {
                    row = key; row.filename[0] = 0;
                    found = seek(true) && !strcmp(row.source,key.source) && row.folder_date >= first;
                    if (result == Lookup::Error) return false;
                    if (found) row.filename[0] = 0;
                }
            }
            if (!found) row = newest ? V6::RecordingRow{} : key;
            V6::RecordingRow best{};
            while (!found) {
                row.folder_date = UINT32_MAX;
                if (!seek(false)) {
                    if (result == Lookup::Error || !*best.source) return result == Lookup::Missing;
                    row = best;
                    break;
                }
                if (through_source && strcmp(row.source, through_source) > 0) {
                    result = Lookup::Missing;
                    return true;
                }
                const auto next_source = row;
                // In date order only later sources may still have files
                // on the cursor date. Seek by folder, not by recording.
                const uint32_t limit = newest && *key.source
                    ? key.folder_date - (strcmp(row.source, key.source) <= 0) : last;
                row.folder_date = limit == UINT32_MAX ? limit : limit+1;
                row.filename[0] = 0;
                if (!seek(true) && result == Lookup::Error) return false;
                found = result == Lookup::Found && !strcmp(next_source.source,row.source) && row.folder_date >= first;
                if (found) {
                    row.filename[0] = 0;
                    if (!newest) break;
                    if (row.folder_date > best.folder_date) best = row;
                    if (row.folder_date == key.folder_date || row.folder_date == last) break;
                }
                found = false;
                row = next_source;
            }
            if (!*row.filename && !seek(false)) return false;
            key = row;
            return resolve(fs, V6::Interval::from(row), out);
        });
    });
    if (!ok) ReportOximetry::index_damaged(archive_,path_page_->invalid);
    return ok ? result : Lookup::Error;
}

ExportCatalog::Lookup ExportCatalog::in_day(const Session &sd, const OxiExport::Day &day,
                                            V6::RecordingRow &key, Original &out) {
    if (!paths_.generation) return Lookup::Missing;
    if (!ensure_page(path_page_)) return Lookup::Error;
    if (strcmp(key.source,day.source) || key.folder_date!=day.date) {
        key={}; strcpy(key.source,day.source); key.folder_date=day.date; cached_path_=false;
    }
    Lookup result=Lookup::Error;
    const bool ok=sd.run([&](fs::FS &fs) {
        return with_file(fs,PagePaths,O_RDONLY,[&](int fd) {
            auto row=key;
            result=V6::RecordingIndex::adjacent(fd,paths_,row,false,*path_page_,cached_path_);
            if (result!=Lookup::Found) return result==Lookup::Missing;
            if (strcmp(row.source,day.source) || row.folder_date!=day.date) { result=Lookup::Missing; return true; }
            key=row;
            return resolve(fs,V6::Interval::from(row),out);
        });
    });
    if (!ok) ReportOximetry::index_damaged(archive_,path_page_->invalid);
    return ok ? result : Lookup::Error;
}

ExportCatalog::Lookup ExportCatalog::overlap(const Session &sd, V6::UtcIndex::Cursor &cursor,
                                            int64_t from, int64_t to, Original &out, uint32_t &token) {
    if (!utc_.generation) return Lookup::Missing;
    if (!ensure_page(path_page_) || !ensure_page(utc_page_)) return Lookup::Error;
    Lookup result = Lookup::Error;
    const bool ok = sd.run([&](fs::FS &fs) {
        V6::Interval v;
        result = next_interval(fs,utc_,from,to,cursor,*utc_page_,v);
        if (result != Lookup::Found) return result == Lookup::Missing;
        token = v.token;
        return resolve(fs,v,out);
    });
    if (!ok) ReportOximetry::index_damaged(archive_,utc_page_->invalid != V6::Kind{} ? utc_page_->invalid : path_page_->invalid);
    return ok ? result : Lookup::Error;
}

bool Append::note(const char *source, uint32_t binding, int64_t utc, bool add) {
    if (!binding && !strcmp(source, "udp")) return true;
    for (size_t i = 0; i < usage.count; ++i) {
        auto &s = usage.p[i];
        if (binding != s.binding || strcmp(source, s.source)) continue;
        if (!add && !s.recordings) {
            damage = {V6::Kind::Recordings, 0};
            return false;
        }
        if (add) {
            if (s.recordings == UINT32_MAX) return false;
            ++s.recordings;
            if (utc > s.newest) { s.newest = utc; s.newest_count = 1; }
            else if (utc == s.newest) ++s.newest_count;
        } else if (!--s.recordings) {
            s = usage.p[--usage.count];
        } else if (utc == s.newest && s.newest_count) {
            --s.newest_count;
        }
        return true;
    }
    if (!add) {
        damage = {V6::Kind::Recordings, 0};
        return false;
    }
    SourceUsage s{};
    strlcpy(s.source, source, sizeof(s.source));
    s.binding = binding; s.recordings = s.newest_count = 1; s.newest = utc;
    return usage.push(s, capacity_failed);
}

bool Append::finish_usage(OxiArchive::Turn &sd) {
    using namespace V6;
    for (size_t i = 0; i < usage.count; ++i) {
        auto &s = usage.p[i];
        if (s.newest_count) continue;
        // Its former maximum disappeared. Seek to this source in the
        // staged path tree; filenames are not an ordering of corrected UTC.
        RecordingRow key{};
        strlcpy(key.source, s.source, sizeof(key.source));
        auto &cursor = sweep[0].walk; // Both input sweeps finished before the recount.
        cursor.reset();
        uint32_t seen = 0;
        bool end = false;
        while (!end) {
            if (!sd.run([&](fs::FS &fs) {
                return with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
                    unsigned slot;
                    RecordingIndex index(node, split, capacity_failed);
                    const auto found = index.next_leaf(fd, next.paths, key, cursor, slot);
                    if (found == RecordingIndex::Lookup::Error) return false;
                    if (found == RecordingIndex::Lookup::Missing) { end = true; return true; }
                    for (; slot < node.header().count; ++slot) {
                        if (!node.get(slot * sizeof(key), &key, sizeof(key))) return false;
                        if (strcmp(key.source, s.source)) { end = true; break; }
                        if (key.identity_key != s.binding) continue;
                        ++seen;
                        if (!s.newest_count || key.utc_start_ms > s.newest) {
                            s.newest = key.utc_start_ms; s.newest_count = 1;
                        } else if (key.utc_start_ms == s.newest) ++s.newest_count;
                    }
                    return true;
                });
            })) return false;
            if (!end && sd.yield_requested()) {
                sd.end();
                if (!sd.acquire() || next.epoch != card_epoch()) return false;
            }
        }
        if (seen != s.recordings || !s.newest_count) {
            damage = {Kind::Recordings,0};
            return false;
        }
    }
    return true;
}

PageDamage Append::failure() const {
    if (damage.kind != V6::Kind{}) return damage;
    for (const auto *p : {&node,&split,&leaf,&sweep[0].page,&sweep[1].page}) {
        const auto k = p->invalid;
        if (k == V6::Kind::UtcIndex || PageDamage{k,0}.rebuild()) return {k,0};
    }
    return {};
}

static bool includes(const OximetryChange &a, const OximetryChange &b) {
    return !strcasecmp(a.source,b.source) && (!*a.day || !strcmp(a.day,b.day)) &&
           (!*a.file || !strcasecmp(a.file,b.file));
}
namespace {
// Same tree key as a RecordingRow, but the value is a clock observation,
// not an original or a reference to chart data.
struct ClockRow {
    char peer[18]{};
    uint8_t serial = 0, flags = 0;
    uint32_t local_start = 0, reserved = 0, group = 0;
    int64_t when = 0, delta = 0;
    V6::RecordingType type = V6::RecordingType::ClockFact;
    char source[33]{}, key[41]{};
    uint8_t tail[5]{};
    ClockRow(const char *name, unsigned g, std::string_view k) : group(g) {
        strlcpy(source,name,sizeof(source)); k.copy(key,sizeof(key)-1);
    }
};
static_assert(sizeof(ClockRow) == sizeof(V6::RecordingRow) &&
              offsetof(ClockRow,group) == offsetof(V6::RecordingRow,folder_date) &&
              offsetof(ClockRow,type) == offsetof(V6::RecordingRow,type) &&
              offsetof(ClockRow,key) == offsetof(V6::RecordingRow,filename));
using ClockLookup = V6::RecordingIndex::Lookup;
struct ClockTree {
    Append &tx;
    int fd;
    V6::RecordingIndex tree{tx.node,tx.split,tx.capacity_failed};
    ClockLookup lookup(ClockRow &r, bool adjacent = false, bool *reuse = nullptr) {
        V6::RecordingRow wire;
        memcpy(&wire,&r,sizeof(wire));
        bool cached = false;
        const auto hit = adjacent ? tree.adjacent(fd,tx.next.clocks,wire,false,tx.node,reuse ? *reuse : cached)
                                  : tree.find(fd,tx.next.clocks,wire,reuse);
        if (hit == ClockLookup::Found) {
            if (wire.type != V6::RecordingType::ClockFact) return ClockLookup::Error;
            memcpy(&r,&wire,sizeof(r));
        }
        return hit;
    }
    bool save(const ClockRow &r, bool erase = false) {
        V6::RecordingRow wire;
        memcpy(&wire,&r,sizeof(wire));
        return erase ? tree.erase(fd,tx.current.clocks,tx.next.version,tx.next.clocks,wire)
                     : tree.store(fd,tx.current.clocks,tx.next.version,tx.next.clocks,wire);
    }
    bool erase_leaf(const ClockRow &from,const ClockRow *before=nullptr) {
        V6::RecordingRow wire,limit;
        memcpy(&wire,&from,sizeof(wire));
        if (before) memcpy(&limit,before,sizeof(limit));
        return tree.erase(fd,tx.current.clocks,tx.next.version,tx.next.clocks,wire,true,before ? &limit : nullptr);
    }
    struct Neighbours {
        bool cached=false, gap=false, end=false;
        char upper[41]{};
    };
    ClockLookup ordered(ClockRow &r,Neighbours &n) {
        // A missing group or a long gap before its first key is common.
        // Remember the upper fence as well as the last matching leaf.
        if (n.end || (n.gap && strcmp(r.key,n.upper)<0)) return ClockLookup::Missing;
        const auto hit=lookup(r,false,&n.cached);
        if (hit!=ClockLookup::Missing) return hit;
        auto next=r;
        const auto upper=lookup(next,true,&n.cached);
        if (upper==ClockLookup::Error) return upper;
        n.end=upper==ClockLookup::Missing || r.group!=next.group || strcmp(r.source,next.source);
        n.gap=!n.end;
        strlcpy(n.upper,next.key,sizeof(n.upper));
        return hit;
    }
};
template<class F> bool clock_tree(Append &tx, const Session &sd, bool write, F op) {
    tx.checked_day={}; // Its cached day and block pages are node and split.
    return sd.run([&](fs::FS &fs) {
        return with_file(fs,PagePaths,write ? O_RDWR|O_CREAT : O_RDONLY,[&](int fd) {
            ClockTree tree{tx,fd};
            return op(tree);
        });
    });
}
enum { SourceKey = 1, ListedKey, TimeKey, CandidateId, CandidateTime };
enum SourceFlags : uint8_t { ConflictingPeers = 1, CompleteReverseIndex = 2, TiedTimestamp = 4 };

template<class Visit> bool each_listed_id(std::string_view ids,Visit visit) {
    for (size_t at=0; at<ids.size();) {
        const auto comma=ids.find(',',at);
        const auto id=ids.substr(at,comma==ids.npos ? comma : comma-at);
        // Keep the original importer's first-substring boundary rule.
        if (OxiArchive::digits(id,14) && ids.find(id)==at && !visit(id)) return false;
        if (comma==ids.npos) break;
        at=comma+1;
    }
    return true;
}

ClockRow candidate_time(const char *source,const char *id,int64_t winner) {
    char key[32];
    snprintf(key,sizeof(key),"%013lld:%s",(long long)(winner ? winner : 9999999999999LL),id);
    return ClockRow(source,CandidateTime,key);
}
// A later observation cannot displace an earlier winner of equal rank.
// The ID link locates the old time key when a winner changes or a BIN goes away.
bool update_candidate(ClockTree &t,const char *source,const char *id,int64_t local,int64_t wall,
                      int64_t when,bool unlisted) {
    ClockRow link(source,CandidateId,id);
    const auto old=t.lookup(link);
    if (old==ClockLookup::Error) return false;
    if (old==ClockLookup::Found && (!unlisted || link.when!=when)) {
        if (!t.save(candidate_time(source,id,link.when),true)) return false;
        if (!unlisted) return t.save(link,true);
    }
    if (!unlisted) return true;
    auto r=candidate_time(source,id,when);
    r.local_start=uint32_t(local); r.delta=wall;
    link.when=when;
    return t.save(link) && t.save(r);
}
}

uint8_t *RingClocks::json_buffer(size_t length) {
    // Link and block edits use leaf only inside their SD operation. The
    // cursors that survive it use node, split and the two sweep pages.
    return length <= sizeof(tx.leaf.bytes) ? tx.leaf.bytes : nullptr;
}

bool RingClocks::source(const char *name, ClockSource &value, bool &found, bool write) {
    found = false;
    if (!write && (!tx.next.clocks.generation || tx.intent_full || !tx.verified_epoch)) return true;
    OxiArchive::Turn sd;
    return sd.acquire() && clock_tree(tx,sd,write,[&](ClockTree &t) {
        ClockRow r(name,SourceKey,"summary");
        if (write) {
            strlcpy(r.peer,value.peer,sizeof(r.peer));
            r.serial=value.serial;
            r.flags=(value.conflicting_peers ? ConflictingPeers : 0) |
                    (value.candidates_complete ? CompleteReverseIndex : 0) | (value.tied ? TiedTimestamp : 0);
            return t.save(r);
        }
        const auto hit=t.lookup(r);
        if ((found=hit==ClockLookup::Found)) {
            strlcpy(value.peer,r.peer,sizeof(value.peer));
            value.serial=r.serial;
            value.conflicting_peers=r.flags&ConflictingPeers;
            value.candidates_complete=r.flags&CompleteReverseIndex;
            value.tied=r.flags&TiedTimestamp;
        }
        return hit!=ClockLookup::Error;
    });
}

bool RingClocks::forget(const char *source) {
    if (!tx.next.clocks.generation) return true;
    OxiArchive::Turn sd;
    bool exists=false;
    const auto dir=std::string(OximetryCsv::Root)+"/"+source;
    if (!sd.acquire() || !sd.run([&](fs::FS &fs) { return path_present(fs,dir.c_str(),exists); })) return false;
    if (!exists) {
        sd.end();
        return erase_source(source);
    }
    return clock_tree(tx,sd,true,[&](ClockTree &t) {
        return t.save(ClockRow(source,SourceKey,"summary"),true);
    });
}

bool RingClocks::erase_source(const char *source) {
    if (!tx.next.clocks.generation) return true;
    for (;;) {
        bool done=false;
        OxiArchive::Turn sd;
        if (!sd.acquire() || !clock_tree(tx,sd,true,[&](ClockTree &t) {
            ClockRow r(source,0,"");
            const auto hit=t.lookup(r,true);
            done=hit==ClockLookup::Missing || strcmp(source,r.source);
            if (hit==ClockLookup::Error || done) return hit!=ClockLookup::Error;
            return t.erase_leaf(r);
        })) return false;
        if (done) return true;
    }
}

bool ClockFold::observe(OxiArchive::Turn &sd,const ClockChoice &fact,std::string_view ids) {
    auto push=[&](uint64_t key,bool listed) {
        if (used==std::size(rows) && !flush(sd,false)) return false;
        rows[used]={fact,key,uint16_t(used),listed};
        ++used;
        return true;
    };
    return push(fact.when,false) && each_listed_id(ids,[&](std::string_view id) {
        uint64_t key=0;
        for (char c:id) key=10*key+c-'0';
        return push(key,true);
    });
}

bool ClockFold::flush(OxiArchive::Turn &sd,bool finish) {
    std::sort(rows,rows+used,[](const Entry &a,const Entry &b) {
        if (a.listed!=b.listed) return a.listed<b.listed;
        return a.key==b.key ? a.order<b.order : a.key<b.key;
    });
    unsigned at=0;
    for (unsigned listed=0; listed<=1; ++listed) {
        const auto group=listed ? ListedKey : TimeKey;
        auto row=[&](uint64_t key) {
            char text[24]{};
            if (key!=UINT64_MAX) snprintf(text,sizeof(text),"%0*llu",listed ? 14 : 13,(unsigned long long)key);
            return ClockRow(source,group,text);
        };
        if (at==used && !finish) break;
        bool ending=finish;
        while ((at<used && rows[at].listed==listed) || ending) {
            if (sd.yield_requested() && !sd.resume_unchanged()) return false;
            if (!clock_tree(index.tx,sd,true,[&](ClockTree &t) {
                bool cached=false;
                // A chunk never holds the SD session across a handoff.
                for (unsigned step=0; step<96; ++step) {
                    if (step && sd.yield_requested()) break;
                    const bool tail=at==used || rows[at].listed!=listed;
                    if (tail && !ending) break;
                    auto wanted=tail ? ClockRow(source,group+1,"") : row(rows[at].key);
                    ClockRow old=wanted;
                    const bool behind=!tail && high[listed]!=UINT64_MAX && rows[at].key<=high[listed];
                    ClockLookup hit;
                    if (behind) hit=t.lookup(old,false,&cached);
                    else {
                        old=row(high[listed]);
                        hit=t.lookup(old,true,&cached);
                        if (hit==ClockLookup::Found && old.group==group && !strcmp(old.source,source) &&
                            (tail || strcmp(old.key,wanted.key)<0)) {
                            if (!t.erase_leaf(old,&wanted)) return false;
                            cached=false;
                            continue;
                        }
                        if (hit==ClockLookup::Found && (old.group!=group || strcmp(old.source,source) ||
                            strcmp(old.key,wanted.key))) hit=ClockLookup::Missing;
                    }
                    if (hit==ClockLookup::Error) return false;
                    if (tail) { ending=false; break; }
                    const auto key=rows[at].key;
                    auto fact=rows[at++].fact;
                    while (at<used && rows[at].listed==listed && rows[at].key==key) {
                        if (!listed) identity.tied=true;
                        if (!listed || rows[at].fact.when<fact.when) fact=rows[at].fact;
                        ++at;
                    }
                    if (behind && hit==ClockLookup::Found) {
                        if (!listed) identity.tied=true;
                        if (listed && old.when<=fact.when) continue;
                    }
                    if (!behind) high[listed]=key;
                    if (hit==ClockLookup::Found && old.when==fact.when && old.delta==fact.delta &&
                        !strcmp(old.peer,fact.peer)) continue;
                    wanted.when=fact.when; wanted.delta=fact.delta;
                    strlcpy(wanted.peer,fact.peer,sizeof(wanted.peer));
                    if (!t.save(wanted)) return false;
                    cached=false;
                }
                return true;
            })) return false;
        }
    }
    used=0;
    return true;
}

bool RingClocks::listed(const char *source,size_t count,const std::function<const char *(size_t)> &name,
                        const std::function<void(size_t,const ClockChoice &)> &apply) {
    OxiArchive::Turn sd;
    if (!sd.acquire()) return false;
    for (size_t i=0; i<count;) {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        if (!clock_tree(tx,sd,false,[&](ClockTree &t) {
            ClockTree::Neighbours range;
            do {
                ClockRow r(source,ListedKey,name(i));
                const auto hit=t.ordered(r,range);
                if (hit==ClockLookup::Error) return false;
                if (hit==ClockLookup::Found) {
                    ClockChoice choice{r.when,r.delta};
                    strlcpy(choice.peer,r.peer,sizeof(choice.peer));
                    apply(i,choice);
                }
                ++i;
            } while (i<count && !sd.yield_requested());
            return true;
        })) return false;
    }
    return true;
}

bool RingClocks::observe(OxiArchive::Turn &sd, const char *source, ClockSource &identity,
                         const ClockChoice &fact, std::string_view ids) {
    auto store=[&](ClockTree &t,ClockRow &r) {
        r.when=fact.when; r.delta=fact.delta; strlcpy(r.peer,fact.peer,sizeof(r.peer));
        return t.save(r);
    };
    if (!clock_tree(tx,sd,true,[&](ClockTree &t) {
        char stamp[32];
        snprintf(stamp,sizeof(stamp),"%013lld",(long long)fact.when);
        ClockRow r(source,TimeKey,stamp);
        const auto hit=t.lookup(r);
        if (hit==ClockLookup::Error) return false;
        if (hit==ClockLookup::Found) identity.tied=true;
        return store(t,r);
    })) return false;
    return each_listed_id(ids,[&](std::string_view id) {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        return clock_tree(tx,sd,true,[&](ClockTree &t) {
            ClockRow r(source,ListedKey,id);
            const auto hit=t.lookup(r);
            return hit!=ClockLookup::Error && ((hit==ClockLookup::Found && fact.when>=r.when) || store(t,r));
        });
    });
}

bool RingClocks::choose(const char *source, const char *id, int64_t local, int64_t wall,
                        ClockChoice &out, bool &listed, bool *first_in_time) {
    OxiArchive::Turn sd;
    if (!sd.acquire()) return false;
    ClockRow r(source,ListedKey,id);
    bool inferred=false, done=false;
    if (first_in_time) *first_in_time=true;
    do {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        if (!clock_tree(tx,sd,false,[&](ClockTree &t) {
            if (!inferred) {
                const auto hit=t.lookup(r);
                if (hit==ClockLookup::Error) return false;
                if ((listed=hit==ClockLookup::Found)) { done=true; return true; }
                char threshold[32];
                snprintf(threshold,sizeof(threshold),"%013lld~",(long long)(local*1000+999));
                r=ClockRow(source,TimeKey,threshold);
                inferred=true;
            }
            for (unsigned i=0; i<8; ++i) {
                const auto hit=t.lookup(r,true);
                if (hit==ClockLookup::Error) return false;
                if (hit==ClockLookup::Missing || r.group!=TimeKey || strcmp(r.source,source)) {
                    r.when=0; done=true; break;
                }
                if (wall-r.delta<r.when/1000) { done=true; break; }
                if (first_in_time) *first_in_time=false;
            }
            return true;
        })) return false;
    } while (!done);
    if (r.when) { out.when=r.when; out.delta=r.delta; strlcpy(out.peer,r.peer,sizeof(out.peer)); }
    return true;
}

bool RingClocks::candidates(const char *source,size_t count,
                            const std::function<const O2Ring::Recording *(size_t)> &at) {
    OxiArchive::Turn sd;
    if (!sd.acquire()) return false;
    for (size_t i=0; i<count;) {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        if (!clock_tree(tx,sd,true,[&](ClockTree &t) {
            ClockTree::Neighbours range;
            do {
                const auto *b=at(i++);
                if (!b) continue;
                ClockRow link(source,CandidateId,b->id);
                const auto hit=t.ordered(link,range);
                if (hit==ClockLookup::Error) return false;
                if (b->listed ? hit==ClockLookup::Missing :
                    hit==ClockLookup::Found && link.when==b->observed_ms && tx.current.zone_crc==tx.next.zone_crc)
                    continue;
                if (!update_candidate(t,source,b->id,b->local_start,b->wall,b->observed_ms,!b->listed)) return false;
                range={};
            } while (i<count && !sd.yield_requested());
            return true;
        })) return false;
    }
    return true;
}

bool RingClocks::select(OxiArchive::Turn &sd,const char *source,const ClockChoice &fact,
                       std::string_view ids,const Select &visit) {
    if (!each_listed_id(ids,[&](std::string_view id) {
            if (sd.yield_requested() && !sd.resume_unchanged()) return false;
            bool changed=false;
            if (!clock_tree(tx,sd,false,[&](ClockTree &t) {
                ClockRow r(source,ListedKey,id);
                if (t.lookup(r)!=ClockLookup::Found) return false;
                if (r.when!=fact.when) return true;
                V6::RecordingRow path{};
                strlcpy(path.source,source,sizeof(path.source));
                id.copy(path.filename,14); strcpy(path.filename+14,".bin");
                char date[9]{}; id.copy(date,8);
                path.folder_date=strtoul(date,nullptr,10);
                const auto found=t.tree.find(t.fd,tx.current.paths,path);
                changed=found==ClockLookup::Found;
                return found!=ClockLookup::Error;
            }) || (changed && !visit(sd,source,id))) return false;
        return true;
    })) return false;
    char lower[24];
    snprintf(lower,sizeof(lower),"%013lld~",(long long)fact.when);
    ClockRow r(source,CandidateTime,lower);
    for (;;) {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        ClockLookup hit;
        if (!clock_tree(tx,sd,false,[&](ClockTree &t) {
            hit=t.lookup(r,true);
            return hit!=ClockLookup::Error;
        })) return false;
        if (hit==ClockLookup::Missing || r.group!=CandidateTime || strcmp(r.source,source)) return true;
        const auto *id=r.key+14;
        if (r.local_start<fact.when/1000 && r.delta-fact.delta<fact.when/1000 &&
            !O2Ring::Recording::member_of(ids,id) && !visit(sd,source,id)) return false;
    }
}

bool RingClocks::first_selection(const Session &sd,const char *source,std::string_view file,bool &first) {
    // Mark the prior unlisted candidate (even if just promoted to listed),
    // or its listed winner. No additional per-BIN set in RAM.
    return clock_tree(tx,sd,true,[&](ClockTree &t) {
        ClockRow r(source,CandidateId,file.substr(0,14));
        auto hit=t.lookup(r);
        if (hit==ClockLookup::Missing) {
            r=ClockRow(source,ListedKey,file.substr(0,14));
            hit=t.lookup(r);
        }
        if (hit!=ClockLookup::Found) return false;
        first=r.reserved!=tx.next.version;
        r.reserved=tx.next.version;
        return !first || t.save(r);
    });
}

bool Append::new_clock_entry(const Scope &scope,bool &added) {
    using namespace OxiArchive;
    added=false;
    V6::RecordingRow r{};
    strcpy(r.source,scope.source); strcpy(r.filename,scope.file);
    r.folder_date=strtoul(scope.day,nullptr,10);
    r.type=V6::RecordingType::ClockFile;
    Turn sd;
    if (!sd.acquire()) return false;
    auto dir=std::string(OximetryCsv::Root)+"/"+scope.source+"/clock/"+std::string(scope.day,4)+"/"+(scope.day+4);
    if (!entries(sd,dir,[&](const Reader::Entry &e) {
        if (!e.directory && !strcmp(e.name,scope.file)) {
            r.file_size=e.size; r.fdate=e.fdate; r.ftime=e.ftime; added=true;
        }
        return true;
    })) return false;
    if (!added) return true;
    return sd.run([&](fs::FS &fs) {
        return with_file(fs,PagePaths,O_RDWR,[&](int fd) {
            V6::RecordingIndex tree(node,split,capacity_failed);
            const auto hit=tree.find(fd,current.clock_files,r);
            added=hit==ClockLookup::Missing;
            return hit!=ClockLookup::Error && (!added || tree.store(fd,current.clock_files,next.version,next.clock_files,r));
        });
    });
}

static bool remove_candidate(Append &tx,int fd,const V6::RecordingRow &r) {
    if (r.type!=V6::RecordingType::Bin || !tx.next.clocks.generation) return true;
    ClockTree tree{tx,fd};
    char id[15]{};
    memcpy(id,r.filename,14);
    return update_candidate(tree,r.source,id,0,0,0,false);
}

bool Append::force(Scope incoming) {
    for (size_t i=0; i<forced.count && incoming.mask;) {
        auto &old = forced.p[i];
        if ((old.mask & incoming.mask) && (includes(old,incoming) || includes(incoming,old)))
            old.move = incoming.move = 0; // A second edit is not evidence of unchanged bytes.
        if (includes(old,incoming)) { old.reset_clocks |= incoming.reset_clocks; incoming.mask &= ~old.mask; }
        if (includes(incoming,old)) { incoming.reset_clocks |= old.reset_clocks; old.mask &= ~incoming.mask; }
        if (!old.mask) old = forced.p[--forced.count];
        else ++i;
    }
    return !incoming.mask || forced.push(incoming,capacity_failed);
}

bool Append::start(const Session &sd, Identity expected, bool *capacity_failed, PageDamage requested,
                   uint64_t request_archive) {
    using namespace V6;
    this->capacity_failed = capacity_failed;
    if (!sd.ensure_parent(PageRoot, false)) return false;
    return sd.run([&](fs::FS &fs) {
        if (!with_file(fs, PageSeal, O_RDWR | O_CREAT, [&](int fd) { return read_seals(fd, seal, older) != Open::Error; }))
            return false;
        if (seal.root.generation) {
            if ((expected.id && (expected.id != seal.archive || expected.sequence != seal.root.generation)) ||
                !with_file(fs, PageRoot, O_RDONLY, [&](int fd) {
                    return read_root(fd, seal, node) && node.get(0, &current, sizeof(current)) &&
                        node.get(Root::ExportChangesOffset, &published_changes, sizeof(published_changes)) &&
                        (!older.root.generation || (read_root(fd, older, node) && node.get(0, &previous, sizeof(previous))));
                })) return false;
            memcpy(&export_changes, &published_changes, sizeof(export_changes));
        } else if (expected.id) return false;
        const auto epoch = card_epoch();
        verified_epoch = seal.epoch == epoch;
#if AB_USB_MSC_ENABLED
        uint64_t origin=0;
        usb_pending=oximetry_needs_reconciliation(origin);
        if (usb_pending) {
            // Destination already sealed: a reset interrupted the NVS acknowledgment.
            verified_epoch = origin && (origin==seal.epoch || verified_epoch) &&
                (current.inventory_format==Root::IndexedClocks ||
                 (current.inventory_format==Root::DirectoryEntries &&
                  !current.clock_files.generation && !current.bindings.generation));
            intent_full = !verified_epoch;
        }
#endif
        if (requested.rebuild() && seal.archive == request_archive) repairing = requested;
        if (!repairing.rebuild() && current.bindings.generation && !with_file(fs, PageBindings, O_RDONLY, [&](int fd) {
                for (auto ref = current.bindings;; ref.address += 3) {
                    if (!read_page(fd, Kind::Bindings, ref, node) || node.header().count > BindingsPerPage) return false;
                    for (unsigned i = 0; i < node.header().count; ++i) {
                        DeviceBinding b;
                        if (!node.get(i * sizeof(b), &b, sizeof(b)) || !binding_for(&b, b.source) ||
                            !bindings.push(b, capacity_failed)) return false;
                    }
                    if (node.header().count < BindingsPerPage) return true;
                }
            })) return false;
        next = current;
        if (repairing.rebuild()) {
            // Keep both roots' month and binding slots pinned until the replacement seal.
            // New path/UTC trees allocate at EOF; do not truncate any published file.
            current.paths = current.utc = current.clock_files = current.clocks = {};
            next = {};
            next.high_id = current.high_id;
            bindings_dirty = true;
        }
        next.version = seal.root.generation + 1;
        if (!recover_upload(fs, OximetryCsv::Root) || !OxiIntent::settle_marker(fs)) return false;
        const auto pending = OxiIntent::since(fs, current.applied_intent, next.applied_intent,
            [&](const OxiIntent::Entry &e) {
                for (const auto *p : {e.path, e.destination}) {
                    if (!*p) continue;
                    export_path(p);
                    const unsigned mask = oximetry_scope_mask(p);
                    if (!mask) continue;
                    Scope change{oximetry_folder(p),uint8_t(mask)};
                    change.reset_clocks = (mask & 1) && !*change.day && e.op != OxiIntent::Op::Create;
                    if ((mask & 1) && *change.source && !*change.day &&
                        (e.op==OxiIntent::Op::Create || e.op==OxiIntent::Op::Replace)) {
                        const auto at=strstr(p,"/clock/");
                        const std::string_view tail=at ? at+7 : "";
                        if (tail.size()==26 && tail[4]=='/' && tail[7]=='/' && tail.substr(21)==".json" &&
                            OxiArchive::digits(tail.substr(0,4),4) && OxiArchive::digits(tail.substr(5,2),2) &&
                            OxiArchive::digits(tail.substr(8,13),13)) {
                            tail.copy(change.day,4); tail.copy(change.day+4,2,5);
                            tail.copy(change.file,18,8);
                        }
                    }
                    change.remove_tree = e.op == OxiIntent::Op::Remove && !*change.file;
                    if (e.op == OxiIntent::Op::Rename && *change.file && (mask & 1)) {
                        const int n = int(e.sequence-current.applied_intent);
                        change.move = p == e.path ? -n : n;
                    }
                    if (!*change.source) { intent_full = true; continue; }
                    if (!force(change)) return false;
                }
                return true;
            });
        if (pending == OxiIntent::Replay::Error) return false;
        intent_full |= pending == OxiIntent::Replay::Full;
        if (pending == OxiIntent::Replay::Full) Log::logf(CAT_OXI, LOG_WARN, "Oximetry intent history incomplete; checking originals\n");
        next.epoch = epoch;
        if (!next.archive_id || current.epoch != next.epoch) {
            esp_fill_random(&next.archive_id, sizeof(next.archive_id));
            if (!next.archive_id) next.archive_id = 1;
            if (next.archive_id == current.archive_id)
                next.archive_id = current.archive_id == UINT64_MAX ? 1 : current.archive_id + 1;
        }
        next.version = seal.root.generation + 1;
        return next.version && next.epoch;
    });
}

bool Append::erase(const Session &sd, const OximetryChange &file) {
    checked_day = {};
    if (!next.paths.generation) return true;
    V6::RecordingRow key{};
    strlcpy(key.source, file.source, sizeof(key.source));
    strlcpy(key.filename, file.file, sizeof(key.filename));
    // Accepted live and ring filenames contain only lowercase ASCII and digits.
    for (auto &c : key.filename) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    key.folder_date = strtoul(file.day, nullptr, 10);
    bool missing = false;
    auto erase_key = [&](fs::FS &fs) {
        return with_file(fs, PagePaths, O_RDWR, [&](int fd) {
            V6::RecordingIndex index(node, split, capacity_failed);
            const auto found = index.find(fd, next.paths, key);
            missing = found == index.Lookup::Missing;
            if (found != index.Lookup::Found) return missing;
            return remove_candidate(*this,fd,key) && unlink_blocks(*this, fs, fd, key) && index.erase(fd, current.paths, next.version, next.paths, key) &&
                   update_interval(*this, fs, &key, nullptr);
        });
    };
    if (!sd.run(erase_key)) return false;
    if (!missing) return true;
    // FAT accepts alternate source casing; the sealed key uses its directory spelling.
    if (!OxiArchive::entries(sd, OximetryCsv::Root, [&](const Reader::Entry &e) {
        if (e.directory && !strcasecmp(e.name, file.source)) strlcpy(key.source, e.name, sizeof(key.source));
        return true;
    })) return false;
    return !strcmp(key.source, file.source) || sd.run(erase_key);
}

// Keep the UTC cursor's page separate from the old and new EDF windows.
static bool select_ring_window(OxiArchive::Turn &sd, V6::Ref utc, V6::Page &page,
                               const EdfCatalog::Alignment &a, ScanPage<Append::Scope,8> &selected) {
    using namespace V6;
    if (a.end <= a.first || !utc.generation) return true;
    UtcIndex::Cursor cursor{};
    const size_t earlier = selected.count;
    for (;;) {
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        Interval v{};
        UtcIndex::Lookup found;
        if (!sd.run([&](fs::FS &fs) {
            found = next_interval(fs,utc,a.first*1000,a.end*1000,cursor,page,v);
            return found != UtcIndex::Lookup::Error;
        })) return false;
        if (found == UtcIndex::Lookup::Missing) return true;
        if (v.type != RecordingType::Bin) continue;
        Append::Scope path{};
        path.mask = 1;
        strlcpy(path.source, v.source, sizeof(path.source));
        strlcpy(path.file, v.filename, sizeof(path.file));
        snprintf(path.day, sizeof(path.day), "%08u", static_cast<unsigned>(v.folder_date));
        bool seen = false;
        // Multiple changed windows can select the same original.
        for (size_t i=0; !seen && i<earlier; ++i) {
            Append::Scope old{};
            if (!selected.read(sd,Scratch::Inventory,i,&old,1)) return false;
            seen = !strcmp(old.source,path.source) && !strcmp(old.day,path.day) && !strcmp(old.file,path.file);
        }
        if (seen) continue;
        if (earlier) {
            Append::Scope last{};
            if (!selected.read(sd,Scratch::Inventory,selected.count-1,&last,1)) return false;
        }
        if (!selected.append(sd,Scratch::Inventory,&path,1)) return false;
    }
}

bool Append::clock_windows(const EdfCatalog::Status &catalog, ScanPage<Scope,8> *candidates) {
    using namespace V6;
    using EdfCatalog::Alignment;
    static_assert(sizeof(Alignment) == 32);
    constexpr unsigned per = PayloadBytes / sizeof(Alignment);
    if (!catalog.ready || catalog.entries > UINT16_MAX) return false;
    auto &directory = sweep[0].page, &prior = sweep[1].page;
    OxiArchive::Turn sd;
    if (!sd.acquire()) return false;
    auto disk = [&](auto op) {
        return sd.run([&](fs::FS &fs) { return with_file(fs,PageWindows,O_RDWR|O_CREAT,op); });
    };
    bool invalid = false;
    auto load = [&](int fd, Ref ref, Page &p) {
        if (ref.generation) return read_page(fd,Kind::EdfWindows,ref,p,&invalid);
        p.init(Kind::EdfWindows,{},0);
        return true;
    };
    if (!disk([&](int fd) { return load(fd,current.edf_windows,directory) && load(fd,previous.edf_windows,prior); })) {
        next.edf_windows = {};
        return invalid; // A torn hint falls back to a full ring scan, not an empty delta.
    }
    EdfCatalog::Changes changes{};
    const bool limited = candidates && EdfCatalog::changes_since(current.edf_generation,changes);
    if (limited && changes.catalog.revision != catalog.revision) return false;
    const unsigned old_count = directory.header().count, new_count = catalog.entries;
    const unsigned total = std::max(old_count,new_count);
    if ((total + per-1)/per > PayloadBytes/sizeof(Ref)) return false;
    bool dirty = !current.edf_windows.generation || catalog.entries != old_count;
    for (unsigned base=0, group=0; base<total; base+=per, ++group) {
        const unsigned end = std::min(total,base+per);
        if (limited && end <= std::min(old_count,new_count) &&
            std::none_of(changes.indexes,changes.indexes+changes.count,
                         [&](uint32_t i) { return i >= base && i < end; })) continue;
        auto changed = [&](unsigned i) {
            return !limited || i >= std::min(old_count,new_count) ||
                std::find(changes.indexes,changes.indexes+changes.count,i) != changes.indexes+changes.count;
        };
        unsigned i=base;
        while (i<end && !changed(i)) ++i;
        if (i==end) continue;
        if (sd.yield_requested() && !sd.resume_unchanged()) return false;
        Ref pinned{}, earlier{}, target{};
        directory.get(group*sizeof(Ref),&pinned,sizeof(pinned));
        prior.get(group*sizeof(Ref),&earlier,sizeof(earlier));
        if (!disk([&](int fd) { return load(fd,pinned,leaf); })) {
            next.edf_windows = {};
            return invalid;
        }
        bool edit = false;
        for (; i<end; ++i) {
            if (!changed(i)) continue;
            Alignment before{}, after{};
            leaf.get((i-base)*sizeof(before),&before,sizeof(before));
            if (i<catalog.entries) {
                EdfCatalog::AlignmentWait local;
                const auto state = EdfCatalog::alignment(catalog.generation,i,after,
                                                         metadata_wait ? *metadata_wait : local);
                if (state == EdfCatalog::AlignmentState::Pending) return false;
                if (state == EdfCatalog::AlignmentState::Unsupported) { next.edf_windows = {}; return true; }
            }
            if (!memcmp(&before,&after,sizeof(before))) continue;
            if (candidates && (!select_ring_window(sd,current.utc,node,before,*candidates) ||
                               !select_ring_window(sd,current.utc,node,after,*candidates))) return false;
            leaf.put((i-base)*sizeof(after),&after,sizeof(after));
            edit = true;
        }
        if (!edit) continue;
        if (!spare(group+1,next.version,pinned,earlier,target)) return false;
        auto h = leaf.header();
        h.self = target; h.count = per;
        memcpy(leaf.bytes,&h,sizeof(h)); leaf.finish();
        if (!disk([&](int fd) { return write_page(fd,leaf); })) return false;
        directory.put(group*sizeof(Ref),&target,sizeof(target));
        dirty = true;
    }
    if (!dirty) { next.edf_windows=current.edf_windows; return true; }
    if (!spare(0,next.version,current.edf_windows,previous.edf_windows,next.edf_windows)) return false;
    auto h = directory.header();
    h.self = next.edf_windows; h.count = catalog.entries;
    memcpy(directory.bytes,&h,sizeof(h)); directory.finish();
    return disk([&](int fd) { return write_page(fd,directory) && !::fsync(fd); });
}

bool Append::renamed_timestamp(const Recording &file, bool &mismatch) {
    mismatch = false;
    if (intent_full || !current.paths.generation || current.epoch != next.epoch) return true;
    const auto name = oximetry_folder(file.path);
    for (size_t i=0; i<forced.count; ++i) {
        const auto &to = forced.p[i];
        if (to.move <= 0 || !includes(to,name)) continue;
        for (size_t j=0; j<forced.count; ++j) {
            const auto &from = forced.p[j];
            if (from.move != -to.move || strcmp(from.source,name.source) ||
                !strcasecmp(from.file,name.file)) continue;
            // Both BIN formats validate their embedded wall timestamp against
            // the basename. A sealed valid BIN cannot validate at another stamp.
            V6::RecordingRow row{};
            strlcpy(row.source,from.source,sizeof(row.source));
            strlcpy(row.filename,from.file,sizeof(row.filename));
            row.folder_date = strtoul(from.day,nullptr,10);
            const auto old = OximetryCsv::source_day(from.source,from.day)+"/"+from.file;
            OxiArchive::Turn sd;
            return sd.acquire() && sd.run([&](fs::FS &fs) {
                bool exists;
                if (!SdStorage::path_present(fs,old.c_str(),exists)) return false;
                if (exists) return true;
                return with_file(fs,PagePaths,O_RDONLY,[&](int fd) {
                    V6::RecordingIndex index(node,split, capacity_failed);
                    const auto found = index.find(fd,current.paths,row);
                    mismatch = found == index.Lookup::Found && row.type == V6::RecordingType::Bin &&
                        row.file_size == file.size && row.fdate == file.fdate && row.ftime == file.ftime &&
                        row.bin_revision == file.bin_revision;
                    return found != index.Lookup::Error;
                });
            });
        }
    }
    return true;
}

// Merge the ordered originals with the sealed path tree. Only a completed
// directory walk may consume the tail as missing.
bool Append::inventory(bool clocks, const char *only,
                       const std::function<bool(const V6::RecordingRow &, Difference)> &changed,
                       bool exports, const char *only_day) {
    using namespace OxiArchive;
    using namespace V6;
    using Lookup = RecordingIndex::Lookup;
    for (auto &s : sweep) {
        s.reset();
        strlcpy(s.cursor.source, only, sizeof(s.cursor.source));
        if (*only_day) s.cursor.folder_date = strtoul(only_day,nullptr,10);
    }
    auto merge_rows = [&](const RecordingRow *input, bool missing_csv, bool export_row) {
        auto &s = sweep[export_row ? 1 : 0];
        const Ref sealed = export_row ? current.export_days : clocks ? current.clock_files : current.paths;
        for (;;) {
            if (!s.positioned && !s.ended) {
                if (s.slot == s.count) {
                    s.ended = !sealed.generation;
                    if (!s.ended) {
                        Turn sd;
                        if (!sd.acquire() || !sd.run([&](fs::FS &fs) {
                            const bool ok = with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
                                RecordingIndex index(s.page, split, capacity_failed);
                                const auto found = index.next_leaf(fd, sealed, s.cursor, s.walk, s.slot);
                                s.ended = found == Lookup::Missing;
                                s.count = s.ended ? 0 : s.page.header().count;
                                return found != Lookup::Error;
                            });
                            bool exists;
                            if (!ok && SdStorage::path_present(fs,PagePaths,exists) && !exists)
                                damage = {Kind::PathIndex,0};
                            return ok;
                        })) return false;
                    }
                }
                if (!s.ended) {
                    if (!s.page.get(s.slot++ * sizeof(s.cursor), &s.cursor, sizeof(s.cursor))) return false;
                    s.ended = (*only && strcmp(only, s.cursor.source)) ||
                        (*only_day && s.cursor.folder_date != strtoul(only_day,nullptr,10));
                    s.positioned = !s.ended;
                    if (s.positioned && !clocks && !export_row &&
                        !note(s.cursor.source,s.cursor.identity_key,s.cursor.utc_start_ms,true)) return false;
                }
            }
            if (!s.positioned && !input) return true;
            const int order = !s.positioned ? 1 : !input ? -1 : RecordingIndex::compare(s.cursor,*input);
            const auto &row = order < 0 ? s.cursor : *input;
            const bool metadata = !order && input->file_size == s.cursor.file_size &&
                input->fdate == s.cursor.fdate && input->ftime == s.cursor.ftime &&
                input->bin_revision == s.cursor.bin_revision;
            bool reread = false;
            for (size_t i=0; i<forced.count; ++i) {
                const auto &scope = forced.p[i];
                if (clocks != scope.clock_file()) continue;
                if ((scope.mask & (row.type==RecordingType::Live ? 2 : 1)) &&
                    !strcasecmp(row.source,scope.source) && (!*scope.day || row.folder_date==strtoul(scope.day,nullptr,10)) &&
                    (!*scope.file || !strcasecmp(row.filename,scope.file))) { reread=true; break; }
            }
            const bool check_csv = row.type==RecordingType::Bin && current.csv_rules!=next.csv_rules;
            if (!metadata || missing_csv || reread || check_csv) {
                if (clocks || export_row) {
                    Turn sd;
                    if (!sd.acquire() || !sd.run([&](fs::FS &fs) {
                        return with_file(fs, PagePaths, O_RDWR | O_CREAT, [&](int fd) {
                            RecordingIndex index(node, split, capacity_failed);
                            auto &head = export_row ? next.export_days : next.clock_files;
                            return order < 0 ? index.erase(fd,sealed,next.version,head,row)
                                             : index.store(fd,sealed,next.version,head,row);
                        });
                    })) return false;
                }
                if (export_row) {
                    OxiExport::Day day{};
                    strcpy(day.source,row.source); day.date=row.folder_date;
                    export_changes.add(day,next.version);
                } else if (!changed(row,order>0 ? Difference::Added : order<0 ? Difference::Removed : Difference::Changed))
                    return false;
            }
            if (order <= 0) s.positioned = false;
            if (order >= 0) return true;
        }
    };
    auto merge = [&](const RecordingRow *input, bool missing_csv, bool export_row) {
        if (export_row && export_projection_failed) return true;
        if (merge_rows(input,missing_csv,export_row)) return true;
        if (!export_row || exports) return false;
        // The original inventory can finish even if its derived export
        // projection is damaged. Rebuild that projection before the seal.
        export_projection_failed=true;
        return true;
    };
    Items<Name> sources;
    if (!names(OximetryCsv::Root,sources,true,O2Ring::valid_source,capacity_failed,only)) return false;
    sort_sources(sources,true);
    for (size_t i = 0; i < sources.count; ++i) {
        const auto source = sources.p[i].text;
        const auto dir = std::string(OximetryCsv::Root) + "/" + source;
        RecordingRow row{};
        strcpy(row.source,source);
        auto file = [&](const FileMeta &f) {
            strcpy(row.filename,f.text);
            row.fdate=f.fdate; row.ftime=f.ftime; row.file_size=f.size;
        };
        if (clocks) {
            row.type = RecordingType::ClockFile;
            if (!clock_files<true>(dir + "/clock",capacity_failed,[&](const auto &, uint32_t ym, const FileMeta &f) {
                file(f); row.folder_date=ym;
                return merge(&row,false,false);
            })) return false;
        } else if (!recording_days_with_revisions(dir,only_day,capacity_failed,[&](const char *day, uint32_t revision) {
            Items<FileMeta> files;
            if (!file_metadata(OximetryCsv::day_directory(dir,day),[&](std::string_view name) {
                if (name.size()==22 && name.substr(18)==".rev") name.remove_suffix(4);
                return OxiExport::recording(source,day,name) != OxiExport::Kind::Other;
            },[&](const FileMeta &f) { return files.push(f,capacity_failed); })) return false;
            if (files.count > 1) std::sort(files.p, files.p + files.count,
                [](const FileMeta &a, const FileMeta &b) { return strcmp(a.text,b.text)<0; });
            row.folder_date = strtoul(day,nullptr,10);
            if (files.count) {
                auto crc = crc32_ieee_initial();
                for (size_t j=0; j<files.count; ++j) {
                    const auto &f=files.p[j];
                    crc=crc32_ieee_update(crc,reinterpret_cast<const uint8_t *>(f.text),strlen(f.text)+1);
                    const uint32_t metadata[]{f.size,uint32_t(f.fdate)<<16 | f.ftime};
                    crc=crc32_ieee_update(crc,reinterpret_cast<const uint8_t *>(metadata),sizeof(metadata));
                }
                row.type=RecordingType::ExportDay;
                row.fdate=row.ftime=0;
                strcpy(row.filename,".export");
                row.file_size=crc32_ieee_finish(crc);
                row.bin_revision=revision;
                if (!merge(&row,false,true)) return false;
            }
            if (exports) return true;
            for (size_t j=0; j<files.count; ++j) {
                const auto &f = files.p[j];
                const std::string_view n(f.text);
                const bool bin = n.size()==18 && n.substr(14)==".bin";
                if (!bin && !OximetryCsv::live_file(n)) continue;
                file(f);
                row.type=bin ? RecordingType::Bin : RecordingType::Live;
                row.bin_revision=0;
                size_t k=j+1;
                if (bin && k<files.count && std::string_view(files.p[k].text)==std::string(f.text)+".rev")
                    row.bin_revision=files.p[k++].size;
                const bool missing = bin && (k==files.count ||
                    std::string_view(files.p[k].text)!=std::string(n.substr(0,14))+".csv");
                if (!merge(&row,missing,false)) return false;
            }
            return true;
        })) return false;
    }
    const bool ok = (exports || merge(nullptr,false,false)) &&
                    (clocks || merge(nullptr,false,true));
    for (auto &s : sweep) s.reset();
    if (ok && !export_projection_failed && !clocks && !exports && !*only && !*only_day) {
        exports_inventoried=true;
        export_inventory_files=files_revision(FileScope::OximetryExport);
    }
    return ok;
}

bool Append::reconcile(OxiArchive::Turn &sd, unsigned kind, const OximetryChange &scope, const Recording *recording,
                       bool *retained_by_entry, const V6::RecordingRow **matched) {
    auto &s = sweep[kind];
    if (retained_by_entry) *retained_by_entry = false;
    if (s.ended || !current.paths.generation) return true;
    V6::RecordingRow stop{};
    if (recording && !recording_key(*recording, stop, 0)) return false;
    for (;;) {
        if (!s.positioned) {
            if (s.slot == s.count) {
                if (!sd.run([&](fs::FS &fs) {
                    return with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
                        V6::RecordingIndex index(s.page, split, capacity_failed);
                        const auto found = index.next_leaf(fd, current.paths, s.cursor, s.walk, s.slot);
                        if (found == index.Lookup::Error) return false;
                        s.ended = found == index.Lookup::Missing;
                        if (!s.ended) s.count = s.page.header().count;
                        return true;
                    });
                })) return false;
                if (s.ended) return true;
            }
            if (!s.page.get(s.slot++ * sizeof(s.cursor), &s.cursor, sizeof(s.cursor))) return false;
            s.positioned = true;
        }
        const auto &r = s.cursor;
        if ((r.type == V6::RecordingType::Live) == bool(kind) && (!*scope.source || !strcasecmp(scope.source, r.source)) &&
            (!*scope.day || strtoul(scope.day, nullptr, 10) == r.folder_date)) {
            const int order = recording ? V6::RecordingIndex::compare(r, stop) : -1;
            if (order > 0) return true;
            if (!order) {
                if (retained_by_entry) {
                    *retained_by_entry = recording->size == r.file_size && recording->fdate == r.fdate &&
                        recording->ftime == r.ftime && recording->bin_revision == r.bin_revision &&
                        (kind || recording->utc_start_ms == r.utc_start_ms);
                    if (*retained_by_entry && !kind) {
                        if (!r.identity_key || r.identity_key > bindings.count) return false;
                        if (bindings.p[r.identity_key-1].compare(*recording)) {
                            if (matched) *matched = &r;
                            *retained_by_entry = false;
                        }
                    }
                    if (!*retained_by_entry) return true;
                }
                if (matched) *matched = &r;
                s.positioned = false;
                return true;
            }
            checked_day = {};
            if (!sd.run([&](fs::FS &fs) {
                return with_file(fs, PagePaths, O_RDWR, [&](int fd) {
                    V6::RecordingIndex index(node, split, capacity_failed);
                    return remove_candidate(*this,fd,r) && unlink_blocks(*this, fs, fd, r) && index.erase(fd, current.paths, next.version, next.paths, r) &&
                           update_interval(*this, fs, &r, nullptr);
                });
            })) return false;
        }
        s.positioned = false;
        if (sd.yield_requested()) {
            if (!sd.resume_unchanged() || next.epoch != card_epoch()) return false;
        }
    }
}

bool Append::rebind_ring(const Session &sd, const V6::RecordingRow &prior, const Recording &clock, Parts &parts) {
    using namespace V6;
    return sd.run([&](fs::FS &fs) {
        return with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
            RecordingIndex index(node, split, capacity_failed);
            DayAccess access{fs,0,damage};
            DayReader reader{node, split, read_month_page, &access};
            uint32_t last = 0;
            for (unsigned i = 0; i < prior.count; ++i) {
                const auto slot = i % index.LinksPerPage;
                if (!slot && !index.read_links(fd, prior, i, leaf)) return false;
                RecordingRef link;
                if (!leaf.get(slot*sizeof(link), &link, sizeof(link)) || !link.block_id || link.reserved) return false;
                if (link.block_id == last) continue;
                unsigned date;
                const auto *month = current.month(month_of(link.day, &date));
                access.day = link.day;
                BlockRow row;
                Part part;
                if (!month || reader.find({seal.root.generation, *month}, date, link.day,
                                          link.block_id, row) != DayReader::Lookup::Found ||
                    row.identity_key != prior.identity_key || !restore_block(row, &bindings.p[prior.identity_key-1], part) ||
                    strcmp(part.path, clock.path)) return false;
                strlcpy(part.peer, clock.peer, sizeof(part.peer));
                strlcpy(part.serial, clock.serial, sizeof(part.serial));
                part.fdate = prior.fdate; part.ftime = prior.ftime; part.bin_revision = prior.bin_revision;
                part.crc_valid = prior.crc_valid; part.content_crc = get_le32(prior.content_crc_le);
                if (!parts.push(part)) return false;
                last = link.block_id;
            }
            return parts.count != 0;
        });
    });
}

bool Append::covers(uint16_t day) const {
    return repairing.kind == V6::Kind::Month ? month_of(day) == month_of(repairing.day) :
           (repairing.kind == V6::Kind::Day || repairing.kind == V6::Kind::DayContinuation ||
            repairing.kind == V6::Kind::Blocks || repairing.kind == V6::Kind::DayIds) && repairing.day == day;
}

namespace {
bool affected(Append &tx, int fd, const V6::RecordingRow &row, bool &hit) {
    V6::RecordingIndex index(tx.node, tx.split);
    hit = false;
    for (uint32_t i = 0; i < row.count; ++i) {
        const auto slot = i % index.LinksPerPage;
        V6::RecordingRef link;
        if ((!slot && !index.read_links(fd, row, i, tx.leaf)) ||
            !tx.leaf.get(slot*sizeof(link), &link, sizeof(link)) || !link.block_id || link.reserved) return false;
        if (tx.covers(link.day)) { hit = true; break; }
    }
    return true;
}
}

bool Append::repair(OxiArchive::Turn &sd, PageDamage fault, const Reparse &parse) {
    using namespace V6;
    repairing = fault;
    if (fault.rebuild()) return true;
    const bool intervals = fault.kind == Kind::UtcIndex, counts = fault.kind == Kind::Recordings;
    if (intervals) { next.utc = {}; utc_dirty = true; }
    if (counts) usage.clear();
    unsigned date;
    const auto month = month_of(fault.day, &date);
    if (!intervals && !counts && !sd.run([&](fs::FS &fs) {
        return with_month(fs, month, O_RDWR, [&](int fd) {
            if (fault.kind == Kind::Month) {
                const auto *entry = next.month(month);
                if (!entry) return false;
                const auto i = entry - next.months;
                std::move(next.months+i+1, next.months+next.month_count, next.months+i);
                next.months[--next.month_count] = {};
            } else if (stage_day_link(fd,current,previous,next,next.version,month,date,{},node) != Root::Install::Stored)
                return false;
            dirty_months[month / 8] |= 1u << (month % 8);
            return true;
        });
    })) return false;

    RecordingRow key{};
    bool cached = false;
    for (;;) {
        bool end = false, hit = false;
        if (!sd.run([&](fs::FS &fs) {
            return with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
                const auto found = RecordingIndex::adjacent(fd,current.paths,key,false,node,cached);
                if (found == RecordingIndex::Lookup::Error) return false;
                end = found == RecordingIndex::Lookup::Missing;
                if (end) return true;
                if (counts) return note(key.source,key.identity_key,key.utc_start_ms,true);
                if (intervals) {
                    cached = false;
                    return with_file(fs,PageUtc,O_RDWR | O_CREAT,[&](int utc_fd) {
                        UtcIndex tree(node,split);
                        return tree.update(utc_fd,next.version,next.utc,Interval::from(key),false);
                    });
                }
                return affected(*this, fd, key, hit);
            });
        })) return false;
        if (end) return true;
        if (hit) {
            sd.end();
            bool staged = false;
            repair_row = &key;
            const bool ok = parse(key, [&](Parts &parts) {
                if (staged || !parts.count) return false;
                staged = stage_recording(parts);
                return staged;
            });
            repair_row = nullptr;
            if (!ok || !staged || !sd.acquire() || card_epoch() != next.epoch) return false;
            cached = false;
        } else if (sd.yield_requested()) {
            sd.end();
            if (!sd.acquire() || card_epoch() != next.epoch) return false;
        }
    }
}

bool Append::add(const Session &sd, Parts &parts, uint32_t binding, bool changed, const V6::RecordingRow *walked) {
    using namespace V6;
    return sd.run([&](fs::FS &fs) {
        const auto gen = next.version;
        if (covers(repairing.day) && !repair_row) {
            bool done = false;
            if (!with_file(fs, PagePaths, O_RDONLY, [&](int fd) {
                RecordingRow key{};
                if (!describe_recording(parts, binding, key)) return false;
                RecordingIndex index(node, split, capacity_failed);
                const auto found = index.find(fd, current.paths, key);
                return found == RecordingIndex::Lookup::Missing ||
                    (found == RecordingIndex::Lookup::Found && affected(*this, fd, key, done));
            })) return false;
            if (done) return true;
        }
        if (walked && !repair_row) {
            RecordingRow row;
            if (!describe_recording(parts, binding, row)) return false;
            row.refs = walked->refs;
            // No reread was requested for CRC. Keep an earlier complete BIN
            // digest only when the independent replacement evidence agrees.
            if (row.type == RecordingType::Bin && !row.crc_valid && walked->crc_valid &&
                same_samples(row, *walked, changed)) {
                memcpy(row.content_crc_le, walked->content_crc_le, sizeof(row.content_crc_le));
                row.crc_valid = walked->crc_valid;
            }
            if (!memcmp(&row, walked, sizeof(row)) && same_samples(row, *walked, changed)) {
                // The cached path row proves file identity, not its EDF axis.
                // Compare canonical descriptors in day order, using the same
                // two scratch pages until an edit needs them.
                bool equal = true;
                DayAccess access{fs,0,damage};
                DayReader reader{node, split, read_month_page, &access};
                for (size_t i = 0; equal && i < parts.count; ++i) {
                    const auto &b = parts.p[i];
                    const auto day = block_days(b).first;
                    access.day = day;
                    unsigned date;
                    const auto *month = current.month(month_of(day, &date));
                    if (!month) { equal = false; break; }
                    bool wrap = checked_day.started && checked_day.date == day;
                    for (;;) {
                        BlockRow old;
                        const auto got = reader.next({seal.root.generation, *month}, date, day, checked_day, old);
                        if (got == DayReader::Lookup::Error) return false;
                        if (got == DayReader::Lookup::Missing) {
                            if (!wrap) { equal = false; break; }
                            checked_day = {}; wrap = false;
                        } else if (old.first == b.first && old.folder_date == row.folder_date &&
                                   !strcmp(old.source, row.source) && !strcmp(old.filename, row.filename)) {
                            equal = same_layout(old, parts.recordings.p[0], b);
                            break;
                        }
                    }
                }
                if (equal) return current.utc.generation || update_interval(*this, fs, nullptr, walked);
            }
        }
        checked_day = {};
        bool unchanged = false;
        RecordingIndex index(node, split, capacity_failed);
        if (!with_file(fs, PagePaths, O_RDWR | O_CREAT, [&](int fd) {
                if (next.paths.generation == gen && !current.paths.generation) {
                    RecordingRow key;
                    if (!describe_recording(parts, binding, key) ||
                        index.find(fd, next.paths, key) != RecordingIndex::Lookup::Missing) return false;
                }
                RecordingRow old{}, stored{};
                auto prior = [&](RecordingRef link, BlockRow &row) {
                    unsigned date;
                    const auto *month = current.month(month_of(link.day, &date));
                    DayAccess access{fs,link.day,damage};
                    DayReader reader{node, split, read_month_page, &access};
                    return month && reader.find({seal.root.generation, *month}, date, link.day,
                                                link.block_id, row) == DayReader::Lookup::Found;
                };
                return stage_recording_index(index, fd, current, gen, next, parts, binding, changed, leaf,
                    [](void *ctx, RecordingRef link, BlockRow &row) {
                        return (*static_cast<decltype(prior) *>(ctx))(link, row);
                    }, &prior, &old, &unchanged, repair_row ? repair_row : walked, &stored, repair_row != nullptr) &&
                    (unchanged ? current.utc.generation || update_interval(*this, fs, nullptr, &old) :
                     unlink_blocks(*this, fs, fd, old) && update_interval(*this, fs, old.count ? &old : nullptr, &stored));
            })) return false;
        if (unchanged) return true;
        return write_blocks(fs, parts, binding);
    });
}

bool Append::write_blocks(fs::FS &fs, Parts &parts, uint32_t binding) {
    using namespace V6;
    for (size_t first = 0; first < parts.count;) {
        const auto days = block_days(parts.p[first]);
        const unsigned owner = month_of(days.first);
        size_t end = first + 1;
        while (end < parts.count && end - first < RowsPerLeaf && block_days(parts.p[end]) == days) ++end;
        LeafSelection rows{};
        for (unsigned d = days.first; d <= days.second; ++d) {
            unsigned date;
            const auto month = month_of(d, &date);
            if (!with_month(fs, month, O_RDWR | O_CREAT, [&](int fd) {
                    return edit_day(*this, fd, month, date, d, [&](DaySegment &s, Ref staged, Ref active, Ref prev, bool known) {
                        if (d == days.first && !write_leaf(*this, fd, owner, d, parts, first, end, binding,
                                days.first == days.second && (known || staged.generation == next.version) ?
                                &s : nullptr, active, prev, rows)) return false;
                        return s.append(rows, leaf) == DaySegment::Added::Ok;
                    });
                })) return false;
        }
        first = end;
    }
    return true;
}

void Append::export_path(const char *path) {
    if (!path || !strcmp(path,"/") || !strcasecmp(path,"/airbridge")) { export_full=true; return; }
    if (strncasecmp(path,OximetryCsv::Root,sizeof(OximetryCsv::Root)-1)) return;
    const auto *tail=strlen(path)>sizeof(OximetryCsv::Root) ? strchr(path+sizeof(OximetryCsv::Root),'/') : nullptr;
    if (tail && !strncmp(tail,"/clock",6) && (!tail[6] || tail[6]=='/')) return;
    std::string name(path);
    if (name.size()>4 && name.substr(name.size()-4)==".rev" &&
        name.size()>12 && name[name.size()-13]=='/') name.resize(name.size()-4);
    const auto scope=SdStorage::oximetry_folder(name.c_str());
    if (!*scope.source || !*scope.day) { export_full=true; return; }
    OxiExport::Day day{};
    strcpy(day.source,scope.source); day.date=strtoul(scope.day,nullptr,10);
    export_changes.add(day,next.version);
}

bool Append::finish_exports(bool cold) {
    using namespace V6;
    export_files=files_revision(FileScope::OximetryExport);
    export_unknown=files_revision(FileScope::OximetryExportUnknown);
    {
        OxiArchive::Turn sd;
        if (!sd.acquire() || !sd.run([&](fs::FS &fs) {
            uint64_t last;
            const auto replay=OxiIntent::since(fs,next.applied_intent,last,[&](const OxiIntent::Entry &e) {
                export_path(e.path); if (*e.destination) export_path(e.destination);
                return true;
            });
            if (replay==OxiIntent::Replay::Error) return false;
            export_full |= replay==OxiIntent::Replay::Full;
            next.applied_intent=last;
            return true;
        })) return false;
    }
    OxiExport::Day touched[OxiExport::Changes::Limit];
    unsigned touched_count=0;
    for (unsigned i=0; i<export_changes.count; ++i) {
        const auto &e=export_changes.entries[i];
        if (e.generation==next.version) touched[touched_count++]=e.day;
    }
    export_full |= intent_full || export_changes.format!=1;
    const bool full=(cold || export_full || export_changes.floor==next.version) &&
        (!exports_inventoried || export_inventory_files!=export_files);
    if (export_full || bindings_dirty) export_changes.reset(next.version);
    bool inventoried=!export_projection_failed;
    if (inventoried && full) inventoried=inventory(false,"",{},true);
    else if (inventoried) {
        // A local commit has at most Limit changed days. Projection reads
        // happen before sealing, and never from an export callback.
        for (unsigned i=0; i<touched_count && inventoried; ++i) {
            const auto &day=touched[i];
            char date[9]; snprintf(date,sizeof(date),"%08u",unsigned(day.date));
            inventoried=inventory(false,day.source,{},true,date);
        }
    }
    if (!inventoried) {
        // This projection contains only replaceable FAT metadata. Publish a
        // fresh tree only after a complete walk, forcing every account full.
        // Original indexes and the previously sealed root remain untouched.
        const auto saved=current.export_days;
        current.export_days={}; next.export_days={};
        export_projection_failed=false;
        export_changes.reset(next.version);
        inventoried=inventory(false,"",{},true);
        current.export_days=saved;
        if (!inventoried) return false;
    }
    if (export_changes.floor!=next.version) {
        // CSV-only edits still need the original's UTC windows. Deleted and
        // moved originals are looked up in both roots, never reconstructed
        // from the filename date or EDF report pages.
        for (unsigned i=0; i<export_changes.count; ++i) {
            const auto e=export_changes.entries[i];
            if (e.generation!=next.version || e.from || e.to) continue;
            OxiArchive::Turn sd;
            if (!sd.acquire() || !sd.run([&](fs::FS &fs) {
                return with_file(fs,PagePaths,O_RDONLY,[&](int fd) {
                    for (const auto root : {current.paths,next.paths}) {
                        if (!root.generation) continue;
                        RecordingRow row{}; strcpy(row.source,e.day.source); row.folder_date=e.day.date;
                        bool cached=false;
                        for (;;) {
                            const auto got=RecordingIndex::adjacent(fd,root,row,false,node,cached);
                            if (got==RecordingIndex::Lookup::Error) return false;
                            if (got==RecordingIndex::Lookup::Missing || strcmp(row.source,e.day.source) ||
                                row.folder_date!=e.day.date) break;
                            export_changes.add(e.day,next.version,row.utc_start_ms,row.utc_end_ms);
                        }
                    }
                    return true;
                });
            })) return false;
            if (export_changes.floor==next.version) break;
        }
    }
    return export_files==files_revision(FileScope::OximetryExport);
}

bool Append::commit(const Session &sd, uint32_t ring_files, uint32_t live_files,
                    const uint32_t *edf_revision, Identity &result) {
    using namespace V6;
    if (next.epoch != card_epoch()) return false;
    if (next.clocks.generation) next.inventory_format=V6::Root::IndexedClocks;
    const bool same = current.version && current.epoch == next.epoch && current.applied_intent == next.applied_intent &&
        current.inventory_format == next.inventory_format && current.edf_generation == next.edf_generation &&
        current.zone_crc == next.zone_crc && current.csv_rules == next.csv_rules &&
        !memcmp(&current.export_days,&next.export_days,sizeof(next.export_days)) &&
        !memcmp(&published_changes,&export_changes,sizeof(export_changes)) &&
        current.edf_windows.generation == next.edf_windows.generation &&
        !memcmp(&current.clock_files,&next.clock_files,sizeof(next.clock_files)) &&
        !memcmp(&current.clocks,&next.clocks,sizeof(next.clocks)) &&
        !bindings_dirty && !utc_dirty && current.paths.address == next.paths.address &&
        current.paths.generation == next.paths.generation &&
        std::none_of(std::begin(dirty_months), std::end(dirty_months), [](uint8_t bits) { return bits != 0; });
    const auto ok = sd.run([&](fs::FS &fs) {
        if (next.epoch != card_epoch() || export_files != files_revision(FileScope::OximetryExport) ||
            ring_files != files_revision(FileScope::Oximetry) ||
            live_files != files_revision(FileScope::LiveOximetry) ||
            (edf_revision && *edf_revision != EdfCatalog::revision())) return false;
        if (same) {
#if AB_USB_MSC_ENABLED
            if (usb_pending) oximetry_reconciled();
#endif
            return true;
        }
        if (bindings_dirty) {
            if (!with_file(fs, PageBindings, O_RDWR | O_CREAT, [&](int fd) {
                    if (!spare(0, next.version, current.bindings, previous.bindings, next.bindings)) return false;
                    auto ref = next.bindings;
                    for (size_t i = 0;; i += BindingsPerPage, ref.address += 3) {
                        const auto n = std::min<size_t>(BindingsPerPage, bindings.count - i);
                        node.init(Kind::Bindings, ref, n);
                        node.put(0, bindings.p + i, n * sizeof(DeviceBinding));
                        node.finish();
                        if (!write_page(fd, node)) return false;
                        if (n < BindingsPerPage) return !::fsync(fd);
                    }
                })) return false;
        }
        auto flush = [&] {
            const auto sync = [](int fd) { return ::fsync(fd) == 0; };
            for (unsigned i = 0; i < sizeof(dirty_months); ++i)
                for (unsigned bits = dirty_months[i]; bits; bits &= bits - 1)
                    if (!with_month(fs, i * 8 + __builtin_ctz(bits), O_RDWR, sync)) return false;
            return (!utc_dirty || with_file(fs, PageUtc, O_RDWR, sync)) &&
                   ((!next.paths.generation && !next.clock_files.generation && !next.clocks.generation &&
                     !next.export_days.generation) ||
                    with_file(fs, PagePaths, O_RDWR, sync));
        };
        V6::Seal pub{next.epoch, next.archive_id, {}, 0};
        if (!spare(0, next.version, seal.root, older.root, pub.root)) return false;
        node.init(Kind::Root, pub.root, next.month_count);
        node.put(0, &next, sizeof(next));
        node.put(Root::ExportChangesOffset, &export_changes, sizeof(export_changes));
        node.finish();
        const bool sealed = with_file(fs, PageRoot, O_RDWR | O_CREAT, [&](int roots) {
            return with_file(fs, PageSeal, O_RDWR, [&](int seals) {
                return V6::publish(roots, seals, pub, node, [](void *ctx) {
                    return (*static_cast<decltype(flush) *>(ctx))();
                }, &flush);
            });
        });
#if AB_USB_MSC_ENABLED
        if (sealed && usb_pending) oximetry_reconciled();
#endif
        return sealed;
    });
    if (ok) {
        const auto &root = same ? current : next;
        result = {root.archive_id, root.version, root.version};
    }
    return ok;
}
}
#endif

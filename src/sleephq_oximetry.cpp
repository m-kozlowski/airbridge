#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "sleephq_oximetry.h"
#include "oxi_day_registry.h"

namespace SleepHqOximetry {
namespace {
using ReportOximetry::Original;
using OxiExport::File;
using SdStorage::Session;

inline bool overlaps(const Original &a, const Original &b) {
    return !strcmp(a.device, b.device) && a.start < b.end && b.start < a.end;
}

inline time_t closing_noon(int64_t start_ms) {
    time_t when = start_ms / 1000;
    tm local{};
    if (!localtime_r(&when, &local)) return 0;
    if (local.tm_hour >= 12) ++local.tm_mday;
    local.tm_hour = 12;
    local.tm_min = local.tm_sec = 0;
    local.tm_isdst = -1;
    return mktime(&local);
}

inline std::string_view day(const Original &r) { return {r.name + (r.live ? 5 : 0), 8}; }

struct Folder {
    char source[sizeof(Original::source)]{}, date[9]{};
    explicit Folder(const Original &r) {
        strlcpy(source, r.source, sizeof(source));
        day(r).copy(date, 8);
    }
    Folder() = default;
    bool operator<(const Folder &b) const {
        const auto cmp = strcmp(source, b.source);
        return cmp ? cmp < 0 : strcmp(date, b.date) > 0;
    }
    bool matches(const Original &r) const { return !strcmp(source, r.source) && date == day(r); }
};

inline bool before(const Original &a, const Original &b) {
    int cmp = strcmp(a.source, b.source);
    if (cmp) return cmp < 0;
    const auto d = day(a).compare(day(b));
    return d ? d > 0 : strcmp(a.name, b.name) < 0;
}

// Start at cursor 0. Every nonfinal page has six originals; a short or
// empty page ends the sequence. Nonempty pages advance the opaque cursor.
using ReadPage = std::function<bool(uint32_t &, Original (&)[6], unsigned &)>;

// An immutable span cursor skips chart blocks. Each range describes whole
// cursor reads, including their UTC bounds (not the date in the filename).
struct Range {
    Folder low, high;
    int64_t start, end;
    uint32_t first, limit, base;
    unsigned pages = 1;
    bool clean = true;
    bool same_source(const Range &b) const {
        return !strcmp(low.source, high.source) && !strcmp(b.low.source, b.high.source) &&
               !strcmp(low.source, b.low.source);
    }
    void include(const Range &b) {
        low = std::min(low, b.low); high = std::max(high, b.high);
        start = std::min(start, b.start); end = std::max(end, b.end);
        limit = b.limit; pages += b.pages;
        clean &= b.clean;
    }
};

struct Candidate : Original {
    File::Stamp stamp{};
    uint32_t index;
    bool published = false, confirmed = false, blocked = false, remember = false;
    bool pending() const { return published && !confirmed && !blocked; }
    bool suppressed_by(const Candidate &other, bool counted = false) const {
        return other.published && (other.confirmed || counted || (live && !other.live)) && overlaps(*this, other);
    }
};

struct Window {
    static constexpr unsigned Slots = 64, MaxRanges = 256;
    Range ranges[MaxRanges];
    unsigned ranges_used = 0;
    uint32_t total = 0;
    Candidate rows[Slots];
    unsigned used = 0;
    Original batch[6];
    char selected[sizeof(Original::device)]{};
    // Ordered, disjoint UTC spans for a device prove no other recording
    // can suppress it. Out-of-order data or excess devices use the full check.
    struct Timeline { char device[sizeof(Original::device)]{}; int64_t end; bool ordered; } timelines[16]{};
    Timeline *timeline(const Original &o) {
        for (auto &t : timelines) if (!*t.device || !strcmp(t.device, o.device)) return &t;
        return nullptr;
    }
    bool disjoint(const Original &o) {
        auto *t = timeline(o);
        return t && *t->device && t->ordered;
    }
    bool accepts(const Original &o) const { return !*selected || !strcmp(selected, o.device); }
    bool eligible(const Candidate &c, const Downloads &downloads, time_t now, time_t &deadline) const {
        if (!c.pending() || std::any_of(rows, rows + used, [&](const Candidate &o) {
            return &o != &c && c.suppressed_by(o);
        })) return false;
        if (c.live && downloads(c.device)) {
            const auto noon = closing_noon(c.start);
            if (now < noon) {
                if (!deadline || deadline > noon) deadline = noon;
                return false;
            }
        }
        return true;
    }

    bool index(const ReadPage &read, const Stop &stop, std::string_view pref,
               const std::function<bool(const Original &, bool &)> &check_clean) {
        bool exact = false, ambiguous = false;
        uint32_t width = 1;
        uint32_t cursor = 0;
        unsigned n;
        do {
            const auto first = cursor;
            if (stop() || !read(cursor, batch, n)) return false;
            if (!n) break;
            if (!cursor || cursor == first || n > 6 || UINT32_MAX - total < n) return false;
            Range r{Folder(batch[0]), Folder(batch[0]), batch[0].start, batch[0].end, first, cursor, total};
            for (unsigned i = 0; i < n; ++i) {
                const auto &o = batch[i];
                if (r.clean && !check_clean(o, r.clean)) return false;
                if (auto *t = timeline(o)) {
                    if (!*t->device) { strlcpy(t->device, o.device, sizeof(t->device)); t->ordered = true; }
                    else t->ordered &= o.start >= t->end;
                    t->end = o.end;
                }
                const Folder f(o);
                r.low = std::min(r.low, f); r.high = std::max(r.high, f);
                r.start = std::min(r.start, o.start); r.end = std::max(r.end, o.end);
                if (exact || pref == "auto") continue;
                if (pref == o.device) { exact = true; ambiguous = false; }
                else if (pref != o.source && pref != o.serial) continue;
                else ambiguous |= *selected && strcmp(selected, o.device);
                strlcpy(selected, o.device, sizeof(selected));
            }
            total += n;
            if (ranges_used && ranges[ranges_used - 1].pages < width && ranges[ranges_used - 1].same_source(r)) {
                ranges[ranges_used - 1].include(r);
                continue;
            }
            if (ranges_used == MaxRanges) {
                // Do not turn a source transition into a years-wide UTC
                // range unless every remaining pair straddles a transition.
                unsigned kept = 0;
                for (unsigned i = 0; i < ranges_used; ++i) {
                    auto merged = ranges[i];
                    if (i + 1 < ranges_used && merged.same_source(ranges[i + 1])) merged.include(ranges[++i]);
                    ranges[kept++] = merged;
                }
                if (kept == MaxRanges) {
                    kept = 0;
                    for (unsigned i = 0; i < ranges_used; i += 2) {
                        ranges[i].include(ranges[i + 1]); ranges[kept++] = ranges[i];
                    }
                }
                ranges_used = kept;
                width = std::max(width, 1u + total / (6 * MaxRanges / 2));
            }
            ranges[ranges_used++] = r;
        } while (n == 6);
        if (ambiguous) selected[0] = 0;
        std::sort(ranges, ranges + ranges_used, [](const Range &a, const Range &b) { return a.low < b.low; });
        return true;
    }

    template<class Row> bool each(const Range &r, const ReadPage &read, const Stop &stop, Row row) {
        uint32_t pos = r.first, i = r.base;
        // A cursor identifies a position in this sealed view, not its rank.
        // Reused physical slots can put the next page before the current one.
        for (unsigned page = 0; page < r.pages; ++page) {
            const auto prev = pos;
            unsigned n;
            const bool last = page + 1 == r.pages;
            if (stop() || !read(pos, batch, n) || pos == prev || !n || n > 6 ||
                (!last && n != 6) || (pos == r.limit) != last) return false;
            for (unsigned j = 0; j < n; ++j, ++i) if (!row(batch[j], i)) return false;
        }
        return true;
    }

    bool next(const ReadPage &read, const Stop &stop, const Original *after, const char *from, const char *to) {
        used = 0;
        const Folder lower = after ? Folder(*after) : Folder{};
        for (unsigned k = 0; k < ranges_used; ++k) {
            const auto &r = ranges[k];
            if (r.clean) continue;
            if (after && r.high < lower) continue;
            if (used == Slots && Folder(rows[0]) < r.low) break;
            if (!each(r, read, stop, [&](const Original &o, uint32_t index) {
                if ((*from && (day(o) < from || day(o) > to)) || (after && !before(*after, o))) return true;
                if (used == Slots) {
                    if (!before(o, rows[0])) return true;
                    std::pop_heap(rows, rows + used, before);
                    --used;
                }
                auto &c = rows[used++];
                c = {}; static_cast<Original &>(c) = o; c.index = index;
                std::push_heap(rows, rows + used, before);
                return true;
            })) return false;
        }
        std::sort_heap(rows, rows + used, before);
        return true;
    }
};

// A count simulates receipts but must never write one. Remember only winners
// with an overlapping candidate in a later window. Spill bits, not originals.
struct Counted {
    static constexpr unsigned Bytes = 4096;
    uint8_t bits[Bytes]{};
    uint32_t current = 0, pages = 1;
    bool dirty = false, spilled = false;
    bool mark(const Session &sd, uint32_t index, bool set, bool &result, const Stop &stop) {
        constexpr auto table = OxiDayRegistry::Scratch::ExportCount;
        const auto page = index / (Bytes * 8);
        auto io = [&](bool write, uint32_t p, bool truncate) {
            return OxiDayRegistry::scratch_io(sd, table, write, uint64_t(p) * (Bytes + sizeof(uint32_t)),
                                              bits, Bytes, truncate);
        };
        if (page != current) {
            if (page >= pages && !set) { result = false; return true; }
            spilled = true;
            if ((dirty || pages == 1) && !io(true, current, pages == 1)) return false;
            if (page >= pages) {
                memset(bits, 0, sizeof(bits));
                while (pages <= page) {
                    if (stop() || !io(true, pages, false)) return false;
                    ++pages;
                }
            } else if (!io(false, page, false)) return false;
            current = page; dirty = false;
        }
        auto &value = bits[index / 8 % Bytes];
        const auto mask = 1u << (index % 8);
        if (set) { value |= mask; dirty = true; }
        result = (value & mask) != 0;
        return true;
    }
};

struct Receipts {
    const Session &sd;
    const std::string &account;
    struct Day {
        Folder f;
        uint64_t revision = 0;
        bool clean = false;
    } cache[4];
    unsigned slot = 0;

    std::string relative(const Original &o) const { return std::string(o.source) + "/" + std::string(day(o)); }
    File file(const Candidate &c) const {
        const auto path = relative(c) + "/" + c.name;
        return {std::string(OximetryCsv::Root) + "/" + path, path, account + "/ox/" + path, c.stamp.size, c.stamp};
    }
    const Day *lookup(const Original &o) {
        for (const auto &d : cache) if (d.f.matches(o)) return &d;
        const auto path = relative(o);
        uint64_t rev, saved;
        if (!OxiExport::revision(sd, std::string(OximetryCsv::Root) + "/" + path, rev)) return nullptr;
        const auto receipt = OxiExport::read(sd, account + "/ox/" + path + ".done", saved);
        if (receipt == OxiExport::Read::Error) return nullptr;
        auto &d = cache[slot++ % 4];
        d = {Folder(o), rev, rev && receipt == OxiExport::Read::Ok && saved == rev};
        return &d;
    }
    bool inspect(Candidate &c) {
        using namespace OxiExport;
        const auto *d = lookup(c);
        if (!d) return false;
        auto f = file(c);
        File::Stamp saved{};
        const auto receipt = read(sd, f.receipt + ".done", saved);
        if (receipt == Read::Error) return false;
        if (d->clean && receipt == Read::Ok) {
            c.published = c.confirmed = true;
            return true;
        }
        bool exists = false;
        if (!sd.run([&](fs::FS &fs) { exists = fs.exists(f.local.c_str()); return true; })) return false;
        if (!exists) return true;
        if (!OxiExport::inspect(sd, c.source, c.name, Kind::Csv, true, f, c.published)) return false;
        c.stamp = f.stamp;
        c.confirmed = c.published && receipt == Read::Ok && saved == c.stamp;
        return true;
    }
    bool known_clean(const Original &o, bool &clean) {
        const auto *d = lookup(o);
        if (!d) return false;
        clean = d->clean;
        if (!clean) return true;
        File::Stamp stamp;
        const auto receipt = OxiExport::read(sd, account + "/ox/" + relative(o) + "/" + o.name + ".done", stamp);
        clean = receipt == OxiExport::Read::Ok;
        return receipt != OxiExport::Read::Error;
    }
    bool finish(const Day &d) const {
        if (!d.revision || d.clean) return true;
        const auto path = std::string(d.f.source) + "/" + d.f.date;
        uint64_t current;
        return OxiExport::revision(sd, std::string(OximetryCsv::Root) + "/" + path, current) &&
               current == d.revision && OxiExport::save(sd, account + "/ox/" + path + ".done", current);
    }
    bool acknowledge(const File &f) const {
        if (!OxiExport::save(sd, f.receipt + ".done", f.stamp)) return false;
        const auto journal = f.receipt + ".import";
        return sd.mutate(journal.c_str(), [&](fs::FS &fs) {
            return !fs.exists(journal.c_str()) || fs.remove(journal.c_str());
        });
    }
};

bool sync_pages(const Session &sd, const std::string &account, const ReadPage &read, std::string_view pref,
                 const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
                 const Downloads &downloads, time_t now, time_t &deadline) {
    deadline = 0;
    if (pref.empty()) return true;
    struct Work : Window { Counted counted; };
    static_assert(sizeof(Work) <= 56 * 1024);
    auto *mem = aircannect::Memory::alloc_large(sizeof(Work), false);
    if (!mem) return false;
    std::unique_ptr<Work, decltype(&aircannect::Memory::free)> owner(new (mem) Work{}, aircannect::Memory::free);
    auto &w = *owner;
    Receipts receipts{sd, account, {}};
    const auto in_range = [&](const Original &o) { return !*from || (day(o) >= from && day(o) <= to); };
    if (!w.index(read, stop, pref, [&](const Original &o, bool &clean) {
        if (!in_range(o)) return true;
        // Alias resolution needs the complete index. Don't touch receipts
        // from another device before we know which device was selected.
        if (pref != "auto" && pref != o.device) { clean = false; return true; }
        return receipts.known_clean(o, clean);
    })) return false;
    if (pref != "auto" && !*w.selected) return !stop();

    Receipts::Day current;
    bool complete = false, visited = false;
    Original after{};
    const auto ok = [&] {
        for (;;) {
            if (!w.next(read, stop, *after.name ? &after : nullptr, from, to)) return false;
            if (!w.used) break;
            bool pending = false;
            for (unsigned i = 0; i < w.used; ++i) {
                auto &c = w.rows[i];
                if (!w.accepts(c)) continue;
                if (stop() || !receipts.inspect(c)) return false;
                pending |= c.pending() && !w.disjoint(c);
            }
            for (unsigned k = 0; pending && k < w.ranges_used; ++k) {
                const auto &r = w.ranges[k];
                auto interested = [&](const Candidate &c) {
                    return c.pending() && c.start < r.end && r.start < c.end &&
                           !w.disjoint(c);
                };
                if (std::none_of(w.rows, w.rows + w.used, interested)) continue;
                if (!w.each(r, read, stop, [&](const Original &o, uint32_t index) {
                    const bool later = before(w.rows[w.used - 1], o);
                    const bool target = in_range(o);
                    if (!r.clean && target && !later && (!*after.name || before(after, o))) return true;
                    Candidate other{};
                    static_cast<Original &>(other) = o;
                    bool inspected = false, simulated = false;
                    for (unsigned i = 0; i < w.used; ++i) {
                        auto &c = w.rows[i];
                        if (!interested(c) || !overlaps(c, o)) continue;
                        if (!inspected) {
                            if (!receipts.inspect(other) ||
                                (count_only && !w.counted.mark(sd, index, false, simulated, stop))) return false;
                            inspected = true;
                        }
                        c.blocked |= c.suppressed_by(other, simulated);
                        c.remember |= count_only && later && target && other.published && !other.confirmed;
                    }
                    return true;
                })) return false;
            }
            for (unsigned i = 0; i < w.used; ++i) {
                auto &c = w.rows[i];
                if (stop()) return false;
                if (!current.f.matches(c)) {
                    if (visited && complete && !count_only && !receipts.finish(current)) return false;
                    current.f = Folder(c);
                    visited = false;
                    complete = true;
                }
                if (!w.accepts(c)) {
                    complete = false;
                    continue;
                }
                if (!visited) {
                    const auto *d = receipts.lookup(c);
                    if (!d) return false;
                    current = *d;
                    visited = true;
                }
                if (w.eligible(c, downloads, now, deadline)) {
                    const auto f = receipts.file(c);
                    if (!visit(f) || (!count_only && !receipts.acknowledge(f))) return false;
                    if (c.remember && !w.counted.mark(sd, c.index, true, c.confirmed, stop)) return false;
                    c.confirmed = true;
                }
                complete &= c.confirmed;
            }
            after = w.rows[w.used - 1];
            if (w.used < Window::Slots) break;
        }
        return !stop() && (!visited || !complete || count_only || receipts.finish(current));
    }();
    if (w.counted.spilled && !OxiDayRegistry::clear_count_scratch(sd)) return false;
    return ok;
}
}

bool sync(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready) {
    const auto archive = ReportOximetry::export_identity();
    ready = archive.id != 0;
    OxiDayRegistry::View view;
    if (!ready || !view.open(sd, archive)) return false;
    const auto files = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    return sync_pages(sd, account, [&](auto &pos, auto &rows, auto &n) { return view.originals(sd, pos, rows, n); },
        preference, from, to, count_only, visit, [&] {
            if (stop()) return true;
            const auto current = ReportOximetry::export_identity();
            return current.id != archive.id || current.version != archive.version ||
                   files != SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
        }, downloads, now, deadline);
}
}
#endif

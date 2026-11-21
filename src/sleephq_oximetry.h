#pragma once

#include "oxi_export.h"
#include "report_oximetry.h"

namespace SleepHqOximetry {
using ReportOximetry::Original;
using OxiArchive::Items;
using OxiExport::File;

struct Candidate {
    const Original *r;
    File::Stamp stamp{};
    bool published = false, confirmed = false;
    std::string_view day() const { return {r->name + (r->live ? 5 : 0), 8}; }
};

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

// AirCANnect's two passes: inspect receipts across archive directories
// before preferring memory or allowing live fallback for the same device.
struct Plan : Items<Candidate> {
    time_t deadline = 0;
    const Items<Original> *filtered_catalog = nullptr;
    bool begin(const Items<Original> &originals, std::string_view pref) {
        if (pref.empty()) return true;
        if (pref != "auto") {
            filtered_catalog = &originals;
            std::string_view selected;
            bool ambiguous = false;
            for (size_t i = 0; i < originals.count; ++i) {
                const auto &r = originals.p[i];
                if (pref == r.device) { selected = r.device; ambiguous = false; break; }
                if (pref != r.source && pref != r.serial) continue;
                ambiguous |= !selected.empty() && selected != r.device;
                selected = r.device;
            }
            if (ambiguous || selected.empty()) return true;
            pref = selected;
        }
        for (size_t i = 0; i < originals.count; ++i) {
            const auto &r = originals.p[i];
            if ((pref == "auto" || pref == r.device) && !push({&r})) return false;
        }
        if (count > 1) std::sort(p, p + count, [](const Candidate &a, const Candidate &b) {
            int cmp = strcmp(a.r->source, b.r->source);
            if (cmp) return cmp < 0;
            if (a.day() != b.day()) return a.day() > b.day();
            return strcmp(a.r->name, b.r->name) < 0;
        });
        return true;
    }
    bool whole_directory(const Candidate &c) const {
        if (!filtered_catalog) return true;
        for (size_t i = 0; i < filtered_catalog->count; ++i) {
            const auto &r = filtered_catalog->p[i];
            if (strcmp(r.device, c.r->device) && !strcmp(r.source, c.r->source) &&
                Candidate{&r}.day() == c.day()) return false;
        }
        return true;
    }
    template<class Downloads> bool eligible(const Candidate &c, time_t now, Downloads downloads) {
        if (!c.published || c.confirmed) return false;
        for (size_t i = 0; i < count; ++i) {
            const auto &other = p[i];
            if (&c != &other && other.published && overlaps(*c.r, *other.r) &&
                (other.confirmed || (c.r->live && !other.r->live))) return false;
        }
        if (c.r->live && downloads(c.r->device)) {
            const auto noon = closing_noon(c.r->start);
            if (now < noon) {
                if (!deadline || deadline > noon) deadline = noon;
                return false;
            }
        }
        return true;
    }
};

template<class Visit, class Stop, class Downloads>
bool sync(const SdStorage::Session &sd, const std::string &account, Plan &plan, const char *from,
          const char *to, bool check_only, Visit visit, Stop stop, Downloads downloads, time_t now) {
    using namespace OxiExport;
    auto file = [&](const Candidate &c) {
        const auto relative = std::string(c.r->source) + "/" + std::string(c.day()) + "/" + c.r->name;
        return File{std::string(OximetryCsv::Root) + "/" + relative, relative,
                    account + "/ox/" + relative, c.stamp.size, c.stamp};
    };
    auto in_range = [&](const Candidate &c) { return !*from || (c.day() >= from && c.day() <= to); };
    auto relevant = [&](const Candidate &c) {
        return in_range(c) || std::any_of(plan.p, plan.p + plan.count, [&](const Candidate &other) {
            return in_range(other) && overlaps(*c.r, *other.r);
        });
    };
    struct Day { size_t first, end; uint64_t revision; bool clean; };
    Items<Day> days;
    for (size_t i = 0; i < plan.count;) {
        auto &first = plan.p[i];
        size_t end = i + 1;
        while (end < plan.count && first.day() == plan.p[end].day() &&
               !strcmp(first.r->source, plan.p[end].r->source)) ++end;
        if (!in_range(first) && std::none_of(plan.p + i, plan.p + end, relevant)) {
            i = end;
            continue;
        }
        const auto relative = std::string(first.r->source) + "/" + std::string(first.day());
        uint64_t rev, saved;
        if (stop() || !revision(sd, std::string(OximetryCsv::Root) + "/" + relative, rev)) return false;
        auto receipt = read(sd, account + "/ox/" + relative + ".done", saved);
        if (receipt == Read::Error) return false;
        const bool clean = rev && receipt == Read::Ok && rev == saved;
        if (!days.push({i, end, rev, clean})) return false;
        for (; i < end; ++i) {
            if (stop()) return false;
            auto &c = plan.p[i];
            if (!relevant(c)) continue;
            auto f = file(c);
            File::Stamp stamp{};
            receipt = read(sd, f.receipt + ".done", stamp);
            if (receipt == Read::Error) return false;
            if (clean && receipt == Read::Ok) { c.published = c.confirmed = true; continue; }
            // The BIN can be indexed before a derived CSV has been published.
            bool exists = false;
            if (!sd.run([&](fs::FS &fs) { exists = fs.exists(f.local.c_str()); return true; })) return false;
            if (!exists) continue;
            if (!inspect(sd, c.r->source, c.r->name, Kind::Csv, true, f, c.published)) return false;
            c.stamp = f.stamp;
            c.confirmed = c.published && receipt == Read::Ok && stamp == c.stamp;
        }
    }
    for (size_t d = 0; d < days.count; ++d) {
        const auto &day = days.p[d];
        auto &first = plan.p[day.first];
        if (!in_range(first)) continue;
        bool complete = true;
        for (size_t i = day.first; i < day.end; ++i) {
            if (stop()) return false;
            auto &c = plan.p[i];
            if (plan.eligible(c, now, downloads)) {
                auto f = file(c);
                if (!visit(f)) return false;
                if (!check_only) {
                    if (!save(sd, f.receipt + ".done", c.stamp)) return false;
                    const auto journal = f.receipt + ".import";
                    if (!sd.mutate(journal.c_str(), [&](fs::FS &fs) {
                        return !fs.exists(journal.c_str()) || fs.remove(journal.c_str());
                    })) return false;
                }
                c.confirmed = true;
            }
            complete &= c.confirmed;
        }
        // A serial folder can contain multiple physical devices. A filtered
        // pass cannot certify its entire directory revision.
        if (!check_only && complete && !day.clean && day.revision && plan.whole_directory(first)) {
            const auto relative = std::string(first.r->source) + "/" + std::string(first.day());
            uint64_t current;
            if (!revision(sd, std::string(OximetryCsv::Root) + "/" + relative, current) ||
                current != day.revision || !save(sd, account + "/ox/" + relative + ".done", current))
                return false;
        }
    }
    return true;
}
}

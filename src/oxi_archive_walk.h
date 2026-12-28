#pragma once

#include "airsense_state.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "oxi_export_path.h"
#include "oxi_restart_probe.h"
#include "local_work.h"
#include <Arduino.h>
#include <FS.h>
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <type_traits>

namespace OxiArchive {
using namespace SdStorage;
struct Turn : Session {
    // Live recovery also walks the source tree. Its exit reason must never
    // change how the archive worker handles an interrupted scan.
    enum class Stop { None, Paused, AccessLost, InputsChanged, NoExecutor };
    inline static thread_local Stop stop = Stop::None;
    ~Turn() {
        end();
    }
    bool yield_requested() const {
        return TaskCoordination::local_scan() != TaskCoordination::Scan::Ready || Session::yield_requested();
    }
    bool acquire() {
        const auto epoch = card_epoch();
        set_admission_notify([](void *task) { xTaskNotifyGive(static_cast<TaskHandle_t>(task)); },
                             xTaskGetCurrentTaskHandle());
        using TaskCoordination::Scan;
        while (card_epoch() == epoch) {
            auto state = TaskCoordination::local_scan();
            if (state != Scan::Ready || begin()) {
                if (state == Scan::Ready) state = TaskCoordination::local_scan();
                if (state == Scan::Ready && card_epoch() == epoch) return true;
                end();
                stop = state == Scan::Paused ? Stop::Paused : Stop::AccessLost;
                return false;
            }
            const auto wait_ms = admission_retry_ms();
            if (!wait_ms) { stop = Stop::NoExecutor; return false; }
            // Release is a hint, not a grant. Refresh the ticket before it
            // expires, also covering a full queue or a change to USB/therapy.
#ifdef AB_OXI_RESTART_PROBE
            const auto started = millis();
#endif
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
#ifdef AB_OXI_RESTART_PROBE
            if (auto *c = OxiRestartProbe::current()) c->sd_wait_ms += millis() - started;
#endif
        }
        stop = Stop::AccessLost;
        return false;
    }
    bool resume_unchanged() {
        const auto rings = files_revision(FileScope::Oximetry);
        const auto live = files_revision(FileScope::LiveOximetry);
        const auto epoch = card_epoch();
        end();
        if (!acquire()) return false;
        if (epoch == card_epoch() && rings == files_revision(FileScope::Oximetry) &&
            live == files_revision(FileScope::LiveOximetry)) return true;
        stop = Stop::InputsChanged;
        return false;
    }
};

inline bool no_capacity(bool *failed) {
    if (failed) *failed = true;
    return false;
}

// FAT names are copied before descending: there are only two background
// readers. Large directories stay in PSRAM, not on the BLE or recorder stack.
template <class T> struct Items {
    static_assert(std::is_trivially_copyable_v<T>);
    T *p = nullptr;
    size_t count = 0, capacity = 0;
    ~Items() { clear(); }
    void swap(Items &other) {
        std::swap(p, other.p);
        std::swap(count, other.count);
        std::swap(capacity, other.capacity);
    }
    void clear() {
        aircannect::Memory::free(p);
        p = nullptr;
        count = capacity = 0;
    }
    bool push(const T &item, bool *capacity_failed = nullptr) {
        if (count == capacity) {
            size_t next = capacity ? capacity * 2 : 8;
            auto *q = next > 65536 ? nullptr : static_cast<T *>(
                aircannect::Memory::realloc_large(p, sizeof(T) * next, sizeof(T) * next <= 4096));
            if (!q) return no_capacity(capacity_failed);
            p = q;
            capacity = next;
        }
        new (&p[count++]) T(item);
        return true;
    }
};

struct Name {
    char text[34]{};
};
template<class T> void sort_names(Items<T> &items) {
    if (items.count > 1) std::sort(items.p, items.p + items.count,
        [](const T &a, const T &b) {
            const char *x = a.text, *y = b.text;
            while (*x && *x == *y) { ++x; ++y; }
            // Match the full path, including the slash after a source prefix.
            return (*x ? *x : '/') < (*y ? *y : '/');
        });
}

inline void sort_sources(Items<Name> &sources, bool path_tree_order) {
    if (!path_tree_order) sort_names(sources);
    else if (sources.count > 1) std::sort(sources.p, sources.p + sources.count,
        [](const Name &a, const Name &b) { return strcmp(a.text, b.text) < 0; });
}
inline bool digits(std::string_view s, size_t n) {
    return s.size() == n && s.find_first_not_of("0123456789") == s.npos;
}
template <class Visit>
bool entries(const Session &sd, const std::string &path, Visit visit) {
    Reader dir;
    if (!dir.open(sd, path.c_str(), true)) return dir.directory_missing() && sd.valid();
    Reader::Entry e{};
    bool end;
    while (dir.next(e, end)) {
        if (end) return true;
        if (!visit(e)) return false;
    }
    return false;
}

struct FileMeta { char text[41]{}; uint16_t fdate, ftime; uint32_t size; };
template<class Accept, class Store>
bool file_metadata(const std::string &dir, Accept accept, Store store) {
    Turn sd;
    return sd.acquire() && entries(sd, dir, [&](const Reader::Entry &e) {
        if (e.directory || e.size > UINT32_MAX || !accept(std::string_view(e.name))) return true;
        FileMeta f{{}, e.fdate, e.ftime, uint32_t(e.size)};
        return strlcpy(f.text, e.name, sizeof(f.text)) < sizeof(f.text) && store(f);
    });
}

template <class T, class Accept>
bool names(const Session &sd, const std::string &path, Items<T> &items, bool dirs, Accept accept,
           bool *capacity_failed = nullptr, const char *only = "") {
    return entries(sd, path, [&](const Reader::Entry &e) {
        if (e.directory != dirs || (*only && strcasecmp(only, e.name)) || !accept(std::string_view(e.name)))
            return true;
        T name;
        return strlcpy(name.text, e.name, sizeof(name.text)) < sizeof(name.text) && items.push(name, capacity_failed);
    });
}
template <class T, class Accept>
bool names(const std::string &path, Items<T> &items, bool dirs, Accept accept,
           bool *capacity_failed = nullptr, const char *only = "", const Session *inherited = nullptr) {
    Turn owned;
    return (inherited || owned.acquire()) && names(inherited ? *inherited : owned, path, items, dirs, accept, capacity_failed, only);
}

// Only the active branch survives a yield. A list that does not fit is
// read normally on the next turn. Never save a prefix or an SD handle.
template<size_t Limit, size_t Width>
struct SavedNames {
    static_assert(Limit <= UINT8_MAX);
    char text[Limit][Width];
    uint8_t count = 0;
};

template<class T, size_t N, size_t W, class Read>
bool list_names(Items<T> &items, SavedNames<N,W> *saved, Read read) {
    static_assert(W <= sizeof(T::text));
    if (saved && saved->count) {
        for (size_t i = 0; i < saved->count; ++i) {
            T item{};
            strlcpy(item.text, saved->text[i], sizeof(item.text));
            if (!items.push(item)) return false;
        }
        return true;
    }
    if (!read()) return false;
    if (saved && items.count <= N) {
        for (size_t i = 0; i < items.count; ++i)
            if (strlcpy(saved->text[i], items.p[i].text, W) >= W) return true;
        saved->count = items.count;
    }
    return true;
}

struct CalendarCursor {
    SavedNames<8,5> years;
    SavedNames<12,3> months;
    struct Day { uint32_t date, revision; };
    Day days[31];
    uint8_t count = 0;
};

// A sender merges the newest nonempty month of each source. Counts
// instead drain a source in order, reusing its open month of receipts.
struct NewestMonth {
    uint32_t before;
    bool found = false;
};

// Calendar traversal closes each listing before descending or calling an
// owner. The largest list is one month, independent of history length.
template<class Visit>
bool calendar_months(const std::string &root, bool sorted, bool *capacity_failed, Visit visit,
                     const Session *inherited = nullptr, uint32_t first_date = 0,
                     CalendarCursor *saved = nullptr, NewestMonth *newest = nullptr) {
    Items<Name> years;
    auto list = [&](const std::string &dir, Items<Name> &items, auto *slot, size_t width) {
        return list_names(items, slot, [&] {
            if (!names(dir, items, true, [=](auto n) { return digits(n, width); }, capacity_failed, "", inherited))
                return false;
            if (sorted) sort_names(items);
            if (newest && items.count > 1) std::reverse(items.p, items.p + items.count);
            return true;
        });
    };
    if (!list(root, years, saved ? &saved->years : nullptr, 4)) return false;
    for (size_t y = 0; y < years.count; ++y) {
        if (first_date && unsigned(atoi(years.p[y].text)) < first_date / 10000) continue;
        if (newest && unsigned(atoi(years.p[y].text)) > newest->before / 100) continue;
        const auto year = root + "/" + years.p[y].text;
        Items<Name> months;
        if (!list(year, months, saved ? &saved->months : nullptr, 2)) return false;
        for (size_t m = 0; m < months.count; ++m) {
            const auto month = year + "/" + months.p[m].text;
            const uint32_t ym = atoi(years.p[y].text)*100 + atoi(months.p[m].text);
            if (newest && ym >= newest->before) continue;
            if (ym >= first_date / 100 && !visit(month, ym)) return false;
            if (newest && newest->found) return true;
        }
        if (saved) saved->months.count = 0;
    }
    if (saved) saved->years.count = 0;
    return true;
}

// Fixed-width clock names sort numerically. Only the inventory needs FAT
// metadata and sorted paths. Clock selection keeps the original walk order.
template<bool Inventory, class Visit>
bool clock_files(const std::string &root, bool *capacity_failed, Visit visit) {
    struct Stamp { uint64_t ms; };
    struct Metadata : Stamp { uint16_t fdate, ftime; uint32_t size; };
    using Clock = std::conditional_t<Inventory, Metadata, Stamp>;
    return calendar_months(root, Inventory, capacity_failed, [&](const auto &month, uint32_t ym) {
        Items<Clock> files;
        if (!file_metadata(month, [](auto n) {
                return n.size() == 18 && digits(n.substr(0, 13), 13) && n.substr(13) == ".json";
            }, [&](const FileMeta &f) {
                const Stamp stamp{strtoull(f.text, nullptr, 10)};
                if constexpr (Inventory) return files.push({stamp, f.fdate, f.ftime, f.size}, capacity_failed);
                else return files.push(stamp, capacity_failed);
            })) return false;

        if constexpr (Inventory) {
            if (files.count > 1) std::sort(files.p, files.p + files.count,
                [](const Clock &a, const Clock &b) { return a.ms < b.ms; });
        }
        for (size_t i = 0; i < files.count; ++i) {
            const auto &clock = files.p[i];
            FileMeta f{};
            snprintf(f.text, sizeof(f.text), "%013llu.json", (unsigned long long)clock.ms);
            if constexpr (Inventory) {
                f.fdate = clock.fdate;
                f.ftime = clock.ftime;
                f.size = clock.size;
            }
            if (!visit(month, ym, f)) return false;
        }
        return true;
    });
}

template<class Visit>
bool recording_days_with_revisions(const std::string &root, const char *day,
                                    bool *capacity_failed, Visit visit, const Session *inherited = nullptr,
                                    uint32_t first_date = 0, CalendarCursor *saved = nullptr,
                                    NewestMonth *newest = nullptr) {
    if (*day) {
        Turn owned;
        const Session &sd = inherited ? *inherited : owned;
        Reader marker;
        if (!inherited && !owned.acquire()) return false;
        const auto path = OximetryCsv::day_directory(root,day) + ".rev";
        uint32_t revision = 0;
        if (marker.open(sd,path.c_str())) {
            if (marker.size()>UINT32_MAX) return false;
            revision=marker.size();
        } else if (!marker.missing()) return false;
        marker.close(); owned.end();
        return visit(day,revision);
    }
    return calendar_months(root,true,capacity_failed,[&](const auto &month,uint32_t ym) {
        struct Date {char text[9]{}; bool directory=false; uint32_t revision=0;};
        Items<Date> dates;
        const bool resumed = saved && saved->count;
        if (resumed) {
            for (size_t i = 0; i < saved->count; ++i) {
                Date date{};
                snprintf(date.text, sizeof(date.text), "%08u", unsigned(saved->days[i].date));
                date.directory = true;
                date.revision = saved->days[i].revision;
                if (!dates.push(date, capacity_failed)) return false;
            }
        } else {
            Turn owned;
            const Session &sd = inherited ? *inherited : owned;
            if ((!inherited && !owned.acquire()) || !entries(sd,month,[&](const Reader::Entry &e) {
                std::string_view name(e.name);
                const bool marker = name.size()==12 && !strcasecmp(e.name+8,".rev");
                if (marker) name=name.substr(0,8);
                else if (!e.directory) return true;
                if (!digits(name,8) || strtoul(e.name,nullptr,10)/100!=ym) return true;
                // A marker with the wrong type is corrupt, not revision zero.
                if (marker && (e.directory || e.size>UINT32_MAX)) return false;
                Date date{};name.copy(date.text,8);date.directory=e.directory;
                date.revision=e.directory?0:uint32_t(e.size);
                return dates.push(date,capacity_failed);
            })) return false;
        }
        if (!resumed && dates.count>1) std::sort(dates.p,dates.p+dates.count,[](const Date &a,const Date &b) {
            const int order=strcmp(a.text,b.text);
            return order ? order<0 : a.directory>b.directory;
        });
        // After the first deferred day, copy the remaining dates and their
        // paired markers without invoking the visitor again.
        if (saved) saved->count = 0;
        for (size_t i=0;i<dates.count;++i) {
            const auto &d=dates.p[i];
            if (!d.directory || (first_date && strtoul(d.text,nullptr,10) < first_date)) continue;
            if (newest) newest->found = true;
            const auto revision=i+1<dates.count && !strcmp(d.text,dates.p[i+1].text)
                ? dates.p[i+1].revision : d.revision;
            if (!saved || !saved->count) {
                if (visit(d.text,revision)) continue;
                if (!saved) return false;
            }
            if (saved->count == std::size(saved->days)) {
                saved->count = 0;
                return false;
            }
            saved->days[saved->count++] = {uint32_t(strtoul(d.text, nullptr, 10)), revision};
        }
        return !saved || !saved->count;
    }, inherited, first_date, saved, newest);
}

template<class Visit>
bool recording_days(const std::string &root, const char *day, bool *capacity_failed, Visit visit) {
    if (*day) return visit(day);
    return recording_days_with_revisions(root,day,capacity_failed,[&](const char *date,uint32_t) {
        return visit(date);
    });
}

}

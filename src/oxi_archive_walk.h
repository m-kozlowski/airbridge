#pragma once

#include "airsense_state.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "oxi_export_path.h"
#include "oxi_restart_probe.h"
#include <Arduino.h>
#include <FS.h>
#include <algorithm>
#include <memory>
#include <new>
#include <string>
#include <string_view>

namespace OxiArchive {
using namespace SdStorage;
struct Turn : Session {
    // Only ring_csv takes these turns; live recovery has its own time limit.
    enum class Stop { None, AccessLost, InputsChanged, NoExecutor };
    inline static Stop stop = Stop::None;
    ~Turn() {
        end();
    }
    bool acquire() {
        const auto epoch = card_epoch();
        set_admission_notify([](void *task) { xTaskNotifyGive(static_cast<TaskHandle_t>(task)); },
                             xTaskGetCurrentTaskHandle());
        while (mounted() && local_access_allowed() && AirSenseState::local_background_allowed() &&
               card_epoch() == epoch) {
            if (begin()) return true;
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

struct FileMeta { char text[41]{}; uint16_t fdate, ftime; uint32_t size; };
template<class Accept> bool file_metadata(const std::string &dir, Items<FileMeta> &files, Accept accept,
                                         bool *capacity_failed) {
    Turn sd;
    return sd.acquire() && entries(sd, dir, [&](const Reader::Entry &e) {
        if (e.directory || e.size > UINT32_MAX || !accept(std::string_view(e.name))) return true;
        FileMeta f{{}, e.fdate, e.ftime, uint32_t(e.size)};
        return strlcpy(f.text, e.name, sizeof(f.text)) < sizeof(f.text) && files.push(f, capacity_failed);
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
           bool *capacity_failed = nullptr, const char *only = "") {
    Turn sd;
    return sd.acquire() && names(sd, path, items, dirs, accept, capacity_failed, only);
}

template<class Visit>
bool clock_files(const std::string &root, bool sorted, bool *capacity_failed, Visit visit) {
    Items<Name> years;
    if (!names(root, years, true, [](auto n) { return digits(n, 4); }, capacity_failed)) return false;
    if (sorted) sort_names(years);
    for (size_t y = 0; y < years.count; ++y) {
        const auto year = root + "/" + years.p[y].text;
        Items<Name> months;
        if (!names(year, months, true, [](auto n) { return digits(n, 2); }, capacity_failed)) return false;
        if (sorted) sort_names(months);
        for (size_t m = 0; m < months.count; ++m) {
            const auto month = year + "/" + months.p[m].text;
            Items<FileMeta> files;
            if (!file_metadata(month, files, [](auto n) {
                    return n.size() == 18 && digits(n.substr(0, 13), 13) && n.substr(13) == ".json";
                }, capacity_failed)) return false;
            if (sorted) sort_names(files);
            const uint32_t ym = atoi(years.p[y].text)*100 + atoi(months.p[m].text);
            for (size_t i = 0; i < files.count; ++i)
                if (!visit(month, ym, files.p[i])) return false;
        }
    }
    return true;
}

// No directory handle survives descent into a recording. A ten-year radix
// window preserves lexical ordering and accepts the same eight-digit names.
template<class Visit>
bool recording_days(const std::string &root, const char *day, bool *capacity_failed, Visit visit) {
    if (*day) return visit(day);
    struct Window { uint8_t decades[125]{}, suffixes[12500]{}; };
    auto *mem = aircannect::Memory::alloc_large(sizeof(Window), false);
    if (!mem) return no_capacity(capacity_failed);
    std::unique_ptr<Window, decltype(&aircannect::Memory::free)> w(new (mem) Window{}, aircannect::Memory::free);
    int loaded = -1;
    auto list = [&](bool first) {
        Turn sd;
        return sd.acquire() && entries(sd, root, [&](const Reader::Entry &e) {
            if (!e.directory || !digits(e.name, 8)) return true;
            const int number = atoi(e.name), decade = number / 100000, suffix = number % 100000;
            if (first) {
                w->decades[decade / 8] |= 1u << (decade % 8);
                if (loaded < 0) loaded = decade;
            }
            if (loaded == decade) w->suffixes[suffix / 8] |= 1u << (suffix % 8);
            return true;
        });
    };
    if (!list(true)) return false;
    for (int d = 0; d < 1000; ++d) {
        if (!(w->decades[d / 8] & (1u << (d % 8)))) continue;
        if (d != loaded) {
            loaded = d;
            memset(w->suffixes, 0, sizeof(w->suffixes));
            if (!list(false)) return false;
        }
        for (unsigned i = 0; i < sizeof(w->suffixes); ++i)
            for (unsigned bits = w->suffixes[i]; bits; bits &= bits - 1) {
                char date[11];
                snprintf(date, sizeof(date), "%08u", unsigned(d) * 100000 + i * 8 + __builtin_ctz(bits));
                if (!visit(date)) return false;
            }
    }
    return true;
}
// Share each source listing between day enumeration and revision metadata.
// Four calendar years fit in less memory than the general ten-year radix.
// Unusual eight-digit folder names retain the general iterator's behaviour.
template<class Visit>
bool recording_days_with_revisions(const std::string &root, const char *day,
                                    bool *capacity_failed, Visit visit) {
    auto single = [&](const char *date) {
        Turn sd;
        Reader marker;
        if (!sd.acquire()) return false;
        uint32_t revision = 0;
        const auto path = root + "/" + date + ".rev";
        if (marker.open(sd,path.c_str())) {
            if (marker.size()>UINT32_MAX) return false;
            revision=marker.size();
        } else if (!sd.run([&](fs::FS &fs) { return !fs.exists(path.c_str()); })) return false;
        marker.close(); sd.end();
        return visit(date,revision);
    };
    if (*day) return single(day);
    constexpr unsigned Dates=4*12*31;
    struct Window {
        uint8_t groups[313]{}, days[(Dates+7)/8]{};
        uint32_t revisions[Dates]{};
    };
    static_assert(sizeof(Window)<=8192);
    auto *mem=aircannect::Memory::alloc_large(sizeof(Window),false);
    if (!mem) return no_capacity(capacity_failed);
    std::unique_ptr<Window,decltype(&aircannect::Memory::free)> w(new(mem) Window{},aircannect::Memory::free);
    int loaded=-1;
    bool unusual=false;
    auto list=[&](bool first) {
        Turn sd;
        return sd.acquire() && entries(sd,root,[&](const Reader::Entry &e) {
            const std::string_view name(e.name);
            const bool marker=name.size()==12 && !strcasecmp(e.name+8,".rev");
            if (e.directory && marker && digits(name.substr(0,8),8)) { unusual=true; return true; }
            if ((!e.directory && !marker) || (e.directory && name.size()!=8) ||
                !digits(name.substr(0,8),8)) return true;
            const unsigned number=strtoul(e.name,nullptr,10), year=number/10000;
            const unsigned month=number/100%100, date=number%100;
            if (!month || month>12 || !date || date>31) { unusual=true; return true; }
            const unsigned group=year/4, slot=((year%4)*12+month-1)*31+date-1;
            if (first) {
                w->groups[group/8] |= 1u<<(group%8);
                if (loaded<0) loaded=group;
            }
            if (unsigned(loaded)==group) {
                if (e.directory) w->days[slot/8] |= 1u<<(slot%8);
                else {
                    if (e.size>UINT32_MAX) return false;
                    w->revisions[slot]=e.size;
                }
            }
            return true;
        });
    };
    if (!list(true)) return false;
    if (unusual) {
        w.reset();
        return recording_days(root,day,capacity_failed,single);
    }
    for (unsigned group=0; group<2500; ++group) {
        if (!(w->groups[group/8] & (1u<<(group%8)))) continue;
        if (int(group)!=loaded) {
            loaded=group;
            memset(w->days,0,sizeof(w->days));
            memset(w->revisions,0,sizeof(w->revisions));
            if (!list(false)) return false;
        }
        for (unsigned slot=0; slot<Dates; ++slot) if (w->days[slot/8] & (1u<<(slot%8))) {
            char date[9];
            snprintf(date,sizeof(date),"%04u%02u%02u",group*4+slot/(12*31),slot/31%12+1,slot%31+1);
            if (!visit(date,w->revisions[slot])) return false;
        }
    }
    return true;
}

}

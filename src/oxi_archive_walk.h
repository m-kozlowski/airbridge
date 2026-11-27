#pragma once

#include "airsense_state.h"
#include "memory_manager.h"
#include "sd_storage.h"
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
    ~Turn() {
        end();
    }
    bool acquire() {
        const auto start = millis();
        while (mounted() && local_access_allowed() && AirSenseState::local_background_allowed() &&
               millis() - start < 1500) {
            if (begin()) return true;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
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
}

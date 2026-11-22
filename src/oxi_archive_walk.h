#pragma once

#include "airsense_state.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include <Arduino.h>
#include <FS.h>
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

// FAT names are copied before descending: there are only two background
// readers. Large directories stay in PSRAM, not on the BLE or recorder stack.
template <class T> struct Items {
    static_assert(std::is_trivially_copyable_v<T>);
    T *p = nullptr;
    size_t count = 0, capacity = 0;
    ~Items() {
        aircannect::Memory::free(p);
    }
    bool push(const T &item) {
        if (count == capacity) {
            size_t next = capacity ? capacity * 2 : 8;
            if (next > 65536) return false;
            auto *q = static_cast<T *>(
                aircannect::Memory::realloc_large(p, sizeof(T) * next, sizeof(T) * next <= 4096));
            if (!q) return false;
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
inline bool digits(std::string_view s, size_t n) {
    return s.size() == n && s.find_first_not_of("0123456789") == s.npos;
}
template <class Visit>
bool entries(const Session &sd, const std::string &path, Visit visit) {
    Reader dir;
    if (!dir.open(sd, path.c_str(), true))
        return sd.run([&](fs::FS &fs) { return !fs.exists(path.c_str()); });
    Reader::Entry e{};
    bool end;
    while (dir.next(e, end)) {
        if (end) return true;
        if (!visit(e)) return false;
    }
    return false;
}
template <class T, class Accept>
bool names(const Session &sd, const std::string &path, Items<T> &items, bool dirs, Accept accept) {
    return entries(sd, path, [&](const Reader::Entry &e) {
        if (e.directory != dirs || !accept(std::string_view(e.name))) return true;
        T name;
        return strlcpy(name.text, e.name, sizeof(name.text)) < sizeof(name.text) && items.push(name);
    });
}
template <class T, class Accept>
bool names(const std::string &path, Items<T> &items, bool dirs, Accept accept) {
    Turn sd;
    return sd.acquire() && names(sd, path, items, dirs, accept);
}

inline bool recording_days(const std::string &root, const char *day, Items<Name> &days) {
    if (!*day) return names(root, days, true, [](auto n) { return digits(n, 8); });
    Name selected{};
    memcpy(selected.text, day, 9);
    return days.push(selected);
}
}

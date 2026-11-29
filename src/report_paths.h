#pragma once

#include <cstddef>
#include <cstdio>
#include <cstring>

namespace EdfReport::Paths {

constexpr char root[] = "/airbridge/report-v2";
constexpr char index[] = "/airbridge/report-v2/index";
constexpr char dataset[] = "/airbridge/report-v2/dataset";
constexpr char rebuild[] = "/airbridge/report-v2/rebuild";

inline bool day_directory(char *out, size_t capacity, const char *date) {
    if (!out || !capacity || !date || strlen(date) != 8 ||
        strspn(date, "0123456789") != 8) return false;
    const int length = snprintf(out, capacity, "%s/%.4s/%.2s/%s", root, date, date + 4, date);
    return length > 0 && size_t(length) < capacity;
}

// The returned date occupies eight bytes and may be followed by a slash.
inline const char *day_from_path(const char *path) {
    constexpr size_t root_length = sizeof(root) - 1;
    if (!path || strncmp(path, root, root_length) || path[root_length] != '/') return nullptr;
    const char *year = path + root_length + 1;
    if (strlen(year) < 16 || year[4] != '/' || year[7] != '/') return nullptr;
    const char *month = year + 5;
    const char *date = year + 8;
    if ((date[8] && date[8] != '/') || strspn(date, "0123456789") != 8 ||
        memcmp(year, date, 4) || memcmp(month, date + 4, 2)) return nullptr;
    return date;
}

}  // namespace EdfReport::Paths

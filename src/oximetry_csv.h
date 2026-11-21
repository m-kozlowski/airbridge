#pragma once

#include "air10_clock.h"
#include <cstdio>
#include <cctype>
#include <ctime>
#include <string_view>

namespace OximetryCsv {
inline constexpr char Root[] = "/airbridge/oximetry";
inline constexpr char Columns[] =
    "Time,Oxygen Level,Pulse Rate,Motion,O2 Reminder,PR Reminder,UTC,PI\r\n";

inline bool live_source(std::string_view s) {
    return s == "udp" || (s.size() == 16 && s.substr(0, 4) == "ble-" &&
                          s.substr(4).find_first_not_of("0123456789abcdef") == s.npos);
}

inline bool ble_source(std::string_view address, char (&id)[17]) {
    if (address.size() != 17) return false;
    memcpy(id, "ble-", 4);
    size_t n = 4;
    for (size_t i = 0; i < address.size(); ++i) {
        const unsigned char c = address[i];
        if (i % 3 == 2) {
            if (c != ':') return false;
        } else if (isxdigit(c)) id[n++] = tolower(c);
        else return false;
    }
    id[n] = 0;
    return true;
}

inline bool live_file(std::string_view s) {
    return s.size() == 40 && s.substr(0, 5) == "live-" &&
           s.substr(5, 8).find_first_not_of("0123456789") == s.npos && s[13] == '-' &&
           s.substr(14, 13).find_first_not_of("0123456789") == s.npos && s[27] == '-' &&
           s.substr(28, 8).find_first_not_of("0123456789abcdef") == s.npos && s.substr(36) == ".csv";
}

inline int64_t timezone_offset(time_t when) {
    tm t{};
    if (!localtime_r(&when, &t)) return 0;
    return Air10Clock::civil_seconds(
               {t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec}) -
           when;
}

inline size_t format_row(char (&out)[112], time_t utc, unsigned milliseconds, int64_t offset, int oxygen,
                         int pulse, int motion, float pi) {
    tm t{};
    char native[32], iso[32], movement[8]{}, perfusion[16]{};
    time_t edf = utc + offset;
    if (!gmtime_r(&edf, &t) || !strftime(native, sizeof(native), "%H:%M:%S %b %d %Y", &t) ||
        !gmtime_r(&utc, &t) || !strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%S", &t))
        return 0;
    if (motion >= 0) snprintf(movement, sizeof(movement), "%d", motion);
    if (pi >= 0) snprintf(perfusion, sizeof(perfusion), "%.6g", double(pi));
    int n = snprintf(out, sizeof(out), "%s,%d,%d,%s,,,%s.%03uZ,%s\r\n", native, oxygen, pulse, movement,
                     iso, milliseconds, perfusion);
    return n > 0 && size_t(n) < sizeof(out) ? size_t(n) : 0;
}
}

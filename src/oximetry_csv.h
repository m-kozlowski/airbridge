#pragma once

#include "air10_clock.h"
#include "oxi_udp.h"
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <ctime>
#include <string_view>
#include <string>

namespace OximetryCsv {
inline constexpr char Root[] = "/airbridge/oxidata";
// Physical hierarchy only; export names and recording IDs stay source/day/file.
inline std::string day_directory(const std::string &source_root, std::string_view day) {
    return source_root + "/" + std::string(day.substr(0, 4)) + "/" +
           std::string(day.substr(4, 2)) + "/" + std::string(day);
}
inline std::string source_day(std::string_view source, std::string_view day) {
    return day_directory(std::string(Root) + "/" + std::string(source), day);
}
inline constexpr char Columns[] =
    "Time,Oxygen Level,Pulse Rate,Motion,O2 Reminder,PR Reminder,UTC,PI\r\n";

// Split the eight archive fields in place. The UTC column, including
// milliseconds, is independent of the human-readable local time.
inline bool split_row(char *line, char *(&field)[8], int64_t &utc) {
    field[0] = line;
    for (unsigned i = 1; i < 8; ++i) {
        auto *comma = strchr(field[i - 1], ',');
        if (!comma) return false;
        *comma = 0;
        field[i] = comma + 1;
    }
    const char *p = field[6];
    if (strlen(p) != 24 || p[4] != '-' || p[7] != '-' || p[10] != 'T' || p[13] != ':' || p[16] != ':' ||
        p[19] != '.' || p[23] != 'Z' || strspn(p + 20, "0123456789") != 3)
        return false;
    const char dac[] = {p[8], p[9], p[5], p[6], p[0], p[1], p[2], p[3], 0};
    const char tic[] = {p[11], p[12], p[14], p[15], p[17], p[18], 0};
    Air10Clock::Calendar cal;
    if (!Air10Clock::parse_calendar(dac, tic, cal)) return false;
    utc = Air10Clock::civil_seconds(cal) * 1000 + atoi(p + 20);
    return true;
}

inline bool clock_offset(std::string_view header, int64_t &offset) {
    constexpr std::string_view tag = " OffsetSeconds=";
    const auto at = header.find(tag);
    if (at == header.npos) return false;
    const auto text = header.substr(at + tag.size());
    const auto end = text.data() + text.size();
    int64_t value;
    const auto parsed = std::from_chars(text.data(), end, value);
    if (parsed.ec != std::errc{} || (parsed.ptr != end && *parsed.ptr != ' ') ||
        value < -3155760000LL || value > 3155760000LL) return false;
    offset = value;
    return true;
}

// Live PollMs and ring Interval occur before the variable-length axis list.
inline uint16_t period_field(std::string_view header, size_t value) {
    const auto text = header.substr(value);
    uint16_t period = 0;
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, period);
    return parsed.ec == std::errc{} && (parsed.ptr == end || *parsed.ptr == ' ') ? period : 0;
}

inline bool live_source(std::string_view s) {
    return OxiUdp::is_source(s) || (s.size() == 16 && s.substr(0, 4) == "ble-" &&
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

struct Minute {
    char text[32]{};
    time_t start = 0;
    bool set(time_t when, const char *format, size_t ss) {
        if (*text && when >= start && when - start < 60) {
            const unsigned second = when - start;
            text[ss] = '0' + second / 10;
            text[ss+1] = '0' + second % 10;
            return true;
        }
        tm t{};
        if (!gmtime_r(&when, &t) || !strftime(text, sizeof(text), format, &t)) return false;
        start = when - t.tm_sec;
        return true;
    }
};

struct RowTimes { Minute native, iso; };
inline size_t format_row(RowTimes &times, char (&out)[112], time_t utc, unsigned milliseconds, int64_t offset,
                         int oxygen, int pulse, int motion, float pi) {
    char movement[8]{}, perfusion[16]{};
    if (!times.native.set(utc + offset, "%H:%M:%S %b %d %Y", 6) ||
        !times.iso.set(utc, "%Y-%m-%dT%H:%M:%S", 17))
        return 0;
    if (motion >= 0) snprintf(movement, sizeof(movement), "%d", motion);
    if (pi >= 0) snprintf(perfusion, sizeof(perfusion), "%.6g", double(pi));
    int n = snprintf(out, sizeof(out), "%s,%d,%d,%s,,,%s.%03uZ,%s\r\n", times.native.text, oxygen, pulse,
                     movement, times.iso.text, milliseconds, perfusion);
    return n > 0 && size_t(n) < sizeof(out) ? size_t(n) : 0;
}
inline size_t format_row(char (&out)[112], time_t utc, unsigned milliseconds, int64_t offset, int oxygen,
                         int pulse, int motion, float pi) {
    RowTimes times;
    return format_row(times, out, utc, milliseconds, offset, oxygen, pulse, motion, pi);
}
}

#pragma once
#include "air10_clock.h"
#include "ring_bin_layout.h"
#include <cstdio>
#include <ctime>
#include <string_view>

namespace O2Ring {
struct Recording {
    char id[15]{};
    int64_t wall = 0, local_start = 0, utc = 0, observed_ms = 0;
    bool listed = false;
    uint32_t samples = 0, interval = 0;
    RingBinLayout layout;

    bool identify(std::string_view name) {
        if (name.size() != 14) return false;
        char date[] = {name[6], name[7], name[4], name[5], name[0], name[1], name[2], name[3], 0};
        char tic[7]{};
        memcpy(tic, name.data() + 8, 6);
        Air10Clock::Calendar cal{};
        if (!Air10Clock::parse_calendar(date, tic, cal) || cal.year < 2000 || cal.year > 2099)
            return false;
        memcpy(id, name.data(), 14);
        wall = Air10Clock::civil_seconds(cal);
        tm t{};
        t.tm_year = cal.year - 1900;
        t.tm_mon = cal.month - 1;
        t.tm_mday = cal.day;
        t.tm_hour = cal.hour;
        t.tm_min = cal.minute;
        t.tm_sec = cal.second;
        t.tm_isdst = -1;
        utc = local_start = mktime(&t);
        return utc >= 0;
    }

    bool decode_header(const uint8_t *p, uint64_t size, const uint8_t *footer = nullptr) {
        layout.oxyii = RingBinLayout::s_header(p);
        if (layout.oxyii) {
            if (!footer || !RingBinLayout::s_footer_matches(footer, RingBinLayout::SFooter, size) ||
                SdStorage::get_le32(footer + 8) != wall) return false;
            samples = SdStorage::get_le32(footer + 12);
            interval = 1;
            return true;
        }
        if (p[0] != 3 || p[1] || size <= 40 || size != SdStorage::get_le32(p + 9) || (size - 40) % 5)
            return false;
        char stamp[16];
        if (snprintf(stamp, sizeof(stamp), "%04u%02u%02u%02u%02u%02u",
                     unsigned(SdStorage::get_le16(p + 2)), p[4], p[5], p[6], p[7], p[8]) != 14 ||
            strcmp(id, stamp))
            return false;
        samples = (size - 40) / 5;
        auto duration = SdStorage::get_le32(p + 13);
        if (duration != samples * 2ULL && duration != samples * 4ULL) return false;
        interval = duration / samples;
        return true;
    }

    void observe(int64_t when, int64_t delta, std::string_view ids) {
        if (when < 1704067200000LL || when > 4102444800000LL || delta < -3155760000LL ||
            delta > 3155760000LL)
            return;
        auto pos = ids.find(id);
        bool member = pos != ids.npos && (!pos || ids[pos - 1] == ',') &&
                      (pos + 14 == ids.size() || ids[pos + 14] == ',');
        if (!member && (listed || local_start >= when / 1000 || wall - delta >= when / 1000)) return;
        if (observed_ms && member == listed && observed_ms <= when) return;
        listed = member;
        observed_ms = when;
        utc = wall - delta;
    }
};

inline constexpr char Columns[] =
    "Time,Oxygen Level,Pulse Rate,Motion,O2 Reminder,PR Reminder,UTC,PI\r\n";

inline size_t csv_row(char (&out)[112], time_t utc, int64_t offset, const uint8_t *p, RingBinLayout layout = {}) {
    tm t{};
    char native[32], iso[32];
    time_t edf = utc + offset;
    if (!gmtime_r(&edf, &t) || !strftime(native, sizeof(native), "%H:%M:%S %b %d %Y", &t) ||
        !gmtime_r(&utc, &t) || !strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%S.000Z", &t))
        return 0;
    int n = snprintf(out, sizeof(out), "%s,%u,%u,%u,,,%s,\r\n", native, p[0], p[1], layout.motion(p), iso);
    return n > 0 && size_t(n) < sizeof(out) ? size_t(n) : 0;
}
}

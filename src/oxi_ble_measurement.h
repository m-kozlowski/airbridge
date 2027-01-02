#pragma once

#include "oxi_measurement.h"
#include <cstddef>
#include <cstdint>
#include <ctime>

namespace OxiBleMeasurement {
inline OxiMeasurement vitals(int oxygen, int pulse, int max_pulse, float pi) {
    OxiMeasurement sample;
    if (oxygen > 0 && oxygen <= 100) sample.oxygen = oxygen;
    // CSV reserves 255 for missing pulse even on sensors with a wider range.
    if (pulse > 0 && pulse != 255 && pulse <= max_pulse) sample.pulse = pulse;
    sample.pi = pi;
    return sample;
}

struct ViatomReading {
    OxiMeasurement sample;
    bool worn, charging;
};

struct Wear {
    uint32_t last_contact = 0;
    bool worn = false;

    bool observe(bool evidence, bool charging, uint32_t now) {
        if (evidence && !charging) last_contact = now;
        worn = !charging && (evidence || (worn && now - last_contact < 3000));
        return worn;
    }
};

struct LivePoll {
    static constexpr uint16_t PollMs = 1000;
    uint32_t deadline = 0;
    bool armed = false;

    bool due(uint32_t now) const { return !armed || int32_t(now - deadline) >= 0; }

    bool take(uint32_t now) {
        if (!due(now)) return false;
        // Keep phase through ordinary jitter. After a stall, skip missed polls.
        deadline = (armed && now - deadline < PollMs / 2 ? deadline : now) + PollMs;
        armed = true;
        return true;
    }
    bool room_for_history(uint32_t now) const { return int32_t(deadline - now) > PollMs / 2; }
};

inline ViatomReading ring(Wear &wear, uint32_t now, bool contact, bool charging,
                          int oxygen, int pulse, uint8_t pi, int motion) {
    auto sample = vitals(oxygen, pulse, 249, pi == 0xff ? -1.0f : pi / 10.0f);
    const bool worn = wear.observe(contact || sample.has_oxygen() || sample.has_pulse(), charging, now);
    if (!worn) sample = {};
    if (motion >= 0) {
        sample.updated |= OxiMeasurement::Motion;
        if (worn) sample.motion = motion;
    }
    return {sample, worn, charging};
}

struct ViatomLive {
    Wear wear;
    LivePoll poll;

    static size_t set_time(char (&json)[48]) {
        time_t t = time(nullptr);
        tm local{};
        return localtime_r(&t, &local)
            ? strftime(json, sizeof(json), "{\"SetTIME\":\"%Y-%m-%d,%H:%M:%S\"}", &local)
            : 0;
    }

    ViatomReading read(const uint8_t *p, uint32_t now) {
        return ring(wear, now, p[11] & 1, p[8] == 1 || p[8] == 2,
                    p[0], p[1] | uint16_t(p[2]) << 8, p[10], p[9]);
    }
};

inline float plx_pi(const uint8_t *p, size_t n, bool spot) {
    if (!p || n < 7 || !(p[0] & (spot ? 0x08 : 0x10))) return -1;
    const auto f = p[0];
    // PLXS tables 3.3 and 3.7: PI follows the other optional fields.
    const size_t i = 5 + (spot ? 7 * bool(f & 1) + 2 * bool(f & 2) + 3 * bool(f & 4)
                               : 4 * bool(f & 1) + 4 * bool(f & 2) + 2 * bool(f & 4) + 3 * bool(f & 8));
    if (i + 2 > n) return -1;
    const uint16_t raw = p[i] | uint16_t(p[i + 1]) << 8;
    if ((raw >= 0x07fe && raw <= 0x0802) || (raw & 0x0800)) return -1;
    float value = raw & 0xfff;
    int exponent = raw >> 12;
    if (exponent & 8) exponent -= 16;
    for (; exponent < 0; ++exponent) value /= 10;
    for (; exponent > 0; --exponent) value *= 10;
    return value;
}

inline bool df19(const uint8_t *p, size_t n, OxiMeasurement &s) {
    if (!p || n < 10) return false;
    s = vitals(p[7], uint16_t(p[8]) << 8 | p[9], 321, (uint16_t(p[3]) << 8 | p[4]) / 100.0f);
    return true;
}

inline bool heart_rate(const uint8_t *p, size_t n, OxiMeasurement &s) {
    if (!p || n < 2) return false;
    const bool wide = p[0] & 1;
    if (wide && n < 3) return false;
    const unsigned bpm = wide ? p[1] | uint16_t(p[2]) << 8 : p[1];
    // HRS 3.1.1.1.2: contact has meaning only if the sensor supports it.
    const bool off_body = (p[0] & 6) == 4;
    s = vitals(-1, off_body ? 0 : bpm, 499, -1);
    s.updated = OxiMeasurement::Pulse;
    return true;
}
}

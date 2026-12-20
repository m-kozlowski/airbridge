#pragma once

#include <cstddef>
#include <cstdint>

namespace OxiBleMeasurement {
struct ViatomReading {
    uint8_t oxygen, pulse, motion;
    float pi;
    bool worn, charging;
    bool valid() const { return oxygen != 255 && pulse != 255 && !charging; }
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

constexpr float viatom_pi(uint8_t raw) {
    return raw == 0xff ? -1.0f : raw / 10.0f;
}

struct ViatomLive {
    Wear wear;
    LivePoll poll;

    ViatomReading read(const uint8_t *p, uint32_t now) {
        const unsigned pulse = p[1] | uint16_t(p[2]) << 8;
        const uint8_t oxygen = p[0] > 0 && p[0] <= 100 ? p[0] : 255;
        const uint8_t hr = pulse > 0 && pulse < 250 ? pulse : 255;
        const bool charging = p[8] == 1 || p[8] == 2;
        const bool contact = (p[11] & 1) || oxygen != 255 || hr != 255;
        const bool worn = wear.observe(contact, charging, now);
        return {oxygen, hr, p[9], viatom_pi(p[10]), worn, charging};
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

struct Nonin {
    uint8_t oxygen;
    uint16_t pulse;
    float pi;
    bool has_oxygen() const { return oxygen <= 100; }
    bool has_pulse() const { return pulse <= 321; }
};
inline bool df19(const uint8_t *p, size_t n, Nonin &s) {
    if (!p || n < 10) return false;
    s.oxygen = p[7];
    s.pulse = uint16_t(p[8]) << 8 | p[9];
    s.pi = (uint16_t(p[3]) << 8 | p[4]) / 100.0f;
    return true;
}
}

#pragma once

#include <cstddef>
#include <cstdint>

namespace OxiBleMeasurement {
constexpr uint16_t ViatomPollMs = 2000;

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
    bool valid;
};
inline bool df19(const uint8_t *p, size_t n, Nonin &s) {
    if (!p || n < 10) return false;
    s.oxygen = p[7];
    s.pulse = uint16_t(p[8]) << 8 | p[9];
    s.pi = (uint16_t(p[3]) << 8 | p[4]) / 100.0f;
    s.valid = s.oxygen <= 100 && s.pulse <= 321;
    return true;
}
}

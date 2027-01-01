#pragma once

#include <cstdint>

// An updated channel with a negative value explicitly loses its reading.
// Other channels keep their own measurement times in the live feed.
struct OxiMeasurement {
    enum : uint8_t {
        Oxygen = 1, Pulse = 2, Pi = 4, Motion = 8,
        Vitals = Oxygen | Pulse, All = Vitals | Pi | Motion
    };

    int8_t oxygen = -1;
    int16_t pulse = -1;
    float pi = -1;
    int16_t motion = -1;
    uint8_t updated = Vitals | Pi;

    bool has_oxygen() const { return (updated & Oxygen) && oxygen >= 0; }
    bool has_pulse() const { return (updated & Pulse) && pulse >= 0; }
    bool pair() const { return has_oxygen() && has_pulse(); }
};

#pragma once

#include <cstdint>

// An updated channel with a negative value explicitly loses its reading.
// Other channels keep their own measurement times in the live feed.
struct OxiMeasurement {
    enum : uint8_t { OxygenIndex, PulseIndex, PiIndex, MotionIndex, Count };
    enum : uint8_t {
        Oxygen = 1 << OxygenIndex, Pulse = 1 << PulseIndex,
        Pi = 1 << PiIndex, Motion = 1 << MotionIndex,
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

    // A snapshot's mask contains just the channels with a usable value.
    void copy(unsigned i, const OxiMeasurement &from) {
        bool valid;
        switch (i) {
            case OxygenIndex: valid = (oxygen = from.oxygen) >= 0; break;
            case PulseIndex: valid = (pulse = from.pulse) >= 0; break;
            case PiIndex: valid = (pi = from.pi) >= 0; break;
            case MotionIndex: valid = (motion = from.motion) >= 0; break;
            default: return;
        }
        if (valid) updated |= 1u << i;
        else updated &= ~(1u << i);
    }
    void clear(unsigned i) { copy(i, {}); }
};

// A failed feature read leaves optional channels unknown. No measurement,
// including a temporary loss of contact, withdraws a capability.
struct OxiCapabilities {
    uint8_t supported = 0;
    uint8_t known = 0;

    constexpr OxiCapabilities() = default;
    constexpr OxiCapabilities(uint8_t channels, uint8_t mask = OxiMeasurement::All)
        : supported(channels), known(mask) {}
    explicit operator bool() const { return supported != 0; }
    constexpr uint8_t unsupported() const { return known & ~supported; }

    uint16_t packed() const { return uint16_t(known) << 8 | supported; }
    static OxiCapabilities unpack(uint16_t value) {
        const uint8_t channels = value, mask = value >> 8;
        if (!channels || (channels & ~mask) || (mask & ~OxiMeasurement::All)) return {};
        return {channels, mask};
    }
};

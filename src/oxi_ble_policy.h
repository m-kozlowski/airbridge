#pragma once

#include <algorithm>
#include <stdint.h>

namespace OxiBlePolicy {

constexpr uint32_t ABSENCE_MS = 30000;
constexpr uint32_t NOTIFY_TIMEOUT_MS = 10000;
constexpr uint32_t INVALID_TIMEOUT_MS = 30000;
constexpr uint32_t RECONNECT_HOLDOFF_MS = 180000;
constexpr uint16_t CHARGING_FIRST_S = 15;
constexpr uint16_t CHARGING_MAX_S = 30 * 60;

enum class Power : uint8_t { Unknown, Battery, Charging };
enum class Hold : uint8_t { NoData, Manual, Charging };

struct Holdoff {
    uint32_t deadline = 0;
    uint32_t last_seen = 0;
    uint16_t charging_s = 0;
    Hold reason = Hold::NoData;
    bool active = false;

    uint32_t start(uint32_t now, Hold why) {
        reason = why;
        uint32_t delay = RECONNECT_HOLDOFF_MS;
        if (why == Hold::Charging) {
            charging_s = charging_s ? std::min<uint16_t>(charging_s * 2, CHARGING_MAX_S)
                                    : CHARGING_FIRST_S;
            delay = charging_s * 1000u;
        }
        deadline = now + delay;
        last_seen = now;
        active = true;
        return delay;
    }

    bool reset_charging() {
        if (!charging_s) return false;
        charging_s = 0;
        if (reason == Hold::Charging) active = false;
        return true;
    }

    void update(uint32_t now, bool observing, uint32_t observing_since) {
        if (observing && now - last_seen >= ABSENCE_MS && now - observing_since >= ABSENCE_MS) {
            reset_charging();
            if (reason == Hold::Manual) active = false;
        }
        if (active && static_cast<int32_t>(now - deadline) >= 0) active = false;
    }
};

struct Retry {
    uint32_t deadline = 0;
    uint32_t delay = 15000;
    bool waiting = false;

    bool ready(uint32_t now) const {
        return !waiting || static_cast<int32_t>(now - deadline) >= 0;
    }

    void result(bool connected, uint32_t now) {
        if (connected) {
            *this = {};
        } else {
            deadline = now + delay;
            waiting = true;
            if (delay < 60000) delay *= 2;
        }
    }
};

enum class Disconnect { None, Silent, Invalid };

struct Samples {
    uint32_t last_received = 0;
    uint32_t invalid_since = 0;
    bool invalid = false;
    bool received_any = false;

    void start(uint32_t now) {
        *this = {};
        last_received = now;
    }

    void received(bool valid, uint32_t now) {
        received_any = true;
        last_received = now;
        if (!valid && !invalid) invalid_since = now;
        invalid = !valid;
    }

    void subscribed(uint32_t now) {
        if (!received_any) last_received = now;
    }

    Disconnect check(uint32_t now) const {
        if (now - last_received >= NOTIFY_TIMEOUT_MS) return Disconnect::Silent;
        if (invalid && now - invalid_since >= INVALID_TIMEOUT_MS) return Disconnect::Invalid;
        return Disconnect::None;
    }
};

}  // namespace OxiBlePolicy

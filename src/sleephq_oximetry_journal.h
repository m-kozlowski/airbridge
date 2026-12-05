#pragma once

#include <stdint.h>

namespace SleepHqOximetry {
struct Journal {
    uint64_t bytes;
    int64_t modified;
    uint32_t prefix, team, id, ring_number;

    bool matches(uint64_t size, int64_t time, uint32_t fingerprint) const {
        return id && bytes == size && modified == time && prefix == fingerprint;
    }
};
static_assert(sizeof(Journal) == 32);
}

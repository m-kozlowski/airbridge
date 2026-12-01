#pragma once

#include <stdint.h>

// Sample an owner's existing work loop. A repeated prefix on resumption
// contributes no new work to the reported rate.
struct WorkProgress {
    uint32_t started_ms = 0, sampled_ms = 0, start_units = 0, frontier = 0;
    bool started = false;

    bool sample(uint32_t now, uint32_t done, uint32_t &per_hour) {
        if (!started) {
            started = true; sampled_ms = started_ms = now; start_units = done;
        }
        if (done > frontier) frontier = done;
        if (uint32_t(now - sampled_ms) < 30000) return false;
        sampled_ms = now;
        const uint32_t elapsed = now - started_ms;
        per_hour = elapsed ? uint64_t(frontier - start_units) * 3600000 / elapsed : 0;
        return true;
    }
};

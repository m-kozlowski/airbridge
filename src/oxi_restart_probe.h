#pragma once

#ifdef AB_OXI_RESTART_PROBE
#include <cstdint>

namespace SdStorage {
// The task issuing the synchronous operation, even inside the SD executor.
void *diagnostic_caller();
}

namespace OxiRestartProbe {
struct Counters {
    void opening(const char *path, bool directory);
    uint32_t dirs{}, bins{}, live{}, clocks{}, opens{};
    uint64_t bytes{}, dir_us{};
    uint32_t mid_free{}, mid_largest{}, sd_wait_ms{};
    bool sampled{}, confirmed{};
};
Counters *current();
void begin();
void during(Counters &c);
void path(const char *mode, unsigned intents);
void finish(unsigned pending, uint32_t retry_ms, const char *reason);
}
#endif

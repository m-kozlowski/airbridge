#pragma once

#include <stdint.h>

namespace ExportSync {

// Shared by the CPAP count and the two recording walks. The worker
// starts a fresh allowance only on return to the dispatcher.
struct LocalBudget {
    static constexpr unsigned Limit = 32;
    unsigned left = Limit;
    bool more = false;

    bool take() {
        if (!left) {
            more = true;
            return false;
        }
        --left;
        return true;
    }
};

struct TransferProgress {
    const char *phase;
    char file[128];
    // Attempt-local traversal cursor; the export owner retains its high-water.
    uint32_t checkpoint_step = 0;
    uint64_t checkpoint_units = 0;
    // A reader may interrupt a lookup. Preserve replies that identify
    // newly created imports or acknowledge writes.
    bool network_request = false, lookup = false;
    bool waiting_sd = false;
};

}  // namespace ExportSync

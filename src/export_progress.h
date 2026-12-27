#pragma once

#include <stdint.h>

namespace ExportSync {

// Shared by the CPAP count and the two recording walks. The worker
// starts a fresh allowance only on return to the dispatcher.
struct LocalBudget {
    static constexpr unsigned Limit = 32;
    // Cache space left at an SD handoff with the archive writer, the
    // report reader and up to five paused transfers (3,650 sessions).
    static constexpr unsigned InventoryBytes = 11520, MinInventoryBytes = 5120;
    unsigned left = Limit;
    bool more = false;
    unsigned inventory_bytes = InventoryBytes;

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
    // A foreground report may interrupt a lookup. Preserve replies that identify
    // newly created imports or acknowledge writes.
    bool network_request = false, lookup = false;
    bool needs_receipt = false;
    bool waiting_sd = false;
};

}  // namespace ExportSync

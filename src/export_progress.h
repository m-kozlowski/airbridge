#pragma once

#include <stdint.h>

namespace ExportSync {

struct TransferProgress {
    const char *phase;
    char file[128];
    // Attempt-local traversal cursor; the export owner retains its high-water.
    uint32_t checkpoint_step = 0;
    uint64_t checkpoint_units = 0;
    // A bounded response must finish; hard cancellation is never deferred.
    bool network_request = false;
};

}  // namespace ExportSync

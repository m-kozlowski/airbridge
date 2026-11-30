#pragma once

#include "fatfs_cleanup.h"
#include "sd_storage.h"

namespace SdStorage {
// The owner verifies imported bytes before selecting their still-open source.
// No source names are retained and no directory traversal occurs per selection.
struct CleanupBatch {
    FF_DELETE_BATCH plan{};
    uint32_t files = 0, mount = 0;
};
static_assert(sizeof(CleanupBatch) <= 1024, "bounded legacy cleanup batch");
enum class CleanupResult { More, Done, Failed };
bool cleanup_select(CleanupBatch &batch, const FIL &verified);
CleanupResult cleanup_step(const char *directory, CleanupBatch &batch,
                           const char *const *peers = nullptr, size_t count = 0, bool all = false);
}

#pragma once

#include "task_coordination.h"
#include "airsense_state.h"
#include "sd_storage.h"

namespace TaskCoordination {

// Archive discovery distinguishes a lost mount from a temporary yield.
// A scan may run with no network or even with the AirSense disconnected.
inline Scan local_scan() {
    if (!AirSenseState::local_background_allowed() || !SdStorage::local_access_allowed() ||
        !SdStorage::mounted()) return Scan::Unavailable;
    // Scans need a FIFO ticket even while an exporter holds SD. Its next
    // grant must not invalidate work collected under earlier grants.
    return runtime.activity().scans_paused() ? Scan::Paused : Scan::Ready;
}

}  // namespace TaskCoordination

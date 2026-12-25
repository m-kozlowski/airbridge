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
    // An interrupted archive scan discards its unpublished work. Do not
    // restart it on every network request within a transfer.
    const auto tasks = runtime.activity();
    return tasks.exporting || tasks.background_paused() ? Scan::Paused : Scan::Ready;
}

}  // namespace TaskCoordination

#pragma once

#include <stdint.h>

namespace SdStorage::CardEpoch {

// Called by the storage owner only. The published epoch is read through SdStorage.
using Id = uint8_t[16];
uint64_t mount(const Id &card, bool force);
bool mark_uncertain();

}  // namespace SdStorage::CardEpoch

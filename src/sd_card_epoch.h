#pragma once

#include <stdint.h>

namespace SdStorage::CardEpoch {

// Called by the storage owner only. The published epoch is read through SdStorage.
using Id = uint8_t[16];
enum class Source { Reused, Saved, Temporary };
struct Result { uint64_t value; Source source; };
Result mount(const Id &card, bool force);
bool mark_uncertain();
bool mark_usb_write(const Id &card, uint64_t before);
bool usb_write_pending(const Id &card, uint64_t mounted_epoch, uint64_t &origin);
bool clear_usb_write();

}  // namespace SdStorage::CardEpoch

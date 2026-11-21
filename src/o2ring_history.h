#pragma once
#include "o2ring_import.h"

namespace O2Ring {
constexpr char Root[] = "/airbridge/oximetry";
using Send = bool (*)(Command, uint16_t, const uint8_t *, size_t);
using Sample = void (*)(const uint8_t *, bool charging);

void begin(const char *address);
void end();
void downloads(bool enabled);
// Notification callback copies fragments only. All I/O runs outside the callback.
void notify(const uint8_t *data, size_t length);
bool poll(uint32_t now, Send send, Sample sample);
bool keep_connected(uint32_t now);
bool off_finger_timeout(uint32_t now);
void start_archive();
}

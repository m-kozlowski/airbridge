#pragma once

#include <cstdint>
#include "wifi_setup.h"

namespace fs {
class FS;
}

namespace OxiLive {
inline constexpr char PendingDir[] = "/airbridge/oxi-index/livebuf";
void init();
// Called at reception. A null BLE address denotes UDP; otherwise the six
// bytes are in NimBLE wire order. Each missing vital is encoded as 255. No filesystem work or waiting here.
void observe(const uint8_t *peer, uint8_t oxygen, uint16_t pulse, float pi = -1, int16_t motion = -1,
             uint16_t poll_ms = 0);
void start_segment(uint32_t tick, int64_t native, WiFiSetup::WallTime esp);
void end_segment(uint32_t tick);
// Recorder only, under its existing SD lease and after draining UART.
void drain(fs::FS &card);
// Older firmware left .part files at each source root.
bool recover_partials(bool include_legacy = true);
bool open_partial(const char *path);
}

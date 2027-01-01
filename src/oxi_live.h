#pragma once

#include <cstdint>
#include "oxi_measurement.h"
#include "wifi_setup.h"

namespace OxiLive {
inline constexpr char PendingDir[] = "/airbridge/oxi-index/livebuf";
void init();
// The six address bytes are in NimBLE wire order. No filesystem work or waiting here.
void observe_ble(const uint8_t *peer, const OxiMeasurement &sample, uint16_t poll_ms = 0);
// UDP receiver task only. The source is "udp" or the validated "udp-<id>".
void observe_udp(const char *source, const OxiMeasurement &sample);
void start_segment(uint32_t tick, int64_t native, WiFiSetup::WallTime esp);
void end_segment(uint32_t tick);
// Older firmware left .part files at each source root.
bool recover_partials(bool include_legacy = true);
bool open_partial(const char *path);
}

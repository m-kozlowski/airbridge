#pragma once

#include <cstdint>
#include <optional>
#include "oxi_measurement.h"
#include "wifi_setup.h"

namespace OxiLive {
inline constexpr char PendingDir[] = "/airbridge/oxi-index/livebuf";
void init();
// BLE owner only. The address uses six colon-separated octets.
void observe_ble(const char *peer, const OxiMeasurement &sample, uint16_t poll_ms = 0,
                 std::optional<uint32_t> received = {});
// UDP receiver task only. The source is "udp" or the validated "udp-<id>".
void observe_udp(const char *source, const OxiMeasurement &sample, std::optional<uint32_t> received = {});
void start_segment(uint32_t tick, int64_t native, WiFiSetup::WallTime esp);
void end_segment(uint32_t tick);
// Older firmware left .part files at each source root.
bool recover_partials(bool include_legacy = true);
bool open_partial(const char *path);
}

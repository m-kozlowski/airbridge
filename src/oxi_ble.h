#pragma once
#include <Arduino.h>
#include "board.h"
#include "oxi_measurement.h"
#include "oxi_source_id.h"

typedef enum {
    OXI_DISABLED,
    OXI_SCANNING,
    OXI_CONNECTING,
    OXI_BONDING,
    OXI_STREAMING,
    OXI_DISCONNECTED,
    OXI_OBSERVING,
} oxi_state_t;

inline const char *oxi_state_name(oxi_state_t s) {
    static const char *names[] = {
        "DISABLED","SCANNING","CONNECTING","BONDING","STREAMING","DISCONNECTED","OBSERVING"
    };
    return (s < sizeof(names)/sizeof(names[0])) ? names[s] : "?";
}

#define MAX_SCAN_RESULTS 8

constexpr int MAX_KNOWN_DEVICES = OxiId::KnownBle;
constexpr int KNOWN_DEVICE_LIMIT = 4;

struct oxi_known_device_t {
    char addr[18] = {};
    char name[32] = {};
    OxiCapabilities channels;
    bool autoconnect = true;
    bool supports_recordings = false, recordings = false;
};

struct oxi_scan_result_t {
    char addr[18];
    String name;
    int rssi;
    uint8_t addr_type;
};

namespace OxiBle {
    void init();

    void start_scan();
    void stop_scan();
    bool connect(const char *addr = nullptr);
    bool disconnect(const char *addr = nullptr);
    void enable();
    void disable();

    void suspend();
    void resume();

    // OTA worker only. Separate from ordinary scan/connection suspension.
    bool release_memory(uint32_t timeout_ms);
    bool restore_memory(uint32_t timeout_ms);

    oxi_state_t get_state();
    uint32_t revision();  // Completed scans and known-device changes, not link state.

    void task(void *param);

    int get_scan_results(oxi_scan_result_t *out, int max);

    int get_known_devices(oxi_known_device_t *out, int max);
    bool set_autoconnect(const char *addr, bool enabled);
    bool set_recordings(const char *addr, bool enabled);
#if AB_STORAGE_HAS_SDCARD
    bool recordings_enabled(const char *source_id);
    uint32_t recordings_revision();
#endif

    // Async: enqueue a deletion request. Actual stop-scan / disconnect /
    // unpair happens in the BLE task. Safe to call from any context.
    bool request_remove_known(const char *addr);
    bool request_clear_all_known();
}

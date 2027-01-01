#pragma once
#include <Arduino.h>
#include "oxi_ble.h"  // oxi_state_t, oxi_reading_t
#include "oxi_measurement.h"
#include "oxi_source_id.h"

typedef enum {
    OXI_SRC_NONE,
    OXI_SRC_BLE,
    OXI_SRC_UDP,
    OXI_SRC_MIXED,
} oxi_source_t;

// IEEE 11073 SFLOAT to integer - SpO2/HR are always int
// Returns -1 for NaN/NRes/reserved
int16_t parse_sfloat(uint16_t raw);

namespace OxiArbiter {
    constexpr uint32_t FreshMs = 2000;
    struct Input {
        OxiId::Id id{};
        OxiCapabilities channels;
        OxiMeasurement sample{-1, -1, -1, -1, 0};
    };

    void init();
    size_t inputs(Input *out, size_t capacity);

    // UDP claims its identity and first pair together.
    void feed(oxi_source_t src, const OxiMeasurement &sample, const char *udp_id = nullptr,
              OxiCapabilities channels = {});
    // BLE publishes the connected peer's address and display name together.
    void set_source(oxi_source_t source, const char *id, const char *name,
                    OxiCapabilities channels = {});
    void release_source(oxi_source_t source);
    void get_source(char *id, size_t id_size, char *name, size_t name_size);

    void start_feed();
    // Transport cleanup stops only its own source; NONE is an explicit stop.
    void stop_feed(oxi_source_t source = OXI_SRC_NONE);
    bool is_feeding();
    bool custom();

    void snapshot(oxi_reading_t &reading, oxi_source_t *source = nullptr);
#if AB_STORAGE_HAS_SDCARD
    constexpr uint32_t SadWindow = 3;
    // EDF supplies the segment origin and PLD clock corrections. A closed
    // slot keeps its original sampling time through subsequent corrections.
    void start_sad(uint32_t origin);
    void adjust_sad(int32_t delay_ms);
    void stop_sad();
    bool sad_sample(uint32_t slot, uint32_t &target_ms, oxi_reading_t &reading);
#endif
    oxi_source_t active_source();

    void poll();
}

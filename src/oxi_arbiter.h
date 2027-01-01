#pragma once
#include "board.h"
#include "oxi_measurement.h"
#include "oxi_source_id.h"

typedef enum {
    OXI_SRC_NONE,
    OXI_SRC_BLE,
    OXI_SRC_UDP,
    OXI_SRC_MIXED,
} oxi_source_t;

typedef struct {
    int8_t      spo2;
    int16_t     pulse_bpm;
    bool        valid;
    uint32_t    timestamp_ms;
    float       pi_percent = -1;
    int16_t     motion = -1;
} oxi_reading_t;

// IEEE 11073 SFLOAT to integer - SpO2/HR are always int
// Returns -1 for NaN/NRes/reserved
int16_t parse_sfloat(uint16_t raw);

namespace OxiArbiter {
    constexpr uint32_t FreshMs = 2000;
    struct Sensor {
        OxiId::Id id{};
        OxiCapabilities channels;
        OxiMeasurement sample{-1, -1, -1, -1, 0};
        bool online = false;
    };

    struct Input : Sensor {
        char name[32]{};
        uint8_t selected = 0;
        uint8_t rank[OxiMeasurement::Count]{};
    };

    struct Output {
        oxi_reading_t reading{};
        bool feeding = false;
        uint32_t sample_ms = 0, inputs_revision = 0;
        char oxi_source[32]{}, oxi_name[32]{};
        char origin[OxiMeasurement::Count][32]{};
        char ble_links[OxiId::BleLinks][18]{};
    };

    void init();
    size_t snapshot(Output &out, Input *inputs = nullptr, size_t capacity = 0);

    // UDP claims its identity and first pair together.
    void feed(oxi_source_t src, const OxiMeasurement &sample, const char *id = nullptr,
              OxiCapabilities channels = {});
    // BLE publishes the connected peer's address and display name together.
    bool set_source(oxi_source_t source, const char *id, const char *name,
                    OxiCapabilities channels = {});
    void release_source(oxi_source_t source, const char *id = nullptr);

    void start_feed();
    // Transport cleanup stops only its own source; NONE is an explicit stop.
    void stop_feed(oxi_source_t source = OXI_SRC_NONE);
    bool is_feeding();
    bool allow_ble_autoconnect();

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

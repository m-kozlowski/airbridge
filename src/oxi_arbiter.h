#pragma once
#include "board.h"
#include "memory_manager.h"
#include "oxi_priorities.h"
#include "oxi_source_id.h"
#include <atomic>
#include <optional>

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

    // The BLE owner keeps this alive through release_source. A notification
    // stays pending until the worker has published or rejected its sample.
    struct Pending {
        std::atomic<uint32_t> first{0};
        std::atomic<bool> waiting{false};

        void mark(uint32_t tick) {
            first = tick;
            waiting = true;
        }
        void clear() { waiting = false; }
    };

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

    struct Inputs {
        using Rows = std::unique_ptr<Input[], decltype(&aircannect::Memory::free)>;
        Rows inputs{nullptr, aircannect::Memory::free};
        size_t count = 0;
        bool auto_start = false, custom = false;

        Input &include(const char *id);
    };

    struct Output {
        oxi_reading_t reading{};
        bool feeding = false;
        bool per_channel_sources = false;
        uint32_t sample_ms = 0, inputs_revision = 0;
        char oxi_source[32]{}, oxi_name[32]{};
        char origin[OxiMeasurement::Count][32]{};
        char ble_links[OxiId::BleLinks][18]{};
    };

    void init();
    OxiSettings settings();
    bool snapshot(Output &out, Inputs &list, size_t extra);
    size_t snapshot(Output &out, Input *inputs = nullptr, size_t capacity = 0);

    // UDP claims its identity and first pair together.
    void feed(oxi_source_t src, const OxiMeasurement &sample, const char *id = nullptr,
              OxiCapabilities channels = {}, std::optional<uint32_t> received = {});
    // BLE publishes the connected peer's address and display name together.
    bool set_source(oxi_source_t source, const char *id, const char *name,
                    OxiCapabilities channels = {}, const Pending *pending = nullptr);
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
    bool sad_sample(uint32_t slot, uint32_t &target_ms, oxi_reading_t &reading, bool *pending = nullptr);
#endif
    oxi_source_t active_source();

    void poll();
}

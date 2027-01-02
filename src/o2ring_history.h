#pragma once

#include "o2ring_import.h"
#include "oxi_ble_measurement.h"
#include "wifi_setup.h"
#include <freertos/FreeRTOS.h>
#include <atomic>
#include <functional>

namespace O2Ring {

namespace Oxyii {
enum Command : uint8_t { Identity = 0xe1, List = 0xf1, Open, Read, Close, SetTime = 0xc0 };
inline bool file_command(uint8_t cmd) { return cmd == Identity || (cmd >= List && cmd <= Close); }
struct Request {
    uint8_t cmd = 0, payload[20]{};
    size_t length = 0;
};
}

class History {
public:
    using Send = std::function<bool(Command, uint16_t, const uint8_t *, size_t)>;
    using Sample = std::function<void(const OxiBleMeasurement::ViatomReading &)>;

    explicit History(const char *address, bool oxyii = false);
    ~History();
    History(const History &) = delete;
    History &operator=(const History &) = delete;
    bool has_live_buffer() const { return live_rx != nullptr; }

    // The live CSV worker runs one posted SD operation. Closing a link
    // must keep its buffers until the worker has returned them.
    static void service_storage();
    bool storing() const;
    void cancel_storage();

    void downloads(bool enabled);
    bool keep_connected(uint32_t now) const;
    bool off_finger_timeout(uint32_t now) const;

    // Notifications stage one reply. Only the BLE owner advances the protocol.
    bool notify(const uint8_t *data, size_t length);
    bool receive(uint32_t received, const Sample &sample);
    bool advance(uint32_t now, const Send &send);
    bool poll(uint32_t now, const Send &send, const Sample &sample) {
        return receive(now, sample) && advance(now, send);
    }

    void expect(uint8_t cmd, uint8_t sequence);
    uint8_t *take_frame(size_t &length);
    bool off_finger_file_open() const;
    void contact(bool worn, bool charging, uint32_t now);
    bool next(uint32_t now, Oxyii::Request &request);
    bool reply(uint8_t cmd, uint8_t *payload, size_t length, uint32_t sent_ms, uint32_t now);

private:
    enum class Clock { Probe, NeedInfo, Saving, Done };
    enum class SStep { Idle, CloseForList, List, Footer, Release };
    enum class Result { Idle, Submitted, Busy, Failed, Done };

    struct Storage {
        Result run();
        std::atomic<Result> result{Result::Idle};
        Step step = Step::Idle;
        std::string observation, clock_path, final_path, part_path;
        uint32_t input_revision = 0, offset = 0, size = 0;
        bool exists = false, has_partial = false;
        uint64_t partial = 0;
        const uint8_t *block = nullptr;
        size_t block_bytes = 0;
    };
    // Envelope plus a padded 255-entry OxyII list.
    static constexpr size_t Capacity = 8 + 16 * (UINT8_MAX + 1);

    bool use_large_buffer(bool large);
    void listen(uint8_t cmd = 0, uint8_t seq = 0);
    bool download_turn(uint32_t now);
    void release_download();
    bool send_command(const Send &send, Command cmd, uint32_t now,
                      const uint8_t *data = nullptr, size_t n = 0);
    bool reply(Command cmd, uint32_t now, const Sample &sample);
    void identify(std::string_view sn);
    bool observe_clock(std::string_view ids, int64_t rtc, WiFiSetup::WallTime wall, uint32_t rtt);
    bool info(const uint8_t *p, size_t n, bool before_set, uint32_t now);
    bool storage_ready();
    Result storage(uint32_t now);
    void stage_block(const uint8_t *p, size_t n);

    Import history;
    std::string peer, serial, source;
    bool remote_open = false, waiting_turn = false, live_only = false;
    static std::atomic<Storage *> posted;
    Storage io;

    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    uint8_t viatom_rx[64];
    uint8_t *const live_rx;
    uint8_t *rx = live_rx;
    size_t used = 0, want = 0;
    bool listening = false, bad_frame = false;
    uint8_t expected_opcode = 0, expected_seq = 0;

    Clock clock_step = Clock::Probe;
    Command pending = None;
    bool probed = false, charging = false;
    uint32_t sent = 0;
    OxiBleMeasurement::ViatomLive viatom;

    struct {
        SStep step = SStep::Idle;
        bool need_identity = true, need_clock = true, removed = false;
        int64_t rtc = 0;
        WiFiSetup::WallTime wall{};
        uint32_t rtt = 0, size = 0, read_offset = 0;
    } modern;
};
}

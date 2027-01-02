#include "oxi_ble_sensor.h"

#include "board.h"
#include "crc.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "o2ring_import.h"
#include "oxi_arbiter.h"
#include "oxi_ble_measurement.h"
#include "oxi_oxyii_session.h"
#include "oxi_pc60fw.h"
#include "wifi_setup.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_history.h"
#include "oxi_live.h"
#endif

#include <algorithm>
#include <new>
#include <utility>

namespace OxiBle {

using OxiBlePolicy::Power;

static const NimBLEUUID PLX_SERVICE_UUID((uint16_t)0x1822);
static const NimBLEUUID PLX_CONTINUOUS_UUID((uint16_t)0x2A5F);
static const NimBLEUUID PLX_SPOT_UUID((uint16_t)0x2A5E);
static const NimBLEUUID PLX_FEATURES_UUID((uint16_t)0x2A60);
static const NimBLEUUID HR_SERVICE_UUID((uint16_t)0x180D);
static const NimBLEUUID HR_MEASUREMENT_UUID((uint16_t)0x2A37);

// Nonin proprietary
static const NimBLEUUID NONIN_OXI_SERVICE_UUID("46A970E0-0D5F-11E2-8B5E-0002A5D5C51B");
static const NimBLEUUID NONIN_CONTINUOUS_UUID("0AAD7EA0-0D60-11E2-8E3C-0002A5D5C51B");
static const NimBLEUUID NONIN_CONTROL_POINT_UUID("1447AF80-0D60-11E2-88B6-0002A5D5C51B");

// Wellue/Viatom proprietary (O2Ring, CheckmeO2, SleepU, O2M)
static const NimBLEUUID VIATOM_SERVICE_UUID("14839AC4-7D7E-415C-9A42-167340CF2339");
static const NimBLEUUID VIATOM_READ_UUID("0734594A-A8E7-4B1A-A6B1-CD5243059A57");
static const NimBLEUUID VIATOM_WRITE_UUID("8B00ACE7-EB0B-49B0-BBE9-9AEE0A26E1A3");

// OxyII proprietary (O2Ring-S and related devices)
static const NimBLEUUID OXYII_SERVICE_UUID("E8FB0001-A14B-98F9-831B-4E2941D01248");
static const NimBLEUUID OXYII_WRITE_UUID("E8FB0002-A14B-98F9-831B-4E2941D01248");
static const NimBLEUUID OXYII_NOTIFY_UUID("E8FB0003-A14B-98F9-831B-4E2941D01248");

static const NimBLEUUID PC60FW_SERVICE_UUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
static const NimBLEUUID PC60FW_NOTIFY_UUID("6E400003-B5A3-F393-E0A9-E50E24DCCA9E");

// ACCARE WS20A proprietary
static const NimBLEUUID WS20A_NOTIFY_SERVICE_UUID((uint16_t)0xFFE0);
static const NimBLEUUID WS20A_WRITE_SERVICE_UUID((uint16_t)0xFFE5);
static const NimBLEUUID WS20A_NOTIFY_UUID((uint16_t)0xFFE4);
static const NimBLEUUID WS20A_WRITE_UUID((uint16_t)0xFFE9);

bool advertises_sensor(const NimBLEAdvertisedDevice *device) {
    return device->isAdvertisingService(PLX_SERVICE_UUID) ||
           device->isAdvertisingService(NONIN_OXI_SERVICE_UUID) ||
           device->isAdvertisingService(HR_SERVICE_UUID) ||
           device->isAdvertisingService(VIATOM_SERVICE_UUID) ||
           device->isAdvertisingService(OXYII_SERVICE_UUID);
}

// One NimBLE host delivers both subscriptions. Use the same short lock
// for handoff, including two notifications received in the same millis().
static portMUX_TYPE rx_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t arrival_order = 0;

class Sensor {
public:
    enum Transfer { Idle, InFlight, Complete, Disconnected, Failed };

    explicit Sensor(NimBLEClient *client, NimBLERemoteCharacteristic *output = nullptr)
        : pClient(client), write(output) {
        OxiId::address(client->getPeerAddress().getVal(), address);
    }
    virtual ~Sensor() { aircannect::Memory::free(bytes); }

    void *operator new(size_t size, const std::nothrow_t &) noexcept {
        return aircannect::Memory::alloc_large(size);
    }
    void operator delete(void *p) noexcept { aircannect::Memory::free(p); }

    virtual bool start() { return true; }
    virtual Transfer write_state() const { return Idle; }
    virtual bool poll(uint32_t now) { return true; }
    virtual bool receive_reply() { return true; }

    OxiBlePolicy::Samples samples;
    bool probing = false;
    Power power = Power::Unknown;
#if AB_STORAGE_HAS_SDCARD
    std::unique_ptr<O2Ring::History> history;
#endif

protected:
    virtual void decode(uint8_t *data, size_t size) = 0;
    virtual void gap() {}
    uint32_t received() const { return arrival ? *arrival : millis(); }
    void feed_ble_sample(const OxiMeasurement &sample, bool record = true, uint16_t poll_ms = 0);

    NimBLEClient *pClient;
    NimBLERemoteCharacteristic *write;
    char address[18];

    // PLX, HR, DF19 and Viatom use at most the first 20 bytes per notification.
    // Stream protocols keep all fragments, including split headers.
    static constexpr size_t PacketBytes = 20;
    size_t stream_capacity = 0;

private:
    friend class Subscription;
    bool allocate_input();
    struct Header {
        uint32_t time, order;
        uint16_t size;
    };
    void receive(const uint8_t *data, size_t size, uint32_t time);
    void consume(uint8_t *out, size_t size);
    void load(void *out, size_t offset, size_t size) const;
    void store(size_t offset, const void *in, size_t size);
    void discard(size_t size);
    Header front() const;

    std::optional<uint32_t> arrival;
    uint8_t *bytes = nullptr;
    size_t capacity = 0, head = 0, used = 0;
    uint32_t lost = 0;
    Header reply{};
};

bool Sensor::allocate_input() {
#if AB_STORAGE_HAS_SDCARD
    if (history) return history->has_live_buffer();
#endif
    // Include a header for each full notification at the default MTU.
    const auto payload = stream_capacity ? stream_capacity : 8 * PacketBytes;
    capacity = payload + (payload + PacketBytes - 1) / PacketBytes * sizeof(Header);
    bytes = static_cast<uint8_t *>(aircannect::Memory::alloc_large(capacity));
    return bytes != nullptr;
}

void Sensor::load(void *out, size_t offset, size_t size) const {
    const auto at = (head + offset) % capacity;
    const auto first = std::min(capacity - at, size);
    memcpy(out, bytes + at, first);
    if (size > first) memcpy(static_cast<uint8_t *>(out) + first, bytes, size - first);
}

void Sensor::store(size_t offset, const void *in, size_t size) {
    const auto at = (head + offset) % capacity;
    const auto first = std::min(capacity - at, size);
    memcpy(bytes + at, in, first);
    if (size > first) memcpy(bytes, static_cast<const uint8_t *>(in) + first, size - first);
}

void Sensor::discard(size_t size) {
    head = (head + size) % capacity;
    used -= size;
}

Sensor::Header Sensor::front() const {
    if (!bytes) return reply;
    Header header;
    load(&header, 0, sizeof(header));
    return header;
}

void Sensor::consume(uint8_t *out, size_t size) {
    if (!bytes) {
        used = 0; // History owns the completed frame.
        return;
    }
    auto header = front();
    if (size) load(out, sizeof(header), size);
    if (size < header.size) {
        // Keep the remaining fragment at the head with its original time.
        discard(size);
        header.size -= size;
        store(0, &header, sizeof(header));
    } else discard(sizeof(header) + size);
}

void Sensor::receive(const uint8_t *data, size_t size, uint32_t time) {
    if (!size) return;
#if AB_STORAGE_HAS_SDCARD
    if (history) {
        if (history->notify(data, size)) {
            reply = {time, ++arrival_order, 0};
            used = sizeof(Header);
        }
        return;
    }
#endif
    if (!stream_capacity) size = std::min(size, PacketBytes);
    // A stream needs a fresh frame after a gap. Preserve a marker even
    // when an entire oversized notification had to be discarded.
    if (size > capacity - sizeof(Header)) {
        used = 0;
        ++lost;
        size = 0;
    }
    const Header header{time, ++arrival_order, uint16_t(size)};
    if (stream_capacity && sizeof(header) + size > capacity - used) {
        ++lost;
        used = 0;
    }
    while (sizeof(header) + size > capacity - used) {
        discard(sizeof(header) + front().size);
        ++lost;
    }
    store(used, &header, sizeof(header));
    used += sizeof(header);
    if (size) store(used, data, size);
    used += size;
}

void Subscription::drain(Subscription **active, size_t count) {
    portENTER_CRITICAL(&rx_mux);
    const auto cutoff = arrival_order;
    portEXIT_CRITICAL(&rx_mux);

    for (;;) {
        Subscription *next = nullptr;
        Sensor::Header first{};
        uint8_t chunk[128];
        portENTER_CRITICAL(&rx_mux);
        for (size_t i = 0; i < count; ++i) {
            auto *sub = active[i];
            if (!sub->sensor || !sub->sensor->used) continue;
            const auto candidate = sub->sensor->front();
            if (int32_t(candidate.order - cutoff) > 0) continue;
            if (!next || int32_t(candidate.order - first.order) < 0) {
                next = sub;
                first = candidate;
            }
        }
        if (!next) {
            portEXIT_CRITICAL(&rx_mux);
            return;
        }
        auto &decoder = *next->sensor;
        const auto size = std::min<size_t>(first.size, sizeof(chunk));
        const auto lost = std::exchange(decoder.lost, 0u);
        decoder.consume(chunk, size);
        portEXIT_CRITICAL(&rx_mux);

        if (lost) {
            decoder.gap();
            Log::logf(CAT_OXI, LOG_WARN, "BLE receive overflow addr=%s count=%lu\n",
                      decoder.address, (unsigned long)lost);
        }
        decoder.arrival = first.time;
        if (size) decoder.decode(chunk, size);
        else if (!decoder.bytes && !decoder.receive_reply()) next->failed = true;
        decoder.arrival.reset();

        portENTER_CRITICAL(&rx_mux);
        if (decoder.used) next->arrivals.mark(decoder.front().time);
        else next->arrivals.clear();
        portEXIT_CRITICAL(&rx_mux);
    }
}

void Sensor::feed_ble_sample(const OxiMeasurement &sample, bool record, uint16_t poll_ms) {
    const auto tick = received();
    samples.received(sample.has_oxygen() || sample.has_pulse(), tick);
    OxiArbiter::feed(OXI_SRC_BLE, sample, address, {}, tick);
#if AB_STORAGE_HAS_SDCARD
    if (record) OxiLive::observe_ble(address, sample, poll_ms, tick);
#endif
}

class Standard final : public Sensor {
public:
    enum Format { Continuous, Spot, Nonin, HeartRate };
    Standard(NimBLEClient *client, Format format) : Sensor(client), format(format) {}
    void decode(uint8_t *data, size_t len) override {
        OxiMeasurement sample;
        if (format == HeartRate) {
            if (OxiBleMeasurement::heart_rate(data, len, sample)) feed_ble_sample(sample);
        } else if (format == Nonin) {
            if (OxiBleMeasurement::df19(data, len, sample)) feed_ble_sample(sample);
        } else if (len >= 5) {
            const auto pi = OxiBleMeasurement::plx_pi(data, len, format == Spot);
            feed_ble_sample(OxiBleMeasurement::vitals(parse_sfloat(data[1] | data[2] << 8),
                                                     parse_sfloat(data[3] | data[4] << 8), 499, pi));
        }
    }

private:
    Format format;
};

class Pc60 final : public Sensor {
public:
    explicit Pc60(NimBLEClient *client) : Sensor(client) { stream_capacity = 640; }
    void gap() override { frames.reset(); }
    void decode(uint8_t *data, size_t size) override {
        frames.append(data, size, [this](uint8_t oxygen, uint16_t pulse, float pi) {
            feed_ble_sample(OxiBleMeasurement::vitals(oxygen, pulse, 511, pi));
        });
    }

private:
    Pc60fw::Frames frames;
};

// ACCARE WS20A: FE 5A LEN CMD PAYLOAD... SUM
class Ws20a final : public Sensor {
public:
    Ws20a(NimBLEClient *client, NimBLERemoteCharacteristic *output) : Sensor(client, output) {
        stream_capacity = sizeof(rx_buf);
    }
    bool start() override;
    void gap() override { rx_len = 0; }
    void decode(uint8_t *data, size_t len) override;
    void process_frame(const uint8_t *frame, size_t frame_len);

private:
    bool send_command(uint8_t cmd, const uint8_t *payload, size_t payload_len);
    void process_rx();

    uint8_t rx_buf[256];
    size_t rx_len = 0;
    uint32_t frame_errors = 0;
};

bool Ws20a::start() {
    const uint8_t start_payload = 0;
    return send_command(0x12, &start_payload, 1);
}

bool Ws20a::send_command(uint8_t cmd, const uint8_t *payload, size_t payload_len) {
    uint8_t frame[32];
    if (!write || payload_len > sizeof(frame) - 5) return false;

    size_t frame_len = payload_len + 5;
    frame[0] = 0xFE;
    frame[1] = 0x5A;
    frame[2] = (uint8_t)frame_len;
    frame[3] = cmd;
    if (payload_len > 0) memcpy(frame + 4, payload, payload_len);

    uint8_t sum = 0;
    for (size_t i = 2; i < frame_len - 1; i++) sum += frame[i];
    frame[frame_len - 1] = sum;

    bool response = write->canWrite();
    if (!response && !write->canWriteNoResponse()) return false;
    if (!write->writeValue(frame, frame_len, response)) {
        Log::logf(CAT_OXI, LOG_WARN, "WS20A command 0x%02X write failed\n", cmd);
        return false;
    }

    Log::logf(CAT_OXI, LOG_DEBUG, "WS20A command 0x%02X sent\n", cmd);
    return true;
}

void Ws20a::process_frame(const uint8_t *frame, size_t frame_len) {
    uint8_t cmd = frame[3];
    const uint8_t *payload = frame + 4;
    size_t payload_len = frame_len - 5;

    if (cmd == 0x12) {
        Log::logf(CAT_OXI, LOG_DEBUG, "WS20A measurement started\n");
        return;
    }

    if (cmd != 0x10) {
        Log::logf(CAT_OXI, LOG_DEBUG, "WS20A RX cmd=0x%02X len=%u\n",
                  cmd, (unsigned)payload_len);
        return;
    }

    if (payload_len < 15) {
        Log::logf(CAT_OXI, LOG_WARN, "WS20A realtime packet too short: %u\n",
                  (unsigned)payload_len);
        return;
    }

    uint16_t pulse = ((uint16_t)payload[0] << 8) | payload[1];
    uint8_t spo2 = payload[2];
    uint16_t pi = ((uint16_t)payload[3] << 8) | payload[4];
    uint8_t battery = payload[5];
    uint8_t seq = payload[14];

    Log::logf(CAT_OXI, LOG_DEBUG,
              "WS20A: SpO2=%d HR=%d PI=%d battery=%d seq=%d\n",
              spo2, pulse, pi, battery, seq);

    auto sample = OxiBleMeasurement::vitals(spo2 >= 50 ? spo2 : -1, pulse >= 25 ? pulse : -1,
                                           250, pi == UINT16_MAX ? -1.0f : pi / 1000.0f);
    feed_ble_sample(sample);
}

void Ws20a::process_rx() {
    while (rx_len >= 2) {
        if (rx_buf[0] != 0xFE || rx_buf[1] != 0x5A) {
            memmove(rx_buf, rx_buf + 1, --rx_len);
            continue;
        }

        if (rx_len < 3) return;
        size_t frame_len = rx_buf[2];
        if (frame_len < 5) {
            frame_errors++;
            Log::logf(CAT_OXI, LOG_WARN, "WS20A invalid frame length: %u\n",
                      (unsigned)frame_len);
            memmove(rx_buf, rx_buf + 1, --rx_len);
            continue;
        }
        if (rx_len < frame_len) return;

        uint8_t sum = 0;
        for (size_t i = 2; i < frame_len - 1; i++) sum += rx_buf[i];
        if (sum != rx_buf[frame_len - 1]) {
            frame_errors++;
            Log::logf(CAT_OXI, LOG_WARN,
                      "WS20A checksum mismatch: expected=%02X actual=%02X errors=%lu\n",
                      rx_buf[frame_len - 1], sum, (unsigned long)frame_errors);
            memmove(rx_buf, rx_buf + 1, --rx_len);
            continue;
        }

        process_frame(rx_buf, frame_len);
        rx_len -= frame_len;
        if (rx_len > 0) {
            memmove(rx_buf, rx_buf + frame_len, rx_len);
        }
    }

    if (rx_len == 1 && rx_buf[0] != 0xFE) rx_len = 0;
}

static void log_rx(const char *protocol, const uint8_t *data, size_t len) {
    if (!len || Log::get_cat_level(CAT_OXI) < LOG_DEBUG) return;
    char hex[64] = {};
    for (size_t i = 0; i < std::min<size_t>(20, len); ++i)
        snprintf(hex + i * 3, 4, "%02X ", data[i]);
    Log::logf(CAT_OXI, LOG_DEBUG, "%s RX len=%u: %s\n", protocol, unsigned(len), hex);
}

void Ws20a::decode(uint8_t *data, size_t len) {
    log_rx("WS20A", data, len);

    while (len > 0) {
        size_t available = sizeof(rx_buf) - rx_len;
        if (available == 0) {
            frame_errors++;
            rx_len = 0;
            available = sizeof(rx_buf);
            Log::logf(CAT_OXI, LOG_WARN, "WS20A RX buffer overflow\n");
        }

        size_t chunk_len = len < available ? len : available;
        memcpy(rx_buf + rx_len, data, chunk_len);
        rx_len += chunk_len;
        data += chunk_len;
        len -= chunk_len;
        process_rx();
    }
}

class Viatom final : public Sensor {
public:
    Viatom(NimBLEClient *client, NimBLERemoteCharacteristic *output) : Sensor(client, output) {
        probing = output != nullptr;
    }
    void decode(uint8_t *data, size_t len) override;
    bool poll(uint32_t now) override;
    bool receive_reply() override;
    void feed_reading(const OxiBleMeasurement::ViatomReading &r);

private:
    bool send(uint8_t cmd, uint16_t index, const uint8_t *payload, size_t size);
    bool send_chunk();
    void set_datetime();

    uint8_t packet[64];
    size_t sent = 0, length = 0;
    uint32_t next_chunk = 0;

    OxiBleMeasurement::ViatomLive live;
    bool time_pending = false;
};

void Viatom::feed_reading(const OxiBleMeasurement::ViatomReading &r) {
    feed_ble_sample(r.sample, r.worn, OxiBleMeasurement::LivePoll::PollMs);
}

void Viatom::decode(uint8_t *data, size_t len) {
    log_rx("Viatom", data, len);

    // Response: 55 CMD ~CMD BLK_LO BLK_HI LEN_LO LEN_HI [payload...]
    // Byte 7 = SpO2, Byte 8 = HR, 0xFF = no finger, 0x00 = no reading
    // Read replies contain at least 12 payload bytes. A SetTIME ACK does not.
    if (len >= 19 && data[0] == 0x55 && data[1] == 0 && data[2] == 0xFF &&
        (data[5] | ((uint16_t)data[6] << 8)) >= 12) {
        const auto reading = live.read(data + 7, received());
        power = reading.charging ? Power::Charging : Power::Battery;
        if (reading.charging) return;
        if (probing) time_pending = true;
        feed_reading(reading);
    }
}

bool Viatom::send(uint8_t cmd, uint16_t index, const uint8_t *payload, size_t size) {
    if (size > sizeof(packet) - 8 || sent < length) return false;
    packet[0] = 0xAA;
    packet[1] = cmd;
    packet[2] = ~cmd;
    packet[3] = uint8_t(index);
    packet[4] = uint8_t(index >> 8);
    packet[5] = size;
    packet[6] = 0;
    if (size) memcpy(packet + 7, payload, size);
    packet[7 + size] = crc8_ccitt(packet, 7 + size);
    length = size + 8;
    sent = 0;
    return send_chunk();
}

bool Viatom::send_chunk() {
    constexpr size_t Chunk = 20;
    const auto n = std::min(Chunk, length - sent);
    if (!write || !write->writeValue(packet + sent, n, false)) {
        sent = length = 0;
        return false;
    }
    sent += n;
    if (sent < length) next_chunk = millis() + 50;
    return true;
}

void Viatom::set_datetime() {
    if (!WiFiSetup::time_synced()) return;
    char json[48];
    const auto n = OxiBleMeasurement::ViatomLive::set_time(json);
    if (n && send(0x16, 0, reinterpret_cast<uint8_t *>(json), n)) {
        Log::logf(CAT_OXI, LOG_INFO, "Viatom datetime queued: %s\n", json);
    } else {
        Log::logf(CAT_OXI, LOG_WARN, "Viatom datetime write failed\n");
    }
}

bool Viatom::receive_reply() {
#if AB_STORAGE_HAS_SDCARD
    return history->receive(received(), [this](const OxiBleMeasurement::ViatomReading &reading) {
        power = reading.charging ? Power::Charging : Power::Battery;
        if (!reading.charging) probing = false;
        feed_reading(reading);
    });
#else
    return true;
#endif
}

bool Viatom::poll(uint32_t now) {
    if (!write) return true;
    if (sent < length) return int32_t(now - next_chunk) < 0 || send_chunk();
#if AB_STORAGE_HAS_SDCARD
    if (history) {
        return history->advance(now, [this](O2Ring::Command cmd, uint16_t block, const uint8_t *p, size_t n) {
            return send(cmd, block, p, n);
        });
    }
#endif
    if (time_pending && power != Power::Charging) {
        time_pending = false;
        probing = false;
        set_datetime();
    } else if (live.poll.take(now)) {
        send(0x17, 0, nullptr, 0);
    }
    return true;
}

// OxyII: A5 CMD ~CMD 00 SEQ LEN_LO LEN_HI PAYLOAD... CRC8
#define OXYII_CMD_LIVE_SAMPLES       0x04
#define OXYII_CMD_SETUP              0x10
#define OXYII_CMD_SET_TIME           0xC0
#define OXYII_CMD_AUTH               0xFF
#define OXYII_NO_PENDING_CMD         0xFE
#define OXYII_RESPONSE_TIMEOUT_MS    1500
#define OXYII_FILE_TIMEOUT_MS        6000
#define OXYII_TX_BUF_LEN             40

class Oxyii final : public Sensor {
public:
    Oxyii(NimBLEClient *client, NimBLERemoteCharacteristic *output) : Sensor(client, output) {
        stream_capacity = OxyiiSession::LiveFrameBytes;
    }
    Transfer write_state() const override { return transfer; }
    ~Oxyii() override { aircannect::Memory::free(rx_buf); }
    bool start() override;
    void decode(uint8_t *data, size_t len) override;
    bool poll(uint32_t now) override;
    bool receive_reply() override;
    void gap() override { reset_rx(); }

    void process_frame(uint8_t *frame, size_t frame_len);
    void clear_pending();

private:
    void log_problem(uint8_t cmd, const char *reason);
    void reset_rx();
    bool write_frame(uint8_t cmd, const uint8_t *payload, size_t payload_len);
    bool send_command(uint8_t cmd, const uint8_t *payload, size_t payload_len, uint32_t now);
    bool send_auth(uint32_t now, time_t seconds);
    bool sync_datetime(uint32_t now);

    OxyiiSession::Cipher cipher;
    OxiBleMeasurement::Wear wear;
    OxiBleMeasurement::LivePoll live_poll;
    uint8_t sequence = 0;
    uint8_t pending_cmd = OXYII_NO_PENDING_CMD;
    uint32_t pending_ms = 0, reply_start = 0;
    std::atomic<Transfer> transfer{Idle};
    bool need_auth = false, need_setup = false;
    bool need_time_sync = false, waiting_clock = false;
    bool problem = false, stream_started = false, failed = false;

    uint8_t *rx_buf = nullptr;
    size_t rx_len = 0, rx_want = 0;
};

bool Oxyii::start() {
    need_auth = true;
#if AB_STORAGE_HAS_SDCARD
    if (history) return true;
#endif
    rx_buf = static_cast<uint8_t *>(aircannect::Memory::alloc_large(OxyiiSession::LiveFrameBytes));
    return rx_buf != nullptr;
}

void Oxyii::decode(uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (!rx_len && data[i] != 0xa5) continue;
        rx_buf[rx_len++] = data[i];
        if (rx_len == 7) {
            rx_want = 8U + rx_buf[5] + (size_t(rx_buf[6]) << 8);
            if (rx_want > OxyiiSession::LiveFrameBytes) reset_rx();
        }
        if (rx_len && rx_len == rx_want) {
            process_frame(rx_buf, rx_want);
            reset_rx();
        }
    }
}

static const char *command_name(uint8_t cmd) {
    switch (cmd) {
        case OXYII_CMD_LIVE_SAMPLES: return "live_samples";
        case OXYII_CMD_SETUP: return "setup";
        case OXYII_CMD_SET_TIME: return "set_time";
        case OXYII_CMD_AUTH: return "auth";
#if AB_STORAGE_HAS_SDCARD
        case O2Ring::Oxyii::Identity: return "identity";
        case O2Ring::Oxyii::List: return "file_list";
        case O2Ring::Oxyii::Open: return "file_open";
        case O2Ring::Oxyii::Read: return "file_read";
        case O2Ring::Oxyii::Close: return "file_close";
#endif
        case OXYII_NO_PENDING_CMD: return "none";
        default: return "unknown";
    }
}

void Oxyii::log_problem(uint8_t cmd, const char *reason) {
    bool already_reported = std::exchange(problem, true);
    Log::logf(CAT_OXI, already_reported ? LOG_DEBUG : LOG_WARN,
              "OxyII %s: %s\n", command_name(cmd), reason);
}

void Oxyii::reset_rx() {
    rx_len = 0;
    rx_want = 0;
}

void Oxyii::clear_pending() {
    pending_cmd = OXYII_NO_PENDING_CMD;
    pending_ms = 0;
}

void Oxyii::process_frame(uint8_t *frame, size_t frame_len) {
    if (failed || frame_len < 8 || frame[0] != 0xA5) return;

    uint8_t cmd = frame[1];
    if (frame[2] != (uint8_t)~cmd) {
        Log::logf(CAT_OXI, LOG_DEBUG, "OxyII RX invalid command complement\n");
        return;
    }

    size_t payload_len = frame[5] | ((size_t)frame[6] << 8);
    if (payload_len + 8 != frame_len ||
        crc8_ccitt(frame, frame_len - 1) != frame[frame_len - 1]) {
        Log::logf(CAT_OXI, LOG_DEBUG, "OxyII RX decode failed len=%u\n",
                  (unsigned)frame_len);
        return;
    }

    const uint8_t expected_cmd = pending_cmd;
    if (cmd == OXYII_CMD_AUTH) {
        if (frame[3] != 1 || frame[4] != 0) return;
        if (!cipher.accept(frame + 7, payload_len, expected_cmd == cmd)) {
            log_problem(cmd, "unexpected authentication response");
            failed = true;
        } else if (expected_cmd == cmd) clear_pending();
        return;
    }
    if (expected_cmd != cmd) return;
    if (cipher.active && frame[3] != 1) return;
    bool data_reply = cmd == OXYII_CMD_LIVE_SAMPLES;
#if AB_STORAGE_HAS_SDCARD
    data_reply |= O2Ring::Oxyii::file_command(cmd) && cmd != O2Ring::Oxyii::Close;
#endif
    if (cipher.active && data_reply && !cipher.decode(frame + 7, payload_len)) {
        log_problem(cmd, "invalid encrypted reply");
        return;
    }
#if AB_STORAGE_HAS_SDCARD
    if (history && O2Ring::Oxyii::file_command(cmd)) {
        const uint32_t sent = pending_ms;
        clear_pending();
        if (!history->reply(cmd, frame + 7, payload_len, sent, received())) {
            log_problem(cmd, "invalid file reply");
            failed = true;
        }
        return;
    }
#endif
    clear_pending();
    if (cmd == OXYII_CMD_SETUP) {
        need_time_sync = true;
        return;
    }
    if (cmd != OXYII_CMD_LIVE_SAMPLES) return;

    size_t min_live = 9;
#if AB_STORAGE_HAS_SDCARD
    if (history) min_live = 10;
#endif
    if (payload_len < min_live) {
        log_problem(OXYII_CMD_LIVE_SAMPLES, "short response");
        return;
    }

    bool recovering = std::exchange(problem, false);
    bool started = std::exchange(stream_started, true);
    if (!started || recovering)
        Log::logf(CAT_OXI, LOG_INFO, "OxyII stream %s\n",
                  started ? "recovered" : "started");

    const uint8_t *payload = frame + 7;
    uint8_t spo2 = payload[6];
    uint16_t pulse = payload[8];
    if (payload_len >= 10) pulse |= uint16_t(payload[9]) << 8;
    const bool charging = payload_len >= 13 && (payload[12] == 1 || payload[12] == 2);
    if (payload_len >= 13) power = charging ? Power::Charging : Power::Battery;
    bool contact = payload[5] != 0;
#if AB_STORAGE_HAS_SDCARD
    if (payload[5] == 3 && history && history->off_finger_file_open()) contact = false;
#endif
    const auto tick = received();
    const auto reading = OxiBleMeasurement::ring(wear, tick, contact, charging, spo2, pulse,
                                           payload[7], payload_len >= 12 ? payload[11] : -1);
    bool record = !charging && payload_len >= 10;
#if AB_STORAGE_HAS_SDCARD
    if (history) {
        history->contact(reading.worn, charging, tick);
        record = record && reading.worn;
    }
#endif
    Log::logf(CAT_OXI, LOG_DEBUG, "OxyII: SpO2=%d HR=%d valid=%d\n",
              spo2, pulse, reading.sample.pair());
    feed_ble_sample(reading.sample, record, OxiBleMeasurement::LivePoll::PollMs);
}

bool Oxyii::write_frame(uint8_t cmd, const uint8_t *payload, size_t payload_len) {
    if (!write || payload_len > 0xFFFF) return false;

    const bool encrypt = cipher.active && cmd != OXYII_CMD_AUTH;
    const size_t wire_len = encrypt ? payload_len + 16 - payload_len % 16 : payload_len;
    size_t frame_len = wire_len + 8;
    if (frame_len > OXYII_TX_BUF_LEN) return false;

    uint8_t frame[OXYII_TX_BUF_LEN] = {};
    frame[0] = 0xA5;
    frame[1] = cmd;
    frame[2] = (uint8_t)~cmd;
    frame[4] = sequence;
    frame[5] = wire_len & 0xff;
    frame[6] = wire_len >> 8;
    if (payload && payload_len > 0) memcpy(frame + 7, payload, payload_len);
    if (encrypt) {
        memset(frame + 7 + payload_len, wire_len - payload_len, wire_len - payload_len);
        if (!cipher.crypt(frame + 7, wire_len, true)) return false;
    }
    frame[frame_len - 1] = crc8_ccitt(frame, frame_len - 1);
    // Even a write without response waits inside NimBLE-Arduino if the
    // value exceeds the ATT payload. Submit the same long write directly.
    if (frame_len + 3 <= pClient->getMTU()) return write->writeValue(frame, frame_len, false);
    auto *data = ble_hs_mbuf_from_flat(frame, frame_len);
    if (!data) return false;
    const auto done = [](uint16_t, const ble_gatt_error *error, ble_gatt_attr *, void *arg) {
        // NimBLE cancels outstanding writes before reporting the disconnect.
        const auto status = error->status;
        auto &result = static_cast<Oxyii *>(arg)->transfer;
        if (!status || status == BLE_HS_EDONE) result = Complete;
        else result = status == BLE_HS_ENOTCONN ? Disconnected : Failed;
        return 0;
    };
    transfer = InFlight;
    if (ble_gattc_write_long(pClient->getConnHandle(), write->getHandle(), 0, data, done, this)) {
        transfer = Idle;
        return false;
    }
    return true;
}

bool Oxyii::send_command(uint8_t cmd, const uint8_t *payload, size_t payload_len,
                          uint32_t now_ms) {
#if AB_STORAGE_HAS_SDCARD
    if (history) history->expect(cmd, sequence);
#endif
    if (!write_frame(cmd, payload, payload_len)) return false;

    ++sequence;
    pending_cmd = cmd;
    pending_ms = reply_start = now_ms;
    Log::logf(CAT_OXI, LOG_DEBUG, "OxyII TX cmd=%s payload_len=%u\n",
              command_name(cmd), (unsigned)payload_len);
    return true;
}

bool Oxyii::send_auth(uint32_t now_ms, time_t seconds) {
    uint8_t session_key[16] = {};
    for (size_t i = 0; i < 8; i++) session_key[i] = OxyiiSession::Mask[i * 2];
    session_key[8] = '0';
    session_key[9] = '0';
    session_key[10] = '0';
    session_key[11] = '0';

    uint32_t timestamp = (uint32_t)seconds;
    // The device expects bit shifts 0, 1, 2, and 3 here.
    for (uint8_t i = 0; i < 4; i++) {
        session_key[12 + i] = (timestamp >> i) & 0xFF;
    }

    uint8_t payload[16];
    for (size_t i = 0; i < sizeof(payload); i++) {
        payload[i] = session_key[i] ^ OxyiiSession::Mask[i];
    }
    return send_command(OXYII_CMD_AUTH, payload, sizeof(payload), now_ms);
}

bool Oxyii::sync_datetime(uint32_t now_ms) {
    if (!WiFiSetup::time_synced()) return false;

    time_t now = time(nullptr);
    if (!WiFiSetup::plausible_epoch(now)) return false;

    struct tm t;
    localtime_r(&now, &t);

    uint8_t payload[8] = {};
    uint16_t year = t.tm_year + 1900;
    payload[0] = year & 0xFF;
    payload[1] = (year >> 8) & 0xFF;
    payload[2] = t.tm_mon + 1;
    payload[3] = t.tm_mday;
    payload[4] = t.tm_hour;
    payload[5] = t.tm_min;
    payload[6] = t.tm_sec;
    return send_command(OXYII_CMD_SET_TIME, payload, sizeof(payload), now_ms);
}

bool Oxyii::receive_reply() {
#if AB_STORAGE_HAS_SDCARD
    size_t length;
    if (auto *frame = history->take_frame(length)) {
        process_frame(frame, length);
        if (failed) return false;
        if (pending_cmd != OXYII_NO_PENDING_CMD)
            history->expect(pending_cmd, uint8_t(sequence - 1));
    }
#endif
    return true;
}

bool Oxyii::poll(uint32_t now_ms) {
    if (failed || !pClient->isConnected()) return false;

    const auto progress = transfer.load();
    if (progress == InFlight) return true;
    if (progress == Disconnected) return false;
    if (progress == Failed) {
        log_problem(pending_cmd, "long write failed");
        return false;
    }
    if (progress == Complete) {
        transfer = Idle;
        reply_start = now_ms;
    }

    uint32_t timeout = pending_cmd == OXYII_CMD_AUTH ? 1000 : OXYII_RESPONSE_TIMEOUT_MS;
#if AB_STORAGE_HAS_SDCARD
    if (history) {
        if (O2Ring::Oxyii::file_command(pending_cmd)) timeout = OXYII_FILE_TIMEOUT_MS;
    }
#endif
    if (pending_cmd != OXYII_NO_PENDING_CMD &&
        now_ms - reply_start >= timeout) {
        if (pending_cmd != OXYII_CMD_AUTH) log_problem(pending_cmd, "response timeout");
#if AB_STORAGE_HAS_SDCARD
        if (history && O2Ring::Oxyii::file_command(pending_cmd) &&
            pending_cmd != O2Ring::Oxyii::Identity) {
            return false;
        }
#endif
        reset_rx();
        clear_pending();
    }
    if (pending_cmd != OXYII_NO_PENDING_CMD) return true;

    if (need_auth) {
        const time_t seconds = time(nullptr);
        if (!WiFiSetup::plausible_epoch(seconds)) {
            if (!waiting_clock)
                Log::logf(CAT_OXI, LOG_INFO, "OxyII auth waiting for clock\n");
            waiting_clock = true;
            return true;
        }
        if (send_auth(now_ms, seconds)) {
            need_auth = false;
            need_setup = true;
            Log::logf(CAT_OXI, LOG_DEBUG, "OxyII auth sent, starting setup\n");
        } else {
            log_problem(OXYII_CMD_AUTH, "write failed");
        }
        return true;
    }

    if (need_setup) {
        uint8_t payload = 0;
        if (send_command(OXYII_CMD_SETUP, &payload, sizeof(payload), now_ms)) {
            need_setup = false;
        } else {
            log_problem(OXYII_CMD_SETUP, "write failed");
        }
        return true;
    }

#if AB_STORAGE_HAS_SDCARD
    if (history) {
        // History obtains the pre-set RTC and commits the file list before C0.
        need_time_sync = false;
        if (!live_poll.due(now_ms)) {
            O2Ring::Oxyii::Request r;
            if (!history->next(now_ms, r)) {
                Log::logf(CAT_OXI, LOG_WARN, "O2Ring-S recording not saved\n");
                return false;
            } else if (r.cmd == O2Ring::Oxyii::SetTime) {
                if (!sync_datetime(now_ms)) log_problem(r.cmd, "write failed");
            } else if (r.cmd && !send_command(r.cmd, r.payload, r.length, now_ms)) {
                log_problem(r.cmd, "write failed");
                return false;
            }
            return true;
        }
    }
#endif
    if (need_time_sync) {
        if (!WiFiSetup::time_synced()) {
            Log::logf(CAT_OXI, LOG_DEBUG, "Skipping OxyII datetime - NTP not synced\n");
        } else if (!sync_datetime(now_ms)) {
            log_problem(OXYII_CMD_SET_TIME, "write failed");
        }
        need_time_sync = false;
        return true;
    }

    if (!live_poll.take(now_ms)) return true;
    if (!send_command(OXYII_CMD_LIVE_SAMPLES, nullptr, 0, now_ms)) {
        log_problem(OXYII_CMD_LIVE_SAMPLES, "write failed");
    }
    return true;
}

static OxiCapabilities plx_channels(NimBLERemoteService *service) {
    using M = OxiMeasurement;
    auto *features = service->getCharacteristic(PLX_FEATURES_UUID);
    if (features && features->canRead()) {
        const auto value = features->readValue();
        // PLXS 3.3.1.1: bit 6 of the little-endian Supported Features field.
        if (value.size() >= 2) return (value.data()[0] & 0x40) ? M::Vitals | M::Pi : M::Vitals;
    }
    return {M::Vitals, M::All & ~M::Pi};
}

// Set date/time on Nonin devices so stored records have correct timestamps.
static void set_nonin_datetime(NimBLEClient *cl) {
    if (!WiFiSetup::time_synced()) {
        Log::logf(CAT_OXI, LOG_DEBUG, "Skipping Nonin datetime - NTP not synced\n");
        return;
    }

    NimBLERemoteService *svc = cl->getService(NONIN_OXI_SERVICE_UUID);
    if (!svc) return;

    NimBLERemoteCharacteristic *cp = svc->getCharacteristic(NONIN_CONTROL_POINT_UUID);
    if (!cp || !cp->canWrite()) {
        Log::logf(CAT_OXI, LOG_DEBUG, "Nonin control point not writable\n");
        return;
    }

    struct tm timeinfo;
    time_t now = time(nullptr);
    localtime_r(&now, &timeinfo);

    char ts[13];
    strftime(ts, sizeof(ts), "%y%m%d%H%M%S", &timeinfo);

    uint8_t cmd[] = {0x60, 0x4E, 0x4D, 0x49, 0x12, 0x44, 0x54, 0x4D, 0x3D,
                     0,0,0,0,0,0,0,0,0,0,0,0, 0x0D, 0x0A};
    memcpy(cmd + 9, ts, 12);

    if (cp->writeValue(cmd, sizeof(cmd), true)) {
        Log::logf(CAT_OXI, LOG_INFO, "Nonin datetime set: %s\n", ts);
    } else {
        Log::logf(CAT_OXI, LOG_WARN, "Nonin datetime write failed\n");
    }
}

Subscription::Subscription() = default;
Subscription::~Subscription() = default;

void Subscription::detach() {
    // A failed CCCD write may still leave a callback on a characteristic.
    // Detach under the same lock as delivery and destroy outside the lock.
    portENTER_CRITICAL(&rx_mux);
    channel = nullptr;
    portEXIT_CRITICAL(&rx_mux);
#if AB_STORAGE_HAS_SDCARD
    if (sensor && sensor->history) sensor->history->cancel_storage();
#endif
}

bool Subscription::busy() const {
#if AB_STORAGE_HAS_SDCARD
    if (sensor && sensor->history && sensor->history->storing()) return true;
#endif
    return sensor && sensor->write_state() == Sensor::InFlight;
}

bool Subscription::write_failed() const {
    return sensor && sensor->write_state() == Sensor::Failed;
}

void Subscription::reset() {
    detach();
    arrivals.clear();
    failed = false;
    sensor.reset();
}

void Subscription::notify(NimBLERemoteCharacteristic *input, const uint8_t *data, size_t size) {
    portENTER_CRITICAL(&rx_mux);
    if (channel && channel == input) {
        const auto time = millis();
        const bool first = !arrivals.waiting;
        if (first) arrivals.mark(time);
        sensor->receive(data, size, time);
        if (first && !sensor->used) arrivals.clear();
    }
    portEXIT_CRITICAL(&rx_mux);
}

bool Subscription::listen(NimBLERemoteCharacteristic *input, Sensor *decoder, Recording protocol) {
    sensor.reset(decoder);
#if AB_STORAGE_HAS_SDCARD
    if (sensor && protocol != Recording::None) {
        sensor->history.reset(new (std::nothrow)
            O2Ring::History(sensor->address, protocol == Recording::Oxyii));
        if (!sensor->history) {
            reset();
            return false;
        }
    }
#endif
    if (!sensor || !sensor->allocate_input()) {
        reset();
        return false;
    }
    portENTER_CRITICAL(&rx_mux);
    channel = input;
    portEXIT_CRITICAL(&rx_mux);

    auto notification = [this](NimBLERemoteCharacteristic *from, uint8_t *data, size_t n, bool) {
        notify(from, data, n);
    };
    if (!input->subscribe(input->canNotify(), notification) || !sensor->start()) {
        reset();
        return false;
    }
    return true;
}

OxiCapabilities Subscription::subscribe(NimBLEClient *client, const char *name) {
    reset();
    set_nonin_datetime(client);
    const auto channels = select_service(client, name);
    if (channels) sensor->samples.start(millis());
    return channels;
}

OxiCapabilities Subscription::select_service(NimBLEClient *client, const char *name) {
    using M = OxiMeasurement;
    if (auto *service = client->getService(PLX_SERVICE_UUID)) {
        const auto channels = plx_channels(service);
        auto *input = service->getCharacteristic(PLX_CONTINUOUS_UUID);
        if (input && input->canNotify() &&
            listen(input, new (std::nothrow) Standard(client, Standard::Continuous)))
            return channels;

        input = service->getCharacteristic(PLX_SPOT_UUID);
        if (input && (input->canNotify() || input->canIndicate()) &&
            listen(input, new (std::nothrow) Standard(client, Standard::Spot)))
            return channels;
    }
    if (auto *service = client->getService(NONIN_OXI_SERVICE_UUID)) {
        auto *input = service->getCharacteristic(NONIN_CONTINUOUS_UUID);
        if (input && input->canNotify() &&
            listen(input, new (std::nothrow) Standard(client, Standard::Nonin)))
            return M::Vitals | M::Pi;
    }

    // Some O2Ring-S expose Viatom too, but supply live samples over OxyII.
    if (auto *service = client->getService(OXYII_SERVICE_UUID)) {
        auto *input = service->getCharacteristic(OXYII_NOTIFY_UUID);
        auto *output = service->getCharacteristic(OXYII_WRITE_UUID);
        if (input && input->canNotify() && output) {
            const auto protocol = O2Ring::oxyii_model(name) ? Recording::Oxyii : Recording::None;
            if (listen(input, new (std::nothrow) Oxyii(client, output), protocol)) return M::All;
            Log::logf(CAT_OXI, LOG_DEBUG, "OxyII notification subscribe failed\n");
        }
    }
    if (auto *service = client->getService(VIATOM_SERVICE_UUID)) {
        auto *input = service->getCharacteristic(VIATOM_READ_UUID);
        if (input && input->canNotify()) {
            auto *output = service->getCharacteristic(VIATOM_WRITE_UUID);
            const auto protocol = output && O2Ring::model(name) ? Recording::Viatom : Recording::None;
            if (listen(input, new (std::nothrow) Viatom(client, output), protocol)) return M::All;
        }
    }

    if (Pc60fw::model(name)) {
        auto *service = client->getService(PC60FW_SERVICE_UUID);
        auto *input = service ? service->getCharacteristic(PC60FW_NOTIFY_UUID) : nullptr;
        if (input && input->canNotify() && listen(input, new (std::nothrow) Pc60(client)))
            return M::Vitals | M::Pi;
    }
    if (auto *service = client->getService(WS20A_WRITE_SERVICE_UUID)) {
        auto *notify_service = client->getService(WS20A_NOTIFY_SERVICE_UUID);
        auto *input = notify_service ? notify_service->getCharacteristic(WS20A_NOTIFY_UUID) : nullptr;
        if (!input) input = service->getCharacteristic(WS20A_NOTIFY_UUID);
        auto *output = service->getCharacteristic(WS20A_WRITE_UUID);
        if (input && (input->canNotify() || input->canIndicate()) &&
            output && (output->canWrite() || output->canWriteNoResponse()) &&
            listen(input, new (std::nothrow) Ws20a(client, output))) return M::Vitals | M::Pi;
    }
    if (auto *service = client->getService(HR_SERVICE_UUID)) {
        auto *input = service->getCharacteristic(HR_MEASUREMENT_UUID);
        if (input && input->canNotify() &&
            listen(input, new (std::nothrow) Standard(client, Standard::HeartRate))) return M::Pulse;
    }
    return {};
}

bool Subscription::probing() const {
    return sensor && sensor->probing;
}

void Subscription::downloads(bool enabled) {
#if AB_STORAGE_HAS_SDCARD
    if (sensor && sensor->history) sensor->history->downloads(enabled);
#endif
}

bool Subscription::advance() {
    return sensor && !failed && (arrivals.waiting || sensor->poll(millis()));
}

bool Subscription::poll(bool enabled) {
    downloads(enabled);
    auto *self = this;
    drain(&self, 1);
    return advance();
}

Power Subscription::take_power() {
    return sensor ? std::exchange(sensor->power, Power::Unknown) : Power::Unknown;
}

OxiBlePolicy::Disconnect Subscription::check(uint32_t now, Power &power) {
    using OxiBlePolicy::Disconnect;
    power = Power::Unknown;
    if (!sensor) return Disconnect::None;
    auto problem = sensor->samples.check(now);
#if AB_STORAGE_HAS_SDCARD
    if (sensor->history && sensor->history->keep_connected(now)) {
        if (problem == Disconnect::Invalid) problem = Disconnect::None;
        // A later battery reading can still supersede this indication.
        if (sensor->power == Power::Charging) return problem;
    } else if (sensor->history && sensor->history->off_finger_timeout(now) &&
               problem == Disconnect::None) {
        problem = Disconnect::Invalid;
    }
#endif
    power = take_power();
    return problem;
}

}  // namespace OxiBle

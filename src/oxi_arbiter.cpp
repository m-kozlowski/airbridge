#include "oxi_arbiter.h"
#include "oxi_sources.h"
#include "uart_arbiter.h"
#include "qframe.h"
#include "app_config.h"
#include "debug_log.h"
#include <stdint.h>
#include <memory>

// integer pow10 for exponent magnitudes 0-7
static const int32_t pow10_int[] = {1, 10, 100, 1000, 10000, 100000, 1000000, 10000000};
#define POW10_MAX ((int)(sizeof(pow10_int)/sizeof(pow10_int[0])))  // 8

int16_t parse_sfloat(uint16_t raw) {
    if (raw == 0x07FF || raw == 0x0800 || raw == 0x07FE ||
        raw == 0x0801 || raw == 0x0802) return -1;

    // 12-bit two's-complement mantissa, sign-extended into int32
    int32_t mantissa = raw & 0x0FFF;
    if (mantissa & 0x0800) mantissa |= (int32_t)0xFFFFF000;

    // 4-bit two's-complement exponent, range -8..7
    int8_t exp = (int8_t)((raw >> 12) & 0x0F);
    if (exp & 0x08) exp |= 0xF0;

    int32_t value;
    if (exp == 0) {
        value = mantissa;
    } else if (exp > 0) {
        if (exp >= POW10_MAX) return -1;
        value = mantissa * pow10_int[exp];
    } else {
        int abs_exp = -exp;  // 1..8
        if (abs_exp >= POW10_MAX) return -1;
        value = mantissa / pow10_int[abs_exp];
    }

    if (value < INT16_MIN || value > INT16_MAX) return -1;
    return (int16_t)value;
}

static oxi_reading_t reading = { -1, -1, false, 0 };
// Eight updates cover four 2 s measurements plus interleaved invalidations.
// Faster sources can evict history; consumers must leave unavailable slots empty.
constexpr uint8_t READING_HISTORY_SIZE = 8;
struct HistoryEntry {
    uint32_t received_ms;
    oxi_reading_t reading;
};
static HistoryEntry reading_history[READING_HISTORY_SIZE];
static uint8_t history_count = 0, history_next = 0;
static bool feeding = false;
static oxi_source_t src_active = OXI_SRC_NONE;
static uint32_t oxygen_time = 0, pulse_time = 0, pi_time = 0;
static oxi_source_t source_owner = OXI_SRC_NONE;
static char source_id[32] = "";
static char source_name[32] = "";
static portMUX_TYPE reading_mux = portMUX_INITIALIZER_UNLOCKED;

constexpr uint32_t PI_FRESH_MS = 1200;
#define SOURCE_TIMEOUT_MS 10000

struct LiveInput {
    OxiArbiter::Input info;
    uint32_t last_seen = 0;
    std::unique_ptr<LiveInput> next;
};
static std::unique_ptr<LiveInput> udp_inputs;

// Only the UDP task inserts senders. Release the reader lock for allocation.
static void announce_udp(const char *sender, OxiCapabilities channels) {
    const bool legacy = !OxiUdp::is_source(sender);
    const char *id = legacy ? OxiUdp::Legacy : sender;
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    size_t named = 0;
    LiveInput *slot = nullptr, *oldest = nullptr;
    for (auto *p = udp_inputs.get(); p; p = p->next.get()) {
        if (!strcmp(p->info.id, id)) {
            slot = p;
            break;
        }
        if (!strcmp(p->info.id, OxiUdp::Legacy)) continue;
        ++named;
        if (strcmp(p->info.id, source_id) &&
            (!oldest || now - p->last_seen > now - oldest->last_seen)) oldest = p;
    }
    if (!slot && !legacy && named >= OxiSources::Limit) {
        if (!oldest || now - oldest->last_seen <= SOURCE_TIMEOUT_MS) {
            portEXIT_CRITICAL(&reading_mux);
            return;
        }
        slot = oldest;
    }
    if (!slot) {
        portEXIT_CRITICAL(&reading_mux);
        std::unique_ptr<LiveInput> entry(new (std::nothrow) LiveInput);
        if (!entry) return;
        portENTER_CRITICAL(&reading_mux);
        entry->next = std::move(udp_inputs);
        udp_inputs = std::move(entry);
        slot = udp_inputs.get();
    }
    strlcpy(slot->info.id, id, sizeof(slot->info.id));
    slot->info.channels = channels;
    slot->last_seen = now;
    portEXIT_CRITICAL(&reading_mux);
}

size_t OxiArbiter::inputs(Input *out, size_t capacity) {
    size_t count = 0;
    portENTER_CRITICAL(&reading_mux);
    for (auto *p = udp_inputs.get(); p && count < capacity; p = p->next.get())
        out[count++] = p->info;
    portEXIT_CRITICAL(&reading_mux);
    return count;
}

static uint8_t oxh_seq = 0;
static uint8_t oxh_toggle = 0;
static bool last_valid = false;
static uint32_t last_inject = 0;

static const char *src_name(oxi_source_t s) {
    switch (s) {
        case OXI_SRC_BLE: return "BLE";
        case OXI_SRC_UDP: return "UDP";
        default: return "NONE";
    }
}

static bool inject_lframe() {
    system_state_t st = Arbiter::get_state();
    if (st == SYS_TRANSPARENT || st == SYS_OTA_AIRSENSE || st == SYS_OTA_ESP) return false;
    if (Arbiter::oximetry_deferred()) return false;

    auto &cfg = Config::get();
    if (cfg.oxi_feed_therapy_only && st != SYS_THERAPY) return false;
    oxi_reading_t current;
    oxi_source_t current_source;
    OxiArbiter::snapshot(current, &current_source);
    if (!cfg.oxi_lframe_continuous && !current.valid) return false;

    if (current.valid != last_valid) {
        if (current.valid)
            Log::logf(CAT_OXI, LOG_DEBUG, "Valid readings from %s: SpO2=%d%% HR=%d bpm\n",
                      src_name(current_source), current.spo2, current.pulse_bpm);
        else
            Log::logf(CAT_OXI, LOG_DEBUG, "Readings invalid\n");
        last_valid = current.valid;
    }

    uint8_t toggle = oxh_toggle ? 0x02 : 0x00;

    uint8_t oxs, sas;
    uint16_t hrr;
    uint8_t sar;

    if (current.valid) {
        oxs = 0x81 | toggle;
        sas = 0x80 | toggle;
        hrr = (uint16_t)current.pulse_bpm;
        sar = (uint8_t)current.spo2;
    } else {
        oxs = 0x99 | toggle;
        sas = 0x98 | toggle;
        hrr = 0x1FF;
        sar = 0x7F;
    }

    char payload[17];
    snprintf(payload, sizeof(payload), "OXH%02X%02X%03X%02X%02X10",
             oxh_seq, oxs, hrr, sas, sar);
    uint8_t frame_buf[32];
    int frame_len = qframe_build('L', (const uint8_t *)payload, 16,
                                 frame_buf, sizeof(frame_buf));
    if (frame_len < 0) return false;

    if (!Arbiter::send_frame(frame_buf, (uint16_t)frame_len, CMD_SRC_OXI, CMD_PRIO_LOW))
        return false;

    Log::logf(CAT_OXI, LOG_DEBUG, "L-frame queued seq=%02X %s SpO2=%d HR=%d t=%lu\n",
              oxh_seq, current.valid ? "valid" : "no-finger",
              current.spo2, current.pulse_bpm, millis());
    oxh_seq++;
    oxh_toggle ^= 1;
    return true;
}

void OxiArbiter::init() {
    udp_inputs.reset();
    reading = { -1, -1, false, 0 };
    history_count = history_next = 0;
    feeding = false;
    src_active = OXI_SRC_NONE;
    oxygen_time = pulse_time = pi_time = 0;
    source_owner = OXI_SRC_NONE;
    source_id[0] = '\0';
    source_name[0] = '\0';
    oxh_seq = 0;
    oxh_toggle = 0;
    last_valid = false;
    last_inject = 0;
}

static void publish_source(oxi_source_t source, const char *id, const char *name) {
    source_owner = source;
    strlcpy(source_id, id ? id : "", sizeof(source_id));
    strlcpy(source_name, name ? name : "", sizeof(source_name));
}

static void remember(uint32_t now) {
    reading_history[history_next] = {now, reading};
    history_next = (history_next + 1) % READING_HISTORY_SIZE;
    if (history_count < READING_HISTORY_SIZE) history_count++;
}

void OxiArbiter::feed(oxi_source_t src, const OxiMeasurement &sample, const char *udp_id,
                      OxiCapabilities channels) {
    using M = OxiMeasurement;
    if (src == OXI_SRC_NONE || (src == OXI_SRC_UDP && (!udp_id || !*udp_id))) return;
    if (src == OXI_SRC_UDP && channels) announce_udp(udp_id, channels);
    if (!(sample.updated & (M::Vitals | M::Pi))) return;

    bool source_claimed = false;
    bool feed_started = false;
    const bool auto_start = Config::get().oxi_auto_start;
    portENTER_CRITICAL(&reading_mux);
    if (src_active != OXI_SRC_NONE &&
        (src_active != src || (src == OXI_SRC_UDP && strcmp(source_id, udp_id)))) {
        portEXIT_CRITICAL(&reading_mux);
        return;
    }

    const uint32_t now = millis();
    if (src_active == OXI_SRC_NONE) {
        if (!sample.pair()) {
            // A connected BLE sensor can measure PI while acquiring the pair.
            if (src == OXI_SRC_BLE && (sample.updated & M::Pi)) {
                reading.pi_percent = sample.pi;
                pi_time = now;
            }
            portEXIT_CRITICAL(&reading_mux);
            return;
        }
        if (src == OXI_SRC_UDP) publish_source(src, udp_id, "");
        src_active = src;
        source_claimed = true;
        if (auto_start && !feeding) {
            feeding = true;
            feed_started = true;
        }
    }

    if (source_claimed || (sample.updated & M::Pi)) {
        reading.pi_percent = sample.pi;
        pi_time = now;
    }
    if (sample.updated & M::Oxygen) {
        reading.spo2 = sample.oxygen;
        oxygen_time = now;
    }
    if (sample.updated & M::Pulse) {
        reading.pulse_bpm = sample.pulse;
        pulse_time = now;
    }
    if (sample.updated & M::Vitals) {
        // The older channel limits the pair's age. A newer partial update
        // must never appear in an earlier SAD slot.
        reading.timestamp_ms = (now - oxygen_time > now - pulse_time) ? oxygen_time : pulse_time;
        reading.valid = reading.spo2 >= 0 && reading.pulse_bpm >= 0;
        remember(now);
    }
    portEXIT_CRITICAL(&reading_mux);

    if (source_claimed) {
        Log::logf(CAT_OXI, LOG_INFO, "Source active: %s%s\n", src_name(src),
                  feed_started ? "; feeding started" : "");
        Arbiter::lcd_message("Oximeter Connected", 15000);
    }
}

void OxiArbiter::start_feed() {
    portENTER_CRITICAL(&reading_mux);
    bool changed = !feeding;
    feeding = true;
    portEXIT_CRITICAL(&reading_mux);
    if (changed) Log::logf(CAT_OXI, LOG_INFO, "Feeding started\n");
}

void OxiArbiter::stop_feed(oxi_source_t source) {
    portENTER_CRITICAL(&reading_mux);
    if (source != OXI_SRC_NONE && source != src_active) {
        portEXIT_CRITICAL(&reading_mux);
        return;
    }
    bool changed = feeding;
    feeding = false;
    portEXIT_CRITICAL(&reading_mux);
    if (changed) Log::logf(CAT_OXI, LOG_INFO, "Feeding stopped\n");
}

bool OxiArbiter::is_feeding() {
    portENTER_CRITICAL(&reading_mux);
    bool active = feeding;
    portEXIT_CRITICAL(&reading_mux);
    return active;
}

void OxiArbiter::snapshot(oxi_reading_t &out, oxi_source_t *source) {
    portENTER_CRITICAL(&reading_mux);
    out = reading;
    if (source) *source = src_active;
    portEXIT_CRITICAL(&reading_mux);
}

bool OxiArbiter::snapshot_at(uint32_t time_ms, oxi_reading_t &out) {
    bool found = false;
    portENTER_CRITICAL(&reading_mux);
    for (uint8_t i = 0; i < history_count; i++) {
        const auto &sample = reading_history[
            (history_next + READING_HISTORY_SIZE - 1 - i) % READING_HISTORY_SIZE];
        if (int32_t(time_ms - sample.received_ms) < 0) continue;
        out = sample.reading;
        found = true;
        break;
    }
    portEXIT_CRITICAL(&reading_mux);
    return found;
}

oxi_source_t OxiArbiter::active_source() {
    oxi_source_t source;
    portENTER_CRITICAL(&reading_mux);
    source = src_active;
    portEXIT_CRITICAL(&reading_mux);
    return source;
}

void OxiArbiter::set_source(oxi_source_t source, const char *id, const char *name) {
    portENTER_CRITICAL(&reading_mux);
    if (source == OXI_SRC_NONE || (src_active != OXI_SRC_NONE && src_active != source)) {
        portEXIT_CRITICAL(&reading_mux);
        return;
    }
    publish_source(source, id, name);
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::release_source(oxi_source_t source) {
    if (source == OXI_SRC_NONE) return;
    bool feed_stopped = false;
    portENTER_CRITICAL(&reading_mux);
    if (source_owner == source) {
        source_owner = OXI_SRC_NONE;
        source_id[0] = source_name[0] = '\0';
    }
    if (src_active == OXI_SRC_NONE && source == OXI_SRC_BLE) reading.pi_percent = -1;
    if (src_active == source) {
        src_active = OXI_SRC_NONE;
        reading = {-1, -1, false, millis()};
        // Preserve earlier EDF samples, but never hold one past disconnect.
        remember(reading.timestamp_ms);
        feed_stopped = feeding;
        feeding = false;
    }
    portEXIT_CRITICAL(&reading_mux);
    if (feed_stopped) Log::logf(CAT_OXI, LOG_INFO, "Feeding stopped\n");
}

void OxiArbiter::get_source(char *id, size_t id_size, char *name, size_t name_size) {
    portENTER_CRITICAL(&reading_mux);
    if (id && id_size) strlcpy(id, source_id, id_size);
    if (name && name_size) strlcpy(name, source_name, name_size);
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::poll() {
    // release source after timeout
    oxi_source_t timed_out_source = OXI_SRC_NONE;
    bool feed_stopped = false;
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    if (now - pi_time >= PI_FRESH_MS) reading.pi_percent = -1;
    if (src_active != OXI_SRC_NONE && now - reading.timestamp_ms > SOURCE_TIMEOUT_MS) {
        timed_out_source = src_active;
        src_active = OXI_SRC_NONE;
        reading = {-1, -1, false, now};
        source_owner = OXI_SRC_NONE;
        source_id[0] = '\0';
        source_name[0] = '\0';
        feed_stopped = feeding;
        feeding = false;
    }
    portEXIT_CRITICAL(&reading_mux);
    if (timed_out_source != OXI_SRC_NONE) {
        Log::logf(CAT_OXI, LOG_WARN, "Source %s timed out%s\n",
                  src_name(timed_out_source), feed_stopped ? "; feeding stopped" : "");
    }

    // inject at configured interval
    auto &cfg = Config::get();
    if (is_feeding() && active_source() != OXI_SRC_NONE &&
        millis() - last_inject >= cfg.oxi_interval_ms) {
        if (inject_lframe()) last_inject = millis();
    }
}

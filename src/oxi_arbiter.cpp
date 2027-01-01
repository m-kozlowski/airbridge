#include "oxi_arbiter.h"
#include "oxi_sources.h"
#include "oxi_priorities.h"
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
static bool feeding = false, manual_stop = false, connection_notice = false;
static OxiPriorities priorities;
static uint32_t last_activity, motion_time;
static char legacy_ip[16]{};
static oxi_source_t src_active = OXI_SRC_NONE;
static uint32_t oxygen_time = 0, pulse_time = 0, pi_time = 0;
static oxi_source_t source_owner = OXI_SRC_NONE;
static char source_id[32] = "";
static char source_name[32] = "";
static portMUX_TYPE reading_mux = portMUX_INITIALIZER_UNLOCKED;

constexpr uint32_t PI_FRESH_MS = 1200;
#define SOURCE_TIMEOUT_MS 10000

using M = OxiMeasurement;
struct LiveInput {
    OxiArbiter::Input info;
    oxi_source_t transport = OXI_SRC_UDP;
    const OxiPriorities::Rule *rule = nullptr;
    uint32_t updated_ms[M::Count]{};
    uint32_t last_seen = 0;
    std::unique_ptr<LiveInput> next;

    void observe(const OxiMeasurement &sample, OxiCapabilities channels, uint32_t now) {
        last_seen = now;
        if (channels) info.channels = channels;
        auto &value = info.sample;
        const auto withdrawn = info.channels.known & ~info.channels.supported;
        for (unsigned i = 0; i < M::Count; ++i) {
            const unsigned bit = 1u << i;
            if (withdrawn & bit) value.clear(i);
            else if (sample.updated & bit) {
                value.copy(i, sample);
                updated_ms[i] = now;
            }
        }
    }

    bool fresh(unsigned i, uint32_t now) const {
        if (!(info.sample.updated & (1u << i))) return false;
        const auto age = now - updated_ms[i];
        return i == M::PiIndex ? age < PI_FRESH_MS : age <= OxiArbiter::FreshMs;
    }

    void expire(OxiMeasurement &sample, uint32_t now) const {
        for (unsigned i = 0; i < M::Count; ++i)
            if ((sample.updated & (1u << i)) && !fresh(i, now)) sample.clear(i);
    }
};
static std::unique_ptr<LiveInput> udp_inputs, ble_inputs;

template<class Visit>
static void each_input(Visit visit) {
    for (auto *head : {ble_inputs.get(), udp_inputs.get()})
        for (auto *p = head; p; p = p->next.get()) visit(*p);
}

// Only the UDP task inserts senders. Release the reader lock for allocation.
static LiveInput *udp_input_locked(const char *sender) {
    const bool legacy = !OxiUdp::is_source(sender);
    const char *id = legacy ? OxiUdp::Legacy : sender;
    const uint32_t now = millis();
    size_t named = 0;
    LiveInput *oldest = nullptr;
    for (auto *p = udp_inputs.get(); p; p = p->next.get()) {
        if (!strcmp(p->info.id, id)) return p;
        if (!strcmp(p->info.id, OxiUdp::Legacy)) continue;
        ++named;
        if (!p->rule && strcmp(p->info.id, source_id) &&
            (!oldest || now - p->last_seen > now - oldest->last_seen)) oldest = p;
    }
    if (!legacy && named >= OxiSources::Limit) {
        if (!oldest || (now - oldest->last_seen <= SOURCE_TIMEOUT_MS && !priorities.find(id))) return nullptr;
        oldest->info = {};
        oldest->rule = priorities.find(id);
        strlcpy(oldest->info.id, id, sizeof(oldest->info.id));
        return oldest;
    }
    portEXIT_CRITICAL(&reading_mux);
    std::unique_ptr<LiveInput> entry(new (std::nothrow) LiveInput);
    portENTER_CRITICAL(&reading_mux);
    if (!entry) return nullptr;
    strlcpy(entry->info.id, id, sizeof(entry->info.id));
    entry->rule = priorities.find(id);
    entry->next = std::move(udp_inputs);
    udp_inputs = std::move(entry);
    return udp_inputs.get();
}

size_t OxiArbiter::inputs(Input *out, size_t capacity) {
    size_t count = 0;
    portENTER_CRITICAL(&reading_mux);
    const auto now = millis();
    each_input([&](const LiveInput &input) {
        if (count == capacity) return;
        auto &item = out[count++];
        item = input.info;
        input.expire(item.sample, now);
    });
    portEXIT_CRITICAL(&reading_mux);
    return count;
}

struct Selection {
    const LiveInput *channel[M::Count]{};

    oxi_source_t source() const {
        const auto *oxygen = channel[M::OxygenIndex];
        const auto *pulse = channel[M::PulseIndex];
        if (!oxygen || !pulse) return OXI_SRC_NONE;
        if (oxygen != pulse) return OXI_SRC_MIXED;
        return oxygen->transport;
    }

    oxi_reading_t result(uint32_t now) const {
        oxi_reading_t out = {-1, -1, false, 0};
        const auto *oxygen = channel[M::OxygenIndex];
        const auto *pulse = channel[M::PulseIndex];
        if (oxygen && pulse) {
            out.spo2 = oxygen->info.sample.oxygen;
            out.pulse_bpm = pulse->info.sample.pulse;
            out.valid = true;
            const auto o = oxygen->updated_ms[M::OxygenIndex];
            const auto p = pulse->updated_ms[M::PulseIndex];
            out.timestamp_ms = now - o > now - p ? o : p;
        }
        if (const auto *pi = channel[M::PiIndex]) out.pi_percent = pi->info.sample.pi;
        if (const auto *motion = channel[M::MotionIndex]) out.motion = motion->info.sample.motion;
        return out;
    }
};

static Selection choose(uint32_t now) {
    Selection selected;
    each_input([&](const LiveInput &input) {
        if (!input.rule) return;
        for (unsigned i = 0; i < M::Count; ++i) {
            const auto rank = input.rule->rank[i];
            auto &winner = selected.channel[i];
            if (rank && (!winner || rank < winner->rule->rank[i]) && input.fresh(i, now))
                winner = &input;
        }
    });
    return selected;
}

static oxi_reading_t pair_at(uint32_t now) {
    return priorities.custom ? choose(now).result(now) : reading;
}

#if AB_STORAGE_HAS_SDCARD
// While the recorder acquires the Air10 clock we keep recent changes.
// Once it supplies the segment origin the same ring holds one pair per
// elapsed SAD second, regardless of how many notifications arrived.
struct HistoryEntry {
    uint32_t received_ms, oldest_ms;
    int16_t pulse;
    int8_t oxygen;
    bool valid;
};
static HistoryEntry reading_history[8];
static constexpr uint8_t HistorySize = sizeof(reading_history) / sizeof(*reading_history);
static uint8_t history_count, history_next;
static struct {
    uint32_t next_ms, next_slot;
    int32_t delay;
    uint8_t captured;
    bool active;
} sad_grid;

static void remember(uint32_t time, const oxi_reading_t &value) {
    reading_history[history_next] = {time, value.timestamp_ms, value.pulse_bpm, value.spo2, value.valid};
    history_next = (history_next + 1) % HistorySize;
    if (history_count < HistorySize) ++history_count;
}

static const HistoryEntry &prior(unsigned back) {
    return reading_history[(history_next + HistorySize - back) % HistorySize];
}

// Close only strictly earlier boundaries. All arrivals timestamped exactly
// at the next boundary are eligible until the recorder takes its sample.
static void capture_sad(uint32_t now) {
    if (!sad_grid.active || int32_t(now - sad_grid.next_ms) <= 0) return;
    uint32_t due = 1 + (now - sad_grid.next_ms - 1) / 1000;
    if (due > OxiArbiter::SadWindow) {
        const auto skip = due - OxiArbiter::SadWindow;
        sad_grid.next_ms += skip * 1000;
        sad_grid.next_slot += skip;
        sad_grid.captured = 0;
        due = OxiArbiter::SadWindow;
    }
    while (due--) {
        remember(sad_grid.next_ms, pair_at(sad_grid.next_ms));
        if (sad_grid.captured < HistorySize) ++sad_grid.captured;
        ++sad_grid.next_slot;
        sad_grid.next_ms += 1000;
    }
}

static void pair_changed(uint32_t now) {
    if (!sad_grid.active) remember(now, reading);
}

void OxiArbiter::start_sad(uint32_t origin) {
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    const auto slot = int32_t(now - origin) > 0 ? (now - origin + 999) / 1000 : 0;
    sad_grid = {origin + slot * 1000, slot, 0, 0, true};
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::adjust_sad(int32_t delay_ms) {
    portENTER_CRITICAL(&reading_mux);
    if (sad_grid.active && delay_ms != sad_grid.delay) {
        capture_sad(millis());
        sad_grid.next_ms += delay_ms - sad_grid.delay;
        sad_grid.delay = delay_ms;
    }
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::stop_sad() {
    portENTER_CRITICAL(&reading_mux);
    sad_grid = {};
    portEXIT_CRITICAL(&reading_mux);
}

namespace OxiArbiter {
static bool snapshot_at(uint32_t time_ms, oxi_reading_t &out) {
    for (unsigned i = 1; i <= history_count; ++i) {
        const auto &entry = prior(i);
        if (int32_t(time_ms - entry.received_ms) < 0) continue;
        out = {entry.oxygen, entry.pulse, entry.valid, entry.oldest_ms};
        return true;
    }
    return false;
}
}

bool OxiArbiter::sad_sample(uint32_t slot, uint32_t &target_ms, oxi_reading_t &out) {
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    capture_sad(now);
    bool found;
    if (sad_grid.active && slot == sad_grid.next_slot) {
        target_ms = sad_grid.next_ms;
        found = target_ms == now;
        if (found) out = pair_at(now);
    } else {
        const uint32_t back = sad_grid.next_slot - slot;
        if (sad_grid.active && back && back <= sad_grid.captured)
            target_ms = prior(back).received_ms;
        found = snapshot_at(target_ms, out);
    }
    portEXIT_CRITICAL(&reading_mux);
    return found;
}
#else
static void capture_sad(uint32_t) {}
static void pair_changed(uint32_t) {}
#endif

static uint8_t oxh_seq = 0;
static uint8_t oxh_toggle = 0;
static bool last_valid = false;
static uint32_t last_inject = 0;

static const char *src_name(oxi_source_t s) {
    switch (s) {
        case OXI_SRC_BLE: return "BLE";
        case OXI_SRC_UDP: return "UDP";
        case OXI_SRC_MIXED: return "mixed";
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
    ble_inputs.reset();
    reading = { -1, -1, false, 0 };
#if AB_STORAGE_HAS_SDCARD
    history_count = history_next = 0;
    sad_grid = {};
#endif
    manual_stop = feeding = connection_notice = false;
    legacy_ip[0] = 0;
    priorities = {};
    Config::take_oxi_priorities(priorities);
    src_active = OXI_SRC_NONE;
    last_activity = motion_time = oxygen_time = pulse_time = pi_time = 0;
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

static void activate(oxi_source_t source, bool auto_start) {
    if (src_active == OXI_SRC_NONE) {
        connection_notice = true;
        if (auto_start && !manual_stop) feeding = true;
    }
    src_active = source;
}

static void clear_pair(uint32_t now) {
    src_active = OXI_SRC_NONE;
    reading = {-1, -1, false, now};
    connection_notice = false;
    publish_source(OXI_SRC_NONE, "", "");
    pair_changed(now);
}

static void select_custom(uint32_t now, bool auto_start) {
    const auto selected = choose(now);
    const auto next = selected.result(now);
    const bool changed = reading.valid != next.valid || (next.valid &&
        (reading.timestamp_ms != next.timestamp_ms || reading.spo2 != next.spo2 ||
         reading.pulse_bpm != next.pulse_bpm));
    reading = next;
    if (changed) pair_changed(now);

    if (next.valid) {
        if (src_active == OXI_SRC_NONE) last_activity = now;
        activate(selected.source(), auto_start);
    } else if (src_active != OXI_SRC_NONE) {
        // Keep the no-finger path available during a brief dropout.
        src_active = OXI_SRC_MIXED;
    }
}

static void select_auto(oxi_source_t src, const OxiMeasurement &sample, const char *id,
                        uint32_t now, bool auto_start) {
    if (src_active != OXI_SRC_NONE &&
        (src_active != src || (src == OXI_SRC_UDP && strcmp(source_id, id)))) return;

    const bool claim = src_active == OXI_SRC_NONE;
    if (claim) {
        if (!sample.pair()) {
            if (src == OXI_SRC_BLE && (sample.updated & M::Pi)) {
                reading.pi_percent = sample.pi;
                pi_time = now;
            }
            return;
        }
        if (src == OXI_SRC_UDP) publish_source(src, id, "");
        activate(src, auto_start);
    }

    if (claim || (sample.updated & M::Pi)) {
        reading.pi_percent = sample.updated & M::Pi ? sample.pi : -1;
        pi_time = now;
    }
    if (claim || (sample.updated & M::Motion)) {
        reading.motion = sample.updated & M::Motion ? sample.motion : -1;
        motion_time = now;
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
        reading.timestamp_ms = (now - oxygen_time > now - pulse_time) ? oxygen_time : pulse_time;
        reading.valid = reading.spo2 >= 0 && reading.pulse_bpm >= 0;
        pair_changed(now);
    }
}

static bool accept_legacy(const LiveInput &input, const char *ip, const OxiMeasurement &sample, uint32_t now) {
    if (strcmp(input.info.id, OxiUdp::Legacy)) return true;
    if (*legacy_ip && (priorities.custom || src_active != OXI_SRC_NONE) &&
        now - input.last_seen <= SOURCE_TIMEOUT_MS)
        return !strcmp(ip, legacy_ip);
    if (!sample.pair()) return false;
    strlcpy(legacy_ip, ip, sizeof(legacy_ip));
    return true;
}

void OxiArbiter::feed(oxi_source_t src, const OxiMeasurement &sample, const char *udp_id,
                      OxiCapabilities channels) {
    if (src == OXI_SRC_NONE || (src == OXI_SRC_UDP && (!udp_id || !*udp_id))) return;

    const bool auto_start = Config::get().oxi_auto_start;
    portENTER_CRITICAL(&reading_mux);
    auto *input = src == OXI_SRC_UDP ? udp_input_locked(udp_id) : ble_inputs.get();
    const uint32_t now = millis();
    capture_sad(now);
    if (input && (src != OXI_SRC_UDP || accept_legacy(*input, udp_id, sample, now))) {
        input->observe(sample, channels, now);
        if (input->rule && ((input->rule->rank[M::OxygenIndex] && (sample.updated & M::Oxygen)) ||
                            (input->rule->rank[M::PulseIndex] && (sample.updated & M::Pulse))))
            last_activity = now;
    }
    if (priorities.custom) select_custom(now, auto_start);
    else if (sample.updated) select_auto(src, sample, udp_id, now, auto_start);
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::start_feed() {
    portENTER_CRITICAL(&reading_mux);
    bool changed = !feeding;
    manual_stop = false;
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
    if (source == OXI_SRC_NONE) manual_stop = true;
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

bool OxiArbiter::custom() {
    portENTER_CRITICAL(&reading_mux);
    const bool enabled = priorities.custom;
    portEXIT_CRITICAL(&reading_mux);
    return enabled;
}

void OxiArbiter::snapshot(oxi_reading_t &out, oxi_source_t *source) {
    portENTER_CRITICAL(&reading_mux);
    out = pair_at(millis());
    if (source) *source = src_active;
    portEXIT_CRITICAL(&reading_mux);
}

oxi_source_t OxiArbiter::active_source() {
    oxi_source_t source;
    portENTER_CRITICAL(&reading_mux);
    source = src_active;
    portEXIT_CRITICAL(&reading_mux);
    return source;
}

void OxiArbiter::set_source(oxi_source_t source, const char *id, const char *name,
                            OxiCapabilities channels) {
    std::unique_ptr<LiveInput> peer;
    if (source == OXI_SRC_BLE && id) {
        peer.reset(new (std::nothrow) LiveInput);
        if (peer && !OxiId::ble_source(id, peer->info.id)) peer.reset();
        if (peer) peer->info.channels = channels;
    }
    portENTER_CRITICAL(&reading_mux);
    if (peer) {
        capture_sad(millis());
        peer->transport = OXI_SRC_BLE;
        peer->rule = priorities.find(peer->info.id);
        peer.swap(ble_inputs);
    }
    if (priorities.custom || source == OXI_SRC_NONE || (src_active != OXI_SRC_NONE && src_active != source)) {
        portEXIT_CRITICAL(&reading_mux);
        return;
    }
    publish_source(source, id, name);
    portEXIT_CRITICAL(&reading_mux);
}

void OxiArbiter::release_source(oxi_source_t source) {
    if (source == OXI_SRC_NONE) return;
    bool feed_stopped = false;
    const bool auto_start = Config::get().oxi_auto_start;
    std::unique_ptr<LiveInput> retired;
    portENTER_CRITICAL(&reading_mux);
    const auto now = millis();
    capture_sad(now);
    if (source == OXI_SRC_BLE) retired.swap(ble_inputs);
    if (source == OXI_SRC_UDP) {
        legacy_ip[0] = 0;
        retired.swap(udp_inputs);
    }
    if (priorities.custom) {
        select_custom(now, auto_start);
        portEXIT_CRITICAL(&reading_mux);
        return;
    }
    if (source_owner == source) {
        source_owner = OXI_SRC_NONE;
        source_id[0] = source_name[0] = '\0';
    }
    if (src_active == OXI_SRC_NONE && source == OXI_SRC_BLE) reading.pi_percent = -1;
    if (src_active == source) {
        clear_pair(now);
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
    OxiPriorities next;
    const bool changed = Config::take_oxi_priorities(next);
    const auto &cfg = Config::get();
    const bool auto_start = cfg.oxi_auto_start;
    oxi_source_t timed_out_source = OXI_SRC_NONE, connected = OXI_SRC_NONE;
    bool feed_stopped = false, auto_feeding = false;
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    capture_sad(now);
    if (changed) {
        if (next.custom != priorities.custom) clear_pair(now);
        // Keep the old rules alive until all inputs have been rebound.
        std::swap(priorities, next);
    }
    each_input([&](LiveInput &input) {
        if (changed) input.rule = priorities.find(input.info.id);
        input.expire(input.info.sample, now);
    });
    if (priorities.custom) select_custom(now, auto_start);
    else {
        if (now - pi_time >= PI_FRESH_MS) reading.pi_percent = -1;
        if (now - motion_time > FreshMs) reading.motion = -1;
    }
    const auto activity = priorities.custom ? last_activity : reading.timestamp_ms;
    if (src_active != OXI_SRC_NONE && now - activity > SOURCE_TIMEOUT_MS) {
        timed_out_source = src_active;
        clear_pair(now);
        feed_stopped = feeding;
        feeding = false;
    }
    if (connection_notice) {
        connected = src_active;
        auto_feeding = feeding;
        connection_notice = false;
    }
    portEXIT_CRITICAL(&reading_mux);
    if (connected != OXI_SRC_NONE) {
        Log::logf(CAT_OXI, LOG_INFO, "Source active: %s%s\n", src_name(connected),
                  auto_feeding ? "; feeding started" : "");
        Arbiter::lcd_message("Oximeter Connected", 15000);
    }
    if (timed_out_source != OXI_SRC_NONE) {
        Log::logf(CAT_OXI, LOG_WARN, "Source %s timed out%s\n",
                  src_name(timed_out_source), feed_stopped ? "; feeding stopped" : "");
    }

    // inject at configured interval
    if (is_feeding() && active_source() != OXI_SRC_NONE &&
        millis() - last_inject >= cfg.oxi_interval_ms) {
        if (inject_lframe()) last_inject = millis();
    }
}

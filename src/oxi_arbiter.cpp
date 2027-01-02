#include "oxi_arbiter.h"
#include "oxi_priorities.h"
#include "uart_arbiter.h"
#include "qframe.h"
#include "app_config.h"
#include "debug_log.h"
#include "memory_manager.h"
#include <stdint.h>
#include <memory>
#include <strings.h>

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
static OxiSettings runtime;
static uint32_t last_pair_ms, motion_time, inputs_revision;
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
    struct Peer {
        char address[18], name[32];
        const OxiArbiter::Pending *pending;
    };
    OxiArbiter::Sensor info;
    std::unique_ptr<Peer> peer;
    const OxiPriorities::Rule *rule = nullptr;
    uint32_t updated_ms[M::Count]{};
    uint32_t last_seen = 0;
    std::unique_ptr<LiveInput> next;

    const char *address() const {
        if (peer) return peer->address;
        return !strcmp(info.id, OxiUdp::Legacy) ? legacy_ip : info.id;
    }

    const char *name() const { return peer ? peer->name : ""; }

    const char *label() const { return *name() ? name() : info.id; }

    bool connected(uint32_t now) const { return peer || now - last_seen <= SOURCE_TIMEOUT_MS; }

    void observe(const OxiMeasurement &sample, OxiCapabilities channels, uint32_t now) {
        const auto before = info.sample;
        bool changed = !info.online || (channels && channels.packed() != info.channels.packed());
        info.online = true;
        last_seen = now;
        if (channels) info.channels = channels;
        auto &value = info.sample;
        const auto withdrawn = info.channels.unsupported();
        for (unsigned i = 0; i < M::Count; ++i) {
            const unsigned bit = 1u << i;
            if (withdrawn & bit) value.clear(i);
            else if (sample.updated & bit) {
                value.copy(i, sample);
                updated_ms[i] = now;
            }
        }
        if (changed || value.updated != before.updated || value.oxygen != before.oxygen ||
            value.pulse != before.pulse || value.pi != before.pi || value.motion != before.motion)
            ++inputs_revision;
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

// A later datagram cannot close a SAD second ahead of an earlier BLE
// notification. Only allocate the short reorder buffer on actual overlap.
// It stores values, never borrowed sender names or decoder pointers.
struct DeferredUdp {
    static void *operator new(size_t size, const std::nothrow_t &) noexcept {
        return aircannect::Memory::alloc_large(size);
    }
    static void operator delete(void *p) noexcept { aircannect::Memory::free(p); }

    struct Update {
        OxiUdp::Source id;
        M sample;
        OxiCapabilities channels;
        uint32_t time;
    };
    static constexpr size_t Capacity = OxiId::NamedUdp + 1;
    Update entries[Capacity];
    size_t head = 0, count = 0;

    bool contains(const char *id) const {
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(entries[(head + i) % Capacity].id, id)) return true;
        return false;
    }

    const Update &front() const { return entries[head]; }
    void pop() {
        head = (head + 1) % Capacity;
        --count;
    }
    void push(const char *id, const M &value, OxiCapabilities channels, uint32_t tick) {
        auto &entry = entries[(head + count++) % Capacity];
        strlcpy(entry.id, id, sizeof(entry.id));
        entry.sample = value;
        entry.channels = channels;
        entry.time = tick;
    }
};
static std::unique_ptr<DeferredUdp> delayed;

static bool pending_ble(uint32_t &until) {
    bool found = false;
    for (auto *p = ble_inputs.get(); p; p = p->next.get()) {
        const auto *pending = p->peer->pending;
        if (!pending || !pending->waiting) continue;
        const auto tick = pending->first.load();
        if (int32_t(tick - until) <= 0) {
            until = tick;
            found = true;
        }
    }
    return found;
}

static bool pending_input(uint32_t &until) {
    const bool waiting = pending_ble(until);
    if (!delayed || !delayed->count || int32_t(delayed->front().time - until) > 0) return waiting;
    until = delayed->front().time;
    return true;
}

// Only the UDP task inserts senders. Release the reader lock for allocation.
static LiveInput *udp_input_locked(const char *sender, bool create = true) {
    const bool legacy = !OxiUdp::is_source(sender);
    const char *id = legacy ? OxiUdp::Legacy : sender;
    size_t named = 0;
    for (auto *p = udp_inputs.get(); p; p = p->next.get()) {
        if (!strcmp(p->info.id, id)) return p;
        if (strcmp(p->info.id, OxiUdp::Legacy)) ++named;
    }
    if (!create) return nullptr;
    if (!legacy && named >= OxiId::NamedUdp) {
        // Ranks belong to the profile. They protect a live sender from
        // eviction, but an offline one need not occupy a receiver slot.
        const auto *rule = priorities.find(id);
        const auto now = millis();
        LiveInput *oldest = nullptr;
        for (auto *p = udp_inputs.get(); p; p = p->next.get()) {
            if (!strcmp(p->info.id, OxiUdp::Legacy) || !strcmp(p->info.id, source_id)) continue;
            if (p->connected(now) && (p->rule || !rule)) continue;
            if (oldest && now - p->last_seen <= now - oldest->last_seen) continue;
            if (delayed && delayed->contains(p->info.id)) continue;
            oldest = p;
        }
        if (!oldest) return nullptr;
        oldest->info = {};
        oldest->rule = rule;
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

struct Selection {
    const LiveInput *channel[M::Count]{};

    bool labels_collide() const {
        for (unsigned i = 1; i < M::Count; ++i) {
            if (!channel[i]) continue;
            for (unsigned j = 0; j < i; ++j) {
                if (!channel[j] || channel[j] == channel[i]) continue;
                if (!strcmp(channel[i]->label(), channel[j]->label())) return true;
            }
        }
        return false;
    }

    oxi_source_t source() const {
        const auto *oxygen = channel[M::OxygenIndex];
        const auto *pulse = channel[M::PulseIndex];
        if (!oxygen || !pulse) return OXI_SRC_NONE;
        if (oxygen != pulse) return OXI_SRC_MIXED;
        return oxygen->peer ? OXI_SRC_BLE : OXI_SRC_UDP;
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

static void capture_ready(uint32_t now) {
    pending_input(now);
    capture_sad(now);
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
        capture_ready(millis());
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

bool OxiArbiter::sad_sample(uint32_t slot, uint32_t &target_ms, oxi_reading_t &out, bool *pending) {
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    uint32_t ready = now;
    const bool queued = pending_input(ready);
    capture_sad(ready);
    if (pending) *pending = false;
    if (sad_grid.active && slot == sad_grid.next_slot) target_ms = sad_grid.next_ms;
    if (queued && (!sad_grid.active || int32_t(slot - sad_grid.next_slot) >= 0) &&
        int32_t(target_ms - ready) >= 0) {
        if (pending) *pending = true;
        portEXIT_CRITICAL(&reading_mux);
        return false;
    }
    bool found;
    if (sad_grid.active && slot == sad_grid.next_slot) {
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
static void capture_ready(uint32_t) {}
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

    oxi_reading_t current;
    oxi_source_t current_source;
    portENTER_CRITICAL(&reading_mux);
    const bool allowed = !runtime.therapy_only || st == SYS_THERAPY;
    const bool continuous = runtime.continuous;
    current_source = feeding && allowed ? src_active : OXI_SRC_NONE;
    current = pair_at(millis());
    portEXIT_CRITICAL(&reading_mux);
    if (current_source == OXI_SRC_NONE || (!continuous && !current.valid)) return false;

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
    delayed.reset();
    udp_inputs.reset();
    ble_inputs.reset();
    reading = { -1, -1, false, 0 };
#if AB_STORAGE_HAS_SDCARD
    history_count = history_next = 0;
    sad_grid = {};
#endif
    manual_stop = feeding = connection_notice = false;
    legacy_ip[0] = 0;
    OxiUpdate initial;
    {
        // UDP binds once at startup. Only subsequent polls may defer a save.
        Config::Guard guard;
        Config::take_oximetry(initial);
    }
    runtime = initial.settings;
    priorities = std::move(initial.priorities);
    src_active = OXI_SRC_NONE;
    inputs_revision = last_pair_ms = motion_time = oxygen_time = pulse_time = pi_time = 0;
    source_owner = OXI_SRC_NONE;
    source_id[0] = '\0';
    source_name[0] = '\0';
    oxh_seq = 0;
    oxh_toggle = 0;
    last_valid = false;
    last_inject = 0;
}

OxiSettings OxiArbiter::settings() {
    portENTER_CRITICAL(&reading_mux);
    const auto copy = runtime;
    portEXIT_CRITICAL(&reading_mux);
    return copy;
}

static void publish_source(oxi_source_t source, const char *id, const char *name) {
    source_owner = source;
    strlcpy(source_id, id ? id : "", sizeof(source_id));
    strlcpy(source_name, name ? name : "", sizeof(source_name));
}

static void activate(oxi_source_t source) {
    if (src_active == OXI_SRC_NONE) {
        connection_notice = true;
        if (runtime.auto_start && !manual_stop) feeding = true;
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

static void select_custom(uint32_t now) {
    const auto selected = choose(now);
    const auto next = selected.result(now);
    const bool changed = reading.valid != next.valid || (next.valid &&
        (reading.timestamp_ms != next.timestamp_ms || reading.spo2 != next.spo2 ||
         reading.pulse_bpm != next.pulse_bpm));
    reading = next;
    if (changed) pair_changed(now);

    if (next.valid) {
        last_pair_ms = next.timestamp_ms;
        activate(selected.source());
    } else if (src_active != OXI_SRC_NONE) {
        // Keep the no-finger path available during a brief dropout.
        src_active = OXI_SRC_MIXED;
    }
}

static void select_auto(oxi_source_t src, const OxiMeasurement &sample, const char *id,
                        const LiveInput *input, OxiCapabilities channels, uint32_t now) {
    if (src_active != OXI_SRC_NONE &&
        (src_active != src || (id && strcmp(source_id, id)))) return;

    const bool claim = src_active == OXI_SRC_NONE;
    if (claim) {
        if (!sample.pair()) {
            if (src == OXI_SRC_BLE && (sample.updated & M::Pi) && (!id || !strcmp(source_id, id))) {
                reading.pi_percent = sample.pi;
                pi_time = now;
            }
            return;
        }
        if (src == OXI_SRC_UDP) publish_source(src, id, "");
        else if (input) publish_source(src, input->address(), input->name());
        ++inputs_revision;
        activate(src);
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
    // Capability-only announcements can withdraw a cached value but
    // cannot move either timestamp or revive a withdrawn measurement.
    const auto withdrawn = channels.unsupported();
    if (withdrawn & M::Oxygen) reading.spo2 = -1;
    if (withdrawn & M::Pulse) reading.pulse_bpm = -1;
    if (withdrawn & M::Pi) reading.pi_percent = -1;
    if (withdrawn & M::Motion) reading.motion = -1;
    if ((sample.updated & M::Vitals) || (reading.valid && (withdrawn & M::Vitals))) {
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

static std::unique_ptr<LiveInput> *ble_link(const char *id) {
    auto *link = &ble_inputs;
    if (!id) return *link && (*link)->next ? nullptr : link;
    while (*link && strcasecmp((*link)->address(), id)) link = &(*link)->next;
    return *link ? link : nullptr;
}

static void apply_sample(oxi_source_t src, LiveInput *input, const M &sample, const char *id,
                         OxiCapabilities channels, uint32_t tick) {
    capture_sad(tick);
    if (input && (src != OXI_SRC_UDP || accept_legacy(*input, id, sample, tick)))
        input->observe(sample, channels, tick);
    if (priorities.custom) select_custom(tick);
    else select_auto(src, sample, id, input, channels, tick);
}

// Only the receiver can allocate entries. Auto can still use the packet
// when the input table is full, just as on immediate delivery.
static void drain_udp(uint32_t until) {
    while (delayed && delayed->count) {
        const auto &packet = delayed->front();
        if (int32_t(packet.time - until) >= 0) break;
        auto *input = udp_input_locked(packet.id, false);
        apply_sample(OXI_SRC_UDP, input, packet.sample, packet.id, packet.channels, packet.time);
        delayed->pop();
    }
}

void OxiArbiter::feed(oxi_source_t src, const OxiMeasurement &sample, const char *id,
                      OxiCapabilities channels, std::optional<uint32_t> received) {
    if (src != OXI_SRC_BLE && (src != OXI_SRC_UDP || !id || !*id)) return;

    std::unique_ptr<DeferredUdp> buffer;
    portENTER_CRITICAL(&reading_mux);
    LiveInput *input;
    if (src == OXI_SRC_BLE) {
        auto *link = ble_link(id);
        if (!link) {
            portEXIT_CRITICAL(&reading_mux);
            return;
        }
        input = link->get();
        if (input) id = input->address();
    } else input = udp_input_locked(id);

    const uint32_t tick = received ? *received : millis();
    uint32_t until = tick;
    bool wait = src == OXI_SRC_UDP && pending_ble(until);
    if (wait && !delayed) {
        portEXIT_CRITICAL(&reading_mux);
        buffer.reset(new (std::nothrow) DeferredUdp);
        portENTER_CRITICAL(&reading_mux);
        if (!delayed) delayed = std::move(buffer);
        until = tick;
        wait = pending_ble(until);
        input = udp_input_locked(id, false);
    }
    // A pending BLE notification wins ties. Preserve UDP order within a millisecond.
    if (src == OXI_SRC_UDP && !wait) ++until;
    drain_udp(until);
    const bool lost = wait && (!delayed || delayed->count == DeferredUdp::Capacity);
    if (wait) {
        if (!lost) delayed->push(id, sample, channels, tick);
    } else {
        apply_sample(src, input, sample, id, channels, tick);
    }
    portEXIT_CRITICAL(&reading_mux);
    if (lost) Log::logf(CAT_OXI, LOG_WARN, "UDP live sample lost while waiting for BLE\n");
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

bool OxiArbiter::allow_ble_autoconnect() {
    portENTER_CRITICAL(&reading_mux);
    const bool enabled = priorities.custom || src_active != OXI_SRC_UDP;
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

bool OxiArbiter::set_source(oxi_source_t source, const char *id, const char *name,
                            OxiCapabilities channels, const Pending *pending) {
    if (!id || (source != OXI_SRC_BLE && source != OXI_SRC_UDP)) return false;
    std::unique_ptr<LiveInput> entry;
    if (source == OXI_SRC_BLE) {
        entry.reset(new (std::nothrow) LiveInput);
        if (!entry || !OxiId::ble_source(id, entry->info.id)) return false;
        entry->peer.reset(new (std::nothrow) LiveInput::Peer);
        if (!entry->peer) return false;
        strlcpy(entry->peer->address, id, sizeof(entry->peer->address));
        strlcpy(entry->peer->name, name ? name : "", sizeof(entry->peer->name));
        entry->peer->pending = pending;
        entry->info.channels = channels;
        entry->info.online = true;
    }

    portENTER_CRITICAL(&reading_mux);
    if (entry) {
        auto *tail = &ble_inputs;
        size_t count = 0;
        while (*tail) {
            if (!strcmp((*tail)->info.id, entry->info.id)) break;
            ++count;
            tail = &(*tail)->next;
        }
        if (*tail || count >= OxiId::BleLinks) {
            portEXIT_CRITICAL(&reading_mux);
            return false;
        }
        capture_ready(millis());
        ++inputs_revision;
        entry->rule = priorities.find(entry->info.id);
        *tail = std::move(entry);
    }
    if (!priorities.custom && !*source_id && (src_active == OXI_SRC_NONE || src_active == source))
        publish_source(source, id, name);
    portEXIT_CRITICAL(&reading_mux);
    return true;
}

void OxiArbiter::release_source(oxi_source_t source, const char *id) {
    if (source == OXI_SRC_NONE) return;
    bool feed_stopped = false;
    std::unique_ptr<LiveInput> retired;
    std::unique_ptr<DeferredUdp> discarded;
    portENTER_CRITICAL(&reading_mux);
    const auto now = millis();
    uint32_t until = now + 1;
    pending_ble(until);
    drain_udp(until);
    capture_ready(now);
    if (source == OXI_SRC_BLE) {
        auto *link = ble_link(id);
        if (!link) {
            portEXIT_CRITICAL(&reading_mux);
            return;
        }
        retired = std::move(*link);
        if (retired) {
            *link = std::move(retired->next);
            id = retired->address();
        }
    }
    if (!ble_inputs && delayed && !delayed->count) delayed.swap(discarded);
    if (source == OXI_SRC_UDP) {
        legacy_ip[0] = 0;
        retired.swap(udp_inputs);
        if (delayed) discarded.swap(delayed);
    }
    if (retired) ++inputs_revision;
    if (priorities.custom) {
        select_custom(now);
        portEXIT_CRITICAL(&reading_mux);
        return;
    }
    if (id && strcmp(source_id, id)) {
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

namespace OxiArbiter {
static size_t snapshot_locked(Output &out, Input *inputs, size_t capacity) {
    out = {};
    size_t count = 0, links = 0;
    const auto now = millis();
    out.sample_ms = now;
    out.inputs_revision = inputs_revision;
    out.feeding = feeding;
    const auto selected = priorities.custom ? choose(now) : Selection{};
    out.reading = priorities.custom ? selected.result(now) : reading;
    const auto *pair = selected.channel[M::OxygenIndex] == selected.channel[M::PulseIndex]
        ? selected.channel[M::OxygenIndex] : nullptr;
    const bool use_ids = selected.labels_collide();
    if (!priorities.custom) {
        strlcpy(out.oxi_source, source_id, sizeof(out.oxi_source));
        strlcpy(out.oxi_name, source_name, sizeof(out.oxi_name));
    } else if (pair) {
        strlcpy(out.oxi_source, pair->address(), sizeof(out.oxi_source));
        strlcpy(out.oxi_name, pair->name(), sizeof(out.oxi_name));
    }
    each_input([&](const LiveInput &input) {
        if (input.peer && links < OxiId::BleLinks)
            memcpy(out.ble_links[links++], input.peer->address, sizeof(input.peer->address));
        uint8_t mask = 0;
        if (priorities.custom) {
            for (unsigned i = 0; i < M::Count; ++i)
                if (selected.channel[i] == &input) mask |= 1u << i;
        } else if (!strcmp(source_id, input.address())) {
            if (reading.valid) mask |= M::Vitals;
            if (reading.pi_percent >= 0) mask |= M::Pi;
            if (reading.motion >= 0) mask |= M::Motion;
        }
        for (unsigned i = 0; i < M::Count; ++i) {
            if (!(mask & (1u << i))) continue;
            if (!out.reading.valid && ((1u << i) & M::Vitals)) continue;
            if (priorities.custom && &input != pair) out.per_channel_sources = true;
            strlcpy(out.origin[i], use_ids ? input.info.id : input.label(), sizeof(out.origin[i]));
        }
        if (count < capacity) {
            auto &item = inputs[count++];
            static_cast<Sensor &>(item) = input.info;
            strlcpy(item.name, input.name(), sizeof(item.name));
            item.selected = mask;
            item.online &= input.connected(now);
            input.expire(item.sample, now);
        }
    });
    return count;
}

size_t snapshot(Output &out, Input *inputs, size_t capacity) {
    portENTER_CRITICAL(&reading_mux);
    const auto count = snapshot_locked(out, inputs, capacity);
    portEXIT_CRITICAL(&reading_mux);
    return count;
}

Input &Inputs::include(const char *id) {
    for (size_t i = 0; i < count; ++i)
        if (!strcmp(inputs[i].id, id)) return inputs[i];
    auto &row = inputs[count++];
    strlcpy(row.id, id, sizeof(row.id));
    if (!strcmp(id, OxiUdp::Legacy)) row.channels = M::Vitals;
    return row;
}

bool snapshot(Output &out, Inputs &list, size_t extra) {
    constexpr size_t live = OxiId::BleLinks + OxiId::NamedUdp + 1;
    size_t capacity = 0;
    for (;;) {
        portENTER_CRITICAL(&reading_mux);
        if (capacity >= live + extra + priorities.count) break;
        // A larger profile can be published while allocating. At most
        // one retry, sized for the largest accepted profile.
        capacity = live + extra + (capacity ? OxiPriorities::Limit : priorities.count);
        portEXIT_CRITICAL(&reading_mux);
        list.inputs.reset();
        auto *memory = aircannect::Memory::alloc_large(capacity * sizeof(Input));
        if (!memory) return false;
        list.inputs.reset(new (memory) Input[capacity]{});
    }
    list.auto_start = runtime.auto_start;
    list.custom = priorities.custom;
    list.count = snapshot_locked(out, list.inputs.get(), live);
    for (size_t i = 0; i < priorities.count; ++i) {
        const auto &rule = priorities.rules[i];
        auto &row = list.include(rule.id);
        memcpy(row.rank, rule.rank, sizeof(row.rank));
    }
    portEXIT_CRITICAL(&reading_mux);
    return true;
}
}

void OxiArbiter::poll() {
    OxiUpdate next;
    const bool saved = Config::take_oximetry(next);
    oxi_source_t timed_out_source = OXI_SRC_NONE, connected = OXI_SRC_NONE;
    bool feed_stopped = false, auto_feeding = false;
    portENTER_CRITICAL(&reading_mux);
    const uint32_t now = millis();
    // A queued update may have renewed the pair before its deadline.
    // Advance SAD and the source timeout only up to the first pending sample.
    uint32_t ready = now;
    const bool pending = pending_ble(ready);
    drain_udp(pending ? ready : now + 1);
    capture_sad(ready);
    if (saved) {
        if (runtime.auto_start != next.settings.auto_start || next.rebind) ++inputs_revision;
        runtime = next.settings;
    }
    if (next.rebind) {
        if (next.priorities.custom != priorities.custom) {
            if (src_active != OXI_SRC_NONE) feeding = false;
            clear_pair(now);
        }
        // Keep the old rules alive until all inputs have been rebound.
        std::swap(priorities, next.priorities);
    }
    each_input([&](LiveInput &input) {
        if (next.rebind) input.rule = priorities.find(input.info.id);
        const auto valid = input.info.sample.updated;
        if (!pending) input.expire(input.info.sample, now);
        const bool online = input.info.online && input.connected(now);
        if (valid != input.info.sample.updated || online != input.info.online) ++inputs_revision;
        input.info.online = online;
    });
    if (priorities.custom) select_custom(now);
    else {
        if (now - pi_time >= PI_FRESH_MS) reading.pi_percent = -1;
        if (now - motion_time > FreshMs) reading.motion = -1;
    }
    const auto activity = priorities.custom ? last_pair_ms : reading.timestamp_ms;
    if (src_active != OXI_SRC_NONE && int32_t(ready - activity) > SOURCE_TIMEOUT_MS) {
        timed_out_source = src_active;
        ++inputs_revision;
        clear_pair(now);
        feed_stopped = feeding;
        feeding = false;
    }
    const bool due = !pending && feeding && src_active != OXI_SRC_NONE &&
                     now - last_inject >= runtime.interval_ms;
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

    if (due && inject_lframe()) last_inject = millis();
}

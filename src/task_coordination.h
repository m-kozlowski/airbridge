#pragma once

#include <assert.h>
#include <atomic>
#include <stdint.h>
#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#else
#include <mutex>
#endif

namespace TaskCoordination {

// The callbacks only wake permanent tasks. Publish state before signalling.
// Queue space, tickets and destination-specific changes concern exports alone.
enum class Change : uint8_t { Export, Network, Device, Card, Reports, Released, ExportEnded };
enum class Worker : uint8_t { Exports, Reports, LiveCsv, Count };

using Wake = void (*)();
inline std::atomic<Wake> subscribers[unsigned(Worker::Count)]{};

inline void subscribe(Worker worker, Wake notify) {
    subscribers[unsigned(worker)].store(notify);
}

inline void wake(Worker worker) {
    if (auto notify = subscribers[unsigned(worker)].load()) notify();
}

inline void changed(Change reason = Change::Export) {
    if (reason != Change::ExportEnded) wake(Worker::Exports);
    if (reason == Change::Released || reason == Change::ExportEnded ||
        reason == Change::Device || reason == Change::Card) {
        wake(Worker::Reports);
        wake(Worker::LiveCsv);
    }
}

// Only one USB handoff can be pending. A previously reserved receipt
// must reach its original card before the worker drops its cursors.
// Neither worker waits on the other's stack.
inline std::atomic<Wake> media_release{nullptr};

inline void request_media_release(Wake notify) {
    if (subscribers[unsigned(Worker::Exports)].load()) media_release.store(notify);
}

inline void confirm_media_release() {
    if (auto notify = media_release.exchange(nullptr)) notify();
}

// The worker registers the sections it consumes before accepting work.
// Configuration never needs to know which sections belong to exporters.
inline std::atomic<uint32_t> watched_sections{0};

template<class Section>
void watch(Section section) {
    watched_sections.fetch_or(uint32_t(1) << unsigned(section));
}

template<class Section>
void settings_changed(Section section) {
    if (watched_sections.load() & (uint32_t(1) << unsigned(section))) changed();
}

constexpr uint32_t ReportSettleMs = 60000;
constexpr uint32_t ReportWaitMs = 120000;
// From boot, including WiFi association, one SNTP retry and RTC readback.
constexpr uint32_t ClockWaitMs = 45000;

enum class Scan { Ready, Paused, Unavailable };

struct ReportActivity {
    bool recent_request = false;
    bool foreground_pending = false;
    bool background = false;
    bool reading = false;
    uint32_t quiet_ms = 0, pending_age_ms = 0;

    // New reader activity keeps priority even after a stalled job's deadline.
    const char *delay(bool within_budget, bool startup) const {
        if (reading || recent_request) return "waiting_reader";
        if (!within_budget) return nullptr;
        if (foreground_pending) return "waiting_report";
        return startup && background ? "waiting_startup" : nullptr;
    }
};

// Owner state at a decision boundary. Only the owner of a resource can
// grant it. Do not retain this view across an SD turn or a network wait.
struct Activity {
    ReportActivity reports;
    bool live_priority, recording, exporting, requested, updating, checking, post_therapy;
    bool night_handoff = false, export_storage = false, clock_pending = false;

    uint32_t clock_wait_ms(uint32_t now) const {
        return clock_pending && now < ClockWaitMs ? ClockWaitMs - now : 0;
    }

    bool foreground(bool respect_pending) const {
        return live_priority || recording || (respect_pending && reports.foreground_pending);
    }

    bool scans_paused() const { return foreground(false) || updating; }
    bool background_paused() const { return scans_paused() || export_storage; }

    // Never make an inventory wait for a report that needs its results.
    bool maintenance_paused() const {
        return background_paused() || reports.delay(reports.pending_age_ms < ReportWaitMs, false);
    }

    const char *check_delay(bool within_budget, bool startup) const {
        if (recording) return "waiting_recorder";
        if (live_priority) return "waiting_live";
        if (requested) return "waiting_export";
        if (post_therapy) return "waiting_post_therapy";
        return reports.delay(within_budget, startup);
    }
};

// Capture once per decision. Never keep a snapshot across a wait, an SD
// grant or a network reservation.
struct Conditions {
    static constexpr const char *UsbStorageActive = "usb_storage_active";
    static constexpr const char *SdUnavailable = "sd_unavailable";

    bool standby, local, online, readers, mounted;
    Activity tasks{};
    uint32_t online_ms = UINT32_MAX, network_generation = 0, generation = 0;
    bool media_lost = false;

    const char *storage_blocked(bool require_mount = true) const {
        // Removal closes local access before the driver can unmount the card.
        if (media_lost) return SdUnavailable;
        if (!local) return UsbStorageActive;
        return require_mount && !mounted ? SdUnavailable : nullptr;
    }

    bool can_sync(bool network_only = false) const {
        return !blocked(true, network_only);
    }

    const char *blocked(bool configured, bool network_only = false) const {
        if (!network_only && !local) return "usb_storage_active";
        if (!network_only && !mounted) return "sd_unavailable";
        if (!configured) return "not_configured";
        if (!standby) return "not_idle";
        if (tasks.foreground(false)) return "busy";
        return online ? nullptr : "offline";
    }

    const char *wait(bool network_only, const char *operation = nullptr, bool backoff = false) const {
        if (!standby) return "standby";
        if (!network_only && !local) return "usb";
        if (tasks.foreground(false)) return "foreground";
        if (operation) return operation;
        if (!online) return "network";
        if (backoff) return "retry_backoff";
        return !network_only && readers ? "sd_reader_wait" : nullptr;
    }
};

// Store timestamps, not remaining delays. Deadlines advance even when
// the worker that published a pending job stops making progress.
struct ReportDemand {
    bool recent = false, pending = false, background = false, reading = false;
    uint32_t last_request = 0, admitted = 0;

    ReportActivity at(uint32_t now) const {
        constexpr uint32_t quiet = 1000;
        const auto elapsed = now - last_request;
        const auto left = recent && elapsed < quiet ? quiet - elapsed : 0;
        return {left != 0, pending, background, reading, left, pending ? now - admitted : 0};
    }
};

struct Snapshot {
    Conditions state{};
    ReportDemand reports;
    uint32_t online_since = 0;

    Conditions at(uint32_t now) const {
        auto result = state;
        result.tasks.reports = reports.at(now);
        result.online_ms = state.online ? now - online_since : 0;
        return result;
    }
};

// All owners update this one generation. Hold the lock only to change or
// copy scalars. No callbacks, owner locks or wakeups under this lock.
class Runtime {
public:
    enum class Operation { ScheduledCheck, ManualCheck, Firmware };

    Snapshot snapshot() const {
        Guard guard(*this);
        auto copy = inputs;
        copy.state.local = local && !copy.state.media_lost;
        copy.state.tasks = activity();
        return copy;
    }

    void station(bool connected, uint32_t since, uint32_t generation) {
        Guard guard(*this);
        inputs.state.online = connected;
        inputs.online_since = since;
        inputs.state.network_generation = generation;
        ++inputs.state.generation;
    }

    void system_idle(bool value) { set_device(idle, value); }
    void blower_stopped(bool value) { set_device(stopped, value); }

    void wait_for_clock(bool waiting) {
        if ((flag(ClockWait, waiting) & ClockWait) && !waiting) changed();
    }

    void live(bool active) {
        if (set_device(streaming, active))
            changed(active ? Change::Export : Change::Released);
    }

    bool stream_active() const {
        Guard guard(*this);
        return streaming;
    }

    void local_access(bool value) { set(local, value); }
    void media_lost(bool value) { set(inputs.state.media_lost, value); }
    void mounted(bool value) { set(inputs.state.mounted, value); }
    void waiting_for_readers(bool value) { set(inputs.state.readers, value); }

    // Serialize the last cancellable point before a non-repeatable request
    // with USB closing local admission. No lock spans the remote request.
    bool reserve_receipt() {
        Guard guard(*this);
        if (!local || inputs.state.media_lost || (state & Receipt)) return false;
        commit(state | Receipt);
        return true;
    }

    bool receipt_reserved() const { return state.load() & Receipt; }
    void release_receipt() { flag(Receipt, false); }

    void reports(const ReportDemand &value) {
        Guard guard(*this);
        auto &old = inputs.reports;
        if (value.recent == old.recent && value.last_request == old.last_request &&
            value.pending == old.pending && value.admitted == old.admitted &&
            value.background == old.background && value.reading == old.reading) return;
        old = value;
        ++inputs.state.generation;
    }

    // Fast path for owners interested only in resource claims.
    Activity activity() const {
        const auto bits = state.load();
        return {{}, bool(bits & LivePriority), bool(bits & Recording), bool(bits & Transfer),
                bool(bits & ExportDemand), bool(bits & Update), bool(bits & Check),
                bool(bits & PostTherapy), bool(bits & NightHandoff), bool(bits & ExportStorage),
                bool(bits & ClockWait)};
    }

    bool export_ready() const { return activity().requested; }
    bool transferring() const { return activity().exporting; }
    bool updating() const { return activity().updating; }
    bool checking() const { return activity().checking; }

    void recording(bool active) { publish(Recording, active); }
    void night_handoff(bool active) { publish(NightHandoff, active); }

    // Reserve before enqueue. Only the worker knows whether a destination
    // is waiting for its server. Never drop a concurrent sender's claim.
    void queue_manual() { reserve(queued_manual, QueuedManual); }
    void dequeue_manual() { consume(queued_manual, QueuedManual); }
    void queue_post() { reserve(queued_post, QueuedPost); }
    void dequeue_post() { consume(queued_post, QueuedPost); }

    struct ExportClaims {
        bool post = false, manual = false;
        unsigned queued = 0;
    };

    void export_claims(const ExportClaims &claims) {
        Guard guard(*this);
        auto next = state.load() & ~(ManualSlots | PostSlots);
        // A send in progress already counts here but may be invisible
        // to the FIFO scan. The next worker wake will cover it.
        if (claims.queued == queued_manual + queued_post) next &= ~(QueuedManual | QueuedPost);
        if (claims.manual) next |= ManualSlots;
        if (claims.post) next |= PostSlots;
        commit(next);
    }

    bool try_export(bool ready, bool network_only = false, bool returning = false) {
        Guard guard(*this);
        const uint32_t current = state;
        if (current & (Transfer | LivePriority | Recording) ||
            (!returning && (current & FirmwareWait))) return false;
        uint32_t next = current & ~Demand;
        if (ready) next |= Demand;
        if (!(current & Update)) next |= Transfer | (network_only ? 0u : ExportStorage);
        commit(next);
        return next & Transfer;
    }

    // Keep the connection reserved across SD handoffs. Only resumable
    // work can use the short gaps between successive upload blocks.
    void export_storage(bool held) {
        {
            Guard guard(*this);
            const uint32_t current = state;
            if (!(current & Transfer) || bool(current & ExportStorage) == held) return;
            commit(current ^ ExportStorage);
        }
        if (!held) wake(Worker::Reports);
    }

    void end_export() {
        if (flag(Transfer | Demand | ExportStorage, false) & Transfer) changed(Change::ExportEnded);
    }

    bool try_update(Operation operation) {
        const uint32_t blocked = Update | Transfer | Recording | Receipt | FirmwareWait |
            (operation == Operation::ScheduledCheck ? ExportDemand | LivePriority | PostTherapy : 0u);
        Guard guard(*this);
        if (state & blocked) return false;
        commit(state | Update | (operation == Operation::Firmware ? 0u : Check));
        return true;
    }

    // Transfer can be clear while the export worker holds a reply for SD.
    // Let that worker finish the operation before granting exclusive access.
    bool request_firmware() {
        if (!subscribers[unsigned(Worker::Exports)].load()) return try_update(Operation::Firmware);
        {
            Guard guard(*this);
            if (state & (Update | Recording | FirmwareWait)) return false;
            commit(state | FirmwareWait);
        }
        wake(Worker::Exports);
        return true;
    }

    bool firmware_waiting() const { return state.load() & FirmwareWait; }

    void exports_quiet() {
        Guard guard(*this);
        if (!(state & FirmwareWait) || (state & (Transfer | Receipt | Recording))) return;
        commit((state & ~FirmwareWait) | Update);
    }

    void reboot_pending() { flag(Update, true); }

    void end_update() {
        if (flag(Update | Check | FirmwareWait, false) & (Update | FirmwareWait)) changed(Change::Released);
    }

private:
    struct Guard {
        const Runtime &owner;
        explicit Guard(const Runtime &runtime) : owner(runtime) {
#ifdef ESP_PLATFORM
            portENTER_CRITICAL(&owner.mux);
#else
            owner.mux.lock();
#endif
        }
        ~Guard() {
#ifdef ESP_PLATFORM
            portEXIT_CRITICAL(&owner.mux);
#else
            owner.mux.unlock();
#endif
        }
    };

    static constexpr uint32_t Demand = 1, Transfer = 2, Update = 4, Check = 8;
    static constexpr uint32_t LivePriority = 16, Recording = 32;
    static constexpr uint32_t PostSlots = 64, ManualSlots = 128;
    // A closed recording can still be waiting for STR or a free FIFO
    // slot after the recorder has released the card and the network.
    static constexpr uint32_t QueuedPost = 256, NightHandoff = 512, QueuedManual = 1024;
    static constexpr uint32_t Receipt = 2048, ExportStorage = 4096, ClockWait = 8192;
    static constexpr uint32_t FirmwareWait = 16384;
    static constexpr uint32_t PostTherapy = NightHandoff | PostSlots | QueuedPost;
    static constexpr uint32_t ExportDemand = Transfer | Demand | ManualSlots | QueuedManual;

    void reserve(unsigned &count, uint32_t claim) {
        Guard guard(*this);
        ++count;
        commit(state | claim);
    }

    void consume(unsigned &count, uint32_t claim) {
        Guard guard(*this);
        assert(count);
        if (!--count) commit(state & ~claim);
    }

    // A dashboard can stay subscribed across therapy and recorder close.
    // Publish standby and stream priority together whichever input changed.
    bool set_device(bool &field, bool value) {
        Guard guard(*this);
        if (field == value) return false;
        field = value;
        const bool standby = idle && stopped;
        const uint32_t current = state;
        const uint32_t next = streaming && !standby ? current | LivePriority : current & ~LivePriority;
        if (standby == inputs.state.standby && next == current) return false;
        inputs.state.standby = standby;
        state = next;
        ++inputs.state.generation;
        return true;
    }

    void set(bool &field, bool value) {
        Guard guard(*this);
        if (field == value) return;
        field = value;
        ++inputs.state.generation;
    }

    void commit(uint32_t next) {
        if (state == next) return;
        state = next;
        ++inputs.state.generation;
    }

    uint32_t flag(uint32_t mask, bool active) {
        Guard guard(*this);
        const uint32_t before = state;
        commit(active ? before | mask : before & ~mask);
        return before;
    }

    void publish(uint32_t mask, bool active) {
        if (bool(flag(mask, active) & mask) != active)
            changed(active ? Change::Export : Change::Released);
    }

#ifdef ESP_PLATFORM
    mutable portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
#else
    mutable std::mutex mux;
#endif
    std::atomic<uint32_t> state{0};
    unsigned queued_manual = 0, queued_post = 0;
    Snapshot inputs;
    bool idle = true, stopped = false, streaming = false, local = true;
};

inline Runtime runtime;
Conditions conditions();

struct UpdateConditions {
    bool initialized, occupied, device_allowed, resmed_active;
    bool feeding, waiting_for_exports;

    const char *blocked(const Conditions &state, bool queue_behind_export = false) const {
        if (!initialized) return "ota_unavailable";
        if (occupied) return "ota_busy";
        if (const auto *reason = state.storage_blocked(false)) return reason;
        if (!device_allowed) return "device_not_idle";
        if (resmed_active) return "resmed_ota_active";
        return feeding || waiting_for_exports || state.tasks.recording ||
            (!queue_behind_export && state.tasks.exporting)
            ? "background_work_active" : nullptr;
    }
};

}  // namespace TaskCoordination

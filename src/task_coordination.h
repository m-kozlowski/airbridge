#pragma once

#include <atomic>
#include <stdint.h>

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

inline void changed(Change reason = Change::Export) {
    const auto wake = [](Worker worker) {
        if (auto notify = subscribers[unsigned(worker)].load()) notify();
    };
    if (reason != Change::ExportEnded) wake(Worker::Exports);
    if (reason == Change::Released || reason == Change::ExportEnded ||
        reason == Change::Device || reason == Change::Card) {
        wake(Worker::Reports);
        wake(Worker::LiveCsv);
    }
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
    bool live, recording, exporting, requested, updating, checking, post_therapy;

    bool foreground(bool respect_pending) const {
        return live || recording || (respect_pending && reports.foreground_pending);
    }

    bool background_paused() const { return live || recording || exporting || updating; }

    // Never make an inventory wait for a report that needs its results.
    bool maintenance_paused() const {
        return background_paused() || reports.delay(reports.pending_age_ms < ReportWaitMs, false);
    }

    const char *check_delay(bool within_budget, bool startup) const {
        if (recording) return "waiting_recorder";
        if (live) return "waiting_live";
        if (requested) return "waiting_export";
        if (post_therapy) return "waiting_post_therapy";
        return reports.delay(within_budget, startup);
    }
};

// A post-therapy sequence defers scheduled checks even between grants.
// Only the transfer itself reserves the network against manual checks.
class Runtime {
public:
    enum class Operation { ScheduledCheck, ManualCheck, Firmware };

    Activity activity(ReportActivity reports = {}) const {
        const auto bits = state.load();
        return {reports, bool(bits & Live), bool(bits & Recording), bool(bits & Transfer),
                bool(bits & (Demand | Transfer)), bool(bits & Update), bool(bits & Check),
                bool(bits & PostTherapy)};
    }

    bool export_ready() const { return activity().requested; }
    bool transferring() const { return activity().exporting; }
    bool updating() const { return activity().updating; }
    bool checking() const { return activity().checking; }

    void live(bool active) { publish(Live, active); }
    void recording(bool active) { publish(Recording, active); }

    // Queue entries are counted before send. The worker publishes the
    // selected destinations before dropping the queue claim. Neither
    // representation holds SD or prevents preparing a report.
    void queue_post() { state.fetch_add(QueuedPost); }
    void dequeue_post() { state.fetch_sub(QueuedPost); }
    void post_slots(bool pending) {
        if (pending) state.fetch_or(PostSlots);
        else state.fetch_and(~PostSlots);
    }

    // Only the export worker calls these. Publish demand even when the
    // update wins the race so that the next HTTPS checkpoint sees it.
    bool try_export(bool ready) {
        uint32_t current = state.load();
        do {
            if (current & (Transfer | Live | Recording)) return false;
            uint32_t next = current & ~Demand;
            if (ready) next |= Demand;
            if (!(current & Update)) next |= Transfer;
            if (state.compare_exchange_weak(current, next)) return next & Transfer;
        } while (true);
    }

    void end_export() {
        if (state.fetch_and(~(Transfer | Demand)) & Transfer) changed(Change::ExportEnded);
    }

    // Update starts and releases are serialized by the OTA owner.
    bool try_update(Operation operation) {
        const uint32_t blocked = Update | Transfer | Recording |
            (operation == Operation::ScheduledCheck ? Demand | Live | PostTherapy : 0u);
        const uint32_t claim = operation == Operation::Firmware ? Update : Update | Check;
        uint32_t current = state.load();
        while (!(current & blocked)) {
            if (state.compare_exchange_weak(current, current | claim)) return true;
        }
        return false;
    }

    // A reboot may already be requested during a transfer. Prevent new work.
    void reboot_pending() { state.fetch_or(Update); }

    void end_update() {
        if (!updating()) return;
        const auto held = state.fetch_and(~(Update | Check));
        if (held & Update) changed(Change::Released);
    }

private:
    static constexpr uint32_t Demand = 1, Transfer = 2, Update = 4, Check = 8, Live = 16, Recording = 32;

    // The upper bits count queued destinations, including reservations
    // held by the producer before it hands work to each queue.
    static constexpr uint32_t PostSlots = 64, QueuedPost = 128;
    static constexpr uint32_t PostTherapy = PostSlots | ~(QueuedPost - 1);

    void publish(uint32_t flag, bool active) {
        const auto before = active ? state.fetch_or(flag) : state.fetch_and(~flag);
        if (bool(before & flag) == active) return;
        changed(active ? Change::Export : Change::Released);
    }

    std::atomic<uint32_t> state{0};
};

inline Runtime runtime;

// Capture once per decision. Never keep a snapshot across a wait, an SD
// grant or a network reservation.
struct Conditions {
    bool standby, local, online, readers, mounted;
    Activity tasks = runtime.activity();
    uint32_t online_ms = UINT32_MAX, network_generation = 0;

    bool network_ready() const { return standby && online && !tasks.foreground(false); }
    bool can_sync(bool network_only = false) const {
        return network_ready() && local && (network_only || mounted);
    }

    const char *blocked(bool configured, bool network_only = false) const {
        if (!local) return "usb_storage_active";
        if (!network_only && !mounted) return "sd_unavailable";
        if (!configured) return "not_configured";
        if (!standby) return "not_idle";
        if (tasks.foreground(false)) return "busy";
        return online ? nullptr : "offline";
    }

    const char *wait(const char *operation = nullptr, bool backoff = false) const {
        if (!standby) return "standby";
        if (!local) return "usb";
        if (tasks.foreground(false)) return "foreground";
        if (operation) return operation;
        if (!online) return "network";
        if (backoff) return "retry_backoff";
        return readers ? "sd_reader_wait" : nullptr;
    }
};

// Progress callbacks need only published scalars. At a scheduling boundary
// also include the current report demand and its remaining quiet interval.
Conditions conditions(ReportActivity reports = {});
Conditions scheduling();

struct UpdateConditions {
    bool initialized, occupied, device_allowed, resmed_active;
    bool feeding, waiting_for_exports;

    const char *blocked(const Conditions &state, bool queue_behind_export = false) const {
        if (!initialized) return "ota_unavailable";
        if (occupied) return "ota_busy";
        if (!state.local) return "usb_storage_active";
        if (!device_allowed) return "device_not_idle";
        if (resmed_active) return "resmed_ota_active";
        return feeding || waiting_for_exports || state.tasks.recording ||
            (!queue_behind_export && state.tasks.exporting)
            ? "background_work_active" : nullptr;
    }
};

}  // namespace TaskCoordination

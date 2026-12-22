#pragma once

#include <atomic>
#include <stdint.h>

namespace TaskCoordination {

// One worker schedules all destinations. Owners publish changes after updating
// their own state. The notification carries no pointers, I/O or work queue.
inline std::atomic<void (*)()> notify_worker{nullptr};
inline std::atomic<void (*)()> resume_reports{nullptr};

inline void changed() {
    if (auto notify = notify_worker.load()) notify();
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

// A request in the export queue holds nothing. Only runnable work can
// interrupt an automatic check. A manual check can get ahead of runnable
// work, but neither side can enter a transfer held by the other.
class Network {
public:
    enum class Operation { ScheduledCheck, ManualCheck, Firmware };

    bool export_ready() const { return state.load() & (Demand | Transfer); }
    bool transferring() const { return state.load() & Transfer; }
    bool updating() const { return state.load() & Update; }

    // A check only parks cooperative maintenance. Closed-night requests
    // and recording do not need a network claim.
    bool checking() const { return state.load() & Check; }

    // Only the export worker calls these. Publish demand even when the
    // update wins the race so that the next HTTPS checkpoint sees it.
    bool try_export(bool ready) {
        uint32_t current = state.load();
        do {
            if (current & Transfer) return false;
            uint32_t next = current & (Update | Check);
            if (ready) next |= Demand;
            if (!(current & Update)) next |= Transfer;
            if (state.compare_exchange_weak(current, next)) return next & Transfer;
        } while (true);
    }

    void end_export() { state.fetch_and(~(Transfer | Demand)); }

    // Update starts and releases are serialized by the OTA owner.
    bool try_update(Operation operation) {
        const uint32_t blocked = Update | Transfer | (operation == Operation::ScheduledCheck ? Demand : 0u);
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
        if (held & Check) {
            if (auto notify = resume_reports.load()) notify();
        }
        if (held & Update) changed();
    }

private:
    static constexpr uint32_t Demand = 1, Transfer = 2, Update = 4, Check = 8;
    std::atomic<uint32_t> state{0};
};

inline Network network;

// Capture once per decision. Never keep a snapshot across a wait, an SD
// grant or a network reservation.
struct ExportConditions {
    bool standby, local, online, readers, mounted;

    bool network_ready() const { return standby && online; }
    bool can_sync() const { return network_ready() && local && mounted; }

    const char *blocked(bool configured) const {
        if (!local) return "usb_storage_active";
        if (!mounted) return "sd_unavailable";
        if (!configured) return "not_configured";
        if (!standby) return "not_idle";
        return online ? nullptr : "offline";
    }

    const char *wait(const char *operation = nullptr, bool backoff = false) const {
        if (!standby) return "standby";
        if (!local) return "usb";
        if (operation) return operation;
        if (!online) return "network";
        if (backoff) return "retry_backoff";
        return readers ? "sd_reader_wait" : nullptr;
    }
};

struct UpdateConditions {
    bool initialized, occupied, local, device_allowed, resmed_active;
    bool feeding, transferring, waiting_for_exports;

    const char *blocked() const {
        if (!initialized) return "ota_unavailable";
        if (occupied) return "ota_busy";
        if (!local) return "usb_storage_active";
        if (!device_allowed) return "device_not_idle";
        if (resmed_active) return "resmed_ota_active";
        return feeding || transferring || waiting_for_exports ? "background_work_active" : nullptr;
    }
};

struct ReportActivity {
    bool recent_request = false;
    bool foreground_pending = false;
    bool background = false;

    // New reader activity keeps priority even after a stalled job's deadline.
    const char *delay(bool within_budget, bool startup) const {
        if (recent_request) return "waiting_reader";
        if (!within_budget) return nullptr;
        if (foreground_pending) return "waiting_report";
        return startup && background ? "waiting_startup" : nullptr;
    }
};

}  // namespace TaskCoordination

#pragma once

#include "uart_arbiter.h"
#include "airsense_state.h"
#include "oxi_arbiter.h"
#include "oxi_ble.h"
#include "memory_manager.h"
#include <memory>
#include "sleep_report.h"
#include "clinical_jobs.h"
#include "sd_storage.h"
#include "export_destination.h"
#include "wifi_setup.h"
#include "app_config.h"
#include "resmed_firmware_repository.h"
#include "file_upload.h"
#include "resmed_ota.h"
#include "wireguard_service.h"
#include <string.h>

namespace DeviceStatus {

struct Therapy {
    system_state_t sys = SYS_IDLE;
    int rop = 0, mhr = 0, mop = -1;
    char mode[24] = {};
    AirSenseState::WarmupAction warmup_action = AirSenseState::WarmupAction::Disabled;
};

struct Health {
    uint32_t ip = 0, ap_ip = 0, sample_ms = 0;
    uint32_t heap = 0, heap_largest = 0;
    bool psram_available = false;
    uint32_t psram_free = 0, psram_total = 0, psram_largest = 0;
    char esp_time[20] = {}, resmed_time[20] = {}, ssid[33] = {};
    int rssi = 0;
    uint32_t uart_baud = 0, uart_tx = 0, uart_rx = 0, uart_l_rx = 0;
    uint32_t uart_timeout = 0, uart_error = 0;
    const char *log_level = "";
    bool live_tce = false;
};

struct Configuration {
    char ui_language[16] = "auto", ui_theme[32] = "auto";
    uint32_t config_revision = 0;
    bool onboarding_complete = false;
};

struct Oximetry : OxiArbiter::Output {
    oxi_state_t oxi = OXI_DISABLED;
    uint32_t ble_revision = 0;
};

struct Report {
    SleepReport::Source report_source = SleepReport::Source::Device;
    uint32_t report_revision = 0, report_data_revision = 0;
    uint32_t report_artifact_revision = 0, report_oximetry_revision = 0;
#if AB_STORAGE_HAS_SDCARD
    EdfReport::JobList report_jobs;
    uint64_t report_archive_id = 0;
#endif
    EdfReport::State report_state = EdfReport::State::Blocked;
    char report_error[48] = {};
    bool report_available = false;
};

struct Clinical { uint32_t clinical_revision = 0; };

struct Firmware {
    ResmedFirmwareRepository::Status firmware_repository = {};
    FileUpload::Status file_upload = {};
    ResmedOta::Status resmed = {};
};

struct Storage {
    SdStorage::Status storage = {};
#if AB_STORAGE_HAS_SDCARD
    struct Export {
        const char *sync = "unsupported";
        // Leave room for all five escaped summaries in /api/status.
        // The export endpoint retains the full error, including paths.
        char error[48] = {};
        uint32_t files_uploaded = 0, files_skipped = 0;
    } exports[unsigned(ExportSync::Engine::Count)];
    const char *edf = "unsupported";
    char edf_prefix[16] = {};
    char sleephq_import_status[32] = {};
    uint32_t edf_dropped = 0, edf_errors = 0, edf_post_errors = 0;
    uint32_t edf_str_records = 0, edf_pending_str = 0;
    bool edf_identification = false;
    uint32_t edf_catalog_entries = 0, edf_catalog_generation = 0;
    uint32_t sleephq_import_id = 0;
#endif
};

struct Identity {
    bool valid = false;
    uint32_t identity_revision = 0;
    char pna[64] = {}, srn[24] = {};
    const char *version = "", *built = "", *target = "";
};

#if AB_WIREGUARD_ENABLED
struct Vpn { aircannect::WireguardStatus vpn = {}; };
#endif

struct Snapshot {
    Therapy therapy;
    Health health;
    Configuration config;
    Oximetry oxi;
    Report report;
    Clinical clinical;
    Firmware firmware;
    Storage storage;
    Identity identity;
#if AB_WIREGUARD_ENABLED
    Vpn vpn;
#endif
};

// Copy published owner state only; presentation must not query the device.
void read(Therapy &out);
void read(Health &out);
void read(Configuration &out);
void read(Oximetry &out);
void read(Report &out);
void read(Clinical &out);
void read(Firmware &out);
void read(Storage &out);
void read(Identity &out);
#if AB_WIREGUARD_ENABLED
void read(Vpn &out);
#endif

// The device collection is only copied on demand, outside periodic status.
struct Oximeters {
    Oximetry status;
    bool auto_start = false, custom = false;
    oxi_known_device_t known[MAX_KNOWN_DEVICES];
    oxi_scan_result_t scans[MAX_SCAN_RESULTS];
    int known_count = 0, scan_count = 0;
    using Inputs = std::unique_ptr<OxiArbiter::Input[], decltype(&aircannect::Memory::free)>;
    Inputs inputs{nullptr, aircannect::Memory::free};
    size_t count = 0;
};
bool read(Oximeters &out, bool readings_only);

inline Snapshot snapshot() {
    Snapshot out;
    read(out.therapy);
    read(out.health);
    read(out.config);
    read(out.oxi);
    read(out.report);
    read(out.clinical);
    read(out.firmware);
    read(out.storage);
    read(out.identity);
#if AB_WIREGUARD_ENABLED
    read(out.vpn);
#endif
    return out;
}

}  // namespace DeviceStatus

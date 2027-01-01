#include "device_status.h"

#include "air10_clock.h"
#include "build_info.h"
#include "clinical_settings.h"
#include "debug_log.h"
#include "edf_catalog.h"
#include "edf_recorder.h"
#include "export_sync.h"
#include "live_stream.h"
#include "live_tce.h"
#include "memory_manager.h"
#include "oxi_priorities.h"
#include <time.h>

namespace DeviceStatus {

void read(Therapy &out) {
    out.sys = Arbiter::get_state();
    out.rop = AirSenseState::rop();
    out.mhr = AirSenseState::mhr();
    out.mop = out.sys == SYS_IDLE || out.sys == SYS_THERAPY ? AirSenseState::mop() : -1;
    out.warmup_action = AirSenseState::warmup_action();
    ClinicalSettings::mode_label(out.mop, out.mode, sizeof(out.mode));
}

static void statusClocks(char (&esp_time)[20], char (&resmed_time)[20]) {
    strcpy(esp_time, "--");
    time_t now = time(nullptr);
    if (WiFiSetup::plausible_epoch(now)) {
        struct tm t;
        localtime_r(&now, &t);
        snprintf(esp_time, sizeof(esp_time), "%04d-%02d-%02d %02d:%02d",
                 t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min);
    }
    Air10Clock::status_time(resmed_time);
}

void read(Health &out) {
    out.sample_ms = millis();
    WiFiSetup::addresses(out.ip, out.ap_ip);
    strlcpy(out.ssid, WiFiSetup::connected_ssid(), sizeof(out.ssid));
    out.rssi = WiFiSetup::current_rssi();
    statusClocks(out.esp_time, out.resmed_time);
    const auto memory = aircannect::Memory::status();
    out.heap = memory.heap_free;
    out.heap_largest = memory.heap_max_alloc;
    out.psram_available = memory.psram_available;
    out.psram_free = memory.psram_free;
    out.psram_total = memory.psram_total;
    out.psram_largest = memory.psram_max_alloc;
    out.uart_baud = Arbiter::get_baud();
    out.uart_tx = Arbiter::get_tx_count();
    out.uart_rx = Arbiter::get_rx_count();
    out.uart_l_rx = Arbiter::get_l_rx_count();
    out.uart_timeout = Arbiter::get_timeout_count();
    out.uart_error = Arbiter::get_error_count();
    out.log_level = Log::level_name(Log::get_level());
    out.live_tce = LiveStream::is_stream_active(LiveTce::TAG);
}

void read(Configuration &out) {
    strlcpy(out.ui_language, Config::ui_language(), sizeof(out.ui_language));
    strlcpy(out.ui_theme, Config::ui_theme(), sizeof(out.ui_theme));
    out.config_revision = Config::revision();
    out.onboarding_complete = Config::onboarding_complete();
}

static size_t read_oximetry(Oximetry &out, OxiArbiter::Input *inputs, size_t capacity) {
    out.oxi = OxiBle::get_state();
    out.ble_revision = OxiBle::revision();
    return OxiArbiter::snapshot(out, inputs, capacity);
}

void read(Oximetry &out) {
    read_oximetry(out, nullptr, 0);
}

bool read(Oximeters &out, bool readings_only) {
    OxiPriorities profile;
    {
        Config::Guard guard;
        const auto &cfg = Config::get();
        out.auto_start = cfg.oxi_auto_start;
        if (!OxiPriorities::parse(cfg.oxi_priorities.c_str(), &profile, true)) return false;
        out.custom = profile.custom;
    }
    out.known_count = OxiBle::get_known_devices(out.known, MAX_KNOWN_DEVICES);
    if (!readings_only) out.scan_count = OxiBle::get_scan_results(out.scans, MAX_SCAN_RESULTS);

    // Every known or saved source can be offline, in addition to the live
    // peers. The UDP v1 slot is independent of the named UDP v2 senders.
    constexpr auto live = OxiId::BleLinks + OxiId::NamedUdp + 1;
    const auto capacity = live + out.known_count + profile.count;
    using Input = OxiArbiter::Input;
    auto *memory = aircannect::Memory::alloc_large(capacity * sizeof(Input));
    if (!memory) return false;
    out.inputs.reset(new (memory) Input[capacity]{});
    out.count = read_oximetry(out.status, out.inputs.get(), live);
    auto include = [&](const char *id) -> Input & {
        for (size_t i = 0; i < out.count; ++i)
            if (!strcmp(out.inputs[i].id, id)) return out.inputs[i];
        auto &row = out.inputs[out.count++];
        strlcpy(row.id, id, sizeof(row.id));
        if (!strcmp(id, OxiUdp::Legacy)) row.channels = OxiMeasurement::Vitals;
        return row;
    };
    for (int i = 0; i < out.known_count; ++i) {
        const auto &peer = out.known[i];
        OxiId::Id id;
        if (!OxiId::ble_source(peer.addr, id)) continue;
        auto &row = include(id);
        if (!*row.name) strlcpy(row.name, peer.name, sizeof(row.name));
        const auto learned = peer.channels.known & ~row.channels.known;
        row.channels.known |= learned;
        row.channels.supported |= learned & peer.channels.supported;
    }
    for (size_t i = 0; i < profile.count; ++i) {
        const auto &rule = profile.rules[i];
        auto &row = include(rule.id);
        memcpy(row.rank, rule.rank, sizeof(row.rank));
    }
    return true;
}

void read(Report &out) {
    SleepReport::Publication report;
    SleepReport::get_publication(report);
    out.report_source = report.source;
    out.report_revision = report.local.revision;
    out.report_data_revision = report.local.data_revision;
    out.report_artifact_revision = report.local.artifact_revision;
    out.report_oximetry_revision = report.local.oximetry_revision;
#if AB_STORAGE_HAS_SDCARD
    out.report_jobs = report.local.jobs;
    out.report_archive_id = report.local.archive_id;
#endif
    out.report_state = report.local.state;
    memcpy(out.report_error, report.local.error, sizeof(out.report_error));
    out.report_available = report.local.available;
}

void read(Clinical &out) { out.clinical_revision = ClinicalJobs::revision(); }

void read(Firmware &out) {
    ResmedFirmwareRepository::get_status(out.firmware_repository);
    FileUpload::get_status(out.file_upload);
    ResmedOta::get_status(out.resmed);
}

void read(Storage &out) {
    SdStorage::get_status(out.storage);
#if AB_STORAGE_HAS_SDCARD
    {
        EdfRecorder::Status edf;
        EdfRecorder::get_status(edf);
        out.edf = !edf.supported ? "unsupported" : edf.active ? "recording" :
            edf.post_processing ? "post-processing" : edf.ready ? "ready" : "unavailable";
        strlcpy(out.edf_prefix, edf.file_prefix, sizeof(out.edf_prefix));
        out.edf_dropped = edf.raw_dropped;
        out.edf_errors = edf.write_errors;
        out.edf_post_errors = edf.post_errors;
        out.edf_str_records = edf.str_records;
        out.edf_pending_str = edf.pending_str;
        out.edf_identification = edf.identification_ready;
    }
    {
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        out.edf_catalog_entries = catalog.entries;
        out.edf_catalog_generation = catalog.generation;
    }
    for (const auto &key : ExportSync::destination_keys) {
        ExportSync::Status status;
        ExportSync::ImportStatus imports;
        ExportSync::get_status(key.id, status, &imports);
        auto &target = out.exports[unsigned(key.id)];
        target.sync = ExportSync::state_name(status.state);
        target.files_uploaded = status.files_uploaded;
        target.files_skipped = status.files_skipped;
        strlcpy(target.error, status.last_error, sizeof(target.error));
        if (key.id == ExportSync::Engine::SleepHq) {
            out.sleephq_import_id = imports.import_id;
            strlcpy(out.sleephq_import_status, imports.import_status, sizeof(out.sleephq_import_status));
        }
    }
#endif
}

void read(Identity &out) {
    AirSenseState::Identity identity;
    AirSenseState::identity(identity);
    out.valid = identity.valid;
    out.identity_revision = AirSenseState::identity_revision();
    memcpy(out.pna, identity.pna, sizeof(out.pna));
    memcpy(out.srn, identity.srn, sizeof(out.srn));
    out.version = airbridge_version();
    out.built = airbridge_build_date();
    out.target = AB_OTA_RELEASE_TARGET;
}

#if AB_WIREGUARD_ENABLED
void read(Vpn &out) { out.vpn = aircannect::wireguard_service().status(); }
#endif

}  // namespace DeviceStatus

#include "web_ui.h"
#include "device_status.h"
#include "web_ui_generated.h"
#include "uart_arbiter.h"
#include "airsense_state.h"
#include "oxi_ble.h"
#include "oxi_arbiter.h"
#include "resmed_ota.h"
#include "resmed_firmware_repository.h"
#include "file_upload.h"
#include "debug_log.h"
#include "crash_diagnostics.h"
#include "app_config.h"
#include "auth_utils.h"
#include "async_deferred_response.h"
#include "build_info.h"
#include "wifi_setup.h"
#include "network_hints.h"
#include "live_web_consumer.h"
#include "crc.h"
#include "sd_storage.h"
#include "storage_browser.h"
#include "edf_recorder.h"
#include "edf_catalog.h"
#include "export_sync.h"
#include "export_publication.h"
#include "oxi_sources.h"
#include "airbridge_ota.h"
#include "custom_settings.h"
#include "clinical_jobs.h"
#include "memory_manager.h"
#include "json_util.h"
#include "string_util.h"
#include "hex_util.h"
#include "air10_clock.h"
#include "board.h"

#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <esp_partition.h>
#include <esp_heap_caps.h>
#include <stdarg.h>
#include <time.h>
#include <new>
#include <errno.h>
#include <utility>
#include <memory>
#include <mutex>

static AsyncWebServer *http = nullptr;
static AsyncEventSource *events = nullptr;
static AsyncEventSource *live_events = nullptr;

enum class EventTopic : uint8_t { Status, Ota, Wifi, Exports, Count };
struct EventClient {
    AsyncEventSourceClient *client = nullptr;
    uint32_t revision[static_cast<size_t>(EventTopic::Count)] = {};
};
// Four browser sessions; queues remain bounded by SSE_MAX_QUEUED_MESSAGES.
static EventClient event_clients[4];
static std::recursive_mutex event_clients_mutex;

static void registerEventClient(AsyncEventSourceClient *client) {
    std::lock_guard<std::recursive_mutex> lock(event_clients_mutex);
    for (auto &entry : event_clients) {
        if (entry.client) continue;
        entry = {};
        entry.client = client;
        return;
    }
    client->close();
}

static void unregisterEventClient(AsyncEventSourceClient *client) {
    // The library calls this before destroying its client. Never dereference
    // the pointer here; the lock protects main-loop sends from destruction.
    std::lock_guard<std::recursive_mutex> lock(event_clients_mutex);
    for (auto &entry : event_clients)
        if (entry.client == client) entry = {};
}

template <typename Build>
static void publishState(EventTopic topic, uint32_t revision,
                         const char *name, Build build) {
    const size_t index = static_cast<size_t>(topic);
    AsyncEvent_SharedData_t payload[2];
    for (auto &entry : event_clients) {
        std::lock_guard<std::recursive_mutex> lock(event_clients_mutex);
        if (!entry.client || entry.revision[index] == revision ||
            entry.client->packetsWaiting() >= SSE_MAX_QUEUED_MESSAGES) continue;
        const bool full = !entry.revision[index] || entry.revision[index] + 1 != revision;
        auto &message = payload[full];
        if (!message) {
            String json = build(full);
            if (json.isEmpty()) continue;
            char header[64];
            snprintf(header, sizeof(header), "event: %s\nid: %lu\ndata: ",
                     name, static_cast<unsigned long>(millis()));
            // Builders emit single-line JSON. Share the encoded frame across
            // client queues rather than copying it for each recipient.
            message = std::make_shared<String>();
            if (!message->reserve(strlen(header) + json.length() + 2)) {
                message.reset();
                continue;
            }
            *message += header;
            *message += json;
            *message += "\n\n";
        }
        if (entry.client->write(message))
            entry.revision[index] = revision;
    }
}

static bool checkAuth(AsyncWebServerRequest *request) {
    if (request->getResponse()) return false;
    auto &cfg = Config::get();
    if (cfg.http_user.isEmpty() && cfg.http_pass.isEmpty()) return true;
    if (request->client() && aircannect::auth_whitelist_matches(
            request->client()->remoteIP(), cfg.auth_whitelist.c_str())) return true;
    if (!request->authenticate(cfg.http_user.c_str(), cfg.http_pass.c_str())) {
        request->requestAuthentication();
        return false;
    }
    return true;
}

// iterate json string key-value pairs
// calls fn(key, val) for each pair. Only handles string values.
typedef void (*json_kv_fn)(const char *key, const char *val, void *ctx);
static bool parseJsonObject(const String &body, JsonDocument &doc) {
    return !deserializeJson(doc, body) && doc.is<JsonObject>();
}

static bool visitStringPairs(JsonObjectConst object, json_kv_fn fn, void *ctx) {
    // Validate the whole object before a callback can mutate configuration.
    for (JsonPairConst pair : object)
        if (!pair.value().is<const char *>()) return false;
    for (JsonPairConst pair : object)
        fn(pair.key().c_str(), pair.value().as<const char *>(), ctx);
    return true;
}

static bool json_foreach_kv(const String &body, json_kv_fn fn, void *ctx) {
    aircannect::JsonAllocator allocator;
    JsonDocument doc(&allocator);
    return parseJsonObject(body, doc) && visitStringPairs(doc.as<JsonObjectConst>(), fn, ctx);
}

static bool writeSetting(const char *cmd, int value) {
    uint16_t remaining = ClinicalJobs::remaining_ms();
    if (!remaining) return false;
    char req[32];
    snprintf(req, sizeof(req), "P S #%s %04X", cmd, (uint16_t)value);
    char resp[64] = {};
    uint16_t resp_len = sizeof(resp);
    return Arbiter::send_cmd(req, CMD_SRC_TCP, CMD_PRIO_NORMAL,
                              resp, &resp_len, 0, remaining);
}

static void jsonQuote(String &out, const char *val) {
    out += '"';
    aircannect::json_escape_append(out, val, val ? strlen(val) : 0, true);
    out += '"';
}

static void jsonAddString(String &out, const char *key, const char *val, bool comma = true) {
    if (comma) out += ',';
    jsonQuote(out, key);
    out += ':';
    jsonQuote(out, val);
}

static void jsonAddInt(String &out, const char *key, int val, bool comma = true) {
    if (comma) out += ',';
    out += '"';
    out += key;
    out += "\":";
    char buf[12];
    snprintf(buf, sizeof(buf), "%d", val);
    out += buf;
}

static void jsonAddUInt32(String &out, const char *key, uint32_t val,
                          bool comma = true) {
    if (comma) out += ',';
    out += '"';
    out += key;
    out += "\":";
    char buf[12];
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)val);
    out += buf;
}

static void jsonAddBool(String &out, const char *key, bool val,
                        bool comma = true) {
    if (comma) out += ',';
    out += '"';
    out += key;
    out += "\":";
    out += val ? "true" : "false";
}


static constexpr size_t JSON_BODY_MAX = 4096;
struct JsonBody {
    size_t total;
    size_t received;
    // Bytes follow this POD header; the request destructor frees _tempObject.
};

static void handleJsonBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    if (request->getResponse()) return;
    if (!checkAuth(request)) return;
    size_t limit = request->url() == "/api/settings"
        ? ClinicalJobs::MAX_BODY_SIZE : JSON_BODY_MAX;
    if (total > limit) {
        request->send(413, "application/json", "{\"error\":\"body_too_large\"}");
        return;
    }
    if (!total || index > total || len > total - index || !len || !data) {
        request->send(400, "application/json", "{\"error\":\"invalid_body_chunk\"}");
        return;
    }

    auto *body = static_cast<JsonBody *>(request->_tempObject);
    if (!body && index == 0) {
        size_t bytes = sizeof(JsonBody) + total + 1;
        body = static_cast<JsonBody *>(aircannect::Memory::alloc_large(bytes));
        if (!body) {
            request->send(503, "application/json", "{\"error\":\"body_allocation_failed\"}");
            return;
        }
        *body = {total, 0};
        request->_tempObject = body;
    }
    if (!body || body->total != total || body->received != index ||
        memchr(data, '\0', len)) {
        request->send(400, "application/json", "{\"error\":\"invalid_body_chunk\"}");
        return;
    }

    char *bytes = reinterpret_cast<char *>(body + 1);
    memcpy(bytes + index, data, len);
    body->received += len;
    bytes[body->received] = '\0';
}

static bool getBody(AsyncWebServerRequest *request, String &out) {
    if (request->getResponse()) return false;
    auto *body = static_cast<JsonBody *>(request->_tempObject);
    if (!body || body->received != body->total) {
        request->send(400, "application/json", "{\"error\":\"incomplete_body\"}");
        return false;
    }

    bool ok = out.concat(reinterpret_cast<const char *>(body + 1), body->total);
    free(body);
    request->_tempObject = nullptr;
    if (!ok)
        request->send(503, "application/json", "{\"error\":\"body_allocation_failed\"}");
    return ok;
}

static void handleRoot(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    AsyncWebServerResponse *response = request->beginResponse(200, "text/html", HTML_PAGE_GZ, HTML_PAGE_GZ_SIZE);
    response->addHeader("Content-Encoding", "gzip");
    request->send(response);
}

static void handleUiAsset(AsyncWebServerRequest *request) {
    if (request->isHTTP() && request->method() == HTTP_GET) {
        for (const auto &asset : UI_ASSETS) {
            if (request->url() != asset.url) continue;
            if (!checkAuth(request)) return;

            auto *response = request->beginResponse(200, asset.mediaType, asset.data, asset.size);
            response->addHeader("Content-Encoding", "gzip");
            response->addHeader("Cache-Control", asset.immutable
                ? "private, max-age=31536000, immutable" : "private, max-age=86400");
            request->send(response);
            return;
        }
    }
    request->send(404, "text/plain", "Not found");
}

struct FixedJson {
    char *buf;
    size_t cap;
    size_t len;
    bool overflow;
};

static void fixedJsonPut(FixedJson &json, char c) {
    if (json.len + 1 >= json.cap) {
        json.overflow = true;
        return;
    }
    json.buf[json.len++] = c;
    json.buf[json.len] = '\0';
}

static void fixedJsonAppend(FixedJson &json, const char *s) {
    while (*s) fixedJsonPut(json, *s++);
}

static void fixedJsonPrintf(FixedJson &json, const char *fmt, ...) {
    if (json.len >= json.cap) {
        json.overflow = true;
        return;
    }

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(json.buf + json.len, json.cap - json.len, fmt, ap);
    va_end(ap);

    if (n < 0 || (size_t)n >= json.cap - json.len) {
        json.len = json.cap ? json.cap - 1 : 0;
        if (json.cap) json.buf[json.len] = '\0';
        json.overflow = true;
        return;
    }
    json.len += (size_t)n;
}

static void fixedJsonAddString(FixedJson &json, const char *key, const char *val, bool comma = true) {
    if (comma) fixedJsonPut(json, ',');
    fixedJsonPut(json, '"');
    fixedJsonAppend(json, key);
    fixedJsonAppend(json, "\":\"");

    if (!val) val = "";
    while (*val) {
        char encoded[6];
        size_t count = aircannect::json_escape_char(*val++, encoded, true);
        for (size_t i = 0; i < count; i++) fixedJsonPut(json, encoded[i]);
    }

    fixedJsonPut(json, '"');
}

static void fixedJsonAddInt(FixedJson &json, const char *key, long val, bool comma = true) {
    if (comma) fixedJsonPut(json, ',');
    fixedJsonPut(json, '"');
    fixedJsonAppend(json, key);
    fixedJsonAppend(json, "\":");
    fixedJsonPrintf(json, "%ld", val);
}

static void jsonAddString(FixedJson &json, const char *key, const char *val,
                           bool comma = true) {
    fixedJsonAddString(json, key, val, comma);
}

static void jsonAddInt(FixedJson &json, const char *key, int val, bool comma = true) {
    fixedJsonAddInt(json, key, val, comma);
}

static void jsonAddUInt32(FixedJson &json, const char *key, uint32_t val,
                          bool comma = true) {
    fixedJsonPrintf(json, "%s\"%s\":%lu", comma ? "," : "", key, (unsigned long)val);
}

static void jsonAddBool(FixedJson &json, const char *key, bool val,
                        bool comma = true) {
    fixedJsonPrintf(json, "%s\"%s\":%s", comma ? "," : "", key, val ? "true" : "false");
}

static void jsonAppend(String &json, const char *text) { json += text; }
static void jsonAppend(FixedJson &json, const char *text) { fixedJsonAppend(json, text); }

template<class Output>
static void appendFirmwareImage(Output &json, const ResmedFirmwareImage::Result &image) {
    using namespace ResmedFirmwareImage;
    jsonAddString(json, "detected_block", block_name(image.target));
    jsonAddBool(json, "crc_ok", image.crc_ok());
    if (image.bid_present) {
        jsonAddString(json, "bid", image.bid);
        jsonAddBool(json, "bid_ok", image.bid_supported && image.bid_matches);
        jsonAddString(json, "blx_patch", image.integrity_patch == IntegrityPatch::Unsafe ?
            "method_a" : image.integrity_patch == IntegrityPatch::Safe ? "method_b" :
            image.integrity_patch == IntegrityPatch::Partial ? "partial" : "none");
    }
    for (size_t i = 0; i < image.block_count; ++i) {
        const auto &block = image.blocks[i];
        const char *key = block.range.block == Block::BLX ? "blx_crc" :
                          block.range.block == Block::CCX ? "ccx_crc" : "cdx_crc";
        jsonAddString(json, key, block.crc_ok ? "ok" : "fail");
    }
}

template<class Output>
static void appendFirmwareUpload(Output &json, const FileUpload::Status &status) {
    using State = FileUpload::State;
    jsonAddUInt32(json, "revision", status.revision, false);
    jsonAddUInt32(json, "id", status.id);
    jsonAddBool(json, "active", status.state == State::Receiving || status.state == State::Finalizing);
    jsonAddBool(json, "ready", status.source_ready);
    jsonAddBool(json, "cancel_allowed", status.cancel_allowed);
    jsonAddBool(json, "sd", status.destination == FileUpload::Destination::Sd);
    jsonAddBool(json, "repository", status.repository);
    jsonAddUInt32(json, "size", status.size);
    jsonAddUInt32(json, "received", status.received);
    jsonAddUInt32(json, "written", status.written);
    jsonAddUInt32(json, "chunk_bytes", status.chunk_bytes);
    jsonAddString(json, "path", status.path);
    jsonAddString(json, "error", status.error);
    if (status.bootloader) appendFirmwareImage(json, status.image);
}

template<class Output>
static void appendResmedOperation(Output &json, const ResmedOta::Status &status) {
    jsonAddUInt32(json, "revision", status.revision, false);
    jsonAddUInt32(json, "id", status.id);
    jsonAddBool(json, "active", status.active);
    jsonAddString(json, "phase", status.phase);
    jsonAddUInt32(json, "sent", status.sent);
    jsonAddUInt32(json, "total", status.total);
    jsonAddString(json, "error", status.error);
    jsonAddString(json, "source_path", status.source_path);
    jsonAddString(json, "block", status.block);
    jsonAddString(json, "device_bid", status.device_bid);
    jsonAddBool(json, "prepared", status.prepared);
    jsonAddBool(json, "cancel_allowed", status.cancel_allowed);
    jsonAddBool(json, "install_allowed", status.install_allowed);
    jsonAddBool(json, "upload_allowed", status.upload_allowed);
    jsonAddBool(json, "dump_allowed", status.dump_allowed);
    jsonAddString(json, "blocked", status.blocked);
    jsonAddString(json, "dump_blocked", status.dump_blocked);
    jsonAddBool(json, "recovery_available", status.recovery_available);
    jsonAddString(json, "recovery_path", status.recovery_path);
    jsonAddBool(json, "confirmation_required", status.confirmation_required);
    appendFirmwareImage(json, status.image);
}

enum StatusFields : uint16_t {
    STATUS_THERAPY = 1, STATUS_OXI = 2, STATUS_HEALTH = 4,
    STATUS_CONFIG = 8, STATUS_IDENTITY = 16, STATUS_REPORT = 32,
    STATUS_STORAGE = 64, STATUS_CLINICAL = 128,
    STATUS_FIRMWARE = 256,
#if AB_WIREGUARD_ENABLED
    STATUS_VPN = 512, STATUS_ALL = 1023,
#else
    STATUS_ALL = 511,
#endif
};

template<class Output>
static void appendStatusIdentity(Output &json, const DeviceStatus::Identity &identity,
                                 bool comma = true) {
    jsonAddString(json, "version", identity.version, comma);
    jsonAddString(json, "built", identity.built);
    jsonAddString(json, "target", identity.target);
    jsonAddString(json, "pna", identity.pna);
    jsonAddString(json, "srn", identity.srn);
}

template<class Output>
static void appendWifiAddresses(Output &json, uint32_t sta, uint32_t ap) {
    jsonAddString(json, "ip", sta ? IPAddress(sta).toString().c_str() : "");
    jsonAddString(json, "ap_ip", ap ? IPAddress(ap).toString().c_str() : "");
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Therapy &status,
                              bool http_details = false) {
    using AirSenseState::WarmupAction;
    jsonAddString(json, "system", system_state_name(status.sys));
    jsonAddInt(json, "rop", status.rop);
    jsonAddInt(json, "mhr", status.mhr);
    jsonAddString(json, "mode", status.mode);
    jsonAddString(json, "warmup_action", status.warmup_action == WarmupAction::Start ? "start" :
                                         status.warmup_action == WarmupAction::Stop ? "stop" : "disabled");
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Health &status,
                              bool http_details = false) {
    jsonAddString(json, "esp_time", status.esp_time);
    jsonAddString(json, "resmed_time", status.resmed_time);
    jsonAddInt(json, "heap", status.heap);
    jsonAddInt(json, "psram_free", status.psram_available ?
               static_cast<int>(status.psram_free) : -1);
    jsonAddString(json, "ssid", status.ssid);
    jsonAddInt(json, "rssi", status.rssi);
    appendWifiAddresses(json, status.ip, status.ap_ip);
    jsonAddInt(json, "uptime", status.sample_ms / 1000);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Storage &status,
                              bool http_details = false) {
    const auto &sd = status.storage;
    jsonAddString(json, "sd", SdStorage::state_name(sd));
#if AB_STORAGE_HAS_SDCARD
    jsonAddString(json, "sd_bus", SdStorage::bus_name(sd.bus));
    jsonAddBool(json, "sd_bus_active", sd.bus_active);
    jsonAddInt(json, "sd_bus_width", sd.bus_width);
    jsonAddUInt32(json, "sd_bus_clock_khz", sd.bus_clock_khz);
    jsonAddUInt32(json, "sd_bus_clock_limit_khz", sd.bus_clock_limit_khz);
    jsonAddString(json, "sd_card_type", SdStorage::card_type_name(sd.card_type));
    jsonAddInt(json, "sd_total_mb", sd.card_bytes / (1024 * 1024));
    jsonAddInt(json, "sd_used_mb", sd.used_bytes / (1024 * 1024));
    jsonAddBool(json, "sd_usb_supported", sd.usb_supported);
    jsonAddString(json, "sd_error", sd.error);
    jsonAddString(json, "sd_format_result", SdStorage::format_result_name(sd.format_result));
    jsonAddString(json, "sd_format_error", sd.format_error);
    jsonAddString(json, "sd_upload_recovery", sd.mounted ? sd.upload_recovery : "");
    const auto &error = sd.spi_error;
    jsonAddBool(json, "sd_spi_error", error.valid);
    if (error.valid) {
        jsonAddBool(json, "sd_spi_write", error.write);
        jsonAddInt(json, "sd_spi_drive", error.drive);
        jsonAddInt(json, "sd_spi_command", error.command);
        jsonAddUInt32(json, "sd_spi_argument", error.argument);
        jsonAddUInt32(json, "sd_spi_sector", error.sector);
        jsonAddUInt32(json, "sd_spi_count", error.count);
        jsonAddUInt32(json, "sd_spi_occurred_ms", error.occurred_ms);
        jsonAddUInt32(json, "sd_spi_elapsed_ms", error.elapsed_ms);
        jsonAddInt(json, "sd_spi_response", error.response);
        jsonAddInt(json, "sd_spi_disk_result", error.disk_result);
        jsonAddString(json, "sd_spi_phase", error.phase);
    }
#endif
    if (http_details) {
#if AB_STORAGE_HAS_SDCARD
        jsonAddString(json, "edf", status.edf);
        jsonAddString(json, "edf_prefix", status.edf_prefix);
        jsonAddInt(json, "edf_dropped", status.edf_dropped);
        jsonAddInt(json, "edf_errors", status.edf_errors);
        jsonAddInt(json, "edf_post_errors", status.edf_post_errors);
        jsonAddInt(json, "edf_str_records", status.edf_str_records);
        jsonAddInt(json, "edf_pending_str", status.edf_pending_str);
        jsonAddString(json, "edf_identification", status.edf_identification ? "ready" : "missing");
        jsonAddInt(json, "edf_catalog_entries", status.edf_catalog_entries);
        jsonAddInt(json, "edf_catalog_generation", status.edf_catalog_generation);
#else
        jsonAddString(json, "edf", "unsupported");
#endif
        for (const auto &key : ExportSync::destination_keys) {
            String prefix = key.name;
            prefix.toLowerCase();
#if AB_STORAGE_HAS_SDCARD
            const auto &target = status.exports[unsigned(key.id)];
            const char *sync = target.sync;
#else
            const char *sync = "unsupported";
#endif
            jsonAddString(json, (prefix + "_sync").c_str(), sync);
#if AB_STORAGE_HAS_SDCARD
            jsonAddInt(json, (prefix + "_files_uploaded").c_str(), target.files_uploaded);
            jsonAddInt(json, (prefix + "_files_skipped").c_str(), target.files_skipped);
            jsonAddString(json, (prefix + "_error").c_str(), target.error);
#endif
        }
#if AB_STORAGE_HAS_SDCARD
        jsonAddInt(json, "sleephq_import_id", status.sleephq_import_id);
        jsonAddString(json, "sleephq_import_status", status.sleephq_import_status);
#endif
    }
}

template<class Output>
static void appendOxiReadings(Output &json, int spo2, int pulse, float pi, int motion) {
    jsonAddInt(json, "spo2", spo2);
    jsonAddInt(json, "pulse", pulse);
    jsonAddInt(json, "motion", motion);
    char field[40];
    snprintf(field, sizeof(field), ",\"pi_percent\":%.6g", double(pi));
    jsonAppend(json, field);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Oximetry &status,
                              bool http_details = false) {
    const auto &r = status.reading;
    jsonAddString(json, "oxi", oxi_state_name(status.oxi));
    jsonAddUInt32(json, "ble_revision", status.ble_revision);
    jsonAddString(json, "oxi_addr", status.oxi_source);
    jsonAddString(json, "oxi_name", status.oxi_name);
    jsonAddUInt32(json, "oxi_revision", status.inputs_revision);
    jsonAddString(json, "spo2_source", status.origin[OxiMeasurement::OxygenIndex]);
    jsonAddString(json, "pulse_source", status.origin[OxiMeasurement::PulseIndex]);
    jsonAddString(json, "pi_source", status.origin[OxiMeasurement::PiIndex]);
    jsonAddString(json, "motion_source", status.origin[OxiMeasurement::MotionIndex]);
    jsonAppend(json, ",\"ble_links\":[");
    for (size_t i = 0; i < OxiId::BleLinks && *status.ble_links[i]; ++i) {
        jsonAppend(json, i ? ",\"" : "\"");
        jsonAppend(json, status.ble_links[i]);  // Validated hex address.
        jsonAppend(json, "\"");
    }
    jsonAppend(json, "]");
    jsonAddString(json, "feeding", status.feeding ? "yes" : "no");
    appendOxiReadings(json, r.valid ? r.spo2 : -1, r.valid ? r.pulse_bpm : -1, r.pi_percent, r.motion);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Configuration &status,
                              bool http_details = false) {
    jsonAddUInt32(json, "config_revision", status.config_revision);
    jsonAddInt(json, "onboarding_complete", status.onboarding_complete);
    jsonAddString(json, "ui_language", status.ui_language);
    jsonAddString(json, "ui_theme", status.ui_theme);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Report &status,
                              bool http_details = false) {
    jsonAddString(json, "report_source", SleepReport::source_name(status.report_source));
    jsonAddUInt32(json, "report_revision", status.report_revision);
#if AB_STORAGE_HAS_SDCARD
    const auto &jobs = status.report_jobs;
    char archive_id[21];
    snprintf(archive_id, sizeof(archive_id), "%llu", (unsigned long long)status.report_archive_id);
    jsonAddString(json, "report_archive_id", archive_id);
    jsonAddUInt32(json, "report_boot_id", jobs.boot_id);
    jsonAddUInt32(json, "report_last_job", jobs.last_admitted);
    jsonAddUInt32(json, "report_retry_revision", jobs.retry_revision);
    const struct { const char *key; uint32_t slots; } groups[] = {
        {",\"report_ready_jobs\":[", jobs.ready}, {",\"report_pending_jobs\":[", jobs.pending()},
        {",\"report_stale_jobs\":[", jobs.stale}
    };
    for (const auto &group : groups) {
        jsonAppend(json, group.key);
        bool first = true;
        for (size_t i = 0; i < EdfReport::JobList::Capacity; ++i) {
            if (!jobs.ids[i] || !(group.slots & (uint32_t(1) << i))) continue;
            char id[13];
            snprintf(id, sizeof(id), "%s%lu", first ? "" : ",", (unsigned long)jobs.ids[i]);
            jsonAppend(json, id);
            first = false;
        }
        jsonAppend(json, "]");
    }
#endif
    jsonAddUInt32(json, "report_data_revision", status.report_data_revision);
    jsonAddUInt32(json, "report_artifact_revision", status.report_artifact_revision);
    jsonAddUInt32(json, "report_oximetry_revision", status.report_oximetry_revision);
    jsonAddString(json, "report_state", EdfReport::state_name(status.report_state));
    jsonAddString(json, "report_error", status.report_error);
    jsonAddBool(json, "report_available", status.report_available);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Clinical &status,
                              bool http_details = false) {
    jsonAddUInt32(json, "clinical_revision", status.clinical_revision);
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Firmware &status,
                              bool http_details = false) {
    jsonAddUInt32(json, "firmware_repository_revision", status.firmware_repository.revision);
    jsonAddBool(json, "firmware_repository_supported", status.firmware_repository.supported);
    jsonAddBool(json, "firmware_repository_available", status.firmware_repository.available);
    jsonAppend(json, ",\"file_upload\":{");
    appendFirmwareUpload(json, status.file_upload);
    jsonAppend(json, "}");
    jsonAppend(json, ",\"resmed\":{");
    appendResmedOperation(json, status.resmed);
    jsonAppend(json, "}");
}

template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Identity &status,
                              bool http_details = false) {
    appendStatusIdentity(json, status, !http_details);
}

#if AB_WIREGUARD_ENABLED
template<class Output>
static void appendStatusGroup(Output &json, const DeviceStatus::Vpn &status,
                              bool http_details = false) {
    jsonAddString(json, "vpn_mode", aircannect::wireguard_mode_name(status.vpn.mode));
    jsonAddString(json, "vpn_state", aircannect::wireguard_state_name(status.vpn.state));
    jsonAddBool(json, "vpn_default_route", status.vpn.default_route);
    jsonAddInt(json, "vpn_handshake_age", status.vpn.handshake_age_s);
    jsonAddUInt32(json, "vpn_connects", status.vpn.connects);
    jsonAddString(json, "vpn_error", status.vpn.error);
}

#endif

template<class Group>
static Group &publishedStatus() {
    static Group previous;
    return previous;
}

template<class Group, class Output>
static void __attribute__((noinline)) appendReadStatusGroup(Output &json, bool http_details) {
    Group status;
    DeviceStatus::read(status);
    appendStatusGroup(json, status, http_details);
}

template<class Group, class Output>
static void appendSelectedStatusGroup(Output &json, bool published, bool http_details) {
    if (published) appendStatusGroup(json, publishedStatus<Group>(), http_details);
    else appendReadStatusGroup<Group>(json, http_details);
}

template<class Output>
static void appendStatusFields(Output &json, uint16_t fields,
                               bool published = false, bool http_details = false) {
    if (fields & STATUS_THERAPY)
        appendSelectedStatusGroup<DeviceStatus::Therapy>(json, published, http_details);
    if (fields & STATUS_HEALTH)
        appendSelectedStatusGroup<DeviceStatus::Health>(json, published, http_details);
    if (fields & STATUS_STORAGE)
        appendSelectedStatusGroup<DeviceStatus::Storage>(json, published, http_details);
    if (fields & STATUS_OXI)
        appendSelectedStatusGroup<DeviceStatus::Oximetry>(json, published, http_details);
    if (fields & STATUS_CONFIG)
        appendSelectedStatusGroup<DeviceStatus::Configuration>(json, published, http_details);
    if (fields & STATUS_REPORT)
        appendSelectedStatusGroup<DeviceStatus::Report>(json, published, http_details);
    if (fields & STATUS_CLINICAL)
        appendSelectedStatusGroup<DeviceStatus::Clinical>(json, published, http_details);
    if (fields & STATUS_FIRMWARE)
        appendSelectedStatusGroup<DeviceStatus::Firmware>(json, published, http_details);
    if (fields & STATUS_IDENTITY)
        appendSelectedStatusGroup<DeviceStatus::Identity>(json, published, http_details);
#if AB_WIREGUARD_ENABLED
    if (fields & STATUS_VPN)
        appendSelectedStatusGroup<DeviceStatus::Vpn>(json, published, http_details);
#endif
}

static size_t buildStatusJson(char *out, size_t cap) {
    if (!out || cap == 0) return 0;
    out[0] = '\0';
    FixedJson json = {out, cap, 0, false};
    fixedJsonPut(json, '{');
    appendStatusFields(json, STATUS_IDENTITY, false, true);
    appendStatusFields(json, STATUS_ALL & ~STATUS_IDENTITY, false, true);
    fixedJsonPut(json, '}');
    return json.overflow ? 0 : json.len;
}

static const uint32_t STATUS_CACHE_TTL_MS = 500;
// Includes bounded owner strings at the WebUI escape worst case (two bytes)
// including four channel names, export errors, SPI diagnostics and VPN state.
static const size_t STATUS_JSON_MAX = (AB_STORAGE_HAS_SDCARD ? 7296 : 4096) + (AB_WIREGUARD_ENABLED ? 256 : 0);
static String status_cache;
static uint32_t status_cache_built_at = 0;
static uint32_t status_cache_config_revision = 0;

static bool refreshStatusCacheIfNeeded() {
    uint32_t now = millis();
    const uint32_t revision = Config::revision();
    if (status_cache.length() > 0 && status_cache_config_revision == revision &&
        now - status_cache_built_at < STATUS_CACHE_TTL_MS)
        return true;

    // Keep bounded serialization scratch off the AsyncTCP task stack.
    std::unique_ptr<char, decltype(&aircannect::Memory::free)> body(
        static_cast<char *>(aircannect::Memory::alloc_large(STATUS_JSON_MAX)),
        aircannect::Memory::free);
    if (!body) return false;
    size_t len = buildStatusJson(body.get(), STATUS_JSON_MAX);
    if (len == 0) return false;

    if (!status_cache.reserve(len)) return false;
    status_cache = body.get();
    if (status_cache.length() != len) return false;
    status_cache_built_at = millis();
    status_cache_config_revision = revision;
    return true;
}

static void handleStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    if (!refreshStatusCacheIfNeeded()) {
        request->send(503, "application/json", "{\"ok\":false,\"error\":\"status_unavailable\"}");
        return;
    }
    request->send(200, "application/json", status_cache);
}

static void handleCrashStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    CrashDiagnostics::Snapshot crash;
    if (!CrashDiagnostics::snapshot(crash)) {
        request->send(503, "application/json", "{\"error\":\"busy\"}");
        return;
    }

    char body[2048] = {};
    FixedJson json{body, sizeof(body), 0, false};
    fixedJsonPut(json, '{');
    jsonAddString(json, "state", CrashDiagnostics::state_name(crash.state), false);
    jsonAddUInt32(json, "size", crash.size);
    jsonAddUInt32(json, "stored_size", crash.stored_size);
    jsonAddString(json, "error", crash.error == ESP_OK ? "" : esp_err_to_name(crash.error));
    fixedJsonPrintf(json, ",\"summary_available\":%s",
                    crash.summary_available ? "true" : "false");
    if (crash.summary_available) {
        jsonAddString(json, "task", crash.task);
        jsonAddString(json, "reason", crash.reason);
        jsonAddString(json, "elf_sha", crash.elf_sha);
        fixedJsonPrintf(json, ",\"pc\":\"0x%08lx\"", (unsigned long)crash.pc);
        jsonAddUInt32(json, "cause", crash.cause);
        fixedJsonPrintf(json, ",\"exception_address\":\"0x%08lx\"",
                        (unsigned long)crash.exception_address);
        fixedJsonPrintf(json, ",\"backtrace_corrupt\":%s,\"backtrace\":[",
                        crash.backtrace_corrupt ? "true" : "false");
        for (size_t i = 0; i < crash.backtrace_depth; ++i)
            fixedJsonPrintf(json, "%s\"0x%08lx\"", i ? "," : "",
                            (unsigned long)crash.backtrace[i]);
        fixedJsonPut(json, ']');
    }
    fixedJsonPut(json, '}');
    if (json.overflow) {
        request->send(503, "application/json", "{\"error\":\"response_overflow\"}");
        return;
    }

    auto *response = request->beginResponse(200, "application/json", body);
    if (!response) {
        request->send(503, "application/json", "{\"error\":\"allocation_failed\"}");
        return;
    }
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
}




static int saveSettings(const String &body, String &json) {
    if (!CustomSettings::ensure_loaded()) {
        json = "{\"error\":\"settings_metadata_unavailable\"}";
        return 503;
    }

    aircannect::JsonAllocator allocator;
    JsonDocument doc(&allocator);
    if (!parseJsonObject(body, doc)) { json = "{\"error\":\"bad_json\"}"; return 400; }
    auto edits = doc.as<JsonObjectConst>();
    if (edits["changes"].is<JsonObjectConst>() || edits["base"].is<JsonObjectConst>()) {
        const auto base = edits["base"].as<JsonObjectConst>();
        edits = edits["changes"].as<JsonObjectConst>();
        if (!edits.size() || !base["MOP"].is<uint32_t>()) {
            json = "{\"error\":\"bad_json\"}"; return 400;
        }
        for (JsonPairConst change : edits) {
            if (!base[change.key()].is<uint32_t>() || !change.value().is<const char *>()) {
                json = "{\"error\":\"bad_json\"}"; return 400;
            }
        }
        CustomSettings::MetadataLease metadata;
        if (!metadata.acquire()) { json = "{\"error\":\"settings_metadata_unavailable\"}"; return 503; }
        JsonDocument conflicts(&allocator);
        for (JsonPairConst pair : base) {
            const char *tag = pair.key().c_str();
            uint32_t raw = 0;
            if ((!edits[tag].is<const char *>() && strcmp(tag, "MOP")) || !pair.value().is<uint32_t>()) {
                json = "{\"error\":\"bad_json\"}"; return 400;
            }
            if (!ClinicalSettings::read_for_save(metadata, tag, raw)) {
                json = "{\"error\":\"settings_baseline_unavailable\"}"; return 503;
            }
            if (raw != pair.value().as<uint32_t>()) conflicts["current"][tag] = raw;
        }
        if (conflicts.size()) conflicts["error"] = "settings_changed";
        if (conflicts.overflowed()) { json = "{\"error\":\"settings_allocation_failed\"}"; return 503; }
        if (conflicts.size()) {
            serializeJson(conflicts, json);
            return 409;
        }
    }
    struct { int count; String errors; bool lan_changed, mode_failed; } ctx = {0, "", false, false};
    bool parsed = visitStringPairs(edits, [](const char *key, const char *val, void *p) {
        auto *c = (decltype(ctx)*)p;
        if (c->mode_failed) return;
        char *end = nullptr;
        errno = 0;
        int64_t raw = strtoll(val, &end, 10);
        if (end == val || *end != '\0' || errno == ERANGE ||
            raw < INT32_MIN || raw > UINT32_MAX) {
            c->errors += key;
            c->errors += ":invalid_number,";
            return;
        }
        if (CustomSettings::contains(key)) {
            if (CustomSettings::write_raw(key, (uint32_t)raw)) {
                c->count++;
            } else {
                if (!strcmp(key, "MOP")) c->mode_failed = true;
                c->errors += key;
                c->errors += ":fail,";
                Log::logf(CAT_CONFIG, LOG_DEBUG, "AirSense: Custom write #%.3s failed\n", key);
            }
            return;
        }
        if (!ClinicalSettings::known_stock(key)) {
            c->errors += key;
            c->errors += ":unknown,";
            return;
        }
        if (raw < INT16_MIN || raw > UINT16_MAX) {
            c->errors += key;
            c->errors += ":invalid_number,";
            return;
        }
        if (writeSetting(key, (int)raw)) {
            c->count++;
            if (strcmp(key, "LAN") == 0) c->lan_changed = true;
        } else {
            if (!strcmp(key, "MOP")) c->mode_failed = true;
            c->errors += key;
            c->errors += ":fail,";
            Log::logf(CAT_CONFIG, LOG_DEBUG, "AirSense: Stock write #%.3s failed\n", key);
        }
    }, &ctx);
    if (!parsed) {
        json = "{\"error\":\"bad_json\"}";
        return 400;
    }
    int count = ctx.count;
    String errors = ctx.errors;
    if (ctx.lan_changed) CustomSettings::invalidate("LAN write");
    Log::logf(CAT_CONFIG, errors.length() ? LOG_WARN : LOG_INFO,
              "AirSense: Save applied=%d%s%.64s\n", count,
              errors.length() ? " failed=" : "", errors.c_str());

    json = "{";
    jsonAddInt(json, "saved", count, false);
    if (errors.length() > 0) {
        errors.remove(errors.length() - 1);  // trailing comma
        json += ",\"errors\":[";
        jsonQuote(json, errors.c_str());
        json += ']';
    }
    json += '}';
    return 200;
}


class BufferedResponse : public AsyncWebServerResponse {
public:
    void begin(int code, size_t length, const char *type = "application/json") {
        _code = code;
        _contentType = type;
        _contentLength = length;
    }

    void _respond(AsyncWebServerRequest *request) override {
        addHeader("Connection", "close", false);
        _assembleHead(headers_, request->version());
        _state = RESPONSE_HEADERS;
        _ack(request, 0, 0);
    }

    size_t _ack(AsyncWebServerRequest *request, size_t len, uint32_t) override {
        _ackedLength += len;
        size_t written = 0;
        if (_state == RESPONSE_HEADERS) {
            size_t count = request->client()->add(headers_.c_str() + header_offset_,
                                                   headers_.length() - header_offset_);
            header_offset_ += count;
            written += count;
            if (header_offset_ == headers_.length()) _state = RESPONSE_CONTENT;
        }
        if (_state == RESPONSE_CONTENT) {
            while (_sentLength < _contentLength && request->client()->space()) {
                if (buffer_offset_ == buffer_length_) {
                    buffer_length_ = readBody(_sentLength, buffer_, sizeof(buffer_));
                    buffer_offset_ = 0;
                    if (!buffer_length_) {
                        _state = RESPONSE_FAILED;
                        request->client()->close();
                        return written;
                    }
                }
                // Keep generated bytes until TCP has accepted them, even after a zero add.
                size_t count = request->client()->add(buffer_ + buffer_offset_,
                                                       buffer_length_ - buffer_offset_);
                buffer_offset_ += count;
                _sentLength += count;
                written += count;
                if (buffer_offset_ != buffer_length_) break;
            }
            if (_sentLength == _contentLength) _state = RESPONSE_WAIT_ACK;
        }
        _writtenLength += written;
        if (_writtenLength > _ackedLength) request->client()->send();
        if (_state == RESPONSE_WAIT_ACK && _ackedLength >= _writtenLength)
            _state = RESPONSE_END;
        return written;
    }

protected:
    virtual size_t readBody(size_t offset, char *out, size_t capacity) = 0;

private:
    String headers_;
    size_t header_offset_ = 0;
    char buffer_[256];
    size_t buffer_offset_ = 0, buffer_length_ = 0;
};

class CrashResponse : public BufferedResponse {
public:
    explicit CrashResponse(std::unique_ptr<CrashDiagnostics::Dump> dump)
        : dump_(std::move(dump)) {
        begin(200, dump_->size(), "application/octet-stream");
    }

    bool _sourceValid() const override { return bool(dump_); }

protected:
    size_t readBody(size_t offset, char *out, size_t capacity) override {
        return dump_->read(offset, out, capacity);
    }

private:
    std::unique_ptr<CrashDiagnostics::Dump> dump_;
};

static void handleCrashDump(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    const char *error = nullptr;
    auto dump = CrashDiagnostics::open_dump(error);
    if (!dump) {
        int code = 503;
        if (!strcmp(error, "empty") || !strcmp(error, "unsupported")) code = 404;
        if (!strcmp(error, "invalid") || !strcmp(error, "download_active")) code = 409;
        String body = "{";
        jsonAddString(body, "error", error, false);
        body += '}';
        request->send(code, "application/json", body);
        return;
    }

    auto *response = new (std::nothrow) CrashResponse(std::move(dump));
    if (!response) {
        request->send(503, "application/json", "{\"error\":\"allocation_failed\"}");
        return;
    }
    response->addHeader("Content-Disposition", "attachment; filename=\"airbridge-coredump.bin\"");
    response->addHeader("Cache-Control", "no-store");
    response->addHeader("Accept-Ranges", "none");
    request->send(response);
}

class ClinicalResponse : public BufferedResponse {
public:
    explicit ClinicalResponse(ClinicalJobs::Result &&ready) : result(std::move(ready)) {}
    ClinicalJobs::Result result;

    void begin(int code) { BufferedResponse::begin(code, result.length()); }
    bool _sourceValid() const override { return result.available(); }

protected:
    size_t readBody(size_t offset, char *out, size_t capacity) override {
        return result.read(cursor_, offset, out, capacity);
    }

private:
    ClinicalJobs::Cursor cursor_;
};

static void sendReportJob(AsyncWebServerRequest *request, SleepReport::Source source,
                           uint32_t id, bool pending = false) {
    String body = "{";
    const String token = String(SleepReport::source_name(source)) + ':' + String(id);
    jsonAddString(body, "job", token.c_str(), false);
    if (pending) jsonAddBool(body, "pending", true);
    body += '}';
    request->send(202, "application/json", body);
}

static void handleClinicalJob(AsyncWebServerRequest *request, ClinicalJobs::Kind kind,
                              SleepReport::Request report = {}, uint32_t job = 0) {
    if (!checkAuth(request)) return;
    bool write = kind == ClinicalJobs::Kind::Write;
    if (!write && (job || request->hasArg("job"))) {
        ClinicalJobs::Result result;
        int code = ClinicalJobs::poll(job ? job :
            strtoul(request->arg("job").c_str(), nullptr, 10), result);
        if (result.available()) {
            auto *response = new (std::nothrow) ClinicalResponse(std::move(result));
            if (!response) {
                request->send(503, "application/json", "{\"error\":\"settings_allocation_failed\"}");
                return;
            }
            response->begin(code);
            request->send(response);
        } else if (kind == ClinicalJobs::Kind::Report && code == 202) {
            sendReportJob(request, SleepReport::Source::Device, job, true);
        } else {
            request->send(code, "application/json", code == 202 ? "{\"pending\":true}"
                : "{\"error\":\"settings_job_unavailable\"}");
        }
        return;
    }
    uint32_t id = 0;
    String body;
    if (write && !getBody(request, body)) return;
    int profile = ClinicalSettings::CurrentFields;
    if (kind == ClinicalJobs::Kind::Read && (request->hasArg("modes") ||
        request->hasArg("profile_mode") || request->hasArg("fields"))) {
        bool valid = request->arg("modes") == "1";
        profile = ClinicalSettings::OpenProfiles;
        if (request->hasArg("profile_mode") || request->hasArg("fields")) {
            const String mode = request->arg("profile_mode");
            body = request->arg("fields");
            valid = valid && mode.length() && mode.length() <= 2 &&
                strspn(mode.c_str(), "0123456789") == mode.length() &&
                body.length() && body.length() <= ClinicalJobs::MAX_BODY_SIZE && body.length() % 4 == 3;
            if (valid) profile = atoi(mode.c_str());
            for (size_t i = 0; valid && i < body.length(); ++i)
                valid = i % 4 == 3 ? body[i] == ',' : isalnum(static_cast<unsigned char>(body[i]));
        }
        if (!valid) { request->send(400, "application/json", "{\"error\":\"invalid_profile_fields\"}"); return; }
    }
    if (!ClinicalJobs::submit(kind, std::move(body), id, report, profile)) {
        request->send(503, "application/json", "{\"error\":\"settings_busy\"}");
        return;
    }
    if (kind == ClinicalJobs::Kind::Report)
        sendReportJob(request, SleepReport::Source::Device, id);
    else request->send(202, "application/json", "{\"job\":" + String(id) + "}");
}

static void handleGetSettings(AsyncWebServerRequest *request) { handleClinicalJob(request, ClinicalJobs::Kind::Read); }
static void handlePostSettings(AsyncWebServerRequest *request) { handleClinicalJob(request, ClinicalJobs::Kind::Write); }

class ReportResponse : public BufferedResponse {
public:
    ReportResponse(int code, SleepReport::Result &&ready) : result_(std::move(ready)) {
        begin(code, result_.length(), result_.binary() ? "application/octet-stream" : "application/json");
    }

    bool _sourceValid() const override { return result_.available(); }

protected:
    size_t readBody(size_t offset, char *out, size_t capacity) override {
        return result_.read(offset, out, capacity);
    }

private:
    SleepReport::Result result_;
};

static bool reportQueryKeys(AsyncWebServerRequest *request) {
    const char *keys[] = {"source", "action", "view", "day", "period", "job",
                          "revision", "archive_id", "archive", "part", "level", "from_ms", "to_ms", "channels", "publications"};
    const size_t count = request->params();
    if (count > sizeof(keys) / sizeof(keys[0])) return false;
    for (size_t i = 0; i < count; i++) {
        const auto *param = request->getParam(i);
        if (!param || param->isPost() || param->isFile()) return false;
        bool known = false;
        for (const char *key : keys) known |= param->name() == key;
        if (!known) return false;
        for (size_t j = 0; j < i; j++)
            if (request->getParam(j)->name() == param->name()) return false;
    }
    return true;
}

static bool reportNumber(AsyncWebServerRequest *request, const char *key,
                          uint64_t maximum, uint64_t &value) {
    const auto *param = request->getParam(key);
    if (!param) return true;
    uint64_t parsed;
    if (param->value().length() > 20 ||
        !aircannect::parse_uint64_decimal(param->value().c_str(), parsed) ||
        parsed > maximum) return false;
    value = parsed;
    return true;
}


static bool reportJob(AsyncWebServerRequest *request, SleepReport::Source &source,
                       uint32_t &id, bool &qualified) {
    const auto *param = request->getParam("job");
    if (!param || param->value().length() > 17) return false;
    const char *text = param->value().c_str();
    auto tagged = source;
    qualified = true;
    if (!strncmp(text, "device:", 7)) {
        tagged = SleepReport::Source::Device;
        text += 7;
    } else if (!strncmp(text, "edf:", 4)) {
        tagged = SleepReport::Source::Edf;
        text += 4;
    } else qualified = false;
    if ((qualified && request->hasParam("source") && tagged != source) ||
        !aircannect::parse_uint32_decimal(text, id) || !id) return false;
    source = tagged;
    return true;
}

static void sendReportResult(AsyncWebServerRequest *request, SleepReport::Source source,
                             uint32_t id, bool pending = false) {
    SleepReport::Result result;
    const int code = SleepReport::poll(id, result);
    if (result.available()) {
        auto *response = new (std::nothrow) ReportResponse(code, std::move(result));
        if (response) request->send(response);
        else request->send(503, "application/json", "{\"error\":\"report_allocation_failed\"}");
    } else if (code == 202) {
        sendReportJob(request, source, id, pending);
    } else {
        request->send(code, "application/json", code == 409 ? "{\"error\":\"report_inputs_changed\"}"
                                                           : "{\"error\":\"report_job_unavailable\"}");
    }
}

static int reportAdmissionCode(const char *error) {
    return error && (!strcmp(error, "stale_revision") || !strcmp(error, "not_idle")) ? 409 : 503;
}

static String reportErrorBody(const char *error) {
    String body = "{";
    jsonAddString(body, "error", error ? error : "report_busy", false);
    body += '}';
    return body;
}

#if AB_STORAGE_HAS_SDCARD
static void handleReportWindow(AsyncWebServerRequest *request, const EdfReport::Request &local);
#endif

static void handleReport(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    auto invalid = [&]() {
        request->send(400, "application/json", "{\"error\":\"report_invalid_selection\"}");
    };
    if (!reportQueryKeys(request)) { invalid(); return; }

    SleepReport::Source source = SleepReport::default_source();
    if (const auto *param = request->getParam("source")) {
        if (param->value() == "edf") source = SleepReport::Source::Edf;
        else if (param->value() == "device") source = SleepReport::Source::Device;
        else { invalid(); return; }
    }

    const bool scoped = request->hasParam("archive_id");
    uint64_t archive_id = 0;
    if (scoped && (!reportNumber(request, "archive_id", UINT64_MAX, archive_id) || !archive_id)) {
        invalid(); return;
    }
    if (request->hasParam("job")) {
        uint32_t id = 0;
        bool qualified = false;
        if (!reportJob(request, source, id, qualified) ||
            request->params() != (request->hasParam("source") ? 2u : 1u) + scoped ||
            (scoped && source != SleepReport::Source::Edf)) {
            invalid(); return;
        }
        if (scoped) {
            SleepReport::Publication publication;
            SleepReport::get_publication(publication);
            if (archive_id != publication.local.archive_id) {
                request->send(409, "application/json", "{\"error\":\"report_inputs_changed\"}");
                return;
            }
        }
        if (request->method() == HTTP_DELETE) {
            if (source == SleepReport::Source::Device) {
                request->send(405, "application/json", "{\"error\":\"report_device_cancel_unsupported\"}");
            } else if (!qualified) invalid();
            else {
                SleepReport::cancel(id);
                request->send(204);
            }
            return;
        }
        if (request->method() != HTTP_GET) {
            request->send(405, "application/json", "{\"error\":\"report_job_requires_GET\"}");
            return;
        }
        if (source == SleepReport::Source::Device) {
            handleClinicalJob(request, ClinicalJobs::Kind::Report, {}, id);
            return;
        }
        sendReportResult(request, source, id, true);
        return;
    }

    if (request->method() == HTTP_DELETE) { invalid(); return; }

    SleepReport::LocalRequest local;
    if (const auto *param = request->getParam("action")) {
        if (param->value() == "days") local.action = EdfReport::Action::Days;
        else if (param->value() == "reindex") local.action = EdfReport::Action::Reindex;
        else if (param->value() == "window") local.action = EdfReport::Action::Window;
        else if (param->value() == "history") local.action = EdfReport::Action::History;
        else if (param->value() == "oximetry") local.action = EdfReport::Action::Oximetry;
        else if (param->value() == "prepare") local.action = EdfReport::Action::Prepare;
        else if (param->value() != "summary") { invalid(); return; }
    }
    if (const auto *param = request->getParam("view")) {
        if (param->value() == "period") local.view = EdfReport::View::Period;
        else if (param->value() != "day") { invalid(); return; }
    }
    const bool period_view = local.view == EdfReport::View::Period;
    uint64_t day = 0, period = 0, revision = 0;
    if (!reportNumber(request, "day", UINT16_MAX, day) ||
        !reportNumber(request, "period", 5, period) ||
        !reportNumber(request, "revision", UINT32_MAX, revision) ||
        (!period_view && request->hasParam("period"))) {
        invalid(); return;
    }
    local.day = static_cast<uint16_t>(day);
    local.period = SleepReport::period_days(static_cast<uint16_t>(period));
    local.revision = static_cast<uint32_t>(revision);
    if (const auto *selection = request->getParam("publications")) {
        if (local.action != EdfReport::Action::Days) { invalid(); return; }
        if (selection->value() == "selected") local.publications = EdfReport::Request::Selected;
        else if (selection->value() == "night") local.publications = EdfReport::Request::Night;
        else if (selection->value() == "period") local.publications = EdfReport::Request::Period;
        else { invalid(); return; }
    }
    if (local.action == EdfReport::Action::Window || request->hasParam("from_ms") ||
        request->hasParam("to_ms") || request->hasParam("channels")) {
        uint64_t channels = 0;
        if (local.action != EdfReport::Action::Window || !request->hasParam("from_ms") ||
            !reportNumber(request, "from_ms", 9007199254740991ull, local.from_ms) ||
            !reportNumber(request, "to_ms", 9007199254740991ull, local.to_ms) ||
            !reportNumber(request, "channels", EdfReport::WINDOW_CHANNELS, channels)) { invalid(); return; }
        local.channels = channels;
    }
    if (scoped || request->hasParam("archive") || request->hasParam("part")) {
        uint64_t archive = 0, part = 0;
        if (local.action != EdfReport::Action::Oximetry || !reportNumber(request, "archive", UINT32_MAX, archive) ||
            !reportNumber(request, "part", UINT32_MAX, part)) { invalid(); return; }
        local.archive = archive;
        local.archive_id = archive_id;
        local.part = part;
    }
    if (const auto *level = request->getParam("level")) {
        if (local.action != EdfReport::Action::Oximetry || !local.part ||
            (level->value() != "raw" && level->value() != "overview")) { invalid(); return; }
        local.raw = level->value() == "raw";
    }

    if (source == SleepReport::Source::Device) {
        if (local.action != EdfReport::Action::Summary || request->hasParam("revision") ||
            (period_view && request->hasParam("day"))) { invalid(); return; }
        SleepReport::Request device;
        device.view = period_view ? SleepReport::View::Period : SleepReport::View::Day;
        device.selection = static_cast<uint16_t>(period_view ? period : day);
        if (!SleepReport::valid(device)) { invalid(); return; }
        if (request->method() != (period_view ? HTTP_POST : HTTP_GET)) {
            request->send(405, "application/json", period_view
                ? "{\"error\":\"report_period_requires_POST\"}"
                : "{\"error\":\"report_day_requires_GET\"}");
            return;
        }
        handleClinicalJob(request, ClinicalJobs::Kind::Report, device);
        return;
    }

    if (request->method() != (local.action == EdfReport::Action::Reindex ? HTTP_POST : HTTP_GET)) {
        request->send(405, "application/json", local.action == EdfReport::Action::Reindex
            ? "{\"error\":\"report_reindex_requires_POST\"}"
            : "{\"error\":\"report_edf_requires_GET\"}");
        return;
    }
    if (!EdfReport::valid(local)) { invalid(); return; }
#if AB_STORAGE_HAS_SDCARD
    if (local.action == EdfReport::Action::Window) return handleReportWindow(request, local);
#endif
    uint32_t id = 0;
    const char *error = nullptr;
    if (!SleepReport::submit(local, id, &error)) {
        request->send(reportAdmissionCode(error), "application/json", reportErrorBody(error));
        return;
    }
    sendReportResult(request, source, id);
}


static void handleGetConfig(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    Config::Section section = Config::Section::All;
    if (request->hasParam("section") &&
        !Config::parse_section(request->getParam("section")->value().c_str(), section)) {
        request->send(400, "application/json", "{\"error\":\"unknown_section\"}");
        return;
    }

    String json = "{";
    struct { String *json; bool first; } ctx = {&json, true};
    Config::foreach_kv([](const char *key, const String &val, bool sensitive, void *p) {
        auto *c = (decltype(ctx)*)p;
        if (!c->first) *c->json += ',';
        c->first = false;
        jsonAddString(*c->json, key, sensitive ? "" : val.c_str(), false);
    }, &ctx, section);
    json += '}';
    request->send(200, "application/json", json);
}


static void handlePostConfig(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    String body;
    if (!getBody(request, body)) return;
    struct Changes { Config::Update update; int count = 0; } changes;
    String previous_update_url = Config::get().update_url;
    const auto &config = Config::get();
    const String hostname = config.hostname, country = config.wifi_country;
    const String timezone = config.tz, ntp = config.ntp_server;
    const uint8_t mode = config.wifi_mode;
    if (!json_foreach_kv(body, [](const char *key, const char *val, void *p) {
        auto &changes = *static_cast<Changes *>(p);
        if (!changes.update.set_value(key, val)) return;
        changes.count++;
    }, &changes)) {
        request->send(400, "application/json", "{\"error\":\"bad_json\"}");
        return;
    }

    const char *error = nullptr;
    const bool saved = changes.update.save(&error);
    WiFiSetup::request_reconfigure(hostname != config.hostname || country != config.wifi_country ||
        mode != config.wifi_mode, timezone != config.tz || ntp != config.ntp_server);
    if (Config::get().update_url != previous_update_url)
        OtaManager::config_changed();
    if (!saved) {
        String json = "{\"ok\":false";
        jsonAddString(json, "error", error ? error : "nvs_save_failed");
        json += '}';
        request->send(error && strcmp(error, "nvs_save_failed") ? 400 : 500,
                      "application/json", json);
        return;
    }

    String json = "{\"ok\":true,\"saved\":";
    json += String(changes.count);
    json += '}';
    request->send(200, "application/json", json);
}


#if AB_STORAGE_HAS_SDCARD
static void appendExportStatus(String &json, const ExportSync::Destination &target,
                               bool full, uint8_t fields) {
    using namespace ExportSync;
    const auto &status = target.status();
    json += '{';
    jsonAddString(json, "state", ExportSync::state_name(status.state), false);
    if (full) {
        jsonAddBool(json, "configured", target.configured);
        jsonAddBool(json, "enabled", target.enabled);
        jsonAddBool(json, "automatic", target.automatic);
        jsonAddUInt32(json, "files_seen", status.files_seen);
        jsonAddString(json, "current_day", status.current_day);
        jsonAddBool(json, "backlog_known", status.backlog.known);
        char bytes[48];
        snprintf(bytes, sizeof(bytes), ",\"bytes_uploaded\":%llu",
                 static_cast<unsigned long long>(status.bytes_uploaded));
        json += bytes;
    }
    if (fields & EXPORT_META) {
        jsonAddString(json, "name", target.name);
        if (target.has_endpoint) jsonAddString(json, "endpoint", target.endpoint.c_str());
        else if (full) jsonAddString(json, "endpoint", target.name);
        if (target.has_team) {
            jsonAddString(json, "team_id", target.team.c_str());
            jsonAddString(json, "device_id", target.device.c_str());
        }
    }
    if (fields & EXPORT_ACTIONS) {
        jsonAddString(json, "sync_blocked", target.sync_blocked);
        jsonAddString(json, "check_blocked", target.check_blocked);
    }
    if (fields & EXPORT_RUN) {
        jsonAddBool(json, "has_files", status.has_files);
        jsonAddBool(json, "retry_pending", status.retry_pending);
        jsonAddUInt32(json, "retry_at_epoch", status.retry_at_epoch);
        jsonAddString(json, "retry_reason", status.retry_reason);
        jsonAddUInt32(json, "files_uploaded", status.files_uploaded);
        jsonAddUInt32(json, "files_skipped", status.files_skipped);
        jsonAddUInt32(json, "last_sync_epoch", status.last_sync_epoch);
        jsonAddString(json, "error", status.last_error);
    }
    if (fields & EXPORT_ACTIVITY) {
        json += ",\"activity\":{";
        jsonAddString(json, "phase", status.activity.phase, false);
        jsonAddString(json, "wait", status.activity.wait);
        jsonAddString(json, "file", status.activity.file);
        json += '}';
    }
    if (fields & EXPORT_LAST_RUN) {
        const auto &last = status.last_run;
        json += ",\"last_run\":{";
        jsonAddBool(json, "available", last.available, false);
        jsonAddBool(json, "success", last.success);
        jsonAddUInt32(json, "finished_epoch", last.finished_epoch);
        jsonAddUInt32(json, "files_uploaded", last.files_uploaded);
        jsonAddUInt32(json, "files_skipped", last.files_skipped);
        if (target.import_fields.last_attachments()) jsonAddUInt32(json, "files_attached", last.files_attached);
        char bytes[48];
        snprintf(bytes, sizeof(bytes), ",\"bytes_uploaded\":%llu",
                 static_cast<unsigned long long>(last.bytes_uploaded));
        json += bytes;
        if (target.import_fields.uuid) jsonAddString(json, "import_id", last.import_uuid);
        else jsonAddUInt32(json, "import_id", last.import_id);
        jsonAddString(json, "import_status", last.import_status);
        jsonAddString(json, "error", last.error);
        json += '}';
    }
    if (fields & EXPORT_CHECK) {
        jsonAddString(json, "check_state", ExportSync::check_state_name(status.check.state));
        jsonAddString(json, "check_error", status.check.error);
    }
    if ((fields & EXPORT_TEST) && target.test) {
        const auto &test = *target.test;
        json += ",\"test\":{";
        jsonAddUInt32(json, "id", test.id, false);
        jsonAddString(json, "state", ExportSync::check_state_name(test.state));
        jsonAddString(json, "error", test.error);
        if (test.team_id) jsonAddUInt32(json, "team_id", test.team_id);
        json += '}';
    }
    if (fields & EXPORT_BACKLOG) {
        jsonAddString(json, "backlog_state", target.backlog_state);
        jsonAddUInt32(json, "backlog_files", status.backlog.files);
        jsonAddUInt32(json, "backlog_sessions", status.backlog.sessions);
        jsonAddUInt32(json, "backlog_waiting", status.backlog.waiting_sessions);
        jsonAddString(json, "backlog_error", status.backlog.error);
    }
    if ((fields & EXPORT_RUN) && target.has_imports) {
        const auto &imports = target.imports();
        jsonAddUInt32(json, "failed_days", imports.failed_days);
        jsonAddString(json, "first_failed_day", imports.first_failed_day);
        jsonAddUInt32(json, "invalid_journals", imports.invalid_journals);
        jsonAddString(json, "first_invalid_day", imports.first_invalid_day);
        jsonAddUInt32(json, "failed_oximetry_files", imports.failed_oximetry_files);
        jsonAddString(json, "first_failed_oximetry_day", imports.first_failed_oximetry_day);
        jsonAddString(json, "warning", imports.warning());
        const auto &columns = target.import_fields;
        if (columns.uuid) jsonAddString(json, "import_id", imports.import_uuid);
        else jsonAddUInt32(json, "import_id", imports.import_id);
        if (columns.current_attachments()) jsonAddUInt32(json, "files_attached", imports.files_attached);
        if (columns.refusals) {
            jsonAddString(json, "failed_reason", imports.failed_reason);
            jsonAddUInt32(json, "failed_root_files", imports.failed_root_files);
            jsonAddString(json, "first_failed_root", imports.first_failed_root);
            jsonAddString(json, "failed_root_reason", imports.failed_root_reason);
            jsonAddString(json, "failed_oximetry_reason", imports.failed_oximetry_reason);
        }
        if (columns.premium)
            jsonAddBool(json, "oximetry_requires_premium", imports.oximetry_requires_premium);
        jsonAddString(json, "import_status", imports.import_status);
    }
}

static String exportsJson(const ExportSync::Snapshot &snapshot, bool full,
                          const ExportSync::Publication::Fields *delta = nullptr) {
    using namespace ExportSync;
    String json = delta ? "{" : "{\"supported\":true";
    if (full) {
        jsonAddBool(json, "sd_mounted", snapshot.mounted);
        jsonAddBool(json, "idle", snapshot.idle);
        jsonAddBool(json, "online", snapshot.online);
        jsonAddUInt32(json, "config_revision", snapshot.config_revision);
    }
    for (size_t i = 0; i < snapshot.destinations.size(); ++i) {
        const uint8_t fields = delta ? (*delta)[i] : uint8_t(EXPORT_ALL);
        if (!fields) continue;
        const auto id = Engine(i);
        if (json.length() > 1) json += ',';
        String key = engine_name(id);
        key.toLowerCase();
        jsonQuote(json, key.c_str());
        json += ':';
        appendExportStatus(json, snapshot.destinations[i], full, fields);
        json += '}';
    }
    json += '}';
    return json;
}
#endif

static String buildExportsJson(bool full = true) {
#if AB_STORAGE_HAS_SDCARD
    using ExportSync::Snapshot;
    void *memory = aircannect::Memory::alloc_large(sizeof(Snapshot), sizeof(Snapshot) <= 4096);
    if (!memory) return {};
    auto *snapshot = new (memory) Snapshot;
    auto json = snapshot->capture() ? exportsJson(*snapshot, full) : String{};
    snapshot->~Snapshot();
    aircannect::Memory::free(memory);
    return json;
#else
    return "{\"supported\":false}";
#endif
}

static void handleExportStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String json;
#if AB_STORAGE_HAS_SDCARD
    if (request->hasParam("sources")) {
        json = "{\"oximetry_sources\":[";
        OxiSources::Snapshot sources;
        OxiSources::snapshot(sources);
        for (size_t i = 0; i < sources.count; ++i) {
            if (i) json += ',';
            json += '{';
            jsonAddString(json, "id", sources.choices[i].id, false);
            jsonAddString(json, "name", sources.choices[i].name);
            json += '}';
        }
        json += "]}";
    } else
#endif
        json = buildExportsJson();
    if (!json.length()) {
        request->send(503, "application/json", "{\"error\":\"out_of_memory\"}");
        return;
    }
    auto *response = request->beginResponse(200, "application/json", json);
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
}

#if AB_STORAGE_HAS_SDCARD
static void publishExports(bool connected = true) {
    static ExportSync::Publication *last = nullptr;
    if (!connected) {
        if (last) {
            last->~Publication();
            aircannect::Memory::free(last);
            last = nullptr;
        }
        return;
    }
    if (!last) {
        void *memory = aircannect::Memory::alloc_large(sizeof(ExportSync::Publication));
        if (!memory) return;
        last = new (memory) ExportSync::Publication;
    }
    if (!last->refresh()) return;
    publishState(EventTopic::Exports, last->revision, "exports", [&](bool full) {
        return exportsJson(last->snapshot, false, full ? nullptr : &last->fields);
    });
}
#endif

static void handleExportRequest(AsyncWebServerRequest *request, ExportSync::Engine engine) {
    if (!checkAuth(request)) return;
    const String action = request->hasParam("action") ? request->getParam("action")->value() : "sync";
    const char *error = nullptr;
    uint32_t test_id = 0;
    if (action == "sync" || action == "check") {
        ExportSync::request_manual(engine,
            action == "check" ? ExportSync::Action::Check : ExportSync::Action::Sync,
            nullptr, nullptr, &error);
#if AB_STORAGE_HAS_SDCARD
    } else if (action == "test") {
        String body;
        if (!getBody(request, body)) return;
        auto settings = ExportSync::prepare_test(engine);
        if (!settings) {
            request->send(503, "application/json", "{\"ok\":false,\"error\":\"allocation_failed\"}");
            return;
        }
        struct Fields { Config::SectionDraft &settings; bool valid = true; } fields{*settings};
        if (!json_foreach_kv(body, [](const char *key, const char *value, void *ctx) {
            auto &fields = *static_cast<Fields *>(ctx);
            fields.valid = fields.valid && fields.settings.set_value(key, value);
        }, &fields) || !fields.valid) {
            request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_test_settings\"}");
            return;
        }
        test_id = ExportSync::request_test(engine, std::move(settings), error);
#endif
    } else {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid_action\"}");
        return;
    }

    String response = "{";
    jsonAddBool(response, "ok", !error, false);
    if (error) jsonAddString(response, "error", error);
    else jsonAddString(response, "state", "pending");
    if (test_id) jsonAddUInt32(response, "id", test_id);
    response += '}';
    request->send(error ? 409 : 202, "application/json", response);
}


static size_t uploadSize = 0;
static bool uploadOk = false;

typedef enum {
    UPLOAD_NONE,
    UPLOAD_ESP,
} upload_kind_t;

static upload_kind_t uploadKind = UPLOAD_NONE;
static AsyncWebServerRequest *uploadOwner = nullptr;
static size_t uploadNextIndex = 0;
static bool uploadComplete = false;
static bool uploadOwnsUart = false;
static uint32_t uploadLongestUs = 0, uploadLastDataMs = 0, uploadLease = 0;

static void finishUpload(AsyncWebServerRequest *request, bool success,
                         const char *error) {
    if (uploadOwner != request) return;
    const bool owned = OtaManager::owns_upload(uploadLease);
    if (owned && uploadKind == UPLOAD_ESP) OtaManager::abort_image();
    if (!success) {
        uploadOk = false;
        uploadComplete = false;
        uploadKind = UPLOAD_NONE;
    }
    if (owned && uploadOwnsUart && Arbiter::get_state() == SYS_OTA_ESP)
        Arbiter::set_state(SYS_IDLE);
    uploadOwnsUart = false;
    uploadOwner = nullptr;
    if (owned) OtaManager::end_manual_upload(success, error);
}

static bool claimUpload(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return false;
    if (uploadOwner) {
        // More than one file in the owning request is not a firmware image.
        if (uploadOwner == request) uploadOk = false;
        return false;
    }
    uint32_t expected = 0;
    if (request->hasParam("upload_id") &&
        (!aircannect::parse_uint32_decimal(request->getParam("upload_id")->value().c_str(), expected) || !expected)) {
        request->send(400, "application/json", "{\"error\":\"invalid_upload_id\"}");
        return false;
    }
    const char *error = nullptr;
    if (!OtaManager::claim_prepared_upload(uploadLease, &error, expected)) {
        String json = "{\"ok\":false";
        jsonAddString(json, "error", error);
        json += '}';
        request->send(409, "application/json", json);
        Log::logf(CAT_OTA, LOG_WARN, "HTTP upload rejected: %s\n", error);
        return false;
    }
    uploadOwner = request;
    uploadNextIndex = 0;
    uploadLongestUs = 0;
    uploadLastDataMs = millis();
    uploadComplete = false;
    uploadOwnsUart = false;
    request->onDisconnect([request]() {
        if (uploadOwner == request) {
            Log::logf(CAT_OTA, LOG_WARN,
                "HTTP upload disconnected wire=%u callback_max_us=%u idle_ms=%u\n",
                unsigned(uploadNextIndex), unsigned(uploadLongestUs),
                unsigned(millis() - uploadLastDataMs));
            finishUpload(request, false, "upload_disconnected");
        }
    });
    return true;
}

static bool acceptUploadChunk(AsyncWebServerRequest *request, size_t index,
                               size_t len, bool final) {
    if (uploadOwner != request) return false;
    if (uploadComplete || index != uploadNextIndex || len > SIZE_MAX - index) {
        uploadOk = false;
        return false;
    }
    uploadNextIndex += len;
    uploadComplete = final;
    return true;
}

static bool ownsUpload(AsyncWebServerRequest *request) {
    if (uploadOwner == request && OtaManager::owns_upload(uploadLease)) return true;
    const bool expired = uploadOwner == request;
    finishUpload(request, false, "upload_expired");
    request->send(409, "application/json", expired
        ? "{\"error\":\"upload_expired\"}" : "{\"error\":\"prepare_required\"}");
    return false;
}


struct FirmwareUploadRequest {
    uint32_t id;
    bool final;
    bool last;
    uint32_t base;
    uint32_t end;
    uint32_t received;
};

static std::shared_ptr<aircannect::AsyncDeferredResponse::State>
deferResponse(AsyncWebServerRequest *request);

static FileUpload::Result beginFileUpload(AsyncWebServerRequest *request,
                                         const char *name, size_t size, uint32_t &id) {
    if (request->hasParam("repository")) return FileUpload::Result::Unsupported;
    const bool sd = request->hasParam("path");
    const bool bootloader = request->hasParam("bootloader") && request->getParam("bootloader")->value() == "1";
    const String overwrite = request->hasParam("overwrite") ? request->getParam("overwrite")->value() : "0";
    if (overwrite != "0" && overwrite != "1") return FileUpload::Result::InvalidChunk;
    return FileUpload::begin_upload(sd ? FileUpload::Destination::Sd : FileUpload::Destination::Staging,
        sd ? request->getParam("path")->value().c_str() : name, size, id, bootloader, overwrite == "1");
}

static void handleFirmwareBody(AsyncWebServerRequest *request, uint8_t *data,
                               size_t len, size_t index, size_t total) {
    if (request->getResponse() || !checkAuth(request)) return;
    if (total > FileUpload::MAX_CHUNK_BYTES || index > total ||
        (!len && total) || len > total - index || !request->hasParam("offset") ||
        !request->hasParam("final")) {
        request->send(400, "application/json", "{\"error\":\"invalid_chunk\"}");
        return;
    }
    auto *input = static_cast<FirmwareUploadRequest *>(request->_tempObject);
    if (!input && !index) {
        uint32_t offset = 0, id = 0, size = 0;
        const String last = request->getParam("final")->value();
        if (!aircannect::parse_uint32_decimal(request->getParam("offset")->value().c_str(), offset) ||
            offset > FileUpload::MAX_FILE_BYTES - total ||
            (last != "0" && last != "1") ||
            (!total && (last != "1" || request->hasParam("id"))) ||
            (request->hasParam("id") && !aircannect::parse_uint32_decimal(
                request->getParam("id")->value().c_str(), id))) {
            request->send(400, "application/json", "{\"error\":\"invalid_chunk\"}");
            return;
        }
        FileUpload::Status upload;
        if (id && !FileUpload::copy_status(id, upload)) {
            request->send(409, "application/json", "{\"error\":\"unknown_id\"}");
            return;
        }
        if (total > (id ? upload.chunk_bytes : FileUpload::INITIAL_CHUNK_BYTES)) {
            request->send(400, "application/json", "{\"error\":\"invalid_chunk\"}");
            return;
        }
        if (!id && (offset || (!request->hasParam("name") && !request->hasParam("path")) ||
            !request->hasParam("size") ||
            !aircannect::parse_uint32_decimal(request->getParam("size")->value().c_str(), size) ||
            (!total && size) ||
            (!size && (!request->hasParam("path") || total || last != "1")))) {
            request->send(400, "application/json", "{\"error\":\"invalid_source\"}");
            return;
        }
        input = static_cast<FirmwareUploadRequest *>(calloc(1, sizeof(*input)));
        if (!input) {
            request->send(503, "application/json", "{\"error\":\"no_memory\"}");
            return;
        }
        request->_tempObject = input;
        input->id = id;
        input->last = last == "1";
        input->base = offset;
        input->end = offset + total;
        if (!id) {
            const auto result = beginFileUpload(request,
                request->hasParam("name") ? request->getParam("name")->value().c_str() : "",
                size, input->id);
            if (result != FileUpload::Result::Accepted) {
                String json = "{\"ok\":false";
                jsonAddString(json, "error", FileUpload::result_name(result));
                json += '}';
                request->send(409, "application/json", json);
                return;
            }
        }
        request->onDisconnect([request]() {
            const auto *pending = static_cast<FirmwareUploadRequest *>(request->_tempObject);
            if (!pending) return;
            const auto *response = request->getResponse();
            if (!pending->final || (!pending->last && (!response || !response->_finished())))
                FileUpload::cancel_input(pending->id);
        });
    }
    if (!input || input->received != index || input->end != input->base + total) {
        if (input) FileUpload::cancel_input(input->id);
        request->send(400, "application/json", "{\"error\":\"invalid_chunk\"}");
        return;
    }
    const bool complete = index + len == total;
    const auto result = FileUpload::submit_chunk(input->id, input->base + index,
        data, len, input->last && complete);
    if (result != FileUpload::Result::Accepted) {
        FileUpload::cancel_input(input->id);
        FileUpload::Status upload;
        const char *error = FileUpload::copy_status(input->id, upload) && upload.error[0]
            ? upload.error : FileUpload::result_name(result);
        String json = "{\"ok\":false";
        jsonAddString(json, "error", error);
        json += '}';
        request->send(409, "application/json", json);
        return;
    }
    input->received += len;
    input->final = complete;
}

static void handleUploadDone(AsyncWebServerRequest *request) {
    if (request->getResponse() || !checkAuth(request)) return;
    if (request->multipart()) {
        request->send(415, "application/json", "{\"error\":\"unsupported_media_type\"}");
        return;
    }
    if (!request->_tempObject && request->hasParam("path") && request->hasParam("size") &&
        request->getParam("size")->value() == "0") {
        handleFirmwareBody(request, nullptr, 0, 0, 0);
        if (request->getResponse()) return;
    }
    const auto *input = static_cast<FirmwareUploadRequest *>(request->_tempObject);
    if (!input || !input->id || !input->final) {
        request->send(400, "application/json", "{\"error\":\"upload_incomplete\"}");
        return;
    }
    FileUpload::Status upload;
    if (!FileUpload::copy_status(input->id, upload)) {
        request->send(409, "application/json", "{\"error\":\"unknown_id\"}");
        return;
    }
    String json = "{\"ok\":true";
    jsonAddInt(json, "upload_id", input->id);
    jsonAddInt(json, "written", input->end);
    jsonAddInt(json, "chunk_bytes", upload.chunk_bytes);
    json += input->last ? ",\"complete\":true" : ",\"complete\":false";
    json += '}';
    const auto deferred = deferResponse(request);
    if (!deferred) { FileUpload::cancel_input(input->id); return; }
    const auto result = FileUpload::when_drained(input->id, input->end,
        [deferred, json](bool success, const char *error) {
            if (deferred->cancelled()) return;
            String body = json;
            if (!success) {
                body = "{\"ok\":false";
                jsonAddString(body, "error", error);
                body += '}';
            }
            deferred->publish(std::unique_ptr<AsyncWebServerResponse>(new(std::nothrow)
                AsyncBasicResponse(success ? 202 : 409, "application/json", body)));
        });
    if (result != FileUpload::Result::Accepted) {
        FileUpload::cancel_input(input->id);
        deferred->publish(std::unique_ptr<AsyncWebServerResponse>(new(std::nothrow)
            AsyncBasicResponse(409, "application/json", "{\"error\":\"upload_not_owned\"}")));
    }
}


class LiveResponse : public BufferedResponse {
public:
    ~LiveResponse() override { aircannect::Memory::free(samples_); }

    bool prepare(uint16_t since) {
        samples_ = static_cast<LiveWebConsumer::Sample *>(aircannect::Memory::alloc_large(
            LiveWebConsumer::HISTORY_CAPACITY * sizeof(*samples_)));
        if (!samples_) return false;

        count_ = LiveWebConsumer::get_samples(samples_, LiveWebConsumer::HISTORY_CAPACITY,
                                               since, &sequence_);
        oxi_reading_t reading;
        OxiArbiter::snapshot(reading);
        spo2_ = reading.valid ? reading.spo2 : -1;
        pulse_ = reading.valid ? reading.pulse_bpm : -1;
        active_ = LiveWebConsumer::is_active();

        char token[128];
        size_t length = 0;
        for (uint16_t part = 0; part < count_ + 2; part++)
            length += formatPart(part, token, sizeof(token));
        BufferedResponse::begin(200, length);
        return true;
    }

    bool _sourceValid() const override { return samples_ != nullptr; }

protected:
    size_t readBody(size_t, char *out, size_t capacity) override {
        size_t written = 0;
        while (written < capacity && part_ < count_ + 2) {
            char token[128];
            size_t length = formatPart(part_, token, sizeof(token));
            size_t count = min(capacity - written, length - part_offset_);
            memcpy(out + written, token + part_offset_, count);
            written += count;
            part_offset_ += count;
            if (part_offset_ == length) { part_++; part_offset_ = 0; }
        }
        return written;
    }

private:
    size_t formatPart(uint16_t part, char *out, size_t capacity) const {
        if (part == 0) {
            return snprintf(out, capacity,
                "{\"seq\":%u,\"rate\":25,\"active\":\"%s\",\"spo2\":%d,\"pulse\":%d,\"samples\":[",
                sequence_, active_ ? "yes" : "no", spo2_, pulse_);
        }
        if (part <= count_) {
            const auto &sample = samples_[part - 1];
            return snprintf(out, capacity, "%s[%d,%d,%d]", part == 1 ? "" : ",",
                            sample.mkp, sample.rfl, sample.lyk);
        }
        memcpy(out, "]}", 2);
        return 2;
    }

    LiveWebConsumer::Sample *samples_ = nullptr;
    uint16_t count_ = 0, sequence_ = 0, part_ = 0;
    size_t part_offset_ = 0;
    int16_t spo2_ = -1, pulse_ = -1;
    bool active_ = false;
};

static void handleLive(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    uint16_t since = 0;
    if (request->hasArg("since"))
        since = (uint16_t)request->arg("since").toInt();

    auto *response = new (std::nothrow) LiveResponse;
    if (!response || !response->prepare(since)) {
        delete response;
        request->send(503, "application/json", "{\"error\":\"live_allocation_failed\"}");
        return;
    }
    request->send(response);
}


static void appendOxiInputs(String &json, const DeviceStatus::Oximeters &devices) {
    jsonAddUInt32(json, "oxi_revision", devices.status.inputs_revision, false);
    jsonAddBool(json, "custom", devices.custom);
    json += ",\"sources\":[";
    for (size_t i = 0; i < devices.count; ++i) {
        const auto &row = devices.inputs[i];
        if (i) json += ',';
        json += '{';
        jsonAddString(json, "id", row.id, false);
        jsonAddString(json, "name", row.name);
        jsonAddBool(json, "online", row.online);
        jsonAddInt(json, "known", row.channels.known);
        jsonAddInt(json, "supported", row.channels.supported);
        jsonAddInt(json, "selected", row.selected);
        json += ",\"rank\":[";
        for (unsigned j = 0; j < OxiMeasurement::Count; ++j) {
            if (j) json += ',';
            json += unsigned(row.rank[j]);
        }
        json += ']';
        const auto &m = row.sample;
        appendOxiReadings(json, m.oxygen, m.pulse, m.pi, m.motion);
        json += '}';
    }
    json += ']';
}

static void appendBleDevices(String &json, const DeviceStatus::Oximeters &devices) {
    const auto &status = devices.status;
    jsonAddString(json, "state", oxi_state_name(status.oxi));
    jsonAddString(json, "feeding", status.feeding ? "yes" : "no");
    const auto &r = status.reading;
    appendOxiReadings(json, r.valid ? r.spo2 : -1, r.valid ? r.pulse_bpm : -1, r.pi_percent, r.motion);
    jsonAddString(json, "auto_start", devices.auto_start ? "yes" : "no");
    json += ",\"devices\":[";
    for (int i = 0; i < devices.scan_count; i++) {
        const auto &dev = devices.scans[i];
        if (i > 0) json += ',';
        json += '{';
        jsonAddString(json, "addr", dev.addr, false);
        jsonAddString(json, "name", dev.name.c_str());
        jsonAddInt(json, "rssi", dev.rssi);
        json += '}';
    }
    json += "],\"known\":[";
    for (int i = 0; i < devices.known_count; i++) {
        const auto &known = devices.known[i];
        if (i > 0) json += ',';
        json += '{';
        jsonAddString(json, "addr", known.addr, false);
        jsonAddString(json, "name", known.name);
        jsonAddBool(json, "autoconnect", known.autoconnect);
        if (known.supports_recordings) jsonAddBool(json, "recordings", known.recordings);
        json += '}';
    }
    json += ']';
}

static void handleBleStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    const bool readings = request->hasArg("live");
    DeviceStatus::Oximeters devices;
    if (!DeviceStatus::read(devices, readings)) {
        request->send(503, "application/json", "{\"error\":\"oxi_status_failed\"}");
        return;
    }
    String json = "{";
    appendOxiInputs(json, devices);
    if (!readings) appendBleDevices(json, devices);
    json += '}';
    request->send(200, "application/json", json);
}

static void handleBleAction(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    String body;
    if (!getBody(request, body)) return;
    String action, addr, enabled;
    struct { String *action; String *addr; String *enabled; } ctx = {&action, &addr, &enabled};
    if (!json_foreach_kv(body, [](const char *key, const char *val, void *p) {
        auto *c = (decltype(ctx)*)p;
        if (strcmp(key, "action") == 0) *c->action = val;
        else if (strcmp(key, "addr") == 0) *c->addr = val;
        else if (strcmp(key, "enabled") == 0) *c->enabled = val;
    }, &ctx)) {
        request->send(400, "application/json", "{\"error\":\"bad_json\"}");
        return;
    }

    String result = "unknown action";
    bool ok = false;

    if (action == "scan") {
        OxiBle::start_scan();
        result = "scan started";
        ok = true;
    } else if (action == "stop_scan") {
        OxiBle::stop_scan();
        result = "scan stopped";
        ok = true;
    } else if (action == "connect") {
        if (addr.length() > 0) {
            OxiBle::connect(addr.c_str());
        } else {
            OxiBle::connect(nullptr);
        }
        result = "connecting";
        ok = true;
    } else if (action == "autoconnect" || action == "recordings") {
        if (enabled != "true" && enabled != "false") {
            request->send(400, "application/json", "{\"error\":\"enabled must be true or false\"}");
            return;
        }
        ok = action == "recordings" ? OxiBle::set_recordings(addr.c_str(), enabled == "true")
                                    : OxiBle::set_autoconnect(addr.c_str(), enabled == "true");
        result = ok ? (action == "recordings" ? "history setting saved" : "autoconnect saved")
                    : "unknown sensor or settings write failed";
    } else if (action == "disconnect") {
        OxiBle::disconnect();
        result = "disconnected";
        ok = true;
    } else if (action == "enable") {
        OxiBle::enable();
        result = "oximetry enabled";
        ok = true;
    } else if (action == "disable") {
        OxiBle::disable();
        result = "oximetry disabled";
        ok = true;
    } else if (action == "start_feed") {
        OxiArbiter::start_feed();
        result = "feeding started";
        ok = true;
    } else if (action == "stop_feed") {
        OxiArbiter::stop_feed();
        result = "feeding stopped";
        ok = true;
    } else if (action == "delete_bond") {
        if (addr.length() > 0) {
            OxiBle::request_remove_known(addr.c_str());
            result = "queued";
            ok = true;
        } else {
            result = "no address specified";
            ok = true;
        }
    } else if (action == "delete_all_bonds") {
        OxiBle::request_clear_all_known();
        result = "queued";
        ok = true;
    }

    String json = "{";
    jsonAddBool(json, "ok", ok, false);
    jsonAddString(json, "result", result.c_str());
    json += '}';
    request->send(200, "application/json", json);
}


extern void dispatch_command(const char *line, String &response);

using aircannect::AsyncDeferredResponse;

static std::shared_ptr<AsyncDeferredResponse::State> deferResponse(AsyncWebServerRequest *request) {
    auto state = std::shared_ptr<AsyncDeferredResponse::State>(new(std::nothrow) AsyncDeferredResponse::State);
    auto *response = state ? new(std::nothrow) AsyncDeferredResponse(state) : nullptr;
    if (!response) {
        request->send(503);
        return nullptr;
    }
    request->client()->setRxTimeout(0);
    request->send(response);
    return state;
}

struct WebCommand {
    std::shared_ptr<AsyncDeferredResponse::State> response;
    uart_transaction_t *transaction = nullptr;
    bool refresh_therapy = false;
};
static WebCommand web_commands[4];
static SemaphoreHandle_t command_mutex = nullptr;

static void queueWebCommand(AsyncWebServerRequest *request, const String &cmd) {
    if (!command_mutex || xSemaphoreTake(command_mutex, 0) != pdTRUE) {
        request->send(503, "application/json", "{\"ok\":false,\"error\":\"command_busy\"}");
        return;
    }
    WebCommand *slot = nullptr;
    for (auto &pending : web_commands) if (!pending.transaction) { slot = &pending; break; }
    auto *transaction = slot ? Arbiter::begin_cmd(cmd.c_str(), CMD_SRC_TCP,
                                                  CMD_PRIO_NORMAL, uint16_t(128)) : nullptr;
    if (transaction) {
        slot->response = deferResponse(request);
        if (!slot->response) {
            xSemaphoreGive(command_mutex);
            Arbiter::cancel_transaction(transaction);
            return;
        }
        slot->transaction = transaction;
        slot->refresh_therapy = cmd.startsWith("P S #ROP ") || cmd.startsWith("P S #WUP ");
    }
    xSemaphoreGive(command_mutex);
    if (!transaction)
        request->send(503, "application/json", "{\"ok\":false,\"error\":\"command_unavailable\"}");
}

static void serviceWebCommands() {
    if (!command_mutex) return;
    for (auto &slot : web_commands) {
        if (xSemaphoreTake(command_mutex, 0) != pdTRUE) return;
        if (!slot.transaction || (!slot.response->cancelled() &&
            !Arbiter::transaction_done(slot.transaction) &&
            !Arbiter::transaction_expired(slot.transaction))) {
            xSemaphoreGive(command_mutex);
            continue;
        }
        WebCommand pending = std::move(slot);
        slot.transaction = nullptr;
        xSemaphoreGive(command_mutex);

        const bool connected = !pending.response->cancelled();
        char response[128] = {};
        uint16_t length = sizeof(response);
        bool ok = false;
        Arbiter::VarReadTrace trace;
        if (connected && Arbiter::transaction_done(pending.transaction)) {
            ok = Arbiter::finish_cmd(pending.transaction, response, &length, nullptr, &trace);
        } else {
            Arbiter::cancel_transaction(pending.transaction);
            length = 0;
            trace.outcome = "deadline";
        }
        if (!connected) continue;

        if (ok && pending.refresh_therapy) AirSenseState::request_refresh();
        String json = "{";
        jsonAddBool(json, "ok", ok, false);
        if (!ok)
            jsonAddString(json, "error", strcmp(trace.outcome, "ok") ? trace.outcome : "command_failed");
        if (length) jsonAddString(json, "response", response);
        json += '}';
        pending.response->publish(std::unique_ptr<AsyncWebServerResponse>(
            new(std::nothrow) AsyncBasicResponse(200, "application/json", json)));
    }
}

static void handleCmd(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;

    String body;
    if (!getBody(request, body)) return;
    aircannect::JsonAllocator allocator;
    JsonDocument doc(&allocator);
    if (!parseJsonObject(body, doc) || !doc["cmd"].is<const char *>()) {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"missing cmd\"}");
        return;
    }
    String cmd = doc["cmd"].as<const char *>();
    if (!cmd.startsWith("$")) {
        queueWebCommand(request, cmd);
        return;
    }

    String json = "{";
    String response;
    dispatch_command(cmd.c_str() + 1, response);
    response.trim();
    jsonAddBool(json, "ok", true, false);
    jsonAddString(json, "response", response.c_str());
    json += '}';
    request->send(200, "application/json", json);
}


static void handleFlashStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    DeviceStatus::Firmware status;
    DeviceStatus::read(status);
    String json = "{";
    appendResmedOperation(json, status.resmed);
    json += '}';
    request->send(200, "application/json", json);
}


static void handleFlashStart(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String body;
    if (!getBody(request, body)) return;

    aircannect::JsonAllocator allocator;
    JsonDocument doc(&allocator);
    if (!parseJsonObject(body, doc)) {
        request->send(400, "application/json", "{\"error\":\"bad_json\"}");
        return;
    }

    const char *action = doc["action"] | "";
    if (*action) {
        const char *error = "invalid_action";
        bool accepted = false;
        if (!strcmp(action, "dump")) accepted = ResmedOta::start_dump(&error);
        else if (!strcmp(action, "confirm_dump")) {
            if (strcmp(doc["confirm"] | "", "INSTALL_PATCHED_BOOTLOADER"))
                error = "confirmation_required";
            else accepted = ResmedOta::confirm_dump(doc["id"] | uint32_t(0), &error);
        }
        String json = "{";
        jsonAddBool(json, "ok", accepted, false);
        if (!accepted) jsonAddString(json, "error", error);
        json += '}';
        request->send(accepted ? 202 : 409, "application/json", json);
        return;
    }

    ResmedOta::InstallRequest install;
    const char *path = doc["path"] | "";
    const char *block = doc["block"] | "";
    if (strlen(path) >= sizeof(install.path) || strlen(block) >= sizeof(install.block)) {
        request->send(400, "application/json", "{\"error\":\"invalid_source\"}");
        return;
    }
    strcpy(install.path, path);
    strcpy(install.block, block);
    install.upload_id = doc["upload_id"] | uint32_t(0);
    install.flash_blx = doc["flash_blx"] | false;
    install.force_blx = doc["force_blx"] | false;
    install.preserve_settings = doc["preserve_settings"] | true;
    const char *error = nullptr;
    const bool accepted = ResmedOta::start_install(install, &error);
    String json = "{";
    jsonAddBool(json, "ok", accepted, false);
    if (!accepted) jsonAddString(json, "error", error);
    json += '}';
    request->send(accepted ? 202 : 409, "application/json", json);
}

#if AB_STORAGE_HAS_SDCARD
static void handleStorage(AsyncWebServerRequest *request, StorageBrowser::Kind kind,
                          bool repository = false);
#endif

static void handleFirmwareRepository(AsyncWebServerRequest *request) {
#if AB_STORAGE_HAS_SDCARD
    handleStorage(request, StorageBrowser::Kind::List, true);
#else
    if (!checkAuth(request)) return;
    request->send(200, "application/json", "{\"supported\":false,\"ready\":false,\"entries\":[]}");
#endif
}

static void handleFirmwareRepositoryRefresh(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String body;
    if (!getBody(request, body)) return;
    aircannect::JsonAllocator allocator;
    JsonDocument doc(&allocator);
    if (!parseJsonObject(body, doc) || strcmp(doc["action"] | "", "refresh") != 0) {
        request->send(400, "application/json", "{\"error\":\"invalid_action\"}");
        return;
    }
    ResmedFirmwareRepository::request_refresh();
    request->send(202, "application/json", "{\"ok\":true}");
}


static void handleFlashCancel(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    ResmedOta::cancel();
    FileUpload::Status upload;
    FileUpload::get_status(upload);
    FileUpload::cancel(upload.id);
    request->send(200, "application/json", "{\"ok\":true}");
}



// ESP32 OTA
static void abortEspOtaUpload(AsyncWebServerRequest *request) {
    if (uploadOwner != request) return;
    if (OtaManager::owns_upload(uploadLease)) OtaManager::abort_image();
    uploadOk = false;
    // Keep the request reservation until completion or disconnect.
}

static void handleEspOtaChunk(AsyncWebServerRequest *request, const String& filename,
                               size_t index, uint8_t *data, size_t len, bool final) {
    if (request->isSent()) return;
    const uint32_t started = micros();
    if (index == 0) {
        if (!claimUpload(request)) return;
        request->client()->setRxTimeout(OtaManager::UploadIdleSeconds);
        Log::logf(CAT_OTA, LOG_DEBUG, "ESP OTA start: %s\n", filename.c_str());
        uploadKind = UPLOAD_ESP;
        uploadSize = 0;
        uploadOk = false;

        uploadOwnsUart = true;
        Arbiter::set_state(SYS_OTA_ESP);
        uploadOk = true;
    }

    if (!ownsUpload(request)) return;
    if (!acceptUploadChunk(request, index, len, final)) return;
    uploadLastDataMs = millis();
    if (uploadKind == UPLOAD_ESP && uploadOk && len > 0) {
        if (!OtaManager::write_image(index, data, len)) {
            uploadLongestUs = std::max(uploadLongestUs, uint32_t(micros() - started));
            abortEspOtaUpload(request);
            return;
        }
        uploadSize = OtaManager::image_status().bytes;
    }

    uploadLongestUs = std::max(uploadLongestUs, uint32_t(micros() - started));
    if (final && uploadOk) {
        Log::logf(CAT_OTA, LOG_DEBUG, "ESP OTA upload complete: %u bytes callback_max_us=%u\n",
                  uploadSize, unsigned(uploadLongestUs));
    }
}

static void handleEspOtaDone(AsyncWebServerRequest *request) {
    if (request->isSent()) return;
    if (!checkAuth(request)) {
        finishUpload(request, false, "upload_unauthorized");
        return;
    }
    if (!ownsUpload(request)) return;
    const uint32_t started = micros();

    bool ok = false;
    if (OtaManager::owns_upload(uploadLease) && uploadComplete && uploadKind == UPLOAD_ESP && uploadOk)
        ok = OtaManager::finish_image();
    const auto &image = OtaManager::image_status();
    const char *error = image.error ? image.error : "invalid firmware image";
    if (ok)
        Log::logf(CAT_OTA, LOG_INFO, "ESP OTA OK, boot set to '%s'\n", image.partition);

    String json = "{";
    jsonAddString(json, "ok", ok ? "true" : "false", false);
    if (!ok) jsonAddString(json, "error", error);
    jsonAddInt(json, "size", image.bytes);
    jsonAddInt(json, "wire_size", image.wire_bytes);
    jsonAddString(json, "encoding", OtaImage::encoding_name(image.encoding));
    if (image.partition[0]) jsonAddString(json, "partition", image.partition);

    uploadLongestUs = std::max(uploadLongestUs, uint32_t(micros() - started));
    Log::logf(CAT_OTA, LOG_INFO,
        "HTTP upload finished ok=%u wire=%u callback_max_us=%u idle_ms=%u\n",
        unsigned(ok), unsigned(uploadNextIndex), unsigned(uploadLongestUs),
        unsigned(millis() - uploadLastDataMs));
    finishUpload(request, ok, ok ? nullptr : error);
    uploadKind = UPLOAD_NONE;

    json += '}';
    request->send(200, "application/json", json);
}

static String buildOtaStatus(const OtaManager::Status &status, bool full) {
    String json = "{";
    json.reserve(full ? 640 : 320);
    jsonAddString(json, "state", OtaManager::state_name(status.state), false);
    jsonAddUInt32(json, "revision", status.revision);
    jsonAddUInt32(json, "boot_id", status.boot_id);
    jsonAddString(json, "running_partition", status.running_partition);
    const auto &upload = status.upload;
    if (upload.id) {
        jsonAddUInt32(json, "upload_id", upload.id);
        jsonAddString(json, "upload_partition", upload.partition);
        jsonAddBool(json, "upload_ready", upload.ready);
        if (full && upload.ready) {
            jsonAddInt(json, "upload_size", upload.size);
            jsonAddInt(json, "upload_wire_size", upload.wire_size);
            jsonAddString(json, "upload_encoding", OtaImage::encoding_name(upload.encoding));
        }
    }
    jsonAddUInt32(json, "release_notes_id", status.release_notes_id);
    jsonAddBool(json, "version_comparable", status.version_comparable);
    jsonAddBool(json, "release_installable", status.release_installable);
    jsonAddBool(json, "upload_preparing", status.upload_preparing);
    jsonAddBool(json, "upload_prepared", status.upload_prepared);
    jsonAddBool(json, "waiting_for_export", status.waiting_for_export);
    jsonAddString(json, "check_blocked", status.check_blocked ? status.check_blocked : "");
    jsonAddString(json, "upload_blocked", status.upload_blocked ? status.upload_blocked : "");
    if (status.state == OtaManager::State::Installing ||
        status.state == OtaManager::State::Rebooting) {
        jsonAddInt(json, "progress", status.progress);
        jsonAddInt(json, "bytes", status.bytes);
        jsonAddInt(json, "total_size", status.total_size);
    }
    else if (status.blocked && status.state != OtaManager::State::Busy &&
             status.state != OtaManager::State::Checking)
        jsonAddString(json, "blocked", status.blocked);
    if (full) {
        jsonAddString(json, "version", airbridge_version());
        jsonAddUInt32(json, "uptime", millis() / 1000);
        jsonAddString(json, "release_target", AB_OTA_RELEASE_TARGET);
        json += ",\"upload_encodings\":[\"auto\",\"plain\",\"zlib\"]";
        if (status.state != OtaManager::State::Installing &&
            status.state != OtaManager::State::Rebooting) {
            jsonAddInt(json, "bytes", status.bytes);
            jsonAddInt(json, "total_size", status.total_size);
        }
        jsonAddInt(json, "last_check_age_ms", status.last_check_age_ms);
    }
    if (status.update_version[0]) jsonAddString(json, "update_version", status.update_version);
    if (status.state == OtaManager::State::Error) jsonAddString(json, "error", status.error);
    json += '}';
    return json;
}

static void sendOtaStatus(AsyncWebServerRequest *request, int status_code) {
    OtaManager::Status status;
    if (!OtaManager::get_status(status)) {
        request->send(503, "application/json", "{\"error\":\"ota_status_busy\"}");
        return;
    }
    request->send(status_code, "application/json", buildOtaStatus(status, true));
}

static void publishOta() {
    publishState(EventTopic::Ota, OtaManager::revision() + 1, "ota", [](bool) {
        OtaManager::Status status;
        return OtaManager::get_status(status) ? buildOtaStatus(status, false) : String();
    });
}

static void publishWifi() {
    const uint32_t revision = WiFiSetup::revision();
    publishState(EventTopic::Wifi, revision + 1, "wifi", [revision](bool) {
        String json = "{";
        jsonAddUInt32(json, "revision", revision, false);
        json += '}';
        return json;
    });
}

static void handleOtaStatus(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    sendOtaStatus(request, 200);
}

class ReleaseNotesResponse : public BufferedResponse {
public:
    explicit ReleaseNotesResponse(std::shared_ptr<const OtaManager::ReleaseNotes> notes)
        : notes_(std::move(notes)) {
        begin(200, notes_->size, "text/markdown; charset=utf-8");
        addHeader("Cache-Control", "no-store");
        addHeader("X-Content-Type-Options", "nosniff");
    }

    bool _sourceValid() const override { return bool(notes_); }

protected:
    size_t readBody(size_t offset, char *out, size_t capacity) override {
        if (offset >= notes_->size) return 0;
        const size_t count = min(capacity, notes_->size - offset);
        memcpy(out, notes_->text + offset, count);
        return count;
    }

private:
    std::shared_ptr<const OtaManager::ReleaseNotes> notes_;
};

static void handleOtaReleaseNotes(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    uint32_t id = 0;
    if (!request->hasParam("id") ||
        !aircannect::parse_uint32_decimal(request->getParam("id")->value().c_str(), id) || !id) {
        request->send(400, "text/plain", "invalid release notes id");
        return;
    }
    auto notes = OtaManager::release_notes(id);
    if (!notes) {
        request->send(404, "text/plain", "release notes unavailable");
        return;
    }
    auto response = new(std::nothrow) ReleaseNotesResponse(std::move(notes));
    if (!response) request->send(503, "text/plain", "release notes response unavailable");
    else request->send(response);
}

static void handleOtaRequest(AsyncWebServerRequest *request, bool install) {
    if (!checkAuth(request)) return;
    const char *error = nullptr;
    const auto *url = install && request->hasParam("url") ? request->getParam("url") : nullptr;
    bool accepted = install ? OtaManager::request_install(&error, url ? url->value().c_str() : nullptr)
                            : OtaManager::request_check(&error);
    if (accepted) sendOtaStatus(request, 202);
    else {
        String json = "{";
        jsonAddString(json, "error", error, false);
        json += '}';
        request->send(409, "application/json", json);
    }
}

static void handleOtaCheck(AsyncWebServerRequest *request) {
    handleOtaRequest(request, false);
}

static void handleOtaInstall(AsyncWebServerRequest *request) {
    handleOtaRequest(request, true);
}

// WiFi management

static void handleWifiGet(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    auto &cfg = Config::get();

    String json = "{";
    jsonAddString(json, "state", WiFiSetup::state_name(), false);
    jsonAddString(json, "ssid", WiFiSetup::connected_ssid());
    jsonAddInt(json, "rssi", WiFiSetup::current_rssi());
    jsonAddInt(json, "net_idx", WiFiSetup::connected_net_idx());
    uint32_t sta, ap;
    WiFiSetup::addresses(sta, ap);
    appendWifiAddresses(json, sta, ap);
    jsonAddString(json, "roam", cfg.wifi_roam ? "1" : "0");

    json += ",\"networks\":[";
    for (int i = 0; i < cfg.wifi_net_count; i++) {
        if (i > 0) json += ',';
        json += "{";
        jsonAddString(json, "ssid", cfg.wifi_nets[i].ssid.c_str(), false);
        jsonAddString(json, "enabled", cfg.wifi_nets[i].enabled ? "1" : "0");
        // Hint info comes from NetworkHints now (one slot may have multiple
        // BSSID hints with multi-AP roaming; pick the most recent here).
        const NetworkHint *h = NetworkHints::find_best(cfg.wifi_nets[i].ssid.c_str());
        jsonAddString(json, "hint", h ? "1" : "0");
        jsonAddInt(json, "channel", h ? h->channel : 0);
        jsonAddInt(json, "rssi", WiFiSetup::net_rssi(i));
        json += "}";
    }
    json += "]}";
    request->send(200, "application/json", json);
}

static void handleWifiPost(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String body;
    if (!getBody(request, body)) return;
    String action, ssid, pass;
    int idx = -1;

    struct wifi_kv_ctx { String *action; String *ssid; String *pass; int *idx; bool pass_set; };
    wifi_kv_ctx wctx = {&action, &ssid, &pass, &idx, false};
    if (!json_foreach_kv(body, [](const char *key, const char *val, void *p) {
        wifi_kv_ctx *c = (wifi_kv_ctx *)p;
        if (strcmp(key, "action") == 0) *c->action = val;
        else if (strcmp(key, "ssid") == 0) *c->ssid = val;
        else if (strcmp(key, "pass") == 0) { *c->pass = val; c->pass_set = true; }
        else if (strcmp(key, "idx") == 0) *c->idx = atol(val);
    }, &wctx)) {
        request->send(400, "application/json", "{\"error\":\"bad_json\"}");
        return;
    }

    String result = "unknown action";
    bool ok = false;

    if (action == "add") {
        if (ssid.length() > 0) {
            ok = Config::add_network(ssid.c_str(), pass.c_str());
            result = ok ? "network added" : "list full or NVS save failed";
        } else {
            result = "ssid required";
        }
    } else if (action == "remove") {
        if (idx >= 0) {
            ok = Config::remove_network((uint8_t)idx);
            result = ok ? "network removed" : "invalid index or NVS save failed";
        } else {
            result = "idx required";
        }
    } else if (action == "update") {
        auto &cfg = Config::get();
        if (idx >= 0 && idx < cfg.wifi_net_count) {
            if (ssid.length() > 0) cfg.wifi_nets[idx].ssid = ssid;
            if (wctx.pass_set) cfg.wifi_nets[idx].pass = pass;
            ok = Config::save_wifi_nets();
            result = ok ? "network updated" : "NVS save failed";
        } else {
            result = "invalid index";
        }
    }

    if (ok) WiFiSetup::profiles_changed();

    String json = "{";
    jsonAddString(json, "ok", ok ? "true" : "false", false);
    jsonAddString(json, "result", result.c_str());
    json += '}';
    request->send(200, "application/json", json);
}

static void handleOnboardingComplete(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String body;
    if (!getBody(request, body)) return;
    struct Access {
        String user, password;
        bool has_user = false, has_password = false, invalid = false;
    } access;
    if (!json_foreach_kv(body, [](const char *key, const char *value, void *ctx) {
        auto &a = *static_cast<Access *>(ctx);
        if (!strcmp(key, "http_user")) { a.user = value; a.has_user = true; }
        else if (!strcmp(key, "http_pass")) { a.password = value; a.has_password = true; }
        else a.invalid = true;
    }, &access) || access.invalid) {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"bad_json\"}");
        return;
    }
    const bool ok = Config::complete_onboarding(
        access.has_user ? access.user.c_str() : nullptr,
        access.has_password ? access.password.c_str() : nullptr);
    request->send(ok ? 200 : 500, "application/json",
                  ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"nvs_save_failed\"}");
}

static void handleReboot(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    // send() stages the response; transmission starts after this handler returns.
    request->onDisconnect([]() { OtaManager::request_reboot(); });
    request->send(200, "application/json", "{\"ok\":true}");
}


void WebUI::push_event(const char *event, const char *json) {
    AsyncEventSource *target = strcmp(event, "live") == 0 ? live_events : events;
    if (target && target->count()) target->send(json, event, millis());
}

void WebUI::push_event(const char *event, const String &json) {
    push_event(event, json.c_str());
}


static void handleTimeAction(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    String body;
    if (!getBody(request, body)) return;
    String action;
    if (!json_foreach_kv(body, [](const char *key, const char *val, void *p) {
        if (strcmp(key, "action") == 0) *(String*)p = val;
    }, &action)) {
        request->send(400, "application/json", "{\"error\":\"bad_json\"}");
        return;
    }

    String result = "unknown action";
    bool ok = false;

    if (action == "ntp_sync") {
        WiFiSetup::force_ntp_sync();
        result = "NTP resync triggered";
        ok = true;
    } else if (action == "sync_to_resmed") {
        Air10Clock::request_sync(true);
        ok = true;
        result = "ResMed clock sync requested";
    } else if (action == "sync_from_resmed") {
        ok = Air10Clock::pull_time(true);
        result = ok ? "ESP32 clock set from ResMed" : "Failed to read ResMed clock";
    }

    String json = "{";
    jsonAddString(json, "ok", ok ? "true" : "false", false);
    jsonAddString(json, "result", result.c_str());
    json += '}';
    request->send(200, "application/json", json);
}

#if AB_STORAGE_HAS_SDCARD
static uint32_t storage_session_readers = 0;

class StorageSessionsResponse : public BufferedResponse {
public:
    static void *operator new(size_t size, const std::nothrow_t &) noexcept {
        return aircannect::Memory::alloc_large(size, size <= 4096);
    }
    static void operator delete(void *memory) noexcept { aircannect::Memory::free(memory); }
    ~StorageSessionsResponse() override {
        EdfCatalog::release_page(page);
        __atomic_sub_fetch(&storage_session_readers, 1, __ATOMIC_RELEASE);
    }

    EdfCatalog::Page page;

    void begin() {
        EdfCatalog::PageCursor measure;
        BufferedResponse::begin(200, measure.read(page, nullptr, SIZE_MAX));
        addHeader("Cache-Control", "no-store");
    }
    bool _sourceValid() const override { return true; }

protected:
    size_t readBody(size_t, char *out, size_t capacity) override {
        return cursor_.read(page, out, capacity);
    }

private:
    EdfCatalog::PageCursor cursor_;
};

static void handleStorageSessions(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    const size_t count = request->params();
    if (count > 4) {
        request->send(400, "application/json", "{\"error\":\"invalid_selection\"}");
        return;
    }
    const char *since = nullptr;
    const char *cursor = nullptr;
    uint32_t limit = EdfCatalog::DEFAULT_PAGE_SIZE;
    bool seen_limit = false;
    bool seen_order = false, descending = false;
    for (size_t i = 0; i < count; ++i) {
        const auto *param = request->getParam(i);
        if (!param || param->isPost() || param->isFile() || param->name().length() > 6 ||
            strlen(param->name().c_str()) != param->name().length()) {
            request->send(400, "application/json", "{\"error\":\"invalid_selection\"}");
            return;
        }
        const bool is_since = param->name() == "since";
        const bool is_cursor = param->name() == "cursor";
        const bool is_limit = param->name() == "limit";
        const bool is_order = param->name() == "order";
        if ((!is_since && !is_cursor && !is_limit && !is_order) ||
            (is_since && since) || (is_cursor && cursor) ||
            (is_limit && seen_limit) || (is_order && seen_order)) {
            request->send(400, "application/json", "{\"error\":\"invalid_selection\"}");
            return;
        }
        const size_t maximum = is_since ? 8 : is_cursor ? 24 : is_order ? 4 : 10;
        if (param->value().length() > maximum) {
            request->send(400, "application/json", is_since ? "{\"error\":\"invalid_day\"}" :
                is_cursor ? "{\"error\":\"invalid_cursor\"}" :
                is_order ? "{\"error\":\"invalid_order\"}" : "{\"error\":\"invalid_limit\"}");
            return;
        }
        const char *value = param->value().c_str();
        if (strlen(value) != param->value().length()) {
            request->send(400, "application/json", "{\"error\":\"invalid_selection\"}");
            return;
        }
        if (is_since) since = value;
        else if (is_cursor) cursor = value;
        else if (is_order) {
            seen_order = true;
            if (strcmp(value, "asc") && strcmp(value, "desc")) {
                request->send(400, "application/json", "{\"error\":\"invalid_order\"}");
                return;
            }
            descending = !strcmp(value, "desc");
        } else {
            seen_limit = true;
            if (!aircannect::parse_uint32_decimal(value, limit) || !limit || limit > EdfCatalog::MAX_PAGE_SIZE) {
                request->send(400, "application/json", "{\"error\":\"invalid_limit\"}");
                return;
            }
        }
    }
    if (__atomic_fetch_add(&storage_session_readers, 1, __ATOMIC_ACQ_REL) >= 2) {
        __atomic_sub_fetch(&storage_session_readers, 1, __ATOMIC_RELEASE);
        request->send(503, "application/json", "{\"error\":\"catalog_busy\"}");
        return;
    }
    std::unique_ptr<StorageSessionsResponse> response(new(std::nothrow) StorageSessionsResponse);
    if (!response) {
        __atomic_sub_fetch(&storage_session_readers, 1, __ATOMIC_RELEASE);
        request->send(503, "application/json", "{\"error\":\"allocation_failed\"}");
        return;
    }
    const auto result = EdfCatalog::copy_page(since, response->page, cursor, limit, descending);
    switch (result) {
        case EdfCatalog::PageResult::Ready:
            response->begin();
            request->send(response.release());
            return;
        case EdfCatalog::PageResult::InvalidDay:
            request->send(400, "application/json", "{\"error\":\"invalid_day\"}");
            return;
        case EdfCatalog::PageResult::InvalidCursor:
            request->send(400, "application/json", "{\"error\":\"invalid_cursor\"}");
            return;
        case EdfCatalog::PageResult::InvalidLimit:
            request->send(400, "application/json", "{\"error\":\"invalid_limit\"}");
            return;
        case EdfCatalog::PageResult::Busy:
            request->send(503, "application/json", "{\"error\":\"catalog_busy\"}");
            return;
        case EdfCatalog::PageResult::Unavailable:
            request->send(503, "application/json", "{\"error\":\"catalog_unavailable\"}");
            return;
    }
}

class StorageResponse : public AsyncAbstractResponse {
public:
    StorageResponse(const std::shared_ptr<AsyncDeferredResponse::State> &deferred,
                    std::shared_ptr<StorageBrowser::Transfer> transfer,
                    StorageBrowser::Kind kind, uint64_t size, int code = 200, bool stream = false)
        : transfer_(std::move(transfer)) {
        deferred->set_ack_idle_timeout(60000);
        transfer_->set_reader(deferred);
        _code = code;
        _contentType = kind == StorageBrowser::Kind::List ? "application/json" :
            kind == StorageBrowser::Kind::Archive ? "application/zip" : "application/octet-stream";
        _contentLength = size;
        _chunked = stream || kind == StorageBrowser::Kind::Archive;
        _sendContentLength = !_chunked;
    }
    ~StorageResponse() override { transfer_->cancel(); }
    bool _sourceValid() const override { return !transfer_->failed(); }
    size_t _fillBuffer(uint8_t *out, size_t capacity) override {
        const size_t count = transfer_->read(out, capacity);
        return count || transfer_->finished() ? count : RESPONSE_TRY_AGAIN;
    }
private:
    std::shared_ptr<StorageBrowser::Transfer> transfer_;
};

static void handleReportWindow(AsyncWebServerRequest *request, const EdfReport::Request &local) {
    auto deferred = deferResponse(request);
    if (!deferred) return;
    std::weak_ptr<StorageBrowser::Transfer> active;
    auto ready = [deferred](int code, const char *error, std::shared_ptr<StorageBrowser::Transfer> transfer,
                            uint64_t size) {
        std::unique_ptr<AsyncWebServerResponse> response;
        if (transfer) {
            response.reset(new(std::nothrow) StorageResponse(
                deferred, transfer, StorageBrowser::Kind::Immutable, size, code, !size));
            if (!response) transfer->cancel();
        } else response.reset(new(std::nothrow) AsyncBasicResponse(code, "application/json", reportErrorBody(error)));
        deferred->publish(std::move(response));
    };
    const char *error = nullptr;
    if (!EdfReport::open_window(local, ready, active, &error)) {
        ready(reportAdmissionCode(error), error, nullptr, 0);
        return;
    }
    request->onDisconnect([active]() {
        if (auto transfer = active.lock()) transfer->cancel();
    });
}

static bool reportRanges(const String &text, StorageBrowser::Request &out) {
    if (!text.startsWith("bytes=")) return false;
    const char *at = text.c_str() + 6;
    while (*at) {
        if (out.range_count == 8 || *at < '0' || *at > '9') return false;
        char *end = nullptr;
        errno = 0;
        const unsigned long long first = strtoull(at, &end, 10);
        if (errno || *end != '-' || first > UINT32_MAX) return false;
        at = end + 1;
        if (*at < '0' || *at > '9') return false;
        const unsigned long long last = strtoull(at, &end, 10);
        if (errno || last > UINT32_MAX || last < first || (*end && *end != ',')) return false;
        out.ranges[out.range_count++] = {uint32_t(first), uint32_t(last)};
        at = *end ? end + 1 : end;
        if (*end && !*at) return false;
    }
    return out.range_count != 0;
}

static void handleReportArtifact(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    const bool level = request->hasParam("level");
    if (request->params() != (level ? 4 : 3) || !request->hasParam("day") ||
        !request->hasParam("hash") || !request->hasParam("kind")) {
        request->send(400); return;
    }
    const String kind = request->getParam("kind")->value();
    if (kind != "tiles" && kind != "document") { request->send(400); return; }
    StorageBrowser::Request operation = {};
    operation.head = request->method() == HTTP_HEAD;
    if (level && (kind != "tiles" ||
        !aircannect::parse_uint32_decimal(request->getParam("level")->value().c_str(), operation.level) ||
        !operation.level)) {
        request->send(400); return;
    }
    if (level && request->hasHeader("Range")) { request->send(416); return; }
    String tag = "\"" + request->getParam("hash")->value();
    if (level) tag += "-flow-" + String(operation.level);
    tag += '"';
    operation.unchanged = request->hasHeader("If-None-Match") && request->getHeader("If-None-Match")->value() == tag;
    if (request->hasHeader("Range") && !reportRanges(request->getHeader("Range")->value(), operation)) {
        request->send(416); return;
    }
    // If-Range mismatch requests the complete representation, never another
    // generation's byte offsets. Content identities are strong validators.
    if (request->hasHeader("If-Range") && request->getHeader("If-Range")->value() != tag) operation.range_count = 0;
    const auto range = operation.ranges[0];
    const uint8_t count = operation.range_count;
    const bool head = operation.head;
    auto deferred = deferResponse(request);
    if (!deferred) return;
    std::weak_ptr<StorageBrowser::Transfer> active;
    const auto result = EdfReport::open_artifact(request->getParam("day")->value().c_str(),
        request->getParam("hash")->value().c_str(), kind == "document", operation,
        [deferred, range, count, head, tag, kind, level](int code, const char *error,
            std::shared_ptr<StorageBrowser::Transfer> transfer, uint64_t size) {
            if (deferred->cancelled()) { if (transfer) transfer->cancel(); return; }
            if (error) {
                String body = "{";
                jsonAddString(body, "error", error, false); body += '}';
                deferred->publish(std::unique_ptr<AsyncWebServerResponse>(
                    new(std::nothrow) AsyncBasicResponse(code, "application/json", body)));
                return;
            }
            AsyncWebServerResponse *response = nullptr;
            if (transfer) response = new(std::nothrow) StorageResponse(
                deferred, transfer, StorageBrowser::Kind::Immutable, size, code);
            else response = new(std::nothrow) AsyncBasicResponse(code);
            if (!response) { if (transfer) transfer->cancel(); deferred->publish(nullptr); return; }
            response->setContentType(count > 1 && code == 206
                ? "multipart/byteranges; boundary=ab-range" : kind == "document" ? "application/json" : "application/octet-stream");
            if (head && code != 304) response->setContentLength(size);
            response->addHeader("ETag", tag);
            response->addHeader("Cache-Control", "private, max-age=31536000, immutable");
            if (!level) response->addHeader("Accept-Ranges", "bytes");
            if (code == 206 && count == 1) {
                char text[96];
                snprintf(text, sizeof(text), "bytes %lu-%lu/%llu", static_cast<unsigned long>(range.first),
                    static_cast<unsigned long>(range.last), static_cast<unsigned long long>(transfer->representation_size()));
                response->addHeader("Content-Range", text);
            }
            deferred->publish(std::unique_ptr<AsyncWebServerResponse>(response));
        }, active);
    if (result == StorageBrowser::StartResult::Started) request->onDisconnect([active]() {
        if (auto transfer = active.lock()) transfer->cancel();
    });
    else deferred->publish(std::unique_ptr<AsyncWebServerResponse>(new(std::nothrow) AsyncBasicResponse(
        result == StorageBrowser::StartResult::BadRequest ? 400 :
        result == StorageBrowser::StartResult::Busy ? 409 : 503, "application/json", "{\"error\":\"artifact_unavailable\"}")));
}

static void handleStorageUsb(AsyncWebServerRequest *request) {
    if (!checkAuth(request)) return;
    const String enabled = request->hasParam("enabled", true)
        ? request->getParam("enabled", true)->value() : "";
    if (enabled != "0" && enabled != "1") {
        request->send(400, "application/json", "{\"error\":\"enabled must be 0 or 1\"}");
        return;
    }
    const char *error = nullptr;
    if (!SdStorage::request_usb(enabled == "1", &error)) {
        String json = "{";
        jsonAddString(json, "error", error, false);
        json += '}';
        request->send(409, "application/json", json);
        return;
    }
    request->send(202, "application/json", "{\"ok\":true}");
}

static void handleStorage(AsyncWebServerRequest *request, StorageBrowser::Kind kind, bool repository) {
    if (!checkAuth(request)) return;
    StorageBrowser::Request operation = {};
    operation.kind = kind;
    operation.offset = 0;
    operation.firmware_repository = repository;
    const bool mutation = kind == StorageBrowser::Kind::Rename || kind == StorageBrowser::Kind::Delete;
    const String path = request->hasParam("path", mutation)
        ? request->getParam("path", mutation)->value() : repository ? ResmedFirmwareRepository::ROOT : "/";
    if (path.isEmpty() || path[0] != '/' || path.length() >= sizeof(operation.path) ||
        path.length() != strlen(path.c_str())) {
        request->send(400, "application/json", "{\"error\":\"invalid_path\"}");
        return;
    }
    strcpy(operation.path, path.c_str());
    if (request->hasParam("offset")) {
        const String value = request->getParam("offset")->value();
        char *end = nullptr;
        errno = 0;
        const unsigned long offset = strtoul(value.c_str(), &end, 10);
        if (!value.length() || value[0] == '-' || errno || *end || offset > UINT32_MAX) {
            request->send(400, "application/json", "{\"error\":\"invalid_offset\"}");
            return;
        }
        operation.offset = offset;
    }
    size_t length = 0;
    for (size_t i = 0; i < request->params(); i++) {
        const auto *param = request->getParam(i);
        if (param->name() != "item" || param->isPost() != mutation) continue;
        const String &name = param->value();
        if (name.isEmpty() || name.indexOf('\n') >= 0 || name.length() != strlen(name.c_str()) ||
            length + name.length() + 2 > sizeof(operation.selection)) {
            request->send(400, "application/json", "{\"error\":\"invalid_selection\"}");
            return;
        }
        if (length) operation.selection[length++] = '\n';
        memcpy(operation.selection + length, name.c_str(), name.length() + 1);
        length += name.length();
    }
    if (kind == StorageBrowser::Kind::Rename) {
        const String name = request->hasParam("name", true) ? request->getParam("name", true)->value() : "";
        if (length || name.isEmpty() || name.length() >= 256 || name.length() != strlen(name.c_str())) {
            request->send(400, "application/json", "{\"error\":\"invalid_name\"}");
            return;
        }
        strcpy(operation.selection, name.c_str());
    }
    String disposition;
    if (kind == StorageBrowser::Kind::File || kind == StorageBrowser::Kind::Archive) {
        disposition = "attachment; filename*=UTF-8''";
        const char *name = kind == StorageBrowser::Kind::Archive ? "airbridge.zip" : strrchr(path.c_str(), '/') + 1;
        for (; *name; name++) {
            char encoded[4];
            snprintf(encoded, sizeof(encoded), "%%%02X", static_cast<unsigned char>(*name));
            disposition += encoded;
        }
    }
    auto deferred = deferResponse(request);
    if (!deferred) return;
    std::weak_ptr<StorageBrowser::Transfer> active;
    const auto result = StorageBrowser::start(operation,
        [deferred, kind, disposition, mutation](int code, const char *error,
                                  std::shared_ptr<StorageBrowser::Transfer> transfer, uint64_t size) {
            if (deferred->cancelled()) { if (transfer) transfer->cancel(); return; }
            if (mutation) {
                String body = "{\"ok\":";
                body += error ? "false" : "true";
                jsonAddUInt32(body, "changed", size);
                if (error) jsonAddString(body, "error", error);
                body += '}';
                deferred->publish(std::unique_ptr<AsyncWebServerResponse>(
                    new(std::nothrow) AsyncBasicResponse(code, "application/json", body)));
                return;
            }
            if (error) {
                String body = "{\"error\":";
                jsonQuote(body, error);
                body += '}';
                deferred->publish(std::unique_ptr<AsyncWebServerResponse>(
                    new(std::nothrow) AsyncBasicResponse(code, "application/json", body)));
                return;
            }
            auto *response = new(std::nothrow) StorageResponse(deferred, transfer, kind, size);
            if (!response) {
                Log::logf(CAT_WEB, LOG_WARN, "Storage response allocation failed\n");
                transfer->cancel();
                deferred->publish(nullptr);
                return;
            }
            if (disposition.length()) response->addHeader("Content-Disposition", disposition);
            deferred->publish(std::unique_ptr<AsyncWebServerResponse>(response));
        }, active);
    if (result == StorageBrowser::StartResult::Started) request->onDisconnect([active]() {
        if (auto transfer = active.lock()) transfer->cancel();
    });
    else deferred->publish(std::unique_ptr<AsyncWebServerResponse>(new(std::nothrow) AsyncBasicResponse(
        result == StorageBrowser::StartResult::BadRequest ? 400 :
        result == StorageBrowser::StartResult::Busy ? 409 : 503, "application/json",
        result == StorageBrowser::StartResult::BadRequest ? "{\"error\":\"invalid_path\"}" :
        result == StorageBrowser::StartResult::Busy ? "{\"error\":\"storage_busy\"}" : "{\"error\":\"storage_unavailable\"}")));
}
#endif

void WebUI::init(uint16_t port) {
    if (port == 0) return;
    ClinicalJobs::init(saveSettings);
    command_mutex = xSemaphoreCreateMutex();

    http = new AsyncWebServer(port);
    events = new AsyncEventSource("/events");
    live_events = new AsyncEventSource("/events/live");
    auto authenticate_events = [](AsyncWebServerRequest *request, ArMiddlewareNext next) {
        if (checkAuth(request)) next();
    };
    events->addMiddleware(authenticate_events);
    events->onConnect(registerEventClient);
    events->onDisconnect(unregisterEventClient);
    live_events->addMiddleware(authenticate_events);
    live_events->onConnect([](AsyncEventSourceClient *) {
        LiveWebConsumer::acquire();
    });
    live_events->onDisconnect([](AsyncEventSourceClient *) {
        LiveWebConsumer::release();
    });
    http->addHandler(events);
    http->addHandler(live_events);

    http->on("/", HTTP_GET, handleRoot);
    http->on("/wizard", HTTP_GET, handleRoot);
    // Keep asset paths in flash instead of allocating a request handler per file.
    http->onNotFound(handleUiAsset);
    http->on("/api/onboarding", HTTP_POST, handleOnboardingComplete, NULL, handleJsonBody);
    http->on("/api/status", HTTP_GET, handleStatus);
    http->on(AsyncURIMatcher::exact("/api/crash"), HTTP_GET, handleCrashStatus);
    http->on(AsyncURIMatcher::exact("/api/crash/dump"), HTTP_GET, handleCrashDump);
    http->on("/api/settings", HTTP_GET, handleGetSettings);
    http->on("/api/settings", HTTP_POST, handlePostSettings, NULL, handleJsonBody);
    http->on("/api/config", HTTP_GET, handleGetConfig);
    http->on("/api/config", HTTP_POST, handlePostConfig, NULL, handleJsonBody);
    http->on("/api/export", HTTP_GET, handleExportStatus);
    for (unsigned i = 0; i < unsigned(ExportSync::Engine::Count); ++i) {
        const auto engine = static_cast<ExportSync::Engine>(i);
        String route = String("/api/export/") + ExportSync::engine_name(engine);
        route.toLowerCase();
        http->on(route.c_str(), HTTP_POST, [engine](AsyncWebServerRequest *r) {
            handleExportRequest(r, engine);
        }, NULL, handleJsonBody);
    }
#if AB_STORAGE_HAS_SDCARD
    http->on("/api/storage/usb", HTTP_POST, handleStorageUsb);
    http->on("/api/sessions", HTTP_GET, handleStorageSessions);
    http->on("/api/storage/list", HTTP_GET, [](AsyncWebServerRequest *r) {
        handleStorage(r, StorageBrowser::Kind::List);
    });
    http->on("/api/storage/download", HTTP_GET, [](AsyncWebServerRequest *r) {
        handleStorage(r, StorageBrowser::Kind::File);
    });
    http->on("/api/storage/archive", HTTP_GET, [](AsyncWebServerRequest *r) {
        handleStorage(r, StorageBrowser::Kind::Archive);
    });
    http->on("/api/storage/rename", HTTP_POST, [](AsyncWebServerRequest *r) {
        handleStorage(r, StorageBrowser::Kind::Rename);
    });
    http->on("/api/storage/delete", HTTP_POST, [](AsyncWebServerRequest *r) {
        handleStorage(r, StorageBrowser::Kind::Delete);
    });
#endif
    http->on("/api/live", HTTP_GET, handleLive);
    http->on(AsyncURIMatcher::exact("/api/upload"), HTTP_POST, handleUploadDone, nullptr, handleFirmwareBody);
    http->on(AsyncURIMatcher::exact("/api/resmed/repository"), HTTP_GET, handleFirmwareRepository);
    http->on(AsyncURIMatcher::exact("/api/resmed/repository"), HTTP_POST, handleFirmwareRepositoryRefresh, NULL, handleJsonBody);
    http->on("/api/ble", HTTP_GET, handleBleStatus);
    http->on("/api/ble", HTTP_POST, handleBleAction, NULL, handleJsonBody);
    http->on("/api/cmd", HTTP_POST, handleCmd, NULL, handleJsonBody);
    http->on(AsyncURIMatcher::exact("/api/flash"), HTTP_GET, handleFlashStatus);
    http->on(AsyncURIMatcher::exact("/api/flash"), HTTP_POST, handleFlashStart, NULL, handleJsonBody);
    http->on(AsyncURIMatcher::exact("/api/flash/cancel"), HTTP_POST, handleFlashCancel);
    http->on("/api/time", HTTP_POST, handleTimeAction, NULL, handleJsonBody);
#if AB_STORAGE_HAS_SDCARD
    http->on(AsyncURIMatcher::exact("/api/report/artifact"), HTTP_GET | HTTP_HEAD, handleReportArtifact);
#endif
    http->on(AsyncURIMatcher::exact("/api/report"), HTTP_GET, handleReport);
    http->on(AsyncURIMatcher::exact("/api/report"), HTTP_POST, handleReport);
    http->on(AsyncURIMatcher::exact("/api/report"), HTTP_DELETE, handleReport);
    http->on("/api/wifi", HTTP_GET, handleWifiGet);
    http->on("/api/wifi", HTTP_POST, handleWifiPost, NULL, handleJsonBody);
    http->on("/api/esp32/prepare", HTTP_POST, [](AsyncWebServerRequest *request) {
        if (!checkAuth(request)) return;
        String body;
        if (!getBody(request, body)) return;
        aircannect::JsonAllocator allocator;
        JsonDocument doc(&allocator);
        if (!parseJsonObject(body, doc) || !doc["wire_size"].is<size_t>() ||
            (doc["image_size"].isNull() ? false : !doc["image_size"].is<size_t>())) {
            request->send(400, "application/json", "{\"error\":\"invalid_upload_size\"}");
            return;
        }
        const char *name = doc["encoding"] | "auto";
        OtaImage::Encoding encoding = !strcmp(name, "auto") ? OtaImage::Encoding::Auto :
            !strcmp(name, "plain") ? OtaImage::Encoding::Plain : OtaImage::Encoding::Zlib;
        if (strcmp(name, "auto") && strcmp(name, "plain") && strcmp(name, "zlib")) {
            request->send(400, "application/json", "{\"error\":\"invalid_encoding\"}");
            return;
        }
        const char *error = nullptr;
        if (!OtaManager::request_upload_prepare(doc["wire_size"], doc["image_size"] | size_t(0), encoding, &error)) {
            String response = "{";
            jsonAddString(response, "error", error ? error : "prepare_failed");
            response += '}';
            request->send(409, "application/json", response);
            return;
        }
        sendOtaStatus(request, 202);
    }, NULL, handleJsonBody);
    http->on("/api/esp32/upload", HTTP_POST, handleEspOtaDone, handleEspOtaChunk);
    http->on(AsyncURIMatcher::exact("/api/ota"), HTTP_GET, handleOtaStatus);
    http->on(AsyncURIMatcher::exact("/api/ota/release-notes"), HTTP_GET, handleOtaReleaseNotes);
    http->on("/api/ota/check", HTTP_POST, handleOtaCheck);
    http->on("/api/ota/install", HTTP_POST, handleOtaInstall);
    http->on("/api/reboot", HTTP_POST, handleReboot);

    DefaultHeaders::Instance().addHeader("Cache-Control", "no-store");

    http->begin();
    Log::logf(CAT_WEB, LOG_INFO, "HTTP server on port %d\n", port);
}

static uint16_t statusChanges(const DeviceStatus::Therapy &a,
                             const DeviceStatus::Therapy &b) {
    if (a.rop != b.rop || a.sys != b.sys || a.mhr != b.mhr || a.mop != b.mop ||
        a.warmup_action != b.warmup_action || strcmp(a.mode, b.mode)) return STATUS_THERAPY;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Health &a,
                             const DeviceStatus::Health &b) {
    if (a.ip != b.ip || a.ap_ip != b.ap_ip) return STATUS_HEALTH;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Storage &a,
                             const DeviceStatus::Storage &b) {
    if (a.storage.mode != b.storage.mode || a.storage.mounted != b.storage.mounted ||
        a.storage.supported != b.storage.supported ||
        a.storage.bus != b.storage.bus ||
        a.storage.spi_error.valid != b.storage.spi_error.valid ||
        a.storage.bus_active != b.storage.bus_active ||
        a.storage.bus_width != b.storage.bus_width ||
        a.storage.bus_clock_khz != b.storage.bus_clock_khz ||
        a.storage.bus_clock_limit_khz != b.storage.bus_clock_limit_khz ||
        a.storage.card_type != b.storage.card_type ||
        a.storage.card_bytes != b.storage.card_bytes || a.storage.used_bytes != b.storage.used_bytes ||
        a.storage.usb_supported != b.storage.usb_supported ||
#if AB_STORAGE_HAS_SDCARD
        strcmp(a.storage.upload_recovery, b.storage.upload_recovery) ||
#endif
        strcmp(a.storage.error, b.storage.error) ||
        a.storage.format_result != b.storage.format_result ||
        strcmp(a.storage.format_error, b.storage.format_error)) return STATUS_STORAGE;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Oximetry &a,
                             const DeviceStatus::Oximetry &b) {
    if (a.ble_revision != b.ble_revision || a.oxi != b.oxi || a.feeding != b.feeding ||
        strcmp(a.oxi_source, b.oxi_source) || strcmp(a.oxi_name, b.oxi_name) ||
        a.inputs_revision != b.inputs_revision || a.reading.motion != b.reading.motion ||
        memcmp(a.origin, b.origin, sizeof(a.origin)) || memcmp(a.ble_links, b.ble_links, sizeof(a.ble_links)) ||
        a.reading.valid != b.reading.valid || a.reading.pi_percent != b.reading.pi_percent ||
        (a.reading.valid && (a.reading.spo2 != b.reading.spo2 ||
                            a.reading.pulse_bpm != b.reading.pulse_bpm))) return STATUS_OXI;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Configuration &a,
                             const DeviceStatus::Configuration &b) {
    if (a.config_revision != b.config_revision || strcmp(a.ui_language, b.ui_language) || strcmp(a.ui_theme, b.ui_theme)) return STATUS_CONFIG;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Report &a,
                             const DeviceStatus::Report &b) {
    if (a.report_source != b.report_source || a.report_revision != b.report_revision ||
        a.report_data_revision != b.report_data_revision ||
        a.report_artifact_revision != b.report_artifact_revision ||
        a.report_oximetry_revision != b.report_oximetry_revision ||
        a.report_state != b.report_state || strcmp(a.report_error, b.report_error) ||
#if AB_STORAGE_HAS_SDCARD
        a.report_archive_id != b.report_archive_id ||
        memcmp(&a.report_jobs, &b.report_jobs, sizeof(a.report_jobs)) ||
#endif
        a.report_available != b.report_available) return STATUS_REPORT;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Clinical &a,
                             const DeviceStatus::Clinical &b) {
    if (a.clinical_revision != b.clinical_revision) return STATUS_CLINICAL;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Firmware &a,
                             const DeviceStatus::Firmware &b) {
    if (a.firmware_repository.revision != b.firmware_repository.revision ||
        a.file_upload.revision != b.file_upload.revision ||
        a.resmed.revision != b.resmed.revision) return STATUS_FIRMWARE;
    return 0;
}

static uint16_t statusChanges(const DeviceStatus::Identity &a,
                             const DeviceStatus::Identity &b) {
    if (a.identity_revision != b.identity_revision) return STATUS_IDENTITY;
    return 0;
}

#if AB_WIREGUARD_ENABLED
static uint16_t statusChanges(const DeviceStatus::Vpn &a,
                             const DeviceStatus::Vpn &b) {
    if (a.vpn.mode != b.vpn.mode || a.vpn.state != b.vpn.state ||
        a.vpn.default_route != b.vpn.default_route ||
        a.vpn.handshake_age_s != b.vpn.handshake_age_s ||
        a.vpn.connects != b.vpn.connects || strcmp(a.vpn.error, b.vpn.error)) return STATUS_VPN;
    return 0;
}

#endif
template<class Group>
static uint16_t __attribute__((noinline)) updatePublishedStatus() {
    Group current;
    DeviceStatus::read(current);
    auto &previous = publishedStatus<Group>();
    const uint16_t fields = statusChanges(current, previous);
    previous = current;
    return fields;
}

static String build_status_payload(uint16_t fields, uint32_t sample_ms) {
    String sj = "{";
    jsonAddUInt32(sj, "sample_ms", sample_ms, false);
    appendStatusFields(sj, fields, true);
    sj += '}';
    return sj;
}

static bool status_requested = true;

void WebUI::push_status_event() { status_requested = true; }

static void publishStatus() {
    static uint32_t revision = 1, health_at = 0, oxi_at = 0;
    static uint16_t pending_fields = STATUS_ALL;
    const uint32_t now = millis();
    uint16_t fields = 0;
    fields |= updatePublishedStatus<DeviceStatus::Therapy>();
    fields |= updatePublishedStatus<DeviceStatus::Health>();
    fields |= updatePublishedStatus<DeviceStatus::Storage>();
    fields |= updatePublishedStatus<DeviceStatus::Oximetry>();
    fields |= updatePublishedStatus<DeviceStatus::Configuration>();
    fields |= updatePublishedStatus<DeviceStatus::Report>();
    fields |= updatePublishedStatus<DeviceStatus::Clinical>();
    fields |= updatePublishedStatus<DeviceStatus::Firmware>();
    fields |= updatePublishedStatus<DeviceStatus::Identity>();
#if AB_WIREGUARD_ENABLED
    fields |= updatePublishedStatus<DeviceStatus::Vpn>();
#endif
    if (status_requested) fields |= STATUS_THERAPY;
    if ((fields & STATUS_OXI) ||
        (now - oxi_at >= 2000 && live_events && live_events->count())) {
        fields |= STATUS_OXI;
        oxi_at = now;
    }
    if (now - health_at >= 10000) {
        fields |= STATUS_HEALTH;
        health_at = now;
    }
    status_requested = false;
    if (fields) {
        pending_fields = fields;
        if (!++revision) ++revision;
    }
    publishState(EventTopic::Status, revision, "status", [&](bool full) {
        return build_status_payload(full ? STATUS_ALL : pending_fields, now);
    });
}

void WebUI::handle() {
    serviceWebCommands();
    if (!events || events->count() == 0) {
#if AB_STORAGE_HAS_SDCARD
        publishExports(false);
#endif
        return;
    }
    static uint32_t last_check = 0;
    uint32_t now = millis();
    if (uint32_t(now - last_check) < 100) return;
    last_check = now;
    publishStatus();
    publishOta();
    publishWifi();
#if AB_STORAGE_HAS_SDCARD
    publishExports();
#endif

}

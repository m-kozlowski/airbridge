#include <Arduino.h>
#include "app_config.h"
#include "build_info.h"
#include "debug_log.h"
#include "crash_diagnostics.h"
#include "uart_arbiter.h"
#include "tcp_bridge.h"
#include "wifi_setup.h"
#include "wireguard_service.h"
#include "oxi_ble.h"
#include "oxi_udp.h"
#include "oxi_live.h"
#include "oxi_arbiter.h"
#include "airbridge_ota.h"
#include "resmed_firmware_repository.h"
#include "file_upload.h"
#include "resmed_ota.h"
#include "factory_reset.h"
#include "memory_manager.h"
#include "tls_memory.h"
#include "web_ui.h"
#include "qframe.h"
#include "network_hints.h"
#include "live_stream.h"
#include "air10_stream.h"
#include "live_tce.h"
#include "live_web_consumer.h"
#include "sd_storage.h"
#include "usb_storage.h"
#include "edf_recorder.h"
#include "export_sync.h"
#include "custom_settings.h"
#include "clinical_jobs.h"
#include "sleep_report.h"
#include "airsense_state.h"
#include "air10_clock.h"
#include "board.h"
#if defined(AB_BOARD_WROOM_S3) && !AB_USB_MSC_ENABLED
#include "hal/usb_serial_jtag_ll.h"

// Rev D senses VBUS through 100k/150k. Disconnect the self-powered USB
// peripheral when the host removes VBUS; power conversion is independent.
static void IRAM_ATTR usb_vbus_changed() {
    usb_serial_jtag_ll_phy_enable_pad(digitalRead(14) == HIGH);
}
#endif

extern void dispatch_command(const char *line, String &response);

#if AB_WIREGUARD_ENABLED
static uint32_t wireguard_config_revision = 0;

static void update_wireguard_config() {
    aircannect::WireguardConfig config;
    if (Config::copy_wireguard(config, wireguard_config_revision))
        aircannect::wireguard_service().configure(config);
}
#endif

#define SERIAL_LINE_MAX 256
static char serial_line[SERIAL_LINE_MAX];
static int serial_pos = 0;

static void serial_poll() {
    if (!UsbStorage::serial_available()) {
        serial_pos = 0;
        return;
    }
    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            if (serial_pos > 0) {
                serial_line[serial_pos] = '\0';

                if (serial_line[0] == '$') {
                    // Internal command
                    String response;
                    dispatch_command(serial_line + 1, response);
                    if (response.length() > 0) Serial.print(response);
                } else {
                    // Q-frame
                    char resp_buf[512] = {};
                    uint16_t resp_len = sizeof(resp_buf);
                    bool ok = Arbiter::send_cmd(serial_line, CMD_SRC_INTERNAL,
                                                CMD_PRIO_NORMAL, resp_buf,
                                                &resp_len, 2000);
                    if (ok) {
                        Serial.println(resp_buf);
                    } else {
                        Serial.println("ERR:TIMEOUT");
                    }
                }
                serial_pos = 0;
            }
        } else if (c == '\b' || c == '\x7f') {
            if (serial_pos > 0) --serial_pos;
        } else if (serial_pos < SERIAL_LINE_MAX - 1) {
            serial_line[serial_pos++] = c;
        }
    }
}

static void first_setup_notice() {
    static bool sent = false;
    if (sent || Config::onboarding_complete() || !AirSenseState::device_standby()) return;

    const char *ap = WiFiSetup::access_point_ssid();
    if (!ap[0]) return;

    char text[Arbiter::LCD_TEXT_MAX + 1];
    const int length = snprintf(text, sizeof(text),
        "AirBridge connected\nAP: %s", ap);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(text)) return;

    char sd_text[24] = {};
#if AB_STORAGE_HAS_SDCARD
    SdStorage::Status storage;
    SdStorage::get_status(storage);
    if (storage.mounted) {
        const uint32_t tenths_gb = storage.card_bytes / 100000000;
        snprintf(sd_text, sizeof(sd_text), "\nSD: %lu.%lu GB",
            static_cast<unsigned long>(tenths_gb / 10),
            static_cast<unsigned long>(tenths_gb % 10));
    } else {
        snprintf(sd_text, sizeof(sd_text), "\nSD: not detected");
    }
#endif

    const char *build_date = airbridge_build_date();
    const int version_limit = static_cast<int>(sizeof(text)) - length
        - static_cast<int>(strlen(build_date) + strlen(sd_text)) - 3;
    if (version_limit < 0) return;

    // Keep the AP, build timestamp and SD result intact if the version is long.
    snprintf(text + length, sizeof(text) - length, "%s\n%.*s\n%s",
        sd_text, version_limit, airbridge_version(), build_date);

    sent = Arbiter::lcd_message(text, 0, true);
}

void setup() {
    Arbiter::prepare_tx(PIN_AS10_TX);
    aircannect::Memory::begin();

#ifdef AB_LCD_BACKLIGHT_GPIO
    // Keep the unused local display dark, including boards with a BL pull-up.
    pinMode(AB_LCD_BACKLIGHT_GPIO, OUTPUT);
    digitalWrite(AB_LCD_BACKLIGHT_GPIO, LOW);
#endif

    UsbStorage::begin();
    Serial.begin(115200);
    UsbStorage::poll();
#if defined(AB_BOARD_WROOM_S3) && !AB_USB_MSC_ENABLED
    pinMode(14, INPUT);
    attachInterrupt(digitalPinToInterrupt(14), usb_vbus_changed, CHANGE);
    usb_vbus_changed();
#endif
    delay(500);
    while (Serial.available()) Serial.read();  // flush boot garbage
    Log::init();
    if (!FactoryReset::run_pending_on_boot()) {
        for (;;) {
            Log::poll();
            delay(1000);
        }
    }

    if (!aircannect::TlsMemory::begin())
        Log::logf(CAT_GENERAL, LOG_ERROR, "[INIT] TLS allocator installation failed\n");

    Log::boot();
    Log::logf(CAT_GENERAL, LOG_DEBUG, "Chip: %s, Heap: %d bytes\n", ESP.getChipModel(), ESP.getFreeHeap());

    Config::init();
    // NetworkHints must come up before Config::load runs the wnet migration,
    // because that step calls NetworkHints::upsert with legacy hint values.
    NetworkHints::init();
    Config::load();
#if AB_WIREGUARD_ENABLED
    update_wireguard_config();
#endif
    CrashDiagnostics::init();
    Log::logf(CAT_CONFIG, LOG_DEBUG, "Configuration loaded\n");
    OtaManager::init();

    Arbiter::init(Serial1, PIN_AS10_RX, PIN_AS10_TX);
    Log::logf(CAT_ARB, LOG_DEBUG, "Initialization returned\n");
    AirSenseState::poll();

    // Startup can fill the local queue before loop() first runs.
    Log::poll_local();
    SdStorage::init();
    ResmedFirmwareRepository::init();
    FileUpload::init();
    CustomSettings::init();
    LiveStream::init();
    LiveTce::register_parser();

    bool wifi_ok = WiFiSetup::init();
    Log::poll_local();

    TcpBridge::init();

    if (wifi_ok) {
        auto &cfg = Config::get();
        if (cfg.debug_port > 0 && cfg.debug_port != cfg.tcp_port)
            TcpBridge::init_debug_server(cfg.debug_port);

        if (cfg.http_port > 0 && cfg.http_port != cfg.tcp_port)
            WebUI::init(cfg.http_port);
    }

    // If NTP didn't sync, fall back to resmed device clock
    if (!WiFiSetup::time_synced()) Air10Clock::pull_time();
    Log::poll_local();

    OxiArbiter::init();
#if AB_STORAGE_HAS_SDCARD
    OxiLive::init();
#endif
    OxiBle::init();
    OxiUdp::init();

    EdfRecorder::init();
#if AB_STORAGE_HAS_SDCARD
    ExportSync::init();
#endif
    SleepReport::init();

    Log::logf(CAT_GENERAL, LOG_DEBUG, "Startup initialization complete\n");
}

void loop() {
    UsbStorage::poll();
    serial_poll();
    ClinicalJobs::tick();
    SleepReport::tick();

#if AB_STORAGE_HAS_SDCARD
    EdfRecorder::tick_metadata();
    static uint32_t recorder_retry_ms = 0;
    if (millis() - recorder_retry_ms >= 5000) {
        recorder_retry_ms = millis();
        EdfRecorder::init();
    }
#endif

    OtaManager::handle();
    ResmedOta::poll();
    ResmedFirmwareRepository::poll();
    WiFiSetup::check();
#if AB_WIREGUARD_ENABLED
    update_wireguard_config();
    uint32_t sta, ap;
    WiFiSetup::addresses(sta, ap);
    aircannect::wireguard_service().poll(sta != 0 && WiFiSetup::is_connected(),
        WiFiSetup::connected_ssid(), WiFiSetup::time_synced(), millis());
#endif
    Log::poll();
    TcpBridge::poll_debug_clients();
    WebUI::handle();

    // Suspend WiFi scanning during therapy/streaming/oximetry/OTA
    system_state_t sys_st = Arbiter::get_state();
    bool oxi_active = OxiArbiter::is_feeding();
    bool ota_active = (sys_st == SYS_OTA_AIRSENSE || sys_st == SYS_OTA_ESP);

    if (sys_st == SYS_THERAPY || sys_st == SYS_TRANSPARENT ||
        ota_active || oxi_active) {
        WiFiSetup::suspend_roaming();
    } else {
        WiFiSetup::resume_roaming();
    }

    static bool prev_ota_active = false;
    if (ota_active) {
        OxiBle::suspend();
        if (!prev_ota_active && sys_st == SYS_OTA_ESP) LiveStream::suspend();
    } else {
        OxiBle::resume();
        if (prev_ota_active) LiveStream::resume();
    }
    prev_ota_active = ota_active;

    AirSenseState::poll();
    Air10Stream::poll();
    Air10Clock::handle();
    CustomSettings::poll();

    LiveWebConsumer::tick();

    OxiArbiter::poll();

    first_setup_notice();

    delay(10);
}

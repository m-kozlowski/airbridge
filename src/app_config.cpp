#include <algorithm>
#include "app_config.h"
#include "task_coordination.h"
#include "ui_languages_generated.h"
#include "ui_themes_generated.h"
#include "auth_utils.h"
#include "o2ring_import.h"
#include "oxi_priorities.h"
#include "network_hints.h"
#include "debug_log.h"
#include "sd_storage.h"
#include "storage_path.h"
#include "string_util.h"
#include <Preferences.h>
#include <nvs.h>
#include <initializer_list>
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <freertos/semphr.h>

#define CFG_DEFAULT_TCP_PORT    23

static Preferences prefs;
static AirBridgeConfig cfg;
static uint32_t config_revision = 0;
static uint32_t section_revisions[static_cast<size_t>(Config::Section::Count)] = {};
static uint32_t selection_revisions[static_cast<size_t>(Config::Section::Count)] = {};
static_assert(sizeof(section_revisions) / sizeof(*section_revisions) <= 32, "Config wake mask is too small");
static bool onboarding_done = false;
static bool onboarding_stored = false;

// Also consumed by generate_web_ui.py; field membership lives in kv_table.
enum class SectionView : uint8_t { General, Storage, Hidden };
static const struct {
    Config::Section section;
    const char *name;
    const char *label;
    SectionView view = SectionView::General;
} config_sections[] = {
    {Config::Section::Network, "network", "Network"},
    {Config::Section::Access, "access", "Web access"},
    {Config::Section::Time, "time", "Time"},
    {Config::Section::Oximetry, "oximetry", "Oximetry"},
    {Config::Section::Uart, "uart", "UART"},
    {Config::Section::Smb, "smb", "SMB", SectionView::Storage},
    {Config::Section::SleepHq, "sleephq", "SleepHQ", SectionView::Storage},
    {Config::Section::Nfs, "nfs", "NFS", SectionView::Storage},
    {Config::Section::Aerivue, "aerivue", "Aerivue", SectionView::Storage},
    {Config::Section::BreathingRoom, "breathingroom", "Breathing Room", SectionView::Storage},
    {Config::Section::Updates, "updates", "Firmware updates"},
    {Config::Section::Logging, "logging", "Logging"},
#if AB_WIREGUARD_ENABLED
    {Config::Section::Vpn, "vpn", "VPN (WireGuard)"},
#endif
};

struct KVEntry {
    const char *key;
    const char *nvs_key;
    enum { STR, U8, U16, U32, BOOL
#if AB_WIREGUARD_ENABLED
        , WG_MODE
#endif
    } type;
    void *(*field)(AirBridgeConfig &);
    union Default {
        const char *text;
        uint32_t number;
        constexpr Default(const char *value) : text(value) {}
        constexpr Default(uint32_t value) : number(value) {}
    } initial;
    bool sensitive;
    Config::Section section;
    enum Role : uint8_t { Ordinary, OximetrySelection, ImportKey } role = Ordinary;
};

#define KV_FIELD(f) [](AirBridgeConfig &target) -> void * { return &target.f; }
#define KV_STR(k, n, f, d, s) {k, n, KVEntry::STR, KV_FIELD(f), {d}, false, Config::Section::s}
#define KV_SECRET(k, n, f, d, s) {k, n, KVEntry::STR, KV_FIELD(f), {d}, true, Config::Section::s}
#define KV_TOKEN(k, n, f, d, s) {k, n, KVEntry::STR, KV_FIELD(f), {d}, true, Config::Section::s, KVEntry::ImportKey}
#define KV_U8(k, n, f, d, s) {k, n, KVEntry::U8, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s}
#define KV_U16(k, n, f, d, s) {k, n, KVEntry::U16, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s}
#define KV_U32(k, n, f, d, s) {k, n, KVEntry::U32, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s}
// Choice labels are used at build time, not retained in firmware RAM.
#define KV_ENUM(k, n, f, d, s, ...) KV_U8(k, n, f, d, s)
#define KV_LANGUAGE(k, n, f, d, s) KV_STR(k, n, f, d, s)
#define KV_THEME(k, n, f, d, s) KV_STR(k, n, f, d, s)
#define KV_BOOL(k, n, f, d, s, ...) {k, n, KVEntry::BOOL, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s}
#define KV_OXI_STR(k, n, f, d, s) {k, n, KVEntry::STR, KV_FIELD(f), {d}, false, Config::Section::s, KVEntry::OximetrySelection}
#define KV_OXI_BOOL(k, n, f, d, s, ...) {k, n, KVEntry::BOOL, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s, KVEntry::OximetrySelection}
#define KV_WG_MODE(k, n, f, d, s, ...) {k, n, KVEntry::WG_MODE, KV_FIELD(f), {uint32_t(d)}, false, Config::Section::s}

static const KVEntry kv_table[] = {
    KV_STR("hostname", "hostname", hostname, DEFAULT_HOSTNAME, Network),
    KV_ENUM("wifi_mode", "wifi_mode", wifi_mode, WIFI_MODE_AUTO, Network, "0=Auto (STA + AP fallback)", "1=AP only", "2=Off", "3=STA only", "4=STA+AP always"),
    KV_BOOL("wifi_roam", "wifi_roam", wifi_roam, true, Network),
    KV_STR("wifi_country", "wifi_country", wifi_country, "01", Network),
    KV_U16("tcp_port", "tcp_port", tcp_port, CFG_DEFAULT_TCP_PORT, Uart),
    KV_BOOL("oxi_enabled", "oxi_enabled", oxi_enabled, true, Oximetry),
    KV_BOOL("oxi_auto_start", "oxi_autostart", oxi_auto_start, true, Oximetry),
    KV_BOOL("oxi_feed_therapy_only", "oxi_thronly", oxi_feed_therapy_only, false, Oximetry),
    KV_U16("oxi_interval_ms", "oxi_interval", oxi_interval_ms, 500, Oximetry),
    KV_BOOL("oxi_lframe_continuous", "oxi_lframe_cont", oxi_lframe_continuous, true, Oximetry),
    KV_STR("oxi_priorities", "oxi_priorities", oxi_priorities, "auto", Oximetry),
    KV_U16("uart_cmd_timeout_ms", "uart_timeout", uart_cmd_timeout_ms, 500, Uart),
    KV_BOOL("allow_transparent_during_therapy", "allow_transp", allow_transparent_during_therapy, false, Uart),
    KV_U16("debug_port", "debug_port", debug_port, 8023, Logging),
    KV_BOOL("syslog_en", "syslog_en", syslog_enabled, false, Logging),
    KV_STR("syslog_host", "syslog_host", syslog_host, "", Logging),
    KV_U16("syslog_port", "syslog_port", syslog_port, 514, Logging),
    KV_U16("http_port", "http_port", http_port, 80, Access),
    KV_STR("http_user", "http_user", http_user, "admin", Access),
    KV_SECRET("http_pass", "http_pass", http_pass, "airbridge", Access),
    KV_STR("auth_whitelist", "auth_wl", auth_whitelist, "", Access),
    KV_LANGUAGE("ui_language", "ui_language", ui_language, "auto", Access),
    KV_THEME("ui_theme", "ui_theme", ui_theme, "auto", Access),
    KV_STR("update_url", "update_url", update_url, AB_DEFAULT_UPDATE_URL, Updates),
    KV_STR("ntp_server", "ntp_server", ntp_server, "", Time),
    KV_STR("tz", "tz", tz, "UTC0", Time),
    KV_BOOL("resmed_time", "resmed_time", resmed_time, true, Time),
    KV_U16("udp_oxi_port", "udp_oxi_port", udp_oxi_port, 8025, Oximetry),
    KV_BOOL("smb_enabled", "smb_enable", smb_enabled, false, Smb),
    KV_BOOL("smb_auto_after_therapy", "smb_auto", smb_auto_after_therapy, true, Smb, "0=Manual", "1=Automatic"),
    KV_BOOL("smb_daily_verify", "smb_verify", smb_daily_verify, false, Smb),
    KV_STR("smb_endpoint", "smb_ep", smb_endpoint, "", Smb),
    KV_STR("smb_user", "smb_user", smb_user, "", Smb),
    KV_SECRET("smb_password", "smb_pass", smb_password, "", Smb),
    KV_BOOL("nfs_enabled", "nfs_enable", nfs_enabled, false, Nfs),
    KV_BOOL("nfs_auto_after_therapy", "nfs_auto", nfs_auto_after_therapy, true, Nfs, "0=Manual", "1=Automatic"),
    KV_BOOL("nfs_daily_verify", "nfs_verify", nfs_daily_verify, false, Nfs),
    KV_STR("nfs_host", "nfs_host", nfs_host, "", Nfs),
    KV_STR("nfs_export", "nfs_export", nfs_export, "", Nfs),
    KV_STR("nfs_dir", "nfs_dir", nfs_dir, "", Nfs),
    KV_U32("nfs_uid", "nfs_uid", nfs_uid, 65534, Nfs),
    KV_U32("nfs_gid", "nfs_gid", nfs_gid, 65534, Nfs),
    KV_BOOL("sleephq_enabled", "shq_enable", sleephq_enabled, false, SleepHq),
    KV_BOOL("sleephq_auto_after_therapy", "shq_auto", sleephq_auto_after_therapy, true, SleepHq, "0=Manual", "1=Automatic"),
    KV_STR("sleephq_client_id", "shq_id", sleephq_client_id, "", SleepHq),
    KV_SECRET("sleephq_client_secret", "shq_secret", sleephq_client_secret, "", SleepHq),
    KV_STR("sleephq_team_id", "shq_team", sleephq_team_id, "", SleepHq),
    KV_STR("sleephq_device_id", "shq_device", sleephq_device_id, "", SleepHq),
    KV_OXI_BOOL("sleephq_prefer_bin", "shq_bin", sleephq_prefer_bin, false, SleepHq, "0=CSV", "1=BIN"),
    KV_OXI_STR("sleephq_oximetry_source", "shq_oxi", sleephq_oximetry_source, "", SleepHq),
    KV_BOOL("aerivue_enabled", "aer_enable", aerivue_enabled, false, Aerivue),
    KV_BOOL("aerivue_auto_after_therapy", "aer_auto", aerivue_auto_after_therapy, true, Aerivue, "0=Manual", "1=Automatic"),
    KV_TOKEN("aerivue_key", "aer_key", aerivue_key, "", Aerivue),
    KV_OXI_BOOL("aerivue_prefer_bin", "aer_bin", aerivue_prefer_bin, false, Aerivue, "0=CSV", "1=BIN"),
    KV_OXI_STR("aerivue_oximetry_source", "aer_oxi", aerivue_oximetry_source, "", Aerivue),
    KV_BOOL("breathingroom_enabled", "br_en", breathingroom_enabled, false, BreathingRoom),
    KV_BOOL("breathingroom_auto_after_therapy", "br_auto", breathingroom_auto_after_therapy, true, BreathingRoom, "0=Manual", "1=Automatic"),
    KV_TOKEN("breathingroom_token", "br_token", breathingroom_token, "", BreathingRoom),
    KV_OXI_BOOL("breathingroom_prefer_bin", "br_bin", breathingroom_prefer_bin, false, BreathingRoom, "0=CSV", "1=BIN"),
    KV_OXI_STR("breathingroom_oximetry_source", "br_oxi", breathingroom_oximetry_source, "", BreathingRoom),
#if AB_WIREGUARD_ENABLED
    KV_WG_MODE("wg_mode", "wg_mode", wireguard.mode, 0, Vpn, "off=Off", "away=Away from home Wi-Fi", "always=Always"),
    KV_STR("wg_home", "wg_home", wireguard.home_ssids, "", Vpn),
    KV_STR("wg_addr", "wg_addr", wireguard.address, "", Vpn),
    KV_SECRET("wg_key", "wg_key", wireguard.private_key, "", Vpn),
    KV_STR("wg_peer", "wg_peer", wireguard.peer_public_key, "", Vpn),
    KV_SECRET("wg_psk", "wg_psk", wireguard.preshared_key, "", Vpn),
    KV_STR("wg_ep", "wg_ep", wireguard.endpoint, "", Vpn),
    KV_U16("wg_ka", "wg_ka", wireguard.keepalive_s, aircannect::AC_WIREGUARD_DEFAULT_KEEPALIVE_S, Vpn),
    KV_STR("wg_allowed", "wg_allowed", wireguard.allowed_ips, aircannect::AC_WIREGUARD_DEFAULT_ALLOWED_IPS, Vpn),
    KV_STR("wg_dns", "wg_dns", wireguard.dns, "", Vpn),
#endif
};

static StaticSemaphore_t config_mutex_storage;
static SemaphoreHandle_t config_mutex = nullptr;

Config::Guard::Guard() {
    if (config_mutex) xSemaphoreTakeRecursive(config_mutex, portMAX_DELAY);
}

Config::Guard::~Guard() {
    if (config_mutex) xSemaphoreGiveRecursive(config_mutex);
}

static OxiUpdate next_oxi;
static bool oxi_ready, priorities_edited, priorities_retry;

static void publish_oximetry(OxiPriorities *priorities) {
    next_oxi.settings = {cfg.oxi_enabled, cfg.oxi_auto_start, cfg.oxi_feed_therapy_only,
                         cfg.oxi_lframe_continuous, cfg.oxi_interval_ms, cfg.udp_oxi_port};
    if (priorities) {
        next_oxi.priorities = std::move(*priorities);
        next_oxi.rebind = true;
        priorities_edited = false;
    }
    __atomic_store_n(&oxi_ready, true, __ATOMIC_RELEASE);
}

bool Config::take_oximetry(OxiUpdate &out) {
    if (!__atomic_load_n(&oxi_ready, __ATOMIC_ACQUIRE)) return false;
    if (config_mutex && xSemaphoreTakeRecursive(config_mutex, 0) != pdTRUE) return false;
    out = std::move(next_oxi);
    next_oxi = {};
    __atomic_store_n(&oxi_ready, false, __ATOMIC_RELEASE);
    if (config_mutex) xSemaphoreGiveRecursive(config_mutex);
    return true;
}

#if AB_WIREGUARD_ENABLED
static aircannect::WireguardConfig saved_wireguard, published_wireguard;
static uint32_t wireguard_revision = 0;

static void publish_wireguard() {
    auto parsed = cfg.wireguard;
    aircannect::normalize_wireguard_config(parsed);
    const auto &current = published_wireguard;
    if (wireguard_revision && current.mode == parsed.mode &&
        current.home_ssids == parsed.home_ssids && current.address == parsed.address &&
        current.private_key == parsed.private_key && current.peer_public_key == parsed.peer_public_key &&
        current.preshared_key == parsed.preshared_key && current.endpoint == parsed.endpoint &&
        current.keepalive_s == parsed.keepalive_s && current.allowed_ips == parsed.allowed_ips &&
        current.dns == parsed.dns) return;
    published_wireguard = parsed;
    ++wireguard_revision;
    if (!wireguard_revision) ++wireguard_revision;
}

bool Config::copy_wireguard(aircannect::WireguardConfig &out, uint32_t &revision) {
    if (!config_mutex || xSemaphoreTakeRecursive(config_mutex, 0) != pdTRUE) return false;
    const bool changed = revision != wireguard_revision;
    if (changed) {
        out = published_wireguard;
        revision = wireguard_revision;
    }
    xSemaphoreGiveRecursive(config_mutex);
    return changed;
}
#endif

static void reset_value(const KVEntry &entry, AirBridgeConfig &target = cfg) {
    auto *ptr = entry.field(target);
    switch (entry.type) {
        case KVEntry::STR:  *(String *)ptr = entry.initial.text; break;
        case KVEntry::U8:   *(uint8_t *)ptr = entry.initial.number; break;
        case KVEntry::U16:  *(uint16_t *)ptr = entry.initial.number; break;
        case KVEntry::U32:  *(uint32_t *)ptr = entry.initial.number; break;
        case KVEntry::BOOL: *(bool *)ptr = entry.initial.number; break;
#if AB_WIREGUARD_ENABLED
        case KVEntry::WG_MODE: *(aircannect::WireguardMode *)ptr = aircannect::WireguardMode(entry.initial.number); break;
#endif
    }
}

static void apply_defaults() {
    for (const KVEntry &entry : kv_table) reset_value(entry);
    for (auto &revision : section_revisions) __atomic_add_fetch(&revision, 1, __ATOMIC_RELEASE);
    TaskCoordination::changed();
    cfg.wifi_net_count = 0;
    for (int i = 0; i < WIFI_MAX_NETWORKS; i++) {
        cfg.wifi_nets[i].ssid = "";
        cfg.wifi_nets[i].pass = "";
        cfg.wifi_nets[i].enabled = false;
    }
}

void Config::init() {
    config_mutex = xSemaphoreCreateRecursiveMutexStatic(&config_mutex_storage);
    apply_defaults();
    prefs.begin("airbridge", false);
}

struct StoredNetworks {
    uint8_t version, count;
    struct Entry { uint8_t enabled; char ssid[33], pass[65]; } entries[WIFI_MAX_NETWORKS];
};
static_assert(sizeof(StoredNetworks) == 398, "WiFi profile layout");

static bool decode_wifi_nets(const StoredNetworks &stored) {
    if (stored.version != 1 || stored.count > WIFI_MAX_NETWORKS) return false;
    for (uint8_t i = 0; i < stored.count; i++) {
        const auto &entry = stored.entries[i];
        if (entry.enabled > 1 || !entry.ssid[0] ||
            !memchr(entry.ssid, 0, sizeof(entry.ssid)) ||
            !memchr(entry.pass, 0, sizeof(entry.pass))) return false;
    }
    cfg.wifi_net_count = stored.count;
    for (uint8_t i = 0; i < WIFI_MAX_NETWORKS; i++) {
        const bool present = i < stored.count;
        cfg.wifi_nets[i].ssid = present ? stored.entries[i].ssid : "";
        cfg.wifi_nets[i].pass = present ? stored.entries[i].pass : "";
        cfg.wifi_nets[i].enabled = present && stored.entries[i].enabled;
    }
    return true;
}

static void load_wifi_nets(bool migrate = true) {
    Preferences wp;
    // writable: we may need to scrub legacy bssid_<i>/chan_<i> keys after
    // migrating them to NetworkHints.
    wp.begin("wnet", false);
    if (wp.isKey("profiles")) {
        StoredNetworks stored = {};
        if (wp.getBytesLength("profiles") != sizeof(stored) ||
            wp.getBytes("profiles", &stored, sizeof(stored)) != sizeof(stored) ||
            !decode_wifi_nets(stored)) {
            cfg.wifi_net_count = 0;
            Log::logf(CAT_CONFIG, LOG_ERROR, "Invalid saved WiFi profiles\n");
        }
        wp.end();
        return;
    }
    cfg.wifi_net_count = wp.getUChar("count", 0);
    if (cfg.wifi_net_count > WIFI_MAX_NETWORKS) cfg.wifi_net_count = WIFI_MAX_NETWORKS;
    for (int i = 0; i < cfg.wifi_net_count; i++) {
        char key[14];
        snprintf(key, sizeof(key), "ssid_%d", i);
        cfg.wifi_nets[i].ssid = wp.getString(key, "");
        snprintf(key, sizeof(key), "pass_%d", i);
        cfg.wifi_nets[i].pass = wp.getString(key, "");
        snprintf(key, sizeof(key), "ena_%d", i);
        cfg.wifi_nets[i].enabled = wp.getBool(key, true) && cfg.wifi_nets[i].ssid.length() > 0;

        // Legacy hint keys: bssid_<i> + chan_<i> used to live here. Migrate
        // any populated values into NetworkHints, then nuke the old keys.
        // Preferences::remove is a no-op on missing keys.
        uint8_t bssid[6] = {0};
        snprintf(key, sizeof(key), "bssid_%d", i);
        wp.getBytes(key, bssid, 6);
        wp.remove(key);
        snprintf(key, sizeof(key), "chan_%d", i);
        uint8_t channel = wp.getUChar(key, 0);
        wp.remove(key);
        const uint8_t zero[6] = {0};
        if (channel > 0 && memcmp(bssid, zero, 6) != 0 &&
            cfg.wifi_nets[i].ssid.length() > 0) {
            NetworkHints::upsert(cfg.wifi_nets[i].ssid.c_str(),
                                 bssid, channel, false);
        }
    }
    wp.end();

    // migrate from old single wifi_ssid/wifi_pass
    if (cfg.wifi_net_count == 0) {
        String old_ssid = prefs.getString("wifi_ssid", "");
        if (old_ssid.length() > 0) {
            cfg.wifi_nets[0].ssid = old_ssid;
            cfg.wifi_nets[0].pass = prefs.getString("wifi_pass", "");
            cfg.wifi_nets[0].enabled = true;
            cfg.wifi_net_count = 1;
            if (migrate && Config::save_wifi_nets()) {
                prefs.remove("wifi_ssid");
                prefs.remove("wifi_pass");
            }
        }
    }
}

static void apply_syslog() {
    if (!Log::configure_syslog(cfg.syslog_enabled, cfg.syslog_host.c_str(),
                               cfg.syslog_port, cfg.hostname.c_str())) {
        Log::logf(CAT_GENERAL, LOG_WARN, "[LOG] Cannot enable syslog\n");
    }
}

// Preferences returns the default for both a missing string and a read
// error. Only a genuinely absent profile permits automatic selection.
struct SavedPriorities {
    static constexpr auto Key = "oxi_priorities";
    std::unique_ptr<char[], decltype(&aircannect::Memory::free)> text{nullptr, aircannect::Memory::free};

    esp_err_t read(nvs_handle_t handle) {
        size_t bytes = 0;
        auto error = nvs_get_str(handle, Key, nullptr, &bytes);
        if (error == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
        if (error != ESP_OK) return error;
        if (!bytes) return ESP_FAIL;
        text.reset(static_cast<char *>(aircannect::Memory::alloc_large(bytes)));
        if (!text) return ESP_ERR_NO_MEM;
        return nvs_get_str(handle, Key, text.get(), &bytes);
    }

    bool restore(nvs_handle_t handle) const {
        const auto error = text ? nvs_set_str(handle, Key, text.get()) : nvs_erase_key(handle, Key);
        return error == ESP_OK && nvs_commit(handle) == ESP_OK;
    }
};

static bool load_values() {
    priorities_edited = false;
    bool legacy = prefs.isKey("wifi_ssid");
    for (const KVEntry &entry : kv_table) {
        reset_value(entry);
        auto *ptr = entry.field(cfg);
        if (ptr == &cfg.oxi_priorities) {
            SavedPriorities saved;
            nvs_handle_t handle;
            auto error = nvs_open("airbridge", NVS_READONLY, &handle);
            if (error == ESP_OK) {
                error = saved.read(handle);
                nvs_close(handle);
            } else if (error == ESP_ERR_NVS_NOT_FOUND) continue;
            if (error == ESP_OK && !saved.text) continue;
            if (error == ESP_OK) {
                legacy = true;
                cfg.oxi_priorities = saved.text.get();
                if (cfg.oxi_priorities == saved.text.get()) continue;
                error = ESP_ERR_NO_MEM;
            }
            Log::logf(CAT_CONFIG, LOG_ERROR, "Cannot read oximetry priorities: %s\n", esp_err_to_name(error));
            cfg.oxi_priorities = "custom||||";
            continue;
        }
        if (!prefs.isKey(entry.nvs_key)) continue;
        legacy = true;
        switch (entry.type) {
            case KVEntry::STR: {
                auto &value = *(String *)ptr;
                value = prefs.getString(entry.nvs_key, value);
                break;
            }
            case KVEntry::U8: {
                auto &value = *(uint8_t *)ptr;
                value = prefs.getUChar(entry.nvs_key, value);
                break;
            }
            case KVEntry::U16: {
                auto &value = *(uint16_t *)ptr;
                value = prefs.getUShort(entry.nvs_key, value);
                break;
            }
            case KVEntry::U32: {
                auto &value = *(uint32_t *)ptr;
                value = prefs.getULong(entry.nvs_key, value);
                break;
            }
            case KVEntry::BOOL: {
                auto &value = *(bool *)ptr;
                value = prefs.getBool(entry.nvs_key, value);
                break;
            }
#if AB_WIREGUARD_ENABLED
            case KVEntry::WG_MODE:
                *(aircannect::WireguardMode *)ptr = aircannect::WireguardMode(prefs.getUChar(entry.nvs_key, 0));
                break;
#endif
        }
    }
    for (auto &revision : section_revisions) __atomic_add_fetch(&revision, 1, __ATOMIC_RELEASE);
    TaskCoordination::changed();
    return legacy;
}

void Config::load() {
    Guard guard;
    bool legacy = load_values();
    OxiPriorities priorities;
    const auto parsed = OxiPriorities::parse(cfg.oxi_priorities.c_str(), &priorities);
    priorities_retry = parsed == OxiPriorities::Result::NoMemory;
    if (parsed != OxiPriorities::Result::Valid) {
        // Keep valid text for an explicit retry. Neither a read failure
        // nor a malformed list may activate unselected sensors.
        priorities.custom = true;
        if (!priorities_retry) cfg.oxi_priorities = "custom||||";
        Log::logf(CAT_CONFIG, LOG_ERROR, "Oximetry priorities unavailable (%s), disabling all channels\n",
                  priorities_retry ? "no memory" : "invalid profile");
    }
    publish_oximetry(&priorities);
#if AB_WIREGUARD_ENABLED
    saved_wireguard = cfg.wireguard;
    aircannect::normalize_wireguard_config(cfg.wireguard);
    const char *reason = uint8_t(cfg.wireguard.mode) > uint8_t(aircannect::WireguardMode::Always)
        ? "bad_mode" : aircannect::wireguard_config_reject_reason(cfg.wireguard);
    if (reason) {
        Log::logf(CAT_CONFIG, LOG_WARN, "WireGuard disabled: %s\n", reason);
        cfg.wireguard.mode = aircannect::WireguardMode::Off;
    }
    publish_wireguard();
    cfg.wireguard = saved_wireguard;
#endif
    // Classify old installations before migration or any new settings are saved.
    nvs_handle_t networks;
    if (nvs_open("wnet", NVS_READONLY, &networks) == ESP_OK) {
        uint8_t count = 0;
        if (nvs_get_u8(networks, "count", &count) == ESP_OK && count > 0)
            legacy = true;
        nvs_close(networks);
    }
    onboarding_stored = prefs.isKey("onboard");
    onboarding_done = onboarding_stored ? prefs.getBool("onboard", false) : legacy;
    if (!onboarding_stored)
        onboarding_stored = prefs.putBool("onboard", onboarding_done) == 1;
    load_wifi_nets();
    apply_syslog();
}

static esp_err_t store_value(nvs_handle_t handle, const KVEntry &entry) {
    auto *ptr = entry.field(cfg);
    switch (entry.type) {
        case KVEntry::STR: return nvs_set_str(handle, entry.nvs_key, ((String *)ptr)->c_str());
        case KVEntry::U8: return nvs_set_u8(handle, entry.nvs_key, *(uint8_t *)ptr);
        case KVEntry::U16: return nvs_set_u16(handle, entry.nvs_key, *(uint16_t *)ptr);
        case KVEntry::U32: return nvs_set_u32(handle, entry.nvs_key, *(uint32_t *)ptr);
        case KVEntry::BOOL: return nvs_set_u8(handle, entry.nvs_key, *(bool *)ptr);
#if AB_WIREGUARD_ENABLED
        case KVEntry::WG_MODE: return nvs_set_u8(handle, entry.nvs_key, uint8_t(*(aircannect::WireguardMode *)ptr));
#endif
    }
    return ESP_ERR_INVALID_ARG;
}

static bool store_onboarding_marker() {
    if (!onboarding_stored)
        onboarding_stored = prefs.putBool("onboard", onboarding_done) == 1;
    return onboarding_stored;
}

bool Config::migrate_update_url(const char *from, const char *to) {
    Guard guard;
    if (cfg.update_url != from) return false;
    String replacement(to);
    if (!replacement.length() || replacement.length() != strlen(to) ||
        !store_onboarding_marker() ||
        prefs.putString("update_url", to) != replacement.length()) return false;
    cfg.update_url = std::move(replacement);
    __atomic_add_fetch(&section_revisions[static_cast<size_t>(Section::Updates)], 1, __ATOMIC_RELEASE);
    __atomic_add_fetch(&config_revision, 1, __ATOMIC_RELEASE);
    return true;
}

bool Config::save(const char **reason) {
    Guard guard;
    if (reason) *reason = "nvs_save_failed";
#if AB_WIREGUARD_ENABLED
    aircannect::normalize_wireguard_config(cfg.wireguard);
    const char *invalid = aircannect::wireguard_config_reject_reason(cfg.wireguard);
    if (uint8_t(cfg.wireguard.mode) > uint8_t(aircannect::WireguardMode::Always)) invalid = "bad_mode";
    if (invalid) {
        if (reason) *reason = invalid;
        Log::logf(CAT_CONFIG, LOG_WARN, "WireGuard configuration rejected: %s\n", invalid);
        return false;
    }
#endif
    OxiPriorities priorities;
    if (priorities_edited) {
        const auto result = OxiPriorities::parse(cfg.oxi_priorities.c_str(), &priorities);
        if (result != OxiPriorities::Result::Valid) {
            if (reason) *reason = result == OxiPriorities::Result::NoMemory ? "no_memory" : "invalid_oxi_priorities";
            return false;
        }
    }
    if (!store_onboarding_marker()) {
        Log::logf(CAT_CONFIG, LOG_ERROR, "Save failed: onboarding marker\n");
        load_values();
        return false;
    }
    nvs_handle_t handle;
    esp_err_t error = nvs_open("airbridge", NVS_READWRITE, &handle);
    if (error != ESP_OK) {
        Log::logf(CAT_CONFIG, LOG_ERROR, "Save failed: NVS open: %s\n", esp_err_to_name(error));
        load_values();
        return false;
    }
    SavedPriorities previous;
    if (priorities_edited && (error = previous.read(handle)) != ESP_OK) {
        nvs_close(handle);
        if (reason && error == ESP_ERR_NO_MEM) *reason = "no_memory";
        Log::logf(CAT_CONFIG, LOG_ERROR, "Cannot back up oximetry priorities: %s\n", esp_err_to_name(error));
        return false;
    }
    const char *stage = "commit";
    bool priorities_written = false;
#if AB_WIREGUARD_ENABLED
    bool wireguard_written = false;
#endif
    for (const KVEntry &entry : kv_table) {
        const bool profile = entry.field(cfg) == &cfg.oxi_priorities;
        if (profile && !priorities_edited) continue;
        error = store_value(handle, entry);
        if (error != ESP_OK) { stage = entry.nvs_key; break; }
        priorities_written |= profile;
#if AB_WIREGUARD_ENABLED
        wireguard_written |= entry.section == Section::Vpn;
#endif
    }
    if (error == ESP_OK) error = nvs_commit(handle);
    if (error != ESP_OK && priorities_written && !previous.restore(handle))
        Log::logf(CAT_CONFIG, LOG_ERROR, "Cannot restore saved oximetry priorities\n");
#if AB_WIREGUARD_ENABLED
    if (error != ESP_OK && wireguard_written) {
        cfg.wireguard = saved_wireguard;
        esp_err_t restored = ESP_OK;
        for (const auto &entry : kv_table) {
            if (entry.section != Section::Vpn) continue;
            const esp_err_t result = store_value(handle, entry);
            if (result != ESP_OK) restored = result;
        }
        if (restored == ESP_OK) restored = nvs_commit(handle);
        if (restored != ESP_OK)
            Log::logf(CAT_CONFIG, LOG_ERROR, "Cannot restore saved WireGuard configuration\n");
    }
#endif
    nvs_close(handle);
    if (error != ESP_OK) {
        Log::logf(CAT_CONFIG, LOG_ERROR, "Save failed: %s: %s\n", stage, esp_err_to_name(error));
        load_values();
    } else {
        if (priorities_edited) priorities_retry = false;
        publish_oximetry(priorities_edited ? &priorities : nullptr);
    }
    apply_syslog();
#if AB_WIREGUARD_ENABLED
    if (error == ESP_OK) {
        saved_wireguard = cfg.wireguard;
        publish_wireguard();
    }
#endif
    __atomic_add_fetch(&config_revision, 1, __ATOMIC_RELEASE);
    if (error == ESP_OK && reason) *reason = nullptr;
    if (error == ESP_OK) Log::logf(CAT_CONFIG, LOG_INFO, "Configuration saved\n");
    return error == ESP_OK;
}

bool Config::onboarding_complete() {
    return __atomic_load_n(&onboarding_done, __ATOMIC_ACQUIRE);
}

bool Config::complete_onboarding(const char *user, const char *password) {
    const String previous_user = cfg.http_user;
    const String previous_password = cfg.http_pass;
    if (user) cfg.http_user = user;
    if (password) cfg.http_pass = password;
    if (((user || password) && !save()) || prefs.putBool("onboard", true) != 1) {
        cfg.http_user = previous_user;
        cfg.http_pass = previous_password;
        return false;
    }
    __atomic_store_n(&onboarding_done, true, __ATOMIC_RELEASE);
    onboarding_stored = true;
    __atomic_add_fetch(&config_revision, 1, __ATOMIC_RELEASE);
    return true;
}

uint32_t Config::revision(Section section) {
    return __atomic_load_n(section == Section::All ? &config_revision :
        &section_revisions[static_cast<size_t>(section)], __ATOMIC_ACQUIRE);
}

uint32_t Config::selection_revision(Section section) {
    return __atomic_load_n(&selection_revisions[static_cast<size_t>(section)], __ATOMIC_ACQUIRE);
}

void Config::reset_defaults() {
    Guard guard;
    prefs.clear();
    onboarding_done = false;
    onboarding_stored = false;
    apply_defaults();
    priorities_edited = true;
#if AB_WIREGUARD_ENABLED
    saved_wireguard = cfg.wireguard;
    publish_wireguard();
#endif
    save();
}

AirBridgeConfig& Config::get() {
    return cfg;
}


static void format_value(const KVEntry &entry, String &out) {
    auto *ptr = entry.field(cfg);
    switch (entry.type) {
        case KVEntry::STR:  out = *(String *)ptr; break;
        case KVEntry::U8:   out = String(*(uint8_t *)ptr); break;
        case KVEntry::U16:  out = String(*(uint16_t *)ptr); break;
        case KVEntry::U32:  out = String(*(uint32_t *)ptr); break;
        case KVEntry::BOOL: out = *(bool *)ptr ? "1" : "0"; break;
#if AB_WIREGUARD_ENABLED
        case KVEntry::WG_MODE: out = aircannect::wireguard_mode_name(*(aircannect::WireguardMode *)ptr); break;
#endif
    }
}

bool Config::get_value(const char *key, String &out) {
    Guard guard;
    for (const KVEntry &entry : kv_table) {
        if (strcasecmp(key, entry.key) == 0) {
            format_value(entry, out);
            return true;
        }
    }
    return false;
}

bool Config::is_sensitive(const char *key) {
    for (const KVEntry &entry : kv_table)
        if (strcasecmp(key, entry.key) == 0) return entry.sensitive;
    return false;
}

const char *Config::ui_language() {
    for (const char *tag : UI_LANGUAGE_TAGS)
        if (cfg.ui_language == tag) return tag;
    return "auto";
}

const char *Config::ui_theme() {
    for (const char *id : UI_THEME_IDS)
        if (cfg.ui_theme == id) return id;
    return "auto";
}

static bool valid_nfs_host(const char *host) {
    if (strlen(host) >= aircannect::AC_STORAGE_REMOTE_HOST_MAX) return false;
    in6_addr ip{};
    if (inet_pton(AF_INET, host, &ip) == 1 || inet_pton(AF_INET6, host, &ip) == 1) return true;
    bool numeric = true;
    const char *label = host;
    for (const char *p = host;; ++p) {
        if (!*p || *p == '.') {
            if (p == label || p - label > 63 || *label == '-' || p[-1] == '-') return false;
            if (!*p) return !numeric;
            label = p + 1;
        } else if (*p < '0' || *p > '9') {
            if (*p != '-' && !(*p >= 'a' && *p <= 'z') && !(*p >= 'A' && *p <= 'Z')) return false;
            numeric = false;
        }
    }
}

static bool assign_value(AirBridgeConfig &target, Config::Section section,
                         const char *key, const char *value, const KVEntry **modified = nullptr) {
    using Config::Section;
    using Config::ImportKeyMax;
#if AB_WIREGUARD_ENABLED
    if (!strcasecmp(key, "wg_ka")) {
        uint32_t number;
        if (!aircannect::parse_uint32_decimal(value, number) || number > UINT16_MAX) return false;
    }
#endif
    if (strcasecmp(key, "ui_theme") == 0 && strcmp(value, "auto") != 0) {
        bool supported = false;
        for (const char *id : UI_THEME_IDS)
            if (strcmp(value, id) == 0) supported = true;
        if (!supported) return false;
    }
    if (strcasecmp(key, "ui_language") == 0 && strcmp(value, "auto") != 0) {
        bool supported = false;
        for (const char *tag : UI_LANGUAGE_TAGS)
            if (strcmp(value, tag) == 0) supported = true;
        if (!supported) return false;
    }
    if (strcasecmp(key, "auth_whitelist") == 0) {
        if (!aircannect::valid_auth_whitelist(value)) return false;
    } else if (strcasecmp(key, "syslog_host") == 0 && *value) {
        in_addr address;
        if (inet_pton(AF_INET, value, &address) != 1) return false;
    } else if (strcasecmp(key, "syslog_port") == 0) {
        char *end;
        unsigned long port = strtoul(value, &end, 10);
        if (*value < '0' || *value > '9' || *end || port == 0 || port > 65535)
            return false;
    } else if (strcasecmp(key, "syslog_en") == 0) {
        if (strcmp(value, "0") != 0 && strcmp(value, "1") != 0) return false;
    }

    for (const KVEntry &entry : kv_table) {
        if (strcasecmp(key, entry.key) == 0) {
            if (section != Section::All && section != entry.section) return false;
            auto *ptr = entry.field(target);
            bool changed = false;
            switch (entry.type) {
            case KVEntry::STR: {
                if (ptr == &target.oxi_priorities) {
                    if (OxiPriorities::parse(value) != OxiPriorities::Result::Valid) return false;
                    changed = target.oxi_priorities != value;
                    if (changed) {
                        String replacement(value);
                        if (replacement != value) return false;
                        target.oxi_priorities = std::move(replacement);
                    }
                    break;
                }
                char path[std::max(aircannect::AC_STORAGE_NFS_EXPORT_MAX, ImportKeyMax) + 1];
                if (entry.role == KVEntry::ImportKey) {
                    const char *last = value + strlen(value);
                    while (value < last && isspace(static_cast<unsigned char>(*value))) ++value;
                    while (last > value && isspace(static_cast<unsigned char>(last[-1]))) --last;
                    const size_t n = last - value;
                    if (n > ImportKeyMax || (n && strspn(value, "*") == n)) return false;
                    for (auto *p = value; p < last; ++p)
                        if (*p < '!' || *p > '~') return false;
                    memcpy(path, value, n);
                    path[n] = 0;
                    value = path;
                }
                if (entry.section == Section::Nfs && *value) {
                    if (ptr == &target.nfs_host) {
                        if (!valid_nfs_host(value)) return false;
                    } else {
                        const bool relative = ptr == &target.nfs_dir;
                        auto length = strlen(value);
                        if (length > 1 && value[length - 1] == '/') --length;
                        if (length >= (relative ? aircannect::AC_STORAGE_REMOTE_BASE_MAX :
                                                 aircannect::AC_STORAGE_NFS_EXPORT_MAX)) return false;
                        path[0] = '/';
                        memcpy(path + relative, value, length);
                        path[length + relative] = 0;
                        if (!SdStorage::valid_path(path)) return false;
                        value = path + relative;
                    }
                }
                if (entry.role == KVEntry::OximetrySelection && *value) {
                    std::string_view id(value);
                    if (id.substr(0, 5) == "ring:") id.remove_prefix(5);
                    if (!O2Ring::valid_source(id)) return false;
                }
                changed = *(String*)ptr != value;
                *(String*)ptr = value;
                if (section != Section::All && *(String*)ptr != value) return false;
                break;
            }
            case KVEntry::U8:
                changed = *(uint8_t*)ptr != static_cast<uint8_t>(atoi(value));
                *(uint8_t*)ptr = atoi(value);
                break;
            case KVEntry::U16:
                changed = *(uint16_t*)ptr != static_cast<uint16_t>(atoi(value));
                *(uint16_t*)ptr = atoi(value);
                break;
            case KVEntry::U32: {
                uint32_t number;
                if (!aircannect::parse_uint32_decimal(value, number)) return false;
                changed = *(uint32_t*)ptr != number;
                *(uint32_t*)ptr = number;
                break;
            }
            case KVEntry::BOOL:
                changed = *(bool*)ptr != (atoi(value) != 0);
                *(bool*)ptr = (atoi(value) != 0);
                break;
#if AB_WIREGUARD_ENABLED
            case KVEntry::WG_MODE: {
                aircannect::WireguardMode mode;
                if (!aircannect::parse_wireguard_mode(value, mode)) return false;
                auto &current = *(aircannect::WireguardMode *)ptr;
                changed = current != mode;
                current = mode;
                break;
            }
#endif
            }
            if (changed && modified) *modified = &entry;
            return true;
        }
    }
    return false;
}

bool Config::set_value(const char *key, const char *value) {
    Guard guard;
    const KVEntry *entry = nullptr;
    if (!assign_value(cfg, Section::All, key, value, &entry)) return false;
    if (!entry && priorities_retry && !strcasecmp(key, "oxi_priorities")) priorities_edited = true;
    if (entry) {
        if (entry->field(cfg) == &cfg.oxi_priorities) priorities_edited = true;
        // Changing the selected recordings preserves the connection and CPAP receipts.
        auto &revisions = entry->role == KVEntry::OximetrySelection ? selection_revisions : section_revisions;
        __atomic_add_fetch(&revisions[static_cast<size_t>(entry->section)], 1, __ATOMIC_RELEASE);
        TaskCoordination::settings_changed(entry->section);
    }
    return true;
}

Config::SectionDraft::SectionDraft(Section section) : section(section) {
    for (const auto &entry : kv_table)
        if (entry.section == section) reset_value(entry, values_);
}

bool Config::SectionDraft::set_value(const char *key, const char *value) {
    if (section == Section::All || !assign_value(values_, section, key, value)) return false;
    if (is_sensitive(key)) secret_supplied_ = true;
    return true;
}

bool Config::parse_section(const char *name, Section &out) {
    for (const auto &entry : config_sections) {
        if (strcmp(name, entry.name) != 0) continue;
        out = entry.section;
        return true;
    }
    return false;
}

const char *Config::section_label(Section section) {
    for (const auto &entry : config_sections)
        if (entry.section == section) return entry.label;
    return nullptr;
}

Config::Update::Update() {
    priorities_were_edited_ = priorities_edited;
#if AB_WIREGUARD_ENABLED
    before_ = cfg.wireguard;
#endif
}

Config::Update::~Update() {
    if (!saved_) {
        if (previous_priorities_.length()) cfg.oxi_priorities = std::move(previous_priorities_);
        priorities_edited = priorities_were_edited_;
    }
#if AB_WIREGUARD_ENABLED
    if (!saved_) cfg.wireguard = before_;
#endif
}

bool Config::Update::set_value(const char *key, const char *value) {
    const bool priorities = !strcasecmp(key, "oxi_priorities");
    if (priorities && !previous_priorities_.length() && cfg.oxi_priorities != value) {
        previous_priorities_ = cfg.oxi_priorities;
        if (previous_priorities_ != cfg.oxi_priorities) {
            error_ = "no_memory";
            return false;
        }
    }
    const bool accepted = Config::set_value(key, value);
    if (!accepted && priorities) error_ = "invalid_oxi_priorities";
    if (!accepted && !strncasecmp(key, "wg_", 3)) error_ = "invalid_wireguard_value";
    has_values_ |= accepted;
    return accepted;
}

bool Config::Update::save(const char **error) {
    if (error_) { if (error) *error = error_; return false; }
    saved_ = !has_values_ || Config::save(error);
    return saved_;
}

void Config::foreach_kv(kv_visitor_fn fn, void *ctx, Section section) {
    Guard guard;
    String val;
    for (const KVEntry &entry : kv_table) {
        if (section != Section::All && entry.section != section) continue;
        format_value(entry, val);
        fn(entry.key, val, entry.sensitive, ctx);
    }
}

String Config::dump() {
    String out;
    // wifi networks
    for (int i = 0; i < cfg.wifi_net_count; i++) {
        out += "wifi_net_" + String(i) + "=" + cfg.wifi_nets[i].ssid;
        if (!cfg.wifi_nets[i].enabled) out += " [disabled]";
        out += "\n";
    }
    // KV table entries
    foreach_kv([](const char *key, const String &val, bool sensitive, void *p) {
        String v = val;
        if (sensitive && v.length() > 0) v = "****";
        *(String*)p += String(key) + "=" + v + "\n";
    }, &out);
    return out;
}


bool Config::save_wifi_nets() {
    const auto failed = []() { load_wifi_nets(false); return false; };
    if (!store_onboarding_marker()) return failed();
    if (cfg.wifi_net_count > WIFI_MAX_NETWORKS) return failed();
    StoredNetworks stored = {};
    stored.version = 1;
    stored.count = cfg.wifi_net_count;
    for (uint8_t i = 0; i < stored.count; i++) {
        const auto &net = cfg.wifi_nets[i];
        if (!net.ssid.length() || net.ssid.length() >= sizeof(stored.entries[i].ssid) ||
            net.pass.length() >= sizeof(stored.entries[i].pass)) return failed();
        stored.entries[i].enabled = net.enabled;
        strcpy(stored.entries[i].ssid, net.ssid.c_str());
        strcpy(stored.entries[i].pass, net.pass.c_str());
    }
    nvs_handle_t handle;
    esp_err_t error = nvs_open("wnet", NVS_READWRITE, &handle);
    if (error != ESP_OK) {
        Log::logf(CAT_CONFIG, LOG_ERROR, "WiFi profiles: NVS open failed: %s\n", esp_err_to_name(error));
        return failed();
    }
    const char *stage = "write";
    error = nvs_set_blob(handle, "profiles", &stored, sizeof(stored));
    if (error == ESP_OK) { stage = "commit"; error = nvs_commit(handle); }
    nvs_close(handle);
    if (error != ESP_OK) {
        Log::logf(CAT_CONFIG, LOG_ERROR, "WiFi profiles: %s failed: %s\n", stage, esp_err_to_name(error));
        return failed();
    }
    Log::logf(CAT_CONFIG, LOG_INFO, "WiFi profiles saved count=%u\n", stored.count);
    return true;
}

bool Config::add_network(const char *ssid, const char *pass) {
    if (cfg.wifi_net_count >= WIFI_MAX_NETWORKS) return false;
    int idx = cfg.wifi_net_count;
    cfg.wifi_nets[idx].ssid = ssid;
    cfg.wifi_nets[idx].pass = pass ? pass : "";
    cfg.wifi_nets[idx].enabled = true;
    cfg.wifi_net_count++;
    return save_wifi_nets();
}

bool Config::remove_network(uint8_t idx) {
    if (idx >= cfg.wifi_net_count) return false;
    // drop any cached hints for this SSID before the slot goes away
    NetworkHints::clear_for(cfg.wifi_nets[idx].ssid.c_str());
    // shift remaining entries down
    for (int i = idx; i < cfg.wifi_net_count - 1; i++)
        cfg.wifi_nets[i] = cfg.wifi_nets[i + 1];
    cfg.wifi_net_count--;
    // clear the vacated slot
    cfg.wifi_nets[cfg.wifi_net_count].ssid = "";
    cfg.wifi_nets[cfg.wifi_net_count].pass = "";
    cfg.wifi_nets[cfg.wifi_net_count].enabled = false;
    return save_wifi_nets();
}

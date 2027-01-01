#include "oxi_ble.h"
#include "task_coordination.h"
#include "oxi_ble_policy.h"
#include "oxi_ble_sensor.h"
#include "oxi_pc60fw.h"
#include "oxi_arbiter.h"
#include "wifi_setup.h"
#include "uart_arbiter.h"
#include "debug_log.h"
#include "app_config.h"
#include "crc.h"
#include "hex_util.h"

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <new>
#include <strings.h>
#include "nvs_optional.h"
#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_history.h"
#include "oxi_sources.h"
#endif

#define OXI_TASK_STACK      4096
#define OXI_TASK_PRIO       4
#define SCAN_DURATION_MS    10000

// The 20 ms / 1 s observer missed an advertising O2Ring for tens of seconds.
static constexpr uint16_t OBSERVE_INTERVAL_MS = 100;
static constexpr uint16_t OBSERVE_WINDOW_MS = 50;

static TaskHandle_t oxi_task_handle = nullptr;
static volatile oxi_state_t state = OXI_DISABLED;
static std::atomic<uint32_t> status_revision{0};
#if AB_STORAGE_HAS_SDCARD
static std::atomic<uint32_t> recordings_policy_revision{0};
#endif
static inline void set_state(oxi_state_t s) {
    if (state == s) return;
    state = s;
}
static volatile bool scan_requested = false;
static volatile bool active_scan_requested = false;
typedef enum { CONN_NONE, CONN_AUTO, CONN_USER } connect_mode_t;
struct ConnectRequest {
    connect_mode_t mode = CONN_NONE;
    char addr[18] = {};
};
static ConnectRequest pending_connect;
static portMUX_TYPE connect_mux = portMUX_INITIALIZER_UNLOCKED;

static void request_connect(connect_mode_t mode, const char *addr) {
    ConnectRequest request;
    request.mode = mode;
    snprintf(request.addr, sizeof(request.addr), "%s", addr ? addr : "");
    portENTER_CRITICAL(&connect_mux);
    if (mode != CONN_AUTO || pending_connect.mode != CONN_USER)
        pending_connect = request;
    portEXIT_CRITICAL(&connect_mux);
}

static bool take_connect_request(ConnectRequest &request) {
    portENTER_CRITICAL(&connect_mux);
    request = pending_connect;
    pending_connect = {};
    portEXIT_CRITICAL(&connect_mux);
    return request.mode != CONN_NONE;
}

static volatile bool disconnect_requested = false;  // drop connection, stay enabled
static volatile bool disable_requested = false;     // drop connection, disable scanning
static std::atomic<bool> enable_requested{false};
static volatile bool del_one_requested = false;
static volatile bool del_all_requested = false;
static char del_one_addr[18] = "";
static volatile bool ble_suspended = false;
static volatile bool suspend_enter_requested = false;  // handle entry side-effects in task
static std::atomic<bool> stop_scan_requested{false};

enum class MemoryPause { Ready, Requested, Releasing, Released, Rejected, Resume, Failed };
static std::atomic<MemoryPause> memory_pause{MemoryPause::Ready};
static SemaphoreHandle_t lifecycle_mutex = nullptr;

#define USER_CONNECT_RETRIES  3
#define USER_RETRY_DELAY_MS   2000
static volatile bool scan_complete = false;
static int scan_end_reason = 0;

static SemaphoreHandle_t scan_mutex = nullptr;
static oxi_scan_result_t scan_results[MAX_SCAN_RESULTS];
static int scan_result_count = 0;

// Known devices list
// For devices that don't use BLE bonding (O2Ring, CheckMe, etc.)
struct KnownDevice : oxi_known_device_t {
    uint8_t addr_type = 1;
    OxiBlePolicy::Holdoff holdoff;
    bool charging = false;
    uint32_t advertisements = 0;
    uint32_t first_advertisement_ms = 0;
};
static KnownDevice known_devices[MAX_KNOWN_DEVICES];
static int known_count = 0;
static portMUX_TYPE known_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t known_store_mutex = nullptr;
static std::atomic<bool> known_ready{false};
static OxiBlePolicy::Retry auto_retry;
static bool observing = false;
static uint32_t observing_since = 0;
static bool observed_pending = false;
struct ObservedDevice {
    char addr[18] = {};
    char name[32] = {};
    uint8_t addr_type = 0;
    int8_t rssi = 0;
    uint32_t received_ms = 0;
    uint32_t observing_ms = 0;
    uint32_t first_advertisement_ms = 0;
    uint32_t advertisements = 0;
};
static ObservedDevice observed_device;

static int known_index(const char *addr) {
    for (int i = 0; i < known_count; i++)
        if (strcasecmp(known_devices[i].addr, addr) == 0) return i;
    return -1;
}

static bool autoconnect_key(const char *addr, char key[15]) {
    if (!addr || strlen(addr) != 17) return false;
    key[0] = 'a';
    key[1] = 'c';
    for (int i = 0; i < 6; i++) {
        int high = aircannect::hex_nibble(addr[i * 3]);
        int low = aircannect::hex_nibble(addr[i * 3 + 1]);
        if (high < 0 || low < 0 || (i < 5 && addr[i * 3 + 2] != ':')) return false;
        key[2 + i * 2] = "0123456789abcdef"[high];
        key[3 + i * 2] = "0123456789abcdef"[low];
    }
    key[14] = 0;
    return true;
}

#if AB_STORAGE_HAS_SDCARD
// The export checkpoint survives reboot; reloading the same peers must reproduce its key.
static void publish_recordings_policy() {
    auto crc = crc32_ieee_initial();
    portENTER_CRITICAL(&known_mux);
    for (int i = 0; i < known_count; ++i) {
        const auto &device = known_devices[i];
        if (device.recordings)
            crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(device.addr), strlen(device.addr));
    }
    const auto revision = crc32_ieee_finish(crc);
    const bool changed = recordings_policy_revision.exchange(revision) != revision;
    portEXIT_CRITICAL(&known_mux);
    if (changed) TaskCoordination::changed();
}
#endif

static void known_load() {
    Preferences p;
    if (!open_optional_preferences(p, "oxi_known")) return;
    int count = p.getUChar("count", 0);
    for (int i = 0; i < count && i < MAX_KNOWN_DEVICES; i++) {
        char key[4];
        snprintf(key, sizeof(key), "a%d", i);
        String a = p.getString(key, "");
        char auto_key[15];
        if (!autoconnect_key(a.c_str(), auto_key) || known_index(a.c_str()) >= 0) continue;
        KnownDevice device;
        strlcpy(device.addr, a.c_str(), sizeof(device.addr));
        device.autoconnect = p.getBool(auto_key, true);
        auto_key[0] = 't';
        device.addr_type = p.getUChar(auto_key, 1);
        auto_key[0] = 'c';
        device.channels = OxiCapabilities::unpack(p.getUShort(auto_key, 0));
        auto_key[0] = 'n';
        if (p.isKey(auto_key))
            strlcpy(device.name, p.getString(auto_key, "").c_str(), sizeof(device.name));
#if AB_STORAGE_HAS_SDCARD
        device.supports_recordings = O2Ring::supports_recordings(device.name);
        auto_key[0] = 'r';
        device.recordings = device.supports_recordings && p.getBool(auto_key, false);
#endif
        portENTER_CRITICAL(&known_mux);
        known_devices[known_count++] = device;
        portEXIT_CRITICAL(&known_mux);
#if AB_STORAGE_HAS_SDCARD
        OxiSources::set_known(device.addr, device.name);
#endif
    }
    p.end();
#if AB_STORAGE_HAS_SDCARD
    publish_recordings_policy();
#endif
    Log::logf(CAT_OXI, LOG_DEBUG, "Loaded %d known devices\n", known_count);
}

// Caller serializes NVS operations; callbacks only use the short snapshot lock.
static bool known_save() {
    oxi_known_device_t devices[MAX_KNOWN_DEVICES];
    int count = OxiBle::get_known_devices(devices, MAX_KNOWN_DEVICES);
    Preferences p;
    if (!p.begin("oxi_known", false)) return false;
    bool ok = true;
    for (int i = 0; i < count; i++) {
        char key[4];
        snprintf(key, sizeof(key), "a%d", i);
        ok = p.putString(key, devices[i].addr) > 0 && ok;
    }
    if (ok) ok = p.putUChar("count", count) > 0;
    p.end();
    status_revision.fetch_add(1);
    if (!ok) Log::logf(CAT_OXI, LOG_ERROR, "Cannot save known sensors\n");
    return ok;
}

static bool known_contains(const char *addr) {
    portENTER_CRITICAL(&known_mux);
    bool found = known_index(addr) >= 0;
    portEXIT_CRITICAL(&known_mux);
    return found;
}

static bool known_set_charging(const char *addr, bool charging) {
    // Unsaved manual connections have no previous charging state.
    bool changed = charging;
    portENTER_CRITICAL(&known_mux);
    int index = known_index(addr);
    if (index >= 0) {
        changed = known_devices[index].charging != charging;
        known_devices[index].charging = charging;
    }
    portEXIT_CRITICAL(&known_mux);
    return changed;
}

static bool known_add(const char *addr, uint8_t addr_type, bool legacy = false,
                      const char *name = nullptr, OxiCapabilities channels = OxiCapabilities()) {
    if (!known_store_mutex) return false;
    xSemaphoreTake(known_store_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&known_mux);
    bool exists = known_index(addr) >= 0;
    bool room = known_count < (legacy ? MAX_KNOWN_DEVICES : KNOWN_DEVICE_LIMIT);
    portEXIT_CRITICAL(&known_mux);
    char learned_name[sizeof(known_devices[0].name)] = {};
    if (name) strlcpy(learned_name, name, sizeof(learned_name));
    bool metadata_saved = true;
    bool name_saved = false;
    char type_key[15];
    Preferences type_prefs;
    if ((exists || room) && autoconnect_key(addr, type_key) && type_prefs.begin("oxi_known", false)) {
        type_key[0] = 't';
        if (type_prefs.getUChar(type_key, 0xFF) != addr_type)
            metadata_saved = type_prefs.putUChar(type_key, addr_type) > 0;
        if (channels) {
            type_key[0] = 'c';
            const auto prior = OxiCapabilities::unpack(type_prefs.getUShort(type_key, 0));
            // A missing PLX Features reply must not erase a previous PI result.
            channels.supported |= prior.supported & ~channels.known;
            channels.known |= prior.known;
            if (prior.packed() != channels.packed() && !type_prefs.putUShort(type_key, channels.packed()))
                metadata_saved = false;
        }
        // Empty passive advertisements must not erase a previously learned name.
        if (learned_name[0]) {
            type_key[0] = 'n';
            name_saved = type_prefs.isKey(type_key) &&
                         type_prefs.getString(type_key, "") == learned_name;
            if (!name_saved) name_saved = type_prefs.putString(type_key, learned_name) > 0;
            metadata_saved = metadata_saved && name_saved;
        }
        type_prefs.end();
    } else if (exists || room) {
        metadata_saved = false;
    }
    if (exists) {
        portENTER_CRITICAL(&known_mux);
        auto &device = known_devices[known_index(addr)];
        device.addr_type = addr_type;
        bool changed = channels && device.channels.packed() != channels.packed();
        if (changed) device.channels = channels;
        bool renamed = name_saved && strcmp(device.name, learned_name) != 0;
        if (renamed) strlcpy(device.name, learned_name, sizeof(device.name));
#if AB_STORAGE_HAS_SDCARD
        device.supports_recordings = O2Ring::supports_recordings(device.name);
#endif
        portEXIT_CRITICAL(&known_mux);
        if (renamed || changed) status_revision.fetch_add(1);
#if AB_STORAGE_HAS_SDCARD
        if (renamed) OxiSources::set_known(addr, learned_name);
#endif
    }
    if (exists || !room) {
        xSemaphoreGive(known_store_mutex);
        return exists && metadata_saved;
    }

    bool autoconnect = true;
    char key[15];
    Preferences p;
    if (autoconnect_key(addr, key) && open_optional_preferences(p, "oxi_known")) {
        autoconnect = p.getBool(key, true);
        p.end();
    }
    portENTER_CRITICAL(&known_mux);
    auto &device = known_devices[known_count++];
    strlcpy(device.addr, addr, sizeof(device.addr));
    device.channels = channels;
    if (name_saved) strlcpy(device.name, learned_name, sizeof(device.name));
#if AB_STORAGE_HAS_SDCARD
    device.supports_recordings = O2Ring::supports_recordings(device.name);
#endif
    device.autoconnect = autoconnect;
    device.addr_type = addr_type;
    portEXIT_CRITICAL(&known_mux);
    bool saved = known_save();
#if AB_STORAGE_HAS_SDCARD
    OxiSources::set_known(addr, name_saved ? learned_name : "");
#endif
    xSemaphoreGive(known_store_mutex);
    Log::logf(CAT_OXI, LOG_INFO, "Added known device: %s\n", addr);
    return saved && metadata_saved;
}

static bool known_remove(const char *addr) {
    xSemaphoreTake(known_store_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&known_mux);
    int index = known_index(addr);
#if AB_STORAGE_HAS_SDCARD
    const bool downloads = index >= 0 && known_devices[index].recordings;
#endif
    if (index >= 0) {
        for (int i = index; i + 1 < known_count; i++) known_devices[i] = known_devices[i + 1];
        known_devices[--known_count] = {};
    }
    portEXIT_CRITICAL(&known_mux);
    if (index >= 0) {
        known_save();
#if AB_STORAGE_HAS_SDCARD
        OxiSources::forget_known(addr);
        if (downloads) publish_recordings_policy();
#endif
        Preferences p;
        char key[15];
        if (autoconnect_key(addr, key) && p.begin("oxi_known", false)) {
            p.remove(key);
            key[0] = 't';
            p.remove(key);
            key[0] = 'c';
            if (p.isKey(key)) p.remove(key);
            key[0] = 'n';
            if (p.isKey(key)) p.remove(key);
            key[0] = 'r';
            if (p.isKey(key)) p.remove(key);
            p.end();
        }
        Log::logf(CAT_OXI, LOG_INFO, "Removed known device: %s\n", addr);
    }
    xSemaphoreGive(known_store_mutex);
    return index >= 0;
}

static void known_clear() {
    xSemaphoreTake(known_store_mutex, portMAX_DELAY);
    Preferences p;
    if (p.begin("oxi_known", false)) {
        p.clear();
        p.end();
    }
    portENTER_CRITICAL(&known_mux);
    known_count = 0;
    for (auto &device : known_devices) device = {};
    portEXIT_CRITICAL(&known_mux);
#if AB_STORAGE_HAS_SDCARD
    OxiSources::clear_known();
    publish_recordings_policy();
#endif
    xSemaphoreGive(known_store_mutex);
    status_revision.fetch_add(1);
    Log::logf(CAT_OXI, LOG_INFO, "Cleared all known devices\n");
}

static void update_observer(bool active) {
    portENTER_CRITICAL(&known_mux);
    uint32_t now = millis();
    if (active && !observing) {
        observing_since = now;
        for (int i = 0; i < known_count; i++) known_devices[i].advertisements = 0;
    }
    observing = active;
    if (!active) observed_pending = false;
    for (int i = 0; i < known_count; i++)
        known_devices[i].holdoff.update(now, observing, observing_since);
    portEXIT_CRITICAL(&known_mux);
}

static void hold_autoconnect(const char *addr, bool charging, bool until_absent) {
    uint32_t now = millis();
    portENTER_CRITICAL(&known_mux);
    int index = known_index(addr);
    if (index >= 0) known_devices[index].holdoff.start(now, charging, until_absent);
    portEXIT_CRITICAL(&known_mux);
    Log::logf(CAT_OXI, LOG_DEBUG, "Auto-connect holdoff addr=%s at=%lu duration=%lus clear=%s\n",
              addr, (unsigned long)now,
              (unsigned long)((charging ? OxiBlePolicy::CHARGING_HOLDOFF_MS :
                                       OxiBlePolicy::RECONNECT_HOLDOFF_MS) / 1000),
              until_absent ? "absent or deadline" : "deadline");
}


static bool has_oxyii_manufacturer(const NimBLEAdvertisedDevice *dev) {
    for (uint8_t i = 0; i < dev->getManufacturerDataCount(); i++) {
        std::string data = dev->getManufacturerData(i);
        if (data.size() < 2) continue;

        uint16_t company = (uint8_t)data[0] | ((uint16_t)(uint8_t)data[1] << 8);
        if (company == 0x036F || company == 0xF34E) return true;
    }
    return false;
}

static bool has_oximeter_name(const char *name) {
    if (Pc60fw::model(name)) return true;
    static const char *const prefixes[] = {
        "Nonin", "O2 ", "O2Ring", "O2M", "S8-AW", "T8520_", "CheckMe",
        "CheckO2", "SleepU", "SleepO2", "WearO2", "KidsO2", "BabyO2",
        "OxyLink", "WS20", "ACCARE",
    };
    for (const char *prefix : prefixes)
        if (strncasecmp(name, prefix, strlen(prefix)) == 0) return true;
    return false;
}

class OxiScanCB : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice *dev) override {
        std::string name = dev->getName();
        const auto &address = dev->getAddress();
        const uint8_t *bytes = address.getVal();
        char addr[18];
        snprintf(addr, sizeof(addr), "%02x:%02x:%02x:%02x:%02x:%02x",
                 bytes[5], bytes[4], bytes[3], bytes[2], bytes[1], bytes[0]);

        portENTER_CRITICAL(&known_mux);
        bool background = observing;
        int index = known_index(addr);
        if (background && index >= 0) {
            uint32_t now = millis();
            auto &device = known_devices[index];
            if (!device.advertisements++) device.first_advertisement_ms = now;
            device.holdoff.update(now, true, observing_since);
            device.holdoff.last_seen = now;
            if (device.autoconnect && !device.holdoff.active &&
                auto_retry.ready(now) && !observed_pending) {
                strlcpy(observed_device.addr, addr, sizeof(observed_device.addr));
                strlcpy(observed_device.name, name.c_str(), sizeof(observed_device.name));
                observed_device.addr_type = address.getType();
                observed_device.rssi = dev->getRSSI();
                observed_device.received_ms = now;
                observed_device.observing_ms = observing_since;
                observed_device.first_advertisement_ms = device.first_advertisement_ms;
                observed_device.advertisements = device.advertisements;
                observed_pending = true;
            }
        }
        portEXIT_CRITICAL(&known_mux);
        if (background) return;
        // Passive advertisements need not contain a name or service UUID.
        bool known = known_contains(addr);
        bool is_oxi = has_oxyii_manufacturer(dev) ||
                       known ||
                       OxiBle::advertises_sensor(dev) ||
                       has_oximeter_name(name.c_str());

        if (is_oxi && scan_mutex && xSemaphoreTake(scan_mutex, 0) == pdTRUE) {
            bool duplicate = false;
            for (int i = 0; i < scan_result_count; i++)
                if (strcasecmp(scan_results[i].addr, addr) == 0) duplicate = true;
            if (!duplicate && scan_result_count < MAX_SCAN_RESULTS) {
                snprintf(scan_results[scan_result_count].addr,
                         sizeof(scan_results[scan_result_count].addr), "%s", addr);
                scan_results[scan_result_count].name = name.c_str();
                scan_results[scan_result_count].rssi = dev->getRSSI();
                scan_results[scan_result_count].addr_type = address.getType();
                scan_result_count++;
            }
            xSemaphoreGive(scan_mutex);
        }
    }

    void onScanEnd(const NimBLEScanResults &results, int reason) override {
        scan_end_reason = reason;
        scan_complete = true;
    }
};

static OxiScanCB scanCB;

struct BleLink final : NimBLEClientCallbacks {
    NimBLEClient *client = nullptr;
    OxiBle::Subscription subscription;
    char address[18]{}, name[32]{};
    std::atomic<int> closed{-1};

    bool init() {
        client = NimBLEDevice::createClient();
        if (!client) return false;
        client->setClientCallbacks(this, false);
        client->setConnectionParams(12, 12, 0, 400);
        return true;
    }

    void reset() {
        subscription.reset();
        if (address[0]) {
            OxiArbiter::release_source(OXI_SRC_BLE);
            address[0] = 0;
        }
    }

    void drop() {
        reset();
        if (client->isConnected()) client->disconnect();
    }

    bool disconnected() {
        const auto reason = closed.exchange(-1);
        if (reason < 0) return false;
        Log::logf(CAT_OXI, address[0] && !subscription.probing() ? LOG_INFO : LOG_DEBUG,
                  "BLE disconnected addr=%s reason=0x%X\n",
                  client->getPeerAddress().toString().c_str(), reason);
        reset();
        return true;
    }

    void poll() {
        if (!address[0] || !client->isConnected()) return;
        bool download = false;
#if AB_STORAGE_HAS_SDCARD
        portENTER_CRITICAL(&known_mux);
        int index = known_index(address);
        download = index >= 0 && known_devices[index].recordings;
        portEXIT_CRITICAL(&known_mux);
#endif
        const bool probe = subscription.probing();
        if (!subscription.poll(download)) {
            drop();
        } else if (probe && !subscription.probing()) {
            const bool resumed = known_set_charging(address, false);
            Log::logf(CAT_OXI, LOG_INFO, "Sensor subscribed addr=%s name=\"%s\"%s\n",
                      address, name, resumed ? "; charging ended" : "");
        }
    }

    void onDisconnect(NimBLEClient *, int reason) override { closed.store(reason); }
    void onConnectFail(NimBLEClient *, int reason) override { closed.store(reason); }

    bool onConnParamsUpdateRequest(NimBLEClient *client, const ble_gap_upd_params *params) override {
        return true;
    }

    void onPassKeyEntry(NimBLEConnInfo &connInfo) override {
        // "Just Works"
        NimBLEDevice::injectPassKey(connInfo, 0);
    }

    void onConfirmPasskey(NimBLEConnInfo &connInfo, uint32_t pin) override {
        NimBLEDevice::injectConfirmPasskey(connInfo, true);
    }

    void onAuthenticationComplete(NimBLEConnInfo &connInfo) override {
        status_revision.fetch_add(1);
    }
};

static BleLink link_slot;

static bool do_remove_known(const char *addr);
static void do_clear_all_known();

static bool init_stack() {
    if (!NimBLEDevice::init(Config::get().hostname.c_str())) return false;
    NimBLEDevice::setSecurityAuth(true, false, false);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    return true;
}

// Only the BLE task changes the stack lifecycle. A timed-out caller may request
// Resume while deinit is still running; never overwrite that cancellation.
static bool handle_memory_pause() {
    static bool released = false;
    MemoryPause phase = memory_pause.load();
    if (phase == MemoryPause::Requested &&
        memory_pause.compare_exchange_strong(phase, MemoryPause::Releasing)) {
        bool idle = !link_slot.client->isConnected() && !OxiArbiter::is_feeding();
        if (idle) {
            if (Log::get_cat_level(CAT_OXI) >= LOG_DEBUG)
                Log::logf(CAT_OXI, LOG_DEBUG,
                      "Before OTA pause: internal=%u largest=%u\n",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
            NimBLEDevice::getScan()->stop();
            update_observer(false);
            xSemaphoreTake(lifecycle_mutex, portMAX_DELAY);
            released = NimBLEDevice::deinit(false);
            xSemaphoreGive(lifecycle_mutex);
            scan_complete = false;
            if (state != OXI_DISABLED) set_state(OXI_DISCONNECTED);
            if (!released || Log::get_cat_level(CAT_OXI) >= LOG_DEBUG)
                Log::logf(CAT_OXI, released ? LOG_DEBUG : LOG_ERROR,
                      "OTA memory release: %s internal=%u largest=%u\n",
                      released ? "done" : "failed",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        phase = MemoryPause::Releasing;
        memory_pause.compare_exchange_strong(
            phase, released ? MemoryPause::Released : MemoryPause::Rejected);
    }

    if (memory_pause.load() == MemoryPause::Resume) {
        bool restored = true;
        if (released) {
            xSemaphoreTake(lifecycle_mutex, portMAX_DELAY);
            restored = init_stack();
            xSemaphoreGive(lifecycle_mutex);
            if (restored) released = false;
            if (!restored || Log::get_cat_level(CAT_OXI) >= LOG_DEBUG)
                Log::logf(CAT_OXI, restored ? LOG_DEBUG : LOG_ERROR,
                      "OTA memory restore: %s internal=%u largest=%u\n",
                      restored ? "done" : "failed",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        memory_pause.store(restored ? MemoryPause::Ready : MemoryPause::Failed);
    }
    return memory_pause.load() != MemoryPause::Ready;
}

void OxiBle::task(void *param) {
    scan_mutex = xSemaphoreCreateMutex();
    known_load();
    xSemaphoreTake(lifecycle_mutex, portMAX_DELAY);
    init_stack();

    // Import legacy bonded-only sensors without removing any NimBLE bond.
    for (int i = 0; i < NimBLEDevice::getNumBonds(); i++) {
        auto address = NimBLEDevice::getBondedAddress(i);
        known_add(address.toString().c_str(), address.getType(), true);
    }
    known_ready = true;

    const bool ready = link_slot.init();
    xSemaphoreGive(lifecycle_mutex);
    if (!ready) {
        Log::logf(CAT_OXI, LOG_ERROR, "BLE client unavailable\n");
        vTaskDelete(nullptr);
        return;
    }
    auto *pClient = link_slot.client;

    auto &cfg = Config::get();
    if (cfg.oxi_enabled) {
        set_state(OXI_DISCONNECTED);
    }

    bool enabled = cfg.oxi_enabled;
    bool config_enabled = enabled;
    uint32_t scan_retry_at = 0;
    bool manual_scan = false;
    char failed_addr[18] = {};
    const char *last_failure = nullptr;
    int last_connect_error = 0;

    while (true) {
#if AB_STORAGE_HAS_SDCARD
        O2Ring::start_archive();
#endif
        if (handle_memory_pause()) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (config_enabled != cfg.oxi_enabled) {
            config_enabled = cfg.oxi_enabled;
            if (config_enabled) enable_requested.store(true);
            else disable_requested = true;
        }
        if (enable_requested.exchange(false)) {
            enabled = true;
            if (state == OXI_DISABLED) set_state(OXI_DISCONNECTED);
        }

        if (stop_scan_requested.exchange(false)) {
            manual_scan = true;
            active_scan_requested = false;
            scan_requested = false;
            update_observer(false);
            NimBLEDevice::getScan()->stop();
        }

        if (disable_requested) {
            disable_requested = false;
            enabled = false;
            disconnect_requested = false;
            request_connect(CONN_NONE, nullptr);
            Log::logf(CAT_OXI, LOG_DEBUG, "Disable requested\n");
            update_observer(false);
            NimBLEDevice::getScan()->stop();
            active_scan_requested = false;
            scan_requested = false;
            link_slot.drop();
            set_state(OXI_DISABLED);
        }

        if (link_slot.disconnected() && (state == OXI_STREAMING || state == OXI_BONDING))
            set_state(OXI_DISCONNECTED);
        bool charging = false;
        auto data_problem = link_slot.subscription.check(millis(), charging);
        if (disconnect_requested || charging || data_problem != OxiBlePolicy::Disconnect::None) {
            disconnect_requested = false;
            request_connect(CONN_NONE, nullptr);
            const auto addr = pClient->getPeerAddress().toString();
            if (charging) {
                bool changed = known_set_charging(addr.c_str(), true);
                Log::logf(CAT_OXI, changed ? LOG_INFO : LOG_DEBUG,
                          "Sensor charging addr=%s; retry in %lus\n", addr.c_str(),
                          (unsigned long)(OxiBlePolicy::CHARGING_HOLDOFF_MS / 1000));
                // The expected disconnect of a charging probe is not a link failure.
                set_state(OXI_DISCONNECTED);
            } else {
                const char *reason = data_problem == OxiBlePolicy::Disconnect::Silent ? "no samples for 10s" :
                    data_problem == OxiBlePolicy::Disconnect::Invalid ? "invalid samples for 30s" : "requested";
                Log::logf(CAT_OXI, data_problem == OxiBlePolicy::Disconnect::Silent ? LOG_WARN : LOG_INFO,
                          "Sensor disconnect: %s\n", reason);
            }
            if (charging || pClient->isConnected()) {
                // Sparse passive observation cannot prove an idle sensor powered off.
                bool until_absent = !charging && data_problem == OxiBlePolicy::Disconnect::None;
                hold_autoconnect(addr.c_str(), charging, until_absent);
            }
            update_observer(false);
            NimBLEDevice::getScan()->stop();
            link_slot.drop();
            set_state(OXI_DISCONNECTED);
        }

        if (suspend_enter_requested) {
            suspend_enter_requested = false;
            Log::logf(CAT_OXI, LOG_DEBUG, "Suspend: stopping scan and dropping connection\n");
            NimBLEDevice::getScan()->stop();
            update_observer(false);
            link_slot.drop();
            scan_requested = false;
            request_connect(CONN_NONE, nullptr);
            if (state != OXI_DISABLED) set_state(OXI_DISCONNECTED);
        }

        if (del_one_requested) {
            del_one_requested = false;
            char addr[18];
            strncpy(addr, del_one_addr, sizeof(addr));
            Log::logf(CAT_OXI, LOG_DEBUG, "Remove-known requested: %s\n", addr);
            NimBLEDevice::getScan()->stop();
            update_observer(false);
            link_slot.drop();
            vTaskDelay(pdMS_TO_TICKS(200));
            bool ok = do_remove_known(addr);
            status_revision.fetch_add(1);
            Log::logf(CAT_OXI, LOG_DEBUG, "Remove-known %s: %s\n",
                      addr, ok ? "done" : "not found");
        }

        if (del_all_requested) {
            del_all_requested = false;
            Log::logf(CAT_OXI, LOG_DEBUG, "Clear-all-known requested\n");
            NimBLEDevice::getScan()->stop();
            update_observer(false);
            link_slot.drop();
            vTaskDelay(pdMS_TO_TICKS(200));
            do_clear_all_known();
        }

        if (scan_complete) {
            scan_complete = false;
            if (state == OXI_SCANNING) {
                status_revision.fetch_add(1);
                Log::logf(CAT_OXI, manual_scan ? LOG_INFO : LOG_DEBUG,
                          "%s scan ended candidates=%d reason=%d\n",
                          manual_scan ? "Manual" : "Background",
                          scan_result_count, scan_end_reason);
                set_state(enabled ? OXI_DISCONNECTED : OXI_DISABLED);
            } else if (state == OXI_OBSERVING) {
                update_observer(false);
                set_state(enabled ? OXI_DISCONNECTED : OXI_DISABLED);
            }
        }

        if (scan_requested && !ble_suspended) {
            scan_requested = false;
            NimBLEScan *pScan = NimBLEDevice::getScan();
            update_observer(false);
            if (pScan->isScanning()) {
                if (active_scan_requested) {
                    pScan->stop();
                    scan_requested = true;
                } else {
                    Log::logf(CAT_OXI, LOG_DEBUG, "scan_requested ignored, scan already in progress\n");
                }
            } else {
                link_slot.drop();
                if (scan_mutex) xSemaphoreTake(scan_mutex, portMAX_DELAY);
                for (auto &result : scan_results) {
                    result.~oxi_scan_result_t();
                    new (&result) oxi_scan_result_t{};
                }
                scan_result_count = 0;
                if (scan_mutex) xSemaphoreGive(scan_mutex);
                scan_complete = false;
                pScan->clearResults();   // defeat NimBLE dedup across scans
                set_state(OXI_SCANNING);
                Log::logf(CAT_OXI, LOG_DEBUG, "Starting scan (%dms)\n", SCAN_DURATION_MS);
                pScan->setScanCallbacks(&scanCB);
                pScan->setDuplicateFilter(true);
                pScan->setMaxResults(0);  // callbacks own the bounded oximeter list
                bool active = active_scan_requested;
                active_scan_requested = false;
                manual_scan = active;
                // Manual discovery is separate from passive observation.
                pScan->setActiveScan(active);
                pScan->setInterval(active ? 100 : 1000);
                pScan->setWindow(active ? 99 : 20);
                if (!pScan->start(SCAN_DURATION_MS)) {
                    set_state(enabled ? OXI_DISCONNECTED : OXI_DISABLED);
                }
            }
        }

        bool auto_allowed = enabled && !ble_suspended &&
                            OxiArbiter::allow_ble_autoconnect();
        ObservedDevice automatic;
        bool have_automatic = false;
        portENTER_CRITICAL(&known_mux);
        if (observed_pending && auto_allowed && observing) {
            int index = known_index(observed_device.addr);
            if (index >= 0 && known_devices[index].autoconnect &&
                !known_devices[index].holdoff.active && auto_retry.ready(millis())) {
                automatic = observed_device;
                have_automatic = true;
            }
        }
        observed_pending = false;
        portEXIT_CRITICAL(&known_mux);
        if (have_automatic) {
            Log::logf(CAT_OXI, LOG_DEBUG,
                      "Auto-connect advertisement addr=%s at=%lu observing=%lu first=%lu count=%lu rssi=%d handoff=%lums\n",
                      automatic.addr, (unsigned long)automatic.received_ms,
                      (unsigned long)automatic.observing_ms,
                      (unsigned long)automatic.first_advertisement_ms,
                      (unsigned long)automatic.advertisements, automatic.rssi,
                      (unsigned long)(millis() - automatic.received_ms));
            request_connect(CONN_AUTO, automatic.addr);
        }

        ConnectRequest connection;
        if (!ble_suspended && take_connect_request(connection)) {
            uint32_t sequence_started_ms = millis();
            connect_mode_t mode = connection.mode;
            update_observer(false);
            NimBLEDevice::getScan()->stop();
            // Wait for scan to actually stop before connecting
            for (int i = 0; i < 20 && NimBLEDevice::getScan()->isScanning(); i++)
                vTaskDelay(pdMS_TO_TICKS(50));
            scan_complete = false;  // discard any pending scan-complete trigger

            String addr = connection.addr;
            if (addr.length() == 0 && scan_result_count > 0)
                addr = scan_results[0].addr;

            int max_attempts = (mode == CONN_USER) ? USER_CONNECT_RETRIES : 1;

            if (addr.length() > 0) {
                set_state(OXI_CONNECTING);

                uint8_t atype = 1;
                String dev_name = "";
                // Empty advertisements fall back to the name learned earlier.
                char saved_name[sizeof(known_devices[0].name)] = {};
                portENTER_CRITICAL(&known_mux);
                int known = known_index(addr.c_str());
                if (known >= 0) {
                    atype = known_devices[known].addr_type;
                    strlcpy(saved_name, known_devices[known].name, sizeof(saved_name));
                }
                portEXIT_CRITICAL(&known_mux);
                for (int i = 0; i < scan_result_count; i++) {
                    if (strcasecmp(scan_results[i].addr, addr.c_str()) == 0) {
                        atype = scan_results[i].addr_type;
                        dev_name = scan_results[i].name;
                        break;
                    }
                }
                if (mode == CONN_AUTO && have_automatic) {
                    atype = automatic.addr_type;
                    dev_name = automatic.name;
                }

                NimBLEAddress bleAddr(std::string(addr.c_str()), atype);
                // Bonded Nonin may omit its name from passive advertisements.
                const bool device_needs_encryption = strncasecmp(dev_name.c_str(), "Nonin", 5) == 0 ||
                                          NimBLEDevice::isBonded(bleAddr);
                bool connected = false;
                const char *failure = "connect";
                int connect_error = 0;

                for (int attempt = 1; attempt <= max_attempts; attempt++) {
                    if (disconnect_requested || disable_requested) break;

                    if (attempt > 1) {
                        Log::logf(CAT_OXI, LOG_DEBUG, "Retry %d/%d after %dms\n",
                                  attempt, max_attempts, USER_RETRY_DELAY_MS);
                        vTaskDelay(pdMS_TO_TICKS(USER_RETRY_DELAY_MS));
                    }

                    // cancel any pending connection and clean up stale state
                    if (pClient->isConnected()) {
                        Log::logf(CAT_OXI, LOG_DEBUG, "Disconnecting stale connection\n");
                        pClient->disconnect();
                        vTaskDelay(pdMS_TO_TICKS(1000));
                    }
                    pClient->cancelConnect();
                    vTaskDelay(pdMS_TO_TICKS(500));
                    if (disconnect_requested || disable_requested || ble_suspended) break;

                    failure = "connect";
                    connect_error = 0;
                    // connect
                    set_state(OXI_CONNECTING);
                    Log::logf(CAT_OXI, LOG_DEBUG, "Connecting to %s (type=%d, %s, attempt %d/%d)...\n",
                              addr.c_str(), atype, mode == CONN_USER ? "user" : "auto",
                              attempt, max_attempts);

                    uint32_t connect_started_ms = millis();
                    link_slot.reset();
                    link_slot.closed = -1;
                    bool ok = pClient->connect(bleAddr);
                    Log::logf(CAT_OXI, LOG_DEBUG,
                              "BLE connect addr=%s at=%lu elapsed=%lums ok=%d\n",
                              addr.c_str(), (unsigned long)connect_started_ms,
                              (unsigned long)(millis() - connect_started_ms), ok);

                    if (!ok) {
                        int err = pClient->getLastError();
                        connect_error = err;
                        Log::logf(CAT_OXI, LOG_DEBUG, "connect() failed (err=%d)\n", err);

                        // EALREADY: previous connect still in flight
                        if (err == 2) {
                            Log::logf(CAT_OXI, LOG_DEBUG, "Waiting for pending connect...\n");
                            for (int i = 0; i < 50 && !pClient->isConnected(); i++)
                                vTaskDelay(pdMS_TO_TICKS(200));
                            ok = pClient->isConnected();
                            Log::logf(CAT_OXI, LOG_DEBUG, "Pending connect %s\n", ok ? "succeeded" : "failed");
                            if (ok) vTaskDelay(pdMS_TO_TICKS(500));
                        }

                        // EDONE: stale bond - delete and retry within this attempt
                        if (!ok && err == 13) {
                            Log::logf(CAT_OXI, LOG_INFO, "Removing stale bond and retrying\n");
                            NimBLEDevice::deleteBond(bleAddr);
                            vTaskDelay(pdMS_TO_TICKS(500));
                            ok = pClient->connect(bleAddr);
                            if (!ok) {
                                connect_error = pClient->getLastError();
                                Log::logf(CAT_OXI, LOG_DEBUG, "Post-bond-delete retry failed (err=%d)\n",
                                          connect_error);
                            }
                        }
                    }

                    if (!ok) continue;

                    // encrypt for devices that require it 
                    if (device_needs_encryption) {
                        failure = "encryption";
                        set_state(OXI_BONDING);
                        Log::logf(CAT_OXI, LOG_DEBUG, "Initiating encryption\n");

                        bool secured = pClient->secureConnection(false);
                        connect_error = secured ? 0 : pClient->getLastError();
                        Log::logf(CAT_OXI, LOG_DEBUG, "Encryption: secure=%d connected=%d err=%d\n",
                                  secured, pClient->isConnected(), pClient->getLastError());

                        if (!pClient->isConnected()) {
                            Log::logf(CAT_OXI, LOG_DEBUG, "Lost connection during encryption\n");
                            continue;
                        }

                        if (!secured) {
                            Log::logf(CAT_OXI, LOG_DEBUG, "Encryption failed, disconnecting to retry\n");
                            pClient->disconnect();
                            vTaskDelay(pdMS_TO_TICKS(500));
                            continue;
                        }
                    } else {
                        Log::logf(CAT_OXI, LOG_DEBUG, "Skipping encryption (not required)\n");
                    }

                    failure = "subscription";
                    connect_error = 0;
                    const char *name = dev_name.length() ? dev_name.c_str() : saved_name;
                    const auto channels = link_slot.subscription.subscribe(pClient, name);
                    if (!channels) {
                        Log::logf(CAT_OXI, LOG_DEBUG, "No suitable services, disconnecting\n");
                        pClient->disconnect();
                        continue;
                    }

                    // Final check - onDisconnect may have fired during subscribe
                    if (!pClient->isConnected()) {
                        Log::logf(CAT_OXI, LOG_DEBUG, "Connection lost after subscribe\n");
                        continue;
                    }

                    strlcpy(link_slot.address, addr.c_str(), sizeof(link_slot.address));
                    strlcpy(link_slot.name, name, sizeof(link_slot.name));
                    OxiArbiter::set_source(OXI_SRC_BLE, link_slot.address, link_slot.name, channels);
                    set_state(OXI_STREAMING);
                    Log::logf(CAT_OXI, LOG_DEBUG,
                              "BLE setup addr=%s at=%lu elapsed=%lums\n",
                              addr.c_str(), (unsigned long)millis(),
                              (unsigned long)(millis() - sequence_started_ms));
                    const bool probe = link_slot.subscription.probing();
                    Log::logf(CAT_OXI, probe ? LOG_DEBUG : LOG_INFO,
                              "%s addr=%s name=\"%s\"\n",
                              probe ? "Sensor probe subscribed" : "Sensor subscribed",
                              addr.c_str(), name);

                    if ((mode == CONN_USER || known_contains(addr.c_str())) &&
                        !known_add(addr.c_str(), atype, false, dev_name.c_str(), channels)) {
                        Log::logf(CAT_OXI, LOG_WARN, "Sensor connected but not saved: known list full or NVS write failed\n");
                    }
                    failed_addr[0] = 0;
                    last_failure = nullptr;
                    connected = true;
                    break;
                }

                if (!connected) {
                    bool cancelled = disconnect_requested || disable_requested || ble_suspended;
                    bool repeated = strcmp(failed_addr, addr.c_str()) == 0 &&
                                    last_failure && strcmp(last_failure, failure) == 0 &&
                                    last_connect_error == connect_error;
                    Log::logf(CAT_OXI, cancelled ? LOG_DEBUG :
                              mode == CONN_USER ? LOG_ERROR : repeated ? LOG_DEBUG : LOG_WARN,
                              "Sensor connect %s addr=%s stage=%s error=%d\n",
                              cancelled ? "cancelled" : "failed", addr.c_str(), failure, connect_error);
                    if (!cancelled) {
                        strlcpy(failed_addr, addr.c_str(), sizeof(failed_addr));
                        last_failure = failure;
                        last_connect_error = connect_error;
                    }
                    link_slot.drop();
                    set_state(OXI_DISCONNECTED);
                }
                if (mode == CONN_AUTO && !disconnect_requested && !disable_requested && !ble_suspended) {
                    portENTER_CRITICAL(&known_mux);
                    auto_retry.result(connected, millis());
                    uint32_t wait_ms = connected ? 0 : auto_retry.deadline - millis();
                    portEXIT_CRITICAL(&known_mux);
                    if (!connected) Log::logf(CAT_OXI, LOG_DEBUG, "Auto-connect retry in %lums\n", (unsigned long)wait_ms);
                }
            }
        }

        NimBLEScan *scanner = NimBLEDevice::getScan();
        bool has_auto = false;
        portENTER_CRITICAL(&known_mux);
        for (int i = 0; i < known_count; i++) has_auto |= known_devices[i].autoconnect;
        portEXIT_CRITICAL(&known_mux);
        auto_allowed = enabled && !ble_suspended && has_auto &&
                       OxiArbiter::allow_ble_autoconnect();
        if (state == OXI_OBSERVING && !auto_allowed) {
            update_observer(false);
            scanner->stop();
            set_state(enabled ? OXI_DISCONNECTED : OXI_DISABLED);
        }
        if (state == OXI_DISCONNECTED && auto_allowed && !scan_requested &&
            (!scan_retry_at || static_cast<int32_t>(millis() - scan_retry_at) >= 0) &&
            !scanner->isScanning()) {
            scan_complete = false;
            scanner->clearResults();
            scanner->setScanCallbacks(&scanCB, true);
            scanner->setDuplicateFilter(false);
            scanner->setMaxResults(0);
            scanner->setActiveScan(false);
            scanner->setInterval(OBSERVE_INTERVAL_MS);
            scanner->setWindow(OBSERVE_WINDOW_MS);
            update_observer(true);
            if (scanner->start(0)) {
                scan_retry_at = 0;
                set_state(OXI_OBSERVING);
                Log::logf(CAT_OXI, LOG_DEBUG,
                          "Known sensor observation started at=%lu interval=%ums window=%ums\n",
                          (unsigned long)observing_since, OBSERVE_INTERVAL_MS,
                          OBSERVE_WINDOW_MS);
            } else {
                update_observer(false);
                scan_retry_at = millis() + 1000;
            }
        }
        update_observer(state == OXI_OBSERVING && scanner->isScanning());

        if (state == OXI_STREAMING) link_slot.poll();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}


void OxiBle::init() {
    lifecycle_mutex = xSemaphoreCreateMutex();
    known_store_mutex = xSemaphoreCreateMutex();
    if (!lifecycle_mutex || !known_store_mutex) return;
    xTaskCreatePinnedToCore(OxiBle::task, "ble_oxi", OXI_TASK_STACK,
                            nullptr, OXI_TASK_PRIO, &oxi_task_handle, 0);
}

void OxiBle::start_scan()  { active_scan_requested = true; scan_requested = true; }
void OxiBle::stop_scan()   { stop_scan_requested.store(true); }

void OxiBle::connect(const char *addr) {
    request_connect(CONN_USER, addr);
}

void OxiBle::disconnect()  { disconnect_requested = true; }
void OxiBle::disable()     { disable_requested = true; }
void OxiBle::enable() {
    enable_requested.store(true);
}
void OxiBle::suspend() {
    if (!ble_suspended) {
        ble_suspended = true;
        suspend_enter_requested = true;
    }
}
void OxiBle::resume() {
    if (ble_suspended) {
        ble_suspended = false;
        Log::logf(CAT_OXI, LOG_DEBUG, "Resumed\n");
        // Task's auto-reconnect will pick up from OXI_DISCONNECTED.
    }
}

bool OxiBle::release_memory(uint32_t timeout_ms) {
    if (!oxi_task_handle) return false;
    MemoryPause expected = MemoryPause::Ready;
    if (!memory_pause.compare_exchange_strong(expected, MemoryPause::Requested)) return false;

    uint32_t started = millis();
    do {
        MemoryPause phase = memory_pause.load();
        if (phase == MemoryPause::Released) return true;
        if (phase == MemoryPause::Rejected) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (millis() - started < timeout_ms);

    memory_pause.store(MemoryPause::Resume);
    return false;
}

bool OxiBle::restore_memory(uint32_t timeout_ms) {
    memory_pause.store(MemoryPause::Resume);
    uint32_t started = millis();
    do {
        MemoryPause phase = memory_pause.load();
        if (phase == MemoryPause::Ready) return true;
        if (phase == MemoryPause::Failed) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (millis() - started < timeout_ms);
    return false;
}

oxi_state_t OxiBle::get_state()            { return state; }
uint32_t OxiBle::revision()               { return status_revision.load(); }

int OxiBle::get_scan_results(oxi_scan_result_t *out, int max) {
    if (!out || max <= 0) return 0;
    int n = 0;
    if (scan_mutex) xSemaphoreTake(scan_mutex, portMAX_DELAY);
    n = (scan_result_count < max) ? scan_result_count : max;
    for (int i = 0; i < n; i++) out[i] = scan_results[i];  // String deep-copy
    if (scan_mutex) xSemaphoreGive(scan_mutex);
    return n;
}

int OxiBle::get_known_devices(oxi_known_device_t *out, int max) {
    if (!out || max <= 0) return 0;
    portENTER_CRITICAL(&known_mux);
    int n = known_count < max ? known_count : max;
    for (int i = 0; i < n; i++) out[i] = known_devices[i];
    portEXIT_CRITICAL(&known_mux);
    return n;
}

#if AB_STORAGE_HAS_SDCARD
bool OxiBle::recordings_enabled(const char *id) {
    bool enabled = false;
    portENTER_CRITICAL(&known_mux);
    for (int i = 0; i < known_count; ++i) {
        char peer[17];
        if (known_devices[i].recordings && OximetryCsv::ble_source(known_devices[i].addr, peer) &&
            !strcmp(peer, id)) { enabled = true; break; }
    }
    portEXIT_CRITICAL(&known_mux);
    return enabled;
}

uint32_t OxiBle::recordings_revision() { return recordings_policy_revision.load(); }
#endif

static bool set_known_option(const char *addr, bool enabled, bool recordings) {
    char key[15];
    if (!autoconnect_key(addr, key) || !known_store_mutex || !known_ready) return false;
    xSemaphoreTake(known_store_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&known_mux);
    int index = known_index(addr);
    if (recordings && index >= 0 && !known_devices[index].supports_recordings) index = -1;
    if (recordings) key[0] = 'r';
    auto field = recordings ? &oxi_known_device_t::recordings : &oxi_known_device_t::autoconnect;
    bool unchanged = index >= 0 && known_devices[index].*field == enabled;
    portEXIT_CRITICAL(&known_mux);
    bool ok = unchanged;
    if (index >= 0 && !unchanged) {
        Preferences p;
        if (p.begin("oxi_known", false)) {
            ok = p.putBool(key, enabled) > 0;
            p.end();
        }
        if (ok) {
            portENTER_CRITICAL(&known_mux);
            known_devices[index].*field = enabled;
            if (!enabled && !recordings) known_devices[index].holdoff = {};
            portEXIT_CRITICAL(&known_mux);
#if AB_STORAGE_HAS_SDCARD
            if (recordings) publish_recordings_policy();
#endif
            status_revision.fetch_add(1);
        }
    }
    xSemaphoreGive(known_store_mutex);
    return ok;
}

bool OxiBle::set_autoconnect(const char *addr, bool enabled) {
    return set_known_option(addr, enabled, false);
}

bool OxiBle::set_recordings(const char *addr, bool enabled) {
    return set_known_option(addr, enabled, true);
}

// Internal: must run on the BLE task (touches NimBLE + NVS).
static bool do_remove_known(const char *addr) {
    bool removed = false;
    int nb = NimBLEDevice::getNumBonds();
    for (int i = 0; i < nb; i++) {
        NimBLEAddress ba = NimBLEDevice::getBondedAddress(i);
        if (strcasecmp(ba.toString().c_str(), addr) == 0) {
            int rc = ble_gap_unpair(ba.getBase());
            if (rc == 0) removed = true;
            Log::logf(CAT_OXI, LOG_DEBUG, "Unpair %s rc=%d\n", addr, rc);
            break;
        }
    }
    if (known_remove(addr)) removed = true;
    return removed;
}

static void do_clear_all_known() {
    NimBLEDevice::deleteAllBonds();
    known_clear();
}

void OxiBle::request_remove_known(const char *addr) {
    if (!addr) return;
    strncpy(del_one_addr, addr, sizeof(del_one_addr) - 1);
    del_one_addr[sizeof(del_one_addr) - 1] = '\0';
    del_one_requested = true;
}

void OxiBle::request_clear_all_known() {
    del_all_requested = true;
}

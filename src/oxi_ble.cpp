#include "oxi_ble.h"
#include "oxi_ble_policy.h"
#include "oxi_ble_sensor.h"
#include "oxi_pc60fw.h"
#include "oxi_arbiter.h"
#include "debug_log.h"
#include "app_config.h"
#include "airsense_state.h"

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <new>
#include <strings.h>
#include "nvs_optional.h"
#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "crc.h"
#include "o2ring_archive.h"
#include "o2ring_import.h"
#include "oxi_sources.h"
#include "task_coordination.h"
#endif

#define OXI_TASK_STACK      4096
#define OXI_TASK_PRIO       4
#define SCAN_DURATION_MS    10000
static_assert(OxiId::BleLinks == NIMBLE_MAX_CONNECTIONS);

// The 20 ms / 1 s observer missed an advertising O2Ring for tens of seconds.
static constexpr uint16_t OBSERVE_INTERVAL_MS = 100;
static constexpr uint16_t OBSERVE_WINDOW_MS = 50;

static TaskHandle_t oxi_task_handle = nullptr;
static std::atomic<oxi_state_t> state{OXI_DISABLED};
static std::atomic<uint32_t> status_revision{0};
#if AB_STORAGE_HAS_SDCARD
static std::atomic<uint32_t> recordings_policy_revision{0};
#endif
static inline void set_state(oxi_state_t s) {
    if (state == s) return;
    state = s;
}
static std::atomic<bool> scan_requested{false}, stop_scan_requested{false};
static std::atomic<bool> disable_requested{false}, enable_requested{false};
static std::atomic<bool> ble_suspended{false}, suspend_enter_requested{false};

typedef enum { CONN_NONE, CONN_AUTO, CONN_USER } connect_mode_t;
struct ConnectRequest {
    connect_mode_t mode = CONN_NONE;
    char addr[18]{};
    bool drop = false;
};

// A reservation lasts through GAP, discovery, retry and the final close.
// A late disconnect cannot be applied to a different peer in the same slot.
static ConnectRequest connections[OxiId::BleLinks];
static portMUX_TYPE connect_mux = portMUX_INITIALIZER_UNLOCKED;
static bool removing = false;
static char remove_addr[18]{};

static bool request_connect(connect_mode_t mode, const char *addr) {
    OxiId::Id id;
    if (!addr || !OxiId::ble_source(addr, id)) return false;
    ConnectRequest *free = nullptr;
    portENTER_CRITICAL(&connect_mux);
    for (auto &request : connections) {
        if (request.mode == CONN_NONE) {
            if (!free) free = &request;
        } else if (!strcasecmp(request.addr, addr)) {
            free = nullptr;
            break;
        }
    }
    if (removing || ble_suspended || disable_requested) free = nullptr;
    if (free) {
        free->mode = mode;
        memcpy(free->addr, addr, sizeof(free->addr));
    }
    portEXIT_CRITICAL(&connect_mux);
    return free != nullptr;
}

static bool request_disconnect(const char *addr) {
    ConnectRequest *target = nullptr;
    portENTER_CRITICAL(&connect_mux);
    for (auto &request : connections) {
        if (request.mode == CONN_NONE || (addr && *addr && strcasecmp(request.addr, addr))) continue;
        if (target) {
            target = nullptr;
            break;
        }
        target = &request;
    }
    if (target) target->drop = true;
    portEXIT_CRITICAL(&connect_mux);
    return target != nullptr;
}

static bool request_remove(const char *addr) {
    OxiId::Id id;
    if (addr && !OxiId::ble_source(addr, id)) return false;
    portENTER_CRITICAL(&connect_mux);
    const bool accepted = !removing;
    if (accepted) {
        removing = true;
        if (addr) memcpy(remove_addr, addr, sizeof(remove_addr));
        else remove_addr[0] = 0;
        for (auto &request : connections)
            if (request.mode != CONN_NONE && (!addr || !strcasecmp(request.addr, addr))) request.drop = true;
    }
    portEXIT_CRITICAL(&connect_mux);
    return accepted;
}

static ConnectRequest connection_request(size_t index) {
    portENTER_CRITICAL(&connect_mux);
    const auto request = connections[index];
    portEXIT_CRITICAL(&connect_mux);
    return request;
}

static void release_connection(size_t index) {
    portENTER_CRITICAL(&connect_mux);
    connections[index] = {};
    portEXIT_CRITICAL(&connect_mux);
}

enum class MemoryPause { Ready, Requested, Releasing, Released, Rejected, Resume, Failed };
static std::atomic<MemoryPause> memory_pause{MemoryPause::Ready};
static SemaphoreHandle_t lifecycle_mutex = nullptr;

#define USER_CONNECT_RETRIES  3
#define USER_RETRY_DELAY_MS   2000
static constexpr uint32_t AutoConnectTimeoutMs = 5000;
static constexpr uint32_t SetupTimeoutMs = 30000;
static std::atomic<int> scan_end_reason{0};

static SemaphoreHandle_t scan_mutex = nullptr;
static oxi_scan_result_t scan_results[MAX_SCAN_RESULTS];
static int scan_result_count = 0;

// Known devices list
// For devices that don't use BLE bonding (O2Ring, CheckMe, etc.)
struct KnownDevice : oxi_known_device_t {
    uint8_t addr_type = 1;
    OxiBlePolicy::Holdoff holdoff;
    OxiBlePolicy::Retry retry;
    bool engaged = false;
    uint32_t advertisements = 0;
    uint32_t first_advertisement_ms = 0;

    bool available(uint32_t now) const {
        return autoconnect && !holdoff.active && !engaged && retry.ready(now);
    }
};
static KnownDevice known_devices[MAX_KNOWN_DEVICES];
static int known_count = 0;
static portMUX_TYPE known_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t known_store_mutex = nullptr;
static std::atomic<bool> known_ready{false};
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

static bool autoconnect_key(const char *addr, char (&key)[15]) {
    OxiId::Id id;
    if (!addr || !OxiId::ble_source(addr, id)) return false;
    // The existing NVS key uses the MAC from ble-<MAC> with an ac prefix.
    key[0] = 'a';
    key[1] = 'c';
    memcpy(key + 2, id + 4, sizeof(key) - 2);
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
    const uint8_t count = OxiBle::get_known_devices(devices, MAX_KNOWN_DEVICES);
    Preferences p;
    if (!p.begin("oxi_known", false)) return false;
    bool ok = true;
    for (int i = 0; i < count; i++) {
        char key[5];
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

static bool known_on_battery(const char *addr) {
    portENTER_CRITICAL(&known_mux);
    const int index = known_index(addr);
    const bool resumed = index >= 0 && known_devices[index].holdoff.reset_charging();
    portEXIT_CRITICAL(&known_mux);
    return resumed;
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
    for (int i = 0; i < known_count; ++i) {
        auto &device = known_devices[i];
        if (!device.engaged) device.holdoff.update(now, observing, observing_since);
    }
    portEXIT_CRITICAL(&known_mux);
}

static void hold_autoconnect(const char *addr, OxiBlePolicy::Hold reason) {
    using OxiBlePolicy::Hold;
    const uint32_t now = millis();
    portENTER_CRITICAL(&known_mux);
    const int index = known_index(addr);
    const uint32_t delay = index >= 0 ? known_devices[index].holdoff.start(now, reason) : 0;
    portEXIT_CRITICAL(&known_mux);
    if (!delay) return;
    if (reason == Hold::Charging) {
        Log::logf(CAT_OXI, delay == OxiBlePolicy::CHARGING_FIRST_S * 1000u ? LOG_INFO : LOG_DEBUG,
                  "Sensor charging addr=%s; retry in %lus\n", addr, (unsigned long)(delay / 1000));
    } else {
        Log::logf(CAT_OXI, LOG_DEBUG, "Auto-connect holdoff addr=%s at=%lu duration=%lus clear=%s\n",
                  addr, (unsigned long)now, (unsigned long)(delay / 1000),
                  reason == Hold::Manual ? "absent or deadline" : "deadline");
    }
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
        char addr[18];
        OxiId::address(address.getVal(), addr);

        portENTER_CRITICAL(&known_mux);
        bool background = observing;
        int index = known_index(addr);
        if (background && index >= 0) {
            uint32_t now = millis();
            auto &device = known_devices[index];
            if (!device.advertisements++) device.first_advertisement_ms = now;
            device.holdoff.update(now, !device.engaged, observing_since);
            device.holdoff.last_seen = now;
            if (device.available(now) && !observed_pending) {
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
    }
};

static OxiScanCB scanCB;

struct BleLink final : NimBLEClientCallbacks {
    enum class Phase { Free, Waiting, Connecting, Setup, Streaming, Closing };
    enum class AfterClose { Release, Interrupted, Failed, Retry, Resume };
    enum class Setup { Done, Encrypting, Subscribing };

    Phase phase = Phase::Free;
    AfterClose after = AfterClose::Release;
    connect_mode_t mode = CONN_NONE;
    char address[18]{}, name[32]{};
    uint8_t address_type = 1, attempts = 0;
    uint32_t started = 0, retry_at = 0;
    bool bond_retried = false, probe = false;

    NimBLEClient *client = nullptr;
    OxiBle::Subscription subscription;
    std::atomic<bool> connected{false};
    std::atomic<int> closed{-1};

    // The setup task owns the subscription until it publishes Done.
    std::atomic<Setup> setup{Setup::Done};
    OxiCapabilities channels;
    const char *failure = nullptr;

    bool owns_gap() const {
        // Only initiation and its cancellation exclude scans or another
        // initiation. GATT setup and teardown belong to individual clients.
        return phase == Phase::Connecting ||
               (phase == Phase::Closing && client && !connected && closed < 0);
    }

    bool due(uint32_t now) const {
        return phase == Phase::Waiting && int32_t(now - retry_at) >= 0;
    }

    void prepare(const ConnectRequest &request, const ObservedDevice &observed) {
        mode = request.mode;
        memcpy(address, request.addr, sizeof(address));
        name[0] = 0;
        address_type = 1;
        portENTER_CRITICAL(&known_mux);
        const int known = known_index(address);
        if (known >= 0) {
            auto &device = known_devices[known];
            device.engaged = true;
            if (mode == CONN_USER) device.holdoff.reset_charging();
            address_type = device.addr_type;
            strlcpy(name, device.name, sizeof(name));
        }
        portEXIT_CRITICAL(&known_mux);
        if (mode == CONN_AUTO) {
            address_type = observed.addr_type;
            if (*observed.name) strlcpy(name, observed.name, sizeof(name));
        }
        attempts = 0;
        bond_retried = false;
        retry_at = millis();
        phase = Phase::Waiting;
    }

    void update_known(bool engaged) {
        portENTER_CRITICAL(&known_mux);
        const int index = known_index(address);
        if (index >= 0) {
            auto &device = known_devices[index];
            device.engaged = engaged;
            if (!engaged) {
                // A subscription alone does not confirm the first ATT write.
                const auto now = millis();
                device.holdoff.last_seen = now;
                device.retry.result(after != AfterClose::Failed, now);
            }
        }
        portEXIT_CRITICAL(&known_mux);
    }

    void start() {
        // A reader may still be copying the scan. Retry next turn without
        // spending an attempt on a guessed address type or service name.
        if (mode == CONN_USER && !attempts && scan_mutex) {
            if (xSemaphoreTake(scan_mutex, 0) != pdTRUE) return;
            for (int i = 0; i < scan_result_count; ++i) {
                const auto &result = scan_results[i];
                if (strcasecmp(result.addr, address)) continue;
                address_type = result.addr_type;
                if (result.name.length()) strlcpy(name, result.name.c_str(), sizeof(name));
                break;
            }
            xSemaphoreGive(scan_mutex);
        }

        ++attempts;
        started = millis();
        phase = Phase::Connecting;
        connected = false;
        closed = -1;
        failure = "connect";
        client = NimBLEDevice::createClient();
        if (!client) {
            failure = "client";
            closed = BLE_HS_ENOMEM;
            return;
        }
        client->setClientCallbacks(this, false);
        client->setConnectionParams(12, 12, 0, 400);
        client->setConnectRetries(0); // Keep retry and cancellation in the owner.
        if (mode == CONN_AUTO) client->setConnectTimeout(AutoConnectTimeoutMs);
        Log::logf(CAT_OXI, LOG_DEBUG, "Connecting addr=%s type=%u mode=%s attempt=%u\n",
                  address, address_type, mode == CONN_USER ? "user" : "auto", attempts);
        NimBLEAddress peer(std::string(address), address_type);
        if (!client->connect(peer, true, true)) {
            const auto error = client->getLastError();
            if (error == BLE_HS_EDONE && !bond_retried && NimBLEDevice::isBonded(peer)) {
                NimBLEDevice::deleteBond(peer);
                bond_retried = true;
                --attempts;
            }
            closed = error;
        }
    }

    static void configure(void *argument) {
        auto &link = *static_cast<BleLink *>(argument);
        auto *client = link.client;
        if (link.setup == Setup::Encrypting && !client->secureConnection(false)) {
            link.failure = "encryption";
        } else if (client->isConnected()) {
            link.setup = Setup::Subscribing;
            link.failure = "subscription";
            link.channels = link.subscription.subscribe(client, link.name);
        }
        link.setup = Setup::Done;
        vTaskDelete(nullptr);
    }

    void discover() {
        phase = Phase::Setup;
        started = millis();
        channels = {};
        const bool secure = !strncasecmp(name, "Nonin", 5) || NimBLEDevice::isBonded(client->getPeerAddress());
        setup = secure ? Setup::Encrypting : Setup::Subscribing;
        if (xTaskCreatePinnedToCore(configure, "ble_setup", OXI_TASK_STACK, this,
                                    OXI_TASK_PRIO - 1, nullptr, 0) != pdPASS) {
            failure = "setup task";
            setup = Setup::Done;
        }
    }

    bool update_power(OxiBlePolicy::Power power) {
        using namespace OxiBlePolicy;
        if (power == Power::Charging) hold_autoconnect(address, Hold::Charging);
        return power == Power::Battery && known_on_battery(address);
    }

    void close(AfterClose disposition) {
        if (phase == Phase::Streaming) {
            subscription.detach();
            auto *last = &subscription;
            OxiBle::Subscription::drain(&last, 1);
            OxiArbiter::release_source(OXI_SRC_BLE, address);
            if (disposition != AfterClose::Interrupted && !subscription.busy()) subscription.reset();
        }
        phase = Phase::Closing;
        after = disposition;
    }

    void finish(size_t index) {
        // cancelConnect is controller-wide. There is only one outstanding
        // GAP procedure and its slot stays busy until the callback arrives.
        if (client && closed < 0) {
            if (client->isConnected()) client->disconnect();
            else if (!connected) client->cancelConnect();
            return;
        }
        // The ATT callback and the SD worker still own their in-flight buffers.
        if (setup != Setup::Done || subscription.busy()) return;
        if (after == AfterClose::Interrupted) {
            // The final power report can precede disconnect by one callback,
            // and the ATT result can follow it. Charge has its own delay.
            const auto power = subscription.take_power();
            update_power(power);
            const bool failed = power != OxiBlePolicy::Power::Charging && subscription.write_failed();
            after = failed ? AfterClose::Failed : AfterClose::Release;
        }
        subscription.reset();
        if (client) {
            NimBLEDevice::deleteClient(client);
            client = nullptr;
        }
        if (after == AfterClose::Release || after == AfterClose::Failed) {
            update_known(false);
            release_connection(index);
            phase = Phase::Free;
            address[0] = 0;
        } else {
            if (after == AfterClose::Resume) attempts = 0;
            retry_at = millis() + (after == AfterClose::Retry ? USER_RETRY_DELAY_MS : 0);
            phase = Phase::Waiting;
        }
    }

    void failed(int error) {
        const bool retry = attempts < (mode == CONN_USER ? USER_CONNECT_RETRIES : 1);
        Log::logf(CAT_OXI, retry ? LOG_DEBUG : mode == CONN_USER ? LOG_ERROR : LOG_WARN,
                  "Sensor connect failed addr=%s stage=%s error=%d\n", address, failure, error);
        close(retry ? AfterClose::Retry : AfterClose::Failed);
    }

    void subscribed() {
        if (!OxiArbiter::set_source(OXI_SRC_BLE, address, name, channels, subscription.pending())) {
            failure = "live source";
            failed(BLE_HS_ENOMEM);
            return;
        }
        phase = Phase::Streaming;
        probe = subscription.probing();
        Log::logf(CAT_OXI, probe ? LOG_DEBUG : LOG_INFO,
                  "%s addr=%s name=\"%s\"\n", probe ? "Sensor probe subscribed" : "Sensor subscribed",
                  address, name);
        if (!known_add(address, address_type, false, name, channels))
            Log::logf(CAT_OXI, LOG_WARN, "Sensor connected but not saved: known list full or NVS write failed\n");
        update_known(true);
    }

    void update_downloads() {
        bool download = false;
#if AB_STORAGE_HAS_SDCARD
        portENTER_CRITICAL(&known_mux);
        int index = known_index(address);
        download = index >= 0 && known_devices[index].recordings;
        portEXIT_CRITICAL(&known_mux);
#endif
        subscription.downloads(download);
    }

    void poll() {
        if (!subscription.advance()) {
            close(AfterClose::Interrupted);
            return;
        }
        using namespace OxiBlePolicy;
        Power power;
        const auto problem = subscription.check(millis(), power);
        const bool resumed = update_power(power);
        if (probe && !subscription.probing()) {
            probe = false;
            Log::logf(CAT_OXI, LOG_INFO, "Sensor subscribed addr=%s name=\"%s\"%s\n",
                      address, name, resumed ? "; charging ended" : "");
        } else if (resumed) {
            Log::logf(CAT_OXI, LOG_INFO, "Sensor charging ended addr=%s\n", address);
        }

        if (power != Power::Charging) {
            if (problem == Disconnect::None) return;
            const bool silent = problem == Disconnect::Silent;
            Log::logf(CAT_OXI, silent ? LOG_WARN : LOG_INFO,
                      "Sensor disconnect addr=%s: %s\n", address, silent ? "no samples for 10s" : "invalid samples for 30s");
            hold_autoconnect(address, Hold::NoData);
        }
        close(AfterClose::Release);
    }

    void step(size_t index, const ConnectRequest &request, bool suspended, bool disable) {
        if (phase == Phase::Free) return;
        if (request.drop || disable) {
            if (request.drop && phase != Phase::Closing) hold_autoconnect(address, OxiBlePolicy::Hold::Manual);
            close(AfterClose::Release);
        } else if (suspended && phase != Phase::Waiting && phase != Phase::Closing) {
            close(AfterClose::Resume);
        }

        if (phase == Phase::Connecting) {
            if (closed >= 0) failed(closed);
            else if (connected) discover();
        } else if (phase == Phase::Setup) {
            if (setup == Setup::Done) {
                if (closed >= 0 || !channels || !client->isConnected())
                    failed(closed >= 0 ? closed.load() : client->getLastError());
                else subscribed();
            } else if (millis() - started >= SetupTimeoutMs && client->isConnected()) {
                client->disconnect();
            }
        } else if (phase == Phase::Streaming) {
            if (closed >= 0) {
                Log::logf(CAT_OXI, subscription.probing() ? LOG_DEBUG : LOG_INFO,
                          "BLE disconnected addr=%s reason=0x%X\n", address, closed.load());
                close(AfterClose::Interrupted);
            } else poll();
        }
        if (phase == Phase::Closing) finish(index);
    }

    void onConnect(NimBLEClient *) override { connected = true; }
    void onDisconnect(NimBLEClient *, int reason) override { closed = reason; }
    void onConnectFail(NimBLEClient *, int reason) override { closed = reason; }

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

static bool do_remove_known(const char *addr);
static void do_clear_all_known();

struct Discovery {
    bool manual_scan = false, therapy = false;
    uint32_t retry_at = 0;

    void update_therapy() {
        const int rop = AirSenseState::rop();
        if (rop < 0 || therapy == (rop == 1)) return;
        therapy = rop == 1;
        if (!therapy) return;

        portENTER_CRITICAL(&known_mux);
        for (int i = 0; i < known_count; ++i) known_devices[i].holdoff.reset_charging();
        portEXIT_CRITICAL(&known_mux);
    }

    void stop() {
        auto *scanner = NimBLEDevice::getScan();
        if (scanner->isScanning()) scanner->stop();
        if (observing) update_observer(false);
        if (manual_scan) {
            manual_scan = false;
            status_revision.fetch_add(1);
            Log::logf(CAT_OXI, LOG_INFO, "Manual scan ended candidates=%d reason=%d\n",
                      scan_result_count, scan_end_reason.load());
        }
    }

    void start(bool active) {
        auto *scanner = NimBLEDevice::getScan();
        if (active && scan_mutex) {
            xSemaphoreTake(scan_mutex, portMAX_DELAY);
            for (auto &result : scan_results) result = {};
            scan_result_count = 0;
            xSemaphoreGive(scan_mutex);
        }
        scan_end_reason = 0;
        scanner->clearResults();
        scanner->setScanCallbacks(&scanCB, !active);
        scanner->setDuplicateFilter(active);
        scanner->setMaxResults(0);
        scanner->setActiveScan(active);
        scanner->setInterval(active ? 100 : OBSERVE_INTERVAL_MS);
        scanner->setWindow(active ? 99 : OBSERVE_WINDOW_MS);
        update_observer(!active);
        if (scanner->start(active ? SCAN_DURATION_MS : 0)) {
            manual_scan = active;
            retry_at = 0;
            Log::logf(CAT_OXI, LOG_DEBUG, "%s scan started at=%lu\n",
                      active ? "Manual" : "Background", (unsigned long)millis());
        } else {
            update_observer(false);
            if (active) status_revision.fetch_add(1);
            retry_at = millis() + 1000;
        }
    }

    void observe(bool allowed) {
        portENTER_CRITICAL(&known_mux);
        bool has_auto = false;
        for (int i = 0; i < known_count; ++i)
            has_auto |= known_devices[i].autoconnect && !known_devices[i].engaged;
        portEXIT_CRITICAL(&known_mux);
        if (observing) {
            if (!allowed || !has_auto) stop();
            else update_observer(true);
        } else if (allowed && has_auto && !manual_scan &&
                   (!retry_at || int32_t(millis() - retry_at) >= 0)) {
            start(false);
        }
    }

    void candidate(ObservedDevice &out) {
        portENTER_CRITICAL(&known_mux);
        if (observed_pending && observing) {
            const int index = known_index(observed_device.addr);
            if (index >= 0 && known_devices[index].available(millis())) out = observed_device;
        }
        observed_pending = false;
        portEXIT_CRITICAL(&known_mux);
        if (*out.addr && request_connect(CONN_AUTO, out.addr))
            Log::logf(CAT_OXI, LOG_DEBUG,
                      "Auto-connect advertisement addr=%s at=%lu observing=%lu first=%lu count=%lu rssi=%d handoff=%lums\n",
                      out.addr, (unsigned long)out.received_ms, (unsigned long)out.observing_ms,
                      (unsigned long)out.first_advertisement_ms, (unsigned long)out.advertisements,
                      out.rssi, (unsigned long)(millis() - out.received_ms));
    }
};

static BleLink links[OxiId::BleLinks];
static Discovery discovery;

static bool links_idle() {
    for (size_t i = 0; i < OxiId::BleLinks; ++i)
        if (connection_request(i).mode != CONN_NONE) return false;
    return true;
}

static void remove_disconnected() {
    portENTER_CRITICAL(&connect_mux);
    bool ready = removing;
    if (ready) {
        for (const auto &request : connections)
            if (request.mode != CONN_NONE && (!*remove_addr || !strcasecmp(request.addr, remove_addr)))
                ready = false;
    }
    portEXIT_CRITICAL(&connect_mux);
    if (!ready) return;
    if (*remove_addr) {
        do_remove_known(remove_addr);
        status_revision.fetch_add(1);
    } else do_clear_all_known();
    portENTER_CRITICAL(&connect_mux);
    removing = false;
    portEXIT_CRITICAL(&connect_mux);
}

static bool init_stack() {
    String hostname;
    if (!Config::get_value("hostname", hostname) || !NimBLEDevice::init(hostname.c_str())) return false;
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
        bool idle = links_idle() && !OxiArbiter::is_feeding();
        if (idle) {
            if (Log::get_cat_level(CAT_OXI) >= LOG_DEBUG)
                Log::logf(CAT_OXI, LOG_DEBUG,
                      "Before OTA pause: internal=%u largest=%u\n",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
            discovery.stop();
            xSemaphoreTake(lifecycle_mutex, portMAX_DELAY);
            released = NimBLEDevice::deinit(false);
            xSemaphoreGive(lifecycle_mutex);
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

// One owner, one scanner and at most one connection procedure. Both live
// subscriptions are serviced even while another peer is pairing or retrying.
static void service_ble(bool enabled, bool disable) {
    const bool suspended = suspend_enter_requested.exchange(false) || ble_suspended;
    auto *scanner = NimBLEDevice::getScan();
    if (disable || suspended || stop_scan_requested.exchange(false)) {
        scan_requested = false;
        discovery.stop();
    } else if ((observing || discovery.manual_scan) && !scanner->isScanning()) {
        discovery.stop();
    }

    discovery.update_therapy();
    const bool auto_allowed = enabled && !disable && !suspended && OxiArbiter::allow_ble_autoconnect();
    ObservedDevice automatic;
    if (auto_allowed && !scan_requested) discovery.candidate(automatic);

    OxiBle::Subscription *active[OxiId::BleLinks];
    size_t count = 0;
    for (auto &link : links) {
        if (link.phase != BleLink::Phase::Streaming) continue;
        link.update_downloads();
        active[count++] = &link.subscription;
    }
    if (count) OxiBle::Subscription::drain(active, count);

    bool gap_busy = false, streaming = false, room = false;
    BleLink *next = nullptr;
    for (size_t i = 0; i < OxiId::BleLinks; ++i) {
        auto &link = links[i];
        const auto request = connection_request(i);
        if (link.phase == BleLink::Phase::Free && request.mode != CONN_NONE)
            link.prepare(request, automatic);

        link.step(i, request, suspended, disable);
        gap_busy |= link.owns_gap();
        streaming |= link.phase == BleLink::Phase::Streaming;
        room |= link.phase == BleLink::Phase::Free;
        if (link.due(millis()) && (!next || int32_t(link.retry_at - next->retry_at) < 0))
            next = &link;
    }
    remove_disconnected();
    if (suspended || disable) {
        set_state(enabled ? OXI_DISCONNECTED : OXI_DISABLED);
        return;
    }

    if (!gap_busy && next) {
        discovery.stop();
        if (!scanner->isScanning()) next->start();
        gap_busy = true;
    }
    if (!gap_busy && scan_requested.exchange(false)) {
        discovery.stop();
        discovery.start(true);
    }
    discovery.observe(!gap_busy && room && auto_allowed);
    auto current = enabled ? OXI_DISCONNECTED : OXI_DISABLED;
    if (observing) current = OXI_OBSERVING;
    if (streaming) current = OXI_STREAMING;
    if (discovery.manual_scan) current = OXI_SCANNING;
    for (auto &link : links) {
        if (link.phase == BleLink::Phase::Setup || link.phase == BleLink::Phase::Connecting ||
            link.phase == BleLink::Phase::Waiting)
            current = link.setup == BleLink::Setup::Encrypting ? OXI_BONDING : OXI_CONNECTING;
    }
    set_state(current);
}

void OxiBle::task(void *param) {
    scan_mutex = xSemaphoreCreateMutex();
    known_load();
    xSemaphoreTake(lifecycle_mutex, portMAX_DELAY);
    const bool ready = init_stack();
    if (ready) {
        // Import legacy bonded-only sensors without removing any NimBLE bond.
        for (int i = 0; i < NimBLEDevice::getNumBonds(); ++i) {
            const auto address = NimBLEDevice::getBondedAddress(i);
            char addr[18];
            OxiId::address(address.getVal(), addr);
            known_add(addr, address.getType(), true);
        }
        known_ready = true;
    }
    xSemaphoreGive(lifecycle_mutex);
    if (!ready) {
        Log::logf(CAT_OXI, LOG_ERROR, "BLE stack unavailable\n");
        oxi_task_handle = nullptr;
        vTaskDelete(nullptr);
        return;
    }

    bool enabled = OxiArbiter::settings().enabled;
    bool config_enabled = enabled;
    for (;;) {
#if AB_STORAGE_HAS_SDCARD
        O2Ring::start_archive();
#endif
        if (!handle_memory_pause()) {
            const bool saved = OxiArbiter::settings().enabled;
            if (config_enabled != saved) {
                config_enabled = saved;
                if (config_enabled) enable_requested = true;
                else disable_requested = true;
            }
            if (enable_requested.exchange(false)) enabled = true;
            const bool disable = disable_requested.exchange(false);
            if (disable) enabled = false;
            service_ble(enabled, disable);
        }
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

void OxiBle::start_scan() { scan_requested = true; }
void OxiBle::stop_scan()  { stop_scan_requested = true; }

bool OxiBle::connect(const char *addr) {
    if (addr && *addr) return request_connect(CONN_USER, addr);
    if (!scan_mutex || xSemaphoreTake(scan_mutex, 0) != pdTRUE) return false;
    const bool ok = scan_result_count && request_connect(CONN_USER, scan_results[0].addr);
    xSemaphoreGive(scan_mutex);
    return ok;
}

bool OxiBle::disconnect(const char *addr) { return request_disconnect(addr); }
void OxiBle::disable() { disable_requested = true; }
void OxiBle::enable() { enable_requested = true; }

void OxiBle::suspend() {
    if (!ble_suspended.exchange(true)) suspend_enter_requested = true;
}

void OxiBle::resume() {
    ble_suspended = false;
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
        OxiId::Id peer;
        if (known_devices[i].recordings && OxiId::ble_source(known_devices[i].addr, peer) &&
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

bool OxiBle::request_remove_known(const char *addr) {
    return addr && request_remove(addr);
}

bool OxiBle::request_clear_all_known() {
    return request_remove(nullptr);
}

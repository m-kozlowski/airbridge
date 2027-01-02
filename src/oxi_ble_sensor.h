#pragma once

#include "oxi_ble_policy.h"
#include "oxi_arbiter.h"
#include <NimBLEDevice.h>
#include <memory>

namespace OxiBle {

bool advertises_sensor(const NimBLEAdvertisedDevice *device);

class Sensor;

// One stable callback target per NimBLE client. Only the BLE owner replaces
// a subscription. Late notifications may outlive the selected decoder.
class Subscription {
public:
    Subscription();
    ~Subscription();

    OxiCapabilities subscribe(NimBLEClient *client, const char *name);
    void detach();
    bool busy() const;
    bool write_failed() const;
    void reset();
    // Decode the bounded batch in callback order before servicing any
    // protocol deadlines. Only the owner calls these once setup has exited.
    static void drain(Subscription **active, size_t count);
    void downloads(bool enabled);
    bool advance();
    const OxiArbiter::Pending *pending() const { return &arrivals; }
    bool probing() const;
    bool poll(bool downloads);
    OxiBlePolicy::Power take_power();
    OxiBlePolicy::Disconnect check(uint32_t now, OxiBlePolicy::Power &power);

private:
    enum class Recording { None, Viatom, Oxyii };

    OxiCapabilities select_service(NimBLEClient *client, const char *name);
    bool listen(NimBLERemoteCharacteristic *input, Sensor *decoder, Recording protocol = Recording::None);
    void notify(NimBLERemoteCharacteristic *input, const uint8_t *data, size_t size);

    OxiArbiter::Pending arrivals;
    bool failed = false;
    NimBLERemoteCharacteristic *channel = nullptr;
    std::unique_ptr<Sensor> sensor;
};

}

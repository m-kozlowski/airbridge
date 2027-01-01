#pragma once

#include "oxi_ble_policy.h"
#include "oxi_measurement.h"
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
    void reset();
    bool probing() const;
    bool poll(bool downloads);
    OxiBlePolicy::Disconnect check(uint32_t now, bool &charging);

private:
    enum class Recording { None, Viatom, Oxyii };

    OxiCapabilities select_service(NimBLEClient *client, const char *name);
    bool listen(NimBLERemoteCharacteristic *input, Sensor *decoder, Recording protocol = Recording::None);
    void notify(NimBLERemoteCharacteristic *input, const uint8_t *data, size_t size);

    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    NimBLERemoteCharacteristic *channel = nullptr;
    std::unique_ptr<Sensor> sensor;
};

}

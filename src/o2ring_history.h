#pragma once
#include "o2ring_import.h"
#include "oxi_ble_measurement.h"
#include "oximetry_csv.h"

namespace O2Ring {
using OximetryCsv::Root;
using Send = bool (*)(Command, uint16_t, const uint8_t *, size_t);
using Sample = void (*)(const OxiBleMeasurement::ViatomReading &);

void begin(const char *address, bool byte_addressed = false);
void end();
void downloads(bool enabled);
// Notification callback copies fragments only. All I/O runs outside the callback.
void notify(const uint8_t *data, size_t length);
bool poll(uint32_t now, Send send, Sample sample);
bool keep_connected(uint32_t now);
bool off_finger_timeout(uint32_t now);
void start_archive();

namespace Oxyii {
enum Command : uint8_t { Identity = 0xe1, List = 0xf1, Open, Read, Close, SetTime = 0xc0 };
inline bool file_command(uint8_t cmd) { return cmd == Identity || (cmd >= List && cmd <= Close); }
struct Request {
    uint8_t cmd = 0, payload[20]{};
    size_t length = 0;
};
void expect(uint8_t cmd, uint8_t sequence);
uint8_t *take_frame(size_t &length);
bool off_finger_file_open();
void contact(bool worn, bool charging, uint32_t now);
bool next(uint32_t now, Request &request);
bool reply(uint8_t cmd, uint8_t *payload, size_t length, uint32_t sent_ms, uint32_t now);
}
}

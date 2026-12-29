#pragma once

#include <stddef.h>
#include <stdint.h>

// Portable, immutable numeric publications. No filesystem, task or allocation
// ownership here; EdfReport owns their production and publication.
namespace ReportArtifact {

constexpr uint16_t VERSION = 2;
constexpr size_t TILE_SAMPLES = 512;
constexpr uint32_t FIRST_FACTOR = 32;
constexpr size_t SOURCE_HASH_BYTES = 32;
constexpr unsigned cell_bytes(uint32_t factor) {
    return 4 + (factor <= UINT8_MAX ? 1 : factor <= UINT16_MAX ? 2 : 4);
}
constexpr size_t MAX_TRACKS = 16;
constexpr size_t MAX_LEVELS = 12;
constexpr size_t HEADER_BYTES = 64;
constexpr size_t TRACK_BYTES = 96;
constexpr size_t LEVEL_BYTES = 16;
constexpr size_t MAX_METADATA_BYTES = HEADER_BYTES + MAX_TRACKS *
    (TRACK_BYTES + MAX_LEVELS * LEVEL_BYTES);

enum class SignalId : uint16_t {
    Flow = 0, Press = 1, EprPress = 2, MaskPress = 3, Leak = 4,
    MinVent = 5, RespRate = 6, TidVol = 7, SpO2 = 8, Pulse = 9,
    FlowLim = 10, Snore = 11, TgtVent = 12, Ti = 13, IERatio = 14,
    AlvMinVent = 15,
};

struct Level {
    uint32_t factor = 0, count = 0, offset = 0, bytes = 0;
};

struct Track {
    uint16_t id = 0, level_count = 0;
    uint32_t count = 0;
    int64_t start_ms = 0;
    // Rational sample interval: record_us / samples_per_record. Do not round
    // the phase or force independent files onto a shared viewport grid.
    uint64_t record_us = 0;
    uint32_t samples_per_record = 0;
    int32_t digital_min = 0, digital_max = 0;
    double physical_min = 0, physical_max = 0;
    char unit[16] = {}, label[24] = {};
    Level levels[MAX_LEVELS];
};

struct Header {
    uint16_t track_count = 0;
    uint32_t header_bytes = 0, bytes = 0;
    uint8_t source[32] = {};
};

struct Metadata : Header {
    Track tracks[MAX_TRACKS];
};

struct Cell {
    int16_t low = 0, high = 0;
    uint32_t valid = 0;
};

// Shared little-endian fields in tiles, histograms and native windows.
void put64(uint8_t *data, uint64_t value);
void put_double(uint8_t *data, double value);

// Cells are emitted in source-record order. Within a record, each track
// emits the cells completed by each sample, finest first. Each level's
// offset is its logical offset in the deinterleaved pyramid. The final
// record also emits incomplete cells. The source SHA follows the body.
bool layout(Metadata &metadata);
bool encode(const Metadata &metadata, uint8_t *out, size_t capacity);
bool decode(const uint8_t *data, size_t length, uint64_t file_bytes, Metadata &out);
uint32_t expected(const Track &track, const Level &level, uint32_t position);

// A Flow response keeps the original descriptor followed by one level's
// cells in time order. Input chunks can split a cell at any byte.
class FlowLevel {
public:
    bool begin(const uint8_t *data, size_t length, uint64_t file_bytes, uint32_t factor);
    uint32_t size() const { return header_ + level_.bytes; }
    size_t select(uint8_t *data, uint32_t offset, size_t length);

private:
    Level level_;
    uint32_t header_ = 0, samples_ = 0, levels_ = 0, next_ = 0;
};

void put_cell(uint8_t *out, uint32_t factor, const Cell &cell);
bool merge(Cell &out, const Cell &next);

}  // namespace ReportArtifact

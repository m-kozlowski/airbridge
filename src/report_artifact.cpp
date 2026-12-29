#include "report_artifact.h"
#include "crc.h"
#include "sd_storage.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace ReportArtifact {
namespace {
using SdStorage::get_le16;
using SdStorage::get_le32;
using SdStorage::put_le16;
using SdStorage::put_le32;

uint64_t get64(const uint8_t *data) {
    return uint64_t(get_le32(data)) | uint64_t(get_le32(data + 4)) << 32;
}
double get_double(const uint8_t *data) {
    const uint64_t bits = get64(data);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

uint32_t metadata_crc(const uint8_t *data, size_t bytes) {
    const uint8_t zero[4] = {};
    uint32_t crc = crc32_ieee_update(crc32_ieee_initial(), data, 60);
    crc = crc32_ieee_update(crc, zero, sizeof(zero));
    return crc32_ieee_finish(crc32_ieee_update(crc, data + 64, bytes - 64));
}

bool valid_track(const Track &track) {
    if (!track.samples_per_record || !track.record_us ||
        track.record_us > 86400000000ull || track.start_ms < 0 ||
        track.start_ms > 9007199254740991ll / 1000 ||
        track.digital_min < INT16_MIN || track.digital_max > INT16_MAX ||
        track.digital_max <= track.digital_min ||
        !std::isfinite(track.physical_min) || !std::isfinite(track.physical_max) ||
        track.physical_max <= track.physical_min ||
        !memchr(track.unit, 0, sizeof(track.unit)) ||
        !memchr(track.label, 0, sizeof(track.label))) return false;
    // At most 24 h of samples, and at most 1 kHz, including absent/empty tracks.
    return track.record_us >= uint64_t(track.samples_per_record) * 1000 &&
        uint64_t(track.count) <= 86400000000ull * track.samples_per_record / track.record_us;
}

bool geometry(Header &out, Track *tracks, bool initialize) {
    if (!out.track_count || out.track_count > MAX_TRACKS) return false;
    uint32_t header = HEADER_BYTES;
    for (size_t c = 0; c < out.track_count; ++c) {
        auto &track = tracks[c];
        if (!valid_track(track) || track.count % track.samples_per_record) return false;
        const auto &axis = tracks[0];
        if (track.start_ms != axis.start_ms || track.record_us != axis.record_us ||
            track.count / track.samples_per_record != axis.count / axis.samples_per_record) return false;
        for (size_t i = 0; i < c; ++i) if (tracks[i].id == track.id) return false;
        uint32_t count = track.count / FIRST_FACTOR + (track.count % FIRST_FACTOR != 0);
        uint16_t levels = 1;
        while (count > TILE_SAMPLES) {
            count = count / 4 + (count % 4 != 0);
            if (++levels > MAX_LEVELS) return false;
        }
        if (initialize) track.level_count = levels;
        else if (track.level_count != levels) return false;
        header += TRACK_BYTES + levels * LEVEL_BYTES;
    }
    if (initialize) out.header_bytes = header;
    else if (out.header_bytes != header) return false;
    uint64_t offset = header;
    for (size_t c = 0; c < out.track_count; ++c) {
        auto &track = tracks[c];
        uint32_t factor = FIRST_FACTOR;
        uint32_t count = track.count / factor + (track.count % factor != 0);
        for (size_t l = 0; l < track.level_count; ++l) {
            const uint64_t bytes = uint64_t(count) * cell_bytes(factor);
            if (offset + bytes > UINT32_MAX) return false;
            auto &level = track.levels[l];
            if (initialize) level = {factor, count, uint32_t(offset), uint32_t(bytes)};
            else if (level.factor != factor || level.count != count ||
                     level.offset != offset || level.bytes != bytes) return false;
            offset += bytes;
            count = count / 4 + (count % 4 != 0);
            factor *= 4;
        }
    }
    offset += SOURCE_HASH_BYTES;
    if (offset > UINT32_MAX) return false;
    if (initialize) out.bytes = offset;
    return out.bytes == offset;
}
}  // namespace

void put64(uint8_t *data, uint64_t value) {
    put_le32(data, uint32_t(value));
    put_le32(data + 4, uint32_t(value >> 32));
}
void put_double(uint8_t *data, double value) {
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559,
                  "artifact coefficients require IEEE754 binary64");
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put64(data, bits);
}

uint32_t expected(const Track &track, const Level &level, uint32_t position) {
    const uint64_t begin = uint64_t(position) * level.factor;
    return begin < track.count ? std::min<uint64_t>(level.factor, track.count - begin) : 0;
}
bool layout(Metadata &metadata) { return geometry(metadata, metadata.tracks, true); }

bool encode(const Metadata &metadata, uint8_t *out, size_t capacity) {
    // Validate without copying a multi-kilobyte descriptor onto a task stack.
    if (!out || metadata.header_bytes < HEADER_BYTES ||
        metadata.header_bytes > MAX_METADATA_BYTES || capacity < metadata.header_bytes ||
        !metadata.track_count || metadata.track_count > MAX_TRACKS) return false;
    memset(out, 0, metadata.header_bytes);
    memcpy(out, "ABTILE02", 8);
    put_le16(out + 8, VERSION);
    put_le16(out + 10, metadata.header_bytes);
    put_le32(out + 12, metadata.bytes);
    put_le16(out + 16, metadata.track_count);
    put_le16(out + 18, TILE_SAMPLES);
    memcpy(out + 20, metadata.source, sizeof(metadata.source));
    size_t at = HEADER_BYTES;
    for (size_t c = 0; c < metadata.track_count; ++c) {
        const auto &track = metadata.tracks[c];
        if (!valid_track(track) || !track.level_count || track.level_count > MAX_LEVELS ||
            at + TRACK_BYTES + track.level_count * LEVEL_BYTES > metadata.header_bytes) return false;
        uint8_t *p = out + at;
        put_le16(p, track.id);
        put_le16(p + 2, track.level_count);
        put_le32(p + 4, track.count);
        put64(p + 8, track.start_ms);
        put64(p + 16, track.record_us);
        put_le32(p + 24, track.samples_per_record);
        put_le32(p + 28, uint32_t(track.digital_min));
        put_le32(p + 32, uint32_t(track.digital_max));
        put_double(p + 40, track.physical_min);
        put_double(p + 48, track.physical_max);
        memcpy(p + 56, track.unit, sizeof(track.unit));
        memcpy(p + 72, track.label, sizeof(track.label));
        at += TRACK_BYTES;
        for (size_t l = 0; l < track.level_count; ++l, at += LEVEL_BYTES) {
            const auto &level = track.levels[l];
            put_le32(out + at, level.factor);
            put_le32(out + at + 4, level.count);
            put_le32(out + at + 8, level.offset);
            put_le32(out + at + 12, level.bytes);
        }
    }
    if (at != metadata.header_bytes) return false;
    put_le32(out + 60, metadata_crc(out, at));
    return true;
}

static bool decode_tracks(const uint8_t *data, size_t length, uint64_t file_bytes, Header &out,
                          Track *tracks, size_t capacity) {
    if (!data || length < HEADER_BYTES || memcmp(data, "ABTILE02", 8) ||
        get_le16(data + 8) != VERSION || get_le16(data + 18) != TILE_SAMPLES ||
        get_le32(data + 12) != file_bytes) return false;
    const size_t bytes = get_le16(data + 10);
    if (bytes < HEADER_BYTES || bytes > MAX_METADATA_BYTES || bytes > length ||
        bytes > file_bytes || metadata_crc(data, bytes) != get_le32(data + 60)) return false;
    for (size_t i = 52; i < 60; ++i) if (data[i]) return false;
    out.track_count = get_le16(data + 16);
    out.header_bytes = bytes;
    out.bytes = file_bytes;
    memcpy(out.source, data + 20, sizeof(out.source));
    if (!out.track_count || out.track_count > capacity) return false;
    size_t at = HEADER_BYTES;
    for (size_t c = 0; c < out.track_count; ++c) {
        if (at + TRACK_BYTES > bytes) return false;
        auto &track = tracks[c];
        const uint8_t *p = data + at;
        track.id = get_le16(p);
        track.level_count = get_le16(p + 2);
        track.count = get_le32(p + 4);
        track.start_ms = int64_t(get64(p + 8));
        track.record_us = get64(p + 16);
        track.samples_per_record = get_le32(p + 24);
        track.digital_min = int32_t(get_le32(p + 28));
        track.digital_max = int32_t(get_le32(p + 32));
        track.physical_min = get_double(p + 40);
        track.physical_max = get_double(p + 48);
        memcpy(track.unit, p + 56, sizeof(track.unit));
        memcpy(track.label, p + 72, sizeof(track.label));
        if (get_le32(p + 36) || !track.level_count || track.level_count > MAX_LEVELS) return false;
        at += TRACK_BYTES;
        for (size_t l = 0; l < track.level_count; ++l, at += LEVEL_BYTES) {
            if (at + LEVEL_BYTES > bytes) return false;
            track.levels[l] = {get_le32(data + at), get_le32(data + at + 4),
                get_le32(data + at + 8), get_le32(data + at + 12)};
        }
    }
    return at == bytes && geometry(out, tracks, false);
}

bool decode(const uint8_t *data, size_t length, uint64_t file_bytes, Metadata &out) {
    out = {};
    return decode_tracks(data, length, file_bytes, out, out.tracks, MAX_TRACKS);
}

bool FlowLevel::begin(const uint8_t *data, size_t length, uint64_t file_bytes, uint32_t factor) {
    Header header;
    Track track;
    if (!decode_tracks(data, length, file_bytes, header, &track, 1) ||
        track.id != uint16_t(SignalId::Flow)) return false;
    for (unsigned i = 0; i < track.level_count; ++i) {
        if (track.levels[i].factor != factor) continue;
        header_ = header.header_bytes;
        samples_ = track.count;
        levels_ = track.level_count;
        level_ = track.levels[i];
        next_ = 0;
        return true;
    }
    return false;
}

size_t FlowLevel::select(uint8_t *data, uint32_t offset, size_t length) {
    const uint32_t end = offset + length;
    size_t used = offset < header_ ? std::min(end, header_) - offset : 0;
    while (next_ < level_.count) {
        // Count cells closed before this sample, then the finer cells
        // closing on it. This also covers a partial final group.
        const uint32_t sample = std::min(samples_, (next_ + 1) * level_.factor) - 1;
        uint32_t at = header_, factor = FIRST_FACTOR, prior = sample / FIRST_FACTOR;
        for (unsigned i = 0; i < levels_; ++i, factor *= 4, prior /= 4)
            at += (prior + (factor < level_.factor)) * cell_bytes(factor);
        if (at >= end) break;
        const uint32_t first = std::max(offset, at);
        const uint32_t last = at + cell_bytes(level_.factor);
        const uint32_t bytes = std::min(last, end) - first;
        memmove(data + used, data + (first - offset), bytes);
        used += bytes;
        if (last > end) break;
        ++next_;
    }
    return used;
}

void put_cell(uint8_t *out, uint32_t factor, const Cell &cell) {
    put_le16(out, uint16_t(cell.low));
    put_le16(out + 2, uint16_t(cell.high));
    if (factor <= UINT8_MAX) out[4] = cell.valid;
    else if (factor <= UINT16_MAX) put_le16(out + 4, cell.valid);
    else put_le32(out + 4, cell.valid);
}
bool merge(Cell &out, const Cell &next) {
    if (!next.valid) return true;
    if (next.low > next.high || next.valid > UINT32_MAX - out.valid) return false;
    if (!out.valid) out = next;
    else {
        out.low = std::min(out.low, next.low);
        out.high = std::max(out.high, next.high);
        out.valid += next.valid;
    }
    return true;
}

}  // namespace ReportArtifact

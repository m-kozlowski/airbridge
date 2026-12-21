#pragma once

#include "export_records.h"

namespace SleepHqOximetry {
struct Journal {
    uint64_t bytes;
    int64_t modified;
    uint32_t prefix, team, id;
    // The ring number plus one never exceeded 10000. Its upper half was zero.
    uint16_t ring_number, rejected = 0;

    int64_t csv_local_start = 0;

    bool save(const SdStorage::Session &sd, const char *path, const char *note = nullptr) const {
        return ExportRecords::write(sd, path, reinterpret_cast<const uint8_t *>(this), sizeof(*this), true, note);
    }

    ExportRecords::State read(const SdStorage::Session &sd, const char *path,
                              ExportRecords::Batch *batch = nullptr) {
        size_t n = 0;
        uint8_t record[sizeof(ExportRecords::Table::Row::data)];
        const auto state = batch ? batch->read(path, record, sizeof(record), n)
                                 : ExportRecords::read(sd, path, record, sizeof(record), n);
        if (state != ExportRecords::State::Ready) return state;
        if (n != sizeof(*this)) return ExportRecords::State::Missing;
        memcpy(this, record, n);
        return state;
    }

    bool matches(uint64_t size, int64_t time, uint32_t fingerprint) const {
        return id && bytes == size && modified == time && prefix == fingerprint;
    }
};
static_assert(sizeof(Journal) == 40);
}

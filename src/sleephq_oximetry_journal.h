#pragma once

#include "export_records.h"
#include <stddef.h>

namespace SleepHqOximetry {
struct Journal {
    uint64_t bytes;
    int64_t modified;
    uint32_t prefix, team, id, ring_number;

    int64_t csv_local_start = 0;

    ExportRecords::State read(const SdStorage::Session &sd, const char *path, bool &old_directory,
                              ExportRecords::Batch *batch = nullptr) {
        size_t n = 0;
        auto *bytes = reinterpret_cast<uint8_t *>(this);
        const auto state = batch ? batch->read(path, bytes, sizeof(*this), n)
                                 : ExportRecords::read(sd, path, bytes, sizeof(*this), n);
        old_directory = n == offsetof(Journal, csv_local_start);
        if (old_directory) csv_local_start = 0;
        if (state == ExportRecords::State::Ready && !old_directory && n != sizeof(*this))
            return ExportRecords::State::Invalid;
        return state;
    }

    bool matches(uint64_t size, int64_t time, uint32_t fingerprint) const {
        return id && bytes == size && modified == time && prefix == fingerprint;
    }
};
static_assert(offsetof(Journal, csv_local_start) == 32 && sizeof(Journal) == 40);
}

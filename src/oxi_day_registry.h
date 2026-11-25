#pragma once

#include "report_oximetry.h"

namespace OxiDayRegistry {
bool discard_seal(fs::FS &fs);

// The day chain runs backwards. Each page contains rows in ascending order.
// Start at offset 0; after a successful read, previous == 0 ends the chain.
struct Page {
    ReportOximetry::Part rows[6];
    uint32_t previous = 0;
    unsigned count = 0;
};
class View {
public:
    bool open(const SdStorage::Session &sd, ReportOximetry::Identity expected);
    bool groups(const SdStorage::Session &sd, uint8_t (&mask)[32]) const;
    bool dates(const SdStorage::Session &sd, uint8_t group, uint8_t (&mask)[32]) const;
    bool page(const SdStorage::Session &sd, uint16_t day, uint32_t offset, Page &out) const;

private:
    template<class Operation> bool read(const SdStorage::Session &sd, Operation op) const;
    bool directory(int fd, uint8_t group, uint32_t &position) const;
    uint64_t epoch_ = 0, id_ = 0;
    uint32_t sequence_ = 0, length_ = 0, rows_ = 0;
};

// One cursor in ring_csv, never shared with report readers. No file handle
// survives a storage turn. The old bank stays committed until the last step.
struct Build {
    uint64_t epoch = 0, archive_id = 0;
    uint32_t revision = 0, sequence = 0, length = 0, days = 0, refs = 0;
    uint32_t previous_count = 0, previous_part = 0, high_id = 0, archive_version = 0;
    uint32_t written = 0, local_commit = 0, damaged = 0;
    size_t part = 0;
    unsigned day = 0;
    bool continuing = false, complete = false, changed = false, sealed_base = false;

    ReportOximetry::RegistryTurn step(const SdStorage::Session &sd, uint32_t version,
                                      ReportOximetry::Parts &rings, ReportOximetry::Parts &live,
                                      uint32_t ring_files, uint32_t live_files);
};
}

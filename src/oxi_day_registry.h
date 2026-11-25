#pragma once

#include "report_oximetry.h"

namespace OxiDayRegistry {
// One cursor in ring_csv, never shared with report readers. No file handle
// survives a storage turn. The old bank stays committed until the last step.
struct Build {
    uint64_t epoch = 0;
    uint32_t revision = 0, sequence = 0, length = 0, days = 0, refs = 0;
    uint32_t previous_count = 0, previous_part = 0, high_id = 0, archive_version = 0;
    uint32_t written = 0, local_commit = 0, damaged = 0;
    size_t part = 0;
    unsigned day = 0;
    bool continuing = false, complete = false, changed = false;

    ReportOximetry::RegistryTurn step(const SdStorage::Session &sd, uint32_t version,
                                      const ReportOximetry::Parts &rings, const ReportOximetry::Parts &live);
};
}

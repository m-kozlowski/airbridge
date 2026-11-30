#pragma once

#include "edf_catalog.h"
#include "sd_storage.h"

namespace EdfCatalog::Sources {

struct Key {
    uint64_t sizes[5] = {};
    uint32_t modified[5] = {};
    uint8_t sidecars[5][8] = {};
    uint8_t present = 0, checksums = 0;
    bool operator==(const Key &other) const;
};

// One day's unfinished observations belong to the recorder's existing audit.
struct Observation {
    char prefix[16] = {};
    uint32_t sizes[10] = {}, modified[10] = {};
    uint16_t present = 0;
    uint32_t brp_modified = 0;
};

// Optional scan diagnostics; stored by the recorder, never published as state.
struct RecordTiming {
    uint64_t lookup_us = 0, crc_us = 0, table_us = 0;
    uint32_t lookups = 0, crc_reads = 0;
};

enum class Step : uint8_t { Ready, Error };
// All mutation APIs below run only on the recorder worker, with an SD session.
void reset();
void close_reader();
size_t scratch_bytes();
Step begin(const SdStorage::Session &session);
bool record(const SdStorage::Session &session, const Entry &entry,
            const Observation *observed, RecordTiming *timing = nullptr);
bool finish(const SdStorage::Session &session);
// These publications contain no I/O. A forced REINDEX also forbids CRC reuse.
bool ready();
bool stale();
bool failed();
void fail();
uint32_t revision();
void force_recheck();
void invalidate();
bool read(const SdStorage::Session &session, uint32_t index,
          const Entry &entry, Key &key, SdStorage::Reader *shared = nullptr);

}  // namespace EdfCatalog::Sources

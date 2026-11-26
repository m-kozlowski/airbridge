#pragma once

#include "oxi_archive_walk.h"
#include "large_text_buffer.h"

namespace ReportOximetry {
constexpr uint16_t DefaultHold = 1200;
// One bounded read on the EDF timeline. CSV offsets delimit complete rows;
// ring blocks never straddle two Air10 clock offsets.
struct Recording {
    char path[144]{}, source[33]{}, peer[17]{}, serial[33]{}, device[39]{};
    int64_t offset = 0;
    int64_t utc_start_ms = 0;
    uint32_t size = 0, step = 0;
    uint16_t hold_ms = 0;
    uint8_t stride = 0;
};
struct Extent {
    int64_t start = 0, end = 0;
    uint32_t first = 0, bytes = 0, recording = 0;
    uint32_t id = 0, version = 0, local_id = 0;
};
struct Part : Recording, Extent {};
struct Parts : OxiArchive::Items<Extent> {
    OxiArchive::Items<Recording> recordings;
    bool *capacity_failed = nullptr; // Set only on the scan worker's temporary lists.
    bool push(const Part &part);
    void swap_storage(Parts &other);
    Part at(size_t i) const { return {recordings.p[p[i].recording], p[i]}; }
};
bool retain_other_folders(bool live, Parts &out, SdStorage::OximetryFolder &changed);
bool live_parts(Parts &out, const SdStorage::OximetryFolder &changed = {});
bool publish(Parts &rings, bool replace_rings, Parts &live, bool replace_live, uint32_t ring_files,
             uint32_t live_files, uint32_t clock_revision);
bool release_indexes();
uint32_t revision();
struct Identity { uint64_t id = 0; uint32_t version = 0; };
Identity identity();
// Called only by ring_csv, the sole writer of the published part tables.
enum class RegistryTurn { Done, More, Failed };
RegistryTurn rebuild_days(const SdStorage::Session &sd);
// One entry per original, not per chart block. Endpoints compare UTC ranges
// even when a change of Air10 clock splits the EDF axis within a recording.
struct Original {
    char source[33]{}, name[41]{}, device[39]{}, serial[33]{};
    int64_t start = 0, end = 0;
    bool live = false;
};
bool originals(const SdStorage::Session &sd, OxiArchive::Items<Original> &out, bool &ready);
bool days(const SdStorage::Session &sd, aircannect::LargeTextBuffer &out, Identity &archive);
int read(const SdStorage::Session &sd, uint16_t day, uint32_t version, uint32_t part, bool raw,
         aircannect::LargeTextBuffer &out, uint64_t archive_id);
}

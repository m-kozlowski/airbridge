#pragma once

#include "oxi_archive_walk.h"
#include "large_text_buffer.h"

namespace ReportOximetry {
// One bounded read on the EDF timeline. CSV offsets delimit complete rows;
// ring blocks never straddle two Air10 clock offsets.
struct Recording {
    char path[144]{}, source[33]{}, peer[17]{}, serial[33]{}, device[39]{};
    int64_t offset = 0;
    uint32_t size = 0, step = 0;
    uint8_t stride = 0;
};
struct Extent {
    int64_t start = 0, end = 0;
    uint32_t first = 0, bytes = 0, recording = 0;
};
struct Part : Recording, Extent {};
struct Parts : OxiArchive::Items<Extent> {
    OxiArchive::Items<Recording> recordings;
    bool push(const Part &part);
    Part at(size_t i) const { return {recordings.p[p[i].recording], p[i]}; }
};
bool live_parts(Parts &out);
bool publish(Parts &rings, bool replace_rings, Parts &live, bool replace_live, uint32_t ring_files,
             uint32_t live_files);
uint32_t revision();
bool days(aircannect::LargeTextBuffer &out);
int read(const SdStorage::Session &sd, uint16_t day, uint32_t version, uint32_t part, bool raw,
         aircannect::LargeTextBuffer &out);
}

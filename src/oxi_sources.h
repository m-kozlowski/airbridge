#pragma once
#include "board.h"
#include "oxi_source_id.h"
#if AB_STORAGE_HAS_SDCARD
#include <stdint.h>
#include <string_view>
#endif

namespace OxiSources {
constexpr size_t Limit = OxiId::NamedUdp;

#if AB_STORAGE_HAS_SDCARD
struct Choice { char id[39], name[39]; };
struct Snapshot { Choice choices[Limit]; size_t count; };
void snapshot(Snapshot &out);
// Four digits plus one, or zero if the source supplies no number.
uint16_t serial_number(std::string_view serial);
uint16_t advertised_number(const char *device);

void set_known(const char *address, const char *name);
void forget_known(const char *address);
void clear_known();

// The archive owner supplies the complete set from its committed RAM index.
// While this object lives, do not allocate, access storage or call other owners.
class ArchiveUpdate {
public:
    ArchiveUpdate();
    ~ArchiveUpdate();
    ArchiveUpdate(const ArchiveUpdate &) = delete;
    ArchiveUpdate &operator=(const ArchiveUpdate &) = delete;
    void recording(const char *id, const char *serial, int64_t utc_ms);
};
#endif
}

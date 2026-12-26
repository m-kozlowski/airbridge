#pragma once

#include <stdio.h>
#include "edf_catalog.h"

namespace ExportSync {

// The first three positions also define the root bits in SleepHQ day journals.
// SMB visits the same roots once per run, after the selected sessions.
struct RecordingFiles {
    static constexpr const char *Roots[] = {"/Identification.tgt", "/Identification.crc", "/STR.edf"};
    static constexpr unsigned RootCount = sizeof(Roots) / sizeof(*Roots);
    static constexpr unsigned IdentificationCrc = 1;
    static constexpr unsigned Str = 2;
    static constexpr unsigned PerSession = 2 * EdfCatalog::SESSION_FILE_COUNT;
    static constexpr size_t NameSize = sizeof("YYYYMMDD_HHMMSS_BRP.edf");

    unsigned index = 0;

    static constexpr unsigned root_count(bool crc) { return RootCount - 1 + crc; }
    static constexpr unsigned session_count(unsigned crcs) { return EdfCatalog::SESSION_FILE_COUNT + crcs; }
    static constexpr RecordingFiles details() { return {RootCount}; }

    bool root() const { return index < RootCount; }
    const char *root_path() const { return Roots[index]; }
    uint8_t root_bit() const { return root() ? uint8_t(1u << index) : 0; }
    unsigned session_index() const { return root() ? 0 : (index - RootCount) / PerSession; }
    bool done(unsigned sessions) const { return !root() && session_index() >= sessions; }
    bool optional_crc() const { return root() ? index == IdentificationCrc : (index - RootCount) % 2; }

    bool name(const EdfCatalog::Entry &entry, char (&out)[NameSize]) const {
        const int n = root() ? snprintf(out, sizeof(out), "%s", root_path() + 1) :
            snprintf(out, sizeof(out), "%s_%s.%s", entry.file_prefix,
                     EdfCatalog::SESSION_SUFFIXES[(index - RootCount) % PerSession / 2],
                     optional_crc() ? "crc" : "edf");
        return n > 0 && size_t(n) < sizeof(out);
    }

    static void path(const char *day, bool root, const char *name, char *out, size_t size) {
        if (root) snprintf(out, size, "/%s", name);
        else snprintf(out, size, "/DATALOG/%s/%s", day, name);
    }
};

}  // namespace ExportSync

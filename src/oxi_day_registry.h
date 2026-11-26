#pragma once

#include "report_oximetry.h"

namespace OxiDayRegistry {
bool discard_seal(fs::FS &fs);
enum class Scratch { Recordings, Extents, Ranges, Clocks, ExportCount };
bool scratch_io(const SdStorage::Session &sd, Scratch table, bool write,
                uint64_t offset, void *data, size_t bytes, bool truncate_first = true);
bool clear_scratch(const SdStorage::Session &sd);
bool clear_count_scratch(const SdStorage::Session &sd);

// Private to a scan, never reopened across boots. Short inputs stay in the
// first page. Spilled pages can be reread after yielding the SD session.
template<class T, size_t N> struct ScanPage {
    T data[N]{};
    size_t base = 0, used = 0, count = 0;
    bool dirty = false;

    bool flush(const SdStorage::Session &sd, Scratch table) {
        if (dirty && !scratch_io(sd, table, true, offset(base), data, used * sizeof(T))) return false;
        dirty = false;
        return true;
    }
    bool append(const SdStorage::Session &sd, Scratch table, const T *p, size_t n) {
        while (n) {
            if (used == N) {
                if (!flush(sd, table)) return false;
                base = count; used = 0;
            }
            const size_t take = std::min(n, N - used);
            std::copy_n(p, take, data + used);
            used += take; count += take; p += take; n -= take; dirty = true;
        }
        return true;
    }
    bool read(const SdStorage::Session &sd, Scratch table, size_t index, T *out, size_t n) {
        if (index > count || n > count - index) return false;
        while (n) {
            if (index < base || index >= base + used) {
                if (!flush(sd, table)) return false;
                const auto first = index / N * N, size = std::min(N, count - first);
                used = 0;
                if (!scratch_io(sd, table, false, offset(first), data, size * sizeof(T))) return false;
                base = first; used = size;
            }
            const size_t take = std::min(n, base + used - index);
            std::copy_n(data + (index - base), take, out);
            index += take; out += take; n -= take;
        }
        return true;
    }
private:
    static uint64_t offset(size_t index) { return uint64_t(index / N) * (sizeof(data) + sizeof(uint32_t)); }
};

// The day chain runs backwards. Each page contains rows in ascending order.
// Start at offset 0; after a successful read, previous == 0 ends the chain.
struct Page {
    ReportOximetry::Part rows[6];
    uint32_t previous = 0;
    unsigned count = 0;
};
// One result of the archive's identity rules per distinct ring identity.
// The wire fields are zero-padded strings; no per-block alias is persisted.
struct DeviceBinding {
    char source[33]{}, peer[17]{}, serial[33]{}, device[39]{};
    template<class Key> int compare(const Key &key) const {
        if (int c = strcmp(source, key.source)) return c;
        if (int c = strcmp(peer, key.peer)) return c;
        return strcmp(serial, key.serial);
    }
};
class View {
public:
    bool open(const SdStorage::Session &sd, ReportOximetry::Identity expected);
    bool open_published(const SdStorage::Session &sd, ReportOximetry::Identity expected);
    bool blocks(const SdStorage::Session &sd, uint32_t ordinal, Page &out) const;
    bool groups(const SdStorage::Session &sd, uint8_t (&mask)[32]) const;
    bool dates(const SdStorage::Session &sd, uint8_t group, uint8_t (&mask)[32]) const;
    bool page(const SdStorage::Session &sd, uint16_t day, uint32_t offset, Page &out) const;
    // Ordinals skip directly to the next recording, not to its next chart block.
    bool originals(const SdStorage::Session &sd, uint32_t &ordinal,
                   ReportOximetry::Original (&batch)[6], unsigned &count) const;

private:
    bool open_bank(const SdStorage::Session &sd, ReportOximetry::Identity expected, bool published);
    template<class Operation> bool read(const SdStorage::Session &sd, Operation op) const;
    bool directory(int fd, uint8_t group, uint32_t &position) const;
    bool device(int fd, ReportOximetry::Part &part, DeviceBinding &last) const;
    uint64_t epoch_ = 0, id_ = 0;
    uint32_t sequence_ = 0, length_ = 0, rows_ = 0;
    bool monthly_ = false;
    bool published_ = false;
    uint32_t bindings_ = 0;
    bool mapped_ = false, direct_ = false;
};

// One cursor in ring_csv, never shared with report readers. No file handle
// survives a storage turn. The old bank stays committed until the last step.
struct Build {
    using MonthMask = uint8_t[270];
    struct DayWrites {
        MonthMask slots[2]{};
        uint8_t inherited_groups[32]{};
    };
    struct Input {
        size_t count;
        void *context;
        // UINT32_MAX selects a supplied Part; otherwise copy that sealed ordinal.
        bool (*next)(void *, size_t ordinal, ReportOximetry::Part &, uint32_t &prior);
        size_t devices;
        const DeviceBinding &(*binding)(void *, size_t);
        uint32_t prior_sequence;
        uint32_t identical_prefix;
        DayWrites &dirty_days;
    };
    uint64_t epoch = 0, archive_id = 0;
    uint32_t revision = 0, sequence = 0, length = 0, days = 0, refs = 0;
    uint32_t previous_count = 0, previous_part = 0, high_id = 0, archive_version = 0;
    uint32_t written = 0, local_commit = 0, damaged = 0;
    size_t part = 0;
    unsigned day = 0;
    bool continuing = false, complete = false, changed = false, sealed_base = false;
    bool prior_monthly = false;
    bool prior_direct = false, inherit_days = false;
    unsigned inherit_group = 256;
    unsigned sync_day_file = 0;
    uint32_t copy_page = 0, copy_end = 0, copy_generation = 0;
    uint32_t prior_length = 0, rebuild_dates = 0;
    uint16_t copy_day = 0;
    bool copy_slot = false;
    // One bit per possible month in a uint16_t EDF day; no list of past nights.
    MonthMask months{};
    unsigned sync_month = 0;
    uint32_t bindings_written = 0;
    char recording_path[sizeof(ReportOximetry::Recording::path)]{};
    int64_t utc_end = 0;
    uint32_t first_block = 0, span_offset = 0;
    unsigned span_month = 0;

    ReportOximetry::RegistryTurn step(const SdStorage::Session &sd, uint32_t version, const Input &input,
                                      uint32_t ring_files, uint32_t live_files, uint32_t active_sequence);
};
}

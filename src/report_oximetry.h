#pragma once

#include "oxi_archive_walk.h"
#include "crc.h"
#include "large_text_buffer.h"
#include <functional>
namespace EdfCatalog { struct AlignmentWait; }

namespace ReportOximetry {
constexpr uint16_t DefaultHold = 1200;
uint16_t live_period(std::string_view source, std::string_view header, std::string_view first_rows);
// One bounded read on the EDF timeline. CSV offsets delimit complete rows;
// ring blocks never straddle two Air10 clock offsets.
struct Recording {
    char path[144]{}, source[33]{}, peer[17]{}, serial[33]{}, device[39]{};
    int64_t offset = 0;
    int64_t utc_start_ms = 0;
    uint32_t size = 0, step = 0;
    uint16_t hold_ms = 0;
    uint8_t stride = 0;
    uint32_t bin_revision = 0;
    uint16_t fdate = 0, ftime = 0;
    uint32_t content_crc = 0;
    bool crc_valid = false;
};
// Consume only the bytes returned by the importer. An overlapping read
// contributes its unseen suffix; a gap never becomes a complete digest.
class OriginalCrc {
public:
    void bytes(uint32_t at, const uint8_t *p, uint32_t n) {
        if (at > covered_ || covered_ - at >= n) return;
        const auto skip = covered_ - at;
        sum_ = crc32_ieee_update(sum_, p + skip, n - skip);
        covered_ += n - skip;
    }
    void finish(Recording &r) const {
        r.crc_valid = covered_ == r.size;
        r.content_crc = r.crc_valid ? crc32_ieee_finish(sum_) : 0;
    }
private:
    uint32_t covered_ = 0, sum_ = crc32_ieee_initial();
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
    Part at(size_t i) const { return {recordings.p[p[i].recording], p[i]}; }
};
// Only ring_csv calls these. Emit complete recordings in BIN/live, path order.
bool begin_scan(bool &rings, bool &live,
                uint32_t rfiles, uint32_t lfiles, uint32_t &observed_catalog, bool *capacity_failed,
                bool *path_tree_order = nullptr, EdfCatalog::AlignmentWait *metadata_wait = nullptr,
                uint32_t csv_rules = 0);
bool stage_recording(Parts &parts);
// Retain sealed extents if the BIN, winning UTC and EDF clock still match.
bool retain_ring(const Recording &clock, bool &retained);
bool renamed_timestamp(const Recording &file, bool &mismatch);
bool removing_folder(const char *source, const char *day);
bool finish_scan(bool conversions_complete = true);
using VisitRecording = std::function<bool(Parts &)>;
using Reparse = std::function<bool(const SdStorage::OximetryChange &, bool, const VisitRecording &)>;
using ClockSelection = std::function<bool(const SdStorage::Session &,const char *,std::string_view)>;
using NewObservation = bool (*)(const char *source, uint32_t month, const char *name, bool *capacity,
                                const ClockSelection &select, bool &indexed);
bool check_inventory(bool &rings, bool &live, const Reparse &parse, bool &wait_edf, NewObservation clock);
bool repair_requested();
bool repair_days(const Reparse &parse);
bool note_scan_damage();
bool repair_blocked();
bool scan_live(const SdStorage::OximetryChange &changed, bool *capacity_failed, const VisitRecording &visit,
               bool path_tree_order = false);
void discard_scan();
uint32_t revision();
struct Identity { uint64_t id = 0; uint32_t version = 0, sequence = 0; };
Identity identity();
Identity export_identity();
bool needs_catalog();
// Called only by ring_csv, the sole writer of the published part tables.
enum class RegistryTurn { Done, Failed, Parked };
RegistryTurn rebuild_days(const SdStorage::Session &sd);
// One entry per original, not per chart block. Endpoints compare UTC ranges
// even when a change of Air10 clock splits the EDF axis within a recording.
uint16_t recorded_ring_number(const char *source, uint32_t binding);
struct Original {
    char source[33]{}, name[41]{}, device[39]{}, serial[33]{};
    int64_t start = 0, end = 0;
    bool live = false;
};
// Include archive-only dates when navigating beyond a period or across an empty window.
struct CalendarWindow {
    uint16_t span, oldest, newest, previous;
};
bool days(const SdStorage::Session &sd, aircannect::LargeTextBuffer &out, Identity &archive,
          uint16_t focus = UINT16_MAX, CalendarWindow *window = nullptr);
int read(const SdStorage::Session &sd, uint16_t day, uint32_t version, uint32_t part, bool raw,
         aircannect::LargeTextBuffer &out, uint64_t archive_id);
}

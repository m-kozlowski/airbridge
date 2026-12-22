#include "board.h"
#include "task_coordination.h"
#if AB_STORAGE_HAS_SDCARD
#include "report_oximetry.h"
#include "oxi_day_registry.h"
#include "oxi_restart_probe.h"
#include "debug_log.h"
#include "edf_catalog.h"
#include "oxi_sources.h"
#include "oximetry_csv.h"
#include "ring_bin_layout.h"
#include "crc.h"
#include "sd_oxi_intent.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <mutex>
#include <memory>

namespace ReportOximetry {
namespace {
using namespace OxiArchive;
constexpr uint16_t JitterMs = 200;
constexpr uint32_t LiveBlock = 96 * 1024;
uint32_t ring_files = 0, live_files = 0, ring_clocks = 0, ring_samples = 0;
std::mutex identity_mutex;
Identity published;
struct RegistryRoot : OxiDayRegistry::V6::Root { OxiExport::Changes export_changes; };
Items<OxiDayRegistry::SourceUsage> sealed_sources; // Published with the archive identity.
std::unique_ptr<RegistryRoot, decltype(&aircannect::Memory::free)> report_directory(nullptr, aircannect::Memory::free);
struct RepairRequest {
    uint64_t archive = 0;
    OxiDayRegistry::PageDamage fault{};
    uint64_t epoch = 0;
    uint32_t rings = 0, live = 0;
    bool blocked = false;
};
RepairRequest repairs[8]{};

bool request_repair(Identity id, OxiDayRegistry::PageDamage fault, bool from_writer = false) {
    if (!id.id || fault.kind == OxiDayRegistry::V6::Kind{}) return false;
    std::lock_guard<std::mutex> lock(identity_mutex);
    if (!from_writer && (published.id != id.id || published.sequence != id.sequence)) return false;
    RepairRequest *empty = nullptr;
    for (auto &r : repairs) {
        if (r.archive == id.id && r.fault.day == fault.day && r.fault.kind == fault.kind) return !r.blocked;
        if (!empty && r.archive != id.id) empty = &r;
    }
    if (empty) *empty = {id.id, fault,card_epoch()};
    return empty != nullptr;
}

bool eligible(RepairRequest &r, uint64_t archive) {
    if (!r.archive || r.archive != archive || r.epoch != card_epoch()) return false;
    if (r.blocked && (r.rings != files_revision(FileScope::Oximetry) ||
                      r.live != files_revision(FileScope::LiveOximetry))) r.blocked = false;
    return !r.blocked;
}
uint64_t published_epoch = 0;
uint32_t published_rings = 0, published_live = 0, published_samples = 0;
uint32_t published_clocks = 0;
bool uses_ring_clock = false;
uint32_t last_part_id = 0;

struct Row {
    int64_t utc = 0;
    float values[4]{-1, -1, -1, -1};
};

bool csv_row(char *line, Row &r) {
    char *field[8] = {line};
    for (unsigned i = 1; i < 8; ++i) {
        auto *comma = strchr(field[i - 1], ',');
        if (!comma) return false;
        *comma = 0;
        field[i] = comma + 1;
    }
    const char *p = field[6];
    if (strlen(p) != 24 || p[4] != '-' || p[7] != '-' || p[10] != 'T' || p[13] != ':' || p[16] != ':' ||
        p[19] != '.' || p[23] != 'Z' || !digits({p + 20, 3}, 3))
        return false;
    const char dac[] = {p[8], p[9], p[5], p[6], p[0], p[1], p[2], p[3], 0};
    const char tic[] = {p[11], p[12], p[14], p[15], p[17], p[18], 0};
    Air10Clock::Calendar cal;
    if (!Air10Clock::parse_calendar(dac, tic, cal)) return false;
    r.utc = Air10Clock::civil_seconds(cal) * 1000 + atoi(p + 20);
    constexpr unsigned columns[] = {1, 2, 3, 7};
    for (unsigned c = 0; c < 4; ++c) {
        auto *v = field[columns[c]];
        if (!*v) continue;
        const char *end = c == 3 ? v + strlen(v) : field[columns[c] + 1] - 1;
        unsigned integer;
        const auto parsed = std::from_chars(v, end, integer);
        float n;
        if (parsed.ec == std::errc{} && parsed.ptr == end && integer <= (1u << 24)) n = float(integer);
        else {
            char *tail;
            n = strtof(v, &tail);
            if (*tail || !std::isfinite(n)) return false;
        }
        if (n < 0 || (c == 0 && (n < 1 || n > 100)) || (c == 1 && (n < 1 || n == 255))) continue;
        r.values[c] = n;
    }
    return true;
}

struct LiveFile { char text[41]; uint16_t fdate, ftime; uint32_t size; };
bool live_file_parts(const char *source, const std::string &path, const LiveFile &file, Parts &parts) {
    Turn sd;
    Reader in;
    if (!sd.acquire() || !in.open(sd, path.c_str())) return false;
    if (in.size() > UINT32_MAX) return true;
    char buf[512]{};
    const auto size = uint32_t(in.size());
    const auto n = std::min<size_t>(size, sizeof(buf) - 1);
    if (!n) return true;
    if (!in.read_at(0, reinterpret_cast<uint8_t *>(buf), n)) return false;
    OriginalCrc content;
    content.bytes(0, reinterpret_cast<uint8_t *>(buf), n);
    const auto signature = std::string("# Source=") + source + "/" + file.text + " Version=3 OffsetSeconds=";
    const auto eol = strstr(buf, "\r\n");
    if (!eol || strncmp(buf, signature.c_str(), signature.size()) ||
        strncmp(eol + 2, OximetryCsv::Columns, sizeof(OximetryCsv::Columns) - 1))
        return true;
    Part part;
    if (!OximetryCsv::clock_offset({buf, size_t(eol - buf)}, part.offset)) return true;
    strlcpy(part.path, path.c_str(), sizeof(part.path));
    strlcpy(part.source, source, sizeof(part.source));
    part.size = size;
    part.fdate = file.fdate;
    part.ftime = file.ftime;
    part.first = (eol - buf) + 2 + sizeof(OximetryCsv::Columns) - 1;
    const auto period = live_period(source, {buf, size_t(eol - buf)}, {buf + part.first, n - part.first});
    part.hold_ms = period == 2000 ? period + JitterMs : DefaultHold;
    const auto initial = parts.count;
    const auto files = parts.recordings.count;
    while (part.first < size) {
        const uint32_t cut = part.first + std::min(LiveBlock, size - part.first);
        Row last, first;
        const auto prefix = std::min<uint32_t>(cut - part.first, 112);
        if (!in.read_at(part.first, reinterpret_cast<uint8_t *>(buf), prefix)) return false;
        content.bytes(part.first, reinterpret_cast<uint8_t *>(buf), prefix);
        buf[prefix] = 0;
        auto *nl = strstr(buf, "\r\n");
        if (!nl) break;
        *nl = 0;
        if (!csv_row(buf, first)) break;
        const auto tail = std::min<uint32_t>(cut - part.first, 240);
        if (!in.read_at(cut - tail, reinterpret_cast<uint8_t *>(buf), tail)) return false;
        content.bytes(cut - tail, reinterpret_cast<uint8_t *>(buf), tail);
        std::string_view lines(buf, tail);
        const auto end = lines.rfind("\r\n");
        if (end == lines.npos || (cut == size && end + 2 != tail)) break;
        const auto prev = lines.substr(0, end).rfind('\n');
        if (prev == lines.npos && cut - tail != part.first) break;
        buf[end] = 0;
        if (!csv_row(buf + (prev == lines.npos ? 0 : prev + 1), last) || first.utc > last.utc) break;
        part.bytes = cut - tail + end + 2 - part.first;
        part.start = first.utc + part.offset * 1000;
        part.end = last.utc + part.offset * 1000 + part.hold_ms;
        if (parts.count > initial)
            parts.p[parts.count - 1].end = std::min(parts.p[parts.count - 1].end, part.start);
        if (!parts.push(part)) return false;
        part.first += part.bytes;
    }
    if (part.first != size) {
        parts.count = initial;
        parts.recordings.count = files;
    } else if (parts.recordings.count > files) content.finish(parts.recordings.p[files]);
    return true;
}

// AirCANnect's archived identity rules. Empty values denote conflicting
// evidence; never resolve an old recording from the currently paired sensor.
struct Links {
    struct Pair {
        char key[33], value[33];
    };
    Items<Pair> entries;
    bool link(const char *key, const char *value) {
        if (!*key || !*value) return true;
        for (size_t i = 0; i < entries.count; ++i) {
            auto &entry = entries.p[i];
            if (strcmp(key, entry.key)) continue;
            if (strcmp(value, entry.value)) entry.value[0] = 0;
            return true;
        }
        Pair next{};
        strlcpy(next.key, key, sizeof(next.key));
        strlcpy(next.value, value, sizeof(next.value));
        return entries.push(next);
    }
    const char *lookup(const char *key) const {
        for (size_t i = 0; i < entries.count; ++i)
            if (!strcmp(entries.p[i].key, key)) return entries.p[i].value;
        return "";
    }
};

struct Identities {
    Links archive_peer, serial_peer, peer_serial;
    template<class Key> bool add(const Key &r) {
        return archive_peer.link(r.source, r.peer) && serial_peer.link(r.serial, r.peer) &&
               peer_serial.link(r.peer, r.serial);
    }
    const char *serial_for(const char *serial, const char *peer) const {
        return *serial ? serial : peer_serial.lookup(peer);
    }
    template<class Key> void resolve(Key &r) const {
        const auto peer = *r.peer ? r.peer : archive_peer.lookup(r.source);
        const auto serial = serial_for(r.serial, peer);
        const auto bound = serial_peer.lookup(serial);
        const auto match =
            *serial ? (*bound && !strcmp(peer_serial.lookup(bound), serial) ? bound : "") : peer;
        snprintf(r.device, sizeof(r.device), "%s%s", *match ? "" : "ring:",
                 *match    ? match
                 : *serial ? serial
                           : r.source);
    }
};

// As in AirCANnect, whole blocks carry duration-weighted histograms. RAW is
// needed only for zoom, clipped blocks, or resolving overlapping recordings.
struct Overview {
    static constexpr unsigned Step = 5000;
    struct Weight {
        float value;
        uint32_t ms;
    };
    Items<Weight> hist[4];
    float low[4]{}, high[4]{};
    unsigned covered[4]{};
    int64_t slot = -1;
    bool comma = false;
    aircannect::LargeTextBuffer &out;
    explicit Overview(aircannect::LargeTextBuffer &body) : out(body) {}

    bool flush() {
        if (slot < 0) return true;
        char text[160];
        int n = snprintf(text, sizeof(text), "%s[%lld", comma ? "," : "", (long long)slot);
        if (!out.append(text, n)) return false;
        for (unsigned c = 0; c < 4; ++c) {
            if (!covered[c])
                out += ",null";
            else {
                n = snprintf(text, sizeof(text), ",[%.9g,%.9g,%u]", double(low[c]), double(high[c]),
                             covered[c]);
                out.append(text, n);
            }
            covered[c] = 0;
        }
        comma = true;
        return out.append("]");
    }
    bool add(int64_t at, int64_t end, const float *values) {
        for (unsigned c = 0; c < 4 && at < end; ++c)
            if (values[c] >= 0) {
                auto &h = hist[c];
                size_t i = 0;
                for (; i < h.count && h.p[i].value != values[c]; ++i) {
                }
                if (i < h.count)
                    h.p[i].ms += end - at;
                else if (!h.push({values[c], uint32_t(end - at)}))
                    return false;
            }
        while (at < end) {
            if (at / Step != slot) {
                if (!flush()) return false;
                slot = at / Step;
            }
            const auto next = std::min(end, (slot + 1) * Step);
            for (unsigned c = 0; c < 4; ++c)
                if (values[c] >= 0) {
                    low[c] = covered[c] ? std::min(low[c], values[c]) : values[c];
                    high[c] = covered[c] ? std::max(high[c], values[c]) : values[c];
                    covered[c] += next - at;
                }
            at = next;
        }
        return true;
    }
    bool finish() {
        if (!flush() || !out.append("],\"hist\":[")) return false;
        for (unsigned c = 0; c < 4; ++c) {
            out += c ? ",[" : "[";
            char text[48];
            for (size_t i = 0; i < hist[c].count; ++i) {
                const auto &w = hist[c].p[i];
                int n = snprintf(text, sizeof(text), "%s%.9g,%u", i ? "," : "", double(w.value),
                                 unsigned(w.ms));
                if (!out.append(text, n)) return false;
            }
            out += "]";
        }
        return out.append("]}");
    }
};

bool samples(const SdStorage::Session &sd, const Part &part, bool raw, aircannect::LargeTextBuffer &out) {
    SdStorage::Reader file;
    if (!file.open(sd, part.path) || file.size() != part.size) return false;
    const size_t cap = SdStorage::READ_CHUNK_BYTES;
    auto *buf = static_cast<uint8_t *>(aircannect::Memory::alloc_large(cap));
    if (!buf) return false;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> owned(buf, aircannect::Memory::free);
    char row[112], value[112];
    size_t used = 0, rows = 0;
    int64_t prior = part.start;
    Overview summary(out);
    float previous[4]{};
    const auto hold = part.step ? part.step : part.hold_ms;
    auto credit = [&](int64_t end) {
        return !rows ||
               summary.add(prior - part.start, std::min(end, prior + hold) - part.start, previous);
    };
    out += raw ? "{\"rows\":[" : "{\"step\":5000,\"cells\":[";
    auto append = [&](int64_t at, const float *v) {
        if (at < prior || at > part.end) return false;
        if (!raw) {
            if (!credit(at)) return false;
            std::copy(v, v + 4, previous);
            prior = at;
            ++rows;
            return true;
        }
        auto n = snprintf(value, sizeof(value), "%s[%lld,%.9g,%.9g,%.9g,%.9g]", rows ? "," : "",
                          (long long)(at - part.start), double(v[0]), double(v[1]), double(v[2]),
                          double(v[3]));
        ++rows;
        prior = at;
        return n > 0 && size_t(n) < sizeof(value) && out.append(value, n);
    };
    for (uint32_t pos = 0; pos < part.bytes;) {
        size_t n = std::min<size_t>(part.bytes - pos, cap);
        if (part.stride) n -= n % part.stride;
        if (!file.read_at(part.first + pos, buf, n)) return false;
        if (part.stride) {
            O2Ring::RingBinLayout layout{part.stride == 3};
            for (size_t i = 0; i < n; i += part.stride) {
                const auto *s = buf + i;
                const bool valid = layout.oxyii || !s[2];
                float v[] = {valid && s[0] && s[0] <= 100 ? float(s[0]) : -1.f,
                             valid && s[1] && s[1] != 255 ? float(s[1]) : -1.f, float(layout.motion(s)),
                             -1};
                if (!append(part.start + rows * int64_t(part.step), v)) return false;
            }
        } else
            for (size_t i = 0; i < n; ++i) {
                if (buf[i] == '\n') {
                    if (!used || row[used - 1] != '\r') return false;
                    row[used - 1] = 0;
                    Row sample;
                    if (!csv_row(row, sample) || !append(sample.utc + part.offset * 1000, sample.values))
                        return false;
                    used = 0;
                } else if (used < sizeof(row))
                    row[used++] = buf[i];
                else
                    return false;
            }
        pos += n;
    }
    if (!rows || used) return false;
    return raw ? out.append("]}") : credit(part.end) && summary.finish();
}
}

uint16_t live_period(std::string_view source, std::string_view header, std::string_view rows) {
    constexpr uint16_t nominal = 1000, slow = 2000;
    if (source == "udp") return nominal;
    const auto tag = header.find(" PollMs=");
    if (tag != header.npos) {
        const auto period = OximetryCsv::period_field(header, tag + 8);
        return period ? period : nominal;
    }

    // Only older ring CSVs have motion and a sustained two-second cadence.
    int64_t last = 0;
    unsigned count = 0;
    for (auto end = rows.find("\r\n"); end != rows.npos; end = rows.find("\r\n")) {
        char line[112];
        if (end >= sizeof(line)) return nominal;
        rows.copy(line, end);
        line[end] = 0;
        Row row;
        if (!csv_row(line, row) || row.values[2] < 0 ||
            (count && (row.utc - last < slow - JitterMs || row.utc - last > slow + JitterMs)))
            return nominal;
        last = row.utc;
        ++count;
        rows.remove_prefix(end + 2);
    }
    return count >= 3 ? slow : nominal;
}

bool Parts::push(const Part &part) {
    if (!recordings.count || strcmp(recordings.p[recordings.count - 1].path, part.path)) {
        if (!recordings.push(part, capacity_failed)) return false;
        if (!part.stride) recordings.p[recordings.count - 1].utc_start_ms = part.start - part.offset * 1000;
    }
    Extent extent = part;
    extent.recording = recordings.count - 1;
    return Items<Extent>::push(extent, capacity_failed);
}

namespace {
bool outside(const Recording &rec, const SdStorage::OximetryChange &folder) {
    if (!*folder.source) return false;
    if (strcasecmp(folder.source, rec.source)) return true;
    const char *name = strrchr(rec.path, '/');
    if (!*folder.day || !name) return false;
    return size_t(name - rec.path) < 9 || strncmp(folder.day, name - 8, 8) ||
           (*folder.file && strcasecmp(name + 1, folder.file));
}

Identity last_sealed;
uint32_t published_exports = 0, published_export_unknown = 0;
std::string ring_zone;
struct Scan {
    bool previous = false, replaces[2]{}, invalidates[2]{}, rings = false, finished = false;
    SdStorage::OximetryChange folders[2]{};
    uint32_t files[2]{}, samples = 0;
    EdfCatalog::Status catalog{};
    uint64_t epoch = 0;
    std::string zone;
    Identities aliases;
    bool *capacity = nullptr;
    OxiDayRegistry::Append append;
    OxiDayRegistry::RingClocks clocks{append};
    OxiDayRegistry::ScanPage<OxiDayRegistry::Append::Scope, 8> differences;
    bool visited[2]{};
    bool cold = false, windows_checked = false;
    bool blocked = false;
    RepairRequest ticket{};
};

struct FreeScan {
    void operator()(Scan *s) const { s->~Scan(); aircannect::Memory::free(s); }
};
std::unique_ptr<Scan, FreeScan> staging;
}

void discard_scan() {
    staging.reset();
    last_sealed = {};
}

bool begin_scan(bool &rings, bool &live,
                uint32_t rfiles, uint32_t lfiles, uint32_t &observed_catalog, bool *capacity_failed,
                bool *path_tree_order, EdfCatalog::AlignmentWait *metadata_wait, uint32_t csv_rules) {
    if (path_tree_order) *path_tree_order = false;
    staging.reset();
    auto *mem = aircannect::Memory::alloc_large(sizeof(Scan), false);
    if (!mem) return no_capacity(capacity_failed);
    staging.reset(new (mem) Scan{});
    auto &s = *staging;
    s.append.metadata_wait = metadata_wait;
    const char *zone = getenv("TZ");
    s.zone = zone ? zone : "";
    s.capacity = capacity_failed; s.files[0] = rfiles; s.files[1] = lfiles; s.epoch = card_epoch();
    if (!report_directory) {
        auto *p = aircannect::Memory::alloc_large(sizeof(RegistryRoot), false);
        if (!p) return no_capacity(capacity_failed);
        std::lock_guard<std::mutex> lock(identity_mutex);
        report_directory.reset(new (p) RegistryRoot{});
    }
    {
        OxiArchive::Turn sd;
        const auto expected = published_epoch == s.epoch ? last_sealed : Identity{};
        {
            std::lock_guard<std::mutex> lock(identity_mutex);
            for (auto &r : repairs)
                if (eligible(r,expected.id ? expected.id : r.archive) && (!s.ticket.archive || r.fault.rebuild()))
                    s.ticket = r;
        }
        if (!sd.acquire()) return false;
        if (s.epoch!=card_epoch() || rfiles!=files_revision(FileScope::Oximetry) ||
            lfiles!=files_revision(FileScope::LiveOximetry)) {
            OxiArchive::Turn::stop=OxiArchive::Turn::Stop::InputsChanged;
            return false;
        }
        if (!s.append.start(sd, expected, capacity_failed, s.ticket.fault, s.ticket.archive)) return false;
        s.append.export_full |= expected.id &&
            published_export_unknown != files_revision(FileScope::OximetryExportUnknown);
        if (s.ticket.archive != s.append.seal.archive ||
            (s.append.seal.epoch != s.epoch && !s.append.repairing.rebuild())) s.ticket = {};
        s.previous = s.append.current.version != 0 && !s.append.repairing.rebuild();
        if (path_tree_order) *path_tree_order = s.previous;
        s.append.next.csv_rules=csv_rules;
        s.cold = s.previous && (s.append.current.csv_rules!=csv_rules || s.append.intent_full || s.append.usb_pending ||
                                 !expected.id || s.append.current.epoch != s.epoch ||
                                 (s.append.current.paths.generation && !s.append.current.utc.generation));
        if (s.cold) rings = live = true;
        s.append.recount = !s.previous || s.cold;
        if (!s.append.recount)
            for (size_t i = 0; i < sealed_sources.count; ++i)
                if (!s.append.usage.push(sealed_sources.p[i], capacity_failed)) return false;
    }
    if (!s.previous) rings = live = true;
    EdfCatalog::get_status(s.catalog);
    observed_catalog = s.catalog.revision;
    const bool same_axis = ring_clocks == observed_catalog && s.zone == ring_zone;
    rings |= rfiles != ring_files || !same_axis;
    live |= lfiles != live_files;
    s.replaces[0] = rings; s.replaces[1] = live;
    s.samples = files_revision(FileScope::RingSamples);
    for (unsigned k = 0; k < 2; ++k) {
        const auto before = k ? live_files : ring_samples;
        s.invalidates[k] = before != (k ? lfiles : s.samples);
    }
    return true;
}

bool stage_recording(Parts &parts) {
    if (!parts.count) return true;
    OxiArchive::Turn sd;
    if (!staging || !sd.acquire() || card_epoch() != staging->epoch) return false;
    auto &s = *staging;
    const auto &r = parts.recordings.p[0];
    uint32_t key = 0;
    if (r.stride) {
        s.rings = true;
        auto &map = s.append.bindings;
        size_t i = 0;
        for (; i < map.count && map.p[i].compare(r); ++i) {}
        if (i == map.count) {
            OxiDayRegistry::DeviceBinding b;
            strlcpy(b.source, r.source, sizeof(b.source));
            strlcpy(b.peer, r.peer, sizeof(b.peer));
            strlcpy(b.serial, r.serial, sizeof(b.serial));
            if (!map.push(b, s.capacity)) return false;
            s.append.bindings_dirty = true;
        }
        key = uint32_t(i + 1);
    }
    for (size_t i = 0; i < parts.count; ++i) {
        if (!++last_part_id) ++last_part_id;
        parts.p[i].local_id = last_part_id;
    }
    const unsigned k = !r.stride;
    if (!s.append.repair_row && s.append.recount && !s.append.note(r.source, key, r.utc_start_ms, true)) return false;
    const OxiDayRegistry::V6::RecordingRow *walked = nullptr;
    if (!s.append.repair_row && !*s.folders[k].file && !s.append.reconcile(sd, k, s.folders[k], &r, nullptr, &walked)) return false;
    const bool changed = s.cold ? !r.stride : s.invalidates[k] && !outside(r, s.folders[k]);
    if (!s.append.add(sd, parts, key, changed, walked)) return false;
    if (!s.append.repair_row) s.visited[k] = true;
    return true;
}

bool repair_requested() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    return std::any_of(std::begin(repairs), std::end(repairs), [](RepairRequest &r) { return eligible(r,published.id); });
}

OxiDayRegistry::RingClocks *scan_clocks() {
    return staging && !staging->finished ? &staging->clocks : nullptr;
}

bool check_inventory(bool &rings, bool &live, const Reparse &parse, bool &wait_edf, NewObservation clock) {
    using namespace OxiDayRegistry::V6;
    auto &s = *staging;
    auto &tx = s.append;
    const auto &catalog = s.catalog;
    const bool inventory = tx.current.inventory_format==Root::DirectoryEntries ||
                           tx.current.inventory_format==Root::IndexedClocks;
    tx.next.inventory_format=Root::DirectoryEntries;
    // A pre-index writer can preserve the reserved head without updating it.
    if (tx.current.inventory_format!=Root::IndexedClocks) tx.next.clocks={};
    tx.next.edf_generation = catalog.generation;
    tx.next.zone_crc = crc32_ieee(reinterpret_cast<const uint8_t *>(s.zone.data()), s.zone.size());
    // The recorder may still be loading the same on-card catalogue. Its
    // publication wakes the existing scan; "not ready" is not a new axis.
    if (s.cold && !tx.intent_full && !s.ticket.archive && tx.verified_epoch &&
        inventory && tx.current.edf_generation && tx.bindings.count &&
        catalog.supported && !catalog.ready && !catalog.error[0]) {
        wait_edf = true;
#ifdef AB_OXI_RESTART_PROBE
        OxiRestartProbe::path("wait-edf", tx.forced.count);
#endif
        return false;
    }
    const bool verified_axis = !tx.bindings.count || !tx.current.utc.generation ||
        (catalog.ready && tx.current.edf_generation == catalog.generation && tx.current.zone_crc == tx.next.zone_crc);
    const bool boot = s.cold && !tx.intent_full && tx.verified_epoch &&
        (!tx.current.paths.generation || tx.current.utc.generation) &&
        inventory && verified_axis && !s.ticket.archive;
    const bool exact = !s.cold && !tx.intent_full && !s.ticket.archive && tx.forced.count &&
        inventory && verified_axis && s.catalog.revision == ring_clocks && s.zone == ring_zone;
    bool edf_delta = s.previous && !s.cold && !s.ticket.archive && !tx.intent_full && !tx.forced.count &&
        catalog.ready && tx.current.edf_windows.generation && tx.current.edf_generation != catalog.generation &&
        tx.current.utc.generation && s.files[0] == ring_files && s.files[1] == live_files && s.zone == ring_zone;
    // Journal order is publication order, not ring UTC. Apply every clock
    // before parsing any BIN, including BIN intents between two observations.
    const auto order_clocks=[&] {
        for (size_t i=1; i<tx.forced.count; ++i) {
            auto *p=tx.forced.p+i;
            if (!p->clock_file()) continue;
            const auto clock=*p;
            while (p!=tx.forced.p && (!p[-1].clock_file() || strcmp(p[-1].file,clock.file)>0)) {
                *p=p[-1];
                --p;
            }
            *p=clock;
        }
    };
    order_clocks();
    const bool several=tx.forced.count>1 && tx.forced.p[1].clock_file();
    bool clock_delta=false;
    using Scope = OxiDayRegistry::Append::Scope;
    using Difference = OxiDayRegistry::Append::Difference;
    constexpr auto scratch = OxiDayRegistry::Scratch::Inventory;
    auto &rows = s.differences;
    auto load_scope = [&](size_t i, Scope &path) {
        Turn sd;
        return ((i>=rows.base && i<rows.base+rows.used) || sd.acquire()) && rows.read(sd,scratch,i,&path,1);
    };
    auto new_clock = [&](const Scope &edit, bool multiple, bool &bounded) {
        const ClockSelection select=[&](const Session &sd,const char *source,std::string_view id) {
            Scope path{};
            path.mask=1;
            strlcpy(path.source,source,sizeof(path.source));
            id.copy(path.day,8); id.copy(path.file,14); strcpy(path.file+14,".bin");
            for (size_t k=0; k<tx.forced.count; ++k) {
                const auto &other=tx.forced.p[k];
                if ((other.mask & 1) && !strcasecmp(source,other.source) &&
                    (!*other.day || !strcmp(path.day,other.day)) &&
                    (!*other.file || !strcasecmp(path.file,other.file))) return true;
            }
            bool first=true;
            return (!multiple || s.clocks.first_selection(sd,source,path.file,first)) &&
                   (!first || rows.append(sd,scratch,&path,1));
        };
        return clock(edit.source,strtoul(edit.day,nullptr,10),edit.file,s.capacity,select,bounded);
    };
    for (size_t i=0; i<tx.forced.count;) {
        auto edit=tx.forced.p[i];
        // A cold FAT merge sees both this intent and the sealed entry.
        if (boot || !(edit.mask&1) || !edit.clock_file()) { ++i; continue; }
        bool added=false;
        if (exact && !edit.reset_clocks && tx.next.clocks.generation && !tx.new_clock_entry(edit,added)) return false;
        if (added) {
            bool bounded=false;
            if (!new_clock(edit,several,bounded)) return false;
            edit.reset_clocks=!bounded;
            if (bounded) { clock_delta=true; tx.forced.p[i].mask=0; ++i; continue; }
        }
        edit.day[0]=edit.file[0]=0;
        tx.forced.p[i]=tx.forced.p[--tx.forced.count];
        if (!tx.force(edit)) return false;
        order_clocks();
        i=0; // The widened prefix also consumes other edits in this source.
    }
    auto invalidate_source = [&](const char *source) {
        if (!s.clocks.forget(source)) return false;
        if (!boot) return true;
        Scope all{};
        all.mask=1;
        strlcpy(all.source,source,sizeof(all.source));
        return tx.force(all);
    };
    auto clocks_for = [&](const char *source) {
        char invalidated[33]{};
        return tx.inventory(true, source, [&](const RecordingRow &r, Difference difference) {
            if (!strcmp(invalidated,r.source)) return true;
            if (boot && difference==Difference::Added && tx.next.clocks.generation) {
                Scope path{};
                path.mask=1;
                strlcpy(path.source,r.source,sizeof(path.source));
                snprintf(path.day,sizeof(path.day),"%06u",unsigned(r.folder_date));
                strlcpy(path.file,r.filename,sizeof(path.file));
                Turn sd;
                return (rows.used<std::size(rows.data) || sd.acquire()) && rows.append(sd,scratch,&path,1);
            }
            strlcpy(invalidated,r.source,sizeof(invalidated));
            return invalidate_source(r.source);
        });
    };
    if (edf_delta) {
        if (!tx.clock_windows(catalog,&s.differences)) return false;
        s.windows_checked = true;
        edf_delta = tx.next.edf_windows.generation != 0;
    }
#ifdef AB_OXI_RESTART_PROBE
    OxiRestartProbe::path(boot ? "inventory" : exact ? "intent" : edf_delta ? "edf-delta" :
                          s.previous ? "rescan" : "rebuild", tx.forced.count);
#endif
    for (size_t i=0; i<tx.forced.count; ++i)
        if ((tx.forced.p[i].mask & 1) && tx.forced.p[i].reset_clocks && !(boot && tx.forced.p[i].clock_file()) &&
            !s.clocks.forget(tx.forced.p[i].source))
            return false;
    if (exact) {
        for (size_t i=0; i<tx.forced.count; ++i) {
            const auto &scope = tx.forced.p[i];
            if ((scope.mask & 1) && !*scope.day && !clocks_for(scope.source)) return false;
        }
    } else if (!edf_delta && (!tx.current.inventory_format || s.cold || (rings && !*s.folders[0].day))) {
        if (!clocks_for(tx.current.inventory_format && !s.cold ? s.folders[0].source : "")) return false;
    }
    if (!boot && !exact && !edf_delta) return true;
    auto scanning_source = [&](const char *source) {
        return std::any_of(tx.forced.p,tx.forced.p+tx.forced.count,[&](const auto &r) {
            return (r.mask&1) && !*r.day && !strcasecmp(r.source,source);
        });
    };
    const size_t observations = boot ? rows.count : 0;
    for (size_t i=0; i<observations; ++i) {
        Scope path{};
        if (!load_scope(i,path)) return false;
        if (scanning_source(path.source)) continue;
        bool bounded=false;
        if (!new_clock(path,observations>1,bounded)) return false;
        if (bounded) clock_delta=true;
        else if (!invalidate_source(path.source)) return false;
    }
    auto apply = [&](const SdStorage::OximetryChange &path, bool csv, bool samples_changed) {
        s.folders[csv] = path;
        s.visited[csv] = false;
        s.invalidates[csv] = samples_changed;
        if (!*path.file) tx.sweep[csv].reset(path);
        if (!parse(path,csv,stage_recording)) return false;
        if (*path.file && s.visited[csv]) return true;
        Turn sd;
        return sd.acquire() && (*path.file ? tx.erase(sd,path) : tx.reconcile(sd,csv,path,nullptr));
    };
    const size_t candidates_end=rows.count;
    const bool check_ring_csv = boot && tx.current.csv_rules != tx.next.csv_rules;
    if (boot) {
        // Source counts come from the sealed rows, not another pass over the originals.
        tx.recount = false;
        if (!tx.inventory(false, "", [&](const RecordingRow &r, Difference) {
            const bool csv = r.type == RecordingType::Live;
            if (!csv && check_ring_csv) {
                if (scanning_source(r.source)) return true;
                Scope source{};
                source.mask = 1;
                strlcpy(source.source,r.source,sizeof(source.source));
                // Keep narrower journal entries: rename and marker recovery
                // need their paths even when the conversion covers the source.
                return tx.forced.push(source,s.capacity);
            }
            for (size_t i=0; i<tx.forced.count; ++i) {
                const auto &range = tx.forced.p[i];
                if ((range.mask & (csv ? 2 : 1)) && !*range.file && !strcasecmp(range.source,r.source) &&
                    (!*range.day || r.folder_date==strtoul(range.day,nullptr,10))) return true;
            }
            OxiDayRegistry::Append::Scope path{};
            path.mask = csv ? 2 : 1;
            strlcpy(path.source,r.source,sizeof(path.source));
            strlcpy(path.file,r.filename,sizeof(path.file));
            snprintf(path.day,sizeof(path.day),"%08u",unsigned(r.folder_date));
            Turn sd;
            return (rows.used<std::size(rows.data) || sd.acquire()) && rows.append(sd,scratch,&path,1);
        })) return false;
    }
    if (boot || edf_delta || clock_delta) {
        // Conversion (including logging invalid BINs) must not run on top
        // of the directory walk or while its sealed-path cursor is live.
        for (size_t i=observations; i<rows.count; ++i) {
            Scope path{};
            if (!load_scope(i,path)) return false;
            if (boot && i<candidates_end) {
                // The FAT differences at the tail are in sealed path order.
                size_t lo=candidates_end, hi=rows.count;
                bool covered=false;
                while (lo<hi) {
                    const size_t mid=lo+(hi-lo)/2;
                    Scope entry{};
                    if (!load_scope(mid,entry)) return false;
                    int cmp=strcmp(entry.source,path.source);
                    if (!cmp) cmp=strcmp(entry.day,path.day);
                    if (!cmp) cmp=strcmp(entry.file,path.file);
                    if (!cmp) { covered=true; break; }
                    if (cmp<0) lo=mid+1;
                    else hi=mid;
                }
                if (covered) continue;
            }
            if (path.mask==1 && scanning_source(path.source)) continue;
            if (!apply(path,path.mask == 2,boot)) return false;
        }
    }
    // Process an affected ring source as one batch. Do not replay all its
    // clock JSONs separately for every BIN selected by a prefix intent.
    for (size_t i=0; i<tx.forced.count; ++i) {
        const auto &path = tx.forced.p[i];
        if (boot && *path.file) continue;
        for (unsigned k=0; k<2; ++k) {
            if (check_ring_csv && !k && *path.day && scanning_source(path.source)) continue;
            if ((path.mask & (1u<<k)) && !apply(path,k,true)) return false;
        }
    }
    rings = live = s.replaces[0] = s.replaces[1] = false;
    return true;
}

void index_damaged(Identity archive, OxiDayRegistry::V6::Kind kind) {
    if (kind != OxiDayRegistry::V6::Kind{}) request_repair(archive,{kind,0});
}

static bool park_repair(Scan &s) {
    if (!s.ticket.archive || s.epoch != card_epoch() || s.files[0] != files_revision(FileScope::Oximetry) ||
        s.files[1] != files_revision(FileScope::LiveOximetry)) return false;
    bool warn = false;
    {
        std::lock_guard<std::mutex> lock(identity_mutex);
        for (auto &r : repairs) if (r.archive == s.ticket.archive && r.fault.kind == s.ticket.fault.kind &&
            r.fault.day == s.ticket.fault.day) {
            warn = !r.blocked;
            r.rings = s.files[0]; r.live = s.files[1]; r.blocked = true;
        }
    }
    if (warn) Log::logf(CAT_OXI, LOG_WARN, "Oximetry repair stopped (page %u, day %u); waiting for changed files\n",
                        unsigned(s.ticket.fault.kind),s.ticket.fault.day);
    return s.blocked = true;
}

bool note_scan_damage() {
    if (!staging) return false;
    auto &s = *staging;
    auto fault = s.append.failure();
    if (s.ticket.fault.rebuild() && park_repair(s)) return false;
    if (fault.kind == OxiDayRegistry::V6::Kind{} || !s.append.seal.archive) return false;
    if (s.ticket.archive && s.ticket.fault.kind == fault.kind && s.ticket.fault.day == fault.day) {
        if (fault.kind == OxiDayRegistry::V6::Kind::Recordings) {
            // The authoritative path walk and the staged edit still disagree.
            fault = {OxiDayRegistry::V6::Kind::PathIndex, 0};
        } else {
            park_repair(s);
            return false;
        }
    }
    const auto &seal = s.append.seal;
    if (request_repair({seal.archive, seal.root.generation, seal.root.generation},fault,true)) return true;
    staging->blocked = true;
    return false;
}

bool repair_blocked() { return staging && staging->blocked; }

bool repair_days(const Reparse &parse) {
    auto &s = *staging;
    const auto ticket = s.ticket;
    if (!ticket.archive) return true;
    OxiArchive::Turn sd;
    if (!sd.acquire()) return false;
    const bool ok = s.append.repair(sd, ticket.fault, [&](const OxiDayRegistry::V6::RecordingRow &row,
                                                           const VisitRecording &visit) {
        SdStorage::OximetryChange file{};
        strlcpy(file.source,row.source,sizeof(file.source));
        strlcpy(file.file,row.filename,sizeof(file.file));
        snprintf(file.day,sizeof(file.day),"%08u",unsigned(row.folder_date));
        return parse(file, row.type == OxiDayRegistry::V6::RecordingType::Live, visit);
    });
    if (!ok) park_repair(s);
    return ok;
}

bool retain_ring(const Recording &clock, bool &retained) {
    retained = false;
    if (!staging || !staging->previous || staging->cold) return true;
    auto &s = *staging;
    if (s.append.repairing.kind != OxiDayRegistry::V6::Kind{}) return true;
    if (*s.folders[0].file || s.catalog.revision != ring_clocks || s.zone != ring_zone) return true;
    OxiArchive::Turn sd;
    const OxiDayRegistry::V6::RecordingRow *prior = nullptr;
    if (!sd.acquire() || !s.append.reconcile(sd, 0, s.folders[0], &clock, &retained, &prior)) return false;
    if (retained || !prior) return true;
    // Only the raw sensor binding changed. Stage the sealed extents, not the BIN.
    Parts parts;
    parts.capacity_failed = s.capacity;
    if (!s.append.rebind_ring(sd, *prior, clock, parts)) return false;
    sd.end();
    retained = stage_recording(parts);
    return retained;
}

bool renamed_timestamp(const Recording &file, bool &mismatch) {
    mismatch = false;
    return !staging || staging->append.renamed_timestamp(file,mismatch);
}

bool removing_folder(const char *source, const char *day) {
    if (!staging) return false;
    const auto &ranges = staging->append.forced;
    for (size_t i = 0; i < ranges.count; ++i) {
        const auto &r = ranges.p[i];
        if (r.remove_tree && (r.mask & 1) && !strcasecmp(r.source,source) &&
            (!*r.day || !strcmp(r.day,day))) return true;
    }
    return false;
}

bool finish_scan(bool conversions_complete) {
    if (!staging) return false;
    auto &s = *staging;
    if (!conversions_complete) s.append.next.csv_rules=s.append.current.csv_rules;
    OxiArchive::Turn sd;
    if (!sd.acquire() ||
        card_epoch() != s.epoch ||
        s.files[0] != files_revision(FileScope::Oximetry) || s.files[1] != files_revision(FileScope::LiveOximetry)) return false;
    for (unsigned k = 0; k < 2; ++k) {
        if (!s.previous || !s.replaces[k]) continue;
        if (!*s.folders[k].file) {
            if (!s.append.reconcile(sd, k, s.folders[k], nullptr)) return false;
        } else if (!s.visited[k] && !s.append.erase(sd, s.folders[k])) return false;
    }
    if (!s.append.finish_usage(sd)) return false;
    sd.end();
    s.rings = false;
    for (size_t i = 0; i < s.append.usage.count; ++i) {
        const auto key = s.append.usage.p[i].binding;
        if (!key) continue;
        if (key > s.append.bindings.count) return false;
        s.rings = true;
        if (!s.aliases.add(s.append.bindings.p[key-1])) return no_capacity(s.capacity);
    }
    if (s.rings && s.catalog.revision != EdfCatalog::revision()) return false;
    if (!s.rings) s.append.next.edf_generation = s.append.current.edf_generation;
    if (s.rings && !s.windows_checked && s.catalog.ready &&
        ((s.catalog.entries && !s.append.next.edf_windows.generation) ||
         s.append.current.edf_generation != s.catalog.generation ||
         (s.replaces[0] && s.catalog.revision != ring_clocks))) {
        if (!s.append.clock_windows(s.catalog,nullptr)) return false;
    }
    for (size_t i = 0; i < s.append.bindings.count; ++i) {
        auto b = s.append.bindings.p[i];
        s.aliases.resolve(b);
        if (strcmp(b.device, s.append.bindings.p[i].device)) {
            s.append.bindings_dirty = true;
            s.append.bindings.p[i] = b;
        }
    }
    if (!s.append.finish_exports(s.cold || !s.previous)) return false;
    s.finished = true; s.capacity = s.append.capacity_failed = nullptr;
    return true;
}

bool scan_live(const SdStorage::OximetryChange &changed, bool *capacity_failed, const VisitRecording &visit,
               bool path_tree_order) {
    using namespace OxiArchive;
    Items<Name> sources;
    if (!names(OximetryCsv::Root, sources, true, OximetryCsv::live_source, capacity_failed)) return false;
    sort_sources(sources, path_tree_order);
    for (size_t i = 0; i < sources.count; ++i) {
        const auto source = sources.p[i].text;
        if (*changed.source && strcasecmp(source, changed.source)) continue;
        const auto root = std::string(OximetryCsv::Root) + "/" + source;
        if (!recording_days(root, changed.day, capacity_failed, [&](const char *date) {
            const auto directory = OximetryCsv::day_directory(root, date);
            Items<LiveFile> files;
            {
                Turn sd;
                if (!sd.acquire() || !entries(sd, directory, [&](const Reader::Entry &e) {
                    const std::string_view name(e.name);
                    if (e.directory || (*changed.file && strcasecmp(changed.file, e.name)) ||
                        !OximetryCsv::live_file(name) || name.substr(5, 8) != date) return true;
                    if (e.size > UINT32_MAX) return true;
                    LiveFile file{{}, e.fdate, e.ftime, uint32_t(e.size)};
                    return strlcpy(file.text, e.name, sizeof(file.text)) < sizeof(file.text) &&
                           files.push(file, capacity_failed);
                })) return false;
            }
            sort_names(files);
            for (size_t f = 0; f < files.count; ++f) {
                const auto path = directory + "/" + files.p[f].text;
                if (staging && path_tree_order && !staging->cold && !*changed.file) {
                    auto &s = *staging;
                    Recording entry{};
                    entry.size = files.p[f].size;
                    entry.fdate = files.p[f].fdate;
                    entry.ftime = files.p[f].ftime;
                    strlcpy(entry.source, source, sizeof(entry.source));
                    strlcpy(entry.path, path.c_str(), sizeof(entry.path));
                    // A coalesced live overwrite can keep both FAT fields.
                    // Unlike a BIN it has no replacement marker.
                    if (!s.invalidates[1] || outside(entry, s.folders[1])) {
                        Turn sd;
                        bool retained;
                        if (!sd.acquire() || !s.append.reconcile(sd, 1, changed, &entry, &retained)) return false;
                        if (retained) continue;
                    }
                }
                Parts part;
                part.capacity_failed = capacity_failed;
                if (!live_file_parts(source, path, files.p[f], part) ||
                    !visit(part)) return false;
            }
            return true;
        })) return false;
    }
    return true;
}

static Identity current_identity() {
    return published_epoch == card_epoch() ? published : Identity{};
}

Identity identity() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    return current_identity();
}

bool needs_catalog() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    return !current_identity().id || uses_ring_clock;
}

bool export_changes(OxiExport::View &out) {
    std::lock_guard<std::mutex> lock(identity_mutex);
    const auto archive=current_identity();
    out={};
    if (!archive.id || !report_directory || (uses_ring_clock && published_clocks!=EdfCatalog::revision()) ||
        published_rings!=files_revision(FileScope::Oximetry) || published_live!=files_revision(FileScope::LiveOximetry) ||
        published_exports!=files_revision(FileScope::OximetryExport)) return false;
    out.archive=archive.id; out.generation=archive.sequence; out.changes=report_directory->export_changes;
    return out.changes.format==1 && out.changes.count<=OxiExport::Changes::Limit;
}

Identity export_identity() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    const auto archive = current_identity();
    return archive.id && (!uses_ring_clock || published_clocks == EdfCatalog::revision()) &&
        published_rings == files_revision(FileScope::Oximetry) &&
        published_live == files_revision(FileScope::LiveOximetry) ? archive : Identity{};
}

uint16_t recorded_ring_number(const char *source, uint32_t binding) {
    std::lock_guard<std::mutex> lock(identity_mutex);
    for (size_t i = 0; i < sealed_sources.count; ++i) {
        const auto &u = sealed_sources.p[i];
        if (u.binding == binding && !strcmp(u.source, source)) return u.ring_number;
    }
    return 0;
}

uint32_t revision() { return identity().version; }

RegistryTurn rebuild_days(const SdStorage::Session &sd) {
    if (!staging) return identity().id ? RegistryTurn::Done : RegistryTurn::Failed;
    auto &s = *staging;
    if (!s.finished || s.epoch != card_epoch() || (s.rings && s.catalog.revision != EdfCatalog::revision()) ||
        s.files[0] != files_revision(FileScope::Oximetry) || s.files[1] != files_revision(FileScope::LiveOximetry))
        return RegistryTurn::Failed;
    const auto result = s.append.commit(sd, s.files[0], s.files[1], s.rings ? &s.catalog.revision : nullptr, last_sealed)
        ? RegistryTurn::Done : RegistryTurn::Failed;
    if (result == RegistryTurn::Failed && park_repair(s)) {
        staging.reset();
        return RegistryTurn::Parked;
    }
    if (result == RegistryTurn::Done) {
        ring_files = s.files[0]; live_files = s.files[1]; ring_clocks = s.catalog.revision; ring_samples = s.samples;
        ring_zone = std::move(s.zone);
        const bool update_sources = s.cold || s.append.recount || last_sealed.sequence != s.append.current.version ||
                                    s.append.repairing.kind == OxiDayRegistry::V6::Kind::Recordings;
        if (update_sources) {
            OxiSources::ArchiveUpdate choices;
            for (size_t i = 0; i < s.append.usage.count; ++i) {
                auto &u = s.append.usage.p[i];
                const auto *b = u.binding ? &s.append.bindings.p[u.binding-1] : nullptr;
                const char *peer = !b ? u.source : *b->peer ? b->peer : s.aliases.archive_peer.lookup(b->source);
                const char *serial = s.aliases.serial_for(b ? b->serial : "", peer);
                u.ring_number = OxiSources::serial_number(serial);
                choices.recording(b ? b->device : u.source, b ? b->serial : "", u.newest);
            }
        }
        {
            std::lock_guard<std::mutex> state(identity_mutex);
            if (update_sources) sealed_sources.swap(s.append.usage);
            published_epoch = s.epoch;
            published_rings = ring_files; published_live = live_files;
            published_samples = ring_samples;
            published_exports = s.append.export_files;
            published_export_unknown = s.append.export_unknown;
            published_clocks = ring_clocks;
            static_cast<OxiDayRegistry::V6::Root &>(*report_directory) =
                s.append.current.version == last_sealed.sequence ? s.append.current : s.append.next;
            report_directory->export_changes = s.append.export_changes;
            for (auto &r : repairs)
                if (r.archive == s.ticket.archive && r.fault.day == s.append.repairing.day &&
                    r.fault.kind == s.append.repairing.kind) r = {};
            uses_ring_clock = s.rings;
            published = last_sealed;
        }
        TaskCoordination::changed();
#ifdef AB_OXI_RESTART_PROBE
        if (auto *p = OxiRestartProbe::current()) p->confirmed = true;
#endif
        staging.reset();
        if (!OxiDayRegistry::clear_scratch(sd))
            Log::logf(CAT_OXI, LOG_WARN, "Could not remove temporary archive scan files\n");
    }
    return result;
}

bool days(const SdStorage::Session &sd, aircannect::LargeTextBuffer &out, Identity &archive, uint16_t focus, CalendarWindow *window) {
    archive = identity();
    if (!archive.id) return true;
    const auto prefix = out.length();
    char text[96];
    snprintf(text, sizeof(text), ",\"archive_id\":\"%llu\",\"archive\":%u,\"oximetry_days\":[",
             (unsigned long long)archive.id, unsigned(archive.version));
    out += text;
    bool comma = false;
    const auto append_day = [&](unsigned day) {
        const int n = snprintf(text, sizeof(text), "%s%u", comma ? "," : "", day);
        comma = true;
        return out.append(text, n);
    };
    CalendarWindow bounds = window ? *window : CalendarWindow{};
    uint16_t nearby[3] = {}; // Previous, selected, next in ascending month order.
    for (unsigned i = 0;; ++i) {
        OxiDayRegistry::V6::MonthEntry month;
        {
            std::lock_guard<std::mutex> lock(identity_mutex);
            const auto now = current_identity();
            if (!report_directory || now.id != archive.id || now.sequence != archive.sequence) {
                out.truncate(prefix);
                return sd.valid() && !out.overflowed();
            }
            if (i == report_directory->month_count) break;
            month = report_directory->months[window ? report_directory->month_count - 1 - i : i];
        }
        const auto first = Air10Clock::civil_seconds({1970 + month.number / 12, 1 + month.number % 12, 1, 0, 0, 0}) / 86400;
        uint32_t occupied = month.occupied_days;
        if (const auto before = sd.report_before())
            occupied &= (1u << std::clamp(int(before) - int(first), 0, 31)) - 1;
        if (!occupied) continue;
        if (window) {
            // Newest month first so a zero focus resolves before emitting any dates.
            const uint16_t last = first + 31 - __builtin_clz(occupied);
            const uint16_t earliest = first + __builtin_ctz(occupied);
            bounds.newest = std::max(bounds.newest, last);
            if (!bounds.oldest || earliest < bounds.oldest) bounds.oldest = earliest;
            const int end = focus ? focus : bounds.newest;
            const int start = end - bounds.span + 1;
            const uint32_t before = occupied & ((1u << std::clamp(start - int(first), 0, 31)) - 1);
            if (before) bounds.previous = std::max<uint16_t>(bounds.previous, first + 31 - __builtin_clz(before));
            if (earliest > end || last < start) continue;
            const uint32_t through = (1u << std::clamp(end - int(first) + 1, 0, 31)) - 1;
            for (auto bits = occupied & through & ~before; bits;) {
                const auto bit = 31 - __builtin_clz(bits);
                if (!append_day(first + bit)) return false;
                bits ^= 1u << bit;
            }
            continue;
        }
        if (focus != UINT16_MAX) {
            if (!focus) {
                const auto newest = 31 - __builtin_clz(occupied);
                const auto older = occupied ^ (1u << newest);
                nearby[0] = older ? first + 31 - __builtin_clz(older) : nearby[1];
                nearby[1] = first + newest;
                continue;
            }
            const int offset = int(focus) - int(first);
            const uint32_t lower = (1u << std::clamp(offset, 0, 31)) - 1;
            const uint32_t selected = offset >= 0 && offset < 31 ? 1u << offset : 0;
            const uint32_t before = occupied & lower;
            const uint32_t after = occupied & ~(lower | selected);
            if (before) nearby[0] = first + 31 - __builtin_clz(before);
            if (occupied & selected) nearby[1] = focus;
            if (after && !nearby[2]) nearby[2] = first + __builtin_ctz(after);
            continue;
        }
        for (auto bits = occupied; bits; bits &= bits-1) {
            if (!append_day(first + __builtin_ctz(bits))) return false;
        }
    }
    if (window) *window = bounds;
    for (auto day : nearby) if (day && !append_day(day)) return false;
    return out.append("]");
}

// Zero continues the sealed day's walk; a nonzero result stops it.
template<class Visit>
static int visit_day(const SdStorage::Session &sd, Identity archive, uint16_t day, uint32_t id, Visit visit) {
    auto failed = [&]() {
        const auto now = identity();
        return now.id == archive.id && now.version == archive.version ? 503 : 409;
    };
    using namespace OxiDayRegistry;
    unsigned date;
    const auto number = ReportDay::month_number(day, date);
    V6::DayReader::MonthView month{};
    V6::Ref bindings;
    {
        std::lock_guard<std::mutex> lock(identity_mutex);
        const auto now = current_identity();
        if (!report_directory || now.id != archive.id || now.sequence != archive.sequence) return 409;
        const auto *entry = report_directory->month(number);
        if (!entry) return 0;
        month = {now.sequence, *entry};
        bindings = report_directory->bindings;
    }
    auto *memory = aircannect::Memory::alloc_large(sizeof(ReportDay), false);
    if (!memory) return 503;
    static_assert(std::is_trivially_destructible_v<ReportDay>);
    std::unique_ptr<ReportDay, decltype(&aircannect::Memory::free)> reader(new (memory) ReportDay{}, aircannect::Memory::free);
    for (;;) {
        Part part;
        const auto result = reader->read(sd, month, bindings, date, day, id, part);
        if (result == V6::DayReader::Lookup::Missing) return 0;
        if (result == V6::DayReader::Lookup::Error) {
            request_repair(archive, reader->damage);
            return failed();
        }
        const int code = visit(part);
        if (code || id) return code;
    }
}

static int select_block(const SdStorage::Session &sd, Identity archive, uint16_t day, uint32_t id,
                        uint32_t version, Part &chosen) {
    const int code = visit_day(sd, archive, day, id, [&](const Part &p) {
        if (p.id != id) return 0;
        if (version != archive.version && version != p.version) return 409;
        chosen = p;
        return 200;
    });
    return code ? code : (version == archive.version ? 404 : 409);
}

static int manifest(const SdStorage::Session &sd, Identity archive, uint16_t day,
                    aircannect::LargeTextBuffer &out) {
    if (!out.append("{\"parts\":[")) return 503;
    const auto begin = out.length();
    const int code = visit_day(sd, archive, day, 0, [&](const Part &p) {
        char entry[272];
        const char *file = strrchr(p.path, '/');
        if (!file) return 503;
        const int n = snprintf(entry, sizeof(entry),
            "{\"id\":%u,\"version\":%u,\"device\":\"%s\",\"recording\":\"%s/%s\","
            "\"start\":%lld,\"end\":%lld,\"step\":%u,\"hold_ms\":%u}",
            unsigned(p.id), unsigned(p.version), p.stride ? p.device : p.source, p.source, file + 1,
            (long long)p.start, (long long)p.end, unsigned(p.step), unsigned(p.hold_ms));
        if (n < 0 || size_t(n) >= sizeof(entry)) return 503;
        return (out.length() == begin || out.append(",")) && out.append(entry, n) ? 0 : 503;
    });
    if (code) return code;
    return out.append("]}") ? 200 : 503;
}

int read(const SdStorage::Session &sd, uint16_t day, uint32_t version, uint32_t part, bool raw,
         aircannect::LargeTextBuffer &out, uint64_t archive_id) {
    Part chosen;
    uint32_t samples_revision = 0, lfiles = 0;
    uint64_t applied = 0;
    Identity seen;
    out.clear();
    {
        std::lock_guard<std::mutex> lock(identity_mutex);
        seen = current_identity();
        if (!seen.id || seen.id != archive_id || (!part && version != seen.version)) return 409;
        samples_revision = published_samples;
        lfiles = published_live;
        applied = report_directory->applied_intent;
    }
    if (!part) return manifest(sd, seen, day, out);
    const int code = select_block(sd, seen, day, part, version, chosen);
    if (code != 200) return code;
    const auto current = [&]() {
        const auto scope = chosen.stride ? FileScope::RingSamples : FileScope::LiveOximetry;
        const auto files = chosen.stride ? samples_revision : lfiles;
        if (files == files_revision(scope)) return true;
        return sd.run([&](fs::FS &fs) {
            uint64_t tail;
            bool unaffected = true;
            const auto state = OxiIntent::since(fs,applied,tail,[&](const OxiIntent::Entry &e) {
                for (const auto *path : {e.path,e.destination})
                    if (*path && (oximetry_scope_mask(path) & (chosen.stride ? 1u : 2u)) &&
                        !outside(chosen,oximetry_folder(path))) unaffected = false;
                return unaffected;
            });
            return state == OxiIntent::Replay::Exact && tail != applied && unaffected;
        });
    };
    if (!current()) return 409;
    if (!samples(sd, chosen, raw, out)) {
        out.clear();
        return current() ? 422 : 409;
    }
    if (!sd.valid() || !current()) { out.clear(); return 409; }
    const auto archive = identity();
    if (archive.id != archive_id) { out.clear(); return 409; }
    if (seen.version == archive.version) return 200;
    const auto original = chosen.version;
    if (select_block(sd, archive, day, part, original, chosen) == 200 && chosen.version == original) return 200;
    out.clear();
    return 409;
}
}
namespace OxiExport { bool changes(View &out) { return ReportOximetry::export_changes(out); } }
#endif

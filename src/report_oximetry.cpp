#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "report_oximetry.h"
#include "oxi_day_registry.h"
#include "edf_catalog.h"
#include "oxi_sources.h"
#include "oximetry_csv.h"
#include "oxi_ble_measurement.h"
#include "ring_bin_layout.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <mutex>
#include <memory>

namespace ReportOximetry {
namespace {
using namespace OxiArchive;
constexpr uint16_t JitterMs = 200, DefaultHold = 1000 + JitterMs;
constexpr uint32_t LiveBlock = 96 * 1024;
Parts ring_index, live_index;
uint32_t ring_files = 0, live_files = 0, ring_clocks = 0;
bool rings_loaded = false, live_loaded = false;
std::mutex index_mutex;
uint32_t generation = 0; // ring_csv's scan revision, independent of the public archive version.
std::mutex identity_mutex;
Identity published;
uint64_t published_epoch = 0;
uint32_t published_rings = 0, published_live = 0;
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

uint16_t live_hold(const char *source, std::string_view header, char *prefix_rows) {
    if (!strcmp(source, "udp")) return DefaultHold;
    constexpr auto slow = OxiBleMeasurement::ViatomPollMs;
    const auto pos = header.find(" PollMs=");
    if (pos != header.npos) {
        const auto field = header.substr(pos + 8);
        uint16_t period = 0;
        auto end = field.data() + field.size();
        const auto parsed = std::from_chars(field.data(), end, period);
        return parsed.ec == std::errc{} && (parsed.ptr == end || *parsed.ptr == ' ') && period == slow
            ? slow + JitterMs : DefaultHold;
    }
    // Untagged v3: only ring live rows have motion. A single missing
    // one-second reading is not evidence of a two-second polling period.
    int64_t last = 0;
    unsigned rows = 0;
    while (auto *end = strstr(prefix_rows, "\r\n")) {
        *end = 0;
        Row r;
        if (!csv_row(prefix_rows, r) || r.values[2] < 0 ||
            (rows && (r.utc - last < slow - JitterMs || r.utc - last > slow + JitterMs)))
            return DefaultHold;
        last = r.utc;
        ++rows;
        prefix_rows = end + 2;
    }
    return rows >= 3 ? slow + JitterMs : DefaultHold;
}

bool live_file_parts(const char *source, const std::string &path, const char *id, Parts &parts) {
    Turn sd;
    Reader in;
    if (!sd.acquire() || !in.open(sd, path.c_str())) return false;
    if (in.size() > UINT32_MAX) return true;
    char buf[512]{};
    const auto size = uint32_t(in.size());
    const auto n = std::min<size_t>(size, sizeof(buf) - 1);
    if (!n) return true;
    if (!in.read_at(0, reinterpret_cast<uint8_t *>(buf), n)) return false;
    const auto signature = std::string("# Source=") + source + "/" + id + " Version=3 OffsetSeconds=";
    const auto eol = strstr(buf, "\r\n");
    if (!eol || strncmp(buf, signature.c_str(), signature.size()) ||
        strncmp(eol + 2, OximetryCsv::Columns, sizeof(OximetryCsv::Columns) - 1))
        return true;
    Part part;
    const auto parsed = std::from_chars(buf + signature.size(), eol, part.offset);
    if (parsed.ec != std::errc{} || parsed.ptr == eol || *parsed.ptr != ' ' ||
        part.offset < -3155760000LL || part.offset > 3155760000LL)
        return true;
    strlcpy(part.path, path.c_str(), sizeof(part.path));
    strlcpy(part.source, source, sizeof(part.source));
    part.size = size;
    part.first = (eol - buf) + 2 + sizeof(OximetryCsv::Columns) - 1;
    part.hold_ms = live_hold(source, {buf, size_t(eol - buf)}, buf + part.first);
    const auto initial = parts.count;
    const auto files = parts.recordings.count;
    while (part.first < size) {
        const uint32_t cut = part.first + std::min(LiveBlock, size - part.first);
        const auto tail = std::min<uint32_t>(cut - part.first, 240);
        if (!in.read_at(cut - tail, reinterpret_cast<uint8_t *>(buf), tail)) return false;
        std::string_view lines(buf, tail);
        const auto end = lines.rfind("\r\n");
        if (end == lines.npos || (cut == size && end + 2 != tail)) break;
        const auto prev = lines.substr(0, end).rfind('\n');
        if (prev == lines.npos && cut - tail != part.first) break;
        buf[end] = 0;
        Row last, first;
        if (!csv_row(buf + (prev == lines.npos ? 0 : prev + 1), last)) break;
        part.bytes = cut - tail + end + 2 - part.first;
        auto prefix = std::min<uint32_t>(part.bytes, 112);
        if (!in.read_at(part.first, reinterpret_cast<uint8_t *>(buf), prefix)) return false;
        buf[prefix] = 0;
        auto *nl = strstr(buf, "\r\n");
        if (!nl) break;
        *nl = 0;
        if (!csv_row(buf, first) || first.utc > last.utc) break;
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
    }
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

bool resolve(Parts &rings) {
    Links archive_peer, serial_peer, peer_serial;
    for (size_t i = 0; i < rings.recordings.count; ++i) {
        const auto &r = rings.recordings.p[i];
        if (!archive_peer.link(r.source, r.peer) || !serial_peer.link(r.serial, r.peer) ||
            !peer_serial.link(r.peer, r.serial))
            return false;
    }
    for (size_t i = 0; i < rings.recordings.count; ++i) {
        auto &r = rings.recordings.p[i];
        const auto peer = *r.peer ? r.peer : archive_peer.lookup(r.source);
        const auto serial = *r.serial ? r.serial : peer_serial.lookup(peer);
        const auto bound = serial_peer.lookup(serial);
        const auto match =
            *serial ? (*bound && !strcmp(peer_serial.lookup(bound), serial) ? bound : "") : peer;
        snprintf(r.device, sizeof(r.device), "%s%s", *match ? "" : "ring:",
                 *match    ? match
                 : *serial ? serial
                           : r.source);
    }
    return true;
}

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

bool Parts::push(const Part &part) {
    if (!recordings.count || strcmp(recordings.p[recordings.count - 1].path, part.path)) {
        if (!recordings.push(part, capacity_failed)) return false;
        if (!part.stride) recordings.p[recordings.count - 1].utc_start_ms = part.start - part.offset * 1000;
    }
    Extent extent = part;
    extent.recording = recordings.count - 1;
    return Items<Extent>::push(extent, capacity_failed);
}

void Parts::swap_storage(Parts &other) {
    auto swap_items = [](auto &a, auto &b) {
        std::swap(a.p, b.p);
        std::swap(a.count, b.count);
        std::swap(a.capacity, b.capacity);
    };
    swap_items(*this, other);
    swap_items(recordings, other.recordings);
}

bool release_indexes() {
    Parts old_rings, old_live;
    std::lock_guard<std::mutex> lock(index_mutex);
    ring_index.swap_storage(old_rings);
    live_index.swap_storage(old_live);
    rings_loaded = live_loaded = false;
    std::lock_guard<std::mutex> state(identity_mutex);
    published = {};
    return old_rings.capacity || old_live.capacity || old_rings.recordings.capacity || old_live.recordings.capacity;
}

static bool outside(const Recording &rec, const SdStorage::OximetryFolder &folder) {
    if (!*folder.source) return false;
    if (strcasecmp(folder.source, rec.source)) return true;
    const auto *day = rec.path + sizeof(OximetryCsv::Root) + strlen(rec.source) + 1;
    return *folder.day && strncmp(folder.day, day, 8);
}

bool retain_other_folders(bool live, Parts &out, SdStorage::OximetryFolder &changed) {
    std::lock_guard<std::mutex> lock(index_mutex);
    if (!(live ? live_loaded : rings_loaded)) return true;
    if (!live && ring_clocks != EdfCatalog::revision()) return true;
    changed = SdStorage::oximetry_changes(live ? FileScope::LiveOximetry : FileScope::Oximetry,
                                          live ? live_files : ring_files);
    if (!*changed.source) return true;
    const auto &old = live ? live_index : ring_index;
    for (size_t i = 0; i < old.count; ++i) {
        const auto &rec = old.recordings.p[old.p[i].recording];
        if (outside(rec, changed) && !out.push(old.at(i))) return false;
    }
    return true;
}

bool live_parts(Parts &out, const SdStorage::OximetryFolder &changed) {
    using namespace OxiArchive;
    Items<Name> sources;
    if (!names(OximetryCsv::Root, sources, true, OximetryCsv::live_source, out.capacity_failed)) return false;
    for (size_t i = 0; i < sources.count; ++i) {
        const auto source = sources.p[i].text;
        if (*changed.source && strcasecmp(source, changed.source)) continue;
        const auto root = std::string(OximetryCsv::Root) + "/" + source;
        Items<Name> days;
        if (!recording_days(root, changed.day, days, out.capacity_failed)) return false;
        for (size_t d = 0; d < days.count; ++d) {
            const auto directory = root + "/" + days.p[d].text;
            struct Filename {
                char text[41];
            };
            Items<Filename> files;
            if (!names(directory, files, false, [&](auto n) {
                    return OximetryCsv::live_file(n) && n.substr(5, 8) == days.p[d].text;
                }, out.capacity_failed))
                return false;
            for (size_t f = 0; f < files.count; ++f)
                if (!live_file_parts(source, directory + "/" + files.p[f].text, files.p[f].text, out))
                    return false;
        }
    }
    return true;
}

bool publish(Parts &rings, bool replace_rings, Parts &live, bool replace_live, uint32_t rfiles,
             uint32_t lfiles, uint32_t clocks) {
    if (replace_rings && !resolve(rings)) return OxiArchive::no_capacity(rings.capacity_failed);
    std::lock_guard<std::mutex> lock(index_mutex);
    auto order = [](const Parts &a, const Extent &p, const Parts &b, const Extent &q) {
        int cmp = strcmp(a.recordings.p[p.recording].path, b.recordings.p[q.recording].path);
        return cmp ? cmp < 0 : p.first < q.first;
    };
    for (Parts *parts : {&rings, &live}) {
        auto &src = *parts;
        if (src.count > 1)
            std::sort(src.p, src.p + src.count, [&](auto &p, auto &q) { return order(src, p, src, q); });
    }
    auto index_ids = [&](const Parts &dst, Parts &src, FileScope scope, uint32_t before, uint32_t after) {
        const auto folder = before != after ? SdStorage::oximetry_changes(scope, before) : SdStorage::OximetryFolder{};
        size_t k = 0;
        for (size_t i = 0; i < src.count; ++i) {
            auto &p = src.p[i];
            if (p.local_id) continue; // Outside the changed directory.
            if (before == after || outside(src.recordings.p[p.recording], folder)) {
                while (k < dst.count && order(dst, dst.p[k], src, p)) ++k;
                if (k < dst.count && !order(src, p, dst, dst.p[k])) {
                    const auto &q = dst.p[k];
                    const auto &a = src.recordings.p[p.recording], &b = dst.recordings.p[q.recording];
                    if (p.start == q.start && p.end == q.end && p.bytes == q.bytes && a.offset == b.offset &&
                        a.step == b.step && a.hold_ms == b.hold_ms && a.stride == b.stride &&
                        a.utc_start_ms == b.utc_start_ms && a.size == b.size) {
                        p.local_id = q.local_id;
                        continue;
                    }
                }
            }
            if (!++last_part_id) ++last_part_id;
            p.local_id = last_part_id;
        }
        return true;
    };
    if ((replace_rings && !index_ids(ring_index, rings, FileScope::Oximetry, ring_files, rfiles)) ||
        (replace_live && !index_ids(live_index, live, FileScope::LiveOximetry, live_files, lfiles))) return false;
    auto different = [](const Parts &a, const Parts &b) {
        if (a.count != b.count || a.recordings.count != b.recordings.count) return true;
        for (size_t i = 0; i < a.count; ++i) {
            const auto &p = a.p[i], &q = b.p[i];
            if (p.local_id != q.local_id) return true;
            const auto &r = a.recordings.p[p.recording], &s = b.recordings.p[q.recording];
            if (strcmp(r.device, s.device) || strcmp(r.peer, s.peer) || strcmp(r.serial, s.serial))
                return true;
        }
        return false;
    };
    const bool changed =
        (replace_rings && (!rings_loaded || different(ring_index, rings) || ring_files != rfiles)) ||
        (replace_live && (!live_loaded || different(live_index, live) || live_files != lfiles));
    if (replace_rings) ring_clocks = clocks;
    if (!changed) {
        std::lock_guard<std::mutex> state(identity_mutex);
        published_clocks = ring_clocks;
        return true;
    }
    {
        std::lock_guard<std::mutex> state(identity_mutex);
        published = {};
    }
    if (replace_rings) {
        ring_index.swap_storage(rings);
        ring_files = rfiles;
        rings_loaded = true;
    }
    if (replace_live) {
        live_index.swap_storage(live);
        live_files = lfiles;
        live_loaded = true;
    }
    OxiSources::ArchiveUpdate sources;
    for (auto *list : {&ring_index, &live_index}) {
        for (size_t i = 0; i < list->recordings.count; ++i) {
            const auto &r = list->recordings.p[i];
            sources.recording(r.stride ? r.device : r.source, r.serial, r.utc_start_ms);
        }
    }
    if (!++generation) ++generation;
    return true;
}

Identity identity() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    return published.id && (!uses_ring_clock || published_clocks == EdfCatalog::revision()) &&
        published_epoch == card_epoch() && published_rings == files_revision(FileScope::Oximetry) &&
        published_live == files_revision(FileScope::LiveOximetry) ? published : Identity{};
}

uint32_t revision() { return identity().version; }

RegistryTurn rebuild_days(const SdStorage::Session &sd) {
    static OxiDayRegistry::Build cursor;
    // No lock across SD I/O: only the caller, ring_csv, can replace either
    // table. HTTP and export only read them. Never commit a partial scan.
    if (!rings_loaded || !live_loaded || (ring_index.count && ring_clocks != EdfCatalog::revision()) ||
        ring_files != files_revision(FileScope::Oximetry) ||
        live_files != files_revision(FileScope::LiveOximetry)) return RegistryTurn::Failed;
    {
        std::lock_guard<std::mutex> lock(index_mutex);
        if (identity().id) return RegistryTurn::Done;
        std::lock_guard<std::mutex> state(identity_mutex);
        published = {};
    }
    const auto result = cursor.step(sd, generation, ring_index, live_index, ring_files, live_files);
    if (result == RegistryTurn::Done) {
        std::lock_guard<std::mutex> lock(index_mutex);
        std::lock_guard<std::mutex> state(identity_mutex);
        published_epoch = cursor.epoch;
        published_rings = ring_files;
        published_live = live_files;
        published_clocks = ring_clocks;
        uses_ring_clock = ring_index.count != 0;
        published = {cursor.archive_id, cursor.archive_version};
    }
    return result;
}

bool originals(Items<Original> &out, bool &ready) {
    std::lock_guard<std::mutex> lock(index_mutex);
    ready = rings_loaded && live_loaded && ring_files == files_revision(FileScope::Oximetry) &&
            live_files == files_revision(FileScope::LiveOximetry);
    if (!ready) return true;
    for (const auto *list : {&ring_index, &live_index}) {
        uint32_t previous = UINT32_MAX;
        for (size_t i = 0; i < list->count; ++i) {
            const auto &p = list->p[i];
            const auto &r = list->recordings.p[p.recording];
            if (p.recording != previous) {
                Original o;
                o.live = !r.stride;
                strlcpy(o.source, r.source, sizeof(o.source));
                strlcpy(o.device, o.live ? r.source : r.device, sizeof(o.device));
                strlcpy(o.serial, r.serial, sizeof(o.serial));
                const char *name = strrchr(r.path, '/') + 1;
                strlcpy(o.name, name, sizeof(o.name));
                if (!o.live) strcpy(o.name + strlen(o.name) - 3, "csv");
                o.start = o.end = r.utc_start_ms;
                if (!out.push(o)) return false;
                previous = p.recording;
            }
            auto &o = out.p[out.count - 1];
            // Display freshness does not extend the interval matched by SleepHQ.
            o.end = o.live ? p.end - r.offset * 1000 - (r.hold_ms - DefaultHold) : o.end + p.end - p.start;
        }
    }
    return true;
}

bool days(const SdStorage::Session &sd, aircannect::LargeTextBuffer &out, Identity &archive) {
    archive = identity();
    if (!archive.id) return true;
    OxiDayRegistry::View view;
    uint8_t groups[32], dates[32];
    if (!view.open(sd, archive) || !view.groups(sd, groups)) return sd.valid();
    const auto prefix = out.length();
    char text[96];
    snprintf(text, sizeof(text), ",\"archive_id\":\"%llu\",\"archive\":%u,\"oximetry_days\":[",
             (unsigned long long)archive.id, unsigned(archive.version));
    out += text;
    bool comma = false;
    for (unsigned g = 0; g < 256; ++g) {
        if (!(groups[g / 8] & (1u << (g % 8)))) continue;
        if (!view.dates(sd, g, dates)) {
            // Never send dates from a partial archive or discard the CPAP calendar.
            out.truncate(prefix);
            return sd.valid() && !out.overflowed();
        }
        for (unsigned d = 0; d < 256; ++d) {
            if (!(dates[d / 8] & (1u << (d % 8)))) continue;
            const int n = snprintf(text, sizeof(text), "%s%u", comma ? "," : "", g * 256 + d);
            if (!out.append(text, n)) return false;
            comma = true;
        }
    }
    return out.append("]");
}

// Visit backwards in bank order. Zero continues the walk; a nonzero result stops it.
template<class Visit>
static int visit_day(const SdStorage::Session &sd, Identity archive, uint16_t day, Visit visit) {
    OxiDayRegistry::View view;
    auto failed = [&]() {
        const auto now = identity();
        return now.id == archive.id && now.version == archive.version ? 503 : 409;
    };
    if (!view.open(sd, archive)) return failed();
    using Page = OxiDayRegistry::Page;
    static_assert(sizeof(Page) <= 3 * 1024);
    void *memory = aircannect::Memory::alloc_large(sizeof(Page));
    if (!memory) return 503;
    static_assert(std::is_trivially_destructible_v<Page>);
    std::unique_ptr<Page, decltype(&aircannect::Memory::free)> page(new (memory) Page{}, aircannect::Memory::free);
    do {
        if (!view.page(sd, day, page->previous, *page)) return failed();
        for (unsigned i = page->count; i--;) {
            const int code = visit(page->rows[i]);
            if (code) return code;
        }
    } while (page->previous);
    return 0;
}

static int select_block(const SdStorage::Session &sd, Identity archive, uint16_t day, uint32_t id,
                        uint32_t version, Part &chosen) {
    const int code = visit_day(sd, archive, day, [&](const Part &p) {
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
    const int code = visit_day(sd, archive, day, [&](const Part &p) {
        char entry[272];
        const char *file = strrchr(p.path, '/');
        if (!file) return 503;
        const int n = snprintf(entry, sizeof(entry),
            "{\"id\":%u,\"version\":%u,\"device\":\"%s\",\"recording\":\"%s/%s\","
            "\"start\":%lld,\"end\":%lld,\"step\":%u,\"hold_ms\":%u}",
            unsigned(p.id), unsigned(p.version), p.stride ? p.device : p.source, p.source, file + 1,
            (long long)p.start, (long long)p.end, unsigned(p.step), unsigned(p.hold_ms));
        if (n < 0 || size_t(n) >= sizeof(entry)) return 503;
        // The bank links pages backwards. Two in-place reversals preserve wire
        // order with one SD pass and without storing a list of page offsets.
        std::reverse(entry, entry + n);
        return (out.length() == begin || out.append(",")) && out.append(entry, n) ? 0 : 503;
    });
    if (code) return code;
    out.reverse_suffix(begin);
    return out.append("]}") ? 200 : 503;
}

int read(const SdStorage::Session &sd, uint16_t day, uint32_t version, uint32_t part, bool raw,
         aircannect::LargeTextBuffer &out, uint64_t archive_id) {
    Part chosen;
    uint32_t rfiles = 0, lfiles = 0;
    Identity seen;
    out.clear();
    {
        std::lock_guard<std::mutex> lock(index_mutex);
        seen = identity();
        if (!seen.id || seen.id != archive_id || (!part && version != seen.version)) return 409;
        rfiles = ring_files;
        lfiles = live_files;
    }
    if (!part) return manifest(sd, seen, day, out);
    const int code = select_block(sd, seen, day, part, version, chosen);
    if (code != 200) return code;
    const auto current = [&]() {
        const auto scope = chosen.stride ? FileScope::Oximetry : FileScope::LiveOximetry;
        const auto files = chosen.stride ? rfiles : lfiles;
        return files == files_revision(scope) || outside(chosen, SdStorage::oximetry_changes(scope, files));
    };
    if (!current()) return 409;
    if (!samples(sd, chosen, raw, out)) return 422;
    if (!sd.valid() || !current()) return 409;
    const auto archive = identity();
    if (archive.id != archive_id) return 409;
    if (seen.version == archive.version) return 200;
    const auto original = chosen.version;
    return select_block(sd, archive, day, part, original, chosen) == 200 &&
        chosen.version == original ? 200 : 409;
}
}
#endif

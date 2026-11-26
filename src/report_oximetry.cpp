#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "report_oximetry.h"
#include "oxi_day_registry.h"
#include "debug_log.h"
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
constexpr uint16_t JitterMs = 200;
constexpr uint32_t LiveBlock = 96 * 1024;
uint32_t ring_files = 0, live_files = 0, ring_clocks = 0, ring_samples = 0;
uint32_t generation = 0; // ring_csv's scan revision, independent of the public archive version.
std::mutex identity_mutex;
Identity published;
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

struct Identities {
    Links archive_peer, serial_peer, peer_serial;
    bool add(const Recording &r) {
        return archive_peer.link(r.source, r.peer) && serial_peer.link(r.serial, r.peer) &&
               peer_serial.link(r.peer, r.serial);
    }
    void resolve(Recording &r) const {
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
using OxiDayRegistry::Scratch;
using OxiDayRegistry::ScanPage;

bool outside(const Recording &rec, const SdStorage::OximetryChange &folder) {
    if (!*folder.source) return false;
    if (strcasecmp(folder.source, rec.source)) return true;
    const char *name = strrchr(rec.path, '/');
    if (!*folder.day || !name) return false;
    return size_t(name - rec.path) < 9 || strncmp(folder.day, name - 8, 8) ||
           (*folder.file && strcasecmp(name + 1, folder.file));
}

Identity last_sealed;
std::string ring_zone;
struct Scan {
    ScanPage<Recording, 12> recordings;
    ScanPage<Extent, 64> extents;
    // Ordered input to the bank builder. Adjacent ordinals from the same
    // input need just one range, regardless of how many nights they cover.
    struct Range { uint32_t begin, end, source; bool sealed; };
    ScanPage<Range, 32> ranges;
    Range tail{};
    size_t hint = 0;
    uint32_t identical_prefix = 0;
    OxiDayRegistry::Build::DayWrites dirty_days;
    bool copied = false, staged_recording = false;
    OxiDayRegistry::View prior;
    OxiDayRegistry::Page page;
    unsigned ordinal = 0, position = 0;
    bool previous = false, unchanged = false, replaces[2]{}, invalidates[2]{}, rings = false, finished = false;
    SdStorage::OximetryChange folders[2]{}, mutations[2]{};
    uint32_t files[2]{}, clocks = 0, samples = 0;
    uint64_t epoch = 0;
    std::string zone;
    Identities aliases;
    // One row per observed identity, not per file. Resolve names only after
    // collecting all evidence, including retained folders.
    struct Device : OxiDayRegistry::DeviceBinding {
        int64_t latest;
        bool live;
    };
    Items<Device> devices;
    size_t ring_devices = 0;
    bool *capacity = nullptr;
    char last_path[sizeof(Recording::path)]{};

    uint32_t prior_ordinal() const { return ordinal - page.count + position; }

    bool write(const Session &sd, const Part &p, uint32_t source = UINT32_MAX) {
        if (strcmp(p.path, last_path)) {
            staged_recording = false;
            strlcpy(last_path, p.path, sizeof(last_path));
            rings |= p.stride != 0;
            if (p.stride && !aliases.add(p)) return no_capacity(capacity);
            if (p.stride || strcmp(p.source, "udp")) {
                size_t d = 0;
                for (; d < devices.count; ++d) {
                    auto &v = devices.p[d];
                    if (v.live == !p.stride && !v.compare(p)) {
                        v.latest = std::max(v.latest, p.utc_start_ms);
                        break;
                    }
                }
                if (d == devices.count) {
                    Device v{};
                    strlcpy(v.source, p.source, sizeof(v.source)); strlcpy(v.peer, p.peer, sizeof(v.peer));
                    strlcpy(v.serial, p.serial, sizeof(v.serial)); v.latest = p.utc_start_ms; v.live = !p.stride;
                    if (!devices.push(v, capacity)) return false;
                }
            }
        }
        const bool sealed = source != UINT32_MAX;
        if (sealed && source == identical_prefix && tail.end == identical_prefix) ++identical_prefix;
        if (sealed) copied = true;
        else source = extents.count;
        if (!tail.end || sealed != tail.sealed || source != tail.source + (tail.end - tail.begin)) {
            if (tail.end && !ranges.append(sd, Scratch::Ranges, &tail, 1)) return false;
            tail = {tail.end, tail.end, source, sealed};
        }
        ++tail.end;
        if (sealed) return true;
        if (!staged_recording && !recordings.append(sd, Scratch::Recordings, &p, 1)) return false;
        staged_recording = true;
        Extent e = p;
        e.recording = recordings.count - 1;
        return extents.append(sd, Scratch::Extents, &e, 1);
    }

    bool seek(OxiArchive::Turn &sd, const char *path, bool live, uint32_t first, bool &matched) {
        matched = false;
        while (previous) {
            if (position == page.count) {
                if (ordinal && sd.yield_requested()) {
                    sd.end();
                    if (!sd.acquire() || card_epoch() != epoch || files[0] != files_revision(FileScope::Oximetry) ||
                        files[1] != files_revision(FileScope::LiveOximetry)) return false;
                }
                if (!prior.blocks(sd, ordinal, page)) {
                    // Retry from originals if the sealed input cannot be read.
                    // Never clear its seal or expose a partially retained archive.
                    last_sealed = {};
                    return false;
                }
                if (!page.count) { previous = false; break; }
                ordinal += page.count; position = 0;
            }
            const auto &old = page.rows[position];
            const auto kind = !old.stride;
            int cmp = path && kind != live ? (kind ? 1 : -1) : path ? strcmp(old.path, path) : -1;
            if (!cmp) cmp = old.first < first ? -1 : old.first > first;
            if (cmp >= 0) { matched = !cmp; break; }
            if (replaces[kind] && !outside(old, folders[kind])) unchanged = false;
            else if (!write(sd, old, prior_ordinal())) return false;
            ++position;
        }
        return true;
    }

    bool merge(OxiArchive::Turn &sd, Part *next) {
        bool matched;
        if (!seek(sd, next ? next->path : nullptr, next && !next->stride, next ? next->first : 0, matched)) return false;
        if (!next) return true;
        if (matched) {
            const auto source = prior_ordinal();
            const auto &old = page.rows[position++];
            const auto kind = !old.stride;
            if ((!invalidates[kind] || outside(old, mutations[kind])) &&
                next->start == old.start && next->end == old.end && next->bytes == old.bytes &&
                next->size == old.size && next->step == old.step && next->offset == old.offset &&
                next->hold_ms == old.hold_ms && next->stride == old.stride &&
                next->utc_start_ms == old.utc_start_ms) {
                next->local_id = old.local_id;
                if (!strcmp(old.serial, next->serial) && !strcmp(old.peer, next->peer) &&
                    !strcmp(old.source, next->source))
                    return write(sd, old, source);
            } else unchanged = false;
            unchanged &= !strcmp(old.serial, next->serial) && !strcmp(old.peer, next->peer) &&
                         !strcmp(old.source, next->source);
        }
        unchanged &= matched;
        if (!next->local_id) {
            if (!++last_part_id) ++last_part_id;
            next->local_id = last_part_id;
        }
        return write(sd, *next);
    }

    bool get(const Session &sd, size_t i, Part &out, uint32_t &prior_row) {
        Range span = tail;
        if (i < tail.begin) {
            // Usually sequential. A retried build turn can revisit its first row.
            if (!i) hint = 0;
            while (true) {
                if (!ranges.read(sd, Scratch::Ranges, hint, &span, 1)) return false;
                if (i < span.begin && hint) --hint;
                else if (i >= span.end) ++hint;
                else break;
            }
        }
        if (i < span.begin || i >= span.end) return false;
        i = span.source + (i - span.begin);
        prior_row = span.sealed ? i : UINT32_MAX;
        if (span.sealed) return true;
        auto &e = static_cast<Extent &>(out);
        if (!extents.read(sd, Scratch::Extents, i, &e, 1) ||
            !recordings.read(sd, Scratch::Recordings, e.recording, &out, 1)) return false;
        return true;
    }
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

bool begin_scan(bool &rings, bool &live, bool incremental, SdStorage::OximetryChange (&folders)[2],
                uint32_t rfiles, uint32_t lfiles, uint32_t clocks, bool *capacity_failed) {
    staging.reset();
    auto *mem = aircannect::Memory::alloc_large(sizeof(Scan), false);
    if (!mem) return no_capacity(capacity_failed);
    staging.reset(new (mem) Scan{});
    auto &s = *staging;
    const char *zone = getenv("TZ");
    s.zone = zone ? zone : "";
    s.capacity = capacity_failed; s.files[0] = rfiles; s.files[1] = lfiles; s.clocks = clocks; s.epoch = card_epoch();
    if (last_sealed.id) {
        OxiArchive::Turn sd;
        if (!sd.acquire()) return false;
        s.previous = s.prior.open(sd, last_sealed);
        s.unchanged = s.previous;
    }
    if (!s.previous) rings = live = true;
    const bool same_axis = ring_clocks == clocks && s.zone == ring_zone;
    rings |= rfiles != ring_files || !same_axis;
    live |= lfiles != live_files;
    s.replaces[0] = rings; s.replaces[1] = live;
    s.samples = files_revision(FileScope::RingSamples);
    for (unsigned k = 0; k < 2; ++k) {
        const auto before = k ? live_files : ring_samples;
        if (before != (k ? lfiles : s.samples)) {
            s.invalidates[k] = true;
            s.mutations[k] = SdStorage::oximetry_changes(k ? FileScope::LiveOximetry : FileScope::RingSamples, before);
        }
        if (incremental && s.previous && (k || same_axis) && s.files[k] != (k ? live_files : ring_files))
            folders[k] = k ? s.mutations[k] : SdStorage::oximetry_changes(FileScope::Oximetry, ring_files);
        s.folders[k] = folders[k];
    }
    return true;
}

bool stage_recording(const Parts &parts) {
    if (!parts.count) return true;
    OxiArchive::Turn sd;
    if (!staging || !sd.acquire() || card_epoch() != staging->epoch) return false;
    for (size_t i = 0; i < parts.count; ++i) {
        auto row = parts.at(i);
        if (!staging->merge(sd, &row)) return false;
    }
    return true;
}

bool retain_ring(const Recording &clock, bool &retained) {
    retained = false;
    if (!staging || !staging->previous) return true;
    auto &s = *staging;
    if (s.clocks != ring_clocks || s.zone != ring_zone ||
        (s.invalidates[0] && !outside(clock, s.mutations[0]))) return true;
    OxiArchive::Turn sd;
    bool matched;
    if (!sd.acquire() || !s.seek(sd, clock.path, false, 0, matched)) return false;
    while (s.previous) {
        auto &p = s.page.rows[s.position];
        if (!p.stride || strcmp(p.path, clock.path)) break;
        if (p.utc_start_ms != clock.utc_start_ms) return !retained;
        const bool same = !strcmp(p.serial, clock.serial) && !strcmp(p.peer, clock.peer);
        s.unchanged &= same;
        strlcpy(p.serial, clock.serial, sizeof(p.serial));
        strlcpy(p.peer, clock.peer, sizeof(p.peer));
        if (!s.write(sd, p, same ? s.prior_ordinal() : UINT32_MAX)) return false;
        ++s.position;
        retained = true;
        if (!s.seek(sd, clock.path, false, 0, matched)) return false;
    }
    return true;
}

bool finish_scan() {
    if (!staging) return false;
    auto &s = *staging;
    OxiArchive::Turn sd;
    if (!sd.acquire() || !s.merge(sd, nullptr) || card_epoch() != s.epoch ||
        s.files[0] != files_revision(FileScope::Oximetry) || s.files[1] != files_revision(FileScope::LiveOximetry) ||
        s.clocks != EdfCatalog::revision()) return false;
    sd.end();
    s.finished = true; s.capacity = nullptr;
    if (s.unchanged) return true;
    {
        if (s.devices.count > 1)
            std::sort(s.devices.p, s.devices.p + s.devices.count, [](const auto &a, const auto &b) {
                return a.live == b.live ? a.compare(b) < 0 : !a.live;
            });
        for (size_t d = 0; d < s.devices.count; ++d) {
            auto &v = s.devices.p[d];
            if (v.live) break;
            ++s.ring_devices;
            Recording r;
            strlcpy(r.peer, v.peer, sizeof(r.peer)); strlcpy(r.serial, v.serial, sizeof(r.serial));
            strlcpy(r.source, v.source, sizeof(r.source));
            s.aliases.resolve(r);
            strlcpy(v.device, r.device, sizeof(v.device));
        }
    }
    if (!++generation) ++generation;
    return true;
}

bool scan_live(const SdStorage::OximetryChange &changed, bool *capacity_failed, const VisitRecording &visit) {
    using namespace OxiArchive;
    Items<Name> sources;
    if (!names(OximetryCsv::Root, sources, true, OximetryCsv::live_source, capacity_failed)) return false;
    sort_names(sources);
    for (size_t i = 0; i < sources.count; ++i) {
        const auto source = sources.p[i].text;
        if (*changed.source && strcasecmp(source, changed.source)) continue;
        const auto root = std::string(OximetryCsv::Root) + "/" + source;
        if (!recording_days(root, changed.day, capacity_failed, [&](const char *date) {
            const auto directory = root + "/" + date;
            struct Filename { char text[41]; };
            Items<Filename> files;
            if (!names(directory, files, false, [&](auto n) {
                    return OximetryCsv::live_file(n) && n.substr(5, 8) == date;
                }, capacity_failed, changed.file)) return false;
            sort_names(files);
            for (size_t f = 0; f < files.count; ++f) {
                Parts part;
                part.capacity_failed = capacity_failed;
                if (!live_file_parts(source, directory + "/" + files.p[f].text, files.p[f].text, part) ||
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

Identity export_identity() {
    std::lock_guard<std::mutex> lock(identity_mutex);
    const auto archive = current_identity();
    return archive.id && (!uses_ring_clock || published_clocks == EdfCatalog::revision()) &&
        published_rings == files_revision(FileScope::Oximetry) &&
        published_live == files_revision(FileScope::LiveOximetry) ? archive : Identity{};
}

uint32_t revision() { return identity().version; }

RegistryTurn rebuild_days(const SdStorage::Session &sd) {
    static OxiDayRegistry::Build cursor;
    if (!staging) return identity().id ? RegistryTurn::Done : RegistryTurn::Failed;
    auto &s = *staging;
    if (!s.finished || s.epoch != card_epoch() || (s.rings && s.clocks != EdfCatalog::revision()) ||
        s.files[0] != files_revision(FileScope::Oximetry) || s.files[1] != files_revision(FileScope::LiveOximetry))
        return RegistryTurn::Failed;
    struct Read { Scan &scan; const SdStorage::Session &sd; bool failed = false; } reader{s, sd};
    const OxiDayRegistry::Build::Input parts{s.tail.end, &reader,
        [](void *ctx, size_t i, Part &out, uint32_t &prior_row) {
            auto &r = *static_cast<Read *>(ctx);
            r.failed = !r.scan.get(r.sd, i, out, prior_row);
            return !r.failed;
        }, s.ring_devices, [](void *ctx, size_t i) -> const OxiDayRegistry::DeviceBinding & {
            return static_cast<Read *>(ctx)->scan.devices.p[i];
        }, s.copied ? last_sealed.sequence : 0, s.identical_prefix, s.dirty_days};
    if (s.unchanged && !s.prior.open(sd, last_sealed)) {
        if (!sd.valid()) return RegistryTurn::Failed;
        discard_scan();
        return RegistryTurn::Rescan;
    }
    const auto result = s.unchanged ? RegistryTurn::Done :
        cursor.step(sd, generation, parts, s.files[0], s.files[1], identity().sequence);
    if ((reader.failed && sd.valid()) || result == RegistryTurn::Rescan) {
        discard_scan();
        Log::logf(CAT_OXI, LOG_WARN, "Archive scan input unavailable; rescanning originals\n");
        return RegistryTurn::Rescan;
    }
    if (result == RegistryTurn::Done) {
        ring_files = s.files[0]; live_files = s.files[1]; ring_clocks = s.clocks; ring_samples = s.samples;
        ring_zone = std::move(s.zone);
        if (!s.unchanged) {
            last_sealed = {cursor.archive_id, cursor.archive_version, cursor.sequence};
            OxiSources::ArchiveUpdate choices;
            for (size_t i = 0; i < s.devices.count; ++i) {
                const auto &v = s.devices.p[i];
                if (strcmp(v.source, "udp")) choices.recording(v.live ? v.source : v.device, v.serial, v.latest);
            }
        }
        {
            std::lock_guard<std::mutex> state(identity_mutex);
            published_epoch = s.epoch;
            published_rings = ring_files; published_live = live_files;
            published_samples = ring_samples;
            published_clocks = ring_clocks; uses_ring_clock = s.rings;
            published = last_sealed;
        }
        staging.reset();
        if (!OxiDayRegistry::clear_scratch(sd))
            Log::logf(CAT_OXI, LOG_WARN, "Could not remove temporary archive scan files\n");
    }
    return result;
}

bool days(const SdStorage::Session &sd, aircannect::LargeTextBuffer &out, Identity &archive) {
    archive = identity();
    if (!archive.id) return true;
    OxiDayRegistry::View view;
    uint8_t groups[32], dates[32];
    if (!view.open_published(sd, archive) || !view.groups(sd, groups)) return sd.valid();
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
    if (!view.open_published(sd, archive)) return failed();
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
    uint32_t samples_revision = 0, lfiles = 0;
    Identity seen;
    out.clear();
    {
        std::lock_guard<std::mutex> lock(identity_mutex);
        seen = current_identity();
        if (!seen.id || seen.id != archive_id || (!part && version != seen.version)) return 409;
        samples_revision = published_samples;
        lfiles = published_live;
    }
    if (!part) return manifest(sd, seen, day, out);
    const int code = select_block(sd, seen, day, part, version, chosen);
    if (code != 200) return code;
    const auto current = [&]() {
        const auto scope = chosen.stride ? FileScope::RingSamples : FileScope::LiveOximetry;
        const auto files = chosen.stride ? samples_revision : lfiles;
        return files == files_revision(scope) || outside(chosen, SdStorage::oximetry_changes(scope, files));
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
#endif

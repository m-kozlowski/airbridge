#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_archive.h"
#include "o2ring_csv.h"
#include "o2ring_import.h"
#include "report_oximetry.h"
#include "oxi_day_registry.h"
#include "oxi_restart_probe.h"
#include "oxi_archive_walk.h"
#include "edf_catalog.h"
#include "airsense_state.h"
#include "debug_log.h"
#include "json_util.h"
#include "wifi_setup.h"
#include <FS.h>
#include <atomic>
#include <new>

namespace O2Ring {
using OximetryCsv::Root;

namespace {
using namespace SdStorage;
using namespace OxiArchive;
std::atomic<bool> working{false};
Items<OximetryFolder> failed_folders;
enum Work : unsigned { ScanRings = 1, ScanLive = 2, RetryCsv = 4, BuildDays = 8, RepairDays = 16, ScanExports = 32 };
unsigned pending_work = 0;
uint32_t observed_catalog = 0;
bool waiting_for_archive_change = false;
bool waiting_for_catalog = false;
EdfCatalog::AlignmentWait metadata_wait;
uint32_t retry_delay = 0, retry_at = 0;

struct Bin : Recording {
    char peer[18]{};
    bool serial = false, accepted = false, day_has_asides = false;
    uint32_t bin_revision = 0;
    uint32_t file_size = 0;
    uint16_t fdate = 0, ftime = 0;
};

using SourceIdentity = OxiDayRegistry::ClockSource;

struct ClockFact : OxiDayRegistry::ClockChoice {
    uint16_t length = 0;
    void apply(Items<Bin> &bins, std::string_view ids) const {
        for (size_t i = 0; i < bins.count; ++i) {
            auto &b = bins.p[i];
            auto before = b.observed_ms;
            b.observe(when, delta, ids);
            if (before != b.observed_ms) strlcpy(b.peer, peer, sizeof(b.peer));
        }
    }
};
struct ClockReplay {
    OxiDayRegistry::ScanPage<uint8_t, 4096> tape;
    char ids[8192];
    bool apply(Items<Bin> &bins) {
        constexpr auto table = OxiDayRegistry::Scratch::Clocks;
        Turn sd;
        if (!sd.acquire()) return false;
        for (size_t pos = 0; pos < tape.count;) {
            if (sd.yield_requested()) {
                sd.end();
                if (!sd.acquire()) return false;
            }
            ClockFact fact;
            if (!tape.read(sd, table, pos, reinterpret_cast<uint8_t *>(&fact), sizeof(fact)) ||
                fact.length > sizeof(ids)) return false;
            pos += sizeof(fact);
            if (!tape.read(sd, table, pos, reinterpret_cast<uint8_t *>(ids), fact.length)) return false;
            pos += fact.length;
            fact.apply(bins, {ids, fact.length});
        }
        return true;
    }
};

bool observe(Items<Bin> &bins, const char *source, SourceIdentity &identity, const std::string &path,
             ClockReplay *replay, bool *capacity_failed, OxiDayRegistry::RingClocks *index = nullptr,
             const ReportOximetry::ClockSelection &select = {}, OxiDayRegistry::ClockFold *fold = nullptr) {
    Turn sd;
    Reader file;
    if (!sd.acquire() || !file.open(sd, path.c_str())) return false;
    if (file.size() > 8192) return true;
    aircannect::JsonAllocator alloc;
    JsonDocument doc(&alloc);
    const size_t n = file.size();
    auto *clocks = fold ? &fold->index : index;
    auto *page = clocks ? clocks->json_buffer(n) : nullptr;
    auto *p = page ? page : static_cast<uint8_t *>(aircannect::Memory::alloc_large(n, n <= 4096));
    if (!p) return no_capacity(capacity_failed);
    bool ok = file.read_at(0, p, n > READ_CHUNK_BYTES ? READ_CHUNK_BYTES : n);
    if (ok && n > READ_CHUNK_BYTES)
        ok = file.read_at(READ_CHUNK_BYTES, p + READ_CHUNK_BYTES, n - READ_CHUNK_BYTES);
    file.close();
    // The following clock edits can reuse the page. The document owns its strings.
    const uint8_t *input = p;
    auto err = ok ? deserializeJson(doc, input, n) : DeserializationError(DeserializationError::IncompleteInput);
    if (!page) aircannect::Memory::free(p);
    if (!ok) return false;
    if (err == DeserializationError::NoMemory) return no_capacity(capacity_failed);
    if (err || !doc["utc_ms"].is<int64_t>() || !doc["ring_minus_utc_s"].is<int64_t>()) return true;
    const auto ids = doc["FileList"].as<JsonString>();
    if (ids.isNull()) return true;
    const int64_t when = doc["utc_ms"], delta = doc["ring_minus_utc_s"];
    if (!WiFiSetup::plausible_epoch(when / 1000) || when > 4102444800000LL ||
        delta < -3155760000LL || delta > 3155760000LL) return true;

    const char *peer = doc["ble"] | "";
    char canonical[17];
    const bool valid_peer = OximetryCsv::ble_source(peer, canonical);
    if (valid_peer) {
        if (!*identity.peer) strlcpy(identity.peer, peer, sizeof(identity.peer));
        else if (strcasecmp(identity.peer, peer)) identity.conflicting_peers = true;
    }
    if (!strcmp(source, doc["serial"] | "")) identity.serial = true;
    ClockFact fact;
    fact.when = when; fact.delta = delta; fact.length = ids.size();
    if (valid_peer) strlcpy(fact.peer, peer, sizeof(fact.peer));
    if (fold && !fold->observe(sd,fact,{ids.c_str(),ids.size()})) return false;
    if (index && !index->observe(sd,source,identity,fact,{ids.c_str(),ids.size()})) return false;
    if (select && identity.candidates_complete && !identity.tied &&
        !index->select(sd,source,fact,{ids.c_str(),ids.size()},select)) return false;
    fact.apply(bins, {ids.c_str(), ids.size()});
    constexpr auto table = OxiDayRegistry::Scratch::Clocks;
    return !replay || (replay->tape.append(sd, table, reinterpret_cast<const uint8_t *>(&fact), sizeof(fact)) &&
                       replay->tape.append(sd, table, reinterpret_cast<const uint8_t *>(ids.c_str()), ids.size()));
}

struct Slice {
    uint32_t first;
    int64_t offset;
    bool paired;
};

using OximetryCsv::timezone_offset;

bool slices(const Bin &b, Items<Slice> &out, Slice &csv, bool *capacity_failed) {
    uint32_t index = 0;
    while (index < b.samples) {
        const int64_t utc = b.utc + int64_t(index) * b.interval;
        EdfCatalog::ClockWindow w;
        if (!EdfCatalog::clock_window(utc, w, index ? 1 : b.samples, b.interval)) return false;
        if (!index) csv = {0, w.covered_samples ? w.recording_offset : timezone_offset(utc),
                           w.covered_samples != 0};
        int64_t end = std::min(w.until, b.utc + int64_t(b.samples) * b.interval);
        if (!w.paired) {
            w.offset = timezone_offset(utc);
            // Find a local DST change without assuming its magnitude or hour.
            end = std::min(end, utc + 3600);
            if (timezone_offset(end - 1) != w.offset) {
                auto lo = utc, hi = end - 1;
                while (hi - lo > 1) {
                    const auto mid = lo + (hi - lo) / 2;
                    if (timezone_offset(mid) == w.offset)
                        lo = mid;
                    else
                        hi = mid;
                }
                end = hi;
            }
        }
        if ((!out.count || out.p[out.count - 1].offset != w.offset ||
             out.p[out.count - 1].paired != w.paired) &&
            !out.push({index, w.offset, w.paired}, capacity_failed))
            return false;
        index += uint32_t((end - utc + b.interval - 1) / b.interval);
    }
    return true;
}

struct BinScratch {
    ReportOximetry::Part track;
    char csv_prefix[512], row[112];
    uint8_t samples[640];
};

constexpr uint32_t RingCsvRules = 1; // Independent of the Version=3 CSV signature.

enum class CsvMatch { Foreign, Current, Stale, Error };

CsvMatch check_published_csv(Reader &file, std::string_view signature, std::string_view timing,
                             std::string_view axis, std::string_view first, char (&block)[512]) {
    bool same = true;
    for (uint64_t off = 0; off < file.size();) {
        const auto n = std::min<uint64_t>(sizeof(block), file.size() - off);
        if (!file.read_at(off, reinterpret_cast<uint8_t *>(block), n)) return CsvMatch::Error;
        std::string_view bytes(block, n);
        if (!off) {
            const auto line = bytes.substr(0, bytes.find_first_of("\r\n"));
            if (line.substr(0, signature.size()) != signature) return CsvMatch::Foreign;
            const auto clock = line.find(" RingClock="), ble = line.find(" BLE="),
                       sn = line.find(" SN="), pos = line.find(" Axis=");
            if (!(clock < ble && ble < sn && sn < pos && pos != line.npos)) return CsvMatch::Foreign;
            // Clock evidence and device identity describe what was known at publication.
            same = line.substr(0, clock) == timing;
            bytes.remove_prefix(pos);
        }
        off += n;
        const auto lf = bytes.find('\n');
        const auto part = bytes.substr(0, lf == bytes.npos ? bytes.size() : lf + 1);
        if (axis.substr(0, part.size()) != part) same = false;
        axis.remove_prefix(std::min(axis.size(), part.size()));
        if (lf == bytes.npos) continue;

        bytes.remove_prefix(lf + 1);
        constexpr std::string_view columns = Columns;
        const auto needed = columns.size() + first.size();
        const auto start = off - bytes.size();
        if (bytes.size() < needed && off < file.size()) {
            const auto tail = std::min<uint64_t>(needed, file.size() - start);
            if (!file.read_at(start, reinterpret_cast<uint8_t *>(block), tail)) return CsvMatch::Error;
            bytes = {block, size_t(tail)};
        }
        if (bytes.substr(0, columns.size()) != columns) return CsvMatch::Foreign;
        return !same || !axis.empty() || bytes.substr(columns.size(), first.size()) != first
            ? CsvMatch::Stale : CsvMatch::Current;
    }
    return CsvMatch::Foreign;
}

bool write_csv_part(const std::string &part, const std::string &bin, const std::string &meta,
                    const Bin &b, Turn &sd, Reader &in, const Slice &clock, uint32_t input_revision,
                    uint32_t catalog_revision, bool *capacity_failed, ReportOximetry::OriginalCrc &content,
                    BinScratch &scratch) {
    OximetryCsv::RowTimes times;
    Writer out;
    if (!out.open(sd, part.c_str())) return false;
    size_t used = 0;
    uint64_t bytes = 0;
    auto *chunk = static_cast<uint8_t *>(aircannect::Memory::alloc_large(WRITE_CHUNK_BYTES));
    if (!chunk) return no_capacity(capacity_failed);
    struct Free {
        uint8_t *p;
        ~Free() {
            aircannect::Memory::free(p);
        }
    } owner{chunk};
    auto flush = [&]() {
        if (used && !out.write(chunk, used)) return false;
        bytes += used;
        used = 0;
        return true;
    };
    for (size_t off = 0; off < meta.size(); off += WRITE_CHUNK_BYTES) {
        size_t n = std::min(WRITE_CHUNK_BYTES, meta.size() - off);
        if (!out.write(reinterpret_cast<const uint8_t *>(meta.data()) + off, n)) return false;
        bytes += n;
    }
    auto &raw = scratch.samples;
    for (uint32_t i = 0; i < b.samples;) {
        if (sd.yield_requested()) {
            if (!flush() || !out.finish(bytes)) return false;
            in.close();
            if (!sd.resume_unchanged() ||
                files_revision(FileScope::Oximetry) != input_revision ||
                EdfCatalog::revision() != catalog_revision || !in.open(sd, bin.c_str()) ||
                !out.open(sd, part.c_str(), bytes))
                return false;
        }
        const size_t stride = b.layout.stride();
        size_t n = std::min<size_t>(sizeof(raw) / stride, b.samples - i);
        if (!in.read_at(b.layout.offset(i), raw, n * stride)) return false;
        content.bytes(b.layout.offset(i), raw, n * stride);
        for (size_t j = 0; j < n; ++j, ++i) {
            auto &row = scratch.row;
            const size_t len =
                csv_row(times, row, b.utc + int64_t(i) * b.interval, clock.offset, raw + j * stride, b.layout);
            if (!len || (used + len > WRITE_CHUNK_BYTES && !flush())) return false;
            memcpy(chunk + used, row, len);
            used += len;
        }
    }
    in.close();
    return flush() && out.finish(bytes);
}

bool set_aside(Turn &sd, const std::string &path) {
    const auto first = path + ".stale";
    for (uint32_t i = 0;; ++i) {
        const auto dest = i ? first + "." + std::to_string(i) : first;
        bool occupied = false;
        if (!sd.mutate(path.c_str(), dest.c_str(), [&](fs::FS &fs) {
            if (!path_present(fs, dest.c_str(), occupied)) return false;
            if (occupied) return true;
            if (!before_file_edit(fs, path.c_str(), dest.c_str()) ||
                !OxiExport::before_publish(fs, path.c_str()) || !fs.rename(path.c_str(), dest.c_str())) return false;
            notify_files_changed(path.c_str(), dest.c_str());
            return true;
        })) return false;
        if (!occupied) return true;
        if (i == UINT32_MAX) return false;
    }
}

bool aside_suffix(std::string_view suffix) {
    for (std::string_view prefix : {".csv.stale", ".csv.bak.stale"}) {
        if (suffix.substr(0, prefix.size()) != prefix) continue;
        suffix.remove_prefix(prefix.size());
        if (suffix.empty()) return true;
        if (suffix.front() != '.') return false;
        suffix.remove_prefix(1);
        return !suffix.empty() && suffix.front() != '0' && digits(suffix, suffix.size()) &&
               (suffix.size() < 10 || (suffix.size() == 10 && suffix <= "4294967295"));
    }
    return false;
}

bool export_csv(const std::string &base, const char *source, const Bin &b, Turn &sd, Reader &in,
                const uint8_t *header, const Slice &clock, uint32_t input_revision,
                uint32_t catalog_revision, bool *capacity_failed, ReportOximetry::OriginalCrc &content,
                BinScratch &scratch) {
    const auto bin = base + ".bin", csv = base + ".csv", part = csv + ".part", backup = csv + ".bak";
    const std::string signature = std::string("# Source=") + source + "/" + b.id + " Version=3 ";
    std::string meta =
        signature + "StartUTC=" + std::to_string(b.utc) + " Samples=" + std::to_string(b.samples) +
        " Interval=" + std::to_string(b.interval) +
        " OffsetSeconds=" + std::to_string(clock.offset);
    if (b.bin_revision) meta += " BinRevision=" + std::to_string(b.bin_revision);
    const size_t timing_end = meta.size();
    meta += " RingClock=";
    meta += b.listed ? "listed" : b.observed_ms ? "inferred" : "unconfirmed";
    meta += " BLE=";
    meta += b.peer;
    meta += " SN=";
    if (b.serial) meta += source;
    const size_t axis_start = meta.size();
    meta += " Axis=0:" + std::to_string(clock.offset) + (clock.paired ? ":edf\r\n" : ":zone\r\n");
    const size_t axis_size = meta.size() - axis_start;
    meta += Columns;
    Reader old;
    bool have_asides = b.day_has_asides;
    if (old.open(sd, backup.c_str())) {
        std::string prefix(signature.size(), '\0');
        if (old.size() < prefix.size()) return true;
        if (!old.read_at(0, reinterpret_cast<uint8_t *>(prefix.data()), prefix.size())) return false;
        old.close();
        if (prefix != signature) return true;
        bool exists = false;
        if (!sd.run([&](fs::FS &fs) { exists = fs.exists(csv.c_str()); return true; })) return false;
        if (exists) {
            if (!sd.mutate(backup.c_str(), [&](fs::FS &fs) { return SdStorage::remove_file(backup.c_str()); })) {
                if (!set_aside(sd, backup)) return false;
                have_asides = true;
            }
        } else if (sd.publish_file(backup.c_str(), csv.c_str(), false, nullptr)) return false;
    }
    auto inspect = [&]() {
        OximetryCsv::RowTimes times;
        auto &first = scratch.row;
        if (!csv_row(times, first, b.utc, clock.offset, header + b.layout.offset(0), b.layout)) return CsvMatch::Error;
        const std::string_view view(meta);
        return check_published_csv(old, signature, view.substr(0, timing_end),
                                   view.substr(axis_start, axis_size), first, scratch.csv_prefix);
    };
    auto cleanup = [&]() {
        if (!have_asides) return;
        const auto dir = base.substr(0, base.rfind('/'));
        // Do not infer ownership from a collision suffix. Read one candidate
        // at a time; never remove a foreign file or turn cleanup into a retry.
        entries(sd, dir, [&](const Reader::Entry &e) {
            const std::string_view name(e.name);
            if (sd.yield_requested()) return false;
            if (e.directory || name.substr(0, 14) != b.id || !aside_suffix(name.substr(14))) return true;
            const auto path = dir + "/" + e.name;
            if (old.open(sd, path.c_str())) {
                const auto match = inspect();
                old.close();
                if (match == CsvMatch::Current || match == CsvMatch::Stale)
                    sd.mutate(path.c_str(), [&](fs::FS &fs) { return SdStorage::remove_file(path.c_str()); });
            }
            return true;
        });
    };
    bool rebuild = false;
    if (old.open(sd, csv.c_str())) {
        const auto match = inspect();
        if (match == CsvMatch::Error) return false;
        if (match != CsvMatch::Stale) return true;
        rebuild = true;
        old.close();
    } else if (!sd.run([&](fs::FS &fs) { return !fs.exists(csv.c_str()); }))
        return false;

    const auto epoch = card_epoch();
    const char *error = nullptr;
    if (write_csv_part(part, bin, meta, b, sd, in, clock, input_revision, catalog_revision,
                       capacity_failed, content, scratch)) {
        error = sd.publish_file(part.c_str(), csv.c_str(), true, backup.c_str());
        if (!error) {
            if (rebuild) {
                bool left = false;
                if (!sd.run([&](fs::FS &fs) { return path_present(fs, backup.c_str(), left); })) return false;
                if (left) {
                    if (!set_aside(sd, backup)) return false;
                    have_asides = true;
                }
            }
            cleanup();
            return true;
        }
    }

    // A yield may have replaced the destination. Withdraw only our proven
    // stale output, never an unrecognized file or a conversion for new inputs.
    if (rebuild && epoch == card_epoch() && input_revision == files_revision(FileScope::Oximetry) &&
        catalog_revision == EdfCatalog::revision()) {
        const auto &stale = error && !strcmp(error, "replace_restore_failed") ? backup : csv;
        if (old.open(sd, stale.c_str()) && inspect() == CsvMatch::Stale) {
            old.close();
            set_aside(sd, stale);
        }
    }
    return false; // convert checks both public/recoverable names before accepting the BIN.
}

bool convert(const std::string &root, const char *source, Bin &b, ReportOximetry::Parts *parts,
             bool &converted, bool *capacity_failed, bool incremental, BinScratch &scratch, bool &accepted) {
    const auto base = OximetryCsv::day_directory(root, std::string_view(b.id, 8)) + "/" + b.id;
    const auto bin = base + ".bin";
    auto &track = *new (&scratch.track) ReportOximetry::Part{};
    strlcpy(track.source, source, sizeof(track.source));
    if (b.serial) strlcpy(track.serial, source, sizeof(track.serial));
    char addr[17];
    if (OximetryCsv::ble_source(b.peer, addr)) strlcpy(track.peer, addr, sizeof(track.peer));
    strlcpy(track.path, bin.c_str(), sizeof(track.path));
    track.utc_start_ms = b.utc * int64_t(1000);
    track.bin_revision = b.bin_revision;
    track.size = b.file_size;
    track.stride = 1; // Ring path discriminator before decoding its actual layout.
    track.fdate = b.fdate;
    track.ftime = b.ftime;
    bool invalid_name = false;
    if (parts && !ReportOximetry::renamed_timestamp(track,invalid_name)) return false;
    if (invalid_name) return true;
    if (incremental && !failed_folders.count) {
        bool retained;
        if (!ReportOximetry::retain_ring(track, retained)) return false;
        if (retained) { accepted=true; return true; }
    }
    Turn sd;
    Reader in;
    if (!sd.acquire() || !in.open(sd, bin.c_str())) return false;
    const auto input_revision = files_revision(FileScope::Oximetry);
    const auto catalog_revision = EdfCatalog::revision();
    uint8_t header[45];
    if (in.size() < sizeof(header)) return true;
    if (!in.read_at(0, header, sizeof(header))) return false;
    ReportOximetry::OriginalCrc content;
    content.bytes(0, header, sizeof(header));
    uint8_t footer[RingBinLayout::SFooter];
    if (RingBinLayout::s_header(header)) {
        if (in.size() < RingBinLayout::SMinSize) return true;
        if (!in.read_at(in.size() - sizeof(footer), footer, sizeof(footer))) return false;
    }
    if (!b.decode_header(header, in.size(), footer)) {
        Log::logf(CAT_OXI, LOG_WARN, "Invalid O2Ring BIN %s\n", bin.c_str());
        return true;
    }
    Items<Slice> axis;
    accepted=true;
    Slice clock{};
    if (!slices(b, axis, clock, capacity_failed)) return false;
    track.size = in.size();
    track.stride = b.layout.stride();
    track.step = b.interval * 1000;
    for (size_t a = 0; parts && a < axis.count; ++a) {
        const uint32_t limit = a+1 < axis.count ? axis.p[a+1].first : b.samples;
        for (uint32_t i = axis.p[a].first; i < limit;) {
            const auto count = std::min<uint32_t>(3072, limit-i);
            track.start = (b.utc + axis.p[a].offset + int64_t(i)*b.interval) * 1000;
            track.end = track.start + int64_t(count)*track.step;
            track.first = b.layout.offset(i);
            track.bytes = count * track.stride;
            if (!parts->push(track)) return false;
            i += count;
        }
    }
    converted = export_csv(base, source, b, sd, in, header, clock, input_revision, catalog_revision,
                           capacity_failed, content, scratch);
    if (parts && !converted && !sd.run([&](fs::FS &fs) {
            // FAT inventory can retry a missing conversion after reset. An old
            // CSV still at its final or backup name must not pass as current.
            bool exists;
            return path_present(fs,(base+".csv").c_str(),exists) && !exists &&
                   path_present(fs,(base+".csv.bak").c_str(),exists) && !exists;
        })) return false;
    if (RingBinLayout::s_header(header)) content.bytes(track.size - sizeof(footer), footer, sizeof(footer));
    if (parts && parts->recordings.count) content.finish(parts->recordings.p[0]);
    return !capacity_failed || !*capacity_failed;
}

bool read_clocks(const std::string &root, const char *source, SourceIdentity &identity, Items<Bin> &bins,
                 ClockReplay *replay, bool *capacity_failed, OxiDayRegistry::RingClocks *index = nullptr) {
    using Fold=OxiDayRegistry::ClockFold;
    std::unique_ptr<Fold,decltype(&aircannect::Memory::free)> fold(nullptr,aircannect::Memory::free);
    if (index) {
        void *p=aircannect::Memory::alloc_large(sizeof(Fold),false);
        if (!p) return no_capacity(capacity_failed);
        fold.reset(new(p) Fold{*index,source,identity});
    }
    if (!clock_files<false>(root + "/clock", capacity_failed, [&](const auto &dir, uint32_t, const FileMeta &f) {
        return observe(bins,source,identity,dir+"/"+f.text,replay,capacity_failed,nullptr,{},fold.get());
    })) return false;
    Turn sd;
    return !fold || (sd.acquire() && fold->flush(sd,true));
}

bool index_new_clock(const char *source, uint32_t ym, const char *name, bool *capacity,
                     const ReportOximetry::ClockSelection &select, bool &bounded) {
    auto &index=*ReportOximetry::scan_clocks();
    SourceIdentity identity{};
    bool ready;
    if (!index.source(source,identity,ready,false)) return false;
    bounded=false;
    if (!ready) return true; // First BIN builds this source from its originals.
    const auto before=identity;
    char month[16];
    snprintf(month,sizeof(month),"/%04u/%02u/",unsigned(ym/100),unsigned(ym%100));
    Items<Bin> none;
    const auto file=std::string(Root)+"/"+source+"/clock"+month+name;
    if (!observe(none,source,identity,file,nullptr,capacity,&index,select) ||
        !index.source(source,identity,ready,true)) return false;
    bounded=identity.candidates_complete && !identity.tied &&
            identity.serial==before.serial && identity.conflicting_peers==before.conflicting_peers &&
            !strcmp(identity.peer,before.peer);
    return true;
}

bool archive_source(const char *source, const char *day, const ReportOximetry::VisitRecording &visit,
                    bool *capacity_failed = nullptr, const char *file = "", bool incremental = false) {
    const auto root = std::string(Root) + "/" + source;
    // Parse original clock JSONs once per source. If more BINs follow this
    // window, replay just the validated facts, preserving observation order.
    // Leave room for suspended transfers while a new recording is indexed.
    constexpr size_t Batch = 64;
    Items<Bin> bins;
    SourceIdentity identity{strlen(source) != 12 || strspn(source, "0123456789abcdefABCDEF") != 12};
    auto *index=visit ? ReportOximetry::scan_clocks() : nullptr;
    bool ready=false;
    std::unique_ptr<ClockReplay, decltype(&aircannect::Memory::free)> replay(nullptr, aircannect::Memory::free);
    std::unique_ptr<BinScratch, decltype(&aircannect::Memory::free)> scratch(nullptr, aircannect::Memory::free);
    auto convert_batch = [&](bool more) {
        if (!bins.count) return true;
        bool matched=false;
        if (index) {
            if (!ready && !index->source(source,identity,ready,false)) return false;
            if (!ready) {
                if (!read_clocks(root,source,identity,bins,nullptr,capacity_failed,index) ||
                    !index->source(source,identity,ready,true)) return false;
                ready=matched=true;
            }
        }
        if (!matched && index && !identity.tied) {
            if (bins.count>1 && !index->listed(source,bins.count,[&](size_t i){return bins.p[i].id;},
                [&](size_t i,const OxiDayRegistry::ClockChoice &c) {
                    auto &b=bins.p[i]; b.listed=true; b.utc=b.wall-c.delta; b.observed_ms=c.when;
                    strlcpy(b.peer,c.peer,sizeof(b.peer));
                })) return false;
            OxiDayRegistry::ClockChoice next{};
            int64_t lower=INT64_MAX;
            for (size_t i=0; i<bins.count; ++i) {
                auto &b=bins.p[i];
                if (b.listed) continue;
                auto choice=next;
                if (!(bins.count>1 && b.local_start>=lower && (!next.when ||
                      (b.local_start<next.when/1000 && b.wall-next.delta<next.when/1000)))) {
                    bool first;
                    choice={};
                    if (!index->choose(source,b.id,b.local_start,b.wall,choice,b.listed,&first)) return false;
                    if (first && !b.listed) { next=choice; lower=b.local_start; }
                }
                if (!choice.when) continue;
                b.utc=b.wall-choice.delta; b.observed_ms=choice.when;
                strlcpy(b.peer,choice.peer,sizeof(b.peer));
            }
        } else if (!matched && replay) {
            if (!replay->apply(bins)) return false;
        } else if (!matched) {
            if (more) {
                auto *mem = aircannect::Memory::alloc_large(sizeof(ClockReplay), false);
                if (!mem) return no_capacity(capacity_failed);
                replay.reset(new (mem) ClockReplay{});
            }
            if (!read_clocks(root, source, identity, bins, replay.get(), capacity_failed)) return false;
        }

        if (!scratch) {
            auto *mem = aircannect::Memory::alloc_large(sizeof(BinScratch), false);
            if (!mem) return no_capacity(capacity_failed);
            scratch.reset(new (mem) BinScratch);
        }
        for (size_t i = 0; i < bins.count; ++i) {
            auto &bin = bins.p[i];
            bin.serial = identity.serial;
            if (!*bin.peer && !identity.conflicting_peers)
                strlcpy(bin.peer, identity.peer, sizeof(bin.peer));
            bool converted = true;
            ReportOximetry::Parts parts;
            parts.capacity_failed = capacity_failed;
            if (!convert(root, source, bin, visit ? &parts : nullptr, converted, capacity_failed, incremental, *scratch, bin.accepted) ||
                (visit && !visit(parts))) return false;
            if (!converted) {
                if (!visit) return false;
                bool known = false;
                for (size_t j = 0; j < failed_folders.count; ++j)
                    if (!strcmp(source, failed_folders.p[j].source) && !strncmp(bin.id, failed_folders.p[j].day, 8)) {
                        known = true;
                        break;
                    }
                if (!known) {
                    OximetryFolder f{};
                    strlcpy(f.source, source, sizeof(f.source));
                    memcpy(f.day, bin.id, 8);
                    if (!failed_folders.push(f, capacity_failed)) return false;
                }
            }
        }
        if (index && !identity.tied && !index->candidates(source,bins.count,[&](size_t i) -> const Recording * {
            return bins.p[i].accepted ? &bins.p[i] : nullptr;
        })) return false;
        bins.count = 0;
        return true;
    };
    const bool scanned=recording_days(root, day, capacity_failed, [&](const char *date) {
        struct Entry { char text[23]{}; uint32_t size; uint16_t fdate, ftime; };
        Items<Entry> files;
        bool day_has_asides = false;
        {
            Turn sd;
            if (!sd.acquire() || !entries(sd, OximetryCsv::day_directory(root, date), [&](const Reader::Entry &e) {
                const std::string_view n(e.name);
                if (!day_has_asides && !e.directory && n.size() > 18 && n.substr(0, 8) == date &&
                    (!*file || n.substr(0, 14) == std::string_view(file).substr(0, 14)))
                    day_has_asides = aside_suffix(n.substr(14));
                if (e.directory || n.substr(0, 8) != date || n.size() < 18 ||
                    (n.substr(14) != ".bin" && n.substr(14) != ".bin.rev") ||
                    (*file && (strlen(file) != 18 || strncasecmp(file, e.name, 18)))) return true;
                Entry entry{{}, uint32_t(e.size), e.fdate, e.ftime};
                n.copy(entry.text, sizeof(entry.text) - 1);
                return files.push(entry, capacity_failed);
            })) return false;
        }
        if (files.count > 1)
            std::sort(files.p, files.p + files.count, [](const Entry &a, const Entry &b) {
                return strcmp(a.text, b.text) < 0;
            });
        for (size_t f = 0; f < files.count; ++f) {
            Bin b;
            const char *name = files.p[f].text;
            if (name[18] && (!f || strncmp(files.p[f-1].text,name,18)) &&
                ReportOximetry::removing_folder(source,date)) {
                // A recursive delete may have lost power between BIN and marker.
                const auto original = OximetryCsv::day_directory(root, date) + "/" + std::string(name,18);
                const auto marker = original + ".rev";
                Turn sd;
                if (!sd.acquire() || !sd.mutate(original.c_str(), [&](fs::FS &fs) {
                    bool present;
                    return recover_upload(fs, original.c_str()) && path_present(fs, original.c_str(), present) &&
                           (present || (path_present(fs, marker.c_str(), present) && (!present || SdStorage::remove_file(marker.c_str()))));
                })) return false;
            }
            if (name[18] || !b.identify({name, 14})) continue;
            b.day_has_asides = day_has_asides;
            b.fdate = files.p[f].fdate;
            b.file_size = files.p[f].size;
            b.ftime = files.p[f].ftime;
            // A replacement marker sorts immediately after its BIN. Its FAT
            // directory entry gives the revision without a per-recording open.
            if (f + 1 < files.count && !strncmp(name, files.p[f + 1].text, 18))
                b.bin_revision = files.p[f + 1].size;
            if (bins.count == Batch && !convert_batch(true)) return false;
            if (!bins.push(b, capacity_failed)) return false;
        }
        return true;
    }) && convert_batch(false);
    if (scanned && index && !ready && !*day) return index->erase_source(source);
    if (scanned && index && ready && !identity.tied && !*day && !identity.candidates_complete) {
        identity.candidates_complete=true;
        return index->source(source,identity,ready,true);
    }
    return scanned;
}

bool scan(bool rings = true, bool live = true, bool incremental = false, bool *capacity_failed = nullptr) {
    waiting_for_catalog = false;
    metadata_wait = {};
    const auto old_files = files_revision(FileScope::Oximetry), old_live = files_revision(FileScope::LiveOximetry);
    bool tree_order = false;
    if (!ReportOximetry::begin_scan(rings, live, old_files, old_live, observed_catalog,
                                     capacity_failed, &tree_order, &metadata_wait, RingCsvRules)) return false;
    auto parse = [&](const OximetryChange &file, bool csv, const ReportOximetry::VisitRecording &visit) {
        return csv ? ReportOximetry::scan_live(file, capacity_failed, visit) :
            archive_source(file.source, file.day, visit, capacity_failed, file.file, incremental);
    };
    if (!ReportOximetry::check_inventory(rings,live,parse,waiting_for_catalog,index_new_clock) ||
        !ReportOximetry::repair_days(parse)) return false;
    if (rings) {
        Items<Name> sources;
        if (!names(Root, sources, true, valid_source, capacity_failed)) return false;
        sort_sources(sources, tree_order);
        for (size_t i = 0; i < sources.count; ++i)
            if (!archive_source(sources.p[i].text, "", ReportOximetry::stage_recording,
                                capacity_failed, "", incremental)) return false;
    }
    if (live && !ReportOximetry::scan_live({}, capacity_failed, ReportOximetry::stage_recording, tree_order)) return false;
    return ReportOximetry::finish_scan(!failed_folders.count);
}

enum class Retry { Failure, Soon, Wait };

void finish_attempt(unsigned pending, Retry retry = Retry::Failure, const char *reason = "done") {
    pending_work = pending;
    if (!pending || retry == Retry::Wait) retry_delay = 0;
    else if (retry != Retry::Failure) retry_delay = 100;
    else retry_delay = std::clamp<uint32_t>(retry_delay * 2, 5000, 300000);
#ifdef AB_OXI_RESTART_PROBE
    OxiRestartProbe::finish(pending, retry_delay, reason);
#else
    (void)reason;
#endif
    retry_at = millis() + retry_delay;
    working.store(false);
}

void archive_work(unsigned work) {
#ifdef AB_OXI_RESTART_PROBE
    OxiRestartProbe::begin();
#endif
    unsigned remaining = 0;
    const auto epoch = card_epoch();
    const auto rings = files_revision(FileScope::Oximetry), live = files_revision(FileScope::LiveOximetry);
    Turn::stop = Turn::Stop::None;
    bool capacity_failed = false;
    const unsigned scan_work = work & (ScanRings | ScanLive | RepairDays | ScanExports);
    auto requested_scan = [&] {
        const bool ok = scan(work & ScanRings, work & ScanLive, true, &capacity_failed);
        // A foreground takeover is not evidence of registry damage.
        if (!ok && Turn::stop == Turn::Stop::Paused) ReportOximetry::discard_scan();
        return ok;
    };
    if (scan_work && !requested_scan()) {
        if (!capacity_failed && ReportOximetry::note_scan_damage()) {
            // Discard the unpublished edit and replay it alongside the repair.
            if (!requested_scan()) {
                if (!capacity_failed) ReportOximetry::note_scan_damage();
                remaining = scan_work;
            }
        } else remaining = scan_work;
    }
    if (remaining && ReportOximetry::repair_blocked()) {
        // An unreadable old recording must not hold an unrelated new day hostage.
        if (!(work & (ScanRings | ScanLive))) { finish_attempt(0); return; }
        if (requested_scan()) remaining = 0;
        else if (!ReportOximetry::note_scan_damage() && ReportOximetry::repair_blocked()) {
            finish_attempt(0);
            return;
        }
    }
    if ((work & RetryCsv) && !(work & ScanRings) && !capacity_failed) {
        size_t keep = 0;
        for (size_t i = 0; i < failed_folders.count; ++i) {
            const auto &f = failed_folders.p[i];
            if (Turn::stop == Turn::Stop::Paused || !archive_source(f.source, f.day, nullptr, &capacity_failed))
                failed_folders.p[keep++] = f;
            if (capacity_failed) break;
        }
        failed_folders.count = keep;
        if (!keep) failed_folders.clear();
    }
    if (capacity_failed) {
        ReportOximetry::discard_scan();
        waiting_for_archive_change = true;
        failed_folders.clear();
        Log::logf(CAT_OXI, LOG_WARN, "Archive scan capacity exhausted; waiting for changed archive files\n");
        finish_attempt(0);
        return;
    }
    if (work & (BuildDays | ScanRings | ScanLive | RepairDays | ScanExports)) {
        remaining |= BuildDays;
        if (!(remaining & scan_work) && Turn::stop != Turn::Stop::Paused) {
            Turn sd;
            if (sd.acquire()) {
                using T = ReportOximetry::RegistryTurn;
                const auto result = ReportOximetry::rebuild_days(sd);
                if (result == T::Done || result == T::Parked) remaining &= ~BuildDays;
            }
        }
    }
    remaining |= failed_folders.count ? RetryCsv : 0u;
    if (!remaining) finish_attempt(0);
    else if (Turn::stop == Turn::Stop::Paused) finish_attempt(remaining, Retry::Wait, "foreground");
    else if (Turn::stop == Turn::Stop::NoExecutor) finish_attempt(remaining, Retry::Failure, "no-sd-executor");
    else if (Turn::stop == Turn::Stop::AccessLost ||
             TaskCoordination::local_scan() == TaskCoordination::Scan::Unavailable)
        finish_attempt(remaining, Retry::Soon, "sd-unavailable");
    else if (waiting_for_catalog) finish_attempt(remaining, Retry::Wait, "wait-edf");
    else if (metadata_wait.pending()) finish_attempt(remaining, Retry::Wait, "wait-edf-metadata");
    else if (Turn::stop == Turn::Stop::InputsChanged || epoch != card_epoch() || observed_catalog != EdfCatalog::revision() ||
             rings != files_revision(FileScope::Oximetry) || live != files_revision(FileScope::LiveOximetry))
        finish_attempt(remaining, Retry::Soon, "inputs-changed");
    else finish_attempt(remaining, Retry::Failure, remaining & scan_work ? "scan-failed" :
                        remaining & BuildDays ? "seal-failed" : "csv-failed");
}
}

void start_archive() {
    static uint32_t files = UINT32_MAX, csv = UINT32_MAX, exports = UINT32_MAX;
    if (working.load() || TaskCoordination::local_scan() != TaskCoordination::Scan::Ready) return;
    const auto f = files_revision(FileScope::Oximetry), c = EdfCatalog::revision();
    const auto l = files_revision(FileScope::LiveOximetry);
    const auto e = files_revision(FileScope::OximetryExport);
    if (c != observed_catalog && !ReportOximetry::needs_catalog()) observed_catalog = c;
    unsigned changed = (f != files || c != observed_catalog ? ScanRings : 0u) | (l != csv ? ScanLive : 0u);
    if (e != exports) changed |= ScanExports;
    if (!(pending_work & BuildDays) && ReportOximetry::repair_requested()) changed |= RepairDays;
    if (waiting_for_archive_change) {
        if (f == files && l == csv && e == exports) return;
        changed = ScanRings | ScanLive | ScanExports;
        waiting_for_archive_change = false;
    }
    const unsigned work = changed | pending_work;
    // Ready and error both advance the EDF catalogue revision.
    if (waiting_for_catalog && !changed) return;
    if (!changed && metadata_wait.pending() && !metadata_wait.signalled()) return;
    if (!work || (!changed && int32_t(millis() - retry_at) < 0)) return;
    if (changed) retry_delay = 0;
    files = f;
    csv = l;
    exports = e;
    observed_catalog = c;
    waiting_for_catalog = false;
    working.store(true);
    if (xTaskCreate(
            [](void *arg) {
                const auto mask = reinterpret_cast<uintptr_t>(arg);
                archive_work(mask);
                vTaskDelete(nullptr);
            },
            "ring_csv", 6144, reinterpret_cast<void *>(uintptr_t(work)), 1, nullptr) != pdPASS) {
        finish_attempt(work, Retry::Failure, "task-create");
    }
}
}

#endif

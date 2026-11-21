#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_history.h"
#include "o2ring_csv.h"
#include "edf_catalog.h"
#include "airsense_state.h"
#include "debug_log.h"
#include "json_util.h"
#include <FS.h>
#include <atomic>
#include <new>

namespace O2Ring {
namespace {
using namespace SdStorage;
std::atomic<bool> working{false}, retry{false};

struct Turn : Session {
    ~Turn() {
        end();
    }
    bool acquire() {
        const auto start = millis();
        while (mounted() && local_access_allowed() && AirSenseState::local_background_allowed() &&
               millis() - start < 1500) {
            if (begin()) return true;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return false;
    }
};

// FAT names are copied before descending: there are only two background
// readers. Large directories stay in PSRAM, not on the BLE or recorder stack.
template <class T> struct Items {
    static_assert(std::is_trivially_copyable_v<T>);
    T *p = nullptr;
    size_t count = 0, capacity = 0;
    ~Items() {
        aircannect::Memory::free(p);
    }
    bool push(const T &item) {
        if (count == capacity) {
            size_t next = capacity ? capacity * 2 : 8;
            if (next > 65536) return false;
            auto *q = static_cast<T *>(
                aircannect::Memory::realloc_large(p, sizeof(T) * next, sizeof(T) * next <= 4096));
            if (!q) return false;
            p = q;
            capacity = next;
        }
        new (&p[count++]) T(item);
        return true;
    }
};

struct Name {
    char text[34]{};
};
bool digits(std::string_view s, size_t n) {
    return s.size() == n && s.find_first_not_of("0123456789") == s.npos;
}
template <class Accept>
bool names(const std::string &path, Items<Name> &items, bool dirs, Accept accept) {
    Turn sd;
    Reader dir;
    if (!sd.acquire()) return false;
    if (!dir.open(sd, path.c_str(), true))
        return sd.run([&](fs::FS &fs) { return !fs.exists(path.c_str()); });
    Reader::Entry e{};
    bool end;
    while (dir.next(e, end)) {
        if (end) return true;
        if (e.directory != dirs || !accept(std::string_view(e.name))) continue;
        Name name;
        if (strlcpy(name.text, e.name, sizeof(name.text)) >= sizeof(name.text) || !items.push(name))
            return false;
    }
    return false;
}

struct Bin : Recording {
    char peer[18]{};
    bool serial = false;
};
bool observe(Bin *bins, size_t count, const char *source, const std::string &path) {
    Turn sd;
    Reader file;
    if (!sd.acquire() || !file.open(sd, path.c_str())) return false;
    if (file.size() > 8192) return true;
    aircannect::JsonAllocator alloc;
    JsonDocument doc(&alloc);
    size_t n = file.size();
    auto *p = static_cast<uint8_t *>(aircannect::Memory::alloc_large(n, n <= 4096));
    if (!p) return false;
    bool ok = file.read_at(0, p, n > READ_CHUNK_BYTES ? READ_CHUNK_BYTES : n);
    if (ok && n > READ_CHUNK_BYTES)
        ok = file.read_at(READ_CHUNK_BYTES, p + READ_CHUNK_BYTES, n - READ_CHUNK_BYTES);
    auto err =
        ok ? deserializeJson(doc, p, n) : DeserializationError(DeserializationError::IncompleteInput);
    aircannect::Memory::free(p);
    if (!ok || err == DeserializationError::NoMemory) return false;
    if (err || !doc["utc_ms"].is<int64_t>() || !doc["ring_minus_utc_s"].is<int64_t>()) return true;
    const auto ids = doc["FileList"].as<JsonString>();
    if (ids.isNull()) return true;
    const char *peer = doc["ble"] | "";
    bool valid_peer = strlen(peer) == 17 && strspn(peer, "0123456789abcdefABCDEF:") == 17;
    bool serial = !strcmp(source, doc["serial"] | "");
    for (size_t i = 0; i < count; ++i) {
        auto before = bins[i].observed_ms;
        bins[i].observe(doc["utc_ms"], doc["ring_minus_utc_s"], {ids.c_str(), ids.size()});
        if (before != bins[i].observed_ms) {
            bins[i].serial = serial;
            if (valid_peer) strlcpy(bins[i].peer, peer, sizeof(bins[i].peer));
        }
    }
    return true;
}

struct Slice {
    uint32_t first;
    int64_t offset;
    bool paired;
};

int64_t timezone_offset(time_t when) {
    tm t{};
    if (!localtime_r(&when, &t)) return 0;
    return Air10Clock::civil_seconds(
               {t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec}) -
           when;
}

bool slices(const Bin &b, Items<Slice> &out) {
    uint32_t index = 0;
    while (index < b.samples) {
        const int64_t utc = b.utc + int64_t(index) * b.interval;
        EdfCatalog::ClockWindow w;
        if (!EdfCatalog::clock_window(utc, w)) return false;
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
            !out.push({index, w.offset, w.paired}))
            return false;
        index += uint32_t((end - utc + b.interval - 1) / b.interval);
    }
    return true;
}

bool convert(const std::string &root, const char *source, Bin &b) {
    const auto base = root + "/" + std::string(b.id, 8) + "/" + b.id;
    const auto bin = base + ".bin", csv = base + ".csv", part = csv + ".part", backup = csv + ".bak";
    Turn sd;
    Reader in;
    if (!sd.acquire() || !in.open(sd, bin.c_str())) return false;
    const auto input_revision = files_revision(FileScope::Oximetry);
    const auto catalog_revision = EdfCatalog::revision();
    uint8_t header[45];
    if (in.size() < sizeof(header)) return true;
    if (!in.read_at(0, header, sizeof(header))) return false;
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
    if (!slices(b, axis)) return false;
    const std::string signature = std::string("# Source=") + source + "/" + b.id + " Version=3 ";
    bool mixed = std::any_of(axis.p, axis.p + axis.count,
                             [&](const Slice &s) { return s.offset != axis.p[0].offset; });
    std::string meta =
        signature + "StartUTC=" + std::to_string(b.utc) + " Samples=" + std::to_string(b.samples) +
        " Interval=" + std::to_string(b.interval) +
        " OffsetSeconds=" + (mixed ? "mixed" : std::to_string(axis.p[0].offset)) + " RingClock=" +
        (b.listed        ? "listed"
         : b.observed_ms ? "inferred"
                         : "unconfirmed") +
        " BLE=" + b.peer + " SN=" + (b.serial ? source : "") + " Axis=";
    for (size_t i = 0; i < axis.count; ++i) {
        const auto &s = axis.p[i];
        meta += (i ? "," : "") + std::to_string(s.first) + ":" + std::to_string(s.offset) +
                (s.paired ? ":edf" : ":zone");
    }
    meta += "\r\n";
    meta += Columns;
    Reader old;
    if (old.open(sd, backup.c_str())) {
        std::string prefix(signature.size(), '\0');
        if (old.size() < prefix.size()) return true;
        if (!old.read_at(0, reinterpret_cast<uint8_t *>(prefix.data()), prefix.size())) return false;
        old.close();
        if (prefix != signature) return true;
        if (!sd.mutate(backup.c_str(), csv.c_str(), [&](fs::FS &fs) {
                return fs.exists(csv.c_str()) ? fs.remove(backup.c_str())
                                              : fs.rename(backup.c_str(), csv.c_str());
            })) return false;
    }
    if (old.open(sd, csv.c_str())) {
        char first[112];
        if (!csv_row(first, b.utc, axis.p[0].offset, header + b.layout.offset(0), b.layout)) return false;
        const auto expected = meta + first;
        const size_t n = std::min<uint64_t>(old.size(), expected.size());
        std::string prefix(n, '\0');
        for (size_t off = 0; off < n; off += READ_CHUNK_BYTES)
            if (!old.read_at(off, reinterpret_cast<uint8_t *>(prefix.data()) + off,
                             std::min(READ_CHUNK_BYTES, n - off)))
                return false;
        if (prefix == expected || prefix.compare(0, signature.size(), signature)) return true;
        old.close();
    } else if (!sd.run([&](fs::FS &fs) { return !fs.exists(csv.c_str()); }))
        return false;

    Writer out;
    if (!out.open(sd, part.c_str())) return false;
    size_t used = 0;
    uint64_t bytes = 0;
    auto *chunk = static_cast<uint8_t *>(aircannect::Memory::alloc_large(WRITE_CHUNK_BYTES));
    if (!chunk) return false;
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
    size_t slice = 0;
    uint8_t raw[640];
    for (uint32_t i = 0; i < b.samples;) {
        if (sd.yield_requested()) {
            if (!flush() || !out.finish(bytes)) return false;
            in.close();
            const auto files = files_revision();
            sd.end();
            if (!sd.acquire() || files_revision() != files ||
                files_revision(FileScope::Oximetry) != input_revision ||
                EdfCatalog::revision() != catalog_revision || !in.open(sd, bin.c_str()) ||
                !out.open(sd, part.c_str(), bytes))
                return false;
        }
        const size_t stride = b.layout.stride();
        size_t n = std::min<size_t>(sizeof(raw) / stride, b.samples - i);
        if (!in.read_at(b.layout.offset(i), raw, n * stride)) return false;
        for (size_t j = 0; j < n; ++j, ++i) {
            if (slice + 1 < axis.count && i == axis.p[slice + 1].first) ++slice;
            char row[112];
            const size_t len =
                csv_row(row, b.utc + int64_t(i) * b.interval, axis.p[slice].offset, raw + j * stride, b.layout);
            if (!len || (used + len > WRITE_CHUNK_BYTES && !flush())) return false;
            memcpy(chunk + used, row, len);
            used += len;
        }
    }
    in.close();
    return flush() && out.finish(bytes) &&
           !sd.publish_file(part.c_str(), csv.c_str(), true, backup.c_str());
}

bool archive_source(const char *source) {
    const auto root = std::string(Root) + "/" + source;
    Items<Name> days;
    if (!names(root, days, true, [](auto n) { return digits(n, 8); })) return false;
    Items<Bin> bins;
    for (size_t d = 0; d < days.count; ++d) {
        Items<Name> files;
        if (!names(root + "/" + days.p[d].text, files, false, [&](auto n) {
                return n.size() == 18 && n.substr(14) == ".bin" && n.substr(0, 8) == days.p[d].text;
            }))
            return false;
        for (size_t f = 0; f < files.count; ++f) {
            Bin b;
            if (b.identify({files.p[f].text, 14}) && !bins.push(b)) return false;
        }
    }
    if (!bins.count) return true;
    const auto clocks = root + "/clock";
    Items<Name> years;
    if (!names(clocks, years, true, [](auto n) { return digits(n, 4); })) return false;
    for (size_t y = 0; y < years.count; ++y) {
        const auto year = clocks + "/" + years.p[y].text;
        Items<Name> months;
        if (!names(year, months, true, [](auto n) { return digits(n, 2); })) return false;
        for (size_t m = 0; m < months.count; ++m) {
            const auto month = year + "/" + months.p[m].text;
            Items<Name> files;
            if (!names(month, files, false, [](auto n) {
                    return n.size() == 18 && digits(n.substr(0, 13), 13) && n.substr(13) == ".json";
                }))
                return false;
            for (size_t i = 0; i < files.count; ++i)
                if (!observe(bins.p, bins.count, source, month + "/" + files.p[i].text)) return false;
        }
    }
    for (size_t i = 0; i < bins.count; ++i)
        if (!convert(root, source, bins.p[i])) return false;
    return true;
}

bool scan() {
    Items<Name> sources;
    if (!names(Root, sources, true, valid_source)) return false;
    for (size_t i = 0; i < sources.count; ++i)
        if (!archive_source(sources.p[i].text)) return false;
    return true;
}
}

void start_archive() {
    static uint32_t files = UINT32_MAX, catalog, last_try;
    if (working.load() || !mounted() || !local_access_allowed() ||
        !AirSenseState::local_background_allowed())
        return;
    const auto f = files_revision(FileScope::Oximetry), c = EdfCatalog::revision();
    if (f == files && c == catalog && !retry.load()) return;
    if (retry.load() && millis() - last_try < 5000) return;
    files = f;
    catalog = c;
    last_try = millis();
    working.store(true);
    if (xTaskCreate(
            [](void *) {
                retry.store(!scan());
                working.store(false);
                vTaskDelete(nullptr);
            },
            "ring_csv", 6144, nullptr, 1, nullptr) != pdPASS) {
        retry.store(true);
        working.store(false);
    }
}
}
#endif

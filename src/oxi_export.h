#pragma once

#include "oxi_archive_walk.h"
#include "oxi_export_path.h"
#include "crc.h"

namespace OxiExport {
using SdStorage::Session;
using SdStorage::Reader;

enum class Read { Missing, Ok, Error };
inline Read open(const Session &sd, const std::string &path, Reader &file) {
    if (file.open(sd, path.c_str())) return Read::Ok;
    return sd.run([&](fs::FS &fs) { return !fs.exists(path.c_str()); }) ? Read::Missing : Read::Error;
}

template<class T> Read read(const Session &sd, const std::string &path, T &value) {
    Reader r;
    auto state = open(sd, path, r);
    if (state != Read::Ok) return state;
    return r.size() == sizeof(value) && r.read_at(0, reinterpret_cast<uint8_t *>(&value), sizeof(value))
        ? Read::Ok : Read::Error;
}

template<class T> bool save(const Session &sd, const std::string &path, const T &value) {
    const auto part = path + ".part";
    SdStorage::Writer w;
    if (!sd.ensure_parent(path.c_str(), false) || !w.open(sd, part.c_str()) ||
        !w.write(reinterpret_cast<const uint8_t *>(&value), sizeof(value)) || !w.finish(sizeof(value)))
        return false;
    return sd.mutate(path.c_str(), [&](fs::FS &fs) {
        return (!fs.exists(path.c_str()) || fs.remove(path.c_str())) && fs.rename(part.c_str(), path.c_str());
    });
}

struct File {
    std::string local, relative, receipt;
    uint64_t size;
    // Check the producer's CSV header too: a corrected EDF offset can leave
    // both the length and the coarse FAT modification time unchanged.
    struct Stamp {
        uint64_t size;
        int64_t modified;
        uint32_t prefix, reserved;
        bool operator==(const Stamp &o) const {
            return size == o.size && modified == o.modified && prefix == o.prefix;
        }
    } stamp;
};

inline bool revision(const Session &sd, const std::string &dir, uint64_t &out) {
    Reader r;
    const auto state = open(sd, dir + ".rev", r);
    out = state == Read::Ok ? r.size() : 0; // Archives predating the marker start at zero.
    return state != Read::Error;
}

inline bool inspect(const Session &sd, const std::string &source, const std::string &name,
                    Kind kind, bool csv_only, File &f, bool &eligible) {
    eligible = false;
    Reader local;
    if (!local.open(sd, f.local.c_str())) return false;
    f.size = local.size();
    f.stamp = {f.size, local.modified(), 0, 0};
    if (kind == Kind::Csv) {
        char buf[512];
        size_t n = std::min<uint64_t>(f.size, sizeof(buf));
        if (!local.read_at(0, reinterpret_cast<uint8_t *>(buf), n)) return false;
        f.stamp.prefix = crc32_ieee(reinterpret_cast<const uint8_t *>(buf), n);
        std::string_view prefix(buf, n);
        if (csv_only) {
            const auto id = OximetryCsv::live_file(name) ? name : name.substr(0, name.size()-4);
            const auto signature = "# Source=" + source + "/" + id +
                                   " Version=3 ";
            if (prefix.substr(0, signature.size()) != signature) return true;
            size_t pos = 0;
            for (;;) {
                const auto end = prefix.find('\n');
                if (end != prefix.npos) { pos += end + 1; break; }
                pos += prefix.size();
                n = std::min<uint64_t>(f.size - pos, sizeof(buf));
                if (!n) break;
                if (!local.read_at(pos, reinterpret_cast<uint8_t *>(buf), n)) return false;
                prefix = {buf, n};
            }
            constexpr size_t columns = sizeof(OximetryCsv::Columns) - 1;
            if (f.size <= pos + columns + 2) return true;
            char header[columns], tail[2];
            if (!local.read_at(pos, reinterpret_cast<uint8_t *>(header), columns) ||
                !local.read_at(f.size - 2, reinterpret_cast<uint8_t *>(tail), 2)) return false;
            if (memcmp(header, OximetryCsv::Columns, columns) || memcmp(tail, "\r\n", 2))
                return true;
        }
    }
    eligible = true;
    return true;
}

// Do not hold a directory reader across an upload or a storage yield.
template<class Visit, class Stop>
bool walk(const Session &sd, const std::string &account, bool csv_only, std::string_view preference,
          const char *from, const char *to, bool check_only, Visit visit, Stop stop) {
    using namespace OxiArchive;
    Items<Name> sources;
    if (preference.empty()) return true;
    if (!names(sd, OximetryCsv::Root, sources, true, [&](auto s) {
        return O2Ring::valid_source(s) && (!csv_only || s == preference);
    })) return false;
    for (size_t s = 0; s < sources.count; ++s) {
        const std::string source = sources.p[s].text;
        const std::string base = std::string(OximetryCsv::Root) + "/" + source;
        struct Day { char text[9]; bool directory; uint64_t rev; };
        Items<Day> dates;
        if (stop() || !entries(sd, base, [&](const Reader::Entry &entry) {
            std::string_view d(entry.name);
            if (!entry.directory) {
                if (d.size() != 12 || d.substr(8) != ".rev") return true;
                d = d.substr(0, 8);
            }
            if (!digits(d, 8) || (*from && (d < from || d > to))) return true;
            Day day{{}, entry.directory, entry.directory ? 0 : entry.size};
            d.copy(day.text, 8);
            return dates.push(day);
        })) return false;
        if (dates.count > 1) std::sort(dates.p, dates.p + dates.count,
            [](const Day &a, const Day &b) {
                const int cmp = strcmp(a.text, b.text);
                return cmp ? cmp > 0 : a.directory > b.directory;
            });
        for (size_t d = 0; d < dates.count; ++d) {
            if (!dates.p[d].directory) continue;
            const std::string date = dates.p[d].text, dir = base + "/" + date;
            const auto state = account + "/ox/" + source + "/" + date;
            const uint64_t rev = d + 1 < dates.count && date == dates.p[d+1].text ? dates.p[d+1].rev : 0;
            uint64_t saved;
            if (stop()) return false;
            const auto day = read(sd, state + ".done", saved);
            if (day == Read::Error) return false;
            if (rev && day == Read::Ok && saved == rev) continue;
            struct Filename { char text[41]; };
            Items<Filename> files;
            if (!names(sd, dir, files, false, [&](auto n) {
                auto k = recording(source, date, n);
                return k == Kind::Csv || (!csv_only && k == Kind::Bin);
            })) return false;
            for (size_t i = 0; i < files.count; ++i) {
                if (stop()) return false;
                const std::string name = files.p[i].text;
                File f{dir + "/" + name, source + "/" + date + "/" + name, state + "/" + name, 0, {}};
                bool eligible;
                if (!inspect(sd, source, name, recording(source, date, name), csv_only, f, eligible))
                    return false;
                if (!eligible) continue;
                File::Stamp confirmed{};
                auto receipt = read(sd, f.receipt + ".done", confirmed);
                if (receipt == Read::Error) return false;
                if (receipt == Read::Ok && confirmed == f.stamp) continue;
                if (!visit(f) || (!check_only && !save(sd, f.receipt + ".done", f.stamp))) return false;
                if (!check_only && csv_only) {
                    const auto journal = f.receipt + ".import";
                    if (!sd.mutate(journal.c_str(), [&](fs::FS &fs) {
                        return !fs.exists(journal.c_str()) || fs.remove(journal.c_str());
                    }))
                        return false;
                }
            }
            if (!check_only && rev) {
                uint64_t now;
                if (!revision(sd, dir, now) || now != rev || !save(sd, state + ".done", rev)) return false;
            }
        }
    }
    return true;
}
}

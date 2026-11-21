#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_archive_walk.h"
#include "oxi_live.h"
#include "oximetry_csv.h"
#include <algorithm>

bool OxiLive::recover_partials() {
    using namespace OxiArchive;
    using namespace OximetryCsv;
    Items<Name> sources;
    if (!names(Root, sources, true, [](std::string_view s) {
            return s == "udp" || (s.size() == 16 && s.substr(0, 4) == "ble-" &&
                                  s.substr(4).find_first_not_of("0123456789abcdef") == s.npos);
        }))
        return false;
    for (size_t i = 0; i < sources.count; ++i) {
        const std::string root = std::string(Root) + "/" + sources.p[i].text + "/";
        struct Partial {
            char text[48];
        };
        Items<Partial> parts;
        if (!names(root.substr(0, root.size() - 1), parts, false, [](std::string_view s) {
                return s.size() == 45 && s.substr(0, 5) == "live-" && digits(s.substr(5, 8), 8) &&
                       s[13] == '-' && digits(s.substr(14, 13), 13) && s[27] == '-' &&
                       s.substr(28, 8).find_first_not_of("0123456789abcdef") == s.npos &&
                       s.substr(36) == ".csv.part";
            }))
            return false;
        for (size_t j = 0; j < parts.count; ++j) {
            const std::string name = parts.p[j].text;
            const auto part = root + name;
            if (open_partial(part.c_str())) continue;
            const auto id = name.substr(0, name.size() - 5);
            const auto final = root + name.substr(5, 8) + "/" + id;
            Turn sd;
            Reader file;
            if (!sd.acquire() || !file.open(sd, part.c_str())) return false;
            char head[384], tail[112];
            const auto size = file.size();
            const size_t h = std::min<uint64_t>(size, sizeof(head)),
                         t = std::min<uint64_t>(size, sizeof(tail));
            if (!file.read_at(0, reinterpret_cast<uint8_t *>(head), h) ||
                !file.read_at(size - t, reinterpret_cast<uint8_t *>(tail), t))
                return false;
            file.close();
            const std::string_view prefix(head, h);
            const std::string signature =
                std::string("# Source=") + sources.p[i].text + "/" + id + " Version=3 ";
            const auto eol = prefix.find("\r\n");
            if (prefix.substr(0, signature.size()) != signature || eol == prefix.npos ||
                prefix.substr(eol + 2, sizeof(Columns) - 1) != Columns)
                continue;
            size_t end = t;
            while (end && tail[end - 1] != '\n') --end;
            const uint64_t length = size - t + end;
            const size_t header = eol + 2 + sizeof(Columns) - 1;
            bool conflict = false;
            if (!sd.run([&](fs::FS &fs) {
                    conflict = fs.exists(final.c_str());
                    return true;
                }))
                return false;
            if (conflict || !end || length < header) continue;
            if (length == header) {
                if (!sd.mutate(part.c_str(), [&](fs::FS &fs) { return fs.remove(part.c_str()); }))
                    return false;
                continue;
            }
            if (length != size) {
                Writer trim;
                if (!trim.open(sd, part.c_str(), length, true) || !trim.finish(length)) return false;
            }
            if (!sd.ensure_parent(final.c_str()) ||
                sd.publish_file(part.c_str(), final.c_str(), false, nullptr))
                return false;
        }
    }
    return true;
}
#endif

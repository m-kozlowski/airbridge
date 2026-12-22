#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_archive_walk.h"
#include "oxi_live.h"
#include "oximetry_csv.h"
#include <algorithm>

namespace {
using namespace OxiArchive;
using namespace OximetryCsv;
struct RecoveryTurn : Session {
    ~RecoveryTurn() { end(); }
    bool acquire() {
        const auto start = millis();
        while (mounted() && local_access_allowed() && AirSenseState::local_background_allowed() &&
               !TaskCoordination::runtime.activity().background_paused() && millis() - start < 1500) {
            if (begin()) return true;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return false;
    }
};
bool partial_name(std::string_view s) {
    return s.size() == 45 && s.substr(40) == ".part" && live_file(s.substr(0, 40));
}

bool publish_partial(Session &sd, const std::string &part, const std::string &source, const std::string &id) {
    if (OxiLive::open_partial(part.c_str())) return true;
    const auto final = OximetryCsv::source_day(source, id.substr(5, 8)) + "/" + id;
    Reader file;
    if (!file.open(sd, part.c_str())) return false;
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
        std::string("# Source=") + source + "/" + id + " Version=3 ";
    const auto eol = prefix.find("\r\n");
    if (prefix.substr(0, signature.size()) != signature || eol == prefix.npos ||
        prefix.substr(eol + 2, sizeof(Columns) - 1) != Columns)
        return true;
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
    if (conflict || !end || length < header) return true;
    if (length == header) {
        return sd.mutate(part.c_str(), [&](fs::FS &fs) { return SdStorage::remove_file(part.c_str()); });
    }
    if (length != size) {
        Writer trim;
        if (!trim.open(sd, part.c_str(), length, true) || !trim.finish(length)) return false;
    }
    if (!sd.ensure_parent(final.c_str()) ||
        sd.publish_file(part.c_str(), final.c_str(), false, nullptr))
        return false;
    return true;
}

bool drain_directory(const std::string &directory, const std::string &legacy_source) {
    RecoveryTurn sd;
    return sd.acquire() && entries(sd, directory, [&](const Reader::Entry &e) {
        if (TaskCoordination::runtime.activity().background_paused() || sd.yield_requested()) return false;
        if (e.directory) return true;
        std::string_view name(e.name), source(legacy_source);
        if (source.empty()) {
            const auto sep = name.find('+');
            if (sep == name.npos || !live_source(name.substr(0, sep))) return true;
            source = name.substr(0, sep);
            name.remove_prefix(sep + 1);
        }
        return !partial_name(name) || publish_partial(sd, directory + "/" + e.name, std::string(source),
                                                      std::string(name.substr(0, 40)));
    });
}
}

bool OxiLive::recover_partials(bool include_legacy) {
    if (!recording_days(PendingDir,"",nullptr,[&](const char *day) {
        return drain_directory(OximetryCsv::day_directory(std::string(PendingDir),day),{});
    })) return false;
    if (!include_legacy) return true;
    Items<Name> sources;
    if (!names(Root,sources,true,live_source)) return false;
    for (size_t i=0;i<sources.count;++i) {
        const auto source=sources.p[i].text;
        if (!drain_directory(std::string(Root)+"/"+source,source)) return false;
    }
    return true;
}
#endif

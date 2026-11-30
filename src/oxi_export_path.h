#pragma once

#include "o2ring_import.h"
#include "oximetry_csv.h"

namespace OxiExport {
enum class Kind { Other, Bin, Csv };

inline Kind recording(std::string_view source, std::string_view day, std::string_view name) {
    if (!O2Ring::valid_source(source) || day.size() != 8 ||
        day.find_first_not_of("0123456789") != day.npos) return Kind::Other;
    if (OximetryCsv::live_source(source) && OximetryCsv::live_file(name) &&
        name.substr(5, 8) == day) return Kind::Csv;
    if (name.size() != 18 || name.substr(0, 8) != day ||
        name.substr(8, 6).find_first_not_of("0123456789") != name.npos) return Kind::Other;
    return name.substr(14) == ".csv" ? Kind::Csv : name.substr(14) == ".bin" ? Kind::Bin : Kind::Other;
}

inline std::string_view day_path(std::string_view path) {
    constexpr std::string_view root = OximetryCsv::Root;
    if (path.size() <= root.size() || path.substr(0, root.size()) != root || path[root.size()] != '/')
        return {};
    const auto start = root.size() + 1, slash = path.find('/', start);
    if (slash == path.npos || path.size() < slash + 18 ||
        path[slash + 5] != '/' || path[slash + 8] != '/' || path[slash + 17] != '/') return {};
    const auto day = path.substr(slash + 9, 8);
    if (path.substr(slash + 1, 4) != day.substr(0, 4) || path.substr(slash + 6, 2) != day.substr(4, 2)) return {};
    return recording(path.substr(start, slash - start), day, path.substr(slash + 18)) == Kind::Other
        ? std::string_view{} : path.substr(0, slash + 17);
}

// Advance before rename: an interrupted publication may cause an extra scan,
// but a visible recording can never be hidden behind the previous receipt.
template<class FS> bool advance_revision(FS &fs, const std::string &marker) {
    auto file = fs.open(marker.c_str(), "a");
    if (!file || file.write(static_cast<uint8_t>('\n')) != 1) return false;
    file.flush();
    bool ok = !file.getWriteError();
    file.close();
    return ok;
}

template<class FS> bool before_publish(FS &fs, const char *path) {
    const auto day = day_path(path);
    return day.empty() || advance_revision(fs, std::string(day) + ".rev");
}
}

namespace O2Ring {
template<class FS> bool before_install(FS &fs, const char *path, bool replace) {
    const std::string_view name(path);
    if (name.size() < 4 || name.substr(name.size() - 4) != ".bin" || OxiExport::day_path(name).empty()) return true;
    const auto marker = std::string(path) + ".rev";
    if (replace) return true; // UploadRestore applies the intent's target after installation.
    return !fs.exists(marker.c_str()) || SdStorage::remove_file(marker.c_str());
}
}

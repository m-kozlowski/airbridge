#pragma once

#include "oxi_export.h"
#include <functional>

namespace SleepHqOximetry {
using Stop = std::function<bool()>;
enum class VisitResult { Confirmed, Rejected, Error };
using Visit = std::function<VisitResult(const OxiExport::File &)>;
using Downloads = std::function<bool(const char *)>;
struct Journal;
using CheckUpload = std::function<bool(const char *name, const Journal &, bool &found)>;

// Runs on the export worker. A count observes the same selection and
// precedence as an upload but never acknowledges a recording or directory.
bool sync(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin = false,
          uint32_t download_policy = 0, const CheckUpload &check_upload = {});
}

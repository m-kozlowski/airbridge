#pragma once

#include "oxi_export.h"
#include "oxi_registry_pages.h"
#include <functional>

namespace SleepHqOximetry {
using Stop = std::function<bool()>;
enum class VisitResult { Confirmed, Rejected, Deferred, Error };

// Resume at the unacknowledged recording. Never retain the open catalog,
// SD lease or receipt batch across a status wait.
struct CatalogWork;
struct Cursor {
    struct Free { void operator()(CatalogWork *) const; };
    std::unique_ptr<CatalogWork, Free> local;
    OxiDayRegistry::V6::RecordingRow before{};
    using Checkpoint = OxiExport::Progress::Checkpoint;
    std::unique_ptr<Checkpoint, decltype(&aircannect::Memory::free)> checkpoint{nullptr, aircannect::Memory::free};
    unsigned overlap = 0;
    bool checked = false, reserved = false, counterpart = false, remember = false;
    bool visiting = false;
    uint64_t archive = 0;
    uint32_t version = 0, files = 0, generation = 0;
    unsigned date_index = 0;
    bool complete = true, full = false, overflow = false, restored = false;
};
using Visit = std::function<VisitResult(const OxiExport::File &)>;
using Downloads = std::function<bool(const char *)>;
struct Journal;
using CheckUpload = std::function<bool(const char *name, const Journal &, bool &found)>;

// Runs on the export worker. A count observes the same selection and
// precedence as an upload but never acknowledges a recording or directory.
bool sync(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin = false,
          uint32_t download_policy = 0, const CheckUpload &check_upload = {}, Cursor *resume = nullptr,
          ExportSync::LocalBudget *budget = nullptr);
}

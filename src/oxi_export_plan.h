#pragma once

#include "oxi_export.h"
#include "oxi_registry_pages.h"
#include <functional>

namespace OxiExport::Plan {
using Stop = std::function<bool()>;
// A staged file is part of a multi-file import. Keep it pending until
// the service returns a per-recording result for the whole submission.
enum class VisitResult { Confirmed, Rejected, Staged, Deferred, Error };

// Resume at the unacknowledged recording. Never retain the open catalog,
// SD lease or receipt batch across a status wait.
struct CatalogWork;
struct Cursor {
    using Checkpoint = OxiExport::Progress::Checkpoint;
    struct Free {
        void operator()(CatalogWork *) const;
        void operator()(Checkpoint *) const;
    };
    std::unique_ptr<CatalogWork, Free> local;
    std::unique_ptr<Checkpoint, Free> checkpoint;
    OxiDayRegistry::V6::PathKey before{};
    OxiDayRegistry::V6::UtcIndex::Position utc{};
    unsigned overlap = 0;
    bool checked = false, reserved = false, counterpart = false, remember = false;
    bool visiting = false, staging = false;
    uint64_t archive = 0;
    uint32_t version = 0, files = 0, generation = 0, mount = 0, sequence = 0;
    unsigned date_index = 0;
    bool complete = true, full = false, restored = false;
    bool counting = false;
    char account[sizeof("/airbridge/xxx_00000000")]{};

    // Drop local scratch pages while a peer runs. A network wait may
    // already have handed its last UTC leaf to the worker.
    void park();
};

// The export worker gives the shared upload page back before counting.
void release_utc_page();

// These views are valid only during the visit. The stamp and size cover
// the whole original, even for a service that starts at the CSV columns.
struct Selection : File {
    const ReportOximetry::Original &recording;
    uint32_t identity_key;
    Kind kind;
    uint64_t csv_offset;
    int64_t csv_local_start;
};
using Visit = std::function<VisitResult(const Selection &)>;
using Staged = std::function<bool(const ReportOximetry::Original &)>;
using Downloads = std::function<bool(const char *)>;

// Optional for services with per-file imports. Keep only the local receipt
// across SD turns. Only the current caller can query the remote import.
struct Imports {
    struct Record {
        uint8_t bytes[sizeof(ExportRecords::Table::Row::data)];
        size_t size = 0;
    };
    enum class Claim { None, Rejected, Pending };

    virtual bool read(ExportRecords::Batch &, const std::string &key, Record &) const = 0;
    virtual Claim match(const Record &, const File::Stamp &) const = 0;
    virtual bool uploaded(const char *name, const Record &, bool &found) const = 0;
    virtual bool clear(ExportRecords::Batch &, const std::string &key) const = 0;
};

uint32_t selection_key(std::string_view pref, const char *from, const char *to,
                       bool prefer_bin, uint32_t download_policy);

// Runs on the export worker. A count observes the same selection and
// precedence as an upload but never acknowledges a recording or directory.
bool walk(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin = false,
          uint32_t download_policy = 0, const Imports *imports = nullptr, Cursor *resume = nullptr,
          ExportSync::LocalBudget *budget = nullptr, const Staged &staged = {}, uint32_t first_date = 0);
}

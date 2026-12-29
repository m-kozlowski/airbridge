#pragma once

#include <memory>
#include <string.h>

#include "cloud_import_client.h"
#include "export_files.h"
#include "export_records.h"

namespace CloudImport {

using Digest = std::array<uint8_t, 16>;
using Session = SdStorage::Session;
using RecordingFiles = ExportSync::RecordingFiles;

struct Binding {
    // All destinations use an eight-hex-digit directory. Check the full
    // account fingerprint before consulting anything in that directory.
    aircannect::ExportAccount owner;
    uint32_t declined = 0;
};

// Only Binding is persisted. Selection and wire rules belong to the
// registered protocol and are shared by inventory, transfer and recovery.
struct Rules {
    enum class Files : uint8_t { All, ResMed };
    aircannect::ImportFormat format{};
    Files files = Files::All;
    bool identification_crc = true;
    bool join_noon = false;
    bool group_sessions = false;
    uint8_t oximetry_mib = 4;

    bool include_root(unsigned i) const {
        return identification_crc || i != RecordingFiles::IdentificationCrc;
    }
    constexpr bool resmed() const { return files == Files::ResMed; }
    template<size_t N>
    bool continuation(const char (&prefix)[N]) const {
        static_assert(N >= sizeof("YYYYMMDD_HHMMSS"));
        return join_noon && !strncmp(prefix + 8, "_120000", 7);
    }
    bool continuation(const char *day, const char (&prefix)[16]) const {
        return continuation(prefix) && !strncmp(day, prefix, 8);
    }
    bool continuation(const EdfCatalog::Entry &entry) const {
        return continuation(entry.therapy_day, entry.file_prefix);
    }
};

struct Account : Binding {
    ExportSync::Engine destination;
    Rules rules{};
    uint32_t key() const { return SdStorage::get_le32(owner.fingerprint.data()); }
    std::string directory() const;
    const char *bind(const Session &sd);
    bool mark_refusals(const Session &sd, uint32_t firmware);
};

enum class Outcome : uint8_t { Pending, Stored, Confirmed, Refused, Failed, Retry, Skipped };

struct File {
    struct Version {
        // Raw FAT time for comparison with the DATALOG audit.
        // Oximetry uses the archive's Unix modification time.
        int64_t modified;
        Digest hash;
        uint32_t size;
        // CSV prefix CRC or BIN revision. CPAP uses the catalog identity.
        uint32_t identity;
        uint16_t offset, prior;
        uint8_t index;
        Outcome outcome;
        uint8_t reason; // One-based index into this import's refusal messages.
        uint8_t continuation;
    } version;
    char name[41];

    bool root() const { return version.index < RecordingFiles::RootCount; }
    uint32_t length() const { return version.size - version.offset; }
    std::string remote_name() const;
};

struct Batch {
    // Split on session boundaries to bound the active list to 4 KiB.
    static constexpr unsigned Sessions = 4, Recordings = aircannect::ImportFormat::MaxRecordings;
    static constexpr unsigned Limit = RecordingFiles::RootCount + Sessions * RecordingFiles::PerSession;
    // Reserve room for all distinct CPAP refusals in a saved batch.
    // Every oximeter recording can have its own error.
    using Reason = aircannect::ImportReason;
    static constexpr unsigned CpapReasons = 4;
    static_assert(Limit * sizeof(File) + CpapReasons * sizeof(Reason) <= 4096);
    static_assert(Recordings * (sizeof(File) + sizeof(Reason)) <= 4096);

    // Air10 BRP, PLD, EVE and CSL. The ResMed importer has no SAD part.
    static constexpr uint16_t BundleMask = (1u << 0) | (1u << 2) | (1u << 6) | (1u << 8);
    static constexpr unsigned MinBrp = 4096;
    static constexpr unsigned BundleFiles = __builtin_popcount(BundleMask);
    static constexpr unsigned BundleSessions = (Limit - RecordingFiles::root_count(false)) / BundleFiles;
    static constexpr uint16_t detail_mask(const Rules &rules) {
        return rules.resmed() ? BundleMask : (1u << RecordingFiles::PerSession) - 1;
    }
    static constexpr unsigned sessions_per_group(const Rules &rules) {
        return (Limit - RecordingFiles::root_count(rules.identification_crc)) /
               __builtin_popcount(detail_mask(rules));
    }

    enum class Slot : uint8_t { Main, PostTherapy };
    enum class Phase : uint8_t { Planned, Receiving, Processing, Terminal, Verifying, Preparing };
    struct Header {
        uint32_t firmware, policy;
        uint16_t count;
        Phase phase;
        char day[9], source[33];
        uint8_t reasons;
    } header{};
    aircannect::ExportUuid id{};
    using Free = decltype(&aircannect::Memory::free);
    std::unique_ptr<File[], Free> files{nullptr, aircannect::Memory::free};
    std::unique_ptr<Reason[], Free> reasons{nullptr, aircannect::Memory::free};
    unsigned capacity = 0;

    // A single POST can create several sessions. Preserve every UUID
    // until the service reports the result of the entire group.
    struct Group {
        uint32_t csv_bytes = 0; // Converted ViHealth payload, including the header.
        uint8_t count = 0, deferred = 0;
    } group;
    std::unique_ptr<aircannect::ExportUuid[], Free> sessions{nullptr, aircannect::Memory::free};

    bool oximetry() const { return header.source[0]; }
    bool fits(const Rules &rules) const {
        return header.count <= (oximetry() ? rules.format.recordings : Limit);
    }
    bool terminal() const { return header.phase == Phase::Terminal; }
    uint32_t file_limit(const Account &account) const {
        return (!oximetry() ? 50u : account.rules.oximetry_mib) * 1024 * 1024;
    }
    File *add(const char *name);
    void path(const File &file, char (&out)[128]) const;
    void folder(const File &file, char (&out)[24]) const;
    bool signature(Digest &out) const;
    unsigned reason_limit() const { return oximetry() ? header.count : CpapReasons; }
    bool reserve_reasons();
    size_t retained_bytes() const;
    bool reject(File &file, Outcome outcome, const Reason &reason);

    ExportRecords::State load(const Session &sd, const Account &account, Slot slot);
    bool save(const Session &sd, const Account &account, Slot slot) const;
};

// Completed files in an otherwise incomplete session survive a new
// import. Only the exact version acknowledged by the service earns a bit.
struct Receipt {
    uint32_t identity;
    uint16_t present, sent;
    uint32_t versions[RecordingFiles::PerSession]{};

    static uint32_t identity_of(const EdfCatalog::Entry &entry);
    static uint32_t stamp(uint32_t size, uint32_t modified);
    bool ignored(const Rules &rules) const { return rules.resmed() && !present; }
    bool complete() const { return present && present == sent; }
    const char *read(const Session &sd, const Account &account, const EdfCatalog::Entry &entry,
                     ExportRecords::SessionReceipts &rows, SdStorage::Reader &observations);
    bool confirm(const Session &sd, const Account &account, const Batch &batch, unsigned index);
    bool save(const Session &sd, const Account &account, const char *file) const;

private:
    bool load(const Session &sd, const Account &account, const char *prefix, uint32_t epoch,
              ExportRecords::SessionReceipts *rows);
};

struct Refusal {
    Digest digest;
    uint32_t firmware, size;
    char reason[sizeof(Batch::Reason::text)];

    static std::string path(const Account &account, const Batch &batch, const File *file);
    bool lookup(const Session &sd, const Account &account, const Batch &batch,
                const File *file, const Digest &signature, bool &match);
    bool save(const Session &sd, Account &account, const Batch &batch, const File *file);
};

}  // namespace CloudImport

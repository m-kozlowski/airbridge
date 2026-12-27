#pragma once

#include <memory>

#include "aerivue_client.h"
#include "export_files.h"
#include "export_records.h"

namespace Aerivue {

using Digest = std::array<uint8_t, 16>;
using Session = SdStorage::Session;
using RecordingFiles = ExportSync::RecordingFiles;

struct Account {
    // All destinations use an eight-hex-digit directory. Check the full
    // account fingerprint before consulting anything in that directory.
    aircannect::AerivueAccount owner;
    uint32_t declined = 0;
    uint32_t key() const { return SdStorage::get_le32(owner.fingerprint.data()); }
    std::string directory() const;
    const char *bind(const Session &sd);
    bool mark_refusals(const Session &sd, uint32_t firmware);
};

enum class Outcome : uint8_t { Pending, Stored, Confirmed, Refused, Failed, Retry, Skipped };

struct File {
    struct Version {
        int64_t modified;
        Digest hash;
        uint32_t size;
        // CSV prefix CRC or BIN revision. CPAP uses the catalog identity.
        uint32_t identity;
        uint16_t offset, prior;
        uint8_t index;
        Outcome outcome;
        uint8_t reason; // One-based index into this import's refusal messages.
    } version;
    char name[41];
    // Recomputed during the terminal read, including after a restart.
    uint32_t stamp;

    bool root() const { return version.index < RecordingFiles::RootCount; }
    uint32_t length() const { return version.size - version.offset; }
    std::string remote_name() const;
};

struct Batch {
    // Until the first journal save a paused hash owns its file list.
    // Split on session boundaries so even that pause fits in 4 KiB.
    static constexpr unsigned Sessions = 4, Recordings = 24;
    static constexpr unsigned Limit = RecordingFiles::RootCount + Sessions * RecordingFiles::PerSession;
    // CPAP can report file_too_large, http_413, not_stored and one
    // import-wide error. Every oximeter recording can have its own error.
    struct Reason { char text[48]; };
    static constexpr unsigned CpapReasons = 4;
    static_assert(Limit * sizeof(File) + CpapReasons * sizeof(Reason) <= 4096);
    static_assert(Recordings * (sizeof(File) + sizeof(Reason)) <= 4096);

    enum class Phase : uint8_t { Planned, Receiving, Processing, Terminal };
    struct Header {
        uint32_t firmware, policy;
        uint16_t count;
        Phase phase;
        char day[9], source[33];
        uint8_t reasons;
    } header{};
    aircannect::AerivueImportId id{};
    using Free = decltype(&aircannect::Memory::free);
    std::unique_ptr<File[], Free> files{nullptr, aircannect::Memory::free};
    std::unique_ptr<Reason[], Free> reasons{nullptr, aircannect::Memory::free};
    unsigned capacity = 0;

    bool oximetry() const { return header.source[0]; }
    bool terminal() const { return header.phase == Phase::Terminal; }
    uint32_t file_limit() const { return (oximetry() ? 4u : 50u) * 1024 * 1024; }
    File *add(const char *name);
    void path(const File &file, char (&out)[128]) const;
    void folder(const File &file, char (&out)[24]) const;
    bool signature(Digest &out) const;
    unsigned reason_limit() const { return oximetry() ? header.count : CpapReasons; }
    bool reserve_reasons();
    size_t retained_bytes() const;
    bool reject(File &file, Outcome outcome, const char *message, const char *key);
    bool finish(const aircannect::AerivueImportResult &result, const char *key);

    bool load(const Session &sd, const Account &account);
    bool save(const Session &sd, const Account &account) const;
};

// Completed files in an otherwise incomplete session survive a new
// import. Only the exact version acknowledged by the service earns a bit.
struct Receipt {
    uint32_t identity;
    uint16_t present, sent;
    uint32_t versions[RecordingFiles::PerSession]{};

    static uint32_t identity_of(const EdfCatalog::Entry &entry);
    static uint32_t stamp(uint32_t size, uint32_t modified);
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

}  // namespace Aerivue

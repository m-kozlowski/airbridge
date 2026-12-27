#pragma once

#include "report_artifact.h"
#include "report_edf.h"
#include "sd_storage.h"
#include "large_text_buffer.h"
#include <atomic>

namespace ReportArtifact {

// Increment when document/checkpoint or numeric producer semantics change,
// including changes that keep the public tile wire VERSION unchanged.
constexpr uint16_t PRODUCER_VERSION = 1;

struct Selection {
    uint16_t id;
    uint16_t signal;
    double scale;
    const char *label;
    const char *unit;
};

struct Publication {
    uint8_t digest[32] = {}, source[32] = {};
    uint32_t bytes = 0, alias = 0;
};

enum class Lookup : uint8_t { Missing, Ready, Invalid, Failed };

// Day metadata is streamed; no history-sized resident table is retained.
// Retired rows keep immutable bodies addressable without selecting them as heads.
struct DayRecord {
    enum Kind : uint8_t { DocumentRow = 1, TileRow = 2 };
    enum Tag : uint8_t { Generic = 0, Day, Period, Events, Histograms,
        Brp, Pld, Sad };
    enum Flag : uint8_t { Refused = 1, Retired = 2 };
    uint8_t kind = 0, tag = 0, flags = 0, reserved = 0;
    uint32_t alias = 0, bytes = 0, generation = 0;
    uint8_t key[32] = {}, digest[32] = {}, source[32] = {};
    uint32_t date = 0, clock = 0, name_generation = 0;
};
static_assert(sizeof(DayRecord) == 124, "day record stays below one wire row");
// Producer and GC turns borrow their own rows. A download borrows the last
// requested day's rows while its directory is protected by a read lease.
class DayTables {
public:
    DayTables() = default;
    ~DayTables();
    // Transfer between scopes. A different date leaves the source untouched.
    void take(DayTables &from, const char *prefix = nullptr);
    bool clear();
    static bool reclaim_downloads();
    static void discard();  // Orphan GC removed a bank outright.
    DayTables(const DayTables &) = delete;
    DayTables &operator=(const DayTables &) = delete;
    struct State;
    class Scope {
    public:
        explicit Scope(DayTables *tables, const char *download_prefix = nullptr);
        ~Scope();
    private:
        State *previous;
        bool borrowed = false;
    };
private:
    // The reclaimer competes only for parked rows, never an active Scope.
    std::atomic<State *> state{nullptr};
};
using DayVisitor = bool (*)(const DayRecord &, void *);
class DayRead {
public:
    DayRead() = default;
    ~DayRead();
    DayRead(const DayRead &) = delete;
    DayRead &operator=(const DayRead &) = delete;
private:
    friend Lookup day_records(const SdStorage::Session &, const char *, DayVisitor, void *,
        bool (*)(void *), DayRead *);
    struct Work;
    Work *work = nullptr;
};
Lookup day_records(const SdStorage::Session &, const char *prefix, DayVisitor, void *,
    bool (*cancelled)(void *) = nullptr, DayRead *resume = nullptr);
class DayPrune {
public:
    DayPrune() = default;
    ~DayPrune();
    DayPrune(const DayPrune &) = delete;
    DayPrune &operator=(const DayPrune &) = delete;
private:
    friend struct DayCommit;
    friend bool day_prune(const SdStorage::Session &, const char *, DayVisitor, void *,
        bool (*)(void *), DayPrune *);
    struct Work;
    Work *work = nullptr;
};
bool day_prune(const SdStorage::Session &, const char *prefix, DayVisitor keep, void *,
    bool (*cancelled)(void *) = nullptr, DayPrune *resume = nullptr);
bool day_record_prefix(const char *directory, const DayRecord &, char (&out)[96]);
Lookup resolve_content(const SdStorage::Session &, const char *prefix,
                       const uint8_t digest[32], bool document, char (&out)[192]);

struct Document;
// GC-only read of an unreferenced short-name body; computes its full identity.
Lookup day_document_candidate(const SdStorage::Session &, const char *prefix,
    uint32_t alias, uint32_t bytes, Document &, aircannect::LargeTextBuffer &,
    bool (*cancelled)(void *) = nullptr, void *context = nullptr, bool resume = false);

// Prefix: an owner-generated /airbridge/report-v2/YYYY/MM/YYYYMMDD/session_KIND path.
// Fingerprint: cheap source size/sidecar identity, distinct from content SHA256.
// Calls require an owner worker with a valid storage session, never HTTP/RX.
Lookup lookup(const SdStorage::Session &session, const char *prefix,
              const uint8_t fingerprint[32], Publication &out);
// GC may reuse content validation within one unchanged sweep. A reference
// alone is not a validated publication: its referenced content must also pass.
Lookup validate_content(const SdStorage::Session &session, const char *prefix, const Publication &publication);
bool fingerprint(const uint8_t *bytes, size_t length, uint8_t out[32]);

struct Document {
    uint8_t digest[32] = {}, key[32] = {};
    uint32_t bytes = 0, generation = 0, alias = 0;
};

// Lookup reads only CRC-protected heads. Read verifies the selected body once
// and may fall back to the other head, updating document on success. A non-null
// key forbids fallback to a publication of different sources.
Lookup document_lookup(const SdStorage::Session &session, const char *prefix,
                       const uint8_t *key, Document &out, Document *heads = nullptr);
bool document_read(const SdStorage::Session &session, const char *prefix,
                   Document &document, aircannect::LargeTextBuffer &out,
                   const uint8_t *key, bool fallback = true,
                   bool (*cancelled)(void *) = nullptr, void *context = nullptr,
                   bool resume = false); // Resume only the same immutable body, without fallback.
// Resolve a temporary document's cross-directory rename alias before removal.
// Takes the exact temporary path (including an SFN left by interrupted rename)
// and caller-owned read scratch. Missing temporary is already complete.
bool clear_document_part(const SdStorage::Session &session, const char *part,
                         uint8_t *block, size_t capacity, bool *unreadable = nullptr);
bool document_publish(const SdStorage::Session &session, const char *prefix,
                      const uint8_t key[32], const uint8_t *data, size_t length,
                      Document &out);

// Check both dataset and rebuild heads again inside the cleanup path.
bool rebuild_discard(const SdStorage::Session &session, const uint8_t digest[32],
                     bool (*cancelled)(void *) = nullptr, void *context = nullptr);
// Only obsolete, unreferenced four-byte rebuild counters may be removed.
Lookup rebuild_candidate(const SdStorage::Session &session, const uint8_t digest[32],
                         uint32_t current, bool (*cancelled)(void *), void *context);

// One source, one record traversal, all selected tracks. Scratch lives in PSRAM
// and is independent of duration. Each input record closes pyramid cells
// directly into the sequential output buffer. Full detail is read from EDF.
class Producer {
public:
    // The token is copied; cancellation context must outlive the producer.
    Producer(const SdStorage::Session &session, bool (*cancelled)(void *), void *context);
    ~Producer();
    Producer(const Producer &) = delete;
    Producer &operator=(const Producer &) = delete;
    bool begin(const char *prefix, const uint8_t fingerprint[32],
               const ReportEdf::Header &header, const Selection *tracks, size_t count);
    // Close every handle before the owner ends its session. Scratch, digests and
    // cursors stay in PSRAM; resume borrows a copy of the new session token.
    void pause();
    // Clears interruption only, never a permanent producer error.
    bool resume(const SdStorage::Session &session);
    uint32_t processed_records() const;
    // Logical phase and completed bytes; stable across pause/resume.
    uint64_t progress() const;
    // Retry the same record after a cooperative pause. The input digest and
    // record counter advance together after all of its channels are complete.
    bool record(const ReportEdf::Header &header, const uint8_t *data, size_t bytes);
    // Verify the closed package before the day table exposes its reference.
    bool finish(Publication &out);
    bool interrupted() const;
    const char *error() const;

private:
    struct Work;
    Work *work_ = nullptr;
};

}  // namespace ReportArtifact

#pragma once

#include "report_artifact.h"
#include "report_edf.h"
#include "sd_storage.h"
#include "large_text_buffer.h"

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
        Brp, Pld, Sad, CheckpointBrp, CheckpointPld, CheckpointSad };
    enum Flag : uint8_t { Refused = 1, Retired = 2 };
    uint8_t kind = 0, tag = 0, flags = 0, reserved = 0;
    uint32_t alias = 0, bytes = 0, generation = 0;
    uint8_t key[32] = {}, digest[32] = {}, source[32] = {};
    uint32_t date = 0, clock = 0, name_generation = 0;
};
static_assert(sizeof(DayRecord) == 124, "day record stays below one wire row");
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
Lookup lookup_reference(const SdStorage::Session &session, const char *prefix,
                        const uint8_t fingerprint[32], Publication &out);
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
// Retention traverses both committed generations, never just the newest one.
Lookup document_slot(const SdStorage::Session &session, const char *prefix,
                     unsigned slot, Document &out);
bool document_read(const SdStorage::Session &session, const char *prefix,
                   Document &document, aircannect::LargeTextBuffer &out,
                   const uint8_t *key, bool fallback = true,
                   bool (*cancelled)(void *) = nullptr, void *context = nullptr,
                   bool resume = false); // Resume only the same immutable body, without fallback.
// Resolve a temporary document's cross-directory rename alias before removal.
// Takes the exact temporary path (including an SFN left by interrupted rename)
// and caller-owned read scratch. Missing temporary is already complete.
bool clear_document_part(const SdStorage::Session &session, const char *part,
                         uint8_t *block, size_t capacity);
bool document_publish(const SdStorage::Session &session, const char *prefix,
                      const uint8_t key[32], const uint8_t *data, size_t length,
                      Document &out);

// Root index only. Return the displaced head after a successful commit; the
// report owner retires it separately, excluding active byte-read admissions.
bool index_publish(const SdStorage::Session &session, const uint8_t key[32],
                   const uint8_t *data, size_t length, Document &out, Document &retired);
// Never removes content referenced by either index, dataset or rebuild head.
// Caller proves the candidate is an index. Its optional cancellation predicate
// rechecks owner pins inside the serialized mutation, without I/O or waits.
bool index_discard(const SdStorage::Session &session, const uint8_t digest[32],
                   bool (*cancelled)(void *) = nullptr, void *context = nullptr);
// Read an unreferenced root body once, verifying its content hash. Missing
// means protected by a head; Invalid means malformed, Failed means retry.
// The owner must still establish that this body is an index before removal.
// Resume retains a prefix only for the same digest/bytes; the caller pins that
// identity. Current root heads are rechecked on every call and before deletion.
Lookup index_candidate(const SdStorage::Session &session, const uint8_t digest[32],
                       uint32_t bytes, aircannect::LargeTextBuffer &out,
                       bool (*cancelled)(void *) = nullptr, void *context = nullptr, bool resume = false);

// One source, one record traversal, all selected tracks. Scratch lives in PSRAM
// and is independent of duration. Base transposition and x4 passes read the
// private binary spool, never source EDF again. The same 4 KiB input buffer
// batches nearby spans; reduction checks cancellation at most 64 cells apart.
// No global state or new worker.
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
    // Retry the same record after interruption. Only a complete spool record
    // advances processed_records() and the source digest.
    bool record(const ReportEdf::Header &header, const uint8_t *data, size_t bytes);
    // False with error()=="interrupted" is resumable, including inside a tile
    // or verification pass. Successful finish is idempotent. Reboot rebuilds
    // the source spool; tile checkpoints follow level boundaries after 1 MiB
    // of new output, never after the final level. Lost tile output can span
    // that budget plus one complete level, which can itself be large.
    bool finish(Publication &out);
    const char *error() const;

private:
    struct Work;
    Work *work_ = nullptr;
};

}  // namespace ReportArtifact

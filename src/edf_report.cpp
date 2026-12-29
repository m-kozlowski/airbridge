#include "edf_report.h"
#include "task_coordination.h"
#include "work_progress.h"
#include "report_paths.h"
#include "board.h"
#include "sd_storage.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <functional>
#include <memory>
#include <tuple>
#include <utility>

namespace EdfReport {

bool Request::operator==(const Request &other) const {
    return action == other.action && view == other.view && day == other.day &&
        period == other.period && revision == other.revision && archive_id == other.archive_id &&
        archive == other.archive && part == other.part && raw == other.raw && publications == other.publications &&
        from_ms == other.from_ms && to_ms == other.to_ms && channels == other.channels;
}

bool valid(const Request &request) {
    if (request.action > Action::Window || uint8_t(request.action) == 2 || request.view > View::Period ||
        request.day == UINT16_MAX) return false;
    if (request.publications && (request.action != Action::Days || request.publications > Request::Period ||
        (request.view == View::Period) != (request.publications == Request::Period))) return false;
    if (request.action != Action::Window && (request.channels || request.from_ms || request.to_ms)) return false;
    if (request.action == Action::Oximetry)
        return request.day && request.archive_id && request.archive && request.view == View::Day && (!request.raw || request.part);
    if (request.archive_id || request.archive || request.part || request.raw) return false;
    if (request.action == Action::Window)
        return request.view == View::Day && request.day && request.channels && request.channels <= WINDOW_CHANNELS &&
            request.to_ms > request.from_ms &&
            request.to_ms <= 9007199254740991ull && request.to_ms - request.from_ms <= 86400000;
    if (request.action == Action::History && request.view != View::Day) return false;
    if (request.action == Action::Reindex && (request.view != View::Day || request.revision)) return false;
    if (request.view == View::Period && request.period != 1 && request.period != 7 &&
        request.period != 30 && request.period != 90 && request.period != 180 &&
        request.period != 365) return false;
    return true;
}

const char *state_name(State state) {
    switch (state) {
        case State::Ready: return "ready";
        case State::WaitingStorage: return "waiting_storage";
        case State::Building: return "building";
        case State::Blocked: return "blocked";
        default: return "error";
    }
}

size_t Result::read(size_t offset, char *out, size_t capacity) const {
    if (!data_ || offset >= length_ || !out) return 0;
    const size_t count = std::min(capacity, length_ - offset);
    memcpy(out, data_ + offset, count);
    return count;
}

Result::~Result() { reset(); }
Result::Result(Result &&other) noexcept
    : id_(std::exchange(other.id_, 0)), readers_(std::exchange(other.readers_, nullptr)),
      data_(std::exchange(other.data_, nullptr)),
      length_(std::exchange(other.length_, 0)), binary_(std::exchange(other.binary_, false)) {}

}  // namespace EdfReport

#if AB_STORAGE_HAS_SDCARD
#include "air10_clock.h"
#include "air10_edf.h"
#include "air10_str_timeline.h"
#include "airsense_state.h"
#include "edf_catalog.h"
#include "edf_session_name.h"
#include "edf_source_observations.h"
#include "storage_cleanup.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "large_text_buffer.h"
#include "json_util.h"
#include "job_progress_watch.h"
#include "hex_util.h"
#include "report_edf.h"
#include "report_artifact_builder.h"
#include "crc.h"
#include "report_oximetry.h"
#include "settings_defs.h"
#include <Arduino.h>
#include <FS.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <freertos/semphr.h>
#include <array>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <new>

namespace EdfReport {
namespace { struct WindowReader; }
enum class Delivery { CompletionOnly, Http };
static bool submit_job(const Request &request, uint32_t &id, Delivery delivery, const char **error = nullptr,
                       const std::shared_ptr<WindowReader> &reader = {});

namespace {
constexpr uint32_t STATS_CACHE_VERSION = 9;
constexpr size_t MAX_BINS = 16384;
constexpr size_t MAX_EVENTS = 4096;
constexpr size_t MAX_DISK_EVENTS = 65536;
constexpr size_t MAX_BODY = 512 * 1024;
constexpr size_t INTERNAL_BODY = 16 * 1024;
constexpr size_t INTERNAL_WORK = 8 * 1024;
constexpr uint32_t REPORT_STACK_BYTES = 9216;
constexpr uint32_t RETAIN_MS = 6 * 60 * 60 * 1000;
constexpr uint32_t DELIVERY_MS = 30000;
constexpr uint8_t FOREGROUND_BURST = 3;
constexpr uint32_t FOREGROUND_TURN_MS = 5000;
constexpr uint32_t BACKGROUND_TURN_MS = 100;
constexpr uint32_t DAYS_PROTECTED_TURN_MS = 1000;
constexpr size_t SLOT_COUNT = 2;
constexpr size_t RETAINED_SLOTS = JobList::Capacity;
constexpr double LEAK_THRESHOLD = 24;
constexpr const char *CACHE_DIR = Paths::root;
constexpr const char *SUFFIXES[] = {"BRP", "PLD", "SAD", "EVE", "CSL"};
char dataset_id[65] = {};
uint32_t rebuild_generation = 0;

struct ChannelSpec {
    const char *id, *label, *unit, *signal;
    uint8_t file;
    ReportArtifact::SignalId artifact_id;
};
using ReportArtifact::SignalId;
constexpr ChannelSpec CHANNELS[] = {
    {"Press", "Pressure", "cmH2O", "Press.2s", 1, SignalId::Press},
    {"EprPress", "Expiratory pressure", "cmH2O", "EprPress.2s", 1, SignalId::EprPress},
    {"MaskPress", "Mask pressure", "cmH2O", "MaskPress.2s", 1, SignalId::MaskPress},
    {"Leak", "Leak", "L/min", "Leak.2s", 1, SignalId::Leak},
    {"MinVent", "Minute ventilation", "L/min", "MinVent.2s", 1, SignalId::MinVent},
    {"RespRate", "Respiratory rate", "bpm", "RespRate.2s", 1, SignalId::RespRate},
    {"TidVol", "Tidal volume", "mL", "TidVol.2s", 1, SignalId::TidVol},
    {"SpO2", "SpO2", "%", "SpO2.1s", 2, SignalId::SpO2},
    {"Pulse", "Pulse", "bpm", "Pulse.1s", 2, SignalId::Pulse},
    {"FlowLim", "Flow limitation", "", "FlowLim.2s", 1, SignalId::FlowLim},
    {"Snore", "Snore", "", "Snore.2s", 1, SignalId::Snore},
    {"TgtVent", "Target ventilation", "L/min", "TgtVent.2s", 1, SignalId::TgtVent},
    {"Ti", "Inspiratory time", "s", "Ti.2s", 1, SignalId::Ti},
    {"IERatio", "I:E", "%", "IERatio.2s", 1, SignalId::IERatio},
    {"AlvMinVent", "Alveolar ventilation", "L/min", "AlvMinVent.2s", 1, SignalId::AlvMinVent},
};
constexpr size_t CHANNEL_COUNT = sizeof(CHANNELS) / sizeof(CHANNELS[0]);
static_assert(BRP_PRESSURE == CHANNEL_COUNT + 1, "Window IDs follow Flow and the summary channels");

struct SampleRange {
    uint32_t start_seconds = 0, duration_ms = 0;

    bool outside(const Request &request) const {
        const uint64_t start = start_seconds * 1000ull;
        return duration_ms && (request.to_ms <= start || request.from_ms >= start + duration_ms);
    }
};

// Sidecar bytes contribute to source identity. Only reclaim_oldest_tiles
// recomputes the EDF checksums to verify tiles can be rebuilt before deletion.
using SourceKey = EdfCatalog::Sources::Key;
struct IndexedSession {
    EdfCatalog::Entry entry = {};
    // Fill the gap after Entry so the day-order vector fits in the former padding.
    uint16_t day = 0;
    // One plus the failed EDF suffix index for this pass, zero when readable.
    uint8_t unreadable_file = 0;
    bool absent = false;
    SourceKey key;
    // The report worker refines the audited interval on reading each numeric header.
    mutable std::array<SampleRange, 3> samples{};

    bool read_sources(const SdStorage::Session &session, uint32_t ordinal,
                      SdStorage::Reader &reader, uint32_t date = 0) {
        SourceKey current;
        EdfCatalog::Sources::Coverage bounds;
        bool missing = false;
        if (!EdfCatalog::Sources::read(session, ordinal, entry, current, &reader, date, &missing, &bounds))
            return false;
        absent = missing;
        // A focused night can be requested repeatedly before the full audit finishes.
        if (date && key == current) return true;
        key = current;

        // The audit truncates the end to whole seconds. Keep the final fraction.
        SampleRange range;
        if (bounds.start && bounds.end >= bounds.start && bounds.end - bounds.start <= 86400)
            range = {bounds.start, (bounds.end - bounds.start + 1) * 1000};
        samples.fill(range);
        return true;
    }
};
struct Event {
    int64_t time_ms = 0, duration_ms = 0;
    ReportEdf::EventKind kind = ReportEdf::EventKind::Unknown;
};
struct CachedChannel {
    ReportEdf::Signal signal;
    uint64_t count = 0, missing = 0;
    double sum = 0, coverage_seconds = 0;
    uint32_t bins = 0, occupied = 0;
};
struct CacheHeader {
    uint32_t version = STATS_CACHE_VERSION, header_bytes = sizeof(CacheHeader), bytes = 0;
    char magic[8] = {'A','B','R','P','T','0','1',0};
    SourceKey key;
    int64_t start_ms = 0, end_ms = 0;
    int64_t chart_start_ms = 0, chart_end_ms = 0;
    int64_t event_from_ms = 0, event_to_ms = 0;
    double used_seconds = 0;
    uint64_t counts[5] = {};
    CachedChannel channels[CHANNEL_COUNT];
    uint32_t events = 0;
    uint16_t day = 0;
    bool recorded = false, partial = false, events_truncated = false, events_known = false;
    bool usage_known = false;
    double csr_seconds = 0, leak_high_seconds = 0;
    bool csr_known = false;
};
struct ReportWork {
    static void *operator new(size_t size, const std::nothrow_t &) noexcept {
        return aircannect::Memory::alloc_large(size, size <= INTERNAL_WORK);
    }
    static void operator delete(void *memory) noexcept { aircannect::Memory::free(memory); }
};
struct SessionData : ReportWork {
    CacheHeader header;
    bool chart_partial = false;
    void *histogram_data = nullptr;
    uint64_t *counters() const { return static_cast<uint64_t *>(histogram_data); }
    ReportEdf::SparseBin *pairs() const { return static_cast<ReportEdf::SparseBin *>(histogram_data); }
    Event *events = nullptr;
    ~SessionData() {
        aircannect::Memory::free(histogram_data);
        aircannect::Memory::free(events);
    }
};

struct DailyValues {
    static constexpr size_t channels[] = {0, 3, 6, 4};
    static constexpr const char *metrics[] = {"usage", "ahi", "pressure", "leak", "vt", "mv"};
    static constexpr size_t metric_count = sizeof(metrics) / sizeof(metrics[0]);
    uint64_t count[4] = {}, events = 0;
    double sum[4] = {}, seconds = 0;
    bool present = false, ready = true, usage = true, event_count = true;

    void add(const CacheHeader &header) {
        present = true;
        usage &= header.usage_known;
        event_count &= header.events_known || !header.recorded;
        seconds += header.used_seconds;
        for (size_t c = 0; c < 4; ++c) {
            events += header.counts[c];
            count[c] += header.channels[channels[c]].count;
            sum[c] += header.channels[channels[c]].sum;
        }
    }

    double value(size_t metric) const {
        if (!present || !ready) return NAN;
        if (!metric) return usage && seconds > 0 ? seconds : NAN;
        if (metric == 1) return usage && event_count && seconds > 0 ? events * 3600.0 / seconds : NAN;
        return count[metric - 2] ? sum[metric - 2] / count[metric - 2] : NAN;
    }
};
struct CachedDay {
    DailyValues values;
    uint32_t updated = 0;
    uint16_t day = 0;
    bool has_values = false, artifacts_checked = false;
    uint8_t artifact_key[32] = {};
};
// Two annual selections; lazy growth, no per-day SD files or internal bulk fallback.
constexpr size_t MAX_CACHED_DAYS = 2 * 366;
CachedDay *daily_cache = nullptr;
size_t daily_capacity = 0;
uint32_t daily_update = 0;

// GC proofs are independent of the two-year values LRU. A missing proof only
// costs another scan; allocation failure or a larger archive never permits deletion.
// A truncated SHA-256 is only a RAM skip hint, never deletion authority.
struct CleanupProof { uint16_t day; uint8_t key[16]; };
static_assert(sizeof(CleanupProof) == 18, "day plus 128-bit skip key");
constexpr size_t MAX_CLEANUP_DAYS = 2048;
aircannect::LargeTextBuffer cleanup_proofs{MAX_CLEANUP_DAYS * sizeof(CleanupProof), 0};

std::array<uint8_t, (MAX_CLEANUP_DAYS + 7) / 8> cleanup_ready{};
// Versions of GC interpretation and document/checkpoint producers. Change this
// when a producer changes semantics without changing its public wire version.
constexpr uint32_t CLEANUP_POLICY = 4;
constexpr const char *CLEANUP_SNAPSHOT = "/airbridge/report-v2-gc.bin";
constexpr const char *CLEANUP_PART = "/airbridge/report-v2-gc.part";
struct CleanupSnapshot {
    uint8_t card[16] = {}, header[116] = {};
    uint32_t mount = UINT32_MAX, generation = 0, crc = 0, installed_crc = 0;
    size_t offset = 0, bytes = 0;
    enum Phase { Unloaded, Loading, Loaded, Comparing, Writing, Verifying, Finished } phase = Unloaded;
    bool disabled = false;
} cleanup_snapshot;

bool cleanup_proof(uint16_t day, const uint8_t *key, bool remember = false, bool ready = false) {
    size_t empty = cleanup_proofs.length();
    for (size_t at = 0; at < cleanup_proofs.length(); at += sizeof(CleanupProof)) {
        CleanupProof proof; memcpy(&proof, cleanup_proofs.c_str() + at, sizeof(proof));
        if (!proof.day) empty = at;
        if (proof.day != day) continue;
        if (key && !remember) return !memcmp(proof.key, key, sizeof(proof.key));
        empty = at;
        break;
    }
    if (key && !remember) return false;
    if (!key && empty == cleanup_proofs.length()) return false;
    CleanupProof proof{};
    if (key) { proof.day = day; memcpy(proof.key, key, sizeof(proof.key)); }
    const size_t slot = empty / sizeof(CleanupProof);
    if (slot < MAX_CLEANUP_DAYS) {
        const uint8_t mask = 1u << (slot % 8);
        if (key && ready) cleanup_ready[slot / 8] |= mask;
        else cleanup_ready[slot / 8] &= ~mask;
    }
    if (empty == cleanup_proofs.length())
        return remember && cleanup_proofs.append(reinterpret_cast<const char *>(&proof), sizeof(proof));
    memcpy(const_cast<char *>(cleanup_proofs.c_str()) + empty, &proof, sizeof(proof));
    return false;
}

void clear_cleanup_proofs() {
    aircannect::LargeTextBuffer empty(MAX_CLEANUP_DAYS * sizeof(CleanupProof), 0);
    cleanup_proofs.swap(empty);
    cleanup_ready.fill(0);
}

void forget_day_graph(uint16_t day);

void invalidate_day(uint16_t day = 0) {
    if (!day) {
        aircannect::Memory::free(daily_cache);
        daily_cache = nullptr;
        daily_capacity = 0;
        return;
    }
    forget_day_graph(day);
    cleanup_proof(day, nullptr);
    for (size_t i = 0; i < daily_capacity; ++i)
        if (daily_cache[i].day == day) daily_cache[i].day = 0;
}
CachedDay *cached_day_entry(uint16_t day, bool create) {
    if (!day) return nullptr;
    size_t slot = daily_capacity;
    for (size_t i = 0; i < daily_capacity; ++i) {
        if (daily_cache[i].day == day) {
            daily_cache[i].updated = ++daily_update;
            return &daily_cache[i];
        }
        if (!daily_cache[i].day && slot == daily_capacity) slot = i;
    }
    if (!create) return nullptr;
    if (slot == daily_capacity && daily_capacity < MAX_CACHED_DAYS) {
        const size_t capacity = std::min(MAX_CACHED_DAYS, std::max(size_t(16), daily_capacity * 2));
        auto *grown = static_cast<CachedDay *>(aircannect::Memory::realloc_large(
            daily_cache, capacity * sizeof(CachedDay), false));
        if (grown) {
            daily_cache = grown;
            for (size_t i = daily_capacity; i < capacity; ++i) new (&daily_cache[i]) CachedDay;
            daily_capacity = capacity;
        }
    }
    if (!daily_capacity) return nullptr; // Cache allocation failure does not fail a report.
    if (slot == daily_capacity) {
        slot = 0;
        for (size_t i = 1; i < daily_capacity; ++i)
            if (int32_t(daily_cache[i].updated - daily_cache[slot].updated) < 0) slot = i;
    }
    daily_cache[slot] = {};
    daily_cache[slot].day = day;
    daily_cache[slot].updated = ++daily_update;
    return &daily_cache[slot];
}
bool cached_day(uint16_t day, DailyValues &out, bool build) {
    const auto *cached = cached_day_entry(day, false);
    if (!cached || !cached->has_values || (build && !cached->values.ready)) return false;
    out = cached->values;
    return true;
}
void remember_day(uint16_t day, const DailyValues &values) {
    if (auto *cached = cached_day_entry(day, true)) {
        cached->values = values;
        cached->has_values = true;
    }
}

struct Payload : aircannect::LargeTextBuffer {
    Payload() : LargeTextBuffer(MAX_BODY, INTERNAL_BODY) {}
    bool format_error = false;
    bool good() const { return !format_error && !overflowed(); }
    size_t write(uint8_t byte) { return write(&byte, 1); }
    size_t write(const uint8_t *bytes, size_t length) {
        return append(reinterpret_cast<const char *>(bytes), length) ? length : 0;
    }
    bool print(const char *format, ...) {
        char text[256];
        va_list args;
        va_start(args, format);
        const int count = vsnprintf(text, sizeof(text), format, args);
        va_end(args);
        if (count < 0 || size_t(count) >= sizeof(text)) { format_error = true; return false; }
        return append(text, size_t(count));
    }
};

// The worker lends complete records to HTTP, then moves the same allocation
// into the usual retained result. No socket or mutex stays in the cache.
struct WindowOutput : ReportWork {
    Payload bytes;
    std::mutex growth;
    std::atomic<size_t> visible{0};
};

struct WindowReader : StorageBrowser::Transfer {
    StorageBrowser::Ready ready;
    std::shared_ptr<WindowOutput> output;
    Result result;
    std::atomic<int> code{0};
    std::atomic<bool> cancelled{false};
    size_t position = 0;

    explicit WindowReader(StorageBrowser::Ready callback) : ready(std::move(callback)) {}
    void cancel() override;
    bool failed() const override { return cancelled || code >= 400; }
    bool finished() const override { return code == 200 && position == result.length(); }

    size_t read(uint8_t *out, size_t capacity) override {
        // The worker can relocate bytes on append. AsyncTCP must never
        // block on the allocator. Arm before rechecking to avoid lost wakes.
        auto signal = reader_.lock();
        for (unsigned attempt = 0; attempt < 2; ++attempt) {
            if (failed()) return 0;
            if (code == 200) {
                const size_t count = result.read(position, reinterpret_cast<char *>(out), capacity);
                position += count;
                return count;
            }
            if (position < output->visible) {
                std::unique_lock<std::mutex> lock(output->growth, std::try_to_lock);
                if (lock && position < output->visible) {
                    const size_t count = std::min(capacity, output->visible.load() - position);
                    memcpy(out, output->bytes.c_str() + position, count);
                    position += count;
                    return count;
                }
            }
            if (!signal || attempt) break;
            signal->arm();
        }
        return 0;
    }

    static void send(const std::shared_ptr<WindowReader> &reader, const std::shared_ptr<WindowOutput> &data,
                     uint32_t id = 0, const char *error = nullptr) {
        if (!reader) return;
        if (id) reader->code = poll(id, reader->result);
        if (reader->cancelled) return;
        if (reader->ready) {
            auto start = std::exchange(reader->ready, {});
            if (reader->failed()) {
                start(reader->code, reader->code == 409 ? "report_inputs_changed" : error, nullptr, 0);
                return;
            }
            reader->output = data;
            start(200, nullptr, reader, id ? reader->result.length() : 0);
        } else if (auto signal = reader->reader_.lock()) signal->notify();
    }
};

enum class JobState : uint8_t { Free, Queued, Running, Complete };
using OximetryInputs = std::array<uint32_t, 2>;

OximetryInputs oximetry_inputs() {
    return {SdStorage::files_revision(SdStorage::FileScope::RingSamples),
            SdStorage::files_revision(SdStorage::FileScope::LiveOximetry)};
}

struct SessionBuild;
struct SummaryWork;
struct HistoryWork;
struct PrepareWork;
struct WindowWork;
struct Job;
struct RetainedIssue {
    const char *reason = nullptr;
    char path[96] = {};
    void capture(const Job &job);
    void restore(const Job &job) const;
};
struct Job {
    ~Job();
    Request request;
    JobState state = JobState::Free;
    uint32_t id = 0, completed_ms = 0, data_revision = 0, cache_generation = 0;
    uint32_t artifact_revision = 0, files_revision = 0, result_catalog = 0;
    ReportOximetry::Identity archive;
    OximetryInputs oxi_inputs{};
    std::atomic<uint16_t> readers{0};
    std::atomic<uint16_t> consumers{0}, deliveries{0};
    // The single GC worker pins a body without claiming HTTP priority.
    std::atomic<bool> gc_pin{false};
    bool cancelled = false, shared = false;
    bool background = false;
    bool card_invalidated = false;
    mutable bool storage_yielded = false;
    uint32_t foreground_epoch = 0;
    uint32_t days_epoch = 0;
    uint32_t turn_started_ms = 0, turn_budget_ms = 0;
    bool protected_turn = false, backfill_waiting = false;
    mutable aircannect::JobProgressPoint turn_progress;
    mutable bool turn_progress_set = false;
    int code = 0;
    const char *error = nullptr;
    mutable const char *issue = nullptr;
    mutable char issue_path[96] = {};
    mutable RetainedIssue accepted_issue;
    mutable uint64_t source_bytes = 0;
    mutable uint64_t source_us = 0, tiles_us = 0;
    mutable uint64_t sleep_us = 0, observe_us = 0;
    mutable uint64_t cleanup_us = 0, headroom_us = 0;
    mutable uint32_t headroom_calls = 0;
    mutable uint32_t source_reads = 0;
    mutable uint32_t max_idle_ms = 0;
    bool built_day = false;
    uint32_t admitted_ms = 0, attempts = 0, yields = 0;
    uint64_t active_us = 0, index_us = 0;
    // Histogram and resumed source work are subsets of their phases. Resume
    // includes useful build_session work, not just reopening a paused input.
    uint64_t prepare_numeric_us = 0, prepare_events_us = 0, prepare_histograms_us = 0;
    uint64_t prepare_summary_us = 0, prepare_publish_us = 0, prepare_resume_us = 0;
    bool diagnostics = false;
    mutable aircannect::JobProgressWatch progress;
    const char *wait_reason = "queued";
    bool indexing = false;
    uint32_t listed_days = 0;
    uint32_t selected_before_listing = 0;
    Payload body;
    mutable std::unique_ptr<SessionBuild> build;
    std::unique_ptr<SummaryWork> summary;
    std::unique_ptr<HistoryWork> history;
    std::unique_ptr<PrepareWork> preparation;
    std::unique_ptr<WindowWork> window;
    std::shared_ptr<WindowOutput> output;
    std::array<std::shared_ptr<WindowReader>, SLOT_COUNT> streams;

    bool pinned() const { return readers || gc_pin; }
};

void observe_report_jobs(bool force = false, bool retained = false,
                         const Job *io_job = nullptr, const SdStorage::IoEvent *io_event = nullptr);
aircannect::JobProgressPoint report_progress_point(const Job &job);

bool note_issue(const Job &job, const char *reason, const char *path = "") {
    if (!job.issue) {
        job.issue = reason;
        snprintf(job.issue_path, sizeof(job.issue_path), "%s", path);
    }
    return false;
}

void RetainedIssue::capture(const Job &job) {
    if (!reason && job.issue) {
        reason = job.issue;
        snprintf(path, sizeof(path), "%s", job.issue_path);
    }
}
void RetainedIssue::restore(const Job &job) const {
    if (reason) note_issue(job, reason, path);
}

// A transferable source keeps only its own accepted degradation, never an
// earlier session's diagnostic or an error from an interrupted attempt.
struct SourceIssueScope {
    const Job &job;
    RetainedIssue previous;
    SourceIssueScope(const Job &job, const RetainedIssue &source) : job(job) {
        previous.capture(job);
        job.issue = nullptr;
        job.issue_path[0] = 0;
        source.restore(job);
    }
    ~SourceIssueScope() {
        if (previous.reason) {
            job.issue = nullptr;
            previous.restore(job);
        }
    }
};

const char *action_name(Action action) {
    return action == Action::Days ? "days" : action == Action::Summary ? "summary" :
        action == Action::Window ? "window" : action == Action::Oximetry ? "oximetry" :
        action == Action::History ? "history" : action == Action::Prepare ? "prepare" : "reindex";
}

struct JobTiming {
    bool enabled;
    uint32_t id, started_us;
    Action action;
    uint32_t index_us = 0;
    Job *job;

    explicit JobTiming(Job *job)
        : enabled(AB_EDF_PROFILE_ENABLED && job && Log::get_cat_level(CAT_REPORT) >= LOG_DEBUG),
          id(job ? job->id : 0), started_us(micros()),
          action(job ? job->request.action : Action::Days), job(job) {
        if (job) {
            job->diagnostics = enabled;
            if (enabled) ++job->attempts;
        }
    }

    uint32_t stamp() const { return enabled || action == Action::Prepare ? micros() : 0; }

    void finish(bool yielded = false) {
        if (!job) return;
        if (enabled || action == Action::Prepare) job->active_us += uint32_t(stamp() - started_us);
        if (enabled) job->index_us += index_us;
        if (enabled && yielded) ++job->yields;
        started_us = stamp();
        index_us = 0;
    }

    void log() {
#if AB_EDF_PROFILE_ENABLED
        if (!enabled) return;
        finish();
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "report job=%lu ms elapsed=%lu active=%llu attempts=%lu yields=%lu gap_ms=%lu\n",
            static_cast<unsigned long>(id), static_cast<unsigned long>(millis() - job->admitted_ms),
            static_cast<unsigned long long>(job->active_us / 1000),
            static_cast<unsigned long>(job->attempts), static_cast<unsigned long>(job->yields),
            static_cast<unsigned long>(job->max_idle_ms));
        Log::logf(CAT_REPORT, LOG_DEBUG, "report job=%lu ms idx=%llu src=%llu tiles=%llu histograms=%llu\n",
            static_cast<unsigned long>(id), static_cast<unsigned long long>(job->index_us / 1000),
            static_cast<unsigned long long>(job->source_us / 1000),
            static_cast<unsigned long long>(job->tiles_us / 1000),
            static_cast<unsigned long long>(job->prepare_histograms_us / 1000));
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "report job=%lu source reads=%lu bytes=%llu headroom_ms=%llu calls=%lu\n",
            static_cast<unsigned long>(id), static_cast<unsigned long>(job->source_reads),
            static_cast<unsigned long long>(job->source_bytes),
            static_cast<unsigned long long>(job->headroom_us / 1000),
            static_cast<unsigned long>(job->headroom_calls));
        if (action == Action::Prepare) {
            Log::logf(CAT_REPORT, LOG_DEBUG, "report job=%lu ms numeric=%llu events=%llu cleanup=%llu obs=%llu\n",
                static_cast<unsigned long>(id), static_cast<unsigned long long>(job->prepare_numeric_us / 1000),
                static_cast<unsigned long long>(job->prepare_events_us / 1000),
                static_cast<unsigned long long>(job->cleanup_us / 1000),
                static_cast<unsigned long long>(job->observe_us / 1000));
            Log::logf(CAT_REPORT, LOG_DEBUG, "report job=%lu ms summary=%llu pub=%llu sleep=%llu\n",
                static_cast<unsigned long>(id),
                static_cast<unsigned long long>(job->prepare_summary_us / 1000),
                static_cast<unsigned long long>(job->prepare_publish_us / 1000),
                static_cast<unsigned long long>(job->sleep_us / 1000));
        }
#endif
    }
};

struct JobPool {
    Job fallback[SLOT_COUNT + 1];
    Job *data = fallback;
    size_t count = SLOT_COUNT + 1;
    Job *begin() { return data; }
    Job *end() { return data + count; }
} jobs;
SemaphoreHandle_t mutex = nullptr, wake = nullptr;

void WindowReader::cancel() {
    if (!cancelled.exchange(true) && !code && wake) xSemaphoreGive(wake);
}

std::atomic<bool> retry_requested{false};
TaskHandle_t worker_task = nullptr;
portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;
Status status;
uint32_t next_id = 0, data_revision = 1;
uint32_t foreground_epoch = 0;
uint32_t days_epoch = 0;
uint8_t foreground_turns = 0;
uint8_t days_turns = 0;
uint16_t closed_day = 0, closed_date = 0;
uint32_t closed_at = 0;
bool waiting_for_str = false;
uint32_t closed_mount = 0, closed_job = 0;
bool backfill_due = false;
uint32_t backfill_work_ms = 0;
enum class MaintenancePhase : uint8_t { Index, IndexGc, ArtifactGc, Count };
struct MaintenanceProgress {
    aircannect::JobProgressWatch watch;
    MaintenancePhase phase = MaintenancePhase::Index;
    uint64_t cursor = 0, steps = 0;
    const char *wait_reason = "working";
    bool active = false, complete = false, observing = false;
} maintenance_progress[size_t(MaintenancePhase::Count)];
MaintenanceProgress *maintenance_io = nullptr;
uint32_t artifact_reads = 0;
std::atomic<bool> background_turn{false};
uint32_t foreground_at = 0;
bool foreground_seen = false;
uint32_t backfill_revision = 0;
uint16_t backfill_before = UINT16_MAX;
uint8_t backfill_period = 0;
constexpr uint16_t PERIODS[] = {1, 7, 30, 90, 180, 365};
uint32_t cleanup_write_revision = 0;
struct IndexCleanup {
    uint32_t files = UINT32_MAX, mount = 0;
    uint64_t epoch = 0;
    size_t root_offset = 0, shard_offset = 0;
    uint32_t progress = 0;
    ReportArtifact::Document candidate;
    uint16_t shard = 0;
    uint8_t present[32] = {};
    bool discovered = false, unlink_uncertain = false;
} index_cleanup;

struct CleanupAnchor {
    uint16_t day = 0;
    uint8_t digest[32] = {};
    uint32_t bytes = 0;
};
using CleanupDates = EdfDaySet;
CleanupDates cleanup_due{{}, 0, true}, cleanup_after_result;
std::atomic<uint32_t> cleanup_result_revision{0};

// Only the rows between STR planning, preparation and GC are reclaimable.
ReportArtifact::DayTables str_tables;

struct DayCleanup;
struct ArtifactCleanup {
    uint32_t writes = 0, mount = 0;
    uint64_t epoch = 0;
    size_t discovery_offset[3] = {};
    uint16_t discovery_year = 0;
    uint8_t discovery_month = 0, discovery_depth = 0;
    std::unique_ptr<DayCleanup> day;
    uint32_t files = UINT32_MAX, data = 0, artifacts = UINT32_MAX;
    size_t next = 0;
    bool listings_checked = false;
    uint32_t grants_with_progress = 0, started_ms = 0, active_ms = 0, results = 0;
    bool targeted = false, manifests_only = false;
    bool discovered = false, complete = false, rescan = false;
    aircannect::LargeTextBuffer days{MAX_SESSION_COUNT * sizeof(uint16_t), 0};
    aircannect::LargeTextBuffer anchors{2 * MAX_BODY, 0};
} artifact_cleanup;

// One forced pass per unchanged source/file generation. Owner GC writes do not
// rearm it, otherwise an unreclaimable card could loop forever.
struct SpaceCleanup {
    uint64_t epoch = 0;
    uint32_t data = 0, files = 0;
    bool attempted = false, pending = false;
    bool foreground = false;
    uint16_t requested = 0;
    size_t session = 0;
    uint8_t kind = 0;
    uint64_t target = 0, offset = 0;
    uint32_t rest_crc = crc32_ieee_initial(), mount = 0;
} space_cleanup;

enum class KeyMatch : uint8_t { Unknown, Current, Stale };
enum class DayCheck : uint8_t { Unchecked, Settled, SummaryChanged };
struct CachedPublication {
    // Index serialization and readiness need content identity, not bank order.
    uint8_t digest[32] = {}, key[32] = {};
    uint32_t bytes = 0, alias = 0;
    uint16_t day = 0, period = 0;
    ReportArtifact::Lookup state = ReportArtifact::Lookup::Failed;
    KeyMatch match = KeyMatch::Unknown;
    bool counted_missing : 1, inventoried : 1;
    bool str_only : 1;
    DayCheck check : 2;

    void forget_graph() { str_only = false; check = DayCheck::Unchecked; }
};
static_assert(sizeof(CachedPublication) == 80, "publication cache must not grow per day");
CachedPublication *publications = nullptr;
size_t publication_count = 0, publication_capacity = 0;
uint32_t publication_files_revision = 0;

uint32_t background_retry = 0;
bool backfill_enabled = true;
IndexedSession *index = nullptr;
size_t index_count = 0;
static_assert(sizeof(IndexedSession) + sizeof(uint16_t) <= 200, "keep the indexed session memory budget");
uint16_t *day_order = nullptr;
size_t ordered_sessions = 0;
uint32_t ordered_days = 0;
bool ordered_partial = false;
// Source changes survive intervening STR updates
// until the worker has checked the affected dates and rolling periods.
EdfDaySet backfill_dates;
WorkProgress backfill_log;
struct {
    uint16_t count = 0;
    uint32_t data = 0, sources = 0, mount = 0;
    uint64_t card = 0;
} unreadable_sources;

struct BuildInventory {
    EdfDaySet scope;
    uint16_t last = 0;
    size_t cursor = 0;
    uint32_t revision = 0, missing = 0, unknown = 0, built = 0;
    uint64_t build_us = 0;
} build_inventory;
bool session_day_before(uint16_t a, uint16_t b) {
    return index[a].day != index[b].day ? index[a].day < index[b].day : a < b;
}
uint32_t catalog_generation = 0, file_revision = 0, source_revision = 0, scanning_sources = 0;
uint32_t observed_files = 0;  // Protected by status_mux.
uint32_t invalidation_generation = 0, indexed_invalidation = 0;
bool index_ready = false, calendar_only = false;
uint32_t calendar_mount = 0, calendar_sources = 0;
struct IndexScan {
    bool active = false, full = false;
    bool detail_changed = false, summary_changed = false;
    uint32_t catalog = 0, files = 0, invalidation = 0;
    uint32_t started_ms = 0, resumes = 0;
    size_t next = 0;
    bool new_dataset = false, reuse_catalog = false, append_only = false;
    WorkProgress log{};
} index_scan;
bool cache_usage_known = false;
uint64_t cache_bytes = 0;
uint32_t cache_generation = 0, eviction_generation = 0;
enum class IndexFailure : uint8_t { Error, WaitingCatalog, Preempted };
IndexFailure index_failure = IndexFailure::Error;
const char *index_error = nullptr;
size_t index_error_entry = SIZE_MAX;
bool artifact_headroom(const SdStorage::Session &session, uint16_t day, const Job &job);
void invalidate_str();
bool dataset(const SdStorage::Session &session, bool explicit_rebuild = false);

void invalidate_publications() {
    str_tables.clear();
    aircannect::Memory::free(publications);
    publications = nullptr;
    publication_count = publication_capacity = 0;
    publication_files_revision = SdStorage::files_revision(SdStorage::FileScope::Reports);
}

CachedPublication *publication_entry(uint16_t day, uint16_t period, bool create = true) {
    if (publication_files_revision != SdStorage::files_revision(SdStorage::FileScope::Reports)) invalidate_publications();
    // Descending days followed by periods: normal cold discovery appends, and
    // index serialization finds retained metadata without another linear scan.
    const uint32_t key = period ? 65536u + period : 65535u - day;
    size_t slot = 0, end = publication_count;
    while (slot < end) {
        const size_t mid = slot + (end - slot) / 2;
        const auto &entry = publications[mid];
        const uint32_t candidate = entry.period ? 65536u + entry.period : 65535u - entry.day;
        if (candidate < key) slot = mid + 1;
        else end = mid;
    }
    if (slot < publication_count && publications[slot].period == period &&
        (period || publications[slot].day == day)) {
        auto &entry = publications[slot];
        // Only the selected end date is retained for each of the six periods.
        if (entry.day != day) {
            if (!create) return nullptr;
            entry = {};
        }
        entry.day = day;
        entry.period = period;
        return &entry;
    }
    if (!create) return nullptr;
    if (publication_count == publication_capacity) {
        const size_t capacity = std::min(index_count + sizeof(PERIODS) / sizeof(PERIODS[0]),
            std::max(size_t(16), publication_capacity * 2));
        if (capacity <= publication_capacity) return nullptr;
        const size_t bytes = capacity * sizeof(CachedPublication);
        auto *grown = static_cast<CachedPublication *>(aircannect::Memory::realloc_large(
            publications, bytes, bytes <= INTERNAL_WORK));
        if (!grown) return nullptr;
        publications = grown;
        publication_capacity = capacity;
    }
    memmove(publications + slot + 1, publications + slot,
        (publication_count - slot) * sizeof(CachedPublication));
    auto *entry = new (&publications[slot]) CachedPublication{};
    ++publication_count;
    entry->day = day;
    entry->period = period;
    return entry;
}

void forget_day_graph(uint16_t day) {
    if (auto *entry = publication_entry(day, 0, false)) entry->forget_graph();
}

void recheck_all_dates() {
    str_tables.clear();
    backfill_dates.full = true;
    backfill_revision = 0;
    for (size_t i = 0; i < publication_count; ++i) {
        auto &entry = publications[i];
        entry.match = KeyMatch::Unknown;
        entry.forget_graph();
    }
}

void recheck_date(uint16_t day, bool detail_changed = true) {
    if (!day) return;
    cleanup_due.add(day);
    backfill_dates.add(day);
    if (auto *entry = publication_entry(day, 0, false)) {
        // Only a continuous catalog delta from a matching night proves that
        // the saved sessions, ordinals and source fingerprints still apply.
        if (detail_changed) entry->forget_graph();
        else if (entry->match == KeyMatch::Current) entry->str_only = true;
        entry->match = KeyMatch::Unknown;
        entry->inventoried = false;
    }
    if (!detail_changed) return;
    // At most six period heads follow the day entries. Each has its own end.
    for (size_t i = publication_count; i && publications[i - 1].period; --i) {
        auto &entry = publications[i - 1];
        if (day <= entry.day && entry.day - day < entry.period) entry.match = KeyMatch::Unknown;
    }
}

void remember_publication(uint16_t day, uint16_t period, const ReportArtifact::Document &document,
                          bool retain_check = false) {
    cleanup_due.add(day);
    cleanup_proof(day, nullptr);
    // A historical period is not a replacement for the rolling window in the date list.
    if (period && (!ordered_sessions || day != index[day_order[ordered_sessions - 1]].day)) return;
    if (auto *entry = publication_entry(day, period)) {
        memcpy(entry->digest, document.digest, sizeof(entry->digest));
        memcpy(entry->key, document.key, sizeof(entry->key));
        entry->bytes = document.bytes;
        entry->alias = document.alias;
        entry->state = ReportArtifact::Lookup::Ready;
        entry->match = KeyMatch::Current;
        entry->str_only = false;
        entry->check = retain_check ? DayCheck::SummaryChanged : DayCheck::Unchecked;
        if (entry->counted_missing && build_inventory.missing) --build_inventory.missing;
        entry->counted_missing = false;
        entry->inventoried = true;
    }
}

ReportArtifact::Lookup lookup_publication(const SdStorage::Session &session,
    uint16_t day, uint16_t period, const char *prefix, ReportArtifact::Document &document, bool read = true,
    CachedPublication **cached = nullptr) {
    if (!session.valid()) return ReportArtifact::Lookup::Failed;
    auto *entry = publication_entry(day, period, read);
    if (cached) *cached = entry;
    if (entry && entry->state != ReportArtifact::Lookup::Failed) {
        document = {};
        memcpy(document.digest, entry->digest, sizeof(document.digest));
        memcpy(document.key, entry->key, sizeof(document.key));
        document.bytes = entry->bytes;
        document.alias = entry->alias;
        return entry->state;
    }
    if (!read) return ReportArtifact::Lookup::Missing;
    const auto state = ReportArtifact::document_lookup(session, prefix, nullptr, document);
    if (state == ReportArtifact::Lookup::Ready) {
        Payload verified;
        // Validate old publications once, including fallback to an older slot.
        // A failed read may be transient; never memoize it as missing.
        if (!ReportArtifact::document_read(session, prefix, document, verified, nullptr))
            return ReportArtifact::Lookup::Failed;
    }
    if (entry && session.valid()) {
        memcpy(entry->digest, document.digest, sizeof(entry->digest));
        memcpy(entry->key, document.key, sizeof(entry->key));
        entry->bytes = document.bytes;
        entry->alias = document.alias;
        entry->state = state;
        entry->match = KeyMatch::Unknown;
        entry->forget_graph();
    }
    return state;
}

// Called under status_mux when demand changes. A network callback must
// never scan report jobs or acquire this lock.
void publish_demand_locked(bool foreground = false) {
    if (foreground) {
        foreground_at = millis();
        foreground_seen = true;
    }
    TaskCoordination::ReportDemand demand;
    demand.last_request = foreground_at;
    demand.recent = foreground_seen;
    demand.reading = __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) != 0;
    demand.background = status.available && (background_turn || status.state == State::WaitingStorage);
    const auto pending = status.jobs.pending();
    for (size_t i = 0; i < jobs.count; ++i) {
        if (!status.jobs.ids[i]) continue;
        const auto &job = jobs.data[i];
        if (job.readers) demand.reading = true;
        if (!(pending & (uint32_t(1) << i))) continue;
        if (!job.consumers) demand.background = true;
        else if (!demand.pending || int32_t(job.admitted_ms - demand.admitted) > 0) {
            demand.admitted = job.admitted_ms;
            demand.pending = true;
        }
    }
    TaskCoordination::runtime.reports(demand);
}

bool set_state_locked(State state, const char *error) {
    if (status.state == state && !strcmp(status.error, error)) return false;
    status.state = state;
    snprintf(status.error, sizeof(status.error), "%s", error);
    return true;
}

void publish(State state, const char *error = "") {
    portENTER_CRITICAL(&status_mux);
    const bool changed = status.state != state;
    if (set_state_locked(state, error)) {
        if (changed) publish_demand_locked();
        ++status.revision;
    }
    portEXIT_CRITICAL(&status_mux);
    if (changed) TaskCoordination::changed(TaskCoordination::Change::Reports);
}

void unlock_jobs() {
    xSemaphoreGive(mutex);
    if (!retry_requested.exchange(false)) return;
    portENTER_CRITICAL(&status_mux);
    ++status.jobs.retry_revision;
    portEXIT_CRITICAL(&status_mux);
    TaskCoordination::changed(TaskCoordination::Change::Reports);
}

bool reusable(const Job &job) {
    return job.state == JobState::Free || (job.state == JobState::Complete &&
        !job.pinned() && (job.cancelled || uint32_t(millis() - job.completed_ms) >=
            (job.code == 200 && !job.issue ? RETAIN_MS : DELIVERY_MS)));
}

// A joined GET has an independent cursor. Stop only when every consumer
// was a stream and all of them disconnected. Admission uses the same lock.
bool abandoned_window(Job &job) {
    if (job.request.action != Action::Window) return false;
    portENTER_CRITICAL(&status_mux);
    unsigned gone = 0;
    for (auto &reader : job.streams) if (reader && reader->cancelled) ++gone;
    const bool abandoned = gone && gone == job.consumers;
    if (abandoned) __atomic_store_n(&job.cancelled, true, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
    return abandoned;
}

bool reset_job(Job &job) {
    const size_t slot = &job - jobs.data;
    portENTER_CRITICAL(&status_mux);
    // A result GET can pin a candidate after the worker chose it for eviction.
    if (job.pinned()) { portEXIT_CRITICAL(&status_mux); return false; }
    status.jobs.ids[slot] = 0;
    status.jobs.ready &= ~(uint32_t(1) << slot);
    status.jobs.stale &= ~(uint32_t(1) << slot);
    publish_demand_locked();
    portEXIT_CRITICAL(&status_mux);
    if (job.state == JobState::Complete && job.code == 200 &&
        (job.request.action == Action::Days || job.request.action == Action::Prepare))
        ++cleanup_result_revision;
    if (job.id) TaskCoordination::changed(TaskCoordination::Change::Reports);
    job.~Job();
    new (&job) Job;
    return true;
}

struct ResultInputs {
    EdfCatalog::Status catalog;
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    const ReportOximetry::Identity archive = ReportOximetry::identity();
    const OximetryInputs oxi_inputs = oximetry_inputs();
    const bool readable = SdStorage::mounted() && SdStorage::local_access_allowed();

    ResultInputs() { EdfCatalog::get_status(catalog); }

    bool stale(const Job &job, uint32_t data) const {
        if (job.code == 409) return true; // Source revision changed before the worker could deliver it.
        if (job.code != 200) return false; // Terminal errors are still deliverable.
        const auto action = job.request.action;
        return !readable || job.files_revision != files || job.data_revision != data ||
            job.result_catalog != catalog.generation ||
            (action == Action::Oximetry && job.request.part && job.oxi_inputs != oxi_inputs) ||
            ((action == Action::Days || action == Action::Oximetry) &&
             (job.archive.id != archive.id || job.archive.version != archive.version));
    }
};

// Called under status_mux; keep the ID and any outstanding body leases.
void withdraw_result(size_t slot) {
    const uint32_t bit = uint32_t(1) << slot;
    status.jobs.ready &= ~bit;
    status.jobs.stale |= bit;
}

void complete_job(Job &job, uint32_t generation) {
    const ResultInputs inputs;
    const size_t slot = &job - jobs.data;
    job.result_catalog = generation;
    portENTER_CRITICAL(&status_mux);
    job.state = JobState::Complete;
    if (inputs.stale(job, status.data_revision)) withdraw_result(slot);
    else status.jobs.ready |= uint32_t(1) << slot;
    publish_demand_locked();
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    if (job.request.action == Action::Window) {
        for (auto &reader : job.streams) {
            WindowReader::send(reader, nullptr, job.id, job.error);
            reader.reset();
        }
        job.output.reset();
    }
    TaskCoordination::changed(TaskCoordination::Change::Reports);
}

// Calendar discovery and native zoom are short interactive reads. They can
// interrupt a long foreground history request using the same owner epoch.
bool short_read(Action action) {
    return action == Action::Days || action == Action::Window;
}

bool closed_read(const Request &request, uint16_t before) {
    return request.view == View::Day && request.day < before && request.action != Action::Reindex;
}

bool selected_night(const Job &job) {
    return !job.background && job.request.action == Action::Prepare &&
        job.request.view == View::Day && job.request.day;
}

bool early_calendar_request(const Request &request, bool background = false) {
    return !background && ((request.action == Action::Days && request.publications) ||
        (request.view == View::Day && request.day &&
         (request.action == Action::Prepare || request.action == Action::Window || request.action == Action::History)));
}

// Caller holds mutex; publish only fully admitted slots, before returning IDs.
void admit_job(Job &job) {
    job.admitted_ms = millis();
    portENTER_CRITICAL(&status_mux);
    status.jobs.ids[&job - jobs.data] = job.id;
    status.jobs.last_admitted = job.id;
    publish_demand_locked(job.consumers);
    if (!job.background && (short_read(job.request.action) ||
        (job.request.action == Action::History && (closed_day || closed_job))))
        __atomic_add_fetch(&days_epoch, 1, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&status_mux);
}

// Caller holds mutex. Reading a result can satisfy delivery early, but its
// body and referenced files stay pinned until the HTTP lease is released.
uint32_t remaining_delivery_ms(const Job &job, uint32_t now) {
    if (job.deliveries >= job.consumers) return 0;
    const uint32_t age = now - job.completed_ms;
    return age < DELIVERY_MS ? DELIVERY_MS - age : 0;
}

bool evictable(const Job &job) {
    return job.state == JobState::Complete && !job.pinned() && !remaining_delivery_ms(job, millis());
}
bool reclaim_result() {
    if (str_tables.clear() || ReportArtifact::DayTables::reclaim_downloads()) return true;
    // Called by Memory in any allocating task, including error serialization
    // with this mutex already held. Do not wait or touch SD here.
    if (!mutex || xSemaphoreTake(mutex, 0) != pdTRUE) return false;
    Job *oldest = nullptr;
    for (auto &job : jobs) {
        if (evictable(job) && job.body.capacity() &&
            (!oldest || int32_t(job.completed_ms - oldest->completed_ms) < 0)) oldest = &job;
    }
    const bool reclaimed = oldest && reset_job(*oldest);
    unlock_jobs();
    return reclaimed;
}
void yield_report_cpu(const Job *job = nullptr) {
    // Owner-only work batches: SD operations remain individually bounded, and
    // CPU codec/histogram loops also yield without a delay per sample or tile.
    static uint32_t batch_us = 0;
    const uint32_t now = micros();
    if (uint32_t(now - batch_us) >= 4000) {
        vTaskDelay(1);
        batch_us = micros();
        if (job && job->diagnostics) job->sleep_us += uint32_t(batch_us - now);
    }
}

bool aborted(const Job *job, const SdStorage::Session &session, bool cooperative = true,
             SdStorage::Session::YieldReason *yield = nullptr) {
    yield_report_cpu(job);
    const uint32_t observed = job && job->diagnostics ? micros() : 0;
    observe_report_jobs();
    if (job && job->diagnostics) job->observe_us += uint32_t(micros() - observed);
    // A one-shot SD request can disappear before an outer decoder checks
    // why its nested read stopped. Resume the same record on the next grant.
    if (cooperative && job && job->storage_yielded) return true;
    if (cooperative && (session.yield_requested(yield) ||
        (TaskCoordination::runtime.activity().background_paused() && (!job || job->background)))) {
        if (job) job->storage_yielded = true;
        return true;
    }
    if (cooperative && job && job->background && StorageBrowser::downloading()) {
        job->storage_yielded = true;
        return true;
    }
    const bool backfill_limit = cooperative && job && !job->background &&
        !short_read(job->request.action) && job->backfill_waiting &&
        uint32_t(millis() - job->turn_started_ms) >= FOREGROUND_TURN_MS;
    const bool turn_limit = cooperative && job && job->protected_turn &&
        uint32_t(millis() - job->turn_started_ms) >= job->turn_budget_ms;
    bool advanced = false;
    if (cooperative && job) {
        // Seed at the first real checkpoint, not the transient indexing flag
        // on every resume. Reopening alone cannot spend the useful turn.
        if (!job->turn_progress_set) {
            job->turn_progress = report_progress_point(*job);
            job->turn_progress_set = true;
        } else if (backfill_limit || turn_limit) {
            const auto point = report_progress_point(*job);
            advanced = point.step > job->turn_progress.step ||
                (point.step == job->turn_progress.step && point.units > job->turn_progress.units);
        }
    }
    const bool backfill_turn = backfill_limit && advanced;
    if (backfill_turn) backfill_due = true;
    if (cooperative && job &&
        (backfill_turn || (turn_limit && advanced) ||
         (!job->protected_turn &&
          ((job->background && job->foreground_epoch != __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE)) ||
           (!short_read(job->request.action) && job->days_epoch != __atomic_load_n(&days_epoch, __ATOMIC_ACQUIRE)))))) {
        job->storage_yielded = true;
        return true;
    }
    return (job && __atomic_load_n(&job->cancelled, __ATOMIC_ACQUIRE)) ||
        (!session.report_before() && !AirSenseState::local_background_allowed()) || !session.valid();
}

void source_path(const IndexedSession &entry, uint8_t file, const char *ext,
                 char (&out)[96]) {
    snprintf(out, sizeof(out), "/DATALOG/%s/%s_%s.%s", entry.entry.therapy_day,
             entry.entry.file_prefix, SUFFIXES[file], ext);
}
void cache_path(const IndexedSession &entry, const char *ext, char (&out)[96]) {
    Paths::day_directory(out, sizeof(out), entry.entry.therapy_day);
    const size_t at = strlen(out);
    if (rebuild_generation) snprintf(out + at, sizeof(out) - at, "/%s.g%lu.%s",
        entry.entry.file_prefix, static_cast<unsigned long>(rebuild_generation), ext);
    else snprintf(out + at, sizeof(out) - at, "/%s.%s", entry.entry.file_prefix, ext);
}

bool catalog_day(const char *text, uint16_t &out) {
    if (strlen(text) != 8) return false;
    int parts[3] = {};
    for (size_t i = 0; i < 8; ++i) {
        if (text[i] < '0' || text[i] > '9') return false;
        const size_t part = i < 4 ? 0 : i < 6 ? 1 : 2;
        parts[part] = parts[part] * 10 + text[i] - '0';
    }
    char dac[9];
    snprintf(dac, sizeof(dac), "%02d%02d%04d", parts[2], parts[1], parts[0]);
    Air10Clock::Calendar calendar;
    if (!Air10Clock::parse_calendar(dac, "120000", calendar)) return false;
    const int32_t day = Air10Clock::civil_epoch_day(parts[0], parts[1], parts[2]);
    if (day <= 0 || day >= UINT16_MAX) return false;
    out = static_cast<uint16_t>(day);
    return true;
}

bool resize_index(size_t total, bool append = false) {
    index_error = "session_limit";
    if (total > MAX_SESSION_COUNT) return false;
    if (total != index_count) {
        const size_t bytes = total * (sizeof(IndexedSession) + sizeof(uint16_t));
        if (!bytes) {
            aircannect::Memory::free(index);
            index = nullptr;
        } else {
            void *grown = aircannect::Memory::realloc_large(index, bytes, bytes <= INTERNAL_WORK);
            if (!grown) { index_error = "index_alloc"; return false; }
            index = static_cast<IndexedSession *>(grown);
        }
        // The sorted ordinals share the allocation, immediately after the rows.
        // Move them before constructing the new row over their former address.
        if (append && ordered_sessions)
            memmove(reinterpret_cast<uint16_t *>(index + total), index + index_count, ordered_sessions * sizeof(uint16_t));
        if (total > index_count)
            for (size_t i = index_count; i < total; ++i)
                new (&index[i]) IndexedSession;
        index_count = total;
        day_order = index ? reinterpret_cast<uint16_t *>(index + index_count) : nullptr;
    }
    return true;
}

void order_index(bool append = false) {
    if (append) {
        const auto &added = index[index_count - 1];
        const auto *prior = ordered_sessions ? &index[day_order[ordered_sessions - 1]] : nullptr;
        // A live session can replace a stale-only night. In that case the
        // normal grouping below must drop the absent ordinals first.
        if ((added.entry.flags & EdfCatalog::ENTRY_LIVE_COMPLETE) && !added.absent &&
            (!prior || prior->day < added.day || (prior->day == added.day && !prior->absent))) {
            if (!prior || prior->day != added.day) ++ordered_days;
            ordered_partial |= added.key.present != 31;
            day_order[ordered_sessions++] = uint16_t(index_count - 1);
            return;
        }
    }
    ordered_sessions = 0;
    for (size_t i = 0; i < index_count; ++i)
        if (index[i].entry.flags & EdfCatalog::ENTRY_LIVE_COMPLETE) day_order[ordered_sessions++] = uint16_t(i);
    if (ordered_sessions) std::sort(day_order, day_order + ordered_sessions, session_day_before);
    ordered_days = 0;
    ordered_partial = false;
    size_t kept = 0;
    for (size_t first = 0; first < ordered_sessions;) {
        size_t end = first;
        bool all_absent = true;
        do {
            all_absent &= index[day_order[end]].absent;
            ++end;
        } while (end < ordered_sessions && index[day_order[end]].day == index[day_order[first]].day);
        // Keep the stale-only night visible for the existing recovery path.
        // On a surviving night only sessions seen in its directory contribute.
        for (; first < end; ++first) {
            const auto &entry = index[day_order[first]];
            if (!all_absent && entry.absent) continue;
            ordered_partial |= entry.key.present != 31;
            day_order[kept++] = day_order[first];
        }
        ++ordered_days;
    }
    ordered_sessions = kept;
}

bool refresh_index(const SdStorage::Session &session, const Job *job = nullptr) {
    SdStorage::Reader source_reader;
    index_failure = IndexFailure::Error;
    index_error = "catalog_status";
    index_error_entry = SIZE_MAX;
    EdfCatalog::Changes changes;
    bool incremental = false;
    if (!session.run([&](fs::FS &) {
        incremental = EdfCatalog::changes_since(catalog_generation, changes);
        return changes.catalog.ready;
    })) {
        if (aborted(job, session)) index_failure = IndexFailure::Preempted;
        else if (!changes.catalog.ready) index_failure = IndexFailure::WaitingCatalog;
        return false;
    }
    if (!EdfCatalog::Sources::ready()) {
        index_failure = EdfCatalog::Sources::failed() ? IndexFailure::Error : IndexFailure::WaitingCatalog;
        index_error = "source_observations";
        return false;
    }
    const uint32_t sources = EdfCatalog::Sources::revision();
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    const uint32_t invalidation = __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE);
    const bool invalidated = invalidation != indexed_invalidation;
    const bool sources_changed = sources != source_revision;
    if (index_ready && !invalidated && !sources_changed && changes.catalog.generation == catalog_generation && files == file_revision)
        return true;
    const bool resume = index_scan.active && scanning_sources == sources && index_scan.catalog == changes.catalog.generation &&
        index_scan.files == files && index_scan.invalidation == invalidation &&
        changes.catalog.entries == index_count;
    if (!resume) {
        // A changed source invalidates the partially updated in-memory index.
        // Mere SD/therapy preemption retains both the cursor and change flags.
        const bool intact_catalog = !index_scan.active && index_ready && !invalidated && incremental &&
            files == file_revision && changes.catalog.entries >= index_count;
        const bool full = !intact_catalog ||
            (sources_changed && !EdfCatalog::Sources::retains_prefix(source_revision, index_count));
        if (full) {
            cleanup_due.full = artifact_cleanup.rescan = true;
            recheck_all_dates();
        }
        if (full && (!index_ready || invalidated || files != file_revision || !incremental)) {
            invalidate_day(); invalidate_str(); dataset_id[0] = 0;
        }
        const auto old_generation = rebuild_generation;
        if (!dataset(session, job && job->request.action == Action::Reindex)) {
            index_error = "dataset_identity"; return false;
        }
        const size_t old_count = index_count;
        const bool append = !full && changes.catalog.entries == old_count + 1;
        if (!resize_index(changes.catalog.entries, append)) return false;
        calendar_only = false;
        index_scan = {true, full, !index_ready || changes.catalog.entries < old_count, false,
                      changes.catalog.generation, files, invalidation, millis(), 0, 0};
        scanning_sources = sources;
        index_scan.new_dataset = old_generation != rebuild_generation;
        index_scan.append_only = append;
        index_scan.reuse_catalog = full && intact_catalog && changes.count && !index_scan.new_dataset;
        index_ready = false;
    } else ++index_scan.resumes;
    const size_t count = index_scan.full ? index_count : changes.count;
    for (; index_scan.next < count; ++index_scan.next) {
        uint32_t rate;
        if (index_scan.log.sample(millis(), index_scan.next, rate))
            Log::logf(CAT_REPORT, LOG_INFO, "source index sessions=%u/%u rate=%u sessions/h\n",
                      unsigned(index_scan.next), unsigned(count), rate);
        if (aborted(job, session)) {
            index_failure = IndexFailure::Preempted;
            return false;
        }
        // Even a full source recheck can reuse unchanged catalog metadata. Start
        // at the first changed ordinal, then wrap to the previous sessions.
        const size_t i = index_scan.reuse_catalog ? (changes.indexes[0] + index_scan.next) % count :
            index_scan.full ? index_scan.next : changes.indexes[index_scan.next];
        index_error_entry = i;
        index_error = "catalog_index";
        if (i >= index_count) return false;
        IndexedSession next;
        index_error = "catalog_read";
        auto *end = changes.indexes + changes.count;
        if (index_scan.reuse_catalog && std::find(changes.indexes, end, i) == end)
            next.entry = index[i].entry;
        else if (!session.run([&](fs::FS &) { return EdfCatalog::read(i, next.entry); })) return false;
        index_error = "catalog_day";
        if (!catalog_day(next.entry.therapy_day, next.day)) return false;
        // STR readiness is not a detail-data revision.
        const bool summary_update = index[i].entry.str_digest != next.entry.str_digest ||
            ((index[i].entry.flags ^ next.entry.flags) & EdfCatalog::ENTRY_STR_READY);
        index_scan.summary_changed |= summary_update;
        const bool changed = strcmp(index[i].entry.file_prefix, next.entry.file_prefix) ||
            strcmp(index[i].entry.therapy_day, next.entry.therapy_day) ||
            ((index[i].entry.flags ^ next.entry.flags) & EdfCatalog::ENTRY_LIVE_COMPLETE);
        bool inputs_changed = changed || summary_update;
        if (index_scan.full || changed) {
            index_error = "source_fingerprint";
            if (!next.read_sources(session, i, source_reader)) return false;
            const bool key_changed = !(index[i].key == next.key) || next.absent != index[i].absent;
            if (changed || key_changed) {
                if (i + 1 != index_count) index_scan.append_only = false;
                inputs_changed = true;
                if (index[i].day) invalidate_day(index[i].day);
                invalidate_day(next.day);
            }
            // A changed fingerprint is not proof that the sources can rebuild
            // the old cache. Its header rejects mismatches; retain the bytes
            // until a validated replacement is available.
            index_scan.detail_changed |= changed || key_changed;
        } else {
            next.key = index[i].key;
            next.absent = index[i].absent;
            next.samples = index[i].samples;
        }
        if (inputs_changed && !index_scan.full) {
            recheck_date(next.day, changed);
            if (index[i].day != next.day) recheck_date(index[i].day);
        }
        if (!changed && next.key == index[i].key)
            next.unreadable_file = index[i].unreadable_file;
        index[i] = next;
    }
    if (index_scan.full) cache_usage_known = false;
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (aborted(job, session) || !current.ready || current.generation != index_scan.catalog ||
        !EdfCatalog::Sources::ready() || sources != EdfCatalog::Sources::revision() ||
        SdStorage::files_revision(SdStorage::FileScope::Reports) != index_scan.files ||
        __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE) != index_scan.invalidation) {
        index_failure = IndexFailure::Preempted;
        return false;
    }
    const bool detail_changed = index_scan.detail_changed, summary_changed = index_scan.summary_changed;
    if (summary_changed) invalidate_str();
    catalog_generation = changes.catalog.generation;
    file_revision = files;
    indexed_invalidation = invalidation;
    if (index_scan.full || detail_changed) order_index(index_scan.append_only);
    index_ready = true;
    if ((detail_changed || summary_changed) && !invalidated) __atomic_add_fetch(&data_revision, 1, __ATOMIC_RELEASE);
    portENTER_CRITICAL(&status_mux);
    source_revision = sources;
    status.catalog_generation = catalog_generation;
    status.files_revision = file_revision;
    status.sessions = index_count;
    status.data_revision = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
    if (detail_changed || summary_changed || invalidated) ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    Log::logf(CAT_REPORT, LOG_DEBUG, "EDF index ready entries=%u checked=%u resumes=%lu elapsed=%lums\n",
        unsigned(index_count), unsigned(count), static_cast<unsigned long>(index_scan.resumes),
        static_cast<unsigned long>(millis() - index_scan.started_ms));
    index_scan = {};
    return true;
}

struct Input {
    SdStorage::Reader file;
    ReportEdf::Reader reader;
    ReportEdf::Header *header = nullptr;
    uint8_t *buffer = nullptr, *record = nullptr;
    uint64_t window_start = 0;
    size_t window_bytes = 0;
    size_t record_capacity = 0;
    uint64_t record_offset = UINT64_MAX;
    size_t record_loaded = 0;
    uint32_t first_used_record = 0;
    bool header_ready = false, reading_header = false;
    char path[96] = {};
    SdStorage::Session session;
    const Job *job;
    ReportArtifact::Producer *artifact = nullptr;
    Input(const SdStorage::Session &session, const Job &job) : session(session), job(&job) {
        void *memory = aircannect::Memory::alloc_large(sizeof(ReportEdf::Header),
                                                      sizeof(ReportEdf::Header) <= INTERNAL_WORK);
        if (memory) header = new (memory) ReportEdf::Header;
    }
    ~Input() {
        aircannect::Memory::free(header);
        aircannect::Memory::free(buffer);
    }
    bool artifact_stopped(const ReportArtifact::Producer *producer, const char *at) const {
        // The SD waiter can leave before the report worker ends this turn.
        if (producer && producer->interrupted()) {
            job->storage_yielded = true;
            return false;
        }
        return note_issue(*job, producer ? producer->error() : "artifact_alloc", at);
    }
    size_t read_source(uint64_t offset, uint8_t *out, size_t bytes) {
        const uint32_t started = job->diagnostics ? micros() : 0;
        const size_t count = file.read_at(offset, out, bytes) ? bytes : 0;
        if (job->diagnostics) {
            job->source_us += uint32_t(micros() - started);
            job->source_bytes += count;
            ++job->source_reads;
        }
        return count;
    }

    uint64_t record_us() const { return llround(header->record_seconds * 1000000); }

    bool open(const SdStorage::Session &session, const IndexedSession &entry, uint8_t kind) {
        char source[96];
        source_path(entry, kind, "edf", source);
        this->session = session;
        if (header_ready && !strcmp(path, source))
            return file || file.open(session, path);
        if (!open_file(source)) return false;
        // A bounded descriptor read is the smallest resumable metadata step.
        // Recording/USB revocation still interrupts each underlying read.
        reading_header = true;
        const bool parsed = ReportEdf::read_header(reader, *header);
        reading_header = false;
        if (!parsed) return note_issue(*job, "source_header", path);
        if (kind < entry.samples.size()) {
            auto &range = entry.samples[kind];
            range = {};
            if (header->start_seconds > 0 && header->start_seconds <= UINT32_MAX &&
                header->records && header->record_seconds * header->records <= 86400) {
                const uint64_t duration = record_us() * header->records;
                range = {uint32_t(header->start_seconds), uint32_t((duration + 999) / 1000)};
            }
        }
        header_ready = prepare_record();
        return header_ready;
    }
    bool open_file(const char *source) {
        if (!header) return note_issue(*job, "header_alloc");
        window_bytes = 0;
        record_offset = UINT64_MAX;
        record_loaded = 0;
        header_ready = false;
        *header = {};
        snprintf(path, sizeof(path), "%s", source);
        if (!file.open(session, path)) return note_issue(*job, "source_open", path);
        reader = {[](void *ctx, uint64_t offset, uint8_t *out, size_t count) {
            auto &input = *static_cast<Input *>(ctx);
            if (aborted(input.job, input.session, !input.reading_header)) return false;
            const auto &header = *input.header;
            if (!input.reading_header && input.record && header.record_bytes && offset >= header.header_bytes &&
                offset + count <= header.header_bytes + uint64_t(header.records) * header.record_bytes) {
                const uint64_t base = header.header_bytes +
                    ((offset - header.header_bytes) / header.record_bytes) * header.record_bytes;
                if (offset + count <= base + header.record_bytes) {
                    if (!input.load_record((base - header.header_bytes) / header.record_bytes)) return false;
                    memcpy(out, input.record + (offset - base), count);
                    return true;
                }
            }
            size_t done = 0;
            while (done < count) {
                const size_t take = std::min(count - done, SdStorage::READ_CHUNK_BYTES);
                if (input.read_source(offset + done, out + done, take) != take)
                    return note_issue(*input.job, "source_read", input.path);
                done += take;
            }
            return true;
        }, this, file.size()};
        return true;
    }
    bool prepare_record() {
        const size_t wanted = std::max<size_t>(header->record_bytes,
            std::min<uint64_t>(uint64_t(header->records) * header->record_bytes, SdStorage::READ_CHUNK_BYTES));
        if (wanted > record_capacity) {
            size_t capacity = wanted;
            void *grown = aircannect::Memory::realloc_large(buffer, capacity, capacity <= INTERNAL_WORK);
            if (!grown && record_capacity < header->record_bytes && header->record_bytes < wanted) {
                capacity = header->record_bytes;
                grown = aircannect::Memory::realloc_large(buffer, capacity, capacity <= INTERNAL_WORK);
            }
            if (grown) {
                buffer = static_cast<uint8_t *>(grown);
                record_capacity = capacity;
            }
        }
        record = buffer;
        return record_capacity >= header->record_bytes || note_issue(*job, "record_alloc", path);
    }

    bool load_record(uint32_t index) {
        if (aborted(job, session) || index >= header->records || !buffer || !header->record_bytes ||
            record_capacity < header->record_bytes) return false;
        const size_t size = header->record_bytes;
        const uint64_t base = header->header_bytes + uint64_t(index) * size;
        if (base < window_start || base + size > window_start + window_bytes) {
            const size_t span = std::min<size_t>(header->records - index, record_capacity / size) * size;
            if (base != window_start) {
                // A short grant may end partway through the next record.
                const size_t consumed = base >= window_start && base - window_start < window_bytes
                    ? size_t(base - window_start) : window_bytes;
                window_bytes -= consumed;
                if (window_bytes) memmove(buffer, buffer + consumed, window_bytes);
                window_start = base;
            }
            record_offset = base;
            record_loaded = std::min(window_bytes, size);
            while (window_bytes < span) {
                if (aborted(job, session)) return false;
                const size_t take = std::min(span - window_bytes, SdStorage::READ_CHUNK_BYTES);
                if (read_source(base + window_bytes, buffer + window_bytes, take) != take)
                    return note_issue(*job, "source_read", path);
                window_bytes += take;
                record_loaded = std::min(window_bytes, size);
            }
        }
        record_offset = base;
        record_loaded = size;
        record = buffer + (base - window_start);
        return true;
    }

    template <typename Sink>
    bool scan_records(const int *signals, size_t count, uint32_t &next, uint32_t end, Sink consume) {
        if (next > end || end > header->records) return false;
        bool present = false;
        for (size_t c = 0; c < count; ++c) present |= signals[c] >= 0;
        if (!present) return true;
        for (; next < end; ++next) {
            const uint32_t n = next;
            if (!load_record(n)) return false;
            if (artifact) {
                const uint32_t started = job->diagnostics ? micros() : 0;
                if (!artifact->record(*header, record, header->record_bytes))
                    return artifact_stopped(artifact, path);
                if (job->diagnostics) job->tiles_us += uint32_t(micros() - started);
            }
            for (size_t c = 0; c < count; ++c) {
                if (signals[c] < 0) continue;
                ReportEdf::RecordSamples samples;
                // Commit all histogram channels with the producer's whole record.
                // No SD access or cancellation point splits this bounded update.
                if (!ReportEdf::record_samples(*header, record, header->record_bytes, signals[c], samples) ||
                    !consume(c, uint64_t(n) * samples.signal->samples_per_record, samples)) return false;
            }
        }
        return true;
    }

};

double chart_scale(size_t c, const ReportEdf::Signal &signal);

bool artifact_identity(const IndexedSession &entry, uint8_t kind, char (&prefix)[96], uint8_t (&key)[32]) {
    if (!Paths::day_directory(prefix, sizeof(prefix), entry.entry.therapy_day)) return false;
    const size_t at = strlen(prefix);
    snprintf(prefix + at, sizeof(prefix) - at, "/%s_%s", entry.entry.file_prefix, SUFFIXES[kind]);
    if (rebuild_generation) snprintf(prefix + strlen(prefix), sizeof(prefix) - strlen(prefix),
        ".g%lu", static_cast<unsigned long>(rebuild_generation));
    uint8_t identity[24] = {};
    SdStorage::put_le16(identity, ReportArtifact::VERSION);
    identity[2] = kind;
    identity[3] = (entry.key.checksums >> kind) & 1;
    SdStorage::put_le32(identity + 4, uint32_t(entry.key.sizes[kind]));
    SdStorage::put_le32(identity + 8, uint32_t(entry.key.sizes[kind] >> 32));
    memcpy(identity + 12, entry.key.sidecars[kind], 8);
    SdStorage::put_le32(identity + 20, entry.key.modified[kind]);
    return ReportArtifact::fingerprint(identity, sizeof(identity), key);
}

ReportArtifact::Publication *prepared_tile(const Job &, const IndexedSession &, uint8_t);

struct ArtifactBuild {
    Input &input;
    std::unique_ptr<ReportArtifact::Producer> &producer;
    bool failed = false;
    ReportArtifact::Publication *tile = nullptr;

    ArtifactBuild(Input &input, const IndexedSession &entry, uint8_t kind, bool enabled,
                  std::unique_ptr<ReportArtifact::Producer> &producer) : input(input), producer(producer) {
        if (!enabled) return;
        tile = prepared_tile(*input.job, entry, kind);
        if (producer) {
            if (producer->resume(input.session)) input.artifact = producer.get();
            else { failed = true; input.artifact_stopped(producer.get(), input.path); }
            return;
        }
        char prefix[96];
        uint8_t key[32];
        if (!artifact_identity(entry, kind, prefix, key)) {
            failed = true; note_issue(*input.job, "artifact_digest"); return;
        }
        ReportArtifact::Publication existing;
        const auto lookup = tile ? (tile->bytes ? ReportArtifact::Lookup::Ready : ReportArtifact::Lookup::Missing)
                                 : ReportArtifact::lookup(input.session, prefix, key, existing);
        if (lookup == ReportArtifact::Lookup::Ready) return;
        if (lookup != ReportArtifact::Lookup::Missing) {
            failed = true;
            note_issue(*input.job, lookup == ReportArtifact::Lookup::Invalid ? "artifact_invalid" : "artifact_lookup", prefix);
            return;
        }
        ReportArtifact::Selection selection[ReportArtifact::MAX_TRACKS];
        size_t count = 0;
        for (size_t c = 0; c <= CHANNEL_COUNT; ++c) {
            if ((c ? CHANNELS[c - 1].file : 0) != kind) continue;
            const int signal = ReportEdf::find_signal(*input.header, c ? CHANNELS[c - 1].signal : "Flow.40ms");
            if (signal < 0) continue;
            selection[count++] = {uint16_t(c ? CHANNELS[c - 1].artifact_id : SignalId::Flow),
                uint16_t(signal), chart_scale(c, input.header->signals[signal]),
                c ? CHANNELS[c - 1].id : "Flow", c ? CHANNELS[c - 1].unit : "L/min"};
        }
        if (!count) return;
        producer.reset(new (std::nothrow) ReportArtifact::Producer(input.session, [](void *context) {
            const auto &input = *static_cast<Input *>(context);
            return aborted(input.job, input.session);
        }, &input));
        if (!producer || !producer->begin(prefix, key, *input.header, selection, count)) {
            failed = true;
            input.artifact_stopped(producer.get(), prefix);
            producer.reset();
            return;
        }
        input.artifact = producer.get();
    }
    ~ArtifactBuild() { input.artifact = nullptr; }
    bool needed() const { return producer != nullptr; }
    bool finish() {
        input.artifact = nullptr;
        ReportArtifact::Publication publication;
        const uint32_t started = input.job->diagnostics ? micros() : 0;
        const bool complete = !producer || producer->finish(tile ? *tile : publication);
        if (!complete && !aborted(input.job, input.session))
            input.artifact_stopped(producer.get(), input.path);
        if (input.job->diagnostics) input.job->tiles_us += uint32_t(micros() - started);
        if (complete) {
            Log::ScopedMicros measured(input.job->cleanup_us, input.job->diagnostics);
            producer.reset();
        }
        return complete;
    }
};

struct StrLayoutCache {
    ReportEdf::Layout layout;
    ReportEdf::Signal *signals = nullptr;
    uint64_t bytes = 0;

    void reset() {
        aircannect::Memory::free(signals);
        signals = nullptr;
        layout = {};
        bytes = 0;
    }
    bool load(const ReportEdf::Reader &reader) {
        if (signals && bytes == reader.size) return true;
        reset();
        if (!ReportEdf::read_layout(reader, layout) || layout.record_seconds != 86400 ||
            layout.records > Air10StrTimeline::RECORD_LIMIT) return false;
        const size_t size = layout.signal_count * sizeof(*signals);
        signals = static_cast<ReportEdf::Signal *>(aircannect::Memory::alloc_large(size, size <= INTERNAL_WORK));
        if (!signals || !ReportEdf::read_signals(reader, layout, signals, layout.signal_count, true) ||
            layout.record_bytes > 4096) { reset(); return false; }
        for (size_t i = 0; i < layout.signal_count; ++i) {
            const auto &date = signals[i];
            if (strcmp(date.label, "Date")) continue;
            if (date.samples_per_record == 1 && date.digital_min == 0 &&
                date.physical_min == 0 && date.physical_max == date.digital_max) {
                bytes = reader.size;
                return true;
            }
            break;
        }
        reset();
        return false;
    }
} str_layout;

void invalidate_str() { str_layout.reset(); }

struct HistoricalStr {
    Input input;
    const ReportEdf::Signal *signals = nullptr;
    bool present = false;

    HistoricalStr(const SdStorage::Session &session, const Job &job) : input(session, job) {}

    const ReportEdf::Signal *find(const char *label) const {
        if (!signals || !input.header) return nullptr;
        for (size_t i = 0; i < input.header->signal_count; ++i)
            if (!strcmp(signals[i].label, label)) return &signals[i];
        return nullptr;
    }
    double value(const char *label, double scale = 1) const {
        const auto *signal = find(label);
        if (!present || !signal || signal->samples_per_record != 1) return NAN;
        const uint8_t *sample = input.record + signal->record_offset;
        const uint16_t raw = sample[0] | uint16_t(sample[1]) << 8;
        if (raw == UINT16_MAX) return NAN;
        const int32_t digital = signal->digital_min < 0 ? int16_t(raw) : int32_t(raw);
        return signal->valid(digital) ? signal->physical(digital) * scale : NAN;
    }
    bool load(uint16_t day) {
        if (!input.open_file("/STR.edf") || !str_layout.load(input.reader)) return false;
        auto &header = *input.header;
        static_cast<ReportEdf::Layout &>(header) = str_layout.layout;
        signals = str_layout.signals;
        if (!input.prepare_record()) return false;
        const auto *date = find("Date");
        const int64_t guessed = int64_t(day) - header.start_seconds / 86400;
        auto read = [&](uint32_t record) {
            uint8_t bytes[2];
            return input.reader.read(input.reader.context,
                header.header_bytes + uint64_t(record) * header.record_bytes + date->record_offset,
                bytes, sizeof(bytes));
        };
        // The current timeline is continuous. Older compact files are located
        // by their Date samples, never by substituting a neighbouring record.
        if (guessed >= 0 && guessed < header.records) {
            if (!read(uint32_t(guessed))) return false;
            present = true;
            if (value("Date") == day) {
                present = std::isfinite(value("Mode")) || std::isfinite(value("Duration"));
                input.file.close(); return true;
            }
        }
        for (uint32_t record = 0; record < header.records; ++record) {
            if (!read(record)) return false;
            present = true;
            if (value("Date") == day) {
                present = std::isfinite(value("Mode")) || std::isfinite(value("Duration"));
                input.file.close(); return true;
            }
        }
        present = false;
        input.file.close();
        return true;
    }
    bool load_summary(uint16_t day);
    void channel_json(Payload &body, size_t c, bool from_edf, const ReportEdf::Statistics &stats, double coverage) const {
        body.print("%s{\"id\":\"%s\",\"label\":\"%s\",\"unit\":\"%s\",\"count\":%llu,",
                   c ? "," : "", CHANNELS[c].id, CHANNELS[c].label, CHANNELS[c].unit,
                   static_cast<unsigned long long>(from_edf ? stats.count : 0));
        body.print("\"coverage_seconds\":%.10g,", from_edf ? coverage : 0);
        const double values[] = {from_edf ? stats.min : NAN, from_edf ? stats.mean : NAN,
            from_edf ? stats.median : statistic(c, "50"),
            from_edf ? stats.p95 : statistic(c, "95"), from_edf ? stats.max : statistic(c, "Max")};
        constexpr const char *keys[] = {"min", "mean", "median", "p95", "max"};
        bool str_value = false;
        for (size_t n = 0; n < 5; ++n) {
            body.print("\"%s\":", keys[n]);
            if (std::isfinite(values[n])) { body.print("%.10g,", values[n]); str_value |= !from_edf; }
            else body.print("null,");
        }
        body.print("\"source\":\"%s\"}", from_edf ? "edf" : str_value ? "str" : "");
    }
    void settings_json(Payload &body, uint16_t day) const {
        body.print(",\"settings\":{\"day\":%u,\"available\":%s,\"fields\":[", day, present ? "true" : "false");
        bool comma = false;
        auto append = [&](const char *tag) {
            const auto *def = var_lookup(tag);
            if (!def) return;
            const auto &schema = Air10Edf::str_schema();
            for (size_t i = 0; i < schema.signal_count; ++i) {
                if (strcmp(Air10Edf::str_signal_tag(i), tag)) continue;
                const auto &spec = schema.signals[i];
                const auto *signal = find(spec.label);
                const double saved = value(spec.label);
                if (!std::isfinite(saved) || !signal || strcmp(signal->unit, spec.dimension)) return;
                char text[48];
                const bool option = def->type == SET_ENUM && saved >= 0 && saved <= INT32_MAX &&
                    saved == std::floor(saved) && setting_enum_label(def, int(saved), text, sizeof(text));
                if (!option)
                    snprintf(text, sizeof(text), "%.8g", saved);
                // Text and labels come only from the static Air10 catalog or
                // numeric formatting, never live metadata or file strings.
                body.print("%s{\"tag\":\"%s\",\"label\":\"%s\",\"value\":\"%s\",\"unit\":\"%s\"",
                           comma ? "," : "", tag, def->label, text, spec.dimension);
                if (option) body.print(",\"option\":%d", int(saved));
                body.print("}");
                comma = true;
                return;
            }
        };
        append("MOP");
        const double mode = value("Mode");
        if (std::isfinite(mode) && mode >= 0 && mode < MODE_COUNT && mode == std::floor(mode)) {
            for (const char *tag : MODE_LAYOUT[int(mode)]) { if (!tag) break; append(tag); }
            for (const char *tag : COMFORT_LAYOUT[int(mode)]) { if (!tag) break; append(tag); }
        }
        for (const char *tag : EPR_VARS) { if (!tag) break; append(tag); }
        append("SST");
        for (const char *tag : ACCESSORY_VARS) { if (!tag) break; append(tag); }
        body.print("]}");
    }
    double statistic(size_t channel, const char *suffix) const {
        const char *base = channel == 0 ? "TgtIPAP" : channel == 1 ? "TgtEPAP" : CHANNELS[channel].id;
        char label[32];
        snprintf(label, sizeof(label), "%s.%s", base, suffix);
        const auto *signal = find(label);
        if (!signal) return NAN;
        double scale = 1;
        if (channel == 3 && !strcmp(signal->unit, "L/s")) scale = 60;
        else if (channel == 6 && !strcmp(signal->unit, "L")) scale = 1000;
        else if (channel == 12 && !strcmp(signal->unit, "seconds")) scale = 1;
        else if (strcmp(signal->unit, CHANNELS[channel].unit)) return NAN;
        return value(label, scale);
    }
};

size_t total_bins(const CacheHeader &header) {
    size_t count = 0;
    for (const auto &channel : header.channels) count += channel.bins;
    return count;
}
size_t packed_bytes(const CacheHeader &header) {
    size_t entries = 0;
    for (const auto &channel : header.channels) entries += channel.occupied;
    return entries * sizeof(ReportEdf::SparseBin);
}

bool pack_session(SessionData &data) {
    for (const auto &channel : data.header.channels) if (channel.count > UINT32_MAX) return false;
    size_t base = 0, bytes = 0;
    for (auto &channel : data.header.channels) {
        for (size_t i = 0; i < channel.bins; ++i) {
            const uint64_t count = data.counters()[base + i];
            if (!count) continue;
            const ReportEdf::SparseBin entry{uint16_t(base + i), uint32_t(count)};
            // Each emitted pair ends before the next unread eight-byte counter.
            memcpy(static_cast<uint8_t *>(data.histogram_data) + bytes, &entry, sizeof(entry));
            bytes += sizeof(entry);
            ++channel.occupied;
        }
        base += channel.bins;
    }
    return true;
}

bool allocate_data(SessionData &out, bool events = true) {
    const size_t count = total_bins(out.header);
    if (count > MAX_BINS || out.header.events > MAX_DISK_EVENTS) return false;
    uint64_t *bins = nullptr;
    Event *event_data = nullptr;
    if (count) {
        const size_t bytes = count * sizeof(uint64_t);
        bins = static_cast<uint64_t *>(aircannect::Memory::alloc_large(bytes, bytes <= INTERNAL_WORK));
        if (!bins) return false;
        memset(bins, 0, bytes);
    }
    if (events && out.header.events) {
        const size_t bytes = std::min<size_t>(out.header.events, MAX_EVENTS) * sizeof(Event);
        event_data = static_cast<Event *>(aircannect::Memory::alloc_large(bytes, bytes <= INTERNAL_WORK));
        if (!event_data) { aircannect::Memory::free(bins); return false; }
    }
    aircannect::Memory::free(out.histogram_data);
    aircannect::Memory::free(out.events);
    out.histogram_data = bins;
    out.events = event_data;
    return true;
}

bool sane_header(const CacheHeader &h, const IndexedSession &entry, uint64_t bytes) {
    if (h.version != STATS_CACHE_VERSION || h.header_bytes != sizeof(h) ||
        memcmp(h.magic, "ABRPT01", 8) || !(h.key == entry.key) || h.day != entry.day ||
        h.events > MAX_DISK_EVENTS ||
        h.start_ms < 0 || h.end_ms < h.start_ms ||
        h.chart_start_ms < 0 || h.chart_end_ms < h.chart_start_ms ||
        h.event_from_ms < 0 || h.event_to_ms < h.event_from_ms ||
        !std::isfinite(h.used_seconds) || h.used_seconds < 0 || h.used_seconds > 86400 ||
        !std::isfinite(h.csr_seconds) || h.csr_seconds < 0 || h.csr_seconds > h.used_seconds ||
        !std::isfinite(h.leak_high_seconds) || h.leak_high_seconds < 0 || h.leak_high_seconds > 86400 ||
        h.bytes != bytes) return false;
    size_t slots = 0;
    for (const auto &channel : h.channels) {
        if (channel.bins > MAX_BINS - slots || channel.occupied > channel.bins ||
            channel.occupied > channel.count || (!channel.occupied && channel.count)) return false;
        slots += channel.bins;
        if (!channel.bins) continue;
        if (!memchr(channel.signal.label, 0, sizeof(channel.signal.label)) ||
            !memchr(channel.signal.unit, 0, sizeof(channel.signal.unit)) ||
            ReportEdf::histogram_bins(channel.signal) != channel.bins ||
            !std::isfinite(channel.sum) || !std::isfinite(channel.coverage_seconds) ||
            channel.coverage_seconds < 0 || channel.coverage_seconds > 86400)
            return false;
    }
    return bytes == sizeof(h) + packed_bytes(h) + h.events * sizeof(Event);
}

bool load_cache(const SdStorage::Session &session, const IndexedSession &entry,
                SessionData &out, SdStorage::Reader *retained = nullptr) {
    char path[96];
    cache_path(entry, "stats", path);
    SdStorage::Reader local;
    auto &reader = retained ? *retained : local;
    if (!reader.open(session, path) || reader.read(reinterpret_cast<uint8_t *>(&out.header),
        sizeof(out.header)) != sizeof(out.header) || !sane_header(out.header, entry, reader.size())) return false;
    const size_t bytes = packed_bytes(out.header);
    aircannect::Memory::free(out.histogram_data);
    out.histogram_data = nullptr;
    if (bytes) {
        out.histogram_data = aircannect::Memory::alloc_large(bytes, bytes <= INTERNAL_WORK);
        if (!out.histogram_data || reader.read(static_cast<uint8_t *>(out.histogram_data), bytes) != bytes) return false;
    }
    size_t offset = 0, base = 0;
    for (const auto &channel : out.header.channels) {
        if (channel.occupied && !ReportEdf::valid_bins(out.pairs() + offset, channel.occupied,
                base, channel.bins, channel.count)) return false;
        offset += channel.occupied;
        base += channel.bins;
    }
    return true;
}

bool read_event(Input &input, uint32_t record, Event &event) {
    ReportEdf::Annotation annotation;
    if (!ReportEdf::read_annotation(input.reader, *input.header, record, annotation))
        return note_issue(*input.job, "annotation_record", input.path);
    event.time_ms = llround((input.header->start_seconds + annotation.onset_seconds) * 1000);
    event.duration_ms = annotation.has_duration ? llround(annotation.duration_seconds * 1000) : 0;
    event.kind = annotation.kind;
    return true;
}

struct PartGuard {
    const SdStorage::Session &session;
    const char *path;
    SdStorage::Writer writer;
    bool complete = false;
    ~PartGuard() {
        writer.close();
        if (complete) return;
        cache_usage_known = false;
        (void)session.mutate(path, [&](fs::FS &fs) { return !fs.exists(path) || SdStorage::remove_file(path); });
    }
};

bool start_part(PartGuard &, const uint8_t *, size_t);
bool finish_part(PartGuard &, const char *, uint64_t);

ReportEdf::Histogram histogram(const CachedChannel &channel, uint64_t *bins) {
    ReportEdf::Histogram out;
    out.signal = channel.signal;
    out.bins = bins;
    out.bin_count = channel.bins;
    out.count = channel.count;
    out.missing = channel.missing;
    out.sum = channel.sum;
    return out;
}

bool prepare_channels(Input &input, uint8_t file, SessionData &data) {
    for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
        if (CHANNELS[c].file != file) continue;
        const int signal = ReportEdf::find_signal(*input.header, CHANNELS[c].signal);
        if (signal < 0) continue;
        auto &channel = data.header.channels[c];
        channel.signal = input.header->signals[signal];
        channel.bins = ReportEdf::histogram_bins(channel.signal);
        // Merge normalized physical scales while preserving exact digital bins.
        double scale = 1;
        if (c == 3 && !strcmp(channel.signal.unit, "L/s")) scale = 60;
        if (c == 6 && !strcmp(channel.signal.unit, "L")) scale = 1000;
        channel.signal.physical_min *= scale;
        channel.signal.physical_max *= scale;
        snprintf(channel.signal.unit, sizeof(channel.signal.unit), "%s", CHANNELS[c].unit);
        if (!channel.bins || total_bins(data.header) > MAX_BINS) return false;
    }
    return true;
}

bool scan_channels(Input &input, uint8_t file, SessionData &data, uint32_t &next) {
    int signals[CHANNEL_COUNT];
    size_t offsets[CHANNEL_COUNT], offset = 0;
    for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
        offsets[c] = offset;
        offset += data.header.channels[c].bins;
        signals[c] = -1;
        if (CHANNELS[c].file != file || !data.header.channels[c].bins) continue;
        signals[c] = ReportEdf::find_signal(*input.header, CHANNELS[c].signal);
        if (signals[c] < 0) return false;
    }
    const int coverage = file == 1 ? (signals[0] >= 0 ? 0 : signals[1] >= 0 ? 1 : signals[2] >= 0 ? 2 : -1) : -1;
    if (!input.scan_records(signals, CHANNEL_COUNT, next, input.header->records,
        [&](size_t c, uint64_t first, const ReportEdf::RecordSamples &samples) {
            auto &channel = data.header.channels[c];
            auto hist = histogram(channel, data.counters() + offsets[c]);
            const uint32_t count = samples.signal->samples_per_record;
            const auto prior = hist.count;
            for (uint32_t slot = 0; slot < count; ++slot) {
                const auto sample = samples.raw(slot);
                if (!ReportEdf::add_sample(hist, sample.raw, sample.valid)) return false;
                if (c == 3 && sample.valid && channel.signal.physical(sample.raw) > LEAK_THRESHOLD)
                    data.header.leak_high_seconds += input.header->record_seconds / count;
            }
            if (int(c) == coverage && hist.count != prior) {
                const uint32_t record = first / count;
                const double start = input.header->start_seconds + record * input.header->record_seconds;
                if (!data.header.recorded) {
                    input.first_used_record = record;
                    data.header.start_ms = llround(start * 1000);
                }
                data.header.recorded = data.header.usage_known = true;
                data.header.end_ms = llround((start + input.header->record_seconds) * 1000);
                data.header.used_seconds = (record - input.first_used_record + 1) * input.header->record_seconds;
            }
            channel.count = hist.count;
            channel.missing = hist.missing;
            channel.sum = hist.sum;
            return true;
        })) return false;
    for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
        if (signals[c] >= 0) {
            auto &channel = data.header.channels[c];
            channel.coverage_seconds = channel.count * input.header->record_seconds /
                channel.signal.samples_per_record;
        }
    }
    return true;
}

int count_index(ReportEdf::EventKind kind) {
    switch (kind) {
        case ReportEdf::EventKind::OA: return 0;
        case ReportEdf::EventKind::CA: return 1;
        case ReportEdf::EventKind::UA: return 2;
        case ReportEdf::EventKind::H: return 3;
        case ReportEdf::EventKind::RERA: return 4;
        default: return -1;
    }
}
const char *event_name(ReportEdf::EventKind kind) {
    switch (kind) {
        case ReportEdf::EventKind::OA: return "oa";
        case ReportEdf::EventKind::CA: return "ca";
        case ReportEdf::EventKind::UA: return "ua";
        case ReportEdf::EventKind::H: return "h";
        case ReportEdf::EventKind::RERA: return "rera";
        case ReportEdf::EventKind::CsrStart: return "csr_start";
        case ReportEdf::EventKind::CsrEnd: return "csr_end";
        default: return "unknown";
    }
}

bool numeric_extent(const ReportEdf::Header &header, int64_t &start, int64_t &end) {
    start = header.start_seconds * 1000;
    const double duration = header.records * header.record_seconds;
    if (duration < 0 || duration > 86400 || start < 0) return false;
    end = start + llround(duration * 1000);
    return true;
}

struct CsrPairing {
    Event start;
    bool active = false, unmatched = false;

    template <typename Sink>
    void consume(const Event &event, Sink emit) {
        if (event.kind == ReportEdf::EventKind::CsrStart) {
            if (active) { emit(start, false); unmatched = true; }
            start = event;
            active = true;
        } else if (event.kind == ReportEdf::EventKind::CsrEnd) {
            if (active && event.time_ms > start.time_ms) {
                Event interval = event;
                interval.duration_ms = event.time_ms - start.time_ms;
                emit(interval, true);
            } else {
                if (active) emit(start, false);
                emit(event, false);
                unmatched = true;
            }
            active = false;
        } else emit(event, false);
    }
};

struct CacheStore : ReportWork {
    uint64_t written = 0;
    size_t bins = 0, used = 0;
    uint32_t events = 0, record = 0;
    uint8_t kind = 3;
    Event block[32];
};

struct SessionBuild : SessionData {
    Input input;
    std::unique_ptr<ReportArtifact::Producer> producer;
    std::unique_ptr<CacheStore> cache_store;
    CsrPairing csr;
    RetainedIssue accepted_issue;

    char prefix[32] = {};
    uint32_t rebuild = 0, next_record = 0, event_count = 0;
    uint8_t header_kind = 0, numeric_kind = 0, event_kind = 3, readable_numeric = 0;
    bool allocated = false, finished = false, cache_stored = false, artifacts;

    SessionBuild(const SdStorage::Session &session, const Job &job,
                 const IndexedSession &entry, bool artifacts)
        : input(session, job), rebuild(rebuild_generation), artifacts(artifacts) {
        snprintf(prefix, sizeof(prefix), "%s", entry.entry.file_prefix);
        header.key = entry.key;
        header.day = entry.day;
        header.partial = entry.key.present != 31;
    }
    bool matches_source(const IndexedSession &entry) const {
        return header.key == entry.key && header.day == entry.day &&
            !strcmp(prefix, entry.entry.file_prefix) && rebuild == rebuild_generation;
    }
    bool matches(const IndexedSession &entry, bool charts) const {
        return matches_source(entry) && artifacts == charts;
    }
    void pause() {
        if (producer) producer->pause();
        input.file.close();
        input.artifact = nullptr;
    }
};

bool store_cache(const SdStorage::Session &session, const Job &job, const IndexedSession &entry,
                 SessionBuild &data) {
    if (data.header.events > MAX_DISK_EVENTS) return false;
    char path[96], part[96];
    cache_path(entry, "stats", path);
    cache_path(entry, "stats.part", part);
    data.header.bytes = sizeof(data.header) + packed_bytes(data.header) +
        data.header.events * sizeof(Event);
    if (!data.cache_store) {
        // Statistics have one private prefix, independent of chart production.
        // Only the worker transfers its cursor, with all handles already closed.
        xSemaphoreTake(mutex, portMAX_DELAY);
        for (auto &other : jobs) {
            if (&other == &job || other.state != JobState::Queued || !other.build ||
                !other.build->finished || other.build->cache_stored || !other.build->matches_source(entry)) continue;
            if (other.build->cache_store) {
                data.cache_store = std::move(other.build->cache_store);
                break;
            }
        }
        unlock_jobs();
        if (!data.cache_store) {
            // Another selector may have completed the transferred prefix.
            // Use the existing cache validator; keep our accepted RAM counters.
            std::unique_ptr<SessionData> published(new (std::nothrow) SessionData);
            if (!published) return false;
            if (load_cache(session, entry, *published)) return true;
            data.cache_store.reset(new (std::nothrow) CacheStore);
        }
    }
    if (!data.cache_store) return false;
    auto &work = *data.cache_store;
    PartGuard part_guard{session, part};
    part_guard.complete = work.written != 0;
    if (!work.written) {
        if (!artifact_headroom(session, entry.day, job) ||
            !start_part(part_guard, reinterpret_cast<const uint8_t *>(&data.header), sizeof(data.header))) return false;
        work.written = sizeof(data.header);
    } else if (!part_guard.writer.open(session, part, work.written, true)) return false;
    // Keep the committed private prefix across turns; stale/revoked writes may
    // leave a tail, which append admission truncates to this RAM cursor.
    part_guard.complete = true;
    const size_t bin_bytes = packed_bytes(data.header);
    while (work.bins < bin_bytes) {
        if (aborted(&job, session)) return false;
        const size_t take = std::min(bin_bytes - work.bins, SdStorage::WRITE_CHUNK_BYTES);
        if (!part_guard.writer.write(reinterpret_cast<const uint8_t *>(data.pairs()) + work.bins, take)) return false;
        work.bins += take;
        work.written += take;
    }
    if (data.header.events <= MAX_EVENTS) {
        while (work.events < data.header.events) {
            if (aborted(&job, session)) return false;
            const size_t count = std::min<size_t>(32, data.header.events - work.events);
            const size_t bytes = count * sizeof(Event);
            if (!part_guard.writer.write(reinterpret_cast<const uint8_t *>(data.events + work.events), bytes)) return false;
            work.events += count;
            work.written += bytes;
        }
    } else {
        // The bounded RAM prefix cannot hold all annotations. Retain the replay
        // cursor and one output block, never restart it on a short SD grant.
        auto &input = data.input;
        input.session = session;
        for (; work.kind < 5; ++work.kind, work.record = 0) {
            if (!(entry.key.present & (1u << work.kind))) continue;
            if (!input.open(session, entry, work.kind)) return false;
            while (work.record < input.header->records || work.used == 32) {
                if (aborted(&job, session)) return false;
                if (work.used == 32) {
                    if (!part_guard.writer.write(reinterpret_cast<uint8_t *>(work.block), sizeof(work.block))) return false;
                    work.written += sizeof(work.block);
                    work.used = 0;
                }
                if (work.record == input.header->records) break;
                Event event;
                if (!read_event(input, work.record, event)) return false;
                ++work.record;
                if (event.kind == ReportEdf::EventKind::Unknown) continue;
                work.block[work.used++] = event;
                ++work.events;
            }
            input.file.close();
        }
        if (work.events != data.header.events) return false;
        if (work.used) {
            const size_t bytes = work.used * sizeof(Event);
            if (!part_guard.writer.write(reinterpret_cast<uint8_t *>(work.block), bytes)) return false;
            work.written += bytes;
            work.used = 0;
        }
    }
    if (work.written != data.header.bytes || !finish_part(part_guard, path, data.header.bytes)) return false;
    invalidate_day(entry.day);
    __atomic_add_fetch(&cache_generation, 1, __ATOMIC_RELEASE);
    return true;
}

bool build_session(const SdStorage::Session &session, const Job &job,
                   const IndexedSession &entry, SessionBuild &work) {
    SourceIssueScope issues(job, work.accepted_issue);
    if (work.finished) return true;
    auto &out = static_cast<SessionData &>(work);
    auto &input = work.input;
    input.session = session;
    const bool artifacts = work.artifacts;
    // Gather descriptors before allocating the bounded exact histograms.
    for (; work.header_kind < 3; ++work.header_kind) {
        const uint8_t kind = work.header_kind;
        if (!(entry.key.present & (1u << kind))) continue;
        if (!input.open(session, entry, kind)) {
            if (aborted(&job, session)) return false;
            out.header.partial = true;
            work.accepted_issue.capture(job);
            input.file.close();
            continue;
        }
        if (kind && !prepare_channels(input, kind, out)) return false;
        work.readable_numeric |= 1u << kind;
        bool chart_present = !kind && ReportEdf::find_signal(*input.header, "Flow.40ms") >= 0;
        for (size_t c = 0; c < CHANNEL_COUNT; ++c)
            chart_present |= CHANNELS[c].file == kind && out.header.channels[c].bins;
        int64_t start = 0, end = 0;
        if (chart_present && numeric_extent(*input.header, start, end) && end > start) {
            if (!out.header.chart_end_ms) out.header.chart_start_ms = start;
            else out.header.chart_start_ms = std::min(out.header.chart_start_ms, start);
            out.header.chart_end_ms = std::max(out.header.chart_end_ms, end);
        }
        if (kind == 1) out.header.usage_known = !input.header->records;
        input.file.close();
    }
    // Cap event retention, but count every supported event independently.
    for (; work.header_kind < 5; ++work.header_kind) {
        const uint8_t kind = work.header_kind;
        if (!(entry.key.present & (1u << kind))) continue;
        if (!input.open(session, entry, kind)) {
            if (aborted(&job, session)) return false;
            out.header.partial = true;
            work.accepted_issue.capture(job);
            input.file.close();
            continue;
        }
        if (kind == 3) out.header.events_known = true;
        out.header.events += std::min<uint32_t>(input.header->records, MAX_EVENTS - out.header.events);
        input.file.close();
    }
    if (!work.allocated) {
        if (!allocate_data(out)) return false;
        work.allocated = true;
    }
    for (; work.numeric_kind < 3; ++work.numeric_kind, work.next_record = 0) {
        const uint8_t kind = work.numeric_kind;
        if (!(work.readable_numeric & (1u << kind))) continue;
        if (!kind && !artifacts) continue;
        if (!input.open(session, entry, kind)) return false;
        ArtifactBuild artifact(input, entry, kind, artifacts, work.producer);
        if (artifact.failed) return false;
        if (kind) {
            if (!scan_channels(input, kind, out, work.next_record)) return false;
        } else if (artifact.needed()) {
            const int flow = ReportEdf::find_signal(*input.header, "Flow.40ms");
            if (!input.scan_records(&flow, 1, work.next_record, input.header->records,
                [](size_t, uint64_t, const ReportEdf::RecordSamples &) { return true; })) return false;
        }
        input.file.close();
        if (!artifact.finish()) return false;
    }
    const uint32_t event_capacity = out.header.events;
    auto &events = work.event_count;
    auto &csr = work.csr;
    for (; work.event_kind < 5; ++work.event_kind, work.next_record = 0) {
        const uint8_t kind = work.event_kind;
        if (!(entry.key.present & (1u << kind))) continue;
        if (!input.open(session, entry, kind)) {
            if (aborted(&job, session)) return false;
            if (kind == 3) out.header.events_known = false;
            out.header.partial = true;
            work.accepted_issue.capture(job);
            input.file.close();
            continue;
        }
        if (kind == 4) out.header.csr_known = true;
        for (; work.next_record < input.header->records; ++work.next_record) {
            if (aborted(&job, session)) return false;
            Event event;
            if (!read_event(input, work.next_record, event)) {
                if (aborted(&job, session)) return false;
                if (kind == 3) out.header.events_known = false;
                if (kind == 4) out.header.csr_known = false;
                out.header.partial = true;
                work.accepted_issue.capture(job);
                break;
            }
            if (event.kind == ReportEdf::EventKind::Unknown) continue;
            if (kind == 4) csr.consume(event, [&](const Event &interval, bool paired) {
                if (!paired || !out.header.recorded) return;
                const int64_t begin = std::max(out.header.start_ms, interval.time_ms - interval.duration_ms);
                const int64_t end = std::min(out.header.end_ms, interval.time_ms);
                if (end > begin) out.header.csr_seconds += (end - begin) / 1000.0;
            });
            const int64_t begin = event.time_ms - event.duration_ms;
            if (!events) {
                out.header.event_from_ms = begin;
                out.header.event_to_ms = event.time_ms;
            } else {
                out.header.event_from_ms = std::min(out.header.event_from_ms, begin);
                out.header.event_to_ms = std::max(out.header.event_to_ms, event.time_ms);
            }
            const int count = count_index(event.kind);
            if (kind == 3 && count >= 0 && out.header.recorded &&
                event.time_ms >= out.header.start_ms && event.time_ms < out.header.end_ms)
                ++out.header.counts[count];
            if (events < event_capacity) out.events[events] = event;
            else out.header.events_truncated = true;
            ++events;
        }
        input.file.close();
    }
    out.header.events = events;
    out.header.csr_known &= !csr.active && !csr.unmatched && out.header.usage_known;
    if (events) std::sort(out.events, out.events + std::min<uint32_t>(events, event_capacity), [](const Event &a, const Event &b) {
        return a.time_ms < b.time_ms;
    });
    out.chart_partial = out.header.partial;
    if (!pack_session(work)) return note_issue(job, "histogram_count");
    work.finished = true;
    return true;
}

bool session_data(const SdStorage::Session &session, const Job &job,
                  const IndexedSession &entry, SessionData &out, bool artifacts = false,
                  SdStorage::Reader *stats = nullptr) {
    if (!artifacts && !(job.build && job.build->matches(entry, artifacts)) && load_cache(session, entry, out, stats)) {
        if (out.header.partial) note_issue(job, "partial_source", entry.entry.file_prefix);
        job.accepted_issue.capture(job);
        return true;
    }
    if (stats) stats->close();
    if (session.report_before()) return note_issue(job, "stats_unavailable");
    if (job.build && !job.build->matches(entry, artifacts)) job.build.reset();
    if (!job.build) {
        // One source's private spool has one owner even when a foreground
        // request overtakes a queued backfill with a different selector.
        xSemaphoreTake(mutex, portMAX_DELAY);
        for (auto &other : jobs) {
            if (&other != &job && other.state == JobState::Queued && other.build &&
                other.build->matches(entry, artifacts)) {
                job.build = std::move(other.build);
                job.build->input.job = &job;
                break;
            }
        }
        unlock_jobs();
    }
    if (!job.build) job.build.reset(new (std::nothrow) SessionBuild(session, job, entry, artifacts));
    if (!job.build) return note_issue(job, "session_alloc");
    if (!build_session(session, job, entry, *job.build)) {
        job.build->pause();
        return note_issue(job, "session_build", entry.entry.file_prefix);
    }
    auto &built = *job.build;
    if (built.header.partial) note_issue(job, "partial_source", entry.entry.file_prefix);
    // The cache is derived and replaceable; failed persistence does not discard
    // useful parsed data or modify any source EDF/sidecar.
    if (!built.header.partial && !built.cache_stored) {
        built.cache_stored = store_cache(session, job, entry, built);
        if (!built.cache_stored && !aborted(&job, session))
            note_issue(job, "cache_write", entry.entry.file_prefix);
    }
    if (aborted(&job, session)) { built.pause(); return false; }
    job.accepted_issue.capture(job);
    out.header = built.header;
    out.chart_partial = built.chart_partial;
    std::swap(out.histogram_data, built.histogram_data);
    std::swap(out.events, built.events);
    job.build.reset();
    return true;
}

uint16_t first_day(const Request &request, uint16_t last) {
    const uint16_t days = request.view == View::Day ? 1 : request.period;
    return last >= days ? last - days + 1 : 0;
}
struct SessionRange {
    uint16_t *first, *last;
    uint16_t *begin() const { return first; }
    uint16_t *end() const { return last; }
    size_t size() const { return first ? size_t(last - first) : 0; }
};

SessionRange sessions_between(uint16_t first, uint16_t last) {
    auto *begin = day_order;
    auto *end = day_order;
    if (ordered_sessions) {
        begin = std::lower_bound(day_order, day_order + ordered_sessions, first,
            [](uint16_t ordinal, uint16_t day) { return index[ordinal].day < day; });
        end = std::upper_bound(begin, day_order + ordered_sessions, last,
            [](uint16_t day, uint16_t ordinal) { return day < index[ordinal].day; });
    }
    return {begin, end};
}

bool HistoricalStr::load_summary(uint16_t day) {
    for (auto i : sessions_between(day, day))
        if (index[i].entry.flags & EdfCatalog::ENTRY_STR_READY) return load(day);
    // A catalog entry omitted from the detail list can still own the STR row.
    if (ordered_sessions < index_count)
        for (size_t i = 0; i < index_count; ++i)
            if (index[i].day == day && (index[i].entry.flags & EdfCatalog::ENTRY_STR_READY)) return load(day);
    return true;
}

size_t visible_sessions(uint16_t before) {
    return before ? sessions_between(0, before - 1).size() : ordered_sessions;
}

uint16_t last_day(const Request &request, uint16_t before = 0) {
    if (request.day) return request.day;
    const auto count = visible_sessions(before);
    return count ? index[day_order[count - 1]].day : 0;
}

const IndexedSession *unreadable_session(uint16_t day) {
    if (unreadable_sources.count)
        for (auto i : sessions_between(day, day))
            if (index[i].unreadable_file) return &index[i];
    return nullptr;
}

bool remember_unreadable_source(IndexedSession &entry, const Job &job) {
    if (!job.issue || strcmp(job.issue, "source_read")) return false;
    for (uint8_t kind = 0; kind < EdfCatalog::SESSION_FILE_COUNT; ++kind) {
        char path[96];
        source_path(entry, kind, "edf", path);
        if (strcmp(path, job.issue_path)) continue;
        if (entry.unreadable_file) return true;
        entry.unreadable_file = kind + 1;
        recheck_date(entry.day);
        ++unreadable_sources.count;
        unreadable_sources.data = job.data_revision;
        unreadable_sources.sources = source_revision;
        unreadable_sources.mount = SdStorage::mount_revision();
        unreadable_sources.card = SdStorage::card_epoch();
        if (auto *cached = publication_entry(entry.day, 0, false)) {
            if (cached->counted_missing && build_inventory.missing) --build_inventory.missing;
            cached->counted_missing = false;
        }
        invalidate_day(entry.day);
        __atomic_add_fetch(&cache_generation, 1, __ATOMIC_RELEASE);
        __atomic_add_fetch(&eviction_generation, 1, __ATOMIC_RELEASE);
        return true;
    }
    return false;
}

bool selected(const IndexedSession &entry, uint16_t first, uint16_t last) {
    return entry.day >= first && entry.day <= last &&
        (entry.entry.flags & EdfCatalog::ENTRY_LIVE_COMPLETE);
}

void start_json(Payload &body, uint32_t publication, uint32_t dataset) {
    body.print("{\"source\":\"edf\",\"revision\":%u,\"data_revision\":%u,",
               publication, dataset);
}

bool summary_json(const SdStorage::Session &session, Job &job);
bool start_summary(Job &job, Payload &body, uint16_t first, uint16_t last);
bool add_summary_session(Job &job, Payload &body, unsigned id, const SessionData *data);
bool history_json(const SdStorage::Session &session, Job &job);
bool window_events(const SdStorage::Session &session, const Job &job,
                   const IndexedSession &entry, const CacheHeader &header,
                   int64_t from, int64_t to, Payload &out, bool &comma, bool &truncated,
                   uint32_t &next, CsrPairing &csr, SdStorage::Reader &reader, const Event *events);

bool dataset(const SdStorage::Session &session, bool explicit_rebuild) {
    const uint64_t epoch = SdStorage::card_epoch();
    if (!epoch) return false;
    static uint64_t loaded_epoch = 0;
    if (*dataset_id && loaded_epoch == epoch && (!explicit_rebuild || rebuild_generation)) return true;
    if (session.report_before()) return false;
    uint8_t key[32] = {};
    SdStorage::put_le32(key, static_cast<uint32_t>(epoch));
    SdStorage::put_le32(key + 4, static_cast<uint32_t>(epoch >> 32));
    constexpr const char *prefix = Paths::dataset;
    ReportArtifact::Document document;
    Payload bytes;
    const auto found = ReportArtifact::document_lookup(session, prefix, nullptr, document);
    if (found == ReportArtifact::Lookup::Ready) {
        if (!ReportArtifact::document_read(session, prefix, document, bytes, nullptr) || bytes.length() != 32) return false;
    } else if (found != ReportArtifact::Lookup::Missing) return false;
    const uint8_t unbound[32] = {};
    if (found == ReportArtifact::Lookup::Missing || !memcmp(document.key, unbound, sizeof(unbound))) {
        uint8_t id[32];
        esp_fill_random(id, sizeof(id));
        if (!ReportArtifact::document_publish(session, prefix, key, id, sizeof(id), document) ||
            !ReportArtifact::document_read(session, prefix, document, bytes, key) || bytes.length() != sizeof(id)) return false;
    }
    ReportArtifact::Document rebuild;
    const auto generation = ReportArtifact::document_lookup(session, Paths::rebuild, nullptr, rebuild);
    rebuild_generation = 0;
    if (generation == ReportArtifact::Lookup::Ready) {
        Payload value;
        if (!ReportArtifact::document_read(session, Paths::rebuild, rebuild, value, nullptr) || value.length() != 4) return false;
        rebuild_generation = SdStorage::get_le32(reinterpret_cast<const uint8_t *>(value.c_str()));
    } else if (generation != ReportArtifact::Lookup::Missing) return false;
    // A remount reloads source fingerprints; it does not invalidate every
    // publication. Only explicit REINDEX starts a new artifact namespace.
    // Its persisted epoch binding makes repeated work turns idempotent.
    const auto &bound = generation == ReportArtifact::Lookup::Ready ? rebuild : document;
    if (explicit_rebuild) {
        clear_cleanup_proofs();
        cleanup_snapshot.disabled = true;
        cleanup_snapshot.phase = CleanupSnapshot::Loaded;
    }
    if (explicit_rebuild && (memcmp(bound.key, key, sizeof(key)) || !rebuild_generation)) {
        if (rebuild_generation == UINT32_MAX) return false;
        uint8_t value[4];
        SdStorage::put_le32(value, rebuild_generation + 1);
        if (!ReportArtifact::document_publish(session, Paths::rebuild, key,
                value, sizeof(value), rebuild)) return false;
        ++rebuild_generation;
    }
    loaded_epoch = epoch;
    return aircannect::hex_encode(reinterpret_cast<const uint8_t *>(bytes.c_str()), 32,
        dataset_id, sizeof(dataset_id), aircannect::HexCase::Lower);
}

void format_day(uint16_t day, char (&directory)[9]) {
    const time_t civil = int64_t(day) * 86400;
    tm date = {};
    gmtime_r(&civil, &date);
    strftime(directory, sizeof(directory), "%Y%m%d", &date);
}

void log_result(const Job &job, uint16_t before = 0) {
    const bool expected = job.code == 409 || job.code == 410;
    const char *reason = expected ? job.error : job.issue ? job.issue : job.error;
    const auto &request = job.request;
    const unsigned period = request.view == View::Period ? request.period : 0;
    if (!reason && job.code == 200) {
        if (Log::get_cat_level(CAT_REPORT) < LOG_DEBUG) return;
        char date[9] = "-";
        const auto day = request.action == Action::Days || request.action == Action::Reindex
            ? request.day : last_day(request, before);
        if (day) format_day(day, date);
        Log::logf(CAT_REPORT, LOG_DEBUG, "EDF job=%lu %s day=%s period=%u code=200 complete elapsed_ms=%lu\n",
            (unsigned long)job.id, action_name(request.action), date, period,
            (unsigned long)(job.completed_ms - job.admitted_ms));
        return;
    }
    Log::logf(CAT_REPORT, expected ? LOG_DEBUG : job.code >= 500 ? LOG_ERROR :
        job.issue ? LOG_WARN : LOG_DEBUG,
        "EDF job=%lu %s day=%u period=%u code=%d %s path=%s\n",
        (unsigned long)job.id, action_name(request.action), unsigned(request.day),
        period, job.code, reason ? reason : "complete",
        expected || !job.issue_path[0] ? "-" : job.issue_path);
}

constexpr size_t HISTORY_DAYS = 14;
static_assert(HISTORY_DAYS <= EdfCatalog::Sources::MAX_FOCUS_DAYS);
uint16_t history_first(uint16_t last) {
    return last >= HISTORY_DAYS ? last - HISTORY_DAYS + 1 : 0;
}

// Only explicit night reads have a known dependency range on the old index.
bool outside_append(const Job &job, const EdfDaySet &affected, uint16_t before = 0) {
    const auto &request = job.request;
    if (job.background || affected.full) return false;
    // At a noon rollover the retained index covers the entire closed calendar
    // only if all changed dates lie on the recording side of the cutoff.
    if (before) return std::all_of(affected.dates, affected.dates + affected.count,
        [before](uint16_t day) { return day >= before; });
    if (!request.day) return false;
    const bool history = request.action == Action::History;
    if (!history && !(request.action == Action::Days && request.publications == Request::Night)) return false;
    const auto first = history ? history_first(request.day) : request.day;
    for (size_t i = 0; i < affected.count; ++i)
        if (affected.dates[i] >= first && affected.dates[i] <= request.day) return false;
    return true;
}

// The persisted session list supplies dates immediately. Only the recorder's
// completed directory visit can authorize use of the corresponding keys.
bool refresh_calendar(const SdStorage::Session &session, const Job &job) {
    index_failure = IndexFailure::WaitingCatalog;
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) return false;
    const auto files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    const auto mount = SdStorage::mount_revision(), sources = EdfCatalog::Sources::revision();
    const auto invalidation = __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE);
    if (!calendar_only || mount != calendar_mount || sources != calendar_sources ||
        files != file_revision || invalidation != indexed_invalidation || catalog_generation != catalog.generation) {
        calendar_only = index_ready = false;
        index_scan = {};
        if (!resize_index(catalog.entries)) { index_failure = IndexFailure::Error; return false; }
        if (!EdfCatalog::visit_loaded(catalog.generation, [](uint32_t i, const EdfCatalog::Entry &entry) {
            if (i >= index_count) return false;
            index[i] = {};
            index[i].entry = entry;
            if (i && !strcmp(entry.therapy_day, index[i - 1].entry.therapy_day)) {
                index[i].day = index[i - 1].day;
                return true;
            }
            return catalog_day(entry.therapy_day, index[i].day);
        })) return false;
        invalidate_day(); invalidate_str(); dataset_id[0] = 0;
        order_index();
        catalog_generation = catalog.generation;
        calendar_mount = mount; calendar_sources = sources;
        indexed_invalidation = invalidation; file_revision = files;
        calendar_only = true;
    }
    if (!dataset(session)) {
        index_failure = IndexFailure::Error;
        index_error = "dataset_identity";
        index_error_entry = SIZE_MAX;
        return false;
    }
    if (job.request.action == Action::Days) return true;
    const uint16_t last = job.request.day;
    const uint16_t first = job.request.action == Action::History ? history_first(last) : last;
    uint32_t dates[EdfCatalog::Sources::MAX_FOCUS_DAYS];
    const size_t count = last - first + 1;
    for (size_t i = 0; i < count; ++i) {
        char date[9];
        format_day(first + i, date);
        dates[i] = uint32_t(strtoul(date, nullptr, 10));
    }
    if (!EdfCatalog::Sources::focus(dates, count)) return false;
    SdStorage::Reader reader;
    bool membership_changed = false;
    for (auto i : sessions_between(first, last)) {
        auto &entry = index[i];
        const auto scope = dates[entry.day - first];
        const bool was_absent = entry.absent;
        if (!entry.read_sources(session, i, reader, scope)) {
            if (EdfCatalog::Sources::ready(scope)) {
                index_failure = IndexFailure::Error;
                index_error = "source_fingerprint";
                index_error_entry = i;
            }
            return false;
        }
        membership_changed |= was_absent != entry.absent;
    }
    if (membership_changed) order_index();
    return true;
}

void publication_prefix(uint16_t day, char (&path)[96], uint16_t period = 0) {
    char directory[9];
    format_day(day, directory);
    Paths::day_directory(path, sizeof(path), directory);
    const size_t at = strlen(path);
    if (period) snprintf(path + at, sizeof(path) - at, "/period-%u", unsigned(period));
    else snprintf(path + at, sizeof(path) - at, "/day");
}

void period_prefix(const Request &request, char (&path)[96]) {
    publication_prefix(last_day(request), path, request.period);
}

bool publication_key(const Request &request, uint8_t (&key)[32], uint16_t before = 0,
                     CachedPublication *entry = nullptr) {
    const uint16_t last = last_day(request, before);
    // A focused audit can see new sessions before refresh_index has
    // invalidated the previous night's and period's key comparisons.
    if (!entry && !calendar_only && (request.view == View::Period || request.period == 1))
        entry = publication_entry(last, request.view == View::Period ? request.period : 0, false);
    if (entry && entry->state == ReportArtifact::Lookup::Ready && entry->match == KeyMatch::Current) {
        memcpy(key, entry->key, sizeof(key));
        return true;
    }
    Payload identity;
    const uint16_t first = first_day(request, last);
    identity.print("publication-%u:%s:%u:%u:%u:%lu", request.view == View::Day ? 7u : 4u, dataset_id, first, last, request.period,
                   static_cast<unsigned long>(rebuild_generation));
    auto [begin, end] = sessions_between(first, last);
    // Only the report worker reads this vector. Hash the selected range in
    // original catalog order even when an older session was imported later.
    const bool reorder = begin != end && !std::is_sorted(begin, end);
    if (reorder) std::sort(begin, end);
    for (auto *it = begin; it != end; ++it) {
        const size_t i = *it;
        const auto &entry = index[i];
        if (((it - begin) & 15u) == 15u) yield_report_cpu();
        // A partial period cannot confirm a complete one after a repair/remount.
        // Earlier manifests marked complete EDF sets partial when a sidecar was absent.
        if (entry.key.present == 31 && entry.key.checksums != 31) identity.print("/edf-complete");
        if (entry.unreadable_file) identity.print("/unreadable:%u", unsigned(entry.unreadable_file));
        // Only a night reads historical STR settings and fallback statistics.
        const bool night = request.view == View::Day;
        identity.print("/%u:%s:%s:%u:%u:%u:%u", unsigned(i), entry.entry.therapy_day,
            entry.entry.file_prefix, night ? entry.entry.flags : entry.entry.flags & EdfCatalog::ENTRY_LIVE_COMPLETE,
            night ? entry.entry.str_digest : 0u,
            entry.key.present, entry.key.checksums);
        for (size_t k = 0; k < 5; ++k) {
            identity.print(":%llu:%lu:", static_cast<unsigned long long>(entry.key.sizes[k]),
                           static_cast<unsigned long>(entry.key.modified[k]));
            identity.append(reinterpret_cast<const char *>(entry.key.sidecars[k]), 8);
        }
    }
    if (reorder) std::sort(begin, end, session_day_before);
    if (!identity.good() || !ReportArtifact::fingerprint(
        reinterpret_cast<const uint8_t *>(identity.c_str()), identity.length(), key)) return false;
    if (entry && entry->state == ReportArtifact::Lookup::Ready)
        entry->match = memcmp(key, entry->key, sizeof(key)) ? KeyMatch::Stale : KeyMatch::Current;
    return true;
}

// A one-day period identifies the recordings and their session ordinals
// without the STR settings and fallback statistics in the night summary.
bool sample_key(uint16_t day, uint8_t (&key)[32]) {
    Request request;
    request.view = View::Period;
    request.day = day;
    request.period = 1;
    return publication_key(request, key);
}

bool append_sample_key(Job &job, uint16_t day) {
    uint8_t key[32];
    if (!sample_key(day, key)) return note_issue(job, "publication_key");
    char hex[65];
    aircannect::hex_encode(key, sizeof(key), hex, sizeof(hex), aircannect::HexCase::Lower);
    return job.body.print(",\"window_key\":\"%s\"", hex);
}

// This optional file only defers collection. Failure discards its hints; it
// never makes a report valid or gives GC permission to remove anything.
bool load_cleanup_snapshot(const SdStorage::Session &session) {
    auto &saved = cleanup_snapshot;
    const uint32_t mount = SdStorage::mount_revision();
    if (saved.mount != mount) {
        uint8_t card[16] = {};
        const bool known = session.run([&](fs::FS &) { return SdStorage::card_identity(card); });
        if (saved.mount != UINT32_MAX && (!known || memcmp(saved.card, card, sizeof(card)))) {
            clear_cleanup_proofs();
            saved = {};
        }
        memcpy(saved.card, card, sizeof(card));
        saved.mount = mount;
        if (!known) saved.disabled = true;
    }
    if (saved.phase >= CleanupSnapshot::Loaded) return true;
    const auto discard = [&]() {
        clear_cleanup_proofs();
        saved.generation = 0;
        saved.phase = CleanupSnapshot::Loaded;
        return true;
    };
    if (saved.disabled) return discard();
    if (!*dataset_id) return discard();
    SdStorage::Reader reader;
    if (!reader.open(session, CLEANUP_SNAPSHOT)) return discard();
    if (saved.phase == CleanupSnapshot::Unloaded) {
        if (reader.read(saved.header, sizeof(saved.header)) != sizeof(saved.header)) return discard();
        const auto *h = saved.header;
        const uint32_t count = SdStorage::get_le32(h + 28);
        if (memcmp(h, "ABGCH001", 8) || SdStorage::get_le32(h + 8) != CLEANUP_POLICY ||
            SdStorage::get_le32(h + 12) != STATS_CACHE_VERSION ||
            SdStorage::get_le32(h + 16) != (uint32_t(ReportArtifact::VERSION) << 16 | ReportArtifact::PRODUCER_VERSION) ||
            SdStorage::get_le32(h + 20) != rebuild_generation || count > MAX_CLEANUP_DAYS ||
            memcmp(h + 32, saved.card, 16) || memcmp(h + 48, dataset_id, 64)) return discard();
        saved.bytes = count * sizeof(CleanupProof);
        saved.generation = SdStorage::get_le32(h + 24);
        saved.offset = 0;
        saved.crc = crc32_ieee_update(crc32_ieee_initial(), h, 112);
        clear_cleanup_proofs();
        saved.phase = CleanupSnapshot::Loading;
    }
    if (reader.size() != sizeof(saved.header) + saved.bytes ||
        !reader.seek(sizeof(saved.header) + saved.offset)) return discard();
    uint8_t block[504]; // Complete 18-byte entries, no second history-sized buffer.
    const uint32_t began = millis();
    const size_t first = saved.offset;
    while (saved.offset < saved.bytes) {
        if (!session.valid() || !AirSenseState::local_background_allowed()) return false;
        if (saved.offset != first && (session.yield_requested() || uint32_t(millis() - began) >= 50)) return false;
        const size_t take = std::min(sizeof(block), saved.bytes - saved.offset);
        if (reader.read(block, take) != take ||
            !cleanup_proofs.append(reinterpret_cast<const char *>(block), take)) return discard();
        saved.crc = crc32_ieee_update(saved.crc, block, take);
        saved.offset += take;
    }
    if (crc32_ieee_finish(saved.crc) != SdStorage::get_le32(saved.header + 112)) return discard();
    for (size_t i = 0; i < saved.bytes / sizeof(CleanupProof); ++i) {
        const auto *p = reinterpret_cast<const uint8_t *>(cleanup_proofs.c_str()) + i * sizeof(CleanupProof);
        const uint16_t day = SdStorage::get_le16(p);
        if (day == UINT16_MAX) return discard();
        if (day) cleanup_ready[i / 8] |= 1u << (i % 8);
    }
    saved.phase = CleanupSnapshot::Loaded;
    return true;
}

// Serialize only Ready entries; Invalid stays a RAM-only, revision-bound hint.
void cleanup_snapshot_block(size_t at, uint8_t *out, size_t count) {
    memcpy(out, cleanup_proofs.c_str() + at, count);
    for (size_t i = 0; i < count; i += sizeof(CleanupProof)) {
        const size_t slot = (at + i) / sizeof(CleanupProof);
        if (!(cleanup_ready[slot / 8] & (1u << (slot % 8)))) memset(out + i, 0, sizeof(CleanupProof));
    }
}

bool save_cleanup_snapshot(const SdStorage::Session &session) {
    auto &saved = cleanup_snapshot;
    if (saved.phase == CleanupSnapshot::Finished) return true;
    const auto failed = [&]() {
        if (saved.phase == CleanupSnapshot::Comparing) {
            saved.offset = 0;
            saved.phase = CleanupSnapshot::Writing;
            return false;
        }
        saved.phase = CleanupSnapshot::Finished;
        return true;
    };
    uint8_t card[16] = {};
    if (!session.run([&](fs::FS &) { return SdStorage::card_identity(card); }) ||
        memcmp(card, saved.card, sizeof(card)) || saved.generation == UINT32_MAX) return failed();
    uint8_t block[504];
    if (saved.phase == CleanupSnapshot::Loaded) {
        memset(saved.header, 0, sizeof(saved.header));
        auto *h = saved.header;
        memcpy(h, "ABGCH001", 8);
        SdStorage::put_le32(h + 8, CLEANUP_POLICY);
        SdStorage::put_le32(h + 12, STATS_CACHE_VERSION);
        SdStorage::put_le32(h + 16, uint32_t(ReportArtifact::VERSION) << 16 | ReportArtifact::PRODUCER_VERSION);
        SdStorage::put_le32(h + 20, rebuild_generation);
        SdStorage::put_le32(h + 24, ++saved.generation);
        SdStorage::put_le32(h + 28, cleanup_proofs.length() / sizeof(CleanupProof));
        memcpy(h + 32, card, sizeof(card));
        memcpy(h + 48, dataset_id, 64);
        saved.bytes = cleanup_proofs.length();
        uint32_t crc = crc32_ieee_update(crc32_ieee_initial(), h, 112);
        for (size_t at = 0; at < saved.bytes; at += sizeof(block)) {
            const size_t take = std::min(sizeof(block), saved.bytes - at);
            cleanup_snapshot_block(at, block, take);
            crc = crc32_ieee_update(crc, block, take);
        }
        SdStorage::put_le32(h + 112, crc32_ieee_finish(crc));
        saved.offset = 0;
        saved.crc = crc32_ieee_initial();
        saved.phase = CleanupSnapshot::Comparing;
    }
    const uint32_t began = millis();
    if (saved.phase == CleanupSnapshot::Writing) {
        if (!saved.offset) {
            SdStorage::Writer header;
            if (!header.open(session, CLEANUP_PART) || !header.write(saved.header, sizeof(saved.header)) ||
                !header.finish(sizeof(saved.header))) return failed();
        }
        SdStorage::Writer writer;
        if (!writer.open(session, CLEANUP_PART, sizeof(saved.header) + saved.offset, true)) return failed();
        const size_t first = saved.offset;
        while (saved.offset < saved.bytes) {
            if (!session.valid() || !AirSenseState::local_background_allowed() ||
                (saved.offset != first && (session.yield_requested() || uint32_t(millis() - began) >= 50))) {
                if (!writer.finish(sizeof(saved.header) + saved.offset)) return failed();
                return false;
            }
            const size_t take = std::min(sizeof(block), saved.bytes - saved.offset);
            cleanup_snapshot_block(saved.offset, block, take);
            if (!writer.write(block, take)) return failed();
            saved.offset += take;
        }
        if (!writer.finish(sizeof(saved.header) + saved.offset)) return failed();
        saved.offset = 0;
        saved.crc = crc32_ieee_initial();
        saved.phase = CleanupSnapshot::Verifying;
    }
    const bool comparing = saved.phase == CleanupSnapshot::Comparing;
    SdStorage::Reader reader;
    if (!reader.open(session, comparing ? CLEANUP_SNAPSHOT : CLEANUP_PART) ||
        reader.size() != sizeof(saved.header) + saved.bytes) return failed();
    if (!reader.seek(saved.offset)) return failed();
    const size_t first = saved.offset;
    while (saved.offset < reader.size()) {
        if (!session.valid() || !AirSenseState::local_background_allowed()) return failed();
        if (saved.offset != first && (session.yield_requested() || uint32_t(millis() - began) >= 50)) return false;
        const size_t take = std::min(sizeof(block), size_t(reader.size() - saved.offset));
        if (reader.read(block, take) != take) return failed();
        // Check the installed file too: RAM knowledge cannot detect USB edits.
        // Generation differs only when publishing; its stored CRC must still pass.
        if (comparing && !saved.offset) saved.installed_crc = SdStorage::get_le32(block + 112);
        for (size_t i = 0; i < take; ++i) {
            const size_t pos = saved.offset + i;
            if (comparing) {
                if (pos >= 112 && pos < 116) continue;
                saved.crc = crc32_ieee_update(saved.crc, block + i, 1);
                if (pos >= 24 && pos < 28) continue;
            }
            uint8_t expected = 0;
            if (pos < sizeof(saved.header)) expected = saved.header[pos];
            else {
                const size_t offset = pos - sizeof(saved.header), slot = offset / sizeof(CleanupProof);
                if (cleanup_ready[slot / 8] & (1u << (slot % 8))) expected = uint8_t(cleanup_proofs.c_str()[offset]);
            }
            if (block[i] != expected) return failed();
        }
        saved.offset += take;
    }
    reader.close();
    if (comparing) {
        if (crc32_ieee_finish(saved.crc) != saved.installed_crc) return failed();
        saved.phase = CleanupSnapshot::Finished;
        return true;
    }
    session.mutate(CLEANUP_PART, CLEANUP_SNAPSHOT, [&](fs::FS &fs) {
        return (!fs.exists(CLEANUP_SNAPSHOT) || SdStorage::remove_file(CLEANUP_SNAPSHOT)) && fs.rename(CLEANUP_PART, CLEANUP_SNAPSHOT);
    });
    // An interrupted replacement may lose this optional file; startup falls
    // back to collection. It never rolls back report heads or source data.
    return failed();
}

// Observed complete nights, including FAT allocation of each EDF, its CRC
// sidecar and each day directory. Extrapolate a short history to thirty nights.
uint64_t recording_reserve(uint32_t cluster) {
    constexpr uint64_t full_day = 1440ull;
    const uint64_t fallback = full_day * (Air10Edf::record_size(Air10Edf::brp_schema(true)) +
        Air10Edf::record_size(Air10Edf::pld_schema()) + Air10Edf::record_size(Air10Edf::sad_schema()));
    uint64_t bytes = 0;
    unsigned nights = 0;
    for (size_t end = calendar_only ? 0 : ordered_sessions; end && nights < 30;) {
        const auto day = index[day_order[end - 1]].day;
        uint64_t allocated = 0;
        do {
            const auto &key = index[day_order[--end]].key;
            for (unsigned k = 0; k < 5; ++k) {
                if (key.present & (1u << k)) allocated += (uint64_t(key.sizes[k]) + cluster - 1) / cluster * cluster;
                if (key.checksums & (1u << k)) allocated += cluster;
            }
        } while (end && index[day_order[end - 1]].day == day);
        if (allocated) { bytes += allocated + cluster; ++nights; }
    }
    const uint64_t thirty = nights ? (bytes * 30 + nights - 1) / nights : 30 * fallback;
    return std::max(thirty, fallback) + 366ull * Air10Edf::record_size(Air10Edf::str_schema()) + 65536;
}

bool artifact_headroom(const SdStorage::Session &session, uint16_t day, const Job &job) {
    Log::ScopedMicros measured(job.headroom_us, job.diagnostics);
    if (job.diagnostics) ++job.headroom_calls;
    uint64_t free = 0;
    uint32_t cluster = 0;
    if (!session.run([&](fs::FS &) { return SdStorage::allocation_space(free, cluster); }) || !cluster)
        return note_issue(job, "space_unavailable");
    uint64_t needed = 128 * 1024;
    for (uint16_t i : sessions_between(day, day))
        for (size_t kind = 0; kind < 3; ++kind) needed += index[i].key.sizes[kind] * 3;
    const uint64_t reserve = recording_reserve(cluster);
    if (free >= needed + reserve) return true;
    const uint32_t data = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
    const uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    const uint64_t epoch = SdStorage::card_epoch();
    if (!space_cleanup.attempted || space_cleanup.data != data || space_cleanup.files != files ||
        space_cleanup.epoch != epoch || (!job.background && (!space_cleanup.foreground || space_cleanup.requested != day))) {
        space_cleanup = {epoch, data, files, true, true};
        space_cleanup.requested = day;
        space_cleanup.foreground = !job.background;
        space_cleanup.target = needed + reserve;
        space_cleanup.mount = SdStorage::mount_revision();
        clear_cleanup_proofs();
        cleanup_snapshot.phase = CleanupSnapshot::Loaded;
        index_cleanup.files = UINT32_MAX;
        cleanup_due.full = artifact_cleanup.rescan = true;
        Log::logf(CAT_REPORT, LOG_INFO, "Report reclaim before preparation: free=%llu required=%llu\n",
            static_cast<unsigned long long>(free),
            static_cast<unsigned long long>(needed + reserve));
    }
    if (space_cleanup.pending) job.storage_yielded = true;
    else note_issue(job, "recording_headroom");
    return false;
}

// Keep summary, event/histogram documents, day tables and their hash bindings.
// The numeric body alone is optional while the source that produced it exists.
bool reclaim_oldest_tiles(const SdStorage::Session &session) {
    auto &work = space_cleanup;
    uint64_t free = 0;
    uint32_t cluster = 0;
    if (!session.run([&](fs::FS &) { return SdStorage::allocation_space(free, cluster); })) return false;
    if (work.epoch != SdStorage::card_epoch() || work.mount != SdStorage::mount_revision() ||
        work.data != __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE) ||
        work.files != SdStorage::files_revision(SdStorage::FileScope::Reports)) {
        work.attempted = false;
        return true;
    }
    if (free >= work.target || work.session >= ordered_sessions) return true;
    const auto &entry = index[day_order[work.session]];
    if (entry.day == work.requested || (!work.foreground && entry.day >= work.requested) ||
        entry.key.present != 31 || entry.key.checksums != 31 || work.kind == 3) {
        ++work.session;
        work.kind = 0;
        work.offset = 0;
        return false;
    }
    if (session.yield_requested() || !AirSenseState::local_background_allowed() ||
        __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE)) return false;
    uint8_t key[32]; char prefix[96];
    if (!artifact_identity(entry, work.kind, prefix, key)) return true;
    ReportArtifact::Publication image;
    const auto state = ReportArtifact::lookup(session, prefix, key, image);
    if (state == ReportArtifact::Lookup::Ready) {
        char original[96], path[192];
        source_path(entry, work.kind, "edf", original);
        SdStorage::Reader input;
        const uint64_t total = entry.key.sizes[work.kind];
        const auto *crc = entry.key.sidecars[work.kind];
        // Recompute the recorder's fixed-header and remaining-file CRCs. A
        // surviving name and equal length alone cannot establish rebuildability.
        if (!input.open(session, original) || input.size() != total || total < 256) {
            if (session.valid()) { ++work.kind; work.offset = 0; }
            return false;
        }
        std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> block(
            static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES, false)),
            aircannect::Memory::free);
        if (!block) return true;
        if (!work.offset) {
            if (!input.read_at(0, block.get(), 256) || crc32_ieee(block.get(), 256) != SdStorage::get_le32(crc)) {
                if (session.valid()) ++work.kind;
                return false;
            }
            work.offset = 256;
            work.rest_crc = crc32_ieee_initial();
        }
        const uint32_t began = millis();
        while (work.offset < total) {
            if (!AirSenseState::local_background_allowed() || session.yield_requested() ||
                uint32_t(millis() - began) >= 50) return false;
            const size_t count = std::min<uint64_t>(SdStorage::READ_CHUNK_BYTES, total - work.offset);
            if (!input.read_at(work.offset, block.get(), count)) {
                if (session.valid()) { ++work.kind; work.offset = 0; }
                return false;
            }
            work.rest_crc = crc32_ieee_update(work.rest_crc, block.get(), count);
            work.offset += count;
        }
        input.close();
        if (crc32_ieee_finish(work.rest_crc) != SdStorage::get_le32(crc + 4)) {
            ++work.kind;
            work.offset = 0;
            return false;
        }
        if (ReportArtifact::resolve_content(session, prefix, image.digest, false, path) != ReportArtifact::Lookup::Ready)
            return session.valid();
        if (!session.mutate(CACHE_DIR, [&](fs::FS &) {
                return !__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) && SdStorage::remove_file(path);
            })) return session.valid() && !__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE);
        invalidate_day(entry.day);
        cleanup_proof(entry.day, nullptr);
        __atomic_add_fetch(&eviction_generation, 1, __ATOMIC_RELEASE);
    } else if (state == ReportArtifact::Lookup::Failed && !session.valid()) return false;
    ++work.kind;
    work.offset = 0;
    return false;
}

bool prepare_period(const SdStorage::Session &session, Job &job) {
    if (!dataset(session)) return note_issue(job, "dataset_identity");
    char prefix[96]; uint8_t key[32];
    period_prefix(job.request, prefix);
    if (!publication_key(job.request, key)) return note_issue(job, "publication_key");
    ReportArtifact::Document document;
    const auto known_failures = unreadable_sources.count;
    if (!job.summary && ReportArtifact::document_lookup(session, prefix, key, document) == ReportArtifact::Lookup::Ready)
        return ReportArtifact::document_read(session, prefix, document, job.body, key);
    if (!summary_json(session, job) || job.issue || aborted(&job, session, false)) return false;
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (current.generation != catalog_generation || SdStorage::files_revision(SdStorage::FileScope::Reports) != file_revision) return false;
    // Reading the summary can itself discover the first bad EDF.
    if (known_failures != unreadable_sources.count && !publication_key(job.request, key)) return note_issue(job, "publication_key");
    if (!ReportArtifact::document_publish(session, prefix, key,
        reinterpret_cast<const uint8_t *>(job.body.c_str()), job.body.length(), document))
        return note_issue(job, "publication_write", prefix);
    remember_publication(last_day(job.request), job.request.period, document);
    portENTER_CRITICAL(&status_mux);
    ++status.artifact_revision;
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    return true;
}

bool publish_histograms(const SdStorage::Session &session, const IndexedSession &entry,
                        const SessionData &data, ReportArtifact::Document &document) {
    Payload bytes;
    uint8_t header[16] = {};
    memcpy(header, "ABHIST02", 8);
    SdStorage::put_le16(header + 8, 2);
    SdStorage::put_le16(header + 10, CHANNEL_COUNT);
    const uint32_t length = sizeof(header) + CHANNEL_COUNT * 72 + packed_bytes(data.header);
    SdStorage::put_le32(header + 12, length);
    if (!bytes.reserve(length) || !bytes.append(reinterpret_cast<const char *>(header), sizeof(header))) return false;
    using ReportArtifact::put64;
    using ReportArtifact::put_double;
    size_t offset = 0;
    for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
        const auto &channel = data.header.channels[c];
        uint8_t descriptor[72] = {};
        SdStorage::put_le16(descriptor, uint16_t(CHANNELS[c].artifact_id));
        SdStorage::put_le32(descriptor + 4, channel.bins);
        SdStorage::put_le32(descriptor + 8, uint32_t(channel.signal.digital_min));
        SdStorage::put_le32(descriptor + 12, uint32_t(channel.signal.digital_max));
        put_double(descriptor + 16, channel.signal.physical_min);
        put_double(descriptor + 24, channel.signal.physical_max);
        put64(descriptor + 32, channel.count); put64(descriptor + 40, channel.missing);
        put_double(descriptor + 48, channel.sum); put_double(descriptor + 56, channel.coverage_seconds);
        SdStorage::put_le32(descriptor + 64, channel.signal.samples_per_record);
        SdStorage::put_le32(descriptor + 68, channel.occupied);
        if (!bytes.append(reinterpret_cast<const char *>(descriptor), sizeof(descriptor))) return false;
        if (channel.occupied && !bytes.append(reinterpret_cast<const char *>(data.pairs() + offset),
                channel.occupied * sizeof(*data.pairs()))) return false;
        offset += channel.occupied;
    }
    char prefix[96]; uint8_t key[32];
    cache_path(entry, "histograms", prefix);
    return bytes.length() == length && ReportArtifact::fingerprint(
        reinterpret_cast<const uint8_t *>(bytes.c_str()), bytes.length(), key) &&
        ReportArtifact::document_publish(session, prefix, key,
            reinterpret_cast<const uint8_t *>(bytes.c_str()), bytes.length(), document);
}

struct PrepareWork : ReportWork {
    enum Phase { Numeric, Events, Summary, Publish } phase = Numeric;
    size_t next = 0;
    bool started = false, loaded = false, summarized = false, numeric_comma = false;
    bool event_comma = false, events_ready = false, reused = false;
    uint8_t inspected = 0;
    uint32_t next_event = 0;
    CsrPairing csr;
    Payload groups, summary_body, events;
    std::unique_ptr<SessionData> data;
    ReportArtifact::Document histogram;
    ReportArtifact::Publication tiles[3];
    ReportArtifact::DayTables tables;
};

ReportArtifact::Publication *prepared_tile(const Job &job, const IndexedSession &entry, uint8_t kind) {
    auto *work = job.preparation.get();
    if (!work || work->phase != PrepareWork::Numeric || work->inspected <= kind) return nullptr;
    const auto sessions = sessions_between(entry.day, entry.day);
    if (work->next >= sessions.size() || &index[sessions.first[work->next]] != &entry) return nullptr;
    return &work->tiles[kind];
}

__attribute__((noinline)) bool prepare_numeric(const SdStorage::Session &session, Job &job,
                                               const IndexedSession &entry, unsigned i) {
    auto &work = *job.preparation;
    Log::ScopedMicros measured(job.prepare_numeric_us, job.diagnostics);
    for (; work.inspected < 3; ++work.inspected) {
        const auto kind = work.inspected;
        if (!(entry.key.present & (1u << kind))) continue;
        char prefix[96]; uint8_t key[32];
        if (!artifact_identity(entry, kind, prefix, key)) return note_issue(job, "artifact_digest");
        const auto state = ReportArtifact::lookup(session, prefix, key, work.tiles[kind]);
        if (state == ReportArtifact::Lookup::Missing) work.tiles[kind] = {};
        else if (state != ReportArtifact::Lookup::Ready)
            return note_issue(job, "artifact_lookup", prefix);
    }
    bool missing = false;
    for (unsigned kind = 0; kind < 3; ++kind)
        missing |= (entry.key.present & (1u << kind)) && !work.tiles[kind].bytes;
    if ((missing || (job.build && job.build->matches(entry, true))) && !work.loaded) {
        if (!session_data(session, job, entry, *work.data, true)) return false;
        work.loaded = true;
    }
    for (unsigned kind = 0; kind < 3; ++kind) {
        if (!(entry.key.present & (1u << kind))) continue;
        auto &tile = work.tiles[kind];
        if (!tile.bytes) {
            // A finished producer can be transferred from a different job.
            char prefix[96]; uint8_t key[32];
            if (!artifact_identity(entry, kind, prefix, key) ||
                ReportArtifact::lookup(session, prefix, key, tile) != ReportArtifact::Lookup::Ready)
                return note_issue(job, "artifact_unavailable", entry.entry.file_prefix);
        }
    }
    for (unsigned kind = 0; kind < 3; ++kind) {
        if (!(entry.key.present & (1u << kind))) continue;
        char digest[65];
        const auto &tile = work.tiles[kind];
        aircannect::hex_encode(tile.digest, 32, digest, sizeof(digest), aircannect::HexCase::Lower);
        job.body.print("%s{\"session\":%u,\"day\":\"%s\",\"kind\":\"%s\",\"digest\":\"%s\",\"bytes\":%u}",
                       work.numeric_comma ? "," : "", i, entry.entry.therapy_day, SUFFIXES[kind], digest, tile.bytes);
        work.numeric_comma = true;
    }
    work.phase = PrepareWork::Events;
    return job.body.good();
}

__attribute__((noinline)) bool prepare_session_documents(const SdStorage::Session &session, Job &job,
                                                         const IndexedSession &entry, unsigned i) {
    auto &work = *job.preparation;
    auto &data = *work.data;
    Log::ScopedMicros measured(job.prepare_events_us, job.diagnostics);
    SdStorage::Reader stats;
    if (!work.loaded) {
        if (!session_data(session, job, entry, data, false, &stats)) return false;
        work.loaded = true;
    }
    auto &events = work.events;
    if (!work.events_ready) {
        bool truncated = false;
        if (!events.length()) events.print("{\"events\":[");
        if (!window_events(session, job, entry, data.header, 0, INT64_MAX,
            events, work.event_comma, truncated, work.next_event, work.csr, stats,
            data.header.events_truncated ? nullptr : data.events) || truncated)
            return note_issue(job, "event_limit");
        events.print("]}");
        work.events_ready = true;
    }
    stats.close();
    if (!work.summarized) {
        if (!start_summary(job, work.summary_body, entry.day, entry.day) ||
            !add_summary_session(job, work.summary_body, i, &data)) return false;
        work.summarized = true;
    }
    auto &histogram = work.histogram;
    if (!histogram.bytes) {
        Log::ScopedMicros histogram_time(job.prepare_histograms_us, job.diagnostics);
        ReportArtifact::Document published;
        if (!publish_histograms(session, entry, data, published))
            return note_issue(job, "histogram_publish");
        histogram = published;
    }
    char prefix[96], digest[65];
    cache_path(entry, "events", prefix);
    uint8_t event_key[32];
    ReportArtifact::Document publication;
    if (!events.good() || !ReportArtifact::fingerprint(reinterpret_cast<const uint8_t *>(events.c_str()), events.length(), event_key) ||
        !ReportArtifact::document_publish(session, prefix, event_key,
            reinterpret_cast<const uint8_t *>(events.c_str()), events.length(), publication)) return note_issue(job, "events_publish");
    aircannect::hex_encode(publication.digest, 32, digest, sizeof(digest), aircannect::HexCase::Lower);
    work.groups.print("%s{\"session\":%u,\"day\":\"%s\",\"digest\":\"%s\",\"bytes\":%u,",
        work.next ? "," : "", unsigned(i), entry.entry.therapy_day, digest, publication.bytes);
    aircannect::hex_encode(histogram.digest, 32, digest, sizeof(digest), aircannect::HexCase::Lower);
    work.groups.print("\"histogram\":{\"day\":\"%s\",\"digest\":\"%s\",\"bytes\":%u}}",
        entry.entry.therapy_day, digest, histogram.bytes);
    return work.groups.good();
}

bool refresh_str_summary(const SdStorage::Session &session, Job &job, uint16_t day,
                         const char *manifest, const CachedPublication &previous, ReportArtifact::Document &head);

bool prepare_day(const SdStorage::Session &session, Job &job, uint16_t day, SessionRange sessions) {
    if (!dataset(session)) return note_issue(job, "dataset_identity");
    char manifest[96], identity[65]; uint8_t manifest_key[32];
    publication_prefix(day, manifest);
    if (!publication_key(job.request, manifest_key, session.report_before())) return note_issue(job, "publication_key");
    ReportArtifact::Document saved;
    if (const auto *failed = unreadable_session(day)) {
        char path[96];
        source_path(*failed, failed->unreadable_file - 1, "edf", path);
        return note_issue(job, "source_read", path);
    }
    const bool has_sessions = sessions.size() != 0;
    if (!job.preparation) job.preparation.reset(new (std::nothrow) PrepareWork);
    if (!job.preparation) return note_issue(job, "artifact_alloc");
    auto &work = *job.preparation;
    // Undoing an STR edit may match the older head. Refresh from the newest
    // manifest so listings and direct requests see the same version.
    const auto *previous = !work.started && has_sessions && !session.report_before() ?
        publication_entry(day, 0, false) : nullptr;
    const bool refresh = previous && previous->str_only && memcmp(previous->key, manifest_key, sizeof(manifest_key));
    if (refresh) work.tables.take(str_tables, manifest);
    ReportArtifact::DayTables::Scope tables(&work.tables);
    if (!work.started) {
        const auto known = has_sessions ? ReportArtifact::document_lookup(session, manifest, refresh ? nullptr : manifest_key, saved)
                                        : ReportArtifact::Lookup::Missing;
        if (known == ReportArtifact::Lookup::Ready && !refresh) {
            bool missing_tile = false;
            // Revalidate references only after a source/storage change or eviction.
            // scan_index clears this owner cache when files_revision changes.
            auto *cached = cached_day_entry(day, true);
            const bool checked = cached && cached->artifacts_checked &&
                !memcmp(cached->artifact_key, manifest_key, sizeof(manifest_key));
            const auto unchecked = checked ? SessionRange{} : sessions;
            for (auto i : unchecked) {
                const auto &entry = index[i];
                for (uint8_t kind = 0; kind < 3; ++kind) {
                    if (!(entry.key.present & (1u << kind))) continue;
                    char prefix[96]; uint8_t key[32];
                    ReportArtifact::Publication publication;
                    if (!artifact_identity(entry, kind, prefix, key)) return false;
                    const auto tile = ReportArtifact::lookup(session, prefix, key, publication);
                    if (tile == ReportArtifact::Lookup::Missing) missing_tile = true;
                    else if (tile != ReportArtifact::Lookup::Ready)
                        return note_issue(job, "artifact_lookup", entry.entry.file_prefix);
                }
            }
            if (cached) {
                memcpy(cached->artifact_key, manifest_key, sizeof(manifest_key));
                cached->artifacts_checked = true;
            }
            if (!missing_tile) {
                if (ReportArtifact::document_read(session, manifest, saved, job.body, manifest_key)) return true;
                return note_issue(job, "publication_read", manifest);
            }
            if (cached) cached->artifacts_checked = false;
        }
        if (known == ReportArtifact::Lookup::Failed || known == ReportArtifact::Lookup::Invalid)
            return note_issue(job, "publication_read", manifest);
        if (has_sessions && session.report_before()) return note_issue(job, "publication_unavailable");
        if (has_sessions && !artifact_headroom(session, day, job)) return note_issue(job, "recording_headroom");
        job.body.clear();
        aircannect::hex_encode(manifest_key, 32, identity, sizeof(identity), aircannect::HexCase::Lower);
        start_json(job.body, revision() + 1, job.data_revision);
        job.body.print("\"dataset\":\"%s\",\"identity\":\"%s\",\"day\":%u,\"tile_format\":2,\"histogram_format\":2,\"artifacts\":[", dataset_id, identity, day);
        if (refresh && known == ReportArtifact::Lookup::Ready) {
            Log::ScopedMicros measured(job.prepare_summary_us, job.diagnostics);
            const auto header = job.body.length();
            if (refresh_str_summary(session, job, day, manifest, *previous, saved)) {
                work.reused = true;
                work.next = sessions.size();
                work.phase = PrepareWork::Publish;
            } else {
                if (job.issue || aborted(&job, session) || !job.body.good()) return false;
                job.body.truncate(header);
            }
        }
        work.started = true;
    }
    for (; work.next < sessions.size(); ++work.next) {
        if (aborted(&job, session)) return false;
        const auto i = sessions.first[work.next];
        const auto &entry = index[i];
        if (!work.data) work.data.reset(new (std::nothrow) SessionData);
        if (!work.data) return note_issue(job, "session_alloc");
        if (work.phase == PrepareWork::Numeric && !prepare_numeric(session, job, entry, i)) return false;
        if (!prepare_session_documents(session, job, entry, i)) return false;
        work.phase = PrepareWork::Numeric;
        work.data.reset();
        work.inspected = 0;
        for (auto &tile : work.tiles) tile = {};
        work.loaded = work.summarized = work.event_comma = work.events_ready = false;
        work.histogram = {};
        work.next_event = 0;
        work.csr = {};
        work.events.clear();
    }
    if (work.phase != PrepareWork::Publish) {
        work.phase = PrepareWork::Summary;
        Log::ScopedMicros measured(job.prepare_summary_us, job.diagnostics);
        work.summary_body.swap(job.body);
        const bool ok = summary_json(session, job);
        work.summary_body.swap(job.body);
        if (!ok || !job.body.print("],\"event_groups\":[") ||
            !job.body.append(work.groups.c_str(), work.groups.length()) ||
            !job.body.print("],\"summary\":") ||
            !job.body.append(work.summary_body.c_str(), work.summary_body.length()) ||
            !job.body.print("}")) return false;
        work.phase = PrepareWork::Publish;
    }
    Log::ScopedMicros publication_time(job.prepare_publish_us, job.diagnostics);
    if (!job.body.good() || aborted(&job, session, false)) return false;
    if (job.issue) {
        ReportArtifact::Document previous;
        const bool prior = ReportArtifact::document_lookup(session, manifest, nullptr, previous) == ReportArtifact::Lookup::Ready;
        if (strcmp(job.issue, "partial_source") || prior) return false;
    }
    // A catalog/STR update during production must not become the current head.
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (current.generation != catalog_generation || SdStorage::files_revision(SdStorage::FileScope::Reports) != file_revision) return false;
    if (!has_sessions) return true; // An empty CPAP response has no durable graph.
    // Publishing the document invalidates this entry before the first write.
    const auto *prior = work.reused ? publication_entry(day, 0, false) : nullptr;
    const bool retain_check = prior && prior->check != DayCheck::Unchecked;
    if (!ReportArtifact::document_publish(session, manifest, manifest_key,
        reinterpret_cast<const uint8_t *>(job.body.c_str()), job.body.length(), saved))
        return note_issue(job, "publication_write", manifest);
    remember_publication(day, 0, saved, retain_check);
    job.built_day = true;
    if (auto *cached = cached_day_entry(day, true)) {
        memcpy(cached->artifact_key, manifest_key, sizeof(manifest_key));
        cached->artifacts_checked = true;
    }
    __atomic_add_fetch(&cache_generation, 1, __ATOMIC_RELEASE);
    portENTER_CRITICAL(&status_mux);
    ++status.artifact_revision;
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    return true;
}

bool prepare_json(const SdStorage::Session &session, Job &job) {
    if (job.request.view == View::Period) return prepare_period(session, job);
    const auto day = last_day(job.request, session.report_before());
    const auto sessions = sessions_between(day, day);
    if (!prepare_day(session, job, day, sessions)) return false;
    if (job.built_day && job.preparation->reused) str_tables.take(job.preparation->tables);

    // A background job can also supply a foreground reply. Leave the saved
    // manifest unchanged and never resume its writer with the extra field.
    job.preparation.reset();
    return !sessions.size() || (job.body.remove_suffix('}') && append_sample_key(job, day) && job.body.print("}"));
}

void append_event(Payload &body, const Event &event, bool &comma, const char *type = nullptr) {
    body.print("%s{\"time_ms\":%lld,\"duration_ms\":%lld,\"type\":\"%s\"}",
               comma ? "," : "", static_cast<long long>(event.time_ms),
               static_cast<long long>(event.duration_ms), type ? type : event_name(event.kind));
    comma = true;
}

bool days_json(const SdStorage::Session &session, Job &job) {
    if (!dataset(session)) return note_issue(job, "dataset_identity");
    bool checked_long_listing = false;
    const auto listing_preempted = [&]() {
        const uint32_t epoch = __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE);
        if (job.request.publications || job.selected_before_listing) return false;
        if (job.foreground_epoch == epoch) {
            if (checked_long_listing || uint32_t(millis() - job.turn_started_ms) < DAYS_PROTECTED_TURN_MS)
                return false;
            checked_long_listing = true;
        }
        job.foreground_epoch = epoch;
        portENTER_CRITICAL(&status_mux);
        for (size_t i = 0; i < jobs.count; ++i) {
            if (status.jobs.ids[i] && jobs.data[i].state == JobState::Queued && selected_night(jobs.data[i])) {
                job.selected_before_listing = jobs.data[i].id;
                break;
            }
        }
        portEXIT_CRITICAL(&status_mux);
        job.storage_yielded = job.selected_before_listing != 0;
        return job.storage_yielded;
    };
    const bool focused = job.request.publications != Request::All;
    const bool night = job.request.publications == Request::Night;
    const bool window = job.request.publications == Request::Period;
    const auto visible = visible_sessions(session.report_before());
    ReportOximetry::CalendarWindow bounds{job.request.period,
        visible ? index[day_order[0]].day : uint16_t(0), visible ? index[day_order[visible - 1]].day : uint16_t(0), 0};
    // The latest archive-only night can determine the window even without EDF.
    start_json(job.body, revision() + 1, job.data_revision);
    job.body.print("\"dataset\":\"%s\"", dataset_id);
    if (window && !ReportOximetry::days(session, job.body, job.archive, job.request.day, &bounds)) return false;
    const uint16_t focus = job.request.day ? job.request.day : bounds.newest;
    size_t first_row = 0, last_row = visible;
    if (night && visible) {
        const auto day = sessions_between(focus, focus);
        const uint16_t previous = day.first != day_order ? index[day.first[-1]].day : focus;
        const uint16_t next = day.last != day_order + visible ? index[*day.last].day : focus;
        const auto nearby = sessions_between(previous, next);
        first_row = nearby.first - day_order;
        last_row = nearby.last - day_order;
    }
    if (window && ordered_sessions) {
        const auto range = sessions_between(first_day(job.request, focus), focus);
        first_row = range.first - day_order;
        last_row = range.last - day_order;
        if (first_row) bounds.previous = std::max(bounds.previous, index[day_order[first_row - 1]].day);
    }
    bool partial = calendar_only || ordered_partial;
    if (!calendar_only && ordered_partial && (first_row || last_row != ordered_sessions))
        partial = std::any_of(day_order + first_row, day_order + last_row,
            [](uint16_t i) { return index[i].key.present != 31; });
    job.body.print(",\"partial\":%s,\"days\":[", partial ? "true" : "false");
    const auto index_reference = [&](const Request &request, uint16_t period, const char *prefix,
                                     ReportArtifact::Document &document, bool &stale) {
        CachedPublication *entry = nullptr;
        const auto state = lookup_publication(session, request.day, period, prefix, document, true, &entry);
        bool emitted = state == ReportArtifact::Lookup::Ready;
        if (emitted && entry && entry->match != KeyMatch::Unknown) stale = entry->match == KeyMatch::Stale;
        else if (emitted) {
            uint8_t key[32];
            emitted = publication_key(request, key, 0, entry);
            if (emitted) stale = memcmp(key, document.key, sizeof(key));
        }
        return emitted;
    };
    for (size_t end = last_row; end > first_row;) {
        if (end != last_row && (listing_preempted() || aborted(&job, session, false))) return false;
        const uint16_t day = index[day_order[end - 1]].day;
        size_t begin = end - 1;
        while (begin > first_row && index[day_order[begin - 1]].day == day) --begin;
        job.body.print("%s{\"day\":%u,\"session_count\":%u", end == last_row ? "" : ",",
                       static_cast<unsigned>(day), static_cast<unsigned>(end - begin));
        char prefix[96]; bool stale = false;
        const bool reference = !calendar_only && (!focused || (!window && day == focus));
        if (reference) publication_prefix(day, prefix);
        Request request; request.day = day;
        ReportArtifact::Document document;
        if (reference && index_reference(request, 0, prefix, document, stale)) {
            char digest[65], identity[65];
            aircannect::hex_encode(document.digest, 32, digest, sizeof(digest), aircannect::HexCase::Lower);
            aircannect::hex_encode(document.key, 32, identity, sizeof(identity), aircannect::HexCase::Lower);
            job.body.print(",\"publication\":{\"day\":\"%.8s\",\"digest\":\"%s\",\"bytes\":%u},\"identity\":\"%s\",\"stale\":%s",
                Paths::day_from_path(prefix), digest, document.bytes, identity, stale ? "true" : "false");
            if (focused && !stale && !append_sample_key(job, day)) return false;
        }
        job.body.print("}");
        end = begin;
        job.listed_days = last_row - end;
        observe_report_jobs();
    }
    job.body.print("],\"periods\":[");
    bool period_comma = false;
    char window_key[65] = {};
    for (uint16_t period : PERIODS) {
        if (session.report_before() || (focused && !window) || !ordered_sessions || calendar_only) break;
        if (window && period != job.request.period) continue;
        if (listing_preempted()) return false;
        Request request; request.view = View::Period; request.period = period; request.day = window ? focus : last_day(request);
        char prefix[96]; bool stale = false;
        period_prefix(request, prefix);
        ReportArtifact::Document document;
        if (window) {
            uint8_t key[32];
            if (!publication_key(request, key)) return note_issue(job, "publication_key");
            aircannect::hex_encode(key, sizeof(key), window_key, sizeof(window_key), aircannect::HexCase::Lower);
            // Historical ends must not evict the cached head of the current period.
            const auto state = focus == last_day(Request{})
                ? lookup_publication(session, focus, period, prefix, document)
                : ReportArtifact::document_lookup(session, prefix, key, document);
            if (state != ReportArtifact::Lookup::Ready) continue;
            stale = memcmp(key, document.key, sizeof(key));
        } else if (!index_reference(request, period, prefix, document, stale)) continue;
        char digest[65];
        aircannect::hex_encode(document.digest, 32, digest, sizeof(digest), aircannect::HexCase::Lower);
        job.body.print("%s{\"period\":%u,\"day\":\"%.8s\",\"digest\":\"%s\",\"bytes\":%u,\"stale\":%s}",
            period_comma ? "," : "", period, Paths::day_from_path(prefix),
            digest, document.bytes, stale ? "true" : "false");
        period_comma = true;
    }
    job.body.print("]");
    if (night) job.body.print(",\"publications\":\"night\",\"focus\":%u", job.request.day);
    else if (window) {
        job.body.print(",\"publications\":\"period\",\"focus\":%u,\"period\":%u,\"oldest\":%u,\"newest\":%u,\"previous\":%u",
                       focus, bounds.span, bounds.oldest, bounds.newest, bounds.previous);
        if (window_key[0]) job.body.print(",\"window_key\":\"%s\"", window_key);
    } else if (focused) job.body.print(",\"publications\":\"selected\",\"focus\":%u", job.request.day);
    if (calendar_only) job.body.print(",\"source_audit_pending\":true");
    if (!window && !ReportOximetry::days(session, job.body, job.archive, night ? job.request.day : UINT16_MAX)) return false;
    return job.body.print("}") && job.body.good();
}

uint32_t foreground_wait() {
    return activity().quiet_ms;
}

void update_demand(bool foreground = false) {
    portENTER_CRITICAL(&status_mux);
    publish_demand_locked(foreground);
    portEXIT_CRITICAL(&status_mux);
}

bool join_active(const Request &request, uint32_t &id, bool &full, Delivery delivery,
                 const std::shared_ptr<WindowReader> &reader) {
    uint32_t accepted = 0;
    bool promote = false;
    full = false;
    portENTER_CRITICAL(&status_mux);
    for (size_t i = 0; i < jobs.count; ++i) {
        // Unpublished slots may be allocating or destroying their Job.
        if (!status.jobs.ids[i]) continue;
        auto &job = jobs.data[i];
        if ((job.state != JobState::Queued && job.state != JobState::Running) ||
            job.cancelled || !(job.request == request)) continue;
        if (delivery == Delivery::Http) {
            if (job.consumers == UINT16_MAX) { full = true; break; }
            if (reader) {
                auto slot = std::find(job.streams.begin(), job.streams.end(), nullptr);
                if (slot == job.streams.end()) { full = true; break; }
                *slot = reader;
            }
            ++job.consumers;
        }
        job.shared = true;
        promote = job.state == JobState::Queued && job.background;
        if (promote) {
            job.background = false;
            __atomic_add_fetch(&foreground_epoch, 1, __ATOMIC_RELEASE);
        }
        accepted = job.id;
        publish_demand_locked(delivery == Delivery::Http);
        break;
    }
    portEXIT_CRITICAL(&status_mux);
    if (!accepted) return false;
    id = accepted;
    if (promote) xSemaphoreGive(wake);
    return true;
}

// Only the report worker enters collection. Keep the observation at the
// checkpoint that stopped it; a waiter can disappear before the turn ends.
struct CleanupTrace {
    static CleanupTrace *current;
    uint32_t start = 0;
    const char *stop = nullptr, *operation = "begin";
    SdStorage::Session::YieldReason yield;
    char path[224] = {};
    bool succeeded = false, completed = false;

    CleanupTrace() {
        if (Log::get_cat_level(CAT_REPORT) >= LOG_DEBUG) {
            start = millis();
            current = this;
        }
    }
    ~CleanupTrace() {
        if (current != this) return;
        current = nullptr;
        const uint32_t elapsed = millis() - start;
        artifact_cleanup.active_ms += elapsed;
        if (!AB_EDF_PROFILE_ENABLED && succeeded && !stop && elapsed < 1000) return;
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "Report artifact_gc turn=%lums result=%s client=%s op=%s\n",
            (unsigned long)elapsed, stop ? stop : !succeeded ? "failed" : completed ? "done" : "progress",
            yield.client[0] ? yield.client : "-", operation);
        if (!succeeded || stop) {
            for (size_t pos = 0; pos < strlen(path); pos += 96)
                Log::logf(CAT_REPORT, LOG_DEBUG, "artifact_gc path%s=%.96s\n", pos ? "+" : "", path + pos);
        }
    }
    static void at(const char *op, const char *base, const char *file = nullptr) {
        if (!current || current->stop) return;
        current->operation = op;
        snprintf(current->path, sizeof(current->path), "%s%s%s", base, file ? "/" : "", file ? file : "");
    }
    static bool stopped(const char *why) {
        if (current && !current->stop) current->stop = why;
        return true;
    }
};
CleanupTrace *CleanupTrace::current = nullptr;

bool cleanup_cancelled(void *context) {
    const auto &session = *static_cast<const SdStorage::Session *>(context);
    if (TaskCoordination::runtime.activity().background_paused()) return CleanupTrace::stopped("foreground");
    if (__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE)) return CleanupTrace::stopped("artifact_reader");
    if (foreground_wait()) return CleanupTrace::stopped("foreground");
    auto *trace = CleanupTrace::current;
    if (!aborted(nullptr, session, true, trace ? &trace->yield : nullptr)) return false;
    if (!trace) return true;
    return CleanupTrace::stopped(trace && trace->yield.reason ? trace->yield.reason :
        !AirSenseState::local_background_allowed() ? "not_idle" : "session_revoked");
}

bool discard_rebuild(const SdStorage::Session &session, const uint8_t digest[32]) {
    // Keep admitted artifact graphs alive. The SD mutation also serializes an
    // unlink with any overlapping stable read already admitted by storage.
    return !__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) && ReportArtifact::rebuild_discard(session, digest,
        [](void *) { return __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) != 0; });
}

// ArduinoJson interns strings inside each document. Keep distinct publication
// hashes from thousands of nights out of a single string pool.
struct IndexRowInput {
    const char *at;
    const char *end;
    int read() { return at == end ? -1 : uint8_t(*at++); }
    size_t readBytes(char *out, size_t count) {
        count = std::min(count, size_t(end - at));
        memcpy(out, at, count); at += count;
        return count;
    }
};

bool retain_listing_references(const Payload &body) {
    const char *text = body.c_str(), *end = text + body.length();
    const char *days = strstr(text, ",\"days\":[");
    if (!days) return false;
    const char *at = days + strlen(",\"days\":[");
    aircannect::JsonAllocator allocator(false);
    JsonDocument parsed(&allocator);
    for (bool periods : {false, true}) {
        unsigned count = 0;
        while (at < end && *at != ']') {
            if (count++ && *at++ != ',') return false;
            if (at >= end || *at != '{' || (periods && count > sizeof(PERIODS)/sizeof(PERIODS[0]))) return false;
            IndexRowInput input{at, at + std::min<size_t>(end - at, 512)};
            const auto error = deserializeJson(parsed, input);
            if (error || measureJson(parsed) != size_t(input.at - at)) return false;
            at = input.at;
            const auto row = parsed.as<JsonObjectConst>();
            const auto ref = periods ? row : row["publication"].as<JsonObjectConst>();
            if (periods) {
                const uint16_t span = row["period"];
                if (row.size() != 5 || std::find(std::begin(PERIODS), std::end(PERIODS), span) == std::end(PERIODS))
                    return false;
            } else if (!row["day"].is<uint16_t>() || !row["session_count"].is<uint32_t>() ||
                       (row.size() != 2 && (row.size() != 5 || ref.size() != 3 ||
                        !aircannect::sha256_text_valid(row["identity"].as<const char *>())))) return false;
            if (!ref.isNull()) {
                CleanupAnchor anchor;
                size_t decoded;
                anchor.bytes = ref["bytes"];
                if (!anchor.bytes || !catalog_day(ref["day"], anchor.day) ||
                    !aircannect::hex_decode(ref["digest"], 64, anchor.digest, 32, decoded) ||
                    !artifact_cleanup.anchors.append(reinterpret_cast<const char *>(&anchor), sizeof(anchor))) return false;
            }
            if ((count & 15) == 0) yield_report_cpu();
        }
        if (at >= end || *at++ != ']') return false;
        if (!periods) {
            constexpr char next[] = ",\"periods\":[";
            if (size_t(end - at) < sizeof(next)-1 || memcmp(at, next, sizeof(next)-1)) return false;
            at += sizeof(next)-1;
        }
    }
    return true;
}

// Only the dataset ID and REINDEX counter still have heads outside a day.
bool rebuild_cleanup_stale() {
    return index_cleanup.files != SdStorage::files_revision(SdStorage::FileScope::Reports) ||
        index_cleanup.epoch != SdStorage::card_epoch() || index_cleanup.mount != SdStorage::mount_revision();
}

bool index_cleanup_pending() {
    return rebuild_cleanup_stale() || !index_cleanup.discovered || index_cleanup.shard < 256;
}

bool cleanup_indexes(const SdStorage::Session &session) {
    auto *context = const_cast<SdStorage::Session *>(&session);
    if (cleanup_cancelled(context)) return false;
    if (rebuild_cleanup_stale()) {
        index_cleanup.~IndexCleanup();
        new (&index_cleanup) IndexCleanup;
        index_cleanup.files = SdStorage::files_revision(SdStorage::FileScope::Reports);
        index_cleanup.epoch = SdStorage::card_epoch();
        index_cleanup.mount = SdStorage::mount_revision();
    }
    auto &work = index_cleanup;
    if (work.candidate.bytes) {
        const auto state = ReportArtifact::rebuild_candidate(session, work.candidate.digest,
            rebuild_generation, cleanup_cancelled, context);
        if (state == ReportArtifact::Lookup::Failed) return false;
        if (state == ReportArtifact::Lookup::Ready) {
            if (cleanup_cancelled(context)) return false;
            if (!discard_rebuild(session, work.candidate.digest)) {
                work.unlink_uncertain = true;
                return false;
            }
            work.shard_offset = 0;
        } else if (work.unlink_uncertain) {
            // The unlink may have reached disk before revocation. Its former
            // ordinal can now name another file.
            work.shard_offset = 0;
        } else ++work.shard_offset;
        work.unlink_uncertain = false;
        work.candidate = {};
        ++work.progress;
        return true;
    }
    SdStorage::Reader directory;
    SdStorage::Reader::Entry entry;
    char path[96];
    if (work.discovered) {
        while (work.shard < 256 && !(work.present[work.shard / 8] & (1u << (work.shard % 8))))
            ++work.shard;
        if (work.shard == 256) return true;
        snprintf(path, sizeof(path), "%s/%02x", CACHE_DIR, unsigned(work.shard));
    } else snprintf(path, sizeof(path), "%s", CACHE_DIR);
    bool end = false;
    if (!directory.open(session, path, true)) {
        if (work.discovered || !session.run([](fs::FS &fs) { return !fs.exists(CACHE_DIR); })) return false;
        end = true;
    }
    auto &offset = work.discovered ? work.shard_offset : work.root_offset;
    const size_t resume = offset;
    size_t position = 0;
    while (!end) {
        if (!session.valid() || !AirSenseState::local_background_allowed() ||
            foreground_wait() || __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE)) return false;
        if (position > resume && cleanup_cancelled(context)) return false;
        if (!directory.next(entry, end)) return false;
        if (end) break;
        if (position++ < resume) continue;
        const char *name = strrchr(entry.name, '/'); name = name ? name + 1 : entry.name;
        if (!work.discovered) {
            uint32_t shard;
            if (entry.directory && strlen(name) == 2 && strspn(name, "0123456789abcdef") == 2 &&
                aircannect::parse_hex(name, 2, shard)) work.present[shard / 8] |= 1u << (shard % 8);
        } else if (!entry.directory && strlen(name) == 68 && !strcmp(name + 64, ".abp") &&
                   strspn(name, "0123456789abcdef") == 64 && entry.size == 4) {
            size_t decoded = 0;
            if (aircannect::hex_decode(name, 64, work.candidate.digest, 32, decoded) &&
                work.candidate.digest[0] == work.shard) {
                work.candidate.bytes = entry.size;
                ++work.progress;
                return true;
            }
        }
        offset = position;
        ++work.progress;
    }
    if (!work.discovered) work.discovered = true;
    else { ++work.shard; work.shard_offset = 0; }
    return true;
}

struct Aggregate {
    ReportEdf::Histogram *channels = nullptr;
    double coverage[CHANNEL_COUNT] = {};
    bool incompatible[CHANNEL_COUNT] = {};
    Aggregate() {
        const size_t bytes = CHANNEL_COUNT * sizeof(*channels);
        channels = static_cast<ReportEdf::Histogram *>(aircannect::Memory::alloc_large(bytes, bytes <= INTERNAL_WORK));
        if (channels) for (size_t c = 0; c < CHANNEL_COUNT; ++c) new (&channels[c]) ReportEdf::Histogram;
    }
    ~Aggregate() {
        if (channels) for (size_t c = 0; c < CHANNEL_COUNT; ++c) aircannect::Memory::free(channels[c].bins);
        aircannect::Memory::free(channels);
    }
    bool merge(const SessionData &data, bool &partial) {
        // Allocate before adding any samples: a retry must merge this session
        // once even if a later channel cannot be allocated on the first pass.
        for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
            const auto &cached = data.header.channels[c];
            if (!cached.count || incompatible[c]) continue;
            auto &out = channels[c];
            int32_t offset = 0;
            if (out.bins && !out.signal.bin_offset(cached.signal, offset)) {
                incompatible[c] = true;
                partial = true;
                continue;
            }
            const int32_t first = std::min<int32_t>(0, offset);
            const int32_t end = std::max<int32_t>(out.bin_count, offset + int32_t(cached.bins));
            const size_t width = end - first;
            if (width == out.bin_count) continue;
            const size_t bytes = width * sizeof(uint64_t);
            auto *bins = static_cast<uint64_t *>(aircannect::Memory::realloc_large(
                out.bins, bytes, bytes <= INTERNAL_WORK));
            if (!bins) return false;
            if (!out.bin_count) {
                ReportEdf::init_histogram(cached.signal, bins, width, out);
                continue;
            }
            const size_t prefix = -first;
            if (prefix) {
                memmove(bins + prefix, bins, out.bin_count * sizeof(*bins));
                memset(bins, 0, prefix * sizeof(*bins));
                out.signal.physical_min = cached.signal.physical_min;
            }
            const size_t kept = prefix + out.bin_count;
            if (width > kept) {
                memset(bins + kept, 0, (width - kept) * sizeof(*bins));
                out.signal.physical_max = cached.signal.physical_max;
            }
            // Only physical positions matter in the combined grid. Keep
            // its synthetic digital endpoints representable as EDF int16.
            out.signal.digital_min = INT16_MIN;
            out.signal.digital_max = INT16_MIN + int32_t(width) - 1;
            out.bins = bins;
            out.bin_count = width;
        }
        size_t offset = 0, base = 0;
        for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
            const auto &cached = data.header.channels[c];
            if (cached.count && !incompatible[c]) {
                const auto next = histogram(cached, nullptr);
                const auto *bins = cached.occupied ? data.pairs() + offset : nullptr;
                if (!ReportEdf::merge_histogram(channels[c], next, bins, cached.occupied, base)) {
                    incompatible[c] = true;
                    partial = true;
                } else coverage[c] += cached.coverage_seconds;
            }
            offset += cached.occupied;
            base += cached.bins;
        }
        return true;
    }
};

bool history_json(const SdStorage::Session &session, Job &job);

// Group catalog IDs in RAM so the period needs just one night's scales and
// totals, even for a year. Session IDs still refer to the original catalog.
struct PeriodNights : ReportWork {
    uint16_t *order = nullptr;
    size_t count = 0;
    uint16_t day = 0;
    DailyValues values;
    ReportEdf::Signal scales[4];
    uint8_t incompatible = 0;
    Payload rows;

    ~PeriodNights() { aircannect::Memory::free(order); }
    bool select(uint16_t first, uint16_t last) {
        for (size_t i = 0; i < index_count; ++i)
            if (selected(index[i], first, last)) ++count;
        if (!count) return true;
        const size_t bytes = count * sizeof(*order);
        order = static_cast<uint16_t *>(aircannect::Memory::alloc_large(bytes, bytes <= INTERNAL_WORK));
        if (!order) return false;
        size_t n = 0;
        for (size_t i = 0; i < index_count; ++i)
            if (selected(index[i], first, last)) order[n++] = i;
        std::sort(order, order + n, [](uint16_t a, uint16_t b) {
            return index[a].day == index[b].day ? a < b : index[a].day < index[b].day;
        });
        return true;
    }
    void finish_night() {
        if (!values.present) return;
        rows.print("%s{\"day\":%u", rows.length() ? "," : "", day);
        for (size_t m = 0; m < DailyValues::metric_count; ++m) {
            const double value = values.value(m);
            rows.print(",\"%s\":", DailyValues::metrics[m]);
            if (std::isfinite(value) && !(m >= 2 && (incompatible & (1u << (m - 2)))))
                rows.print("%.10g", value);
            else rows.print("null");
        }
        rows.print("}");
    }
    void add(uint16_t next, const CacheHeader *header) {
        if (next != day) {
            finish_night();
            values = {};
            for (auto &scale : scales) scale = {};
            incompatible = 0;
            day = next;
        }
        if (!header) {
            values.present = true;
            values.usage = false;
            return;
        }
        values.add(*header);
        for (size_t c = 0; c < 4; ++c) {
            const auto &channel = header->channels[DailyValues::channels[c]];
            if (!channel.count) continue;
            int32_t offset;
            if (!scales[c].label[0]) scales[c] = channel.signal;
            else if (!scales[c].bin_offset(channel.signal, offset)) incompatible |= 1u << c;
        }
    }
};

struct SummaryWork : ReportWork {
    Aggregate aggregate;
    std::unique_ptr<PeriodNights> nights;
    size_t next = 0;
    uint16_t known_failures = unreadable_sources.count;
    bool partial = false, session_comma = false;
    bool usage_known = true, events_known = true, csr_known = true;
    bool totals_written = false, complete = false;
    uint32_t sessions = 0;
    uint64_t counts[5] = {};
    double seconds = 0, csr_seconds = 0, leak_high_seconds = 0;

    void add_session(Payload &body, bool day, const IndexedSession &entry, unsigned id, const SessionData *data) {
        const auto *h = data ? &data->header : nullptr;
        if (nights) nights->add(entry.day, h);
        const bool usage = h && h->usage_known;
        const bool events = usage && (!h->recorded || h->events_known);
        const bool csr = usage && (!h->recorded || h->csr_known);
        const double used = h && h->recorded ? h->used_seconds : 0;
        static constexpr uint64_t no_events[5] = {};
        const auto *event_counts = h && h->recorded ? h->counts : no_events;
        const auto *leak = h && h->channels[3].bins ? &h->channels[3] : nullptr;
        usage_known &= usage;
        events_known &= events;
        csr_known &= csr;
        seconds += used;
        if (csr) csr_seconds += h->csr_seconds;
        if (leak) leak_high_seconds += h->leak_high_seconds;
        if (events)
            for (unsigned c = 0; c < 5; ++c) counts[c] += event_counts[c];

        if (!h && !day) return;
        body.print("%s{\"id\":%u,\"day\":%u,\"prefix\":\"%s\",\"start_ms\":",
                   session_comma ? "," : "", id, entry.day, entry.entry.file_prefix);
        if (h && h->chart_end_ms > h->chart_start_ms)
            body.print("%lld,\"end_ms\":%lld", static_cast<long long>(h->chart_start_ms),
                       static_cast<long long>(h->chart_end_ms));
        else body.print("null,\"end_ms\":null");
        if (day) {
            if (!data || data->chart_partial)
                body.print(",\"chart_partial\":true");
            body.print(",\"used_seconds\":");
            if (usage) body.print("%.10g", used); else body.print("null");
            body.print(",\"counts\":");
            if (events) {
                constexpr const char *names[] = {"oa", "ca", "ua", "h", "rera"};
                for (unsigned c = 0; c < 5; ++c)
                    body.print("%s\"%s\":%llu", c ? "," : "{", names[c],
                               static_cast<unsigned long long>(event_counts[c]));
                body.print("}");
            } else body.print("null");
            body.print(",\"csr_seconds\":");
            if (csr) body.print("%.10g", h->csr_seconds); else body.print("null");
            body.print(",\"leak_high_seconds\":");
            if (leak && leak->coverage_seconds > 0) body.print("%.10g", h->leak_high_seconds);
            else body.print("null");
            if (leak) {
                const auto &s = leak->signal;
                body.print(",\"leak_scale\":[%d,%d,%.17g,%.17g]", s.digital_min, s.digital_max,
                           s.physical_min, s.physical_max);
            }
        }
        body.print("}");
        session_comma = true;
        ++sessions;
    }
};

bool start_summary(Job &job, Payload &body, uint16_t first, uint16_t last) {
    if (job.summary) return true;
    job.summary.reset(new (std::nothrow) SummaryWork);
    if (!job.summary || !job.summary->aggregate.channels) {
        job.summary.reset();
        return note_issue(job, "aggregate_alloc");
    }
    if (job.request.view == View::Period) {
        auto &nights = job.summary->nights;
        nights.reset(new (std::nothrow) PeriodNights);
        if (!nights || !nights->select(first, last)) {
            job.summary.reset();
            return note_issue(job, "aggregate_alloc");
        }
    }
    start_json(body, revision() + 1, job.data_revision);
    body.print("\"view\":\"%s\",\"day\":%u,\"first_day\":%u,\"last_day\":%u,\"sessions\":[",
                   job.request.view == View::Day ? "day" : "period", last, first, last);
    return body.good();
}

bool add_summary_session(Job &job, Payload &body, unsigned id, const SessionData *data) {
    auto &work = *job.summary;
    const auto &entry = index[id];
    if (!(entry.key.present & 7)) {
        note_issue(job, "numeric_files_missing", entry.entry.file_prefix);
        data = nullptr;
    }
    if (data) {
        if (!work.aggregate.merge(*data, work.partial)) return false;
        work.partial |= data->header.partial;
    } else {
        job.accepted_issue.capture(job);
        work.partial = true;
    }
    work.add_session(body, job.request.view == View::Day, entry, id, data);
    ++work.next;
    return body.good();
}

bool summary_json(const SdStorage::Session &session, Job &job) {
    const uint16_t last = last_day(job.request, session.report_before()), first = first_day(job.request, last);
    // A different job may discover a bad source between two period turns.
    if (job.summary && job.summary->nights && job.summary->known_failures != unreadable_sources.count) {
        job.summary.reset();
        job.build.reset();
        job.accepted_issue = {};
        job.body.clear();
    }
    if (!start_summary(job, job.body, first, last)) return false;
    auto &work = *job.summary;
    if (work.complete) return true;
    const auto *nights = work.nights.get();
    const auto sessions_in_view = nights ? SessionRange{} : sessions_between(first, last);
    while (work.next < (nights ? nights->count : sessions_in_view.size())) {
        const size_t i = nights ? nights->order[work.next] : sessions_in_view.first[work.next];
        auto &entry = index[i];
        if (aborted(&job, session)) return false;
        std::unique_ptr<SessionData> data;
        if ((entry.key.present & 7) && !(nights && entry.unreadable_file)) {
            data.reset(new (std::nothrow) SessionData);
            if (!data) return note_issue(job, "session_alloc");
            if (!session_data(session, job, entry, *data)) {
                if (aborted(&job, session)) return false;
                if (nights && remember_unreadable_source(entry, job)) {
                    // This session already contributes a missing row to this period.
                    work.known_failures = unreadable_sources.count;
                    job.build.reset();
                    job.issue = nullptr;
                    job.issue_path[0] = 0;
                }
                data.reset();
            }
        }
        if (!add_summary_session(job, job.body, i, data.get())) return false;
    }
    auto &aggregate = work.aggregate;
    auto &partial = work.partial;
    auto &usage_known = work.usage_known;
    auto &events_known = work.events_known;
    auto &csr_known = work.csr_known;
    auto &sessions = work.sessions;
    auto &counts = work.counts;
    auto &seconds = work.seconds;
    auto &csr_seconds = work.csr_seconds;
    auto &leak_high_seconds = work.leak_high_seconds;
    if (!work.totals_written) {
        HistoricalStr str(session, job);
        if (job.request.view == View::Day && !str.load_summary(last)) {
            if (aborted(&job, session)) return false;
            str.present = false;
            partial = true;
            note_issue(job, "str_read", "/STR.edf");
            job.accepted_issue.capture(job);
        }
        job.body.print("],\"present\":%s,\"partial\":%s,\"used_seconds\":",
                       sessions || str.present ? "true" : "false", partial ? "true" : "false");
        if (usage_known && seconds > 0) job.body.print("%.10g", seconds);
        else job.body.print("null");
        job.body.print(",\"rdi\":");
        if (seconds > 0 && events_known) job.body.print("%.10g", (counts[0] + counts[1] + counts[2] + counts[3] + counts[4]) * 3600.0 / seconds);
        else job.body.print("null");
        job.body.print(",\"csr_seconds\":");
        if (csr_known && seconds > 0) job.body.print("%.10g", csr_seconds);
        else job.body.print("null");
        job.body.print(",\"leak_threshold\":%.10g,\"leak_high_seconds\":", LEAK_THRESHOLD);
        if (!aggregate.incompatible[3] && aggregate.coverage[3] > 0) job.body.print("%.10g", leak_high_seconds);
        else job.body.print("null");
        job.body.print(",\"session_count\":%u,\"ahi\":", sessions);
        if (seconds > 0 && events_known) job.body.print("%.10g", (counts[0] + counts[1] + counts[2] + counts[3]) * 3600.0 / seconds);
        else job.body.print("null");
        job.body.print(",\"events_known\":%s,", events_known && seconds > 0 ? "true" : "false");
        if (events_known && seconds > 0) job.body.print("\"counts\":{\"oa\":%llu,\"ca\":%llu,\"ua\":%llu,\"h\":%llu,\"rera\":%llu},",
                       static_cast<unsigned long long>(counts[0]), static_cast<unsigned long long>(counts[1]),
                       static_cast<unsigned long long>(counts[2]), static_cast<unsigned long long>(counts[3]),
                       static_cast<unsigned long long>(counts[4]));
        else job.body.print("\"counts\":{\"oa\":null,\"ca\":null,\"ua\":null,\"h\":null,\"rera\":null},");
        job.body.print("\"channels\":[");
        for (size_t c = 0; c < CHANNEL_COUNT; ++c) {
            ReportEdf::Statistics stats;
            const bool present = !aggregate.incompatible[c] && aggregate.channels[c].bins &&
                ReportEdf::summarize(aggregate.channels[c], stats) && stats.present;
            str.channel_json(job.body, c, present, stats, aggregate.coverage[c]);
        }
        job.body.print("]");
        if (work.nights) {
            work.nights->finish_night();
            auto &rows = work.nights->rows;
            if (!rows.good() || !job.body.print(",\"nights\":[") ||
                (rows.length() && !job.body.append(rows.c_str(), rows.length())) || !job.body.print("]"))
                return note_issue(job, "period_rows");
        }
        if (job.request.view == View::Day) str.settings_json(job.body, last);
        work.totals_written = true;
    }
    job.body.print("}");
    work.complete = job.body.good();
    return work.complete;
}

double chart_scale(size_t c, const ReportEdf::Signal &signal) {
    if ((c == 0 || c == 4) && !strcmp(signal.unit, "L/s")) return 60;
    if (c == 7 && !strcmp(signal.unit, "L")) return 1000;
    return 1;
}

bool start_part(PartGuard &part, const uint8_t *header, size_t bytes) {
    if (!part.session.ensure_parent(part.path, false) ||
        !part.session.mutate(part.path, [&](fs::FS &fs) {
            return !fs.exists(part.path) || SdStorage::remove_file(part.path);
        })) return false;
    return part.writer.open(part.session, part.path) && part.writer.write(header, bytes);
}

bool finish_part(PartGuard &part, const char *path, uint64_t bytes) {
    if (!part.writer.finish(bytes)) return false;
    uint64_t old_bytes = 0;
    const bool success = part.session.mutate(part.path, path, [&](fs::FS &fs) {
        fs::File old = fs.open(path, FILE_READ);
        if (old) old_bytes = old.size();
        old.close();
        return (!fs.exists(path) || SdStorage::remove_file(path)) && fs.rename(part.path, path);
    });
    if (success && cache_usage_known) cache_bytes = cache_bytes - std::min(cache_bytes, old_bytes) + bytes;
    else cache_usage_known = false;
    return success;
}

bool cached_summary_header(const SdStorage::Session &session, const IndexedSession &entry,
                           CacheHeader &header) {
    char path[96];
    cache_path(entry, "stats", path);
    SdStorage::Reader reader;
    return reader.open(session, path) && reader.read(reinterpret_cast<uint8_t *>(&header),
        sizeof(header)) == sizeof(header) && sane_header(header, entry, reader.size());
}
bool build_summary_header(const SdStorage::Session &session, const Job &job,
                          const IndexedSession &entry, CacheHeader &header) {
    std::unique_ptr<SessionData> data(new (std::nothrow) SessionData);
    if (!data) return note_issue(job, "session_alloc");
    if (!session_data(session, job, entry, *data)) return false;
    header = data->header;
    return true;
}

struct HistoryWork : ReportWork {
    static constexpr size_t DAYS = HISTORY_DAYS;
    DailyValues days[DAYS];
    bool cached[DAYS] = {}, complete = true;
    size_t next = 0;
    CacheHeader header;
};

aircannect::JobProgressPoint report_progress_point(const Job &job) {
    static_assert(MAX_SESSION_COUNT <= UINT16_MAX, "report progress session cursor must fit 16 bits");
    static_assert(PrepareWork::Publish + 2 <= UINT8_MAX, "report progress phase must fit 8 bits");
    const uint64_t dataset = uint64_t(job.data_revision) << 32;
    if (job.indexing) return {dataset, index_scan.next};
    uint64_t phase = 1, item = 0, part = 0, units = 0;
    bool history = job.request.action == Action::History;
    bool summary = job.request.action == Action::Summary ||
        (job.request.action == Action::Prepare && job.request.view == View::Period);
    if (job.preparation) {
        const auto &work = *job.preparation;
        phase += work.phase == PrepareWork::Numeric ? PrepareWork::Events : work.phase;
        item = work.next;
        summary = work.phase == PrepareWork::Summary;
        if (work.phase == PrepareWork::Publish) phase = 6;
        if (work.phase == PrepareWork::Events && work.loaded) {
            part = 40 + (work.histogram.bytes != 0);
            units = work.next_event;
        }
    }
    if (summary && job.summary) {
        item = job.summary->next;
        if (job.summary->totals_written) {
            ++phase;
            history = true;
        }
    }
    if (history && job.history) item = job.history->next;
    if (job.build && part < 40) {
        const auto &work = *job.build;
        const auto &input = work.input;
        const uint64_t source = input.record_offset == UINT64_MAX ? 0 :
            input.record_offset - input.header->header_bytes + input.record_loaded;
        if (work.header_kind < 5) {
            part = 1 + work.header_kind;
            units = source;
        } else if (work.numeric_kind < 3) {
            part = 10 + work.numeric_kind;
            // Count partial reads as well as spool/output work. The source
            // offset belongs to the loaded record, not the next loop index.
            units = source + (work.producer ? work.producer->progress() : 0);
        } else {
            part = 20 + work.event_kind;
            units = work.next_record;
        }
        if (work.finished) {
            part = 30 + (work.cache_store ? work.cache_store->kind - 3 : 0);
            units = work.cache_store ? work.cache_store->written + work.cache_store->record : 0;
        }
    }
    if (job.request.action == Action::Days) units = job.listed_days;
    // Dataset revision (32), phase (8), session cursor (16), source stage (8).
    // Phases/stages reach 6/41; cursors include the catalog end sentinel.
    // Only an accepted dataset replacement advances the epoch, not a retry.
    return {dataset | (phase << 24) | (item << 8) | part, units};
}

void report_progress(const Job &job, aircannect::JobProgressPoint point, bool paused) {
    using Event = aircannect::JobProgressWatch::Event;
    const auto event = job.progress.observe(millis(), point, paused);
    if (job.diagnostics) job.max_idle_ms = std::max(job.max_idle_ms,
        std::max(job.progress.idle_ms(), job.progress.notice_ms()));
    if (event == Event::None) return;
    Log::logf(CAT_REPORT, event == Event::Resumed ? LOG_INFO : LOG_WARN,
        "EDF job=%lu %s %s day=%u wait=%s no_progress=%lus attempts=%lu\n",
        static_cast<unsigned long>(job.id), event == Event::Resumed ? "resumed" :
        event == Event::Stalled ? "stalled" : "still stalled", action_name(job.request.action), unsigned(job.request.day),
        job.wait_reason, static_cast<unsigned long>(job.progress.notice_ms() / 1000),
        static_cast<unsigned long>(job.progress.attempts()));
}

uint64_t maintenance_cursor(MaintenancePhase phase) {
    switch (phase) {
        case MaintenancePhase::Index: return index_scan.next;
        case MaintenancePhase::IndexGc: return (uint64_t(index_cleanup.shard) << 32) + index_cleanup.progress;
        case MaintenancePhase::ArtifactGc: return (uint64_t(artifact_cleanup.next) << 32) +
            artifact_cleanup.grants_with_progress + artifact_cleanup.discovered;
        default: return 0;
    }
}

bool maintenance_suspended(MaintenancePhase phase) {
    if (phase != MaintenancePhase::IndexGc && phase != MaintenancePhase::ArtifactGc) return false;
    if (phase == MaintenancePhase::ArtifactGc && !space_cleanup.pending && closed_session_pending()) return true;
    if (__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) || foreground_wait()) return true;
    // GC is idle work: queued/running reports intentionally own this worker.
    // Artifact GC also preserves retained result pins until their release.
    if (xSemaphoreTake(mutex, 0) != pdTRUE) return true;
    bool pinned = false;
    for (const auto &job : jobs)
        if (job.state == JobState::Queued || job.state == JobState::Running ||
            (phase == MaintenancePhase::ArtifactGc && job.state != JobState::Free && !evictable(job))) pinned = true;
    unlock_jobs();
    return pinned;
}

void observe_maintenance_progress(MaintenanceProgress &work, bool retained = false, bool complete = false,
                                  const SdStorage::IoEvent *io_event = nullptr) {
    if (!work.active) return;
    const bool readers = io_event ? *io_event == SdStorage::IoEvent::WaitingForReader :
        SdStorage::waiting_for_readers() || maintenance_suspended(work.phase);
    const bool paused = TaskCoordination::runtime.activity().background_paused() || !AirSenseState::local_background_allowed() ||
        !SdStorage::local_access_allowed() || readers ||
        (work.phase == MaintenancePhase::ArtifactGc && !strcmp(work.wait_reason, "catalog_not_ready"));
    const uint64_t cursor = maintenance_cursor(work.phase);
    if (!retained && cursor != work.cursor) { work.cursor = cursor; work.steps = 0; }
    using Event = aircannect::JobProgressWatch::Event;
    const auto event = retained ? work.watch.check(millis(), paused) :
        work.watch.observe(millis(), complete ? aircannect::JobProgressPoint{UINT64_MAX, 0} :
            aircannect::JobProgressPoint{work.cursor, work.steps}, paused);
    if (event != Event::None) {
        const char *phase = work.phase == MaintenancePhase::Index ? "index" :
            work.phase == MaintenancePhase::IndexGc ? "index_gc" : "artifact_gc";
        Log::logf(CAT_REPORT, event == Event::Resumed ? LOG_INFO : LOG_WARN,
            "EDF maintenance %s phase=%s wait=%s no_progress=%lus attempts=%lu\n",
            event == Event::Resumed ? "resumed" : event == Event::Stalled ? "stalled" : "still stalled", phase,
            work.wait_reason, static_cast<unsigned long>(work.watch.notice_ms() / 1000),
            static_cast<unsigned long>(work.watch.attempts()));
    }
    if (complete) work.active = false;
}

void observe_report_jobs(bool force, bool retained, const Job *io_job, const SdStorage::IoEvent *io_event) {
    static uint32_t observed_ms = 0;
    const uint32_t now = millis();
    if (!force && uint32_t(now - observed_ms) < 250) return;
    observed_ms = now;
    if (index_ready && backfill_enabled && ordered_days &&
        (backfill_before || backfill_period < sizeof(PERIODS) / sizeof(PERIODS[0]))) {
        auto &inv = build_inventory;
        uint32_t unused;
        if (backfill_log.sample(now, inv.built, unused)) {
            if (inv.cursor || inv.unknown || !inv.revision)
                Log::logf(CAT_REPORT, LOG_INFO, "report build inventory pending remaining_min=%u built=%u\n",
                          inv.missing, inv.built);
            else if (!inv.build_us)
                Log::logf(CAT_REPORT, LOG_INFO, "report build remaining=%u built=0 eta_s=unknown\n", inv.missing);
            else
                Log::logf(CAT_REPORT, LOG_INFO, "report build remaining=%u built=%u rate=%u nights/h eta_s=%lu\n",
                    inv.missing, inv.built, unsigned(uint64_t(inv.built) * 3600000000ull / inv.build_us),
                    (unsigned long)(inv.build_us / inv.built * inv.missing / 1000000));
        }
    }
    // The exact SD wait belongs to this caller; other queued work uses the
    // admission hint without masking an unrelated operation's stalled I/O.
    for (auto &work : maintenance_progress)
        observe_maintenance_progress(work, true, false, !io_job && &work == maintenance_io ? io_event : nullptr);
    const bool paused = !AirSenseState::local_background_allowed() || !SdStorage::local_access_allowed();
    const bool readers = SdStorage::waiting_for_readers();
    if (xSemaphoreTake(mutex, retained ? 0 : portMAX_DELAY) != pdTRUE) return;
    for (const auto &job : jobs) {
        if (job.cancelled || (job.state != JobState::Queued && job.state != JobState::Running)) continue;
        const bool reader_wait = io_event && &job == io_job ? *io_event == SdStorage::IoEvent::WaitingForReader : readers;
        report_progress(job, !retained && job.state == JobState::Running ? report_progress_point(job) :
            aircannect::JobProgressPoint{}, paused || reader_wait || (job.background && TaskCoordination::runtime.activity().background_paused()));
    }
    unlock_jobs();
}

void observe_report_io(void *context, SdStorage::IoEvent event, const char *path) {
    auto *job = static_cast<Job *>(context);
    auto *work = job ? nullptr : maintenance_io;
    if (event == SdStorage::IoEvent::BeforeWrite) {
        // The callback runs on this worker before even a failed write attempt.
        // Root documents have no day; their changed anchors enter the proof key.
        const char *date_path = Paths::day_from_path(path);
        if (date_path) {
            char date[9]; memcpy(date, date_path, 8); date[8] = 0;
            uint16_t day;
            if (catalog_day(date, day)) {
                if (cleanup_snapshot.phase < CleanupSnapshot::Loaded) {
                    cleanup_snapshot.disabled = true;
                    clear_cleanup_proofs();
                }
                forget_day_graph(day);
                cleanup_proof(day, nullptr);
                cleanup_due.add(day);
                ++cleanup_write_revision;
            }
        }
        return;
    }
    if (event == SdStorage::IoEvent::Complete) {
        if (work && work->observing) {
            ++work->steps;
            observe_maintenance_progress(*work);
        }
        return;
    }
    const char *previous = job ? job->wait_reason : work ? work->wait_reason : nullptr;
    const char *reason = event == SdStorage::IoEvent::WaitingForReader ? "sd_reader_wait" :
        path ? "sd_write_wait" : "sd_io_wait";
    if (job) job->wait_reason = reason;
    else if (work) work->wait_reason = reason;
    // Close/destruction callbacks can observe a half-reset input or producer.
    // Only age retained high-water marks while a filesystem request is pending.
    observe_report_jobs(true, true, job, &event);
    if (job) job->wait_reason = previous;
    else if (work) work->wait_reason = previous;
}

bool history_json(const SdStorage::Session &session, Job &job) {
    constexpr size_t DAYS = HistoryWork::DAYS, METRICS = DailyValues::metric_count;
    const uint16_t last = last_day(job.request, session.report_before()), first = history_first(last);
    if (!job.history) {
        job.history.reset(new (std::nothrow) HistoryWork);
        if (!job.history) return false;
        for (size_t d = 0; d < DAYS; ++d) {
            job.history->cached[d] = cached_day(first + d, job.history->days[d], true);
            job.history->complete &= job.history->days[d].ready;
        }
    }
    auto &work = job.history;
    auto &complete = work->complete;
    for (size_t &i = work->next; i < index_count; ++i) {
        const auto &entry = index[i];
        if (entry.absent || !selected(entry, first, last) || entry.day - first >= DAYS) continue;
        if (work->cached[entry.day - first]) continue;
        if (aborted(&job, session)) return false;
        auto &day = work->days[entry.day - first];
        day.present = true;
        auto &header = work->header;
        if (!cached_summary_header(session, entry, header) &&
            (session.report_before() || !build_summary_header(session, job, entry, header))) {
            if (aborted(&job, session)) return false;
            job.accepted_issue.capture(job);
            day.ready = complete = false;
            continue;
        }
        day.add(header);
    }
    if (aborted(&job, session, false)) return false;
    for (size_t d = 0; d < DAYS; ++d)
        if (!work->cached[d]) remember_day(first + d, work->days[d]);
    job.body.print(",\"history\":{\"first_day\":%u,\"last_day\":%u,\"complete\":%s,\"metrics\":[",
                   first, last, complete ? "true" : "false");
    for (size_t m = 0; m < METRICS; ++m) {
        double sum = 0;
        unsigned count = 0;
        for (size_t d = DAYS - 8; d < DAYS - 1; ++d) {
            const double value = work->days[d].value(m);
            if (std::isfinite(value)) { sum += value; ++count; }
        }
        const double current = work->days[DAYS - 1].value(m);
        job.body.print("%s{\"id\":\"%s\",\"baseline_count\":%u,\"baseline\":", m ? "," : "", DailyValues::metrics[m], count);
        if (count) job.body.print("%.10g", sum / count); else job.body.print("null");
        job.body.print(",\"delta\":");
        if (count && std::isfinite(current)) job.body.print("%.10g", current - sum / count);
        else job.body.print("null");
        job.body.print(",\"points\":[");
        for (size_t d = 0; d < DAYS; ++d) {
            const double value = work->days[d].value(m);
            if (d) job.body.print(",");
            if (std::isfinite(value)) job.body.print("%.10g", value); else job.body.print("null");
        }
        job.body.print("]}");
    }
    job.body.print("]}");
    job.history.reset();
    return job.body.good();
}

bool window_events(const SdStorage::Session &session, const Job &job,
                   const IndexedSession &entry, const CacheHeader &header,
                   int64_t from, int64_t to, Payload &out, bool &comma, bool &truncated,
                   uint32_t &next, CsrPairing &csr, SdStorage::Reader &reader, const Event *events) {
    if (truncated) return true;
    auto append = [&](const Event &event, const char *type = nullptr) {
        const bool intersects = type ?
            event.time_ms > from && event.time_ms - event.duration_ms < to :
            event.duration_ms > 0 ?
            event.time_ms >= from && event.time_ms - event.duration_ms < to :
            event.time_ms >= from && event.time_ms < to;
        if (event.kind == ReportEdf::EventKind::Unknown || !intersects)
            return;
        if (out.length() > MAX_BODY / 4 - 256) { truncated = true; return; }
        append_event(out, event, comma, type);
    };
    // Pair before viewport filtering, retaining only one pending start per
    // session. A repeated start leaves the preceding boundary unmatched.
    auto consume = [&](const Event &event) {
        csr.consume(event, [&](const Event &value, bool paired) { append(value, paired ? "csr" : nullptr); });
    };
    if (!header.events || events) {
        while (next < header.events) {
            if (aborted(&job, session)) return false;
            consume(events[next++]);
            if (truncated) return out.good();
        }
        if (csr.active) append(csr.start);
        return out.good();
    }
    char path[96];
    cache_path(entry, "stats", path);
    if ((reader || reader.open(session, path)) && reader.size() == header.bytes &&
        reader.seek(sizeof(header) + packed_bytes(header) + uint64_t(next) * sizeof(Event))) {
        Event block[32];
        for (uint32_t &n = next; n < header.events;) {
            const size_t take = std::min<uint32_t>(32, header.events - n);
            if (aborted(&job, session) || reader.read(reinterpret_cast<uint8_t *>(block),
                take * sizeof(Event)) != take * sizeof(Event)) return false;
            for (size_t i = 0; i < take; ++i) consume(block[i]);
            if (truncated) return out.good();
            n += take;
        }
        if (csr.active) append(csr.start);
        return out.good();
    }
    reader.close();
    // Without a usable cache, replay the small annotation fallback as one
    // bounded output. The caller never appends it to an earlier partial pass.
    next = 0;
    csr = {};
    comma = false;
    out.clear();
    out.print("{\"events\":[");
    // Failed derived-cache persistence is not permission to truncate a late
    // viewport. Read the small annotation sources, never unrelated histograms.
    Input input(session, job);
    for (uint8_t kind : {uint8_t(3), uint8_t(4)}) {
        if (!(entry.key.present & (1u << kind))) continue;
        if (!input.open(session, entry, kind)) return false;
        for (uint32_t i = 0; i < input.header->records; ++i) {
            Event event;
            if (!read_event(input, i, event)) return false;
            consume(event);
            if (truncated) return out.good();
        }
        input.file.close();
    }
    if (csr.active) append(csr.start);
    return out.good();
}

void error_body(Job &job, int code, const char *error) {
    job.body.~Payload();
    new (&job.body) Payload;
    job.code = code;
    job.error = error;
    job.body.print("{\"source\":\"edf\",\"error\":\"%s\"}", error);
}

struct WindowWork : ReportWork {
    static constexpr uint32_t SampleLimit = 32768;
    Input input;
    size_t session = 0;
    uint16_t pressure_session = UINT16_MAX;
    uint8_t kind = 0;
    uint32_t record = 0, samples = 0;
    bool started = false;
    // Stop encoding at the raw size. A final step can flush two repeats
    // and append a three-byte literal before we check the size again.
    uint8_t encoded[UINT8_MAX * 2 + 4];

    WindowWork(const SdStorage::Session &session, Job &job) : input(session, job) {}

    bool write_block(WindowOutput &out, const ReportEdf::RecordSamples &data, uint16_t ordinal,
                     uint8_t id, uint32_t slot, uint8_t count) {
        uint8_t block[8 + 16 + 32] = {};
        SdStorage::put_le16(block, ordinal);
        block[3] = count;
        SdStorage::put_le32(block + 4, record * data.signal->samples_per_record + slot);
        size_t header = 8;
        if (id == BRP_PRESSURE && ordinal != pressure_session) {
            // The BRP tile describes Flow only. Send the paired channel's
            // calibration once per session, including after a change of scale.
            ReportArtifact::put_double(block + 8, data.signal->physical_step());
            ReportArtifact::put_double(block + 16, data.signal->physical(0));
            header += 16;
            pressure_session = ordinal;
        }

        const size_t raw_bytes = count * 2;
        size_t used = 0;
        uint16_t previous = 0;
        unsigned repeats = 0;
        const auto flush = [&]() {
            if (repeats >= 3) {
                encoded[used++] = 0x81;
                encoded[used++] = repeats - 3;
            } else {
                for (unsigned i = 0; i < repeats; ++i) encoded[used++] = 0;
            }
            repeats = 0;
        };
        for (unsigned i = 0; i < count; ++i) {
            const auto sample = data.raw(slot + i);
            if (sample.valid) block[header + i / 8] |= 1u << (i % 8);
            if (used >= raw_bytes) continue;

            // AirCANnect delta8-RLE uses modulo-65536 differences, including
            // invalid words. Validity can also depend on a paired signal.
            const uint16_t value = sample.raw, delta = value - previous;
            if (i && !delta) {
                ++repeats;
                continue;
            }
            flush();
            if (i && uint16_t(delta + 126) <= 253) encoded[used++] = uint8_t(delta);
            else {
                if (i) encoded[used++] = 0x80;
                SdStorage::put_le16(encoded + used, value);
                used += 2;
            }
            previous = value;
        }
        flush();
        const bool compressed = used < raw_bytes;
        block[2] = compressed ? id | 0x80 : id;
        std::lock_guard<std::mutex> lock(out.growth);
        return out.bytes.write(block, header + (count + 7) / 8) &&
            out.bytes.write(compressed ? encoded : data.data + slot * 2, compressed ? used : raw_bytes);
    }

    bool write_samples(Job &job, const ReportEdf::RecordSamples &data, uint16_t ordinal,
                       uint8_t id, uint32_t first, uint32_t end) {
        if (end - first > SampleLimit - samples) {
            error_body(job, 413, "window_too_large");
            return false;
        }
        samples += end - first;
        for (uint32_t slot = first; slot < end;) {
            const uint8_t count = std::min<uint32_t>(end - slot, UINT8_MAX);
            if (!write_block(*job.output, data, ordinal, id, slot, count)) return false;
            slot += count;
        }
        return true;
    }

    void publish_record(Job &job) {
        if (!samples) return;
        // A joined reader starts at byte zero, including any earlier records.
        portENTER_CRITICAL(&status_mux);
        auto readers = job.streams;
        portEXIT_CRITICAL(&status_mux);
        if (!readers[0]) return;

        auto &out = *job.output;
        if (out.visible && out.bytes.length() - out.visible < 4096) return;
        out.visible = out.bytes.length();
        for (auto &reader : readers) WindowReader::send(reader, job.output);
    }
};

bool window_binary(const SdStorage::Session &session, Job &job) {
    const auto &request = job.request;
    if (!job.window) {
        uint8_t header[46] = {}, key[32];
        if (!dataset(session) || !sample_key(request.day, key))
            return note_issue(job, "publication_key");
        memcpy(header, "ABWIN002", 8);
        SdStorage::put_le16(header + 8, request.day);
        SdStorage::put_le32(header + 10, request.channels);
        memcpy(header + 14, key, sizeof(key));
        job.output.reset(new (std::nothrow) WindowOutput);
        if (!job.output) return note_issue(job, "window_alloc");
        if (!job.output->bytes.write(header, sizeof(header))) return false;
        job.window.reset(new (std::nothrow) WindowWork(session, job));
        if (!job.window) return note_issue(job, "window_alloc");
    }
    auto &work = *job.window;
    auto &input = work.input;
    auto range = sessions_between(request.day, request.day);
    // Pressure shares Flow's sample axis, even when requested on its own.
    const bool paired_pressure = request.channels & (1u << BRP_PRESSURE);
    std::array<uint16_t, 3> masks{};
    masks[0] = (request.channels & 1u) || paired_pressure;
    for (size_t c = 1; c <= CHANNEL_COUNT; ++c)
        masks[CHANNELS[c - 1].file] |= request.channels & (1u << c);
    const auto selected = [&](const IndexedSession &entry, size_t kind) {
        return masks[kind] && (entry.key.present & (1u << kind)) && !entry.samples[kind].outside(request);
    };
    // Overlapping recordings can require a 413 so the browser can split
    // the range. Find the last possible input using only the in-memory index.
    size_t last = range.size() * masks.size();
    while (last) {
        const auto ordinal = range.first[(last - 1) / masks.size()];
        if (selected(index[ordinal], (last - 1) % masks.size())) break;
        --last;
    }

    for (; work.session < range.size(); ++work.session, work.kind = 0) {
        const auto ordinal = range.first[work.session];
        const auto &entry = index[ordinal];
        for (; work.kind < entry.samples.size(); ++work.kind, work.started = false) {
            if (!selected(entry, work.kind)) continue;
            const auto mask = masks[work.kind];
            const bool pressure = !work.kind && paired_pressure;
            const bool final_input = work.session * masks.size() + work.kind + 1 == last;
            if (!input.open(session, entry, work.kind)) return false;
            const auto &h = *input.header;
            const uint64_t origin = h.start_seconds * 1000ull;
            const uint64_t us = input.record_us();
            const uint64_t from = request.from_ms > origin ? (request.from_ms - origin) * 1000 : 0;
            const uint64_t to = request.to_ms > origin ?
                std::min<uint64_t>((request.to_ms - origin) * 1000, us * h.records) : 0;
            if (from >= to) {
                input.file.close();
                continue;
            }
            if (!work.started) {
                work.record = from / us;
                work.started = true;
            }
            int signals[CHANNEL_COUNT + 1];
            for (size_t c = 0; c <= CHANNEL_COUNT; ++c)
                signals[c] = (mask & (1u << c)) ? ReportEdf::find_signal(h, c ? CHANNELS[c-1].signal : "Flow.40ms") : -1;
            const uint32_t stop = (to + us - 1) / us;
            for (; work.record < stop; ++work.record) {
                if (abandoned_window(job) || !input.load_record(work.record)) return false;
                const uint64_t begin = uint64_t(work.record) * us;
                for (size_t c = 0; c <= CHANNEL_COUNT; ++c) {
                    if (signals[c] < 0) continue;
                    ReportEdf::RecordSamples data;
                    if (!ReportEdf::record_samples(h, input.record, h.record_bytes, signals[c], data))
                        return note_issue(job, "source_record", input.path);
                    const uint32_t spr = data.signal->samples_per_record;
                    const uint32_t first = from > begin ? ((from - begin) * spr + us - 1) / us : 0;
                    const uint32_t end = (std::min(us, to - begin) * spr + us - 1) / us;
                    if (first >= end) continue;
                    if ((request.channels & (1u << c)) &&
                        !work.write_samples(job, data, ordinal, c, first, end)) return false;
                    if (pressure && data.pressure && us == uint64_t(spr) * 40000 &&
                        !strcmp(data.pressure->unit, "cmH2O")) {
                        const ReportEdf::RecordSamples paired{data.pressure, nullptr, data.paired, nullptr};
                        if (!work.write_samples(job, paired, ordinal, BRP_PRESSURE, first, end)) return false;
                    }
                }
                // Every remaining sample occupies at least one EDF word.
                const auto remaining = uint64_t(stop - work.record - 1) * (h.record_bytes / 2);
                if (final_input && remaining <= WindowWork::SampleLimit - work.samples) work.publish_record(job);
            }
            input.file.close();
        }
    }
    return job.output->bytes.good();
}
Job::~Job() = default;

void clear_assembly(Job &job) {
    job.preparation.reset();
    job.summary.reset();
    job.history.reset();
    job.window.reset();
    job.accepted_issue = {};
}

bool deletion_inventory_current() {
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    return index_ready && !calendar_only && catalog.ready && catalog.generation == catalog_generation &&
        source_revision == EdfCatalog::Sources::revision() && EdfCatalog::Sources::fully_audited();
}

struct DayInventory {
    struct File {
        char name[64] = {};
        // Numeric bodies cache their source hash; documents cache their full SHA.
        uint8_t source[32] = {}, digest[32] = {};
        uint32_t bytes = 0;
        bool keep = false, discard = false, may_reference = false, opaque = false;
        uint16_t period = 0;
        bool replacement = false, empty_manifest = false, verified = false, mapped = false, current_reference = false, current_binding = false;
    };
    static_assert(sizeof(File) <= 144, "day inventory stays below its previous 176-byte entries");
    SdStorage::Session session;
    uint16_t day;
    char directory[96] = {};
    File *files = nullptr;
    size_t count = 0, capacity = 0, entry_offset = 0;
    bool foreign_entries = false, missing = false;

    DayInventory(const SdStorage::Session &session, uint16_t day) : session(session), day(day) {
        publication_prefix(day, directory);
        *strrchr(directory, '/') = 0;
    }
    ~DayInventory() { aircannect::Memory::free(files); }
    File *append() {
        if (count == capacity) {
            const size_t next = capacity ? capacity * 2 : 32;
            if (next > SIZE_MAX / sizeof(File)) return nullptr;
            auto *grown = static_cast<File *>(aircannect::Memory::realloc_large(files, next * sizeof(File), false));
            if (!grown) return nullptr;
            files = grown; capacity = next;
        }
        return new (files + count++) File;
    }
    void sort_files() {
        if (count > 1)
            std::sort(files, files + count, [](const File &a, const File &b) { return strcmp(a.name, b.name) < 0; });
    }
    template<class Active>
    bool inventory(Active active) {
        const char *path = directory;
        SdStorage::Reader reader;
        CleanupTrace::at("opendir", path);
        if (!reader.open(session, path, true)) {
            missing = reader.directory_missing();
            return missing;
        }
        SdStorage::Reader::Entry entry;
        bool end = false;
        const size_t resume = entry_offset;
        size_t position = 0;
        CleanupTrace::at("readdir", path);
        while (!end) {
            if ((position > resume || position == 0) && !active()) return false;
            if (resume && position <= resume && (!session.valid() || foreground_wait() ||
                __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE))) return false;
            if (!reader.next(entry, end)) return false;
            if (end) break;
            if (position++ < entry_offset) continue;
            entry_offset = position;
            const char *name = strrchr(entry.name, '/');
            name = name ? name + 1 : entry.name;
            // Old development shards and foreign directories are not this format.
            if (entry.directory || entry.size > UINT32_MAX || strlen(name) >= sizeof(File::name)) {
                foreign_entries = true; continue;
            }
            auto *added = append();
            if (!added) { --entry_offset; return !CleanupTrace::stopped("out_of_memory"); }
            auto &file = *added;
            snprintf(file.name, sizeof(file.name), "%s", name);
            file.bytes = entry.size;
        }
        reader.close();
        sort_files();
        entry_offset = 0;
        return true;
    }
    File *find(const char *name) {
        size_t lo = 0, hi = count;
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            if (strcmp(files[mid].name, name) < 0) lo = mid + 1; else hi = mid;
        }
        return lo < count && !strcmp(files[lo].name, name) ? files + lo : nullptr;
    }
    File *bind(const ReportArtifact::DayRecord &row, bool from_table = false) {
        using Row = ReportArtifact::DayRecord;
        char name[16];
        snprintf(name, sizeof(name), "%08lx.%s", static_cast<unsigned long>(row.alias),
            row.kind == Row::DocumentRow ? "abp" : "abt");
        auto *file = from_table ? append() : find(name);
        if (from_table && file) {
            strcpy(file->name, name);
            file->bytes = row.bytes;
        }
        if (!file || file->bytes != row.bytes) return nullptr;
        if (file->mapped && memcmp(file->digest, row.digest, sizeof(file->digest))) return nullptr;
        memcpy(file->digest, row.digest, sizeof(file->digest));
        file->mapped = true;
        return file;
    }
    bool content(const uint8_t digest[32], uint32_t bytes, bool document, bool keep, bool http = false) {
        for (size_t i = 0; i < count; ++i) {
            auto &file = files[i];
            const char *extension = strrchr(file.name, '.');
            if (!file.mapped || file.bytes != bytes || !extension ||
                strcmp(extension, document ? ".abp" : ".abt") || memcmp(file.digest, digest, 32)) continue;
            if (http && !file.keep) cleanup_after_result.add(day);
            file.keep |= keep;
            file.discard |= !keep;
            return true;
        }
        return !keep;
    }
    bool reference(JsonObjectConst value, bool document, bool keep, bool http = false) {
        const char *date = value["day"], *text = value["digest"];
        uint16_t parsed;
        uint8_t digest[32]; size_t decoded;
        return date && catalog_day(date, parsed) && parsed == day &&
            aircannect::sha256_text_valid(text) && value["bytes"].is<uint32_t>() &&
            aircannect::hex_decode(text, 64, digest, sizeof(digest), decoded) &&
            content(digest, value["bytes"], document, keep, http);
    }
    bool references(JsonObjectConst root, bool keep, bool http = false) {
        for (JsonObjectConst item : root["artifacts"].as<JsonArrayConst>())
            if (!reference(item, false, keep, http)) return false;
        for (JsonObjectConst item : root["event_groups"].as<JsonArrayConst>())
            if (!reference(item, true, keep, http) || !reference(item["histogram"], true, keep, http)) return false;
        return true;
    }

    // Match the previously published digests against the table and one
    // directory listing. A missing file still needs ordinary preparation.
    bool available(Job &job, const char *prefix, JsonObjectConst root) {
        if (!inventory([&] { return !aborted(&job, session); }) || missing || foreign_entries) return false;
        for (const auto i : sessions_between(day, day)) {
            char path[96];
            cache_path(index[i], "stats", path);
            auto *stats = find(strrchr(path, '/') + 1);
            if (!stats || stats->bytes < sizeof(CacheHeader)) return false;
            stats->keep = true;
        }
        using Row = ReportArtifact::DayRecord;
        const auto state = ReportArtifact::day_records(session, prefix, [](const Row &row, void *ctx) {
            if (row.tag == Row::Generic || (row.flags & Row::Refused)) return false;
            auto *file = static_cast<DayInventory *>(ctx)->bind(row);
            if (!file) return false;
            file->current_binding |= !(row.flags & Row::Retired);
            return true;
        }, this);
        if (state != ReportArtifact::Lookup::Ready) return false;
        // Even after a cold GC skip, account for the entire directory now.
        // Retired aliases can be collected but cannot supply a missing input.
        for (size_t i = 0; i < count; ++i) {
            auto &file = files[i];
            if (!file.mapped && !file.keep && strcmp(file.name, "daytab0.bin") && strcmp(file.name, "daytab1.bin"))
                return false;
            file.mapped = file.current_binding;
        }
        return references(root, true);
    }
};

bool night_format(JsonObjectConst root) {
    return root.size() == 11 && root["histogram_format"] == 2 && root["tile_format"] == 2;
}

// These sections are emitted in order by prepare_day. Keep the original
// numeric text, including full-precision leak scales and session times.
struct ManifestSections {
    const char *artifacts, *summary;
    bool locate(const char *text) {
        constexpr char begin[] = "\"artifacts\":[";
        const auto *start = strstr(text, begin);
        if (!start) return false;
        artifacts = start + sizeof(begin) - 1;
        summary = strstr(artifacts, ",\"summary\":");
        return summary != nullptr;
    }
};

__attribute__((noinline)) bool refresh_str_summary(const SdStorage::Session &session, Job &job, uint16_t day,
                                                   const char *manifest, const CachedPublication &previous,
                                                   ReportArtifact::Document &head) {
    Payload saved;
    if (previous.state != ReportArtifact::Lookup::Ready ||
        memcmp(head.digest, previous.digest, sizeof(head.digest)) ||
        !ReportArtifact::document_read(session, manifest, head, saved, previous.key, false)) return false;

    aircannect::JsonAllocator allocator(false);
    JsonDocument json(&allocator);
    if (deserializeJson(json, saved.c_str(), saved.length())) return false;
    const auto root = json.as<JsonObjectConst>();
    const auto summary = root["summary"].as<JsonObjectConst>();
    const auto channels = summary["channels"].as<JsonArrayConst>();
    const auto sessions = sessions_between(day, day).size();
    char identity[65];
    aircannect::hex_encode(previous.key, sizeof(previous.key), identity, sizeof(identity), aircannect::HexCase::Lower);
    if (!night_format(root) || root["day"] != day || root["dataset"] != dataset_id || root["identity"] != identity ||
        !root["artifacts"].is<JsonArrayConst>() || !root["event_groups"].is<JsonArrayConst>() ||
        root["event_groups"].size() != sessions || summary["view"] != "day" || summary["day"] != day ||
        !summary["partial"].is<bool>() || summary["partial"] != false || summary["session_count"] != sessions ||
        !summary["sessions"].is<JsonArrayConst>() || summary["sessions"].size() != sessions || channels.size() != CHANNEL_COUNT ||
        !DayInventory(session, day).available(job, manifest, root)) return false;

    ManifestSections parts;
    if (!parts.locate(saved.c_str())) return false;
    const char *view = strstr(parts.summary, "\"view\":\"day\",");
    const char *at = view ? strstr(view, "\"channels\":[") : nullptr;
    if (!at) return false;
    at += strlen("\"channels\":[");
    HistoricalStr str(session, job);
    if (!str.load_summary(day)) {
        if (aborted(&job, session)) return false;
        return note_issue(job, "str_read", "/STR.edf");
    }
    auto &body = job.body;
    body.append(parts.artifacts, parts.summary - parts.artifacts);
    body.print(",\"summary\":");
    start_json(body, revision() + 1, job.data_revision);
    body.append(view, at - view);
    size_t c = 0;
    for (JsonObjectConst item : channels) {
        // Channel descriptors are flat objects with fixed labels and units.
        const auto *end = strchr(at, '}');
        if (!end || item["id"] != CHANNELS[c].id) return false;
        if (item["source"] == "edf") body.append(at, end + 1 - at);
        else if (item["source"] == "str" || item["source"] == "") str.channel_json(body, c, false, {}, 0);
        else return false;
        at = end + 1;
        ++c;
    }
    if (*at != ']') return false;
    body.print("]");
    str.settings_json(body, day);
    return body.print("}}") && body.good();
}

struct DayCleanup : DayInventory {
    enum Phase { Inventory, Initialize, Sources, Heads, References, Documents, Prune, RemoveHeads, RemoveBodies, Done };
    Phase phase = Inventory;
    size_t cursor = 0, sources = 0, source_count = 0;
    uint8_t *coverage = nullptr;
    aircannect::LargeTextBuffer partial_document{MAX_BODY, 0};
    int source_kind = -1;
    bool current_checked = false, orphan = false, manifests_only = false;
    bool protect_graph = false, protect_tables = false;
    ReportArtifact::Document current;
    ReportArtifact::DayPrune table_prune;
    ReportArtifact::DayRead table_read;
    ReportArtifact::DayTables tables;
    uint8_t references_key[32] = {};
    bool compared = false;
    uint32_t removed = 0;
    uint64_t removed_bytes = 0;

    void advance(Phase next) { phase = next; cursor = 0; }
    uint32_t epoch = __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE);
    using DayInventory::DayInventory;
    ~DayCleanup() { aircannect::Memory::free(coverage); }
    bool active() const {
        if (cleanup_cancelled(const_cast<SdStorage::Session *>(&session))) return false;
        if (epoch != __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE))
            return !CleanupTrace::stopped("foreground");
        return true;
    }
    bool read(const File &file, uint8_t *out, size_t length) {
        char path[224]; snprintf(path, sizeof(path), "%s/%s", directory, file.name);
        SdStorage::Reader reader;
        CleanupTrace::at("open", path);
        if (!active() || length > file.bytes || !reader.open(session, path)) return false;
        CleanupTrace::at("read", path);
        return reader.size() == file.bytes && reader.read(out, length) == length;
    }
    const IndexedSession *source(const char *name, uint16_t source_day = 0) const {
        if (strlen(name) < 15 || (name[15] && name[15] != '.' && name[15] != '_')) return nullptr;
        if (!source_day) source_day = day;
        for (uint16_t i : sessions_between(source_day, source_day))
            if (!strncmp(index[i].entry.file_prefix, name, 15)) return index + i;
        return nullptr;
    }
    // Recognize only filenames produced by the known cache/producer versions.
    // An unknown session or future suffix is preserved, not guessed away.
    bool obsolete(const File &file, bool whole_day = false) const {
        const auto *entry = whole_day ? nullptr : source(file.name);
        if (whole_day) {
            if (!strcmp(file.name, "daytab0.bin") || !strcmp(file.name, "daytab1.bin")) return true;
            if (strlen(file.name) == 12 && strspn(file.name, "0123456789abcdef") == 8)
                return !strcmp(file.name + 8, ".abt") || !strcmp(file.name + 8, ".abp");
            if (!EdfSessionName::has_prefix(file.name)) return false;
        } else if (!entry) return false;
        const char *tail = file.name + 15;
        int kind = -1;
        if (*tail == '_') {
            for (int k = 0; k < 3; ++k) if (!strncmp(tail + 1, SUFFIXES[k], 3) && tail[4] == '.') kind = k;
            if (kind < 0 || (!whole_day && !(entry->key.present & (1u << kind)))) return false;
            tail += 4;
        }
        uint32_t generation = 0;
        if (!strncmp(tail, ".g", 2)) {
            const char *digits = tail + 2, *end = digits;
            while (*end >= '0' && *end <= '9') ++end;
            if (end == digits || *end != '.' || end - digits > 10) return false;
            uint64_t value = 0;
            for (const char *p = digits; p != end; ++p) value = value * 10 + unsigned(*p - '0');
            if (value > UINT32_MAX) return false;
            generation = value; tail = end;
        }
        if (kind < 0) {
            if (!strcmp(tail, ".stats.part")) return true;
            if (!strcmp(tail, ".stats")) return whole_day || generation != rebuild_generation;
            return false;
        }
        return !strcmp(tail, ".tiles.part");
    }
    static bool night_row(const ReportArtifact::DayRecord &row) {
        using Row = ReportArtifact::DayRecord;
        return row.kind == Row::DocumentRow && row.tag == Row::Day && !(row.flags & Row::Refused);
    }
    // Both banks can name the same body. During a manifest-only pass the
    // table supplies its name and size instead of a second directory scan.
    bool merge_aliases() {
        sort_files();
        size_t used = 0;
        for (size_t i = 0; i < count; ++i) {
            const auto &file = files[i];
            if (!used || strcmp(files[used - 1].name, file.name)) {
                files[used++] = file;
                continue;
            }
            auto &previous = files[used - 1];
            if (previous.bytes != file.bytes || previous.may_reference != file.may_reference ||
                memcmp(previous.digest, file.digest, sizeof(file.digest))) return false;
            previous.keep |= file.keep;
            previous.current_binding |= file.current_binding;
        }
        count = used;
        return true;
    }
    bool same_references(const char *text) {
        ManifestSections parts;
        uint8_t key[32];
        if (!parts.locate(text) || !ReportArtifact::fingerprint(reinterpret_cast<const uint8_t *>(parts.artifacts),
            parts.summary - parts.artifacts, key)) return false;
        if (compared) return !memcmp(references_key, key, sizeof(key));
        memcpy(references_key, key, sizeof(key));
        compared = true;
        return true;
    }
    ReportArtifact::Lookup metadata(const ReportArtifact::DayRecord &row) {
        using Row = ReportArtifact::DayRecord;
        using ReportArtifact::Lookup;
        auto *file = bind(row, manifests_only);
        if (!file) return Lookup::Invalid;
        if (manifests_only && !night_row(row)) {
            file->keep = true;
            return Lookup::Ready;
        }
        if (row.kind == Row::DocumentRow && !(row.flags & Row::Refused) &&
            row.tag != Row::Events && row.tag != Row::Histograms) file->may_reference = true;
        if (row.kind == Row::TileRow) {
            if (file->verified && memcmp(file->source, row.source, sizeof(file->source))) return Lookup::Invalid;
            if (!file->verified) {
                char logical[96]; publication_prefix(day, logical);
                ReportArtifact::Publication publication;
                publication.alias = row.alias; publication.bytes = row.bytes;
                memcpy(publication.digest, row.digest, sizeof(publication.digest));
                memcpy(publication.source, row.source, sizeof(publication.source));
                const auto checked = ReportArtifact::validate_content(session, logical, publication);
                if (checked != Lookup::Ready) return checked;
                memcpy(file->source, row.source, sizeof(file->source));
                file->verified = true;
            }
        }
        char prefix[96];
        if (!ReportArtifact::day_record_prefix(directory, row, prefix)) {
            file->keep = true; // Unknown logical families are never collected.
            return Lookup::Ready;
        }
        const char *base = strrchr(prefix, '/') + 1;
        bool discard = false;
        if (row.kind == Row::DocumentRow) {
            discard = source_count && ((row.flags & Row::Refused) ||
                ((row.tag == Row::Events || row.tag == Row::Histograms) &&
                 source(base) && row.name_generation != rebuild_generation));
            if (row.tag == Row::Day && !(row.flags & (Row::Retired | Row::Refused))) {
                Request request; request.day = day;
                uint8_t expected[32];
                if ((!source_count || (publication_key(request, expected) && !memcmp(expected, row.key, 32))) &&
                    (!current.bytes || row.generation > current.generation)) {
                    current.bytes = row.bytes; current.alias = row.alias; current.generation = row.generation;
                    memcpy(current.digest, row.digest, 32); memcpy(current.key, row.key, 32);
                }
            }
            if (row.tag == Row::Period && !(row.flags & Row::Retired)) {
                Request request; request.view = View::Period; request.day = day;
                request.period = row.clock;
                uint8_t key[32];
                if (row.clock <= UINT16_MAX && valid(request) && publication_key(request, key) &&
                    !memcmp(row.key, key, sizeof(key))) {
                    file->period = request.period;
                    file->replacement = true;
                }
            }
        } else {
            const auto *entry = source(base);
            if (entry && row.tag >= Row::Brp && row.tag <= Row::Sad) {
                const unsigned kind = row.tag - Row::Brp;
                char current[96]; uint8_t key[32];
                if ((entry->key.present & (1u << kind)) && !artifact_identity(*entry, kind, current, key))
                    return Lookup::Failed;
                discard = row.name_generation != rebuild_generation ||
                    ((entry->key.present & (1u << kind)) && memcmp(row.key, key, sizeof(key)));
                if (!discard && !(row.flags & Row::Retired) && (entry->key.present & (1u << kind))) {
                    size_t rank = 0;
                    for (uint16_t i : sessions_between(day, day)) {
                        if (index + i == entry) break;
                        ++rank;
                    }
                    if (rank >= source_count) return Lookup::Invalid;
                    const size_t bit = rank * 3 + kind;
                    coverage[bit / 8] |= uint8_t(1u << (bit % 8));
                    file->current_reference = true;
                }
            }
        }
        file->discard |= discard || (row.flags & Row::Retired);
        file->keep |= !discard && !(row.flags & Row::Retired);
        file->current_binding |= !discard && !(row.flags & Row::Retired);
        return Lookup::Ready;
    }
    bool read_document(const File &file, ReportArtifact::Document &document) {
        char prefix[96]; publication_prefix(day, prefix);
        uint32_t alias;
        if (!aircannect::parse_hex(file.name, 8, alias)) return false;
        document.alias = alias;
        if (!file.mapped)
            return ReportArtifact::day_document_candidate(session, prefix, alias, file.bytes,
                document, partial_document, cleanup_cancelled, &session, true) == ReportArtifact::Lookup::Ready;
        memcpy(document.digest, file.digest, sizeof(document.digest));
        return ReportArtifact::document_read(session, prefix, document, partial_document,
            nullptr, false, cleanup_cancelled, &session, true);
    }
    void preserve_unknown(File &file, bool manifest = false) {
        file.keep = file.opaque = true;
        // A manifest can reach any body. A leaf may have its only binding
        // in the older bank, which a rewrite from the newer bank would lose.
        protect_graph |= manifest || file.may_reference;
        protect_tables |= protect_graph || (file.mapped && !file.current_binding);
    }
    bool covered(JsonObjectConst summary, bool period = false) const {
        if (!summary["sessions"].is<JsonArrayConst>() || !summary["partial"].is<bool>() || summary["partial"].as<bool>()) return false;
        for (JsonObjectConst item : summary["sessions"].as<JsonArrayConst>()) {
            const char *prefix = item["prefix"];
            const uint16_t source_day = period ? item["day"].as<uint16_t>() : day;
            if (!prefix || strlen(prefix) != 15 || !source_day) return false;
            const auto *entry = source(prefix, source_day);
            if (!entry || !(entry->key.present & 7)) return false;
        }
        return true;
    }
    bool covered_manifest(JsonObjectConst manifest) const {
        const auto summary = manifest["summary"].as<JsonObjectConst>();
        if (!covered(summary)) return false;
        for (JsonObjectConst artifact : manifest["artifacts"].as<JsonArrayConst>()) {
            const IndexedSession *entry = nullptr;
            for (JsonObjectConst item : summary["sessions"].as<JsonArrayConst>())
                if (item["id"] == artifact["session"]) entry = source(item["prefix"]);
            int kind = -1;
            for (int k = 0; k < 3; ++k) if (artifact["kind"] == SUFFIXES[k]) kind = k;
            if (!entry || kind < 0 || !(entry->key.present & (1u << kind))) return false;
        }
        return true;
    }
    template<class Visit>
    static bool retained(Action action, uint16_t day, Visit visit) {
        for (auto &job : jobs) {
            xSemaphoreTake(mutex, portMAX_DELAY);

            const bool use = job.state == JobState::Complete && job.code == 200 &&
                job.request.action == action && (!day || last_day(job.request) == day) &&
                job.data_revision == artifact_cleanup.data &&
                !artifact_cleanup.rescan && job.files_revision == artifact_cleanup.files;
            if (use) job.gc_pin = true;
            unlock_jobs();
            if (!use) continue;
            const bool ok = visit(job.body);
            job.gc_pin = false;
            if (!ok) return false;
        }
        return true;
    }
    ReportArtifact::Lookup collect() {
        using ReportArtifact::Lookup;
        char prefix[96];
        publication_prefix(day, prefix);
        if (manifests_only && phase == Inventory) tables.take(str_tables, prefix);
        ReportArtifact::DayTables::Scope scope(manifests_only ? &tables : nullptr);
        if (phase == Inventory) {
            if (!manifests_only && !inventory([&] { return active(); })) return Lookup::Failed;
            if (missing) return Lookup::Ready;
            advance(Initialize);
        }
        if (orphan && phase == Initialize) {
            if (!retained(Action::Prepare, day, [](const Payload &) { return false; })) return Lookup::Failed;
            for (size_t i = 0; i < count; ++i) {
                files[i].discard = obsolete(files[i], true);
                foreign_entries |= !files[i].discard;
            }
            advance(RemoveHeads);
        }
        if (phase == Initialize) {
            source_count = sessions_between(day, day).size();
            if (source_count > MAX_SESSION_COUNT) return Lookup::Invalid;
            if (source_count && !manifests_only) {
                const size_t bytes = (source_count * 3 + 7) / 8;
                coverage = static_cast<uint8_t *>(aircannect::Memory::alloc_large(bytes, false));
                if (!coverage) return Lookup::Failed;
                memset(coverage, 0, bytes);
            }
            advance(Heads);
        }
        // Heads and references are parsed once before any deletion. Retained
        // manifests may still reference bodies whose named heads are obsolete.
        if (phase == Heads) {
            struct Walk { DayCleanup *owner; bool invalid = false; } walk{this};
            const auto state = ReportArtifact::day_records(session, prefix,
                [](const ReportArtifact::DayRecord &row, void *context) {
                    auto &walk = *static_cast<Walk *>(context);
                    if (!walk.owner->active()) return false;
                    const auto checked = walk.owner->metadata(row);
                    if (checked != ReportArtifact::Lookup::Ready) {
                        walk.invalid = checked != ReportArtifact::Lookup::Failed;
                        return false;
                    }
                    ++walk.owner->cursor;
                    return true;
                }, &walk, [](void *context) { return !static_cast<Walk *>(context)->owner->active(); }, &table_read);
            if (state != Lookup::Ready)
                return walk.invalid || state == Lookup::Invalid || state == Lookup::Missing ? Lookup::Invalid : Lookup::Failed;
            table_read.~DayRead();
            new (&table_read) ReportArtifact::DayRead;
            if (manifests_only && !merge_aliases()) return Lookup::Invalid;
            advance(References);
        }
        if (phase == References) {
            // Recognize source-owned scratch and obsolete cache namespaces.
            for (auto &i = cursor; !manifests_only && i < count; ++i) {
                if (!active()) return Lookup::Failed;
                auto &file = files[i];
                file.discard |= source_count && obsolete(file);
                const size_t n = strlen(file.name);
                if (file.discard && n > 6 && !strcmp(file.name + n - 6, ".stats")) {
                    uint8_t header[20];
                    if (file.bytes < sizeof(header)) return Lookup::Invalid;
                    if (!read(file, header, sizeof(header))) return active() ? Lookup::Invalid : Lookup::Failed;
                    const auto version = SdStorage::get_le32(header);
                    file.discard = version == STATS_CACHE_VERSION &&
                        !memcmp(header + 12, "ABRPT01", 8) && SdStorage::get_le32(header + 8) == file.bytes;
                }
            }
            for (size_t at = 0; at < artifact_cleanup.anchors.length(); at += sizeof(CleanupAnchor)) {
                CleanupAnchor anchor; memcpy(&anchor, artifact_cleanup.anchors.c_str() + at, sizeof(anchor));
                if (anchor.day == day && !content(anchor.digest, anchor.bytes, true, true, true)) {
                    cleanup_after_result.add(day);
                    return Lookup::Invalid;
                }
            }
            if (!retained(Action::Prepare, day, [&](const Payload &payload) {
                aircannect::JsonAllocator allocator(false);
                JsonDocument json(&allocator);
                if (deserializeJson(json, payload.c_str(), payload.length())) return false;
                return references(json.as<JsonObjectConst>(), true, true);
            })) return Lookup::Failed;
            if (!current.bytes) return Lookup::Invalid;
            if (manifests_only) sources = source_count;
            advance(manifests_only ? Documents : Sources);
        }
        if (phase == Sources) {
            std::unique_ptr<CacheHeader> header(new (std::nothrow) CacheHeader);
            if (!header) return Lookup::Failed;
            for (auto &i = cursor; i < index_count; ++i) if (selected(index[i], day, day)) {
                if (!active()) return Lookup::Failed;
                if (source_kind < 0) {
                    char stats[96];
                    cache_path(index[i], "stats", stats);
                    CleanupTrace::at("summary_header", stats);
                    if (!(index[i].key.present & 7) || !cached_summary_header(session, index[i], *header) || header->partial)
                        return active() ? Lookup::Invalid : Lookup::Failed;
                    source_kind = 0;
                }
                for (auto &kind = source_kind; kind < 3; ++kind) if (index[i].key.present & (1u << kind)) {
                    if (!active()) return Lookup::Failed;
                    const size_t bit = sources * 3 + kind;
                    if (!(coverage[bit / 8] & uint8_t(1u << (bit % 8)))) return Lookup::Invalid;
                }
                source_kind = -1;
                ++sources;
            }
            aircannect::Memory::free(coverage);
            coverage = nullptr;
            advance(Documents);
        }
        if (phase == Documents) {
            for (auto &i = cursor; i < count; ++i) {
                if (!active()) return Lookup::Failed;
                auto &file = files[i];
                if (manifests_only && !file.may_reference) continue;
                if (strlen(file.name) == 12 && !strcmp(file.name + 8, ".abt") &&
                    strspn(file.name, "0123456789abcdef") == 8 && file.bytes >= ReportArtifact::HEADER_BYTES) {
                    if (file.verified) { file.discard = true; continue; }
                    uint8_t header[ReportArtifact::HEADER_BYTES];
                    if (!read(file, header, sizeof(header))) return Lookup::Failed;
                    const bool owned = !memcmp(header, "ABTILE02", 8) && SdStorage::get_le16(header + 8) == 2;
                    if (owned &&
                        SdStorage::get_le32(header + 12) == file.bytes) file.discard = true;
                    continue;
                }
                if (strlen(file.name) != 12 || strcmp(file.name + 8, ".abp") ||
                    strspn(file.name, "0123456789abcdef") != 8) continue;
                if (!file.mapped && (!file.bytes || file.bytes > MAX_BODY)) continue;
                if (file.bytes > MAX_BODY) return Lookup::Invalid;
                ReportArtifact::Document document;
                document.bytes = file.bytes;
                CleanupTrace::at("read_document", directory, file.name);
                if (!read_document(file, document)) return active() ? Lookup::Invalid : Lookup::Failed;
                aircannect::LargeTextBuffer body(MAX_BODY, 0);
                body.swap(partial_document);
                const auto *first = reinterpret_cast<const uint8_t *>(body.c_str());
                if (file.bytes >= 16 && !memcmp(first, "ABHIST02", 8) && SdStorage::get_le16(first + 8) == 2) {
                    if (SdStorage::get_le32(first + 12) != file.bytes) return Lookup::Invalid;
                    file.discard = true;
                    continue;
                }
                const bool manifest = file.bytes >= 16 && !memcmp(first, "{\"source\":\"edf\",", 16);
                if (!manifest && (file.bytes < 11 || memcmp(first, "{\"events\":[", 11))) {
                    bool refused = false;
                    for (const char *known : {"partial_source", "source_header", "artifact_lookup", "numeric_files_missing"})
                        refused |= file.bytes == strlen(known) && !memcmp(first, known, file.bytes);
                    if (refused) file.discard = true;
                    else preserve_unknown(file);
                    continue;
                }
                aircannect::JsonAllocator allocator(false);
                JsonDocument json(&allocator);
                const auto error = deserializeJson(json, body.c_str(), body.length());
                if (error) return error == DeserializationError::NoMemory ? Lookup::Failed : Lookup::Invalid;
                const auto root = json.as<JsonObjectConst>();
                // A former head can predate an EDF correction. Its retirement
                // may free other bodies, so restart with the entire graph.
                if (manifests_only && (!night_format(root) || !same_references(body.c_str()))) return Lookup::Invalid;
                if (root.size() == 1 && root["events"].is<JsonArrayConst>()) { file.discard = true; continue; }
                if (!manifest) { preserve_unknown(file); continue; }
                if (root["source"] != "edf" || !root["day"].is<uint16_t>() || root["day"].as<uint16_t>() != day) return Lookup::Invalid;
                if (!root["artifacts"].is<JsonArrayConst>()) {
                    const bool period_shape = root.size() == 21 && root["nights"].is<JsonArrayConst>();
                    if (period_shape && root["view"] == "period" && root["first_day"].is<uint16_t>() &&
                        root["last_day"].as<uint16_t>() == day && root["first_day"].as<uint16_t>() <= day) {
                        const unsigned period = day - root["first_day"].as<uint16_t>() + 1;
                        const bool complete = covered(root, true);
                        file.replacement &= complete && file.period == period;
                        file.period = period;
                        file.discard = complete;
                    } else preserve_unknown(file, true);
                    continue;
                }
                if (!night_format(root)) { preserve_unknown(file, true); continue; }
                if (!root["event_groups"].is<JsonArrayConst>() ||
                    !root["summary"].is<JsonObjectConst>() || root["dataset"] != dataset_id) return Lookup::Invalid;
                const bool replacement = !memcmp(document.digest, current.digest, 32);
                const bool covered = covered_manifest(root);
                file.empty_manifest = !sources && covered && !root["summary"]["sessions"].size() &&
                    root["summary"]["session_count"] == 0 && !root["artifacts"].size() && !root["event_groups"].size();
                if (replacement && (!covered || root["summary"]["sessions"].size() != sources ||
                    (!sources && !file.empty_manifest))) return Lookup::Invalid;
                current_checked |= replacement;
                file.keep |= replacement || !covered;
                file.discard = true;
                if (!references(root, file.keep)) return Lookup::Invalid;
            }
            if (!current_checked) return Lookup::Invalid;
            // Without source EDFs, an orphan tile or legacy file could be the
            // last copy. Only a recognized, unreferenced empty manifest can go.
            if (!sources) for (size_t i = 0; i < count; ++i) files[i].discard &= files[i].empty_manifest;
            for (size_t i = 0; i < count; ++i) if (files[i].period && files[i].discard) {
                bool replacement = false;
                for (size_t n = 0; n < count; ++n)
                    replacement |= files[n].period == files[i].period && files[n].replacement;
                files[i].discard = replacement;
            }
            advance(protect_tables ? RemoveHeads : Prune);
        }
        if (phase == Prune) {
            if (!active()) return Lookup::Failed;
            const bool pruned = ReportArtifact::day_prune(session, prefix,
                [](const ReportArtifact::DayRecord &row, void *context) {
                    auto &owner = *static_cast<DayCleanup *>(context);
                    if (owner.manifests_only && !night_row(row)) return true;
                    char name[16];
                    snprintf(name, sizeof(name), "%08lx.%s", static_cast<unsigned long>(row.alias),
                        row.kind == ReportArtifact::DayRecord::DocumentRow ? "abp" : "abt");
                    const auto *file = owner.find(name);
                    if (file && file->opaque) return true;
                    if (file && file->current_binding) {
                        if (row.flags & ReportArtifact::DayRecord::Retired) return false;
                        if (row.tag >= ReportArtifact::DayRecord::Events &&
                            row.name_generation != rebuild_generation) return false;
                    }
                    if (file && file->current_reference && row.kind == ReportArtifact::DayRecord::TileRow) {
                        // A current binding to this same immutable body preserves
                        // every digest reader; obsolete keys need no duplicate row.
                        if (row.name_generation != rebuild_generation) return false;
                        char logical[96];
                        if (ReportArtifact::day_record_prefix(owner.directory, row, logical)) {
                            const auto *entry = owner.source(strrchr(logical, '/') + 1);
                            if (entry && row.tag >= ReportArtifact::DayRecord::Brp &&
                                row.tag <= ReportArtifact::DayRecord::Sad) {
                                uint8_t key[32]; char current[96];
                                if (artifact_identity(*entry, row.tag - ReportArtifact::DayRecord::Brp, current, key) &&
                                    memcmp(key, row.key, sizeof(key))) return false;
                            }
                        }
                    }
                    return !file || file->keep || !file->discard;
                }, this, [](void *context) { return !static_cast<DayCleanup *>(context)->active(); }, &table_prune);
            // These owner writes only retire already-proven rows. Preserve this
            // sweep even if only one bank completed before yielding; no body is
            // deleted until both banks commit. BeforeWrite still clears its hint.
            artifact_cleanup.writes = cleanup_write_revision;
            if (!pruned) return Lookup::Failed;
            advance(RemoveHeads);
        }
        // Remove obsolete roots first. A reset at any following unlink leaves
        // both retained publication graphs intact; the next pass rediscovers.
        while (phase == RemoveHeads || phase == RemoveBodies) {
            const bool bodies = phase == RemoveBodies;
            for (auto &i = cursor; i < count; ++i) {
                const auto &file = files[i];
                if (manifests_only && !file.may_reference) continue;
                const char *ext = strrchr(file.name, '.');
                const bool body = ext && (!strcmp(ext, ".abp") || !strcmp(ext, ".abt"));
                if (body && (protect_graph || (protect_tables && file.mapped))) continue;
                if (!file.discard || file.keep || body != bodies) continue;
                if (!active()) return Lookup::Failed;
                char path[224]; snprintf(path, sizeof(path), "%s/%s", directory, file.name);
                CleanupTrace::at("unlink", path);
                // A downloaded manifest can refer to a different leaf. Collection
                // protects the graph, unlike unrelated per-file build mutations.
                bool reader = false;
                const bool ok = session.mutate(CACHE_DIR, [&](fs::FS &) {
                    reader = __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) != 0;
                    if (reader || artifact_cleanup.rescan || artifact_cleanup.files != SdStorage::files_revision(SdStorage::FileScope::Reports)) return false;
                    if (orphan && !deletion_inventory_current()) return false;
                    if (!SdStorage::remove_file(path)) return false;
                    if (orphan && (!strcmp(file.name, "daytab0.bin") || !strcmp(file.name, "daytab1.bin")))
                        ReportArtifact::DayTables::discard();
                    return true;
                });
                if (!ok) {
                    if (reader) CleanupTrace::stopped("artifact_reader");
                    return Lookup::Failed;
                }
                ++removed; removed_bytes += file.bytes;
            }
            advance(bodies ? Done : RemoveBodies);
        }
        if (orphan && !foreign_entries && !session.mutate(CACHE_DIR, [&](fs::FS &) {
            return !artifact_cleanup.rescan && artifact_cleanup.files == SdStorage::files_revision(SdStorage::FileScope::Reports) &&
                deletion_inventory_current() && !__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE) &&
                SdStorage::remove_file(directory);
        })) return Lookup::Failed;
        return Lookup::Ready;
    }
};

// Legacy reports are disposable, independently of current v2 reports.
struct LegacyCleanup : ReportWork {
    uint64_t epoch = SdStorage::card_epoch();
    uint32_t mount = SdStorage::mount_revision();
    uint32_t files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    uint32_t progress = 0;
    char path[192] = "/airbridge/report";
    enum Phase { Discover, Shards, Children, Files };
    struct Directory {
        std::unique_ptr<Directory> parent;
        size_t offset = 0;
        uint8_t shards[32] = {};
        Phase phase = Discover;
        bool children = false, unreadable = false, retained_child = false;
    } dir;
    SdStorage::Reader::Entry entry;
    SdStorage::CleanupBatch batch;

    bool descend(const char *name, Phase phase) {
        const size_t length = strlen(path);
        if (length + 1 + strlen(name) >= sizeof(path)) return false;
        std::unique_ptr<Directory> parent(new (std::nothrow) Directory(std::move(dir)));
        if (!parent) return false;
        dir = {}; dir.parent = std::move(parent); dir.phase = phase;
        path[length] = '/'; strcpy(path + length + 1, name);
        ++progress;
        return true;
    }

    bool finish_directory(bool retained) {
        ++progress;
        if (!dir.parent) return true;
        auto parent = std::move(dir.parent);
        dir = std::move(*parent);
        *strrchr(path, '/') = 0;
        dir.retained_child |= retained;
        if (!retained && dir.phase == Children && dir.offset) --dir.offset;
        return false;
    }

    bool step(const SdStorage::Session &session) {
        if (cleanup_cancelled(const_cast<SdStorage::Session *>(&session))) return false;
        if (batch.plan.phase && (batch.files != SdStorage::files_revision() ||
            batch.mount != SdStorage::mount_revision())) batch = {};
        if (dir.phase == Shards) {
            for (unsigned shard = 0; !dir.unreadable && shard < 256; ++shard) {
                const uint8_t mask = 1u << (shard % 8);
                if (!(dir.shards[shard / 8] & mask)) continue;
                char name[3]; snprintf(name, sizeof(name), "%02x", shard);
                if (descend(name, Files)) dir.parent->shards[shard / 8] &= ~mask;
                return false;
            }
            dir.phase = dir.children ? Children : Files;
        }
        if (dir.phase == Discover || dir.phase == Children) {
            SdStorage::Reader directory;
            if (!directory.open(session, path, true))
                return directory.directory_missing() && finish_directory(false);
            const bool discover = dir.phase == Discover;
            bool end = false;
            size_t position = 0, accepted = 0;
            while (!end) {
                if (!session.valid() || !AirSenseState::local_background_allowed()) return false;
                if (position >= dir.offset && accepted &&
                    (accepted >= 16 || cleanup_cancelled(const_cast<SdStorage::Session *>(&session)))) return false;
                if (!directory.next(entry, end)) return false;
                if (end) break;
                if (position++ < dir.offset) continue;
                const char *name = strrchr(entry.name, '/'); name = name ? name + 1 : entry.name;
                if (!strcmp(name, ".") || !strcmp(name, "..")) continue;
                if (discover && !dir.unreadable && !entry.directory) {
                    const size_t length = strlen(name);
                    const bool part = !strcasecmp(name, "document.part") ||
                        (length >= 14 && !strcasecmp(name + length - 14, ".document.part")) ||
                        (strchr(name, '~') && length >= 4 && !strcasecmp(name + length - 4, ".par"));
                    if (part) {
                        const size_t parent = strlen(path), leaf = strlen(name);
                        if (parent + 1 + leaf >= sizeof(entry.name)) return false;
                        memmove(entry.name + parent + 1, name, leaf + 1);
                        memcpy(entry.name, path, parent); entry.name[parent] = '/';
                        directory.close();
                        // No batch is active while discovering. Reuse its
                        // storage for hashing instead of allocating 4 KiB.
                        bool unreadable = false;
                        const bool ok = ReportArtifact::clear_document_part(session, entry.name,
                            reinterpret_cast<uint8_t *>(&batch), sizeof(batch), &unreadable);
                        batch = {};
                        if (ok) { ++progress; cache_usage_known = false; }
                        else if (unreadable && session.valid() && !cleanup_cancelled(const_cast<SdStorage::Session *>(&session))) {
                            // Without the temporary's digest its shard alias is unknown.
                            dir.unreadable = true; ++dir.offset; ++progress;
                            Log::logf(CAT_REPORT, LOG_WARN, "Legacy report directory retained: %s (%s)\n", path, entry.name);
                        }
                        // The deleted entry no longer counts toward replay.
                        return false;
                    }
                }
                ++dir.offset; ++accepted; ++progress;
                if (!entry.directory) continue;
                const bool shard = strlen(name) == 2 && strspn(name, "0123456789abcdefABCDEF") == 2;
                if (discover) {
                    if (shard) {
                        const unsigned id = strtoul(name, nullptr, 16);
                        dir.shards[id / 8] |= 1u << (id % 8);
                    } else dir.children = true;
                } else if (!shard) {
                    if (!descend(name, Discover)) --dir.offset;
                    return false;
                }
            }
            dir.offset = 0; ++progress;
            dir.phase = discover ? Shards : Files;
            if (discover) return false;
        }
        if (dir.unreadable) return finish_directory(true);
        auto result = SdStorage::CleanupResult::Done;
        bool empty = false;
        const unsigned removed = batch.plan.removed, visited = batch.plan.visited, phase = batch.plan.phase;
        const bool ok = session.mutate("/airbridge/report", [&](fs::FS &) {
            if (!AirSenseState::local_background_allowed() ||
                files != SdStorage::files_revision(SdStorage::FileScope::Reports) ||
                mount != SdStorage::mount_revision() || epoch != SdStorage::card_epoch()) return false;
            result = SdStorage::cleanup_step(path, batch, nullptr, 0, true);
            empty = result == SdStorage::CleanupResult::Done && !batch.plan.count;
            if (empty && !dir.retained_child) return SdStorage::remove_file(path);
            return result != SdStorage::CleanupResult::Failed;
        });
        if (!ok) { batch = {}; dir.offset = 0; dir.phase = Discover; return false; }
        if (batch.plan.visited != visited || batch.plan.removed != removed || batch.plan.phase != phase) ++progress;
        if (empty || batch.plan.removed != removed) cache_usage_known = false;
        if (result != SdStorage::CleanupResult::Done) return false;
        batch = {}; ++progress;
        if (empty) {
            if (!dir.parent && !dir.retained_child) Log::logf(CAT_REPORT, LOG_INFO, "Legacy report directory removed\n");
            return finish_directory(dir.retained_child);
        }
        return false;
    }
};

static_assert(sizeof(LegacyCleanup) <= 1536, "bounded legacy directory and batch cursors");

std::unique_ptr<LegacyCleanup> legacy_cleanup;
uint64_t legacy_epoch = 0;
uint32_t legacy_mount = 0, legacy_files = UINT32_MAX;
bool legacy_complete = false;

bool legacy_cleanup_pending() {
    return !legacy_complete || legacy_epoch != SdStorage::card_epoch() ||
        legacy_mount != SdStorage::mount_revision() ||
        legacy_files != SdStorage::files_revision(SdStorage::FileScope::Reports);
}

__attribute__((noinline)) bool cleanup_legacy_reports(const SdStorage::Session &session) {
    if (legacy_epoch != SdStorage::card_epoch() || legacy_mount != SdStorage::mount_revision() ||
        legacy_files != SdStorage::files_revision(SdStorage::FileScope::Reports)) {
        legacy_cleanup.reset(); legacy_complete = false;
        legacy_epoch = SdStorage::card_epoch(); legacy_mount = SdStorage::mount_revision();
        legacy_files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    }
    if (legacy_complete) return true;
    if (!legacy_cleanup) legacy_cleanup.reset(new (std::nothrow) LegacyCleanup);
    if (!legacy_cleanup) return false;
    const auto before = legacy_cleanup->progress;
    const bool complete = legacy_cleanup->step(session);
    if (!complete) return session.valid() && AirSenseState::local_background_allowed() &&
        (session.yield_requested() || before != legacy_cleanup->progress);
    legacy_cleanup.reset(); legacy_complete = true;
    if (session.valid()) session.run([](fs::FS &) { SdStorage::refresh_usage(); return true; });
    return true;
}

bool artifact_cleanup_inputs_changed() {
    return artifact_cleanup.epoch != SdStorage::card_epoch() ||
        artifact_cleanup.mount != SdStorage::mount_revision() ||
        ((cleanup_after_result.count || cleanup_after_result.full) &&
         artifact_cleanup.results != cleanup_result_revision.load()) ||
        artifact_cleanup.writes != cleanup_write_revision ||
        artifact_cleanup.files != SdStorage::files_revision(SdStorage::FileScope::Reports) ||
        artifact_cleanup.data != __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE) ||
        artifact_cleanup.artifacts != status.artifact_revision;
}

bool artifact_cleanup_pending() {
    return !artifact_cleanup.complete || artifact_cleanup.rescan || artifact_cleanup_inputs_changed();
}

bool collect_artifacts(const SdStorage::Session &session, CleanupTrace &trace) {
    if (!load_cleanup_snapshot(session)) return session.valid() && AirSenseState::local_background_allowed();
    auto *context = const_cast<SdStorage::Session *>(&session);
    if (cleanup_cancelled(context)) return false;
    // Result bodies can contain selectors into older graphs. Never invalidate
    // a pinned or not-yet-delivered response while collecting its dependencies.
    bool busy = false;
    xSemaphoreTake(mutex, portMAX_DELAY);
    for (auto &job : jobs) {
        if (job.state == JobState::Free) continue;
        // Space reclamation parks queued builders after releasing their RAM
        // assembly. Delivered/undelivered results still pin their graphs.
        if (space_cleanup.pending && job.state == JobState::Queued && !job.build &&
            !job.preparation && !job.summary && !job.history) continue;
        if (!evictable(job)) busy = true;
    }
    unlock_jobs();
    if (busy) return !CleanupTrace::stopped("retained_job");
    const uint32_t data = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
    const bool changed = artifact_cleanup_inputs_changed();
    if (changed || artifact_cleanup.rescan) {
        // A cursor in the old inventory cannot bound progress in the new one.
        // Rechecking pins on the same inventory still retains the high-water mark.
        if (changed) {
            auto &progress = maintenance_progress[size_t(MaintenancePhase::ArtifactGc)];
            progress.watch.rebase();
            progress.cursor = progress.steps = 0;
        }
        if (cleanup_snapshot.phase >= CleanupSnapshot::Comparing)
            cleanup_snapshot.phase = CleanupSnapshot::Loaded;
        if (artifact_cleanup.files != SdStorage::files_revision(SdStorage::FileScope::Reports) ||
            artifact_cleanup.epoch != SdStorage::card_epoch() || artifact_cleanup.mount != SdStorage::mount_revision())
            cleanup_due.full = true;
        const auto releases = cleanup_result_revision.load();
        if (artifact_cleanup.results != releases) {
            cleanup_due.full |= cleanup_after_result.full;
            for (size_t i = 0; i < cleanup_after_result.count; ++i) {
                cleanup_due.add(cleanup_after_result.dates[i]);
                cleanup_proof(cleanup_after_result.dates[i], nullptr);
            }
            if (cleanup_after_result.full) clear_cleanup_proofs();
            cleanup_after_result = {};
        }
        artifact_cleanup.~ArtifactCleanup();
        new (&artifact_cleanup) ArtifactCleanup;
        artifact_cleanup.started_ms = millis();
        artifact_cleanup.results = releases;
        artifact_cleanup.targeted = !cleanup_due.full;
        artifact_cleanup.manifests_only = artifact_cleanup.targeted && cleanup_due.count && !space_cleanup.pending;
        artifact_cleanup.epoch = SdStorage::card_epoch();
        artifact_cleanup.mount = SdStorage::mount_revision();
        artifact_cleanup.writes = cleanup_write_revision;
        artifact_cleanup.files = SdStorage::files_revision(SdStorage::FileScope::Reports);
        artifact_cleanup.data = data;
        artifact_cleanup.artifacts = status.artifact_revision;
    }
    if (!artifact_cleanup.discovered) {
        if (!artifact_cleanup.listings_checked) {
            if (!DayCleanup::retained(Action::Days, 0, retain_listing_references)) {
                artifact_cleanup.anchors.truncate(0);
                return false;
            }
            artifact_cleanup.listings_checked = true;
        }
        // Each level retains its accepted offset; a yield never replays a
        // completed year or month. The old flat root is never enumerated.
        auto &work = artifact_cleanup;
        if (work.targeted && !work.days.append(reinterpret_cast<const char *>(cleanup_due.dates),
                                               cleanup_due.count * sizeof(uint16_t))) return false;
        while (!work.targeted) {
            if (cleanup_cancelled(context)) return false;
            char path[96];
            if (work.discovery_depth == 0) snprintf(path, sizeof(path), "%s", CACHE_DIR);
            else if (work.discovery_depth == 1) snprintf(path, sizeof(path), "%s/%04u",
                CACHE_DIR, unsigned(work.discovery_year));
            else snprintf(path, sizeof(path), "%s/%04u/%02u", CACHE_DIR,
                unsigned(work.discovery_year), unsigned(work.discovery_month));
            CleanupTrace::at("discover_days", path);
            SdStorage::Reader directory;
            SdStorage::Reader::Entry entry;
            bool end = false, descend = false;
            if (!directory.open(session, path, true)) {
                if (!directory.directory_missing()) return false;
                end = true;
            }
            const size_t resume = work.discovery_offset[work.discovery_depth];
            size_t position = 0;
            while (!end) {
                if (!session.valid() || !AirSenseState::local_background_allowed() ||
                    foreground_wait() || __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE)) return false;
                if (position > resume && cleanup_cancelled(context)) return false;
                if (!directory.next(entry, end)) return false;
                if (end) break;
                if (position++ < resume) continue;
                const char *name = strrchr(entry.name, '/'); name = name ? name + 1 : entry.name;
                if (entry.directory && work.discovery_depth == 2) {
                    uint16_t day;
                    if (catalog_day(name, day) && unsigned(atoi(name) / 10000) == work.discovery_year &&
                        unsigned(atoi(name) / 100 % 100) == work.discovery_month &&
                        !work.days.append(reinterpret_cast<const char *>(&day), sizeof(day))) return false;
                }
                // Commit only accepted entries; allocation failure must retry
                // this day rather than certify a sweep that skipped it.
                work.discovery_offset[work.discovery_depth] = position;
                ++work.grants_with_progress;
                if (!entry.directory || work.discovery_depth == 2) continue;
                if (work.discovery_depth == 0) {
                    if (strlen(name) != 4 || strspn(name, "0123456789") != 4) continue;
                    work.discovery_year = unsigned(atoi(name));
                    if (work.discovery_year < 1970 || work.discovery_year > 2149) continue;
                    descend = true;
                } else {
                    if (strlen(name) != 2 || strspn(name, "0123456789") != 2) continue;
                    work.discovery_month = unsigned(atoi(name));
                    if (!work.discovery_month || work.discovery_month > 12) continue;
                    descend = true;
                }
                if (descend) break;
            }
            if (descend) {
                ++work.discovery_depth;
                work.discovery_offset[work.discovery_depth] = 0;
            } else if (!work.discovery_depth) break;
            else --work.discovery_depth;
        }
        artifact_cleanup.discovered = true;
        if (AB_EDF_PROFILE_ENABLED && CleanupTrace::current)
            Log::logf(CAT_REPORT, LOG_DEBUG, "Report artifact_gc discovery=%lums\n",
                      (unsigned long)(millis() - trace.start));
    }
    if (artifact_cleanup.next < artifact_cleanup.days.length()) {
        uint16_t day; memcpy(&day, artifact_cleanup.days.c_str() + artifact_cleanup.next, sizeof(day));
        bool orphan = !sessions_between(day, day).size() && deletion_inventory_current();
        // day_order contains finalized sessions only. An incomplete catalog
        // entry for the same night also keeps its report directory.
        for (size_t i = 0; orphan && i < index_count; ++i) orphan = index[i].day != day;
        if (orphan) {
            for (size_t at = 0; at < artifact_cleanup.anchors.length(); at += sizeof(CleanupAnchor)) {
                CleanupAnchor anchor; memcpy(&anchor, artifact_cleanup.anchors.c_str() + at, sizeof(anchor));
                if (anchor.day != day) continue;
                cleanup_after_result.add(day);
                artifact_cleanup.next += sizeof(day);
                return true;
            }
        }

        // Owner writes invalidate the day's proof. A delivered listing only
        // defers cleanup when it keeps an otherwise unreferenced file alive.
        Request request; request.day = day;
        uint8_t key[32], identity[sizeof(key) + 4];
        if (!publication_key(request, key)) return false;
        memcpy(identity, key, sizeof(key));
        if (!ReportArtifact::fingerprint(identity, sizeof(key), key)) return false;
        const bool settled = !space_cleanup.pending && cleanup_proof(day, key);
        bool checked = settled;
        uint8_t invalid_key[32];
        if (!checked) {
            // A file change can repair a broken reference without changing its source key.
            SdStorage::put_le32(identity + sizeof(key), artifact_cleanup.files);
            if (!ReportArtifact::fingerprint(identity, sizeof(identity), invalid_key)) return false;
            checked = !space_cleanup.pending && cleanup_proof(day, invalid_key);
        }
        auto &pending = artifact_cleanup.day;
        if (!pending || pending->orphan != orphan || pending->epoch != __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE)) {
            pending.reset(new (std::nothrow) DayCleanup(session, day));
            const auto *entry = publication_entry(day, 0, false);
            if (pending) pending->manifests_only = !orphan && artifact_cleanup.targeted && !space_cleanup.pending &&
                entry && entry->check == DayCheck::SummaryChanged && entry->match == KeyMatch::Current;
        }
        if (!pending) return false;
        auto &cleanup = *pending;
        cleanup.orphan = orphan;
        cleanup.session = session;
        cleanup.removed = 0;
        cleanup.removed_bytes = 0;
        const uint32_t started = millis();
        if (AB_EDF_PROFILE_ENABLED && !checked)
            Log::logf(CAT_REPORT, LOG_DEBUG, "Report cleanup scanning day=%.8s\n",
                      Paths::day_from_path(cleanup.directory));
        const auto position = [&] { return std::make_tuple(cleanup.phase, cleanup.cursor,
            cleanup.entry_offset, cleanup.source_kind, cleanup.partial_document.length()); };
        const auto before = position();
        const auto result = checked && !orphan ? ReportArtifact::Lookup::Ready : cleanup.collect();
        if (position() != before) ++artifact_cleanup.grants_with_progress;
        if (cleanup.removed) {
            cache_usage_known = false;
            Log::logf(CAT_REPORT, LOG_INFO, "Report cleanup day=%.8s removed=%lu bytes=%llu\n",
                Paths::day_from_path(cleanup.directory), static_cast<unsigned long>(cleanup.removed),
                static_cast<unsigned long long>(cleanup.removed_bytes));
        }
        if (result == ReportArtifact::Lookup::Failed) {
            Log::logf(CAT_REPORT, LOG_DEBUG, "Report cleanup deferred day=%.8s elapsed=%lums foreground=%u\n",
                Paths::day_from_path(cleanup.directory), static_cast<unsigned long>(millis() - started),
                unsigned(foreground_wait() || __atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE)));
            return false;
        }
        // A skip closes previous work only. The next STR edit must verify
        // the directory, both banks and the manifests before retiring a body.
        if (auto *entry = publication_entry(day, 0, false)) {
            const bool complete = result == ReportArtifact::Lookup::Ready && cleanup.current_checked &&
                !cleanup.protect_graph && !cleanup.protect_tables && !cleanup_after_result.contains(day);
            entry->check = settled || complete ? DayCheck::Settled : DayCheck::Unchecked;
        }
        if (cleanup.manifests_only && result == ReportArtifact::Lookup::Invalid) {
            pending.reset();
            return true;
        }
        artifact_cleanup.manifests_only &= cleanup.manifests_only;
        if (orphan && result == ReportArtifact::Lookup::Ready) {
            invalidate_day(day);
            if (auto *entry = publication_entry(day, 0, false)) entry->state = ReportArtifact::Lookup::Failed;
            for (auto period : PERIODS)
                if (auto *entry = publication_entry(day, period, false)) entry->state = ReportArtifact::Lookup::Failed;
        } else if (cleanup_after_result.contains(day)) cleanup_proof(day, nullptr);
        else if (!checked && !cleanup.manifests_only &&
                 (result == ReportArtifact::Lookup::Ready || result == ReportArtifact::Lookup::Invalid))
            cleanup_proof(day, result == ReportArtifact::Lookup::Ready ? key : invalid_key, true,
                result == ReportArtifact::Lookup::Ready);
        if (result == ReportArtifact::Lookup::Invalid) {
            CleanupTrace::stopped("unverified");
            Log::logf(CAT_REPORT, LOG_DEBUG, "Report cleanup preserved day=%.8s; replacement or references not verified\n",
                Paths::day_from_path(cleanup.directory));
        }
        pending.reset();
        artifact_cleanup.next += sizeof(day);
    }
    if (artifact_cleanup.next == artifact_cleanup.days.length()) {
        if (cleanup_cancelled(context)) return false;
        // A limited check never certifies the whole day. The old snapshot
        // misses the new night key and the next full sweep checks it again.
        if (!artifact_cleanup.manifests_only && !save_cleanup_snapshot(session))
            return session.valid() && AirSenseState::local_background_allowed();
        aircannect::LargeTextBuffer days(MAX_SESSION_COUNT * sizeof(uint16_t), 0), anchors(2 * MAX_BODY, 0);
        Log::logf(CAT_REPORT, LOG_DEBUG, "Report artifact_gc scope=%s days=%u active_ms=%lu elapsed_ms=%lu\n",
            artifact_cleanup.targeted ? "dates" : "full", unsigned(artifact_cleanup.next / sizeof(uint16_t)),
            static_cast<unsigned long>(artifact_cleanup.active_ms + (millis() - trace.start)),
            static_cast<unsigned long>(millis() - artifact_cleanup.started_ms));
        cleanup_due = {};
        str_tables.clear();
        days.swap(artifact_cleanup.days); anchors.swap(artifact_cleanup.anchors);
        artifact_cleanup.complete = true;
        trace.completed = true;
        if (session.valid()) session.run([](fs::FS &) { SdStorage::refresh_usage(); return true; });
    }
    return true;
}

bool cleanup_artifacts(const SdStorage::Session &session) {
    CleanupTrace trace;
    trace.succeeded = collect_artifacts(session, trace);
    return trace.succeeded;
}

bool dirty() {
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    return !index_ready || !EdfCatalog::Sources::ready() || source_revision != EdfCatalog::Sources::revision() ||
        __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE) != indexed_invalidation ||
        catalog.generation != catalog_generation ||
        SdStorage::files_revision(SdStorage::FileScope::Reports) != file_revision;
}

bool reindex(const SdStorage::Session &session, Job &job) {
    if (!dataset(session)) return note_issue(job, "rebuild_generation");
    cleanup_due.full = true;
    index_cleanup.files = UINT32_MAX;
    invalidate_day(); invalidate_str();
    recheck_all_dates();
    backfill_before = UINT16_MAX; backfill_period = 0;
    indexed_invalidation = __atomic_add_fetch(&invalidation_generation, 1, __ATOMIC_RELEASE);
    job.data_revision = __atomic_add_fetch(&data_revision, 1, __ATOMIC_RELEASE);
    portENTER_CRITICAL(&status_mux);
    // REINDEX already rebuilt for this SD revision; tick must not repeat it.
    if (int32_t(file_revision - observed_files) > 0) observed_files = file_revision;
    status.data_revision = job.data_revision;
    ++status.artifact_revision;
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    job.body.print("{\"source\":\"edf\",\"rebuilding\":true,\"data_revision\":%lu}",
        static_cast<unsigned long>(job.data_revision));
    Log::logf(CAT_REPORT, LOG_INFO, "Report rebuild queued generation=%lu; previous publications preserved\n",
        static_cast<unsigned long>(rebuild_generation));
    return job.body.good();
}

void defer_job(Job *job, const char *reason) {
    if (!job) return;
    xSemaphoreTake(mutex, portMAX_DELAY);
    if (job->cancelled) reset_job(*job);
    else {
        job->wait_reason = reason;
        portENTER_CRITICAL(&status_mux);
        job->state = JobState::Queued;
        portEXIT_CRITICAL(&status_mux);
    }
    unlock_jobs();
    observe_report_jobs(true);
}

bool check_backfill(const SdStorage::Session &session, const Request &request, bool &done) {
    char prefix[96]; uint8_t key[32];
    const uint16_t period = request.view == View::Period ? request.period : 0;
    const auto day = last_day(request);
    if (!period && unreadable_session(day)) { done = true; return true; }
    publication_prefix(day, prefix, period);
    ReportArtifact::Document document;
    CachedPublication *entry = nullptr;
    auto state = lookup_publication(session, day, period, prefix, document, true, &entry);
    if (state == ReportArtifact::Lookup::Failed || !publication_key(request, key, 0, entry)) return false;
    done = state == ReportArtifact::Lookup::Ready && !memcmp(key, document.key, sizeof(key));
    if (!done) {
        strcat(prefix, ".refused");
        const bool refresh = !period && entry && entry->str_only;
        ReportArtifact::DayTables rows;
        if (refresh) rows.take(str_tables, prefix);
        {
            ReportArtifact::DayTables::Scope scope(refresh ? &rows : nullptr);
            state = ReportArtifact::document_lookup(session, prefix, key, document);
        }
        if (state == ReportArtifact::Lookup::Failed) return false;
        if (refresh && state == ReportArtifact::Lookup::Missing) str_tables.take(rows);
        done = state == ReportArtifact::Lookup::Ready;
    }
    return true;
}

void start_backfill(uint32_t current) {
    // The last period can still occupy a result slot when planning the
    // next night. Keep withdrawn IDs for 409 and any body still on loan.
    if (xSemaphoreTake(mutex, 0) == pdTRUE) {
        portENTER_CRITICAL(&status_mux);
        const auto stale = status.jobs.stale;
        portEXIT_CRITICAL(&status_mux);
        for (size_t i = 0; i < jobs.count; ++i) {
            auto &job = jobs.data[i];
            if ((stale & (uint32_t(1) << i)) && job.data_revision != current && evictable(job))
                Payload{}.swap(job.body);
        }
        unlock_jobs();
    }

    // A second change can arrive before the first set of periods is done.
    const auto &prior = build_inventory.scope;
    if (background_retry || backfill_before || backfill_period < std::size(PERIODS)) {
        if (prior.full) backfill_dates.full = true;
        for (unsigned i = 0; i < prior.count; ++i) backfill_dates.add(prior.dates[i]);
    }
    const auto last = last_day(Request{});
    if (backfill_dates.full || last != build_inventory.last || background_retry) backfill_period = 0;
    // Keep unfinished work. Only a changed EDF input invalidates a
    // completed window, even if an STR update arrived in the meantime.
    for (unsigned i = 0; i < backfill_period; ++i) {
        const auto *entry = publication_entry(last, PERIODS[i], false);
        if (!entry || entry->match != KeyMatch::Current) {
            backfill_period = i;
            break;
        }
    }

    background_retry = 0;
    backfill_revision = current;
    backfill_before = UINT16_MAX;
    backfill_log = {};
    build_inventory = {};
    build_inventory.last = last;
    build_inventory.revision = current;
    auto &scope = build_inventory.scope;
    scope = backfill_dates;
    backfill_dates = {};
    if (scope.full) {
        build_inventory.cursor = ordered_sessions;
        for (size_t i = 0; i < publication_count; ++i) {
            publications[i].counted_missing = false;
            publications[i].inventoried = false;
        }
    } else std::sort(scope.dates, scope.dates + scope.count);
}

bool enqueue_backfill(const SdStorage::Session &session) {
    if (!backfill_enabled) return false;
    if (background_retry && int32_t(millis() - background_retry) < 0) return false;
    const uint32_t current = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
    if (background_retry || backfill_revision != current) start_backfill(current);
    // Warm passes can run entirely from RAM. Use the same CPU yield and
    // preemption checks as report builds even when no SD read blocks us.
    const auto started = millis();
    const auto pause = [&]() {
        return aborted(nullptr, session) || uint32_t(millis() - started) >= BACKGROUND_TURN_MS;
    };

    // First deliver one useful night. Then count unchanged and refused days
    // using the same acceptance check, in bounded background turns.
    if (build_inventory.cursor && (build_inventory.built || backfill_before != UINT16_MAX)) {
        for (unsigned count = 0; count < 16 && build_inventory.cursor; ++count) {
            if (pause()) return true;
            auto &end = build_inventory.cursor;
            Request probe;
            probe.action = Action::Prepare;
            probe.day = index[day_order[end - 1]].day;
            bool done = false;
            if (check_backfill(session, probe, done)) {
                if (auto *entry = publication_entry(probe.day, 0)) {
                    entry->inventoried = true;
                    entry->counted_missing = !done;
                    if (!done) ++build_inventory.missing;
                } else ++build_inventory.unknown;
            } else {
                if (session.yield_requested() || !session.valid()) break;
                ++build_inventory.unknown;
            }
            do { --end; } while (end && index[day_order[end - 1]].day == probe.day);
        }
        if (build_inventory.cursor) return true;
    }

    // Skip verified dates on this grant. Only advance past a missing or
    // unknown date once its lookup or build has actually completed.
    uint16_t day = 0;
    bool needs_lookup = true;
    const auto &scope = build_inventory.scope;
    const size_t remaining = !backfill_before ? 0 : scope.full ? visible_sessions(backfill_before) :
        std::lower_bound(scope.dates, scope.dates + scope.count, backfill_before) - scope.dates;
    for (size_t end = remaining; end;) {
        if (pause()) return true;
        --end;
        const auto candidate = scope.full ? index[day_order[end]].day : scope.dates[end];
        if (candidate == backfill_before) continue;
        if (!scope.full && !sessions_between(candidate, candidate).size()) {
            backfill_before = candidate;
            continue;
        }
        const auto *entry = publication_entry(candidate, 0, false);
        const bool known = entry && entry->inventoried;
        if (!known || entry->counted_missing) {
            day = candidate;
            needs_lookup = !known;
            break;
        }
        backfill_before = candidate;
    }
    if (!day) {
        backfill_before = 0;
        // A period can reuse a finished day slot. Start it on the next
        // turn if this one just consumed the last batch of ready days.
        if (remaining) return true;
        if (!build_inventory.last) backfill_period = std::size(PERIODS);
    }
    if (!day && backfill_period >= sizeof(PERIODS) / sizeof(PERIODS[0])) return false;
    if (day) {
        // The catalog can reach EOF while the recorder is still reading STR.
        // Leave this cursor in place until the recorder wakes the worker.
        portENTER_CRITICAL(&status_mux);
        const bool pending = waiting_for_str && day == closed_day;
        portEXIT_CRITICAL(&status_mux);
        if (pending) return false;
    }
    if (!dataset(session)) return false;
    Request request; request.action = Action::Prepare; request.day = day;
    if (!day) {
        request.view = View::Period;
        request.period = PERIODS[backfill_period];
    }
    bool ready = false;
    if (needs_lookup && !check_backfill(session, request, ready)) return false;
    if (ready) {
        if (day) backfill_before = day; else ++backfill_period;
        return true;
    }
    xSemaphoreTake(mutex, portMAX_DELAY);
    Job *slot = nullptr;
    size_t active = 0;
    bool pending = false;
    for (auto &candidate : jobs) {
        if (candidate.state == JobState::Queued || candidate.state == JobState::Running) {
            ++active;
            pending |= candidate.request == request;
        }
        if (!slot && (reusable(candidate) || evictable(candidate))) slot = &candidate;
    }
    if (pending || active >= SLOT_COUNT) slot = nullptr;
    if (slot && !reset_job(*slot)) slot = nullptr;
    if (slot) {
        slot->request = request;
        slot->id = next_id++;
        if (!next_id) next_id = 1;
        slot->state = JobState::Queued;
        slot->progress.check(millis());
        slot->background = true;
        slot->foreground_epoch = __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE);
        admit_job(*slot);
    }
    unlock_jobs();
    return slot != nullptr;
}

void finish_maintenance_progress() {
    for (auto &work : maintenance_progress) {
        if (!work.active) continue;
        const bool complete = work.complete || (work.phase == MaintenancePhase::Index ? !dirty() :
            work.phase == MaintenancePhase::IndexGc ? !index_cleanup_pending() : !artifact_cleanup_pending());
        if (complete) observe_maintenance_progress(work, false, true);
    }
}

void maintenance_wait(const char *reason) {
    for (auto &work : maintenance_progress)
        if (work.active && !work.complete) work.wait_reason = reason;
}

bool maintenance_work(SdStorage::Session &session, MaintenancePhase phase,
                      bool (*operation)(const SdStorage::Session &)) {
    auto &work = maintenance_progress[size_t(phase)];
    finish_maintenance_progress();
    // Retain each phase across interleaved retries. A pinned collector must not
    // pause the source scan or inherit its progress and stall warnings.
    if (!work.active) {
        work = {};
        work.phase = phase;
        work.active = true;
    }
    // Count completed steps within this retained phase/cursor, not attempts.
    // Replaying the same failed step cannot advance its high-water mark.
    work.cursor = maintenance_cursor(phase);
    work.steps = 0;
    work.wait_reason = "working";
    work.watch.attempt();
    observe_maintenance_progress(work, true);
    maintenance_io = &work;
    work.observing = true;
    const bool ok = operation(session);
    work.observing = false;
    if (!ok && session.yield_requested()) work.wait_reason = "storage_busy";
    work.complete = ok && (phase == MaintenancePhase::IndexGc ? !index_cleanup_pending() :
        phase == MaintenancePhase::ArtifactGc ? !artifact_cleanup_pending() : true);
    observe_maintenance_progress(work);
    return ok;
}

const char *report_blocked(uint16_t before, bool revoked = false) {
    if (const auto *reason = TaskCoordination::conditions().storage_blocked()) return reason;
    return revoked || (!before && !AirSenseState::local_background_allowed()) ? "not_idle" : nullptr;
}

bool work_turn() {
    static const char *reported_index_error = nullptr;
    // Keep a refused admission's FIFO ticket across worker retries.
    static SdStorage::Session session;
    session.set_admission_notify([](void *) { if (wake) xSemaphoreGive(wake); });
    maintenance_io = nullptr;
    finish_maintenance_progress();
    observe_report_jobs(true);
    const auto before = SdStorage::recording_before();
    portENTER_CRITICAL(&status_mux);
    const bool scope_changed = status.report_before != before;
    portEXIT_CRITICAL(&status_mux);
    // tick invalidates old results and wakes us before resuming a partial job.
    if (scope_changed) { session.end(); return false; }
    const auto mount_at_start = SdStorage::mount_revision();
    if (unreadable_sources.count &&
        (unreadable_sources.data != __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE) ||
         unreadable_sources.sources != EdfCatalog::Sources::revision() ||
         unreadable_sources.card != SdStorage::card_epoch() || unreadable_sources.mount != mount_at_start)) {
        for (size_t i = 0; i < index_count; ++i) {
            if (!index[i].unreadable_file) continue;
            index[i].unreadable_file = 0;
            recheck_date(index[i].day);
        }
        unreadable_sources = {};
        backfill_revision = 0;
        background_retry = 0;
        __atomic_add_fetch(&cache_generation, 1, __ATOMIC_RELEASE);
        __atomic_add_fetch(&eviction_generation, 1, __ATOMIC_RELEASE);
    }
    portENTER_CRITICAL(&status_mux);
    if (closed_mount != mount_at_start) {
        closed_day = 0;
        waiting_for_str = false;
    }
    const auto fresh = waiting_for_str ? 0 : closed_day;
    portEXIT_CRITICAL(&status_mux);
    if (fresh && AirSenseState::local_background_allowed() && SdStorage::local_access_allowed()) {
        Request request;
        request.action = Action::Prepare;
        request.day = fresh;
        uint32_t id;
        if (submit_job(request, id, Delivery::CompletionOnly)) {
            portENTER_CRITICAL(&status_mux);
            if (closed_mount == mount_at_start && closed_day == fresh && !waiting_for_str) {
                closed_job = id;
                closed_day = 0;
            }
            portEXIT_CRITICAL(&status_mux);
        }
    }
    bool scanned = EdfCatalog::Sources::ready();
    // An early calendar would replace the complete index with catalog-only
    // entries. Finish auditing the appended sessions while retaining the keys.
    const bool wait_for_append = !scanned && index_ready &&
        EdfCatalog::Sources::retains_prefix(source_revision, index_count);
    EdfDaySet affected;
    const uint32_t append_generation = wait_for_append && !calendar_only &&
        indexed_invalidation == __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE) &&
        file_revision == SdStorage::files_revision(SdStorage::FileScope::Reports)
        ? EdfCatalog::Sources::append_dates(source_revision, index_count, catalog_generation, affected) : 0;
    Job *trend = nullptr;
    Job *foreground = nullptr, *days = nullptr, *backfill = nullptr, *early_job = nullptr, *early_history = nullptr;
    xSemaphoreTake(mutex, portMAX_DELAY);
    for (auto &candidate : jobs) {
        if (candidate.state == JobState::Queued && abandoned_window(candidate)) reset_job(candidate);
        else if (candidate.state != JobState::Free && reusable(candidate)) reset_job(candidate);
        else if (!before && space_cleanup.pending && candidate.state == JobState::Queued) {
            // Their scratch can be collected only after releasing resume state.
            candidate.build.reset();
            clear_assembly(candidate);
            candidate.body.~Payload();
            new (&candidate.body) Payload;
        }
    }
    // Scheduling and queued promotion must agree before a job starts running.
    // Buffer destruction above stays outside this short admission boundary.
    portENTER_CRITICAL(&status_mux);
    for (auto &candidate : jobs) {
        if (candidate.state != JobState::Queued) continue;
        if (before && (candidate.background || !closed_read(candidate.request, before))) continue;
        // An older preparation can have yielded to a new session on this date.
        if (!before && waiting_for_str && candidate.request.action == Action::Prepare &&
            candidate.request.view == View::Day && (!candidate.request.day || candidate.request.day == closed_day)) continue;
        Job *&oldest = candidate.background ? backfill :
            short_read(candidate.request.action) ? days : foreground;
        if (!oldest || int32_t(candidate.id - oldest->id) < 0) oldest = &candidate;
        if (closed_job && !candidate.background && candidate.request.action == Action::History &&
            (!trend || int32_t(candidate.id - trend->id) < 0)) trend = &candidate;
        if (!before && !scanned && (wait_for_append ? append_generation && outside_append(candidate, affected) :
            early_calendar_request(candidate.request, candidate.background))) {
            Job *&first = candidate.request.action == Action::History ? early_history : early_job;
            if (!first || int32_t(candidate.id - first->id) < 0) first = &candidate;
        }
    }
    // The trend follows the picker and its selected night, including after USB.
    if (!early_job) early_job = early_history;
    // Serve foreground promptly, but reserve a useful bounded backfill turn
    // after a burst. SD ownership and peer turns remain SdStorage's decision.
    const bool downloading = StorageBrowser::downloading();
    const bool pause = TaskCoordination::runtime.activity().background_paused();
    if (downloading || pause) backfill = nullptr;
    const bool backfill_pending = !before && scanned && !downloading && !pause && backfill_enabled &&
        (!background_retry || int32_t(millis() - background_retry) >= 0) &&
        (backfill_revision != __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE) || backfill_before ||
         backfill_period < sizeof(PERIODS) / sizeof(PERIODS[0]));
    if (!backfill && !backfill_pending) { backfill_due = false; backfill_work_ms = 0; }
    const bool discover_backfill = !backfill && backfill_pending && (foreground || days) &&
        (backfill_due || foreground_turns >= FOREGROUND_BURST);
    const bool protected_backfill = (foreground || days) && backfill &&
        (backfill_due || foreground_turns >= FOREGROUND_BURST);
    // Give a requested trend one bounded turn ahead of the automatic day.
    // The usual burst limit reserves progress for that day under repeated reads.
    const bool trend_turn = !days && trend && foreground && foreground->id == closed_job;
    if (trend_turn) days = trend;
    const bool protected_foreground = days && foreground && days_turns >= FOREGROUND_BURST;
    // Let one selected night finish before a full API listing. A second night
    // cannot displace the same listing again.
    const bool serve_night = days && days->request.action == Action::Days &&
        !days->request.publications && foreground && selected_night(*foreground) &&
        (days->selected_before_listing == foreground->id ||
         (!days->selected_before_listing && int32_t(foreground->id - days->id) > 0));
    if (serve_night) days->selected_before_listing = foreground->id;
    Job *job = (!before && space_cleanup.pending) || discover_backfill ? nullptr : protected_backfill ? backfill : (serve_night || protected_foreground) ? foreground :
        days ? days : foreground ? foreground : backfill;
    if (early_job && (!space_cleanup.pending || early_job->request.action == Action::Days)) {
        const bool may_pass = !job || (wait_for_append ? job->request.action != Action::Reindex :
            job->request.action == Action::History || !early_calendar_request(job->request, job->background));
        if (may_pass) job = early_job;
    }
    const bool retained = wait_for_append && job &&
        (before ? append_generation && outside_append(*job, affected, before) : job == early_job);
    const bool interactive_trend = trend_turn && job == trend;
    background_turn = !job || job->background;
    publish_demand_locked();
    if (job) {
        job->state = JobState::Running;
        job->protected_turn = interactive_trend || protected_backfill || (protected_foreground && !serve_night);
        job->turn_budget_ms = protected_backfill ? BACKGROUND_TURN_MS - backfill_work_ms : DAYS_PROTECTED_TURN_MS;
        job->backfill_waiting = (backfill || backfill_pending) && !job->background;
        job->foreground_epoch = __atomic_load_n(&foreground_epoch, __ATOMIC_ACQUIRE);
        job->days_epoch = __atomic_load_n(&days_epoch, __ATOMIC_ACQUIRE);
        job->storage_yielded = false;
    }
    portEXIT_CRITICAL(&status_mux);
    unlock_jobs();
    if (pause && !job) {
        session.end();
        return false;
    }
    const char *blocked = report_blocked(before);
    if (before && !job && !blocked) {
        session.end();
        publish(State::Ready);
        return false;
    }
    // A cold picker needs only the loaded catalog. Let the recorder release
    // routine SD work while the picker waits for its first grant.
    const bool opening_calendar = !before && !blocked && !scanned && !wait_for_append && job && !job->background &&
        job->request.action == Action::Days && job->request.publications &&
        !EdfCatalog::Sources::failed();
    EdfCatalog::Sources::pause_remainder(opening_calendar);
    if (blocked || (!before && wait_for_append && !retained && !EdfCatalog::Sources::failed() &&
                    (!job || job->request.action != Action::Reindex))) {
        const char *reason = blocked ? blocked : "catalog_not_ready";
        session.end();
        maintenance_wait(reason);
        observe_report_jobs(true);
        defer_job(job, reason);
        publish(blocked ? State::Blocked : State::WaitingStorage, reason);
        return false;
    }
    if (!job && downloading && !space_cleanup.pending && !dirty()) {
        session.end();
        return false;
    }
    if (!job && !space_cleanup.pending && !dirty() && !index_cleanup_pending() &&
        !artifact_cleanup_pending() && !legacy_cleanup_pending() &&
        !backfill_pending) { session.end(); publish(State::Ready); return false; }
    session.set_io_observer(observe_report_io, job);
    if (!session.begin(before ? SdStorage::Access::ReadOnly : SdStorage::Access::Background, nullptr, before)) {
        maintenance_wait("storage_busy");
        observe_report_jobs(true);
        defer_job(job, "storage_busy");
        publish(State::WaitingStorage, "storage_busy");
        return false;
    }
    struct ForegroundAuditTurn {
        bool paused = false;
        ~ForegroundAuditTurn() { if (paused) EdfCatalog::Sources::pause_remainder(false); }
    } audit_turn{opening_calendar};
    maintenance_wait("working");
    bool legacy_progressed = false;
    if (!job && legacy_cleanup_pending()) {
        session.set_io_observer(nullptr);
        const bool progressed = cleanup_legacy_reports(session);
        legacy_progressed = progressed && legacy_cleanup_pending();
        const bool yielded = session.yield_requested();
        if (legacy_cleanup_pending() && (yielded || !session.valid() ||
            !AirSenseState::local_background_allowed())) {
            session.end();
            return progressed || yielded;
        }
        session.set_io_observer(observe_report_io);
    }
    if (job && job->request.action == Action::Reindex && !job->card_invalidated) {
        job->card_invalidated = session.invalidate_card();
        if (job->card_invalidated) { EdfCatalog::Sources::force_recheck(); scanned = false; }
    }
    // Waiting for the shared recorder scan is not useful foreground work.
    // In particular, REINDEX must not exhaust its turns before committing the
    // new rebuild generation and let old-generation backfill run in between.
    const bool early = !before && !scanned && !wait_for_append && !EdfCatalog::Sources::failed() && job && early_calendar_request(job->request, job->background);
    if (!before && !scanned && !early && !retained && !EdfCatalog::Sources::failed()) {
        session.end();
        maintenance_wait("catalog_not_ready");
        defer_job(job, "catalog_not_ready");
        publish(State::WaitingStorage, "catalog_not_ready");
        return legacy_progressed;
    }
    if (job) {
        if (!job->background && foreground_turns < FOREGROUND_BURST) ++foreground_turns;
        const bool read_turn = short_read(job->request.action) || interactive_trend;
        if (!job->background && !read_turn) days_turns = 0;
        else if (read_turn && days_turns < FOREGROUND_BURST) ++days_turns;
        job->turn_started_ms = millis();
        job->turn_progress_set = false;
        job->progress.attempt();
        job->wait_reason = "working";
        job->indexing = true;
        job->files_revision = SdStorage::files_revision(SdStorage::FileScope::Reports);
        job->archive = ReportOximetry::identity();
    }
    JobTiming timing(job);
    const auto finish_backfill_turn = [&](bool complete = false) {
        if (!job || !protected_backfill) return;
        // SD peers can interrupt even a reserved report turn. Charge its
        // admitted time across retries, including a grant lost to reopen work.
        backfill_work_ms += std::min(BACKGROUND_TURN_MS, uint32_t(millis() - job->turn_started_ms));
        if (complete || backfill_work_ms >= BACKGROUND_TURN_MS) {
            foreground_turns = 0;
            backfill_due = false;
            backfill_work_ms = 0;
        }
    };
    publish(State::Building);
    const uint32_t index_started = timing.stamp();
    const bool observe_index = !job && (dirty() || maintenance_progress[size_t(MaintenancePhase::Index)].active);
    const bool epoch_failed = job && job->request.action == Action::Reindex && !job->card_invalidated;
    if (epoch_failed) { index_failure = IndexFailure::Error; index_error = "card_epoch"; index_error_entry = SIZE_MAX; }
    // Use only verified keys while recording. Repairs wait for standby.
    const bool indexed = before ? retained || (!calendar_only && !dirty()) :
        !epoch_failed && (retained || (early ? refresh_calendar(session, *job) : observe_index ?
        maintenance_work(session, MaintenancePhase::Index,
            [](const SdStorage::Session &source) { return refresh_index(source); }) : refresh_index(session, job)));
    observe_report_jobs(true);
    if (job) job->indexing = false;
    timing.index_us = timing.stamp() - index_started;
    if (!indexed) {
        if (before) {
            index_failure = IndexFailure::Error;
            index_error = "catalog_not_ready";
            index_error_entry = SIZE_MAX;
        }
        const auto *preempted = report_blocked(before, !session.valid());
        const bool yielding = session.yield_requested() || index_failure == IndexFailure::Preempted;
        const char *reason = preempted ? preempted : yielding ? "storage_busy" :
            index_failure == IndexFailure::WaitingCatalog ? "catalog_not_ready" : nullptr;
        if (reason) maintenance_wait(reason);
        session.end();
        timing.finish(preempted || yielding);
        finish_backfill_turn();
        if (reason) {
            defer_job(job, reason);
            publish(preempted ? State::Blocked : State::WaitingStorage, reason);
        } else {
            Log::logf(CAT_REPORT, reported_index_error == index_error ? LOG_DEBUG : LOG_WARN,
                "EDF index failed: %s entry=%ld\n", index_error,
                index_error_entry == SIZE_MAX ? -1L : long(index_error_entry));
            reported_index_error = index_error;
            if (job) {
                job->build.reset();
                clear_assembly(*job);
                xSemaphoreTake(mutex, portMAX_DELAY);
                job->data_revision = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
                error_body(*job, job->cancelled ? 410 : 503, job->cancelled ? "cancelled" : "index_unavailable");
                job->completed_ms = millis();
                complete_job(*job, catalog_generation);
                log_result(*job);
                timing.log();
                unlock_jobs();
            }
            publish(State::Error, "index_unavailable");
            return job != nullptr;
        }
        return yielding && !preempted && index_failure != IndexFailure::WaitingCatalog;
    }
    if (early && job->request.action != Action::Days) {
        audit_turn.paused = true;
        EdfCatalog::Sources::pause_remainder(true);
    }
    if (reported_index_error) {
        Log::logf(CAT_REPORT, LOG_INFO, "EDF index recovered\n");
        reported_index_error = nullptr;
    }
    // Report-owned writes, including day and period publications, share the
    // same physical FAT allocation floor. Cache the measured allocation unit
    // until the local mount changes.
    static uint32_t cluster = 0, reserve_mount = 0;
    const auto mount = SdStorage::mount_revision();
    if (!before && (mount != reserve_mount || !cluster)) {
        uint64_t available;
        cluster = 0;
        session.run([&](fs::FS &) { return SdStorage::allocation_space(available, cluster); });
        reserve_mount = mount;
    }
    if (!before && (!cluster || !session.reserve_free_bytes(recording_reserve(cluster)))) {
        session.end();
        defer_job(job, "space_unavailable");
        return false;
    }
    if (!before && !early && !retained && !load_cleanup_snapshot(session)) {
        const bool again = session.valid() && AirSenseState::local_background_allowed();
        session.end();
        defer_job(job, "gc_snapshot");
        return again;
    }
    if (!job && space_cleanup.pending) {
        // Forced collection precedes both backfill and the parked request's
        // final headroom decision; no retry timer or new worker is needed.
        session.set_io_observer(observe_report_io);
        bool progressed = !__atomic_load_n(&artifact_reads, __ATOMIC_ACQUIRE);
        if (index_cleanup_pending()) progressed = maintenance_work(session, MaintenancePhase::IndexGc, cleanup_indexes);
        else if (artifact_cleanup_pending()) progressed = maintenance_work(session, MaintenancePhase::ArtifactGc, cleanup_artifacts);
        if (!index_cleanup_pending() && !artifact_cleanup_pending() && reclaim_oldest_tiles(session)) {
            space_cleanup.pending = false;
            space_cleanup.data = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
            space_cleanup.files = SdStorage::files_revision(SdStorage::FileScope::Reports);
            space_cleanup.epoch = SdStorage::card_epoch();
        }
        const bool yielded = session.yield_requested();
        session.end();
        publish(space_cleanup.pending ? State::Building : State::Ready);
        return progressed || yielded;
    }
    if (!job) {
        if (session.yield_requested()) {
            maintenance_wait("storage_busy");
            session.end();
            publish(State::WaitingStorage, "storage_busy");
            return true;
        }
        if (discover_backfill) {
            // Discover one candidate with the existing owner path, even while
            // one long foreground job remains queued. No extra job slot.
            const auto before_day = backfill_before;
            const auto before_period = backfill_period;
            const auto before_inventory = build_inventory.cursor;
            const bool more = enqueue_backfill(session);
            if (!more || build_inventory.cursor < before_inventory ||
                before_day != backfill_before || before_period != backfill_period) {
                // Both inventory and candidate selection get one turn before
                // the waiting request, even on a fully prepared card.
                backfill_due = false;
                backfill_work_ms = 0;
                foreground_turns = 0;
            }
            session.end();
            publish(State::Building);
            return true;
        }
        const bool more = enqueue_backfill(session);
        const bool cleaning = !more && index_cleanup_pending() &&
            maintenance_work(session, MaintenancePhase::IndexGc, cleanup_indexes);
        // Backfill also stops while the recorder checks STR. Keep the date
        // queued for GC until its replacement report can be verified.
        const bool collecting = !more && !index_cleanup_pending() &&
            artifact_cleanup_pending() && !closed_session_pending() &&
            maintenance_work(session, MaintenancePhase::ArtifactGc, cleanup_artifacts);
        // Rejoin FIFO immediately after a cooperative handoff. A refused begin
        // sleeps on the existing admission hint; no demand exists after end().
        const bool yielded = session.yield_requested();
        session.end();
        finish_maintenance_progress();
        publish(State::Ready);
        return legacy_progressed || yielded || more || (cleaning && index_cleanup_pending()) || (collecting && artifact_cleanup_pending());
    }
    xSemaphoreTake(mutex, portMAX_DELAY);
    const uint32_t current_data = __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE);
    if (job->data_revision != current_data) {
        if (before) job->build.reset();
        clear_assembly(*job);
        job->body.clear();
    }
    job->data_revision = current_data;
    job->code = 0;
    job->error = job->issue = nullptr;
    job->issue_path[0] = 0;
    job->accepted_issue.restore(*job);
    unlock_jobs();
    bool success = false;
    if (__atomic_load_n(&job->cancelled, __ATOMIC_ACQUIRE)) error_body(*job, 410, "cancelled");
    else if (job->output && job->output->visible && !job->window)
        error_body(*job, 409, "report_inputs_changed");
    else if (job->request.revision && job->request.revision != job->data_revision)
        error_body(*job, 409, "stale_revision");
    else {
        bool resumed = true;
        if (job->build && job->request.view != View::Period) {
            Log::ScopedMicros measured(job->prepare_resume_us,
                job->diagnostics && job->request.action == Action::Prepare);
            uint64_t *phase_time = nullptr;
            if (job->preparation) switch (job->preparation->phase) {
                case PrepareWork::Numeric: phase_time = &job->prepare_numeric_us; break;
                case PrepareWork::Events: phase_time = &job->prepare_events_us; break;
                case PrepareWork::Summary: phase_time = &job->prepare_summary_us; break;
                case PrepareWork::Publish: phase_time = &job->prepare_publish_us; break;
            }
            Log::ScopedMicros resumed_phase(phase_time ? *phase_time : job->prepare_resume_us,
                job->diagnostics && job->request.action == Action::Prepare && phase_time);
            const IndexedSession *entry = nullptr;
            for (auto i : sessions_between(job->build->header.day, job->build->header.day))
                if (job->build->matches(index[i], job->build->artifacts)) { entry = &index[i]; break; }
            if (!entry) job->build.reset();
            else {
                ReportArtifact::DayTables::Scope tables(job->preparation ? &job->preparation->tables : nullptr);
                resumed = build_session(session, *job, *entry, *job->build);
            }
        }
        // Resume before repeating day/publication lookups: small recurring SD
        // grants must advance the source, not be consumed by the same prelude.
        if (!resumed) success = false;
        else if (job->request.action == Action::Reindex) success = reindex(session, *job);
        else if (job->request.action == Action::Window) success = window_binary(session, *job);
        else if (job->request.action == Action::Oximetry) {
            if (job->request.part) job->oxi_inputs = oximetry_inputs();
            const int code = ReportOximetry::read(session, job->request.day, job->request.archive,
                                                  job->request.part, job->request.raw, job->body, job->request.archive_id);
            success = code == 200;
            if (!success) error_body(*job, code, code == 409 ? "stale_archive" : "oximetry_unavailable");
        }
        else if (job->request.action == Action::History) {
            if (!job->history) {
                start_json(job->body, revision() + 1, job->data_revision);
                job->body.print("\"day\":%u", last_day(job->request, session.report_before()));
            }
            success = history_json(session, *job);
            if (success) job->body.print("}");
        } else if (job->request.action == Action::Prepare) success = prepare_json(session, *job);
        else success = job->request.action == Action::Days ? days_json(session, *job) : summary_json(session, *job);
        if (success) job->code = 200;
    }
    const auto *interrupted = report_blocked(before, !session.valid());
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    const auto result_generation = retained ? append_generation : catalog_generation;
    const bool lost_scope = retained &&
        (EdfCatalog::Sources::append_dates(source_revision, index_count, catalog_generation, affected) != result_generation ||
         !outside_append(*job, affected, before) ||
         indexed_invalidation != __atomic_load_n(&invalidation_generation, __ATOMIC_ACQUIRE));
    const bool changed = lost_scope || SdStorage::files_revision(SdStorage::FileScope::Reports) != job->files_revision ||
        job->data_revision != __atomic_load_n(&data_revision, __ATOMIC_ACQUIRE) ||
        catalog.generation != result_generation || SdStorage::files_revision(SdStorage::FileScope::Reports) != file_revision;
    const bool yielded = !success && (job->storage_yielded || session.yield_requested());
    bool skipped_source = false;
    if (!before && !success && !interrupted && !changed && !yielded && !job->cancelled &&
        job->request.action == Action::Prepare && job->request.view == View::Day &&
        job->issue && !strcmp(job->issue, "source_read")) {
        const uint16_t day = last_day(job->request);
        for (auto i : sessions_between(day, day)) {
            if (remember_unreadable_source(index[i], *job)) { skipped_source = true; break; }
        }
        error_body(*job, 503, "source_read");
    }
    if (job->background && !interrupted && !changed && !yielded) {
        foreground_turns = 0;
        if (job->request.view == View::Period) ++backfill_period;
        else backfill_before = job->request.day;
        if (!success && job->issue && (!strcmp(job->issue, "partial_source") ||
            !strcmp(job->issue, "source_header") || !strcmp(job->issue, "artifact_lookup") ||
            !strcmp(job->issue, "numeric_files_missing"))) {
            char prefix[96]; uint8_t key[32]; ReportArtifact::Document refused;
            if (job->request.view == View::Period) period_prefix(job->request, prefix);
            else publication_prefix(job->request.day, prefix);
            strcat(prefix, ".refused");
            if (publication_key(job->request, key) && ReportArtifact::document_publish(session, prefix, key,
                reinterpret_cast<const uint8_t *>(job->issue), strlen(job->issue), refused)) {
                auto *entry = publication_entry(job->request.day, job->request.view == View::Day ? 0 : job->request.period, false);
                if (entry && entry->counted_missing) {
                    entry->counted_missing = false;
                    --build_inventory.missing;
                }
            }
        } else if (!success && !skipped_source && (!job->issue || strcmp(job->issue, "recording_headroom"))) background_retry = millis() + 30000;
    }
    if (job->build) job->build->pause();
    if (job->window) job->window->input.file.close();
    if (interrupted || yielded) maintenance_wait(interrupted ? interrupted : "storage_busy");
    observe_report_jobs(true);
    session.end();
    finish_maintenance_progress();
    timing.finish(yielded || interrupted || changed);
    if (success && job->background && job->built_day && job->active_us) {
        ++build_inventory.built;
        build_inventory.build_us += job->active_us;
    }
    finish_backfill_turn(success);
    xSemaphoreTake(mutex, portMAX_DELAY);
    if (job->cancelled || abandoned_window(*job)) error_body(*job, 410, "cancelled");
    else if (job->output && job->output->visible && (changed || interrupted))
        error_body(*job, 409, "report_inputs_changed");
    else if (interrupted || changed || yielded) {
        if (lost_scope || (changed && job->window)) clear_assembly(*job);
        if (!job->preparation && !job->summary && !job->history && !job->window) {
            job->body.~Payload();
            new (&job->body) Payload;
        }
        job->code = 0;
        job->wait_reason = interrupted ? interrupted : changed ? "data_changed" : "storage_yield";
        portENTER_CRITICAL(&status_mux);
        if (job->shared) job->background = false;
        job->state = JobState::Queued;
        portEXIT_CRITICAL(&status_mux);
        unlock_jobs();
        publish(interrupted ? State::Blocked : State::Building, interrupted ? interrupted : "");
        return yielded;
    } else if (!success && !job->code) error_body(*job, 503, job->issue && !strcmp(job->issue, "recording_headroom") ?
        "recording_headroom" : "report_build_failed");
    if (job->code == 200 && job->window) {
        {
            std::lock_guard<std::mutex> lock(job->output->growth);
            job->output->visible = 0;
            job->body.swap(job->output->bytes);
        }
        uint8_t total[4];
        SdStorage::put_le32(total, job->window->samples);
        if (!job->body.write(total, sizeof(total))) error_body(*job, 503, "report_build_failed");
    }
    if (success && !job->cancelled) report_progress(*job, {UINT64_MAX, 0}, false);
    job->build.reset();
    clear_assembly(*job);
    job->completed_ms = millis();
    job->cache_generation = __atomic_load_n(job->request.action == Action::Prepare ? &eviction_generation : &cache_generation, __ATOMIC_ACQUIRE);
    job->artifact_revision = status.artifact_revision;
    complete_job(*job, result_generation);
    log_result(*job, before);
    timing.log();
    unlock_jobs();
    publish(State::Ready);
    return true;
}

bool work_once() {
    // Keep background work visible between consecutive turns, including when a
    // turn publishes Ready but the inventory or collector still has work.
    const bool more = work_turn();
    if (!more && background_turn.exchange(false)) {
        update_demand();
        TaskCoordination::changed(TaskCoordination::Change::Reports);
    }
    return more;
}

void worker(void *) {
    uint32_t logged_stack_minimum = UINT32_MAX;
    while (true) {
        const bool more = work_once();
        if (Log::get_cat_level(CAT_REPORT) >= LOG_DEBUG) {
            const auto minimum = uxTaskGetStackHighWaterMark(nullptr);
            if (minimum < logged_stack_minimum) {
                logged_stack_minimum = minimum;
                Log::logf(CAT_REPORT, LOG_DEBUG,
                    "Report worker stack minimum free=%u/%u bytes\n", unsigned(minimum), unsigned(REPORT_STACK_BYTES));
            }
        }
        if (more) continue;
        Status publication;
        get_status(publication);
        bool pending = false;
        xSemaphoreTake(mutex, portMAX_DELAY);
        const uint32_t now = millis();
        const bool waiting_gc = maintenance_progress[size_t(MaintenancePhase::ArtifactGc)].active;
        uint32_t delivery = 0;
        for (const auto &job : jobs) {
            pending |= job.state == JobState::Queued;
            // All undelivered results must expire. Releasing a reader wakes
            // this semaphore early, including when it delivers the last result.
            if (waiting_gc && job.state == JobState::Complete && !job.readers)
                delivery = std::max(delivery, remaining_delivery_ms(job, now));
        }
        unlock_jobs();
        for (const auto &work : maintenance_progress)
            pending |= work.active && !maintenance_suspended(work.phase);
        const bool retry = background_retry || publication.state == State::WaitingStorage ||
            publication.state == State::Blocked || pending;
        const uint32_t quiet = publication.state == State::Ready ? foreground_wait() : 0;
        uint32_t wait_ms = retry ? 1000 : quiet ? quiet : UINT32_MAX;
        if (delivery) wait_ms = std::min(wait_ms, delivery);
        xSemaphoreTake(wake, wait_ms == UINT32_MAX ? portMAX_DELAY : std::max<uint32_t>(1, pdMS_TO_TICKS(wait_ms)));
    }
}

void artifact_read_released() {
    const bool last = !__atomic_sub_fetch(&artifact_reads, 1, __ATOMIC_ACQ_REL);
    update_demand(true);
    if (last) TaskCoordination::changed(TaskCoordination::Change::Reports);
    if (wake) xSemaphoreGive(wake);
}

}  // namespace

Activity activity() {
    return TaskCoordination::runtime.snapshot().reports.at(millis());
}

void init() {
    if (mutex) return;
    do { next_id = esp_random(); } while (!next_id);
    const auto memory = aircannect::Memory::status();
    if (memory.psram_available) {
        auto *storage = static_cast<Job *>(aircannect::Memory::alloc_large(RETAINED_SLOTS * sizeof(Job), false));
        if (storage) {
            for (size_t i = 0; i < RETAINED_SLOTS; ++i) new (&storage[i]) Job;
            jobs.data = storage;
            jobs.count = RETAINED_SLOTS;
        }
    }
    mutex = xSemaphoreCreateMutex();
    wake = xSemaphoreCreateBinary();
    const auto resume = []() { if (wake) xSemaphoreGive(wake); };
    TaskCoordination::subscribe(TaskCoordination::Worker::Reports, resume);
    StorageBrowser::downloading(resume);
    portENTER_CRITICAL(&status_mux);
    status.supported = true;
    status.jobs.boot_id = next_id;
    status.data_revision = data_revision;
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    if (!mutex || !wake) {
        Log::logf(CAT_REPORT, LOG_ERROR, "EDF worker synchronization allocation failed\n");
        publish(State::Error, "worker_unavailable");
        return;
    }
    aircannect::Memory::set_reclaimer(reclaim_result);
    BaseType_t created = pdFAIL;
    if (aircannect::Memory::psram_available())
        created = xTaskCreatePinnedToCoreWithCaps(worker, "edf_report", REPORT_STACK_BYTES, nullptr, 1,
            &worker_task, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (created != pdPASS)
        created = xTaskCreatePinnedToCoreWithCaps(worker, "edf_report", REPORT_STACK_BYTES, nullptr, 1,
            &worker_task, 0, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (created != pdPASS) {
        Log::logf(CAT_REPORT, LOG_ERROR, "EDF worker task allocation failed\n");
        worker_task = nullptr;
        publish(State::Error, "worker_unavailable");
    }
    tick();
}

void tick() {
    static uint32_t observed_catalog = 0, observed_sources = 0, checked_results = 0;
    static uint32_t loaded_generation = 0, waiting_for_date = 0;
    static bool checked_access = false;
    static OximetryInputs checked_oxi_inputs{};
    const auto conditions = TaskCoordination::conditions();
    const char *storage_error = conditions.storage_blocked();
    const bool readable = !storage_error;
    const auto before = SdStorage::recording_before();
    const bool available = readable && worker_task && (before || AirSenseState::local_background_allowed());
    const uint32_t catalog = EdfCatalog::revision(), files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    bool changed = false, invalidated = false;
    const auto archive = ReportOximetry::identity();
    const auto oxi_inputs = oximetry_inputs();
    EdfCatalog::Status loaded;
    EdfCatalog::get_status(loaded);
    const bool catalog_ahead = loaded.ready && loaded_generation && loaded_generation != loaded.generation && !EdfCatalog::Sources::ready();
    portENTER_CRITICAL(&status_mux);
    if (status.archive_id != archive.id || status.oximetry_revision != archive.version) {
        status.archive_id = archive.id;
        status.oximetry_revision = archive.version;
        changed = true;
    }
    // A deliberate USB unmount pauses reports, not a request to rebuild metadata.
    if (conditions.local && status.mounted != conditions.mounted) {
        status.mounted = conditions.mounted;
        invalidated = true;
        changed = true;
    }
    // Publish the reason and availability together, including the first
    // snapshot after the card returns, before the worker gets another turn.
    const auto previous_state = status.state;
    if (storage_error) changed |= set_state_locked(State::Blocked, storage_error);
    else if (!available && worker_task) changed |= set_state_locked(State::Blocked, "not_idle");
    else if (available && status.state == State::Blocked) changed |= set_state_locked(State::Ready, "");
    const bool state_changed = previous_state != status.state;
    if (status.available != available) { status.available = available; changed = true; }
    if (changed) publish_demand_locked();
    if (status.report_before != before) {
        // The calendar and day=0 change even before the catalog does.
        status.report_before = before;
        status.data_revision = __atomic_add_fetch(&data_revision, 1, __ATOMIC_RELEASE);
        changed = true;
    }
    if (int32_t(files - observed_files) > 0) { observed_files = files; invalidated = true; changed = true; }
    if (loaded.ready && loaded_generation != loaded.generation) {
        if (catalog_ahead) {
            status.data_revision = __atomic_add_fetch(&data_revision, 1, __ATOMIC_RELEASE);
            changed = true;
        }
        loaded_generation = loaded.generation;
    }
    if (invalidated) {
        status.data_revision = __atomic_add_fetch(&data_revision, 1, __ATOMIC_RELEASE);
        __atomic_add_fetch(&invalidation_generation, 1, __ATOMIC_RELEASE);
    }
    if (changed) ++status.revision;
    const auto publication = status.revision;
    const bool check = status.jobs.ready && (checked_results != publication ||
        observed_catalog != catalog || checked_access != readable || checked_oxi_inputs != oxi_inputs);
    portEXIT_CRITICAL(&status_mux);
    if (check) {
        const ResultInputs inputs;
        portENTER_CRITICAL(&status_mux);
        // Do not invalidate a job completed after we sampled the inputs.
        if (status.revision == publication) {
            const auto ready = status.jobs.ready;
            for (size_t i = 0; i < jobs.count; ++i)
                if (status.jobs.completed(i) && inputs.stale(jobs.data[i], status.data_revision)) withdraw_result(i);
            if (ready != status.jobs.ready) ++status.revision;
            checked_results = status.revision;
            checked_access = inputs.readable;
            checked_oxi_inputs = inputs.oxi_inputs;
        }
        portEXIT_CRITICAL(&status_mux);
    }
    if (state_changed) TaskCoordination::changed(TaskCoordination::Change::Reports);
    const uint32_t sources = EdfCatalog::Sources::revision();
    const uint32_t wanted = EdfCatalog::Sources::wanted_day();
    const bool day_checked = waiting_for_date && wanted != waiting_for_date;
    waiting_for_date = wanted;
    if (wake && (changed || observed_catalog != catalog || observed_sources != sources || day_checked)) {
        observed_sources = sources;
        observed_catalog = catalog;
        xSemaphoreGive(wake);
    }
    if (!mutex || xSemaphoreTake(mutex, 0) != pdTRUE) return;
    for (auto &job : jobs) if (job.state != JobState::Free && reusable(job)) reset_job(job);
    unlock_jobs();
}

void get_status(Status &out) {
    portENTER_CRITICAL(&status_mux);
    out = status;
    portEXIT_CRITICAL(&status_mux);
}
uint32_t revision() {
    portENTER_CRITICAL(&status_mux);
    const uint32_t out = status.revision;
    portEXIT_CRITICAL(&status_mux);
    return out;
}

bool submit(const Request &request, uint32_t &id, const char **error) {
    return submit_job(request, id, Delivery::Http, error);
}

bool open_window(const Request &request, StorageBrowser::Ready ready,
                 std::weak_ptr<StorageBrowser::Transfer> &active, const char **error) {
    if (request.action != Action::Window || !ready) return false;
    auto reader = std::shared_ptr<WindowReader>(new (std::nothrow) WindowReader(std::move(ready)));
    if (!reader) { if (error) *error = "report_allocation_failed"; return false; }
    active = reader;
    uint32_t id;
    return submit_job(request, id, Delivery::Http, error, reader);
}

static bool submit_job(const Request &request, uint32_t &id, Delivery delivery, const char **error,
                       const std::shared_ptr<WindowReader> &reader) {
    auto reject = [&](const char *reason) { if (error) *error = reason; return false; };
    if (!valid(request)) return reject("request_invalid");
    Status publication;
    get_status(publication);
    if (!worker_task) return reject("worker_unavailable");
    if (const auto *reason = TaskCoordination::conditions().storage_blocked()) return reject(reason);
    const auto before = SdStorage::recording_before();
    if (!publication.available || before != publication.report_before || (before && !closed_read(request, before)))
        return reject("not_idle");
    if (request.revision && request.revision != publication.data_revision) return reject("stale_revision");
    if (request.action == Action::Oximetry) {
        const auto archive = ReportOximetry::identity();
        if (request.archive_id != archive.id || (!request.part && request.archive != archive.version))
            return reject("stale_revision");
    }
    const bool locked = mutex && xSemaphoreTake(mutex, 0) == pdTRUE;
    bool full = false;
    if (join_active(request, id, full, delivery, reader)) {
        if (locked) unlock_jobs();
        return true;
    }
    if (!locked || full) {
        if (locked) unlock_jobs();
        else if (!full) {
            retry_requested = true;
            // The holder may have released the mutex before we registered.
            if (xSemaphoreTake(mutex, 0) == pdTRUE) unlock_jobs();
        }
        return reject("busy");
    }
    const ResultInputs inputs;
    const bool current_index = inputs.catalog.ready && inputs.catalog.generation == publication.catalog_generation &&
        inputs.files == publication.files_revision;
    Job *slot = nullptr, *delivered = nullptr;
    size_t active = 0;
    bool background_active = false, days_active = false;
    bool early_active = false, early_history_active = false, focused_days_active = false;
    for (auto &job : jobs) {
        if (request.action != Action::Reindex && current_index &&
            !job.cancelled && !job.issue && job.state == JobState::Complete && job.code == 200 &&
            job.request == request && !inputs.stale(job, publication.data_revision) &&
            !(publication.jobs.stale & (uint32_t(1) << (&job - jobs.data))) &&
            (request.action != Action::Days || job.artifact_revision == publication.artifact_revision) &&
            ((request.action != Action::Summary && request.action != Action::History && request.action != Action::Days && request.action != Action::Prepare) ||
             job.cache_generation == __atomic_load_n(request.action == Action::Prepare ? &eviction_generation : &cache_generation, __ATOMIC_ACQUIRE)) &&
            uint32_t(millis() - job.completed_ms) < RETAIN_MS) {
            if (delivery == Delivery::Http) {
                if (job.consumers == UINT16_MAX) { unlock_jobs(); return reject("busy"); }
                ++job.consumers;
                job.shared = true;
                job.completed_ms = millis();
            }
            id = job.id;
            unlock_jobs();
            WindowReader::send(reader, nullptr, id);
            if (delivery == Delivery::CompletionOnly) return true;
            update_demand(true);
            portENTER_CRITICAL(&status_mux);
            ++status.revision;
            portEXIT_CRITICAL(&status_mux);
            return true;
        }
        if (job.state == JobState::Queued || job.state == JobState::Running) {
            portENTER_CRITICAL(&status_mux);
            if (!before || (!job.background && closed_read(job.request, before))) ++active;
            background_active |= job.background;
            if (!job.cancelled && early_calendar_request(job.request, job.background)) {
                if (job.request.action == Action::History) early_history_active = true;
                else early_active = true;
                focused_days_active |= job.request.action == Action::Days;
            }
            portEXIT_CRITICAL(&status_mux);
            days_active |= short_read(job.request.action);
        }
        if (reusable(job)) slot = &job;
        if (evictable(job)) {
            if (job.data_revision != publication.data_revision) slot = &job;
            if (!delivered || int32_t(job.completed_ms - delivered->completed_ms) < 0) delivered = &job;
        }
    }
    // Retention is opportunistic: routine days->summary->series and repeated
    // zooms can reclaim delivered/unpinned slots without a browser delay timer.
    if (!slot) slot = delivered;
    // A backfill and a foreground build must leave room for calendar discovery.
    // Only one extra Days selector is admitted; normal work keeps its bound.
    const bool calendar_slot = short_read(request.action) && active == SLOT_COUNT &&
        background_active && !days_active;
    // A remount can leave both normal slots waiting for the full inventory.
    // The existing extra slot can serve the picker, then its selected night.
    const bool before_audit = active == SLOT_COUNT && early_calendar_request(request) &&
        (request.action == Action::Days ? !focused_days_active : !early_active) &&
        (request.action != Action::History || !early_history_active) &&
        !EdfCatalog::Sources::ready() && !EdfCatalog::Sources::failed();
    if (!slot || (active >= SLOT_COUNT && !calendar_slot && !before_audit)) {
        unlock_jobs();
        return reject("busy");
    }
    if (!reset_job(*slot)) { unlock_jobs(); return reject("busy"); }
    slot->request = request;
    slot->consumers = delivery == Delivery::Http;
    slot->streams[0] = reader;
    slot->id = next_id++;
    if (!next_id) next_id = 1;
    slot->state = JobState::Queued;
    slot->progress.check(millis());
    admit_job(*slot);
    __atomic_add_fetch(&foreground_epoch, 1, __ATOMIC_RELEASE);
    id = slot->id;
    unlock_jobs();
    portENTER_CRITICAL(&status_mux);
    ++status.revision;
    portEXIT_CRITICAL(&status_mux);
    xSemaphoreGive(wake);
    return true;
}

void session_closed(uint16_t day) {
    const auto mount = SdStorage::mount_revision();
    portENTER_CRITICAL(&status_mux);
    closed_date = closed_day = day;
    closed_at = millis();
    waiting_for_str = true;
    closed_job = 0;
    closed_mount = mount;
    portEXIT_CRITICAL(&status_mux);
    if (wake) xSemaphoreGive(wake);
}

void str_attempt_finished(uint16_t day) {
    portENTER_CRITICAL(&status_mux);
    const bool release = waiting_for_str && (!day || day == closed_day);
    if (release) waiting_for_str = false;
    portEXIT_CRITICAL(&status_mux);
    if (release && wake) xSemaphoreGive(wake);
}

// Caller holds status_mux. A result stays published even while the worker
// holds the job mutex for unrelated work.
static bool job_pending_locked(uint32_t id) {
    for (size_t i = 0; id && i < jobs.count; ++i)
        if (status.jobs.ids[i] == id) return status.jobs.pending() & (uint32_t(1) << i);
    return false;
}

bool closed_session_pending() {
    const auto mount = SdStorage::mount_revision();
    portENTER_CRITICAL(&status_mux);
    bool pending = false;
    if (worker_task && status.available && closed_mount == mount &&
        uint32_t(millis() - closed_at) < TaskCoordination::ReportSettleMs) {
        pending = closed_day || job_pending_locked(closed_job);
        if (!pending) closed_job = 0;
    }
    portEXIT_CRITICAL(&status_mux);
    return pending;
}

uint32_t preparation_started(const char *therapy_day, uint32_t now) {
    uint16_t day;
    if (!catalog_day(therapy_day, day)) return now;
    const auto mount = SdStorage::mount_revision();
    portENTER_CRITICAL(&status_mux);
    const auto start = day == closed_date && closed_mount == mount ? closed_at : now;
    portEXIT_CRITICAL(&status_mux);
    return start;
}

bool preparation_pending(const char *therapy_day, uint32_t &id) {
    if (!id) {
        Request request;
        request.action = Action::Prepare;
        if (!therapy_day || !catalog_day(therapy_day, request.day)) return false;
        const char *error = nullptr;
        if (!submit_job(request, id, Delivery::CompletionOnly, &error)) return error && !strcmp(error, "busy");
    }
    portENTER_CRITICAL(&status_mux);
    const bool pending = job_pending_locked(id);
    portEXIT_CRITICAL(&status_mux);
    return pending;
}

void cancel(uint32_t id) {
    if (!mutex || xSemaphoreTake(mutex, 0) != pdTRUE) return;
    for (auto &job : jobs) {
        if (job.id != id) continue;
        portENTER_CRITICAL(&status_mux);
        const bool sole = !job.shared && !job.pinned() && !job.streams[0];
        if (sole) __atomic_store_n(&job.cancelled, true, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&status_mux);
        if (!sole) break;
        if (job.state == JobState::Queued || job.state == JobState::Complete) reset_job(job);
        break;
    }
    unlock_jobs();
    if (wake) xSemaphoreGive(wake);
}

bool resolve_artifact(const SdStorage::Session &session, StorageBrowser::Request &operation,
                      StorageBrowser::CheckFile &check) {
    const size_t length = strlen(operation.selection);
    if (length != 68 || operation.selection[64] != '.') return false;
    const bool document = !strcmp(operation.selection + 65, "abp");
    if (!document && strcmp(operation.selection + 65, "abt")) return false;
    uint8_t digest[32]; size_t decoded;
    if (!aircannect::hex_decode(operation.selection, 64, digest, sizeof(digest), decoded)) return false;
    char path[192], prefix[96];
    const int length_written = snprintf(prefix, sizeof(prefix), "%s/day", operation.path);
    if (length_written <= 0 || size_t(length_written) >= sizeof(prefix)) return false;
    ReportArtifact::DayTables::Scope rows(nullptr, prefix);
    if (ReportArtifact::resolve_content(session, prefix, digest, document, path) != ReportArtifact::Lookup::Ready)
        return false;
    if (!document) {
        check = [](SdStorage::Reader &file) {
            uint8_t header[10];
            return file.read_at(0, header, sizeof(header)) && !memcmp(header, "ABTILE02", 8) &&
                SdStorage::get_le16(header + 8) == ReportArtifact::VERSION;
        };
    }
    snprintf(operation.path, sizeof(operation.path), "%s", path);
    return true;
}

StorageBrowser::StartResult open_artifact(const char *day, const char *digest,
    bool document, StorageBrowser::Request &operation, StorageBrowser::Ready ready,
    std::weak_ptr<StorageBrowser::Transfer> &active) {
    uint16_t parsed = 0;
    if (!day || !catalog_day(day, parsed) || !digest || strlen(digest) != 64)
        return StorageBrowser::StartResult::BadRequest;
    for (const char *p = digest; *p; ++p)
        if (!(*p >= '0' && *p <= '9') && !(*p >= 'a' && *p <= 'f')) return StorageBrowser::StartResult::BadRequest;
    if (document && operation.level) return StorageBrowser::StartResult::BadRequest;
    const auto before = SdStorage::recording_before();
    if (before && (!parsed || parsed >= before)) return StorageBrowser::StartResult::Unavailable;
    operation.report_day = parsed;
    // Admission pins artifact graphs against GC, not unrelated report work.
    __atomic_add_fetch(&artifact_reads, 1, __ATOMIC_ACQ_REL);
    update_demand(true);
    operation.kind = StorageBrowser::Kind::Immutable;
    Paths::day_directory(operation.path, sizeof(operation.path), day);
    snprintf(operation.selection, sizeof(operation.selection), "%s.%s", digest, document ? "abp" : "abt");
    const auto result = StorageBrowser::start(operation, std::move(ready), active,
        artifact_read_released, {}, resolve_artifact);
    if (result != StorageBrowser::StartResult::Started) artifact_read_released();
    return result;
}

int poll(uint32_t id, Result &out) {
    out.reset();
    if (!mutex) return 503;
    Job *job = nullptr;
    int code = 410;
    const auto before = SdStorage::recording_before();
    portENTER_CRITICAL(&status_mux);
    for (size_t i = 0; id && i < jobs.count; ++i) {
        if (status.jobs.ids[i] != id) continue;
        if (before != status.report_before || (status.jobs.stale & (uint32_t(1) << i))) code = 409;
        else if (!status.jobs.completed(i)) code = 202;
        else if (jobs.data[i].readers == UINT16_MAX) code = 503;
        else {
            job = jobs.data + i;
            ++job->readers;
            publish_demand_locked();
        }
        break;
    }
    portEXIT_CRITICAL(&status_mux);
    if (!job) return code;

    out.id_ = id;
    out.readers_ = &job->readers;
    if (job->code == 200 && job->request.action == Action::Oximetry && job->request.part &&
        job->oxi_inputs != oximetry_inputs()) {
        out.reset();
        return 409;
    }
    out.data_ = job->body.c_str();
    out.length_ = job->body.length();
    out.binary_ = job->code == 200 && job->request.action == Action::Window;
    code = job->code;
    if (!out.length_) { out.reset(); return 503; }
    portENTER_CRITICAL(&status_mux);
    if (job->deliveries < job->consumers) ++job->deliveries;
    portEXIT_CRITICAL(&status_mux);
    return code;
}

void Result::reset() {
    if (!id_) return;
    const uint32_t released = std::exchange(id_, 0);
    auto *readers = std::exchange(readers_, nullptr);
    data_ = nullptr;
    length_ = 0;
    const bool last = readers->fetch_sub(1, std::memory_order_release) == 1;
    update_demand(true);
    if (last) TaskCoordination::changed(TaskCoordination::Change::Reports);
    if (xSemaphoreTake(mutex, 0) == pdTRUE) {
        for (auto &job : jobs) if (job.id == released) {
            if (reusable(job)) reset_job(job);
            break;
        }
        unlock_jobs();
    }
    // Collection may be asleep solely because this response pinned selectors.
    if (wake) xSemaphoreGive(wake);
}

}  // namespace EdfReport
#else
namespace EdfReport {
Activity activity() { return {}; }
void init() {}
void tick() {}
void get_status(Status &out) {
    out = {};
    snprintf(out.error, sizeof(out.error), "%s", "unsupported");
}
uint32_t revision() { return 0; }
bool submit(const Request &, uint32_t &, const char **error) {
    if (error) *error = "unsupported";
    return false;
}
void cancel(uint32_t) {}
void session_closed(uint16_t) {}
void str_attempt_finished(uint16_t) {}
bool closed_session_pending() { return false; }
uint32_t preparation_started(const char *, uint32_t now) { return now; }
bool preparation_pending(const char *, uint32_t &) { return false; }
StorageBrowser::StartResult open_artifact(const char *, const char *, bool, StorageBrowser::Request &,
    StorageBrowser::Ready, std::weak_ptr<StorageBrowser::Transfer> &) {
    return StorageBrowser::StartResult::Unavailable;
}
int poll(uint32_t, Result &out) { out.reset(); return 422; }
void Result::reset() { id_ = 0; readers_ = nullptr; data_ = nullptr; length_ = 0; }
}  // namespace EdfReport
#endif

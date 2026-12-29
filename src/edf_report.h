#pragma once

#include <stddef.h>
#include <stdint.h>
#include <atomic>
#include "board.h"
#include "storage_browser.h"
#include "task_coordination.h"

// Local EDF ownership is independent of the UART/ClinicalJobs report path.
namespace EdfReport {

enum class State : uint8_t { Ready, WaitingStorage, Building, Blocked, Error };
enum class Action : uint8_t { Days = 0, Summary = 1, History = 3, Prepare = 4, Reindex = 5, Oximetry = 6, Window = 7 };
enum class View : uint8_t { Day, Period };

constexpr size_t MAX_SESSION_COUNT = 8192;
// In native windows only. The stored MaskPress track is still the PLD mean.
constexpr uint8_t BRP_PRESSURE = 16;
constexpr uint32_t WINDOW_CHANNELS = (1u << (BRP_PRESSURE + 1)) - 1;

struct Request {
    enum Publications : uint8_t { All, Selected, Night, Period };

    Action action = Action::Summary;
    View view = View::Day;
    uint16_t day = 0;       // Native epoch day; zero selects latest catalog day.
    uint16_t period = 1;    // Actual days: 1/7/30/90/180/365, ending at day.
    uint32_t revision = 0;  // Dataset revision, NOT status.revision; zero accepts latest.
    uint32_t archive = 0, part = 0;
    Publications publications = All;
    bool raw = false;
    uint64_t archive_id = 0;
    uint64_t from_ms = 0, to_ms = 0;
    uint32_t channels = 0;
    bool operator==(const Request &other) const;
};

#if AB_STORAGE_HAS_SDCARD
struct JobList {
    static constexpr size_t Capacity = 32;
    uint32_t ids[Capacity] = {};
    uint32_t boot_id = 0;  // Job IDs and data revisions are local to this boot.
    uint32_t ready = 0, stale = 0, last_admitted = 0;
    uint32_t retry_revision = 0;  // Work mutex released after a refused submission.
    uint32_t pending() const { return ~(ready | stale); }
    bool completed(size_t slot) const { return ready & (uint32_t(1) << slot); }
};
#endif

struct Status {
#if AB_STORAGE_HAS_SDCARD
    JobList jobs;
    uint16_t report_before = 0;
#endif
    bool supported = false, mounted = false, available = false;
    State state = State::Blocked;
    uint32_t revision = 0, data_revision = 0, artifact_revision = 0;
    uint32_t oximetry_revision = 0;
    uint64_t archive_id = 0;
    uint32_t catalog_generation = 0, files_revision = 0;
    uint32_t sessions = 0;
    char error[48] = {};
};

// Scheduling hints only. Ready results can coexist with an unfinished GC.
using Activity = TaskCoordination::ReportActivity;

Activity activity();
void init();
void tick();  // Nonblocking maintenance/wakeup; no filesystem or EDF parsing.
void get_status(Status &out);
uint32_t revision();
const char *state_name(State state);
bool valid(const Request &request);

// Immutable selectors, not user filesystem paths. The shared bounded file
// producer serves bytes; no report computation or SD access in HTTP callbacks.
StorageBrowser::StartResult open_artifact(const char *day, const char *digest,
    bool document, StorageBrowser::Request &ranges, StorageBrowser::Ready ready,
    std::weak_ptr<StorageBrowser::Transfer> &active);

#if AB_STORAGE_HAS_SDCARD
// A zero size starts a stream. The last sample count is released only after
// the worker has checked the source revisions. Ready can also run inline.
bool open_window(const Request &request, StorageBrowser::Ready ready,
    std::weak_ptr<StorageBrowser::Transfer> &active, const char **error);
#endif

// Two work jobs, plus one Days slot when background work fills admission.
// Identical active requests coalesce without waiting for the work mutex.
// Completed Reindex requests never coalesce; other result reuse is bounded
// and prefers PSRAM.
// Admission and polling do no SD work. Completion changes status.revision only; source
// invalidation also changes status.data_revision. JSON carries both revisions.
bool submit(const Request &request, uint32_t &id, const char **error = nullptr);
void session_closed(uint16_t day);
// A verified STR record or absence releases that date. Zero releases the
// wait when journals cannot progress, without discarding the recorder's retry.
void str_attempt_finished(uint16_t day);
bool closed_session_pending();
uint32_t preparation_started(const char *therapy_day, uint32_t now);
// Start with id=0. Retry busy admission within the same bounded wait as the job.
bool preparation_pending(const char *therapy_day, uint32_t &id);
void cancel(uint32_t id);
// Cancellation is best-effort for sole requests; coalesced jobs are not cancelled
// by one consumer. Pinned results remain valid until their last lease releases.

// Immutable payload pinned until reset/destruction, including after invalidation
// or cancellation. The HTTP owner releases its lease on completion/disconnect.
class Result {
public:
    Result() = default;
    ~Result();
    Result(const Result &) = delete;
    Result &operator=(const Result &) = delete;
    Result(Result &&other) noexcept;
    bool available() const { return id_ != 0; }
    bool binary() const { return available() && binary_; }
    size_t length() const { return length_; }
    size_t read(size_t offset, char *out, size_t capacity) const;
    void reset();

private:
    friend int poll(uint32_t id, Result &out);
    uint32_t id_ = 0;
    std::atomic<uint16_t> *readers_ = nullptr;
    const char *data_ = nullptr;
    size_t length_ = 0;
    bool binary_ = false;
};

// 202 only while queued or running. Completed bodies can be leased independently
// of the work mutex. Withdrawn IDs return 409; unknown/expired IDs return 410.
int poll(uint32_t id, Result &out);

}  // namespace EdfReport

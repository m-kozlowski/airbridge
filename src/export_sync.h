#pragma once

#include <array>
#include <memory>
#include <stdint.h>

#include "edf_catalog.h"
#include "export_destination.h"
#include "task_coordination.h"

namespace Config { class SectionDraft; }

namespace ExportSync {

enum class Action : uint8_t { Sync, Check, Repair, Reconcile };

enum class State : uint8_t {
    Unsupported,
    Disabled,
    Idle,
    Pending,
    Working,
    Error,
};

enum class CheckState : uint8_t { NotRun, Pending, Working, Passed, Failed };

struct CheckResult {
    CheckState state;
    char error[96];

    bool active() const { return state == CheckState::Pending || state == CheckState::Working; }
};

struct CheckStatus : CheckResult {
    uint32_t config_revision;
};

struct TestStatus : CheckResult {
    uint32_t id, team_id;
};

struct Backlog {
    bool known;
    uint32_t files;
    uint32_t sessions;
    uint32_t waiting_sessions;
    uint32_t config_revision;
    uint32_t catalog_generation;
    uint32_t files_revision;
    uint32_t source_revision;
    uint32_t session_files_revision;
    char error[48];
    uint32_t selection_revision;

    // Session markers can be durable before the final day confirmation.
    bool outstanding(uint32_t supplements = 0) const {
        return sessions || files > supplements;
    }
};

struct Activity {
    char phase[24];
    char wait[24];
    char file[128];
};

struct RunTotals {
    bool available;
    bool success;
    uint32_t finished_epoch;
    uint32_t files_uploaded;
    uint32_t files_skipped;
    uint64_t bytes_uploaded;
    char error[96];
};

struct RunOutcome : RunTotals {
    uint32_t files_attached;
    uint32_t import_id;
    char import_status[32];
    char import_uuid[37];
};

struct RunFields {
    bool supported;
    State state;
    bool maintenance;
    bool retry_pending;
    uint32_t files_seen;
    bool has_files;
    uint32_t files_uploaded;
    uint32_t files_skipped;
    uint64_t bytes_uploaded;
    uint32_t last_sync_epoch;
    char current_day[9];
    char last_error[96];
    CheckStatus check;
    Backlog backlog;
    uint32_t result_revision;
    uint32_t retry_at_epoch;
    const char *retry_reason = "";

    void clear_retry() {
        retry_pending = false;
        retry_at_epoch = 0;
        retry_reason = "";
    }

    bool occupied(bool manual = false) const {
        return check.active() ||
            ((state == State::Pending || state == State::Working) && !(manual && maintenance));
    }

    void start_transfer() {
        clear_retry();
        files_seen = files_uploaded = files_skipped = 0;
        bytes_uploaded = 0;
        current_day[0] = 0;
    }
};

// Shares retain just the file totals. Expand into the common public
// snapshot when a caller asks for it.
template<class Outcome>
struct RunStatus : RunFields {
    Outcome last_run;

    bool bind_results(uint32_t revision) {
        if (result_revision == revision) return false;
        const bool changed = result_revision != 0;
        result_revision = revision;
        if (!changed) return false;
        last_run = {};
        start_transfer();
        last_sync_epoch = 0;
        last_error[0] = 0;
        state = State::Idle;
        return true;
    }
};

struct Status : RunStatus<RunOutcome> {
    Activity activity;
};

struct ImportStatus {
    uint32_t files_attached;
    uint32_t import_id;
    char import_status[32];
    char import_uuid[37];
    char failed_reason[48];
    char failed_oximetry_reason[48];
    char failed_root_reason[48];
    char first_failed_root[sizeof("Identification.tgt")];
    uint8_t failed_root_files;
    bool oximetry_requires_premium;
    uint32_t failed_days;
    char first_failed_day[9];
    uint32_t invalid_journals;
    char first_invalid_day[9];
    uint32_t failed_oximetry_files;
    char first_failed_oximetry_day[9];

    const char *warning() const {
        if (invalid_journals) return "day_journal_invalid";
        if (failed_days) return "import_failed";
        if (failed_root_files) return "root_file_failed";
        if (oximetry_requires_premium) return "oximetry_requires_premium";
        return failed_oximetry_files ? "oximetry_import_failed" : "";
    }
};

struct ImportFields {
    enum class Attachments : uint8_t { None, LastRun, Both };

    bool uuid = false;
    Attachments attachments = Attachments::None;
    bool refusals = false;
    bool premium = false;

    constexpr bool current_attachments() const { return attachments == Attachments::Both; }
    constexpr bool last_attachments() const { return attachments != Attachments::None; }
    constexpr bool needs_imports() const { return uuid || current_attachments() || refusals || premium; }

    // Only published values may affect warnings or trigger a new SSE delta.
    void select(RunOutcome &last, ImportStatus *current) const {
        if (!last_attachments()) last.files_attached = 0;
        if (uuid) last.import_id = 0;
        else last.import_uuid[0] = 0;
        if (!current) return;
        if (!current_attachments()) current->files_attached = 0;
        if (uuid) current->import_id = 0;
        else current->import_uuid[0] = 0;
        if (!refusals) {
            current->failed_reason[0] = current->failed_oximetry_reason[0] = 0;
            current->first_failed_root[0] = current->failed_root_reason[0] = 0;
            current->failed_root_files = 0;
        }
        if (!premium) current->oximetry_requires_premium = false;
    }
};

struct CloudStatus : RunStatus<RunOutcome>, ImportStatus {};

struct PublicationStamp {
    uint32_t exports, catalog, files, network, sources, session_files;
    std::array<uint32_t, unsigned(Engine::Count)> config;
    int system, rop;
    bool mounted, local, media_lost, backlog_pending, foreground;

    bool operator==(const PublicationStamp &other) const {
        return exports == other.exports && config == other.config &&
            catalog == other.catalog && files == other.files &&
            sources == other.sources && session_files == other.session_files &&
            network == other.network && system == other.system && rop == other.rop &&
            mounted == other.mounted && local == other.local && media_lost == other.media_lost &&
            backlog_pending == other.backlog_pending &&
            foreground == other.foreground;
    }
};

void init();
void therapy_started();
void therapy_ended();
// Called in order by the recorder task. Only str_changed runs under SD.
void recording_started();
void recording_closed(const EdfCatalog::Entry &entry);
void str_changed(const EdfCatalog::Entry &entry);
void str_settled();
void recording_progress(bool have_storage, bool collecting);
// A repair range is inclusive; one date selects a day, empty selects all local days.
// Engines reject operations they cannot implement, without enqueuing any work.
bool request_manual(Engine engine, Action action = Action::Sync,
                    const char *from = nullptr, const char *to = nullptr,
                    const char **error = nullptr);
// Only the command and then its transfer own the submitted credentials.
using TestSettings = std::unique_ptr<Config::SectionDraft>;
TestSettings prepare_test(Engine engine);
uint32_t request_test(Engine engine, TestSettings settings, const char *&error);

bool parse_engine(const char *name, Engine &engine);
const char *engine_name(Engine engine);
void request_backlog_refresh(bool files_changed = false);
uint32_t revision();
PublicationStamp publication_stamp();
bool busy();             // Includes queued exports and connection tests.
void get_status(Engine id, Status &out, ImportStatus *imports = nullptr);
const char *action_blocked(Engine engine, Action action);
const char *state_name(State state);
const char *check_state_name(CheckState state);

}  // namespace ExportSync

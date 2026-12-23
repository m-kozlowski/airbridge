#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "export_sleephq.h"

#include <algorithm>

#include "crc.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "oxi_export.h"
#include "oxi_ble.h"
#include "report_oximetry.h"
#include "sleephq_oximetry.h"
#include "tls_memory.h"

namespace ExportSync::Worker {

SourceWindow sleephq_recordings() {
    return {SdStorage::files_revision(SdStorage::FileScope::OximetryExport),
            ReportOximetry::export_identity().version, OxiBle::recordings_revision()};
}

constexpr uint32_t SLEEPHQ_IDLE_TIMEOUT_MS = 5 * 60 * 1000UL;

static void publish_sleephq_progress(
    void *context, const SleepHqSync::Progress &progress) {
    auto *run = static_cast<RunContext *>(context);
    const auto &published = engine_adapter(run->request->engine)->published;
    portENTER_CRITICAL(published.mux);
    published.value.files_seen = progress.files_seen;
    published.value.files_uploaded = progress.files_uploaded;
    published.value.files_skipped = progress.files_skipped;
    published.imports->files_attached = progress.files_attached;
    published.value.bytes_uploaded = progress.bytes_uploaded;
    published.imports->import_id = progress.import_id;
    copy_text(published.value.current_day,
              sizeof(published.value.current_day), progress.current_day);
    copy_text(published.imports->import_status,
              sizeof(published.imports->import_status), progress.import_status);
    portEXIT_CRITICAL(published.mux);
    publish_change();
    if (run->progress) {
        run->progress->phase = progress.phase ? progress.phase : "inventory";
        check_export_progress(*run);
    }
}

static bool snapshot_sleephq_config(const SleepHqProfile &profile, SleepHqSync::Config &out,
                                    uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (!profile_current(profile, out, revision, error, error_size, require_enabled)) return false;
    const AirBridgeConfig &config = Config::get();
    if ((config.*profile.client_id).isEmpty() ||
        (config.*profile.client_secret).isEmpty()) {
        copy_text(error, error_size, "credentials_missing");
        return false;
    }
    if ((config.*profile.client_id).length() >= sizeof(out.client_id) ||
        (config.*profile.client_secret).length() >= sizeof(out.client_secret) ||
        (config.*profile.team).length() >= sizeof(out.team_id) ||
        (config.*profile.device).length() >= sizeof(out.device_id) ||
        (config.*profile.oximetry_source).length() >= sizeof(out.oximetry_source)) {
        copy_text(error, error_size, "configuration_too_long");
        return false;
    }
    copy_text(out.client_id, sizeof(out.client_id),
              (config.*profile.client_id).c_str());
    copy_text(out.client_secret, sizeof(out.client_secret),
              (config.*profile.client_secret).c_str());
    copy_text(out.team_id, sizeof(out.team_id),
              (config.*profile.team).c_str());
    copy_text(out.device_id, sizeof(out.device_id),
              (config.*profile.device).c_str());
    out.prefer_bin = (config.*profile.prefer_bin);
    copy_text(out.oximetry_source, sizeof(out.oximetry_source), (config.*profile.oximetry_source).c_str());
    return true;
}

uint32_t sleephq_retry_delay(const char *error, uint8_t attempt) {
    bool retryable = false;
    if (strncmp(error, "http_", 5) == 0) {
        unsigned code = 0;
        char extra = 0;
        retryable = sscanf(error, "http_%u%c", &code, &extra) == 1 &&
            (code == 404 || code == 408 || code == 429 || (code >= 500 && code <= 599));
    } else {
        static const char *const transient[] = {
            "connect_failed", "write_failed", "response_header_failed",
            "response_incomplete", "operation_timeout", "import_process_timeout",
            "import_missing", "import_closed_before_upload",
            "http_client_alloc_failed", "request_alloc_failed", "token_alloc_failed",
            "request_header_alloc_failed", "response_alloc_failed", "upload_buffer_alloc",
            "catalog_not_ready", "catalog_read", "storage_unavailable", "state_directory",
            "local_open", "local_read_short", "inflight_write", "inflight_remove",
            "done_marker_write", "source_changed", "source_read_failed", "day_not_ready",
            "remote_inventory_changed", "hash_buffer_alloc", "day_inventory_alloc", "file_list_item_alloc",
        };
        for (const char *value : transient)
            if (strcmp(error, value) == 0) { retryable = true; break; }
    }
    return retryable ? export_retry_delay(attempt) : 0;
}

static void publish_sleephq_retry(const SleepHqProfile &profile) {
    const auto &retry = profile.state.retry;
    auto &status = profile.state.status;
    const int32_t left = int32_t(retry.due_ms - millis());
    const uint32_t retry_at = retry.pending
        ? static_cast<uint32_t>(time(nullptr)) + (left > 0 ? left / 1000 : 0) : 0;
    portENTER_CRITICAL(&profile.state.mux);
    status.retry_pending = retry.pending;
    status.retry_at_epoch = retry_at;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

void set_sleephq_retry(const SleepHqProfile &profile, uint32_t delay_ms = 0) {
    auto &retry = profile.state.retry;
    retry.pending = delay_ms != 0;
    retry.due_ms = millis() + delay_ms;
    publish_sleephq_retry(profile);
}

void restore_sleephq_repair(const SleepHqProfile &profile) {
    auto &saved = profile.state.suspended_repair;
    if (!saved.pending) return;
    if (saved.config_revision == Config::revision(profile.section) &&
        saved.mount == SdStorage::mount_revision() &&
        (!saved.selecting || saved.selection_revision == Config::selection_revision(profile.section))) {
        profile.state.retry = saved;
        publish_sleephq_retry(profile);
    }
    saved = {};
}

void reset_sleephq_retry(const SleepHqProfile &profile, uint32_t revision) {
    auto &retry = profile.state.retry;
    auto &status = profile.state.status;
    if (retry.config_revision != revision || retry.mount != SdStorage::mount_revision()) {
        portENTER_CRITICAL(&profile.state.mux);
        status.failed_days = 0;
        status.first_failed_day[0] = 0;
        status.invalid_journals = 0;
        status.first_invalid_day[0] = 0;
        status.failed_oximetry_files = 0;
        status.first_failed_oximetry_day[0] = 0;
        portEXIT_CRITICAL(&profile.state.mux);
    }
    retry = {};
    retry.config_revision = revision;
    retry.mount = SdStorage::mount_revision();
    set_sleephq_retry(profile);
}

uint32_t sleephq_resource_wait(const char *error) {
    return !strcmp(error, "tls_heap_guard") ? SleepHqRetry::HeapCheckMs : 0;
}

uint32_t prepare_sleephq_retry(const SleepHqProfile &profile, Request &request) {
    const auto &job = profile.state.retry;
    if (job.deferred && !aircannect::TlsMemory::admission().available) {
        set_sleephq_retry(profile, SleepHqRetry::HeapCheckMs);
        return SleepHqRetry::HeapCheckMs;
    }
    request.retry_supplement = job.supplement;
    request.window = job.window;
    copy_text(request.entry.therapy_day, sizeof(request.entry.therapy_day), job.therapy_day);
    copy_text(request.from_day, sizeof(request.from_day), job.from_day);
    copy_text(request.to_day, sizeof(request.to_day), job.to_day);
    return 0;
}

static void sleephq_failed(const SleepHqProfile &profile, const char *error, const SleepHqSync::Progress &progress = {},
                           const char *request = "") {
    auto &retry = profile.state.retry;
    const auto wait = sleephq_resource_wait(error);
    retry.deferred = wait != 0;
    const auto server = profile.state.server.remaining(retry.config_revision, millis());
    const uint32_t delay_ms = server ? server : wait ? wait : sleephq_retry_delay(error, retry.attempt);
    if (delay_ms && !retry.deferred && retry.attempt < UINT8_MAX)
        ++retry.attempt;
    // A terminal result for one command or file says nothing about the
    // next recording. Only explicit account failures apply across scopes.
    retry.blocked = !strcmp(error, "credentials_missing") || !strcmp(error, "not_configured") ||
        !strcmp(error, "configuration_too_long") || !strcmp(error, "invalid_team_or_device_id") ||
        !strcmp(error, "device_not_in_team") || !strcmp(error, "http_401") || !strcmp(error, "http_403") ||
        (!strcmp(error, "http_400") && !strcmp(request, "POST /oauth/token"));
    auto &diagnostics = export_progress[size_t(profile.id)];
    if (diagnostics.active)
        note_export_progress(diagnostics, progress.phase ? progress.phase : "admission",
                             delay_ms ? "retry_backoff" : "failed", delay_ms != 0);
    engine_adapter(profile.id)->set_state(State::Error, error);
    set_sleephq_retry(profile, delay_ms);
    retry.delay_source = server ? "Retry-After" : wait ? "tls_heap" : delay_ms ? "backoff" : "none";
    const auto level = delay_ms ? LOG_WARN : LOG_ERROR;
    Log::logf(CAT_EXPORT, level, "[SLEEPHQ] Sync %s: %s\n", retry.deferred ? "deferred" : "failed", error);
    Log::logf(CAT_EXPORT, level, "[SLEEPHQ] day=%s phase=%s import=%lu retry=%lus source=%s attempt=%u\n",
              progress.current_day[0] ? progress.current_day : "-", progress.phase ? progress.phase : "admission",
              (unsigned long)progress.import_id, (unsigned long)(delay_ms / 1000),
              retry.delay_source, unsigned(retry.attempt));
    if (*request) Log::logf(CAT_EXPORT, level, "[SLEEPHQ] request=%s\n", request);
    if (progress.file[0]) Log::logf(CAT_EXPORT, level, "[SLEEPHQ] file=%s\n", progress.file);
}

template<class Visit>
static bool selected_oximetry(const std::string &account, const char *preference, const char *from,
                         const char *to, bool prefer_bin, bool count_only, Visit visit, RunContext &run,
                         char *error = nullptr, size_t error_size = 0,
                         const SleepHqOximetry::CheckUpload &check_upload = {}, SleepHqOximetry::Cursor *cursor = nullptr,
                         uint32_t *next_check = nullptr) {
    if (!*preference) return true;
    time_t deadline = 0;
    bool ready;
    const auto policy = OxiBle::recordings_revision();
    const auto ok = SleepHqOximetry::sync(storage, account, preference, from, to, count_only, visit,
        [&] {
            if (OxiBle::recordings_revision() != policy) return true;
            if (!run_aborted(&run)) return false;
            if (!run.storage_yielded || !storage.valid()) return true;
            // Keep the overlap decisions for the rest of this archive.
            run.budget.left = 0;
            return false;
        },
        OxiBle::recordings_enabled, time(nullptr), deadline, ready, prefer_bin, policy, check_upload, cursor, &run.budget);
    if (!ready && error) copy_text(error, error_size, "catalog_not_ready");
    if (ok && next_check) *next_check = static_cast<uint32_t>(deadline);
    return ok;
}

static bool shq_oximetry(const SleepHqSync::Config &config, SleepHqSync::Run &sync,
                         const Request &request, RunContext &run, SleepHqSync::Progress &progress,
                         char *error, size_t error_size, SleepHqOximetry::Cursor &cursor) {
    using SleepHqOximetry::VisitResult;
    // If the archive changed, the walk starts over. Count earlier
    // rejections again only on that fresh pass.
    bool first = true;
    progress.next_step = false;
    const auto begin_walk = [&] {
        if (first && !cursor.restored) {
            progress.failed_oximetry_files = 0;
            progress.first_failed_oximetry_day[0] = 0;
        }
        first = false;
    };
    const auto ok = selected_oximetry(ox_account(request.engine, SleepHqSync::account_hash(config)),
        config.oximetry_source, request.from_day, request.to_day, config.prefer_bin, false, [&](const OxiExport::File &f) {
            begin_walk();
            if (progress.issued || run.storage_yielded) {
                progress.next_step = true;
                return VisitResult::Deferred;
            }
            const auto journal = f.receipt + ".import";
            if (!storage.ensure_parent(journal.c_str(), false)) return VisitResult::Error;
            if (sync.sync_oximetry_file(storage, f.local.c_str(), f.ring_number, f.csv_local_start,
                    f.size, journal.c_str(), f.stamp.modified, f.stamp.prefix, run.operation, progress,
                    publish_sleephq_progress, &run, error, error_size, request.action == Action::Repair))
                return VisitResult::Confirmed;
            if (progress.poll_delay_ms || progress.next_step) return VisitResult::Deferred;
            if (strcmp(error, "import_failed")) return VisitResult::Error;
            if (!progress.failed_oximetry_files)
                copy_text(progress.first_failed_oximetry_day, sizeof(progress.first_failed_oximetry_day), progress.current_day);
            ++progress.failed_oximetry_files;
            Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] Oximetry pending: %s import=%lu\n",
                      f.relative.c_str(), (unsigned long)progress.import_id);
            error[0] = 0;
            return VisitResult::Rejected;
        }, run, error, error_size, [&](const char *name, const auto &prior, bool &found) {
            if (progress.issued || run.storage_yielded) return progress.again();
            return sync.oximetry_uploaded(name, prior, found, run.operation, progress, error, error_size);
        }, &cursor);
    if (run.budget.more) return progress.again();
    if (ok) begin_walk();
    if ((progress.poll_delay_ms || progress.next_step) && !cursor.archive) {
        progress.next_step = false;
        progress.poll_delay_ms = 0;
        copy_text(error, error_size, "oximetry_checkpoint");
        return false;
    }
    return ok;
}

struct SleepHqTransfer final : TransferSteps {
    const SleepHqProfile &profile;
    const Request &request;
    RunContext &run;
    EdfCatalog::Status catalog;
    const uint32_t files_revision;
    ExportRecords::SessionReceipts receipts;
    uint32_t first = catalog.entries, waiting_sessions = 0;
    SleepHqSync::Config config;
    SleepHqSync::Progress progress{};
    SleepHqOximetry::Cursor ox_cursor{};
    uint32_t confirmed_days = 0;
    const SyncScope scope = request.scope();
    SleepHqSync::Run sync;
    const uint32_t account = SleepHqSync::account_hash(config);
    uint32_t remaining = catalog.entries;
    uint32_t selected_days = 0, failed_days = 0, invalid_journals = 0;
    char date[9]{}, first_failed_day[9]{}, first_invalid_day[9]{};
    char error[96]{};
    bool processing_pending = false, backlog_changed = false;
    enum class Phase { Resume, Catalog, Day, Oximetry };
    Phase phase = scope == SyncScope::Recording ? Phase::Day : scope == SyncScope::Supplement ? Phase::Oximetry :
        request.action == Action::Repair ? Phase::Catalog : Phase::Resume;

    SleepHqTransfer(const SleepHqProfile &owner, TransferSlot &slot, const EdfCatalog::Status &index, uint32_t revision,
                    const SleepHqSync::Config &settings)
        : profile(owner), request(slot.request), run(slot.context), catalog(index), files_revision(revision),
          config(settings),
          sync(config, export_storage_access, &run, scope == SyncScope::Recording ? nullptr : &receipts) {
        run.transfer_progress = &progress;
        if (scope == SyncScope::Recording) copy_text(date, sizeof(date), request.entry.therapy_day);
    }

    void release_transport() override {
        receipts.clear();
        sync.release_transport();
    }

    bool durable_state_pending() const override { return progress.waiting_sd; }
    bool between_operations() const override { return !sync.upload_active(); }
    const char *wait_reason() const override { return "import_status"; }

    bool pause() override {
        receipts.clear();
        return sync.pause_for_yield(storage);
    }

    bool includes(const char *day) const {
        if (scope == SyncScope::Recording) return !strcmp(day, request.entry.therapy_day);
        return scope == SyncScope::Full || (strcmp(day, request.from_day) >= 0 && strcmp(day, request.to_day) <= 0);
    }

    bool continue_after_date(bool ok) {
        if (ok) return true;
        if (scope == SyncScope::Recording && !strcmp(error, "day_not_found")) {
            error[0] = 0;
            return true;
        }
        if (!strcmp(error, "import_still_processing")) {
            processing_pending = true;
            error[0] = 0;
            return true;
        }
        if (!strcmp(error, "day_journal_invalid")) {
            ++invalid_journals;
            if (!first_invalid_day[0]) copy_text(first_invalid_day, sizeof(first_invalid_day), progress.current_day);
        } else if (!strcmp(error, "import_failed")) {
            ++failed_days;
            if (!first_failed_day[0]) copy_text(first_failed_day, sizeof(first_failed_day), progress.current_day);
        } else return false;
        Log::logf(CAT_EXPORT, LOG_WARN, "[SLEEPHQ] Day %s pending: %s\n", progress.current_day, error);
        error[0] = 0;
        return true;
    }

    Step step() override {
        error[0] = 0;
        progress.poll_delay_ms = 0;
        progress.issued = false;
        if (progress.waiting_sd) {
            if (!sync.resume_reply(storage, progress, error, sizeof(error))) return Step::Failed;
            return Step::Next;
        }
        // Hold the date across yields. A resumed upload must not pass
        // through visited() or the receipt check a second time.
        if (phase == Phase::Catalog && !remaining) phase = Phase::Oximetry;
        if (phase != Phase::Catalog) {
            const bool ox = phase == Phase::Oximetry;
            SleepHqSync::BacklogChanges changes{};
            bool ok;
            if (ox) {
                if (!run.selecting) {
                    const auto revision = Config::selection_revision(run.section);
                    if (!snapshot_sleephq_config(profile, config, run.config_revision, error, sizeof(error)))
                        return Step::Failed;
                    run.selecting = profile.state.retry.selecting = true;
                    run.selection_revision = profile.state.retry.selection_revision = revision;
                    if (run.selection_changed()) return Step::Failed;
                }
                receipts.clear();
                ok = shq_oximetry(config, sync, request, run, progress, error, sizeof(error), ox_cursor);
            } else if (phase == Phase::Resume) {
                ok = sync.resume(storage, run.operation, progress,
                    publish_sleephq_progress, &run, error, sizeof(error), &changes);
            } else {
                ok = sync.sync_day(storage, date, request.action == Action::Repair,
                    run.operation, progress, publish_sleephq_progress, &run, error, sizeof(error), &changes);
            }
            if (!ok) {
                if (auto delay = sync.retry_after_ms())
                    profile.state.server = {run.config_revision, millis(), delay};
            }
            if (changes.day_confirmed) {
                ++confirmed_days;
                profile.state.retry.attempt = 0;
            }
            backlog_changed |= changes.other_entries;
            if (progress.next_step) return Step::Next;
            if (progress.poll_delay_ms) {
                wait_ms = progress.poll_delay_ms;
                return Step::Paused;
            }
            if (!ok && run.storage_yielded) return Step::Paused;
            if (!ok && sync.refresh_pending()) {
                sync.clear_refresh();
                return Step::Next;
            }
            if (ox) return ok ? Step::Done : Step::Failed;
            if (!continue_after_date(ok)) return Step::Failed;
            phase = Phase::Catalog;
            return scope == SyncScope::Recording ? Step::Done : Step::Next;
        }
        if (request.action != Action::Repair && skip_complete_month(remaining, first, request.engine,
                account, catalog.generation, receipts)) {
            --remaining;
            return Step::Next;
        }
        const uint32_t ordinal = --remaining;
        EdfCatalog::Entry entry;
        if (!storage.run([&](fs::FS &) { return EdfCatalog::read(ordinal, entry); })) {
            copy_text(error, sizeof(error), "catalog_read");
            return Step::Failed;
        }
        if (!entry.recording_ready()) {
            ++waiting_sessions;
            return Step::Next;
        }
        if (!includes(entry.therapy_day) || sync.visited(ordinal)) return Step::Next;
        run.progress_step = uint64_t(catalog.entries - ordinal) << 32;
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        advance_export(run, 0, "day_inventory");
        if (request.action != Action::Repair) {
            SleepHqSync::PendingFiles files;
            bool incomplete;
            if (!SleepHqSync::pending_files(storage, config, entry, files, incomplete,
                                            error, sizeof(error), &receipts)) return Step::Failed;
            if (!incomplete) return Step::Next;
        }
        ++selected_days;
        phase = Phase::Day;
        copy_text(date, sizeof(date), entry.therapy_day);
        return Step::Next;
    }

    void log_partial(uint32_t, bool) const override {
        Log::logf(CAT_EXPORT, run.storage_yielded ? LOG_DEBUG : LOG_INFO,
                  "[SLEEPHQ] Partial days=%u uploaded=%u attached=%u present=%u bytes=%llu\n",
                  confirmed_days, progress.files_uploaded, progress.files_attached,
                  progress.files_skipped, (unsigned long long)progress.bytes_uploaded);
    }

    bool finish(bool success) override {
        auto &status = profile.state.status;
        const auto &engine = *engine_adapter(request.engine);
        const bool pending_dates = failed_days || invalid_journals || processing_pending || progress.failed_oximetry_files;
        if (backlog_changed || pending_dates) {
            portENTER_CRITICAL(&profile.state.mux);
            status.backlog = {};
            portEXIT_CRITICAL(&profile.state.mux);
            request_backlog_refresh();
            publish_change();
        }

        if (success && request.action == Action::Repair && !selected_days && !progress.files_seen) {
            copy_text(error, sizeof(error), "day_not_found");
            success = false;
        }

        if (!success || run_interrupted(run)) {
            if (run_interrupted(run)) engine.set_state(State::Idle);
            else sleephq_failed(profile, error[0] ? error : "sleephq_sync_failed",
                                progress, sync.last_request());
            run.transfer_progress = nullptr;
            return false;
        }

        // A range repair proves only its selected days, never the global queue.
        const Backlog completed = pending_dates || scope != SyncScope::Full ? Backlog{} :
            completed_backlog(request.engine, run, catalog, files_revision, waiting_sessions);
        const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
        portENTER_CRITICAL(&profile.state.mux);
        status.last_sync_epoch = epoch;
        status.current_day[0] = 0;
        if (scope != SyncScope::Range && !pending_dates) status.backlog = completed;
        if (scope != SyncScope::Recording && (scope != SyncScope::Range || progress.failed_oximetry_files ||
            (status.failed_oximetry_files == 1 && includes(status.first_failed_oximetry_day)))) {
            status.failed_oximetry_files = progress.failed_oximetry_files;
            copy_text(status.first_failed_oximetry_day, sizeof(status.first_failed_oximetry_day),
                      progress.first_failed_oximetry_day);
        }
        if (scope != SyncScope::Supplement) {
            // A successful partial run can clear a warning only if it covered the sole affected date.
            const auto update_dates = [&](uint32_t &count, char (&first_day)[9], uint32_t found, const char *day) {
                if (found || scope == SyncScope::Full || (count == 1 && includes(first_day))) {
                    count = found;
                    copy_text(first_day, sizeof(first_day), day);
                }
            };
            update_dates(status.failed_days, status.first_failed_day, failed_days, first_failed_day);
            update_dates(status.invalid_journals, status.first_invalid_day, invalid_journals, first_invalid_day);
        }
        status.last_error[0] = 0;
        capture_run_outcome(status.last_run, status, true, epoch);
        __atomic_store_n(&status.state, State::Idle, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&profile.state.mux);
        publish_change();
        reset_sleephq_retry(profile, run.config_revision);
        run.transfer_progress = nullptr;
        return true;
    }
};

bool start_sleephq(const SleepHqProfile &profile, TransferSlot &slot) {
    auto &retry = profile.state.retry;
    auto &status = profile.state.status;
    const auto &request = slot.request;
    auto &run = slot.context;
    const auto &engine = *engine_adapter(request.engine);
    portENTER_CRITICAL(&profile.state.mux);
    status.start_transfer();
    status.files_attached = 0;
    status.import_id = 0;
    status.import_status[0] = 0;
    copy_text(status.current_day, sizeof(status.current_day), request.entry.therapy_day);
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();

    if (request.kind == RequestKind::Retry && retry.delay_source)
        Log::logf(CAT_EXPORT, LOG_INFO, "[SLEEPHQ] Retry attempt=%u source=%s\n",
                  unsigned(retry.attempt), retry.delay_source);

    const uint32_t config_revision = run.config_revision;
    // A repair cannot be inferred from inventory. Only another explicit
    // repair replaces its range. A newer sync has its own retry interval.
    if (request.action == Action::Repair && request.kind == RequestKind::Manual)
        profile.state.suspended_repair = {};
    if (request.action != Action::Repair && retry.pending && retry.action == Action::Repair)
        profile.state.suspended_repair = retry;
    if (request.kind == RequestKind::Manual ||
        (request.kind == RequestKind::PostTherapy && retry.pending) ||
        retry.config_revision != config_revision)
        reset_sleephq_retry(profile, config_revision);
    retry.deferred = false;
    retry.selecting = false;
    retry.action = request.action;
    retry.supplement = request.scope() == SyncScope::Supplement;
    retry.window = request.window;
    copy_text(retry.from_day, sizeof(retry.from_day), request.from_day);
    copy_text(retry.to_day, sizeof(retry.to_day), request.to_day);
    const bool single_day = request.scope() == SyncScope::Recording;
    copy_text(retry.therapy_day, sizeof(retry.therapy_day),
              single_day ? request.entry.therapy_day : "");
    // If therapy interrupts an active repair retry, keep its original
    // range due until finish() records an outcome.
    if (request.kind != RequestKind::Retry || request.action != Action::Repair)
        set_sleephq_retry(profile);
    char error[96] = {};
    SleepHqSync::Config config = {};
    if (!snapshot_sleephq_config(profile, config, run.config_revision, error, sizeof(error))) {
        if (error[0]) sleephq_failed(profile, error);
        else engine.set_state(State::Disabled);
        return !error[0];
    }
    if (!aircannect::TlsMemory::status().installed) {
        sleephq_failed(profile, "tls_allocator_install");
        return false;
    }

    engine.set_state(State::Working);
    advance_export(run, 0, "catalog");

    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        sleephq_failed(profile, "catalog_not_ready");
        return false;
    }

    run.operation.started_ms = millis();
    run.operation.last_progress_ms = run.operation.started_ms;
    run.operation.timeout_ms = SLEEPHQ_IDLE_TIMEOUT_MS;
    run.operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;

    slot.cursor.reset(new (std::nothrow) SleepHqTransfer(profile, slot, catalog, files_revision, config));
    if (slot.cursor) return true;
    sleephq_failed(profile, "allocation_failed");
    return false;
}

struct SleepHqCheck final : ConnectionCheck {
    const SleepHqProfile &profile;
    SleepHqCheck(const SleepHqProfile &owner, RunContext &ctx) : ConnectionCheck(ctx), profile(owner) {}

    SleepHqSync::Config config{};
    SleepHqSync::AccountCheck account;

    Step step() override {
        if (!aircannect::TlsMemory::status().installed) {
            copy_text(error, sizeof(error), "tls_allocator_install");
            return Step::Failed;
        }
        if (!account.initialized && !snapshot_sleephq_config(profile, config, run.config_revision, error, sizeof(error), false))
            return Step::Failed;
        bool done;
        if (!account.step(config, run.operation, error, sizeof(error), done)) {
            if (auto delay = account.client.retry_after_ms())
                profile.state.server = {run.config_revision, millis(), delay};
            return Step::Failed;
        }
        return done ? Step::Done : Step::Next;
    }
};

ConnectionCheck *check_sleephq(const SleepHqProfile &profile, RunContext &run) {
    return new (std::nothrow) SleepHqCheck(profile, run);
}

bool SleepHqInventory::configure() {
    SleepHqSync::Config config{};
    if (!snapshot_sleephq_config(profile, config, total.config_revision, total.error, sizeof(total.error), false)) return false;
    account = SleepHqSync::account_hash(config);
    memcpy(source, config.oximetry_source, sizeof(source));
    prefer_bin = config.prefer_bin;
    return true;
}

Receipt SleepHqInventory::inspect(const EdfCatalog::Entry &entry) {
    bool incomplete = false;
    SleepHqSync::PendingFiles files{};
    total.known = SleepHqSync::pending_receipts(storage, {engine.id, account}, entry, files, incomplete,
                                               total.error, sizeof(total.error), &monthly_rows());
    if (!total.known) return Receipt::Unknown;
    if (!incomplete) return Receipt::Complete;
    if (files == SleepHqSync::PendingFiles::Recording) return Receipt::Recording;
    return files == SleepHqSync::PendingFiles::Roots ? Receipt::Roots : Receipt::Confirming;
}

void SleepHqInventory::release() {
    if (std::holds_alternative<Rows>(work)) work.emplace<SleepHqOximetry::Cursor>();
}

// Catalog ordinals can move when a session is retired. Group by the same
// therapy date as sync_day, even if sessions are not adjacent in the catalog.
bool SleepHqInventory::count_root_dates(LocalBudget &budget) {
    if (uploads < 2) return true;
    if (!dates) {
        dates.reset(static_cast<uint32_t *>(aircannect::Memory::alloc_large(
            uploads * sizeof(uint32_t), uploads <= 128)));
        if (!dates) {
            fail("backlog_alloc");
            return false;
        }
    }
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    auto *first = dates.get();
    const auto end = std::min(catalog.entries, date_index + budget.left);
    if (date_index < end && !EdfCatalog::visit_loaded(total.catalog_generation, [&](uint32_t i, const EdfCatalog::Entry &entry) {
            const auto receipt = at(i);
            if (receipt != Receipt::Recording && receipt != Receipt::Roots) return true;
            if (collected == uploads) return false;
            first[collected++] = strtoul(entry.therapy_day, nullptr, 10);
            std::push_heap(first, first + collected);
            return true;
        }, date_index, end)) {
        fail("catalog_read");
        return false;
    }
    budget.left -= end - date_index;
    date_index = end;
    if (end < catalog.entries) {
        budget.more = true;
        return false;
    }
    if (!distinct && collected != uploads) {
        fail("catalog_read");
        return false;
    }
    // Drain in date order without a full-history sort on the last turn.
    while (collected) {
        if (!budget.take()) return false;
        std::pop_heap(first, first + collected);
        --collected;
        if (collected + 1 == uploads || first[collected] != first[collected + 1]) ++distinct;
    }
    uploads = distinct;
    dates.reset();
    return true;
}

void SleepHqInventory::finish(RunContext &run, int &identification_crc) {
    auto &cursor = std::get<SleepHqOximetry::Cursor>(work);
    if (!cursor.local && !count_root_dates(run.budget)) return;
    if (uploads && identification_crc < 0) {
        SdStorage::Reader root;
        identification_crc = root.open(storage, RecordingFiles::Roots[RecordingFiles::IdentificationCrc]);
        if (!identification_crc && !root.missing()) {
            fail("local_open:/Identification.crc");
            return;
        }
    }
    run.sd_phase = "sleephq_oximetry";
    auto pending = [&](const OxiExport::File &) {
        ++supplement_files;
        return SleepHqOximetry::VisitResult::Confirmed;
    };
    if (!selected_oximetry(ox_account(profile.id, account), source, "", "",
                            prefer_bin, true, pending, run, nullptr, 0, {}, &cursor, &deadline_epoch)) {
        if (!run.budget.more) fail("oximetry_inventory");
        return;
    }
    total.files += uploads * RecordingFiles::root_count(identification_crc > 0) + supplement_files;
}

}  // namespace ExportSync::Worker

#endif

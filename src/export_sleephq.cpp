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

constexpr uint32_t SLEEPHQ_IDLE_TIMEOUT_MS = 5 * 60 * 1000UL;

static void publish_sleephq_progress(
    void *context, const SleepHqSync::Progress &progress) {
    auto *run = static_cast<RunContext *>(context);
    const auto &published = engine_adapter(run->request->engine)->published;
    auto &status = *published.get();
    auto &imports = *published.imports();
    portENTER_CRITICAL(&published.owner.mux);
    status.files_seen = progress.files_seen;
    status.files_uploaded = progress.files_uploaded;
    status.files_skipped = progress.files_skipped;
    imports.files_attached = progress.files_attached;
    status.bytes_uploaded = progress.bytes_uploaded;
    imports.import_id = progress.import_id;
    copy_text(status.current_day,
              sizeof(status.current_day), progress.current_day);
    copy_text(imports.import_status,
              sizeof(imports.import_status), progress.import_status);
    portEXIT_CRITICAL(&published.owner.mux);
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
    // A named transport error such as http_client_alloc_failed is not a status code.
    unsigned code;
    char extra;
    if (sscanf(error, "http_%u%c", &code, &extra) == 1 &&
        code != 404 && code != 408 && code != 429 && !(code >= 500 && code <= 599)) return 0;

    static const char *const terminal[] = {
        "day_not_found", "invalid_day_or_config", "invalid_filename", "import_team_changed",
        "inflight_invalid", "oximetry_journal_invalid", "oximetry_device_invalid", "oximetry_device_missing",
        "request_too_large", "request_url_too_long", "response_too_large", "file_list_item_too_large",
        "tls_allocator_install",
    };
    for (const char *name : terminal)
        if (!strcmp(error, name)) return 0;
    return import_retry_delay(error, attempt);
}

void restore_sleephq_repair(const SleepHqProfile &profile) {
    auto &saved = profile.state->suspended_repair;
    if (!saved.pending) return;
    if (saved.config_revision == Config::revision(profile.section) &&
        saved.mount == SdStorage::mount_revision() &&
        (!saved.selecting || saved.selection_revision == Config::selection_revision(profile.section))) {
        profile.state->retry = saved;
        publish_import_retry(*profile.state);
    }
    saved = {};
}

void reset_sleephq_retry(const SleepHqProfile &profile, uint32_t revision) {
    auto &retry = profile.state->retry;
    auto &status = profile.state->status;
    if (retry.config_revision != revision || retry.mount != SdStorage::mount_revision()) {
        profile.state->failed = {};
        profile.state->invalid = {};
        profile.state->oximetry = {};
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
    set_import_retry(*profile.state);
}

static void sleephq_failed(const SleepHqProfile &profile, const char *error, const SleepHqSync::Progress &progress = {},
                           const char *request = "") {
    char number[11];
    snprintf(number, sizeof(number), "%lu", (unsigned long)progress.import_id);
    ImportFailure failure{error, &progress, progress.current_day, number, request};
    // A terminal result for one file must not block other recordings.
    failure.block_account = !strcmp(error, "http_400") && !strcmp(request, "POST /oauth/token");
    fail_import(profile.id, *profile.state, failure);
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
        [&] { return stop_recording_walk(run, policy); },
        OxiBle::recordings_enabled, time(nullptr), deadline, ready, prefer_bin, policy, check_upload, cursor,
        &run.budget, run.history.first);
    if (!ready && error) copy_text(error, error_size, "catalog_not_ready");
    if (ok && next_check) *next_check = static_cast<uint32_t>(deadline);
    return ok;
}

static bool shq_oximetry(uint32_t account, const char *source, bool prefer_bin, SleepHqSync::Run &sync,
                         const Request &request, RunContext &run, SleepHqSync::Progress &progress,
                         char *error, size_t error_size, SleepHqOximetry::Cursor &cursor, WarningDates &failed) {
    using SleepHqOximetry::VisitResult;
    // If the archive changed, the walk starts over. Count earlier
    // rejections again only on that fresh pass.
    bool first = true;
    progress.next_step = false;
    const auto begin_walk = [&] {
        if (first && !cursor.restored) failed = {};
        first = false;
    };
    const auto ok = selected_oximetry(ox_account(request.engine, account),
        source, request.from_day, request.to_day, prefer_bin, false, [&](const auto &f) {
            begin_walk();
            if (progress.issued || run.storage_yielded) {
                progress.next_step = true;
                return VisitResult::Deferred;
            }
            const auto journal = f.receipt + ".import";
            if (!storage.ensure_parent(journal.c_str(), false)) return VisitResult::Error;
            if (sync.sync_oximetry_file(storage, f.local.c_str(), SleepHqOximetry::ring_number(f),
                    f.csv_local_start, f.size, journal.c_str(), f.stamp.modified, f.stamp.prefix,
                    run.operation, progress, publish_sleephq_progress, &run, error, error_size,
                    request.action == Action::Repair))
                return VisitResult::Confirmed;
            if (progress.poll_delay_ms || progress.next_step) return VisitResult::Deferred;
            if (strcmp(error, "import_failed")) return VisitResult::Error;
            failed.add(progress.current_day);
            Log::logf(log_category(request.engine), LOG_WARN, "Oximetry pending: %s import=%lu\n",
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
    CatalogWindow window;
    const uint32_t account;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    SleepHqSync::Progress progress{};
    SleepHqOximetry::Cursor ox_cursor{};
    uint32_t confirmed_days = 0;
    const SyncScope scope = request.scope();
    SleepHqSync::Run sync;
    uint32_t remaining = catalog.entries;
    uint32_t selected_days = 0;
    DateMasks pending;
    uint16_t month_index = 0;
    WarningDates failed, invalid, oximetry;
    char date[9]{};
    char error[96]{};
    bool processing_pending = false, backlog_changed = false;
    enum class Phase { Resume, Catalog, Day, Oximetry };
    Phase phase = scope == SyncScope::Recording ? Phase::Day : scope == SyncScope::Supplement ? Phase::Oximetry :
        request.action == Action::Repair ? Phase::Catalog : Phase::Resume;

    SleepHqTransfer(const SleepHqProfile &owner, TransferSlot &slot, const EdfCatalog::Status &index, uint32_t revision,
                    const SleepHqSync::Config &settings)
        : profile(owner), request(slot.request), run(slot.context), catalog(index), files_revision(revision),
          account(SleepHqSync::account_hash(settings)),
          sync(settings, export_storage_access, &run, scope == SyncScope::Recording ? nullptr : &receipts) {
        run.transfer_progress = &progress;
        if (scope == SyncScope::Recording) copy_text(date, sizeof(date), request.entry.therapy_day);
    }

    void release_transport() override {
        receipts.clear();
        sync.release_transport();
    }

    void release_buffers() override {
        ox_cursor.park();
        sync.release_buffers();
    }
    bool durable_state_pending() const override { return progress.waiting_sd || sync.confirming(); }
    bool between_operations() const override { return !sync.upload_active(); }
    const char *wait_reason() const override { return wait_for_count ? "backlog" : "import_status"; }

    bool pause(bool) override {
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
            invalid.add(progress.current_day);
        } else if (!strcmp(error, "import_failed")) {
            failed.add(progress.current_day);
        } else return false;
        Log::logf(log_category(profile.id), LOG_WARN, "Day %s pending: %s\n", progress.current_day, error);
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
        // Keep the selected date across yields and earlier confirmations.
        const bool history = (scope == SyncScope::Full || scope == SyncScope::Range) &&
            request.action == Action::Sync;
        if (phase == Phase::Catalog && !remaining) {
            while (month_index < pending.used && !pending.rows[month_index].mask) ++month_index;
            if (month_index < pending.used) {
                pending.take(month_index, date);
                ++selected_days;
                run.progress_step += uint64_t(1) << 32;
                phase = Phase::Day;
            }
        }
        const bool end = phase == Phase::Catalog && !remaining;
        const char *closing = history && (end || phase == Phase::Day) ?
            sync.closing_day(end ? "" : date) : nullptr;
        if (end && !closing) {
            pending = {};
            phase = Phase::Oximetry;
        }
        if (closing || phase != Phase::Catalog) {
            const bool ox = phase == Phase::Oximetry;
            SleepHqSync::BacklogChanges changes{};
            bool ok;
            if (ox) {
                if (!run.selecting) {
                    const auto revision = Config::selection_revision(run.section);
                    SleepHqSync::Config config{};
                    if (!snapshot_sleephq_config(profile, config, run.config_revision, error, sizeof(error)))
                        return Step::Failed;
                    copy_text(source, sizeof(source), config.oximetry_source);
                    prefer_bin = config.prefer_bin;
                    run.selecting = profile.state->retry.selecting = true;
                    run.selection_revision = profile.state->retry.selection_revision = revision;
                    if (run.selection_changed()) return Step::Failed;
                }
                receipts.clear();
                ok = shq_oximetry(account, source, prefer_bin, sync, request, run, progress, error, sizeof(error),
                                  ox_cursor, oximetry);
            } else if (phase == Phase::Resume) {
                ok = sync.resume(storage, run.operation, progress,
                    publish_sleephq_progress, &run, error, sizeof(error), &changes);
            } else {
                ok = sync.sync_day(storage, closing ? closing : date, request.action == Action::Repair,
                    run.operation, progress, publish_sleephq_progress, &run, error, sizeof(error), &changes, history);
            }
            backlog_changed |= changes.other_entries;
            if (changes.recheck[0].days) {
                // take() may have selected the next date before the earlier import
                // finished. All dates already have a row in this plan.
                if (phase == Phase::Day) pending.insert(date, true);
                for (const auto &month : changes.recheck)
                    if (month.days) pending.insert(month.date, true, month.days);
                month_index = 0;
                phase = Phase::Catalog;
                return Step::Next;
            }
            if (!ok) profile.state.retry_after(run.config_revision, sync.retry_after_ms());
            if (changes.day_confirmed) {
                ++confirmed_days;
                profile.state->retry.attempt = 0;
            }
            if (progress.next_step) return Step::Next;
            if (progress.poll_delay_ms) {
                if (closing && !end && sync.overlap_month(date, progress)) return Step::Next;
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
            if (phase == Phase::Resume && !ok)
                copy_text(date, sizeof(date), progress.current_day);
            if (closing) {
                run.progress_step += uint64_t(1) << 32;
                wait_for_count = sync.finish_closing_day();
                return wait_for_count ? Step::Paused : Step::Next;
            }
            phase = Phase::Catalog;
            return scope == SyncScope::Recording ? Step::Done : Step::Next;
        }
        if (request.history.first) {
            if (remaining <= window.first && !window.tail(request.history, catalog.generation, remaining, run.budget)) {
                copy_text(error, sizeof(error), "catalog_read");
                return Step::Failed;
            }
            while (remaining > window.first && !window.includes(remaining - 1)) --remaining;
            if (remaining == window.first) return Step::Next;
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
        // A legacy import that just failed already contributed its warning.
        if (!includes(entry.therapy_day) || !strcmp(date, entry.therapy_day)) return Step::Next;
        run.progress_step = uint64_t(catalog.entries - ordinal) << 32;
        progress.checkpoint_step = 0;
        progress.checkpoint_units = 0;
        progress.phase = "day_inventory";
        advance_export(run, 0, "day_inventory");
        if (request.action != Action::Repair) {
            SleepHqSync::PendingFiles files;
            bool incomplete;
            if (!SleepHqSync::pending_receipts(storage, {request.engine, account}, entry, files, incomplete,
                                               error, sizeof(error), &receipts)) return Step::Failed;
            if (!incomplete) return Step::Next;
        }
        pending.insert(entry.therapy_day, true);
        if (pending.incomplete) {
            copy_text(error, sizeof(error), "day_inventory_alloc");
            return Step::Failed;
        }
        return Step::Next;
    }

    void log_partial(uint32_t, bool) const override {
        Log::logf(log_category(profile.id), run.storage_yielded ? LOG_DEBUG : LOG_INFO,
                  "Partial days=%u uploaded=%u attached=%u present=%u bytes=%llu\n",
                  confirmed_days, progress.files_uploaded, progress.files_attached,
                  progress.files_skipped, (unsigned long long)progress.bytes_uploaded);
    }

    bool finish(bool success) override {
        auto &status = profile.state->status;
        const auto &engine = *engine_adapter(request.engine);
        const bool pending_dates = failed.count || invalid.count || processing_pending || oximetry.count;
        if (backlog_changed || pending_dates) {
            portENTER_CRITICAL(&profile.state.mux);
            status.backlog = {};
            portEXIT_CRITICAL(&profile.state.mux);
            request_target_count(request.engine);
            publish_change();
        }

        if (success && request.recordings_deferred && !progress.files_seen && !pending_dates) {
            engine.set_state(State::Idle);
            reset_sleephq_retry(profile, run.config_revision);
            run.transfer_progress = nullptr;
            return true;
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
        auto &account_state = *profile.state;
        if (scope != SyncScope::Recording) account_state.oximetry.replace(oximetry, request);
        if (scope != SyncScope::Supplement) {
            account_state.failed.replace(failed, request);
            account_state.invalid.replace(invalid, request);
        }
        const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
        portENTER_CRITICAL(&profile.state.mux);
        status.last_sync_epoch = epoch;
        status.current_day[0] = 0;
        if (scope != SyncScope::Range && !pending_dates) status.backlog = completed;
        account_state.oximetry.publish(status.failed_oximetry_files, status.first_failed_oximetry_day);
        account_state.failed.publish(status.failed_days, status.first_failed_day);
        account_state.invalid.publish(status.invalid_journals, status.first_invalid_day);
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
    auto &retry = profile.state->retry;
    auto &status = profile.state->status;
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

    log_import_retry(profile.id, request.kind, retry);
    const uint32_t config_revision = run.config_revision;
    // A repair cannot be inferred from inventory. Only another explicit
    // repair replaces its range. A newer sync has its own retry interval.
    if (request.action == Action::Repair && request.kind == RequestKind::Manual)
        profile.state->suspended_repair = {};
    if (request.action != Action::Repair && retry.pending && retry.action == Action::Repair)
        profile.state->suspended_repair = retry;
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
        set_import_retry(*profile.state);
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
            profile.state.retry_after(run.config_revision, account.client.retry_after_ms());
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

Receipt SleepHqInventory::inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &) {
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
    if (std::holds_alternative<Rows>(work)) work.emplace<RootMonths>();
}

// Shared files accompany a pending therapy month once, regardless of
// the number or catalog order of its dates. Reuse the receipt storage.
bool SleepHqInventory::count_root_months(LocalBudget &budget) {
    if (uploads < 2) return true;
    auto &months = std::get<RootMonths>(work);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    const auto end = std::min(catalog.entries, date_index + budget.left);
    if (date_index < end && !EdfCatalog::visit_loaded(total.catalog_generation, [&](uint32_t i, const EdfCatalog::Entry &entry) {
            const auto receipt = at(i);
            if (receipt != Receipt::Recording && receipt != Receipt::Roots) return true;
            const auto key = ExportRecords::ChangedMonths::index(entry.therapy_day);
            if (key >= months.size()) return false;
            months.set(key);
            ++collected;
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
    if (collected != uploads) {
        fail("catalog_read");
        return false;
    }
    uploads = months.count();
    return true;
}

void SleepHqInventory::finish(RunContext &run, int &identification_crc) {
    if (std::holds_alternative<RootMonths>(work)) {
        if (!count_root_months(run.budget)) return;
        work.emplace<SleepHqOximetry::Cursor>();
    }
    auto &cursor = std::get<SleepHqOximetry::Cursor>(work);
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
    if (!reuse_supplement &&
        !selected_oximetry(ox_account(profile.id, account), source, "", "", prefer_bin,
                           true, pending, run, nullptr, 0, {}, &cursor, &deadline_epoch)) {
        if (!run.budget.more) fail("oximetry_inventory");
        return;
    }
    total.files += uploads * RecordingFiles::root_count(identification_crc > 0) + supplement_files;
}

}  // namespace ExportSync::Worker

#endif

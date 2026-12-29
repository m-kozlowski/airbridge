#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "export_cloud.h"
#include "oxi_ble.h"
#include "report_oximetry.h"
#include "tls_memory.h"

namespace ExportSync::Worker {

SourceWindow cloud_recordings() {
    return {SdStorage::files_revision(SdStorage::FileScope::OximetryExport),
            ReportOximetry::export_identity().version, OxiBle::recordings_revision()};
}

void publish_import_retry(ImportState &state) {
    const auto &retry = state.retry;
    auto &status = state.status;
    const int32_t left = int32_t(retry.due_ms - millis());
    const uint32_t retry_at = retry.pending
        ? static_cast<uint32_t>(time(nullptr)) + (left > 0 ? left / 1000 : 0) : 0;
    portENTER_CRITICAL(&state.mux);
    status.retry_pending = retry.pending;
    status.retry_at_epoch = retry_at;
    portEXIT_CRITICAL(&state.mux);
    publish_change();
}

void set_import_retry(ImportState &state, uint32_t delay_ms) {
    auto &retry = state.retry;
    retry.pending = delay_ms != 0;
    retry.due_ms = millis() + delay_ms;
    publish_import_retry(state);
}

bool reset_import_retry(ImportState &state, uint32_t revision) {
    auto &retry = state.retry;
    const auto mount = SdStorage::mount_revision();
    const bool changed = retry.config_revision != revision || retry.mount != mount;
    if (changed) {
        state.failed = {};
        state.oximetry = {};
        portENTER_CRITICAL(&state.mux);
        auto &status = static_cast<ImportStatus &>(state.status);
        const bool premium = retry.config_revision == revision && status.oximetry_requires_premium;
        status = {};
        status.oximetry_requires_premium = premium;
        portEXIT_CRITICAL(&state.mux);
    }
    retry = {};
    retry.config_revision = revision;
    retry.mount = mount;
    set_import_retry(state);
    return changed;
}

FailureKind import_failure(const char *error, bool) {
    if (!strcmp(error, "tls_heap_guard")) return FailureKind::TlsMemory;
    if (!strcmp(error, "http_429")) return FailureKind::Throttled;
    if (!strcmp(error, "credentials_missing") || !strcmp(error, "not_configured") ||
        !strcmp(error, "configuration_too_long") || !strcmp(error, "account_changed") ||
        !strcmp(error, "invalid_team_or_device_id") || !strcmp(error, "device_not_in_team") ||
        !strcmp(error, "http_401") || !strcmp(error, "http_403")) return FailureKind::Account;
    if (!strcmp(error, "request_too_large") || !strcmp(error, "request_url_too_long") ||
        !strcmp(error, "response_too_large") || !strcmp(error, "tls_allocator_install"))
        return FailureKind::Terminal;
    // Named errors such as http_client_alloc_failed are not status codes.
    unsigned code;
    char extra;
    if (sscanf(error, "http_%u%c", &code, &extra) == 1 &&
        code != 404 && code != 408 && !(code >= 500 && code <= 599)) return FailureKind::Terminal;
    return FailureKind::Network;
}

void fail_import(Engine id, ImportState &state, const ImportFailure &failure) {
    const auto &engine = *engine_adapter(id);
    auto &retry = state.retry;
    const auto result = engine.schedule.failure(failure.error, failure.login);
    const auto *error = result.error;
    const auto server = engine.schedule.server_wait(retry.config_revision, millis());
    state.backfill.deny(result.kind);
    retry.deferred = result.kind == FailureKind::TlsMemory;
    const auto plan = RetryPlan::decide(result, retry.attempt, server, failure.recheck_ms);
    const auto delay = plan.delay_ms;
    retry.delay_source = plan.source;

    const auto *progress = failure.progress;
    const char *phase = progress && progress->phase ? progress->phase : "admission";
    if (state.diagnostics)
        note_export_progress(state.diagnostics->progress, phase, delay ? "retry_backoff" : "failed", delay != 0);
    engine.set_state(State::Error, error);
    set_import_retry(state, delay);

    const auto cat = log_category(id);
    const auto level = delay ? LOG_WARN : LOG_ERROR;
    Log::logf(cat, level, "Sync %s: %s\n", retry.deferred ? "deferred" : "failed", error);
    Log::logf(cat, level, "day=%s phase=%s import=%s\n",
              *failure.day ? failure.day : "-", phase, *failure.import_id ? failure.import_id : "-");
    Log::logf(cat, level, "retry=%lus source=%s attempt=%u\n",
              (unsigned long)(delay / 1000), retry.delay_source, unsigned(retry.attempt));
    if (*failure.request) Log::logf(cat, level, "request=%.118s\n", failure.request);
    if (progress && progress->file[0]) Log::logf(cat, level, "file=%.121s\n", progress->file);
}

void log_import_retry(Engine id, RequestKind kind, const ImportRetry &retry) {
    if (kind == RequestKind::Retry && retry.delay_source)
        Log::logf(log_category(id), LOG_INFO, "Retry attempt=%u source=%s\n",
                  unsigned(retry.attempt), retry.delay_source);
}

uint32_t prepare_import_retry(ImportState &state, Request &request) {
    const auto &job = state.retry;
    if (job.deferred && !aircannect::TlsMemory::admission().available) {
        set_import_retry(state, ImportRetry::HeapCheckMs);
        return ImportRetry::HeapCheckMs;
    }
    request.retry_supplement = job.supplement;
    request.window = job.window;
    copy_text(request.entry.therapy_day, sizeof(request.entry.therapy_day), job.therapy_day);
    copy_text(request.from_day, sizeof(request.from_day), job.from_day);
    copy_text(request.to_day, sizeof(request.to_day), job.to_day);
    return 0;
}

bool stop_recording_walk(RunContext &run, uint32_t policy) {
    if (OxiBle::recordings_revision() != policy) return true;
    if (!run_aborted(&run)) return false;
    if (!run.storage_yielded || !storage.valid()) return true;
    // Keep the overlap decisions for the rest of this archive.
    run.budget.left = 0;
    return false;
}

}  // namespace ExportSync::Worker

#endif

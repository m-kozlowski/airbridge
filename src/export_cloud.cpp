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
    return changed;
}

FailureKind import_failure(const char *error, RemoteAccess) {
    if (!strcmp(error, "tls_heap_guard")) return FailureKind::TlsMemory;
    if (!strcmp(error, "http_429")) return FailureKind::Throttled;
    // The upload reader and the file hash predate typed worker failures.
    if (!strcmp(error, "local_read_short") || !strcmp(error, "source_read_failed") ||
        !strcmp(error, "source_seek_failed")) return FailureKind::Storage;
    if (!strcmp(error, "credentials_missing") || !strcmp(error, "not_configured") ||
        !strcmp(error, "configuration_too_long") || !strcmp(error, "account_changed") ||
        !strcmp(error, "invalid_team_or_device_id") || !strcmp(error, "device_not_in_team") ||
        !strcmp(error, "http_401") || !strcmp(error, "http_403")) return FailureKind::Account;
    if (!strcmp(error, "inflight_invalid") || !strcmp(error, "request_too_large") ||
        !strcmp(error, "request_url_too_long") || !strcmp(error, "response_too_large") ||
        !strcmp(error, "tls_allocator_install"))
        return FailureKind::Terminal;
    // Named errors such as http_client_alloc_failed are not status codes.
    unsigned code;
    char extra;
    if (sscanf(error, "http_%u%c", &code, &extra) == 1 &&
        code != 404 && code != 408 && !(code >= 500 && code <= 599)) return FailureKind::Terminal;
    return FailureKind::Network;
}

void log_import_failure(Engine id, const TransferProgress &progress, const char *day,
                        const char *import_id, const char *request) {
    const auto cat = log_category(id);
    Log::logf(cat, LOG_WARN, "day=%s phase=%s import=%s\n", *day ? day : "-",
              progress.phase ? progress.phase : "admission", *import_id ? import_id : "-");
    if (*request) Log::logf(cat, LOG_WARN, "request=%.118s\n", request);
    if (*progress.file) Log::logf(cat, LOG_WARN, "file=%.121s\n", progress.file);
}

void log_import_retry(Engine id, RequestKind kind, const ImportRetry &retry) {
    if (kind == RequestKind::Retry && retry.delay_source)
        Log::logf(log_category(id), LOG_INFO, "Retry attempt=%u source=%s\n",
                  unsigned(retry.attempt), retry.delay_source);
}

uint32_t prepare_import_retry(ImportState &state, Request &request) {
    const auto &job = state.retry;
    if (job.deferred && !aircannect::TlsMemory::admission().available) {
        state.retry.delay(millis(), ImportRetry::HeapCheckMs);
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

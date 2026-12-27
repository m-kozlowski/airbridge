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

uint32_t cloud_resource_wait(const char *error) {
    return !strcmp(error, "tls_heap_guard") ? ImportRetry::HeapCheckMs : 0;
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

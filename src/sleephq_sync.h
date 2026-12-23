#pragma once

#include <stddef.h>
#include <stdint.h>

#include "background_operation_control.h"
#include "edf_catalog.h"
#include "sleephq_client.h"
#include "sd_storage.h"

namespace ExportRecords { class SessionReceipts; }
namespace SleepHqOximetry { struct Journal; }

namespace SleepHqSync {

using Config = aircannect::SleepHqConfig;

struct Progress {
    uint32_t files_seen;
    uint32_t files_uploaded;
    uint32_t files_skipped;
    uint32_t files_attached;
    uint64_t bytes_uploaded;
    uint32_t import_id;
    char current_day[9];
    uint32_t failed_oximetry_files = 0;
    char first_failed_oximetry_day[9]{};
    char import_status[aircannect::AC_SLEEPHQ_STATUS_MAX];
    const char *phase;
    char file[128];
    // Attempt-local traversal cursor; the export owner retains its high-water.
    uint32_t checkpoint_step = 0;
    uint64_t checkpoint_units = 0;
    // A bounded response must finish; hard cancellation is never deferred.
    bool network_request = false;
    class Run *transfer = nullptr;
};

using ProgressCallback = void (*)(void *context, const Progress &progress);
// Source-read checkpoint on the export worker, never an HTTP event/abort callback.
using StorageAccessCallback = bool (*)(void *context, bool acquire);

struct BacklogChanges {
    bool day_confirmed;
    bool other_entries;
};

bool configured(const Config &config);
uint32_t account_hash(const Config &config);
bool check_account(const Config &config,
                   aircannect::BackgroundOperationControl &operation,
                   char *error, size_t error_size, uint32_t &retry_after_ms);
bool complete(SdStorage::Session &storage, const Config &config,
              const EdfCatalog::Entry &entry);
enum class PendingFiles : uint8_t { None, Roots, Recording };
bool pending_files(SdStorage::Session &storage, const Config &config,
                   const EdfCatalog::Entry &entry, PendingFiles &files,
                   bool &incomplete, char *error, size_t error_size,
                   ExportRecords::SessionReceipts *receipts = nullptr);
// One run owns authentication and team resolution across catalog entries.
class Run {
public:
    explicit Run(const Config &config, StorageAccessCallback access = nullptr,
                 void *access_context = nullptr,
                 ExportRecords::SessionReceipts *receipts = nullptr);
    ~Run();
    Run(const Run &) = delete;
    Run &operator=(const Run &) = delete;
    // Only the export worker calls this, including multipart source reads.
    bool storage_access(bool acquire, bool detail = false);
    // Call only after I/O unwinds, before ending a still-valid yielded lease.
    bool pause_for_yield(const SdStorage::Session &storage);
    bool visited(uint32_t ordinal) const;
    bool refresh_pending() const { return refresh_pending_; }
    void clear_refresh() { refresh_pending_ = false; }
    bool resume(SdStorage::Session &storage,
                aircannect::BackgroundOperationControl &operation,
                Progress &progress, ProgressCallback callback, void *context,
                char *error, size_t error_size, BacklogChanges *changes = nullptr);
    // In a catalog pass, overlap allows success before the date is confirmed.
    // If waiting_to_submit(), finish processing_day() and resume the upload.
    bool sync_day(SdStorage::Session &storage, const char *day, bool repair,
                      aircannect::BackgroundOperationControl &operation,
                      Progress &progress, ProgressCallback callback,
                      void *callback_context, char *error, size_t error_size,
                      BacklogChanges *changes = nullptr, bool overlap = false);
    // Finish the last processing_day() before starting oximetry.
    const char *processing_day() const;
    bool waiting_to_submit() const;
    const char *last_request() const { return client_.last_request(); }
    uint32_t retry_after_ms() const { return client_.retry_after_ms(); }
    bool oximetry_uploaded(const char *name, const SleepHqOximetry::Journal &journal, bool &found,
                           aircannect::BackgroundOperationControl &operation, Progress &progress,
                           char *error, size_t error_size);
    bool sync_oximetry_file(SdStorage::Session &storage, const char *path, uint16_t ring_number, int64_t csv_local_start, uint64_t size,
                  const char *journal, int64_t modified, uint32_t prefix,
                  aircannect::BackgroundOperationControl &operation, Progress &progress,
                  ProgressCallback callback, void *context, char *error, size_t error_size,
                  bool repair = false);

private:
    struct DayWork;
    bool defer_confirmation();
    void release_days();

    const Config config_;
    aircannect::SleepHqClient client_;
    uint32_t team_id_ = 0;
    EdfCatalog::DayIndex days_;
    DayWork *day_ = nullptr;
    DayWork *parked_ = nullptr;
    bool checkpointed_ = false;
    StorageAccessCallback access_ = nullptr;
    void *access_context_ = nullptr;
    SdStorage::Session *day_storage_ = nullptr;
    uint32_t oximetry_revision_ = 0;
    ExportRecords::SessionReceipts *receipts_;
    bool refresh_pending_ = false;
};

}  // namespace SleepHqSync

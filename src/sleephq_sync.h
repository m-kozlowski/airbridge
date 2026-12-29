#pragma once

#include <stddef.h>
#include <stdint.h>

#include "background_operation_control.h"
#include "edf_catalog.h"
#include "export_destination.h"
#include "export_progress.h"
#include "sleephq_client.h"
#include "sleephq_oximetry_journal.h"
#include "sd_storage.h"

namespace ExportRecords { class SessionReceipts; }

namespace SleepHqSync {

struct Config : aircannect::SleepHqConfig {
    ExportSync::Engine destination = ExportSync::Engine::SleepHq;
};

struct Progress : ExportSync::TransferProgress {
    uint32_t files_seen;
    uint32_t files_uploaded;
    uint32_t files_skipped;
    uint32_t files_attached;
    uint64_t bytes_uploaded;
    uint32_t import_id;
    char current_day[9];
    char import_status[aircannect::AC_SLEEPHQ_STATUS_MAX];
    class Run *transfer = nullptr;
    // On false, next_step continues this Run immediately, poll_delay_ms
    // suspends it. Only a failure leaves both clear. A recording walk may
    // issue at most one network request across all its callbacks per turn.
    uint32_t poll_delay_ms = 0;
    bool issued = false, next_step = false;
    aircannect::SleepHqImportInfo pending_status{};
    ExportSync::LocalBudget budget{};

    bool again() {
        next_step = true;
        return false;
    }
};

using ProgressCallback = void (*)(void *context, const Progress &progress);
// Source-read checkpoint on the export worker, never an HTTP event/abort callback.
using StorageAccessCallback = bool (*)(void *context, bool acquire);

struct BacklogChanges {
    bool day_confirmed;
    bool other_entries;
    // Unconfirmed members of the uploading and processing imports.
    struct { char date[9]; uint32_t days; } recheck[2]{};
};

bool configured(const Config &config);
uint32_t account_hash(const Config &config);
struct AccountCheck {
    aircannect::SleepHqClient client;
    uint32_t team = 0, device = 0, page = 0;
    bool initialized = false;

    bool step(const Config &config, aircannect::BackgroundOperationControl &operation,
              char *error, size_t error_size, bool &done);
};
bool complete(SdStorage::Session &storage, const Config &config,
              const EdfCatalog::Entry &entry);
enum class PendingFiles : uint8_t { None, Roots, Recording };
bool pending_receipts(SdStorage::Session &storage, ExportSync::ReceiptAccount account,
                      const EdfCatalog::Entry &entry, PendingFiles &files,
                      bool &incomplete, char *error, size_t error_size,
                      ExportRecords::SessionReceipts *receipts);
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
    bool resume_reply(SdStorage::Session &storage, Progress &progress, char *error, size_t error_size);
    bool access_confirmed() const { return client_.access_confirmed(); }
    bool take_client_step() { return client_.take_next_step(); }
    bool upload_active() const { return client_.upload_active(); }
    bool confirming() const;
    // Call only after I/O unwinds, before ending a still-valid yielded lease.
    bool pause_for_yield(const SdStorage::Session &storage);
    void release_buffers();
    void release_transport() { client_.disconnect(); }
    // One upload can use the processing wait across a month boundary.
    const char *closing_day(const char *next);
    bool overlap_month(const char *next, Progress &progress);
    // True once the last date of the import has been settled locally.
    bool finish_closing_day();
    bool refresh_pending() const { return refresh_pending_; }
    void clear_refresh() { refresh_pending_ = false; }
    bool resume(SdStorage::Session &storage,
                aircannect::BackgroundOperationControl &operation,
                Progress &progress, ProgressCallback callback, void *context,
                char *error, size_t error_size, BacklogChanges *changes = nullptr);
    bool sync_day(SdStorage::Session &storage, const char *day, bool repair,
                      aircannect::BackgroundOperationControl &operation,
                      Progress &progress, ProgressCallback callback,
                      void *callback_context, char *error, size_t error_size,
                      BacklogChanges *changes = nullptr, bool history = false);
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
    struct Month {
        enum class Step : uint8_t { Upload, Submit, Waiting, Check, Split };
        enum class Str : uint8_t { Pending, Attached, Recheck };
        Step step = Step::Upload;
        Str str = Str::Pending;
        uint8_t roots = 0;
        uint32_t id = 0, days = 0, catalog = 0, files = 0;
        char date[9]{};
    } month_, parked_;
    // Only one month can be processing. Both use the same day workspace.
    uint32_t poll_at_ = 0, process_deadline_ = 0;
    char processed_at_[sizeof(aircannect::SleepHqImportInfo::processed_at)]{};
    const ExportSync::ReceiptAccount account_;
    aircannect::SleepHqClient client_;
    uint32_t team_id_ = 0;
    DayWork *day_ = nullptr;
    bool checkpointed_ = false;
    StorageAccessCallback access_ = nullptr;
    void *access_context_ = nullptr;
    SdStorage::Session *day_storage_ = nullptr;
    uint32_t oximetry_revision_ = 0;
    uint32_t reservation_id_ = 0, reservation_page_ = 1;
    bool reservation_ready_ = false, reservation_found_ = false;
    struct OximetryWork {
        enum class Phase { Select, Destination, Inventory, Upload, Status, Recheck, Process, Wait };
        Phase phase = Phase::Select;
        uint32_t id = 0, deadline = 0;
        char prior[sizeof(aircannect::SleepHqImportInfo::processed_at)]{};
        bool failed = false, found = false;
        aircannect::ExportUploadResult ack{};
        uint32_t page = 0;
        SleepHqOximetry::Journal destination{};
        std::string journal;
        bool replacing = false;
    } ox_check_;
    ExportRecords::SessionReceipts *receipts_;
    bool refresh_pending_ = false;
};

}  // namespace SleepHqSync

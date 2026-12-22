#pragma once

#include "export_inventory.h"
#include "sleephq_sync.h"
#include "sleephq_oximetry.h"

#include <variant>

namespace ExportSync::Worker {

struct SleepHqInventory final : MonthlyTarget {
    // After the catalog pass only the source preference and account hash
    // survive. The archive cursor reuses the space for credentials and rows.
    struct Cpap {
        SleepHqSync::Config config;
        ExportRecords::SessionReceipts receipts;
    };
    std::variant<Cpap, SleepHqOximetry::Cursor> work;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    std::unique_ptr<uint32_t, decltype(&aircannect::Memory::free)> dates{nullptr, aircannect::Memory::free};
    uint32_t date_index = 0, collected = 0, distinct = 0;
    uint32_t deadline_epoch = 0;
    uint32_t next_oximetry() const override { return deadline_epoch; }

    SleepHqInventory() : MonthlyTarget(Engine::SleepHq) {}

    ExportRecords::SessionReceipts &monthly_rows() override { return std::get<Cpap>(work).receipts; }
    void release() override;
    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    bool count_root_dates(LocalBudget &budget);
    void finish(RunContext &run, int &identification_crc) override;
};

extern SleepHqStatus sleephq_status;
extern portMUX_TYPE sleephq_status_mux;
struct SleepHqRetry : ExportRetry {
    static constexpr uint32_t HeapCheckMs = 10000;
    uint8_t attempt;
    bool supplement;
    char therapy_day[9], from_day[9], to_day[9];
};
extern SleepHqRetry sleephq_retry;
ConnectionCheck *check_sleephq(RunContext &);
bool start_sleephq(TransferSlot &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void reset_sleephq_retry(uint32_t);
uint32_t prepare_sleephq_retry(Request &);
uint32_t sleephq_resource_wait(const char *error);

}  // namespace ExportSync::Worker

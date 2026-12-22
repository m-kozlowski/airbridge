#pragma once

#include "export_inventory.h"
#include "sleephq_sync.h"
#include "sleephq_oximetry.h"

namespace ExportSync::Worker {

struct SleepHqInventory final : MonthlyTarget {
    SleepHqSync::Config config{};
    SleepHqOximetry::Cursor cursor;
    std::unique_ptr<uint32_t, decltype(&aircannect::Memory::free)> dates{nullptr, aircannect::Memory::free};
    uint32_t date_index = 0, collected = 0, distinct = 0;
    SleepHqInventory() : MonthlyTarget(Engine::SleepHq) {}

    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    bool count_root_dates(LocalBudget &budget);
    void finish(RunContext &run, int &identification_crc) override;
};

extern SleepHqStatus sleephq_status;
extern portMUX_TYPE sleephq_status_mux;
extern ExportRetry sleephq_retry;
ConnectionCheck *check_sleephq(RunContext &);
bool start_sleephq(TransferSlot &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void reset_sleephq_retry(uint32_t);
void set_sleephq_retry(uint32_t);

}  // namespace ExportSync::Worker

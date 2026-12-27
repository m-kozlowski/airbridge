#pragma once

#include "export_cloud.h"
#include "sleephq_sync.h"
#include "sleephq_oximetry.h"

#include <bitset>
#include <variant>

namespace ExportSync::Worker {

struct SleepHqState : ImportState {
    ImportRetry suspended_repair{};
    WarningDates invalid;
};

struct SleepHqProfile {
    Engine id;
    Config::Section section;
    SleepHqState &state;
    bool AirBridgeConfig::*enabled, AirBridgeConfig::*automatic, AirBridgeConfig::*prefer_bin;
    EndpointStatus::Field client_id, client_secret, team, device, oximetry_source;
    const char *name = nullptr;
};

struct SleepHqInventory : MonthlyTarget {
    const SleepHqProfile &profile;
    using Rows = ExportRecords::SessionReceipts;
    using RootMonths = std::bitset<ExportRecords::ChangedMonths::Count>;
    std::variant<Rows, RootMonths, SleepHqOximetry::Cursor> work;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    uint32_t date_index = 0, collected = 0;
    uint32_t deadline_epoch = 0;
    uint32_t next_supplement() const override { return deadline_epoch; }

    explicit SleepHqInventory(const SleepHqProfile &owner) : MonthlyTarget(owner.id), profile(owner) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &) override;

    bool count_root_months(LocalBudget &budget);
    void finish(RunContext &run, int &identification_crc) override;
};

ConnectionCheck *check_sleephq(const SleepHqProfile &, RunContext &);
bool start_sleephq(const SleepHqProfile &, TransferSlot &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void restore_sleephq_repair(const SleepHqProfile &);
void reset_sleephq_retry(const SleepHqProfile &, uint32_t);

}  // namespace ExportSync::Worker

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
    ImportOwner<SleepHqState> &state;
    bool AirBridgeConfig::*enabled, AirBridgeConfig::*automatic, AirBridgeConfig::*prefer_bin;
    EndpointStatus::Field client_id, client_secret, team, device, oximetry_source;
};

struct SleepHqInventory : MonthlyTarget {
    static constexpr Receipt MaxReceipt = Receipt::Roots;
    const SleepHqProfile &profile;
    using Rows = ExportRecords::SessionReceipts;
    using RootMonths = std::bitset<ExportRecords::ChangedMonths::Count>;
    std::variant<Rows, RootMonths, SleepHqOximetry::Cursor> work;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    uint32_t collected = 0;
    uint32_t deadline_epoch = 0;
    uint32_t next_supplement() const override { return deadline_epoch; }

    explicit SleepHqInventory(const SleepHqProfile &owner) : MonthlyTarget(owner.id), profile(owner) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &) override;

    void group(uint32_t i, const EdfCatalog::Entry &entry) override;
    void finish_groups(LocalBudget &) override;
    void finish(RunContext &run, int &identification_crc) override;
};

ConnectionCheck *check_sleephq(const SleepHqProfile &, RunContext &);
bool start_sleephq(const SleepHqProfile &, TransferSlot &);
FailureKind sleephq_failure(const char *error, RemoteAccess operation);
void restore_sleephq_repair(const SleepHqProfile &);
void reset_sleephq_retry(const SleepHqProfile &, uint32_t);

}  // namespace ExportSync::Worker

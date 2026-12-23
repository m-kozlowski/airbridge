#pragma once

#include "export_inventory.h"
#include "sleephq_sync.h"
#include "sleephq_oximetry.h"

#include <variant>

namespace ExportSync::Worker {

struct SleepHqRetry : ExportRetry {
    static constexpr uint32_t HeapCheckMs = 10000;
    const char *delay_source;
    uint8_t attempt;
    bool supplement;
    SourceWindow window;
    char therapy_day[9], from_day[9], to_day[9];
};

struct SleepHqState {
    SleepHqStatus status{{true, State::Disabled}, {}};
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    SleepHqRetry retry{}, suspended_repair{};
    ServerDelay server;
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
    std::variant<Rows, SleepHqOximetry::Cursor> work;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    std::unique_ptr<uint32_t, decltype(&aircannect::Memory::free)> dates{nullptr, aircannect::Memory::free};
    uint32_t date_index = 0, collected = 0, distinct = 0;
    uint32_t deadline_epoch = 0;
    uint32_t next_supplement() const override { return deadline_epoch; }

    explicit SleepHqInventory(const SleepHqProfile &owner) : MonthlyTarget(owner.id), profile(owner) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    bool count_root_dates(LocalBudget &budget);
    void finish(RunContext &run, int &identification_crc) override;
};

SourceWindow sleephq_recordings();
ConnectionCheck *check_sleephq(const SleepHqProfile &, RunContext &);
bool start_sleephq(const SleepHqProfile &, TransferSlot &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void restore_sleephq_repair(const SleepHqProfile &);
void reset_sleephq_retry(const SleepHqProfile &, uint32_t);
uint32_t prepare_sleephq_retry(const SleepHqProfile &, Request &);
uint32_t sleephq_resource_wait(const char *error);

}  // namespace ExportSync::Worker

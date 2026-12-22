#pragma once

#include "export_inventory.h"
#include "sleephq_sync.h"

namespace ExportSync::Worker {

struct SleepHqInventory final : MonthlyTarget {
    SleepHqSync::Config config{};
    SleepHqInventory() : MonthlyTarget(Engine::SleepHq) {}

    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    bool count_root_dates(uint32_t generation, uint32_t &count, Backlog &shq);
    void finish(RunContext &run, int &identification_crc) override;
};

extern SleepHqStatus sleephq_status;
extern portMUX_TYPE sleephq_status_mux;
extern ExportRetry sleephq_retry;
bool check_sleephq(RunContext &, char *, size_t);
bool run_sleephq(const Request &, RunContext &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void reset_sleephq_retry(uint32_t);
void set_sleephq_retry(uint32_t);

}  // namespace ExportSync::Worker

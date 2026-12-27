#pragma once

#include <variant>

#include "aerivue_import.h"
#include "export_cloud.h"
#include "export_upload.h"
#include "oxi_export_plan.h"

namespace ExportSync::Worker {

struct AerivueState : ImportState {
    Aerivue::Account account{};
    uint32_t verified_revision = 0;
    bool verified = false;

    // The test, sync and recovery requests all use the same API key.
    uint32_t last_call_ms = 0, debt_ms = 0;
    uint32_t request_wait(uint32_t now);
};

inline AerivueState aerivue{};

struct AerivueSelection {
    char source[39]{};
    bool prefer_bin = false;

    bool load();
    uint32_t policy() const;
    bool walk(const Aerivue::Account &account, RunContext &run, bool count,
              OxiExport::Plan::Cursor &cursor, const OxiExport::Plan::Visit &visit,
              uint32_t &next, bool &ready, const OxiExport::Plan::Staged &staged = {}) const;
};

struct AerivueInventory final : MonthlyTarget {
    using Rows = ExportRecords::SessionReceipts;
    struct Month {
        uint16_t key;
        uint8_t sessions[31];
    };
    struct Batches : MonthRows<Month> {
        uint32_t count = 0;
        bool add(const char *day);
    };
    struct Roots {
        PayloadHash hash{};
        unsigned index = 0, present = 0;
        bool changed = false;
    };
    std::variant<Rows, Batches, Roots, OxiExport::Plan::Cursor> work;
    AerivueSelection selection;
    uint32_t date_index = 0, deadline = 0;
    AerivueInventory() : MonthlyTarget(Engine::Aerivue, true) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    bool configure() override;
    Receipt inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &observations) override;
    void finish(RunContext &run, int &identification_crc) override;
    uint32_t next_supplement() const override { return deadline; }

private:
    bool count_days(LocalBudget &budget);
    bool count_roots(RunContext &run, Roots &roots);
};

ConnectionCheck *check_aerivue(RunContext &);
bool start_aerivue(TransferSlot &);
uint32_t aerivue_retry_delay(const char *error, uint8_t attempt);
void reset_aerivue_retry(uint32_t revision);
inline constexpr RetryHooks aerivue_hooks{
    aerivue.retry, reset_aerivue_retry,
    [](Request &request) { return prepare_import_retry(aerivue, request); },
    cloud_resource_wait, nullptr, &aerivue.server};

}  // namespace ExportSync::Worker

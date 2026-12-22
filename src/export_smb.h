#pragma once

#include "export_inventory.h"
#include "oxi_export.h"
#include "storage_smb_client.h"

namespace ExportSync::Worker {

struct SmbConfig {
    char endpoint[161];
    char user[aircannect::AC_STORAGE_SMB_USER_MAX];
    char password[aircannect::AC_STORAGE_SMB_PASSWORD_MAX];
    bool daily_verify;
};

struct RootFileState {
    bool exists = false;
    bool confirmed = false, reading = false;
    char directory[48];
    char path[80];
    uint8_t marker[20] = {'A', 'B', 'S', 'R', 1};
    uint32_t files_revision = 0, catalog_revision = 0;
    SdStorage::Session source;
    uint64_t size = 0, offset = 0;
    uint32_t crc = 0;
};

struct SmbInventory final : MonthlyTarget {
    ExportRecords::SessionReceipts receipts;
    ExportRecords::SessionReceipts &monthly_rows() override { return receipts; }

    // Oximetry starts after the last CPAP receipt and root check. Only
    // the account hash is needed from then on, including after a yield.
    struct Cpap {
        SmbConfig config{};
        RootFileState root;
    };
    static_assert(sizeof(OxiExport::SmbListings) <= sizeof(Cpap));
    // Keep the 8-byte aligned union after the cursor to fit InventoryWalk.
    OxiExport::SmbCursor cursor;
    union {
        Cpap cpap;
        OxiExport::SmbListings listings;
    };
    unsigned root_index = 0, pending = 0;
    SmbInventory() : MonthlyTarget(Engine::Smb), cpap{} {}

    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    void invalidate_files() override;
    bool roots(RunContext &run, int &identification_crc);

    void finish(RunContext &run, int &identification_crc) override;
};

extern Status smb_status;
extern MaintenanceStamp smb_verification;
extern portMUX_TYPE smb_status_mux;
ConnectionCheck *check_smb(RunContext &);
bool start_smb(TransferSlot &);
uint32_t smb_retry_delay(const char *, uint8_t);

}  // namespace ExportSync::Worker

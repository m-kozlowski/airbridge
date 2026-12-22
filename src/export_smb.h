#pragma once

#include "export_inventory.h"
#include "storage_smb_client.h"

namespace ExportSync::Worker {

struct SmbConfig {
    char endpoint[161];
    char user[aircannect::AC_STORAGE_SMB_USER_MAX];
    char password[aircannect::AC_STORAGE_SMB_PASSWORD_MAX];
};

struct SmbInventory final : MonthlyTarget {
    SmbConfig config{};
    SmbInventory() : MonthlyTarget(Engine::Smb) {}

    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    void invalidate_files() override;
    bool roots(RunContext &run, int &identification_crc);

    void finish(RunContext &run, int &identification_crc) override;
};

extern Status smb_status;
extern portMUX_TYPE smb_status_mux;
bool check_smb(RunContext &, char *, size_t);
bool run_smb(const Request &, RunContext &);
uint32_t smb_retry_delay(const char *, uint8_t);

}  // namespace ExportSync::Worker

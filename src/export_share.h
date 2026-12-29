#pragma once

#include "export_inventory.h"
#include "oxi_export.h"
#include "storage_nfs_client.h"
#include "storage_smb_client.h"
#include "storage_smb_endpoint.h"

#include <variant>

namespace ExportSync::Worker {

struct ShareConfig {
    struct Smb {
        char endpoint[161];
        char user[aircannect::AC_STORAGE_SMB_USER_MAX];
        char password[aircannect::AC_STORAGE_SMB_PASSWORD_MAX];
    };
    std::variant<Smb, aircannect::NfsExportConfig> settings;
    bool daily_verify;
    Engine destination;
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

struct ShareState : ProfileRuntime {
    RunStatus<RunTotals> status{true, State::Disabled};
    MaintenanceStamp verification;
    bool roots_cached = false;
    uint32_t roots_pending = 0, roots_endpoint = 0, roots_catalog_generation = 0;
};

struct ShareProfile {
    Engine id;
    Config::Section section;
    ProfileOwner<ShareState> &state;
    bool AirBridgeConfig::*enabled, AirBridgeConfig::*automatic, AirBridgeConfig::*daily_verify;
    struct Smb {
        EndpointStatus::Field endpoint, user, password;
    };
    struct Nfs {
        EndpointStatus::Field host, volume, directory;
        uint32_t AirBridgeConfig::*uid, AirBridgeConfig::*gid;
    };
    std::variant<Smb, Nfs> fields;

    bool configured(const AirBridgeConfig &cfg) const {
        if (const auto *s = std::get_if<Smb>(&fields)) return !(cfg.*s->endpoint).isEmpty();
        const auto &n = std::get<Nfs>(fields);
        return !(cfg.*n.host).isEmpty() && !(cfg.*n.volume).isEmpty();
    }

    EndpointStatus::Field test_secret(const AirBridgeConfig &saved, const AirBridgeConfig &draft) const {
        const auto *smb = std::get_if<Smb>(&fields);
        if (!smb) return nullptr;
        const auto endpoint = smb->endpoint;
        return aircannect::SmbEndpoint::same_server((saved.*endpoint).c_str(), (draft.*endpoint).c_str())
            ? smb->password : nullptr;
    }

    String address(const AirBridgeConfig &cfg) const;
    log_cat_t category() const { return log_category(id); }
};

struct ShareInventory : MonthlyTarget {
    static constexpr Receipt MaxReceipt = Receipt::Recording;
    const ShareProfile &profile;
    // Catalog receipts, root checks and recording listings never overlap.
    using Rows = ExportRecords::SessionReceipts;
    std::variant<Rows, RootFileState, OxiExport::ShareListings> work;
    OxiExport::ShareCursor cursor;
    RecordingFiles files;
    unsigned pending = 0;
    explicit ShareInventory(const ShareProfile &owner) : MonthlyTarget(owner.id), profile(owner) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override { work.emplace<RootFileState>(); }

    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &) override;

    void invalidate_files() override;
    bool roots(RunContext &run, int &identification_crc);

    void finish(RunContext &run, int &identification_crc) override;
};

SourceWindow share_recordings();
ConnectionCheck *check_share(const ShareProfile &, RunContext &);
bool start_share(const ShareProfile &, TransferSlot &);
FailureKind share_failure(const char *error, RemoteAccess operation);

}  // namespace ExportSync::Worker

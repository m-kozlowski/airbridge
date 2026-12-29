#pragma once

#include <variant>

#include "cloud_import.h"
#include "export_cloud.h"
#include "export_upload.h"
#include "oxi_export_plan.h"

namespace ExportSync::Worker {

struct TokenState : ImportState {
    CloudImport::Account account{};
    uint32_t verified_revision = 0;
    bool identified = false;
    uint32_t limited_selection = 0;
    bool verified_for(uint32_t revision) const {
        return identified && verified_revision == revision && !backfill.access.credentials;
    }
    void premium(uint32_t selection, bool required);
};

struct TokenOwner : ImportOwner<TokenState> {
    // The service budget spans checks, including draft keys, and all transfers.
    uint32_t last_call_ms = 0, debt_ms = 0;
};

struct TokenProfile {
    Engine id;
    Config::Section section;
    TokenOwner &state;
    bool AirBridgeConfig::*enabled, AirBridgeConfig::*automatic;
    String AirBridgeConfig::*key, AirBridgeConfig::*source;
    bool AirBridgeConfig::*prefer_bin;
    struct RequestLimit {
        uint32_t burst, interval_ms;
    } requests;
    CloudImport::Rules rules;
    bool premium = false;

    uint32_t request_wait(uint32_t now) const;

    constexpr unsigned group_limit() const { return CloudImport::Batch::sessions_per_group(rules); }
    bool day(const EdfCatalog::Entry &entry, char (&date)[9]) const;
    bool order_day(const char *date, uint32_t generation, EdfCatalog::DayIndex &days,
                   EdfCatalog::DayIndex::Order &order) const;
};

struct TokenCheck : ConnectionCheck {
    const TokenProfile &profile;
    TokenCheck(const TokenProfile &p, RunContext &ctx) : ConnectionCheck(ctx), profile(p) {}
    Step check(aircannect::CloudImportClient &client);
};

template<class Client>
struct CheckToken final : TokenCheck {
    using TokenCheck::TokenCheck;
    Step step() override {
        Client api;
        return check(api);
    }
};

struct RecordingSelection {
    char source[39]{};
    bool prefer_bin = false;

    bool load(const TokenProfile &profile);
    uint32_t policy() const;
    bool walk(const CloudImport::Account &account, RunContext &run, bool count,
              OxiExport::Plan::Cursor &cursor, const OxiExport::Plan::Visit &visit,
              uint32_t &next, bool &ready, const OxiExport::Plan::Staged &staged = {}) const;
};

// Two extra positions distinguish a final pair from a lone recording.
struct SessionBundle {
    static constexpr unsigned Limit = CloudImport::Batch::BundleSessions;
    uint16_t positions[Limit + 2];
    uint16_t pending = 0;
    uint8_t used = 0;
    bool full(unsigned limit) const { return used == limit + 2; }
    void add(uint16_t position, bool changed);
    unsigned take(unsigned limit);
};

struct TokenInventory : ReceiptTarget {
    static constexpr Receipt MaxReceipt = Receipt::Ignored;
    const TokenProfile &profile;

    using Rows = ExportRecords::SessionReceipts;
    struct Month {
        uint16_t key;
        struct Day {
            uint8_t sessions : 6;
            uint8_t pending : 2;
        } days[31];
    };
    struct Batches : MonthRows<Month> {
        uint32_t count = 0;
        const char *add(const char *day, const TokenProfile &profile, bool pending);
    };
    struct Roots {
        PayloadHash hash{};
        unsigned index = 0, present = 0;
        bool changed = false;
    };
    std::variant<Rows, Batches, Roots, OxiExport::Plan::Cursor> work;
    RecordingSelection selection;
    uint32_t deadline = 0;
    explicit TokenInventory(const TokenProfile &p) : ReceiptTarget(p.id, true), profile(p) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    void group(uint32_t i, const EdfCatalog::Entry &entry) override;
    void finish_groups(LocalBudget &budget) override;
    bool configure() override;
    Receipt inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &observations) override;
    unsigned recording_files(unsigned on_card) const override {
        return profile.rules.resmed() ? CloudImport::Batch::BundleFiles : on_card;
    }
    void finish(RunContext &run, int &identification_crc) override;
    uint32_t next_supplement() const override { return deadline; }

private:
    static bool needs_upload(Receipt receipt) {
        return receipt == Receipt::Recording || receipt == Receipt::Partial;
    }
    unsigned count_fragments(const char *day, EdfCatalog::DayIndex &days);
    bool count_roots(RunContext &run, Roots &roots);
};

struct TokenTransfer : TransferSteps {
    using Key = char[Config::ImportKeyMax + 1];
    using File = CloudImport::File;
    using Batch = CloudImport::Batch;
    enum class Work : uint8_t {
        Account, Recover, Catalog, Day, Oximetry, Hash, Create, Upload,
        Process, Wait, Status, Missing, Save, Confirm, Clear, Done
    };

    const Request &request;
    RunContext &run;
    const SyncScope scope;
    Key key{};
    const TokenProfile &profile;
    CloudImport::Account account{};
    struct Progress : TransferProgress {
        TokenTransfer *transfer;
        LocalBudget &budget;
        explicit Progress(TokenTransfer &t) : TransferProgress{}, transfer(&t), budget(t.run.budget) {}
    } progress;
    Work work = Work::Account, after_save{}, after_batch{};
    Batch::Slot journal = Batch::Slot::Main;
    Batch batch;
    PayloadHash hash{};
    uint32_t edf_revision = 0;
    unsigned index = 0;
    uint32_t poll_started = 0;
    bool polling = false;
    char error[96]{};
    bool hashing = false, recovering = false, changed = false, incomplete = false;
    bool stored = false, lost_reply = false, throttled = false;
    bool refused_batch = false, unrelated = false;
    bool root_only = false, sent_day = false, checked_roots = false;
    bool reuse_edf_hash = false;

    EdfCatalog::DayIndex days;
    EdfCatalog::DayIndex::Order order;
    uint32_t catalog_generation = 0;
    uint32_t session = 0, remaining = 0;
    SessionBundle bundle;
    std::unique_ptr<EdfCatalog::Entry[], decltype(&aircannect::Memory::free)>
        members{nullptr, aircannect::Memory::free};
    uint8_t member_slots = 0;
    bool resize_members(unsigned slots);
    uint8_t selected = 0;
    using Rows = ExportRecords::SessionReceipts;
    struct FreeRows {
        void operator()(Rows *rows) const {
            rows->~Rows();
            aircannect::Memory::free(rows);
        }
    };
    std::unique_ptr<Rows, FreeRows> rows;
    bool need_rows();
    DateMasks pending;
    uint16_t month = 0;
    char date[9]{};
    char confirmed_batch_day[9]{};
    RecordingSelection selection;
    OxiExport::Plan::Cursor cursor{};
    WarningDates cpap, oximetry;
    char cpap_reason[48]{}, ox_reason[48]{}, last_refused[9]{};
    uint8_t refused_roots = 0, first_root = 0;
    char root_reason[48]{};

    TokenTransfer(const TokenProfile &p, TransferSlot &slot)
        : request(slot.request), run(slot.context), scope(request.scope()), profile(p), progress(*this) {
        run.transfer_progress = &progress;
    }

    bool storage_access(bool acquire, bool = false) { return export_storage_access(&run, acquire); }
    bool durable_state_pending() const override { return progress.waiting_sd || work == Work::Save; }
    const char *wait_reason() const override { return throttled ? "rate_limit" : "import_status"; }
    void release_transport() override { api().disconnect(); }
    bool pause(bool suspended) override;
    size_t retained_file_bytes() const override;
    void release_buffers(bool service_wait) override;
    Step next(Work phase) { work = phase; return Step::Next; }
    Step fail(const char *why);
    void phase(const char *name, const char *file = "");
    void publish(const char *state);
    Step checkpoint(Work phase);
    Step start_plan();
    bool load_journal(Batch::Slot slot);
    bool select_journal();
    Step recover();
    virtual aircannect::CloudImportClient &api() = 0;
    virtual Step remote() = 0;
    virtual Work resume_request() const = 0;
    virtual void clear_request() {}
    Step inventory();
    bool roots();
    const char *add_session(const EdfCatalog::Entry &entry, uint16_t prior);
    Step plan_day();
    bool select_recordings();
    Step recordings();
    Step check_files(bool replay);
    void warn_root(const File &file, const char *reason);
    void warn(const char *reason, const File *item);
    Step missing(File &file, bool refresh = false);
    bool check_recording(const File &file, const char *path, bool &matches);
    Step scan_file();
    Step scanned();

    Step storage_error(const char *code) { return run.storage_error(error, sizeof(error), code); }

    enum class Exchange { Write, Lookup, CreateImport };

    template<class Send>
    Step send(Send operation, Exchange kind = Exchange::Write) {
        // Charge only the start of the HTTP request. A multipart upload
        // can take several turns, including local preparation before POST.
        if (!api().upload_active() && (wait_ms = profile.request_wait(millis()))) {
            throttled = true;
            return Step::Paused;
        }
        // Only creation returns an import ID that cannot be looked up again.
        progress.needs_receipt = kind == Exchange::CreateImport;
        bool resumed;
        const bool ok = with_network(progress, run.operation, operation, kind == Exchange::Lookup, resumed);
        progress.needs_receipt = false;
        if (ok) {
            // A handled HTTP refusal also completes a protocol step.
            if (api().access_confirmed()) run.confirm(RemoteAccess::Account);
            return Step::Done;
        }
        if (api().upload_active()) return Step::Next;
        profile.state.retry_after(run.config_revision, api().retry_after_ms());
        lost_reply = api().dropped();
        return fail(resumed && *api().last_error() ? api().last_error() : "storage_unavailable");
    }
    Step verify_account();
    bool poll_expired(uint32_t now) const;
    Step poll_import();
    Step wait_status();
    Step confirm();
    uint32_t count_results(bool skipped);
    Step complete_batch(bool skipped = false);
    Step step() override;
    Step advance();
    void warnings(bool ox);
    bool finish(bool success) override;
};

template<class Service>
struct TokenClientTransfer : TokenTransfer {
    using TokenTransfer::TokenTransfer;
    static TokenClientTransfer *create(const TokenProfile &, TransferSlot &) = delete;

    Service client;
    Service &api() override { return client; }
    bool between_operations() const override { return !client.upload_active(); }
};

bool start_token_transfer(const TokenProfile &profile, TransferSlot &slot, TokenTransfer *transfer);

}  // namespace ExportSync::Worker

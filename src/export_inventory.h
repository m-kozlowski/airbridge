#pragma once

#include <array>
#include <initializer_list>
#include <string>

#include "export_backend.h"
#include "export_files.h"
#include "export_month.h"

namespace ExportSync::Worker {

// A receipt is scoped to a destination. Only the observed file count is
// shared. Unknown must remain zero for newly allocated and invalidated rows.
enum class Receipt : uint8_t { Unknown, Waiting, Complete, Recording, Confirming, Roots, Partial, Ignored };

// Pack the states that the registered inventory types can produce.
// The first word also holds the shared count of checksum sidecars.
struct ReceiptLayout {
    static constexpr unsigned FileBits = 3;
    struct Field { uint8_t word, shift, mask; };
    std::array<Field, receipt_columns.count> fields{};
    uint8_t words = 1;

    constexpr explicit ReceiptLayout(const std::array<Receipt, unsigned(Engine::Count)> &last) {
        unsigned shift = FileBits;
        for (const auto &key : destination_keys) {
            if (!key.catalog) continue;
            unsigned bits = 0;
            for (auto value = unsigned(last[unsigned(key.id)]); value; value >>= 1) ++bits;
            if (shift + bits > 16) {
                ++words;
                shift = 0;
            }
            fields[receipt_columns[key.id]] = {uint8_t(words - 1), uint8_t(shift), uint8_t((1u << bits) - 1)};
            shift += bits;
        }
    }

    constexpr Field field(Engine id) const { return fields[receipt_columns[id]]; }
};

// These objects live for a single catalog walk. Each destination provides
// its receipt lookup and counts files outside the session. A destination
// without monthly banks can participate without fabricating a bank path.
struct CatalogTarget {
    const EngineAdapter &engine;
    Backlog total{};
    uint32_t supplement_files = 0, uploads = 0;
    ExportRecords::ChangedMonths &changes;
    const bool journal_dates, file_versions;
    bool invalidate = false, requested = false, reuse_supplement = false;
    bool recordings_ready = false, grouping = false;
    bool automatic = false;

    explicit CatalogTarget(Engine id, bool track_versions = false)
        : engine(*engine_adapter(id)), changes(ExportRecords::changes_for(id)),
          journal_dates(destination_keys[unsigned(id)].therapy_dates), file_versions(track_versions) {}
    virtual bool configure() = 0;
    virtual Receipt inspect(const EdfCatalog::Entry &, SdStorage::Reader &observations) = 0;
    // Zero asks the shared walk to read the sidecar count from the card.
    virtual unsigned recording_files(unsigned on_card) const { return on_card; }
    virtual void finish(RunContext &, int &) {}
    virtual void restore(uint32_t) {}
    virtual void seal(uint32_t, bool) {}
    virtual void invalidate_files() {}
    virtual void retain_month(bool, size_t &) {}
    virtual void release() {}
    // Called with the catalog mutex held after all receipt banks have
    // been released. Only group already counted rows in RAM here.
    virtual void group(uint32_t, const EdfCatalog::Entry &) {}
    virtual void finish_groups(LocalBudget &) {}
    virtual uint32_t next_supplement() const { return 0; }

    bool current() const {
        return total.config_revision == Config::revision(engine.section) &&
            total.selection_revision == Config::selection_revision(engine.section);
    }

    bool changed(const EdfCatalog::Entry &entry) const {
        return changes.contains(entry.file_prefix) ||
               (journal_dates && changes.contains(entry.therapy_day));
    }

    Receipt at(uint32_t i) const;
    void set(uint32_t i, Receipt value);

    void fail(const char *error) {
        total.known = false;
        if (error) copy_text(total.error, sizeof(total.error), error);
    }

    void publish();
};

struct ReceiptTarget : CatalogTarget {
    uint32_t account = 0;
    virtual ExportRecords::SessionReceipts &monthly_rows() = 0;
    using CatalogTarget::CatalogTarget;

    void retain_month(bool recent, size_t &available) override {
        monthly_rows().retain_month(recent, available);
    }
    void release() override { monthly_rows().clear(); }
};

// A catalog proof cannot cover changes inside DATALOG. Only accounts
// that accept the catalog identity alone can skip a whole month.
struct MonthlyTarget : ReceiptTarget {
    ExportRecords::MonthProof proof;
    explicit MonthlyTarget(Engine id) : ReceiptTarget(id) {}
    void restore(uint32_t index) override;
    void seal(uint32_t index, bool interrupted) override;
};

struct CatalogPass {
    uint32_t row = 0, target = 0, generation = 0;
    uint32_t invalidate_row = 0, group_row = 0;
    int identification_crc = -1;
    bool active = false, rows_done = false;
};

// One bit per loaded row in this turn. Retirements can move a recent
// session anywhere in the catalog, including before a run of old rows.
struct CatalogWindow {
    uint32_t first = UINT32_MAX, mask = UINT32_MAX;

    bool load(History history, uint32_t generation, uint32_t begin, uint32_t end) {
        static_assert(LocalBudget::Limit <= 32);
        first = begin;
        if (!history.first) return true;
        mask = 0;
        return EdfCatalog::visit_loaded(generation, [&](uint32_t i, const EdfCatalog::Entry &entry) {
            if (history.includes(entry.therapy_day)) mask |= 1u << (i - first);
            return true;
        }, first, end);
    }

    bool tail(History history, uint32_t generation, uint32_t end, const LocalBudget &budget) {
        return load(history, generation, end - std::min<uint32_t>(end, budget.left), end);
    }

    bool includes(uint32_t i) const { return (mask & (1u << (i - first))) != 0; }
};

using CatalogTargets = std::initializer_list<CatalogTarget *>;

// Requests from inside the worker concern just the selected account.
// Shared source changes still use request_backlog_refresh().
inline void request_target_count(Engine id, bool supplement = false) {
    if (!destination_keys[size_t(id)].catalog) return;
    auto &changes = ExportRecords::changes_for(id);
    if (supplement) changes.mark_supplement();
    else changes.recount = true;
}

void invalidate_backlog_entry(uint32_t index, Engine id);
Backlog completed_backlog(Engine id, const RunContext &run, const EdfCatalog::Status &catalog,
                          uint32_t files_revision, uint32_t waiting_sessions);
std::string ox_account(Engine id, uint32_t hash);
bool skip_complete_month(uint32_t &remaining, uint32_t &first, Engine id,
                         uint32_t account, uint32_t generation,
                         ExportRecords::SessionReceipts &receipts);

template <typename T, typename Outcome>
static void capture_run_outcome(Outcome &finished, const T &result,
                                bool success, uint32_t epoch) {
    finished = {};
    finished.available = true;
    finished.success = success;
    finished.finished_epoch = epoch;
    finished.files_uploaded = result.files_uploaded;
    finished.files_skipped = result.files_skipped;
    finished.bytes_uploaded = result.bytes_uploaded;
    if (!success) copy_text(finished.error, sizeof(finished.error), result.last_error);
    if constexpr (std::is_base_of<ImportStatus, T>::value) {
        finished.files_attached = result.files_attached;
        finished.import_id = result.import_id;
        copy_text(finished.import_uuid, sizeof(finished.import_uuid), result.import_uuid);
        copy_text(finished.import_status, sizeof(finished.import_status), result.import_status);
    }
}

}  // namespace ExportSync::Worker

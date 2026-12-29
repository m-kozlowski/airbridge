#pragma once

#include <tuple>
#include <utility>

#include "aerivue_client.h"
#include "breathing_room_client.h"
#include "export_import.h"
#include "export_share.h"
#include "export_sleephq.h"
#include "oxi_export_plan.h"

// Include only in the worker translation unit. Protocols depend on the
// worker contract in export_backend.h, never on this list or each other.
namespace ExportSync::Worker {

static Step refresh_catalog(CatalogTargets targets, CatalogPass &pass, RunContext &run);
template <typename T>
static RunResult run_logged(TransferSlot &, bool (*)(TransferSlot &),
                            T &);

constexpr Operation manual_sync{Action::Sync, RequestKind::Manual, Priority::Interactive};
constexpr Operation manual_check{Action::Check, RequestKind::Manual, Priority::Interactive};
constexpr Operation startup_check{Action::Check, RequestKind::Startup, Priority::Normal};
constexpr Operation automatic_sync{Action::Sync, RequestKind::PostTherapy, Priority::Urgent};
constexpr Operation catch_up{Action::Sync, RequestKind::IdleBackfill, Priority::Idle, false, true};
constexpr Operation sync_supplement{Action::Sync, RequestKind::Supplement, Priority::Normal, false, true};
constexpr Operation retry_sync{Action::Sync, RequestKind::Retry, Priority::Urgent, false, true};

constexpr Operation share_operations[] = {
    manual_sync, manual_check, startup_check, automatic_sync, catch_up, sync_supplement,
    {Action::Reconcile, RequestKind::Maintenance, Priority::Maintenance, false, true, true, 86400000UL},
};
constexpr Operation sleephq_operations[] = {
    manual_sync, manual_check, startup_check, automatic_sync, catch_up, sync_supplement, retry_sync,
    {Action::Repair, RequestKind::Manual, Priority::Interactive, true},
    {Action::Repair, RequestKind::Retry, Priority::Urgent, true, true},
};

// A destination contributes one target to the shared catalog pass or
// supplies its own inventory and freshness callbacks.
template<class... Target>
struct Destination {
    static_assert(sizeof...(Target) <= 1);
    using Targets = std::tuple<Target...>;
    EngineAdapter adapter;

    static constexpr Receipt max_receipt() {
        if constexpr (sizeof...(Target)) {
            using Inventory = std::tuple_element_t<0, Targets>;
            static_assert(Inventory::MaxReceipt >= Receipt::Recording);
            return Inventory::MaxReceipt;
        }
        return Receipt::Unknown;
    }

    constexpr bool valid() const {
        if (destination_keys[unsigned(adapter.id)].catalog != bool(sizeof...(Target))) return false;
        if constexpr (sizeof...(Target))
            return !adapter.inventory && !adapter.inventory_current && !adapter.release_inventory;
        return adapter.inventory && adapter.inventory_current && adapter.release_inventory;
    }
};

template<class... Entries>
struct Registry {
    using Targets = decltype(std::tuple_cat(std::declval<typename Entries::Targets>()...));
    std::array<EngineAdapter, sizeof...(Entries)> adapters;
    bool valid;
    constexpr Registry(Entries... entries) : adapters{entries.adapter...}, valid((entries.valid() && ...)) {}

    static constexpr ReceiptLayout receipt_layout() {
        return ReceiptLayout({Entries::max_receipt()...});
    }
};

// A protocol binds its own settings, mutable state and receipt namespace.
// The worker only dispatches the resulting callbacks.
template<class Target, const auto &profile>
struct BoundTarget final : Target {
    BoundTarget() : Target(profile) {}
};

template<const ShareProfile &profile>
constexpr auto share_destination(ImportFields::Attachments attachments = ImportFields::Attachments::None) {
    auto fields = EndpointStatus::bind<profile.state>([](const auto &cfg) { return profile.address(cfg); });
    fields.import_fields.attachments = attachments;
    return Destination<BoundTarget<ShareInventory, profile>>{{
        profile.id, profile.section, share_operations, profile.enabled, profile.automatic,
        [](const auto &cfg) { return profile.configured(cfg); },
        fields,
        [](RunContext &run) { return check_share(profile, run); },
        [](const auto &saved, const auto &draft) { return profile.test_secret(saved, draft); },
        [](TransferSlot &slot) {
            return run_logged(slot, [](TransferSlot &s) { return start_share(profile, s); }, profile.state->status);
        },
        {PostScope::SessionAndStr, share_failure, nullptr, share_recordings,
         []() -> const MaintenanceStamp * { return &profile.state->verification; }}}};
}

template<const SleepHqProfile &profile>
inline constexpr RetryHooks sleephq_hooks{
    []() -> ExportRetry * { return profile.state.data ? &profile.state->retry : nullptr; },
    [](uint32_t revision) { reset_sleephq_retry(profile, revision); },
    [](Request &request) { return prepare_import_retry(*profile.state, request); },
    [] { restore_sleephq_repair(profile); }, &profile.state.server};

template<const SleepHqProfile &profile>
constexpr auto sleephq_destination() {
    auto fields = EndpointStatus::bind<profile.state>(nullptr, profile.team, profile.device);
    fields.import_fields.attachments = ImportFields::Attachments::Both;
    return Destination<BoundTarget<SleepHqInventory, profile>>{{
        profile.id, profile.section, sleephq_operations, profile.enabled, profile.automatic,
        [](const auto &cfg) { return !(cfg.*profile.client_id).isEmpty() && !(cfg.*profile.client_secret).isEmpty(); },
        fields,
        [](RunContext &run) { return check_sleephq(profile, run); },
        [](const auto &, const auto &) { return profile.client_secret; },
        [](TransferSlot &slot) {
            return run_logged(slot, [](TransferSlot &s) { return start_sleephq(profile, s); },
                              profile.state->status);
        },
        {PostScope::Day, sleephq_failure, &sleephq_hooks<profile>, cloud_recordings}}};
}

inline ProfileOwner<ShareState> smb_state{};
inline ImportOwner<SleepHqState> sleephq_state{};
inline constexpr ShareProfile smb_profile{
    Engine::Smb, Config::Section::Smb, smb_state,
    &AirBridgeConfig::smb_enabled, &AirBridgeConfig::smb_auto_after_therapy, &AirBridgeConfig::smb_daily_verify,
    ShareProfile::Smb{&AirBridgeConfig::smb_endpoint, &AirBridgeConfig::smb_user, &AirBridgeConfig::smb_password}};
inline ProfileOwner<ShareState> nfs_state{};
inline constexpr ShareProfile nfs_profile{
    Engine::Nfs, Config::Section::Nfs, nfs_state,
    &AirBridgeConfig::nfs_enabled, &AirBridgeConfig::nfs_auto_after_therapy, &AirBridgeConfig::nfs_daily_verify,
    ShareProfile::Nfs{&AirBridgeConfig::nfs_host, &AirBridgeConfig::nfs_export, &AirBridgeConfig::nfs_dir,
                      &AirBridgeConfig::nfs_uid, &AirBridgeConfig::nfs_gid}};
inline constexpr SleepHqProfile sleephq_profile{
    Engine::SleepHq, Config::Section::SleepHq, sleephq_state,
    &AirBridgeConfig::sleephq_enabled, &AirBridgeConfig::sleephq_auto_after_therapy, &AirBridgeConfig::sleephq_prefer_bin,
    &AirBridgeConfig::sleephq_client_id, &AirBridgeConfig::sleephq_client_secret, &AirBridgeConfig::sleephq_team_id,
    &AirBridgeConfig::sleephq_device_id, &AirBridgeConfig::sleephq_oximetry_source};

constexpr Operation token_operations[] = {
    manual_sync, manual_check, startup_check, automatic_sync, catch_up, sync_supplement, retry_sync,
};

// A connection check and its upload must use the same protocol.
template<>
auto TokenClientTransfer<aircannect::AerivueClient>::create(const TokenProfile &, TransferSlot &)
    -> TokenClientTransfer *;
template<>
auto TokenClientTransfer<aircannect::BreathingRoomClient>::create(const TokenProfile &, TransferSlot &)
    -> TokenClientTransfer *;

template<const TokenProfile &profile>
inline constexpr RetryHooks token_hooks{
    []() -> ExportRetry * { return profile.state.data ? &profile.state->retry : nullptr; },
    [](uint32_t revision) { reset_import_retry(*profile.state, revision); },
    [](Request &request) { return prepare_import_retry(*profile.state, request); },
    nullptr, &profile.state.server};

template<const TokenProfile &profile, class Client>
constexpr auto token_destination() {
    static_assert(Client::Format.supports(profile.rules.format), "Unsupported import format");
    static_assert(profile.rules.format.recordings <= CloudImport::Batch::Recordings);
    static_assert(profile.group_limit() <= SessionBundle::Limit);
    auto fields = EndpointStatus::bind<profile.state>();
    fields.import_fields.uuid = true;
    fields.import_fields.refusals = true;
    fields.import_fields.premium = profile.premium;
    return Destination<BoundTarget<TokenInventory, profile>>{{
        profile.id, profile.section, token_operations, profile.enabled, profile.automatic,
        [](const auto &cfg) { return !(cfg.*profile.key).isEmpty(); },
        fields,
        [](RunContext &run) -> ConnectionCheck * { return new (std::nothrow) CheckToken<Client>(profile, run); },
        [](const auto &, const auto &) { return profile.key; },
        [](TransferSlot &slot) {
            return run_logged(slot, [](TransferSlot &s) {
                return start_token_transfer(profile, s, TokenClientTransfer<Client>::create(profile, s));
            }, profile.state->status);
        },
        {PostScope::Day, import_failure, &token_hooks<profile>, cloud_recordings, nullptr,
         [](const EdfCatalog::Entry &entry, char (&date)[9]) { return profile.day(entry, date); }}}};
}

inline TokenOwner aerivue{};
inline constexpr TokenProfile aerivue_profile{
    Engine::Aerivue, Config::Section::Aerivue, aerivue,
    &AirBridgeConfig::aerivue_enabled, &AirBridgeConfig::aerivue_auto_after_therapy,
    &AirBridgeConfig::aerivue_key, &AirBridgeConfig::aerivue_oximetry_source,
    &AirBridgeConfig::aerivue_prefer_bin, {120, 750}, {aircannect::AerivueClient::Format}};

inline constexpr auto room_rules = [] {
    CloudImport::Rules rules{aircannect::BreathingRoomClient::Format};
    rules.files = CloudImport::Rules::Files::ResMed;
    rules.identification_crc = false;
    rules.join_noon = true;
    rules.group_sessions = true;
    rules.oximetry_mib = 8;
    return rules;
}();

inline TokenOwner breathing_room{};
inline constexpr TokenProfile breathing_room_profile{
    Engine::BreathingRoom, Config::Section::BreathingRoom, breathing_room,
    &AirBridgeConfig::breathingroom_enabled, &AirBridgeConfig::breathingroom_auto_after_therapy,
    &AirBridgeConfig::breathingroom_token, &AirBridgeConfig::breathingroom_oximetry_source,
    &AirBridgeConfig::breathingroom_prefer_bin, {}, room_rules, true};

constexpr Registry registry{
    // The public SMB response includes a zero attachment count in last_run.
    share_destination<smb_profile>(ImportFields::Attachments::LastRun),
    sleephq_destination<sleephq_profile>(),
    share_destination<nfs_profile>(),
    token_destination<aerivue_profile, aircannect::AerivueClient>(),
    token_destination<breathing_room_profile, aircannect::BreathingRoomClient>(),
};
constexpr decltype(registry.adapters) engines = registry.adapters;
static_assert(registry.valid, "Choose one catalog target or both independent inventory callbacks");
constexpr bool valid_registry() {
    for (size_t i = 0; i < size_t(Engine::Count); ++i) {
        if (size_t(engines[i].id) != i || !engines[i].valid()) return false;
        for (size_t j = 0; j < i; ++j)
            if (&engines[i].published.owner == &engines[j].published.owner ||
                engines[i].section == engines[j].section) return false;
    }
    return true;
}
static_assert(valid_registry(), "Register each destination with its own status in Engine order");

// Keep only a suspended pass. Normal status wakes and short counts
// need no allocation, and starting a transfer releases the month rows.
struct InventoryWalk {
    CatalogPass pass;
    decltype(registry)::Targets targets;

    template<class Visit>
    auto with_targets(Visit visit) {
        return std::apply([&](auto &...item) { return visit(CatalogTargets{&item...}); }, targets);
    }

    struct Free {
        void operator()(InventoryWalk *walk) const {
            walk->~InventoryWalk();
            aircannect::Memory::free(walk);
        }
    };
};
static std::unique_ptr<InventoryWalk, InventoryWalk::Free> inventory;

static void discard_inventory() {
    if (!inventory) return;
    inventory->with_targets([](CatalogTargets targets) {
        for (auto *target : targets)
            if (target->requested) request_target_count(target->engine.id);
    });
    inventory.reset();
}

static Step refresh_backlog(LocalBudget &budget, bool *counting) {
    OxiExport::Plan::release_utc_page();
    InventoryWalk local{};
    auto &walk = inventory ? *inventory : local;
    RunContext run{};
    run.budget = budget;
    const auto result = walk.with_targets([&](CatalogTargets targets) {
        const auto step = refresh_catalog(targets, walk.pass, run);
        if (step == Step::Next) {
            for (const auto *target : targets)
                counting[size_t(target->engine.id)] = (walk.pass.active && target->requested) ||
                    target->changes.recount;
        }
        return step;
    });
    budget = run.budget;
    if (!walk.pass.active) inventory.reset();
    else if (!inventory) {
        auto *memory = aircannect::Memory::alloc_large(sizeof(InventoryWalk), sizeof(InventoryWalk) <= 4096);
        if (memory) inventory.reset(new (memory) InventoryWalk(std::move(local)));
        else {
            walk.with_targets([](CatalogTargets targets) {
                for (auto *target : targets) {
                    if (!target->requested || !target->current()) continue;
                    if (target->total.known) target->fail("backlog_alloc");
                    target->publish();
                }
            });
            return Step::Failed;
        }
    }
    return result;
}

}  // namespace ExportSync::Worker

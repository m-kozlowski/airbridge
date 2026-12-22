#pragma once

#include <tuple>
#include <utility>

#include "export_smb.h"
#include "export_sleephq.h"

// Include only in the worker translation unit. Protocols depend on the
// worker contract in export_backend.h, never on this list or each other.
namespace ExportSync::Worker {

static Step refresh_catalog(CatalogTargets targets, CatalogPass &pass, RunContext &run);
template <typename T>
static RunResult run_logged(TransferSlot &, bool (*)(TransferSlot &),
                            void (*)(T &), bool generic_error = true);

static Step refresh_backlog(LocalBudget &budget);

constexpr RetryHooks sleephq_hooks{sleephq_retry, reset_sleephq_retry,
                                    prepare_sleephq_retry, sleephq_resource_wait};
constexpr Operation manual_sync{Action::Sync, RequestKind::Manual, Priority::Interactive};
constexpr Operation manual_check{Action::Check, RequestKind::Manual, Priority::Interactive};
constexpr Operation startup_check{Action::Check, RequestKind::Startup, Priority::Normal};
constexpr Operation automatic_sync{Action::Sync, RequestKind::PostTherapy, Priority::Urgent};
constexpr Operation catch_up{Action::Sync, RequestKind::IdleBackfill, Priority::Idle, false, true};
constexpr Operation sync_oximetry{Action::Sync, RequestKind::Oximetry, Priority::Normal, false, true};
constexpr Operation retry_sync{Action::Sync, RequestKind::Retry, Priority::Urgent, false, true};

constexpr Operation smb_operations[] = {
    manual_sync, manual_check, startup_check, automatic_sync, catch_up, sync_oximetry,
    {Action::Reconcile, RequestKind::Maintenance, Priority::Maintenance, false, true, true, 86400000UL},
};
constexpr Operation sleephq_operations[] = {
    manual_sync, manual_check, startup_check, automatic_sync, catch_up, sync_oximetry, retry_sync,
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

    constexpr bool valid() const {
        if (destination_keys[unsigned(adapter.id)].catalog != bool(sizeof...(Target))) return false;
        if constexpr (sizeof...(Target))
            return !adapter.inventory && !adapter.inventory_current && !adapter.release_inventory;
        return adapter.inventory && adapter.inventory_current && adapter.release_inventory;
    }

    constexpr EngineAdapter bind() const {
        auto result = adapter;
        if constexpr (sizeof...(Target)) result.inventory = refresh_backlog;
        return result;
    }
};

template<class... Entries>
struct Registry {
    using Targets = decltype(std::tuple_cat(std::declval<typename Entries::Targets>()...));
    std::array<EngineAdapter, sizeof...(Entries)> adapters;
    bool valid;
    constexpr Registry(Entries... entries) : adapters{entries.bind()...}, valid((entries.valid() && ...)) {}
};

constexpr Registry registry{
    Destination<SmbInventory>{{Engine::Smb, Config::Section::Smb, smb_operations,
     &AirBridgeConfig::smb_enabled, &AirBridgeConfig::smb_auto_after_therapy,
     [](const auto &cfg) { return !cfg.smb_endpoint.isEmpty(); },
     {smb_status, smb_status_mux, "SMB", &AirBridgeConfig::smb_endpoint}, check_smb,
     [](TransferSlot &slot) { return run_logged(slot, start_smb, get_status); },
     {PostScope::SessionAndStr, smb_retry_delay, "smb_access_denied", nullptr, OximetryScope::All, true,
      &smb_verification}}},
    Destination<SleepHqInventory>{{Engine::SleepHq, Config::Section::SleepHq, sleephq_operations,
     &AirBridgeConfig::sleephq_enabled, &AirBridgeConfig::sleephq_auto_after_therapy,
     [](const auto &cfg) { return !cfg.sleephq_client_id.isEmpty() && !cfg.sleephq_client_secret.isEmpty(); },
     {sleephq_status, sleephq_status_mux, "SleepHQ", nullptr,
      &AirBridgeConfig::sleephq_team_id, &AirBridgeConfig::sleephq_device_id}, check_sleephq,
     [](TransferSlot &slot) {
         return run_logged(slot, start_sleephq, get_sleephq_status, false);
     },
     {PostScope::Session, sleephq_retry_delay, nullptr, &sleephq_hooks, OximetryScope::Selected}}},
};
constexpr decltype(registry.adapters) engines = registry.adapters;
static_assert(registry.valid, "Choose one catalog target or both independent inventory callbacks");
static_assert([] {
    for (size_t i = 0; i < size_t(Engine::Count); ++i)
        if (size_t(engines[i].id) != i || !engines[i].valid()) return false;
    return true;
}(), "Register each export destination once in Engine order");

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
    inventory.reset();
    request_backlog_refresh();
}

static Step refresh_backlog(LocalBudget &budget) {
    InventoryWalk local{};
    auto &walk = inventory ? *inventory : local;
    RunContext run{};
    run.budget = budget;
    const auto result = walk.with_targets([&](CatalogTargets targets) {
        return refresh_catalog(targets, walk.pass, run);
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

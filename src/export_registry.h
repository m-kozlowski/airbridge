#pragma once

#include "export_smb.h"
#include "export_sleephq.h"

// Include only in the worker translation unit. Protocols depend on the
// worker contract in export_backend.h, never on this list or each other.
namespace ExportSync::Worker {

static bool refresh_catalog(CatalogTargets targets);
template <typename T>
static RunResult run_logged(const Request &, bool (*)(const Request &, RunContext &),
                            void (*)(T &), bool generic_error = true);

// The shared catalog runs once even if multiple destinations request it.
static bool refresh_backlog() {
    SmbInventory smb;
    SleepHqInventory shq;
    return refresh_catalog({&smb, &shq});
}

constexpr RetryHooks sleephq_hooks{sleephq_retry, reset_sleephq_retry, set_sleephq_retry};
constexpr uint8_t SYNC_CHECK_ACTIONS = (1u << unsigned(Action::Sync)) |
                                      (1u << unsigned(Action::Check));
constexpr EngineAdapter engines[] = {
    {Engine::Smb, Config::Section::Smb, SYNC_CHECK_ACTIONS,
     &AirBridgeConfig::smb_enabled, &AirBridgeConfig::smb_auto_after_therapy,
     [](const auto &cfg) { return !cfg.smb_endpoint.isEmpty(); },
     {smb_status, smb_status_mux}, check_smb,
     [](const Request &request) { return run_logged(request, run_smb, get_status); },
     {PostScope::SessionAndStr, smb_retry_delay, "smb_access_denied", nullptr, OximetryScope::All}, refresh_backlog},
    {Engine::SleepHq, Config::Section::SleepHq,
     SYNC_CHECK_ACTIONS | (1u << unsigned(Action::Repair)),
     &AirBridgeConfig::sleephq_enabled, &AirBridgeConfig::sleephq_auto_after_therapy,
     [](const auto &cfg) { return !cfg.sleephq_client_id.isEmpty() && !cfg.sleephq_client_secret.isEmpty(); },
     {sleephq_status, sleephq_status_mux}, check_sleephq,
     [](const Request &request) {
         return run_logged(request, run_sleephq, get_sleephq_status, false);
     },
     {PostScope::Session, sleephq_retry_delay, nullptr, &sleephq_hooks, OximetryScope::Selected}, refresh_backlog},
};
static_assert([] {
    for (size_t i = 0; i < size_t(Engine::Count); ++i)
        if (size_t(engines[i].id) != i ||
            engines[i].supports(Action::Check) != bool(engines[i].check_connection)) return false;
    return true;
}(), "Register each export destination once in Engine order");

}  // namespace ExportSync::Worker

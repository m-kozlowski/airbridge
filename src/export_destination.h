#pragma once

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <string_view>

namespace ExportSync {

enum class Engine : uint8_t { Smb, SleepHq, Nfs, Aerivue, BreathingRoom, Count };
enum class LegacyReceipts : uint8_t { None, FileMarkers, ImportJournals };

// The three-character prefixes are persistent. Changing registration order
// must never redirect an existing receipt to a different account.
struct DestinationKey {
    Engine id;
    const char *name;
    char prefix[4] = {};
    bool therapy_dates = false;
    LegacyReceipts legacy = LegacyReceipts::None;
    bool catalog = prefix[0] != 0;
    const char *log_tag = name;
};

inline constexpr DestinationKey destination_keys[] = {
    {Engine::Smb, "SMB", "smb", false, LegacyReceipts::FileMarkers},
    {Engine::SleepHq, "SLEEPHQ", "shq", true, LegacyReceipts::ImportJournals},
    {Engine::Nfs, "NFS", "nfs"},
    {Engine::Aerivue, "AERIVUE", "aer"},
    {Engine::BreathingRoom, "BREATHINGROOM", "brr", false, LegacyReceipts::None, true, "BR"},
};

static_assert([] {
    if (sizeof(destination_keys) / sizeof(*destination_keys) != unsigned(Engine::Count)) return false;
    for (const auto &key : destination_keys) {
        if (&destination_keys[unsigned(key.id)] != &key) return false;
        // Leave space for the full message and newline in the local log buffer.
        if (!key.log_tag[0] || std::string_view(key.log_tag).size() > 8) return false;
        for (const auto &prior : destination_keys) {
            if (prior.id == key.id) break;
            if (std::string_view(prior.log_tag) == key.log_tag) return false;
        }
        if (!key.prefix[0]) {
            if (key.legacy != LegacyReceipts::None) return false;
            continue;
        }
        if (!key.catalog || key.prefix[3]) return false;
        for (unsigned i = 0; i < 3; ++i)
            if (key.prefix[i] < 'a' || key.prefix[i] > 'z') return false;
        for (const auto &prior : destination_keys) {
            if (prior.id == key.id) break;
            if (prior.prefix[0] == key.prefix[0] && prior.prefix[1] == key.prefix[1] &&
                prior.prefix[2] == key.prefix[2]) return false;
        }
    }
    return true;
}(), "Register destinations in Engine order with unique log tags and optional receipt prefixes");

// Only catalog participants need a column for every session. Positions
// are private to RAM. An account on the card is always addressed by prefix.
struct ReceiptColumns {
    uint8_t count = 0;
    uint8_t positions[unsigned(Engine::Count)]{};

    constexpr ReceiptColumns() {
        for (const auto &key : destination_keys)
            if (key.catalog) positions[unsigned(key.id)] = count++;
    }

    constexpr unsigned operator[](Engine id) const {
        assert(id < Engine::Count && destination_keys[unsigned(id)].catalog);
        return positions[unsigned(id)];
    }
};
inline constexpr ReceiptColumns receipt_columns{};

struct ReceiptAccount {
    Engine destination;
    uint32_t hash;
};

inline bool account_directory(Engine id, uint32_t hash, char *out, size_t capacity) {
    if (id >= Engine::Count) return false;
    const auto &key = destination_keys[unsigned(id)];
    if (!key.prefix[0]) return false;
    const int n = snprintf(out, capacity, "/airbridge/%s_%08lx", key.prefix, (unsigned long)hash);
    return n > 0 && size_t(n) < capacity;
}

inline const DestinationKey *account_key(const char *name) {
    for (const auto &key : destination_keys)
        if (key.prefix[0] && !strncasecmp(name, key.prefix, 3) && name[3] == '_') return &key;
    return nullptr;
}

}  // namespace ExportSync

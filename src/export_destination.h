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
    // A share acknowledges an entire session at once. Importers can
    // also have partially received files and unprocessed sessions.
    bool whole_session = false;
    bool catalog = prefix[0] != 0;
    const char *log_tag = name;
};

inline constexpr DestinationKey destination_keys[] = {
    {Engine::Smb, "SMB", "smb", false, LegacyReceipts::FileMarkers, true},
    {Engine::SleepHq, "SLEEPHQ", "shq", true, LegacyReceipts::ImportJournals},
    {Engine::Nfs, "NFS", "nfs", false, LegacyReceipts::None, true},
    {Engine::Aerivue, "AERIVUE", "aer"},
    {Engine::BreathingRoom, "BREATHINGROOM", "brr", false, LegacyReceipts::None, false, true, "BR"},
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

    struct Field { uint8_t word, shift, mask; };
    Field fields[unsigned(Engine::Count)]{};
    uint8_t words = 1;

    constexpr ReceiptColumns() {
        unsigned shift = 3; // Unknown, or zero to five checksum sidecars.
        for (const auto &key : destination_keys) {
            if (!key.catalog) continue;
            const unsigned bits = key.whole_session ? 2 : 3;
            if (shift + bits > 16) {
                ++words;
                shift = 0;
            }
            const auto i = unsigned(key.id);
            positions[i] = count++;
            fields[i] = {uint8_t(words - 1), uint8_t(shift), uint8_t((1u << bits) - 1)};
            shift += bits;
        }
    }

    Field field(Engine id) const {
        assert(id < Engine::Count && destination_keys[unsigned(id)].catalog);
        return fields[unsigned(id)];
    }

    unsigned operator[](Engine id) const {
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

#pragma once

#include "oxi_measurement.h"
#include "oxi_source_id.h"
#include <memory>
#include <new>

// One ordered list per channel. IDs may recur across channels, never
// within a list. A saved Auto profile can retain the user's Custom lists.
struct OxiPriorities {
    static constexpr size_t Limit = OxiId::KnownBle + OxiId::NamedUdp + 1;
    struct Rule {
        OxiId::Id id;
        uint8_t rank[OxiMeasurement::Count];
    };
    bool custom = false;
    size_t count = 0;
    std::unique_ptr<Rule[]> rules;

    const Rule *find(const char *id) const {
        if (!custom) return nullptr;
        for (size_t i = 0; i < count; ++i)
            if (!strcmp(rules[i].id, id)) return &rules[i];
        return nullptr;
    }

    enum class Result { Valid, Invalid, NoMemory };

    static Result parse(std::string_view text, OxiPriorities *out = nullptr) {
        if (text == "auto") {
            if (out) *out = {};
            return Result::Valid;
        }
        const auto sep = text.find('|');
        const auto mode = text.substr(0, sep);
        if (sep == text.npos || (mode != "auto" && mode != "custom")) return Result::Invalid;
        text.remove_prefix(sep + 1);

        struct Source {
            std::string_view id;
            uint8_t rank[OxiMeasurement::Count]{};
        } sources[Limit];
        size_t used = 0;
        for (unsigned channel = 0; channel < OxiMeasurement::Count; ++channel) {
            const auto bar = text.find('|');
            if ((bar == text.npos) != (channel + 1 == OxiMeasurement::Count)) return Result::Invalid;
            auto list = text.substr(0, bar);
            if (bar != text.npos) text.remove_prefix(bar + 1);
            uint8_t rank = 0;
            while (!list.empty()) {
                const auto comma = list.find(',');
                const auto id = list.substr(0, comma);
                if (!OxiId::live_source(id)) return Result::Invalid;
                size_t i = 0;
                while (i < used && sources[i].id != id) ++i;
                if (i == used) {
                    if (used == Limit) return Result::Invalid;
                    sources[used++].id = id;
                }
                if (sources[i].rank[channel]) return Result::Invalid;
                sources[i].rank[channel] = ++rank;
                if (comma == list.npos) break;
                list.remove_prefix(comma + 1);
                if (list.empty()) return Result::Invalid;
            }
        }
        if (!out) return Result::Valid;
        OxiPriorities next;
        next.custom = mode == "custom";
        if (used) {
            next.rules.reset(new (std::nothrow) Rule[used]);
            if (!next.rules) return Result::NoMemory;
            next.count = used;
            for (size_t i = 0; i < used; ++i) {
                auto &rule = next.rules[i];
                const auto id = sources[i].id;
                memcpy(rule.id, id.data(), id.size());
                rule.id[id.size()] = 0;
                memcpy(rule.rank, sources[i].rank, sizeof(rule.rank));
            }
        }
        *out = std::move(next);
        return Result::Valid;
    }
};

// Only OxiArbiter consumes a saved update. Multiple saves before its next
// poll can change the switches without replacing a pending list of rules.
struct OxiSettings {
    bool enabled, auto_start, therapy_only, continuous;
    uint16_t interval_ms, udp_port;
};

struct OxiUpdate {
    OxiSettings settings{};
    bool rebind = false;
    OxiPriorities priorities;
};

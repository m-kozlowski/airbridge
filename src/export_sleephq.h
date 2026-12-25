#pragma once

#include "export_inventory.h"
#include "memory_manager.h"
#include "sleephq_sync.h"
#include "sleephq_oximetry.h"

#include <bitset>
#include <variant>

namespace ExportSync::Worker {

// The therapy month can differ from the month in the session filename.
struct TherapyDate {
    uint32_t month, day;

    explicit TherapyDate(const char *text) {
        const uint32_t date = strtoul(text, nullptr, 10);
        const auto m = date / 100 % 100;
        month = date / 10000 * 12 + m - 1;
        day = m && m <= 12 ? date % 100 : 0;
    }

    bool valid() const { return day && day <= 31; }
};

struct SleepHqRetry : ExportRetry {
    static constexpr uint32_t HeapCheckMs = 10000;
    const char *delay_source;
    uint8_t attempt;
    bool supplement;
    SourceWindow window;
    char therapy_day[9], from_day[9], to_day[9];
};

// A history pass needs each date once even if a retirement has moved the
// last session into another month. Warnings can count several files per day.
struct DateMasks {
    struct __attribute__((packed)) Month {
        uint16_t key;
        uint32_t mask;
        uint32_t base() const { return (key / 12 * 100 + key % 12 + 1) * 100; }
    };
    static_assert(sizeof(Month) == 6);
    std::unique_ptr<Month[], void (*)(void *)> rows{nullptr, nullptr};
    uint16_t used = 0;
    bool incomplete = false;

    void append(Month next, bool unique = false) {
        if (incomplete) return;
        for (unsigned i = used; i; --i) {
            auto &row = rows[i - 1];
            if (row.key == next.key && (unique || !(row.mask & next.mask))) {
                row.mask |= next.mask;
                return;
            }
        }
        // 768 B per warning category. The history plan has at most one
        // six-byte row per calendar month in the recorder's epoch range.
        if (used % 8 == 0) {
            auto *p = !unique && used == 128 ? nullptr :
                aircannect::Memory::realloc_large(rows.get(), (used + 8) * sizeof(Month), false);
            if (!p) {
                incomplete = true;
                return;
            }
            rows.release();
            rows = {static_cast<Month *>(p), aircannect::Memory::free};
        }
        rows[used++] = next;
    }

    void insert(const char *day, bool unique) {
        const TherapyDate date(day);
        if (date.valid() && date.month <= UINT16_MAX)
            append({uint16_t(date.month), 1u << (date.day - 1)}, unique);
        else incomplete = true;
    }
};

struct WarningDates : DateMasks {
    uint32_t count = 0;
    char first[9]{};

    void add(const char *day) {
        if (!count) memcpy(first, day, sizeof(first));
        ++count;
        insert(day, false);
    }

    void replace(WarningDates &pass, const Request &request) {
        const auto scope = request.scope();
        if (count && (scope == SyncScope::Range || scope == SyncScope::Recording)) {
            const char *one = scope == SyncScope::Recording ? request.entry.therapy_day : nullptr;
            const auto from = strtoul(one ? one : request.from_day, nullptr, 10);
            const auto to = strtoul(one ? one : request.to_day, nullptr, 10);
            // Without all dates, keep the last proven total until a full
            // pass. A single warning is always known, even without PSRAM.
            if (incomplete && count > 1) return;
            const auto day = strtoul(first, nullptr, 10);
            if (day < from || day > to) memcpy(pass.first, first, sizeof(first));
            if (incomplete) {
                if (day < from || day > to) pass.add(first);
            }
            for (unsigned i = 0; !incomplete && i < used; ++i) {
                auto row = rows[i];
                const uint32_t base = row.base();
                if (to > base && from <= base + 31) {
                    const auto low = from > base ? from - base - 1 : 0;
                    const auto high = to > base + 31 ? 31 : to - base;
                    row.mask &= ~((1u << high) - (1u << low));
                }
                if (!row.mask) continue;
                if (!pass.first[0]) {
                    const auto d = base + 32 - __builtin_clz(row.mask);
                    snprintf(pass.first, sizeof(first), "%08lu", (unsigned long)d % 100000000);
                }
                pass.count += __builtin_popcount(row.mask);
                pass.append(row);
            }
        }
        *this = std::move(pass);
    }

    void publish(uint32_t &total, char (&date)[9]) const {
        total = count;
        memcpy(date, first, sizeof(date));
    }
};

struct SleepHqState {
    SleepHqStatus status{{true, State::Disabled}, {}};
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    SleepHqRetry retry{}, suspended_repair{};
    ServerDelay server;
    WarningDates failed, invalid, oximetry;
};

struct SleepHqProfile {
    Engine id;
    Config::Section section;
    SleepHqState &state;
    bool AirBridgeConfig::*enabled, AirBridgeConfig::*automatic, AirBridgeConfig::*prefer_bin;
    EndpointStatus::Field client_id, client_secret, team, device, oximetry_source;
    const char *name = nullptr;
};

struct SleepHqInventory : MonthlyTarget {
    const SleepHqProfile &profile;
    using Rows = ExportRecords::SessionReceipts;
    using RootMonths = std::bitset<ExportRecords::ChangedMonths::Count>;
    std::variant<Rows, RootMonths, SleepHqOximetry::Cursor> work;
    char source[sizeof(SleepHqSync::Config::oximetry_source)]{};
    bool prefer_bin = false;
    uint32_t date_index = 0, collected = 0;
    uint32_t deadline_epoch = 0;
    uint32_t next_supplement() const override { return deadline_epoch; }

    explicit SleepHqInventory(const SleepHqProfile &owner) : MonthlyTarget(owner.id), profile(owner) {}

    Rows &monthly_rows() override { return std::get<Rows>(work); }
    void release() override;
    bool configure() override;

    Receipt inspect(const EdfCatalog::Entry &entry) override;

    bool count_root_months(LocalBudget &budget);
    void finish(RunContext &run, int &identification_crc) override;
};

SourceWindow sleephq_recordings();
ConnectionCheck *check_sleephq(const SleepHqProfile &, RunContext &);
bool start_sleephq(const SleepHqProfile &, TransferSlot &);
uint32_t sleephq_retry_delay(const char *, uint8_t);
void restore_sleephq_repair(const SleepHqProfile &);
void reset_sleephq_retry(const SleepHqProfile &, uint32_t);
uint32_t prepare_sleephq_retry(const SleepHqProfile &, Request &);
uint32_t sleephq_resource_wait(const char *error);

}  // namespace ExportSync::Worker

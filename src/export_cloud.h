#pragma once

#include "export_inventory.h"
#include "memory_manager.h"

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

struct ImportRetry : ExportRetry {
    uint8_t attempt;
    bool supplement;
    SourceWindow window;
    char therapy_day[9], from_day[9], to_day[9];
};

// Keep only the months encountered. Retired sessions can leave
// recordings from a single day scattered around the catalog.
template<class Month>
struct MonthRows {
    std::unique_ptr<Month[], void (*)(void *)> rows{nullptr, nullptr};
    uint16_t used = 0;
    bool incomplete = false;

    bool push(Month value) {
        if (used % 8 == 0) {
            auto *p = aircannect::Memory::realloc_large(rows.get(), (used + 8) * sizeof(Month), false);
            if (!p) return false;
            rows.release();
            rows = {static_cast<Month *>(p), aircannect::Memory::free};
        }
        rows[used++] = value;
        return true;
    }
};

struct __attribute__((packed)) MonthMask {
    uint16_t key;
    uint32_t mask;
    uint32_t base() const { return (key / 12 * 100 + key % 12 + 1) * 100; }
};
static_assert(sizeof(MonthMask) == 6);

struct DateMasks : MonthRows<MonthMask> {
    using Month = MonthMask;
    void append(Month next, bool unique = false) {
        if (incomplete) return;
        for (unsigned i = used; i; --i) {
            auto &row = rows[i - 1];
            if (row.key == next.key && (unique || !(row.mask & next.mask))) {
                row.mask |= next.mask;
                return;
            }
        }
        // A plan has one row per month. A warning can refer to
        // multiple recordings per day and keeps at most 768 B.
        if ((!unique && used == 128) || !push(next)) {
            incomplete = true;
            return;
        }
        // The last catalog row may be an older recording appended by
        // an audit. Order the distinct months, not the catalog ordinals.
        if (unique) {
            for (auto i = used - 1; i && rows[i - 1].key < rows[i].key; --i)
                std::swap(rows[i - 1], rows[i]);
        }
    }

    void take(uint16_t &index, char (&date)[9]) {
        auto &month = rows[index];
        const auto d = 32 - __builtin_clz(month.mask);
        snprintf(date, sizeof(date), "%08lu", (unsigned long)(month.base() + d));
        month.mask &= ~(1u << (d - 1));
        if (!month.mask) ++index;
    }

    void insert(const char *day, bool unique, uint32_t days = 0) {
        const TherapyDate date(day);
        if (date.valid() && date.month <= UINT16_MAX)
            append({uint16_t(date.month), days ? days : 1u << (date.day - 1)}, unique);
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

    void replace(WarningDates &pass, const Request &request, const char *group_day = nullptr) {
        const auto scope = request.scope();
        if (count && (scope == SyncScope::Range || scope == SyncScope::Recording || request.history.first)) {
            const char *one = scope == SyncScope::Recording ?
                (group_day ? group_day : request.entry.therapy_day) : nullptr;
            const auto from = request.history.first ? request.history.first : strtoul(one ? one : request.from_day, nullptr, 10);
            const auto to = request.history.first ? UINT32_MAX : strtoul(one ? one : request.to_day, nullptr, 10);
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

struct ImportState : ProfileRuntime {
    CloudStatus status{{true, State::Disabled}, {}};
    ImportRetry retry{};
    WarningDates failed, oximetry;
};

// A server deadline also applies to the next test on a disabled profile.
template<class State>
struct ImportOwner : ProfileOwner<State> {
    ServerDelay server;
    void retry_after(uint32_t revision, uint32_t delay_ms) {
        if (delay_ms) server = {revision, millis(), delay_ms};
    }
};

struct ImportFailure {
    const char *error;
    const TransferProgress *progress = nullptr;
    const char *day = "";
    const char *import_id = "";
    const char *request = "";
    RemoteAccess operation = RemoteAccess::None;
    FailureKind cause = FailureKind::Unclassified;
    uint32_t recheck_ms = 0;
};

FailureKind import_failure(const char *error, RemoteAccess operation);
bool reset_import_retry(ImportState &state, uint32_t revision);
void fail_import(Engine id, ImportState &state, const ImportFailure &failure);
void log_import_retry(Engine id, RequestKind kind, const ImportRetry &retry);

SourceWindow cloud_recordings();
uint32_t cloud_resource_wait(const char *error);
void set_import_retry(ImportState &state, uint32_t delay_ms = 0);
uint32_t prepare_import_retry(ImportState &state, Request &request);
bool stop_recording_walk(RunContext &run, uint32_t policy);

}  // namespace ExportSync::Worker

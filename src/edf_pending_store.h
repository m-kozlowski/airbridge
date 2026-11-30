#pragma once

#include "edf_pending.h"
#include "storage_bank_file.h"
#include "storage_month.h"
#include "storage_cleanup.h"

namespace EdfPending {
namespace Store {
using Table = StorageMonths::Table<WIRE_SIZE, 40>;
using State = StorageMonths::State;
constexpr const char *Root = "/airbridge/strjobs";
constexpr const char *Import = "/airbridge/strjobs/import";
inline bool import(fs::FS &fs);

inline bool prefix(const char *key, char (&out)[160]) {
    return key && strlen(key) >= 15 && valid_name(key, 16, true) && Table::path(Root, key, out);
}
inline State read(fs::FS &fs, const char *key, Record &record) {
    char month[160];
    if (!prefix(key, month)) return State::Invalid;
    StorageMonths::Owned<Table> work;
    if (!work.value) return State::Failed;
    Table::Row row;
    const auto state = Table::get(fs, month, key, *work.value, row);
    if (state != State::Ready) return state;
    if (!row.present) return State::Missing;
    return decode(row.data, row.size, record) && !strcmp(key, record.prefix) ? State::Ready : State::Invalid;
}
inline bool write(fs::FS &fs, const Record &record) {
    if (!import(fs)) return false;
    char month[160]; uint8_t bytes[WIRE_SIZE]; Record checked;
    encode(record, bytes);
    if (!decode(bytes, sizeof(bytes), checked) || !prefix(record.prefix, month)) return false;
    StorageMonths::Owned<Table> work;
    return work.value && Table::put(fs, month, record.prefix, bytes, sizeof(bytes), true, *work.value);
}
inline bool erase(fs::FS &fs, const char *key, bool &removed) {
    removed = false;
    if (!import(fs)) return false;
    char month[160];
    if (!prefix(key, month)) return false;
    StorageMonths::Owned<Table> work;
    if (!work.value) return false;
    Table::Row row;
    const auto state = Table::get(fs, month, key, *work.value, row);
    if (state == State::Missing || (state == State::Ready && !row.present)) return true;
    if (state != State::Ready) return false;
    removed = Table::put(fs, month, key, nullptr, 0, false, *work.value);
    return removed;
}
inline bool reject(fs::FS &fs, const char *key) {
    char month[160], rejected[24];
    if (!prefix(key, month)) return false;
    snprintf(rejected, sizeof(rejected), "%s.bad", key);
    StorageMonths::Owned<Table> work;
    if (!work.value) return false;
    Table::Row prior;
    if (Table::get(fs, month, rejected, *work.value, prior) != State::Missing ||
        Table::get(fs, month, key, *work.value, work.value->added) != State::Ready ||
        !work.value->added.present) return false;
    return Table::rewrite(fs, month, *work.value, [](const Table::Row &row, void *context) {
        const auto &original = *static_cast<Table::Row *>(context);
        return strncmp(row.key, original.key, 15) || (row.key[15] && strcmp(row.key + 15, ".bad"));
    }, &work.value->added, nullptr, [](uint32_t i, Table::Row &row, void *context) {
        const auto &original = *static_cast<Table::Row *>(context);
        if (!i) { row = original; strcat(row.key, ".bad"); }
        else { row = {}; strcpy(row.key, original.key); }
        return true;
    }, 2);
}
inline bool imported(fs::FS &fs, Table::Work &work) {
    Table::Row row;
    return Table::get(fs, Import, "complete", work, row) == State::Ready &&
        row.present && row.size == 1 && row.data[0] == 1;
}

// Resolve the old protocol read-only: valid final, then backup, then partial.
// Source proofs remain separate from mutable work until batched retirement.
inline bool import(fs::FS &fs) {
    StorageMonths::Owned<Table> owned;
    if (!owned.value) return false;
    auto &work = *owned.value;
    Table::Row marker;
    const auto status = Table::get(fs, Import, "complete", work, marker);
    if (status == State::Ready) return marker.present && marker.size == 1 && marker.data[0] == 1;
    if (status != State::Missing) return false;
    errno = 0;
    auto dir = fs.open("/airbridge/pending", "r");
    if (!dir && errno != ENOENT) return false;
    if (dir && !dir.isDirectory()) return false;
    while (dir) {
        errno = 0;
        auto file = dir.openNextFile();
        if (!file) { if (errno) return false; break; }
        char name[40];
        if (strlen(file.name()) + 1 >= sizeof(name)) continue;
        strcpy(name, file.name());
        const size_t length = strlen(name);
        if (length < 19) continue;
        const bool rejected = !strcmp(name + 15, ".str.rejected");
        if (!rejected && strcmp(name + 15, ".str") && strcmp(name + 15, ".str.part") &&
            strcmp(name + 15, ".str.bak")) continue;
        char key[24]; memcpy(key, name, 15); key[15] = 0;
        char month[160];
        if (!prefix(key, month) || file.isDirectory() || file.size() > WIRE_SIZE) return false;
        uint8_t bytes[WIRE_SIZE]{};
        const auto size = file.size();
        if (file.read(bytes, size) != size) return false;
        file.close();
        // Preserve each original independently, including an interrupted
        // replacement that is not the winning version of the pending record.
        char proof[40]; proof[0] = '!'; memcpy(proof + 1, name, length + 1);
        if (!Table::put(fs, month, proof, bytes, size, true, work)) return false;
        size_t selected_size = size;
        bool accepted = false, selected = false;
        if (!rejected) {
            uint8_t candidate[WIRE_SIZE];
            for (const char *suffix : {".str", ".str.bak", ".str.part"}) {
                char path[80]; snprintf(path, sizeof(path), "/airbridge/pending/%s%s", key, suffix);
                errno = 0;
                auto input = fs.open(path, "r");
                if (!input) { if (errno != ENOENT) return false; continue; }
                if (input.isDirectory() || input.size() > WIRE_SIZE) return false;
                const size_t length = input.size();
                if (input.read(candidate, length) != length) return false;
                Record record;
                const bool valid = decode(candidate, length, record) && !strcmp(record.prefix, key);
                if (!selected || valid) { memcpy(bytes, candidate, length); selected_size = length; selected = true; }
                if (valid) { accepted = true; break; }
            }
        }
        if (rejected || !accepted) strcat(key, ".bad");
        Table::Row existing;
        const auto found = Table::get(fs, month, key, work, existing);
        if (found == State::Ready) {
            if (!existing.present || existing.size != selected_size || memcmp(existing.data, bytes, selected_size)) return false;
        } else if (found != State::Missing || !Table::put(fs, month, key, bytes, selected_size, true, work)) return false;
    }
    const uint8_t complete = 1;
    return Table::put(fs, Import, "complete", &complete, 1, true, work);
}
// Each call advances one batch phase. The recorder invokes it only in standby
// while holding an opportunistic lease; remount/external edits discard the plan.
struct Cleanup {
    SdStorage::CleanupBatch batch;
};
inline SdStorage::CleanupResult cleanup(fs::FS &fs, Cleanup &state) {
    auto &plan = state.batch.plan;
    if (plan.phase == 3) { state.batch = {}; return SdStorage::CleanupResult::More; }
    auto advance = [&] {
        const auto result = SdStorage::cleanup_step("/airbridge/pending", state.batch);
        return result == SdStorage::CleanupResult::Done ? SdStorage::CleanupResult::More : result;
    };
    if (plan.phase) return advance();
    StorageMonths::Owned<Table> owned;
    if (!owned.value || !imported(fs, *owned.value)) return SdStorage::CleanupResult::Failed;
    errno = 0;
    auto directory = fs.open("/airbridge/pending", "r");
    if (!directory) return errno == ENOENT ? SdStorage::CleanupResult::Done : SdStorage::CleanupResult::Failed;
    if (!directory.isDirectory()) return SdStorage::CleanupResult::Failed;
    bool empty = true;
    while (plan.count < FF_DELETE_BATCH_MAX) {
        errno = 0;
        auto source = directory.openNextFile();
        if (!source) { if (errno) return SdStorage::CleanupResult::Failed; break; }
        empty = false;
        char name[40];
        if (source.isDirectory() || strlen(source.name()) >= sizeof(name)) continue;
        strcpy(name, source.name()); source.close();
        char month[160], key[40];
        char id[16]; if (strlen(name) < 15) continue;
        memcpy(id, name, 15); id[15] = 0;
        if (!prefix(id, month)) continue;
        snprintf(key, sizeof(key), "!%s", name);
        Table::Row proof;
        const auto found = Table::get(fs, month, key, *owned.value, proof);
        if (found == State::Missing) continue;
        if (found != State::Ready || !proof.present) return SdStorage::CleanupResult::Failed;
        auto &reader = owned.value->reader.reader;
        StorageBanks::FileIo::Session access{reader};
        char path[80]; snprintf(path, sizeof(path), "/airbridge/pending/%s", name);
        if (!reader.open(access, path) || reader.size() != proof.size ||
            reader.read(owned.value->bytes, proof.size) != proof.size ||
            memcmp(owned.value->bytes, proof.data, proof.size) ||
            !SdStorage::cleanup_select(state.batch, *reader.file)) return SdStorage::CleanupResult::Failed;
        reader.close();
        if (!access.valid()) return SdStorage::CleanupResult::Failed;
    }
    directory.close();
    if (empty) return SdStorage::remove_file("/airbridge/pending")
        ? SdStorage::CleanupResult::Done : SdStorage::CleanupResult::Failed;
    if (!plan.count) return SdStorage::CleanupResult::Failed;
    return advance();
}
inline bool inventory(fs::FS &fs, const char *after, Record *selected, uint32_t &count) {
    StorageMonths::Owned<Table> work;
    if (!work.value || !imported(fs, *work.value)) return false;
    struct Inventory { const char *after; Record *selected; uint32_t count = 0; } state{after, selected};
    const bool valid = Table::each(fs, Root, *work.value, [](const Table::Row &row, void *context) {
        auto &s = *static_cast<Inventory *>(context);
        if (!row.present || strlen(row.key) != 15) return true;
        Record record;
        if (!decode(row.data, row.size, record) || strcmp(row.key, record.prefix)) return false;
        ++s.count;
        if (s.selected && strcmp(record.prefix, s.after) > 0 &&
            (!s.selected->prefix[0] || strcmp(record.prefix, s.selected->prefix) < 0)) *s.selected = record;
        return true;
    }, &state);
    if (valid) count = state.count;
    return valid;
}
} // namespace Store
} // namespace EdfPending

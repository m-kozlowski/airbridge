#pragma once

#include "storage_month.h"
#include "storage_cleanup.h"
#include <memory>

// ExportSync owns these records. Existing marker/journal codecs remain with
// SMB and SleepHQ; this adapter only groups their opaque records by month.
namespace ExportRecords {
using State = StorageMonths::State;
using Table = StorageMonths::Table<80, 64, StorageBanks::SessionIo>;
struct Address {
    char account[80]{}, month[160]{}, key[64]{};
};
inline bool address(const char *legacy, Address &out) {
    constexpr const char *root = "/airbridge/";
    if (strncmp(legacy, root, strlen(root))) return false;
    const char *name = legacy + strlen(root);
    if (strncmp(name, "smb_", 4) && strncmp(name, "shq_", 4)) return false;
    if (strspn(name + 4, "0123456789abcdefABCDEF") != 8 || name[12] != '/') return false;
    const char *key = name + 13;
    if (!*key) return false;
    snprintf(out.account, sizeof(out.account), "/airbridge/exports/%.3s/%.2s/%.8s", name, name + 4, name + 4);
    if (!strncmp(key, "ox/", 3)) {
        const char *source = key + 3, *slash = strchr(source, '/');
        if (!slash || slash - source > 32 || slash == source ||
            strspn(source, "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_-") != size_t(slash - source)) return false;
        const char *day = slash + 1;
        if (strspn(day, "0123456789") != 8 || (day[8] != '/' && strcmp(day + 8, ".done"))) return false;
        const char *file = day[8] == '/' ? day + 9 : day;
        if (!*file || strchr(file, '/') || strlen(file) >= sizeof(out.key)) return false;
        // A monthly table contains every day. Live CSV basenames can repeat
        // between days, so the day remains part of a file receipt's key.
        if (day[8] == '/') {
            if (snprintf(out.key, sizeof(out.key), "%.8s/%s", day, file) >= int(sizeof(out.key))) return false;
        } else strcpy(out.key, file);
        char root[128];
        if (snprintf(root, sizeof(root), "%s/ox/%.*s", out.account, int(slash - source), source) >= int(sizeof(root))) return false;
        return Table::path(root, day, out.month);
    }
    if (strchr(key, '/') || strlen(key) >= sizeof(out.key)) return false;
    strcpy(out.key, key);
    const char *date = !strncmp(key, "day_", 4) ? key + 4 : key;
    if (strspn(date, "0123456789") >= 8)
        return Table::path(out.account, date, out.month);
    return snprintf(out.month, sizeof(out.month), "%s/root", out.account) < int(sizeof(out.month));
}
inline bool checkpoint_path(const char *legacy, char (&out)[160]) {
    Address where;
    return address(legacy, where) && snprintf(out, sizeof(out), "%s/ox.progress", where.account) < int(sizeof(out));
}
inline bool raw_write(const SdStorage::Session &session, const Address &where,
                      const char *key, const uint8_t *bytes, size_t size, bool present, Table::Work &work) {
    return Table::put_on(session, where.month, key, bytes, size, present, work);
}
inline State raw_read(const SdStorage::Session &session, const Address &where,
                      const char *key, Table::Work &work, Table::Row &row) {
    return Table::get_on(session, where.month, key, work, row);
}

// Import precedes every mutable use. Partial/bak sources are kept separately
// from current records, so later confirmations cannot erase cleanup evidence.
inline bool prepare(const SdStorage::Session &session, const char *legacy, Table::Work &work) {
    Address where;
    if (!address(legacy, where)) return false;
    char manifest[160]; snprintf(manifest, sizeof(manifest), "%s/import", where.account);
    Table::Row marker;
    auto state = Table::get_on(session, manifest, "complete", work, marker);
    if (state == State::Ready) return marker.present && marker.size == 1 && marker.data[0] == 1;
    if (state != State::Missing) return false;
    char directory[48];
    const char *slash = strchr(legacy + strlen("/airbridge/"), '/');
    if (!slash || size_t(slash - legacy) >= sizeof(directory)) return false;
    memcpy(directory, legacy, slash - legacy); directory[slash - legacy] = 0;
    SdStorage::Reader listing;
    if (!listing.open(session, directory, true)) {
        if (!listing.directory_missing()) return false;
    } else {
        SdStorage::Reader::Entry entry;
        for (;;) {
            bool end;
            if (!listing.next(entry, end)) return false;
            if (end) break;
            if (entry.directory || !strcmp(entry.name, "ox.progress") ||
                !strcmp(entry.name, "ox.progress.part")) continue; // Development-only derived checkpoints.
            const size_t length = strlen(entry.name);
            const bool partial = length > 5 && !strcmp(entry.name + length - 5, ".part");
            const bool backup = length > 4 && !strcmp(entry.name + length - 4, ".bak");
            char source[128];
            if (snprintf(source, sizeof(source), "%s/%s", directory, entry.name) >= int(sizeof(source))) return false;
            if (!address(source, where) || entry.size > sizeof(marker.data) || length + 1 >= sizeof(marker.key)) return false;
            uint8_t bytes[80];
            SdStorage::Reader input;
            if (!input.open(session, source) || input.size() != entry.size ||
                input.read(bytes, entry.size) != entry.size) return false;
            input.close();
            char proof[64]; snprintf(proof, sizeof(proof), "!%s", entry.name);
            if (!raw_write(session, where, proof, bytes, entry.size, true, work)) return false;
            if (partial) continue;
            if (backup) {
                source[strlen(source) - 4] = 0;
                bool present;
                if (!session.run([&](fs::FS &fs) { return SdStorage::path_present(fs, source, present); })) return false;
                if (present) continue;
                if (!address(source, where)) return false;
            }
            Table::Row existing;
            state = raw_read(session, where, where.key, work, existing);
            if (state == State::Ready) {
                if (!existing.present || existing.size != entry.size || memcmp(existing.data, bytes, entry.size)) return false;
            } else if (state != State::Missing || !raw_write(session, where, where.key, bytes, entry.size, true, work)) return false;
        }
        listing.close();
    }
    const uint8_t complete = 1;
    return Table::put_on(session, manifest, "complete", &complete, 1, true, work);
}
// One verified retirement batch per owner turn. The source directory is
// traversed once by FatFs for all selected identities, never once per file.
inline SdStorage::CleanupResult retire(const SdStorage::Session &session, const char *legacy,
                                      SdStorage::CleanupBatch &batch) {
    char directory[48];
    const char *slash = strchr(legacy + strlen("/airbridge/"), '/');
    if (!slash || size_t(slash - legacy) >= sizeof(directory)) return SdStorage::CleanupResult::Failed;
    memcpy(directory, legacy, slash - legacy); directory[slash - legacy] = 0;
    if (batch.plan.count && (batch.files != SdStorage::files_revision() ||
                            batch.mount != SdStorage::mount_revision())) batch = {};
    if (!batch.plan.count) {
        StorageMonths::Owned<Table> owned;
        if (!owned.value || !prepare(session, legacy, *owned.value)) return SdStorage::CleanupResult::Failed;
        SdStorage::Reader listing;
        if (!listing.open(session, directory, true))
            return listing.directory_missing() ? SdStorage::CleanupResult::Done : SdStorage::CleanupResult::Failed;
        bool empty = true;
        while (batch.plan.count < FF_DELETE_BATCH_MAX) {
            SdStorage::Reader::Entry entry; bool end;
            if (!listing.next(entry, end)) { batch = {}; return SdStorage::CleanupResult::Failed; }
            if (end) break;
            empty = false;
            if (entry.directory) continue;
            char path[128];
            if (snprintf(path, sizeof(path), "%s/%s", directory, entry.name) >= int(sizeof(path))) {
                batch = {}; return SdStorage::CleanupResult::Failed;
            }
            Address where;
            if (!address(path, where) || strlen(entry.name) + 1 >= sizeof(where.key)) {
                batch = {}; return SdStorage::CleanupResult::Failed;
            }
            char key[64]; snprintf(key, sizeof(key), "!%s", entry.name);
            Table::Row proof;
            const auto found = raw_read(session, where, key, *owned.value, proof);
            if (found == State::Missing) continue;
            if (found != State::Ready || !proof.present) { batch = {}; return SdStorage::CleanupResult::Failed; }
            if (!session.run([&](fs::FS &) {
                StorageBanks::FileIo::Reader source;
                StorageBanks::FileIo::Session access{source};
                return source.open(access, path) && source.size() == proof.size &&
                    source.read(owned.value->bytes, proof.size) == proof.size &&
                    !memcmp(owned.value->bytes, proof.data, proof.size) &&
                    SdStorage::cleanup_select(batch, *source.file);
            })) { batch = {}; return SdStorage::CleanupResult::Failed; }
        }
        listing.close();
        if (empty) return session.mutate(directory, [&](fs::FS &) { return SdStorage::remove_file(directory); })
            ? SdStorage::CleanupResult::Done : SdStorage::CleanupResult::Failed;
        if (!batch.plan.count) return SdStorage::CleanupResult::Failed;
    }
    // Verification handles and the month workspace are released before the
    // scan. Keep the FatFs cursor across background leases, just like GC.
    do {
        SdStorage::CleanupResult result = SdStorage::CleanupResult::Failed;
        if (!session.mutate(directory, [&](fs::FS &) {
                result = SdStorage::cleanup_step(directory, batch);
                return result != SdStorage::CleanupResult::Failed;
            })) {
            if (batch.plan.phase == 4) batch = {};
            return SdStorage::CleanupResult::Failed;
        }
        if (result == SdStorage::CleanupResult::Done) { batch = {}; return SdStorage::CleanupResult::More; }
    } while (!session.yield_requested());
    return SdStorage::CleanupResult::More;
}
inline State read(const SdStorage::Session &session, const char *legacy,
                  uint8_t *bytes, size_t capacity, size_t &size) {
    StorageMonths::Owned<Table> owned;
    Address where;
    if (!owned.value || !address(legacy, where) || !prepare(session, legacy, *owned.value)) return State::Failed;
    Table::Row row;
    const auto result = raw_read(session, where, where.key, *owned.value, row);
    if (result != State::Ready) return result;
    if (!row.present) return State::Missing;
    size = row.size;
    if (row.size > capacity) return State::Invalid;
    memcpy(bytes, row.data, row.size);
    return State::Ready;
}
inline bool write(const SdStorage::Session &session, const char *legacy,
                  const uint8_t *bytes, size_t size, bool present = true) {
    StorageMonths::Owned<Table> owned;
    Address where;
    return owned.value && address(legacy, where) && prepare(session, legacy, *owned.value) &&
        raw_write(session, where, where.key, bytes, size, present, *owned.value);
}
inline bool erase(const SdStorage::Session &session, const char *legacy) {
    return write(session, legacy, nullptr, 0, false);
}
}

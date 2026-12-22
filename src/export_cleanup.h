#pragma once

#include "export_records.h"
#include "storage_bank_file.h"
#include "storage_cleanup.h"

namespace ExportRecords {
// One verified retirement batch per owner turn. The source directory is
// traversed once by FatFs for all selected identities, never once per file.
struct Retirement {
    SdStorage::CleanupBatch batch;
    char directory[128]{};
    char after[4][33]{};
    bool retained = false;
};
inline SdStorage::CleanupResult retire(const SdStorage::Session &session, const char *legacy,
                                      Retirement &cursor) {
    auto &batch = cursor.batch;
    auto &directory = cursor.directory;
    if (!*directory) {
        const auto *key = ExportSync::account_key(legacy + strlen("/airbridge/"));
        if (!key || key->legacy == ExportSync::LegacyReceipts::None) return SdStorage::CleanupResult::Done;
        const char *slash = strchr(legacy + strlen("/airbridge/"), '/');
        if (!slash || size_t(slash - legacy) >= sizeof(directory)) return SdStorage::CleanupResult::Failed;
        memcpy(directory, legacy, slash - legacy); directory[slash - legacy] = 0;
    }
    if (batch.plan.count && (batch.files != SdStorage::files_revision() ||
                            batch.mount != SdStorage::mount_revision())) { cursor = {}; return SdStorage::CleanupResult::More; }
    if (!batch.plan.count) {
        StorageMonths::Owned<Table> owned;
        if (!owned.value || !prepare(session, legacy, *owned.value)) return SdStorage::CleanupResult::Failed;
        SdStorage::Reader listing;
        if (!listing.open(session, directory, true))
            return listing.directory_missing() ? SdStorage::CleanupResult::Done : SdStorage::CleanupResult::Failed;
        const char *ox_root = strstr(directory, "/ox");
        unsigned level = 0;
        if (ox_root) { level = 1; for (const char *p = ox_root + 3; *p; ++p) if (*p == '/') ++level; }
        if (level > 3) return SdStorage::CleanupResult::Failed;
        char child[33]{};
        bool empty = true;
        while (batch.plan.count < FF_DELETE_BATCH_MAX) {
            SdStorage::Reader::Entry entry; bool end;
            if (!listing.next(entry, end)) { batch = {}; return SdStorage::CleanupResult::Failed; }
            if (end) break;
            empty = false;
            if (entry.directory) {
                // Old oximetry receipts were development-only derived state.
                // Retire them below their known ox/source/day hierarchy; never
                // descend into arbitrary user directories.
                const char *ox = strstr(directory, "/ox");
                bool known = !strcmp(entry.name, "ox") && !ox;
                if (ox && (!ox[3] || ox[3] == '/')) {
                    const char *tail = ox + 3;
                    if (!*tail) known = strlen(entry.name) <= 32 && *entry.name &&
                        strspn(entry.name, "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_-") == strlen(entry.name);
                    else if (!strchr(tail + 1, '/'))
                        known = strlen(entry.name) == 8 && strspn(entry.name, "0123456789") == 8;
                }
                if (!known || level == 3) continue;
                if (strcmp(entry.name, cursor.after[level]) > 0 &&
                    (!child[0] || strcmp(entry.name, child) < 0)) strcpy(child, entry.name);
                continue;
            }
            char path[128];
            if (snprintf(path, sizeof(path), "%s/%s", directory, entry.name) >= int(sizeof(path))) {
                batch = {}; return SdStorage::CleanupResult::Failed;
            }
            const char *extension = strrchr(entry.name, '.');
            const bool derived = (!strcmp(entry.name, "ox.progress") || !strcmp(entry.name, "ox.progress.part")) ||
                (strstr(directory, "/ox/") && extension &&
                 (!strcmp(extension, ".done") || !strcmp(extension, ".import") ||
                  !strcmp(extension, ".part") || !strcmp(extension, ".bak")));
            Table::Row proof;
            bool superseded = false;
            if (!derived) {
                Address where;
                if (!address(path, where) || strlen(entry.name) + 1 >= sizeof(where.key)) {
                    continue;
                }
                char key[64]; snprintf(key, sizeof(key), "!%s", entry.name);
                const auto found = raw_read(session, where, key, *owned.value, proof);
                if (found != State::Missing && found != State::Ready) {
                    batch = {}; return SdStorage::CleanupResult::Failed;
                }
                if (found == State::Missing || !proof.present) {
                    // A completed import makes the bank authoritative. Repair
                    // retirement after an older importer skipped a valid main
                    // record, without overwriting a newer acknowledgement.
                    if (level || !legacy_name(entry.name, where.destination->legacy) ||
                        !extension || (!strcmp(extension, ".part") || !strcmp(extension, ".bak")) ||
                        entry.size > sizeof(proof.data)) continue;
                    const auto current = raw_read(session, where, where.key, *owned.value, proof);
                    if (current == State::Missing) continue;
                    if (current != State::Ready) { batch = {}; return SdStorage::CleanupResult::Failed; }
                    if (!proof.present) continue;
                    superseded = true;
                }
            }
            if (!session.run([&](fs::FS &) {
                StorageBanks::FileIo::Reader source;
                StorageBanks::FileIo::Session access{source};
                if (!source.open(access, path)) return false;
                bool matches = derived || superseded || source.size() == proof.size;
                if (matches && !derived && !superseded) {
                    if (source.read(owned.value->bytes, proof.size) != proof.size) return false;
                    matches = !memcmp(owned.value->bytes, proof.data, proof.size);
                }
                return !matches || SdStorage::cleanup_select(batch, *source.file);
            })) { batch = {}; return SdStorage::CleanupResult::Failed; }
        }
        listing.close();
        if (!batch.plan.count && child[0]) {
            const auto used = strlen(directory);
            if (used + 1 + strlen(child) >= sizeof(directory)) return SdStorage::CleanupResult::Failed;
            strcpy(cursor.after[level], child); cursor.after[level + 1][0] = 0;
            directory[used] = '/'; strcpy(directory + used + 1, child);
            return SdStorage::CleanupResult::More;
        }
        if (!batch.plan.count) {
            if (empty) {
                if (!session.mutate(directory, [&](fs::FS &) { return SdStorage::remove_file(directory); }))
                    return SdStorage::CleanupResult::Failed;
            } else cursor.retained = true;
            if (!level) {
                if (cursor.retained) Log::logf(CAT_EXPORT, LOG_INFO,
                    "Receipt cleanup retained files without import proofs: %s\n", directory);
                cursor = {};
                return SdStorage::CleanupResult::Done;
            }
            *strrchr(directory, '/') = 0;
            return SdStorage::CleanupResult::More;
        }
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
}

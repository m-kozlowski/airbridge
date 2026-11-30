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
};
inline SdStorage::CleanupResult retire(const SdStorage::Session &session, const char *legacy,
                                      Retirement &cursor) {
    auto &batch = cursor.batch;
    auto &directory = cursor.directory;
    if (!*directory) {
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
                if (!known) continue;
                // Finish selected siblings first. The path stays with the
                // batch across yields, so no alias scan is replayed per file.
                if (batch.plan.count) break;
                const auto used = strlen(directory);
                if (used + 1 + strlen(entry.name) >= sizeof(directory)) return SdStorage::CleanupResult::Failed;
                directory[used] = '/'; strcpy(directory + used + 1, entry.name);
                listing.close();
                return SdStorage::CleanupResult::More;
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
            if (!derived) {
                Address where;
                if (!address(path, where) || strlen(entry.name) + 1 >= sizeof(where.key)) {
                    batch = {}; return SdStorage::CleanupResult::Failed;
                }
                char key[64]; snprintf(key, sizeof(key), "!%s", entry.name);
                const auto found = raw_read(session, where, key, *owned.value, proof);
                if (found == State::Missing) continue;
                if (found != State::Ready || !proof.present) { batch = {}; return SdStorage::CleanupResult::Failed; }
            }
            if (!session.run([&](fs::FS &) {
                StorageBanks::FileIo::Reader source;
                StorageBanks::FileIo::Session access{source};
                return source.open(access, path) && (derived || (source.size() == proof.size &&
                    source.read(owned.value->bytes, proof.size) == proof.size &&
                    !memcmp(owned.value->bytes, proof.data, proof.size))) &&
                    SdStorage::cleanup_select(batch, *source.file);
            })) { batch = {}; return SdStorage::CleanupResult::Failed; }
        }
        listing.close();
        if (empty) {
            if (!session.mutate(directory, [&](fs::FS &) { return SdStorage::remove_file(directory); }))
                return SdStorage::CleanupResult::Failed;
            char *parent = strrchr(directory, '/');
            if (parent && !strncmp(parent, "/smb_", 5)) { cursor = {}; return SdStorage::CleanupResult::Done; }
            if (parent && !strncmp(parent, "/shq_", 5)) { cursor = {}; return SdStorage::CleanupResult::Done; }
            if (!parent) return SdStorage::CleanupResult::Failed;
            *parent = 0;
            return SdStorage::CleanupResult::More;
        }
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
}

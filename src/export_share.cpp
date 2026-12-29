#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "export_share.h"

#include <algorithm>
#include <esp_heap_caps.h>

#include "crc.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "oxi_export.h"
#include "wifi_setup.h"

namespace ExportSync::Worker {

SourceWindow share_recordings() {
    return {SdStorage::files_revision(SdStorage::FileScope::OximetryExport)};
}

using aircannect::StorageRemoteClient;
using aircannect::StorageRemoteResult;
using aircannect::StorageRemoteStat;

constexpr size_t UPLOAD_BUFFER_PSRAM = 16 * 1024;
constexpr size_t UPLOAD_BUFFER_FALLBACK = 4 * 1024;

// Waiting keeps the client's outstanding command and its buffer, but
// never the SD grant. The dispatcher owns the wait between client steps.
template<class Issue>
static StorageRemoteResult share_request(RunContext &run, StorageRemoteClient &client, Issue issue) {
    using Result = StorageRemoteResult;
    if (run.reply_ready) return Result::Ready;
    if (!run.off_card && !export_storage_access(&run, false)) return Result::Error;
    const auto result = issue();
    if (result == Result::Error && run.attempted == RemoteAccess::None)
        run.attempted = client.modifying() ? RemoteAccess::Write : RemoteAccess::Directory;
    if (run.network_only) run.off_card = result == Result::Waiting;
    if (result != Result::Waiting && !export_storage_access(&run, true))
        return run.awaiting_sd && result == Result::Ready ? Result::Waiting : Result::Error;
    return result;
}

struct ShareSource {
    const char *path;
    bool root;
    SdStorage::FileScope scope = SdStorage::FileScope::Export;
    uint64_t size = 0, offset = 0;
    uint32_t files = SdStorage::files_revision(scope), catalog = EdfCatalog::revision();
    SdStorage::Session token = storage;

    bool checkpoint(RunContext &run, SdStorage::Reader *input, bool &changed,
                    char *error, size_t error_size) {
        changed = false;
        if (run_aborted(&run)) {
            copy_text(error, error_size, "preempted");
            return false;
        }
        changed = files != SdStorage::files_revision(scope) ||
            (root && catalog != EdfCatalog::revision());
        token = storage;
        if (!changed && input && !*input) {
            if (!input->open(storage, path)) {
                if (input->missing()) copy_text(error, error_size, "source_changed");
                else run.storage_error(error, error_size, "local_open", path);
                return false;
            }
            changed = input->size() != size;
            if (changed) input->close();
            else if (offset && !input->seek(offset)) {
                run.storage_error(error, error_size, "source_seek_failed");
                return false;
            }
        }
        return true;
    }
};

struct ShareConnection {
    enum class Phase { Start, Resolve, Connect, Ready, Disconnect };
    Phase phase = Phase::Start;
    uint32_t started = 0;

    std::variant<aircannect::StorageSmbClient, aircannect::StorageNfsClient> protocol;

    StorageRemoteClient &client() {
        return std::visit([](auto &value) -> StorageRemoteClient & { return value; }, protocol);
    }

    Step connect(const ShareConfig &config, RunContext &run, char *error, size_t capacity) {
        using Result = StorageRemoteResult;
        if (phase == Phase::Start) {
            if (const auto *s = std::get_if<ShareConfig::Smb>(&config.settings)) {
                if (!protocol.emplace<aircannect::StorageSmbClient>().configure(
                        s->endpoint, s->user, s->password, error, capacity)) return Step::Failed;
            } else if (!protocol.emplace<aircannect::StorageNfsClient>().configure(
                           std::get<aircannect::NfsExportConfig>(config.settings), error, capacity)) {
                return Step::Failed;
            }
            advance_export(run, 0, "resolve");
            phase = Phase::Resolve;
        }
        const bool resolve = phase == Phase::Resolve;
        run.attempted = resolve ? RemoteAccess::None : RemoteAccess::Account;
        const auto result = share_request(run, client(), [&] {
            return resolve ? client().resolve_host(error, capacity) :
                client().step_connect(error, capacity, &run.operation);
        });
        if (result == Result::Error) return Step::Failed;
        if (result == Result::Waiting) return Step::Next;
        run.operation.note_progress(millis());
        run.attempted = RemoteAccess::None;
        if (!resolve) run.confirm(RemoteAccess::Account);
        phase = resolve ? Phase::Connect : Phase::Ready;
        if (resolve) advance_export(run, 0, "connect");
        return Step::Next;
    }

    Step disconnect(RunContext &run) {
        if (phase != Phase::Disconnect) {
            phase = Phase::Disconnect;
            started = millis();
        }
        const auto result = share_request(run, client(), [&] { return client().step_disconnect(&run.operation); });
        if (result != StorageRemoteResult::Waiting) return Step::Done;
        if (run.awaiting_sd || uint32_t(millis() - started) < 2000) return Step::Next;
        client().abort_connection();
        export_storage_access(&run, true);
        return Step::Done;
    }
};

static void note_seen(const ShareProfile &profile) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state->status.files_seen++;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static void note_skipped(const ShareProfile &profile) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state->status.files_skipped++;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static void note_uploaded(const ShareProfile &profile, uint64_t bytes) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state->status.files_uploaded++;
    profile.state->status.bytes_uploaded += bytes;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static uint32_t endpoint_hash(const ShareConfig &config) {
    uint32_t crc = crc32_ieee_initial();
    const auto add = [&](const char *text) {
        crc = crc32_ieee_update(crc, reinterpret_cast<const uint8_t *>(text), strlen(text));
    };
    if (const auto *s = std::get_if<ShareConfig::Smb>(&config.settings)) {
        // Preserve the deployed SMB receipt key, including its single separator.
        add(s->endpoint);
        add("\n");
        add(s->user);
    } else {
        const auto &n = std::get<aircannect::NfsExportConfig>(config.settings);
        // Mounting /volume/path and using path inside /volume need not refer to the same files.
        char ids[32];
        snprintf(ids, sizeof(ids), "%lu:%lu", (unsigned long)n.uid, (unsigned long)n.gid);
        for (const auto *part : {n.host, n.export_path, n.directory}) {
            add(part);
            add("\n");
        }
        add(ids);
    }
    return crc32_ieee_finish(crc);
}

static ReceiptAccount share_account(const ShareConfig &config) {
    return {config.destination, endpoint_hash(config)};
}

static bool state_marker_path(ReceiptAccount account,
                              const char *name,
                              char *directory, size_t directory_size,
                              char *path, size_t path_size) {
    if (!account_directory(account.destination, account.hash, directory, directory_size)) return false;
    const int path_len = snprintf(path, path_size, "%s/%s.done",
                                  directory, name);
    return path_len > 0 && static_cast<size_t>(path_len) < path_size;
}

static bool write_share_marker(const char *, const char *path,
                             const uint8_t *marker, size_t marker_size) {
    return ExportRecords::write(storage, path, marker, marker_size);
}

// Keep the successful walk in the account's banked root table. A
// verification never substitutes for the individual upload receipts.
static bool verification_stamp(MaintenanceStamp &stamp, const ShareConfig &config, uint32_t revision, uint32_t completed = 0) {
    const auto mount = SdStorage::mount_revision();
    if (!completed && stamp.current(revision, mount)) return true;
    char directory[48], path[80];
    if (!state_marker_path(share_account(config), "verify", directory, sizeof(directory), path, sizeof(path))) return false;
    uint8_t marker[8] = {'A','B','S','V'};
    if (completed) {
        if (!WiFiSetup::plausible_epoch(completed) || completed == UINT32_MAX) return false;
        SdStorage::put_le32(marker + 4, completed);
        if (!write_share_marker(directory, path, marker, sizeof(marker))) return false;
    } else {
        size_t size = 0;
        const auto result = ExportRecords::read(storage, path, marker, sizeof(marker), size);
        if (result == ExportRecords::State::Failed) return false;
        if (result == ExportRecords::State::Ready && size == sizeof(marker) && !memcmp(marker, "ABSV", 4))
            completed = SdStorage::get_le32(marker + 4);
    }
    stamp = {revision, mount, completed, true};
    return true;
}

static bool write_state_marker(ReceiptAccount account,
                               const EdfCatalog::Entry &entry) {
    char directory[48];
    char path[80];
    if (!state_marker_path(account, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return false;
    uint8_t marker[12] = {'A', 'B', 'S', 'M', 1, entry.flags, 0, 0};
    SdStorage::put_le32(marker + 8, entry.finalized_epoch);
    return write_share_marker(directory, path, marker, sizeof(marker));
}

static Receipt session_receipt(ReceiptAccount account, const EdfCatalog::Entry &entry,
                               ExportRecords::SessionReceipts *receipts) {
    char directory[48];
    char path[80];
    if (!state_marker_path(account, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return Receipt::Unknown;
    uint8_t marker[12]; size_t size = 0;
    const auto result = receipts ? receipts->find(storage, path, marker, sizeof(marker), size)
                                 : ExportRecords::read(storage, path, marker, sizeof(marker), size);
    if (result == ExportRecords::State::Failed) return Receipt::Unknown;
    const bool valid = result == ExportRecords::State::Ready &&
        size == sizeof(marker) &&
        memcmp(marker, "ABSM", 4) == 0 && marker[4] == 1 &&
        marker[5] == entry.flags &&
        (static_cast<uint32_t>(marker[8]) |
         static_cast<uint32_t>(marker[9]) << 8 |
         static_cast<uint32_t>(marker[10]) << 16 |
         static_cast<uint32_t>(marker[11]) << 24) == entry.finalized_epoch;
    return valid ? Receipt::Complete : Receipt::Recording;
}

static bool read_root_state(ReceiptAccount account, const char *path,
                             uint8_t *buffer, size_t buffer_size,
                             RootFileState &out, char *error, size_t error_size,
                             RunContext &run) {
    advance_export(run, 0, "root_inventory", path);
    ShareSource source{path, true};
    if (run_aborted(&run)) return false;
    out.confirmed = false;
    out.reading = true;
    if (!state_marker_path(account, path + 1, out.directory, sizeof(out.directory),
                           out.path, sizeof(out.path))) return false;
    SdStorage::Reader input;
    out.exists = input.open(storage, path);
    if (!out.exists) {
        out.offset = 0;
        // The target may have disappeared after this transfer started.
        if (input.missing() && source.token.valid() && strcmp(path, RecordingFiles::Roots[0])) return true;
        run.storage_error(error, error_size, "local_open", path);
        return false;
    }
    const uint64_t size = input.size();
    if (!out.offset || out.size != size || out.files_revision != source.files ||
        out.catalog_revision != source.catalog) {
        out.size = size;
        out.files_revision = source.files;
        out.catalog_revision = source.catalog;
        out.offset = 0;
        out.crc = crc32_ieee_initial();
    } else if (!input.seek(out.offset)) {
        run.storage_error(error, error_size, "source_seek_failed");
        return false;
    }
    while (out.offset < size) {
        if (!run.budget.take() || run_aborted(&run)) return false;
        const size_t wanted = std::min<uint64_t>(size - out.offset, buffer_size);
        if (input.read(buffer, wanted) != wanted) {
            run.storage_error(error, error_size, "local_read_short");
            return false;
        }
        out.crc = crc32_ieee_update(out.crc, buffer, wanted);
        out.offset += wanted;
        advance_export(run, out.offset, "root_inventory", path);
    }
    input.close();
    out.offset = 0;
    if (source.files != SdStorage::files_revision(source.scope) || source.catalog != EdfCatalog::revision()) {
        run.budget.more = true;
        return false;
    }
    SdStorage::put_le32(out.marker + 8, static_cast<uint32_t>(size));
    SdStorage::put_le32(out.marker + 12, static_cast<uint32_t>(size >> 32));
    SdStorage::put_le32(out.marker + 16, crc32_ieee_finish(out.crc));

    uint8_t saved[sizeof(out.marker)]; size_t saved_size = 0;
    const auto state = ExportRecords::read(storage, out.path, saved, sizeof(saved), saved_size);
    if (state == ExportRecords::State::Failed) {
        run.storage_error(error, error_size, "receipt_read");
        return false;
    }
    out.confirmed = state == ExportRecords::State::Ready && saved_size == sizeof(saved) &&
        !memcmp(saved, out.marker, sizeof(saved));
    out.reading = false;
    out.source = source.token;
    return source.token.valid();
}

struct ShareFile {
    enum class Phase { Inspect, Stat, Directory, Open, Write, Close, Verify };
    Phase phase = Phase::Inspect;
    ShareSource source{nullptr, false};
    char remote[aircannect::AC_STORAGE_REMOTE_PATH_MAX]{};
    bool counted = false, rewrite = false, publish = false;
    size_t pending = 0, written = 0;
    StorageRemoteStat stat{};

    // Do not infer success from the size of an interrupted write.
    void restart() {
        rewrite |= phase == Phase::Write || phase == Phase::Close || phase == Phase::Verify;
        phase = Phase::Inspect;
        pending = 0;
    }

    Step step(const ShareProfile &profile, StorageRemoteClient &client, const char *path, RootFileState *root,
              uint8_t *buffer, size_t capacity, RunContext &run, char *error, size_t n,
              const ShareConfig *config = nullptr, const char *archive = nullptr, bool optional = false) {
        using Result = StorageRemoteResult;
        bool changed = false;
        if (phase == Phase::Inspect) {
            if (root && !root->source.valid()) {
                copy_text(error, n, "source_changed");
                return Step::Failed;
            }
            if (root && (root->reading || root->files_revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
                         root->catalog_revision != EdfCatalog::revision())) {
                if (!config || !read_root_state(share_account(*config), path, buffer, capacity, *root, error, n, run))
                    return run.budget.more ? Step::Next : Step::Failed;
                if (!root->exists) return Step::Done;
            }
            source = ShareSource{path, root != nullptr, archive ? SdStorage::FileScope::OximetryExport :
                                                           SdStorage::FileScope::Export};
            advance_export(run, 0, "file_inventory", path);
            SdStorage::Reader input;
            if (!input.open(storage, path)) {
                if (optional && input.missing() && source.token.valid()) return Step::Done;
                return run.storage_error(error, n, "local_open", path);
            }
            if (!counted) note_seen(profile);
            counted = true;
            source.size = input.size();
            if (!client.make_remote_path(archive ? archive : path, remote, sizeof(remote))) {
                copy_text(error, n, "remote_path_too_long");
                return Step::Failed;
            }
            phase = Phase::Stat;
        }
        if (phase == Phase::Stat || phase == Phase::Verify) {
            if (!run.reply_ready) stat = {};
            const auto result = share_request(run, client, [&] { return client.step_stat(remote, stat, error, n, &run.operation); });
            if (result == Result::Waiting) return Step::Next;
            if (result == Result::Error || !source.checkpoint(run, nullptr, changed, error, n)) return Step::Failed;
            if (changed) {
                restart();
                return Step::Next;
            }
            run.confirm(RemoteAccess::Directory);
            const bool match = stat.exists && !stat.directory && stat.size == source.size;
            if (phase == Phase::Verify) {
                if (!match) {
                    copy_text(error, n, "remote_verify_failed");
                    return Step::Failed;
                }
                run.confirm(RemoteAccess::Write);
                note_uploaded(profile, source.offset);
                if (root && !write_share_marker(root->directory, root->path, root->marker, sizeof(root->marker))) {
                    return run.storage_error(error, n, "state_marker_write");
                }
                if (strlen(path) <= 84) {
                    Log::logf(profile.category(), LOG_DEBUG, "uploaded %s bytes=%llu\n", path,
                              static_cast<unsigned long long>(source.offset));
                } else {
                    aircannect::log_remote_field(LOG_DEBUG, profile.category(), "uploaded", path);
                    Log::logf(profile.category(), LOG_DEBUG, "bytes=%llu\n", (unsigned long long)source.offset);
                }
            } else if (!rewrite && match && (!root || root->confirmed) &&
                       (!archive || (run.request && run.request->action == Action::Reconcile))) {
                note_skipped(profile);
            } else {
                phase = Phase::Directory;
                return Step::Next;
            }
            advance_export(run, UINT64_MAX, "file_complete");
            return Step::Done;
        }
        if (phase == Phase::Directory) {
            char parent[sizeof(remote)];
            copy_text(parent, sizeof(parent), remote);
            char *slash = strrchr(parent, '/');
            if (slash && slash != parent) {
                *slash = 0;
                const auto result = share_request(run, client, [&] {
                    return client.step_ensure_directory(parent, error, n, &run.operation);
                });
                if (result == Result::Waiting) return Step::Next;
                if (result == Result::Error) return Step::Failed;
            }
            // Invalidate before opening the writer, including a failed overwrite.
            if (root) profile.state->roots_cached = false;
            if (root && !ExportRecords::erase(storage, root->path)) {
                return run.storage_error(error, n, "state_marker_remove");
            }
            advance_export(run, 0, "upload", path);
            phase = Phase::Open;
            return Step::Next;
        }
        if (phase == Phase::Open) {
            const auto result = share_request(run, client, [&] { return client.step_open_writer(remote, error, n, &run.operation); });
            if (result == Result::Error) return Step::Failed;
            if (result == Result::Ready) phase = Phase::Write;
            return Step::Next;
        }
        if (phase == Phase::Write && source.offset < source.size) {
            if (!pending) {
                SdStorage::Reader input;
                if (!source.checkpoint(run, &input, changed, error, n)) return Step::Failed;
                if (!changed) {
                    pending = min(capacity, size_t(source.size - source.offset));
                    if (input.read(buffer, pending) != pending) {
                        return run.storage_error(error, n, "local_read_short");
                    }
                }
            }
            if (pending) {
                if (!run.reply_ready) written = 0;
                const auto result = share_request(run, client, [&] {
                    return client.step_write(buffer, pending, written, error, n, &run.operation);
                });
                if (result == Result::Waiting) return Step::Next;
                if (result == Result::Error || written != pending) return Step::Failed;
                source.offset += written;
                pending = 0;
                run.operation.note_progress(millis());
                advance_export(run, source.offset, "upload", path);
                return Step::Next;
            }
        }
        if (phase != Phase::Close) {
            // The final write may have released SD. Keep this decision stable
            // while a multi-step remote close is in flight.
            if (!source.checkpoint(run, nullptr, changed, error, n)) return Step::Failed;
            publish = !changed && source.offset == source.size;
            phase = Phase::Close;
        }
        const auto result = share_request(run, client, [&] {
            return client.step_close_writer(publish, error, n, &run.operation);
        });
        if (result == Result::Error) return Step::Failed;
        if (result == Result::Ready) {
            if (publish) phase = Phase::Verify;
            else restart();
        }
        return Step::Next;
    }
};

String ShareProfile::address(const AirBridgeConfig &cfg) const {
    if (const auto *s = std::get_if<Smb>(&fields)) return cfg.*s->endpoint;
    if (!configured(cfg)) return {};
    const auto &n = std::get<Nfs>(fields);
    const auto &host = cfg.*n.host;
    const bool ipv6 = strchr(host.c_str(), ':') != nullptr;
    String out = ipv6 ? "[" : "";
    out += host;
    out += ipv6 ? "]:" : ":";
    out += cfg.*n.volume;
    if (!(cfg.*n.directory).isEmpty()) {
        if ((cfg.*n.volume) != "/") out += "/";
        out += cfg.*n.directory;
    }
    return out;
}

static bool snapshot_share_config(const ShareProfile &profile, ShareConfig &out,
                                uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (!profile_current(profile, out, revision, error, error_size, require_enabled)) return false;
    const AirBridgeConfig &config = Config::get();
    if (!profile.configured(config)) {
        copy_text(error, error_size, "endpoint_missing");
        return false;
    }
    const auto field = [&](auto &dest, EndpointStatus::Field key) {
        const auto &value = config.*key;
        if (value.length() >= sizeof(dest)) {
            copy_text(error, error_size, "configuration_too_long");
            return false;
        }
        copy_text(dest, sizeof(dest), value.c_str());
        return true;
    };
    if (const auto *s = std::get_if<ShareProfile::Smb>(&profile.fields)) {
        auto &target = out.settings.emplace<ShareConfig::Smb>();
        if (!field(target.endpoint, s->endpoint) || !field(target.user, s->user) ||
            !field(target.password, s->password)) return false;
    } else {
        const auto &n = std::get<ShareProfile::Nfs>(profile.fields);
        auto &target = out.settings.emplace<aircannect::NfsExportConfig>();
        if (!field(target.host, n.host) || !field(target.export_path, n.volume) ||
            !field(target.directory, n.directory)) return false;
        target.uid = config.*n.uid;
        target.gid = config.*n.gid;
    }
    out.daily_verify = (config.*profile.enabled) && (config.*profile.automatic) && (config.*profile.daily_verify);
    return true;
}

template<class Visit>
static bool walk_share_recordings(Engine id, uint32_t endpoint, bool count_only, Visit visit, RunContext &run,
                                char *error, size_t error_size, uint32_t &pending,
                                OxiExport::ShareCursor *cursor = nullptr, OxiExport::ShareListings *saved = nullptr) {
    const auto account = ox_account(id, endpoint);
    const auto scope = SdStorage::FileScope::OximetryExport;
    const uint32_t files = SdStorage::files_revision(scope);
    bool stale = false;
    const auto current = [&] {
        stale = files != SdStorage::files_revision(scope);
        return !stale;
    };
    const auto stop = [&] { return run_aborted(&run) || !current(); };
    if (!count_only || !cursor || !cursor->progress) pending = 0;
    if (OxiExport::walk_share(storage, account, count_only, [&](const OxiExport::File &file) {
        if (!visit(file) || !current()) return false;
        ++pending;
        return true;
    }, stop, cursor, &run.budget, saved, !count_only && run.request->action == Action::Reconcile,
        run.history.first)) return true;
    if (run.storage_yielded && storage.valid()) run.budget.more = true;
    if (stale && cursor) *cursor = {};
    if (!stale || !storage.valid() || run_interrupted(run)) return false;
    // Re-list changed recordings on a new turn, retaining the NAS connection.
    run.budget.more = true;
    return false;
}

struct ShareRecordings {
    OxiExport::ShareCursor cursor;
    OxiExport::File selected{};
    uint32_t files = 0;

    Step next(uint32_t account, RunContext &run, char *error, size_t n) {
        const auto revision = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
        if (files != revision) {
            cursor = {};
            selected = {};
            files = revision;
        }
        uint32_t pending = 0;
        bool picked = false;
        const auto done = walk_share_recordings(run.request->engine, account, false, [&](const OxiExport::File &file) {
            if (selected.local == file.local && selected.stamp == file.stamp) {
                selected = {};
                return true;
            }
            selected = file;
            picked = true;
            return false;
        }, run, error, n, pending, &cursor);
        if (done) return Step::Done;
        if (picked || run.budget.more) return Step::Next;
        return run.storage_error(error, n, "oximetry_read");
    }
};

struct ShareTransfer final : TransferSteps {
    const ShareProfile &profile;

    const Request &request;
    RunContext &run;
    EdfCatalog::Status catalog;
    const uint32_t files_revision;
    ExportRecords::SessionReceipts receipts;
    uint32_t first = catalog.entries, waiting_sessions = 0;
    ShareConfig config;
    char error[64]{};
    size_t buffer_size = 0;
    uint8_t *buffer = nullptr;
    const bool single = request.scope() == SyncScope::Recording;
    const bool verifying = request.action == Action::Reconcile;
    bool roots = request.scope() != SyncScope::Supplement;
    uint32_t remaining = !roots ? 0 : single ? unsigned(request.entry.file_prefix[0] != 0) : catalog.entries;
    const uint32_t account = endpoint_hash(config);

    ShareTransfer(const ShareProfile &owner, TransferSlot &slot, const EdfCatalog::Status &index, uint32_t revision,
                     const ShareConfig &settings)
        : profile(owner), request(slot.request), run(slot.context), catalog(index), files_revision(revision),
          config(settings) { run.sd_phase = "sessions"; }

    // A parked share has closed its socket. Release the protocol client
    // with the upload buffer, keeping the validated account and file cursor.
    struct Free {
        void operator()(ShareConnection *client) const {
            client->~ShareConnection();
            aircannect::Memory::free(client);
        }
    };
    std::unique_ptr<ShareConnection, Free> connection;
    ShareFile file;
    ShareRecordings recordings;
    EdfCatalog::Entry entry{};
    EdfCatalog::DayIndex order;
    RootFileState root;
    char path[128]{};
    RecordingFiles files;
    bool session = false, uploading = false, closing = false;

    // Dates can interleave. A later entry may disqualify an entire date,
    // so report dates only after the normal DATALOG walk has finished.
    struct DayLog {
        static constexpr uint32_t MaxMonths = 64;
        struct Month {
            char key[6];
            uint32_t confirmed, incomplete;
        };
        static_assert(sizeof(Month) <= 16);
        std::unique_ptr<Month, decltype(&heap_caps_free)> months{nullptr, heap_caps_free};
        uint32_t capacity, count = 0, next = 0, sessions = 0;

        log_cat_t category;
        DayLog(uint32_t entries, log_cat_t log) : capacity(std::min(entries, MaxMonths)), category(log) {}

        Month *month(const char *date) {
            auto *rows = months.get();
            for (unsigned i = count; i; --i)
                if (!memcmp(rows[i - 1].key, date, 6)) return &rows[i - 1];
            if (count == capacity) return nullptr;
            if (count % 8 == 0) {
                const size_t bytes = std::min(count + 8, capacity) * sizeof(Month);
                auto *grown = aircannect::Memory::realloc_large(rows, bytes, false);
                if (!grown) {
                    capacity = count;
                    return nullptr;
                }
                months.release();
                months.reset(static_cast<Month *>(grown));
            }
            auto &row = months.get()[count++];
            row = {};
            memcpy(row.key, date, 6);
            return &row;
        }

        // Called only for an unfinished recording or a newly confirmed session.
        void record(const EdfCatalog::Entry &row) {
            const bool ready = row.recording_ready();
            if (ready) ++sessions;
            const char *date = row.therapy_day;
            const unsigned day = unsigned(date[6] - '0') * 10 + unsigned(date[7] - '0');
            auto *m = day && day <= 31 ? month(date) : nullptr;
            if (m) {
                (ready ? m->confirmed : m->incomplete) |= 1u << (day - 1);
            } else if (ready) {
                Log::logf(category, LOG_INFO, "DATALOG session complete day=%s session=%s\n",
                          date, row.file_prefix);
            }
        }

        bool report_next(uint32_t generation) {
            if (!months) return false;
            while (next < count) {
                auto &m = months.get()[next];
                const uint32_t complete = m.confirmed & ~m.incomplete;
                if (!complete) {
                    ++next;
                    continue;
                }
                EdfCatalog::Status now;
                EdfCatalog::get_status(now);
                if (!now.ready || now.generation != generation) break;
                const unsigned day = 32 - __builtin_clz(complete);
                m.confirmed &= ~(1u << (day - 1));
                Log::logf(category, LOG_INFO, "DATALOG day complete day=%.6s%02u\n", m.key, day);
                return true;
            }
            months.reset();
            return false;
        }
    } days{single ? 0u : catalog.entries, profile.category()};

    ~ShareTransfer() override { release_transport(); }

    bool durable_state_pending() const override {
        return (session && files.done(1)) || (!uploading && !recordings.selected.local.empty());
    }

    bool between_operations() const override {
        return !closing && file.phase == ShareFile::Phase::Inspect;
    }

    void release_transport() override {
        receipts.clear();
        if (connection) connection->client().abort_connection();
        connection.reset();
        heap_caps_free(buffer);
        buffer = nullptr;
        run.off_card = false;
    }

    bool pause(bool) override {
        file.restart();
        return true;
    }

    Step step() override {
        error[0] = 0;
        if (closing) return buffer ? connection->disconnect(run) : Step::Done;
        if (!buffer) {
            buffer_size = UPLOAD_BUFFER_PSRAM;
            buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size, false));
            if (!buffer) {
                buffer_size = UPLOAD_BUFFER_FALLBACK;
                buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size));
            }
            auto *mem = aircannect::Memory::alloc_large(sizeof(ShareConnection));
            if (mem) connection.reset(new (mem) ShareConnection{});
            if (!buffer || !connection) {
                copy_text(error, sizeof(error), "upload_buffer_alloc");
                return Step::Failed;
            }
        }
        if (connection->phase != ShareConnection::Phase::Ready)
            return connection->connect(config, run, error, sizeof(error));

        if (session) {
            if (!files.done(1)) {
                char name[RecordingFiles::NameSize];
                if (!files.name(entry, name)) {
                    copy_text(error, sizeof(error), "invalid_filename");
                    return Step::Failed;
                }
                RecordingFiles::path(entry.therapy_day, false, name, path, sizeof(path));
                const auto result = file.step(profile, connection->client(), path, nullptr, buffer, buffer_size, run,
                                              error, sizeof(error), nullptr, nullptr, files.optional_crc());
                if (result != Step::Done) return result;
                ++files.index;
                ++run.progress_step;
                file = {};
                return Step::Next;
            }
            if (files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) {
                copy_text(error, sizeof(error), "source_changed");
                return Step::Failed;
            }
            if (!verifying && !write_state_marker(share_account(config), entry)) {
                return run.storage_error(error, sizeof(error), "state_marker_write");
            }
            days.record(entry);
            session = false;
            files = {};
            return Step::Next;
        }
        if (!remaining) {
            if (days.report_next(catalog.generation)) return Step::Next;
            if (roots && files.root()) {
                receipts.clear();
                run.sd_phase = "share_roots";
                run.progress_step = (uint64_t(catalog.entries + 1) << 32) + files.index;
                const auto *name = files.root_path();
                if (file.phase == ShareFile::Phase::Inspect &&
                    !read_root_state(share_account(config), name, buffer, buffer_size, root, error, sizeof(error), run))
                    return run.budget.more ? Step::Next : Step::Failed;
                if (root.exists) {
                    const auto result = file.step(profile, connection->client(), name, &root, buffer, buffer_size, run,
                                                  error, sizeof(error), &config);
                    if (result != Step::Done) return result;
                }
                ++files.index;
                file = {};
                return Step::Next;
            }
            if (!single) {
                if (strcmp(run.sd_phase, "share_oximetry")) advance_export(run, 0, "oximetry");
                run.sd_phase = "share_oximetry";
                if (uploading) {
                    const auto &f = recordings.selected;
                    const auto remote = "/Oximetry/" + f.relative;
                    const auto result = file.step(profile, connection->client(), f.local.c_str(), nullptr, buffer, buffer_size,
                                                  run, error, sizeof(error), nullptr, remote.c_str());
                    if (result != Step::Done) return result;
                    uploading = false;
                    file = {};
                    return Step::Next;
                }
                const auto result = recordings.next(account, run, error, sizeof(error));
                uploading = result == Step::Next && !run.budget.more;
                if (result != Step::Done) return result;
            }
            closing = true;
            return Step::Next;
        }
        uint32_t ordinal = remaining - 1;
        run.progress_step = uint64_t(single ? 1 : catalog.entries - ordinal) << 32;
        if (!single) {
            bool ordered = false;
            const auto selected = order.newest(catalog.generation, request.history.first, entry, ordinal, ordered);
            if (selected == EdfCatalog::Lookup::Unavailable) {
                return run.storage_error(error, sizeof(error), "catalog_read");
            }
            if (selected == EdfCatalog::Lookup::Missing) {
                remaining = 0;
                return Step::Next;
            }
            if (ordered && !verifying &&
                skip_complete_month(remaining, first, request.engine, account, catalog.generation, receipts)) {
                remaining = first;
                return Step::Next;
            }
        }
        if (!storage.run([&](fs::FS &) {
            if (!single) return EdfCatalog::read(ordinal, entry);
            return EdfCatalog::lookup(request.entry.file_prefix, &entry, &ordinal) != EdfCatalog::Lookup::Unavailable;
        })) {
            return run.storage_error(error, sizeof(error), "catalog_read");
        }
        advance_export(run, 0, "catalog");
        --remaining;
        if (!entry.recording_ready()) {
            if (!single) days.record(entry);
            ++waiting_sessions;
            return Step::Next;
        }
        if (!verifying) {
            const auto saved = session_receipt(share_account(config), entry, single ? nullptr : &receipts);
            if (saved == Receipt::Unknown) return run.storage_error(error, sizeof(error), "receipt_read");
            if (saved == Receipt::Complete) return Step::Next;
            invalidate_backlog_entry(ordinal, request.engine);
        }
        portENTER_CRITICAL(&profile.state.mux);
        copy_text(profile.state->status.current_day, sizeof(profile.state->status.current_day), entry.therapy_day);
        portEXIT_CRITICAL(&profile.state.mux);
        publish_change();
        files = RecordingFiles::details();
        session = true;
        ++run.progress_step;
        return Step::Next;
    }

    void log_partial(uint32_t elapsed, bool interrupted) const override {
        const auto level = interrupted ? LOG_INFO : LOG_ERROR;
        const auto &status = profile.state->status;
        const auto &activity = profile.state->diagnostics->activity;
        Log::logf(profile.category(), level, "phase=%s elapsed=%lums seen=%u\n",
                  activity.phase, (unsigned long)elapsed, status.files_seen);
        aircannect::log_remote_field(level, profile.category(), "local", activity.file);
        if (!interrupted && file.phase != ShareFile::Phase::Inspect)
            aircannect::log_remote_field(level, profile.category(), "remote", file.remote);
        Log::logf(profile.category(), level, "Partial sessions=%u uploaded=%u skipped=%u bytes=%llu\n",
                  days.sessions, status.files_uploaded, status.files_skipped,
                  (unsigned long long)status.bytes_uploaded);
    }

    bool finish(bool success) override {
        auto &status = profile.state->status;
        const auto &engine = *engine_adapter(request.engine);
        if (!success && connection) connection->client().abort_connection();
        if (!success || run_interrupted(run)) {
            if (run_interrupted(run)) engine.set_state(State::Idle);
            else engine.set_state(State::Error, error[0] ? error : "share_sync_failed");
            return false;
        }

        if (request.recordings_deferred && !status.files_seen) {
            engine.set_state(State::Idle);
            return true;
        }
        const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
        if (verifying) {
            EdfCatalog::Status current;
            EdfCatalog::get_status(current);
            if (!current.ready || current.generation != catalog.generation ||
                files_revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
                recordings.files != SdStorage::files_revision(SdStorage::FileScope::OximetryExport)) {
                engine.set_state(State::Error, "source_changed");
                return false;
            }
            if (!epoch || !verification_stamp(profile.state->verification, config, request.config_revision, epoch)) {
                run.failure = FailureKind::Storage;
                engine.set_state(State::Error, "state_marker_write");
                return false;
            }
        }
        const Backlog completed = verifying || request.scope() != SyncScope::Full ? Backlog{} :
            completed_backlog(request.engine, run, catalog, files_revision, waiting_sessions);
        portENTER_CRITICAL(&profile.state.mux);
        if (!verifying || status.files_uploaded) status.last_sync_epoch = epoch;
        status.maintenance = false;
        status.current_day[0] = 0;
        if (!verifying) status.backlog = completed;
        capture_run_outcome(status.last_run, status, true, epoch);
        __atomic_store_n(&status.state, State::Idle, __ATOMIC_RELEASE);
        status.last_error[0] = 0;
        portEXIT_CRITICAL(&profile.state.mux);
        if (!verifying && request.scope() != SyncScope::Supplement) {
            profile.state->roots_pending = 0;
            profile.state->roots_cached = completed.known;
            profile.state->roots_endpoint = endpoint_hash(config);
            profile.state->roots_catalog_generation = catalog.generation;
        }
        publish_change();
        return true;
    }
};

bool start_share(const ShareProfile &profile, TransferSlot &slot) {
    auto &status = profile.state->status;
    const auto &request = slot.request;
    auto &run = slot.context;
    const auto &engine = *engine_adapter(request.engine);
    portENTER_CRITICAL(&profile.state.mux);
    status.start_transfer();
    if (request.kind == RequestKind::PostTherapy)
        copy_text(status.current_day, sizeof(status.current_day), request.entry.therapy_day);
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();

    char error[64] = {};
    ShareConfig config = {};
    if (!snapshot_share_config(profile, config, run.config_revision, error, sizeof(error))) {
        engine.set_state(error[0] ? State::Error : State::Disabled, error[0] ? error : nullptr);
        return !error[0];
    }
    engine.set_state(State::Working);
    advance_export(run, 0, "catalog");

    const uint32_t files_revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    if (!catalog.ready) {
        engine.set_state(State::Error, "catalog_not_ready");
        return false;
    }

    run.operation.started_ms = millis();
    run.operation.last_progress_ms = run.operation.started_ms;
    run.operation.timeout_ms = OPERATION_IDLE_TIMEOUT_MS;
    run.operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;

    slot.cursor.reset(new (std::nothrow) ShareTransfer(profile, slot, catalog, files_revision, config));
    if (slot.cursor) return true;
    engine.set_state(State::Error, "upload_buffer_alloc");
    return false;
}

struct ShareCheck final : ConnectionCheck {
    const ShareProfile &profile;
    ShareCheck(const ShareProfile &owner, RunContext &ctx) : ConnectionCheck(ctx), profile(owner) {}

    ShareConfig config{};
    ShareConnection connection;
    bool checked = false;

    Step step() override {
        if (connection.phase == ShareConnection::Phase::Start &&
            !snapshot_share_config(profile, config, run.config_revision, error, sizeof(error), false)) return Step::Failed;
        if (checked) return connection.disconnect(run);
        if (connection.phase != ShareConnection::Phase::Ready)
            return connection.connect(config, run, error, sizeof(error));
        const bool startup = run.request->kind == RequestKind::Startup;
        const auto result = share_request(run, connection.client(), [&] {
            return connection.client().step_check(startup, error, sizeof(error), &run.operation);
        });
        if (result == StorageRemoteResult::Waiting) return Step::Next;
        if (result == StorageRemoteResult::Error) return Step::Failed;
        // A probe never replaces the missing recording write.
        run.confirm(RemoteAccess::Directory);
        checked = true;
        return Step::Next;
    }
};

ConnectionCheck *check_share(const ShareProfile &profile, RunContext &run) {
    return new (std::nothrow) ShareCheck(profile, run);
}

FailureKind share_failure(const char *error, RemoteAccess operation) {
    if (!strcmp(error, "smb_access_denied") || !strcmp(error, "nfs_access_denied")) {
        if (operation == RemoteAccess::Write) return FailureKind::WriteDenied;
        if (operation == RemoteAccess::Directory) return FailureKind::DirectoryDenied;
        return FailureKind::Account;
    }
    for (const auto *allocation : {"smb_context_alloc", "smb_operation_alloc",
                                   "nfs_auth_alloc", "nfs_context_alloc", "nfs_session_alloc"})
        if (!strcmp(error, allocation)) return FailureKind::Allocation;
    for (const char *prefix : {"dns_", "connect:", "poll:", "service:", "socket_"})
        if (!strncmp(error, prefix, strlen(prefix))) return FailureKind::Network;
    if (!strcmp(error, "smb_transport") || !strcmp(error, "nfs_transport") ||
        !strcmp(error, "nfs_disconnected") || !strcmp(error, "nfs_poll_failed") ||
        !strcmp(error, "write:verifier_changed") || !strcmp(error, "commit:verifier_changed") ||
        !strcmp(error, "not_connected") || !strcmp(error, "host_not_resolved"))
        return FailureKind::Network;
    return FailureKind::Terminal;
}

void ShareInventory::invalidate_files() {
    if (!profile.state.data) return;
    profile.state->roots_cached = false;
    profile.state->verification = {};
}

bool ShareInventory::configure() {
    ShareConfig config{};
    if (!snapshot_share_config(profile, config, total.config_revision, total.error, sizeof(total.error), false)) return false;
    account = endpoint_hash(config);
    if (!recordings_ready || !config.daily_verify) profile.state->verification = {};
    else if (!verification_stamp(profile.state->verification, config, total.config_revision))
        Log::logf(profile.category(), LOG_WARN, "Could not read last verification time\n");
    return true;
}

Receipt ShareInventory::inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &) {
    const auto saved = session_receipt({engine.id, account}, entry, &monthly_rows());
    if (saved == Receipt::Unknown) fail("receipt_read");
    return saved;
}

bool ShareInventory::roots(RunContext &run, int &identification_crc) {
    auto &state = *profile.state;
    if (state.roots_cached && state.roots_endpoint == account && state.roots_catalog_generation == total.catalog_generation)
        return true;
    run.sd_phase = "share_roots";
    auto &root = std::get<RootFileState>(work);
    auto *buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!buffer) {
        fail("backlog_alloc");
        return false;
    }
    for (; files.root(); ++files.index) {
        const auto *path = files.root_path();
        if (!read_root_state({engine.id, account}, path, buffer, SdStorage::READ_CHUNK_BYTES,
                             root, total.error, sizeof(total.error), run)) {
            if (run.storage_yielded) run.budget.more = true;
            if (!run.budget.more) total.known = false;
            break;
        }
        if (files.optional_crc()) identification_crc = root.exists;
        if (root.exists && !root.confirmed) ++pending;
    }
    aircannect::Memory::free(buffer);
    state.roots_cached = total.known && !run.budget.more && !run_interrupted(run);
    if (state.roots_cached) {
        state.roots_pending = pending;
        state.roots_endpoint = account;
        state.roots_catalog_generation = total.catalog_generation;
    }
    return state.roots_cached;
}

void ShareInventory::finish(RunContext &run, int &identification_crc) {
    if (std::holds_alternative<RootFileState>(work)) {
        if (recordings_ready && !roots(run, identification_crc)) return;
        work.emplace<OxiExport::ShareListings>();
    }
    run.sd_phase = "share_oximetry";
    auto &listings = std::get<OxiExport::ShareListings>(work);
    if (!reuse_supplement &&
        !walk_share_recordings(engine.id, account, true, [](const OxiExport::File &) { return true; },
                             run, total.error, sizeof(total.error), supplement_files, &cursor, &listings)) {
        if (!run.budget.more && !run.storage_yielded) fail("oximetry_inventory");
        return;
    }
    cursor = {};
    total.files += (recordings_ready ? profile.state->roots_pending : 0) + supplement_files;
}

}  // namespace ExportSync::Worker

#endif

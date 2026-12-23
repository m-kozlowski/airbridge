#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "export_smb.h"

#include <algorithm>
#include <esp_heap_caps.h>

#include "crc.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "oxi_export.h"

namespace ExportSync::Worker {

SourceWindow smb_recordings() {
    return {SdStorage::files_revision(SdStorage::FileScope::OximetryExport)};
}

using aircannect::StorageSmbClient;
using aircannect::StorageSmbOperationResult;
using aircannect::StorageSmbRemoteStat;

constexpr size_t UPLOAD_BUFFER_PSRAM = 16 * 1024;
constexpr size_t UPLOAD_BUFFER_FALLBACK = 4 * 1024;

constexpr uint32_t DNS_TIMEOUT_MS = 15000;

// Waiting keeps the client's outstanding command and its buffer, but
// never the SD grant. The dispatcher owns the wait between client steps.
template<class Issue>
static StorageSmbOperationResult smb_request(RunContext &run, Issue issue) {
    using Result = StorageSmbOperationResult;
    if (run.reply_ready) return Result::Ready;
    if (!run.off_card && !export_storage_access(&run, false)) return Result::Error;
    const auto result = issue();
    if (run.network_only) run.off_card = result == Result::Waiting;
    if (result != Result::Waiting && !export_storage_access(&run, true))
        return run.awaiting_sd && result == Result::Ready ? Result::Waiting : Result::Error;
    return result;
}

struct SmbSource {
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
                copy_text(error, error_size, "source_changed");
                return false;
            }
            changed = input->size() != size;
            if (changed) input->close();
            else if (offset && !input->seek(offset)) {
                copy_text(error, error_size, "source_changed");
                return false;
            }
        }
        return true;
    }
};

struct SmbConnection {
    enum class Phase { Start, Resolve, Connect, Ready, Disconnect };
    Phase phase = Phase::Start;
    uint32_t started = 0;

    Step connect(StorageSmbClient &client, const SmbConfig &config, RunContext &run,
                 char *error, size_t capacity) {
        using Result = StorageSmbOperationResult;
        if (phase == Phase::Start) {
            if (!client.configure(config.endpoint, config.user, config.password, error, capacity))
                return Step::Failed;
            advance_export(run, 0, "resolve");
            phase = Phase::Resolve;
            started = millis();
        }
        const bool resolve = phase == Phase::Resolve;
        const auto result = smb_request(run, [&] {
            return resolve ? client.resolve_host(error, capacity) :
                client.step_connect(error, capacity, &run.operation);
        });
        if (result == Result::Error) return Step::Failed;
        if (result == Result::Waiting) {
            if (run.awaiting_sd || !resolve || uint32_t(millis() - started) < DNS_TIMEOUT_MS) return Step::Next;
            export_storage_access(&run, true);
            copy_text(error, capacity, "dns_timeout");
            return Step::Failed;
        }
        run.operation.note_progress(millis());
        phase = resolve ? Phase::Connect : Phase::Ready;
        if (resolve) advance_export(run, 0, "connect");
        return Step::Next;
    }

    Step disconnect(StorageSmbClient &client, RunContext &run) {
        if (phase != Phase::Disconnect) {
            phase = Phase::Disconnect;
            started = millis();
        }
        const auto result = smb_request(run, [&] { return client.step_disconnect(&run.operation); });
        if (result != StorageSmbOperationResult::Waiting) return Step::Done;
        if (run.awaiting_sd || uint32_t(millis() - started) < 2000) return Step::Next;
        client.abort_connection();
        export_storage_access(&run, true);
        return Step::Done;
    }
};

static void note_seen(const SmbProfile &profile) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state.status.files_seen++;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static void note_skipped(const SmbProfile &profile) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state.status.files_skipped++;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static void note_uploaded(const SmbProfile &profile, uint64_t bytes) {
    portENTER_CRITICAL(&profile.state.mux);
    profile.state.status.files_uploaded++;
    profile.state.status.bytes_uploaded += bytes;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

static uint32_t endpoint_hash(const SmbConfig &config) {
    uint32_t crc = crc32_ieee_initial();
    crc = crc32_ieee_update(crc,
        reinterpret_cast<const uint8_t *>(config.endpoint),
        strlen(config.endpoint));
    const uint8_t newline = '\n';
    crc = crc32_ieee_update(crc, &newline, 1);
    crc = crc32_ieee_update(crc,
        reinterpret_cast<const uint8_t *>(config.user), strlen(config.user));
    return crc32_ieee_finish(crc);
}

static ReceiptAccount smb_account(const SmbConfig &config) {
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

static bool write_smb_marker(const char *, const char *path,
                             const uint8_t *marker, size_t marker_size) {
    return ExportRecords::write(storage, path, marker, marker_size);
}

// Keep the successful walk in the account's banked root table. A
// verification never substitutes for the individual upload receipts.
static bool verification_stamp(MaintenanceStamp &stamp, const SmbConfig &config, uint32_t revision, uint32_t completed = 0) {
    const auto mount = SdStorage::mount_revision();
    if (!completed && stamp.current(revision, mount)) return true;
    char directory[48], path[80];
    if (!state_marker_path(smb_account(config), "verify", directory, sizeof(directory), path, sizeof(path))) return false;
    uint8_t marker[8] = {'A','B','S','V'};
    if (completed) {
        if (completed < MaintenanceStamp::MinEpoch || completed == UINT32_MAX) return false;
        SdStorage::put_le32(marker + 4, completed);
        if (!write_smb_marker(directory, path, marker, sizeof(marker))) return false;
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
    return write_smb_marker(directory, path, marker, sizeof(marker));
}

static bool state_marker_exists(ReceiptAccount account,
                                const EdfCatalog::Entry &entry,
                                ExportRecords::SessionReceipts *receipts = nullptr) {
    char directory[48];
    char path[80];
    if (!state_marker_path(account, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return false;
    uint8_t marker[12]; size_t size = 0;
    const auto result = receipts ? receipts->find(storage, path, marker, sizeof(marker), size)
                                 : ExportRecords::read(storage, path, marker, sizeof(marker), size);
    const bool valid = result == ExportRecords::State::Ready &&
        size == sizeof(marker) &&
        memcmp(marker, "ABSM", 4) == 0 && marker[4] == 1 &&
        marker[5] == entry.flags &&
        (static_cast<uint32_t>(marker[8]) |
         static_cast<uint32_t>(marker[9]) << 8 |
         static_cast<uint32_t>(marker[10]) << 16 |
         static_cast<uint32_t>(marker[11]) << 24) == entry.finalized_epoch;
    return valid;
}

static bool read_root_state(ReceiptAccount account, const char *path,
                             uint8_t *buffer, size_t buffer_size,
                             RootFileState &out, char *error, size_t error_size,
                             RunContext &run) {
    advance_export(run, 0, "root_inventory", path);
    SmbSource source{path, true};
    if (run_aborted(&run)) return false;
    out.confirmed = false;
    out.reading = true;
    if (!state_marker_path(account, path + 1, out.directory, sizeof(out.directory),
                           out.path, sizeof(out.path))) return false;
    SdStorage::Reader input;
    out.exists = input.open(storage, path);
    if (!out.exists) {
        out.offset = 0;
        if (input.missing() && source.token.valid()) return true;
        snprintf(error, error_size, "local_open:%s", path);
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
        copy_text(error, error_size, "source_changed");
        return false;
    }
    while (out.offset < size) {
        if (!run.budget.take() || run_aborted(&run)) return false;
        const size_t wanted = std::min<uint64_t>(size - out.offset, buffer_size);
        if (input.read(buffer, wanted) != wanted) {
            copy_text(error, error_size, "local_read_short");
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
    out.confirmed = ExportRecords::read(storage, out.path, saved, sizeof(saved), saved_size) == ExportRecords::State::Ready &&
        saved_size == sizeof(saved) && !memcmp(saved, out.marker, sizeof(saved));
    out.reading = false;
    out.source = source.token;
    return source.token.valid();
}

struct SmbFile {
    enum class Phase { Inspect, Stat, Directory, Open, Write, Close, Verify };
    Phase phase = Phase::Inspect;
    SmbSource source{nullptr, false};
    char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX]{};
    bool counted = false, rewrite = false;
    size_t pending = 0, written = 0;
    StorageSmbRemoteStat stat{};

    // A disconnected writer can only be restarted by truncating the file.
    void restart() {
        rewrite |= phase == Phase::Write || phase == Phase::Close || phase == Phase::Verify;
        phase = Phase::Inspect;
        pending = 0;
    }

    Step step(const SmbProfile &profile, StorageSmbClient &client, const char *path, RootFileState *root,
              uint8_t *buffer, size_t capacity, RunContext &run, char *error, size_t n,
              const SmbConfig *config = nullptr, const char *archive = nullptr, bool optional = false) {
        using Result = StorageSmbOperationResult;
        bool changed = false;
        if (phase == Phase::Inspect) {
            if (root && !root->source.valid()) {
                copy_text(error, n, "source_changed");
                return Step::Failed;
            }
            if (root && (root->reading || root->files_revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
                         root->catalog_revision != EdfCatalog::revision())) {
                if (!config || !read_root_state(smb_account(*config), path, buffer, capacity, *root, error, n, run))
                    return run.budget.more ? Step::Next : Step::Failed;
                if (!root->exists) return Step::Done;
            }
            source = SmbSource{path, root != nullptr, archive ? SdStorage::FileScope::OximetryExport :
                                                           SdStorage::FileScope::Export};
            advance_export(run, 0, "file_inventory", path);
            SdStorage::Reader input;
            if (!input.open(storage, path)) {
                if (optional && input.missing() && source.token.valid()) return Step::Done;
                snprintf(error, n, "local_open:%s", path);
                return Step::Failed;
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
            const auto result = smb_request(run, [&] { return client.step_stat(remote, stat, error, n, &run.operation); });
            if (result == Result::Waiting) return Step::Next;
            if (result == Result::Error || !source.checkpoint(run, nullptr, changed, error, n)) return Step::Failed;
            if (changed) {
                restart();
                return Step::Next;
            }
            const bool match = stat.exists && !stat.directory && stat.size == source.size;
            if (phase == Phase::Verify) {
                if (!match) {
                    copy_text(error, n, "remote_verify_failed");
                    return Step::Failed;
                }
                note_uploaded(profile, source.offset);
                if (root && !write_smb_marker(root->directory, root->path, root->marker, sizeof(root->marker))) {
                    copy_text(error, n, "state_marker_write");
                    return Step::Failed;
                }
                if (strlen(path) <= 84) {
                    Log::logf(CAT_EXPORT, LOG_DEBUG, "[SMB] uploaded %s bytes=%llu\n", path,
                              static_cast<unsigned long long>(source.offset));
                } else {
                    aircannect::log_smb_field(LOG_DEBUG, "uploaded", path);
                    Log::logf(CAT_EXPORT, LOG_DEBUG, "[SMB] bytes=%llu\n", (unsigned long long)source.offset);
                }
            } else if (!rewrite && match && ((run.request && run.request->action == Action::Reconcile) ||
                                             (!archive && (!root || root->confirmed)))) {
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
                const auto result = smb_request(run, [&] {
                    return client.step_ensure_directory(parent, error, n, &run.operation);
                });
                if (result == Result::Waiting) return Step::Next;
                if (result == Result::Error) return Step::Failed;
            }
            // Invalidate before opening the writer, including a failed overwrite.
            if (root) profile.state.roots_cached = false;
            if (root && !ExportRecords::erase(storage, root->path)) {
                copy_text(error, n, "state_marker_remove");
                return Step::Failed;
            }
            advance_export(run, 0, "upload", path);
            phase = Phase::Open;
            return Step::Next;
        }
        if (phase == Phase::Open) {
            const auto result = smb_request(run, [&] { return client.step_open_writer(remote, error, n, &run.operation); });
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
                        copy_text(error, n, "local_read_short");
                        return Step::Failed;
                    }
                }
            }
            if (pending) {
                if (!run.reply_ready) written = 0;
                const auto result = smb_request(run, [&] {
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
        phase = Phase::Close;
        const auto result = smb_request(run, [&] { return client.step_close_writer(error, n, &run.operation); });
        if (result == Result::Error) return Step::Failed;
        if (result == Result::Ready) {
            if (source.offset == source.size) phase = Phase::Verify;
            else restart();
        }
        return Step::Next;
    }
};

static bool snapshot_smb_config(const SmbProfile &profile, SmbConfig &out,
                                uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (!profile_current(profile, out, revision, error, error_size, require_enabled)) return false;
    const AirBridgeConfig &config = Config::get();
    if ((config.*profile.endpoint).isEmpty()) {
        copy_text(error, error_size, "endpoint_missing");
        return false;
    }
    if ((config.*profile.endpoint).length() >= sizeof(out.endpoint) ||
        (config.*profile.user).length() >= sizeof(out.user) ||
        (config.*profile.password).length() >= sizeof(out.password)) {
        copy_text(error, error_size, "configuration_too_long");
        return false;
    }
    copy_text(out.endpoint, sizeof(out.endpoint), (config.*profile.endpoint).c_str());
    copy_text(out.user, sizeof(out.user), (config.*profile.user).c_str());
    copy_text(out.password, sizeof(out.password), (config.*profile.password).c_str());
    out.daily_verify = (config.*profile.enabled) && (config.*profile.automatic) && (config.*profile.daily_verify);
    return true;
}

template<class Visit>
static bool walk_smb_recordings(Engine id, uint32_t endpoint, bool count_only, Visit visit, RunContext &run,
                                char *error, size_t error_size, uint32_t &pending,
                                OxiExport::SmbCursor *cursor = nullptr, OxiExport::SmbListings *saved = nullptr) {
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
    if (OxiExport::walk_smb(storage, account, count_only, [&](const OxiExport::File &file) {
        if (!visit(file) || !current()) return false;
        ++pending;
        return true;
    }, stop, cursor, &run.budget, saved, !count_only && run.request->action == Action::Reconcile)) return true;
    if (run.storage_yielded && storage.valid()) run.budget.more = true;
    if (stale && cursor) *cursor = {};
    if (!stale || !storage.valid() || run_interrupted(run)) return false;
    // Re-list changed recordings on a new turn, retaining the NAS connection.
    run.budget.more = true;
    return false;
}

struct SmbRecordings {
    OxiExport::SmbCursor cursor;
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
        const auto done = walk_smb_recordings(run.request->engine, account, false, [&](const OxiExport::File &file) {
            if (selected.local == file.local && selected.stamp == file.stamp) {
                selected = {};
                return true;
            }
            selected = file;
            picked = true;
            return false;
        }, run, error, n, pending, &cursor);
        return done ? Step::Done : picked || run.budget.more ? Step::Next : Step::Failed;
    }
};

struct SmbTransfer final : TransferSteps {
    const SmbProfile &profile;

    const Request &request;
    RunContext &run;
    EdfCatalog::Status catalog;
    const uint32_t files_revision;
    ExportRecords::SessionReceipts receipts;
    uint32_t first = catalog.entries, waiting_sessions = 0;
    SmbConfig config;
    char error[64]{};
    StorageSmbClient client;
    size_t buffer_size = 0;
    uint8_t *buffer = nullptr;
    const bool single = request.scope() == SyncScope::Recording;
    const bool verifying = request.action == Action::Reconcile;
    bool roots = request.scope() != SyncScope::Supplement;
    uint32_t remaining = !roots ? 0 : single ? unsigned(request.entry.file_prefix[0] != 0) : catalog.entries;
    const uint32_t account = endpoint_hash(config);

    SmbTransfer(const SmbProfile &owner, TransferSlot &slot, const EdfCatalog::Status &index, uint32_t revision,
                     const SmbConfig &settings)
        : profile(owner), request(slot.request), run(slot.context), catalog(index), files_revision(revision),
          config(settings) { run.sd_phase = "sessions"; }

    SmbConnection connection;
    SmbFile file;
    SmbRecordings recordings;
    EdfCatalog::Entry entry{};
    RootFileState root;
    char path[128]{};
    RecordingFiles files;
    bool session = false, uploading = false, closing = false, covered = false;

    // The catalog can interleave dates, even across a sealed receipt month.
    // Count remaining sessions only when there is a new one to report.
    // A missing or ambiguous count can only reduce the detail of the log.
    struct DayLog {
        // The high bit marks a fresh receipt, 0xff reserves an incomplete date.
        // 64 months cover five years across calendar boundaries in 2368 bytes.
        static constexpr uint8_t Changed = 0x80, Incomplete = 0xff;
        static constexpr uint32_t MaxMonths = 64;
        struct Month {
            char key[6];
            uint8_t left[31];
        };
        std::unique_ptr<Month, decltype(&heap_caps_free)> months{nullptr, heap_caps_free};
        uint32_t scanned = 0, count = 0, completed = 0;
        bool disabled = false;

        uint8_t *counter(const char *date, bool create) {
            const unsigned day = unsigned(date[6] - '0') * 10 + unsigned(date[7] - '0');
            if (!day || day > 31) return nullptr;
            auto *rows = months.get();
            unsigned i = count;
            while (i && memcmp(rows[i - 1].key, date, 6)) --i;
            if (!i) {
                if (!create || count == MaxMonths) return nullptr;
                i = ++count;
                rows[i - 1] = {};
                memcpy(rows[i - 1].key, date, 6);
            }
            return &rows[i - 1].left[day - 1];
        }

        bool prepare(const EdfCatalog::Status &catalog, uint32_t ordinal) {
            if (disabled || scanned == catalog.entries) return true;
            if (!months) {
                const size_t bytes = std::min(catalog.entries, MaxMonths) * sizeof(Month);
                months.reset(static_cast<Month *>(aircannect::Memory::alloc_large(bytes, false)));
            }
            const auto end = std::min<uint32_t>(scanned + LocalBudget::Limit, catalog.entries);
            if (!months || !EdfCatalog::visit_loaded(catalog.generation, [&](uint32_t i, const auto &row) {
                if (i > ordinal && row.recording_ready()) return true;
                auto *n = counter(row.therapy_day, true);
                if (!n) return false;
                if (!row.recording_ready()) *n = Incomplete;
                else if (*n != Incomplete) {
                    if (*n == Changed - 2) return false;
                    ++*n;
                }
                return true;
            }, scanned, end)) {
                months.reset();
                disabled = true;
                return true;
            }
            scanned = end;
            return false;
        }

        bool last(const EdfCatalog::Entry &row, bool fresh) {
            auto *n = counter(row.therapy_day, false);
            if (!n || !*n || *n == Incomplete) return false;
            if (fresh) *n |= Changed;
            return --*n == Changed;
        }

        void report(const char *date, uint32_t generation) {
            EdfCatalog::Status now;
            EdfCatalog::get_status(now);
            if (!now.ready || now.generation != generation) {
                months.reset();
                return;
            }
            ++completed;
            Log::logf(CAT_EXPORT, LOG_INFO, "[SMB] DATALOG day complete day=%s\n", date);
        }

        void confirm(const EdfCatalog::Entry &row, bool fresh, uint32_t generation) {
            if (!months) {
                if (fresh)
                    Log::logf(CAT_EXPORT, LOG_INFO, "[SMB] DATALOG session complete day=%s session=%s\n",
                              row.therapy_day, row.file_prefix);
            } else if (last(row, fresh)) report(row.therapy_day, generation);
        }

        void sealed(uint32_t generation, uint32_t &end, uint32_t first, uint8_t *scratch) {
            // No upload is in flight. Stage dates in the upload buffer so
            // logging happens outside the catalog lock.
            static_assert(LocalBudget::Limit * 9 <= UPLOAD_BUFFER_FALLBACK);
            auto *dates = reinterpret_cast<char *>(scratch);
            unsigned n = 0;
            const auto start = end - std::min<uint32_t>(end - first, LocalBudget::Limit);
            if (EdfCatalog::visit_loaded(generation, [&](uint32_t, const auto &row) {
                if (last(row, false)) memcpy(dates + 9 * n++, row.therapy_day, 9);
                return true;
            }, start, end)) {
                while (months && n) report(dates + 9 * --n, generation);
            } else months.reset();
            end = months ? start : first;
        }
    } days;

    ~SmbTransfer() override { release_transport(); }

    bool durable_state_pending() const override {
        return (session && files.done(1)) || (!uploading && !recordings.selected.local.empty());
    }

    bool between_operations() const override {
        return !closing && file.phase == SmbFile::Phase::Inspect;
    }

    void release_transport() override {
        receipts.clear();
        client.abort_connection();
        heap_caps_free(buffer);
        buffer = nullptr;
        connection = {};
        run.off_card = false;
    }

    bool pause() override {
        file.restart();
        return true;
    }

    Step step() override {
        error[0] = 0;
        if (closing) return buffer ? connection.disconnect(client, run) : Step::Done;
        if (!buffer) {
            buffer_size = UPLOAD_BUFFER_PSRAM;
            buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size, false));
            if (!buffer) {
                buffer_size = UPLOAD_BUFFER_FALLBACK;
                buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size));
            }
            if (!buffer) {
                copy_text(error, sizeof(error), "upload_buffer_alloc");
                return Step::Failed;
            }
        }
        if (connection.phase != SmbConnection::Phase::Ready)
            return connection.connect(client, config, run, error, sizeof(error));

        if (session) {
            if (!single && !days.prepare(catalog, remaining)) return Step::Next;
            if (!files.done(1)) {
                char name[RecordingFiles::NameSize];
                if (!files.name(entry, name)) {
                    copy_text(error, sizeof(error), "invalid_filename");
                    return Step::Failed;
                }
                RecordingFiles::path(entry.therapy_day, false, name, path, sizeof(path));
                const auto result = file.step(profile, client, path, nullptr, buffer, buffer_size, run,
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
            if (!verifying && !write_state_marker(smb_account(config), entry)) {
                copy_text(error, sizeof(error), "state_marker_write");
                return Step::Failed;
            }
            days.confirm(entry, true, catalog.generation);
            session = false;
            files = {};
            return Step::Next;
        }
        if (!remaining) {
            days.months.reset();
            if (roots && files.root()) {
                receipts.clear();
                run.sd_phase = "smb_roots";
                run.progress_step = (uint64_t(catalog.entries + 1) << 32) + files.index;
                const auto *name = files.root_path();
                if (file.phase == SmbFile::Phase::Inspect &&
                    !read_root_state(smb_account(config), name, buffer, buffer_size, root, error, sizeof(error), run))
                    return run.budget.more ? Step::Next : Step::Failed;
                if (root.exists) {
                    const auto result = file.step(profile, client, name, &root, buffer, buffer_size, run,
                                                  error, sizeof(error), &config);
                    if (result != Step::Done) return result;
                }
                ++files.index;
                file = {};
                return Step::Next;
            }
            if (!single) {
                if (strcmp(run.sd_phase, "smb_oximetry")) advance_export(run, 0, "oximetry");
                run.sd_phase = "smb_oximetry";
                if (uploading) {
                    const auto &f = recordings.selected;
                    const auto remote = "/Oximetry/" + f.relative;
                    const auto result = file.step(profile, client, f.local.c_str(), nullptr, buffer, buffer_size,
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
        if (covered) {
            days.sealed(catalog.generation, remaining, first, buffer);
            covered = remaining > first;
            return Step::Next;
        }
        const uint32_t end = remaining;
        if (!single && !verifying &&
            skip_complete_month(remaining, first, request.engine, account, catalog.generation, receipts)) {
            covered = bool(days.months);
            remaining = covered ? end : first;
            return Step::Next;
        }
        uint32_t ordinal = remaining - 1;
        entry = {};
        run.progress_step = uint64_t(single ? 1 : catalog.entries - ordinal) << 32;
        if (!storage.run([&](fs::FS &) {
            if (!single) return EdfCatalog::read(ordinal, entry);
            return EdfCatalog::lookup(request.entry.file_prefix, &entry, &ordinal) != EdfCatalog::Lookup::Unavailable;
        })) {
            copy_text(error, sizeof(error), "catalog_read");
            return Step::Failed;
        }
        advance_export(run, 0, "catalog");
        --remaining;
        if (!entry.recording_ready()) {
            ++waiting_sessions;
            return Step::Next;
        }
        if (!verifying) {
            if (state_marker_exists(smb_account(config), entry, single ? nullptr : &receipts)) {
                days.confirm(entry, false, catalog.generation);
                return Step::Next;
            }
            invalidate_backlog_entry(ordinal, request.engine);
        }
        portENTER_CRITICAL(&profile.state.mux);
        copy_text(profile.state.status.current_day, sizeof(profile.state.status.current_day), entry.therapy_day);
        portEXIT_CRITICAL(&profile.state.mux);
        publish_change();
        files = RecordingFiles::details();
        session = true;
        ++run.progress_step;
        return Step::Next;
    }

    void log_partial(uint32_t elapsed, bool interrupted) const override {
        const auto level = interrupted ? LOG_INFO : LOG_ERROR;
        const auto &status = profile.state.status;
        Log::logf(CAT_EXPORT, level, "[SMB] phase=%s elapsed=%lums seen=%u\n",
                  status.activity.phase, (unsigned long)elapsed, status.files_seen);
        aircannect::log_smb_field(level, "local", status.activity.file);
        if (!interrupted && file.phase != SmbFile::Phase::Inspect)
            aircannect::log_smb_field(level, "remote", file.remote);
        Log::logf(CAT_EXPORT, level, "[SMB] Partial days=%u uploaded=%u skipped=%u bytes=%llu\n",
                  days.completed, status.files_uploaded, status.files_skipped,
                  (unsigned long long)status.bytes_uploaded);
    }

    bool finish(bool success) override {
        auto &status = profile.state.status;
        const auto &engine = *engine_adapter(request.engine);
        if (!success) client.abort_connection();
        if (!success || run_interrupted(run)) {
            if (run_interrupted(run)) engine.set_state(State::Idle);
            else engine.set_state(State::Error, error[0] ? error : "smb_sync_failed");
            return false;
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
            if (!epoch || !verification_stamp(profile.state.verification, config, request.config_revision, epoch)) {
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
            profile.state.roots_pending = 0;
            profile.state.roots_cached = completed.known;
            profile.state.roots_endpoint = endpoint_hash(config);
            profile.state.roots_catalog_generation = catalog.generation;
        }
        publish_change();
        return true;
    }
};

bool start_smb(const SmbProfile &profile, TransferSlot &slot) {
    auto &status = profile.state.status;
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
    SmbConfig config = {};
    if (!snapshot_smb_config(profile, config, run.config_revision, error, sizeof(error))) {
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

    slot.cursor.reset(new (std::nothrow) SmbTransfer(profile, slot, catalog, files_revision, config));
    if (slot.cursor) return true;
    engine.set_state(State::Error, "upload_buffer_alloc");
    return false;
}

struct SmbCheck final : ConnectionCheck {
    const SmbProfile &profile;
    SmbCheck(const SmbProfile &owner, RunContext &ctx) : ConnectionCheck(ctx), profile(owner) {}

    SmbConfig config{};
    StorageSmbClient client;
    SmbConnection connection;
    bool checked = false;

    Step step() override {
        if (connection.phase == SmbConnection::Phase::Start &&
            !snapshot_smb_config(profile, config, run.config_revision, error, sizeof(error), false)) return Step::Failed;
        if (checked) return connection.disconnect(client, run);
        if (connection.phase != SmbConnection::Phase::Ready)
            return connection.connect(client, config, run, error, sizeof(error));
        char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
        StorageSmbRemoteStat stat{};
        if (!client.make_remote_path("/", remote, sizeof(remote))) return Step::Failed;
        const auto result = smb_request(run, [&] {
            return client.step_stat(remote, stat, error, sizeof(error), &run.operation);
        });
        if (result == StorageSmbOperationResult::Waiting) return Step::Next;
        if (result == StorageSmbOperationResult::Error) return Step::Failed;
        if (!stat.exists || !stat.directory) {
            copy_text(error, sizeof(error), "directory_missing");
            return Step::Failed;
        }
        checked = true;
        return Step::Next;
    }
};

ConnectionCheck *check_smb(const SmbProfile &profile, RunContext &run) {
    return new (std::nothrow) SmbCheck(profile, run);
}

static bool smb_transport_failure(const char *error) {
    for (const char *prefix : {"dns_", "connect:", "poll:", "service:", "socket_"})
        if (!strncmp(error, prefix, strlen(prefix))) return true;
    return !strcmp(error, "smb_transport") || !strcmp(error, "operation_timeout") || !strcmp(error, "not_connected") ||
           !strcmp(error, "host_not_resolved");
}

uint32_t smb_retry_delay(const char *error, uint8_t attempt) {
    return smb_transport_failure(error) ? export_retry_delay(attempt) : 0;
}

void SmbInventory::invalidate_files() {
    profile.state.roots_cached = false;
    profile.state.verification = {};
}

bool SmbInventory::configure() {
    SmbConfig config{};
    if (!snapshot_smb_config(profile, config, total.config_revision, total.error, sizeof(total.error), false)) return false;
    account = endpoint_hash(config);
    if (!config.daily_verify) profile.state.verification = {};
    else if (!verification_stamp(profile.state.verification, config, total.config_revision))
        Log::logf(CAT_EXPORT, LOG_WARN, "[SMB] Could not read last verification time\n");
    return true;
}

Receipt SmbInventory::inspect(const EdfCatalog::Entry &entry) {
    return state_marker_exists({engine.id, account}, entry, &monthly_rows()) ? Receipt::Complete : Receipt::Recording;
}

bool SmbInventory::roots(RunContext &run, int &identification_crc) {
    auto &state = profile.state;
    if (state.roots_cached && state.roots_endpoint == account && state.roots_catalog_generation == total.catalog_generation)
        return true;
    run.sd_phase = "smb_roots";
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

void SmbInventory::finish(RunContext &run, int &identification_crc) {
    if (std::holds_alternative<RootFileState>(work)) {
        if (!roots(run, identification_crc)) return;
        work.emplace<OxiExport::SmbListings>();
    }
    run.sd_phase = "smb_oximetry";
    auto &listings = std::get<OxiExport::SmbListings>(work);
    if (!walk_smb_recordings(engine.id, account, true, [](const OxiExport::File &) { return true; },
                             run, total.error, sizeof(total.error), supplement_files, &cursor, &listings)) {
        if (!run.budget.more && !run.storage_yielded) fail("oximetry_inventory");
        return;
    }
    cursor = {};
    total.files += profile.state.roots_pending + supplement_files;
}

}  // namespace ExportSync::Worker

#endif

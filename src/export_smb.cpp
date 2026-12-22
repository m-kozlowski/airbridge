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

using aircannect::StorageSmbClient;
using aircannect::StorageSmbOperationResult;
using aircannect::StorageSmbRemoteStat;

constexpr size_t UPLOAD_BUFFER_PSRAM = 16 * 1024;
constexpr size_t UPLOAD_BUFFER_FALLBACK = 4 * 1024;

constexpr uint32_t DNS_TIMEOUT_MS = 15000;

static const char *const SESSION_SUFFIXES[] = {"BRP", "PLD", "SAD", "EVE", "CSL"};
static const char *const ROOT_FILES[] = {"/Identification.tgt", "/Identification.crc", "/STR.edf"};

Status smb_status = {true, State::Disabled};
portMUX_TYPE smb_status_mux = portMUX_INITIALIZER_UNLOCKED;

static bool roots_cached = false;
static uint32_t roots_pending = 0;
static uint32_t roots_endpoint = 0;
static uint32_t roots_catalog_generation = 0;

struct SmbRequestScope {
    RunContext &run;
    explicit SmbRequestScope(RunContext &context) : run(context) {
        export_storage_access(&run, false);
    }
    ~SmbRequestScope() { export_storage_access(&run, true); }
};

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
            if (input) input->close();
            if (!resume_export_storage(run.request, run)) {
                copy_text(error, error_size, "preempted");
                return false;
            }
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

static bool wait_resolve(StorageSmbClient &client, RunContext &run,
                         char *error, size_t error_size) {
    advance_export(run, 0, "resolve");
    SmbRequestScope request_scope(run);
    const uint32_t started = millis();
    while (true) {
        const auto stop = run.operation.stop_reason(millis());
        if (stop != aircannect::BackgroundOperationStop::None) {
            copy_text(error, error_size, aircannect::background_operation_stop_error(stop));
            return false;
        }
        const StorageSmbOperationResult result =
            client.resolve_host(error, error_size);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        if (static_cast<uint32_t>(millis() - started) >= DNS_TIMEOUT_MS) {
            copy_text(error, error_size, "dns_timeout");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_connect(StorageSmbClient &client, RunContext &run,
                         char *error, size_t error_size) {
    advance_export(run, 0, "connect");
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result =
            client.step_connect(error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_ensure_directory(StorageSmbClient &client,
                                  const char *path, RunContext &run,
                                  char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    if (!path || !path[0]) return true;
    while (true) {
        const StorageSmbOperationResult result = client.step_ensure_directory(
            path, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_stat(StorageSmbClient &client, const char *path,
                      StorageSmbRemoteStat &stat, RunContext &run,
                      char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result =
            client.step_stat(path, stat, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_open(StorageSmbClient &client, const char *path,
                      RunContext &run, char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result = client.step_open_writer(
            path, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_write(StorageSmbClient &client, const uint8_t *data,
                       size_t size, RunContext &run,
                       char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        size_t written = 0;
        const StorageSmbOperationResult result = client.step_write(
            data, size, written, error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready)
            return written == size;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wait_close(StorageSmbClient &client, RunContext &run,
                       char *error, size_t error_size) {
    SmbRequestScope request_scope(run);
    while (true) {
        const StorageSmbOperationResult result = client.step_close_writer(
            error, error_size, &run.operation);
        if (result == StorageSmbOperationResult::Ready) return true;
        if (result == StorageSmbOperationResult::Error) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void disconnect(StorageSmbClient &client, RunContext &run) {
    // Cleanup may be interrupted too, but cannot change the transfer's outcome.
    SmbRequestScope request_scope(run);
    RunContext cleanup = run;
    cleanup.operation.ctx = &cleanup;
    for (uint16_t i = 0; i < 200; i++) {
        const StorageSmbOperationResult result =
            client.step_disconnect(&cleanup.operation);
        if (result != StorageSmbOperationResult::Waiting) return;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    client.abort_connection();
}

static void note_seen() {
    portENTER_CRITICAL(&smb_status_mux);
    smb_status.files_seen++;
    portEXIT_CRITICAL(&smb_status_mux);
    publish_change();
}

static void note_skipped() {
    portENTER_CRITICAL(&smb_status_mux);
    smb_status.files_skipped++;
    portEXIT_CRITICAL(&smb_status_mux);
    publish_change();
}

static void note_uploaded(uint64_t bytes) {
    portENTER_CRITICAL(&smb_status_mux);
    smb_status.files_uploaded++;
    smb_status.bytes_uploaded += bytes;
    portEXIT_CRITICAL(&smb_status_mux);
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

static bool state_marker_path(const SmbConfig &config,
                              const char *name,
                              char *directory, size_t directory_size,
                              char *path, size_t path_size) {
    const uint32_t hash = endpoint_hash(config);
    const int dir_len = snprintf(directory, directory_size,
                                 "/airbridge/smb_%08lx",
                                 static_cast<unsigned long>(hash));
    const int path_len = snprintf(path, path_size, "%s/%s.done",
                                  directory, name);
    return dir_len > 0 && static_cast<size_t>(dir_len) < directory_size &&
           path_len > 0 && static_cast<size_t>(path_len) < path_size;
}

static bool write_smb_marker(const char *, const char *path,
                             const uint8_t *marker, size_t marker_size) {
    return ExportRecords::write(storage, path, marker, marker_size);
}

static bool write_state_marker(const SmbConfig &config,
                               const EdfCatalog::Entry &entry) {
    char directory[48];
    char path[80];
    if (!state_marker_path(config, entry.file_prefix, directory, sizeof(directory),
                           path, sizeof(path))) return false;
    uint8_t marker[12] = {'A', 'B', 'S', 'M', 1, entry.flags, 0, 0};
    SdStorage::put_le32(marker + 8, entry.finalized_epoch);
    return write_smb_marker(directory, path, marker, sizeof(marker));
}

static bool state_marker_exists(const SmbConfig &config,
                                const EdfCatalog::Entry &entry,
                                ExportRecords::SessionReceipts *receipts = nullptr) {
    char directory[48];
    char path[80];
    if (!state_marker_path(config, entry.file_prefix, directory, sizeof(directory),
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

struct RootFileState {
    bool exists = false;
    bool confirmed = false;
    char directory[48];
    char path[80];
    uint8_t marker[20] = {'A', 'B', 'S', 'R', 1};
    uint32_t files_revision = 0, catalog_revision = 0;
    SdStorage::Session source;
};

static bool read_root_state(const SmbConfig &config, const char *path,
                             uint8_t *buffer, size_t buffer_size,
                             RootFileState &out, char *error, size_t error_size,
                             RunContext &run) {
    advance_export(run, 0, "root_inventory", path);
    for (;;) {
        SmbSource source{path, true};
        bool changed = false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) continue;
        out.confirmed = false;
        if (!state_marker_path(config, path + 1, out.directory, sizeof(out.directory),
                               out.path, sizeof(out.path))) return false;
        SdStorage::Reader input;
        out.exists = input.open(storage, path);
        if (!out.exists) {
            if (input.missing() && source.token.valid()) return true;
            snprintf(error, error_size, "local_open:%s", path);
            return false;
        }
        const uint64_t size = input.size();
        source.size = size;
        uint32_t crc = crc32_ieee_initial();
        for (uint64_t remaining = size; remaining;) {
            if (!source.checkpoint(run, &input, changed, error, error_size)) return false;
            if (changed) break;
            const size_t wanted = remaining < buffer_size ? remaining : buffer_size;
            if (input.read(buffer, wanted) != wanted) {
                copy_text(error, error_size, "local_read_short");
                return false;
            }
            crc = crc32_ieee_update(crc, buffer, wanted);
            remaining -= wanted;
            source.offset += wanted;
            advance_export(run, size - remaining, "root_inventory", path);
        }
        input.close();
        if (changed) continue;
        SdStorage::put_le32(out.marker + 8, static_cast<uint32_t>(size));
        SdStorage::put_le32(out.marker + 12, static_cast<uint32_t>(size >> 32));
        SdStorage::put_le32(out.marker + 16, crc32_ieee_finish(crc));

        uint8_t saved[sizeof(out.marker)]; size_t saved_size = 0;
        out.confirmed = ExportRecords::read(storage, out.path, saved, sizeof(saved), saved_size) == ExportRecords::State::Ready &&
            saved_size == sizeof(saved) && !memcmp(saved, out.marker, sizeof(saved));
        out.files_revision = source.files;
        out.catalog_revision = source.catalog;
        out.source = source.token;
        return source.token.valid();
    }
}

static bool sync_smb_file(StorageSmbClient &client, const char *local_path,
                          const RootFileState *root, uint8_t *buffer,
                          size_t buffer_size, RunContext &run,
                          char *error, size_t error_size, const SmbConfig *config = nullptr,
                          const char *archive_path = nullptr, bool optional_crc = false) {
    bool counted = false;
    if (root && !root->source.valid()) {
        copy_text(error, error_size, "source_changed");
        return false;
    }
    RootFileState refreshed;
    bool rewrite = false;
    for (;;) {
        const auto scope = archive_path ? SdStorage::FileScope::OximetryExport : SdStorage::FileScope::Export;
        SmbSource source{local_path, root != nullptr, scope};
        bool changed = false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (root && (rewrite || root->files_revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
                     root->catalog_revision != EdfCatalog::revision())) {
            if (!config) { copy_text(error, error_size, "source_changed"); return false; }
            if (!read_root_state(*config, local_path, buffer, buffer_size, refreshed,
                                 error, error_size, run)) return false;
            root = &refreshed;
            rewrite = false;
            if (!root->exists) return true;
        }
        source = SmbSource{local_path, root != nullptr, scope};
        advance_export(run, 0, "file_inventory", local_path);
        SdStorage::Reader input;
        if (!input.open(storage, local_path)) {
            if (optional_crc && input.missing() && source.token.valid()) return true;
            snprintf(error, error_size, "local_open:%s", local_path);
            return false;
        }
        if (!counted) {
            note_seen();
            counted = true;
        }
        const uint64_t local_size = input.size();
        source.size = local_size;
        char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
        if (!client.make_remote_path(archive_path ? archive_path : local_path, remote, sizeof(remote))) {
            input.close();
            copy_text(error, error_size, "remote_path_too_long");
            return false;
        }

        input.close();
        StorageSmbRemoteStat remote_stat;
        if (!wait_stat(client, remote, remote_stat, run, error, error_size)) return false;
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) continue;
        if (!rewrite && !archive_path && (!root || root->confirmed) && remote_stat.exists && !remote_stat.directory &&
            remote_stat.size == local_size) {
            note_skipped();
            advance_export(run, UINT64_MAX, "file_complete");
            return true;
        }

        char parent[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
        copy_text(parent, sizeof(parent), remote);
        char *slash = strrchr(parent, '/');
        if (slash) {
            *slash = 0;
            if (!wait_ensure_directory(client, parent, run, error, error_size)) return false;
        }
        // A failed overwrite must not leave confirmation of the previous contents.
        if (root) roots_cached = false;
        if (root && !ExportRecords::erase(storage, root->path)) {
            copy_text(error, error_size, "state_marker_remove");
            return false;
        }
        advance_export(run, 0, "upload", local_path);
        if (!wait_open(client, remote, run, error, error_size)) return false;

        uint64_t sent = 0;
        bool success = true;
        while (sent < local_size) {
            if (!source.checkpoint(run, &input, changed, error, error_size)) {
                success = false;
                break;
            }
            if (changed) break;
            const size_t remaining = static_cast<size_t>(local_size - sent);
            const size_t wanted = min(buffer_size, remaining);
            const size_t read = input.read(buffer, wanted);
            input.close();
            if (read != wanted ||
                !wait_write(client, buffer, read, run, error, error_size)) {
                if (read != wanted) copy_text(error, error_size, "local_read_short");
                success = false;
                break;
            }
            sent += read;
            source.offset = sent;
            run.operation.note_progress(millis());
            advance_export(run, sent, "upload", local_path);
            taskYIELD();
        }
        input.close();
        if (changed && success) {
            if (!wait_close(client, run, error, error_size)) return false;
            rewrite = true;
            continue;
        }
        if (success) success = wait_close(client, run, error, error_size);
        if (!success) {
            SmbRequestScope request_scope(run);
            client.abort_connection();
            return false;
        }

        if (!wait_stat(client, remote, remote_stat, run, error, error_size)) return false;
        if (!remote_stat.exists || remote_stat.directory || remote_stat.size != local_size) {
            copy_text(error, error_size, "remote_verify_failed");
            return false;
        }
        if (!source.checkpoint(run, nullptr, changed, error, error_size)) return false;
        if (changed) {
            rewrite = true;
            continue;
        }
        note_uploaded(sent);
        if (root && !write_smb_marker(root->directory, root->path,
                                      root->marker, sizeof(root->marker))) {
            copy_text(error, error_size, "state_marker_write");
            return false;
        }
        Log::logf(CAT_EXPORT, LOG_DEBUG,
                  "[SMB] uploaded %s bytes=%llu\n", local_path,
                  static_cast<unsigned long long>(sent));
        advance_export(run, UINT64_MAX, "file_complete");
        return true;
    }
}

static bool sync_session_files(StorageSmbClient &client,
                               const EdfCatalog::Entry &entry,
                               uint8_t *buffer, size_t buffer_size,
                               RunContext &run,
                               char *error, size_t error_size) {
    char path[128];
    for (const char *suffix : SESSION_SUFFIXES) {
        ++run.progress_step;
        snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.edf",
                 entry.therapy_day, entry.file_prefix, suffix);
        if (!sync_smb_file(client, path, nullptr, buffer, buffer_size,
                           run, error, error_size)) return false;
        snprintf(path, sizeof(path), "/DATALOG/%s/%s_%s.crc",
                 entry.therapy_day, entry.file_prefix, suffix);
        ++run.progress_step;
        if (!sync_smb_file(client, path, nullptr, buffer, buffer_size,
                           run, error, error_size, nullptr, nullptr, true)) return false;
    }
    return true;
}

static bool sync_root_files(StorageSmbClient &client, const SmbConfig &config,
                            uint8_t *buffer, size_t buffer_size,
                            RunContext &run,
                            char *error, size_t error_size) {
    for (const char *path : ROOT_FILES) {
        ++run.progress_step;
        RootFileState state;
        if (!read_root_state(config, path, buffer, buffer_size, state, error, error_size, run))
            return false;
        ++run.progress_step;
        if (!state.exists) continue;
        if (!sync_smb_file(client, path, &state, buffer, buffer_size,
                           run, error, error_size, &config)) return false;
    }
    return true;
}

static bool snapshot_smb_config(SmbConfig &out,
                                uint32_t revision, char *error, size_t error_size, bool require_enabled = true) {
    Config::Guard guard;
    if (revision != Config::revision(Config::Section::Smb)) {
        copy_text(error, error_size, "configuration_changed");
        return false;
    }
    const AirBridgeConfig &config = Config::get();
    if (require_enabled && !config.smb_enabled) return false;
    if (config.smb_endpoint.isEmpty()) {
        copy_text(error, error_size, "endpoint_missing");
        return false;
    }
    if (config.smb_endpoint.length() >= sizeof(out.endpoint) ||
        config.smb_user.length() >= sizeof(out.user) ||
        config.smb_password.length() >= sizeof(out.password)) {
        copy_text(error, error_size, "configuration_too_long");
        return false;
    }
    copy_text(out.endpoint, sizeof(out.endpoint), config.smb_endpoint.c_str());
    copy_text(out.user, sizeof(out.user), config.smb_user.c_str());
    copy_text(out.password, sizeof(out.password), config.smb_password.c_str());
    return true;
}

template<class Visit>
static bool walk_smb_recordings(uint32_t endpoint, bool count_only, Visit visit, RunContext &run,
                                char *error, size_t error_size, uint32_t &pending) {
    const auto account = ox_account(Engine::Smb, endpoint);
    for (;;) {
        const auto scope = SdStorage::FileScope::OximetryExport;
        const uint32_t files = SdStorage::files_revision(scope);
        bool stale = false;
        const auto current = [&] {
            stale = files != SdStorage::files_revision(scope);
            return !stale;
        };
        const auto stop = [&] {
            SmbSource checkpoint{nullptr, false, scope};
            bool changed;
            return !checkpoint.checkpoint(run, nullptr, changed, error, error_size) || !current();
        };
        pending = 0;
        if (OxiExport::walk_smb(storage, account, count_only, [&](const OxiExport::File &file) {
            if (!visit(file) || !current()) return false;
            ++pending;
            return true;
        }, stop)) return true;
        if (!stale || !storage.valid() || run_interrupted(run)) return false;
        // Re-list changed recordings, not the CPAP files or the NAS connection.
    }
}

static bool smb_oximetry(const SmbConfig &config, StorageSmbClient &client, uint8_t *buffer,
                         size_t capacity, RunContext &run, char *error, size_t error_size) {
    uint32_t pending;
    return walk_smb_recordings(endpoint_hash(config), false,
        [&](const OxiExport::File &f) {
            const auto remote = "/Oximetry/" + f.relative;
            return sync_smb_file(client, f.local.c_str(), nullptr, buffer, capacity, run,
                                 error, error_size, nullptr, remote.c_str());
        }, run, error, error_size, pending);
}

struct SmbTransfer final : TransferSteps {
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
    const bool single = request.kind == RequestKind::PostTherapy;
    bool roots = request.kind != RequestKind::Oximetry;
    uint32_t remaining = !roots ? 0 : single ? unsigned(request.entry.file_prefix[0] != 0) : catalog.entries;
    const uint32_t account = endpoint_hash(config);

    SmbTransfer(TransferSlot &slot, const EdfCatalog::Status &index, uint32_t revision,
                     const SmbConfig &settings)
        : request(slot.request), run(slot.context), catalog(index), files_revision(revision),
          config(settings) { run.sd_phase = "sessions"; }

    ~SmbTransfer() override { heap_caps_free(buffer); }

    void release_transport() override { client.abort_connection(); }

    bool pause() override {
        heap_caps_free(buffer);
        buffer = nullptr;
        receipts.clear();
        return true;
    }

    bool connect() {
        buffer_size = UPLOAD_BUFFER_PSRAM;
        buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size, false));
        if (!buffer) {
            buffer_size = UPLOAD_BUFFER_FALLBACK;
            buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(buffer_size));
        }
        if (!buffer) {
            copy_text(error, sizeof(error), "upload_buffer_alloc");
            return false;
        }
        if (!client.configure(config.endpoint, config.user, config.password, error, sizeof(error)) ||
            !wait_resolve(client, run, error, sizeof(error)) ||
            !wait_connect(client, run, error, sizeof(error))) return false;
        run.operation.note_progress(millis());
        return true;
    }

    Step step() override {
        error[0] = 0;
        if (!buffer && !connect()) return Step::Failed;
        if (!remaining) {
            if (roots) {
                receipts.clear();
                run.sd_phase = "smb_roots";
                run.progress_step = uint64_t(catalog.entries + 1) << 32;
                if (!sync_root_files(client, config, buffer, buffer_size, run, error, sizeof(error)))
                    return Step::Failed;
                roots = false;
                return single ? Step::Done : Step::Next;
            }
            run.sd_phase = "smb_oximetry";
            return smb_oximetry(config, client, buffer, buffer_size, run, error, sizeof(error))
                ? Step::Done : Step::Failed;
        }
        if (!single && skip_complete_month(remaining, first, request.engine, account, catalog.generation, receipts)) {
            --remaining;
            return Step::Next;
        }
        uint32_t ordinal = remaining - 1;
        EdfCatalog::Entry entry = {};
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
        if (state_marker_exists(config, entry, single ? nullptr : &receipts)) return Step::Next;
        invalidate_backlog_entry(ordinal, request.engine);
        portENTER_CRITICAL(&smb_status_mux);
        copy_text(smb_status.current_day, sizeof(smb_status.current_day), entry.therapy_day);
        portEXIT_CRITICAL(&smb_status_mux);
        publish_change();
        if (!sync_session_files(client, entry, buffer, buffer_size, run, error, sizeof(error))) {
            if (run.storage_yielded) ++remaining;
            return Step::Failed;
        }
        if (files_revision != SdStorage::files_revision(SdStorage::FileScope::Export)) {
            copy_text(error, sizeof(error), "source_changed");
            return Step::Failed;
        }
        if (!write_state_marker(config, entry)) {
            copy_text(error, sizeof(error), "state_marker_write");
            return Step::Failed;
        }
        return Step::Next;
    }

    bool finish(bool success) override {
        const auto &engine = *engine_adapter(request.engine);
        if (client.connected()) disconnect(client, run);
        else client.abort_connection();
        if (!success || run_interrupted(run)) {
            if (run_interrupted(run)) engine.set_state(State::Idle);
            else engine.set_state(State::Error, error[0] ? error : "smb_sync_failed");
            return false;
        }

        const Backlog completed = request.kind == RequestKind::Oximetry || request.kind == RequestKind::PostTherapy ? Backlog{} :
            completed_backlog(request.engine, run, catalog, files_revision, waiting_sessions);
        const uint32_t epoch = static_cast<uint32_t>(time(nullptr));
        portENTER_CRITICAL(&smb_status_mux);
        smb_status.last_sync_epoch = epoch;
        smb_status.current_day[0] = 0;
        smb_status.backlog = completed;
        capture_run_outcome(smb_status.last_run, smb_status, true, epoch);
        __atomic_store_n(&smb_status.state, State::Idle, __ATOMIC_RELEASE);
        smb_status.last_error[0] = 0;
        portEXIT_CRITICAL(&smb_status_mux);
        if (request.kind != RequestKind::Oximetry) {
            roots_pending = 0;
            roots_cached = completed.known;
            roots_endpoint = endpoint_hash(config);
            roots_catalog_generation = catalog.generation;
        }
        publish_change();
        return true;
    }
};

bool start_smb(TransferSlot &slot) {
    const auto &request = slot.request;
    auto &run = slot.context;
    const auto &engine = *engine_adapter(request.engine);
    portENTER_CRITICAL(&smb_status_mux);
    smb_status.files_seen = 0;
    smb_status.files_uploaded = 0;
    smb_status.files_skipped = 0;
    smb_status.bytes_uploaded = 0;
    copy_text(smb_status.current_day, sizeof(smb_status.current_day),
              request.kind == RequestKind::PostTherapy
                  ? request.entry.therapy_day : "");
    portEXIT_CRITICAL(&smb_status_mux);
    publish_change();

    char error[64] = {};
    SmbConfig config = {};
    if (!snapshot_smb_config(config, run.config_revision, error, sizeof(error))) {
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

    slot.cursor.reset(new (std::nothrow) SmbTransfer(slot, catalog, files_revision, config));
    if (slot.cursor) return true;
    engine.set_state(State::Error, "upload_buffer_alloc");
    return false;
}

bool check_smb(RunContext &run, char *error, size_t error_size) {
    SmbConfig config = {};
    StorageSmbClient client;
    char remote[aircannect::AC_STORAGE_SMB_REMOTE_PATH_MAX];
    StorageSmbRemoteStat stat;
    bool success = snapshot_smb_config(config, run.config_revision, error, error_size, false) &&
        client.configure(config.endpoint, config.user, config.password, error, error_size) &&
        wait_resolve(client, run, error, error_size) &&
        wait_connect(client, run, error, error_size) &&
        client.make_remote_path("/", remote, sizeof(remote)) &&
        wait_stat(client, remote, stat, run, error, error_size);
    if (success && (!stat.exists || !stat.directory)) {
        success = false;
        copy_text(error, error_size, "directory_missing");
    }
    if (client.connected()) disconnect(client, run);
    else client.abort_connection();
    return success;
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
    roots_cached = false;
}

bool SmbInventory::configure() {
    if (!snapshot_smb_config(config, total.config_revision, total.error, sizeof(total.error), false)) return false;
    account = endpoint_hash(config);
    return true;
}

Receipt SmbInventory::inspect(const EdfCatalog::Entry &entry) {
    return state_marker_exists(config, entry, &receipts) ? Receipt::Complete : Receipt::Recording;
}

bool SmbInventory::roots(RunContext &run, int &identification_crc) {
    if (roots_cached && roots_endpoint == account && roots_catalog_generation == total.catalog_generation)
        return true;
    run.sd_phase = "smb_roots";
    auto *buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!buffer) {
        fail("backlog_alloc");
        return false;
    }
    uint32_t pending = 0;
    for (const char *path : ROOT_FILES) {
        RootFileState state{};
        total.known = read_root_state(config, path, buffer, SdStorage::READ_CHUNK_BYTES,
                                      state, total.error, sizeof(total.error), run);
        if (!total.known) break;
        if (!strcmp(path, "/Identification.crc")) identification_crc = state.exists;
        if (state.exists && !state.confirmed) ++pending;
    }
    aircannect::Memory::free(buffer);
    roots_cached = total.known && !run_interrupted(run);
    if (roots_cached) {
        roots_pending = pending;
        roots_endpoint = account;
        roots_catalog_generation = total.catalog_generation;
    }
    return roots_cached;
}

void SmbInventory::finish(RunContext &run, int &identification_crc) {
    if (!roots(run, identification_crc)) return;
    total.files += roots_pending;
    run.sd_phase = "smb_oximetry";
    if (!walk_smb_recordings(account, true, [](const OxiExport::File &) { return true; },
                             run, total.error, sizeof(total.error), oximetry_files))
        fail("oximetry_inventory");
    total.files += oximetry_files;
}

}  // namespace ExportSync::Worker

#endif

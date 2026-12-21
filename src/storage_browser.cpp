#include "storage_browser.h"
#include "resmed_firmware_repository.h"
#include "board.h"

#if AB_STORAGE_HAS_SDCARD
#include <Arduino.h>
#include <FS.h>
#include <algorithm>
#include <atomic>
#include <new>
#include <string.h>
#include <strings.h>
#include <time.h>
#include "crc.h"
#include "json_util.h"
#include "large_text_buffer.h"
#include "memory_manager.h"
#include "report_artifact.h"
#include "sd_storage.h"
#include "debug_log.h"
#include "export_sync.h"
#include "airsense_state.h"

namespace StorageBrowser {
namespace {
using aircannect::Memory::free;
constexpr size_t RING_BYTES = 16 * 1024;
constexpr size_t INTERNAL_RING_BYTES = 4096;
constexpr size_t INTERNAL_COPY_BYTES = 1024;
static_assert(SdStorage::READ_CHUNK_BYTES <= UINT16_MAX, "ZIP stored block length");
static_assert(INTERNAL_COPY_BYTES <= UINT16_MAX, "internal ZIP block length");
constexpr uint32_t CONSUMER_TIMEOUT_MS = 30000;
constexpr unsigned MAX_ACTIVE_READS = 2;
constexpr unsigned MAX_PENDING_READS = 4;
class Job;
std::atomic<unsigned> active_operations{0}, downloads{0};
std::atomic<Released> wake_after_download{nullptr};
std::shared_ptr<Job> pending_reads[MAX_PENDING_READS];
unsigned pending_count = 0;
bool exclusive_operation = false, dispatching = false;
portMUX_TYPE admission_mux = portMUX_INITIALIZER_UNLOCKED;
MutationStatus mutation = {};
portMUX_TYPE mutation_mux = portMUX_INITIALIZER_UNLOCKED;

void release_slot();
void cancel_pending(Job *job);

bool mutating(Kind kind) { return kind == Kind::Rename || kind == Kind::Delete; }

const char *kind_name(Kind kind) {
    switch (kind) {
    case Kind::List: return "list";
    case Kind::File: return "file";
    case Kind::Archive: return "zip";
    case Kind::Rename: return "rename";
    case Kind::Delete: return "delete";
    case Kind::Immutable: return "artifact";
    }
    return "unknown";
}

using SdStorage::valid_path;
using SdStorage::valid_write_path;

bool child_path(const char *parent, const char *name, size_t length, char (&out)[256]) {
    if (!length || memchr(name, '/', length) || memchr(name, '\n', length)) return false;
    const int written = snprintf(out, sizeof(out), "%s%s%.*s", parent,
        strcmp(parent, "/") ? "/" : "", int(length), name);
    return written > 0 && size_t(written) < sizeof(out) && valid_path(out);
}

bool rename_target(const Request &request, char (&out)[256]) {
    char parent[256];
    strcpy(parent, request.path);
    char *slash = strrchr(parent, '/');
    if (!slash || !slash[1]) return false;
    if (slash == parent) slash[1] = 0;
    else *slash = 0;
    const char *name = request.selection;
    const int written = name[0] == '/'
        ? snprintf(out, sizeof(out), "%s", name)
        : snprintf(out, sizeof(out), "%s%s%s", parent, strcmp(parent, "/") ? "/" : "", name);
    if (written <= 0 || size_t(written) >= sizeof(out) || !valid_write_path(out))
        return false;
    // FAT paths are case-insensitive: moving a directory into itself is invalid.
    const size_t source_length = strlen(request.path);
    return strncasecmp(out, request.path, source_length) ||
           (out[source_length] && out[source_length] != '/');
}

bool valid_request(const Request &request) {
    if (!memchr(request.path, 0, sizeof(request.path)) || !valid_path(request.path) ||
        !memchr(request.selection, 0, sizeof(request.selection))) return false;
    if (request.firmware_repository && (request.kind != Kind::List ||
        !ResmedFirmwareRepository::valid_directory(request.path))) return false;
    if (request.range_count > 8 || (request.kind != Kind::Immutable && request.range_count)) return false;
    if (request.kind == Kind::Immutable && request.level && request.range_count) return false;
    uint64_t bytes = 0;
    for (unsigned i = 0; i < request.range_count; ++i) {
        const auto &range = request.ranges[i];
        if (range.last < range.first || (i && range.first <= request.ranges[i - 1].last)) return false;
        bytes += uint64_t(range.last) - range.first + 1;
    }
    if (bytes > 256 * 1024) return false;
    char path[256];
    if (request.kind == Kind::Rename) return rename_target(request, path);
    if (request.kind == Kind::Delete && !strcmp(request.path, "/") && !*request.selection)
        return false;
    const char *name = request.selection;
    while (*name) {
        const char *end = strchr(name, '\n');
        const size_t length = end ? size_t(end - name) : strlen(name);
        if (!child_path(request.path, name, length, path) || (end && !end[1])) return false;
        name = end ? end + 1 : name + length;
    }
    return true;
}

struct ZipEntry {
    char path[256];
    uint32_t size;
    uint32_t crc;
    uint32_t offset;
    uint32_t modified;
    bool directory;
};

class Job final : public Transfer {
public:
    Request request = {};
    Ready ready;
    ListSink listing;
    Released released = nullptr;
    Resolve resolve = nullptr;
    SdStorage::Session session;
    SdStorage::Reader input;
    uint8_t *ring = nullptr;
    size_t capacity = 0;
    uint8_t *copy_buffer = nullptr;
    std::atomic<uint32_t> produced{0}, consumed{0};
    std::atomic<bool> cancelled{false}, done{false}, error{false};
    // Both flags share the existing ownership byte on the 2 MiB boards.
    bool registered : 1;
    bool downloading : 1;
    uint32_t started_ms = millis();
    const char *failure = nullptr;
    log_level_t failure_level = LOG_WARN;
    char failure_context[256] = {};
    ZipEntry *entries = nullptr;
    uint16_t entry_count = 0, entry_capacity = 0;
    uint16_t selected_count = 0, copy_capacity = 0;
    uint64_t representation = 0;
    uint64_t representation_size() const override { return representation; }

    Job() : registered(false), downloading(false) {}
    ~Job() override {
        // Releasing an HTTP response also happens on success. Only unread
        // producer output proves that its consumer stopped early.
        if (done.load() && !error.load() && produced.load() != consumed.load())
            report(LOG_DEBUG, "response_released_early");
        free(entries);
        free(ring);
        free(copy_buffer);
        if (registered) release_slot();
    }

    bool failed() const override { return error.load(); }
    bool finished() const override { return done.load() && produced.load() == consumed.load(); }
    void cancel() override {
        cancelled.store(true);
        cancel_pending(this);
    }

    void release_owner() {
        if (downloading) {
            downloading = false;
            if (downloads.fetch_sub(1) == 1) {
                if (const auto wake = wake_after_download.load()) wake();
            }
        }
        const auto notify = released;
        released = nullptr;
        if (notify) notify();
    }

    void report(log_level_t level, const char *result) const {
        Log::logf(CAT_STORAGE, level, "%s %s made=%u out=%u ms=%u %s%s\n",
            kind_name(request.kind), result, unsigned(produced.load()),
            unsigned(consumed.load()), unsigned(uint32_t(millis() - started_ms)),
            *failure_context ? "" : "path=", *failure_context ? failure_context : request.path);
    }

    bool fail(const char *reason, const char *path = nullptr, uint64_t offset = 0,
              size_t expected = 0, size_t actual = 0, const SdStorage::Reader::ReadStatus *read = nullptr) {
        if (!failure) {
            failure = reason;
            if (cancelled.load()) {
                failure = "cancelled";
                failure_level = LOG_DEBUG;
            } else if (!session.valid()) {
                failure = "storage_revoked";
                failure_level = LOG_DEBUG;
            }
            size_t prefix = 0;
            if (expected && failure_level == LOG_WARN) {
                prefix = snprintf(failure_context, sizeof(failure_context), "offset=%llu expected=%u read=%u ",
                                  (unsigned long long)offset, unsigned(expected), unsigned(actual));
                if (read && read->fat_result >= 0)
                    prefix += snprintf(failure_context + prefix, sizeof(failure_context) - prefix,
                                       "fr=%d eof=%u ", read->fat_result, unsigned(read->eof));
            }
            prefix += snprintf(failure_context + prefix, sizeof(failure_context) - prefix, "path=");
            const size_t room = sizeof(failure_context) - prefix;
            snprintf(failure_context + prefix, room, "%.*s", int(room - 1), path ? path : request.path);
        }
        return false;
    }

    bool storage_allowed(uint16_t before) const {
        if (!before) return AirSenseState::local_background_allowed();
        return request.kind == Kind::Immutable && request.report_day && request.report_day < before;
    }

    bool admit_reader(const char *path) {
        while (!cancelled.load() && SdStorage::mounted() && SdStorage::local_access_allowed()) {
            const auto before = SdStorage::recording_before();
            if (!storage_allowed(before)) break;
            if (session.begin(SdStorage::Access::ReadOnly, path, before)) return true;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        return fail("storage_wait_interrupted", path);
    }

    void close_input() {
        input.close();
        // Only the current file is protected. Keep the admission, not its old
        // scope, while draining output or waiting for the next file's Writer.
        if (!mutating(request.kind))
            while (!cancelled.load() && session.valid() && !session.protect_read(nullptr))
                vTaskDelay(pdMS_TO_TICKS(10));
    }

    bool open_input(const char *path, bool directory = false, bool read_modified = false) {
        close_input();
        if (!mutating(request.kind)) {
            for (;;) {
                if (!checkpoint()) return false;
                if (session.protect_read(directory ? nullptr : path)) break;
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
        return input.open(session, path, directory, read_modified);
    }

    bool checkpoint() {
        return (!cancelled.load() && session.valid()) || fail("interrupted");
    }

    bool next_input(SdStorage::Reader::Entry &entry, bool &end) {
        return checkpoint() && input.next(entry, end);
    }

    void notify_reader() {
        if (auto reader = reader_.lock()) reader->notify();
    }

    size_t read(uint8_t *out, size_t length) override {
        if (!length) return 0;
        const uint32_t tail = consumed.load();
        length = std::min<size_t>(length, produced.load() - tail);
        if (!length) {
            if (finished()) return 0;
            if (auto reader = reader_.lock()) {
                reader->arm();
                // Data or EOF may have arrived between the empty read and arm.
                if (done.load() || produced.load() != tail) reader->notify();
            }
            return 0;
        }
        const size_t first = std::min<size_t>(length, capacity - tail % capacity);
        memcpy(out, ring + tail % capacity, first);
        memcpy(out + first, ring, length - first);
        consumed.store(tail + length);
        return length;
    }

    bool emit(const uint8_t *data, size_t length) {
        uint32_t progress = millis();
        while (length) {
            if (!checkpoint()) return false;
            const uint32_t head = produced.load();
            const size_t room = capacity - (head - consumed.load());
            if (!room) {
                // HTTP tracks ACK progress even when TCP cannot refill from the ring.
                if (uint32_t(millis() - progress) >= CONSUMER_TIMEOUT_MS && reader_.expired())
                    return fail("consumer_timeout");
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            const size_t count = std::min(length, std::min<size_t>(room, capacity - head % capacity));
            memcpy(ring + head % capacity, data, count);
            produced.store(head + count);
            notify_reader();
            data += count;
            length -= count;
            progress = millis();
        }
        return true;
    }

    bool add(const char *path, uint64_t size, bool directory, int64_t modified = 0) {
        if ((request.kind != Kind::Delete && size > UINT32_MAX) ||
            entry_count == UINT16_MAX || strlen(path) >= 256)
            return fail("entry_limit", path);
        if (entry_count == entry_capacity) {
            const size_t next = std::min<size_t>(UINT16_MAX, entry_capacity ? entry_capacity * 2 : 16);
            void *grown = aircannect::Memory::realloc_large(entries,
                next * sizeof(ZipEntry), next * sizeof(ZipEntry) <= 16384);
            if (!grown) return fail("entries_no_memory", path);
            entries = static_cast<ZipEntry *>(grown);
            entry_capacity = next;
        }
        ZipEntry &entry = entries[entry_count++];
        entry = {};
        strcpy(entry.path, path);
        entry.size = size;
        entry.directory = directory;
        time_t stamp = modified;
        struct tm date = {};
        entry.modified = 33u << 16;
        if (modified > 0 && localtime_r(&stamp, &date) && date.tm_year >= 80 && date.tm_year <= 207)
            entry.modified = uint32_t(date.tm_year - 80) << 25 | uint32_t(date.tm_mon + 1) << 21 |
                uint32_t(date.tm_mday) << 16 | uint32_t(date.tm_hour) << 11 |
                uint32_t(date.tm_min) << 5 | uint32_t(date.tm_sec / 2);
        return true;
    }
};

#if CONFIG_IDF_TARGET_ESP32S3
static_assert(sizeof(Request) <= 2380, "bounded storage browser request");
static_assert(sizeof(Job) <= 2840, "bounded storage browser job");
#endif

bool list(Job &job, aircannect::LargeTextBuffer &json) {
    const bool repository = job.request.firmware_repository;
    bool end = false;
    if (repository) {
        bool exists = false;
        if (!job.session.run([&](fs::FS &fs) { exists = fs.exists(job.request.path); return true; }))
            return job.fail("directory_read_failed");
        if (!exists && strcmp(job.request.path, ResmedFirmwareRepository::ROOT))
            return job.fail("directory_not_found");
        end = !exists;
    }
    if (!end && !job.open_input(job.request.path, true)) return job.fail("directory_open_failed");
    json = "{\"ok\":true";
    aircannect::json_add_string(json, "path", job.request.path);
    aircannect::json_add_uint64(json, "offset", job.request.offset);
    if (repository) {
        aircannect::json_add_string(json, "root", ResmedFirmwareRepository::ROOT);
        aircannect::json_add_bool(json, "supported", true);
        aircannect::json_add_bool(json, "available", true);
        aircannect::json_add_bool(json, "ready", true);
    }
    json += ",\"entries\":[";
    uint32_t seen = 0, count = 0;
    SdStorage::Reader::Entry entry;
    while (!end) {
        if (!job.next_input(entry, end)) return job.fail("directory_read_failed");
        if (end) break;
        char path[256] = {};
        if ((repository || job.listing) &&
            !child_path(job.request.path, entry.name, strlen(entry.name), path))
            return job.fail("invalid_path");
        if (repository && !(entry.directory ? ResmedFirmwareRepository::valid_directory(path)
                                            : ResmedFirmwareRepository::valid_path(path))) continue;
        if (seen++ < job.request.offset) continue;
        if (count == LIST_PAGE_SIZE) break;
        if (job.listing) {
            if (!job.listing(path, entry.size, entry.modified, entry.directory, false))
                return job.fail("listing_no_memory");
            ++count;
            continue;
        }
        if (count++) json += ',';
        json += '{';
        aircannect::json_add_string(json, "name", entry.name, false);
        aircannect::json_add_uint64(json, "size", entry.size);
        aircannect::json_add_uint64(json, "modified", entry.modified > 0 ? entry.modified : 0);
        aircannect::json_add_bool(json, "directory", entry.directory);
        if (repository) {
            aircannect::json_add_string(json, "path", path);
            aircannect::json_add_bool(json, "bootloader", !entry.directory &&
                ResmedFirmwareRepository::is_bootloader(path));
        }
        json += '}';
    }
    json += ']';
    aircannect::json_add_bool(json, "more", !end);
    json += '}';
    job.close_input();
    if (job.listing) return job.listing(nullptr, 0, 0, false, !end);
    return !json.overflowed() || job.fail("listing_no_memory");
}

bool collect(Job &job) {
    job.entry_count = job.selected_count = 0;
    const char *selection = job.request.kind == Kind::Rename ? "" : job.request.selection;
    if (!*selection) {
        if (job.open_input(job.request.path, false, true)) {
            const bool added = job.add(job.request.path, job.input.size(), false, job.input.modified());
            job.close_input();
            return added;
        }
        if (!job.add(job.request.path, 0, true)) return false;
    } else {
        while (*selection) {
            const char *end = strchr(selection, '\n');
            const size_t length = end ? size_t(end - selection) : strlen(selection);
            char path[256];
            if (!child_path(job.request.path, selection, length, path)) return job.fail("invalid_child_path");
            const bool regular = job.open_input(path, false, true);
            if (!job.add(path, regular ? job.input.size() : 0, !regular,
                         regular ? job.input.modified() : 0)) return false;
            job.close_input();
            selection = end ? end + 1 : selection + length;
        }
    }
    // Breadth-first traversal holds one directory handle, not one per level.
    job.selected_count = job.entry_count;
    for (size_t i = 0; i < job.entry_count; i++) {
        if (!job.entries[i].directory) continue;
        char parent[256];
        strcpy(parent, job.entries[i].path);
        if (!job.open_input(parent, true)) return job.fail("directory_open_failed", parent);
        const size_t children = job.entry_count;
        bool end = false;
        SdStorage::Reader::Entry entry;
        while (!end) {
            if (!job.next_input(entry, end)) return job.fail("directory_read_failed", parent);
            if (end) break;
            char path[256];
            if (!child_path(parent, entry.name, strlen(entry.name), path))
                return job.fail("invalid_child_path", parent);
            if (!job.add(path, entry.size, entry.directory, entry.modified)) return false;
            // Rename does not use ZIP offsets. Count a conservative LFN+SFN
            // size while this directory is already listed for the copy.
            if (job.request.kind == Kind::Rename)
                job.entries[i].offset += 32 * (1 + (strlen(entry.name) + 12) / 13);
        }
        job.close_input();
        if (job.request.kind == Kind::Delete && job.entry_count > children) {
            // Delete in reverse below: a cut must not strip the revision from
            // a BIN that is still in the selected directory.
            std::partition(job.entries+children, job.entries+job.entry_count, [](const ZipEntry &e) {
                const size_t n = strlen(e.path);
                return !e.directory && n > 8 && !strcasecmp(e.path+n-8,".bin.rev");
            });
        }
    }
    return true;
}

bool allocate_copy(Job &job) {
    job.copy_capacity = SdStorage::READ_CHUNK_BYTES;
    job.copy_buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(job.copy_capacity, false));
    if (!job.copy_buffer) {
        job.copy_capacity = INTERNAL_COPY_BYTES;
        job.copy_buffer = static_cast<uint8_t *>(aircannect::Memory::alloc_large(job.copy_capacity));
    }
    return job.copy_buffer != nullptr;
}

const char *mutate(Job &job, uint32_t &changed) {
    if (job.cancelled.load() || !job.session.valid()) return "cancelled";
    if (job.request.kind == Kind::Rename) {
        char destination[256];
        if (!rename_target(job.request, destination)) return "invalid_name";
        const char *error = "storage_busy";
        auto check = [&](fs::FS &fs) {
            if (job.cancelled.load()) { error = "cancelled"; return false; }
            bool present;
            if (!SdStorage::path_present(fs, job.request.path, present)) return false;
            if (!present) { error = "not_found"; return false; }
            if (!SdStorage::path_present(fs, destination, present)) return false;
            if (present) { error = "destination_exists"; return false; }
            return true;
        };
        if (!job.session.run(check)) return error;
        if (!collect(job)) return "selection_unavailable";
        uint64_t available; uint32_t cluster;
        if (!job.session.run([&](fs::FS &) { return SdStorage::allocation_space(available, cluster); }))
            return "space_unavailable";
        // Also reserve clusters for newly created parent components and any
        // growth of the destination parent's directory (existing ones cost 0).
        uint64_t required = uint64_t(1 + std::count(destination, destination + strlen(destination), '/')) * cluster;
        for (size_t i = 0; i < job.entry_count; ++i) {
            const auto &entry = job.entries[i];
            const uint64_t bytes = entry.directory ? uint64_t(entry.offset) + 64 : entry.size;
            required += ((bytes + cluster - 1) / cluster) * cluster;
        }
        if (required > available) return "insufficient_space";
        if (!job.copy_buffer && !allocate_copy(job)) return "copy_no_memory";
        if (!job.session.ensure_parent(destination))
            return job.session.valid() ? "directory_failed" : "cancelled";
        error = "rename_failed";
        if (!job.session.mutate(job.request.path, destination, [&](fs::FS &fs) {
                return check(fs) && SdStorage::before_file_edit(fs, job.request.path, destination);
            })) return error;
        const size_t source_length = strlen(job.request.path);
        const size_t chunk = job.copy_capacity / 2;
        // Keep the entire source tree until every independent destination
        // chain has been closed and compared with the source bytes.
        size_t attempted = 0;
        const char *copy_error = [&]() -> const char * {
            for (size_t i = 0; i < job.entry_count; ++i) {
                if (job.cancelled.load() || !job.session.valid()) return "cancelled";
                const auto &entry = job.entries[i];
                char target[256];
                if (snprintf(target, sizeof(target), "%s%s", destination,
                             entry.path + source_length) >= int(sizeof(target))) return "invalid_path";
                attempted = i + 1;
                if (entry.directory) {
                    if (!job.session.mutate(target, [&](fs::FS &fs) { return fs.mkdir(target); }))
                        return "directory_failed";
                    continue;
                }
                SdStorage::Reader source;
                SdStorage::Writer output;
                if (!source.open(job.session, entry.path) || source.size() != entry.size ||
                    !output.open(job.session, target)) return "rename_failed";
                for (uint64_t at = 0; at < entry.size;) {
                    if (job.cancelled.load()) return "cancelled";
                    const size_t take = std::min<uint64_t>(chunk, entry.size - at);
                    if (source.read(job.copy_buffer, take) != take ||
                        !output.write(job.copy_buffer, take)) return "rename_failed";
                    at += take;
                }
                if (!output.finish(entry.size) || !source.seek(0)) return "rename_failed";
                SdStorage::Reader verify;
                if (!verify.open(job.session, target) || verify.size() != entry.size) return "rename_failed";
                for (uint64_t at = 0; at < entry.size;) {
                    if (job.cancelled.load()) return "cancelled";
                    const size_t take = std::min<uint64_t>(chunk, entry.size - at);
                    if (source.read(job.copy_buffer, take) != take ||
                        verify.read(job.copy_buffer + chunk, take) != take ||
                        memcmp(job.copy_buffer, job.copy_buffer + chunk, take)) return "rename_failed";
                    at += take;
                }
            }
            return nullptr;
        }();
        if (copy_error) {
            // Revoked access may mean USB is already editing this path. Never
            // reacquire and delete it later without a fresh ownership proof.
            if (!job.session.valid()) return "move_partial_destination";
            for (size_t i = attempted; i > 0; --i) {
                char target[256];
                snprintf(target, sizeof(target), "%s%s", destination, job.entries[i - 1].path + source_length);
                if (!job.session.mutate(target, [&](fs::FS &fs) {
                        bool present;
                        return SdStorage::path_present(fs, target, present) &&
                            (!present || SdStorage::remove_file(target));
                    })) return "move_partial_destination";
            }
            return copy_error;
        }
        // A cut here can leave two complete copies, never two directory
        // entries sharing one chain. Children are removed before parents.
        for (size_t i = job.entry_count; i > 0; --i) {
            const auto &entry = job.entries[i - 1];
            if (job.cancelled.load() || !job.session.mutate(entry.path, [&](fs::FS &) {
                    return SdStorage::remove_file(entry.path);
                })) return "move_source_cleanup_failed";
        }
        if (!job.session.mutate(job.request.path, destination, [&](fs::FS &fs) {
                return SdStorage::file_edited(fs, job.request.path, destination, true);
            })) return "rename_failed";
        changed = 1;
        return nullptr;
    }
    // Collect before deleting: malformed selections and allocation failures
    // must not leave a half-deleted tree. Children follow parents in this list.
    if (!collect(job)) return "selection_unavailable";
    // One intent per selected prefix, not per descendant. The exclusive
    // session prevents the archive worker acknowledging a half-deleted tree.
    if (!job.session.run([&](fs::FS &fs) {
            for (size_t i = 0; i < job.selected_count; ++i)
                if (job.entries[i].directory && !SdStorage::before_file_edit(fs, job.entries[i].path)) return false;
            return true;
        })) return "delete_failed";
    const char *error = nullptr;
    for (size_t i = job.entry_count; i > 0; i--) {
        if (job.cancelled.load() || !job.session.valid()) { error = "cancelled"; break; }
        const ZipEntry &entry = job.entries[i - 1];
        const bool removed = job.session.mutate(entry.path, [&](fs::FS &fs) {
            if (job.cancelled.load()) return false;
            if (i <= job.selected_count && !entry.directory && !SdStorage::before_file_edit(fs, entry.path))
                return false;
            const bool changed = entry.directory ? fs.rmdir(entry.path) : SdStorage::remove_file(entry.path);
            return SdStorage::file_edited(fs, entry.path, nullptr, changed);
        });
        if (!removed) { error = job.session.valid() ? "delete_failed" : "cancelled"; break; }
        changed++;
    }
    if (changed) job.session.run([](fs::FS &) { SdStorage::refresh_usage(); return true; });
    return error;
}

uint64_t zip_data_size(uint32_t size, size_t block_bytes) {
    return uint64_t(size) + 5 * (size ? (uint64_t(size) + block_bytes - 1) / block_bytes : 1);
}


bool copy_file(Job &job, uint32_t *checksum = nullptr,
               const char *path = nullptr, uint64_t limit = UINT64_MAX,
               ReportArtifact::FlowLevel *level = nullptr) {
    auto &file = job.input;
    uint8_t *buffer = job.copy_buffer;
    uint64_t remaining = std::min(file.size(), limit);
    uint32_t crc = crc32_ieee_initial();
    do {
        const size_t count = std::min<uint64_t>(job.copy_capacity, remaining);
        if (checksum) {
            // Raw DEFLATE stored block: one pass, no compression workspace.
            uint8_t block[5];
            block[0] = remaining <= count ? 1 : 0;
            SdStorage::put_le16(block + 1, count);
            SdStorage::put_le16(block + 3, uint16_t(~count));
            if (!job.emit(block, sizeof(block))) return false;
        }
        if (!job.checkpoint()) return false;
        const auto offset = file.position();
        SdStorage::Reader::ReadStatus status;
        if (count && !file.read_at(offset, buffer, count, &status))
            return job.fail("file_read_failed", path, offset, count, file.position() - offset, &status);
        const size_t used = level ? level->select(buffer, offset, count) : count;
        if (!job.emit(buffer, used)) return false;
        if (checksum) crc = crc32_ieee_update(crc, buffer, count);
        remaining -= count;
    } while (remaining);
    if (checksum) *checksum = crc32_ieee_finish(crc);
    return true;
}

size_t range_header(const Job &job, unsigned index, char (&out)[160]) {
    const auto &range = job.request.ranges[index];
    return snprintf(out, sizeof(out), "--ab-range\r\nContent-Type: application/octet-stream\r\n"
        "Content-Range: bytes %lu-%lu/%llu\r\n\r\n", static_cast<unsigned long>(range.first),
        static_cast<unsigned long>(range.last), static_cast<unsigned long long>(job.representation));
}

bool immutable_file(const std::shared_ptr<Job> &transfer) {
    auto &job = *transfer;
    const uint32_t factor = job.request.level;
    CheckFile check = nullptr;
    if ((job.resolve && !job.resolve(job.session, job.request, check)) || !job.open_input(job.request.path) ||
        (check && !check(job.input))) {
        job.ready(404, "artifact_unavailable", nullptr, 0);
        return job.fail("file_open_failed");
    }
    auto &file = job.input;
    job.representation = file.size();
    ReportArtifact::FlowLevel level;
    uint64_t length = 0;
    char header[160];
    for (unsigned i = 0; i < job.request.range_count; ++i) {
        const auto &range = job.request.ranges[i];
        if (range.last >= file.size()) {
            job.ready(416, "range_unsatisfiable", nullptr, 0);
            return job.fail("range_unsatisfiable");
        }
        length += uint64_t(range.last) - range.first + 1;
        if (job.request.range_count > 1) length += range_header(job, i, header) + 2;
    }
    if (!job.request.range_count) length = job.representation;
    else if (job.request.range_count > 1) length += sizeof("--ab-range--\r\n") - 1;
    const bool body = !job.request.unchanged && !job.request.head;
    // Resolution has released its table-reading workspace before this buffer.
    if ((body || factor) && !job.copy_buffer && !allocate_copy(job)) {
        job.ready(503, "copy_no_memory", nullptr, 0);
        return job.fail("copy_no_memory");
    }
    if (factor) {
        // The entire single-track header fits the first block, even with
        // the smaller internal copy buffer. Consume that block only once.
        const size_t count = std::min<uint64_t>(file.size(), job.copy_capacity);
        SdStorage::Reader::ReadStatus status;
        if (!job.checkpoint() || !file.read_at(0, job.copy_buffer, count, &status)) {
            job.ready(503, "artifact_read_failed", nullptr, 0);
            return job.fail("artifact_read_failed");
        }
        if (!level.begin(job.copy_buffer, count, file.size(), factor)) {
            job.ready(416, "level_unavailable", nullptr, 0);
            return job.fail("level_unavailable");
        }
        length = job.representation = level.size();
        if (body && !job.emit(job.copy_buffer, level.select(job.copy_buffer, 0, count))) {
            job.ready(503, "artifact_read_failed", nullptr, 0);
            return false;
        }
    }
    if (!body) {
        job.ready(job.request.unchanged ? 304 : 200, nullptr, nullptr, job.representation);
        return true;
    }
    if (job.request.range_count <= 1) {
        // Start HTTP with body bytes already available. An empty first TCP
        // callback otherwise waits for its poll even after the SD read ends.
        auto *filter = factor ? &level : nullptr;
        const uint64_t input = filter ? file.size() - file.position() : length;
        const uint64_t first = length <= job.capacity ? input :
            job.capacity - (filter ? job.copy_capacity : 0);
        const auto offset = job.request.range_count ? job.request.ranges[0].first : 0;
        if ((!filter && (job.request.range_count || check) && !file.seek(offset)) ||
            (first && !copy_file(job, nullptr, nullptr, first, filter))) {
            job.ready(503, "artifact_read_failed", nullptr, 0);
            return job.fail("artifact_read_failed");
        }
        job.ready(job.request.range_count ? 206 : 200, nullptr, transfer, length);
        return input == first || copy_file(job, nullptr, nullptr, input - first, filter);
    }
    job.ready(206, nullptr, transfer, length);
    for (unsigned i = 0; i < job.request.range_count; ++i) {
        const auto &range = job.request.ranges[i];
        if (!job.emit(reinterpret_cast<const uint8_t *>(header), range_header(job, i, header))) return false;
        if (!file.seek(range.first) || !copy_file(job, nullptr, nullptr,
            uint64_t(range.last) - range.first + 1)) return job.fail("range_read_failed");
        if (!job.emit(reinterpret_cast<const uint8_t *>("\r\n"), 2)) return false;
    }
    return job.emit(reinterpret_cast<const uint8_t *>("--ab-range--\r\n"), 14);
}

bool archive(Job &job) {
    using SdStorage::put_le16;
    using SdStorage::put_le32;
    uint64_t position = 0;
    uint16_t files = 0;
    for (size_t i = 0; i < job.entry_count; i++) {
        ZipEntry &entry = job.entries[i];
        if (entry.directory) continue;
        const char *name = entry.path + 1;
        const size_t length = strlen(name);
        const uint64_t compressed_size = zip_data_size(entry.size, job.copy_capacity);
        if (position + 30 + length + compressed_size + 16 > UINT32_MAX)
            return job.fail("zip_size_limit", entry.path);
        entry.offset = position;
        uint8_t header[30] = {};
        put_le32(header, 0x04034b50);
        put_le16(header + 4, 20);
        put_le16(header + 6, 0x0808); // UTF-8 names, trailing data descriptor.
        put_le16(header + 8, 8);
        put_le32(header + 10, entry.modified);
        put_le16(header + 26, length);
        if (!job.emit(header, sizeof(header)) ||
            !job.emit(reinterpret_cast<const uint8_t *>(name), length)) return false;
        if (!job.open_input(entry.path)) return job.fail("file_open_failed", entry.path);
        auto &file = job.input;
        if (file.size() != entry.size) return job.fail("file_size_changed", entry.path);
        if (!copy_file(job, &entry.crc, entry.path)) return false;
        job.close_input();
        uint8_t descriptor[16];
        put_le32(descriptor, 0x08074b50);
        put_le32(descriptor + 4, entry.crc);
        put_le32(descriptor + 8, compressed_size);
        put_le32(descriptor + 12, entry.size);
        if (!job.emit(descriptor, sizeof(descriptor))) return false;
        position += sizeof(header) + length + compressed_size + sizeof(descriptor);
        files++;
    }
    const uint32_t central_offset = position;
    for (size_t i = 0; i < job.entry_count; i++) {
        const ZipEntry &entry = job.entries[i];
        if (entry.directory) continue;
        const char *name = entry.path + 1;
        const size_t length = strlen(name);
        if (position + 46 + length + 22 > UINT32_MAX) return job.fail("zip_size_limit", entry.path);
        uint8_t header[46] = {};
        put_le32(header, 0x02014b50);
        put_le16(header + 4, 20);
        put_le16(header + 6, 20);
        put_le16(header + 8, 0x0808);
        put_le16(header + 10, 8);
        put_le32(header + 12, entry.modified);
        put_le32(header + 16, entry.crc);
        put_le32(header + 20, zip_data_size(entry.size, job.copy_capacity));
        put_le32(header + 24, entry.size);
        put_le16(header + 28, length);
        put_le32(header + 42, entry.offset);
        if (!job.emit(header, sizeof(header)) ||
            !job.emit(reinterpret_cast<const uint8_t *>(name), length)) return false;
        position += sizeof(header) + length;
    }
    uint8_t end[22] = {};
    put_le32(end, 0x06054b50);
    put_le16(end + 8, files);
    put_le16(end + 10, files);
    put_le32(end + 12, position - central_offset);
    put_le32(end + 16, central_offset);
    return job.emit(end, sizeof(end));
}

void produce(void *context) {
    auto job = std::move(*static_cast<std::shared_ptr<Job> *>(context));
    delete static_cast<std::shared_ptr<Job> *>(context);
    bool success = false;
    uint32_t changed = 0;
    const char *mutation_error = nullptr;
    job->report(LOG_DEBUG, "started");
    const SdStorage::Access access = mutating(job->request.kind)
        ? SdStorage::Access::Exclusive : SdStorage::Access::ReadOnly;
    const char *read_root = access == SdStorage::Access::ReadOnly &&
        (job->request.kind == Kind::File || job->request.kind == Kind::Immutable)
        ? job->request.path : nullptr;
    bool admitted = access == SdStorage::Access::ReadOnly ? job->admit_reader(read_root)
        : job->session.begin(access);
    // Mutation admission is bounded. Downloads wait behind existing background
    // work until admitted or disconnected, never on the AsyncTCP callback.
    while (access == SdStorage::Access::Exclusive && !admitted && !job->cancelled.load() &&
           SdStorage::local_access_allowed() && uint32_t(millis() - job->started_ms) < 2000) {
        vTaskDelay(pdMS_TO_TICKS(10));
        admitted = job->session.begin(access);
    }
    if (admitted && job->request.kind == Kind::Immutable)
        Log::logf(CAT_STORAGE, LOG_DEBUG, "artifact admitted wait=%ums path=%s\n",
            unsigned(uint32_t(millis() - job->started_ms)), job->request.path);
    if (mutating(job->request.kind)) {
        const uint32_t exports = SdStorage::files_revision(SdStorage::FileScope::Export);
        const char *error = admitted ? mutate(*job, changed) : "storage_busy";
        mutation_error = error;
        if (exports != SdStorage::files_revision(SdStorage::FileScope::Export))
            ExportSync::request_backlog_refresh(true);
        success = !error;
        log_level_t level = success ? LOG_INFO : LOG_WARN;
        if (!success) {
            if (job->failure) level = job->failure_level;
            else if (!admitted || job->cancelled.load() || !job->session.valid()) level = LOG_DEBUG;
        }
        Log::logf(CAT_STORAGE, level,
            "%s %s: %s (%u changed)\n",
            job->request.kind == Kind::Rename ? "rename" : "delete",
            job->request.path, job->failure ? job->failure : error ? error : "done", changed);
    } else if (!admitted) {
        job->report(LOG_DEBUG, "storage_busy");
        job->ready(409, "storage_busy", nullptr, 0);
    } else if (job->request.kind == Kind::List) {
        aircannect::LargeTextBuffer json;
        if (list(*job, json)) {
            if (job->listing) {
                job->session.end();
                job->release_owner();
                job->ready(200, nullptr, nullptr, 0);
                success = true;
            } else {
                job->ready(200, nullptr, job, json.length());
                success = job->emit(reinterpret_cast<const uint8_t *>(json.c_str()), json.length());
            }
        } else job->ready(409, job->failure ? job->failure : "listing_failed", nullptr, 0);
        job->listing = nullptr;
    } else if (job->request.kind == Kind::Immutable) {
        success = immutable_file(job);
    } else if (job->request.kind == Kind::File) {
        if (job->open_input(job->request.path)) {
            auto &file = job->input;
            job->ready(200, nullptr, job, file.size());
            success = copy_file(*job);
        } else {
            job->fail("file_open_failed");
            job->ready(409, "file_unavailable", nullptr, 0);
        }
    } else if (collect(*job)) {
        job->ready(200, nullptr, job, 0);
        success = archive(*job);
    } else job->ready(409, "archive_unavailable", nullptr, 0);
    if (!mutating(job->request.kind)) job->ready = nullptr;
    if (!mutating(job->request.kind) && admitted)
        job->report(success ? LOG_DEBUG : job->failure_level,
            success ? "producer_done" : job->failure);
    job->close_input();
    job->session.end();
    job->release_owner();
    free(job->copy_buffer);
    job->copy_buffer = nullptr;
    job->error.store(!success);
    job->done.store(true);
    job->notify_reader();
    if (mutating(job->request.kind)) {
        portENTER_CRITICAL(&mutation_mux);
        mutation.active = false;
        mutation.succeeded = success;
        mutation.changed = changed;
        snprintf(mutation.error, sizeof(mutation.error), "%s", mutation_error ? mutation_error : "");
        portEXIT_CRITICAL(&mutation_mux);
        // Completion permits the next operation, including from this callback.
        if (job->registered) {
            job->registered = false;
            release_slot();
        }
        job->ready(success ? 200 : 409, mutation_error, nullptr, changed);
        job->ready = nullptr;
    }
    job.reset();
    vTaskDeleteWithCaps(nullptr);
}

const char *launch(const std::shared_ptr<Job> &job) {
    if (job->cancelled.load()) return "cancelled";
    if (!SdStorage::local_access_allowed() || !SdStorage::mounted() ||
        !job->storage_allowed(SdStorage::recording_before())) return "storage_unavailable";
    if (!mutating(job->request.kind) && !job->listing) {
        job->capacity = RING_BYTES;
        job->ring = static_cast<uint8_t *>(aircannect::Memory::alloc_large(RING_BYTES, false));
        if (!job->ring) {
            job->capacity = INTERNAL_RING_BYTES;
            job->ring = static_cast<uint8_t *>(aircannect::Memory::alloc_large(INTERNAL_RING_BYTES));
        }
        if (!job->ring) return "ring_no_memory";
    }
    if ((job->request.kind == Kind::File || job->request.kind == Kind::Archive ||
         (job->request.kind == Kind::Immutable && !job->resolve)) && !allocate_copy(*job))
        return "copy_no_memory";
    auto *context = new(std::nothrow) std::shared_ptr<Job>(job);
    if (!context) return "context_no_memory";
    BaseType_t created = pdFAIL;
    if (aircannect::Memory::psram_available())
        created = xTaskCreatePinnedToCoreWithCaps(produce, "sd_browser", 6144,
            context, 1, nullptr, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (created != pdPASS)
        created = xTaskCreatePinnedToCoreWithCaps(produce, "sd_browser", 6144,
            context, 1, nullptr, 0, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (created != pdPASS) {
        delete context;
        return "worker_unavailable";
    }
    return nullptr;
}

void activate(const std::shared_ptr<Job> &job) {
    const char *error = launch(job);
    if (!error) return;
    if (mutating(job->request.kind)) {
        portENTER_CRITICAL(&mutation_mux);
        mutation.active = false;
        snprintf(mutation.error, sizeof(mutation.error), "%s", error);
        portEXIT_CRITICAL(&mutation_mux);
    }
    job->report(job->cancelled.load() || !strcmp(error, "storage_unavailable") ? LOG_DEBUG : LOG_WARN, error);
    job->error.store(true);
    job->done.store(true);
    job->ready(503, error, nullptr, 0);
    job->ready = nullptr;
    job->release_owner();
}

void dispatch_pending() {
    portENTER_CRITICAL(&admission_mux);
    if (dispatching) {
        portEXIT_CRITICAL(&admission_mux);
        return;
    }
    dispatching = true;
    portEXIT_CRITICAL(&admission_mux);
    for (;;) {
        std::shared_ptr<Job> job;
        portENTER_CRITICAL(&admission_mux);
        if (exclusive_operation || active_operations.load() >= MAX_ACTIVE_READS || !pending_count) {
            dispatching = false;
            portEXIT_CRITICAL(&admission_mux);
            return;
        }
        job = std::move(pending_reads[0]);
        for (unsigned i = 1; i < pending_count; ++i)
            pending_reads[i - 1] = std::move(pending_reads[i]);
        --pending_count;
        job->registered = true;
        active_operations.fetch_add(1);
        portEXIT_CRITICAL(&admission_mux);
        activate(job);
        // Destroy outside the lock. Failure may release this slot immediately;
        // dispatching keeps that release from recursively draining the queue.
    }
}

void release_slot() {
    portENTER_CRITICAL(&admission_mux);
    active_operations.fetch_sub(1);
    exclusive_operation = false;
    portEXIT_CRITICAL(&admission_mux);
    dispatch_pending();
}

void cancel_pending(Job *target) {
    std::shared_ptr<Job> job;
    portENTER_CRITICAL(&admission_mux);
    for (unsigned i = 0; i < pending_count; ++i) {
        if (pending_reads[i].get() != target) continue;
        job = std::move(pending_reads[i]);
        for (unsigned j = i + 1; j < pending_count; ++j)
            pending_reads[j - 1] = std::move(pending_reads[j]);
        --pending_count;
        break;
    }
    portEXIT_CRITICAL(&admission_mux);
    if (!job) return; // An active producer handles its own cancellation.
    job->ready = nullptr;
    job->error.store(true);
    job->done.store(true);
    job->release_owner();
}
}  // namespace

StartResult start(const Request &request, Ready ready, std::weak_ptr<Transfer> &active,
                  Released released, ListSink listing, Resolve resolve) {
    if (!valid_request(request) || (listing && request.kind != Kind::List) ||
        (resolve && request.kind != Kind::Immutable)) return StartResult::BadRequest;
    if (!SdStorage::local_access_allowed() || !SdStorage::mounted()) return StartResult::Unavailable;
    void *memory = aircannect::Memory::alloc_large(sizeof(Job));
    if (!memory) {
        Log::logf(CAT_STORAGE, LOG_WARN, "%s job_no_memory path=%s\n", kind_name(request.kind), request.path);
        return StartResult::Unavailable;
    }
    auto job = std::shared_ptr<Job>(new(memory) Job, [](Job *value) {
        value->~Job();
        free(value);
    });
    job->request = request;
    job->ready = std::move(ready);
    job->listing = std::move(listing);
    job->resolve = resolve;
    const bool exclusive = mutating(request.kind);
    bool accepted = false, queued = false;
    portENTER_CRITICAL(&admission_mux);
    if (!pending_count && !exclusive_operation &&
        active_operations.load() < (exclusive ? 1u : MAX_ACTIVE_READS)) {
        active_operations.fetch_add(1);
        job->registered = true;
        exclusive_operation = exclusive;
        accepted = true;
    } else if (!exclusive && pending_count < MAX_PENDING_READS) {
        pending_reads[pending_count++] = job;
        accepted = queued = true;
    }
    // Publish release ownership before a concurrent slot release can promote
    // this descriptor. Pending jobs hold no SD session.
    if (accepted) {
        job->released = released;
        job->downloading = !exclusive && request.kind != Kind::List;
        if (job->downloading) ++downloads;
    }
    portEXIT_CRITICAL(&admission_mux);
    if (!accepted) {
        job->report(LOG_DEBUG, exclusive ? "storage_busy" : "read_queue_full");
        return StartResult::Busy;
    }
    active = job;
    if (exclusive) {
        portENTER_CRITICAL(&mutation_mux);
        mutation = {};
        mutation.active = true;
        portEXIT_CRITICAL(&mutation_mux);
    }
    if (queued) {
        Log::logf(CAT_STORAGE, LOG_DEBUG, "%s queued path=%s\n", kind_name(request.kind), request.path);
        dispatch_pending();
    } else activate(job);
    return StartResult::Started;
}

bool downloading(Released wake_on_end) {
    if (wake_on_end) wake_after_download.store(wake_on_end);
    return downloads.load() != 0;
}

void mutation_status(MutationStatus &out) {
    portENTER_CRITICAL(&mutation_mux);
    out = mutation;
    portEXIT_CRITICAL(&mutation_mux);
}
}  // namespace StorageBrowser
#endif

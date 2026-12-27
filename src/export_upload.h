#pragma once

#include <esp_rom_md5.h>
#include <memory>

#include "background_operation_control.h"
#include "export_progress.h"
#include "memory_manager.h"
#include "sd_storage.h"

namespace ExportSync {

// Both import APIs hash the transmitted bytes followed by the remote
// name. A CSV can omit the metadata line from both the hash and POST.
struct PayloadHash {
    uint64_t offset = 0;
    md5_context_t md5;

    void start(uint64_t first = 0) {
        offset = first;
        esp_rom_md5_init(&md5);
    }

    // A non-null empty string means the local allowance ran out.
    const char *read(SdStorage::Reader &reader, const char *name,
                     aircannect::BackgroundOperationControl &operation, TransferProgress &progress,
                     LocalBudget *budget, uint8_t (&digest)[16]) {
        if (offset > reader.size() || (offset && !reader.seek(offset))) return "source_seek_failed";
        std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(
            static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES)),
            aircannect::Memory::free);
        if (!buffer) return "hash_buffer_alloc";
        uint64_t remaining = reader.size() - offset;
        progress.checkpoint_units = offset;
        while (remaining) {
            if (budget && !budget->take()) return "";
            const auto stop = operation.stop_reason(millis());
            if (stop != aircannect::BackgroundOperationStop::None)
                return aircannect::background_operation_stop_error(stop);
            const size_t n = remaining < SdStorage::READ_CHUNK_BYTES ? remaining : SdStorage::READ_CHUNK_BYTES;
            if (reader.read(buffer.get(), n) != n) return "source_read_failed";
            esp_rom_md5_update(&md5, buffer.get(), n);
            remaining -= n;
            offset += n;
            progress.checkpoint_units = offset;
            operation.note_progress(millis());
        }
        reader.close();
        esp_rom_md5_update(&md5, reinterpret_cast<const uint8_t *>(name), strlen(name));
        esp_rom_md5_final(digest, &md5);
        return nullptr;
    }
};

template<class Progress>
struct FileReader {
    explicit FileReader(Progress &p) : progress(p) {}
    SdStorage::Session *storage;
    SdStorage::Reader file;
    char path[128];
    uint64_t size;
    Progress &progress;
    uint64_t start = 0, offset = 0;
    bool detail = false;

    bool open() {
        file.close();
        if (!storage || !file.open(*storage, path) || file.size() != size ||
            (start + offset && !file.seek(start + offset))) {
            file.close();
            return false;
        }
        return true;
    }

    static bool read(void *context, uint8_t *out, size_t length,
                     size_t &read_size) {
        auto *reader = static_cast<FileReader *>(context);
        read_size = 0;
        if (!reader || !out) return false;
        auto &progress = reader->progress;
        auto *run = progress.transfer;
        if (!progress.budget.take()) return true;
        if (run && !run->storage_access(true, reader->detail)) {
            if (progress.waiting_sd) return true;
            run->storage_access(false);
            return false;
        }
        if (reader->open()) read_size = reader->file.read(out, length);
        reader->file.close();
        if (run && !run->storage_access(false, reader->detail)) return false;
        if (read_size != length) return false;
        reader->offset += read_size;
        progress.checkpoint_units = reader->offset;
        return true;
    }

    static bool reset(void *context) {
        auto *reader = static_cast<FileReader *>(context);
        if (!reader) return false;
        reader->offset = reader->progress.checkpoint_units = 0;
        return true;
    }
};

template<class Progress, class Request>
bool with_network(Progress &progress, aircannect::BackgroundOperationControl &operation,
                  Request &&request, bool lookup, bool &resumed, bool *uncertain = nullptr) {
    // Observe a pending yield before the bounded response begins. Once latched,
    // the client's normal abort path rejects it without starting another request.
    const auto stop = operation.stop_reason(millis());
    using aircannect::BackgroundOperationStop;
    const bool previous = progress.network_request;
    const bool previous_lookup = progress.lookup;
    progress.lookup = lookup;
    progress.network_request = true;
    // A rejected preflight cannot leave an unknown remote write to reconcile.
    if (uncertain && stop == BackgroundOperationStop::None) *uncertain = true;
    auto *run = progress.transfer;
    const bool handoff = run && !previous && stop == BackgroundOperationStop::None;
    const bool released = !handoff || run->storage_access(false);
    const bool ok = released && request();
    progress.network_request = previous;
    progress.lookup = previous_lookup;
    const bool needs_card = handoff && !progress.waiting_sd;
    resumed = released && (!needs_card || run->storage_access(true) || progress.waiting_sd);
    return ok && resumed;
}

}  // namespace ExportSync

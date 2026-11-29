#pragma once

#include "sd_storage.h"
#include "ff.h"
#include "memory_manager.h"
#include <new>

// For callers already holding the recorder lease or inside Session::run.
// A single allocated FIL is shared by sequential reads and writes; caller
// scratch holds its handle, not the sector buffer embedded in FIL.
namespace StorageBanks {
struct FileIo {
    struct Reader;
    struct Session {
        Reader &reader;
        mutable bool failed = false;
        bool valid() const { return !failed; }
        bool yield_requested() const { return false; }
        ~Session();
    };
    struct Reader {
        FIL *file = nullptr;
        const Session *owner = nullptr;
        bool opened = false, absent = false;
        bool open_mode(const Session &session, const char *path, BYTE mode) {
            close();
            if (session.failed) return false;
            char native[258];
            if (!SdStorage::fat_path(path, native)) return false;
            file = static_cast<FIL *>(aircannect::Memory::alloc_large(sizeof(FIL)));
            if (!file) return false;
            new (file) FIL{};
            const auto result = f_open(file, native, mode);
            absent = result == FR_NO_FILE || result == FR_NO_PATH;
            if (result != FR_OK) { aircannect::Memory::free(file); file = nullptr; return false; }
            owner = &session; opened = true;
            return true;
        }
        bool open(const Session &session, const char *path) { return open_mode(session, path, FA_READ); }
        bool missing() const { return absent; }
        uint64_t size() const { return opened ? f_size(file) : 0; }
        bool seek(uint64_t position) {
            return opened && position <= UINT32_MAX && f_lseek(file, position) == FR_OK;
        }
        size_t read(uint8_t *bytes, size_t count) {
            UINT got = 0;
            return opened && f_read(file, bytes, count, &got) == FR_OK ? got : 0;
        }
        bool read_at(uint64_t position, uint8_t *bytes, size_t count) {
            return seek(position) && read(bytes, count) == count;
        }
        void close() {
            if (opened && f_close(file) != FR_OK && owner) owner->failed = true;
            aircannect::Memory::free(file); file = nullptr;
            opened = absent = false; owner = nullptr;
        }
        explicit operator bool() const { return opened; }
        ~Reader() { close(); }
    };
    struct Writer {
        enum class Mode { Sequential };
        Reader *slot = nullptr;
        bool open(const Session &session, const char *path, uint64_t offset = 0,
                  bool = false, Mode = Mode::Sequential,
                  bool (*cancelled)(void *) = nullptr, void *context = nullptr) {
            close();
            if (session.reader || offset > UINT32_MAX || (cancelled && cancelled(context))) return false;
            slot = &session.reader;
            if (!slot->open_mode(session, path, FA_WRITE | (offset ? FA_OPEN_EXISTING : FA_CREATE_ALWAYS)) ||
                slot->size() != offset || !slot->seek(offset)) { close(); return false; }
            return true;
        }
        bool write(const uint8_t *bytes, size_t count) {
            UINT written = 0;
            return slot && *slot && f_write(slot->file, bytes, count, &written) == FR_OK && written == count;
        }
        bool finish(uint64_t size) {
            if (!slot || !*slot) return false;
            const Session *owner = slot->owner;
            const bool synced = f_sync(slot->file) == FR_OK && slot->size() == size;
            close();
            return synced && owner && !owner->failed;
        }
        void close() { if (slot) slot->close(); slot = nullptr; }
        ~Writer() { close(); }
    };
};
inline FileIo::Session::~Session() { reader.close(); }
} // namespace StorageBanks

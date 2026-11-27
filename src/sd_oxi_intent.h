#pragma once

#include "crc.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

// Called only under an SD session. A sequence in the sealed registry root
// acknowledges the prefix; no second acknowledgement is written here.
namespace SdStorage::OxiIntent {
constexpr unsigned Limit = 128, Sector = 512;
enum class Op : uint8_t { Create = 1, Replace, Remove, Rename };
struct Entry {
    uint64_t sequence;
    char path[256], destination[256];
    Op op;
    uint8_t reserved[3];
    uint32_t crc;
};
struct Head { uint64_t sequence; uint32_t magic, crc; };
static_assert(sizeof(Entry) == 528 && sizeof(Head) == 16);

inline int open_log(fs::FS &fs, int flags) {
    char name[128];
    const auto *mount = fs.mountpoint();
    if (!mount || !*mount || snprintf(name, sizeof(name), "%s/.oxi-intents", mount) >= int(sizeof(name))) {
        errno = EINVAL;
        return -1;
    }
    return ::open(name, flags, 0666);
}
template<class T> uint32_t checksum(const T &v) {
    return crc32_ieee(reinterpret_cast<const uint8_t *>(&v), offsetof(T, crc));
}
inline bool write_sync(int fd, off_t offset, const void *p, size_t bytes) {
    return ::lseek(fd, offset, SEEK_SET) == offset && ::write(fd, p, bytes) == ssize_t(bytes) && !::fsync(fd);
}
constexpr uint32_t Magic = 0x31494f41; // AOI1
inline bool head(int fd, uint64_t &last) {
    bool found = false;
    last = 0;
    const auto size = ::lseek(fd, 0, SEEK_END);
    if (size < 0) return false;
    for (unsigned i = 0; i != 2; ++i) {
        // Seeking past EOF can extend a writable FatFs file. In particular
        // do not manufacture a second sector in a newly-created journal.
        if (size < off_t(i * Sector + sizeof(Head))) continue;
        if (::lseek(fd, i * Sector, SEEK_SET) < 0) return false;
        Head h{};
        const auto n = ::read(fd, &h, sizeof(h));
        if (n < 0) return false;
        if (n == sizeof(h) && h.magic == Magic && h.crc == checksum(h) && (h.sequence & 1) == i) {
            if (h.sequence > last) last = h.sequence;
            found = true;
        }
    }
    // The initial zero head must be durable before using any data slot.
    // A cut writing that first head cannot have changed an original.
    return found || size <= off_t(sizeof(Head));
}
inline off_t slot(uint64_t seq) {
    // The extra slot keeps all 128 entries of the previous head readable
    // between syncing the new entry and syncing its head.
    return (1 + (seq - 1) % (Limit + 1)) * 2 * Sector;
}
inline bool append(fs::FS &fs, Op op, const char *path, const char *destination = nullptr) {
    Entry e{};
    if (!path || strlen(path) >= sizeof(e.path) ||
        (destination && strlen(destination) >= sizeof(e.destination))) return false;
    strcpy(e.path, path);
    if (destination) strcpy(e.destination, destination);
    e.op = op;
    const int fd = open_log(fs, O_CREAT | O_RDWR);
    if (fd < 0) return false;
    uint64_t last;
    bool ok = head(fd, last) && last != UINT64_MAX;
    Head h{0, Magic, 0};
    if (ok && !last) {
        h.crc = checksum(h);
        ok = write_sync(fd, 0, &h, sizeof(h));
    }
    if (ok) {
        h.sequence = e.sequence = last + 1;
        h.crc = checksum(h);
        e.crc = checksum(e);
        ok = write_sync(fd, slot(e.sequence), &e, sizeof(e)) &&
             write_sync(fd, (h.sequence & 1) * Sector, &h, sizeof(h));
    }
    return !::close(fd) && ok;
}

enum class Replay { Exact, Full, Error };
template<class Visit>
Replay since(fs::FS &fs, uint64_t applied, uint64_t &last, Visit visit) {
    last = 0;
    const int fd = open_log(fs, O_RDONLY);
    if (fd < 0) return errno != ENOENT ? Replay::Error : applied ? Replay::Full : Replay::Exact;
    Replay r = Replay::Error;
    if (head(fd, last)) {
        r = last < applied || last - applied > Limit ? Replay::Full : Replay::Exact;
        for (auto i = applied; r == Replay::Exact && i < last;) {
            Entry e;
            ++i;
            if (::lseek(fd, slot(i), SEEK_SET) < 0) { r = Replay::Error; break; }
            const auto n = ::read(fd, &e, sizeof(e));
            if (n < 0) r = Replay::Error;
            else if (n != sizeof(e) || e.sequence != i || e.crc != checksum(e) ||
                     e.op < Op::Create || e.op > Op::Rename || !memchr(e.path, 0, sizeof(e.path)) ||
                     !memchr(e.destination, 0, sizeof(e.destination))) r = Replay::Full;
            else if (!visit(e)) r = Replay::Error;
        }
    }
    return ::close(fd) ? Replay::Error : r;
}
}

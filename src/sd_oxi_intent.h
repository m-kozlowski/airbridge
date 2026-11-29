#pragma once

#include "crc.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>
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
    uint32_t target_revision;
    uint32_t crc;
};
struct Head { uint64_t sequence; uint32_t magic, crc; };
static_assert(sizeof(Entry) == 536 && sizeof(Head) == 16);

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
// Only the last namespace operation can own this backup. Restore the marker
// before another intent can replace that head, or before exposing it to a reader.
constexpr char MarkerBackup[] = "/.oxi-bin-rev";
inline bool reserved(const char *path) {
    return path && (!strcasecmp(path,MarkerBackup) || !strcasecmp(path,"/.oxi-intents"));
}
enum Pair : uint8_t { FromBin = 1, ToBin = 2 };
inline bool settle_marker(fs::FS &fs) {
    bool saved;
    if (!path_present(fs, MarkerBackup, saved)) return false;
    if (!saved) return true;
    const int fd = open_log(fs, O_RDONLY);
    if (fd < 0) return false;
    Entry e{};
    uint64_t last;
    const bool valid = head(fd,last) && last && ::lseek(fd,slot(last),SEEK_SET) == slot(last) &&
        ::read(fd,&e,sizeof(e)) == sizeof(e) && e.sequence == last && e.crc == checksum(e) &&
        (e.reserved[0] & FromBin) && (e.op == Op::Rename || e.op == Op::Remove) &&
        memchr(e.path,0,sizeof(e.path)) && memchr(e.destination,0,sizeof(e.destination));
    if (::close(fd) || !valid) return false;
    bool from, to = false;
    if (!path_present(fs,e.path,from) || (e.op == Op::Rename && !path_present(fs,e.destination,to))) return false;
    if (e.op == Op::Rename && from == to) return false;
    if (!from && !(e.reserved[0] & ToBin)) {
        const char *peers[] = {e.path, e.destination};
        return remove_file(MarkerBackup, peers, e.destination[0] ? 2 : 1);
    }
    const auto marker = std::string(from ? e.path : e.destination) + ".rev";
    return fs.rename(MarkerBackup, marker.c_str());
}

inline bool append(fs::FS &fs, Op op, const char *path, const char *destination = nullptr,
                   uint8_t pair = 0, uint32_t target_revision = 0) {
    Entry e{};
    if (!settle_marker(fs) || !path || strlen(path) >= sizeof(e.path) ||
        (destination && strlen(destination) >= sizeof(e.destination))) return false;
    strcpy(e.path, path);
    if (destination) strcpy(e.destination, destination);
    e.op = op;
    e.reserved[0] = pair;
    e.target_revision = target_revision;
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
    if (::close(fd) || !ok) return false;
    bool exists;
    if (pair & ToBin) {
        // StorageBrowser already proved the destination BIN absent.
        const auto target = std::string(destination) + ".rev";
        const char *peers[] = {MarkerBackup, path};
        if (!path_present(fs,target.c_str(),exists) || (exists && !remove_file(target.c_str(), peers, 2))) return false;
    }
    if (pair & FromBin) {
        const auto marker = std::string(path) + ".rev";
        if (!path_present(fs,marker.c_str(),exists) || (exists && !fs.rename(marker.c_str(),MarkerBackup))) return false;
    }
    return true;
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

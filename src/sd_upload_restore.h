#pragma once

#include "crc.h"
#include "oxi_export_path.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

// Included by the storage owner after FS and sd_storage.h. Only one generic
// upload can publish at a time; the receipt follows the card, not the ESP.
namespace SdStorage::UploadRestore {
struct Receipt {
    uint32_t id;
    char target[256];
    uint32_t target_revision;
    uint32_t crc;
};
static_assert(sizeof(Receipt) == 268);

// The marker is the rebuild copy. Only a completed BIN installation may
// advance it, and replay applies the recorded value rather than incrementing.
inline bool revision(fs::FS &fs, const char *path, uint32_t &value) {
    const auto marker = std::string(path) + ".rev";
    bool present;
    if (!path_present(fs, marker.c_str(), present)) return false;
    value = 0;
    if (!present) return true;
    auto file = fs.open(marker.c_str());
    if (!file || file.isDirectory() || file.size() > UINT32_MAX) return false;
    value = file.size();
    return true;
}

inline bool install_revision(fs::FS &fs, const char *path, uint32_t target) {
    if (!target) return true;
    uint32_t current;
    if (!revision(fs, path, current)) return false;
    if (current == target) return true;
    return current == target - 1 &&
           OxiExport::advance_revision(fs, std::string(path) + ".rev");
}

inline bool location(fs::FS &fs, char (&name)[64], const char *suffix = "") {
    const char *mount = fs.mountpoint();
    return mount && *mount && snprintf(name, sizeof(name), "%s/.upload-restore%s", mount, suffix) < int(sizeof(name));
}

inline bool arm(fs::FS &fs, uint32_t id, const char *target, uint32_t target_revision = 0) {
    char pending[64], ready[64];
    struct stat existing;
    if (!location(fs, pending, ".tmp") || !location(fs, ready) ||
        !::stat(ready, &existing) || errno != ENOENT) return false;
    Receipt receipt{id, {}, target_revision, 0};
    if (snprintf(receipt.target, sizeof(receipt.target), "%s", target) >= int(sizeof(receipt.target))) return false;
    receipt.crc = crc32_ieee(reinterpret_cast<const uint8_t *>(&receipt), offsetof(Receipt, crc));
    if (!remove_file("/.upload-restore.tmp")) return false;
    int fd = ::open(pending, O_CREAT | O_WRONLY | O_TRUNC, 0666);
    if (fd < 0) return false;
    bool ok = ::write(fd, &receipt, sizeof(receipt)) == sizeof(receipt) && !::fsync(fd);
    return !::close(fd) && ok && !::rename(pending, ready);
}

inline bool clear(fs::FS &fs) {
    return remove_file("/.upload-restore");
}

inline bool recover(fs::FS &fs, char (&pending)[256]) {
    strcpy(pending, "/.upload-restore"); // The destination is unknown until its CRC checks out.
    char ready[64];
    if (!location(fs, ready)) return false;
    int fd = ::open(ready, O_RDONLY);
    if (fd < 0) return errno == ENOENT;
    Receipt receipt;
    char extra;
    const bool read = ::read(fd, &receipt, sizeof(receipt)) == sizeof(receipt) && ::read(fd, &extra, 1) == 0;
    if (::close(fd) || !read || !receipt.id || !memchr(receipt.target, 0, sizeof(receipt.target)) ||
        !valid_write_path(receipt.target) || !strncasecmp(receipt.target, "/.upload-", 9) ||
        receipt.crc != crc32_ieee(reinterpret_cast<const uint8_t *>(&receipt), offsetof(Receipt, crc))) return false;
    strcpy(pending, receipt.target);
    char backup[32], part[32];
    snprintf(backup, sizeof(backup), "/.upload-%lu.bak", (unsigned long)receipt.id);
    snprintf(part, sizeof(part), "/.upload-%lu.part", (unsigned long)receipt.id);
    if (!fs.exists(receipt.target)) {
        if (!fs.rename(backup, receipt.target)) return false;
        notify_files_changed(receipt.target);
    } else if (fs.exists(backup)) {
        auto final = fs.open(receipt.target);
        if (!final || final.isDirectory() || fs.exists(part)) return false;
        final.close();
        const char *peers[] = {receipt.target, part};
        if (!install_revision(fs, receipt.target, receipt.target_revision) || !remove_file(backup, peers, 2)) return false;
    }
    const char *peers[] = {receipt.target, backup};
    return remove_file(part, peers, 2) && clear(fs);
}
}

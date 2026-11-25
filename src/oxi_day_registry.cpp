#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_day_registry.h"
#include "air10_clock.h"
#include "crc.h"
#include <FS.h>
#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace OxiDayRegistry {
namespace {
using namespace SdStorage;
using namespace ReportOximetry;
constexpr char Banks[][28] = {"/airbridge/oxi-index/a.bin", "/airbridge/oxi-index/b.bin"};
constexpr size_t Head = 40, Directory = 256 * 4, Entry = 328, PageHeader = 8, Batch = 6;
constexpr uint32_t FirstPage = Head + Directory;
constexpr uint8_t zeroes[FirstPage] = {};

int bank(fs::FS &fs, unsigned slot, int flags) {
    char path[64];
    const auto *mount = fs.mountpoint();
    if (!mount || !*mount || snprintf(path, sizeof(path), "%s%s", mount, Banks[slot]) >= int(sizeof(path))) {
        errno = EINVAL;
        return -1;
    }
    return ::open(path, flags, 0666);
}
bool at(int fd, uint32_t pos) { return ::lseek(fd, pos, SEEK_SET) == off_t(pos); }
bool write_at(int fd, uint32_t pos, const uint8_t *p, size_t n) {
    return at(fd, pos) && ::write(fd, p, n) == ssize_t(n);
}
bool pointer(int fd, uint32_t pos, uint32_t &value) {
    uint8_t bytes[4];
    if (!at(fd, pos) || ::read(fd, bytes, sizeof(bytes)) != sizeof(bytes)) return false;
    value = get_le32(bytes);
    return true;
}
bool link(int fd, uint32_t pos, uint32_t value) {
    uint8_t bytes[4];
    put_le32(bytes, value);
    return write_at(fd, pos, bytes, sizeof(bytes));
}
// A short/torn header is an uncommitted bank. An I/O error is not evidence
// that a bank is free: never truncate the other bank on that basis.
bool committed(fs::FS &fs, unsigned slot, uint32_t &seq) {
    int fd = bank(fs, slot, O_RDONLY);
    if (fd < 0) return errno == ENOENT;
    uint8_t h[Head];
    struct stat st{};
    bool ok = !::fstat(fd, &st);
    if (ok && st.st_size >= off_t(FirstPage)) {
        ok = ::read(fd, h, sizeof(h)) == sizeof(h);
        if (ok && !memcmp(h, "ABOXDAY1", 8) && get_le32(h + 12) == st.st_size &&
            get_le32(h + 36) == crc32_ieee(h, 36) && (get_le32(h + 8) & 1) == slot)
            seq = get_le32(h + 8);
    }
    return !::close(fd) && ok;
}
void word64(uint8_t *p, uint64_t value) {
    put_le32(p, uint32_t(value));
    put_le32(p + 4, uint32_t(value >> 32));
}
void encode(uint8_t *p, const Extent &e, const Recording &r) {
    put_le32(p, e.first); put_le32(p + 4, e.bytes);
    put_le32(p + 8, r.size); put_le32(p + 12, r.step);
    put_le32(p + 16, e.id); put_le32(p + 20, e.version);
    word64(p + 24, e.start); word64(p + 32, e.end);
    word64(p + 40, r.offset); word64(p + 48, r.utc_start_ms);
    put_le16(p + 56, r.hold_ms); p[58] = r.stride;
    static_assert(60 + sizeof(r.path) + sizeof(r.source) + sizeof(r.peer) +
                  sizeof(r.serial) + sizeof(r.device) <= Entry);
    p += 60;
    for (const auto s : {std::string_view(r.path, sizeof(r.path)), {r.source, sizeof(r.source)},
                         {r.peer, sizeof(r.peer)}, {r.serial, sizeof(r.serial)}, {r.device, sizeof(r.device)}}) {
        memcpy(p, s.data(), s.size());
        p += s.size();
    }
}
}

ReportOximetry::RegistryTurn Build::step(const SdStorage::Session &sd, uint32_t version,
                                         const Parts &rings, const Parts &live) {
    using T = RegistryTurn;
    const auto media = card_epoch();
    if (!media || !version) return T::Failed;
    if (revision != version || epoch != media) {
        *this = {};
        revision = version;
        epoch = media;
    }
    if (complete) return T::Done;
    if (!sequence) {
        uint32_t slots[2]{};
        if (!sd.ensure_parent(Banks[0], false) || !sd.run([&](fs::FS &fs) {
            return committed(fs, 0, slots[0]) && committed(fs, 1, slots[1]);
        })) return T::Failed;
        const auto seq = std::max(slots[0], slots[1]) + 1;
        if (!seq || !sd.mutate(Banks[seq & 1], [&](fs::FS &fs) {
            int fd = bank(fs, seq & 1, O_RDWR | O_CREAT | O_TRUNC);
            if (fd < 0) return false;
            const bool ok = write_at(fd, 0, zeroes, FirstPage);
            return !::close(fd) && ok;
        })) return T::Failed;
        sequence = seq;
        length = FirstPage;
        return T::More;
    }

    // Only ring_csv changes the input arrays. Prepare a bounded page on
    // its stack, not on sd_io's stack or under the report's index mutex.
    auto next = *this;
    uint8_t page[PageHeader + Batch * Entry + 4]{};
    unsigned date = 0, count = 0;
    while (next.part < rings.count + live.count && count < Batch) {
        const bool bin = next.part < rings.count;
        const auto &src = bin ? rings : live;
        const auto &e = src.p[bin ? next.part : next.part - rings.count];
        const unsigned d = next.continuing ? next.day : Air10Clock::therapy_day(e.start / 1000);
        if (count && d != date) break;
        date = d;
        encode(page + PageHeader + count++ * Entry, e, src.recordings.p[e.recording]);
        next.continuing = d < Air10Clock::therapy_day((e.end - 1) / 1000);
        if (next.continuing) next.day = d + 1;
        else ++next.part;
    }
    bool touched = false;
    const bool ok = sd.mutate(Banks[sequence & 1], [&](fs::FS &fs) {
        int fd = bank(fs, sequence & 1, O_RDWR);
        if (fd < 0) {
            touched = errno == ENOENT;
            return false;
        }
        touched = true;
        const bool wrote = [&]() {
            if (::lseek(fd, 0, SEEK_END) != off_t(length)) return false;
            if (!count) {
                uint8_t h[Head] = {'A','B','O','X','D','A','Y','1'};
                put_le32(h + 8, sequence); put_le32(h + 12, length);
                word64(h + 16, epoch); put_le32(h + 24, revision);
                put_le32(h + 28, days); put_le32(h + 32, refs);
                put_le32(h + 36, crc32_ieee(h, 36));
                return !::fsync(fd) && write_at(fd, 0, h, sizeof(h)) && !::fsync(fd);
            }
            const auto bytes = PageHeader + count * Entry + 4;
            if (length > INT32_MAX - Directory - bytes) return false;
            const auto root = Head + 4 * (date >> 8);
            uint32_t directory, previous;
            if (!pointer(fd, root, directory)) return false;
            if (!directory) {
                directory = next.length;
                if (!write_at(fd, directory, zeroes, Directory) || !link(fd, root, directory)) return false;
                next.length += Directory;
            } else if (directory < FirstPage || directory > length || length - directory < Directory) return false;
            const auto slot = directory + 4 * (date & 255);
            if (!pointer(fd, slot, previous)) return false;
            if (previous && (previous < FirstPage || previous >= length)) return false;
            put_le32(page, previous);
            put_le16(page + 4, date); put_le16(page + 6, count);
            put_le32(page + bytes - 4, crc32_ieee(page, bytes - 4));
            if (!write_at(fd, next.length, page, bytes) || !link(fd, slot, next.length)) return false;
            next.length += bytes;
            next.days += !previous;
            next.refs += count;
            return true;
        }();
        return !::close(fd) && wrote;
    });
    if (!ok) {
        // Revocation before the callback did not touch the cursor. A failed
        // in-place directory write requires rebuilding the private bank.
        if (touched) *this = {};
        return T::Failed;
    }
    *this = next;
    complete = !count;
    return complete ? T::Done : T::More;
}
}
#endif

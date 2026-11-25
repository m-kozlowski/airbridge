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
constexpr size_t Head = 56, Directory = 256 * 4, Entry = 336, PageHeader = 8, Batch = 6;
struct BankInfo {
    uint64_t epoch = 0;
    uint32_t seq = 0, count = 0, high_id = 0, version = 0;
};
constexpr size_t BlockId = 16, BlockVersion = 20, Axis = 24, Path = 60, BootPart = 328, RowCheck = 332;
constexpr uint32_t FirstRow = Head + Directory;
constexpr uint8_t zeroes[FirstRow] = {};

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
bool committed(fs::FS &fs, unsigned slot, BankInfo &info) {
    int fd = bank(fs, slot, O_RDONLY);
    if (fd < 0) return errno == ENOENT;
    uint8_t h[Head];
    struct stat st{};
    bool ok = !::fstat(fd, &st);
    if (ok && st.st_size >= off_t(40 + Directory)) {
        ok = ::read(fd, h, sizeof(h)) == sizeof(h);
        if (ok && get_le32(h + 12) == st.st_size && (get_le32(h + 8) & 1) == slot) {
            if (!memcmp(h, "ABOXDAY1", 8) && get_le32(h + 36) == crc32_ieee(h, 36)) {
                info.seq = get_le32(h + 8); // Keep v1 until the first durable IDs commit.
            } else if (!memcmp(h, "ABOXDAY2", 8) && get_le32(h + 52) == crc32_ieee(h, 52) &&
                       uint64_t(FirstRow) + uint64_t(get_le32(h + 36)) * Entry <= uint64_t(st.st_size)) {
                info.seq = get_le32(h + 8);
                info.epoch = get_le32(h + 16) | (uint64_t(get_le32(h + 20)) << 32);
                info.version = get_le32(h + 24);
                info.count = get_le32(h + 36);
                info.high_id = get_le32(h + 40);
            }
        }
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
    put_le32(p + BootPart, e.id); // Only compared when this process wrote the previous bank.
    word64(p + 24, e.start); word64(p + 32, e.end);
    word64(p + 40, r.offset); word64(p + 48, r.utc_start_ms);
    put_le16(p + 56, r.hold_ms); p[58] = r.stride;
    static_assert(60 + sizeof(r.path) + sizeof(r.source) + sizeof(r.peer) +
                  sizeof(r.serial) + sizeof(r.device) <= Entry);
    p += Path;
    for (const auto s : {std::string_view(r.path, sizeof(r.path)), {r.source, sizeof(r.source)},
                         {r.peer, sizeof(r.peer)}, {r.serial, sizeof(r.serial)}, {r.device, sizeof(r.device)}}) {
        memcpy(p, s.data(), strnlen(s.data(), s.size()));
        p += s.size();
    }
}

// Both inputs use publish()'s ordering: BIN before live, then path and first byte.
int compare_key(const uint8_t *a, const uint8_t *b) {
    if (bool(a[58]) != bool(b[58])) return a[58] ? -1 : 1;
    if (int cmp = memcmp(a + Path, b + Path, sizeof(Recording::path))) return cmp;
    const auto x = get_le32(a), y = get_le32(b);
    return x == y ? 0 : x < y ? -1 : 1;
}
bool merge_rows(fs::FS &fs, int fd, Build &n, uint8_t *rows, unsigned count, uint8_t *old,
                bool &corrupt) {
    const auto prior = n.sequence - 1;
    int reader = -1;
    if (n.previous_part < n.previous_count) {
        reader = bank(fs, prior & 1, O_RDONLY);
        if (reader < 0) return false;
    }
    unsigned used = 0, reads = 0;
    bool loaded = false;
    const bool ok = [&]() {
        if (reader >= 0 && !at(reader, FirstRow + n.previous_part * Entry)) return false;
        while (used < count) {
            uint8_t *row = rows + used * Entry;
            int cmp = 1;
            if (n.previous_part < n.previous_count) {
                if (!loaded) {
                    if (reads == Batch) break; // Deleted prefix can span many turns.
                    ++reads;
                    if (::read(reader, old, Entry) != Entry) return false;
                    if (get_le32(old + RowCheck) != crc32_ieee(old, RowCheck)) {
                        corrupt = true;
                        return false;
                    }
                    loaded = true;
                }
                cmp = compare_key(old, row);
                if (cmp <= 0) { ++n.previous_part; loaded = false; }
                if (cmp < 0) { n.changed = true; continue; }
            }
            if (cmp == 0) {
                put_le32(row + BlockId, get_le32(old + BlockId));
                const bool new_data = memcmp(row, old, BlockId) || memcmp(row + Axis, old + Axis, Path - Axis) ||
                    (n.local_commit == prior && get_le32(old + BootPart) != get_le32(row + BootPart));
                put_le32(row + BlockVersion, new_data ? n.sequence : get_le32(old + BlockVersion));
                n.changed |= new_data || memcmp(old + Path, row + Path, BootPart - Path) != 0;
            } else {
                if (n.high_id == UINT32_MAX) return false;
                put_le32(row + BlockId, ++n.high_id);
                put_le32(row + BlockVersion, n.sequence);
                n.changed = true;
            }
            put_le32(row + RowCheck, crc32_ieee(row, RowCheck));
            ++used;
        }
        if (used && !write_at(fd, n.length, rows, used * Entry)) return false;
        n.length += used * Entry;
        n.written += used;
        return true;
    }();
    return (reader < 0 || !::close(reader)) && ok;
}
}

ReportOximetry::RegistryTurn Build::step(const SdStorage::Session &sd, uint32_t version,
                                         const Parts &rings, const Parts &live) {
    using T = RegistryTurn;
    const auto media = card_epoch();
    if (!media || !version) return T::Failed;
    if (revision != version || epoch != media) {
        const auto last = epoch == media ? local_commit : 0, bad = epoch == media ? damaged : 0;
        *this = {};
        local_commit = last;
        damaged = bad;
        revision = version;
        epoch = media;
    }
    if (complete) return T::Done;
    if (!sequence) {
        BankInfo slots[2]{};
        if (!sd.ensure_parent(Banks[0], false) || !sd.run([&](fs::FS &fs) {
            return committed(fs, 0, slots[0]) && committed(fs, 1, slots[1]);
        })) return T::Failed;
        const auto &prev = slots[slots[1].seq > slots[0].seq];
        const auto seq = prev.seq + 1;
        if (!seq || !sd.mutate(Banks[seq & 1], [&](fs::FS &fs) {
            int fd = bank(fs, seq & 1, O_RDWR | O_CREAT | O_TRUNC);
            if (fd < 0) return false;
            const bool ok = write_at(fd, 0, zeroes, FirstRow);
            return !::close(fd) && ok;
        })) return T::Failed;
        sequence = seq;
        length = FirstRow;
        high_id = prev.high_id;
        changed = prev.epoch != media || !prev.version || damaged == prev.seq;
        if (!changed) {
            previous_count = prev.count;
            archive_version = prev.version;
        }
        changed |= previous_count != rings.count + live.count;
        return T::More;
    }

    // Only ring_csv changes the input arrays. Prepare a bounded page on
    // its stack, not on sd_io's stack or under the report's index mutex.
    auto next = *this;
    uint8_t page[PageHeader + Batch * Entry + 4]{};
    uint8_t old[Entry];
    const auto total = rings.count + live.count;
    const bool merging = written < total;
    unsigned date = 0, count = 0;
    if (merging) {
        for (size_t i = written; i < total && count < Batch; ++i) {
            const auto &src = i < rings.count ? rings : live;
            const auto &e = src.p[i < rings.count ? i : i - rings.count];
            encode(page + count++ * Entry, e, src.recordings.p[e.recording]);
        }
    }
    while (!merging && next.part < rings.count + live.count && count < Batch) {
        const bool bin = next.part < rings.count;
        const auto &src = bin ? rings : live;
        const auto &e = src.p[bin ? next.part : next.part - rings.count];
        const unsigned d = next.continuing ? next.day : Air10Clock::therapy_day(e.start / 1000);
        if (count && d != date) break;
        date = d;
        put_le32(page + PageHeader + count++ * 4, next.part);
        next.continuing = d < Air10Clock::therapy_day((e.end - 1) / 1000);
        if (next.continuing) next.day = d + 1;
        else ++next.part;
    }
    bool touched = false, corrupt = false;
    const bool ok = sd.mutate(Banks[sequence & 1], [&](fs::FS &fs) {
        int fd = bank(fs, sequence & 1, O_RDWR);
        if (fd < 0) {
            touched = errno == ENOENT;
            return false;
        }
        touched = true;
        const bool wrote = [&]() {
            if (::lseek(fd, 0, SEEK_END) != off_t(length)) return false;
            if (merging) return merge_rows(fs, fd, next, page, count, old, corrupt);
            if (!count) {
                uint8_t h[Head] = {'A','B','O','X','D','A','Y','2'};
                put_le32(h + 8, sequence); put_le32(h + 12, length);
                word64(h + 16, epoch); put_le32(h + 24, changed ? sequence : archive_version);
                put_le32(h + 28, days); put_le32(h + 32, refs);
                put_le32(h + 36, written); put_le32(h + 40, high_id);
                put_le32(h + 52, crc32_ieee(h, 52));
                return !::fsync(fd) && write_at(fd, 0, h, sizeof(h)) && !::fsync(fd);
            }
            const auto bytes = PageHeader + count * 4 + 4;
            if (length > INT32_MAX - Directory - bytes) return false;
            const auto root = Head + 4 * (date >> 8);
            const auto first_page = FirstRow + written * Entry;
            uint32_t directory, previous;
            if (!pointer(fd, root, directory)) return false;
            if (!directory) {
                directory = next.length;
                if (!write_at(fd, directory, zeroes, Directory) || !link(fd, root, directory)) return false;
                next.length += Directory;
            } else if (directory < first_page || directory > length || length - directory < Directory) return false;
            const auto slot = directory + 4 * (date & 255);
            if (!pointer(fd, slot, previous)) return false;
            if (previous && (previous < first_page || previous >= length)) return false;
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
        if (touched) {
            if (corrupt) damaged = sequence - 1;
            sequence = revision = 0;
        }
        return T::Failed;
    }
    *this = next;
    complete = !count;
    if (complete) local_commit = sequence;
    return complete ? T::Done : T::More;
}
}
#endif

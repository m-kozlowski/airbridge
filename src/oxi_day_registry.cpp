#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_day_registry.h"
#include "air10_clock.h"
#include "crc.h"
#include <FS.h>
#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <esp_random.h>
#include <sys/stat.h>
#include <unistd.h>

namespace OxiDayRegistry {
namespace {
using namespace SdStorage;
using namespace ReportOximetry;
constexpr char Banks[][28] = {"/airbridge/oxi-index/a.bin", "/airbridge/oxi-index/b.bin"};
constexpr char Seal[] = "/airbridge/oxi-index/seal";
constexpr size_t Head = 56, Directory = 256 * 4, Entry = 336, PageHeader = 8, Batch = 6;
static_assert(sizeof(Page::rows) / sizeof(Part) == Batch);
struct BankInfo {
    uint64_t epoch = 0, id = 0;
    uint32_t seq = 0, count = 0, high_id = 0, version = 0, length = 0;
};
constexpr size_t BlockId = 16, BlockVersion = 20, Axis = 24, Path = 60, BootPart = 328, RowCheck = 332;
constexpr uint32_t FirstRow = Head + Directory;
constexpr uint8_t zeroes[FirstRow] = {};

bool native(fs::FS &fs, const char *file, char (&path)[64]) {
    const auto *mount = fs.mountpoint();
    if (!mount || !*mount || snprintf(path, sizeof(path), "%s%s", mount, file) >= int(sizeof(path))) {
        errno = EINVAL;
        return false;
    }
    return true;
}
int open_file(fs::FS &fs, const char *file, int flags) {
    char path[64];
    return native(fs, file, path) ? ::open(path, flags, 0666) : -1;
}
// A seal identifies one fully committed bank. Missing or torn is a cache miss;
// an I/O error is retried rather than mistaken for an empty archive.
uint64_t word64(const uint8_t *p) {
    return get_le32(p) | (uint64_t(get_le32(p + 4)) << 32);
}
bool load_seal(fs::FS &fs, uint32_t &seq, uint64_t &id) {
    seq = 0;
    id = 0;
    int fd = open_file(fs, Seal, O_RDONLY);
    if (fd < 0) return errno == ENOENT;
    uint8_t s[17];
    const auto n = ::read(fd, s, sizeof(s));
    if (n == 16 && get_le32(s + 12) == crc32_ieee(s, 12)) {
        seq = get_le32(s);
        id = word64(s + 4);
    }
    return !::close(fd) && n >= 0;
}
bool read_seal(fs::FS &fs, uint32_t seq, uint64_t id, bool &matches) {
    uint32_t sequence;
    uint64_t archive;
    const bool ok = load_seal(fs, sequence, archive);
    matches = ok && id && seq == sequence && id == archive;
    return ok;
}
bool seal(fs::FS &fs, uint32_t seq, uint64_t id) {
    uint8_t s[16];
    put_le32(s, seq); put_le32(s + 4, uint32_t(id)); put_le32(s + 8, uint32_t(id >> 32));
    put_le32(s + 12, crc32_ieee(s, 12));
    int fd = open_file(fs, Seal, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) return false;
    const bool ok = ::write(fd, s, sizeof(s)) == sizeof(s) && !::fsync(fd);
    return !::close(fd) && ok;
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
bool directory_mask(int fd, uint32_t pos, uint32_t first, uint32_t last, uint8_t (&mask)[32]) {
    if (!at(fd, pos)) return false;
    uint8_t slots[128];
    for (unsigned i = 0; i < 256; i += sizeof(slots) / 4) {
        if (::read(fd, slots, sizeof(slots)) != sizeof(slots)) return false;
        for (unsigned j = 0; j < sizeof(slots) / 4; ++j) {
            const uint32_t value = get_le32(slots + j * 4);
            if (!value) continue;
            if (value < first || value > last) return false;
            mask[(i + j) / 8] |= 1u << ((i + j) % 8);
        }
    }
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
    int fd = open_file(fs, Banks[slot], O_RDONLY);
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
                info.epoch = word64(h + 16);
                info.length = get_le32(h + 12);
                info.version = get_le32(h + 24);
                info.count = get_le32(h + 36);
                info.high_id = get_le32(h + 40);
                info.id = word64(h + 44);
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
    put_le32(p + BootPart, e.local_id);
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

bool decode(const uint8_t *row, Part &p) {
    if (get_le32(row + RowCheck) != crc32_ieee(row, RowCheck)) return false;
    p.first = get_le32(row); p.bytes = get_le32(row + 4);
    p.size = get_le32(row + 8); p.step = get_le32(row + 12);
    p.id = get_le32(row + BlockId); p.version = get_le32(row + BlockVersion);
    p.start = int64_t(word64(row + Axis)); p.end = int64_t(word64(row + 32));
    p.offset = int64_t(word64(row + 40)); p.utc_start_ms = int64_t(word64(row + 48));
    p.hold_ms = get_le16(row + 56); p.stride = row[58]; p.local_id = get_le32(row + BootPart);
    auto *s = row + Path;
    auto field = [&](auto &dest) {
        if (!memchr(s, 0, sizeof(dest))) return false;
        memcpy(dest, s, sizeof(dest)); s += sizeof(dest);
        return true;
    };
    return p.id && p.version && p.end > p.start &&
        field(p.path) && field(p.source) && field(p.peer) && field(p.serial) && field(p.device);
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
        reader = open_file(fs, Banks[prior & 1], O_RDONLY);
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

bool discard_seal(fs::FS &fs) {
    char path[64];
    return native(fs, Seal, path) && (!::unlink(path) || errno == ENOENT);
}

bool View::open(const Session &sd, Identity expected) {
    *this = {};
    BankInfo bank;
    if (!expected.id || !expected.version || !sd.run([&](fs::FS &fs) {
        uint32_t seq;
        uint64_t id;
        return load_seal(fs, seq, id) && seq && id == expected.id &&
            committed(fs, seq & 1, bank) && bank.seq == seq && bank.id == id &&
            bank.version == expected.version && bank.epoch && bank.epoch == card_epoch();
    })) return false;
    epoch_ = bank.epoch; id_ = bank.id; sequence_ = bank.seq;
    length_ = bank.length; rows_ = bank.count;
    return true;
}

template<class Operation> bool View::read(const Session &sd, Operation op) const {
    return sequence_ && sd.run([&](fs::FS &fs) {
        bool matches;
        if (epoch_ != card_epoch() || !read_seal(fs, sequence_, id_, matches) || !matches) return false;
        const int fd = open_file(fs, Banks[sequence_ & 1], O_RDONLY);
        if (fd < 0) return false;
        const bool ok = op(fd);
        return !::close(fd) && ok;
    });
}
bool View::directory(int fd, uint8_t group, uint32_t &pos) const {
    return pointer(fd, Head + 4 * group, pos) && (!pos ||
        (pos >= FirstRow + rows_ * Entry && pos <= length_ - Directory));
}
bool View::groups(const Session &sd, uint8_t (&mask)[32]) const {
    memset(mask, 0, sizeof(mask));
    return read(sd, [&](int fd) {
        return directory_mask(fd, Head, FirstRow + rows_ * Entry, length_ - Directory, mask);
    });
}
bool View::dates(const Session &sd, uint8_t group, uint8_t (&mask)[32]) const {
    memset(mask, 0, sizeof(mask));
    return read(sd, [&](int fd) {
        uint32_t pos;
        if (!directory(fd, group, pos)) return false;
        return !pos || directory_mask(fd, pos, FirstRow + rows_ * Entry, length_ - PageHeader, mask);
    });
}
bool View::page(const Session &sd, uint16_t day, uint32_t offset, Page &out) const {
    out.count = out.previous = 0;
    return read(sd, [&](int fd) {
        if (!offset) {
            uint32_t pos;
            if (!directory(fd, day >> 8, pos)) return false;
            if (!pos) return true;
            if (!pointer(fd, pos + 4 * (day & 255), offset)) return false;
            if (!offset) return true;
        }
        const uint32_t first = FirstRow + rows_ * Entry;
        uint8_t block[PageHeader + Batch * 4 + 4];
        if (offset < first || offset > length_ - PageHeader || !at(fd, offset) ||
            ::read(fd, block, PageHeader) != PageHeader) return false;
        const unsigned count = get_le16(block + 6);
        const auto prev = get_le32(block);
        if (!count || count > Batch || get_le16(block + 4) != day ||
            (prev && (prev < first || prev >= offset))) return false;
        const size_t tail = 4 * count + 4;
        if (::read(fd, block + PageHeader, tail) != ssize_t(tail) ||
            get_le32(block + PageHeader + tail - 4) != crc32_ieee(block, PageHeader + tail - 4)) return false;
        for (unsigned i = 0; i < count; ++i) {
            const uint32_t ordinal = get_le32(block + PageHeader + 4 * i);
            uint8_t row[Entry];
            if (ordinal >= rows_ || !at(fd, FirstRow + ordinal * Entry) ||
                ::read(fd, row, sizeof(row)) != sizeof(row) || !decode(row, out.rows[i])) return false;
            const auto &part = out.rows[i];
            if (day < Air10Clock::therapy_day(part.start / 1000) ||
                day > Air10Clock::therapy_day((part.end - 1) / 1000)) return false;
        }
        out.previous = prev; out.count = count;
        return true;
    });
}

ReportOximetry::RegistryTurn Build::step(const SdStorage::Session &sd, uint32_t version,
                                         Parts &rings, Parts &live, uint32_t rfiles, uint32_t lfiles) {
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
            if (!read_seal(fs, prev.seq, prev.id, sealed_base)) return false;
            int fd = open_file(fs, Banks[seq & 1], O_RDWR | O_CREAT | O_TRUNC);
            if (fd < 0) return false;
            const bool ok = write_at(fd, 0, zeroes, FirstRow);
            return !::close(fd) && ok;
        })) return T::Failed;
        sequence = seq;
        length = FirstRow;
        high_id = prev.high_id;
        changed = !sealed_base || prev.epoch != media || !prev.version || damaged == prev.seq;
        sealed_base = !changed;
        archive_id = sealed_base ? prev.id : 0;
        while (!archive_id) esp_fill_random(&archive_id, sizeof(archive_id));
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
        int fd = open_file(fs, Banks[sequence & 1], O_RDWR);
        if (fd < 0) {
            touched = errno == ENOENT;
            return false;
        }
        touched = true;
        const bool wrote = [&]() {
            if (::lseek(fd, 0, SEEK_END) != off_t(length)) return false;
            if (merging) return merge_rows(fs, fd, next, page, count, old, corrupt);
            if (!count) {
                if (card_epoch() != epoch || files_revision(FileScope::Oximetry) != rfiles ||
                    files_revision(FileScope::LiveOximetry) != lfiles) return false;
                bool trusted;
                if (sealed_base && (!read_seal(fs, sequence - 1, archive_id, trusted) || !trusted)) return false;
                uint8_t h[Head] = {'A','B','O','X','D','A','Y','2'};
                put_le32(h + 8, sequence); put_le32(h + 12, length);
                word64(h + 16, epoch); put_le32(h + 24, changed ? sequence : archive_version);
                put_le32(h + 28, days); put_le32(h + 32, refs);
                put_le32(h + 36, written); put_le32(h + 40, high_id);
                word64(h + 44, archive_id);
                put_le32(h + 52, crc32_ieee(h, 52));
                return !::fsync(fd) && write_at(fd, 0, h, sizeof(h)) && !::fsync(fd) &&
                    seal(fs, sequence, archive_id);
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
    // These tables are private to the builder until the identity is published.
    for (size_t i = written; i < next.written; ++i) {
        auto &e = i < rings.count ? rings.p[i] : live.p[i - rings.count];
        const auto *row = page + (i - written) * Entry;
        e.id = get_le32(row + BlockId);
        e.version = get_le32(row + BlockVersion);
    }
    *this = next;
    complete = !count;
    if (complete) {
        local_commit = sequence;
        if (changed) archive_version = sequence;
    }
    return complete ? T::Done : T::More;
}
}
#endif

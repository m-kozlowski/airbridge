#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_day_registry.h"
#include "air10_clock.h"
#include "crc.h"
#include <FS.h>
#include <algorithm>
#include <cerrno>
#include <climits>
#include <ctime>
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
constexpr char ScratchFiles[][36] = {"/airbridge/oxi-index/records.tmp", "/airbridge/oxi-index/blocks.tmp",
                                     "/airbridge/oxi-index/ranges.tmp", "/airbridge/oxi-index/clocks.tmp",
                                     "/airbridge/oxi-index/count.tmp"};
constexpr size_t Head = 56, Directory = 256 * 4, Entry = 336, PageHeader = 8, Batch = 6;
constexpr size_t GenerationHeader = PageHeader + 4, RowAddress = 6;
static_assert(sizeof(Page::rows) / sizeof(Part) == Batch);
struct BankInfo {
    uint64_t epoch = 0, id = 0;
    uint32_t seq = 0, count = 0, high_id = 0, version = 0, length = 0;
    bool monthly = false, mapped = false, direct = false;
    uint32_t bindings = 0;
    uint32_t days = 0, refs = 0;
};
constexpr size_t BlockId = 16, BlockVersion = 20, Axis = 24, Path = 60, BootPart = 328, RowCheck = 332;
constexpr uint32_t FirstRow = Head + Directory;
constexpr unsigned Locator = 12, MonthHeader = 20;
static_assert(sizeof(DeviceBinding) == 122);
constexpr unsigned BindingRow = sizeof(DeviceBinding) + 4, BindingFooter = 12;
constexpr unsigned RawEnd = Path + sizeof(Recording::path) + sizeof(Recording::source) +
                            sizeof(Recording::peer) + sizeof(Recording::serial);
constexpr unsigned Span = 20;
constexpr unsigned DayDirectory = 2 * Directory;
constexpr unsigned DaySlot = 12, DaySlots = 256 * DaySlot, CellBytes = 64;
constexpr uint8_t zeroes[DaySlots] = {};

using NativePath = char[128]; // Mount prefix plus the longest monthly bank filename.
bool native(fs::FS &fs, const char *file, NativePath &path) {
    const auto *mount = fs.mountpoint();
    if (!mount || !*mount || snprintf(path, sizeof(path), "%s%s", mount, file) >= int(sizeof(path))) {
        errno = EINVAL;
        return false;
    }
    return true;
}
int open_file(fs::FS &fs, const char *file, int flags) {
    NativePath path;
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
bool day_pointer(int fd, uint32_t base, uint16_t day, uint32_t &value) {
    uint8_t bytes[8];
    if (!at(fd, base + 8 * (day & 255)) || ::read(fd, bytes, sizeof(bytes)) != sizeof(bytes)) return false;
    value = get_le32(bytes);
    return value ? value >= MonthHeader && get_le32(bytes + 4) == crc32_ieee(bytes, 4) : !get_le32(bytes + 4);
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
            } else if (!memcmp(h, "ABOXDAY", 7) && h[7] >= '2' && h[7] <= '5' &&
                       get_le32(h + 52) == crc32_ieee(h, 52) &&
                       uint64_t(FirstRow) + uint64_t(get_le32(h + 36)) *
                           (h[7] == '2' ? Entry : Locator) <= uint64_t(st.st_size)) {
                info.monthly = h[7] != '2';
                info.mapped = h[7] >= '4';
                info.direct = h[7] == '5';
                info.seq = get_le32(h + 8);
                info.epoch = word64(h + 16);
                info.length = get_le32(h + 12);
                info.version = get_le32(h + 24);
                info.count = get_le32(h + 36);
                info.days = get_le32(h + 28);
                info.refs = get_le32(h + 32);
                info.high_id = get_le32(h + 40);
                info.id = word64(h + 44);
                if (info.mapped) {
                    uint8_t f[BindingFooter];
                    ok = at(fd, info.length - sizeof(f)) && ::read(fd, f, sizeof(f)) == sizeof(f);
                    if (ok) {
                        info.bindings = get_le32(f + 4);
                        const uint64_t bytes = uint64_t(info.bindings) * BindingRow + BindingFooter;
                        if (memcmp(f, "OXID", 4) || get_le32(f + 8) != crc32_ieee(f, 8) ||
                            bytes + FirstRow + uint64_t(info.count) * Locator > info.length) info = {};
                        else info.length -= bytes;
                    }
                }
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
                         {r.peer, sizeof(r.peer)}, {r.serial, sizeof(r.serial)}}) {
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

unsigned month_of(uint16_t day, unsigned *month_day = nullptr) {
    const time_t t = int64_t(day) * 86400;
    tm date{};
    gmtime_r(&t, &date);
    if (month_day) *month_day = date.tm_mday;
    return unsigned(date.tm_year - 70) * 12 + date.tm_mon;
}

// The root, not generation parity, selects the slot for each EDF day.
struct DayImage {
    uint32_t generation = 0, pages = 0;
    bool slot = false;
    bool load(const uint8_t *p) {
        generation = get_le32(p);
        const auto size = get_le32(p + 4);
        slot = size >> 31;
        pages = size & INT32_MAX;
        return generation && pages ? get_le32(p + 8) == crc32_ieee(p, 8) :
            !generation && !size && !get_le32(p + 8);
    }
    bool store(int fd, uint32_t address) const {
        uint8_t p[DaySlot];
        put_le32(p, generation); put_le32(p + 4, pages | (uint32_t(slot) << 31));
        put_le32(p + 8, crc32_ieee(p, 8));
        return write_at(fd, address, p, sizeof(p));
    }
};
bool day_image(int fd, uint32_t directory, uint16_t day, DayImage &image, bool *damaged = nullptr) {
    if (!directory) { image = {}; return true; }
    uint8_t p[DaySlot];
    if (!at(fd, directory + DaySlot * (day & 255)) || ::read(fd, p, sizeof(p)) != sizeof(p)) return false;
    if (image.load(p)) return true;
    if (damaged) *damaged = true;
    return false;
}
int open_day_file(fs::FS &fs, unsigned month, bool slot, int flags) {
    char path[48];
    snprintf(path, sizeof(path), "/airbridge/oxi-index/%c-%04u%02u.bin",
             slot ? 'y' : 'x', 1970 + month / 12, 1 + month % 12);
    return open_file(fs, path, flags);
}
bool day_cell(fs::FS &fs, uint16_t day, const DayImage &image, uint32_t index,
              uint8_t (&cell)[CellBytes], Build::DayWrites *dirty = nullptr) {
    unsigned month_day;
    const auto month = month_of(day, &month_day);
    // Eight pages of the same day per FAT sector. No in-place write shares
    // a data sector with another day's published pages.
    const uint64_t pos = ((uint64_t(index / 8) * 31 + month_day - 1) * 8 + index % 8) * CellBytes;
    if (pos + CellBytes > INT32_MAX) return false;
    const int fd = open_day_file(fs, month, image.slot, dirty ? O_CREAT | O_RDWR : O_RDONLY);
    if (fd < 0) return false;
    bool ok;
    if (dirty) {
        put_le32(cell, index); put_le16(cell + 4, day); put_le32(cell + PageHeader, image.generation);
        put_le32(cell + CellBytes - 4, crc32_ieee(cell, CellBytes - 4));
        dirty->slots[image.slot][month / 8] |= 1u << (month % 8);
        ok = write_at(fd, pos, cell, CellBytes);
    } else {
        ok = at(fd, pos) && ::read(fd, cell, CellBytes) == CellBytes &&
            get_le32(cell) == index && get_le16(cell + 4) == day && get_le16(cell + 6) &&
            get_le16(cell + 6) <= Batch && get_le32(cell + PageHeader) == image.generation &&
            get_le32(cell + CellBytes - 4) == crc32_ieee(cell, CellBytes - 4);
    }
    return !::close(fd) && ok;
}

// Stays open only inside one SD operation, including consecutive rows in
// the same month. Never reuse an inactive slot's file without truncating it.
struct MonthFile {
    fs::FS &fs;
    uint32_t sequence;
    uint8_t *created = nullptr;
    int fd = -1;
    unsigned current = UINT_MAX;
    uint32_t length = MonthHeader;
    bool damaged = false, dirty = false;
    ~MonthFile() { if (fd >= 0) ::close(fd); }
    bool save_length() {
        uint8_t h[MonthHeader]{'O','X','M','1'};
        put_le32(h + 4, sequence); put_le32(h + 8, current); put_le32(h + 12, length);
        put_le32(h + 16, crc32_ieee(h, 16));
        return write_at(fd, 0, h, sizeof(h));
    }
    bool finish() {
        const int file = fd;
        const bool ok = !dirty || save_length();
        fd = -1; current = UINT_MAX; dirty = false;
        return (file < 0 || !::close(file)) && ok;
    }
    bool select(unsigned month) {
        if (month >= sizeof(Build::months) * 8) { damaged = true; return false; }
        if (current == month) return true;
        if (!finish()) return false;
        char path[48];
        snprintf(path, sizeof(path), "/airbridge/oxi-index/%c-%04u%02u.bin",
                 sequence & 1 ? 'b' : 'a', 1970 + month / 12, 1 + month % 12);
        const auto bit = uint8_t(1u << (month % 8));
        const bool fresh = created && !(created[month / 8] & bit);
        fd = open_file(fs, path, fresh ? O_TRUNC | O_CREAT | O_RDWR : created ? O_RDWR : O_RDONLY);
        if (fd < 0) { damaged = errno == ENOENT; return false; }
        current = month;
        if (fresh) {
            length = MonthHeader;
            if (!save_length()) return false;
            created[month / 8] |= bit;
        } else {
            uint8_t h[MonthHeader];
            struct stat st{};
            const auto n = ::read(fd, h, sizeof(h));
            if (n < 0 || ::fstat(fd, &st)) return false;
            if (n != sizeof(h) || memcmp(h, "OXM1", 4) || get_le32(h + 4) != sequence ||
                get_le32(h + 8) != month || get_le32(h + 12) != st.st_size ||
                get_le32(h + 16) != crc32_ieee(h, 16)) { damaged = true; return false; }
            length = get_le32(h + 12);
        }
        return true;
    }
    bool append(const uint8_t *p, size_t n, uint32_t &offset) {
        if (uint64_t(length) + n > INT32_MAX || !write_at(fd, length, p, n)) return false;
        offset = length;
        length += n; dirty = true;
        return true;
    }
};

bool locator(int index, uint32_t ordinal, uint8_t (&loc)[Locator], bool &damaged) {
    if (!at(index, FirstRow + ordinal * Locator) || ::read(index, loc, Locator) != Locator) return false;
    damaged = get_le32(loc + 8) != crc32_ieee(loc, 8) || get_le32(loc + 4) < MonthHeader ||
              get_le16(loc) > get_le16(loc + 2);
    return !damaged;
}
bool month_row(MonthFile &month, uint16_t first_day, uint32_t offset, uint8_t *row) {
    if (offset < MonthHeader || !month.select(month_of(first_day)) || !at(month.fd, offset)) return false;
    const auto n = ::read(month.fd, row, Entry);
    if (n >= 0 && n != Entry) month.damaged = true;
    return n == Entry;
}
bool stored_row(int index, MonthFile &month, bool monthly, uint32_t ordinal, uint8_t *row) {
    if (!monthly) return at(index, FirstRow + ordinal * Entry) && ::read(index, row, Entry) == Entry;
    uint8_t loc[Locator];
    return locator(index, ordinal, loc, month.damaged) && month_row(month, get_le16(loc), get_le32(loc + 4), row);
}

bool prior_directory(int fd, unsigned group, uint32_t limit, uint32_t &dir, bool &damaged) {
    if (!pointer(fd, Head + 4 * group, dir)) return false;
    damaged = dir && (dir < FirstRow || uint64_t(dir) + DaySlots > limit);
    return !damaged;
}
bool inherit_dates(fs::FS &fs, int dst, Build &n, uint8_t (&groups)[32], bool &rescan) {
    const int src = open_file(fs, Banks[(n.sequence - 1) & 1], O_RDONLY);
    if (src < 0) return false;
    const bool ok = [&] {
        if (!n.inherit_group && !directory_mask(src, Head, FirstRow + n.previous_count * Locator,
                n.prior_length < DaySlots ? 0 : n.prior_length - DaySlots, groups)) {
            rescan = true;
            return false;
        }
        while (n.inherit_group < 256) {
            const auto group = n.inherit_group++;
            if (!(groups[group / 8] & (1u << (group % 8)))) continue;
            uint32_t dir;
            if (!prior_directory(src, group, n.prior_length, dir, rescan)) return false;
            if (!dir) continue;
            uint8_t buf[16 * DaySlot];
            if (n.length > INT32_MAX - DaySlots || !at(src, dir)) return false;
            for (unsigned pos = 0; pos < DaySlots; pos += sizeof(buf)) {
                if (::read(src, buf, sizeof(buf)) != sizeof(buf)) return false;
                for (unsigned i = 0; i < sizeof(buf); i += DaySlot) {
                    DayImage image;
                    if (!image.load(buf + i) || image.generation >= n.sequence) { rescan = true; return false; }
                }
                if (!write_at(dst, n.length + pos, buf, sizeof(buf))) return false;
            }
            if (!link(dst, Head + 4 * group, n.length)) return false;
            n.length += DaySlots;
            break; // At most one directory in this storage grant.
        }
        return true;
    }();
    return !::close(src) && ok;
}

bool add_day_page(fs::FS &fs, int fd, Build &n, Build::DayWrites &dirty, uint16_t date,
                  unsigned count, const uint8_t *addresses, bool &rescan) {
    const auto root = Head + 4 * (date >> 8);
    uint32_t dir;
    if (!pointer(fd, root, dir)) return false;
    if (!dir) {
        dir = n.length;
        if (dir > INT32_MAX - DaySlots || !write_at(fd, dir, zeroes, DaySlots) || !link(fd, root, dir)) return false;
        n.length += DaySlots;
    }
    DayImage current;
    if (!day_image(fd, dir, date, current)) return false;
    n.days += !current.pages;
    uint8_t cell[CellBytes]{};
    put_le16(cell + 6, count);
    memcpy(cell + GenerationHeader, addresses, count * RowAddress);
    if (current.pages == INT32_MAX) return false;
    if (current.generation != n.sequence) {
        DayImage old = current;
        if (n.prior_direct && (!n.inherit_days || !current.pages)) {
            const int src = open_file(fs, Banks[(n.sequence - 1) & 1], O_RDONLY);
            if (src < 0) return false;
            uint32_t prior;
            bool damaged = false;
            const bool ok = prior_directory(src, date >> 8, n.prior_length, prior, damaged) &&
                            day_image(src, prior, date, old, &damaged);
            if (::close(src) || (!ok && !damaged)) return false;
            // This date is already unreadable from the published root. Rebuild
            // it from verified rows; an I/O error alone never frees its slot.
            if (damaged || old.generation >= n.sequence) old = {};
        }
        uint8_t prior_cell[CellBytes];
        if (n.sealed_base && current.pages < old.pages &&
            day_cell(fs, date, old, current.pages, prior_cell) &&
            get_le16(prior_cell + 6) == count &&
            !memcmp(prior_cell + GenerationHeader, addresses, count * RowAddress)) {
            current.generation = old.generation;
            current.slot = old.slot;
        } else {
            // Until the new root is sealed the old slot stays readable. Copy
            // a previously matched prefix one page per subsequent SD grant.
            n.copy_day = date; n.copy_page = 0; n.copy_end = current.pages;
            n.copy_generation = old.generation; n.copy_slot = old.slot;
            if (n.inherit_days && current.pages) {
                if (!day_cell(fs, date, old, current.pages - 1, prior_cell)) { rescan = true; return false; }
                const unsigned previous = get_le16(prior_cell + 6);
                if (previous + count <= Batch) {
                    memcpy(cell + GenerationHeader, prior_cell + GenerationHeader, previous * RowAddress);
                    memcpy(cell + GenerationHeader + previous * RowAddress, addresses, count * RowAddress);
                    put_le16(cell + 6, previous + count);
                    --current.pages; --n.copy_end;
                }
            }
            current.generation = n.sequence;
            current.slot = old.pages ? !old.slot : bool(n.sequence & 1);
        }
    }
    if (current.generation == n.sequence && !day_cell(fs, date, current, current.pages, cell, &dirty)) return false;
    n.refs += count;
    ++current.pages;
    return current.store(fd, dir + (date & 255) * DaySlot);
}

// Both inputs use publish()'s ordering: BIN before live, then path and first byte.
int compare_key(const uint8_t *a, const uint8_t *b) {
    if (bool(a[58]) != bool(b[58])) return a[58] ? -1 : 1;
    if (int cmp = memcmp(a + Path, b + Path, sizeof(Recording::path))) return cmp;
    const auto x = get_le32(a), y = get_le32(b);
    return x == y ? 0 : x < y ? -1 : 1;
}
bool merge_rows(fs::FS &fs, int fd, Build &n, size_t total, uint8_t *rows, unsigned count, uint8_t *old,
                const uint32_t *ordinals, bool &corrupt) {
    const auto prior = n.sequence - 1;
    int reader = -1;
    if (n.previous_part < n.previous_count) {
        reader = open_file(fs, Banks[prior & 1], O_RDONLY);
        if (reader < 0) return false;
    }
    MonthFile base{fs, prior}, output{fs, n.sequence, n.months};
    unsigned used = 0, reads = 0;
    bool loaded = false;
    const bool ok = [&]() {
        while (used < count) {
            uint8_t *row = rows + used * Entry;
            const auto source = ordinals[used];
            const bool retained = source != UINT32_MAX;
            if (retained && (source < n.previous_part || source >= n.previous_count)) {
                corrupt = true;
                return false;
            }
            if (retained && source != n.previous_part) {
                n.changed = true; // The scan omitted deleted rows before this run.
                n.previous_part = source;
                loaded = false;
            }
            int cmp = 1;
            if (n.previous_part < n.previous_count) {
                if (!loaded) {
                    if (reads == Batch) break; // Deleted prefix can span many turns.
                    ++reads;
                    if (!stored_row(reader, base, n.prior_monthly, n.previous_part, old)) {
                        corrupt = base.damaged;
                        return false;
                    }
                    if (get_le32(old + RowCheck) != crc32_ieee(old, RowCheck)) {
                        corrupt = true;
                        return false;
                    }
                    loaded = true;
                }
                cmp = retained ? 0 : compare_key(old, row);
                if (cmp <= 0) { ++n.previous_part; loaded = false; }
                if (cmp < 0) { n.changed = true; continue; }
            }
            if (retained) {
                memcpy(row, old, Entry); // Already checked; keep its ID, version and CRC.
                ++used;
                continue;
            }
            if (cmp == 0) {
                put_le32(row + BlockId, get_le32(old + BlockId));
                const bool new_data = memcmp(row, old, BlockId) || memcmp(row + Axis, old + Axis, Path - Axis) ||
                    (n.local_commit == prior && get_le32(old + BootPart) != get_le32(row + BootPart));
                put_le32(row + BlockVersion, new_data ? n.sequence : get_le32(old + BlockVersion));
                n.changed |= new_data || memcmp(old + Path, row + Path, RawEnd - Path) != 0;
            } else {
                if (n.high_id == UINT32_MAX) return false;
                put_le32(row + BlockId, ++n.high_id);
                put_le32(row + BlockVersion, n.sequence);
                n.changed = true;
            }
            put_le32(row + RowCheck, crc32_ieee(row, RowCheck));
            ++used;
        }
        uint8_t locators[Batch * Locator];
        auto finish_span = [&](uint32_t end) {
            uint8_t span[Span];
            put_le32(span, n.first_block); put_le32(span + 4, end);
            word64(span + 8, n.utc_end); put_le32(span + 16, crc32_ieee(span, 16));
            return output.select(n.span_month) && write_at(output.fd, n.span_offset, span, sizeof(span));
        };
        for (unsigned i = 0; i < used; ++i) {
            const auto *row = rows + i * Entry;
            const auto first = Air10Clock::therapy_day(int64_t(word64(row + Axis)) / 1000);
            const auto end = int64_t(word64(row + 32));
            const auto last = Air10Clock::therapy_day((end - 1) / 1000);
            const auto m = month_of(first);
            const char *path = reinterpret_cast<const char *>(row + Path);
            if (!memchr(path, 0, sizeof(n.recording_path))) return false;
            if (strcmp(n.recording_path, path)) {
                if (*n.recording_path && !finish_span(n.written + i)) return false;
                if (!output.select(m) || !output.append(zeroes, Span, n.span_offset)) return false;
                strlcpy(n.recording_path, path, sizeof(n.recording_path));
                n.first_block = n.written + i; n.span_month = m;
                n.utc_end = int64_t(word64(row + 48));
            }
            // Live display freshness is not part of the SleepHQ overlap interval.
            n.utc_end = row[58] ? n.utc_end + end - int64_t(word64(row + Axis)) :
                end - int64_t(word64(row + 40)) * 1000 - (int(get_le16(row + 56)) - DefaultHold);
            uint32_t pos;
            if (last < first || !output.select(m) || !output.append(row, Entry, pos)) return false;
            auto *loc = locators + i * Locator;
            put_le16(loc, first); put_le16(loc + 2, last);
            put_le32(loc + 4, pos); put_le32(loc + 8, crc32_ieee(loc, 8));
        }
        if (used && n.written + used == total && !finish_span(total)) return false;
        if (used && !write_at(fd, n.length, locators, used * Locator)) return false;
        n.length += used * Locator;
        n.written += used;
        return true;
    }();
    return (reader < 0 || !::close(reader)) && output.finish() && base.finish() && ok;
}
}

bool discard_seal(fs::FS &fs) {
    NativePath path;
    return native(fs, Seal, path) && (!::unlink(path) || errno == ENOENT);
}

bool scratch_io(const Session &sd, Scratch table, bool write, uint64_t offset, void *data, size_t bytes,
                bool truncate_first) {
    const char *path = ScratchFiles[static_cast<unsigned>(table)];
    if (offset + bytes + sizeof(uint32_t) > INT32_MAX) return false;
    auto io = [&](fs::FS &fs) {
        const int fd = open_file(fs, path, write ? O_RDWR | (!offset && truncate_first ? O_TRUNC | O_CREAT : 0) : O_RDONLY);
        if (fd < 0) return false;
        bool ok = at(fd, offset) && (write ? ::write(fd, data, bytes) : ::read(fd, data, bytes)) == ssize_t(bytes);
        if (ok) {
            auto crc = crc32_ieee(static_cast<const uint8_t *>(data), bytes);
            uint32_t stored;
            ok = write ? ::write(fd, &crc, sizeof(crc)) == sizeof(crc) :
                 ::read(fd, &stored, sizeof(stored)) == sizeof(stored) && crc == stored;
        }
        return !::close(fd) && ok;
    };
    return write ? (offset || sd.ensure_parent(path, false)) && sd.mutate(path, io) : sd.run(io);
}
static bool remove_scratch(const Session &sd, unsigned first, unsigned last) {
    return sd.mutate(ScratchFiles[first], [&](fs::FS &fs) {
        for (unsigned i = first; i <= last; ++i) {
            NativePath full;
            if (!native(fs, ScratchFiles[i], full) || (::unlink(full) && errno != ENOENT)) return false;
        }
        return true;
    });
}
bool clear_scratch(const Session &sd) {
    return remove_scratch(sd, 0, unsigned(Scratch::Clocks));
}
bool clear_count_scratch(const Session &sd) {
    return remove_scratch(sd, unsigned(Scratch::ExportCount), unsigned(Scratch::ExportCount));
}

bool View::open(const Session &sd, Identity expected) {
    return open_bank(sd, expected, false);
}

bool View::open_published(const Session &sd, Identity expected) {
    return expected.sequence && open_bank(sd, expected, true);
}

bool View::open_bank(const Session &sd, Identity expected, bool published) {
    *this = {};
    BankInfo bank;
    if (!expected.id || !expected.version || !sd.run([&](fs::FS &fs) {
        uint32_t seq = expected.sequence;
        uint64_t id = expected.id;
        return (published || load_seal(fs, seq, id)) && seq && id == expected.id &&
            committed(fs, seq & 1, bank) && bank.seq == seq && bank.id == id &&
            bank.version == expected.version && bank.epoch && bank.epoch == card_epoch();
    })) return false;
    epoch_ = bank.epoch; id_ = bank.id; sequence_ = bank.seq;
    length_ = bank.length; rows_ = bank.count; monthly_ = bank.monthly;
    mapped_ = bank.mapped; bindings_ = bank.bindings; direct_ = bank.direct;
    published_ = published;
    return true;
}

bool View::device(int fd, Part &part, DeviceBinding &last) const {
    if (!mapped_ || !part.stride) return true;
    if (!*last.device || last.compare(part)) {
        uint32_t lo = 0, hi = bindings_;
        while (lo < hi) {
            const auto mid = lo + (hi - lo) / 2;
            uint8_t wire[BindingRow];
            if (!at(fd, length_ + mid * BindingRow) || ::read(fd, wire, sizeof(wire)) != sizeof(wire) ||
                crc32_ieee(wire, sizeof(last)) != get_le32(wire + sizeof(last))) return false;
            memcpy(&last, wire, sizeof(last));
            if (last.source[sizeof(last.source)-1] || last.peer[sizeof(last.peer)-1] ||
                last.serial[sizeof(last.serial)-1] || last.device[sizeof(last.device)-1] || !*last.device) return false;
            const int cmp = last.compare(part);
            if (!cmp) break;
            if (cmp < 0) lo = mid + 1;
            else hi = mid;
        }
        if (lo == hi) return false;
    }
    strlcpy(part.device, last.device, sizeof(part.device));
    return true;
}

template<class Operation> bool View::read(const Session &sd, Operation op) const {
    return sequence_ && sd.run([&](fs::FS &fs) {
        bool matches;
        if (epoch_ != card_epoch() || (!published_ &&
            (!read_seal(fs, sequence_, id_, matches) || !matches))) return false;
        const int fd = open_file(fs, Banks[sequence_ & 1], O_RDONLY);
        if (fd < 0) return false;
        const bool ok = [&]() {
            if (published_) {
                // A later rebuild may have reused this slot since open_bank().
                uint8_t h[Head];
                if (::read(fd, h, sizeof(h)) != sizeof(h) || get_le32(h + 8) != sequence_ ||
                    word64(h + 16) != epoch_ || word64(h + 44) != id_ ||
                    get_le32(h + 52) != crc32_ieee(h, 52)) return false;
            }
            return op(fs, fd);
        }();
        return !::close(fd) && ok;
    });
}
bool View::directory(int fd, uint8_t group, uint32_t &pos) const {
    return pointer(fd, Head + 4 * group, pos) && (!pos ||
        (pos >= FirstRow + rows_ * (monthly_ ? Locator : Entry) &&
         uint64_t(pos) + (direct_ ? DaySlots : monthly_ ? DayDirectory : Directory) <= length_));
}
bool View::blocks(const Session &sd, uint32_t ordinal, Page &out) const {
    out.count = 0;
    if (ordinal > rows_) return false;
    return read(sd, [&](fs::FS &fs, int fd) {
        MonthFile month{fs, sequence_};
        uint8_t row[Entry];
        for (; ordinal < rows_ && out.count < Batch; ++ordinal) {
            if (!stored_row(fd, month, monthly_, ordinal, row) || !decode(row, out.rows[out.count])) return false;
            ++out.count;
        }
        return month.finish();
    });
}
bool View::groups(const Session &sd, uint8_t (&mask)[32]) const {
    memset(mask, 0, sizeof(mask));
    return read(sd, [&](fs::FS &, int fd) {
        const unsigned size = direct_ ? DaySlots : monthly_ ? DayDirectory : Directory;
        return directory_mask(fd, Head, FirstRow + rows_ * (monthly_ ? Locator : Entry),
                              length_ < size ? 0 : length_ - size, mask);
    });
}
bool View::dates(const Session &sd, uint8_t group, uint8_t (&mask)[32]) const {
    memset(mask, 0, sizeof(mask));
    return read(sd, [&](fs::FS &, int fd) {
        uint32_t pos;
        if (!directory(fd, group, pos)) return false;
        if (!pos) return true;
        if (!monthly_) return directory_mask(fd, pos, FirstRow + rows_ * Entry, length_ - PageHeader, mask);
        if (!at(fd, pos)) return false;
        const unsigned width = direct_ ? DaySlot : 8;
        uint8_t slots[16 * DaySlot];
        for (unsigned i = 0; i < 256; i += 16) {
            if (::read(fd, slots, 16 * width) != ssize_t(16 * width)) return false;
            for (unsigned j = 0; j < 16; ++j) {
                const auto *slot = slots + width * j;
                if (direct_) {
                    DayImage image;
                    if (!image.load(slot) || image.generation > sequence_) return false;
                    if (image.pages) mask[(i + j) / 8] |= 1u << ((i + j) % 8);
                    continue;
                }
                const auto value = get_le32(slot), check = get_le32(slot + 4);
                if (!value && !check) continue;
                if (value < MonthHeader || check != crc32_ieee(slot, 4)) return false;
                mask[(i + j) / 8] |= 1u << ((i + j) % 8);
            }
        }
        return true;
    });
}
bool View::page(const Session &sd, uint16_t day, uint32_t offset, Page &out) const {
    out.count = out.previous = 0;
    return read(sd, [&](fs::FS &fs, int fd) {
        uint8_t block[CellBytes]{};
        if (direct_) {
            uint32_t group;
            DayImage image;
            if (!directory(fd, day >> 8, group) || !day_image(fd, group, day, image) ||
                image.generation > sequence_ || offset > image.pages) return false;
            if (!image.pages) return true;
            if (!day_cell(fs, day, image, (offset ? offset : image.pages) - 1, block)) return false;
        } else if (!offset) {
            uint32_t pos;
            if (!directory(fd, day >> 8, pos)) return false;
            if (!pos) return true;
            if (!(monthly_ ? day_pointer(fd, pos, day, offset) : pointer(fd, pos + 4 * (day & 255), offset))) return false;
            if (!offset) return true;
        }
        MonthFile month{fs, sequence_};
        if (!direct_) {
            if (monthly_ && !month.select(month_of(day))) return false;
            const int chain = monthly_ ? month.fd : fd;
            const uint32_t first = monthly_ ? MonthHeader : FirstRow + rows_ * Entry;
            if (offset < first || (!monthly_ && offset > length_ - PageHeader) || !at(chain, offset) ||
                ::read(chain, block, PageHeader) != PageHeader) return false;
            const auto n = get_le16(block + 6);
            const auto prev = get_le32(block);
            if (!n || n > Batch || get_le16(block + 4) != day || (prev && (prev < first || prev >= offset))) return false;
            const size_t tail = 4 * n + 4;
            if (::read(chain, block + PageHeader, tail) != ssize_t(tail) ||
                get_le32(block + PageHeader + tail - 4) != crc32_ieee(block, PageHeader + tail - 4)) return false;
        }
        const auto head = direct_ ? GenerationHeader : PageHeader;
        const size_t ref = direct_ ? RowAddress : 4;
        const unsigned count = get_le16(block + 6);
        const auto prev = get_le32(block);
        DeviceBinding last;
        for (unsigned i = 0; i < count; ++i) {
            const auto *address = block + head + ref * i;
            uint8_t row[Entry];
            if (direct_) {
                if (!month_row(month, get_le16(address), get_le32(address + 2), row)) return false;
            } else {
                const auto ordinal = get_le32(address);
                if (ordinal >= rows_ || !stored_row(fd, month, monthly_, ordinal, row)) return false;
            }
            if (!decode(row, out.rows[i]) || !device(fd, out.rows[i], last)) return false;
            const auto &part = out.rows[i];
            const auto start = Air10Clock::therapy_day(part.start / 1000);
            if ((direct_ && get_le16(address) != start) || day < start ||
                day > Air10Clock::therapy_day((part.end - 1) / 1000)) return false;
        }
        out.previous = prev; out.count = count;
        return month.finish();
    });
}

bool View::originals(const Session &sd, uint32_t &ordinal, Original (&batch)[6], unsigned &count) const {
    count = 0;
    if (!monthly_ || ordinal > rows_) return false;
    auto next = ordinal;
    uint8_t row[Entry];
    Part part;
    const bool ok = read(sd, [&](fs::FS &fs, int fd) {
        MonthFile month{fs, sequence_};
        DeviceBinding last;
        while (next < rows_ && count < Batch) {
            uint8_t loc[Locator], span[Span];
            if (!locator(fd, next, loc, month.damaged) || !month.select(month_of(get_le16(loc)))) return false;
            const auto offset = get_le32(loc + 4);
            if (offset < MonthHeader + Span || !at(month.fd, offset - Span) ||
                ::read(month.fd, span, Span) != Span || get_le32(span + 16) != crc32_ieee(span, 16) ||
                get_le32(span) != next || get_le32(span + 4) <= next || get_le32(span + 4) > rows_ ||
                ::read(month.fd, row, Entry) != Entry || !decode(row, part) || !device(fd, part, last)) return false;
            Original &o = batch[count++];
            o.live = !part.stride;
            strlcpy(o.source, part.source, sizeof(o.source));
            strlcpy(o.device, o.live ? part.source : part.device, sizeof(o.device));
            strlcpy(o.serial, part.serial, sizeof(o.serial));
            const char *name = strrchr(part.path, '/');
            if (!name || strlcpy(o.name, name + 1, sizeof(o.name)) >= sizeof(o.name)) return false;
            if (!o.live) {
                const auto len = strlen(o.name);
                if (len < 4 || strcmp(o.name + len - 4, ".bin")) return false;
                memcpy(o.name + len - 3, "csv", 3);
            }
            o.start = part.utc_start_ms; o.end = int64_t(word64(span + 8));
            if (o.end < o.start) return false;
            next = get_le32(span + 4);
        }
        return month.finish();
    });
    if (ok) ordinal = next;
    else count = 0;
    return ok;
}

ReportOximetry::RegistryTurn Build::step(const SdStorage::Session &sd, uint32_t version,
                                         const Input &input, uint32_t rfiles, uint32_t lfiles,
                                         uint32_t active_sequence) {
    using T = RegistryTurn;
    const auto media = card_epoch();
    if (!media || !version) return T::Failed;
    if (revision != version || epoch != media) {
        const auto last = epoch == media ? local_commit : 0, bad = epoch == media ? damaged : 0;
        const auto dates = epoch == media ? rebuild_dates : 0;
        *this = {};
        local_commit = last;
        damaged = bad;
        rebuild_dates = dates;
        revision = version;
        epoch = media;
    }
    if (complete) return T::Done;
    if (!sequence) {
        BankInfo slots[2]{};
        uint32_t base = active_sequence;
        if (!sd.ensure_parent(Banks[0], false) || !sd.run([&](fs::FS &fs) {
            if (!committed(fs, 0, slots[0]) || !committed(fs, 1, slots[1])) return false;
            if (!base) {
                uint32_t seq;
                uint64_t id;
                if (!load_seal(fs, seq, id)) return false;
                const auto &candidate = slots[seq & 1];
                // A reset may leave a newer header on the other bank, without its seal.
                base = seq && id && candidate.seq == seq && candidate.id == id &&
                    candidate.epoch == media ? seq : std::max(slots[0].seq, slots[1].seq);
            }
            return true;
        })) return T::Failed;
        const auto &prev = slots[base & 1];
        const auto seq = base + 1;
        if (input.prior_sequence && (base != input.prior_sequence || damaged == base ||
            prev.epoch != media || !prev.mapped)) return T::Rescan;
        bool lost_base = false;
        if (!seq || !sd.mutate(Banks[seq & 1], [&](fs::FS &fs) {
            if (!read_seal(fs, prev.seq, prev.id, sealed_base)) return false;
            sealed_base &= prev.seq == base;
            lost_base = input.prior_sequence && !sealed_base;
            if (lost_base) return false;
            int fd = open_file(fs, Banks[seq & 1], O_RDWR | O_CREAT | O_TRUNC);
            if (fd < 0) return false;
            const bool ok = write_at(fd, 0, zeroes, FirstRow);
            return !::close(fd) && ok;
        })) return lost_base ? T::Rescan : T::Failed;
        sequence = seq;
        input.dirty_days = {};
        prior_monthly = prev.monthly;
        prior_direct = prev.direct && prev.seq == base;
        prior_length = prev.length;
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
        inherit_days = prior_direct && sealed_base && rebuild_dates != base && input.identical_prefix == previous_count;
        if (inherit_days) {
            inherit_group = 0;
            part = previous_count;
            days = prev.days; refs = prev.refs;
        }
        changed |= previous_count != input.count;
        return T::More;
    }

    // Assemble the page on ring_csv, before entering the SD worker callback.
    auto next = *this;
    uint8_t page[PageHeader + Batch * Entry + 4]{};
    uint8_t old[Entry];
    uint32_t ordinals[Batch];
    const auto total = input.count;
    const bool merging = written < total;
    unsigned date = 0, count = 0;
    if (merging) {
        for (size_t i = written; i < total && count < Batch; ++i) {
            Part row;
            if (!input.next(input.context, i, row, ordinals[count])) return T::Failed;
            if (ordinals[count] == UINT32_MAX) encode(page + count * Entry, row, row);
            ++count;
        }
    }
    bool touched = false, corrupt = false, rescan = false, committed_header = false;
    const bool ok = sd.mutate(Banks[sequence & 1], [&](fs::FS &fs) {
        int fd = open_file(fs, Banks[sequence & 1], O_RDWR);
        if (fd < 0) {
            touched = errno == ENOENT;
            return false;
        }
        touched = true;
        const bool wrote = [&]() {
            if (::lseek(fd, 0, SEEK_END) != off_t(length)) return false;
            if (merging) return merge_rows(fs, fd, next, total, page, count, old, ordinals, corrupt);
            if (next.inherit_group < 256) return inherit_dates(fs, fd, next, input.dirty_days.inherited_groups, rescan);
            if (next.copy_page < next.copy_end) {
                uint8_t cell[CellBytes];
                DayImage src{next.copy_generation, next.copy_end, next.copy_slot};
                DayImage dst{sequence, next.copy_end, !next.copy_slot};
                const auto i = next.copy_page++;
                if (!day_cell(fs, next.copy_day, src, i, cell)) { rescan = true; return false; }
                return day_cell(fs, next.copy_day, dst, i, cell, &input.dirty_days);
            }
            if (next.part < total) {
                while (next.part < total && count < Batch) {
                    uint8_t loc[Locator];
                    bool bad;
                    if (!locator(fd, next.part, loc, bad)) return false;
                    const unsigned d = next.continuing ? next.day : get_le16(loc);
                    if (count && d != date) break;
                    date = d;
                    auto *address = page + GenerationHeader + count++ * RowAddress;
                    put_le16(address, get_le16(loc));
                    put_le32(address + 2, get_le32(loc + 4));
                    next.continuing = d < get_le16(loc + 2);
                    if (next.continuing) next.day = d + 1;
                    else ++next.part;
                }
            }
            if (!count) {
                while (next.sync_day_file < sizeof(input.dirty_days.slots) * 8) {
                    const unsigned file = next.sync_day_file++, m = file / 2;
                    if (!(input.dirty_days.slots[file % 2][m / 8] & (1u << (m % 8)))) continue;
                    const int day_fd = open_day_file(fs, m, file % 2, O_RDWR);
                    if (day_fd < 0) return false;
                    const bool synced = !::fsync(day_fd);
                    return !::close(day_fd) && synced;
                }
                while (next.sync_month < sizeof(months) * 8) {
                    unsigned m = next.sync_month++;
                    if (!(months[m / 8] & (1u << (m % 8)))) continue;
                    MonthFile month{fs, sequence, next.months};
                    return month.select(m) && !::fsync(month.fd) && month.finish();
                }
                if (card_epoch() != epoch || files_revision(FileScope::Oximetry) != rfiles ||
                    files_revision(FileScope::LiveOximetry) != lfiles) return false;
                bool trusted;
                if (sealed_base && (!read_seal(fs, sequence - 1, archive_id, trusted) || !trusted)) return false;
                if (next.bindings_written < input.devices) {
                    const auto n = std::min<size_t>(Batch, input.devices - next.bindings_written);
                    if (uint64_t(length) + n * BindingRow + BindingFooter > INT32_MAX) return false;
                    for (size_t i = 0; i < n; ++i) {
                        auto dst = page + i * BindingRow;
                        const auto &binding = input.binding(input.context, next.bindings_written++);
                        memcpy(dst, &binding, sizeof(binding));
                        put_le32(dst + sizeof(binding), crc32_ieee(dst, sizeof(binding)));
                    }
                    next.length += n * BindingRow;
                    return write_at(fd, length, page, n * BindingRow);
                }
                uint8_t f[BindingFooter] = {'O','X','I','D'};
                put_le32(f + 4, next.bindings_written); put_le32(f + 8, crc32_ieee(f, 8));
                if (uint64_t(length) + sizeof(f) > INT32_MAX || !write_at(fd, length, f, sizeof(f))) return false;
                next.length += sizeof(f);
                uint8_t h[Head] = {'A','B','O','X','D','A','Y','5'};
                put_le32(h + 8, sequence); put_le32(h + 12, next.length);
                word64(h + 16, epoch); put_le32(h + 24, changed ? sequence : archive_version);
                put_le32(h + 28, days); put_le32(h + 32, refs);
                put_le32(h + 36, written); put_le32(h + 40, high_id);
                word64(h + 44, archive_id);
                put_le32(h + 52, crc32_ieee(h, 52));
                committed_header = !::fsync(fd) && write_at(fd, 0, h, sizeof(h)) && !::fsync(fd) &&
                    seal(fs, sequence, archive_id);
                return committed_header;
            }
            return add_day_page(fs, fd, next, input.dirty_days, date, count, page + GenerationHeader, rescan);
        }();
        const bool closed = !::close(fd) && wrote;
#if AB_USB_MSC_ENABLED
        if (closed && committed_header) oximetry_reconciled();
#endif
        return closed;
    });
    if (!ok) {
        // Revocation before the callback did not touch the cursor. A failed
        // in-place directory write requires rebuilding the private bank.
        if (touched) {
            if (corrupt) damaged = sequence - 1;
            if (rescan) rebuild_dates = sequence - 1;
            sequence = revision = 0;
        }
        // Rebuild a bad day directory from this scan's verified rows. Its
        // damage does not invalidate the original recordings or their keys.
        return rescan && inherit_days && sd.valid() ? T::More : T::Failed;
    }
    next.complete = committed_header;
    *this = next;
    if (complete) {
        local_commit = sequence;
        if (changed) archive_version = sequence;
    }
    return complete ? T::Done : T::More;
}
}
#endif

#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "report_artifact_builder.h"
#include "crc.h"
#include "debug_log.h"
#include "hex_util.h"
#include "memory_manager.h"
#include "report_paths.h"
#include "storage_banks.h"
#include <FS.h>
#include <mbedtls/sha256.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <new>

namespace ReportArtifact {
namespace Paths = EdfReport::Paths;

using Digest = StorageBanks::Digest;

namespace {
constexpr size_t PATH_BYTES = 192;
constexpr size_t REFERENCE_BYTES = 116;

bool named_path(const char *prefix, const char *suffix, char (&out)[PATH_BYTES]) {
    const int count = snprintf(out, sizeof(out), "%s.%s", prefix, suffix);
    return count > 0 && size_t(count) < sizeof(out);
}
bool reference_path(const char *prefix, const uint8_t key[32], char (&out)[PATH_BYTES]) {
    char text[65];
    return aircannect::hex_encode(key, 32, text, sizeof(text), aircannect::HexCase::Lower) &&
        snprintf(out, sizeof(out), "%s.%s.ref", prefix, text) < int(sizeof(out));
}
bool content_path(const char *prefix, const uint8_t hash[32], char (&out)[PATH_BYTES], bool document = false) {
    char text[65];
    const char *end = strrchr(prefix, '/');
    if (!end || !aircannect::hex_encode(hash, 32, text, sizeof(text), aircannect::HexCase::Lower)) return false;
    return snprintf(out, sizeof(out), "%.*s/%.*s%s%s.%s", int(end - prefix), prefix,
        document ? 2 : 0, text, document ? "/" : "", text, document ? "abp" : "abt") < int(sizeof(out));
}

void reference_bytes(const uint8_t key[32], const Publication &publication,
                     uint8_t (&bytes)[REFERENCE_BYTES]) {
    memset(bytes, 0, sizeof(bytes));
    memcpy(bytes, "ABAREF01", 8);
    SdStorage::put_le32(bytes + 8, publication.bytes);
    memcpy(bytes + 12, key, 32);
    memcpy(bytes + 44, publication.digest, 32);
    memcpy(bytes + 76, publication.source, 32);
    SdStorage::put_le32(bytes + 112, crc32_ieee(bytes, 112));
}
}  // namespace

bool fingerprint(const uint8_t *bytes, size_t length, uint8_t out[32]) {
    return mbedtls_sha256(bytes, length, out, 0) == 0;
}

namespace {
constexpr size_t DAY_HEADER = 64, DAY_ROW = 128, DAY_FOOTER = 32;
constexpr uint32_t DAY_MAX_ROWS = 65535;

bool day_prefix(const char *prefix) { return Paths::day_from_path(prefix) != nullptr; }
bool alias_path(const char *prefix, uint32_t alias, bool document, char (&out)[PATH_BYTES]) {
    const char *end = strrchr(prefix, '/');
    return end && snprintf(out, sizeof(out), "%.*s/%08lx.%s", int(end - prefix), prefix,
        static_cast<unsigned long>(alias), document ? "abp" : "abt") < int(sizeof(out));
}
bool bank_path(const char *prefix, unsigned bank, char (&out)[PATH_BYTES]) {
    const char *end = strrchr(prefix, '/');
    return end && snprintf(out, sizeof(out), "%.*s/daytab%u.bin", int(end - prefix), prefix, bank) < int(sizeof(out));
}

void encode_row(const DayRecord &row, uint8_t *out) {
    memset(out, 0, DAY_ROW);
    out[0] = row.kind; out[1] = row.tag; out[2] = row.flags;
    SdStorage::put_le32(out + 4, row.alias);
    SdStorage::put_le32(out + 8, row.bytes);
    SdStorage::put_le32(out + 12, row.generation);
    memcpy(out + 16, row.key, 32); memcpy(out + 48, row.digest, 32); memcpy(out + 80, row.source, 32);
    SdStorage::put_le32(out + 112, row.date);
    SdStorage::put_le32(out + 116, row.clock);
    SdStorage::put_le32(out + 120, row.name_generation);
    SdStorage::put_le32(out + 124, crc32_ieee(out, 124));
}
bool decode_row(const uint8_t *in, DayRecord &row) {
    if (in[3] || in[0] < DayRecord::DocumentRow || in[0] > DayRecord::TileRow ||
        in[1] > DayRecord::CheckpointSad || (in[2] & ~(DayRecord::Refused | DayRecord::Retired)) ||
        crc32_ieee(in, 124) != SdStorage::get_le32(in + 124)) return false;
    row.kind = in[0]; row.tag = in[1]; row.flags = in[2];
    row.alias = SdStorage::get_le32(in + 4); row.bytes = SdStorage::get_le32(in + 8);
    row.generation = SdStorage::get_le32(in + 12);
    memcpy(row.key, in + 16, 32); memcpy(row.digest, in + 48, 32); memcpy(row.source, in + 80, 32);
    row.date = SdStorage::get_le32(in + 112); row.clock = SdStorage::get_le32(in + 116);
    row.name_generation = SdStorage::get_le32(in + 120);
    return row.bytes && row.generation;
}

bool row_identity(const char *prefix, bool document, DayRecord &row) {
    const char *name = strrchr(prefix, '/');
    if (!name || !*++name) return false;
    row.kind = document ? DayRecord::DocumentRow : DayRecord::TileRow;
    if (document && !fingerprint(reinterpret_cast<const uint8_t *>(name), strlen(name), row.source)) return false;
    const size_t length = strlen(name);
    const bool refused = length > 8 && !strcmp(name + length - 8, ".refused");
    row.flags = refused ? DayRecord::Refused : 0;
    if (!strcmp(name, "day") || !strcmp(name, "day.refused")) { row.tag = DayRecord::Day; return true; }
    unsigned period = 0; int used = 0;
    if (sscanf(name, "period-%u%n", &period, &used) == 1 &&
        (!name[used] || !strcmp(name + used, ".refused"))) {
        row.tag = DayRecord::Period; row.clock = period; return true;
    }
    if (length < 15 || strspn(name, "0123456789") != 8 || name[8] != '_' ||
        strspn(name + 9, "0123456789") != 6) return document;
    for (unsigned i = 0; i < 8; ++i) row.date = row.date * 10 + name[i] - '0';
    for (unsigned i = 9; i < 15; ++i) row.clock = row.clock * 10 + name[i] - '0';
    const char *tail = name + 15;
    if (*tail == '_') {
        if (!strncmp(tail, "_BRP", 4)) row.tag = DayRecord::Brp;
        else if (!strncmp(tail, "_PLD", 4)) row.tag = DayRecord::Pld;
        else if (!strncmp(tail, "_SAD", 4)) row.tag = DayRecord::Sad;
        else return false;
        tail += 4;
    }
    if (!strncmp(tail, ".g", 2)) {
        tail += 2;
        if (*tail < '0' || *tail > '9') return false;
        uint64_t generation = 0;
        while (*tail >= '0' && *tail <= '9') { generation = generation * 10 + *tail++ - '0'; if (generation > UINT32_MAX) return false; }
        row.name_generation = uint32_t(generation);
    }
    if (!document) return !*tail && row.tag >= DayRecord::Brp && row.tag <= DayRecord::Sad;
    if (!strcmp(tail, ".events")) row.tag = DayRecord::Events;
    else if (!strcmp(tail, ".histograms")) row.tag = DayRecord::Histograms;
    else if (!strcmp(tail, ".checkpoint") && row.tag >= DayRecord::Brp && row.tag <= DayRecord::Sad)
        row.tag += DayRecord::CheckpointBrp - DayRecord::Brp;
    return true;
}
bool same_name(const DayRecord &a, const DayRecord &b) {
    if (a.kind != b.kind || a.tag != b.tag || a.date != b.date || a.clock != b.clock ||
        a.name_generation != b.name_generation || ((a.flags ^ b.flags) & DayRecord::Refused)) return false;
    return a.kind != DayRecord::DocumentRow || !memcmp(a.source, b.source, 32);
}

uint32_t table_day(const char *prefix) {
    const char *date = Paths::day_from_path(prefix);
    uint32_t value = 0;
    if (date) for (unsigned i = 0; i < 8; ++i) value = value * 10 + date[i] - '0';
    return value;
}
}  // namespace

struct DayTables::State {
    struct Slot {
        StorageBanks::Bank<Lookup> bank;
        DayRecord *rows = nullptr;
        uint32_t filled = 0;
        bool complete = false;
        void clear() {
            aircannect::Memory::free(rows);
            rows = nullptr; filled = 0; complete = false; bank = {};
        }
        bool matches(const StorageBanks::Bank<Lookup> &other) const {
            return bank.generation == other.generation && bank.count == other.count &&
                !memcmp(bank.digest, other.digest, sizeof(bank.digest));
        }
    } slots[2];
    uint64_t card = 0;
    uint32_t mount = 0, files = 0, writes = 0, day = 0;
    ~State() { for (auto &slot : slots) slot.clear(); }
};

namespace {
// StorageBrowser also resolves aliases on its own task. Only the day
// producer may borrow its job's rows, even while that other reader runs.
thread_local DayTables::State *active_tables;
uint32_t bank_writes;
}  // namespace
void DayTables::discard() { ++bank_writes; }
DayTables::~DayTables() {
    if (state) { state->~State(); aircannect::Memory::free(state); }
}
DayTables::Scope::Scope(DayTables *tables) : previous(active_tables) {
    if (tables && !tables->state) {
        if (void *memory = aircannect::Memory::alloc_large(sizeof(State), false))
            tables->state = new (memory) State;
    }
    active_tables = tables ? tables->state : nullptr;
    if (!active_tables) return;
    auto &s = *active_tables;
    const auto card = SdStorage::card_epoch();
    const auto mount = SdStorage::mount_revision();
    const auto files = SdStorage::files_revision(SdStorage::FileScope::Reports);
    if (s.card != card || s.mount != mount || s.files != files || s.writes != bank_writes) {
        for (auto &slot : s.slots) slot.clear();
        s.card = card; s.mount = mount; s.files = files; s.writes = bank_writes;
        s.day = 0;
    }
}
DayTables::Scope::~Scope() { active_tables = previous; }

namespace {
struct DayBankTraits {
    using State = Lookup;
    using Row = DayRecord;
    static constexpr size_t PATH_BYTES = 192, ROW_BYTES = DAY_ROW;
    static constexpr uint32_t MAX_ROWS = DAY_MAX_ROWS;
    static constexpr uint16_t VERSION = 1;
    static constexpr char MAGIC[] = "ABRDAY01";
    using Bank = StorageBanks::Bank<State>;
    static DayTables::State::Slot *saved(const char *prefix, unsigned slot) {
        if (!active_tables) return nullptr;
        auto &s = *active_tables;
        const auto day = table_day(prefix);
        if (!s.day) s.day = day;
        return s.day == day ? &s.slots[slot] : nullptr;
    }
    static void missing(const char *prefix, unsigned slot) {
        if (auto *s = saved(prefix, slot)) { s->clear(); s->complete = true; }
    }
    static void begin_rows(const char *prefix, unsigned slot, const Bank &bank) {
        if (auto *s = saved(prefix, slot)) {
            s->clear();
            s->bank = bank;
            const size_t bytes = bank.count * sizeof(Row);
            if (bytes) s->rows = static_cast<Row *>(aircannect::Memory::alloc_large(bytes, false));
        }
    }
    static Row *row_block(const char *prefix, unsigned slot, const Bank &bank, uint32_t offset) {
        auto *s = saved(prefix, slot);
        if (!s || !s->rows || s->filled != offset || !s->matches(bank)) return nullptr;
        return s->rows + offset;
    }
    static void finish_rows(const char *prefix, unsigned slot, const Bank &bank) {
        if (auto *s = saved(prefix, slot); s && s->matches(bank) && s->filled == bank.count) {
            s->bank = bank;
            s->complete = bank.state == Lookup::Ready;
        }
    }
    static void before_write(const char *prefix, unsigned slot) {
        ++bank_writes;
        if (active_tables) {
            active_tables->writes = bank_writes;
            if (auto *s = saved(prefix, slot)) s->clear();
        }
    }
    static bool path(const char *prefix, unsigned bank, char (&out)[PATH_BYTES]) {
        return bank_path(prefix, bank, out);
    }
    static uint32_t identity(const char *prefix) { return table_day(prefix); }
    static bool decode(const uint8_t *bytes, Row &row) { return decode_row(bytes, row); }
    static void encode(const Row &row, uint8_t *bytes) { encode_row(row, bytes); }
    static void retire(Row &row) { row.flags |= DayRecord::Retired; }
    static bool retain(Row &row, const Row &added) {
        if (row.kind == DayRecord::DocumentRow && same_name(row, added) &&
            (row.generation & 1) == (added.generation & 1)) retire(row);
        return true;
    }
};
using Bank = StorageBanks::Bank<Lookup>;
using BankRead = StorageBanks::Read<DayBankTraits>;
using BankBuffer = StorageBanks::Buffer<DayBankTraits>;
using BankWalk = StorageBanks::Walk<DayBankTraits, StorageBanks::SessionIo, false, true>;
using StorageBanks::chosen_bank;
using StorageBanks::bank_failure;

struct DaySearch {
    const DayRecord *identity = nullptr;
    const uint8_t *key = nullptr, *digest = nullptr;
    bool document = false;
    DayRecord found[2];
    bool matched[2] = {};
};
bool search_row(const DayRecord &row, void *opaque) {
    auto &search = *static_cast<DaySearch *>(opaque);
    if (search.digest) {
        if ((row.kind == DayRecord::DocumentRow) != search.document || memcmp(row.digest, search.digest, 32)) return true;
    } else {
        if (!same_name(row, *search.identity) || (row.flags & DayRecord::Retired) ||
            (search.key && memcmp(row.key, search.key, 32))) return true;
    }
    const unsigned slot = row.kind == DayRecord::DocumentRow && !search.digest ? row.generation & 1 : 0;
    if (!search.matched[slot] || row.generation >= search.found[slot].generation) {
        search.found[slot] = row; search.matched[slot] = true;
    }
    return true;
}
struct DaySearchWork {
    BankWalk walk;
    DaySearch candidate;
    BankRead io;
};
constexpr size_t DAY_SEARCH_BYTES = (sizeof(DaySearchWork) + alignof(DaySearchWork) - 1) &
    ~(alignof(DaySearchWork) - 1);
static_assert(DAY_SEARCH_BYTES + DAY_ROW <= SdStorage::READ_CHUNK_BYTES,
    "day search and rows share the existing read allocation");

Lookup find_day(const SdStorage::Session &session, const char *prefix, DaySearch &search, uint8_t *block) {
    // The caller owns the allocation; destruction releases only the reader.
    auto *storage = new (block) DaySearchWork;
    const auto destroy = [](DaySearchWork *work) { work->~DaySearchWork(); };
    std::unique_ptr<DaySearchWork, decltype(destroy)> workspace(storage, destroy);
    auto &walk = storage->walk;
    auto &candidate = storage->candidate;
    block += DAY_SEARCH_BYTES;
    uint32_t selected = 0;
    for (unsigned slot = 0; slot < 2; ++slot) {
        candidate = {};
        candidate.identity = search.identity; candidate.key = search.key;
        candidate.digest = search.digest; candidate.document = search.document;
        do {
            const auto state = walk.walk(session, prefix, search_row, &candidate, block, nullptr,
                storage->io, SdStorage::READ_CHUNK_BYTES - DAY_SEARCH_BYTES, true);
            if (state == Lookup::Failed) return state;
        } while (walk.walk_phase == slot);
        const auto &bank = walk.banks[slot];
        if (bank.state == Lookup::Ready && bank.generation > selected) {
            search = candidate; selected = bank.generation;
        }
    }
    if (chosen_bank(walk.banks) < 0) {
        const auto &first = walk.banks[1];
        // An interrupted very first commit has no previously published rows.
        // Its checked header identifies the day and generation, even without
        // the footer. The normal writer verifies any already installed alias.
        if (walk.banks[0].state == Lookup::Missing && first.state == Lookup::Invalid &&
            first.torn && !first.foreign && first.generation == 1) return Lookup::Missing;
        return bank_failure(walk.banks);
    }
    return search.matched[0] || search.matched[1] ? Lookup::Ready : Lookup::Missing;
}

} // namespace

bool day_record_prefix(const char *directory, const DayRecord &row, char (&out)[96]) {
    const char *suffix = nullptr;
    switch (row.tag) {
    case DayRecord::Day: snprintf(out, sizeof(out), "%s/day%s", directory, row.flags & DayRecord::Refused ? ".refused" : ""); return strlen(out) < sizeof(out) - 1;
    case DayRecord::Period: snprintf(out, sizeof(out), "%s/period-%lu%s", directory, static_cast<unsigned long>(row.clock), row.flags & DayRecord::Refused ? ".refused" : ""); return strlen(out) < sizeof(out) - 1;
    case DayRecord::Events: suffix = ".events"; break;
    case DayRecord::Histograms: suffix = ".histograms"; break;
    case DayRecord::Brp: case DayRecord::CheckpointBrp: suffix = "_BRP"; break;
    case DayRecord::Pld: case DayRecord::CheckpointPld: suffix = "_PLD"; break;
    case DayRecord::Sad: case DayRecord::CheckpointSad: suffix = "_SAD"; break;
    default: return false;
    }
    const bool document = row.tag == DayRecord::Events || row.tag == DayRecord::Histograms;
    const int written = snprintf(out, sizeof(out), "%s/%08lu_%06lu%s", directory,
        static_cast<unsigned long>(row.date), static_cast<unsigned long>(row.clock), document ? "" : suffix);
    if (written < 0 || size_t(written) >= sizeof(out)) return false;
    size_t used = strlen(out);
    if (row.name_generation) used += snprintf(out + used, sizeof(out) - used, ".g%lu", static_cast<unsigned long>(row.name_generation));
    if (used >= sizeof(out)) return false;
    if (document) used += snprintf(out + used, sizeof(out) - used, "%s", suffix);
    else if (row.tag >= DayRecord::CheckpointBrp) used += snprintf(out + used, sizeof(out) - used, ".checkpoint");
    return used < sizeof(out);
}

struct DayRead::Work : BankWalk {};
DayRead::~DayRead() {
    if (work) { work->~Work(); aircannect::Memory::free(work); }
}

Lookup day_records(const SdStorage::Session &session, const char *prefix, DayVisitor visitor, void *context,
                   bool (*cancelled)(void *), DayRead *resume) {
    auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!block) return Lookup::Failed;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
    BankBuffer scratch(block);
    DayRead::Work local;
    if (resume && !resume->work) {
        void *memory = aircannect::Memory::alloc_large(sizeof(DayRead::Work));
        if (!memory) return Lookup::Failed;
        resume->work = new (memory) DayRead::Work;
    }
    auto &work = resume ? *resume->work : local;
    for (;;) {
        if (work.walk_phase == 2 && work.newest < 0) {
            work.newest = chosen_bank(work.banks);
            if (work.newest < 0 || work.banks[0].foreign || work.banks[1].foreign ||
                (work.banks[0].state == Lookup::Invalid && !work.banks[0].torn) ||
                (work.banks[1].state == Lookup::Invalid && !work.banks[1].torn)) return Lookup::Invalid;
        }
        const auto state = work.walk(session, prefix, work.walk_phase < 2 ? nullptr : visitor, context, block, cancelled, *scratch.io, BankBuffer::capacity);
        if (state != Lookup::Missing) return state;
    }
}

struct DayPrune::Work : StorageBanks::Rewrite<DayBankTraits, StorageBanks::SessionIo, false, false, false, true> {};

DayPrune::~DayPrune() {
    if (work) { work->~Work(); aircannect::Memory::free(work); }
}
bool day_prune(const SdStorage::Session &session, const char *prefix, DayVisitor keep, void *context,
               bool (*cancelled)(void *), DayPrune *resume) {
    auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!block) return false;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
    BankBuffer scratch(block);
    DayPrune::Work local;
    if (resume && !resume->work) {
        void *memory = aircannect::Memory::alloc_large(sizeof(DayPrune::Work));
        if (!memory) return false;
        resume->work = new (memory) DayPrune::Work;
    }
    for (;;) {
        auto &work = resume ? *resume->work : local;
        const auto phase = work.phase;
        const auto walk_phase = work.walk_phase;
        const bool validated_header = work.validated_header;
        const uint32_t offset = work.offset, written = work.written, count = work.count;
        const int source = work.source;
        if (work.step(session, prefix, keep, context, block, *scratch.io, BankBuffer::capacity, cancelled)) return true;
        if ((cancelled && cancelled(context)) ||
            (phase == work.phase && walk_phase == work.walk_phase && validated_header == work.validated_header &&
             offset == work.offset && written == work.written &&
             count == work.count && source == work.source)) return false;
    }
}

Lookup resolve_content(const SdStorage::Session &session, const char *prefix,
                       const uint8_t digest[32], bool document, char (&out)[192]) {
    if (!day_prefix(prefix)) return content_path(prefix, digest, out, document) ? Lookup::Ready : Lookup::Invalid;
    auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!block) return Lookup::Failed;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
    DaySearch search; search.digest = digest; search.document = document;
    const auto state = find_day(session, prefix, search, block);
    if (state != Lookup::Ready) return state;
    return alias_path(prefix, search.found[0].alias, document, out) ? Lookup::Ready : Lookup::Invalid;
}

Lookup lookup_reference(const SdStorage::Session &session, const char *prefix,
                        const uint8_t key[32], Publication &out) {
    out = {};
    if (day_prefix(prefix)) {
        auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
        if (!block) return Lookup::Failed;
        std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
        DayRecord identity;
        if (!row_identity(prefix, false, identity)) return Lookup::Invalid;
        DaySearch search; search.identity = &identity; search.key = key;
        const auto state = find_day(session, prefix, search, block);
        if (state != Lookup::Ready) return state;
        out.bytes = search.found[0].bytes; out.alias = search.found[0].alias;
        memcpy(out.digest, search.found[0].digest, 32); memcpy(out.source, search.found[0].source, 32);
        return Lookup::Ready;
    }
    char path[PATH_BYTES];
    if (!reference_path(prefix, key, path)) return Lookup::Failed;
    uint8_t bytes[REFERENCE_BYTES];
    SdStorage::Reader reader;
    if (!reader.open(session, path)) return reader.missing() ? Lookup::Missing : Lookup::Failed;
    if (reader.size() != sizeof(bytes)) return Lookup::Invalid;
    if (!reader.read_at(0, bytes, sizeof(bytes))) return Lookup::Failed;
    if (memcmp(bytes, "ABAREF01", 8) || memcmp(bytes + 12, key, 32) ||
        SdStorage::get_le32(bytes + 108) ||
        crc32_ieee(bytes, 112) != SdStorage::get_le32(bytes + 112)) return Lookup::Invalid;
    out.bytes = SdStorage::get_le32(bytes + 8);
    memcpy(out.digest, bytes + 44, 32);
    memcpy(out.source, bytes + 76, 32);
    return Lookup::Ready;
}

Lookup validate_content(const SdStorage::Session &session, const char *prefix, const Publication &out, bool old_gc) {
    char path[PATH_BYTES];
    uint8_t bytes[HEADER_BYTES];
    SdStorage::Reader reader;
    if (!(day_prefix(prefix) ? alias_path(prefix, out.alias, false, path) : content_path(prefix, out.digest, path))) return Lookup::Failed;
    if (!reader.open(session, path)) return reader.missing() ? Lookup::Missing : Lookup::Failed;
    if (reader.size() != out.bytes || out.bytes < HEADER_BYTES) return Lookup::Invalid;
    if (!reader.read_at(0, bytes, HEADER_BYTES)) return Lookup::Failed;
    if (SdStorage::get_le32(bytes + 12) != out.bytes) return Lookup::Invalid;
    // Collector-only identification of displaced pre-upgrade bodies.
    if (old_gc && !memcmp(bytes, "ABTILE01", 8) && SdStorage::get_le16(bytes + 8) == 1)
        return memcmp(bytes + 20, out.source, 32) ? Lookup::Invalid : Lookup::Ready;
    if (memcmp(bytes, "ABTILE02", 8) || SdStorage::get_le16(bytes + 8) != VERSION ||
        out.bytes < HEADER_BYTES + SOURCE_HASH_BYTES) return Lookup::Invalid;
    if (!reader.read_at(out.bytes - SOURCE_HASH_BYTES, bytes, SOURCE_HASH_BYTES)) return Lookup::Failed;
    return memcmp(bytes, out.source, SOURCE_HASH_BYTES) ? Lookup::Invalid : Lookup::Ready;
}

Lookup lookup(const SdStorage::Session &session, const char *prefix,
              const uint8_t key[32], Publication &out) {
    const auto found = lookup_reference(session, prefix, key, out);
    return found == Lookup::Ready ? validate_content(session, prefix, out) : found;
}

namespace {
struct DocumentScratch {
    char path[PATH_BYTES], part[PATH_BYTES];
    alignas(DaySearchWork) uint8_t block[SdStorage::READ_CHUNK_BYTES];
};
static_assert(sizeof(DocumentScratch) <= 4608, "bounded document scratch fallback");

bool document_path(const char *prefix, const uint8_t hash[32], char (&out)[PATH_BYTES]) {
    return content_path(prefix, hash, out, true);
}

bool document_content(const SdStorage::Session &session, const char *prefix,
                      const Document &document, aircannect::LargeTextBuffer &out,
                      DocumentScratch &scratch, bool (*cancelled)(void *) = nullptr, void *context = nullptr,
                      bool resume = false, size_t *read_bytes = nullptr) {
    auto &path = scratch.path;
    auto &bytes = scratch.block;
    SdStorage::Reader reader;
    if (!resume) out.clear();
    if (!(day_prefix(prefix) ? alias_path(prefix, document.alias, true, path) : document_path(prefix, document.digest, path)) ||
        !reader.open(session, path) ||
        reader.size() != document.bytes || out.length() > document.bytes || !out.reserve(document.bytes) ||
        (out.length() && !reader.seek(out.length()))) return false;
    Digest digest;
    uint8_t hash[32];
    for (size_t at = out.length(); at < document.bytes;) {
        if (cancelled && cancelled(context)) {
            if (!resume) out.clear();
            return false;
        }
        const size_t count = std::min(sizeof(bytes), size_t(document.bytes - at));
        const size_t read = reader.read(bytes, count);
        if (read_bytes) *read_bytes += read;
        if (read != count || (!resume && !digest.add(bytes, count)) ||
            !out.append(reinterpret_cast<const char *>(bytes), count)) {
            out.clear();
            return false;
        }
        at += count;
    }
    const bool hashed = resume ? fingerprint(reinterpret_cast<const uint8_t *>(out.c_str()), out.length(), hash) :
        digest.finish(hash);
    const bool valid = hashed && !memcmp(hash, document.digest, 32);
    if (!valid) out.clear();
    return valid;
}

Lookup day_heads(const SdStorage::Session &session, const char *prefix, Document (&heads)[2], uint8_t *block) {
    DayRecord identity;
    if (!row_identity(prefix, true, identity)) return Lookup::Invalid;
    DaySearch search; search.identity = &identity;
    const auto state = find_day(session, prefix, search, block);
    if (state != Lookup::Ready) return state;
    for (unsigned i = 0; i < 2; ++i) if (search.matched[i]) {
        heads[i].bytes = search.found[i].bytes; heads[i].generation = search.found[i].generation;
        heads[i].alias = search.found[i].alias;
        memcpy(heads[i].digest, search.found[i].digest, 32); memcpy(heads[i].key, search.found[i].key, 32);
    }
    return Lookup::Ready;
}

Lookup document_head(const SdStorage::Session &session, const char *prefix, unsigned slot,
                     Document &out, char (&path)[PATH_BYTES], size_t *read_bytes = nullptr) {
    if (day_prefix(prefix)) {
        auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
        if (!block) return Lookup::Failed;
        std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
        Document heads[2];
        const auto state = day_heads(session, prefix, heads, block);
        if (state != Lookup::Ready) return state;
        out = heads[slot]; return out.bytes ? Lookup::Ready : Lookup::Missing;
    }
    snprintf(path, sizeof(path), "%s.head%u", prefix, slot);
    SdStorage::Reader reader;
    uint8_t bytes[84];
    if (!reader.open(session, path)) return reader.missing() ? Lookup::Missing : Lookup::Failed;
    if (!reader.read_at(0, bytes, sizeof(bytes))) return Lookup::Failed;
    if (read_bytes) *read_bytes += sizeof(bytes);
    if (reader.size() != sizeof(bytes) || memcmp(bytes, "ABDOC001", 8) ||
        crc32_ieee(bytes, 80) != SdStorage::get_le32(bytes + 80)) return Lookup::Invalid;
    out.generation = SdStorage::get_le32(bytes + 8);
    out.bytes = SdStorage::get_le32(bytes + 12);
    if (!out.bytes || (out.generation & 1) != slot) return Lookup::Invalid;
    memcpy(out.key, bytes + 16, 32);
    memcpy(out.digest, bytes + 48, 32);
    reader.close();
    return Lookup::Ready;
}

Lookup lookup_document(const SdStorage::Session &session, const char *prefix,
                       const uint8_t *key, Document &out, char (&path)[PATH_BYTES],
                       Document *replaced = nullptr, Document *verified_heads = nullptr, uint8_t *workspace = nullptr) {
    Document heads[2];
    Lookup a, b;
    if (day_prefix(prefix)) {
        auto *allocated = workspace ? nullptr : static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
        std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(allocated, aircannect::Memory::free);
        if (!workspace) workspace = allocated;
        if (!workspace) return Lookup::Failed;
        const auto state = day_heads(session, prefix, heads, workspace);
        if (state != Lookup::Ready) return state;
        a = heads[0].bytes ? Lookup::Ready : Lookup::Missing;
        b = heads[1].bytes ? Lookup::Ready : Lookup::Missing;
    } else {
        a = document_head(session, prefix, 0, heads[0], path);
        b = document_head(session, prefix, 1, heads[1], path);
    }
    if (verified_heads) {
        verified_heads[0] = a == Lookup::Ready ? heads[0] : Document{};
        verified_heads[1] = b == Lookup::Ready ? heads[1] : Document{};
    }
    int chosen = -1;
    for (unsigned i = 0; i < 2; ++i) {
        if ((i ? b : a) != Lookup::Ready || (key && memcmp(key, heads[i].key, 32))) continue;
        if (chosen < 0 || int32_t(heads[i].generation - heads[chosen].generation) > 0) chosen = i;
    }
    if (chosen >= 0) {
        out = heads[chosen];
        if (replaced && (chosen ? a : b) == Lookup::Ready) *replaced = heads[chosen ^ 1];
        return Lookup::Ready;
    }
    if (a == Lookup::Failed || b == Lookup::Failed) return Lookup::Failed;
    if (a == Lookup::Invalid || b == Lookup::Invalid) return Lookup::Invalid;
    return Lookup::Missing;
}
}  // namespace

Lookup document_lookup(const SdStorage::Session &session, const char *prefix,
                       const uint8_t *key, Document &out, Document *heads) {
    char path[PATH_BYTES];
    return lookup_document(session, prefix, key, out, path, nullptr, heads);
}

Lookup document_slot(const SdStorage::Session &session, const char *prefix,
                     unsigned slot, Document &out, size_t *read_bytes) {
    if (slot > 1) return Lookup::Invalid;
    char path[PATH_BYTES];
    return document_head(session, prefix, slot, out, path, read_bytes);
}

bool document_read(const SdStorage::Session &session, const char *prefix,
                   Document &document, aircannect::LargeTextBuffer &out,
                   const uint8_t *key, bool fallback, bool (*cancelled)(void *), void *context,
                   bool resume, size_t *read_bytes) {
    if (resume && fallback) return false;
    if (!resume) out.clear();
    if (key && memcmp(key, document.key, 32)) return false;
    void *memory = aircannect::Memory::alloc_large(sizeof(DocumentScratch));
    if (!memory) return false;
    std::unique_ptr<DocumentScratch, decltype(&aircannect::Memory::free)> scratch(
        new (memory) DocumentScratch, aircannect::Memory::free);
    if (document_content(session, prefix, document, out, *scratch, cancelled, context, resume, read_bytes)) return true;
    if (!fallback || !session.valid() || out.overflowed() || (cancelled && cancelled(context))) return false;
    Document previous;
    if (document_head(session, prefix, unsigned((document.generation & 1) ^ 1), previous, scratch->path, read_bytes) != Lookup::Ready ||
        int32_t(previous.generation - document.generation) >= 0 ||
        (key && memcmp(key, previous.key, 32)) || !memcmp(previous.digest, document.digest, 32) ||
        !document_content(session, prefix, previous, out, *scratch, cancelled, context, false, read_bytes)) return false;
    document = previous;
    return true;
}

Lookup day_document_candidate(const SdStorage::Session &session, const char *prefix,
    uint32_t alias, uint32_t bytes, Document &document, aircannect::LargeTextBuffer &out,
    bool (*cancelled)(void *), void *context, bool resume) {
    if (!day_prefix(prefix) || !bytes) return Lookup::Invalid;
    void *memory = aircannect::Memory::alloc_large(sizeof(DocumentScratch));
    if (!memory) return Lookup::Failed;
    std::unique_ptr<DocumentScratch, decltype(&aircannect::Memory::free)> scratch(
        new (memory) DocumentScratch, aircannect::Memory::free);
    if (!resume) out.clear();
    SdStorage::Reader reader;
    if (!alias_path(prefix, alias, true, scratch->path) || !reader.open(session, scratch->path)) return Lookup::Failed;
    if (reader.size() != bytes || out.length() > bytes) return Lookup::Invalid;
    if (!out.reserve(bytes) || (out.length() && !reader.seek(out.length()))) return Lookup::Failed;
    while (out.length() < bytes) {
        if (cancelled && cancelled(context)) return Lookup::Failed;
        const size_t count = std::min(sizeof(scratch->block), size_t(bytes - out.length()));
        if (reader.read(scratch->block, count) != count || !out.append(reinterpret_cast<const char *>(scratch->block), count)) return Lookup::Failed;
    }
    document = {}; document.bytes = bytes; document.alias = alias;
    return fingerprint(reinterpret_cast<const uint8_t *>(out.c_str()), out.length(), document.digest) ? Lookup::Ready : Lookup::Failed;
}

// Lives in the producer's inactive tile-output workspace during a checkpoint
// or final publication. It retains progress, never another history-sized table.
struct DayCommit : DayPrune::Work {
    enum Mode { Checkpoint, DocumentCommit, Alias, Reference } mode;
    enum Stage { Validate, Select, Candidate, Verify, Body, Table, Complete } stage = Validate;
    DayRecord row;
    uint32_t previous = 0, probe = 0, body_offset = 0;
    bool reserved = false, mapped = false, exists = false, selected = false;
    uint32_t missing_alias = 0;
    bool missing_mapping = false;
    bool (*cancel_callback)(void *) = nullptr;
    void *cancel_context = nullptr;
    static bool cancelled_walk(void *context) {
        auto &self = *static_cast<DayCommit *>(context);
        return self.cancel_callback && self.cancel_callback(self.cancel_context);
    }
    explicit DayCommit(Mode mode, const DayRecord &record) : mode(mode), row(record) {}
    static bool observe(const DayRecord &record, void *context) {
        auto &self = *static_cast<DayCommit *>(context);
        const bool authoritative = int(self.walk_phase & 1) == self.newest;
        if (self.mode == Reference) {
            if (authoritative && same_name(record, self.row) && record.alias == self.row.alias &&
                record.bytes == self.row.bytes && !memcmp(record.source, self.row.source, 32) &&
                !memcmp(record.key, self.row.key, 32) && !memcmp(record.digest, self.row.digest, 32)) self.selected = true;
            return true;
        }
        if (authoritative && record.kind == DayRecord::DocumentRow && same_name(record, self.row)) {
            if (record.generation >= self.previous) {
                self.previous = record.generation;
                if (self.mode == DocumentCommit)
                    self.selected = !memcmp(record.key, self.row.key, 32) &&
                        !memcmp(record.digest, self.row.digest, 32);
            }
        }
        if (record.kind == self.row.kind && record.alias == self.row.alias &&
            memcmp(record.digest, self.row.digest, 32)) self.reserved = true;
        if (authoritative && record.kind == self.row.kind && !memcmp(record.digest, self.row.digest, 32) &&
            !(self.missing_mapping && record.alias == self.missing_alias)) {
            self.row.alias = record.alias; self.mapped = true;
        }
        return true;
    }
    void select() {
        walk_phase = 2; offset = 0; validated_header = false;
        reserved = mapped = false; stage = Select;
    }
    bool step_commit(const SdStorage::Session &session, const char *prefix, const uint8_t *body,
                     uint8_t *block, BankRead &io, Output &output, bool (*cancelled)(void *), void *context) {
        cancel_callback = cancelled; cancel_context = context;
        if (stage == Complete) return true;
        if (probe >= 4096) return false;
        if (stage == Validate) {
            if (walk_phase < 2) { walk(session, prefix, nullptr, context, block, nullptr, io, BankBuffer::capacity, true); return false; }
            newest = chosen_bank(banks);
            if (banks[0].foreign || banks[1].foreign || banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return false;
            source = newest < 0 ? 0 : newest;
            if (banks[source].generation == UINT32_MAX) return false;
            if (mode == Reference) { select(); return false; }
            row.alias = (uint32_t(row.digest[0]) << 24) | (uint32_t(row.digest[1]) << 16) |
                (uint32_t(row.digest[2]) << 8) | row.digest[3];
            select(); return false;
        }
        if (stage == Select) {
            if (walk_phase < 4) { walk(session, prefix, observe, this, block, nullptr, io, BankBuffer::capacity, true); return false; }
            if (mode == Reference) {
                if (selected) { stage = Complete; return true; }
                offset = count = written = 0; rows.reset(); whole.reset(); phase = Hash; stage = Table;
                return false;
            }
            if (previous == UINT32_MAX) return false;
            row.generation = mode == Checkpoint || mode == DocumentCommit ? previous + 1 : 1;
            stage = Candidate; return false;
        }
        auto &path = io.path;
        if (!alias_path(prefix, row.alias, row.kind == DayRecord::DocumentRow, path)) return false;
        if (stage == Candidate) {
            if ((reserved && !mapped) || (missing_mapping && row.alias == missing_alias)) {
                if (++probe >= 4096) return false;
                ++row.alias; select(); return false;
            }
            auto &reader = io.reader;
            if (!reader.open(session, path)) {
                if (!reader.missing()) return false;
                // A reclaimed tile retains its immutable digest in the day bank.
                // Restore those verified bytes at their existing alias.
                if (mapped && mode == Alias && !reserved) {
                    exists = false;
                    stage = Complete;
                    return true;
                }
                if (mapped) {
                    missing_mapping = true; missing_alias = row.alias; selected = false;
                    ++row.alias; ++probe; select(); return false;
                }
                exists = false;
                if (mode == Alias) { stage = Complete; return true; }
                stage = Body; return false;
            }
            if (reader.size() != row.bytes) {
                reader.close();
                if (mapped) return false;
                ++row.alias; if (++probe >= 4096) return false; select(); return false;
            }
            exists = true;
            if (mode == Alias && mapped) { stage = Complete; return true; }
            body_offset = 0; whole.reset(); stage = Verify; return false;
        }
        if (stage == Verify) {
            if (body_offset < row.bytes) {
                auto &reader = io.reader;
                if (!reader && (!reader.open(session, path) || !reader.seek(body_offset))) return false;
                const size_t bytes = std::min<size_t>(BankBuffer::capacity, row.bytes - body_offset);
                if (reader.read(block, bytes) != bytes || !whole.add(block, bytes)) return false;
                body_offset += bytes; return false;
            }
            io.reader.close();
            uint8_t hash[32]; if (!whole.snapshot(hash)) return false;
            if (memcmp(hash, row.digest, 32)) {
                if (mapped) return false;
                ++row.alias; if (++probe >= 4096) return false; select(); return false;
            }
            if (mode == Alias) { stage = Complete; return true; }
            if (mode == DocumentCommit && selected && !missing_mapping) {
                row.generation = previous; stage = Complete; return true;
            }
            offset = count = written = 0; rows.reset(); whole.reset(); phase = Hash; stage = Table; return false;
        }
        if (stage == Body) {
            SdStorage::Writer writer;
            if (!session.ensure_parent(path, false) || !writer.open(session, path) ||
                !writer.write(body, row.bytes) || !writer.finish(row.bytes)) return false;
            body_offset = 0; whole.reset(); stage = Verify; return false;
        }
        if (stage == Table) {
            if (DayPrune::Work::step<true>(session, prefix, nullptr, context, block, io, BankBuffer::capacity, cancelled, &row, output)) {
                stage = Complete; return true;
            }
        }
        return false;
    }
    bool run(const SdStorage::Session &session, const char *prefix, const uint8_t *body,
             uint8_t *block, bool (*cancelled)(void *), void *context) {
        BankBuffer scratch(block);
        Output output;
        while (!cancelled || !cancelled(context)) {
            const auto old_stage = stage;
            const auto old_phase = phase;
            const auto old_walk = walk_phase;
            const uint32_t old_offset = offset, old_written = written, old_count = count;
            const uint32_t old_body = body_offset, old_probe = probe;
            const auto old_pending = pending_input;
            const bool old_header = validated_header;
            if (step_commit(session, prefix, body, block, *scratch.io, output, cancelled, context)) return true;
            if (stage == old_stage && phase == old_phase && walk_phase == old_walk &&
                offset == old_offset && written == old_written && count == old_count &&
                body_offset == old_body && probe == old_probe && validated_header == old_header &&
                pending_input == old_pending) return false;
        }
        return false;
    }

};

static bool commit_document(const SdStorage::Session &session,
    const char *prefix, const DayRecord &row, const uint8_t *data, uint8_t *block, Document &out) {
    void *memory = aircannect::Memory::alloc_large(sizeof(DayCommit));
    if (!memory) return false;
    auto *commit = new (memory) DayCommit(DayCommit::DocumentCommit, row);
    const bool complete = commit->run(session, prefix, data, block, nullptr, nullptr);
    if (complete) {
        out.alias = commit->row.alias;
        out.generation = commit->row.generation;
    }
    commit->~DayCommit();
    aircannect::Memory::free(commit);
    return complete;
}

// An interrupted document rename can leave its content-addressed alias
// in a shard. Recover that one peer from the temporary's actual bytes before
// reusing/removing its name; inspecting its directory alone cannot find it.
bool clear_document_part(const SdStorage::Session &session, const char *part,
                         uint8_t *block, size_t capacity) {
    if (!block || capacity < PATH_BYTES) return false;
    SdStorage::Reader reader;
    if (!reader.open(session, part)) return reader.missing();
    Digest content;
    for (uint64_t left = reader.size(); left;) {
        const size_t bytes = std::min<uint64_t>(left, capacity);
        if (reader.read(block, bytes) != bytes || !content.add(block, bytes)) return false;
        left -= bytes;
    }
    uint8_t hash[32];
    auto &path = *reinterpret_cast<char (*)[PATH_BYTES]>(block);
    reader.close();
    if (!content.finish(hash) || !document_path(part, hash, path)) return false;
    const char *peers[] = {path};
    return session.mutate(part, path, [&](fs::FS &) {
        return SdStorage::remove_file(part, peers, 1);
    });
}

static bool publish_document(const SdStorage::Session &session, const char *prefix,
    const uint8_t key[32], const uint8_t *data, size_t length, Document &out, Document *retired, bool refresh_backup = false,
    uint32_t *prior_generation = nullptr) {
    if (retired) *retired = {};
    if (!length || length > UINT32_MAX) return false;
    void *memory = aircannect::Memory::alloc_large(sizeof(DocumentScratch));
    if (!memory) return false;
    std::unique_ptr<DocumentScratch, decltype(&aircannect::Memory::free)> scratch(
        new (memory) DocumentScratch, aircannect::Memory::free);
    // Only heads are needed to choose the next generation and inactive slot.
    Document previous, replaced;
    const Lookup old = lookup_document(session, prefix, nullptr, previous, scratch->path, &replaced, nullptr, scratch->block);
    if (old == Lookup::Failed || (old == Lookup::Invalid && !day_prefix(prefix))) return false;
    if (prior_generation) *prior_generation = previous.generation;
    out = {};
    out.bytes = length;
    out.generation = old == Lookup::Ready ? previous.generation + 1 : 1;
    memcpy(out.key, key, 32);
    if (!fingerprint(data, length, out.digest)) return false;
    if (day_prefix(prefix)) {
        if (previous.generation == UINT32_MAX) return false;
        DayRecord row;
        if (!row_identity(prefix, true, row)) return false;
        row.bytes = out.bytes; row.generation = out.generation;
        memcpy(row.key, key, 32); memcpy(row.digest, out.digest, 32);
        if (!commit_document(session, prefix, row, data, scratch->block, out)) return false;
        if (retired) *retired = replaced;
        return true;
    }
    if (!named_path(prefix, "document.part", scratch->part) ||
        !clear_document_part(session, scratch->part, scratch->block, sizeof(scratch->block))) return false;
    auto &path = scratch->path;
    auto &part = scratch->part;
    if (!document_path(prefix, out.digest, path) || !named_path(prefix, "document.part", part)) return false;
    if (!session.ensure_parent(path, false)) return false;
    bool exists = false;
    if (!session.mutate(part, path, [&](fs::FS &fs) {
        exists = fs.exists(path);
        return true;
    })) return false;
    SdStorage::Writer writer;
    if (!exists) {
        if (!writer.open(session, part) || !writer.write(data, length) || !writer.finish(length)) return false;
    }
    // Verify persisted bytes before publishing a head, including reused content.
    SdStorage::Reader reader;
    if (!reader.open(session, exists ? path : part) || reader.size() != length) return false;
    auto &block = scratch->block;
    for (size_t at = 0; at < length;) {
        const size_t count = std::min(sizeof(block), length - at);
        if (reader.read(block, count) != count || memcmp(block, data + at, count)) return false;
        at += count;
    }
    reader.close();
    if (!exists && !session.mutate(part, path, [&](fs::FS &fs) { return fs.rename(part, path); })) return false;
    if ((!refresh_backup || !replaced.bytes || !memcmp(replaced.digest, out.digest, 32)) &&
        old == Lookup::Ready && previous.alias == out.alias && !memcmp(previous.digest, out.digest, 32) &&
        !memcmp(previous.key, key, 32)) { out = previous; return true; }
    uint8_t head[84] = {};
    memcpy(head, "ABDOC001", 8);
    SdStorage::put_le32(head + 8, out.generation);
    SdStorage::put_le32(head + 12, out.bytes);
    memcpy(head + 16, key, 32);
    memcpy(head + 48, out.digest, 32);
    SdStorage::put_le32(head + 80, crc32_ieee(head, 80));
    if (!writer.open(session, part) || !writer.write(head, sizeof(head)) || !writer.finish(sizeof(head))) return false;
    if (!reader.open(session, part) || reader.size() != sizeof(head) ||
        reader.read(block, sizeof(head)) != sizeof(head) || memcmp(block, head, sizeof(head))) return false;
    reader.close();
    snprintf(path, sizeof(path), "%s.head%u", prefix, unsigned(out.generation & 1));
    const bool committed = session.mutate(part, path, [&](fs::FS &fs) {
        // Only the inactive head is replaced. The previous content/head survive.
        return (!fs.exists(path) || SdStorage::remove_file(path)) && fs.rename(part, path);
    });
    if (committed && retired) *retired = replaced;
    return committed;
}

bool document_publish(const SdStorage::Session &session, const char *prefix,
                      const uint8_t key[32], const uint8_t *data, size_t length, Document &out) {
    return publish_document(session, prefix, key, data, length, out, nullptr);
}

bool index_publish(const SdStorage::Session &session, const uint8_t key[32],
                   const uint8_t *data, size_t length, Document &out, Document &retired, bool refresh_backup,
                   uint32_t *prior_generation) {
    return publish_document(session, Paths::index, key, data, length, out, &retired, refresh_backup, prior_generation);
}

static Lookup root_reference(const SdStorage::Session &session, const uint8_t digest[32]) {
    char path[PATH_BYTES];
    for (const char *prefix : {Paths::index, Paths::dataset, Paths::rebuild}) {
        for (unsigned slot = 0; slot < 2; ++slot) {
            Document retained;
            const auto state = document_head(session, prefix, slot, retained, path);
            if (state == Lookup::Failed || state == Lookup::Invalid) return state;
            if (state == Lookup::Ready && !memcmp(retained.digest, digest, 32)) return Lookup::Ready;
        }
    }
    return Lookup::Missing;
}

bool index_discard(const SdStorage::Session &session, const uint8_t digest[32],
                   bool (*cancelled)(void *), void *context) {
    const auto state = root_reference(session, digest);
    if (state == Lookup::Ready) return true;
    if (state != Lookup::Missing) return false;
    char path[PATH_BYTES];
    if (!document_path(Paths::index, digest, path)) return false;
    // Root documents can retain dependencies outside the document's own path.
    return session.mutate(Paths::root, [&](fs::FS &fs) {
        if (cancelled && cancelled(context)) return false;
        const char *peers[] = {Paths::index};
        return !fs.exists(path) || SdStorage::remove_file(path, peers, 1);
    });
}

Lookup index_candidate(const SdStorage::Session &session, const uint8_t digest[32],
                       uint32_t bytes, aircannect::LargeTextBuffer &out, bool (*cancelled)(void *), void *context, bool resume) {
    const auto state = root_reference(session, digest);
    if (state == Lookup::Ready) return Lookup::Missing;
    if (state != Lookup::Missing) return Lookup::Failed;
    void *memory = aircannect::Memory::alloc_large(sizeof(DocumentScratch));
    if (!memory) return Lookup::Failed;
    std::unique_ptr<DocumentScratch, decltype(&aircannect::Memory::free)> scratch(
        new (memory) DocumentScratch, aircannect::Memory::free);
    Document candidate;
    candidate.bytes = bytes;
    memcpy(candidate.digest, digest, 32);
    if (document_content(session, Paths::index, candidate, out, *scratch, cancelled, context, resume)) return Lookup::Ready;
    return !session.valid() || out.overflowed() || (cancelled && cancelled(context)) ? Lookup::Failed : Lookup::Invalid;
}

struct Producer::Work {
    struct {
        uint64_t setup = 0, stream = 0, verify = 0, publish = 0;
        uint32_t pauses = 0;
        bool enabled = Log::get_cat_level(CAT_REPORT) >= LOG_DEBUG, reported = false;
    } timing;
    enum class Phase : uint8_t {
        Records, Seal, VerifyPart, PublishContent, VerifyExisting,
        RemovePart, Reference, PublishReference, Done
    };
    SdStorage::Session session;
    bool (*cancelled)(void *);
    void *context;
    const char *failure = nullptr;
    bool started = false, published = false, paused = false, interrupted = false, commit_active = false;
    Phase phase = Phase::Records;

    Metadata metadata;
    uint16_t signals[MAX_TRACKS] = {};
    uint8_t key[32] = {};
    char prefix[96] = {}, part_path[PATH_BYTES] = {};

    bool writer_open = false;
    SdStorage::Writer writer;
    SdStorage::Reader reader;

    Digest source;
    uint32_t records = 0, written_records = 0;
    uint32_t record_channel = 0, record_sample = 0;
    Digest content;
    size_t used = 0;
    uint64_t made = 0;
    bool footer_written = false;
    Digest verification;
    uint32_t verified = 0;
    Publication publication;
    // Input cache and the incomplete output tile survive handle closure too.
    alignas(BankRead) uint8_t input[SdStorage::READ_CHUNK_BYTES];
    union {
        uint8_t output[MAX_METADATA_BYTES];
        Cell groups[MAX_TRACKS][MAX_LEVELS];
        DayCommit day_commit;
    };
    static_assert(sizeof(DayCommit) <= MAX_METADATA_BYTES, "publication cursor reuses inactive tile output");

    Work(const SdStorage::Session &session, bool (*cancelled)(void *), void *context)
        : session(session), cancelled(cancelled), context(context), output{} {}
    ~Work() {
        if (commit_active) day_commit.~DayCommit();
        reader.close();
        writer.close();
        // Only unpublished scratch paths are removed. A revoked session leaves
        // them for the next explicit attempt, never for a filesystem callback.
        if (!published) return;
        if (*part_path) session.mutate(part_path, [&](fs::FS &fs) {
            return !fs.exists(part_path) || SdStorage::remove_file(part_path);
        });
    }
    bool fail(const char *reason) {
        if (!session.valid()) interrupted = true;
        if (!failure && !interrupted) failure = reason;
        return false;
    }
    bool active() {
        if (failure) return false;
        if (paused || !session.valid() || session.yield_requested() || (cancelled && cancelled(context))) {
            interrupted = true;
            return false;
        }
        return true;
    }
    void close() {
        reader.close();
        writer.close();
        writer_open = false;
    }
    bool output_file(const char *path, uint64_t complete,
                     SdStorage::Writer::Mode mode = SdStorage::Writer::Mode::Sequential) {
        if (writer_open) return true;
        writer_open = writer.open(session, path, complete, complete != 0, mode);
        return writer_open;
    }
    bool append(const uint8_t *bytes, size_t length) {
        if (!output_file(part_path, made) || !writer.write(bytes, length)) {
            writer.close();
            writer_open = false;
            return fail("artifact_write");
        }
        if (!content.add(bytes, length)) return fail("artifact_digest");
        made += length;
        return true;
    }
    bool flush_cells() {
        if (used && !append(input, used)) return false;
        used = 0;
        return true;
    }
    void start_commit(DayCommit::Mode mode, const DayRecord &row) {
        new (&day_commit) DayCommit(mode, row); commit_active = true;
    }
    void end_commit() {
        day_commit.~DayCommit();
        using TileOutput = uint8_t[MAX_METADATA_BYTES];
        new (&output) TileOutput;
        commit_active = false;
    }
    bool commit_step(const char *path, const uint8_t *bytes, const char *error) {
        if (day_commit.run(session, path, bytes, input,
            [](void *context) { return !static_cast<Work *>(context)->active(); }, this)) return true;
        return active() ? fail(error) : false;
    }

    bool verify(const char *path) {
        Log::ScopedMicros measured(timing.verify, timing.enabled);
        if (!reader) {
            if (!reader.open(session, path) || reader.size() != publication.bytes) return fail("artifact_length");
            if (verified && !reader.seek(verified)) return fail("artifact_verify");
        }
        while (verified < publication.bytes) {
            if (!active()) return false;
            const size_t take = std::min(sizeof(input), size_t(publication.bytes - verified));
            if (reader.read(input, take) != take || !verification.add(input, take)) return fail("artifact_verify");
            verified += take;
        }
        uint8_t value[32];
        if (!verification.snapshot(value) || memcmp(value, publication.digest, 32)) return fail("artifact_digest");
        reader.close();
        return true;
    }
    bool publish() {
        Log::ScopedMicros measured(timing.publish, timing.enabled && phase != Phase::VerifyExisting);
        char final[PATH_BYTES], reference[PATH_BYTES];
        const auto move_part = [&](const char *destination) {
            return session.mutate(part_path, destination, [&](fs::FS &fs) {
                return fs.rename(part_path, destination);
            });
        };
        if (day_prefix(prefix)) {
            DayRecord row;
            if (!row_identity(prefix, false, row)) return fail("artifact_path");
            row.bytes = publication.bytes; row.generation = 1;
            memcpy(row.key, key, 32); memcpy(row.digest, publication.digest, 32); memcpy(row.source, publication.source, 32);
            if (phase == Phase::PublishContent) {
                if (!commit_active) start_commit(DayCommit::Alias, row);
                if (!commit_step(prefix, nullptr, "artifact_alias")) return false;
                publication.alias = day_commit.row.alias;
                const bool exists = day_commit.exists;
                // An unreferenced candidate is selected only after its full SHA matches.
                const bool verified_orphan = exists && !day_commit.mapped;
                end_commit();
                if (!alias_path(prefix, publication.alias, false, final)) return fail("artifact_path");
                if (!exists && !move_part(final)) return fail("artifact_publish");
                verification.reset(); verified = 0;
                phase = verified_orphan ? Phase::RemovePart : Phase::VerifyExisting;
                return true;
            }
            if (!alias_path(prefix, publication.alias, false, final)) return fail("artifact_path");
            if (phase == Phase::VerifyExisting) {
                if (!verify(final)) return false;
                phase = Phase::RemovePart; return true;
            }
            if (phase == Phase::RemovePart) {
                if (!session.mutate(part_path, [&](fs::FS &fs) { return !fs.exists(part_path) || SdStorage::remove_file(part_path); })) return fail("artifact_remove_part");
                phase = Phase::Reference; return true;
            }
            row.alias = publication.alias;
            if (!commit_active) start_commit(DayCommit::Reference, row);
            if (!commit_step(prefix, nullptr, "reference_publish")) return false;
            end_commit();
            published = true; phase = Phase::Done; return true;
        }
        if (!content_path(prefix, publication.digest, final) || !reference_path(prefix, key, reference)) return fail("artifact_path");
        bool exists = false;
        if (phase == Phase::PublishContent) {
            if (!session.run([&](fs::FS &fs) { exists = fs.exists(final); return true; })) return fail("artifact_stat");
            if (exists) {
                verification.reset(); verified = 0;
                phase = Phase::VerifyExisting;
            } else {
                if (!move_part(final)) return fail("artifact_publish");
                phase = Phase::Reference;
            }
            return true;
        }
        if (phase == Phase::VerifyExisting) {
            if (!verify(final)) return false;
            phase = Phase::RemovePart;
            return true;
        }
        if (phase == Phase::RemovePart) {
            if (!session.mutate(part_path, [&](fs::FS &fs) { return !fs.exists(part_path) || SdStorage::remove_file(part_path); })) return fail("artifact_remove_part");
            phase = Phase::Reference;
            return true;
        }
        uint8_t ref[REFERENCE_BYTES];
        reference_bytes(key, publication, ref);
        if (phase == Phase::Reference) {
            if (!writer.open(session, part_path) || !writer.write(ref, sizeof(ref)) || !writer.finish(sizeof(ref))) return fail("reference_write");
            phase = Phase::PublishReference;
            return true;
        }
        // Publish the reference last, without unlinking any old valid generation.
        if (!session.run([&](fs::FS &fs) { exists = fs.exists(reference); return true; })) return fail("reference_stat");
        if (exists) {
            if (!reader.open(session, reference) || reader.size() != sizeof(ref) ||
                !reader.read_at(0, input, sizeof(ref)) || memcmp(input, ref, sizeof(ref))) return fail("reference_conflict");
            reader.close();
        } else {
            bool moved = false;
            session.mutate(part_path, reference, [&](fs::FS &fs) { moved = fs.rename(part_path, reference); return moved; });
            if (!moved) return fail("reference_publish");
        }
        published = true;
        phase = Phase::Done;
        return true;
    }
    void log_timing() {
        if (!timing.enabled || timing.reported) return;
        timing.reported = true;
        const char *name = strrchr(prefix, '/');
        name = name ? name + 1 : prefix;
        Log::logf(CAT_REPORT, LOG_DEBUG, "artifact %.19s ms setup=%llu stream=%llu verify=%llu publish=%llu pauses=%lu\n",
            name, static_cast<unsigned long long>(timing.setup / 1000),
            static_cast<unsigned long long>(timing.stream / 1000),
            static_cast<unsigned long long>(timing.verify / 1000),
            static_cast<unsigned long long>(timing.publish / 1000),
            static_cast<unsigned long>(timing.pauses));
    }
};

Producer::Producer(const SdStorage::Session &session, bool (*cancelled)(void *), void *context) {
#if CONFIG_IDF_TARGET_ESP32S3
    static_assert(sizeof(Work) <= 14920, "producer must retain its measured work budget");
#endif
    void *memory = aircannect::Memory::alloc_large(sizeof(Work), false);
    if (memory) work_ = new (memory) Work(session, cancelled, context);
}
Producer::~Producer() {
    if (work_) work_->~Work();
    aircannect::Memory::free(work_);
}
bool Producer::interrupted() const {
    return work_ && !work_->failure && work_->interrupted;
}
const char *Producer::error() const {
    return !work_ ? "artifact_alloc" : work_->failure ? work_->failure : work_->interrupted ? "interrupted" : nullptr;
}

void Producer::pause() {
    if (!work_) return;
    Log::ScopedMicros measured(work_->timing.setup, work_->timing.enabled);
    if (work_->timing.enabled) ++work_->timing.pauses;
    work_->close();
    work_->paused = true;
    work_->interrupted = true;
}

bool Producer::resume(const SdStorage::Session &session) {
    if (!work_ || work_->failure) return false;
    auto &w = *work_;
    Log::ScopedMicros measured(w.timing.setup, w.timing.enabled);
    w.close();
    w.session = session;
    w.paused = false;
    w.interrupted = false;
    return w.active();
}

uint32_t Producer::processed_records() const { return work_ ? work_->written_records : 0; }

uint64_t Producer::progress() const {
    if (!work_) return 0;
    const auto &w = *work_;
    const uint64_t position = w.phase == Work::Phase::Records
        ? uint64_t(w.written_records) << 28 | uint64_t(w.record_channel) << 20 | w.record_sample
        : w.phase == Work::Phase::VerifyExisting || w.phase == Work::Phase::VerifyPart ? w.verified : w.made;
    return uint64_t(w.phase) << 60 | position;
}

bool Producer::begin(const char *prefix, const uint8_t key[32], const ReportEdf::Header &header,
                     const Selection *tracks, size_t count) {
    if (!work_) return false;
    auto &w = *work_;
    Log::ScopedMicros measured(w.timing.setup, w.timing.enabled);
    if (!w.active() || w.started) return w.fail("artifact_state");
    w.started = true;
    if (!std::isfinite(header.record_seconds) || header.record_seconds <= 0 ||
        header.record_seconds > 86400 || header.start_seconds < 0 ||
        header.start_seconds > 9007199254740991ll / 1000000) return w.fail("artifact_axis");
    if (!prefix || strlen(prefix) >= sizeof(w.prefix) || !tracks ||
        !count || count > MAX_TRACKS) return w.fail("artifact_tracks");
    snprintf(w.prefix, sizeof(w.prefix), "%s", prefix);
    memcpy(w.key, key, 32);
    w.metadata.track_count = count;
    w.records = header.records;
    for (size_t c = 0; c < count; ++c) {
        if (tracks[c].signal >= header.signal_count) return w.fail("artifact_signal");
        if (!tracks[c].label || !tracks[c].unit ||
            strlen(tracks[c].label) >= sizeof(w.metadata.tracks[c].label) ||
            strlen(tracks[c].unit) >= sizeof(w.metadata.tracks[c].unit)) return w.fail("artifact_label");
        const auto &signal = header.signals[tracks[c].signal];
        if (signal.annotation || signal.crc || !std::isfinite(tracks[c].scale) || tracks[c].scale <= 0) return w.fail("artifact_signal");
        auto &track = w.metadata.tracks[c];
        w.signals[c] = tracks[c].signal;
        track.id = tracks[c].id;
        const uint64_t samples = uint64_t(header.records) * signal.samples_per_record;
        if (samples > UINT32_MAX) return w.fail("artifact_samples");
        track.count = samples;
        track.start_ms = header.start_seconds * 1000;
        track.record_us = llround(header.record_seconds * 1000000);
        track.samples_per_record = signal.samples_per_record;
        track.digital_min = signal.digital_min; track.digital_max = signal.digital_max;
        track.physical_min = signal.physical_min * tracks[c].scale;
        track.physical_max = signal.physical_max * tracks[c].scale;
        snprintf(track.label, sizeof(track.label), "%s", tracks[c].label);
        snprintf(track.unit, sizeof(track.unit), "%s", tracks[c].unit);
    }
    if (!layout(w.metadata) || !encode(w.metadata, w.output, sizeof(w.output)) ||
        !w.source.add(w.output, w.metadata.header_bytes)) return w.fail("artifact_layout");
    if (!named_path(prefix, "tiles.part", w.part_path) || !strchr(prefix, '/')) return w.fail("artifact_path");
    if (!w.session.ensure_parent(w.part_path, false) || !w.append(w.output, w.metadata.header_bytes)) return false;
    using Groups = Cell[MAX_TRACKS][MAX_LEVELS];
    new (&w.groups) Groups{};
    return true;
}

bool Producer::record(const ReportEdf::Header &header, const uint8_t *data, size_t bytes) {
    if (!work_ || !work_->active()) return false;
    auto &w = *work_;
    Log::ScopedMicros measured(w.timing.stream, w.timing.enabled);
    if (!w.started || w.phase != Work::Phase::Records || !data || w.written_records >= w.records ||
        bytes != header.record_bytes) return w.fail("artifact_record");
    for (; w.record_channel < w.metadata.track_count; ++w.record_channel, w.record_sample = 0) {
        const auto &track = w.metadata.tracks[w.record_channel];
        ReportEdf::RecordSamples samples;
        if (!ReportEdf::record_samples(header, data, bytes, w.signals[w.record_channel], samples))
            return w.fail("artifact_record");
        const uint32_t base = w.written_records * track.samples_per_record;
        auto *groups = w.groups[w.record_channel];
        while (w.record_sample < track.samples_per_record) {
            const uint32_t first = w.record_sample;
            const uint32_t start = base + first;
            if ((!first || !(start & 255)) && !w.active()) return false;
            const uint32_t count = std::min(track.samples_per_record - first,
                FIRST_FACTOR - (start & (FIRST_FACTOR - 1)));
            const uint32_t end = start + count;
            const bool final = end == track.count;
            const bool emit = final || !(end & (FIRST_FACTOR - 1));
            // Reserve room before reducing a cell. On a yield the entire group
            // is still unread; the cursor advances together with its extrema.
            if (emit && sizeof(w.input) - w.used < MAX_LEVELS * 8 && !w.flush_cells()) return false;
            auto cell = groups[0];
            for (uint32_t slot = first; slot < first + count; ++slot) {
                const auto value = samples.raw(slot);
                if (!value.valid) continue;
                if (!cell.valid) cell.low = cell.high = value.raw;
                else {
                    cell.low = std::min(cell.low, value.raw);
                    cell.high = std::max(cell.high, value.raw);
                }
                ++cell.valid;
            }
            groups[0] = cell;
            w.record_sample += count;
            if (!emit) continue;
            for (size_t l = 0; l < track.level_count; ++l) {
                const uint32_t factor = track.levels[l].factor;
                if (!final && (end & (factor - 1))) break;
                const auto cell = groups[l];
                put_cell(w.input + w.used, factor, cell);
                w.used += cell_bytes(factor);
                groups[l] = {};
                if (l + 1 < track.level_count && !merge(groups[l + 1], cell)) return w.fail("artifact_count");
            }
        }
    }
    if (!w.source.add(data, bytes)) return w.fail("artifact_digest");
    ++w.written_records;
    w.record_channel = 0;
    return true;
}

bool Producer::finish(Publication &out) {
    if (!work_) return false;
    auto &w = *work_;
    if (!w.started) return w.fail("artifact_state");
    while (w.phase != Work::Phase::Done) {
        if (!w.active()) return false;
        switch (w.phase) {
        case Work::Phase::Records:
            if (w.written_records != w.records) return w.fail("artifact_records");
            w.phase = Work::Phase::Seal;
            break;
        case Work::Phase::Seal: {
            Log::ScopedMicros measured(w.timing.setup, w.timing.enabled);
            if (!w.flush_cells()) return false;
            if (!w.footer_written) {
                uint8_t digest[SOURCE_HASH_BYTES];
                if (!w.source.snapshot(digest) || !w.append(digest, sizeof(digest))) return false;
                memcpy(w.publication.source, digest, sizeof(digest));
                w.footer_written = true;
            }
            if (w.made != w.metadata.bytes || !w.output_file(w.part_path, w.made) ||
                !w.writer.finish(w.made) || !w.content.snapshot(w.publication.digest)) return w.fail("artifact_finish");
            w.writer_open = false;
            w.publication.bytes = w.metadata.bytes;
            w.phase = day_prefix(w.prefix) ? Work::Phase::PublishContent : Work::Phase::VerifyPart;
            break;
        }
        case Work::Phase::VerifyPart:
            if (!w.verify(w.part_path)) return false;
            w.phase = Work::Phase::PublishContent;
            break;
        default:
            if (!w.publish()) return false;
            break;
        }
    }
    w.log_timing();
    out = w.publication;
    return true;
}

}  // namespace ReportArtifact
#endif

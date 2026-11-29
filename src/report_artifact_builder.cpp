#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "report_artifact_builder.h"
#include "crc.h"
#include "debug_log.h"
#include "hex_util.h"
#include "memory_manager.h"
#include "report_paths.h"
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

struct Digest {
    mbedtls_sha256_context context;
    bool ready;
    Digest() { mbedtls_sha256_init(&context); ready = mbedtls_sha256_starts(&context, 0) == 0; }
    ~Digest() { mbedtls_sha256_free(&context); }
    bool add(const uint8_t *data, size_t length) {
        return ready && mbedtls_sha256_update(&context, data, length) == 0;
    }
    bool finish(uint8_t out[32]) { return ready && mbedtls_sha256_finish(&context, out) == 0; }
    bool snapshot(uint8_t out[32]) const {
        Digest copy;
        mbedtls_sha256_clone(&copy.context, &context);
        return ready && copy.finish(out);
    }
    void reset() { this->~Digest(); new (this) Digest; }
};

namespace {
constexpr size_t PATH_BYTES = 192;
constexpr size_t REFERENCE_BYTES = 116;
constexpr uint32_t CHECKPOINT_MIN_BYTES = 1024 * 1024;
constexpr uint32_t REDUCE_BATCH_CELLS = 64;
constexpr size_t REDUCE_READBACK_BYTES = 16 * SdStorage::READ_CHUNK_BYTES;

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
struct Bank {
    Lookup state = Lookup::Missing;
    uint32_t generation = 0, count = 0;
    uint8_t digest[32] = {};
    bool foreign = false, torn = false;
};
// The footer commits the entire snapshot. Visitors must discard their partial
// observations unless this function returns Ready.
Lookup scan_bank(const SdStorage::Session &session, const char *prefix, unsigned bank,
                 Bank &out, uint8_t *block, DayVisitor visitor = nullptr, void *context = nullptr) {
    char path[PATH_BYTES];
    SdStorage::Reader reader;
    if (!bank_path(prefix, bank, path)) return out.state = Lookup::Failed;
    if (!reader.open(session, path)) return out.state = reader.missing() ? Lookup::Missing : Lookup::Failed;
    if (reader.size() < DAY_HEADER) {
        out.torn = true;
        const size_t bytes = std::min<size_t>(8, reader.size());
        if (bytes && !reader.read_at(0, block, bytes)) return out.state = Lookup::Failed;
        out.foreign = bytes && memcmp(block, "ABRDAY01", bytes);
        return out.state = Lookup::Invalid;
    }
    if (!reader.read_at(0, block, DAY_HEADER)) return out.state = Lookup::Failed;
    out.foreign = memcmp(block, "ABRDAY01", 8) || SdStorage::get_le16(block + 8) != 1 ||
        SdStorage::get_le16(block + 10) != DAY_ROW || SdStorage::get_le32(block + 20) != table_day(prefix);
    if (out.foreign ||
        SdStorage::get_le32(block + 56) || crc32_ieee(block, 60) != SdStorage::get_le32(block + 60))
        return out.state = Lookup::Invalid;
    out.generation = SdStorage::get_le32(block + 12); out.count = SdStorage::get_le32(block + 16);
    if (!out.generation || (out.generation & 1) != bank || out.count > DAY_MAX_ROWS) return out.state = Lookup::Invalid;
    const uint64_t expected_bytes = DAY_HEADER + uint64_t(out.count) * DAY_ROW + DAY_FOOTER;
    if (reader.size() != expected_bytes) {
        out.torn = reader.size() < expected_bytes;
        return out.state = Lookup::Invalid;
    }
    uint8_t expected[32]; memcpy(expected, block + 24, 32); memcpy(out.digest, expected, 32);
    Digest rows, whole;
    if (!whole.add(block, DAY_HEADER)) return out.state = Lookup::Failed;
    for (uint32_t at = 0; at < out.count;) {
        const size_t count = std::min<size_t>(SdStorage::READ_CHUNK_BYTES / DAY_ROW, out.count - at);
        const size_t bytes = count * DAY_ROW;
        if (reader.read(block, bytes) != bytes || !whole.add(block, bytes) || !rows.add(block, bytes)) return out.state = Lookup::Failed;
        for (size_t i = 0; i < count; ++i) {
            DayRecord row;
            if (!decode_row(block + i * DAY_ROW, row)) return out.state = Lookup::Invalid;
            if (visitor && !visitor(row, context)) return out.state = Lookup::Failed;
        }
        at += count;
    }
    uint8_t hash[32];
    if (!rows.finish(hash) || memcmp(hash, expected, 32) || reader.read(block, DAY_FOOTER) != DAY_FOOTER ||
        !whole.finish(hash) || memcmp(hash, block, DAY_FOOTER)) return out.state = Lookup::Invalid;
    return out.state = Lookup::Ready;
}
int chosen_bank(const Bank (&banks)[2]) {
    if (banks[0].state != Lookup::Ready) return banks[1].state == Lookup::Ready ? 1 : -1;
    if (banks[1].state != Lookup::Ready) return 0;
    return banks[1].generation > banks[0].generation ? 1 : 0;
}
Lookup bank_failure(const Bank (&banks)[2]) {
    if (banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return Lookup::Failed;
    return banks[0].state == Lookup::Invalid || banks[1].state == Lookup::Invalid ? Lookup::Invalid : Lookup::Missing;
}

struct DaySearch {
    const DayRecord *identity = nullptr;
    const uint8_t *key = nullptr, *digest = nullptr;
    bool document = false, alias_reserved = false;
    uint32_t alias_probe = 0;
    DayRecord found[2];
    bool matched[2] = {};
};
bool search_row(const DayRecord &row, void *opaque) {
    auto &search = *static_cast<DaySearch *>(opaque);
    if (search.digest) {
        if (row.alias == search.alias_probe && (row.kind == DayRecord::DocumentRow) == search.document &&
            memcmp(row.digest, search.digest, 32)) search.alias_reserved = true;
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
Lookup find_day(const SdStorage::Session &session, const char *prefix, DaySearch &search, uint8_t *block) {
    Bank banks[2];
    uint32_t selected = 0;
    bool reserved = false;
    for (unsigned i = 0; i < 2; ++i) {
        DaySearch candidate;
        candidate.identity = search.identity; candidate.key = search.key;
        candidate.digest = search.digest; candidate.document = search.document;
        candidate.alias_probe = search.alias_probe;
        if (scan_bank(session, prefix, i, banks[i], block, search_row, &candidate) != Lookup::Ready) continue;
        reserved |= candidate.alias_reserved;
        if (banks[i].generation > selected) {
            search = candidate; selected = banks[i].generation;
        }
    }
    search.alias_reserved = reserved;
    if (chosen_bank(banks) < 0) return bank_failure(banks);
    return search.matched[0] || search.matched[1] ? Lookup::Ready : Lookup::Missing;
}

struct RowStream {
    uint8_t *block;
    size_t used = 0;
    uint32_t count = 0;
    Digest hash;
    SdStorage::Writer *writer = nullptr;
    Digest *whole = nullptr;
    bool (*cancelled)(void *) = nullptr;
    void *context = nullptr;
    bool flush() {
        if (!used) return true;
        if ((cancelled && cancelled(context)) || (writer && !writer->write(block, used)) ||
            (whole && !whole->add(block, used))) return false;
        used = 0; return true;
    }
    bool append(const DayRecord &row) {
        if (count == DAY_MAX_ROWS) return false;
        if (used + DAY_ROW > SdStorage::READ_CHUNK_BYTES && !flush()) return false;
        encode_row(row, block + used);
        if (!hash.add(block + used, DAY_ROW)) return false;
        used += DAY_ROW; ++count;
        return true;
    }
};

// Reads one source row at a time through a separate bounded stack block. The
// writer batches rows in its existing caller-owned 4 KiB scratch buffer.
bool transform_rows(const SdStorage::Session &session, const char *prefix, int source,
                    const Bank &bank, const DayRecord *added, DayVisitor keep, void *context,
                    RowStream &output) {
    if (source >= 0) {
        char path[PATH_BYTES]; SdStorage::Reader reader;
        if (!bank_path(prefix, unsigned(source), path) || !reader.open(session, path) || !reader.seek(DAY_HEADER)) return false;
        for (uint32_t at = 0; at < bank.count;) {
            const size_t count = std::min<size_t>(SdStorage::READ_CHUNK_BYTES / DAY_ROW, bank.count - at);
            if (reader.read(output.block, count * DAY_ROW) != count * DAY_ROW) return false;
            for (size_t i = 0; i < count; ++i) {
                DayRecord row;
                if (!decode_row(output.block + i * DAY_ROW, row)) return false;
                if (keep && !keep(row, context)) continue;
                if (added && same_name(row, *added) && row.kind == DayRecord::DocumentRow &&
                    !(row.flags & DayRecord::Retired) && (row.generation & 1) == (added->generation & 1))
                    row.flags |= DayRecord::Retired;
                if (!output.append(row)) return false;
            }
            if (!output.flush()) return false;
            at += count;
        }
    }
    return !added || output.append(*added);
}

bool update_day(const SdStorage::Session &session, const char *prefix, const DayRecord *added,
                DayVisitor keep, void *context, uint8_t *block, bool (*cancelled)(void *) = nullptr) {
    Bank banks[2];
    for (unsigned i = 0; i < 2; ++i) scan_bank(session, prefix, i, banks[i], block);
    const int source = chosen_bank(banks);
    if (source < 0 && bank_failure(banks) == Lookup::Failed) return false;
    const Bank empty;
    const auto &current = source < 0 ? empty : banks[source];
    if (cancelled && cancelled(context)) return false;
    const uint32_t generation = current.generation + 1;
    uint8_t header[DAY_HEADER] = {}, hash[32];
    {
        RowStream stream{block};
        if (!transform_rows(session, prefix, source, current, added, keep, context, stream) || !stream.hash.finish(hash)) return false;
        memcpy(header, "ABRDAY01", 8); SdStorage::put_le16(header + 8, 1); SdStorage::put_le16(header + 10, DAY_ROW);
        SdStorage::put_le32(header + 12, generation); SdStorage::put_le32(header + 16, stream.count);
    }
    if (!added && source >= 0 && !memcmp(current.digest, hash, 32) &&
        banks[source ^ 1].state == Lookup::Ready && !memcmp(banks[source ^ 1].digest, hash, 32)) return true;
    if (current.generation == UINT32_MAX || banks[generation & 1].foreign) return false;
    SdStorage::put_le32(header + 20, table_day(prefix));
    memcpy(header + 24, hash, 32); SdStorage::put_le32(header + 60, crc32_ieee(header, 60));
    char path[PATH_BYTES]; SdStorage::Writer writer;
    if (!bank_path(prefix, generation & 1, path) || (cancelled && cancelled(context)) ||
        !writer.open(session, path) || !writer.write(header, sizeof(header))) return false;
    Digest whole;
    if (!whole.add(header, sizeof(header))) return false;
    RowStream stream{block}; stream.writer = &writer; stream.whole = &whole;
    stream.cancelled = cancelled; stream.context = context;
    if (!transform_rows(session, prefix, source, current, added, keep, context, stream) || !stream.flush() ||
        !stream.hash.finish(hash) || memcmp(hash, header + 24, 32) || !whole.finish(hash) ||
        (cancelled && cancelled(context)) || !writer.write(hash, sizeof(hash)) ||
        !writer.finish(DAY_HEADER + uint64_t(stream.count) * DAY_ROW + DAY_FOOTER)) return false;
    Bank checked;
    return scan_bank(session, prefix, generation & 1, checked, block) == Lookup::Ready && checked.generation == generation;
}

bool verify_body(const SdStorage::Session &session, const char *path, const uint8_t hash[32],
                 uint32_t bytes, uint8_t *block) {
    SdStorage::Reader reader;
    if (!reader.open(session, path) || reader.size() != bytes) return false;
    Digest digest;
    for (uint32_t at = 0; at < bytes;) {
        const size_t count = std::min<size_t>(SdStorage::READ_CHUNK_BYTES, bytes - at);
        if (reader.read(block, count) != count || !digest.add(block, count)) return false;
        at += count;
    }
    uint8_t actual[32]; return digest.finish(actual) && !memcmp(actual, hash, 32);
}

bool choose_alias(const SdStorage::Session &session, const char *prefix, DayRecord &row,
                  uint8_t *block, bool &exists, bool incremental = false) {
    Bank banks[2];
    for (unsigned i = 0; i < 2; ++i) scan_bank(session, prefix, i, banks[i], block);
    if (banks[0].foreign || banks[1].foreign || banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return false;
    const int latest = chosen_bank(banks);
    if (latest >= 0 && banks[latest].generation == UINT32_MAX) return false;
    const uint32_t first = (uint32_t(row.digest[0]) << 24) | (uint32_t(row.digest[1]) << 16) |
        (uint32_t(row.digest[2]) << 8) | row.digest[3];
    DaySearch search; search.digest = row.digest; search.document = row.kind == DayRecord::DocumentRow;
    search.alias_probe = first;
    const auto found = find_day(session, prefix, search, block);
    char path[PATH_BYTES];
    uint32_t missing_alias = 0; bool missing_mapping = false;
    if (found == Lookup::Failed) return false;
    if (found == Lookup::Ready) {
        row.alias = search.found[0].alias;
        if (!alias_path(prefix, row.alias, search.document, path)) return false;
        SdStorage::Reader reader;
        if (!reader.open(session, path)) {
            if (!reader.missing()) return false;
            missing_mapping = true; missing_alias = row.alias;
        } else {
            exists = true;
            const bool size = reader.size() == row.bytes; reader.close();
            return size && (incremental || verify_body(session, path, row.digest, row.bytes, block));
        }
    }
    for (uint32_t probe = 0; probe < 4096; ++probe) {
        row.alias = first + probe;
        if (missing_mapping && row.alias == missing_alias) continue;
        if (probe) {
            search = {}; search.digest = row.digest; search.document = row.kind == DayRecord::DocumentRow;
            search.alias_probe = row.alias;
            if (find_day(session, prefix, search, block) == Lookup::Failed) return false;
        }
        if (search.alias_reserved) continue;
        if (!alias_path(prefix, row.alias, search.document, path)) return false;
        SdStorage::Reader reader;
        if (!reader.open(session, path)) {
            if (!reader.missing()) return false;
            exists = false; return true;
        }
        const bool size = reader.size() == row.bytes; reader.close();
        if (size && verify_body(session, path, row.digest, row.bytes, block)) { exists = true; return true; }
    }
    return false;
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

namespace {
struct RecordVisitor { DayVisitor visitor; void *context; bool retired; };
bool visit_record(const DayRecord &row, void *opaque) {
    auto &visitor = *static_cast<RecordVisitor *>(opaque);
    DayRecord effective = row;
    if (visitor.retired) effective.flags |= DayRecord::Retired;
    return visitor.visitor(effective, visitor.context);
}
}

namespace {
struct BankWalk {
    Bank banks[2];
    Digest rows, whole;
    uint32_t offset = 0;
    unsigned walk_phase = 0; // validate 0/1, enumerate 0/1, complete
    bool validated_header = false;
    int newest = -1;
    void reset_walk() {
        banks[0] = {}; banks[1] = {}; rows.reset(); whole.reset();
        offset = walk_phase = 0; validated_header = false; newest = -1;
    }
    bool bound(const uint8_t *bytes, const Bank &bank) const {
        return SdStorage::get_le32(bytes + 12) == bank.generation &&
            SdStorage::get_le32(bytes + 16) == bank.count && !memcmp(bytes + 24, bank.digest, 32) &&
            crc32_ieee(bytes, 60) == SdStorage::get_le32(bytes + 60);
    }
    void next() { ++walk_phase; offset = 0; validated_header = false; rows.reset(); whole.reset(); }
    Lookup walk(const SdStorage::Session &session, const char *prefix, DayVisitor visitor,
                void *context, uint8_t *block, bool (*cancelled)(void *)) {
        if (walk_phase == 4) return Lookup::Ready;
        if (cancelled && cancelled(context)) return Lookup::Failed;
        const unsigned slot = walk_phase & 1;
        auto &bank = banks[slot];
        if (walk_phase >= 2 && bank.state != Lookup::Ready) { next(); return Lookup::Missing; }
        char path[PATH_BYTES]; SdStorage::Reader reader;
        if (!bank_path(prefix, slot, path)) return Lookup::Failed;
        if (!reader.open(session, path)) {
            if (walk_phase >= 2 || !reader.missing()) return Lookup::Failed;
            bank.state = Lookup::Missing; next(); return Lookup::Missing;
        }
        if (cancelled && cancelled(context)) return Lookup::Failed;
        if (reader.size() < DAY_HEADER) {
            if (walk_phase >= 2) return Lookup::Failed;
            const size_t bytes = std::min<size_t>(8, reader.size());
            if (bytes && !reader.read_at(0, block, bytes)) return Lookup::Failed;
            bank.torn = true; bank.foreign = bytes && memcmp(block, "ABRDAY01", bytes);
            bank.state = Lookup::Invalid; next(); return Lookup::Missing;
        }
        if (reader.read_at(0, block, DAY_HEADER) != true) return Lookup::Failed;
        if (validated_header || walk_phase >= 2) {
            if (!bound(block, bank)) return Lookup::Invalid;
        } else {
            bank.foreign = memcmp(block, "ABRDAY01", 8) || SdStorage::get_le16(block + 8) != 1 ||
                SdStorage::get_le16(block + 10) != DAY_ROW || SdStorage::get_le32(block + 20) != table_day(prefix);
            bank.state = Lookup::Invalid;
            if (bank.foreign || SdStorage::get_le32(block + 56) ||
                crc32_ieee(block, 60) != SdStorage::get_le32(block + 60)) { next(); return Lookup::Missing; }
            bank.generation = SdStorage::get_le32(block + 12); bank.count = SdStorage::get_le32(block + 16);
            memcpy(bank.digest, block + 24, 32);
            if (!bank.generation || (bank.generation & 1) != slot || bank.count > DAY_MAX_ROWS) { next(); return Lookup::Missing; }
            const uint64_t expected = DAY_HEADER + uint64_t(bank.count) * DAY_ROW + DAY_FOOTER;
            if (reader.size() != expected) { bank.torn = reader.size() < expected; next(); return Lookup::Missing; }
            if (!whole.add(block, DAY_HEADER)) return Lookup::Failed;
            validated_header = true;
        }
        if (cancelled && cancelled(context)) return Lookup::Failed;
        if (!reader.seek(DAY_HEADER + uint64_t(offset) * DAY_ROW)) return Lookup::Failed;
        if (offset < bank.count) {
            const size_t count = std::min<size_t>(SdStorage::READ_CHUNK_BYTES / DAY_ROW, bank.count - offset);
            const size_t bytes = count * DAY_ROW;
            if (reader.read(block, bytes) != bytes) return Lookup::Failed;
            for (size_t i = 0; i < count; ++i) {
                DayRecord row;
                if (!decode_row(block + i * DAY_ROW, row)) {
                    if (walk_phase >= 2) return Lookup::Invalid;
                    bank.state = Lookup::Invalid; next(); return Lookup::Missing;
                }
                if (walk_phase >= 2) {
                    if (cancelled && cancelled(context)) return Lookup::Failed;
                    if (int(slot) != newest) row.flags |= DayRecord::Retired;
                    if (!visitor(row, context)) return Lookup::Failed;
                    ++offset;
                }
            }
            if (walk_phase < 2) {
                if (!whole.add(block, bytes) || !rows.add(block, bytes)) return Lookup::Failed;
                offset += count;
            }
            return Lookup::Missing;
        }
        if (walk_phase < 2) {
            uint8_t hash[32];
            if (reader.read(block, DAY_FOOTER) != DAY_FOOTER || !rows.snapshot(hash)) return Lookup::Failed;
            bank.state = memcmp(hash, bank.digest, 32) ? Lookup::Invalid : Lookup::Ready;
            if (!whole.snapshot(hash)) return Lookup::Failed;
            if (memcmp(hash, block, DAY_FOOTER)) bank.state = Lookup::Invalid;
        }
        next();
        return walk_phase == 4 ? Lookup::Ready : Lookup::Missing;
    }
};
} // namespace
struct DayRead::Work : BankWalk {};
DayRead::~DayRead() {
    if (work) { work->~Work(); aircannect::Memory::free(work); }
}

Lookup day_records(const SdStorage::Session &session, const char *prefix, DayVisitor visitor, void *context,
                   bool (*cancelled)(void *), DayRead *resume) {
    auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!block) return Lookup::Failed;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
    if (resume) {
        if (!resume->work) {
            void *memory = aircannect::Memory::alloc_large(sizeof(DayRead::Work));
            if (!memory) return Lookup::Failed;
            resume->work = new (memory) DayRead::Work;
        }
        auto &work = *resume->work;
        for (;;) {
            if (work.walk_phase == 2 && work.newest < 0) {
                work.newest = chosen_bank(work.banks);
                if (work.newest < 0 || work.banks[0].foreign || work.banks[1].foreign ||
                    (work.banks[0].state == Lookup::Invalid && !work.banks[0].torn) ||
                    (work.banks[1].state == Lookup::Invalid && !work.banks[1].torn)) return Lookup::Invalid;
            }
            const auto state = work.walk(session, prefix, visitor, context, block, cancelled);
            if (state != Lookup::Missing) return state;
        }
    }
    Bank banks[2];
    for (unsigned i = 0; i < 2; ++i) scan_bank(session, prefix, i, banks[i], block);
    if (chosen_bank(banks) < 0 || banks[0].foreign || banks[1].foreign ||
        (banks[0].state == Lookup::Invalid && !banks[0].torn) ||
        (banks[1].state == Lookup::Invalid && !banks[1].torn) ||
        banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return bank_failure(banks);
    const int newest = chosen_bank(banks);
    for (unsigned i = 0; i < 2; ++i) {
        RecordVisitor effective{visitor, context, int(i) != newest};
        if (banks[i].state == Lookup::Ready && scan_bank(session, prefix, i, banks[i], block, visit_record, &effective) != Lookup::Ready) return Lookup::Failed;
    }
    return Lookup::Ready;
}
struct DayPrune::Work : BankWalk {
    uint8_t header[DAY_HEADER] = {};
    uint32_t count = 0, written = 0;
    uint16_t pending_rows = 0, pending_input = 0;
    int source = -1;
    enum Phase { Begin, Hash, HashAdded, Header, Copy, CopyAdded, Footer, Check, Done } phase = Begin;
    void reset() {
        reset_walk();
        memset(header, 0, sizeof(header)); count = written = 0; pending_rows = pending_input = 0;
        source = -1; phase = Begin;
    }
    bool chunk(const SdStorage::Session &session, const char *prefix, DayVisitor keep,
               void *context, uint8_t *block, bool copying, bool (*cancelled)(void *), const DayRecord *added) {
        const auto &bank = banks[source];
        if (offset >= bank.count) return true;
        char path[PATH_BYTES];
        if (copying && added && pending_input) {
            if (pending_rows) {
                SdStorage::Writer writer;
                const size_t bytes = size_t(pending_rows) * DAY_ROW;
                if (!bank_path(prefix, unsigned(source ^ 1), path) ||
                    !writer.open(session, path, DAY_HEADER + uint64_t(written) * DAY_ROW, true,
                        SdStorage::Writer::Mode::Sequential, cancelled, context) || !writer.write(block, bytes)) return false;
                writer.close();
                if (!whole.add(block, bytes)) return false;
                written += pending_rows;
            }
            offset += pending_input; pending_rows = pending_input = 0;
            return true;
        }
        SdStorage::Reader reader;
        if (!bank_path(prefix, unsigned(source), path) || !reader.open(session, path) ||
            reader.read(block, DAY_HEADER) != DAY_HEADER ||
            SdStorage::get_le32(block + 12) != bank.generation ||
            SdStorage::get_le32(block + 16) != bank.count || memcmp(block + 24, bank.digest, 32) ||
            crc32_ieee(block, 60) != SdStorage::get_le32(block + 60) ||
            !reader.seek(DAY_HEADER + uint64_t(offset) * DAY_ROW)) return false;
        const size_t n = std::min<size_t>(SdStorage::READ_CHUNK_BYTES / DAY_ROW, bank.count - offset);
        if (reader.read(block, n * DAY_ROW) != n * DAY_ROW) return false;
        reader.close();
        size_t used = 0;
        for (size_t i = 0; i < n; ++i) {
            DayRecord row;
            if (!decode_row(block + i * DAY_ROW, row)) return false;
            if (keep && !keep(row, context)) continue;
            if (added && row.kind == DayRecord::DocumentRow && same_name(row, *added) &&
                (row.generation & 1) == (added->generation & 1)) row.flags |= DayRecord::Retired;
            encode_row(row, block + used); used += DAY_ROW;
        }
        if (copying && added) {
            pending_rows = used / DAY_ROW; pending_input = n;
            return true;
        }
        if (copying && used) {
            SdStorage::Writer writer;
            if (!bank_path(prefix, unsigned(source ^ 1), path) ||
                !writer.open(session, path, DAY_HEADER + uint64_t(written) * DAY_ROW, true,
                    SdStorage::Writer::Mode::Sequential, cancelled, context) ||
                !writer.write(block, used)) return false;
            writer.close();
            if (!whole.add(block, used)) return false;
            written += used / DAY_ROW;
        } else if (!copying) {
            if (!rows.add(block, used)) return false;
            count += used / DAY_ROW;
        }
        offset += n;
        return true;
    }
    bool step(const SdStorage::Session &session, const char *prefix, DayVisitor keep,
              void *context, uint8_t *block, bool (*cancelled)(void *), const DayRecord *added = nullptr) {
        if (phase == Done) return true;
        if (!added && cancelled && cancelled(context)) return false;
        if (phase == Begin) {
            if (walk_phase < 2) {
                walk(session, prefix, nullptr, context, block, added ? nullptr : cancelled);
                return false;
            }
            source = chosen_bank(banks);
            if (source < 0 || banks[0].foreign || banks[1].foreign ||
                (banks[0].state == Lookup::Invalid && !banks[0].torn) ||
                (banks[1].state == Lookup::Invalid && !banks[1].torn) ||
                banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return false;
            offset = 0; rows.reset(); whole.reset(); phase = Hash; return false;
        }
        const auto &bank = banks[source];
        if (phase == Hash) {
            if (offset < bank.count) { chunk(session, prefix, keep, context, block, false, cancelled, added); return false; }
            phase = HashAdded; return false;
        }
        if (phase == HashAdded) {
            if (added) {
                encode_row(*added, block);
                if (!rows.add(block, DAY_ROW)) return false;
                ++count;
            }
            uint8_t hash[32];
            if (!rows.finish(hash)) return false;
            if (!memcmp(hash, bank.digest, 32) && banks[source ^ 1].state == Lookup::Ready &&
                !memcmp(hash, banks[source ^ 1].digest, 32)) { phase = Done; return true; }
            if (bank.generation == UINT32_MAX) return false;
            memcpy(header, "ABRDAY01", 8);
            SdStorage::put_le16(header + 8, 1); SdStorage::put_le16(header + 10, DAY_ROW);
            SdStorage::put_le32(header + 12, bank.generation + 1); SdStorage::put_le32(header + 16, count);
            SdStorage::put_le32(header + 20, table_day(prefix)); memcpy(header + 24, hash, 32);
            SdStorage::put_le32(header + 60, crc32_ieee(header, 60));
            phase = Header; return false;
        }
        char path[PATH_BYTES];
        if (!bank_path(prefix, unsigned(source ^ 1), path)) return false;
        if (phase == Header) {
            SdStorage::Writer writer;
            if (!writer.open(session, path, 0, false, SdStorage::Writer::Mode::Sequential, cancelled, context) ||
                !writer.write(header, sizeof(header))) return false;
            writer.close(); whole.reset();
            if (!whole.add(header, sizeof(header))) return false;
            offset = written = 0; phase = Copy; return false;
        }
        if (phase == Copy) {
            if (offset < bank.count) { chunk(session, prefix, keep, context, block, true, cancelled, added); return false; }
            phase = CopyAdded; return false;
        }
        if (phase == CopyAdded) {
            if (added) {
                encode_row(*added, block); SdStorage::Writer writer;
                const uint64_t bytes = DAY_HEADER + uint64_t(written) * DAY_ROW;
                if (!writer.open(session, path, bytes, true, SdStorage::Writer::Mode::Sequential, cancelled, context) ||
                    !writer.write(block, DAY_ROW)) return false;
                writer.close();
                if (!whole.add(block, DAY_ROW)) return false;
                ++written;
            }
            if (written != count) return false;
            phase = Footer; return false;
        }
        if (phase == Footer) {
            uint8_t hash[32];
            if (!whole.snapshot(hash)) return false;
            SdStorage::Writer writer;
            const uint64_t bytes = DAY_HEADER + uint64_t(written) * DAY_ROW;
            if (!writer.open(session, path, bytes, true, SdStorage::Writer::Mode::Sequential, cancelled, context) || !writer.write(hash, sizeof(hash)) ||
                !writer.finish(bytes + sizeof(hash))) return false;
            rows.reset(); whole.reset(); offset = 0; validated_header = false;
            walk_phase = unsigned(source ^ 1); banks[source ^ 1] = {};
            phase = Check; return false;
        }
        if (phase == Check) {
            const unsigned target = unsigned(source ^ 1);
            if (walk_phase == target) {
                walk(session, prefix, nullptr, context, block, added ? nullptr : cancelled);
                return false;
            }
            const auto &checked = banks[target];
            if (checked.state != Lookup::Ready || checked.generation != bank.generation + 1 ||
                memcmp(checked.digest, header + 24, 32)) return false;
            if (added) { phase = Done; return true; }
            // Restart from the committed snapshot to mirror its retained rows.
            reset(); return false;
        }
        return false;
    }
};
DayPrune::~DayPrune() {
    if (work) { work->~Work(); aircannect::Memory::free(work); }
}
bool day_prune(const SdStorage::Session &session, const char *prefix, DayVisitor keep, void *context,
               bool (*cancelled)(void *), DayPrune *resume) {
    auto *block = static_cast<uint8_t *>(aircannect::Memory::alloc_large(SdStorage::READ_CHUNK_BYTES));
    if (!block) return false;
    std::unique_ptr<uint8_t, decltype(&aircannect::Memory::free)> buffer(block, aircannect::Memory::free);
    if (resume) {
        if (!resume->work) {
            void *memory = aircannect::Memory::alloc_large(sizeof(DayPrune::Work));
            if (!memory) return false;
            resume->work = new (memory) DayPrune::Work;
        }
        for (;;) {
            auto &work = *resume->work;
            const auto phase = work.phase;
            const auto walk_phase = work.walk_phase;
            const bool validated_header = work.validated_header;
            const uint32_t offset = work.offset, written = work.written, count = work.count;
            const int source = work.source;
            if (work.step(session, prefix, keep, context, block, cancelled)) return true;
            if ((cancelled && cancelled(context)) ||
                (phase == work.phase && walk_phase == work.walk_phase && validated_header == work.validated_header &&
                 offset == work.offset && written == work.written &&
                 count == work.count && source == work.source)) return false;
        }
    }
    Bank banks[2];
    for (unsigned i = 0; i < 2; ++i) {
        scan_bank(session, prefix, i, banks[i], block);
        if (banks[i].foreign || banks[i].state == Lookup::Failed ||
            (banks[i].state == Lookup::Invalid && !banks[i].torn)) return false;
    }
    if (chosen_bank(banks) < 0) return false;
    return update_day(session, prefix, nullptr, keep, context, block, cancelled) &&
        update_day(session, prefix, nullptr, keep, context, block, cancelled);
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

Lookup validate_content(const SdStorage::Session &session, const char *prefix, const Publication &out) {
    char path[PATH_BYTES];
    uint8_t bytes[HEADER_BYTES];
    SdStorage::Reader reader;
    if (!(day_prefix(prefix) ? alias_path(prefix, out.alias, false, path) : content_path(prefix, out.digest, path)) ||
        !reader.open(session, path)) return Lookup::Failed;
    if (reader.size() != out.bytes || !reader.read_at(0, bytes, HEADER_BYTES)) return Lookup::Invalid;
    if (memcmp(bytes, "ABTILE01", 8) || SdStorage::get_le16(bytes + 8) != VERSION ||
        SdStorage::get_le32(bytes + 12) != out.bytes || memcmp(bytes + 20, out.source, 32)) return Lookup::Invalid;
    return Lookup::Ready;
}

Lookup lookup(const SdStorage::Session &session, const char *prefix,
              const uint8_t key[32], Publication &out) {
    const auto found = lookup_reference(session, prefix, key, out);
    return found == Lookup::Ready ? validate_content(session, prefix, out) : found;
}

namespace {
struct DocumentScratch {
    char path[PATH_BYTES], part[PATH_BYTES];
    uint8_t block[SdStorage::READ_CHUNK_BYTES];
};
static_assert(sizeof(DocumentScratch) <= 4608, "bounded document scratch fallback");

bool document_path(const char *prefix, const uint8_t hash[32], char (&out)[PATH_BYTES]) {
    return content_path(prefix, hash, out, true);
}

bool document_content(const SdStorage::Session &session, const char *prefix,
                      const Document &document, aircannect::LargeTextBuffer &out,
                      DocumentScratch &scratch, bool (*cancelled)(void *) = nullptr, void *context = nullptr,
                      bool resume = false) {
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
        if (reader.read(bytes, count) != count || (!resume && !digest.add(bytes, count)) ||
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
                     Document &out, char (&path)[PATH_BYTES]) {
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
                     unsigned slot, Document &out) {
    if (slot > 1) return Lookup::Invalid;
    char path[PATH_BYTES];
    return document_head(session, prefix, slot, out, path);
}

bool document_read(const SdStorage::Session &session, const char *prefix,
                   Document &document, aircannect::LargeTextBuffer &out,
                   const uint8_t *key, bool fallback, bool (*cancelled)(void *), void *context,
                   bool resume) {
    if (resume && fallback) return false;
    if (!resume) out.clear();
    if (key && memcmp(key, document.key, 32)) return false;
    void *memory = aircannect::Memory::alloc_large(sizeof(DocumentScratch));
    if (!memory) return false;
    std::unique_ptr<DocumentScratch, decltype(&aircannect::Memory::free)> scratch(
        new (memory) DocumentScratch, aircannect::Memory::free);
    if (document_content(session, prefix, document, out, *scratch, cancelled, context, resume)) return true;
    if (!fallback || !session.valid() || out.overflowed() || (cancelled && cancelled(context))) return false;
    Document previous;
    if (document_head(session, prefix, unsigned((document.generation & 1) ^ 1), previous, scratch->path) != Lookup::Ready ||
        int32_t(previous.generation - document.generation) >= 0 ||
        (key && memcmp(key, previous.key, 32)) || !memcmp(previous.digest, document.digest, 32) ||
        !document_content(session, prefix, previous, out, *scratch, cancelled, context)) return false;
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

static bool publish_document(const SdStorage::Session &session, const char *prefix,
    const uint8_t key[32], const uint8_t *data, size_t length, Document &out, Document *retired) {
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
        bool exists = false;
        if (!choose_alias(session, prefix, row, scratch->block, exists) ||
            !alias_path(prefix, row.alias, true, scratch->path) || !session.ensure_parent(scratch->path, false)) return false;
        out.alias = row.alias;
        if (!exists) {
            SdStorage::Writer writer;
            if (!writer.open(session, scratch->path) || !writer.write(data, length) || !writer.finish(length) ||
                !verify_body(session, scratch->path, out.digest, out.bytes, scratch->block)) return false;
        }
        if (old == Lookup::Ready && previous.alias == out.alias && !memcmp(previous.digest, out.digest, 32) && !memcmp(previous.key, key, 32)) {
            out = previous; return true;
        }
        if (!update_day(session, prefix, &row, nullptr, nullptr, scratch->block)) return false;
        if (retired) *retired = replaced;
        return true;
    }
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
    if (old == Lookup::Ready && previous.alias == out.alias && !memcmp(previous.digest, out.digest, 32) &&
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
        return (!fs.exists(path) || fs.remove(path)) && fs.rename(part, path);
    });
    if (committed && retired) *retired = replaced;
    return committed;
}

bool document_publish(const SdStorage::Session &session, const char *prefix,
                      const uint8_t key[32], const uint8_t *data, size_t length, Document &out) {
    return publish_document(session, prefix, key, data, length, out, nullptr);
}

bool index_publish(const SdStorage::Session &session, const uint8_t key[32],
                   const uint8_t *data, size_t length, Document &out, Document &retired) {
    return publish_document(session, Paths::index, key, data, length, out, &retired);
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
        return !fs.exists(path) || fs.remove(path);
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

// Lives in the producer's inactive tile-output workspace during a checkpoint
// or final publication. It retains progress, never another history-sized table.
struct DayCommit : DayPrune::Work {
    enum Mode { Checkpoint, Alias, Reference } mode;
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
        if (authoritative && record.kind == DayRecord::DocumentRow && same_name(record, self.row))
            self.previous = std::max(self.previous, record.generation);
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
                     uint8_t *block, bool (*cancelled)(void *), void *context) {
        cancel_callback = cancelled; cancel_context = context;
        if (stage == Complete) return true;
        if (probe >= 4096) return false;
        if (stage == Validate) {
            if (walk_phase < 2) { walk(session, prefix, nullptr, context, block, nullptr); return false; }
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
            if (walk_phase < 4) { walk(session, prefix, observe, this, block, nullptr); return false; }
            if (mode == Reference) {
                if (selected) { stage = Complete; return true; }
                offset = count = written = 0; rows.reset(); whole.reset(); phase = Hash; stage = Table;
                return false;
            }
            if (previous == UINT32_MAX) return false;
            row.generation = mode == Checkpoint ? previous + 1 : 1;
            stage = Candidate; return false;
        }
        char path[PATH_BYTES];
        if (!alias_path(prefix, row.alias, row.kind == DayRecord::DocumentRow, path)) return false;
        if (stage == Candidate) {
            if ((reserved && !mapped) || (missing_mapping && row.alias == missing_alias)) {
                if (++probe >= 4096) return false;
                ++row.alias; select(); return false;
            }
            SdStorage::Reader reader;
            if (!reader.open(session, path)) {
                if (!reader.missing()) return false;
                if (mapped) {
                    missing_mapping = true; missing_alias = row.alias;
                    ++row.alias; ++probe; select(); return false;
                }
                exists = false;
                if (mode == Alias) { stage = Complete; return true; }
                stage = Body; return false;
            }
            if (reader.size() != row.bytes) {
                if (mapped) return false;
                ++row.alias; if (++probe >= 4096) return false; select(); return false;
            }
            exists = true;
            if (mode == Alias && mapped) { stage = Complete; return true; }
            body_offset = 0; whole.reset(); stage = Verify; return false;
        }
        if (stage == Verify) {
            if (body_offset < row.bytes) {
                SdStorage::Reader reader;
                if (!reader.open(session, path) || !reader.seek(body_offset)) return false;
                const size_t bytes = std::min<size_t>(SdStorage::READ_CHUNK_BYTES, row.bytes - body_offset);
                if (reader.read(block, bytes) != bytes || !whole.add(block, bytes)) return false;
                body_offset += bytes; return false;
            }
            uint8_t hash[32]; if (!whole.snapshot(hash)) return false;
            if (memcmp(hash, row.digest, 32)) {
                if (mapped) return false;
                ++row.alias; if (++probe >= 4096) return false; select(); return false;
            }
            if (mode == Alias) { stage = Complete; return true; }
            offset = count = written = 0; rows.reset(); whole.reset(); phase = Hash; stage = Table; return false;
        }
        if (stage == Body) {
            SdStorage::Writer writer;
            if (!session.ensure_parent(path, false) || !writer.open(session, path) ||
                !writer.write(body, row.bytes) || !writer.finish(row.bytes)) return false;
            body_offset = 0; whole.reset(); stage = Verify; return false;
        }
        if (stage == Table) {
            if (DayPrune::Work::step(session, prefix, nullptr, context, block, cancelled, &row)) {
                stage = Complete; return true;
            }
        }
        return false;
    }
};

struct Producer::Work {
    struct Timings {
        uint64_t setup = 0, spool = 0, base = 0, reduce = 0;
        uint64_t checkpoint = 0, restore = 0, verify = 0, publish = 0;
        uint64_t base_io = 0, reduce_io = 0, base_write = 0, reduce_write = 0;
        uint64_t base_read = 0, reduce_read = 0, base_open = 0, reduce_open = 0;
        uint64_t reduce_flush = 0;
        uint32_t checkpoints = 0, pauses = 0;
        bool enabled = Log::get_cat_level(CAT_REPORT) >= LOG_DEBUG, reported = false;
    } timing;
    static_assert(sizeof(Timings) <= 152, "bounded producer phase counters");
    enum class Phase : uint8_t {
        Records, Restore, RestoreBytes, RestoreCommit, Header, Tiles, Checkpoint,
        Seal, VerifyPart, PublishContent, CopyContent, VerifyExisting, RemovePart,
        Reference, PublishReference, Done
    };
    SdStorage::Session session;
    bool (*cancelled)(void *);
    void *context;
    const char *failure = nullptr;
    bool started = false, published = false, paused = false, interrupted = false, commit_active = false;
    Phase phase = Phase::Records;

    Metadata metadata;
    uint16_t signals[MAX_TRACKS] = {};
    uint32_t offsets[MAX_TRACKS] = {}, stride = 0;
    uint8_t key[32] = {};
    char prefix[96] = {}, spool_path[PATH_BYTES] = {}, part_path[PATH_BYTES] = {};

    bool writer_open = false;
    SdStorage::Writer writer;
    SdStorage::Reader reader;

    Digest source;
    uint32_t records = 0, written_records = 0;
    uint64_t spooled = 0;
    uint32_t record_channel = 0, record_sample = 0;

    Digest content;
    uint64_t made = 0;
    uint32_t checkpointed = 0;
    size_t channel = 0, level_index = 0;
    uint32_t first = 0, at = 0, loaded = UINT32_MAX, children = 0;
    uint32_t cached_spans = 0;
    Cell cell;
    bool base_values = false, tile_started = false;

    uint32_t restored = 0, restore_bytes = 0;
    uint8_t restore_hash[32] = {};
    bool restore_tail = false;

    Digest verification;
    uint32_t verified = 0;
    Publication publication;
    // Input cache and the incomplete output tile survive handle closure too.
    uint8_t input[REDUCED_TILE_BYTES];
    union {
        uint8_t output[MAX_METADATA_BYTES];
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
        for (const char *path : {spool_path, part_path}) if (*path)
            session.mutate(path, [&](fs::FS &fs) { return !fs.exists(path) || fs.remove(path); });
        char scratch[PATH_BYTES];
        if (*prefix && named_path(prefix, "resume.part", scratch))
            session.mutate(scratch, [&](fs::FS &fs) { return !fs.exists(scratch) || fs.remove(scratch); });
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
        if (!active()) return false;
        {
            auto &elapsed = level_index ? timing.reduce_write : timing.base_write;
            Log::ScopedMicros measured(elapsed, timing.enabled && phase == Phase::Tiles);
            bool opened;
            {
                auto &elapsed = level_index ? timing.reduce_open : timing.base_open;
                Log::ScopedMicros measured(elapsed, timing.enabled && phase == Phase::Tiles);
                opened = output_file(part_path, made, SdStorage::Writer::Mode::Readback);
            }
            if (!opened || !writer.write(bytes, length)) {
                writer.close(); writer_open = false;
                return fail("artifact_write");
            }
        }
        if (!content.add(bytes, length)) return fail("artifact_digest");
        made += length;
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
        while (active()) {
            auto &work = day_commit;
            const auto stage = work.stage;
            const auto phase = work.phase;
            const auto walk_phase = work.walk_phase;
            const uint32_t offset = work.offset, written = work.written, count = work.count;
            const uint32_t body_offset = work.body_offset, probe = work.probe;
            const auto pending_input = work.pending_input;
            const bool header = work.validated_header;
            if (work.step_commit(session, path, bytes, input,
                [](void *context) { return !static_cast<Work *>(context)->active(); }, this)) return true;
            if (!active()) return false;
            if (stage == work.stage && phase == work.phase && walk_phase == work.walk_phase &&
                offset == work.offset && written == work.written && count == work.count &&
                body_offset == work.body_offset && probe == work.probe && header == work.validated_header &&
                pending_input == work.pending_input)
                return fail(error);
        }
        return false;
    }
    bool checkpoint() {
        // A live pause retains RAM cursors. Durable recovery can replay at
        // most this byte budget plus the next complete level after a reboot.
        // The final level goes straight to verified atomic publication.
        if (made == metadata.bytes || made - checkpointed < CHECKPOINT_MIN_BYTES) return true;
        Log::ScopedMicros measured(timing.checkpoint, timing.enabled);
        if (timing.enabled) ++timing.checkpoints;
        if (!commit_active) {
            if (!output_file(part_path, made, SdStorage::Writer::Mode::Readback)) return fail("checkpoint_open");
            const bool flushed = writer.finish(made);
            writer_open = false;
            if (!flushed) return fail("checkpoint_flush");
        }
        uint8_t bytes[48] = {};
        memcpy(bytes, "ABCHK001", 8);
        SdStorage::put_le32(bytes + 8, made);
        if (!content.snapshot(bytes + 16)) return fail("checkpoint_digest");
        char path[PATH_BYTES];
        if (!named_path(prefix, "checkpoint", path)) return fail("checkpoint_path");
        if (day_prefix(prefix)) {
            if (!commit_active) {
                DayRecord row;
                if (!row_identity(path, true, row) || !fingerprint(bytes, sizeof(bytes), row.digest)) return fail("checkpoint_path");
                row.bytes = sizeof(bytes); memcpy(row.key, metadata.source, 32);
                start_commit(DayCommit::Checkpoint, row);
            }
            if (!commit_step(path, bytes, "checkpoint_write")) return false;
            end_commit();
        } else {
            Document document;
            if (!document_publish(session, path, metadata.source, bytes, sizeof(bytes), document)) return fail("checkpoint_write");
        }
        checkpointed = made;
        return true;
    }
    void fresh() {
        close();
        content.reset();
        made = 0;
        checkpointed = 0;
        phase = Phase::Header;
    }
    bool restore() {
        Log::ScopedMicros measured(timing.restore, timing.enabled);
        char path[PATH_BYTES];
        Document document;
        aircannect::LargeTextBuffer saved(128, 128);
        if (!named_path(prefix, "checkpoint", path) ||
            document_lookup(session, path, metadata.source, document) != Lookup::Ready ||
            !document_read(session, path, document, saved, metadata.source) || saved.length() != 48 ||
            memcmp(saved.c_str(), "ABCHK001", 8)) {
            if (!session.valid()) return fail("interrupted");
            fresh();
            return true;
        }
        const auto *bytes = reinterpret_cast<const uint8_t *>(saved.c_str());
        const uint32_t complete = SdStorage::get_le32(bytes + 8);
        bool boundary = complete == metadata.header_bytes;
        for (size_t c = 0; c < metadata.track_count; ++c)
            for (size_t l = 0; l < metadata.tracks[c].level_count; ++l) {
                const auto &level = metadata.tracks[c].levels[l];
                boundary |= complete == level.offset + level.bytes;
            }
        if (!boundary || complete > metadata.bytes || !reader.open(session, part_path) || reader.size() < complete) {
            if (!session.valid()) return fail("interrupted");
            fresh();
            return true;
        }
        restore_tail = reader.size() != complete;
        restore_bytes = complete;
        memcpy(restore_hash, bytes + 16, 32);
        phase = Phase::RestoreBytes;
        return true;
    }
    bool restore_step() {
        Log::ScopedMicros measured(timing.restore, timing.enabled);
        char scratch[PATH_BYTES];
        if (!reader && !reader.open(session, part_path)) return fail("checkpoint_open");
        if (restore_tail && (!named_path(prefix, "resume.part", scratch) ||
            !output_file(scratch, restored))) return fail("checkpoint_open");
        while (restored < restore_bytes) {
            if (!active()) return false;
            const size_t take = std::min(sizeof(input), size_t(restore_bytes - restored));
            if (!reader.read_at(restored, input, take)) {
                if (!session.valid()) return fail("interrupted");
                fresh();
                return true;
            }
            if (restore_tail && !writer.write(input, take)) {
                writer.close(); writer_open = false;
                return fail("checkpoint_write");
            }
            if (!content.add(input, take)) return fail("checkpoint_digest");
            restored += take;
        }
        uint8_t hash[32];
        if (!content.snapshot(hash) || memcmp(hash, restore_hash, 32)) {
            fresh();
            return true;
        }
        reader.close();
        phase = Phase::RestoreCommit;
        return true;
    }
    bool restore_commit() {
        Log::ScopedMicros measured(timing.restore, timing.enabled);
        if (restore_tail) {
            char scratch[PATH_BYTES];
            if (!named_path(prefix, "resume.part", scratch) || !output_file(scratch, restored)) return fail("checkpoint_open");
            const bool flushed = writer.finish(restored);
            writer_open = false;
            if (!flushed) return fail("checkpoint_flush");
            bool moved = false;
            session.mutate(scratch, part_path, [&](fs::FS &fs) {
                moved = (!fs.exists(part_path) || fs.remove(part_path)) && fs.rename(scratch, part_path);
                return moved;
            });
            if (!moved) return fail("checkpoint_restore");
        }
        made = restored;
        checkpointed = restored;
        phase = Phase::Tiles;
        return true;
    }
    bool base() {
        Log::ScopedMicros measured(timing.base, timing.enabled);
        const auto &track = metadata.tracks[channel];
        const auto &level = track.levels[0];
        if (made != level.offset + uint64_t(first / TILE_SAMPLES) * RAW_TILE_BYTES) return fail("artifact_layout");
        const uint32_t end = first + std::min<uint32_t>(TILE_SAMPLES, track.count - first);
        while (at < end) {
            if (!active()) return false;
            const uint32_t record = at / track.samples_per_record, slot = at % track.samples_per_record;
            const uint32_t take = std::min(end - at, track.samples_per_record - slot);
            const uint64_t begin = uint64_t(record) * stride + offsets[channel];
            const size_t mask_begin = slot / 8, mask_bytes = (slot + take + 7) / 8 - mask_begin;
            const size_t values_bytes = size_t(track.samples_per_record) * 2;
            const size_t record_bytes = values_bytes + (track.samples_per_record + 7) / 8;
            const bool cached = record_bytes <= sizeof(input) && loaded != UINT32_MAX &&
                record >= loaded && record - loaded < cached_spans;
            const uint8_t *values, *mask;
            uint32_t bit_base;
            if (!cached && !reader) {
                Log::ScopedMicros measured(timing.base_io, timing.enabled);
                bool opened;
                {
                    Log::ScopedMicros measured(timing.base_open, timing.enabled);
                    opened = reader.open(session, spool_path);
                }
                if (!opened || reader.size() != spooled) return fail("spool_open");
            }
            if (record_bytes <= sizeof(input)) {
                // Retain whole channel spans across tile boundaries. For
                // narrow records, include neighbours only for spans at least
                // as large as the mean selected span. This reduces calls while
                // bounding overread by the actual selected channel count.
                if (!cached) {
                    Log::ScopedMicros measured(timing.base_io, timing.enabled);
                    const size_t count = stride <= metadata.track_count * record_bytes ?
                        std::min<size_t>(records - record, 1 + (sizeof(input) - record_bytes) / stride) : 1;
                    {
                        Log::ScopedMicros measured(timing.base_read, timing.enabled);
                        if (!reader.read_at(begin, input, record_bytes + (count - 1) * stride)) return fail("spool_read");
                    }
                    loaded = record;
                    cached_spans = count;
                }
                const size_t offset = size_t(record - loaded) * stride;
                values = input + offset + slot * 2;
                mask = input + offset + values_bytes;
                bit_base = slot;
            } else {
                if (!base_values) {
                    Log::ScopedMicros measured(timing.base_io, timing.enabled);
                    {
                        Log::ScopedMicros measured(timing.base_read, timing.enabled);
                        if (!reader.read_at(begin + slot * 2, input, take * 2)) return fail("spool_read");
                    }
                    base_values = true;
                }
                if (!active()) return false;
                {
                    Log::ScopedMicros measured(timing.base_io, timing.enabled);
                    Log::ScopedMicros read(timing.base_read, timing.enabled);
                    if (!reader.read_at(begin + values_bytes + mask_begin,
                                        input + TILE_SAMPLES * 2, mask_bytes)) return fail("spool_read");
                }
                values = input;
                mask = input + TILE_SAMPLES * 2;
                bit_base = slot - mask_begin * 8;
            }
            for (uint32_t n = 0; n < take; ++n) {
                const uint32_t bit = bit_base + n;
                const bool valid = (mask[bit / 8] >> (bit % 8)) & 1;
                put_raw(output, at + n - first, int16_t(SdStorage::get_le16(values + n * 2)), valid);
            }
            at += take;
            base_values = false;
        }
        return append(output, RAW_TILE_BYTES);
    }
    bool reduce() {
        Log::ScopedMicros measured(timing.reduce, timing.enabled);
        const auto &track = metadata.tracks[channel];
        const auto &previous = track.levels[level_index - 1], &level = track.levels[level_index];
        if (made != level.offset + uint64_t(first / TILE_SAMPLES) * REDUCED_TILE_BYTES) return fail("artifact_layout");
        const size_t input_bytes = level_index == 1 ? RAW_TILE_BYTES : REDUCED_TILE_BYTES;
        // Large levels keep a sequential input stream instead of seeking the
        // update-mode Writer back and forth across the growing file.
        const bool readback = previous.bytes <= REDUCE_READBACK_BYTES;
        const uint32_t end = first + std::min<uint32_t>(TILE_SAMPLES, level.count - first);
        while (at < end) {
            // Bound CPU work too, without asking the owner once per cell.
            // Every SD read and output append still rechecks admission.
            if (at % REDUCE_BATCH_CELLS == 0 && !active()) return false;
            const uint64_t begin = uint64_t(at) * 4;
            const uint32_t count = std::min<uint64_t>(4, previous.count - begin);
            while (children < count) {
                const uint32_t p = begin + children, tile = p / TILE_SAMPLES;
                if (loaded == UINT32_MAX || tile < loaded || tile - loaded >= cached_spans) {
                    if (!active()) return false;
                    Log::ScopedMicros measured(timing.reduce_io, timing.enabled);
                    {
                        Log::ScopedMicros measured(timing.reduce_open, timing.enabled);
                        if (!output_file(part_path, made, SdStorage::Writer::Mode::Readback)) return fail("artifact_open");
                    }
                    if (!readback && !reader) {
                        {
                            Log::ScopedMicros measured(timing.reduce_flush, timing.enabled);
                            if (!writer.flush(made)) return fail("artifact_flush");
                        }
                        {
                            Log::ScopedMicros measured(timing.reduce_open, timing.enabled);
                            if (!reader.open(session, part_path)) return fail("artifact_open");
                        }
                    }
                    const uint32_t count = std::min<size_t>(sizeof(input) / input_bytes,
                        tile_count(previous.count) - tile);
                    {
                        Log::ScopedMicros measured(timing.reduce_read, timing.enabled);
                        const uint64_t offset = previous.offset + uint64_t(tile) * input_bytes;
                        const bool read = readback ? writer.read_at(offset, input, count * input_bytes) :
                            reader.read_at(offset, input, count * input_bytes);
                        if (!read) return fail("artifact_read");
                    }
                    loaded = tile;
                    cached_spans = count;
                }
                const auto *bytes = input + size_t(tile - loaded) * input_bytes;
                const Cell next = level_index == 1 ? raw_cell(bytes, p % TILE_SAMPLES) : get_cell(bytes, p % TILE_SAMPLES);
                if (next.valid > expected(track, previous, p) || !merge(cell, next)) return fail("artifact_cell");
                ++children;
            }
            put_cell(output, at - first, cell);
            ++at;
            children = 0;
            cell = {};
        }
        return append(output, REDUCED_TILE_BYTES);
    }
    bool tiles() {
        while (channel < metadata.track_count) {
            const auto &track = metadata.tracks[channel];
            if (level_index == track.level_count) {
                ++channel; level_index = 0;
                continue;
            }
            const auto &level = track.levels[level_index];
            if (made >= uint64_t(level.offset) + level.bytes) {
                ++level_index;
                continue;
            }
            if (!tile_started) {
                memset(output, 0, level_index ? REDUCED_TILE_BYTES : RAW_TILE_BYTES);
                at = first;
                tile_started = true;
            }
            if (!(level_index ? reduce() : base())) return false;
            first = at;
            tile_started = false;
            if (first == level.count) {
                reader.close();
                first = at = 0;
                loaded = UINT32_MAX;
                phase = Phase::Checkpoint;
                return true;
            }
        }
        reader.close();
        phase = Phase::Seal;
        return true;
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
        if (day_prefix(prefix)) {
            DayRecord row;
            if (!row_identity(prefix, false, row)) return fail("artifact_path");
            row.bytes = publication.bytes; row.generation = 1;
            memcpy(row.key, key, 32); memcpy(row.digest, publication.digest, 32); memcpy(row.source, publication.source, 32);
            if (phase == Phase::PublishContent) {
                if (!commit_active) start_commit(DayCommit::Alias, row);
                if (!commit_step(prefix, nullptr, "artifact_alias")) return false;
                publication.alias = day_commit.row.alias; verified = 0;
                const bool exists = day_commit.exists;
                end_commit();
                if (exists) { verification.reset(); phase = Phase::VerifyExisting; }
                else phase = Phase::CopyContent;
                return true;
            }
            if (!alias_path(prefix, publication.alias, false, final)) return fail("artifact_path");
            if (phase == Phase::CopyContent) {
                if (!reader && (!reader.open(session, part_path) || (verified && !reader.seek(verified)))) return fail("artifact_copy_read");
                if (!writer_open) {
                    if (!writer.open(session, final, verified, verified != 0)) return fail("artifact_copy_write");
                    writer_open = true;
                }
                while (verified < publication.bytes) {
                    if (!active()) return false;
                    const size_t count = std::min(sizeof(input), size_t(publication.bytes - verified));
                    if (reader.read(input, count) != count || !writer.write(input, count)) return fail("artifact_copy");
                    verified += count;
                }
                if (!writer.finish(publication.bytes)) return fail("artifact_copy_finish");
                writer_open = false; reader.close(); verification.reset(); verified = 0;
                phase = Phase::VerifyExisting; return true;
            }
            if (phase == Phase::VerifyExisting) {
                if (!verify(final)) return false;
                phase = Phase::RemovePart; return true;
            }
            if (phase == Phase::RemovePart) {
                if (!session.mutate(part_path, [&](fs::FS &fs) { return !fs.exists(part_path) || fs.remove(part_path); })) return fail("artifact_remove_part");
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
                bool moved = false;
                session.mutate(part_path, final, [&](fs::FS &fs) { moved = fs.rename(part_path, final); return moved; });
                if (!moved) return fail("artifact_publish");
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
            if (!session.mutate(part_path, [&](fs::FS &fs) { return !fs.exists(part_path) || fs.remove(part_path); })) return fail("artifact_remove_part");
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
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "artifact %.19s ms setup=%llu spool=%llu base=%llu reduce=%llu\n", name,
            static_cast<unsigned long long>(timing.setup / 1000),
            static_cast<unsigned long long>(timing.spool / 1000),
            static_cast<unsigned long long>(timing.base / 1000),
            static_cast<unsigned long long>(timing.reduce / 1000));
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "artifact %.19s ms checkpoint=%llu restore=%llu verify=%llu publish=%llu\n", name,
            static_cast<unsigned long long>(timing.checkpoint / 1000),
            static_cast<unsigned long long>(timing.restore / 1000),
            static_cast<unsigned long long>(timing.verify / 1000),
            static_cast<unsigned long long>(timing.publish / 1000));
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "artifact %.19s ms base_io=%llu reduce_io=%llu base_write=%llu reduce_write=%llu\n", name,
            static_cast<unsigned long long>(timing.base_io / 1000),
            static_cast<unsigned long long>(timing.reduce_io / 1000),
            static_cast<unsigned long long>(timing.base_write / 1000),
            static_cast<unsigned long long>(timing.reduce_write / 1000));
        Log::logf(CAT_REPORT, LOG_DEBUG,
            "artifact %.19s ms read=%llu open=%llu flush=%llu checkpoints=%lu pauses=%lu\n", name,
            static_cast<unsigned long long>((timing.base_read + timing.reduce_read) / 1000),
            static_cast<unsigned long long>((timing.base_open + timing.reduce_open) / 1000),
            static_cast<unsigned long long>(timing.reduce_flush / 1000),
            static_cast<unsigned long>(timing.checkpoints), static_cast<unsigned long>(timing.pauses));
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
    using Phase = Work::Phase;
    uint64_t phase = 0, bytes = 0;
    switch (w.phase) {
    case Phase::Records: bytes = w.spooled; break;
    case Phase::Restore: case Phase::RestoreBytes: case Phase::RestoreCommit:
        phase = 1; bytes = w.restored; break;
    case Phase::Header: case Phase::Tiles: case Phase::Checkpoint: case Phase::Seal:
        phase = 2; bytes = w.made; break;
    case Phase::VerifyPart: phase = 3; bytes = w.verified; break;
    case Phase::PublishContent: case Phase::CopyContent: phase = 4; break;
    case Phase::VerifyExisting: phase = 4; bytes = w.verified; break;
    case Phase::RemovePart: phase = 5; break;
    case Phase::Reference: phase = 6; break;
    case Phase::PublishReference: phase = 7; break;
    case Phase::Done: phase = 8; break;
    }
    return (phase << 56) | bytes;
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
        w.offsets[c] = w.stride;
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
        w.stride += signal.samples_per_record * 2 + (signal.samples_per_record + 7) / 8;
    }
    if (uint64_t(w.stride) * w.records > UINT32_MAX) return w.fail("spool_size");
    if (!layout(w.metadata) || !encode(w.metadata, w.output, sizeof(w.output)) ||
        !w.source.add(w.output, w.metadata.header_bytes)) return w.fail("artifact_layout");
    if (!named_path(prefix, "samples.part", w.spool_path) || !named_path(prefix, "tiles.part", w.part_path)) return w.fail("artifact_path");
    if (!strchr(prefix, '/')) return w.fail("artifact_path");
    if (!w.session.ensure_parent(w.spool_path, false) ||
        !w.writer.open(w.session, w.spool_path)) return w.fail("spool_open");
    w.writer_open = true;
    return true;
}

bool Producer::record(const ReportEdf::Header &header, const uint8_t *data, size_t bytes) {
    if (!work_ || !work_->active()) return false;
    auto &w = *work_;
    Log::ScopedMicros measured(w.timing.spool, w.timing.enabled);
    if (!w.started || w.phase != Work::Phase::Records || !data || w.written_records >= w.records ||
        bytes != header.record_bytes) return w.fail("artifact_record");
    if (!w.output_file(w.spool_path, w.spooled)) return w.fail("spool_open");
    const bool whole_record = w.stride <= sizeof(w.input);
    for (; w.record_channel < w.metadata.track_count; ++w.record_channel) {
        if (!w.active()) return false;
        ReportEdf::RecordSamples samples;
        if (!ReportEdf::record_samples(header, data, bytes, w.signals[w.record_channel], samples)) return w.fail("artifact_record");
        const size_t count = samples.signal->samples_per_record;
        const size_t mask = (count + 7) / 8;
        if (mask > sizeof(w.input)) return w.fail("artifact_record_size");
        if (count * 2 + mask <= sizeof(w.input)) {
            auto *encoded = w.input + (whole_record ? w.offsets[w.record_channel] : 0);
            memset(encoded + count * 2, 0, mask);
            for (size_t n = 0; n < count; ++n) {
                const auto sample = samples.raw(n);
                SdStorage::put_le16(encoded + n * 2, uint16_t(sample.raw));
                if (sample.valid) encoded[count * 2 + n / 8] |= 1u << (n % 8);
            }
            if (whole_record) continue;
            if (!w.writer.write(w.input, count * 2 + mask)) {
                w.writer.close(); w.writer_open = false;
                return w.fail("spool_write");
            }
            w.spooled += count * 2 + mask;
            continue;
        }
        while (w.record_sample < count) {
            if (!w.active()) return false;
            const size_t take = std::min<size_t>(count - w.record_sample, sizeof(w.input) / 2);
            for (size_t n = 0; n < take; ++n)
                SdStorage::put_le16(w.input + n * 2, uint16_t(samples.raw(w.record_sample + n).raw));
            if (!w.writer.write(w.input, take * 2)) {
                w.writer.close(); w.writer_open = false;
                return w.fail("spool_write");
            }
            w.spooled += take * 2;
            w.record_sample += take;
        }
        if (!w.active()) return false;
        memset(w.input, 0, mask);
        for (size_t n = 0; n < count; ++n) if (samples.raw(n).valid) w.input[n / 8] |= 1u << (n % 8);
        if (!w.writer.write(w.input, mask)) {
            w.writer.close(); w.writer_open = false;
            return w.fail("spool_write");
        }
        w.spooled += mask;
        w.record_sample = 0;
    }
    if (whole_record) {
        if (!w.active()) return false;
        if (!w.writer.write(w.input, w.stride)) {
            w.writer.close(); w.writer_open = false;
            return w.fail("spool_write");
        }
        w.spooled += w.stride;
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
        case Work::Phase::Records: {
            Log::ScopedMicros measured(w.timing.spool, w.timing.enabled);
            if (w.written_records != w.records || !w.output_file(w.spool_path, w.spooled)) return w.fail("spool_finish");
            const bool flushed = w.writer.finish(w.spooled);
            w.writer_open = false;
            if (!flushed || !w.source.snapshot(w.metadata.source)) return w.fail("spool_finish");
            w.phase = Work::Phase::Restore;
            break;
        }
        case Work::Phase::Restore:
            if (!w.restore()) return false;
            break;
        case Work::Phase::RestoreBytes:
            if (!w.restore_step()) return false;
            break;
        case Work::Phase::RestoreCommit:
            if (!w.restore_commit()) return false;
            break;
        case Work::Phase::Header:
            if (!w.made) {
                Log::ScopedMicros measured(w.timing.setup, w.timing.enabled);
                // A rejected checkpoint may leave an arbitrary private tail.
                if (!encode(w.metadata, w.output, sizeof(w.output))) return w.fail("artifact_layout");
                if (!w.append(w.output, w.metadata.header_bytes)) return false;
            }
            if (!w.checkpoint()) return false;
            w.phase = Work::Phase::Tiles;
            break;
        case Work::Phase::Tiles:
            if (!w.tiles()) return false;
            break;
        case Work::Phase::Checkpoint:
            if (!w.checkpoint()) return false;
            ++w.level_index;
            w.phase = Work::Phase::Tiles;
            break;
        case Work::Phase::Seal: {
            Log::ScopedMicros measured(w.timing.setup, w.timing.enabled);
            if (w.made != w.metadata.bytes ||
                !w.output_file(w.part_path, w.made, SdStorage::Writer::Mode::Readback)) return w.fail("artifact_finish");
            const bool flushed = w.writer.finish(w.made);
            w.writer_open = false;
            if (!flushed || !w.content.snapshot(w.publication.digest)) return w.fail("artifact_finish");
            w.publication.bytes = w.metadata.bytes;
            memcpy(w.publication.source, w.metadata.source, 32);
            w.phase = Work::Phase::VerifyPart;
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

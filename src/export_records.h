#pragma once

#include "storage_month.h"
#include "edf_session_name.h"
#include "export_destination.h"
#include "oxi_export_path.h"
#include "debug_log.h"
#include <algorithm>
#include <bitset>
#include <memory>
#include <string_view>

// ExportSync groups records by month. Each destination encodes its own
// receipts and journals.
namespace ExportRecords {
using State = StorageMonths::State;
using Table = StorageMonths::Table<80, 64, StorageBanks::SessionIo, SdStorage::FileScope::ReceiptBanks>;

struct ChangedMonths {
    // SleepHQ counts distinct therapy months over the full recorder calendar.
    static constexpr unsigned Count = (2106 - 1970 + 1) * 12;
    static unsigned index(const char *date) {
        unsigned year = 0;
        for (unsigned i = 0; i < 4; ++i) year = year * 10 + date[i] - '0';
        const unsigned month = (date[4] - '0') * 10 + date[5] - '0';
        if (year < 1970 || year > 2106 || !month || month > 12) return Count;
        return (year - 1970) * 12 + month - 1;
    }

    bool recount = false; // Also includes root files and oximetry outside the session months.
    bool supplement = false;

    void mark_supplement() { supplement = recount = true; }
    void mark_all() { first = Count; recount = true; }

    void mark(unsigned month) {
        if (first == Count || month >= Count) return mark_all();
        recount = true;
        if (months.none()) first = month;
        if (month < first) {
            // An older receipt can arrive last. Never shift a pending change out.
            const auto shift = first - month;
            const auto moved = months << shift;
            if ((moved >> shift) != months) return mark_all();
            months = moved;
            first = month;
        }
        const auto offset = month - first;
        if (offset >= months.size()) return mark_all();
        months[offset] = true;
    }

    bool has_months() const { return first == Count || months.any(); }

    bool contains(const char *date) const {
        if (first == Count) return true;
        const auto month = index(date);
        const auto offset = month - first;
        return month < Count && offset < months.size() && months[offset];
    }

    void clear_months() {
        first = 0;
        months.reset();
    }

private:
    // Five years fit in one 64-bit window. Count means recheck this entire account.
    uint16_t first = 0;
    std::bitset<64> months;
};
inline ChangedMonths changed_months[ExportSync::receipt_columns.count];
inline ChangedMonths &changes_for(ExportSync::Engine id) { return changed_months[ExportSync::receipt_columns[id]]; }

struct Address {
    char account[80]{}, month[160]{}, key[64]{};
    const ExportSync::DestinationKey *destination = nullptr;
    ChangedMonths *changes = nullptr;
    unsigned index = 0;
    bool supplement = false;
};
inline bool address(const char *legacy, Address &out) {
    constexpr const char *root = "/airbridge/";
    if (strncmp(legacy, root, strlen(root))) return false;
    out.changes = nullptr;
    const char *name = legacy + strlen(root);
    out.destination = ExportSync::account_key(name);
    if (!out.destination) return false;
    if (strspn(name + 4, "0123456789abcdefABCDEF") != 8 || name[12] != '/') return false;
    const char *key = name + 13;
    if (!*key) return false;
    snprintf(out.account, sizeof(out.account), "/airbridge/exports/%.3s/%.2s/%.8s", name, name + 4, name + 4);
    out.supplement = !strncmp(key, "ox/", 3);
    if (out.supplement) {
        const char *source = key + 3, *slash = strchr(source, '/');
        if (!slash || slash - source > 32 || slash == source ||
            strspn(source, "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_-") != size_t(slash - source)) return false;
        const char *day = slash + 1;
        if (strspn(day, "0123456789") != 8 || (day[8] != '/' && strcmp(day + 8, ".done"))) return false;
        const char *file = day[8] == '/' ? day + 9 : day;
        if (!*file || strchr(file, '/') || strlen(file) >= sizeof(out.key)) return false;
        // A monthly table contains every day. Live CSV basenames can repeat
        // between days, so the day remains part of a file receipt's key.
        if (day[8] == '/') {
            if (snprintf(out.key, sizeof(out.key), "%.8s/%s", day, file) >= int(sizeof(out.key))) return false;
        } else strcpy(out.key, file);
        char root[128];
        if (snprintf(root, sizeof(root), "%s/ox/%.*s", out.account, int(slash - source), source) >= int(sizeof(root))) return false;
        return Table::path(root, day, out.month);
    }
    if (strchr(key, '/') || strlen(key) >= sizeof(out.key)) return false;
    strcpy(out.key, key);
    const char *date = !strncmp(key, "day_", 4) ? key + 4 : key;
    if (strspn(date, "0123456789") >= 8) {
        out.changes = &changes_for(out.destination->id);
        out.index = ChangedMonths::index(date);
        return Table::path(out.account, date, out.month);
    }
    return snprintf(out.month, sizeof(out.month), "%s/root", out.account) < int(sizeof(out.month));
}
// Public producers: ExportSync's session/root markers and SleepHqSync's
// session markers, inflight journal and per-day journal. Keep retirement and
// import on the same grammar; arbitrary .done names are not owner records.
inline std::string_view session_key(const char *name, size_t length) {
    if (length == 20 && EdfSessionName::prefix({name, 15}) && !strncmp(name + 15, ".done", 5))
        return {name, 15};
    if (length == 16 && !strncmp(name, "day_", 4) && EdfSessionName::day({name + 4, 8}) &&
        !strncmp(name + 12, ".bin", 4)) return {name + 4, 8};
    return {};
}

inline bool legacy_name(const char *name, ExportSync::LegacyReceipts format) {
    using ExportSync::LegacyReceipts;
    if (format == LegacyReceipts::None) return false;
    const size_t length = strlen(name);
    const bool partial = length > 5 && !strcmp(name + length - 5, ".part");
    const bool backup = length > 4 && !strcmp(name + length - 4, ".bak");
    if (format == LegacyReceipts::FileMarkers && backup) return false;
    const size_t base = length - (partial ? 5 : backup ? 4 : 0);
    const auto key = session_key(name, base);
    if (!key.empty()) return base == 20 || format == LegacyReceipts::ImportJournals;
    if (format == LegacyReceipts::FileMarkers) {
        for (const char *root : {"Identification.tgt.done", "Identification.crc.done", "STR.edf.done"})
            if (base == strlen(root) && !strncmp(name, root, base)) return true;
        return false;
    }
    return base == 12 && !strncmp(name, "inflight.bin", base);
}
inline bool checkpoint_path(const char *legacy, char (&out)[160]) {
    Address where;
    return address(legacy, where) && snprintf(out, sizeof(out), "%s/ox.progress", where.account) < int(sizeof(out));
}
// Only ExportSync mutates receipts. External mutations use FileScope::Export.
inline uint32_t writes = 0, inflight_writes = 0;
struct ImportProof {
    char account[80]{};
    typename Table::Engine::Bank bank;
    uint32_t mount = 0, revision = 0;
    unsigned slot = 0;
};
inline ImportProof imports[2];
inline unsigned import_slot = 0;

// A journal and its optional diagnostic text must change in the same bank.
// Stream the text in row-sized pieces without growing the receipt cache.
inline bool replace_journal(const SdStorage::Session &session, const Address &where,
                            const uint8_t *bytes, size_t size, Table::Work &work, const char *note) {
    if (!Table::stage(where.key, bytes, size, true, work)) return false;
    struct Note { const char *key, *text; size_t key_len, length; };
    Note detail{where.key, note, strlen(where.key), strlen(note)};
    constexpr size_t chunk = sizeof(Table::Row::data);
    auto keep = [](const Table::Row &row, void *ctx) {
        const auto &d = *static_cast<Note *>(ctx);
        return strncmp(row.key, d.key, d.key_len) || row.key[d.key_len] != '#';
    };
    auto append = [](uint32_t index, Table::Row &row, void *ctx) {
        const auto &d = *static_cast<Note *>(ctx);
        const size_t offset = index * chunk;
        const int n = snprintf(row.key, sizeof(row.key), "%s#%lu", d.key, (unsigned long)index);
        if (n <= 0 || size_t(n) >= sizeof(row.key)) return false;
        row.present = true;
        row.size = std::min(sizeof(row.data), d.length - offset);
        memcpy(row.data, d.text + offset, row.size);
        return true;
    };
    return Table::rewrite_on(session, where.month, work, keep, &detail, &work.added,
                             append, (detail.length + chunk - 1) / chunk);
}

// A failed readback can leave a new bank on disk.
inline void mark_write(const Address &where) {
    ++writes;
    if (where.changes) where.changes->mark(where.index);
    else if (where.supplement) changes_for(where.destination->id).mark_supplement();
    else {
        changes_for(where.destination->id).recount = true;
        if (!strcmp(where.key, "inflight.bin")) ++inflight_writes;
    }
}

inline bool raw_write(const SdStorage::Session &session, const Address &where,
                      const char *key, const uint8_t *bytes, size_t size, bool present, Table::Work &work,
                      const char *note = nullptr) {
    bool unchanged = false;
    const bool ok = note ? replace_journal(session, where, bytes, size, work, note) :
        Table::put_on(session, where.month, key, bytes, size, present, work, nullptr, nullptr, &unchanged);
    if (!unchanged) mark_write(where);
    return ok;
}
inline State raw_read(const SdStorage::Session &session, const Address &where,
                      const char *key, Table::Work &work, Table::Row &row) {
    return Table::get_on(session, where.month, key, work, row);
}

// Import precedes every mutable use. Partial/bak sources are kept separately
// from current records, so later confirmations cannot erase cleanup evidence.
inline bool prepare(const SdStorage::Session &session, const char *legacy, Table::Work &work) {
    Address where;
    if (!address(legacy, where)) return false;
    const auto legacy_format = where.destination->legacy;
    if (legacy_format == ExportSync::LegacyReceipts::None) return true;
    char manifest[160]; snprintf(manifest, sizeof(manifest), "%s/import", where.account);
    const auto mount=SdStorage::mount_revision();
    const auto revision=SdStorage::files_revision(SdStorage::FileScope::Export);
    for (const auto &proof:imports) if (!strcmp(proof.account,where.account) &&
        proof.mount==mount && proof.revision==revision) {
        if (!Table::Traits::path(manifest,proof.slot,work.reader.path)) return false;
        auto &reader=work.reader.reader;
        if (!reader.open(session,work.reader.path)) {
            if (!reader.missing()) return false;
            break;
        }
        if (reader.size()>=64 && reader.read(work.bytes,64)!=64) { reader.close(); return false; }
        const bool same=reader.size()==64+uint64_t(proof.bank.count)*Table::Traits::ROW_BYTES+32 &&
            work.engine.bound(work.bytes,proof.bank);
        reader.close();
        if (same) return true;
        break;
    }
    const auto remember=[&] {
        const int slot=StorageBanks::chosen_bank(work.engine.banks);
        if (slot<0) return false;
        auto &proof=imports[import_slot++%2];
        strcpy(proof.account,where.account); proof.slot=slot; proof.bank=work.engine.banks[slot];
        proof.mount=SdStorage::mount_revision();
        proof.revision=SdStorage::files_revision(SdStorage::FileScope::Export);
        return true;
    };
    Table::Row marker;
    auto state = Table::get_on(session, manifest, "complete", work, marker);
    if (state == State::Ready) return marker.present && marker.size == 1 && marker.data[0] == 1 && remember();
    if (state != State::Missing) return false;
    char directory[48];
    const char *slash = strchr(legacy + strlen("/airbridge/"), '/');
    if (!slash || size_t(slash - legacy) >= sizeof(directory)) return false;
    memcpy(directory, legacy, slash - legacy); directory[slash - legacy] = 0;
    bool retained = false;
    SdStorage::Reader listing;
    if (!listing.open(session, directory, true)) {
        if (!listing.directory_missing()) return false;
    } else {
        SdStorage::Reader::Entry entry;
        for (;;) {
            bool end;
            if (!listing.next(entry, end)) return false;
            if (end) break;
            if (entry.directory || !strcmp(entry.name, "ox.progress") ||
                !strcmp(entry.name, "ox.progress.part")) continue; // Development-only derived checkpoints.
            const size_t length = strlen(entry.name);
            const bool partial = length > 5 && !strcmp(entry.name + length - 5, ".part");
            const bool backup = length > 4 && !strcmp(entry.name + length - 4, ".bak");
            if (!legacy_name(entry.name, legacy_format)) {
                retained = true; continue;
            }
            char source[128];
            if (snprintf(source, sizeof(source), "%s/%s", directory, entry.name) >= int(sizeof(source))) { retained = true; continue; }
            if (!address(source, where) || entry.size > sizeof(marker.data) || length + 1 >= sizeof(marker.key)) { retained = true; continue; }
            uint8_t bytes[80];
            SdStorage::Reader input;
            if (!input.open(session, source) || input.size() != entry.size ||
                input.read(bytes, entry.size) != entry.size) return false;
            input.close();
            char proof[64]; proof[0] = '!'; memcpy(proof + 1, entry.name, length + 1);
            if (partial) {
                if (!raw_write(session, where, proof, bytes, entry.size, true, work)) return false;
                continue;
            }
            if (backup) {
                source[strlen(source) - 4] = 0;
                bool present;
                if (!session.run([&](fs::FS &fs) { return SdStorage::path_present(fs, source, present); })) return false;
                if (present) {
                    if (!raw_write(session, where, proof, bytes, entry.size, true, work)) return false;
                    continue;
                }
                if (!address(source, where)) return false;
            }
            Table::Row existing;
            state = raw_read(session, where, where.key, work, existing);
            if (state == State::Ready) {
                if (!existing.present || existing.size != entry.size || memcmp(existing.data, bytes, entry.size)) {
                    if (!raw_write(session, where, proof, nullptr, 0, false, work)) return false;
                    retained = true; continue;
                }
            } else if (state != State::Missing || !raw_write(session, where, where.key, bytes, entry.size, true, work)) return false;
            if (!raw_write(session, where, proof, bytes, entry.size, true, work)) return false;
        }
        listing.close();
    }
    if (retained) Log::logf(CAT_EXPORT, LOG_INFO, "Receipt import retained unrecognized or conflicting files: %s\n", directory);
    const uint8_t complete = 1;
    return Table::put_on(session, manifest, "complete", &complete, 1, true, work) && remember();
}
inline State read(const SdStorage::Session &session, const char *legacy,
                  uint8_t *bytes, size_t capacity, size_t &size) {
    StorageMonths::Owned<Table> owned;
    Address where;
    if (!owned.value || !address(legacy, where) || !prepare(session, legacy, *owned.value)) return State::Failed;
    Table::Row row;
    const auto result = raw_read(session, where, where.key, *owned.value, row);
    if (result != State::Ready) return result;
    if (!row.present) return State::Missing;
    size = row.size;
    if (row.size > capacity) return State::Invalid;
    memcpy(bytes, row.data, row.size);
    return State::Ready;
}
inline bool write(const SdStorage::Session &session, const char *legacy,
                  const uint8_t *bytes, size_t size, bool present = true, const char *note = nullptr) {
    StorageMonths::Owned<Table> owned;
    Address where;
    return owned.value && address(legacy, where) && prepare(session, legacy, *owned.value) &&
        raw_write(session, where, where.key, bytes, size, present, *owned.value, note);
}

// A completed day replaces its journal and session rows in one generation.
// Sessions after midnight may have a separate bank without that journal.
inline bool confirm_month(const SdStorage::Session &session, const char *legacy,
                          const uint8_t *journal, size_t size, Table::Visitor keep, void *context,
                          Table::Engine::Append append, uint32_t count) {
    StorageMonths::Owned<Table> owned;
    Address where;
    if (!owned.value || !address(legacy, where) || !where.changes ||
        !prepare(session, legacy, *owned.value)) return false;
    auto &work = *owned.value;
    if (journal) {
        if (!Table::stage(where.key, journal, size, true, work)) return false;
    } else {
        // The day owner already persisted its journal. Only an adjacent
        // month may need the recoverable empty generation before first use.
        if (!Table::Traits::path(where.month, 0, work.reader.path) ||
            !session.ensure_parent(work.reader.path, false) ||
            !Table::initialize_on(session, where.month, work)) return false;
    }
    mark_write(where);
    return Table::rewrite_on(session, where.month, work, keep, context,
                             journal ? &work.added : nullptr, append, count);
}

inline bool erase(const SdStorage::Session &session, const char *legacy) {
    return write(session, legacy, nullptr, 0, false);
}

// Collect rows while checking the two banks. A torn newer bank may have
// supplied rows before its footer failed. Only then replay the surviving bank.
template<class Reset, class Add>
bool collect_month(const SdStorage::Session &sd, const char *month, Table::Work &work,
                   Reset reset, Add add, const Table::Engine::Bank *verified = nullptr) {
    auto &engine = work.engine;
    engine.reset(); // prepare() may have used this work for the import proof.
    struct Collect {
        Table::Engine &engine;
        Reset &reset;
        Add &add;
        uint32_t generation = 0;
    } collect{engine,reset,add};
    const auto visit = [](const Table::Row &row, void *ctx) {
        auto &c = *static_cast<Collect *>(ctx);
        const auto generation = c.engine.banks[c.engine.walk_phase & 1].generation;
        if (generation < c.generation) return true;
        if (generation != c.generation) {
            c.generation = generation;
            c.reset();
        }
        return !row.present || c.add(row);
    };
    // A missed ready.chk can already have verified both banks in this turn.
    if (verified)
        return Table::scan_on(sd, month, work, visit, &collect, nullptr, nullptr, verified) == State::Ready;
    while (engine.walk_phase < 2) {
        const auto state = engine.walk(sd,month,visit,&collect,work.bytes,nullptr,
                                       work.reader,sizeof(work.bytes),true);
        if (state == State::Failed || state == State::Invalid) return false;
    }
    const int chosen = StorageBanks::chosen_bank(engine.banks);
    if (chosen < 0) return StorageBanks::bank_failure(engine.banks) == State::Missing;
    if (engine.banks[chosen].generation == collect.generation) return true;
    reset();
    collect.generation = 0;
    return Table::scan_on(sd,month,work,visit,&collect) == State::Ready;
}

// Bank validation, fallback after a torn write and packing are identical for
// session and oximetry receipts. No SD lease survives a handoff.
template<size_t KeyBytes, unsigned MaxPayload, size_t SlotBytes, size_t PathBytes,
         bool SessionKeys = false>
struct PackedMonth {
    static_assert(SlotBytes <= UINT16_MAX);
    // Sort only offsets. A short BIN name must not pay for a full live CSV
    // path, or a normal month of four recordings a day exceeds the slot.
    using Record = uint16_t;

    std::unique_ptr<Record, decltype(&aircannect::Memory::free)> rows{nullptr, aircannect::Memory::free};
    char path[PathBytes]{};
    uint16_t capacity = 0, count = 0, payload = 0;
    bool overflow = false;

    void reset() { count = payload = 0; overflow = false; }

    uint8_t *tail(uint16_t offset) {
        return reinterpret_cast<uint8_t *>(rows.get()) + capacity - offset;
    }
    std::string_view name(Record offset) {
        const auto *key = reinterpret_cast<const char *>(tail(offset));
        if constexpr (SessionKeys) return {key, (*key & 0x80) ? 1u : 4u};
        return key;
    }

    // Add one so packed digits never terminate an oximetry key.
    static char pair(const char *p) {
        return char(1 + 10 * (p[0] - '0') + (p[1] - '0'));
    }

    // The slot identifies the source and YYYY/MM. Both insertion and lookup
    // keep the original spelling for journals and unknown oximetry files.
    using KeyBuffer = char[SessionKeys ? 4 : 16];
    static std::string_view packed_key(const char *key, KeyBuffer &pairs, const char *month) {
        const std::string_view raw(key);
        const auto digits = SessionKeys ? session_key(key, raw.size()) : raw.substr(0, 8);
        const auto n = strlen(month);
        if (digits.size() < 8 || n < 8 || memcmp(month + n - 7, digits.data(), 4) ||
            memcmp(month + n - 2, digits.data() + 4, 2)) return {};

        const char *time = digits.data() + 8;
        if constexpr (SessionKeys) {
            pairs[0] = pair(digits.data() + 6);
            if (digits.size() == 8) {
                pairs[0] |= 0x80; // Day journal.
                return {pairs, 1};
            }
            ++time; // Session separator.
        } else {
            if (strspn(key, "0123456789") != 8) return {};
            if (raw.size() <= 14 || key[8] != '/' || raw.substr(raw.size() - 5) != ".done") return raw;
            const auto prefix = std::string_view(month, n - 8);
            const auto source = prefix.substr(prefix.rfind('/') + 1);
            const auto file = raw.substr(9, raw.size() - 14); // YYYYMMDD/<file>.done
            const auto kind = OxiExport::recording(source, digits, file);
            if (kind == OxiExport::Kind::Other) return raw;

            pairs[0] = pair(digits.data() + 6);
            if (kind == OxiExport::Kind::Csv) pairs[0] |= 0x80;
            if (file.size() == 40) {
                // Live CSV keeps all 13 timestamp digits and the full hex
                // suffix. The high bit distinguishes it from verbatim paths.
                pairs[1] = file[14];
                for (unsigned i = 0; i < 6; ++i) pairs[i + 2] = pair(file.data() + 15 + 2*i);
                memcpy(pairs + 8, file.data() + 28, 8);
                return {pairs, 16};
            }
            time = file.data() + 8;
        }
        for (unsigned i = 0; i < 3; ++i) pairs[i + 1] = pair(time + 2*i);
        return {pairs, 4};
    }

    void reserve(unsigned bank_size, size_t limit) {
        const auto bytes = std::min(std::min(SlotBytes, limit), bank_size * (sizeof(Record) + KeyBytes + 1 + MaxPayload));
        if (capacity >= bytes) return;
        rows.reset(); // The previous bank's rows are no longer needed.
        auto *buffer = aircannect::Memory::alloc_large(bytes, false);
        rows.reset(static_cast<Record *>(buffer));
        capacity = rows ? bytes : 0;
    }

    void add(const Table::Row &row, unsigned bank_size, size_t limit, const char *month) {
        if (overflow || row.key[0] == '!' || strchr(row.key, '#')) return; // Proofs and diagnostics.
        KeyBuffer pairs;
        const auto key = packed_key(row.key, pairs, month);
        const auto length = key.size() + !SessionKeys;
        if (key.empty() || length > KeyBytes || row.size > MaxPayload) {
            overflow = true;
            return;
        }
        if (!count) reserve(bank_size, limit);
        const size_t bytes = length + 1 + row.size;
        if ((count + 1) * sizeof(Record) + payload + bytes > capacity) {
            overflow = true;
            return;
        }

        payload += bytes;
        rows.get()[count++] = payload;
        auto *p = tail(payload);
        memcpy(p, key.data(), key.size());
        if constexpr (!SessionKeys) p[key.size()] = 0;
        p[length] = row.size;
        memcpy(p + length + 1, row.data, row.size);
    }

    // Close the gap between sorted keys and payloads once per month.
    // Both allocations must fit in the account's existing budget during the copy.
    void retain(size_t &available, size_t copy_budget) {
        const size_t keys = count * sizeof(Record);
        const size_t used = keys + payload;
        if (!overflow && used && used <= available && used < capacity && used + capacity <= copy_budget) {
            auto *packed = static_cast<uint8_t *>(aircannect::Memory::alloc_large(used, false));
            if (packed) {
                memcpy(packed, rows.get(), keys);
                memcpy(packed + keys, tail(payload), payload);
                rows.reset(reinterpret_cast<Record *>(packed));
                capacity = used;
            }
        }
        if (capacity <= available) available -= capacity;
        else *this = {};
    }

    bool load(const SdStorage::Session &sd, const char *name, Table::Work &work, bool selected,
              size_t limit = SlotBytes) {
        if (strlen(name) >= sizeof(path)) return false;
        path[0] = 0;
        const Table::Engine::Bank verified[] = {work.engine.banks[0], work.engine.banks[1]};
        const auto restart = [&] { reset(); };
        const auto collect = [&](const Table::Row &row) {
            add(row, work.engine.banks[work.engine.walk_phase & 1].count, limit, name);
            return true;
        };
        reset();
        if (!collect_month(sd, name, work, restart, collect, selected ? verified : nullptr) ||
            !sd.valid()) return false;
        if (overflow || !count) {
            rows.reset();
            capacity = 0;
        } else {
            std::sort(rows.get(), rows.get() + count, [this](Record a, Record b) {
                return this->name(a) < this->name(b);
            });
        }
        strcpy(path, name);
        return true;
    }

    State find(const char *key, uint8_t *out, size_t limit, size_t &size) {
        if (!count) return State::Missing;
        const auto end = rows.get() + count;
        KeyBuffer pairs;
        const auto wanted = packed_key(key, pairs, path);
        const auto *r = std::lower_bound(rows.get(), end, wanted, [this](Record item, std::string_view key) {
            return name(item) < key;
        });
        if (r == end || name(*r) != wanted) return State::Missing;
        const auto *data = tail(*r) + wanted.size() + !SessionKeys;
        if (*data > limit) return State::Invalid;
        size = *data;
        memcpy(out, data+1, size);
        return State::Ready;
    }
};

// Scoped to one account and catalog pass. A SleepHQ marker and its therapy-day
// journal can straddle a month boundary. Keep both months through that run
// of sessions, with no open files. Share the 86 KiB row budget across
// catalog participants. Larger months use the ordinary direct lookup.
class SessionReceipts {
    static constexpr unsigned MaxPayload = 64;
    static constexpr unsigned Accounts = std::max(2u, unsigned(ExportSync::receipt_columns.count));
    static constexpr size_t SlotBytes = 86 * 1024 / (2 * Accounts);
    using Month = PackedMonth<4, MaxPayload, 2 * SlotBytes, 64, true>;
    Month slots[2];
    uint8_t latest = 0, previous = 0;
    uint32_t mount = 0, revision = 0, serial = 0;

    // The legacy SleepHQ journal belongs to the account, outside the two
    // session months. A missing journal is the usual result.
    uint32_t inflight_serial = 0;
    char inflight_path[48]{};
    State inflight = State::Failed;
    uint8_t journal[MaxPayload]{};
    size_t journal_size = 0;

    bool current() const {
        return mount == SdStorage::mount_revision() && serial == writes &&
            revision == SdStorage::files_revision(SdStorage::FileScope::Export);
    }

    void discard_months() {
        for (auto &slot : slots) slot = {};
    }

    Month *touch(unsigned index) {
        previous = latest;
        latest = index;
        return &slots[latest];
    }

    Month *lookup(const char *month) {
        const auto mounted = SdStorage::mount_revision();
        const auto edited = SdStorage::files_revision(SdStorage::FileScope::Export);
        if (mount != mounted || revision != edited || inflight_serial != inflight_writes) {
            clear();
            mount = mounted;
            revision = edited;
            inflight_serial = inflight_writes;
        } else if (serial != writes) {
            discard_months();
        }
        serial = writes;
        for (unsigned i = 0; i < 2; ++i)
            if (!strcmp(slots[i].path, month)) return touch(i);
        return nullptr;
    }

public:
    void clear() {
        discard_months();
        inflight_path[0] = 0;
    }

    // Consecutive marker and day journal lookups can need both months.
    // Once both use the same month, release the older one at handoff.
    void retain_month(bool recent, size_t &available) {
        if (previous == latest) {
            if (!recent) return;
            slots[latest ^ 1] = {};
        }
        // A 31-day SleepHQ month needs both session and day keys.
        // Borrow only unused copy space from the other month.
        const auto slot = recent ? latest : previous;
        slots[slot].retain(available, 2 * SlotBytes - slots[slot ^ 1].capacity);
    }

    Month *load(const SdStorage::Session &sd, const char *path, Table::Work &work, bool selected,
                bool single = false) {
        if (auto *hit = lookup(path)) return hit;
        // A session-only lookup never alternates with a day journal.
        // Give a dense month both halves of this account's allowance.
        if (single || slots[latest].capacity > SlotBytes) discard_months();
        auto &slot = slots[latest ^ 1];
        if (!slot.load(sd, path, work, selected, single ? 2 * SlotBytes : SlotBytes) || !current())
            return nullptr;
        return touch(latest ^ 1);
    }

    State find(const SdStorage::Session &sd, const char *path, uint8_t *out, size_t capacity, size_t &size) {
        Address where;
        if (!sd.valid() || !address(path, where)) return State::Failed;
        auto *slot = lookup(where.month);
        if (!where.changes) {
            if (strcmp(where.key, "inflight.bin") || strlen(path) >= sizeof(inflight_path))
                return State::Failed;
            if (strcmp(path, inflight_path)) {
                inflight_path[0] = 0;
                inflight = read(sd, path, journal, sizeof(journal), journal_size);
                if (inflight == State::Ready || inflight == State::Missing) strcpy(inflight_path, path);
            }
            if (inflight != State::Ready) return inflight;
            if (journal_size > capacity) return State::Invalid;
            size = journal_size;
            memcpy(out, journal, size);
            return State::Ready;
        }
        if (!slot) {
            StorageMonths::Owned<Table> work;
            if (!work.value || !prepare(sd, path, *work.value)) return State::Failed;
            slot = load(sd, where.month, *work.value, false, !where.destination->therapy_dates);
            if (!slot) return State::Failed;
        }
        if (slot->overflow) return read(sd, path, out, capacity, size);
        return slot->find(where.key, out, capacity, size);
    }
};

// Only counts can keep a read-only month across turns. Dense months fall
// through to the same daily batch used to stage acknowledgements.
class Batch {
public:
    static constexpr size_t MonthBytes = 9 * 1024;
    struct Month : PackedMonth<sizeof(Table::Row::key), 40, MonthBytes, 160> {
        uint32_t serial = 0, mount = 0, revision = 0;
    };

private:
    struct Receipt {
        char key[48]{};
        uint8_t data[24]{};
        uint8_t size = 0;
        bool present = false, dirty = false;
    };
    struct Slot {
        char month[160]{}, day[9]{};
        typename Table::Engine::Bank banks[2];
        Receipt records[6];
        ChangedMonths *changes = nullptr;
        uint32_t writes = 0;
        unsigned count = 0;
        bool overflow = false;
    };
    using Ptr = std::unique_ptr<Slot, decltype(&aircannect::Memory::free)>;
    Ptr slots[2]{{nullptr, aircannect::Memory::free}, {nullptr, aircannect::Memory::free}};
    const SdStorage::Session &sd;
    Month *month;
    const size_t limit;
    uint32_t revision, mount;
    bool prepared = false;
    unsigned next = 0;

    bool valid() const {
        return sd.valid() && revision == SdStorage::files_revision(SdStorage::FileScope::Export) &&
               mount == SdStorage::mount_revision();
    }
    static const char *short_key(const char *key) { return key[8]=='/' ? key+9 : key; }
    static bool matches(const Slot &s, const Table::Row &r, const Receipt &v) {
        return !strncmp(r.key,s.day,8) && !strcmp(short_key(r.key),v.key);
    }
    bool load(Slot &slot, const Address &where, const char *legacy) {
        StorageMonths::Owned<Table> work;
        if (!work.value || !valid() || (!prepared && !prepare(sd,legacy,*work.value))) return false;
        if (!prepared) revision=SdStorage::files_revision(SdStorage::FileScope::Export);
        prepared=true;
        slot={}; strcpy(slot.month,where.month); memcpy(slot.day,where.key,8);
        slot.changes=&changes_for(where.destination->id);
        const auto reset = [&] {
            slot.count=0; slot.overflow=false;
            for (auto &r:slot.records) r={};
        };
        const auto add = [&](const Table::Row &row) {
            auto &s=slot;
            if (strncmp(row.key,s.day,8)) return true;
            const char *key=short_key(row.key);
            const auto len=strlen(key);
            if (len<5 || strcmp(key+len-5,".done")) {
                // In-flight imports exceed the receipt slots; read them from the bank on demand.
                if (len>7 && !strcmp(key+len-7,".import")) s.overflow=true;
                return true;
            }
            if (s.count==6 || len>=sizeof(Receipt::key) || row.size>sizeof(Receipt::data)) {
                s.overflow=true; return true;
            }
            auto &r=s.records[s.count++]; strcpy(r.key,key);
            memcpy(r.data,row.data,row.size); r.size=row.size; r.present=true;
            return true;
        };
        if (!collect_month(sd,slot.month,*work.value,reset,add)) return false;
        slot.writes=ExportRecords::writes;
        slot.banks[0]=work.value->engine.banks[0]; slot.banks[1]=work.value->engine.banks[1];
        return valid();
    }
    Slot *get(const char *legacy, Address &where) {
        if (!valid() || !address(legacy,where) || !strstr(where.month,"/ox/") ||
            strspn(where.key,"0123456789")<8) return nullptr;
        for (auto &p:slots) if (p && !strcmp(p->month,where.month) && !strncmp(p->day,where.key,8)) return p.get();
        auto &p=slots[next++%2];
        if (p && !flush(*p)) return nullptr;
        if (!p) {
            auto *mem=aircannect::Memory::alloc_large(sizeof(Slot),false);
            if (!mem) return nullptr;
            p.reset(new(mem) Slot{});
        }
        return load(*p,where,legacy) ? p.get() : nullptr;
    }
    bool flush(Slot &slot) {
        unsigned count=0;
        for (const auto &r:slot.records) count+=r.dirty;
        if (!count) return valid();
        StorageMonths::Owned<Table> work;
        if (!work.value || !valid()) return false;
        auto &w=*work.value;
        bool same=true;
        for (unsigned i=0;slot.writes!=ExportRecords::writes && i<2;++i) {
            if (!Table::Traits::path(slot.month,i,w.reader.path)) return false;
            auto &input=w.reader.reader;
            if (!input.open(sd,w.reader.path)) {
                if (!input.missing()) return false;
                same &= slot.banks[i].state==State::Missing;
            } else {
                if (input.size()>=64 && input.read(w.bytes,64)!=64) { input.close(); return false; }
                same &= slot.banks[i].state==State::Ready &&
                    input.size()==64+uint64_t(slot.banks[i].count)*Table::Traits::ROW_BYTES+32 &&
                    w.engine.bound(w.bytes,slot.banks[i]);
                input.close();
            }
        }
        if (!same) {
            const auto state=Table::scan_on(sd,slot.month,w,nullptr,nullptr);
            if (state!=State::Ready && state!=State::Missing) return false;
            slot.banks[0]=w.engine.banks[0]; slot.banks[1]=w.engine.banks[1];
        }
        if (!Table::Traits::path(slot.month,0,w.reader.path) || !sd.ensure_parent(w.reader.path,false)) return false;
        revision=SdStorage::files_revision(SdStorage::FileScope::Export);
        ++ExportRecords::writes;
        slot.changes->mark_supplement();
        const bool ok=Table::rewrite_on(sd,slot.month,w,[](const Table::Row &row,void *ctx) {
            const auto &s=*static_cast<Slot *>(ctx);
            for (const auto &r:s.records) if (r.dirty && matches(s,row,r)) return false;
            return true;
        },&slot,nullptr,[](uint32_t index,Table::Row &row,void *ctx) {
            const auto &s=*static_cast<Slot *>(ctx);
            for (const auto &r:s.records) if (r.dirty && !index--) {
                row={};
                if (strlen(r.key)==13 && !strcmp(r.key+8,".done")) strcpy(row.key,r.key);
                else snprintf(row.key,sizeof(row.key),"%s/%s",s.day,r.key);
                row.present=r.present; row.size=r.size; memcpy(row.data,r.data,r.size);
                return true;
            }
            return false;
        },count,nullptr,nullptr,slot.banks);
        if (!ok || !valid()) return false;
        slot.banks[0]=w.engine.banks[0]; slot.banks[1]=w.engine.banks[1];
        slot.writes=ExportRecords::writes;
        for (auto &r:slot.records) r.dirty=false;
        return true;
    }
public:
    explicit Batch(const SdStorage::Session &session, Month *count = nullptr, size_t limit = SIZE_MAX)
        : sd(session), month(count), limit(limit),
        revision(SdStorage::files_revision(SdStorage::FileScope::Export)),mount(SdStorage::mount_revision()) {
        if (month && month->capacity > limit) *month = {};
    }
    State read(const char *legacy,uint8_t *bytes,size_t capacity,size_t &size) {
        Address where;
        if (month) {
            if (!valid() || !address(legacy,where)) return State::Failed;
            const bool fresh = month->path[0] && month->mount == mount && month->revision == revision;
            if (!fresh || month->serial != writes || strcmp(month->path,where.month)) {
                StorageMonths::Owned<Table> work;
                if (!work.value || (!fresh && !prepare(sd,legacy,*work.value))) return State::Failed;
                revision = SdStorage::files_revision(SdStorage::FileScope::Export);
                prepared = true;
                if (!month->load(sd,where.month,*work.value,false,limit) || !valid()) return State::Failed;
                // The CPAP slots have already been released. Compact the
                // single recording month before the writer can take over.
                size_t available = limit;
                month->retain(available, MonthBytes + month->capacity);
                month->serial = writes;
                month->mount = mount;
                month->revision = revision;
            }
            if (!month->overflow) return month->find(where.key,bytes,capacity,size);
        }
        auto *s=get(legacy,where);
        if (!s) return State::Failed;
        for (const auto &r:s->records) if (!strcmp(r.key,short_key(where.key))) {
            if (!r.present) return State::Missing;
            if (r.size>capacity) return State::Invalid;
            size=r.size; memcpy(bytes,r.data,size); return State::Ready;
        }
        return s->overflow ? ExportRecords::read(sd,legacy,bytes,capacity,size) : State::Missing;
    }
    bool write(const char *legacy,const uint8_t *bytes,size_t size,bool present=true) {
        if (month) return false;
        Address where; auto *s=get(legacy,where);
        if (!s || size>sizeof(Receipt::data) || strlen(short_key(where.key))>=sizeof(Receipt::key)) return false;
        Receipt *target=nullptr;
        for (auto &r:s->records) if (!strcmp(r.key,short_key(where.key))) { target=&r; break; }
        if (!target) for (auto &r:s->records) if (!*r.key) { target=&r; break; }
        if (!target) {
            if (!flush(*s)) return false;
            target=&s->records[0]; s->overflow=true;
        }
        if (!strcmp(target->key,short_key(where.key)) && target->present==present &&
            target->size==size && (!size || !memcmp(target->data,bytes,size))) return true;
        *target={}; strcpy(target->key,short_key(where.key)); target->size=size;
        target->present=present; target->dirty=true;
        if (size) memcpy(target->data,bytes,size);
        return true;
    }
    bool finish() { for (auto &s:slots) if (s && !flush(*s)) return false; return valid(); }
};
}

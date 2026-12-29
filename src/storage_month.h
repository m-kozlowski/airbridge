#pragma once

#include "storage_banks.h"
namespace StorageBanks { struct FileIo; }
#include <stdio.h>
#include <type_traits>
#include "memory_manager.h"
#include <Arduino.h>
#include <FS.h>

// Fixed-name monthly banks. Logical keys and payload codecs belong to callers;
// tombstones prevent interrupted legacy imports from resurrecting removed work.
namespace StorageMonths {
// RAM certificates contain a 128-bit SHA-256 prefix, as cleanup proofs do.
// Header/size checks still run on every open. Only full body verification
// can insert a certificate; external changes invalidate certificates for their owner's files.
struct VerificationCache {
    static constexpr unsigned CAPACITY = 256;
    uint8_t (*keys)[16] = nullptr;
    uint64_t epoch = 0;
    uint32_t mount = 0;
    unsigned count = 0, next = 0;
    bool allocating = false;
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    void clear() {
        portENTER_CRITICAL(&mux);
        count = next = 0;
        portEXIT_CRITICAL(&mux);
    }
    void bind(uint64_t e, uint32_t m) {
        if (e != epoch || m != mount) {
            count = next = 0;
            epoch = e; mount = m;
        }
    }
    template<class Bank>
    bool key(SdStorage::FileScope scope, const char *prefix, const Bank &bank, uint8_t (&out)[32]) {
        const auto revision = SdStorage::files_revision(scope);
        StorageBanks::Digest digest;
        return digest.add(reinterpret_cast<const uint8_t *>(prefix), strlen(prefix) + 1) &&
            digest.add(reinterpret_cast<const uint8_t *>(&bank.generation), sizeof(bank.generation)) &&
            digest.add(reinterpret_cast<const uint8_t *>(&bank.count), sizeof(bank.count)) &&
            digest.add(bank.digest, sizeof(bank.digest)) &&
            digest.add(reinterpret_cast<const uint8_t *>(&revision), sizeof(revision)) && digest.finish(out);
    }
    template<class Bank>
    bool contains(SdStorage::FileScope scope, const char *prefix, const Bank &bank) {
        uint8_t hash[32];
        if (!key(scope, prefix, bank, hash)) return false;
        const auto e = SdStorage::card_epoch();
        const auto m = SdStorage::mount_revision();
        bool found = false;
        portENTER_CRITICAL(&mux);
        bind(e, m);
        for (unsigned i = 0; i < count; ++i) {
            if (!memcmp(keys[i], hash, 16)) { found = true; break; }
        }
        portEXIT_CRITICAL(&mux);
        return found;
    }
    template<class Bank>
    void remember(SdStorage::FileScope scope, const char *prefix, const Bank &bank) {
        uint8_t hash[32];
        if (!key(scope, prefix, bank, hash)) return;
        portENTER_CRITICAL(&mux);
        const bool allocate = !keys && !allocating;
        if (allocate) allocating = true;
        portEXIT_CRITICAL(&mux);
        auto *fresh = allocate ? static_cast<uint8_t (*)[16]>(
            aircannect::Memory::alloc_large(CAPACITY * 16, false)) : nullptr;
        const auto e = SdStorage::card_epoch();
        const auto m = SdStorage::mount_revision();
        portENTER_CRITICAL(&mux);
        bind(e, m);
        if (allocate) allocating = false;
        if (!keys) { keys = fresh; fresh = nullptr; }
        if (keys) {
            bool found = false;
            for (unsigned i = 0; i < count; ++i) {
                if (!memcmp(keys[i], hash, 16)) { found = true; break; }
            }
            if (!found) {
                memcpy(keys[next], hash, 16);
                next = (next + 1) % CAPACITY;
                count = std::min<unsigned>(count + 1, CAPACITY);
            }
        }
        portEXIT_CRITICAL(&mux);
        aircannect::Memory::free(fresh);
    }
};
inline VerificationCache verification;

enum class State { Missing, Ready, Invalid, Failed };

template<class Table>
struct Owned {
    using Work = typename Table::Work;
    Work *value = nullptr;
    Owned() {
        void *memory = aircannect::Memory::alloc_large(sizeof(Work), sizeof(Work) <= 2048);
        if (memory) value = new (memory) Work;
    }
    ~Owned() { if (value) { value->~Work(); aircannect::Memory::free(value); } }
    Owned(const Owned &) = delete;
    Owned &operator=(const Owned &) = delete;
};

template<size_t Payload, size_t Key = 32, class Io = StorageBanks::FileIo,
         SdStorage::FileScope Scope = SdStorage::FileScope::All>
struct Table {
    struct Row {
        char key[Key]{};
        uint8_t data[Payload]{};
        uint16_t size = 0;
        bool present = false;
    };
    struct Traits {
        using State = StorageMonths::State;
        using Row = typename Table::Row;
        static constexpr size_t PATH_BYTES = 192, ROW_BYTES = Key + Payload + 4;
        static constexpr uint32_t MAX_ROWS = 65535;
        static constexpr uint16_t VERSION = 1;
        static constexpr char MAGIC[9] = "ABMONTH1";
        static uint32_t identity(const char *prefix) {
            return crc32_ieee(reinterpret_cast<const uint8_t *>(prefix), strlen(prefix));
        }
        static bool path(const char *prefix, unsigned bank, char (&out)[PATH_BYTES]) {
            const int n = snprintf(out, sizeof(out), "%s/bank%u.bin", prefix, bank);
            return n > 0 && size_t(n) < sizeof(out);
        }
        static bool decode(const uint8_t *bytes, Row &row) {
            const uint16_t size = SdStorage::get_le16(bytes + Key + Payload);
            if (!memchr(bytes, 0, Key) || !bytes[0] || size > Payload ||
                bytes[Key + Payload + 2] > 1 || bytes[Key + Payload + 3]) return false;
            memcpy(row.key, bytes, Key); memcpy(row.data, bytes + Key, Payload);
            row.size = size; row.present = bytes[Key + Payload + 2];
            return row.present || !row.size;
        }
        static void encode(const Row &row, uint8_t *bytes) {
            memset(bytes, 0, ROW_BYTES);
            memcpy(bytes, row.key, strlen(row.key));
            memcpy(bytes + Key, row.data, row.size);
            SdStorage::put_le16(bytes + Key + Payload, row.size);
            bytes[Key + Payload + 2] = row.present;
        }
        static bool retain(const Row &old, const Row &next) { return strcmp(old.key, next.key); }
        static void retire(Row &) {}
        template<class Bank>
        static bool verified(const char *prefix, const Bank &bank) {
            return verification.contains(Scope, prefix, bank);
        }
        template<class Bank>
        static void remember(const char *prefix, const Bank &bank) {
            verification.remember(Scope, prefix, bank);
        }
    };
    // Only the newest valid bank is authoritative here. A failed candidate
    // may be replaced from that bank; I/O errors and foreign formats still
    // abort. Reports retain their stricter two-generation protection policy.
    using Engine = StorageBanks::Rewrite<Traits, Io, true, true, true>;
    using Read = StorageBanks::Read<Traits, Io>;
    using Visitor = typename Engine::Visitor;
    using Checkpoint = bool (*)(void *);
    struct Work {
        Engine engine;
        Read reader;
        Row added;
        // At least one row, bounded independently of history size.
        alignas(4) uint8_t bytes[Traits::ROW_BYTES > 512 ? Traits::ROW_BYTES : 512];
    };

    static bool path(const char *root, const char *date, char (&out)[160]) {
        for (unsigned i = 0; i < 6; ++i)
            if (!date[i] || date[i] < '0' || date[i] > '9') return false;
        if (date[4] > '1' || (date[4] == '1' && date[5] > '2') ||
            (date[4] == '0' && date[5] == '0')) return false;
        const int n = snprintf(out, sizeof(out), "%s/%.4s/%.2s", root, date, date + 4);
        return n > 0 && size_t(n) < sizeof(out);
    }
    static bool directory(fs::FS &fs, const char *path) {
        char parent[160];
        if (strlen(path) >= sizeof(parent)) return false;
        strcpy(parent, path);
        for (char *p = parent + 1;; ++p) {
            if (*p && *p != '/') continue;
            const char saved = *p; *p = 0;
            errno = 0;
            auto item = fs.open(parent, "r");
            const bool ok = item ? item.isDirectory() : errno == ENOENT && fs.mkdir(parent);
            item.close(); *p = saved;
            if (!ok) return false;
            if (!saved) return true;
        }
    }
    static State scan(fs::FS &fs, const char *prefix, Work &work, Visitor visit, void *context) {
        typename Io::Session access{work.reader.reader};
        return scan_on(access, prefix, work, visit, context);
    }
    static State scan_on(const typename Io::Session &access, const char *prefix, Work &work,
                         Visitor visit, void *context, Checkpoint checkpoint = nullptr, void *owner = nullptr,
                           const typename Engine::Bank *verified = nullptr) {
        const auto state = select_on(access, prefix, work, checkpoint, owner, verified);
        if (state != State::Ready) return state;
        auto &e = work.engine;
        const int slot = e.newest;
        e.walk_phase = unsigned(slot) + 2;
        while (e.walk_phase == unsigned(slot) + 2) {
            if (checkpoint && !checkpoint(owner)) return State::Failed;
            const auto result = e.walk(access, prefix, visit, context, work.bytes, nullptr,
                                       work.reader, sizeof(work.bytes), true);
            if (!access.valid()) return State::Failed;
            if (result == State::Failed || result == State::Invalid) return result;
        }
        return State::Ready;
    }
    static State select_on(const typename Io::Session &access, const char *prefix, Work &work,
                           Checkpoint checkpoint = nullptr, void *owner = nullptr,
                           const typename Engine::Bank *verified = nullptr) {
        work.engine.reset();
        work.engine.reuse_verified = true;
        if (verified) {
            work.engine.banks[0]=verified[0]; work.engine.banks[1]=verified[1];
            work.engine.walk_phase=2;
        }
        auto &e = work.engine;
        while (e.walk_phase < 2) {
            if (checkpoint && !checkpoint(owner)) return State::Failed;
            const auto result = e.walk(access, prefix, nullptr, nullptr, work.bytes, nullptr,
                                       work.reader, sizeof(work.bytes), true);
            if (!access.valid()) return State::Failed;
            if (result == State::Failed || result == State::Invalid) return result;
        }
        return select_scanned(access, prefix, work);
    }
    static State select_scanned(const typename Io::Session &access, const char *prefix, Work &work) {
        auto &e = work.engine;
        const int slot = StorageBanks::chosen_bank(e.banks);
        if (e.banks[0].state == State::Failed || e.banks[1].state == State::Failed) return State::Failed;
        if (slot < 0) {
            const auto failure = StorageBanks::bank_failure(e.banks);
            return failure == State::Invalid && incomplete_seed(access, prefix, work)
                ? State::Missing : failure;
        }
        // Only the latest committed generation describes current records.
        e.newest = slot;
        return State::Ready;
    }
    static bool certain(const Work &work) {
        for (const auto &bank : work.engine.banks)
            if (bank.state != State::Ready && bank.state != State::Missing) return false;
        return true;
    }
    // A new month first commits a canonical empty generation. A power cut
    // during that seed can be retried only if every persisted byte matches it.
    // An invalid bank containing records never qualifies for this recovery.
    static bool incomplete_seed(const typename Io::Session &access, const char *prefix, Work &work) {
        auto &e = work.engine;
        if (e.banks[0].state != State::Missing || e.banks[1].state != State::Invalid ||
            !Traits::path(prefix, 1, work.reader.path)) return false;
        auto &file = work.reader.reader;
        if (!file.open(access, work.reader.path)) return false;
        bool valid = file.size() <= Engine::HEADER_BYTES + Engine::FOOTER_BYTES;
        StorageBanks::Digest empty;
        uint8_t hash[32];
        valid = valid && empty.finish(hash);
        Engine::encode_header(work.bytes, prefix, 1, 0, hash);
        StorageBanks::Digest whole;
        valid = valid && whole.add(work.bytes, Engine::HEADER_BYTES) &&
            whole.finish(work.bytes + Engine::HEADER_BYTES);
        uint8_t bytes[16];
        for (size_t at = 0; valid && at < file.size(); at += sizeof(bytes)) {
            const size_t take = std::min<size_t>(sizeof(bytes), file.size() - at);
            valid = file.read(bytes, take) == take && !memcmp(bytes, work.bytes + at, take);
        }
        file.close();
        return valid && access.valid();
    }
    static bool initialize_on(const typename Io::Session &access, const char *prefix, Work &work,
                              Checkpoint checkpoint = nullptr, void *owner = nullptr) {
        const auto state = scan_on(access, prefix, work, nullptr, nullptr, checkpoint, owner);
        if (state == State::Ready) return true;
        if (state != State::Missing) return false;
        if (work.engine.banks[1].state == State::Invalid) {
            if (!Traits::path(prefix, 1, work.reader.path)) return false;
            if constexpr (std::is_same<Io, StorageBanks::FileIo>::value) {
                if (!SdStorage::remove_file(work.reader.path)) return false;
            } else if (!access.mutate(work.reader.path, [&](fs::FS &) {
                return SdStorage::remove_file(work.reader.path);
            })) return false;
        }
        return rewrite_on(access, prefix, work, nullptr, nullptr, nullptr,
            [](uint32_t, Row &, void *) { return false; }, 0, checkpoint, owner);
    }
    static bool each(fs::FS &fs, const char *root, Work &work, Visitor visit, void *context) {
        errno = 0;
        auto years = fs.open(root, "r");
        if (!years) return errno == ENOENT;
        if (!years.isDirectory()) return false;
        for (;;) {
            errno = 0;
            auto year = years.openNextFile();
            if (!year) return errno == 0;
            const char *name = year.name();
            if (!year.isDirectory() || strlen(name) != 4 || strspn(name, "0123456789") != 4) continue;
            char yyyy[5]; memcpy(yyyy, name, sizeof(yyyy));
            for (;;) {
                errno = 0;
                auto month = year.openNextFile();
                if (!month) { if (errno) return false; break; }
                const char *mm = month.name();
                if (!month.isDirectory() || strlen(mm) != 2 || strspn(mm, "0123456789") != 2) continue;
                char date[7]; snprintf(date, sizeof(date), "%s%s", yyyy, mm);
                char prefix[160];
                if (!path(root, date, prefix)) return false;
                month.close();
                if (scan(fs, prefix, work, visit, context) != State::Ready) return false;
            }
        }
    }
    static State get(fs::FS &fs, const char *prefix, const char *key, Work &work, Row &out) {
        typename Io::Session access{work.reader.reader};
        return get_on(access, prefix, key, work, out);
    }
    static State get_on(const typename Io::Session &access, const char *prefix, const char *key,
                        Work &work, Row &out, Checkpoint checkpoint = nullptr, void *owner = nullptr) {
        struct Search { const char *key; Row &out; bool found = false; } search{key, out};
        const auto state = scan_on(access, prefix, work, [](const Row &row, void *ctx) {
            auto &s = *static_cast<Search *>(ctx);
            if (!strcmp(row.key, s.key)) { s.out = row; s.found = true; }
            return true;
        }, &search, checkpoint, owner);
        return state == State::Ready && !search.found ? State::Missing : state;
    }
    static bool stage(const char *key, const uint8_t *data, size_t size, bool present, Work &work) {
        if (!key || !*key || strlen(key) >= Key || size > Payload || (!present && size)) return false;
        auto &row = work.added;
        row = {}; strcpy(row.key, key); row.present = present; row.size = size;
        if (size) memcpy(row.data, data, size);
        return true;
    }
    static bool update_on(const typename Io::Session &access, const char *prefix, Work &work,
                          Checkpoint checkpoint = nullptr, void *owner = nullptr,
                          bool *unchanged = nullptr) {
        struct Compare { const Row &next; bool same = false; } compare{work.added};
        const auto state = scan_on(access, prefix, work, [](const Row &row, void *context) {
            auto &c = *static_cast<Compare *>(context);
            if (!strcmp(row.key, c.next.key)) c.same = row.present == c.next.present &&
                row.size == c.next.size && !memcmp(row.data, c.next.data, row.size);
            return true;
        }, &compare, checkpoint, owner);
        const bool same = state == State::Ready && compare.same;
        if (unchanged) *unchanged = same;
        if (same) return true;
        if (state != State::Ready && (state != State::Missing || !initialize_on(access, prefix, work, checkpoint, owner))) return false;
        return rewrite_on(access, prefix, work, nullptr, nullptr, &work.added, nullptr, 0, checkpoint, owner);
    }
    static bool put(fs::FS &fs, const char *prefix, const char *key,
                    const uint8_t *data, size_t size, bool present, Work &work) {
        if (!stage(key, data, size, present, work)) return false;
        if (!directory(fs, prefix)) return false;
        typename Io::Session access{work.reader.reader};
        return update_on(access, prefix, work);
    }
    static bool put_on(const typename Io::Session &access, const char *prefix, const char *key,
                       const uint8_t *data, size_t size, bool present, Work &work,
                       Checkpoint checkpoint = nullptr, void *owner = nullptr,
                       bool *unchanged = nullptr) {
        if (!stage(key, data, size, present, work)) return false;
        if (!Traits::path(prefix, 0, work.reader.path) || !access.ensure_parent(work.reader.path, false)) return false;
        return update_on(access, prefix, work, checkpoint, owner, unchanged);
    }
    static bool rewrite(fs::FS &fs, const char *prefix, Work &work, Visitor keep, void *context,
                        const Row *added = nullptr, typename Engine::Append append = nullptr, uint32_t count = 0) {
        typename Io::Session access{work.reader.reader};
        return initialize_on(access, prefix, work) &&
            rewrite_on(access, prefix, work, keep, context, added, append, count);
    }
    static bool rewrite_on(const typename Io::Session &access, const char *prefix, Work &work,
                           Visitor keep, void *context, const Row *added = nullptr,
                           typename Engine::Append append = nullptr, uint32_t count = 0,
                           Checkpoint checkpoint = nullptr, void *owner = nullptr,
                           const typename Engine::Bank *verified = nullptr) {
        work.engine.reset();
        if (verified) {
            work.engine.banks[0]=verified[0]; work.engine.banks[1]=verified[1];
            work.engine.walk_phase=2;
        }
        auto &e = work.engine;
        e.append = append; e.append_count = count;
        // SessionIo has a separate writer. FileIo borrows the reader slot.
        constexpr bool retain = std::is_same_v<Io, StorageBanks::SessionIo>;
        typename Engine::Output output;
        for (;;) {
            if (checkpoint && !checkpoint(owner)) {
                verification.clear();
                return false;
            }
            const auto phase = e.phase;
            const auto walk = e.walk_phase;
            const auto offset = e.offset;
            const auto pending = e.pending_input;
            if (e.template step<retain>(access, prefix, keep, context, work.bytes, work.reader,
                                       sizeof(work.bytes), nullptr, added, output)) {
                const bool valid = access.valid();
                if (!valid) verification.clear();
                return valid;
            }
            if constexpr (!retain) output.close();
            if (phase == e.phase && walk == e.walk_phase && offset == e.offset &&
                pending == e.pending_input) {
                work.reader.reader.close();
                verification.clear();
                return false;
            }
        }
    }
};
} // namespace StorageMonths

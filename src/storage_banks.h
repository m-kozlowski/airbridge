#pragma once

#include "sd_storage.h"
#include "crc.h"
#include <mbedtls/sha256.h>
#include <algorithm>
#include <cstring>
#include <new>

// One bounded, resumable protocol for two fixed-name banks. The owner supplies
// row encoding/identity and retention rules. Readers live in caller scratch,
// including during writes; this engine does not allocate a second I/O buffer.
namespace StorageBanks {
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

template<class State>
struct Bank {
    using Lookup = State;
    Lookup state = Lookup::Missing;
    uint32_t generation = 0, count = 0;
    uint8_t digest[32] = {};
    bool foreign = false, torn = false;
};
struct SessionIo {
    using Session = SdStorage::Session;
    using Reader = SdStorage::Reader;
    using Writer = SdStorage::Writer;
};

template<class Traits, class Io = SessionIo>
struct Read {
    using Row = typename Traits::Row;
    static constexpr size_t PATH_BYTES = Traits::PATH_BYTES;
    char path[PATH_BYTES];
    Row row;
    typename Io::Reader reader;
};

template<class Traits, class Io = SessionIo>
struct Buffer {
    using BankRead = Read<Traits, Io>;
    static constexpr size_t ROW_BYTES = Traits::ROW_BYTES;
    static constexpr size_t capacity = (SdStorage::READ_CHUNK_BYTES - sizeof(BankRead)) &
        ~(alignof(BankRead) - 1);
    static_assert(capacity >= ROW_BYTES, "bank state leaves room for encoded rows");
    BankRead *io;
    explicit Buffer(uint8_t *block) : io(new (block + capacity) BankRead) {}
    ~Buffer() { io->~BankRead(); }
    Buffer(const Buffer &) = delete;
    Buffer &operator=(const Buffer &) = delete;
};

template<class Traits, class Io = SessionIo, bool Cached = false, bool BufferRows = false>
struct Walk {
    using Lookup = typename Traits::State;
    using Row = typename Traits::Row;
    using Visitor = bool (*)(const Row &, void *);
    using Bank = StorageBanks::Bank<Lookup>;
    using BankRead = Read<Traits, Io>;
    static constexpr size_t HEADER_BYTES = 64, ROW_BYTES = Traits::ROW_BYTES, FOOTER_BYTES = 32;
    static constexpr uint32_t MAX_ROWS = Traits::MAX_ROWS;
    Bank banks[2];
    Digest rows, whole;
    uint32_t offset = 0;
    unsigned walk_phase = 0; // validate 0/1, enumerate 0/1, complete
    bool validated_header = false;
    bool reuse_verified = false;
    int newest = -1;
    void reset_walk() {
        banks[0] = {}; banks[1] = {}; rows.reset(); whole.reset();
        offset = walk_phase = 0; validated_header = reuse_verified = false; newest = -1;
    }
    bool bound(const uint8_t *bytes, const Bank &bank) const {
        return SdStorage::get_le32(bytes + 12) == bank.generation &&
            SdStorage::get_le32(bytes + 16) == bank.count && !memcmp(bytes + 24, bank.digest, 32) &&
            crc32_ieee(bytes, 60) == SdStorage::get_le32(bytes + 60);
    }
    void next() { ++walk_phase; offset = 0; validated_header = false; rows.reset(); whole.reset(); }
    bool visit(Row &row, Visitor visitor, void *context, unsigned slot, bool (*cancelled)(void *)) {
        if (!visitor) return true;
        if (cancelled && cancelled(context)) return false;
        if (walk_phase >= 2 && int(slot) != newest) Traits::retire(row);
        return visitor(row, context);
    }
    Lookup step_read(const typename Io::Session &session, const char *prefix, Visitor visitor,
                void *context, uint8_t *block, size_t capacity, bool (*cancelled)(void *),
                BankRead &io, bool retained) {
        if (walk_phase == 4) return Lookup::Ready;
        if (cancelled && cancelled(context)) return Lookup::Failed;
        const unsigned slot = walk_phase & 1;
        auto &bank = banks[slot];
        if (walk_phase >= 2 && bank.state != Lookup::Ready) { next(); return Lookup::Missing; }
        if constexpr (BufferRows) {
            if (const auto *saved = Traits::saved(prefix, slot); saved && saved->complete) {
                if ((validated_header || walk_phase >= 2 || offset) && !saved->matches(bank)) return Lookup::Invalid;
                bank = saved->bank;
                if (visitor) {
                    const auto end = std::min(bank.count, offset + uint32_t(capacity / ROW_BYTES));
                    while (offset < end) {
                        io.row = saved->rows[offset];
                        if (!visit(io.row, visitor, context, slot, cancelled)) return Lookup::Failed;
                        ++offset;
                    }
                    if (offset < bank.count) return Lookup::Missing;
                }
                next();
                return walk_phase == 4 ? Lookup::Ready : Lookup::Missing;
            }
        }
        auto &path = io.path;
        auto &reader = io.reader;
        if (!Traits::path(prefix, slot, path)) return Lookup::Failed;
        const bool reopening = !reader;
        if (reopening && !reader.open(session, path)) {
            if (walk_phase >= 2 || !reader.missing()) return Lookup::Failed;
            bank.state = Lookup::Missing;
            if constexpr (BufferRows) Traits::missing(prefix, slot);
            next(); return Lookup::Missing;
        }
        if (cancelled && cancelled(context)) return Lookup::Failed;
        if (reader.size() < HEADER_BYTES) {
            if (walk_phase >= 2) return Lookup::Failed;
            const size_t bytes = std::min<size_t>(8, reader.size());
            if (bytes && !reader.read_at(0, block, bytes)) return Lookup::Failed;
            bank.torn = true; bank.foreign = bytes && memcmp(block, Traits::MAGIC, bytes);
            bank.state = Lookup::Invalid; next(); return Lookup::Missing;
        }
        if (reopening || !retained || !validated_header) {
            if (reader.read_at(0, block, HEADER_BYTES) != true) return Lookup::Failed;
            if (validated_header || walk_phase >= 2) {
                if (!bound(block, bank)) return Lookup::Invalid;
                if constexpr (Cached) {
                    if (reuse_verified) validated_header = true;
                }
            } else {
                bank.foreign = memcmp(block, Traits::MAGIC, 8) || SdStorage::get_le16(block + 8) != Traits::VERSION ||
                    SdStorage::get_le16(block + 10) != ROW_BYTES || SdStorage::get_le32(block + 20) != Traits::identity(prefix);
                bank.state = Lookup::Invalid;
                if (bank.foreign || SdStorage::get_le32(block + 56) ||
                    crc32_ieee(block, 60) != SdStorage::get_le32(block + 60)) { next(); return Lookup::Missing; }
                bank.generation = SdStorage::get_le32(block + 12); bank.count = SdStorage::get_le32(block + 16);
                memcpy(bank.digest, block + 24, 32);
                if (!bank.generation || (bank.generation & 1) != slot || bank.count > MAX_ROWS) { next(); return Lookup::Missing; }
                const uint64_t expected = HEADER_BYTES + uint64_t(bank.count) * ROW_BYTES + FOOTER_BYTES;
                if (reader.size() != expected) { bank.torn = reader.size() < expected; next(); return Lookup::Missing; }
                if constexpr (Cached) {
                    if (reuse_verified && !visitor && Traits::verified(prefix, bank)) {
                        bank.state = Lookup::Ready; next(); return Lookup::Missing;
                    }
                }
                if constexpr (BufferRows) Traits::begin_rows(prefix, slot, bank);
                if (!whole.add(block, HEADER_BYTES)) return Lookup::Failed;
                validated_header = true;
            }
        }
        if (cancelled && cancelled(context)) return Lookup::Failed;
        if (!reader.seek(HEADER_BYTES + uint64_t(offset) * ROW_BYTES)) return Lookup::Failed;
        if (offset < bank.count) {
            const size_t count = std::min<size_t>(capacity / ROW_BYTES, bank.count - offset);
            const size_t bytes = count * ROW_BYTES;
            if (reader.read(block, bytes) != bytes) return Lookup::Failed;
            Row *capture = nullptr;
            if constexpr (BufferRows) {
                if (walk_phase < 2) capture = Traits::row_block(prefix, slot, bank, offset);
            }
            for (size_t i = 0; i < count; ++i) {
                auto &row = io.row;
                if (!Traits::decode(block + i * ROW_BYTES, row)) {
                    if (walk_phase >= 2) return Lookup::Invalid;
                    bank.state = Lookup::Invalid; next(); return Lookup::Missing;
                }
                // A validation visitor must stage observations until the
                // footer passes. GC passes no visitor until enumeration.
                if (capture) new (capture + i) Row(row);
                if (!visit(row, visitor, context, slot, cancelled)) return Lookup::Failed;
                if (walk_phase >= 2) ++offset;
            }
            if (walk_phase < 2) {
                if (!whole.add(block, bytes) || !rows.add(block, bytes)) return Lookup::Failed;
                if constexpr (BufferRows) {
                    if (capture) Traits::saved(prefix, slot)->filled += count;
                }
                offset += count;
            }
            return Lookup::Missing;
        }
        if (walk_phase < 2) {
            uint8_t hash[32];
            if (reader.read(block, FOOTER_BYTES) != FOOTER_BYTES || !rows.snapshot(hash)) return Lookup::Failed;
            bank.state = memcmp(hash, bank.digest, 32) ? Lookup::Invalid : Lookup::Ready;
            if (!whole.snapshot(hash)) return Lookup::Failed;
            if (memcmp(hash, block, FOOTER_BYTES)) bank.state = Lookup::Invalid;
            if constexpr (BufferRows) Traits::finish_rows(prefix, slot, bank);
            if constexpr (Cached) {
                if (bank.state == Lookup::Ready) Traits::remember(prefix, bank);
            }
        }
        next();
        return walk_phase == 4 ? Lookup::Ready : Lookup::Missing;
    }
    Lookup walk(const typename Io::Session &session, const char *prefix, Visitor visitor,
                void *context, uint8_t *block, bool (*cancelled)(void *), BankRead &io,
                size_t capacity, bool retained = false) {
        const unsigned slot = walk_phase & 1;
        if (banks[slot].state == Lookup::Failed) return Lookup::Failed;
        const auto phase = walk_phase;
        const auto result = step_read(session, prefix, visitor, context, block, capacity, cancelled, io, retained);
        if (!retained || phase != walk_phase || result == Lookup::Failed || result == Lookup::Invalid)
            io.reader.close();
        if (result == Lookup::Failed && session.valid() && !session.yield_requested() &&
            (!cancelled || !cancelled(context)))
            banks[slot].state = Lookup::Failed;
        return result;
    }

};
template<class Lookup>
int chosen_bank(const Bank<Lookup> (&banks)[2]) {
    if (banks[0].state != Lookup::Ready) return banks[1].state == Lookup::Ready ? 1 : -1;
    if (banks[1].state != Lookup::Ready) return 0;
    return banks[1].generation > banks[0].generation ? 1 : 0;
}
template<class Lookup>
Lookup bank_failure(const Bank<Lookup> (&banks)[2]) {
    if (banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return Lookup::Failed;
    return banks[0].state == Lookup::Invalid || banks[1].state == Lookup::Invalid ? Lookup::Invalid : Lookup::Missing;
}


template<class Row, bool Enabled>
struct AppendRows {
    constexpr bool appending() const { return false; }
};
template<class Row>
struct AppendRows<Row, true> {
    using Append = bool (*)(uint32_t, Row &, void *);
    Append append = nullptr;
    uint32_t append_count = 0;
    bool appending() const { return append != nullptr; }
};

template<class Traits, class Io = SessionIo, bool Bulk = false, bool RepairInvalid = false, bool Cached = false, bool BufferRows = false>
struct Rewrite : Walk<Traits, Io, Cached, BufferRows>, AppendRows<typename Traits::Row, Bulk> {
    using Base = Walk<Traits, Io, Cached, BufferRows>;
    using typename Base::Lookup;
    using typename Base::Row;
    using typename Base::Visitor;
    using typename Base::BankRead;
    using Base::HEADER_BYTES; using Base::ROW_BYTES; using Base::MAX_ROWS;
    using Base::banks; using Base::rows; using Base::whole;
    using Base::offset; using Base::walk_phase; using Base::validated_header;
    using Base::reset_walk; using Base::walk;
    using Append = bool (*)(uint32_t, Row &, void *);
    uint8_t header[HEADER_BYTES] = {};
    uint32_t count = 0, written = 0;
    uint16_t pending_rows = 0, pending_input = 0;
    int source = -1;
    enum Phase { Begin, Hash, HashAdded, Header, Copy, CopyAdded, Footer, Check, Done } phase = Begin;
    void reset() {
        reset_walk();
        memset(header, 0, sizeof(header)); count = written = 0; pending_rows = pending_input = 0;
        source = -1; phase = Begin;
    }
    // A caller can retain this writer for one uninterrupted bank update.
    // On resumption the exact credited prefix is reopened before appending.
    struct Output {
        typename Io::Writer writer;
        uint64_t next = UINT64_MAX;
        ~Output() { writer.close(); }
        bool put(const typename Io::Session &session, const char *path, uint64_t at,
                 const uint8_t *data, size_t size, bool (*cancelled)(void *),
                 void *context, bool finish = false) {
            if (at != next) {
                if (!writer.open(session, path, at, at != 0,
                        Io::Writer::Mode::Sequential, cancelled, context)) return false;
            } else if (cancelled && cancelled(context)) return false;
            next = UINT64_MAX;
            if (!writer.write(data, size)) return false;
            if (finish) return writer.finish(at + size);
            next = at + size;
            return true;
        }
    };
    template<bool Retained = false>
    bool chunk(const typename Io::Session &session, const char *prefix, Visitor keep,
               void *context, uint8_t *block, BankRead &io, size_t capacity, bool copying,
               bool (*cancelled)(void *), const Row *added, Output &output) {
        const auto &bank = banks[source];
        if (offset >= bank.count) return true;
        auto &path = io.path;
        if (copying && added && pending_input) {
            if (pending_rows) {
                const size_t bytes = size_t(pending_rows) * ROW_BYTES;
                if (!Traits::path(prefix, unsigned(source ^ 1), path) ||
                    !output.put(session, path, HEADER_BYTES + uint64_t(written) * ROW_BYTES,
                                block, bytes, cancelled, context)) return false;
                if (!whole.add(block, bytes)) return false;
                written += pending_rows;
            }
            offset += pending_input; pending_rows = pending_input = 0;
            return true;
        }
        auto &reader = io.reader;
        const size_t n = std::min<size_t>(capacity / ROW_BYTES, bank.count - offset);
        const Row *saved_rows = nullptr;
        if constexpr (BufferRows) {
            if (const auto *saved = Traits::saved(prefix, source); saved && saved->complete) {
                if (!saved->matches(bank)) return false;
                saved_rows = saved->rows;
            }
        }
        if (!saved_rows) {
            if (!Traits::path(prefix, unsigned(source), path)) return false;
            if (!reader && (!reader.open(session, path) ||
                reader.read(block, HEADER_BYTES) != HEADER_BYTES ||
                SdStorage::get_le32(block + 12) != bank.generation ||
                SdStorage::get_le32(block + 16) != bank.count || memcmp(block + 24, bank.digest, 32) ||
                crc32_ieee(block, 60) != SdStorage::get_le32(block + 60))) return false;
            if (!reader.seek(HEADER_BYTES + uint64_t(offset) * ROW_BYTES)) return false;
            if (reader.read(block, n * ROW_BYTES) != n * ROW_BYTES) return false;
            if (!Retained || offset + n == bank.count) reader.close();
        }
        size_t used = 0;
        for (size_t i = 0; i < n; ++i) {
            auto &row = io.row;
            if (saved_rows) row = saved_rows[offset + i];
            else if (!Traits::decode(block + i * ROW_BYTES, row)) return false;
            if (keep && !keep(row, context)) continue;
            if (added && !Traits::retain(row, *added)) continue;
            Traits::encode(row, block + used); used += ROW_BYTES;
        }
        if (copying && added) {
            pending_rows = used / ROW_BYTES; pending_input = n;
            return true;
        }
        if (copying && used) {
            if (!Traits::path(prefix, unsigned(source ^ 1), path) ||
                !output.put(session, path, HEADER_BYTES + uint64_t(written) * ROW_BYTES,
                            block, used, cancelled, context)) return false;
            if (!whole.add(block, used)) return false;
            written += used / ROW_BYTES;
        } else if (!copying) {
            if (!rows.add(block, used)) return false;
            count += used / ROW_BYTES;
        }
        offset += n;
        return true;
    }
    static void encode_header(uint8_t *header, const char *prefix, uint32_t generation,
                              uint32_t count, const uint8_t hash[32]) {
        memset(header, 0, HEADER_BYTES);
        memcpy(header, Traits::MAGIC, 8);
        SdStorage::put_le16(header + 8, Traits::VERSION); SdStorage::put_le16(header + 10, ROW_BYTES);
        SdStorage::put_le32(header + 12, generation); SdStorage::put_le32(header + 16, count);
        SdStorage::put_le32(header + 20, Traits::identity(prefix)); memcpy(header + 24, hash, 32);
        SdStorage::put_le32(header + 60, crc32_ieee(header, 60));
    }
    template<bool Retained = false>
    bool step(const typename Io::Session &session, const char *prefix, Visitor keep,
              void *context, uint8_t *block, BankRead &io, size_t capacity,
              bool (*cancelled)(void *), const Row *added = nullptr) {
        Output output;
        return step<Retained>(session, prefix, keep, context, block, io, capacity,
                              cancelled, added, output);
    }
    template<bool Retained>
    bool step(const typename Io::Session &session, const char *prefix, Visitor keep,
              void *context, uint8_t *block, BankRead &io, size_t capacity,
              bool (*cancelled)(void *), const Row *added, Output &output) {
        const bool adding = added || this->appending();
        if constexpr (Bulk) if (this->append_count > MAX_ROWS) return false;
        if (phase == Done) return true;
        if (!adding && cancelled && cancelled(context)) return false;
        if (phase == Begin) {
            if (walk_phase < 2) {
                walk(session, prefix, nullptr, context, block, adding ? nullptr : cancelled, io, capacity, Retained);
                return false;
            }
            source = chosen_bank(banks);
            if constexpr (Bulk) if (source < 0 && banks[0].state == Lookup::Missing &&
                banks[1].state == Lookup::Missing) {
                // A virtual empty generation feeds the same writer as updates.
                source = 0;
                banks[0].state = Lookup::Ready;
                Digest empty;
                if (!empty.finish(banks[0].digest)) return false;
            }
            if (source < 0 || banks[0].foreign || banks[1].foreign ||
                (!RepairInvalid && banks[0].state == Lookup::Invalid && !banks[0].torn) ||
                (!RepairInvalid && banks[1].state == Lookup::Invalid && !banks[1].torn) ||
                banks[0].state == Lookup::Failed || banks[1].state == Lookup::Failed) return false;
            offset = 0; rows.reset(); whole.reset(); phase = Hash; return false;
        }
        const auto &bank = banks[source];
        if (phase == Hash) {
            if (offset < bank.count) { chunk<Retained>(session, prefix, keep, context, block, io, capacity, false, cancelled, added, output); return false; }
            phase = HashAdded; return false;
        }
        if (phase == HashAdded) {
            if constexpr (Bulk) if (this->append && pending_input < this->append_count) {
                if (!this->append(pending_input, io.row, context)) return false;
                Traits::encode(io.row, block);
                if (!rows.add(block, ROW_BYTES)) return false;
                ++pending_input; ++count;
                return false;
            }
            if (added) {
                Traits::encode(*added, block);
                if (!rows.add(block, ROW_BYTES)) return false;
                ++count;
            }
            uint8_t hash[32];
            if (!rows.finish(hash)) return false;
            if (!memcmp(hash, bank.digest, 32) && banks[source ^ 1].state == Lookup::Ready &&
                !memcmp(hash, banks[source ^ 1].digest, 32)) { phase = Done; return true; }
            if (bank.generation == UINT32_MAX) return false;
            if (count > MAX_ROWS) return false;
            encode_header(header, prefix, bank.generation + 1, count, hash);
            phase = Header; return false;
        }
        auto &path = io.path;
        if (!Traits::path(prefix, unsigned(source ^ 1), path)) return false;
        auto write_boundary = [&](uint64_t at, const uint8_t *data, size_t size, bool finish) {
            if constexpr (BufferRows) Traits::writing(prefix, source ^ 1);
            const bool ok = output.put(session, path, at, data, size, cancelled, context, finish);
            if constexpr (BufferRows) Traits::writing(prefix, source ^ 1);
            return ok;
        };
        if (phase == Header) {
            if (!write_boundary(0, header, sizeof(header), false)) return false;
            whole.reset();
            if (!whole.add(header, sizeof(header))) return false;
            offset = written = pending_input = 0; phase = Copy; return false;
        }
        if (phase == Copy) {
            if (offset < bank.count) { chunk<Retained>(session, prefix, keep, context, block, io, capacity, true, cancelled, added, output); return false; }
            phase = CopyAdded; return false;
        }
        if (phase == CopyAdded) {
            if constexpr (Bulk) if (this->append && pending_input < this->append_count) {
                if (!this->append(pending_input, io.row, context)) return false;
                Traits::encode(io.row, block);
                const uint64_t bytes = HEADER_BYTES + uint64_t(written) * ROW_BYTES;
                if (!output.put(session, path, bytes, block, ROW_BYTES, cancelled, context)) return false;
                if (!whole.add(block, ROW_BYTES)) return false;
                ++pending_input; ++written;
                return false;
            }
            if (added) {
                Traits::encode(*added, block);
                const uint64_t bytes = HEADER_BYTES + uint64_t(written) * ROW_BYTES;
                if (!output.put(session, path, bytes, block, ROW_BYTES, cancelled, context)) return false;
                if (!whole.add(block, ROW_BYTES)) return false;
                ++written;
            }
            if (written != count) return false;
            phase = Footer; return false;
        }
        if (phase == Footer) {
            uint8_t hash[32];
            if (!whole.snapshot(hash)) return false;
            const uint64_t bytes = HEADER_BYTES + uint64_t(written) * ROW_BYTES;
            if (!write_boundary(bytes, hash, sizeof(hash), true)) return false;
            rows.reset(); whole.reset(); offset = 0; validated_header = false;
            walk_phase = unsigned(source ^ 1); banks[source ^ 1] = {};
            phase = Check; return false;
        }
        if (phase == Check) {
            const unsigned target = unsigned(source ^ 1);
            if (walk_phase == target) {
                walk(session, prefix, nullptr, context, block, adding ? nullptr : cancelled, io, capacity, Retained);
                return false;
            }
            const auto &checked = banks[target];
            if (checked.state != Lookup::Ready || checked.generation != bank.generation + 1 ||
                memcmp(checked.digest, header + 24, 32)) return false;
            if (adding) { phase = Done; return true; }
            // Restart from the committed snapshot to mirror its retained rows.
            reset(); return false;
        }
        return false;
    }
};
} // namespace StorageBanks

#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "breathing_room_client.h"
#include "export_import.h"
#include "oximetry_csv.h"

namespace ExportSync::Worker {
namespace {

using CloudImport::Outcome;
using Client = aircannect::BreathingRoomClient;

// ViHealth accepts local wall-clock seconds. Keep the last sample in
// each second and leave gaps intact. Both passes drive the same parser.
struct ViHealthCsv {
    static constexpr char Columns[] = "Time,Oxygen Level,Pulse Rate,Motion\r\n";
    uint8_t block[2048];
    char name[19]{};
    int64_t offset = 0;
    uint64_t size = 0, sent = 0;
    bool measured = false;
    struct Cursor {
        uint64_t raw = 0;
        size_t pos = 0, end = 0, used = 0;
        size_t ready = 0, consumed = 0, held = 0;
        char line[128], output[112], pending[112];
        OximetryCsv::Minute minute;
        time_t second = 0;
        bool done = false;
    } c{};

    void emit() {
        memcpy(c.output, c.pending, c.held);
        c.ready = c.held;
        c.consumed = 0;
    }

    bool sample() {
        char *fields[8];
        int64_t utc;
        if (!OximetryCsv::split_row(c.line, fields, utc)) return false;
        const time_t local = utc / 1000 + offset;
        if (local < c.second || !c.minute.set(local, "%H:%M:%S %d/%m/%Y", 6)) return false;
        if (!c.held) {
            tm clock{};
            if (!gmtime_r(&local, &clock) || !strftime(name, sizeof(name), "%Y%m%d%H%M%S.csv", &clock)) return false;
        } else if (local != c.second) emit();
        const int n = snprintf(c.pending, sizeof(c.pending), "%s,%s,%s,%s\r\n",
                               c.minute.text, fields[1], fields[2], fields[3]);
        if (n <= 0 || size_t(n) >= sizeof(c.pending)) return false;
        c.second = local;
        c.held = n;
        return true;
    }

    template<class Read>
    bool convert(uint64_t length, Read read, uint8_t *out, size_t wanted, size_t &got) {
        got = 0;
        while (got < wanted) {
            if (c.consumed < c.ready) {
                const auto n = std::min(wanted - got, c.ready - c.consumed);
                if (out) memcpy(out + got, c.output + c.consumed, n);
                c.consumed += n;
                got += n;
                continue;
            }
            if (c.done) break;
            if (c.pos == c.end) {
                if (c.raw == length) {
                    if (c.used || !c.held) return false;
                    emit();
                    c.done = true;
                    continue;
                }
                const auto n = std::min<uint64_t>(length - c.raw, sizeof(block));
                size_t received = 0;
                if (!read(block, n, received)) return false;
                if (!received) break;
                c.pos = 0;
                c.end = received;
                c.raw += received;
            }
            const auto ch = block[c.pos++];
            if (c.used == sizeof(c.line)) return false;
            c.line[c.used++] = ch;
            if (ch != '\n') continue;
            if (c.used < 2 || c.line[c.used - 2] != '\r') return false;
            c.line[c.used - 2] = 0;
            c.used = 0;
            if (!sample()) return false;
        }
        return true;
    }

    void restart() {
        c = {};
        memcpy(c.output, Columns, sizeof(Columns) - 1);
        c.ready = sizeof(Columns) - 1;
    }
};

struct BreathingRoomTransfer final : TokenClientTransfer<Client> {
    using TokenClientTransfer::TokenClientTransfer;
    bool send_roots = false;

    Work resume_request() const override {
        // A planned request might already have reached the server.
        return batch.oximetry() || !batch.header.day[0] ? Work::Create : Work::Process;
    }

    void clear_request() override {
        send_roots = false;
        csv.reset();
    }

    void release_buffers(bool service_wait) override {
        TokenTransfer::release_buffers(service_wait);
        if (!client.upload_active()) csv.reset();
    }

    Step remote() override {
        switch (work) {
        case Work::Create: return batch.oximetry() ? recording() : upload();
        case Work::Status: return status();
        case Work::Process: return precheck();
        default: return fail("invalid_import_step");
        }
    }

    std::unique_ptr<ViHealthCsv, Batch::Free> csv{nullptr, aircannect::Memory::free};

    Step measure_csv(File &file, const char *path) {
        phase("convert", path);
        SdStorage::Reader reader;
        if (!reader.open(storage, path) || reader.size() != file.version.size) return storage_error("local_open");
        if (!csv) {
            void *memory = aircannect::Memory::alloc_large(sizeof(ViHealthCsv), false);
            if (!memory) return fail("allocation_failed");
            csv.reset(new (memory) ViHealthCsv);
            const auto n = std::min<size_t>(file.version.offset, sizeof(csv->block));
            if (!reader.read_at(0, csv->block, n)) return storage_error("source_read_failed");
            const std::string_view header(reinterpret_cast<const char *>(csv->block), n);
            if (!OximetryCsv::clock_offset(header.substr(0, header.find_first_of("\r\n")), csv->offset))
                return finish_recording(file, {"invalid_oximetry_csv"});
            csv->restart();
        }
        const auto start = file.version.offset + sizeof(OximetryCsv::Columns) - 1;
        if (start >= reader.size()) return finish_recording(file, {"invalid_oximetry_csv"});
        if (!reader.seek(start + csv->c.raw)) return storage_error("source_seek_failed");
        const auto read = [&](uint8_t *block, size_t n, size_t &got) {
            if (!run.budget.take()) return true;
            if (run_aborted(&run) || reader.read(block, n) != n) {
                storage_error("source_read_failed");
                return false;
            }
            got = n;
            run.operation.note_progress(millis());
            return true;
        };
        size_t bytes;
        if (!csv->convert(reader.size() - start, read, nullptr, SIZE_MAX, bytes))
            return *error ? Step::Failed : finish_recording(file, {"invalid_oximetry_csv"});
        csv->size += bytes;
        if (csv->size > batch.file_limit(account)) return finish_recording(file, {"file_too_large"});
        if (csv->c.done) {
            csv->restart();
            csv->measured = true;
        }
        return Step::Next;
    }

    struct Recording {
        FileReader<Progress> reader;
        ViHealthCsv *csv;

        static bool describe(void *ctx, unsigned, aircannect::ExportUpload &part) {
            auto &o = *static_cast<Recording *>(ctx);
            auto &reader = o.reader;
            if (!o.csv) {
                part = {strrchr(reader.path, '/') + 1, nullptr, nullptr, reader.size,
                        reader.read, &reader, nullptr, &reader.offset};
            } else {
                part = {o.csv->name, nullptr, nullptr, o.csv->size, read, &o, nullptr, &o.csv->sent};
            }
            return true;
        }

        static bool read(void *ctx, uint8_t *out, size_t n, size_t &got) {
            auto &o = *static_cast<Recording *>(ctx);
            auto &reader = o.reader;
            auto &csv = *o.csv;
            got = 0;
            if (reader.progress.waiting_sd || reader.progress.budget.more) return true;
            if (!csv.sent && csv.c.consumed) csv.restart();
            reader.offset = csv.c.raw;
            const auto read = [&](uint8_t *block, size_t wanted, size_t &received) {
                return reader.read(&reader, block, wanted, received);
            };
            if (!csv.convert(reader.size - reader.start, read, out, n, got)) return false;
            csv.sent += got;
            return (csv.c.done && csv.c.ready == csv.c.consumed) == (csv.sent == csv.size);
        }
    };

    Step recording() {
        if (batch.header.count != Client::Format.recordings) return fail("bad_upload_request");
        auto &file = batch.files[0];
        Recording body{FileReader<Progress>(progress), csv.get()};
        auto &reader = body.reader;
        batch.path(file, reader.path);
        reader.storage = &storage;
        reader.size = file.version.size;
        if (file.version.offset) {
            if (!csv || !csv->measured) return measure_csv(file, reader.path);
            reader.start = file.version.offset + sizeof(OximetryCsv::Columns) - 1;
        }

        phase("upload", reader.path);
        aircannect::ExportUploadFiles files{batch.header.count, &body, Recording::describe, file.version.hash};
        Batch::Reason refusal{};
        const auto sent = send([&] { return client.upload_oximetry(key, files, refusal, run.operation); });
        if (sent != Step::Done) {
            if (sent != Step::Failed || !profile.premium || strcmp(error, "http_402")) return sent;
            profile.state->premium(run.selection_revision, true);
            if (after_batch != Work::Recover) after_batch = Work::Done;
            return next(Work::Clear);
        }
        return finish_recording(file, refusal);
    }

    Step finish_recording(File &file, const Batch::Reason &reason) {
        if (!reason) file.version.outcome = Outcome::Confirmed;
        else if (!batch.reject(file, Outcome::Refused, reason)) return fail("allocation_failed");
        if (csv && !reason) batch.group.csv_bytes = csv->size;
        csv.reset();
        return finish_request(reason);
    }

    struct Parts {
        BreathingRoomTransfer &transfer;
        FileReader<Progress> reader;
        uint8_t ordinals[Batch::Limit];

        static bool describe(void *ctx, unsigned i, aircannect::ExportUpload &part) {
            auto &parts = *static_cast<Parts *>(ctx);
            auto &reader = parts.reader;
            auto &t = parts.transfer;
            const auto &file = t.batch.files[parts.ordinals[i]];
            t.batch.path(file, reader.path);
            reader.storage = &storage;
            reader.size = file.version.size;
            part = {file.name, nullptr, nullptr, reader.size, reader.read, &reader, &t.run.operation, &reader.offset};
            return true;
        }
    };

    Step upload() {
        Parts body{*this, FileReader<Progress>(progress), {}};
        aircannect::ExportUploadFiles files{0, &body, Parts::describe, {}};
        uint64_t bytes = 0;
        for (unsigned i = 0; i < batch.header.count; ++i) {
            const auto &file = batch.files[i];
            if (file.version.outcome != Outcome::Pending) return settle("incomplete_session");
            if (send_roots && !file.root()) continue;
            bytes += file.length();
            body.ordinals[files.count++] = i;
        }
        if (!files.count) return settle();
        if (!batch.signature(files.selection)) return fail("hash_failed");
        phase("upload");
        aircannect::BreathingRoomUpload result;
        const auto submitted = send_roots ? 0u : primaries();
        const auto sent = send([&] { return client.upload(key, files, submitted, result, run.operation); });
        if (sent != Step::Done) return sent;
        if (result.refusal) return settle(result.refusal);

        Log::logf(log_category(profile.id), LOG_INFO,
                  "day=%s files=%u bytes=%llu created=%u skipped=%lu deferred=%lu\n",
                  batch.header.day, files.count, (unsigned long long)bytes, result.count,
                  (unsigned long)result.skipped, (unsigned long)result.deferred);
        if (send_roots || !batch.header.day[0]) return settle();
        for (unsigned i = 0; i < batch.header.count; ++i)
            batch.files[i].version.outcome = Outcome::Stored;
        batch.group.deferred = result.deferred != 0;
        if (!result.count) return verify_missing();
        batch.group.count = result.count;
        batch.sessions = std::move(result.sessions);
        batch.id = batch.sessions[0];
        batch.header.phase = Batch::Phase::Processing;
        publish("importing");
        return checkpoint(Work::Status);
    }

    unsigned primaries() const {
        unsigned n = 0;
        for (unsigned i = 0; i < batch.header.count; ++i)
            n += batch.files[i].version.index == RecordingFiles::RootCount;
        return n;
    }

    Step status() {
        phase("import_status");
        aircannect::BreathingRoomStatus result;
        const auto sent = send([&] {
            return client.status(key, batch.sessions.get(), batch.group.count, result, &run.operation);
        }, Exchange::Lookup);
        if (sent != Step::Done) return sent;
        if (result.waiting) return poll_import();
        if (result.failed) return settle("session_parse_failed");
        if (result.total != batch.group.count) return fail("session_status_missing");
        return result.completed == primaries() && !batch.group.deferred ? settle() : verify_missing();
    }

    Step verify_missing() {
        batch.sessions.reset();
        batch.group.count = 0;
        batch.id = {};
        batch.header.phase = Batch::Phase::Verifying;
        return checkpoint(Work::Process);
    }

    Step precheck() {
        // A skipped session has no UUID. Keep both halves of a noon split
        // in one query because their headers can match the same recording.
        static_assert(Batch::BundleSessions <= Client::Candidates);
        const auto n = primaries();
        if (!n || n > Batch::BundleSessions) return fail("invalid_session_count");
        if (run.budget.left < n) {
            run.budget.more = true;
            return Step::Next;
        }
        run.budget.left -= n;
        std::unique_ptr<Client::Head[], Batch::Free> heads(static_cast<Client::Head *>(
            aircannect::Memory::alloc_large(n * sizeof(Client::Head), false)), aircannect::Memory::free);
        if (!heads) return fail("allocation_failed");
        unsigned loaded = 0;
        for (unsigned i = 0; i < batch.header.count; ++i) {
            const auto &file = batch.files[i];
            if (file.version.index != RecordingFiles::RootCount) continue;
            char path[128];
            batch.path(file, path);
            SdStorage::Reader reader;
            auto &head = heads[loaded++];
            if (!reader.open(storage, path) || reader.size() != file.version.size ||
                reader.read(head.data(), head.size()) != head.size()) return storage_error("source_read_failed");
        }
        phase("precheck");
        bool existing[Client::Candidates]{};
        const auto sent = send([&] {
            return client.precheck(key, heads.get(), n, existing, run.operation);
        }, Exchange::Lookup);
        if (sent != Step::Done) return sent;

        const bool present = std::all_of(existing, existing + n, [](bool value) { return value; });
        if (batch.header.phase == Batch::Phase::Planned) {
            // Presence proves nothing about STR or Identification.
            send_roots = present;
            return next(Work::Create);
        }
        if (present) return settle();
        return settle(batch.group.deferred ? "import_deferred" : "missing_session");
    }

    Step settle(const char *code) { return settle(Batch::Reason::from(code, nullptr)); }

    Step settle(const Batch::Reason &reason = {}) {
        for (unsigned i = 0; i < batch.header.count; ++i) {
            auto &file = batch.files[i];
            auto &outcome = file.version.outcome;
            if (outcome != Outcome::Pending && outcome != Outcome::Stored) continue;
            if (!reason) outcome = Outcome::Confirmed;
            else if (batch.group.deferred) outcome = Outcome::Retry;
            else if (!batch.reject(file, Outcome::Failed, reason)) return fail("allocation_failed");
        }
        batch.group = {};
        return finish_request(reason);
    }

    Step finish_request(const Batch::Reason &reason) {
        publish(reason ? "failed" : "done");
        batch.id = {};
        batch.sessions.reset();
        batch.header.phase = Batch::Phase::Terminal;
        return checkpoint(Work::Hash);
    }
};

}  // namespace

template<>
auto TokenClientTransfer<Client>::create(const TokenProfile &profile, TransferSlot &slot) -> TokenClientTransfer * {
    return new (std::nothrow) BreathingRoomTransfer(profile, slot);
}

}  // namespace ExportSync::Worker

#endif

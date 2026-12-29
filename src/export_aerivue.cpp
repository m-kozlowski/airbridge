#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "aerivue_client.h"
#include "export_import.h"
#include "hex_util.h"

namespace ExportSync::Worker {
namespace {

using Client = aircannect::AerivueClient;
using Result = aircannect::AerivueImportResult;
using CloudImport::Outcome;

struct AerivueTransfer final : TokenClientTransfer<Client> {
    using TokenClientTransfer::TokenClientTransfer;

    Work resume_request() const override {
        return batch.id.text[0] ? Work::Upload : Work::Create;
    }

    Step remote() override {
        switch (work) {
        case Work::Create: return create();
        case Work::Upload: return upload();
        case Work::Process: return process();
        case Work::Status: return status();
        default: return fail("invalid_import_step");
        }
    }

    bool accept(const Result &result) {
        using Verdict = aircannect::AerivueImportResult::Verdict;
        for (unsigned i = 0; i < batch.header.count; ++i) {
            auto &file = batch.files[i];
            auto &outcome = file.version.outcome;
            if (outcome != Outcome::Stored && outcome != Outcome::Pending) continue;
            const char *why = nullptr;
            const auto verdict = result.verdict(outcome == Outcome::Stored,
                                                batch.oximetry() ? file.remote_name().c_str() : nullptr, why);
            switch (verdict) {
            case Verdict::Confirmed: outcome = Outcome::Confirmed; break;
            case Verdict::Retry: outcome = Outcome::Retry; break;
            case Verdict::Refused:
            case Verdict::Failed:
                if (!batch.reject(file, verdict == Verdict::Refused ? Outcome::Refused : Outcome::Failed,
                                  Batch::Reason::from(why, key))) return false;
                break;
            }
        }
        batch.header.phase = Batch::Phase::Terminal;
        return true;
    }

    Step create() {
        phase("create_import");
        const auto sent = send([&] { return client.create(key, batch.id, run.operation); }, Exchange::CreateImport);
        if (sent != Step::Done) return sent;
        batch.header.phase = Batch::Phase::Receiving;
        publish("receiving");
        Log::logf(log_category(profile.id), LOG_INFO, "created id=%s day=%s files=%u\n",
                  batch.id.text, batch.header.day, unsigned(batch.header.count));
        return checkpoint(Work::Upload);
    }

    Step upload() {
        if (index == batch.header.count) {
            index = 0;
            batch.header.phase = stored ? Batch::Phase::Processing : Batch::Phase::Terminal;
            return checkpoint(stored ? Work::Process : Work::Confirm);
        }
        auto &file = batch.files[index];
        FileReader<Progress> reader(progress);
        batch.path(file, reader.path);
        reader.storage = &storage;
        reader.size = file.version.size;
        reader.start = file.version.offset;
        phase("upload", reader.path);
        const auto name = file.remote_name();
        char folder[24], digest[33];
        batch.folder(file, folder);
        if (!aircannect::hex_encode(file.version.hash.data(), file.version.hash.size(),
                                    digest, sizeof(digest), aircannect::HexCase::Lower)) return fail("hash_failed");
        const aircannect::ExportUpload payload{name.c_str(), folder, digest, file.length(), reader.read,
                                               &reader, &run.operation, &reader.offset};
        Batch::Reason refusal{};
        const auto sent = send([&] { return client.upload(key, batch.id, payload, refusal); });
        if (sent != Step::Done) return sent;
        if (refusal) {
            if (!batch.reject(file, Outcome::Refused, refusal)) return fail("allocation_failed");
        } else {
            file.version.outcome = Outcome::Stored;
            stored = true;
        }
        ++index;
        return checkpoint(Work::Upload);
    }

    Step process() {
        phase("process");
        const auto sent = send([&] { return client.process(key, batch.id, run.operation); });
        if (sent != Step::Done) return sent;
        publish("importing");
        return poll_import();
    }

    Step status() {
        phase("import_status");
        Result result;
        const auto sent = send([&] { return client.status(key, batch.id, result, run.operation); }, Exchange::Lookup);
        if (sent != Step::Done) return sent;
        switch (result.state) {
        case Result::State::Missing: return next(Work::Missing);
        case Result::State::Importing:
            publish("importing");
            return poll_import();
        case Result::State::Receiving:
            if (poll_expired(millis())) return fail("import_pending");
            batch.header.phase = Batch::Phase::Receiving;
            return check_files(true);
        case Result::State::Done:
        case Result::State::Failed:
            if (!accept(result)) return fail("allocation_failed");
            publish(result.state == Result::State::Done ? "done" : "failed");
            return checkpoint(Work::Hash);
        }
        return fail("invalid_import_reply");
    }
};

}  // namespace

template<>
auto TokenClientTransfer<Client>::create(const TokenProfile &profile, TransferSlot &slot) -> TokenClientTransfer * {
    return new (std::nothrow) AerivueTransfer(profile, slot);
}

}  // namespace ExportSync::Worker

#endif

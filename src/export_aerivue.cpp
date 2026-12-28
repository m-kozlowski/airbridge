#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "aerivue_client.h"
#include "export_import.h"
#include "hex_util.h"

namespace ExportSync::Worker {
namespace {

using Result = aircannect::AerivueImportResult;
using CloudImport::Outcome;

struct AerivueTransfer final : TokenClientTransfer<aircannect::AerivueClient> {
    using TokenClientTransfer::TokenClientTransfer;

    bool select_journal() override {
        // Resume an interrupted fresh date first. Only one selection needs
        // to be resident, even if another therapy interrupted both uploads.
        if (journal != Batch::Slot::PostTherapy) {
            if (!load_journal(Batch::Slot::PostTherapy)) return false;
            if (batch.header.count) return true;
        }
        if (!load_journal(Batch::Slot::Main)) return false;

        // A new session on the same date must reconcile the previous files
        // before selecting more. A newer date can leave that UUID untouched.
        if (scope == SyncScope::Recording && batch.header.count &&
            (batch.oximetry() || strcmp(batch.header.day, date) < 0)) {
            journal = Batch::Slot::PostTherapy;
            batch = {};
        }
        return true;
    }

    Step resume_request() override {
        return next(batch.id.text[0] ? Work::Upload : Work::Create);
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
            switch (result.verdict(outcome == Outcome::Stored,
                                   batch.oximetry() ? file.remote_name().c_str() : nullptr, why)) {
            case Verdict::Confirmed: outcome = Outcome::Confirmed; break;
            case Verdict::Retry: outcome = Outcome::Retry; break;
            case Verdict::Refused:
                if (!batch.reject(file, Outcome::Refused, why, key)) return false;
                break;
            case Verdict::Failed:
                if (!batch.reject(file, Outcome::Failed, why, key)) return false;
                break;
            }
        }
        batch.header.phase = Batch::Phase::Terminal;
        return true;
    }

    Step create() {
        phase("create_import");
        if (!send([&] { return client.create(key, batch.id, run.operation); })) return Step::Failed;
        batch.header.phase = Batch::Phase::Receiving;
        publish("receiving");
        Log::logf(CAT_EXPORT, LOG_INFO, "[AERIVUE] created id=%s day=%s files=%u\n",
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
        const char *refusal = nullptr;
        if (!send([&] { return client.upload(key, batch.id, payload, refusal); }))
            return client.upload_active() ? Step::Next : Step::Failed;
        if (refusal) {
            if (!batch.reject(file, Outcome::Refused, refusal, key)) return fail("allocation_failed");
        } else {
            file.version.outcome = Outcome::Stored;
            stored = true;
        }
        ++index;
        return checkpoint(Work::Upload);
    }

    Step process() {
        phase("process");
        if (!send([&] { return client.process(key, batch.id, run.operation); })) return Step::Failed;
        if (!poll_started) poll_started = millis();
        publish("importing");
        return next(Work::Wait);
    }

    Step status() {
        phase("import_status");
        Result result;
        if (!send([&] { return client.status(key, batch.id, result, run.operation); }, true)) return Step::Failed;
        switch (result.state) {
        case Result::State::Missing: return next(Work::Missing);
        case Result::State::Importing:
            if (!poll_started) poll_started = millis();
            publish("importing");
            if (millis() - poll_started >= 60000) return fail("import_pending");
            return next(Work::Wait);
        case Result::State::Receiving:
            if (poll_started && millis() - poll_started >= 60000) return fail("import_pending");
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

bool start_aerivue(const TokenProfile &profile, TransferSlot &slot) {
    return start_token_transfer(profile, slot, new (std::nothrow) AerivueTransfer(profile, slot));
}

}  // namespace ExportSync::Worker

#endif

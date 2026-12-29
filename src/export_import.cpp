#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "export_import.h"

#include "air10_clock.h"
#include "build_info.h"
#include "oxi_ble.h"

namespace ExportSync::Worker {
namespace {
using CloudImport::Batch;
using CloudImport::File;
using CloudImport::Outcome;
using CloudImport::Refusal;
using Key = TokenTransfer::Key;

const char *snapshot_key(const TokenProfile &profile, Key &out, uint32_t revision) {
    Config::Guard guard;
    const auto &key = Config::get().*profile.key;
    if (revision != Config::revision(profile.section)) return "configuration_changed";
    if (key.isEmpty()) return "credentials_missing";
    if (key.length() >= sizeof(out)) return "configuration_too_long";
    copy_text(out, sizeof(out), key.c_str());
    return nullptr;
}

void verified(const TokenProfile &profile, const aircannect::ExportAccount &account, uint32_t revision) {
    auto &state = *profile.state;
    if (!state.verified || state.account.owner.fingerprint != account.fingerprint ||
        state.verified_revision != revision) {
        state.premium(0, false);
        state.account = {{account}, profile.id, profile.bundled};
        state.verified_revision = revision;
        state.verified = true;
        auto &changes = ExportRecords::changes_for(profile.id);
        changes.mark_all();
        changes.mark_supplement();
    }
}

void record_backoff(const TokenProfile &profile, aircannect::CloudImportClient &client, uint32_t revision) {
    profile.state.retry_after(revision, client.retry_after_ms());
    if (!strcmp(client.last_error(), "http_401") || !strcmp(client.last_error(), "http_403"))
        profile.state->verified = false;
}

bool root_changed(const CloudImport::Account &account, const char *name, const CloudImport::Digest &hash, bool &changed) {
    CloudImport::Digest prior{};
    const auto path = account.directory() + "/" + name + ".done";
    const auto result = OxiExport::read(storage, path, prior);
    if (result == OxiExport::Read::Error) return false;
    changed |= result == OxiExport::Read::Missing || prior != hash;
    return true;
}

}  // namespace

void TokenState::premium(uint32_t selection, bool required) {
    limited_selection = selection;
    if (status.oximetry_requires_premium == required) return;
    portENTER_CRITICAL(&mux);
    status.oximetry_requires_premium = required;
    portEXIT_CRITICAL(&mux);
    publish_change();
}

uint32_t TokenOwner::request_wait(uint32_t now) {
    // At most 120 requests in a burst, then 4800 per hour.
    constexpr uint32_t interval = 750, burst = 120 * interval;
    debt_ms -= std::min(debt_ms, uint32_t(now - last_call_ms));
    last_call_ms = now;
    if (debt_ms >= burst) return debt_ms - burst + 1;
    debt_ms += interval;
    return 0;
}

Step TokenCheck::check(aircannect::CloudImportClient &client) {
    Key key;
    auto *failure = snapshot_key(profile, key, run.config_revision);
    if (!failure && !profile.bundled && profile.state.request_wait(millis())) failure = "rate_limited";
    if (!failure && !aircannect::TlsMemory::status().installed) failure = "tls_allocator_install";
    if (failure) {
        copy_text(error, sizeof(error), failure);
        return Step::Failed;
    }
    aircannect::ExportAccount account;
    if (!client.check_account(key, account, &run.operation)) {
        record_backoff(profile, client, run.config_revision);
        copy_text(error, sizeof(error), client.last_error());
        return Step::Failed;
    }
    if (run_aborted(&run)) return Step::Failed;
    verified(profile, account, run.config_revision);
    profile.state->premium(0, false);
    if (profile.state->retry.blocked) reset_token_retry(*profile.state, run.config_revision);
    return Step::Done;
}

void reset_token_retry(TokenState &state, uint32_t revision) {
    auto &retry = state.retry;
    const auto mount = SdStorage::mount_revision();
    if (retry.config_revision != revision || retry.mount != mount) {
        state.failed = {};
        state.oximetry = {};
        portENTER_CRITICAL(&state.mux);
        static_cast<ImportStatus &>(state.status) = {};
        portEXIT_CRITICAL(&state.mux);
    }
    retry = {};
    retry.config_revision = revision;
    retry.mount = mount;
    set_import_retry(state);
}

bool RecordingSelection::load(const TokenProfile &profile) {
    Config::Guard guard;
    const auto &cfg = Config::get();
    prefer_bin = cfg.*profile.prefer_bin;
    const auto &selected = cfg.*profile.source;
    if (selected.length() >= sizeof(source)) return false;
    copy_text(source, sizeof(source), selected.c_str());
    return true;
}

uint32_t RecordingSelection::policy() const {
    return OxiExport::Plan::selection_key(source, "", "", prefer_bin, OxiBle::recordings_revision());
}

bool RecordingSelection::walk(const CloudImport::Account &account, RunContext &run, bool count,
                            OxiExport::Plan::Cursor &cursor, const OxiExport::Plan::Visit &visit,
                            uint32_t &next, bool &ready, const OxiExport::Plan::Staged &staged) const {
    if (!*source) return true;
    time_t due = 0;
    const auto policy = OxiBle::recordings_revision();
    const auto ok = OxiExport::Plan::walk(storage, account.directory(), source, "", "", count, visit,
        [&] { return stop_recording_walk(run, policy); }, OxiBle::recordings_enabled,
        time(nullptr), due, ready, prefer_bin, policy, nullptr, &cursor, &run.budget, staged, run.history.first);
    if (ok) next = static_cast<uint32_t>(due);
    return ok;
}

namespace {
bool offset_date(const char *date, int days, char (&out)[9]) {
    const auto n = strtoul(date, nullptr, 10);
    if (!n || !TherapyDate(date).valid()) return false;
    const auto epoch = Air10Clock::civil_epoch_day(n / 10000, n / 100 % 100, n % 100);
    const time_t civil = int64_t(epoch + days) * 86400;
    tm value{};
    return gmtime_r(&civil, &value) && strftime(out, sizeof(out), "%Y%m%d", &value) == 8;
}

bool starts_at_noon(const EdfCatalog::Entry &entry) {
    return !strncmp(entry.therapy_day, entry.file_prefix, 8) && !strcmp(entry.file_prefix + 8, "_120000");
}
}  // namespace

bool TokenProfile::day(const EdfCatalog::Entry &entry, char (&date)[9]) const {
    // Keep the continuation with the preceding morning even after a
    // restart. Each receipt still belongs to the original file prefix.
    if (bundled && starts_at_noon(entry)) return offset_date(entry.therapy_day, -1, date);
    memcpy(date, entry.therapy_day, sizeof(date));
    return true;
}

void SessionBundle::add(uint16_t position, bool changed) {
    static_assert(Limit + 2 <= 16);
    if (changed) pending |= 1u << used;
    positions[used++] = position;
}

unsigned SessionBundle::take(uint16_t *out) {
    // Keep the split stable as receipts arrive. Leave at least two
    // neighbours in the tail, even when only the last one changed.
    const unsigned n = used == Limit + 1 ? Limit - 1 : std::min<unsigned>(used, Limit);
    const bool needed = pending & ((1u << n) - 1);
    if (needed && out) std::copy_n(positions, n, out);
    pending >>= n;
    used -= n;
    std::move(positions + n, positions + n + used, positions);
    return needed ? n : 0;
}

bool TokenInventory::configure() {
    if (!profile.state->verified || profile.state->verified_revision != total.config_revision) return false;
    if (const auto *error = profile.state->account.bind(storage)) {
        fail(error);
        return false;
    }
    account = profile.state->account.key();
    if (profile.state->limited_selection != total.selection_revision)
        profile.state->premium(0, false);
    return selection.load(profile);
}

Receipt TokenInventory::inspect(const EdfCatalog::Entry &entry, SdStorage::Reader &observations) {
    CloudImport::Receipt saved{};
    if (const auto *why = saved.read(storage, profile.state->account, entry, monthly_rows(), observations)) {
        fail(strcmp(why, "catalog_not_ready") ? why : nullptr);
        return Receipt::Unknown;
    }
    if (saved.complete()) return Receipt::Complete;
    if (profile.bundled) {
        if (!saved.present) return Receipt::Ignored;
        if (recordings_ready) total.files += Batch::BundleFiles;
        return Receipt::Partial;
    }
    if (!saved.present) return Receipt::Recording;
    if (recordings_ready) total.files += __builtin_popcount(saved.present & ~saved.sent);
    return Receipt::Partial;
}

void TokenInventory::release() {
    if (std::holds_alternative<Rows>(work)) work.emplace<Batches>();
}

// Each submission carries its own common files, even when the
// recording count requires splitting an unusually fragmented date.
bool TokenInventory::Batches::add(const char *day, const TokenProfile &profile, bool pending) {
    const TherapyDate date(day);
    if (!date.valid() || date.month > UINT16_MAX) return false;
    auto i = used;
    while (i && rows[i - 1].key != date.month) --i;
    if (!i) {
        if (!push({uint16_t(date.month), {}})) return false;
        i = used;
    }
    auto &d = rows[i - 1].days[date.day - 1];
    if (!profile.bundled) {
        if (!d.sessions) ++count;
        if (++d.sessions == Batch::Sessions) d.sessions = 0;
    } else {
        if (d.sessions <= SessionBundle::Limit) ++d.sessions;
        if (pending && !d.pending) ++count;
        if (pending && d.pending < 2) ++d.pending;
    }
    return true;
}

unsigned TokenInventory::count_fragments(const char *day, EdfCatalog::DayIndex &days) {
    TokenProfile::Entries entries(nullptr, aircannect::Memory::free);
    uint32_t count = 0;
    if (!storage.run([&](fs::FS &) {
            return profile.snapshot_day(day, total.catalog_generation, days, entries, count);
        }))
        return 0;
    SessionBundle group;
    unsigned requests = 0;
    for (uint32_t i = 0; i < count; ++i) {
        const auto receipt = at(entries.get()[i].ordinal);
        if (receipt != Receipt::Complete && receipt != Receipt::Partial) continue;
        group.add(i, receipt == Receipt::Partial);
        if (group.full() && group.take()) ++requests;
    }
    while (group.used)
        if (group.take()) ++requests;
    return requests;
}

bool TokenInventory::count_days(LocalBudget &budget) {
    if (uploads < 2) return true;
    auto &batches = std::get<Batches>(work);
    EdfCatalog::Status catalog;
    EdfCatalog::get_status(catalog);
    const auto end = std::min(catalog.entries, date_index + budget.left);
    const auto include = [&](uint32_t i, const EdfCatalog::Entry &entry) {
        const auto receipt = at(i);
        const bool pending = receipt == Receipt::Recording || receipt == Receipt::Partial;
        if (!pending && !(profile.bundled && receipt == Receipt::Complete)) return true;
        char day[9];
        return profile.day(entry, day) && batches.add(day, profile, pending);
    };
    if (date_index < end && !EdfCatalog::visit_loaded(total.catalog_generation, include, date_index, end)) {
        fail("catalog_read");
        return false;
    }
    budget.left -= end - date_index;
    date_index = end;
    if (date_index < catalog.entries) {
        budget.more = true;
        return false;
    }
    // Only a fragmented date with multiple changes can need more
    // than one set of roots. Use the same order as the transfer.
    EdfCatalog::DayIndex days;
    while (profile.bundled && batches.used) {
        auto &month = batches.rows[batches.used - 1];
        for (unsigned i = 0; i < 31; ++i) {
            auto &d = month.days[i];
            if (d.pending < 2 || d.sessions <= SessionBundle::Limit) continue;
            if (!budget.take()) return false;
            char day[9];
            const auto base = MonthMask{month.key, 0}.base();
            snprintf(day, sizeof(day), "%08lu", (unsigned long)(base + i + 1));
            const auto requests = count_fragments(day, days);
            if (!requests) {
                fail("catalog_read");
                return false;
            }
            batches.count += requests - 1;
            d.pending = 0;
        }
        --batches.used;
    }
    uploads = batches.count;
    return true;
}

bool TokenInventory::count_roots(RunContext &run, Roots &roots) {
    // STR can be rewritten at the same size within one FAT timestamp.
    // With pending dates all present roots already travel with each import.
    for (; roots.index < RecordingFiles::RootCount; ++roots.index) {
        if (!profile.include_root(roots.index)) continue;
        if (!run.budget.take()) return false;
        const auto *path = RecordingFiles::Roots[roots.index];
        SdStorage::Reader reader;
        if (!reader.open(storage, path)) {
            if (reader.missing()) continue;
            fail("local_open");
            return false;
        }
        if (!uploads && !roots.changed) {
            if (!roots.hash.offset) roots.hash.start();
            uint8_t digest[16];
            TransferProgress progress{};
            const auto *error = roots.hash.read(reader, path + 1, run.operation, progress, &run.budget, digest);
            if (error) {
                if (*error) fail(error);
                return false;
            }
            roots.hash.offset = 0;
            CloudImport::Digest hash;
            memcpy(hash.data(), digest, sizeof(digest));
            if (!root_changed(profile.state->account, path + 1, hash, roots.changed)) {
                fail("receipt_read");
                return false;
            }
        }
        ++roots.present;
    }
    total.files += (uploads ? uploads : unsigned(roots.changed)) * roots.present;
    return true;
}

void TokenInventory::finish(RunContext &run, int &) {
    if (std::holds_alternative<Batches>(work)) {
        if (!count_days(run.budget)) return;
        work.emplace<Roots>();
    }
    if (auto *roots = std::get_if<Roots>(&work)) {
        if (recordings_ready && !count_roots(run, *roots)) return;
        work.emplace<OxiExport::Plan::Cursor>();
    }
    run.sd_phase = "oximetry";
    bool ready = true;
    auto pending = [&](const auto &) {
        ++supplement_files;
        return OxiExport::Plan::VisitResult::Confirmed;
    };
    if (!reuse_supplement && !selection.walk(profile.state->account, run, true,
            std::get<OxiExport::Plan::Cursor>(work), pending, deadline, ready)) {
        if (!run.budget.more) fail(ready ? "oximetry_inventory" : "catalog_not_ready");
        return;
    }
    total.files += supplement_files;
}

namespace {

uint32_t firmware_id() {
    const auto *version = airbridge_version();
    const auto id = crc32_ieee(reinterpret_cast<const uint8_t *>(version), strlen(version));
    return id ? id : 1;
}

constexpr uint32_t PollMs = 2000;
constexpr uint32_t ImportTimeoutMs = 60000;

}  // namespace

void TokenTransfer::backoff() {
    record_backoff(profile, api(), run.config_revision);
}

bool TokenTransfer::need_rows() {
    if (rows) return true;
    void *memory = aircannect::Memory::alloc_large(sizeof(Rows), false);
    if (!memory) return false;
    rows.reset(new (memory) Rows);
    return true;
}

bool TokenTransfer::pause(bool suspended) {
    rows.reset();
    entries.reset();
    // An ordinary storage turn retains the list. When another job takes
    // over before the first POST, park just the selection in the existing
    // journal. The live cursor keeps the hash and its exact byte offset.
    if (!suspended || !storage.valid() || !batch.files || !batch.header.count) return true;
    if (work == Work::Day || work == Work::Oximetry || (work == Work::Hash && !recovering)) {
        batch.header.phase = Batch::Phase::Preparing;
        return batch.save(storage, account, journal);
    }
    // A source changed during final verification. Preserve the skipped
    // file before dropping the list or a reload would confirm it.
    if (work != Work::Save && batch.terminal() && changed) {
        if (!batch.save(storage, account, journal)) return false;
        changed = false;
    }
    return true;
}

size_t TokenTransfer::retained_file_bytes() const {
    return batch.retained_bytes();
}

void TokenTransfer::release_buffers() {
    rows.reset();
    cursor.park();
    // A server wait only needs the cursor. The exact files and
    // previous replies are already in the journal at these boundaries.
    if (!api().upload_active() && (work == Work::Status || work == Work::Create ||
        work == Work::Process || work == Work::Upload || work == Work::Wait ||
        batch.header.phase == Batch::Phase::Preparing ||
        (work != Work::Save && batch.terminal() && !changed))) {
        batch.sessions.reset();
        batch.files.reset();
        batch.reasons.reset();
    }
}

Step TokenTransfer::fail(const char *why) {
    copy_text(error, sizeof(error), why);
    return Step::Failed;
}

void TokenTransfer::phase(const char *name, const char *file) {
    progress.phase = name;
    copy_text(progress.file, sizeof(progress.file), file);
    check_export_progress(run);
}

void TokenTransfer::publish(const char *state) {
    auto &status = profile.state->status;
    portENTER_CRITICAL(&profile.state.mux);
    copy_text(status.current_day, sizeof(status.current_day), batch.header.day);
    copy_text(status.import_uuid, sizeof(status.import_uuid), batch.id.text);
    copy_text(status.import_status, sizeof(status.import_status), state);
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
}

Step TokenTransfer::checkpoint(Work phase) {
    after_save = phase;
    return next(Work::Save);
}

Step TokenTransfer::start_plan() {
    if (scope == SyncScope::Supplement) return next(Work::Oximetry);
    if (scope == SyncScope::Recording) return next(Work::Day);
    return next(Work::Catalog);
}

bool TokenTransfer::load_journal(Batch::Slot slot) {
    journal = slot;
    if (!batch.load(storage, account, journal)) return false;
    // A restart lost the partial hash. Preparing cannot have issued a POST.
    if (batch.header.phase == Batch::Phase::Preparing) batch = {};
    return true;
}

bool TokenTransfer::select_journal() {
    // Both uploads can survive a restart. Reuse one file list and finish
    // the post-therapy journal before returning to history.
    if (journal != Batch::Slot::PostTherapy) {
        if (!load_journal(Batch::Slot::PostTherapy)) return false;
        if (batch.header.count) return true;
    }
    if (!load_journal(Batch::Slot::Main)) return false;

    // Another session on the same date must reconcile the existing batch.
    if (scope == SyncScope::Recording && batch.header.count &&
        (batch.oximetry() || strcmp(batch.header.day, date) < 0)) {
        journal = Batch::Slot::PostTherapy;
        batch = {};
    }
    return true;
}

Step TokenTransfer::recover() {
    phase("existing_import");
    if (const auto *error = account.bind(storage)) return fail(error);
    if (!select_journal()) return fail("journal_read");
    if (!batch.header.count) return start_plan();
    // Finish an interrupted post-therapy upload before reusing its
    // journal for the next therapy date.
    const int order = strcmp(batch.header.day, date);
    const bool previous_post = journal == Batch::Slot::PostTherapy && order < 0;
    unrelated = (scope == SyncScope::Recording &&
                 (batch.oximetry() || (order && !previous_post))) ||
                (scope == SyncScope::Supplement && !batch.oximetry());
    if (unrelated) return Step::Done;

    after_batch = Work::Recover;
    Log::logf(log_category(profile.id), LOG_INFO, "resume id=%s day=%s\n", batch.id.text, batch.header.day);
    publish("resuming");
    if (batch.terminal() || !batch.id.text[0]) return check_files(true);
    return next(Work::Status);
}

Step TokenTransfer::inventory() {
    phase("day_inventory");
    if (!remaining) {
        // All batches of the previous night have been checked. A single
        // recording request instead clears its retry state in finish().
        if (confirmed_batch_day[0]) {
            profile.state->retry.attempt = 0;
            confirmed_batch_day[0] = 0;
        }
        rows.reset();
        if (month < pending.used) {
            pending.take(month, date);
            return next(Work::Day);
        }
        pending = {};
        if (sent_day) return next(Work::Oximetry);
        root_only = true;
        return next(Work::Day);
    }
    SdStorage::Reader observations;
    CatalogWindow window;
    if (!window.tail(request.history, catalog_generation, remaining, run.budget))
        return fail("catalog_read");
    while (remaining && run.budget.take() && !run_aborted(&run)) {
        const auto ordinal = --remaining;
        if (!window.includes(ordinal)) continue;
        EdfCatalog::Entry entry{};
        if (!storage.run([&](fs::FS &) { return EdfCatalog::read(ordinal, entry); })) return fail("catalog_read");
        if (!entry.recording_ready()) continue;
        if (!need_rows()) return fail("allocation_failed");
        CloudImport::Receipt saved{};
        if (const auto *why = saved.read(storage, account, entry, *rows, observations)) return fail(why);
        if (saved.complete() || (profile.bundled && !saved.present)) continue;
        char group[9];
        if (!profile.day(entry, group)) return fail("invalid_import_day");
        // A recovered journal can cover only part of a fragmented night.
        if (confirmed_batch_day[0] && !strcmp(group, confirmed_batch_day)) confirmed_batch_day[0] = 0;
        pending.insert(group, true);
        if (pending.incomplete) return fail("day_inventory_alloc");
    }
    return Step::Next;
}

bool TokenTransfer::roots() {
    // The first fresh selection replaces the recovered import's
    // warnings. The recorder may already have rewritten STR.
    if (!sent_day) {
        refused_roots = 0;
        root_reason[0] = 0;
    }
    for (unsigned i = 0; i < RecordingFiles::RootCount; ++i) {
        if (!profile.include_root(i)) continue;
        auto *file = batch.add(RecordingFiles::Roots[i] + 1);
        if (!file) return false;
        file->version.index = i;
    }
    return true;
}

bool TokenProfile::snapshot_day(const char *date, uint32_t generation, EdfCatalog::DayIndex &days,
                                Entries &entries, uint32_t &count) const {
    EdfCatalog::Entry *snapshot = nullptr;
    if (!EdfCatalog::snapshot_day(date, snapshot, count, &days)) return false;
    entries.reset(snapshot);
    if (!bundled) return true;

    char following[9];
    uint32_t n = 0;
    EdfCatalog::Entry *next_entries = nullptr;
    if (!offset_date(date, 1, following) || !EdfCatalog::snapshot_day(following, next_entries, n, &days))
        return false;
    Entries held(next_entries, aircannect::Memory::free);
    // Both the receipt ordinals and the pending group positions refer
    // to the catalog that was current when the walk started.
    EdfCatalog::Status current;
    EdfCatalog::get_status(current);
    if (!current.ready || current.generation != generation) return false;
    if (count) {
        const auto end = std::remove_if(snapshot, snapshot + count, starts_at_noon);
        count = end - snapshot;
    }
    for (unsigned i = 0; i < n; ++i) {
        if (!starts_at_noon(next_entries[i])) continue;
        const auto bytes = (count + 1) * sizeof(*snapshot);
        auto *grown = aircannect::Memory::realloc_large(snapshot, bytes, count < 32);
        if (!grown) return false;
        entries.release();
        entries.reset(snapshot = static_cast<EdfCatalog::Entry *>(grown));
        snapshot[count++] = next_entries[i];
        break;
    }
    // A very fragmented date may need more than one bounded request.
    // Send the two halves of noon together in the first one.
    if (count > 1) std::sort(snapshot, snapshot + count, [](const auto &a, const auto &b) {
        return strcmp(a.file_prefix, b.file_prefix) > 0;
    });
    return true;
}

const char *TokenTransfer::add_session(const EdfCatalog::Entry &entry, uint16_t prior) {
    if (!batch.header.count) {
        copy_text(batch.header.day, sizeof(batch.header.day), date);
        if (!roots()) return "day_inventory_alloc";
    }
    const auto wanted = profile.bundled ? Batch::BundleMask : ~prior;
    for (auto item = RecordingFiles::details(); !item.done(1); ++item.index) {
        if (!(wanted & (1u << (item.index - RecordingFiles::RootCount)))) continue;
        char name[RecordingFiles::NameSize];
        if (!item.name(entry, name)) return "invalid_filename";
        auto *file = batch.add(name);
        if (!file) return "day_inventory_alloc";
        file->version.index = item.index;
        file->version.identity = CloudImport::Receipt::identity_of(entry);
        file->version.prior = prior;
        file->version.continuation = profile.bundled && starts_at_noon(entry);
    }
    return nullptr;
}

Step TokenTransfer::plan_day() {
    phase("day_inventory");
    if (root_only) {
        if (!roots()) return fail("day_inventory_alloc");
        after_batch = Work::Oximetry;
        return check_files(false);
    }
    if (!entries && !storage.run([&](fs::FS &) {
            return profile.snapshot_day(date, catalog_generation, days, entries, count);
        }))
        return fail("catalog_read");
    SdStorage::Reader observations;
    for (; session < count && selected < Batch::Sessions && !bundle.full(); ++session) {
        if (!run.budget.take()) return Step::Next;
        const auto &entry = entries.get()[session];
        // A bundled noon continuation can select the preceding date.
        if (!request.history.includes(entry.therapy_day) || !entry.recording_ready()) continue;
        if (!need_rows()) return fail("allocation_failed");
        CloudImport::Receipt saved{};
        if (const auto *why = saved.read(storage, account, entry, *rows, observations)) {
            // A fresh close can precede its audit. Send new sessions now.
            // The next inventory rechecks previously acknowledged files.
            if (scope != SyncScope::Recording || strcmp(why, "catalog_not_ready")) return fail(why);
            if (!profile.bundled) continue;
            if (!saved.complete()) {
                char name[RecordingFiles::NameSize], path[128];
                if (!RecordingFiles::details().name(entry, name)) return fail("invalid_filename");
                RecordingFiles::path(entry.therapy_day, false, name, path, sizeof(path));
                SdStorage::Reader primary;
                if (!primary.open(storage, path)) return fail(primary.missing() ? "local_missing" : "local_open");
                if (primary.size() < Batch::MinBrp) continue;
                saved.present = Batch::BundleMask;
            }
        }
        if (profile.bundled) {
            if (saved.present) bundle.add(session, !saved.complete());
        } else if (!saved.complete()) {
            if (const auto *why = add_session(entry, saved.sent)) return fail(why);
            ++selected;
        }
    }
    rows.reset();
    if (bundle.used) {
        uint16_t positions[SessionBundle::Limit];
        const auto n = bundle.take(positions);
        for (unsigned i = 0; i < n; ++i) {
            if (positions[i] >= count) return fail("catalog_read");
            if (const auto *why = add_session(entries.get()[positions[i]], 0)) return fail(why);
        }
    }
    const bool more = session < count || bundle.used;
    after_batch = more ? Work::Day : scope == SyncScope::Recording ? Work::Done : Work::Catalog;
    entries.reset();
    if (!more) session = 0;
    selected = 0;
    if (!batch.header.count) return next(after_batch);
    sent_day = true;
    return check_files(false);
}

bool TokenTransfer::select_recordings() {
    if (!run.selecting) {
        auto &job = profile.state->retry;
        run.selection_revision = job.selection_revision = Config::selection_revision(profile.section);
        run.selecting = job.selecting = true;
        if (!selection.load(profile)) return false;
    }
    return !run.selection_changed();
}

Step TokenTransfer::recordings() {
    using Visit = OxiExport::Plan::VisitResult;
    phase("oximetry");
    if (!select_recordings()) return fail("configuration_changed");
    if (profile.state->status.oximetry_requires_premium &&
        run.selection_revision == profile.state->limited_selection) return Step::Done;
    profile.state->premium(0, false);
    bool ready = true, boundary = false, first_visit = true;
    uint32_t next_check = 0;
    // A replacement archive or a newer checkpoint can invalidate a
    // parked ordinal. Drop only the unsubmitted selection on restart.
    const auto begin = [&] {
        if (first_visit && !cursor.restored) {
            batch = {};
            oximetry = {};
        }
        first_visit = false;
    };
    const auto collect = [&](const OxiExport::Plan::Selection &f) {
        begin();
        const auto &o = f.recording;
        const auto *day = o.name + (o.live ? 5 : 0);
        auto &h = batch.header;
        if (!h.count) {
            h.policy = selection.policy();
            copy_text(h.source, sizeof(h.source), o.source);
            memcpy(h.day, day, 8);
            h.day[8] = 0;
        } else if (strcmp(o.source, h.source) || strncmp(day, h.day, 8) || profile.bundled || h.count == Batch::Recordings) {
            boundary = true;
            return Visit::Deferred;
        }
        auto *file = batch.add(o.name);
        if (!file || f.size > UINT32_MAX || f.csv_offset > UINT16_MAX) return Visit::Error;
        auto &v = file->version;
        v.offset = f.csv_offset;
        v.size = f.size;
        v.modified = f.stamp.modified;
        v.identity = f.stamp.prefix;
        return Visit::Staged;
    };
    const auto staged = [&](const auto &other) {
        if ((first_visit && !cursor.restored) || strcmp(other.source, batch.header.source)) return false;
        for (unsigned i = 0; i < batch.header.count; ++i)
            if (!strcmp(other.name, batch.files[i].name)) return true;
        return false;
    };
    const bool finished = selection.walk(account, run, false, cursor, collect, next_check, ready, staged);
    begin();
    if (run.budget.more) return Step::Next;
    if (!finished && (!boundary || !cursor.archive)) return fail(ready ? "oximetry_read" : "catalog_not_ready");
    if (!batch.header.count) return Step::Done;
    after_batch = Work::Oximetry;
    return check_files(false);
}

Step TokenTransfer::check_files(bool replay) {
    index = 0;
    recovering = replay;
    if (!replay) batch.header.firmware = firmware_id();

    // Only the live transfer saw the revision before hashing this batch.
    // A journal recovered after interruption proves no such continuity.
    reuse_edf_hash = false;
    if (!batch.oximetry() && batch.header.day[0]) {
        const auto revision = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        reuse_edf_hash = batch.terminal() && after_batch != Work::Recover && revision == edf_revision;
        edf_revision = revision;
    }

    // Keep results for work already accepted by the service. Never
    // send another file from an interrupted, superseded selection.
    if (batch.oximetry() && !batch.terminal()) {
        if (!select_recordings()) return fail("configuration_changed");
        if (batch.header.policy != selection.policy())
            return replay ? next(Work::Clear) : fail("source_changed");
    }
    changed = hashing = stored = false;
    return next(Work::Hash);
}

void TokenTransfer::warn_root(const File &file, const char *reason) {
    if (!refused_roots) {
        first_root = file.version.index;
        copy_text(root_reason, sizeof(root_reason), reason);
    }
    refused_roots |= RecordingFiles{file.version.index}.root_bit();
}

void TokenTransfer::warn(const char *reason, const File *item) {
    const bool ox = batch.oximetry();
    if (!ox && item && item->root()) return warn_root(*item, reason);
    if (!ox && !item && !batch.header.day[0]) {
        for (unsigned i = 0; i < batch.header.count; ++i) {
            const auto &file = batch.files[i];
            if (file.version.outcome == Outcome::Pending || file.version.outcome == Outcome::Failed)
                warn_root(file, reason);
        }
        return;
    }
    // The fresh plan will encounter the saved refusals again. Only
    // count ones which still belong to the requested selection.
    if (after_batch == Work::Recover) return;
    auto &dates = ox ? oximetry : cpap;
    auto &text = ox ? ox_reason : cpap_reason;
    if (!dates.count) copy_text(text, sizeof(text), reason);
    const auto *day = batch.header.day;
    if (ox && !item) {
        for (unsigned i = 0; i < batch.header.count; ++i) {
            const auto outcome = batch.files[i].version.outcome;
            if (outcome == Outcome::Pending || outcome == Outcome::Failed) dates.add(day);
        }
    } else if (ox || !dates.count || strcmp(day, last_refused)) {
        dates.add(day);
        if (!ox) copy_text(last_refused, sizeof(last_refused), day);
    }
}

Step TokenTransfer::missing(File &file, bool refresh) {
    if (hashing) return fail("source_changed");
    if (recovering && !refresh) {
        if (!batch.terminal()) return next(Work::Clear);
        // A recovery walk will select the new version from scratch
        // after committing the other files. A live walk must retry.
        file.version.outcome = after_batch == Work::Recover ? Outcome::Skipped : Outcome::Retry;
        changed = true;
        ++index;
        return Step::Next;
    }
    if (batch.oximetry()) return fail("source_changed");
    if (!file.root() && !RecordingFiles{file.version.index}.optional_crc()) return fail("local_missing");
    if (refresh) changed = true;
    const auto left = --batch.header.count - index;
    memmove(&file, &file + 1, left * sizeof(File));
    return Step::Next;
}

bool TokenTransfer::check_recording(const File &file, const char *path, bool &matches) {
    const auto &v = file.version;
    if (OxiExport::recording(batch.header.source, batch.header.day, file.name) == OxiExport::Kind::Bin) {
        uint64_t revision;
        if (!OxiExport::revision(storage, path, revision)) return false;
        matches = revision == v.identity;
        return true;
    }
    OxiExport::File f{};
    f.local = path;
    bool eligible;
    uint64_t offset = 0;
    if (!OxiExport::inspect(storage, batch.header.source, file.name, OxiExport::Kind::Csv,
                            true, f, eligible, nullptr, nullptr, &offset)) return false;
    matches = eligible && offset == v.offset && f.stamp.prefix == v.identity;
    return true;
}

Step TokenTransfer::scan_file() {
    if (index == batch.header.count) return scanned();
    auto &file = batch.files[index];
    auto &v = file.version;
    // A later therapy rewrites STR independently of this date's EDFs.
    // Keep an acknowledged copy until the final check against the card.
    const bool dated_str = recovering && !batch.terminal() && !batch.oximetry() &&
                           batch.header.day[0] && v.index == RecordingFiles::Str;
    if (dated_str && v.outcome == Outcome::Stored) {
        stored = true;
        ++index;
        return Step::Next;
    }
    if (batch.terminal() && v.outcome != Outcome::Confirmed) {
        ++index;
        return Step::Next;
    }

    char path[128];
    batch.path(file, path);
    if (reuse_edf_hash && !file.root() && !RecordingFiles{v.index}.optional_crc()) {
        phase("confirm", path);
        SdStorage::FileInfo info;
        if (!storage.run([&](fs::FS &) { return SdStorage::file_info(path, info); })) return fail("local_open");
        const auto stamp = (uint32_t(info.fdate) << 16) | info.ftime;
        if (!info.present || info.directory || info.size != v.size || stamp != v.modified)
            return missing(file);
        ++index;
        return Step::Next;
    }

    phase("hash", path);
    SdStorage::Reader reader;
    // Before an import ID is known, STR can be reselected without losing
    // the record of a possible POST. Never replace a file under a live ID.
    const bool refresh = dated_str && batch.header.phase == Batch::Phase::Planned &&
                         v.outcome == Outcome::Pending;
    if (!reader.open(storage, path, false, true))
        return reader.missing() ? missing(file, refresh) : fail("local_open");
    if (reader.size() > UINT32_MAX) return fail("file_too_large");
    const int64_t modified = batch.oximetry() ? reader.modified() : reader.fat_stamp();
    if ((recovering || batch.oximetry() || hashing) &&
        (reader.size() != v.size || modified != v.modified)) {
        if (!refresh || hashing) return missing(file);
        changed = true;
    }
    // A Breathing Room CSV is limited by the converted bytes.
    const bool converted = batch.oximetry() && profile.bundled && v.offset;
    if (!hashing) {
        v.size = reader.size();
        v.modified = modified;
        if (v.offset > v.size) return fail("source_changed");
        if (converted || file.length() <= batch.file_limit(account)) {
            // The V3 clock offset determines both the ViHealth filename and every timestamp.
            hash.start(converted ? 0 : v.offset);
            hashing = true;
        }
    }
    // An oversized file has no hash. Its refusal follows the same
    // path, size and firmware without reading the whole recording.
    CloudImport::Digest bytes{};
    if (hashing) {
        uint8_t digest[16];
        const char *why = hash.read(reader, file.remote_name().c_str(), run.operation, progress,
                                    &run.budget, digest);
        if (why) return *why ? fail(why) : Step::Next;
        hashing = false;
        memcpy(bytes.data(), digest, sizeof(digest));
        if (batch.oximetry()) {
            bool matches;
            if (!check_recording(file, path, matches)) return fail("source_read_failed");
            if (!matches) return missing(file);
        }
    }
    if (recovering && bytes == v.hash) {
        stored |= v.outcome == Outcome::Stored;
    } else {
        if (recovering && !refresh) return missing(file);
        if (refresh) changed = true;
        v.hash = bytes;
        Refusal refusal{};
        bool match;
        if (!refusal.lookup(storage, account, batch, &file, v.hash, match)) return fail("receipt_read");
        if (match) {
            v.outcome = Outcome::Skipped;
            warn(refusal.reason, &file);
        } else if (!converted && file.length() > batch.file_limit(account)) {
            if (!batch.reject(file, Outcome::Refused, {"file_too_large"})) return fail("allocation_failed");
            changed = true;
        } else if (!batch.oximetry() && file.root()) {
            if (!changed && !root_changed(account, file.name, v.hash, changed)) return fail("receipt_read");
        } else changed = true;
    }
    ++index;
    return Step::Next;
}

Step TokenTransfer::scanned() {
    index = 0;
    if (batch.terminal()) return next(Work::Confirm);
    if (recovering) {
        const auto resume = resume_request();
        return changed ? checkpoint(resume) : next(resume);
    }
    bool skip = !changed;
    unsigned pending_files = 0;
    for (unsigned i = 0; i < batch.header.count; ++i)
        pending_files += batch.files[i].version.outcome == Outcome::Pending;

    // Common files alone cannot reopen the same refused selection.
    if (!skip && pending_files && account.declined == batch.header.firmware) {
        Refusal refusal{};
        CloudImport::Digest signature;
        if (!batch.signature(signature) || !refusal.lookup(storage, account, batch, nullptr, signature, skip))
            return fail("receipt_read");
        if (skip) warn(refusal.reason, nullptr);
    }
    if (skip || !batch.header.count) return complete_batch(true);
    if (!pending_files) batch.header.phase = Batch::Phase::Terminal;
    return checkpoint(pending_files ? Work::Create : Work::Confirm);
}

Step TokenTransfer::verify_account() {
    phase("account");
    aircannect::ExportAccount result;
    if (!send([&] { return api().check_account(key, result, &run.operation); }, true)) return Step::Failed;
    if (work == Work::Missing) {
        if (account.owner.fingerprint != result.fingerprint) {
            profile.state->verified = false;
            return fail("account_changed");
        }
        return next(Work::Clear);
    }
    verified(profile, result, run.config_revision);
    account = profile.state->account;
    return next(Work::Recover);
}

bool TokenTransfer::poll_expired(uint32_t now) const {
    return polling && now - poll_started >= ImportTimeoutMs;
}

Step TokenTransfer::poll_import() {
    const uint32_t now = millis();
    if (!polling) {
        poll_started = now;
        polling = true;
    }
    return poll_expired(now) ? fail("import_pending") : next(Work::Wait);
}

Step TokenTransfer::wait_status() {
    work = Work::Status;
    wait_ms = PollMs;
    return Step::Paused;
}

Step TokenTransfer::confirm() {
    phase("confirm");
    if (index == batch.header.count) return next(Work::Clear);
    // SD can change hands between the last check and a receipt. Repeat
    // verification of session files at most once, before writing receipts.
    if (!batch.oximetry() && batch.header.day[0]) {
        const auto revision = SdStorage::files_revision(SdStorage::FileScope::SessionFiles);
        if (revision != edf_revision) {
            if (index || !reuse_edf_hash) return fail("source_changed");
            edf_revision = revision;
            reuse_edf_hash = false;
            while (index < batch.header.count && batch.files[index].root()) ++index;
            return next(Work::Hash);
        }
    }

    const auto &file = batch.files[index];
    const auto &v = file.version;
    const auto outcome = v.outcome;
    if (outcome == Outcome::Refused || (outcome == Outcome::Failed && !refused_batch)) {
        const auto *item = outcome == Outcome::Refused ? &file : nullptr;
        Refusal refusal{};
        refusal.firmware = batch.header.firmware;
        refusal.size = item ? v.size : 0;
        if (item) refusal.digest = v.hash;
        else if (!batch.signature(refusal.digest)) return fail("hash_failed");
        copy_text(refusal.reason, sizeof(refusal.reason), batch.reasons[v.reason - 1].text);
        if (!refusal.save(storage, account, batch, item)) return fail("receipt_write");
        refused_batch |= !item;
        warn(refusal.reason, item);
    } else if (outcome == Outcome::Retry) incomplete = true;
    else if (outcome == Outcome::Confirmed) {
        if (batch.oximetry()) {
            const auto path = account.directory() + "/ox/" + batch.header.source + "/" + batch.header.day +
                              "/" + file.name + ".done";
            const OxiExport::File::Stamp stamp{v.size, v.modified, v.identity, 0};
            if (!OxiExport::save(storage, path, stamp)) return fail("receipt_write");
        } else if (file.root()) {
            const auto path = account.directory() + "/" + file.name + ".done";
            if (!OxiExport::save(storage, path, v.hash)) return fail("receipt_write");
        }
    }
    if (!batch.oximetry() && !file.root() &&
        (index + 1 == batch.header.count || strncmp(file.name, batch.files[index+1].name, 15))) {
        CloudImport::Receipt receipt{};
        if (!receipt.confirm(storage, account, batch, index)) return fail("receipt_write");
    }
    ++index;
    return Step::Next;
}

uint32_t TokenTransfer::count_results(bool skipped) {
    if (!batch.oximetry()) checked_roots = true;
    uint32_t uploaded = 0, ignored = 0;
    uint64_t bytes = 0;
    for (unsigned i = 0; i < batch.header.count; ++i) {
        const auto &file = batch.files[i];
        if (skipped || file.version.outcome == Outcome::Skipped) ++ignored;
        else if (file.version.outcome == Outcome::Confirmed) {
            ++uploaded;
            bytes += batch.group.csv_bytes ? batch.group.csv_bytes : file.length();
        }
    }
    auto &status = profile.state->status;
    portENTER_CRITICAL(&profile.state.mux);
    status.files_seen += batch.header.count;
    status.files_skipped += ignored;
    status.files_uploaded += uploaded;
    status.bytes_uploaded += bytes;
    portEXIT_CRITICAL(&profile.state.mux);
    publish_change();
    return uploaded;
}

Step TokenTransfer::complete_batch(bool skipped) {
    const bool settled = !skipped && batch.terminal();
    const auto confirmed = (skipped || settled) ? count_results(skipped) : 0;
    if (cursor.staging) {
        cursor.staging = false;
        for (unsigned i = 0; i < batch.header.count; ++i) {
            if (batch.files[i].version.outcome == Outcome::Confirmed) continue;
            OxiExport::Day day{};
            strcpy(day.source, batch.header.source);
            day.date = strtoul(batch.header.day, nullptr, 10);
            cursor.checkpoint->keep(day);
            break;
        }
    }
    // Finish the receipts and close the journal before stopping. A
    // recovery must not submit the same selection again in this run.
    if (incomplete) return fail("import_result_incomplete");
    if (settled) {
        // The journal and its receipts are settled. A retry of the next
        // import will start here, without replaying earlier imports.
        run.progress->watch.rebase();
        progress.checkpoint_step = 0;
    }
    if (profile.state->retry.attempt && batch.header.day[0] && !batch.oximetry()) {
        if (confirmed && confirmed == batch.header.count && strcmp(batch.header.day, last_refused))
            memcpy(confirmed_batch_day, batch.header.day, sizeof(confirmed_batch_day));
        else confirmed_batch_day[0] = 0;
    }
    clear_request();
    batch = {};
    index = 0;
    polling = false;
    refused_batch = false;
    if (after_batch == Work::Recover) {
        // A restart may have interrupted both the fresh date and its predecessor.
        if (journal == Batch::Slot::PostTherapy && scope != SyncScope::Recording)
            return next(Work::Recover);
        return start_plan();
    }
    return next(after_batch);
}

Step TokenTransfer::step() {
    const auto previous = work;
    const auto file = index;
    const auto result = advance();
    // Polling an unchanged import and waiting for SD do not advance the
    // cursor. Within a file the reader reports the actual byte offset.
    if (result == Step::Next && work != Work::Wait &&
        (work != previous || index != file || run.budget.more)) {
        ++progress.checkpoint_step;
        progress.checkpoint_units = 0;
    }
    return result;
}

Step TokenTransfer::advance() {
    progress.waiting_sd = false;
    error[0] = 0;
    if (batch.oximetry() && (work == Work::Create || work == Work::Upload || work == Work::Process) &&
        batch.header.policy != selection.policy()) return fail("source_changed");
    if (batch.header.count && !batch.files) {
        const auto expected = batch.id;
        const auto expected_phase = batch.header.phase;
        if (!batch.load(storage, account, journal) || !batch.header.count || batch.header.phase != expected_phase ||
            strcmp(batch.id.text, expected.text)) return fail("journal_read");
        if (expected_phase == Batch::Phase::Preparing) batch.header.phase = Batch::Phase::Planned;
    }
    throttled = false;
    if (work == Work::Upload) {
        while (index < batch.header.count && batch.files[index].version.outcome != Outcome::Pending)
            ++index;
        if (index == batch.header.count) return remote();
    }
    if (work == Work::Account || work == Work::Missing || work == Work::Create ||
        work == Work::Status || work == Work::Process || (work == Work::Upload && !api().upload_active())) {
        if (!profile.bundled && (wait_ms = profile.state.request_wait(millis()))) {
            throttled = true;
            return Step::Paused;
        }
    }
    switch (work) {
    case Work::Account:
    case Work::Missing: return verify_account();
    case Work::Recover: return recover();
    case Work::Catalog: return inventory();
    case Work::Day: return plan_day();
    case Work::Oximetry: return recordings();
    case Work::Hash: return scan_file();
    case Work::Create:
    case Work::Upload:
    case Work::Process:
    case Work::Status: return remote();
    case Work::Wait: return wait_status();
    case Work::Save:
        if (!batch.save(storage, account, journal)) return fail("journal_write");
        if (after_save == Work::Hash) return check_files(true);
        return next(after_save);
    case Work::Confirm: return confirm();
    case Work::Clear:
        if (!Batch{}.save(storage, account, journal)) return fail("journal_remove");
        return complete_batch();
    case Work::Done: return Step::Done;
    }
    return Step::Failed;
}

void TokenTransfer::warnings(bool ox) {
    auto &dates = ox ? profile.state->oximetry : profile.state->failed;
    auto &pass = ox ? oximetry : cpap;
    auto &text = ox ? ox_reason : cpap_reason;
    char observed[9];
    memcpy(observed, pass.first, sizeof(observed));
    const bool observed_failure = pass.count;
    dates.replace(pass, request, date);
    auto &status = profile.state->status;
    portENTER_CRITICAL(&profile.state.mux);
    auto &reason = ox ? status.failed_oximetry_reason : status.failed_reason;
    auto &first_day = ox ? status.first_failed_oximetry_day : status.first_failed_day;
    auto &total = ox ? status.failed_oximetry_files : status.failed_days;
    // A successful single-day retry can retire the first refusal.
    // Never attach that reason to the next date.
    if (!dates.count || strcmp(first_day, dates.first)) reason[0] = 0;
    if (observed_failure && !strcmp(observed, dates.first)) copy_text(reason, sizeof(reason), text);
    dates.publish(total, first_day);
    portEXIT_CRITICAL(&profile.state.mux);
}

bool TokenTransfer::finish(bool success) {
    run.transfer_progress = nullptr;
    request_target_count(profile.id);
    const auto &engine = *engine_adapter(profile.id);
    if (run_interrupted(run)) {
        engine.set_state(State::Idle);
        return false;
    }
    if (!success) {
        ImportFailure failure{*error ? error : "import_result_incomplete", &progress,
                              batch.header.day, batch.id.text, api().last_request()};
        // Recover an uncertain submission from its journal before a normal backoff.
        if (lost_reply || !strcmp(error, "response_header_failed") ||
            !strcmp(error, "response_incomplete") || !strcmp(error, "http_404"))
            failure.recheck_ms = PollMs;
        fail_import(profile.id, *profile.state, failure);
        return false;
    }
    auto &status = profile.state->status;
    if (unrelated || (request.recordings_deferred && !status.files_seen)) {
        reset_token_retry(*profile.state, run.config_revision);
        engine.set_state(State::Idle);
        return true;
    }
    if (scope != SyncScope::Recording) warnings(true);
    if (scope != SyncScope::Supplement) warnings(false);

    const auto now = static_cast<uint32_t>(time(nullptr));
    portENTER_CRITICAL(&profile.state.mux);
    if (checked_roots) {
        status.failed_root_files = __builtin_popcount(refused_roots);
        copy_text(status.first_failed_root, sizeof(status.first_failed_root),
                  refused_roots ? RecordingFiles::Roots[first_root] + 1 : "");
        copy_text(status.failed_root_reason, sizeof(status.failed_root_reason), root_reason);
    }
    status.current_day[0] = 0;
    status.last_sync_epoch = now;
    status.last_error[0] = 0;
    capture_run_outcome(status.last_run, status, true, now);
    portEXIT_CRITICAL(&profile.state.mux);
    reset_token_retry(*profile.state, run.config_revision);
    engine.set_state(State::Idle);
    return true;
}

bool start_token_transfer(const TokenProfile &profile, TransferSlot &slot, TokenTransfer *transfer) {
    const auto &request = slot.request;
    auto &run = slot.context;
    auto &retry = profile.state->retry;
    if (request.kind != RequestKind::Retry || retry.config_revision != run.config_revision)
        reset_token_retry(*profile.state, run.config_revision);
    log_import_retry(profile.id, request.kind, retry);
    retry.supplement = request.scope() == SyncScope::Supplement;
    retry.window = request.window;
    retry.selecting = retry.deferred = false;
    // A retry carries only the date. Resolve the noon prefix while we still have it.
    const bool valid_day = profile.day(request.entry, retry.therapy_day);
    set_import_retry(*profile.state);
    auto &status = profile.state->status;
    portENTER_CRITICAL(&profile.state.mux);
    status.start_transfer();
    status.import_uuid[0] = status.import_status[0] = 0;
    portEXIT_CRITICAL(&profile.state.mux);
    engine_adapter(profile.id)->set_state(State::Working);

    const char *error = transfer ? snapshot_key(profile, transfer->key, run.config_revision) : "allocation_failed";
    if (!valid_day) error = "invalid_import_day";
    if (!error && !aircannect::TlsMemory::status().installed) error = "tls_allocator_install";
    if (!error) {
        EdfCatalog::Status catalog;
        EdfCatalog::get_status(catalog);
        if (!catalog.ready) error = "catalog_not_ready";
        transfer->catalog_generation = catalog.generation;
        transfer->remaining = catalog.entries;
    }
    if (error) {
        run.transfer_progress = nullptr;
        delete transfer;
        fail_import(profile.id, *profile.state, {error});
        return false;
    }
    memcpy(transfer->date, retry.therapy_day, sizeof(transfer->date));
    if (profile.state->verified && profile.state->verified_revision == run.config_revision) {
        transfer->account = profile.state->account;
        transfer->work = TokenTransfer::Work::Recover;
    }
    run.operation.started_ms = run.operation.last_progress_ms = millis();
    run.operation.timeout_ms = OPERATION_IDLE_TIMEOUT_MS;
    run.operation.timeout_policy = BackgroundOperationTimeoutPolicy::NoProgress;
    run.operation.should_abort = run_aborted;
    run.operation.ctx = &run;
    slot.cursor.reset(transfer);
    return true;
}

}  // namespace ExportSync::Worker

#endif

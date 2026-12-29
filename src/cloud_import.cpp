#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "cloud_import.h"
#include "crc.h"
#include "edf_session_name.h"
#include "edf_source_observations.h"
#include "export_log.h"
#include "oxi_export.h"

namespace CloudImport {

std::string Account::directory() const {
    char path[32];
    ExportSync::account_directory(destination, key(), path, sizeof(path));
    return path;
}

const char *Account::bind(const Session &sd) {
    Binding previous{};
    const auto path = directory() + "/owner";
    const auto state = OxiExport::read(sd, path, previous);
    if (state == OxiExport::Read::Missing) {
        declined = 0;
        return OxiExport::save(sd, path, static_cast<const Binding &>(*this)) ? nullptr : "receipt_write";
    }
    if (state != OxiExport::Read::Ok) return "receipt_read";
    if (previous.owner.fingerprint != owner.fingerprint) return "account_changed";
    declined = previous.declined;
    return nullptr;
}

bool Account::mark_refusals(const Session &sd, uint32_t firmware) {
    if (declined == firmware) return true;
    if (!OxiExport::save(sd, directory() + "/owner", Binding{owner, firmware})) return false;
    declined = firmware;
    return true;
}

std::string File::remote_name() const {
    return strlen(name) == 18 && !strcmp(name + 14, ".bin") ? std::string(name, 14) : name;
}

File *Batch::add(const char *name) {
    const unsigned limit = oximetry() ? Recordings : Limit;
    if (strlen(name) >= sizeof(File::name) || header.count >= limit) return nullptr;
    if (header.count == capacity) {
        const unsigned n = std::min(capacity + (oximetry() ? 4u : RecordingFiles::PerSession +
                                                (capacity ? 0u : RecordingFiles::RootCount)), limit);
        auto *buf = aircannect::Memory::realloc_large(files.get(), n * sizeof(File), false);
        if (!buf) return nullptr;
        files.release();
        files.reset(static_cast<File *>(buf));
        capacity = n;
    }

    auto &file = files[header.count++];
    file = {};
    strcpy(file.name, name);
    return &file;
}

void Batch::path(const File &file, char (&out)[128]) const {
    if (oximetry()) {
        auto dir = OximetryCsv::source_day(header.source, header.day);
        snprintf(out, sizeof(out), "%s/%s", dir.c_str(), file.name);
    } else if (file.version.continuation) {
        // The second half of a noon split lives in its own directory.
        char day[9]{};
        memcpy(day, file.name, 8);
        RecordingFiles::path(day, false, file.name, out, sizeof(out));
    } else RecordingFiles::path(header.day, file.root(), file.name, out, sizeof(out));
}

void Batch::folder(const File &file, char (&out)[24]) const {
    if (oximetry()) snprintf(out, sizeof(out), "OXIMETRY/%s", header.day);
    else if (!file.root()) snprintf(out, sizeof(out), "DATALOG/%s", header.day);
    else out[0] = 0;
}

bool Batch::signature(Digest &out) const {
    StorageBanks::Digest signature;
    for (unsigned i = 0; i < header.count; ++i) {
        const auto &file = files[i];
        if (file.version.outcome == Outcome::Skipped || file.version.outcome == Outcome::Refused) continue;
        if (!signature.add(reinterpret_cast<const uint8_t *>(file.name), strlen(file.name) + 1) ||
            !signature.add(file.version.hash.data(), file.version.hash.size())) return false;
    }
    uint8_t hash[32];
    if (!signature.finish(hash)) return false;
    memcpy(out.data(), hash, out.size());
    return true;
}

bool Batch::reserve_reasons() {
    if (reasons) return true;
    const size_t bytes = reason_limit() * sizeof(Reason);
    reasons.reset(static_cast<Reason *>(aircannect::Memory::alloc_large(bytes, false)));
    return bool(reasons);
}

size_t Batch::retained_bytes() const {
    return (files ? capacity * sizeof(File) : 0) + (reasons ? reason_limit() * sizeof(Reason) : 0) +
           (sessions ? group.count * sizeof(aircannect::ExportUuid) : 0);
}

bool Batch::reject(File &file, Outcome outcome, const Reason &reason) {
    if (!reserve_reasons()) return false;

    unsigned index = 0;
    while (index < header.reasons && strcmp(reasons[index].text, reason.text)) ++index;
    if (index == header.reasons) {
        if (index >= reason_limit()) return false;
        reasons[header.reasons++] = reason;
    }
    file.version.reason = index + 1;
    file.version.outcome = outcome;
    return true;
}

namespace {
using ExportRecords::Table;
using ExportRecords::State;

std::string journal(const Account &account, Batch::Slot slot) {
    ExportRecords::Address where;
    if (!ExportRecords::address((account.directory() + "/owner").c_str(), where)) return {};
    return std::string(where.account) + (slot == Batch::Slot::PostTherapy ? "/post" : "/inflight");
}

// Store the selection in one generation. No upload may start with a
// partially replaced list, or before its server UUID has been saved.
struct Journal {
    Batch &batch;
    const Account &account;
    unsigned rows = 0, expected = 0;
    bool valid = true, no_memory = false;

    static unsigned row_count(const Batch &batch) {
        return batch.header.count ? 2u + batch.group.count + batch.header.reasons + batch.header.count : 0;
    }

    bool valid_name(const File &file) const {
        const auto &v = file.version;
        if (v.outcome > Outcome::Skipped || v.offset > v.size) return false;
        const bool rejected = v.outcome == Outcome::Refused || v.outcome == Outcome::Failed;
        if (rejected != bool(v.reason) || v.reason > batch.header.reasons) return false;
        if (!batch.terminal() && v.outcome != Outcome::Pending && v.outcome != Outcome::Stored &&
            v.outcome != Outcome::Skipped && v.outcome != Outcome::Refused) return false;
        if (batch.oximetry())
            return OxiExport::recording(batch.header.source, batch.header.day, file.name) != OxiExport::Kind::Other;

        RecordingFiles cursor{v.index};
        if (cursor.root())
            return !v.continuation && account.rules.include_root(v.index) &&
                   !strcmp(cursor.root_path() + 1, file.name);
        if (cursor.done(1) || !*batch.header.day || !EdfSessionName::has_prefix(file.name)) return false;
        if (!(Batch::detail_mask(account.rules) & (1u << (v.index - RecordingFiles::RootCount)))) return false;
        if (v.continuation && (v.continuation != 1 || !account.rules.continuation(file.name))) return false;
        EdfCatalog::Entry entry{};
        memcpy(entry.file_prefix, file.name, 15);
        char name[RecordingFiles::NameSize];
        return cursor.name(entry, name) && !strcmp(name, file.name);
    }

    bool decode(const Table::Row &row) {
        auto &h = batch.header;
        if (!row.present) return false;
        const auto index = rows++;
        if (index == 0) {
            if (strcmp(row.key, "selection2") || row.size != sizeof(h)) return false;
            memcpy(&h, row.data, sizeof(h));
            if (!h.count || !batch.fits(account.rules) ||
                h.reasons > h.count || h.reasons > batch.reason_limit()) return false;
            if (h.reasons && !batch.reserve_reasons()) { no_memory = true; return false; }
            expected = h.count;
            h.count = 0;
            if (h.source[sizeof(h.source)-1] || h.day[8] || (h.day[0] && !EdfSessionName::day(h.day))) return false;
            if (h.phase == Batch::Phase::Verifying)
                return account.rules.format.session_ids() && !batch.oximetry();
            if (h.phase == Batch::Phase::Receiving) return !account.rules.format.session_ids();
            return h.phase <= Batch::Phase::Terminal || h.phase == Batch::Phase::Preparing;
        }
        if (index == 1 && account.rules.format.session_ids()) {
            auto &group = batch.group;
            if (strcmp(row.key, "group") || row.size != sizeof(group)) return false;
            memcpy(&group, row.data, sizeof(group));
            if (group.deferred > 1 || group.count > Batch::sessions_per_group(account.rules) ||
                bool(group.count) != (h.phase == Batch::Phase::Processing) ||
                (batch.oximetry() && group.count) ||
                (group.csv_bytes && (!batch.oximetry() || !batch.terminal() ||
                                     !account.rules.format.convert_csv || group.csv_bytes > batch.file_limit(account)))) return false;
            if (group.count) {
                batch.sessions.reset(static_cast<aircannect::ExportUuid *>(
                    aircannect::Memory::alloc_large(group.count * sizeof(aircannect::ExportUuid), false)));
                if (!batch.sessions) { no_memory = true; return false; }
            }
            return true;
        }
        if (index == 1) {
            if (strcmp(row.key, "id") || row.size != sizeof(batch.id.text) || row.data[row.size-1]) return false;
            return row.data[0] ? batch.id.assign(reinterpret_cast<const char *>(row.data), row.size - 1) :
                   h.phase == Batch::Phase::Planned || h.phase == Batch::Phase::Preparing || batch.terminal();
        }
        if (index - 2 < batch.group.count) {
            auto &id = batch.sessions[index - 2];
            if (strcmp(row.key, "session") || row.size != sizeof(id.text) || row.data[row.size-1] ||
                !id.assign(reinterpret_cast<const char *>(row.data), row.size - 1)) return false;
            for (unsigned i = 0; i < index - 2; ++i)
                if (!strcmp(batch.sessions[i].text, id.text)) return false;
            if (index == 2) batch.id = id;
            return true;
        }
        const unsigned payload = index - 2 - batch.group.count;
        if (payload < h.reasons) {
            if (strcmp(row.key, "reason") || row.size != sizeof(Batch::Reason) || row.data[row.size-1]) return false;
            memcpy(&batch.reasons[payload], row.data, row.size);
            return true;
        }
        if (h.count >= expected || row.size != sizeof(File::Version) || strlen(row.key) >= sizeof(File::name))
            return false;
        auto *file = batch.add(row.key);
        if (!file) { no_memory = true; return false; }
        memcpy(&file->version, row.data, row.size);
        return valid_name(*file);
    }

    static bool visit(const Table::Row &row, void *ctx) {
        auto &journal = *static_cast<Journal *>(ctx);
        if (journal.valid) journal.valid = journal.decode(row);
        return !journal.no_memory;
    }

    static bool append(uint32_t index, Table::Row &row, void *ctx) {
        const auto &journal = *static_cast<const Journal *>(ctx);
        const auto &batch = journal.batch;
        auto encode = [&](const char *key, const auto &value) {
            static_assert(sizeof(value) <= sizeof(row.data));
            strcpy(row.key, key);
            row.present = true;
            row.size = sizeof(value);
            memcpy(row.data, &value, row.size);
            return true;
        };
        if (index == 0) return encode("selection2", batch.header);
        if (index == 1)
            return journal.account.rules.format.session_ids() ? encode("group", batch.group) : encode("id", batch.id.text);
        if (index - 2 < batch.group.count) return encode("session", batch.sessions[index - 2].text);
        index -= batch.group.count;
        if (index - 2 < batch.header.reasons) return encode("reason", batch.reasons[index - 2]);
        const auto &file = batch.files[index - 2 - batch.header.reasons];
        return encode(file.name, file.version);
    }
};
}  // namespace

ExportRecords::State Batch::load(const Session &sd, const Account &account, Slot slot) {
    *this = {};
    StorageMonths::Owned<Table> work;
    const auto path = journal(account, slot);
    if (!work.value || path.empty()) return State::Failed;
    Journal decoder{*this, account};
    const auto state = Table::scan_on(sd, path.c_str(), *work.value, Journal::visit, &decoder);
    if (state == State::Failed || decoder.no_memory) return State::Failed;
    if (state == State::Missing) return state;
    if (state == State::Ready && decoder.valid && header.count == decoder.expected &&
        decoder.rows == Journal::row_count(*this)) return state;

    // An intact bank can describe a request this protocol cannot resume.
    // Keep that evidence of a possible upload and do not start a new one.
    *this = {};
    if (state == State::Ready) return State::Invalid;

    auto bad = path + ".bad";
    if (sd.run([&](fs::FS &fs) { return fs.exists(bad.c_str()); })) {
        char suffix[40];
        snprintf(suffix, sizeof(suffix), "-%lu-%lu", (unsigned long)time(nullptr), (unsigned long)millis());
        bad += suffix;
    }
    Log::logf(log_category(account.destination), LOG_WARN, "Damaged import journal\n");
    return sd.mutate(path.c_str(), bad.c_str(), [&](fs::FS &fs) {
        return fs.rename(path.c_str(), bad.c_str());
    }) ? State::Missing : State::Failed;
}

bool Batch::save(const Session &sd, const Account &account, Slot slot) const {
    if (!fits(account.rules)) return false;
    StorageMonths::Owned<Table> work;
    const auto path = journal(account, slot);
    if (!work.value || path.empty()) return false;
    auto &w = *work.value;
    if (!id.text[0] && header.count &&
        (!Table::Traits::path(path.c_str(), 0, w.reader.path) || !sd.ensure_parent(w.reader.path, false) ||
         !Table::initialize_on(sd, path.c_str(), w))) return false;
    Journal encoder{const_cast<Batch &>(*this), account};
    return Table::rewrite_on(sd, path.c_str(), w, [](const Table::Row &, void *) { return false; },
                             &encoder, nullptr, Journal::append, Journal::row_count(*this));
}

uint32_t Receipt::identity_of(const EdfCatalog::Entry &entry) {
    return entry.finalized_epoch;
}

uint32_t Receipt::stamp(uint32_t size, uint32_t modified) {
    // Ten full FAT tuples plus the masks exceed the receipt payload.
    const uint32_t fields[]{size, modified};
    return crc32_ieee(reinterpret_cast<const uint8_t *>(fields), sizeof(fields));
}

// Breathing Room accepts whole sessions. Only its four EDF versions
// belong in a receipt. A changed file makes the whole session pending.
struct BundleReceipt {
    uint32_t identity;
    uint32_t versions[Batch::BundleFiles];
};

bool Receipt::load(const Session &sd, const Account &account, const char *prefix, uint32_t epoch,
                   ExportRecords::SessionReceipts *rows) {
    static_assert(sizeof(Receipt) <= sizeof(Table::Row::data));
    const auto path = account.directory() + "/" + std::string(prefix, 15) + ".done";
    size_t size = 0;
    auto *bytes = reinterpret_cast<uint8_t *>(this);
    const auto state = rows ? rows->find(sd, path.c_str(), bytes, sizeof(*this), size)
                            : ExportRecords::read(sd, path.c_str(), bytes, sizeof(*this), size);
    if (state != State::Ready && state != State::Missing) return false;
    if (state == State::Missing || identity != epoch ||
        size != (account.rules.resmed() ? sizeof(BundleReceipt) : sizeof(*this))) {
        *this = {epoch, 0, 0};
    } else if (account.rules.resmed()) {
        BundleReceipt saved;
        memcpy(&saved, bytes, sizeof(saved));
        *this = {epoch, Batch::BundleMask, Batch::BundleMask};
        for (unsigned i = 0, j = 0; i < RecordingFiles::PerSession; ++i)
            if (Batch::BundleMask & (1u << i)) versions[i] = saved.versions[j++];
    }
    return true;
}

const char *Receipt::read(const Session &sd, const Account &account, const EdfCatalog::Entry &entry,
                          ExportRecords::SessionReceipts &rows, SdStorage::Reader &observations) {
    if (!load(sd, account, entry.file_prefix, identity_of(entry), &rows)) return "receipt_read";
    if (!sent && !account.rules.resmed()) return nullptr;

    EdfCatalog::Sources::Observation files{};
    if (!EdfCatalog::Sources::file_versions(sd, entry, observations, files)) {
        const auto day = strtoul(entry.therapy_day, nullptr, 10);
        return EdfCatalog::Sources::ready(day) || EdfCatalog::Sources::failed()
            ? "source_inventory_read" : "catalog_not_ready";
    }
    present = 0;
    if (account.rules.resmed()) {
        // A short primary is a device stub, not an uploadable session.
        if ((files.present & 1) && files.sizes[0] < Batch::MinBrp) {
            sent = 0;
            return nullptr;
        }
        sent &= Batch::BundleMask;
    }
    for (unsigned i = 0; i < RecordingFiles::PerSession; ++i) {
        // The audit lists EDFs then sidecars. The upload alternates them.
        const auto source = i / 2 + (i % 2) * EdfCatalog::SESSION_FILE_COUNT;
        const auto bit = 1u << i;
        if (!(Batch::detail_mask(account.rules) & bit)) continue;
        const bool exists = files.present & (1u << source);
        if (exists || !(i % 2)) present |= bit;
        if (!exists || versions[i] != stamp(files.sizes[source], files.modified[source])) sent &= ~bit;
    }
    return nullptr;
}

bool Receipt::confirm(const Session &sd, const Account &account, const Batch &batch, unsigned index) {
    const auto &last = batch.files[index];
    const auto &v = last.version;
    *this = {v.identity, 0, 0};
    if (v.prior && !load(sd, account, last.name, v.identity, nullptr)) return false;
    sent &= v.prior;
    present = sent;
    for (unsigned j = index + 1; j; --j) {
        const auto &file = batch.files[j - 1];
        if (strncmp(file.name, last.name, 15)) break;
        const auto ordinal = file.version.index - RecordingFiles::RootCount;
        present |= 1u << ordinal;
        if (file.version.outcome == Outcome::Confirmed) {
            versions[ordinal] = stamp(file.version.size, file.version.modified);
            sent |= 1u << ordinal;
        }
    }
    return sent == v.prior || save(sd, account, last.name);
}

bool Receipt::save(const Session &sd, const Account &account, const char *file) const {
    const auto path = account.directory() + "/" + std::string(file, 15) + ".done";
    if (!account.rules.resmed()) return OxiExport::save(sd, path, *this);
    if (sent != Batch::BundleMask) return true;
    BundleReceipt saved{identity, {}};
    for (unsigned i = 0, j = 0; i < RecordingFiles::PerSession; ++i)
        if (Batch::BundleMask & (1u << i)) saved.versions[j++] = versions[i];
    return OxiExport::save(sd, path, saved);
}

std::string Refusal::path(const Account &account, const Batch &batch, const File *file) {
    std::string prefix = account.directory();
    if (batch.oximetry()) prefix += std::string("/ox/") + batch.header.source + "/" + batch.header.day;
    if (file) return prefix + "/" + file->name + "#err";
    // Distinguish submissions split on the same day. The full digest
    // below determines whether the same set of files was refused.
    for (unsigned i = 0; i < batch.header.count; ++i) {
        const auto &item = batch.files[i];
        if (batch.oximetry() || !item.root()) return prefix + "/" + item.name + "#batch";
    }
    return prefix + "/common#batch";
}

bool Refusal::lookup(const Session &sd, const Account &account, const Batch &batch,
                     const File *file, const Digest &signature, bool &match) {
    match = false;
    if (account.declined != batch.header.firmware) return true;
    const auto result = OxiExport::read(sd, path(account, batch, file), *this);
    if (result == OxiExport::Read::Error) return false;
    reason[sizeof(reason) - 1] = 0;
    match = result == OxiExport::Read::Ok && firmware == batch.header.firmware && digest == signature &&
            (!file || size == file->version.size);
    return true;
}

bool Refusal::save(const Session &sd, Account &account, const Batch &batch, const File *file) {
    return account.mark_refusals(sd, batch.header.firmware) &&
           OxiExport::save(sd, path(account, batch, file), *this);
}

}  // namespace CloudImport

#endif

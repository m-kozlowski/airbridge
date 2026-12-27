#include "board.h"

#if AB_STORAGE_HAS_SDCARD

#include "aerivue_import.h"
#include "oxi_export.h"

namespace Aerivue {

std::string Account::directory() const {
    char path[32];
    ExportSync::account_directory(ExportSync::Engine::Aerivue, key(), path, sizeof(path));
    return path;
}

const char *Account::bind(const Session &sd) {
    Account previous{};
    const auto path = directory() + "/owner";
    const auto state = OxiExport::read(sd, path, previous);
    if (state == OxiExport::Read::Missing) {
        declined = 0;
        return OxiExport::save(sd, path, *this) ? nullptr : "receipt_write";
    }
    if (state != OxiExport::Read::Ok) return "receipt_read";
    if (previous.owner.fingerprint != owner.fingerprint) return "account_changed";
    declined = previous.declined;
    return nullptr;
}

bool Account::mark_refusals(const Session &sd, uint32_t firmware) {
    if (declined == firmware) return true;
    if (!OxiExport::save(sd, directory() + "/owner", Account{owner, firmware})) return false;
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

void Batch::explain(const char *message, const char *key) {
    if (*reason) return;
    if (!message || !*message || strchr(message, '@') || strcasestr(message, "avu_") ||
        (*key && strstr(message, key))) message = "refused";
    size_t n = std::min(strlen(message), sizeof(reason) - 1);
    while (n && (message[n] & 0xc0) == 0x80) --n;
    for (size_t i = 0; i < n; ++i)
        reason[i] = static_cast<unsigned char>(message[i]) < 32 ? ' ' : message[i];
    reason[n] = 0;
}

void Batch::finish(const aircannect::AerivueImportResult &result, const char *key) {
    using Verdict = aircannect::AerivueImportResult::Verdict;
    for (unsigned i = 0; i < header.count; ++i) {
        auto &file = files[i];
        auto &outcome = file.version.outcome;
        if (outcome != Outcome::Stored && outcome != Outcome::Pending) continue;
        const char *why = nullptr;
        switch (result.verdict(outcome == Outcome::Stored,
                               oximetry() ? file.remote_name().c_str() : nullptr, why)) {
        case Verdict::Confirmed: outcome = Outcome::Confirmed; continue;
        case Verdict::Refused: outcome = Outcome::Refused; break;
        case Verdict::Failed: outcome = Outcome::Failed; break;
        case Verdict::Retry: outcome = Outcome::Retry; continue;
        }
        explain(why, key);
    }
    header.phase = Phase::Terminal;
}

namespace {
using ExportRecords::Table;
using ExportRecords::State;

std::string journal(const Account &account) {
    ExportRecords::Address where;
    if (!ExportRecords::address((account.directory() + "/owner").c_str(), where)) return {};
    return std::string(where.account) + "/inflight";
}

// Store the selection in one generation. No upload may start with a
// partially replaced list, or before its server UUID has been saved.
struct Journal {
    Batch &batch;
    unsigned rows = 0, expected = 0;
    bool valid = true, no_memory = false;

    bool valid_name(const File &file) const {
        const auto &v = file.version;
        if (v.outcome > Outcome::Skipped || v.offset > v.size) return false;
        if (!batch.terminal() && v.outcome != Outcome::Pending && v.outcome != Outcome::Stored &&
            v.outcome != Outcome::Skipped && v.outcome != Outcome::Refused) return false;
        if (batch.oximetry())
            return OxiExport::recording(batch.header.source, batch.header.day, file.name) != OxiExport::Kind::Other;

        RecordingFiles cursor{v.index};
        if (cursor.root()) return !strcmp(cursor.root_path() + 1, file.name);
        if (cursor.done(1) || !*batch.header.day || strspn(file.name, "0123456789") != 8 ||
            file.name[8] != '_' || strspn(file.name + 9, "0123456789") != 6) return false;
        EdfCatalog::Entry entry{};
        memcpy(entry.file_prefix, file.name, 15);
        char name[RecordingFiles::NameSize];
        return cursor.name(entry, name) && !strcmp(name, file.name);
    }

    bool decode(const Table::Row &row) {
        auto &h = batch.header;
        if (!row.present) return false;
        switch (rows++) {
        case 0:
            if (strcmp(row.key, "selection1") || row.size != sizeof(h)) return false;
            memcpy(&h, row.data, sizeof(h));
            expected = h.count;
            h.count = 0;
            return expected && expected <= (batch.oximetry() ? Batch::Recordings : Batch::Limit) &&
                   h.phase <= Batch::Phase::Terminal && !h.source[sizeof(h.source)-1] && !h.day[8] &&
                   (!h.day[0] || strspn(h.day, "0123456789") == 8);
        case 1:
            if (strcmp(row.key, "id") || row.size != sizeof(batch.id.text) || row.data[row.size-1]) return false;
            return row.data[0] ? batch.id.assign(reinterpret_cast<const char *>(row.data), row.size - 1) :
                   h.phase == Batch::Phase::Planned || batch.terminal();
        case 2:
            if (strcmp(row.key, "reason") || row.size != sizeof(batch.reason) || row.data[row.size-1]) return false;
            memcpy(batch.reason, row.data, row.size);
            return true;
        default:
            if (h.count >= expected || row.size != sizeof(File::Version) || strlen(row.key) >= sizeof(File::name))
                return false;
            auto *file = batch.add(row.key);
            if (!file) { no_memory = true; return false; }
            memcpy(&file->version, row.data, row.size);
            return valid_name(*file);
        }
    }

    static bool visit(const Table::Row &row, void *ctx) {
        auto &journal = *static_cast<Journal *>(ctx);
        if (journal.valid) journal.valid = journal.decode(row);
        return !journal.no_memory;
    }

    static bool append(uint32_t index, Table::Row &row, void *ctx) {
        const auto &batch = *static_cast<const Batch *>(ctx);
        auto encode = [&](const char *key, const auto &value) {
            static_assert(sizeof(value) <= sizeof(row.data));
            strcpy(row.key, key);
            row.present = true;
            row.size = sizeof(value);
            memcpy(row.data, &value, row.size);
            return true;
        };
        if (index == 0) return encode("selection1", batch.header);
        if (index == 1) return encode("id", batch.id.text);
        if (index == 2) return encode("reason", batch.reason);
        const auto &file = batch.files[index - 3];
        return encode(file.name, file.version);
    }
};
}  // namespace

bool Batch::load(const Session &sd, const Account &account) {
    *this = {};
    StorageMonths::Owned<Table> work;
    const auto path = journal(account);
    if (!work.value || path.empty()) return false;
    Journal decoder{*this};
    const auto state = Table::scan_on(sd, path.c_str(), *work.value, Journal::visit, &decoder);
    if (state == State::Failed || decoder.no_memory) return false;
    if (state == State::Missing || (state == State::Ready && decoder.valid &&
        (!decoder.rows || (header.count == decoder.expected && decoder.rows == 3 + header.count)))) return true;

    *this = {};
    auto bad = path + ".bad";
    if (sd.run([&](fs::FS &fs) { return fs.exists(bad.c_str()); })) {
        char suffix[40];
        snprintf(suffix, sizeof(suffix), "-%lu-%lu", (unsigned long)time(nullptr), (unsigned long)millis());
        bad += suffix;
    }
    Log::logf(CAT_EXPORT, LOG_WARN, "[AERIVUE] Damaged import journal\n");
    return sd.mutate(path.c_str(), bad.c_str(), [&](fs::FS &fs) {
        return fs.rename(path.c_str(), bad.c_str());
    });
}

bool Batch::save(const Session &sd, const Account &account) const {
    StorageMonths::Owned<Table> work;
    const auto path = journal(account);
    if (!work.value || path.empty()) return false;
    auto &w = *work.value;
    if (!id.text[0] && header.count &&
        (!Table::Traits::path(path.c_str(), 0, w.reader.path) || !sd.ensure_parent(w.reader.path, false) ||
         !Table::initialize_on(sd, path.c_str(), w))) return false;
    return Table::rewrite_on(sd, path.c_str(), w, [](const Table::Row &, void *) { return false; },
                             const_cast<Batch *>(this), nullptr, Journal::append, header.count ? header.count + 3 : 0);
}

uint32_t Receipt::identity_of(const EdfCatalog::Entry &entry) {
    return entry.finalized_epoch;
}

bool Receipt::read(const Session &sd, const Account &account, const EdfCatalog::Entry &entry,
                   ExportRecords::SessionReceipts &rows) {
    const auto path = account.directory() + "/" + entry.file_prefix + ".done";
    size_t size = 0;
    const auto state = rows.find(sd, path.c_str(), reinterpret_cast<uint8_t *>(this), sizeof(*this), size);
    if (state != State::Ready && state != State::Missing) return false;
    if (state == State::Ready && size != sizeof(*this)) return false;
    if (state == State::Missing || identity != identity_of(entry)) *this = {identity_of(entry), 0, 0};
    return true;
}

bool Receipt::save(const Session &sd, const Account &account, const char *file) const {
    const auto path = account.directory() + "/" + std::string(file, 15) + ".done";
    return OxiExport::save(sd, path, *this);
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

}  // namespace Aerivue

#endif

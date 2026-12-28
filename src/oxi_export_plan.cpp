#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_export_plan.h"
#include "oxi_day_registry.h"

namespace OxiExport::Plan {
using ReportOximetry::Original;
using OxiExport::File;
using SdStorage::Session;

inline bool overlaps(const Original &a, const Original &b) {
    return !strcmp(a.device, b.device) && a.start < b.end && b.start < a.end;
}

inline time_t closing_noon(int64_t start_ms) {
    time_t when = start_ms / 1000;
    tm local{};
    if (!localtime_r(&when, &local)) return 0;
    if (local.tm_hour >= 12) ++local.tm_mday;
    local.tm_hour = 12;
    local.tm_min = local.tm_sec = 0;
    local.tm_isdst = -1;
    return mktime(&local);
}

inline std::string_view day(const Original &r) { return {r.name + (r.live ? 5 : 0), 8}; }

struct Folder {
    char source[sizeof(Original::source)]{}, date[9]{};
    explicit Folder(const Original &r) {
        strlcpy(source, r.source, sizeof(source));
        day(r).copy(date, 8);
    }
    Folder() = default;
    bool operator<(const Folder &b) const {
        const auto cmp = strcmp(source, b.source);
        return cmp ? cmp < 0 : strcmp(date, b.date) > 0;
    }
    bool matches(const Original &r) const { return !strcmp(source, r.source) && date == day(r); }
};

struct Candidate : Original {
    enum class Format { Previous, Preferred, Fallback, Done };
    File::Stamp stamp{};
    Imports::Record prior{};
    uint64_t csv_offset = 0;
    uint32_t index = 0, period_ms = 0;
    int64_t clock_offset = INT64_MIN;
    Kind kind = Kind::Other;
    Format format = Format::Previous;
    bool opened = false;
    bool counterpart = false;
    bool reserved = false, checked = false;
    bool resume = false, published = false, confirmed = false, blocked = false, remember = false;
    bool pending() const { return published && !confirmed && !blocked; }
    bool suppressed_by(const Candidate &other, bool counted = false) {
        if (!other.published || !overlaps(*this, other)) return false;
        if (other.confirmed || counted) return true;
        if (reserved != other.reserved) return other.reserved;
        if (live == other.live) return false;
        counterpart = true;
        const auto &memory = live ? other : *this;
        const auto &capture = live ? *this : other;
        // A selected original BIN or a memory CSV of equal or unknown cadence wins.
        const bool denser_live = memory.period_ms && capture.period_ms < memory.period_ms;
        return live != denser_live;
    }
    bool wait_for_noon(const Downloads &downloads, time_t now, time_t &deadline) const {
        if (counterpart || (OximetryCsv::live_source(device) ? !downloads(device) : live)) return false;
        const auto noon = closing_noon(start);
        if (now >= noon) return false;
        if (!deadline || deadline > noon) deadline = noon;
        return true;
    }
};

struct Counted {
    // Leave room for the suspended inventory during an archive update.
    // The existing scratch file covers ordinals beyond the first 8,192.
    static constexpr unsigned Bytes = 1024;
    uint8_t bits[Bytes]{};
    uint32_t current = 0, pages = 1;
    bool dirty = false, spilled = false;
    bool mark(const Session &sd, uint32_t index, bool set, bool &result, const Stop &stop) {
        constexpr auto table = OxiDayRegistry::Scratch::ExportCount;
        const auto page = index / (Bytes * 8);
        auto io = [&](bool write, uint32_t p, bool truncate) {
            return OxiDayRegistry::scratch_io(sd, table, write, uint64_t(p) * (Bytes + sizeof(uint32_t)),
                                              bits, Bytes, truncate);
        };
        if (page != current) {
            if (page >= pages && !set) { result = false; return true; }
            spilled = true;
            if ((dirty || pages == 1) && !io(true, current, pages == 1)) return false;
            if (page >= pages) {
                memset(bits, 0, sizeof(bits));
                while (pages <= page) {
                    if (stop() || !io(true, pages, false)) return false;
                    ++pages;
                }
            } else if (!io(false, page, false)) return false;
            current = page; dirty = false;
        }
        auto &value = bits[index / 8 % Bytes];
        const auto mask = 1u << (index % 8);
        if (set) { value |= mask; dirty = true; }
        result = (value & mask) != 0;
        return true;
    }
};

struct Receipts {
    const Session &sd;
    const std::string &account;
    const OxiExport::Progress &progress;
    ExportRecords::Batch &records;
    struct Day {
        Folder f;
        uint64_t revision = 0;
        bool clean = false;
    } cache[4];
    bool prefer_bin;
    const Downloads &downloads;
    const Imports *imports = nullptr;
    ExportSync::LocalBudget *budget = nullptr;
    unsigned slot = 0;

    std::string relative(const Original &o) const { return std::string(o.source) + "/" + std::string(day(o)); }
    File file(const Candidate &c) const {
        const auto path = relative(c) + "/" + c.name;
        return {OximetryCsv::source_day(c.source,day(c)) + "/" + c.name, path, account + "/ox/" + path,
                c.stamp.size, c.stamp};
    }
    const Day *lookup(const Original &o) {
        for (const auto &d : cache) if (d.f.matches(o)) return &d;
        const auto path = relative(o);
        uint64_t rev, saved;
        if (!OxiExport::revision(sd, OximetryCsv::source_day(o.source,day(o)), rev)) return nullptr;
        const auto receipt = OxiExport::read(sd, account + "/ox/" + path + ".done", saved, &records);
        if (receipt == OxiExport::Read::Error) return nullptr;
        auto &d = cache[slot++ % 4];
        OxiExport::Day candidate{}; strcpy(candidate.source,o.source);
        candidate.date=strtoul(std::string(day(o)).c_str(),nullptr,10);
        bool force=progress.full || progress.in_range(candidate.date);
        for (unsigned i=0; i<progress.count; ++i) force |= progress.days[i]==candidate;
        d = {Folder(o), rev, !force && rev && receipt == OxiExport::Read::Ok && saved == rev};
        return &d;
    }
    bool inspect_file(Candidate &c, OxiExport::Kind kind, bool previous_format) {
        using namespace OxiExport;
        const auto *d = lookup(c);
        if (!d) return false;
        auto f = file(c);
        File::Stamp saved{};
        const auto receipt = read(sd, f.receipt + ".done", saved, &records);
        if (receipt == Read::Error) return false;
        if (d->clean && receipt == Read::Ok) {
            c.published = c.confirmed = true;
            return true;
        }
        const auto read_prior = [&] {
            c.prior.size = 0;
            return !imports || imports->read(records, f.receipt, c.prior);
        };
        // Avoid opening an alternative representation with no export history.
        if (previous_format && !read_prior()) return false;
        if (previous_format && !c.prior.size && receipt == Read::Missing) return true;
        bool exists = false;
        if (!sd.run([&](fs::FS &fs) { exists = fs.exists(f.local.c_str()); return true; })) return false;
        if (!exists) return true;
        // The catalog row paid for the first file. A second representation
        // such as an old BIN beside a CSV needs its own allowance.
        if (c.opened && budget && !budget->take()) return false;
        c.opened = true;
        c.kind = kind;
        c.period_ms = 0;
        c.clock_offset = INT64_MIN;
        c.csv_offset = 0;
        if (!OxiExport::inspect(sd, c.source, c.name, kind, true, f, c.published,
                                &c.period_ms, &c.clock_offset, &c.csv_offset)) return false;
        if (kind == Kind::Bin) {
            uint64_t revision;
            if (!OxiExport::revision(sd, f.local, revision) || revision > UINT32_MAX) return false;
            f.stamp.prefix = uint32_t(revision);
        }
        c.stamp = f.stamp;
        c.confirmed = c.published && receipt == Read::Ok && saved == c.stamp;
        if (c.pending()) {
            if (!previous_format && !read_prior()) return false;
            const auto claim = c.prior.size ? imports->match(c.prior, c.stamp) : Imports::Claim::None;
            c.resume = claim != Imports::Claim::None;
            c.reserved = claim == Imports::Claim::Pending;
        }
        return true;
    }
    bool inspect(Candidate &c) {
        using OxiExport::Kind;
        using Format = Candidate::Format;
        if (c.live) return inspect_file(c, Kind::Csv, false);

        // A receipt for either representation covers the same original.
        char *extension = strrchr(c.name, '.') + 1;
        if (c.format == Format::Previous) {
            if (!prefer_bin) strcpy(extension, "bin");
            if (!inspect_file(c, prefer_bin ? Kind::Csv : Kind::Bin, true)) return false;
            if (c.confirmed || (c.resume && c.published)) return true;
            c.format = Format::Preferred;
        }
        if (c.format == Format::Preferred) {
            strcpy(extension, prefer_bin ? "bin" : "csv");
            c.published = false;
            if (!inspect_file(c, prefer_bin ? Kind::Bin : Kind::Csv, false)) return false;
            if (!prefer_bin || c.published || downloads(c.device)) return true;
            c.format = Format::Fallback;
        }
        strcpy(extension, "csv");
        return inspect_file(c, Kind::Csv, false);
    }
    bool finish(const Day &d) const {
        if (!d.revision || d.clean) return true;
        const auto path = std::string(d.f.source) + "/" + d.f.date;
        uint64_t current;
        return OxiExport::revision(sd, OximetryCsv::source_day(d.f.source,d.f.date), current) &&
               current == d.revision && OxiExport::save(sd, account + "/ox/" + path + ".done", current, &records);
    }
    bool acknowledge(const File &f) const {
        if (!OxiExport::save(sd, f.receipt + ".done", f.stamp, &records)) return false;
        return !imports || imports->clear(records, f.receipt);
    }
    bool stopped(const Stop &stop) const {
        if (!stop()) return false;
        // Normally the last file and its day share one bank write. On a
        // stop, flush only the individual confirmations before yielding.
        if (sd.valid()) records.finish();
        return true;
    }
};

// Only the export worker touches this slot. A checkpoint stays at the
// same address even if its cursor moves, and releases the page on cancel.
struct ParkedLeaf {
    const Cursor::Checkpoint *owner = nullptr;
    OxiDayRegistry::ExportCatalog::PagePtr page;
};
static ParkedLeaf parked;

void release_utc_page() { parked = {}; }

void Cursor::Free::operator()(Checkpoint *p) const {
    if (parked.owner == p) release_utc_page();
    aircannect::Memory::free(p);
}

// Local slices retain the query position, never an SD session.
struct CatalogWork {
    OxiDayRegistry::ExportCatalog catalog;
    Counted counted;
    OxiExport::Progress progress;
    ExportRecords::Batch::Month month;
    OxiDayRegistry::V6::RecordingRow key{}, before{};
    OxiDayRegistry::V6::UtcIndex::Cursor utc{};
    unsigned change = 0, before_index = 0, ordinal = 0, skip = 0;
    Candidate candidate{}, peer{};
    bool restore = false, visiting = false, charged = false;
    Receipts::Day folder;
    unsigned date_index = 0;
    bool complete = true, selected = false, ambiguous = false;
    time_t deadline = 0;

    // A turn can stop between recordings, inside the overlap walk, or
    // on a remote operation. Reopen at the first unconsumed row.
    void checkpoint(Cursor &to, bool upload) const {
        const auto &c = candidate;
        const bool inspected = c.format == Candidate::Format::Done;
        to.before = path_key(*c.source ? before : key);
        to.utc = utc.saved_leaf();
        to.date_index = *c.source ? before_index : date_index;
        to.complete = complete;
        *to.checkpoint = progress.checkpoint;
        to.full = progress.full;
        to.generation = progress.generation;
        to.overlap = inspected ? std::max(ordinal, skip) : 0;
        to.checked = inspected && c.checked;
        to.reserved = c.reserved;
        to.counterpart = inspected && c.counterpart;
        to.remember = inspected && c.remember;
        to.visiting = inspected && upload;
    }
};

void Cursor::park() {
    if (!local || !checkpoint) return;
    if (!local->selected) {
        // Device resolution and the initial change walk have no recording
        // ordinal yet. Retain their cursors without the index pages.
        local->catalog.release_pages(local->utc);
        if (!local->restore) checkpoint.reset();
        return;
    }
    if (!local->restore) local->checkpoint(*this, local->visiting);
    local.reset();
}

void Cursor::Free::operator()(CatalogWork *work) const {
    work->~CatalogWork();
    aircannect::Memory::free(work);
}

uint32_t selection_key(std::string_view pref, const char *from, const char *to,
                       bool prefer_bin, uint32_t download_policy) {
    auto policy=crc32_ieee_initial();
    for (const auto text : {pref,std::string_view(from),std::string_view(to)}) {
        policy=crc32_ieee_update(policy,reinterpret_cast<const uint8_t *>(text.data()),text.size());
        const uint8_t delimiter=0;
        policy=crc32_ieee_update(policy,&delimiter,1);
    }
    {
        const uint8_t format = prefer_bin ? 1 : 2;
        policy = crc32_ieee_update(policy, &format, 1);
        policy = crc32_ieee_update(policy, reinterpret_cast<const uint8_t *>(&download_policy), sizeof(download_policy));
    }
    return crc32_ieee_finish(policy);
}

namespace {
static_assert(sizeof(CatalogWork) + OxiExport::Progress::Days * sizeof(OxiExport::Day) < ExportSync::LocalBudget::MinInventoryBytes);

bool sync_catalog(const Session &sd, const std::string &account, ReportOximetry::Identity id,
                  std::string_view pref, const char *from, const char *to, bool count_only,
                  const Visit &visit, const Stop &stop, const Stop &stale,
                  const Downloads &downloads, time_t now, time_t &deadline, bool prefer_bin, uint32_t download_policy,
                  const Imports *imports, Cursor *resume, uint32_t files, ExportSync::LocalBudget *budget,
                  const Staged &staged, uint32_t first_date) {
    using Catalog = OxiDayRegistry::ExportCatalog;
    using Lookup = Catalog::Lookup;
    using namespace OxiDayRegistry::V6;
    deadline = 0;
    if (pref.empty()) return true;
    if (parked.owner && (!resume || parked.owner != resume->checkpoint.get())) release_utc_page();

    // Only a deferred remote operation needs a copy outside CatalogWork.
    // Reserve it before the first upload can change the remote account.
    if (resume && !count_only && !resume->checkpoint) {
        auto *memory = aircannect::Memory::alloc_large(sizeof(Cursor::Checkpoint), false);
        if (!memory) return false;
        resume->checkpoint.reset(new (memory) Cursor::Checkpoint{});
    }
    std::unique_ptr<CatalogWork, Cursor::Free> work;
    if (resume && resume->local && resume->archive == id.id &&
        resume->version == id.version && resume->files == files)
        work = std::move(resume->local);
    if (resume) resume->local.reset();
    const bool continuing = bool(work);
    if (!work) {
        auto *mem = aircannect::Memory::alloc_large(sizeof(CatalogWork), false);
        if (!mem) return false;
        work.reset(new(mem) CatalogWork{});
    }
    const auto bytes = budget ? budget->inventory_bytes : ExportSync::LocalBudget::InventoryBytes;
    const auto suspend = [&] {
        if (stale()) { budget->more = false; return false; }
        // Leave room for the archive writer when retaining a receipt bank
        // or expanding the list of changed dates across a handoff.
        if (work->month.rows || work->progress.view || work->progress.days ||
            bytes < ExportSync::LocalBudget::InventoryBytes)
            work->catalog.release_pages(work->utc);
        resume->restored = resume->restored || work->restore;
        resume->archive = id.id;
        resume->version = id.version;
        resume->files = files;
        work->deadline = deadline;
        resume->local = std::move(work);
        return false;
    };
    deadline = work->deadline;
    auto &catalog = work->catalog;
    auto &progress=work->progress;
    const auto policy_key = selection_key(pref, from, to, prefer_bin, download_policy);
    if (continuing && (progress.checkpoint.policy != policy_key || progress.checkpoint.first_date != first_date))
        return false;
    if (!continuing) {
        // A date repair has no evidence about the rest of the account.
        // Neither restrict it to the saved dates nor replace their checkpoint.
        if (*from) progress.checkpoint.policy = policy_key;
        else progress.begin(sd,account,policy_key,first_date);
        if (!progress.full && !progress.count && !progress.pending_from) return !stop();
        // A newly resolved source can select older recordings, too.
        if (pref != "auto" && !*progress.checkpoint.device) progress.full = true;
        if (!catalog.open(sd,id)) return false;
        // A count during a network wait can replace the pending dates
        // even for the same archive. The saved ordinal belongs to the
        // original checkpoint, whose CRC stays intact until finish().
        work->restore = resume && resume->archive == id.id && resume->version == id.version &&
            resume->files == files && resume->generation == progress.generation &&
            resume->checkpoint && resume->checkpoint->policy == policy_key &&
            resume->checkpoint->first_date == first_date &&
            (progress.full || resume->checkpoint->crc == progress.checkpoint.crc);
        if (work->restore && resume->utc.page.generation) {
            // A wait can span several visits without another overlap query.
            // Keep the position even if a recount took back the page.
            work->utc.resume_leaf(resume->utc, bool(parked.page));
            catalog.swap_utc_page(parked.page);
        }
        release_utc_page();
    }
    if (progress.view) {
        if (!progress.full) {
            for (auto &i=work->change; i<progress.view->changes.count && !progress.full; ++i) {
                const auto &e=progress.view->changes.entries[i];
                if (e.generation<=progress.checkpoint.generation || e.to<=e.from) continue;
                for (;;) {
                    if (stop()) return false;
                    if (resume && budget && !budget->take()) return suspend();
                    Original other{}; uint32_t token;
                    const auto hit=catalog.overlap(sd,work->utc,e.from,e.to,other,token);
                    if (hit==Lookup::Error) return false;
                    if (hit==Lookup::Missing) break;
                    OxiExport::Day d{}; strcpy(d.source,other.source);
                    d.date=strtoul(std::string(day(other)).c_str(),nullptr,10);
                    progress.add(d);
                    if (progress.full) break;
                }
                work->utc.restart();
            }
            progress.order_days(count_only);
        }
        progress.release_changes();
    }
    auto &selected = progress.checkpoint.device;
    auto &key = work->key;
    const bool restoring = !work->selected && work->restore && resume->full == progress.full;
    if (!work->selected) work->restore = restoring;
    if (!restoring && !work->selected && pref != "auto" && (continuing || progress.full || !*selected)) {
        auto &ambiguous = work->ambiguous;
        for (;;) {
            Original o;
            if (stop()) return false;
            if (resume && budget && !budget->take()) return suspend();
            const auto got = catalog.after(sd,key,o,first_date);
            if (got == Lookup::Error) return false;
            if (got == Lookup::Missing) break;
            const bool exact = pref == o.device;
            if (!exact && pref != o.serial && pref != o.source) continue;
            ambiguous |= *selected && strcmp(selected,o.device);
            strlcpy(selected,o.device,sizeof(selected));
            if (exact) { ambiguous = false; break; }
        }
        if (ambiguous || !*selected) {
            *selected = 0;
            return !stop() && progress.finish(sd, account, false);
        }
    }
    if (!work->selected) key = {};
    work->selected = true;
    const auto available = bytes - sizeof(CatalogWork) - progress.count * sizeof(OxiExport::Day);
    ExportRecords::Batch records(sd, count_only ? &work->month : nullptr, available);
    Receipts receipts{sd,account,progress,records,{},prefer_bin,downloads,imports,resume ? budget : nullptr};
    auto check = [&](Candidate &item) {
        if (!item.reserved || item.checked || count_only) return true;
        if (!records.finish()) return false;
        item.checked = imports->uploaded(item.name, item.prior, item.reserved);
        return item.checked;
    };
    auto &folder = work->folder;
    auto &complete = work->complete;
    const auto pending = [&] {
        OxiExport::Day d{};
        strcpy(d.source,folder.f.source);
        d.date=strtoul(folder.f.date,nullptr,10);
        progress.checkpoint.keep(d);
    };
    auto finish = [&] {
        if (!*folder.f.source) return true;
        return (count_only || !complete || receipts.finish(folder)) && records.finish();
    };
    auto &date_index = work->date_index;
    if (resume) {
        resume->restored = continuing || restoring;
        if (!resume->restored) resume->staging = false;
    }
    if (restoring) {
        resume->before.restore(key);
        progress.checkpoint = *resume->checkpoint;
        date_index = resume->date_index;
        complete = resume->complete;
    }
    if (resume) resume->archive = 0;
    const uint32_t first = *from ? strtoul(from,nullptr,10) : first_date;
    const uint32_t last = *from ? strtoul(to,nullptr,10) : UINT32_MAX;
    auto &c = work->candidate;
    auto &visiting = work->visiting;
    auto &ordinal = work->ordinal;
    const auto take = [&] { return !resume || !budget || budget->take(); };
    const auto save_position = [&](bool upload) {
        work->checkpoint(*resume, upload);
        if (work->utc.leaf && !work->utc.reload) {
            catalog.swap_utc_page(parked.page);
            parked.owner = resume->checkpoint.get();
            work->utc.reload = true;
        }
        resume->archive = id.id;
        resume->version = id.version;
        resume->files = files;
    };
    const bool ok = [&] {
        for (;; c = {}) {
            if (receipts.stopped(stop)) return false;
            if (!*c.source) {
                if (!take()) return false;
                work->before = key;
                work->before_index = date_index;
                auto got = Lookup::Missing;
                // The folded range contains the newest pending dates.
                // Exact exceptions precede it in time.
                const auto *older = date_index < progress.count ? &progress.days[date_index] : nullptr;
                const auto order = count_only ? Catalog::Order::Source : Catalog::Order::Newest;
                if (progress.full) got = catalog.after(sd,key,c,first,last,nullptr,order);
                else if (progress.pending_from)
                    got = catalog.after(sd,key,c,progress.pending_from,UINT32_MAX,
                                        count_only && older ? older->source : nullptr,order);
                if (got == Lookup::Missing && older) {
                    got = catalog.in_day(sd,*older,key,c);
                    if (got == Lookup::Missing) {
                        ++date_index;
                        continue;
                    }
                }
                if (got == Lookup::Missing) return finish();
                if (got != Lookup::Found) return false;
                if (!folder.f.matches(c)) {
                    if (!finish()) return false;
                    if (*folder.f.source) complete = true;
                    folder = {}; folder.f = Folder(c);
                }
                if (*selected && strcmp(selected,c.device)) { complete = false; continue; }
            }
            if (c.format != Candidate::Format::Done) {
                const auto *d = receipts.lookup(c);
                if (!d || !receipts.inspect(c)) return false;
                folder = *d;
                c.format = Candidate::Format::Done;
                work->utc.restart();
                work->peer = {};
                work->charged = false;
                ordinal = work->skip = 0;
                visiting = false;
                if (work->restore) {
                    work->restore = false;
                    visiting = resume->visiting;
                    work->skip = resume->overlap;
                    c.checked = resume->checked;
                    if (c.checked) c.reserved = resume->reserved;
                    c.counterpart = resume->counterpart;
                    c.remember = resume->remember;
                }
            }
            auto defer = [&](bool upload) {
                if (resume && resume->checkpoint && !stale() && (!sd.valid() || records.finish()))
                    save_position(upload);
                return false;
            };
            // A late BIN changes the registry, and disabling downloads changes the policy key.
            // Neither case needs a permanent pending entry for the live CSV.
            if (!visiting && prefer_bin && c.live && downloads(c.device)) {
                if (!check(c)) return defer(false);
                if (!c.reserved) continue;
            }
            if (c.pending()) {
                const auto own = key.refs.address / 3;
                auto &other = work->peer;
                auto &token = other.index;
                // Local handoffs retain the UTC page and its exact position.
                // A network wait restarts the query and skips checked peers.
                for (; !visiting; other = {}, work->charged = false) {
                    if (receipts.stopped(stop)) return false;
                    if (!*other.source) {
                        const auto hit = catalog.overlap(sd,work->utc,c.start,c.end,other,token);
                        if (hit == Lookup::Missing) break;
                        if (hit != Lookup::Found) return false;
                    }
                    if (token == own) continue;
                    if (!work->charged && !take()) return false;
                    work->charged = true;
                    if (!overlaps(c,other)) continue;
                    if (ordinal < work->skip) { ++ordinal; continue; }
                    bool simulated = false;
                    if (!receipts.inspect(other) ||
                        (count_only && !work->counted.mark(sd,token,false,simulated,stop))) return false;
                    // A batch still owns its selection across local turns.
                    // It suppresses overlapping files without confirming them.
                    const bool in_batch = staged && staged(other);
                    simulated |= in_batch;
                    if (other.pending() && !simulated &&
                        (!check(c) || !check(other))) return defer(false);
                    if (c.suppressed_by(other,simulated)) {
                        // The batch outcome covers its own folder. A suppressed
                        // alternative in a different folder must be revisited.
                        if (other.reserved || (simulated && (!in_batch || !folder.f.matches(other)))) pending();
                        c.blocked = true;
                        break;
                    }
                    ++ordinal;
                    c.remember |= other.published && !other.confirmed;
                }
                if (!visiting && c.pending() && !c.reserved && !prefer_bin && c.wait_for_noon(downloads, now, deadline)) {
                    pending();
                    c.blocked = true;
                }
                if (c.pending()) {
                    const Selection f{receipts.file(c), c, key.identity_key, c.kind, c.csv_offset,
                                      c.clock_offset == INT64_MIN ? 0 : c.start / 1000 + c.clock_offset};
                    if (receipts.stopped(stop)) return false;
                    if (!count_only && !records.finish()) return false;
                    const auto result = visit(f);
                    if (result == VisitResult::Error || stale()) return false;
                    if (result == VisitResult::Deferred) return defer(true);
                    if (result == VisitResult::Rejected || result == VisitResult::Staged) {
                        if (result == VisitResult::Rejected) pending();
                        else {
                            if (!resume || !resume->checkpoint) return false;
                            resume->staging = true;
                        }
                        complete = false;
                        continue;
                    }
                    if (!count_only && !receipts.acknowledge(f)) return false;
                    if (count_only) pending();
                    if (count_only && c.remember && !work->counted.mark(sd,own,true,c.confirmed,stop)) return false;
                    c.confirmed = true;
                }
            }
            if (!c.published) pending();
            complete &= c.confirmed;
        }
    }();
    if (resume && budget && budget->more) {
        if (records.finish()) return suspend();
        budget->more = false;
        return false;
    }
    if (work->counted.spilled && !OxiDayRegistry::clear_count_scratch(sd)) return false;
    if (ok && resume && resume->staging) {
        // The last group still needs server results. Leave the durable
        // checkpoint untouched until all its file receipts are on SD.
        if (stop()) return false;
        save_position(false);
        return true;
    }
    const bool unchanged = count_only && !progress.full && progress.checkpoint.generation == progress.generation;
    return ok && !stop() && progress.finish(sd,account,unchanged);
}
}

bool walk(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin, uint32_t download_policy,
          const Imports *imports, Cursor *resume, ExportSync::LocalBudget *budget,
          const Staged &staged, uint32_t first_date) {
    const auto archive = ReportOximetry::export_identity();
    ready = archive.id != 0;
    if (!ready) return false;
    if (resume) {
        // A simulated confirmation or a saved upload belongs to one pass
        // on one account, even when two services use the same CSV policy.
        const auto mount = SdStorage::mount_revision();
        if (account != resume->account || count_only != resume->counting ||
            mount != resume->mount || archive.sequence != resume->sequence) {
            *resume = {};
            if (account.size() >= sizeof(resume->account)) return false;
            strcpy(resume->account, account.c_str());
            resume->counting = count_only;
            resume->mount = mount;
            resume->sequence = archive.sequence;
        }
        resume->restored = false;
    }
    const auto files = SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    const auto stale = [&] {
        const auto current = ReportOximetry::export_identity();
        return current.id != archive.id || current.version != archive.version || current.sequence != archive.sequence ||
               files != SdStorage::files_revision(SdStorage::FileScope::OximetryExport);
    };
    const auto interrupted = [&] { return stop() || stale(); };
    return sync_catalog(sd,account,archive,preference,from,to,count_only,visit,interrupted,stale,
                        downloads,now,deadline,prefer_bin,download_policy,imports,resume,files,budget,staged,first_date);
}
}
#endif

#pragma once

#include "oxi_archive_walk.h"
#include "oxi_export_path.h"
#include "report_oximetry.h"
#include "crc.h"
#include "oxi_export_changes.h"
#include "export_records.h"
#include "export_progress.h"

#include <optional>

namespace OxiExport {
using SdStorage::Session;
using SdStorage::Reader;

enum class Read { Missing, Ok, Error };
inline Read open(const Session &sd, const std::string &path, Reader &file) {
    if (file.open(sd, path.c_str())) return Read::Ok;
    return sd.run([&](fs::FS &fs) { return !fs.exists(path.c_str()); }) ? Read::Missing : Read::Error;
}

template<class T> Read read(const Session &sd, const std::string &path, T &value, ExportRecords::Batch *batch = nullptr) {
    if constexpr (sizeof(T) <= 80) {
        size_t bytes = 0;
        const auto state = batch ? batch->read(path.c_str(), reinterpret_cast<uint8_t *>(&value), sizeof(value), bytes) :
            ExportRecords::read(sd, path.c_str(), reinterpret_cast<uint8_t *>(&value), sizeof(value), bytes);
        return state == ExportRecords::State::Missing ? Read::Missing :
            state == ExportRecords::State::Ready && bytes == sizeof(value) ? Read::Ok : Read::Error;
    }
    char checkpoint[160];
    if (!ExportRecords::checkpoint_path(path.c_str(), checkpoint)) return Read::Error;
    Reader r;
    auto state = open(sd, checkpoint, r);
    if (state != Read::Ok) return state;
    return r.size() == sizeof(value) && r.read_at(0, reinterpret_cast<uint8_t *>(&value), sizeof(value))
        ? Read::Ok : Read::Error;
}

template<class T> bool save(const Session &sd, const std::string &path, const T &value, ExportRecords::Batch *batch = nullptr) {
    if constexpr (sizeof(T) <= 80)
        return batch ? batch->write(path.c_str(), reinterpret_cast<const uint8_t *>(&value), sizeof(value)) :
            ExportRecords::write(sd, path.c_str(), reinterpret_cast<const uint8_t *>(&value), sizeof(value));
    char checkpoint[160];
    if (!ExportRecords::checkpoint_path(path.c_str(), checkpoint)) return false;
    const std::string target = checkpoint, part = target + ".part";
    SdStorage::Writer w;
    if (!sd.ensure_parent(target.c_str(), false) || !w.open(sd, part.c_str()) ||
        !w.write(reinterpret_cast<const uint8_t *>(&value), sizeof(value)) || !w.finish(sizeof(value)))
        return false;
    return sd.mutate(target.c_str(), [&](fs::FS &fs) {
        return SdStorage::remove_file(target.c_str()) && fs.rename(part.c_str(), target.c_str());
    });
}

struct File {
    std::string local, relative, receipt;
    uint64_t size;
    // Check the producer's CSV header too: a corrected EDF offset can leave
    // both the length and the coarse FAT modification time unchanged.
    struct Stamp {
        uint64_t size;
        int64_t modified;
        uint32_t prefix, reserved;
        bool operator==(const Stamp &o) const {
            return size == o.size && modified == o.modified && prefix == o.prefix;
        }
    } stamp;
    uint16_t ring_number = 0; // SleepHQ ring number plus one.
    int64_t csv_local_start = 0;
};

inline bool revision(const Session &sd, const std::string &dir, uint64_t &out) {
    Reader r;
    const auto state = open(sd, dir + ".rev", r);
    out = state == Read::Ok ? r.size() : 0; // Archives predating the marker start at zero.
    return state != Read::Error;
}

inline bool inspect(const Session &sd, const std::string &source, const std::string &name,
                    Kind kind, bool csv_only, File &f, bool &eligible,
                    uint32_t *period_ms = nullptr, int64_t *offset = nullptr) {
    eligible = false;
    Reader local;
    if (!local.open(sd, f.local.c_str(), false, true)) return false;
    f.size = local.size();
    f.stamp = {f.size, local.modified(), 0, 0};
    if (kind == Kind::Csv) {
        char buf[512];
        size_t n = std::min<uint64_t>(f.size, sizeof(buf));
        if (!local.read_at(0, reinterpret_cast<uint8_t *>(buf), n)) return false;
        f.stamp.prefix = crc32_ieee(reinterpret_cast<const uint8_t *>(buf), n);
        std::string_view prefix(buf, n);
        if (csv_only) {
            const auto id = OximetryCsv::live_file(name) ? name : name.substr(0, name.size()-4);
            const auto signature = "# Source=" + source + "/" + id +
                                   " Version=3 ";
            if (prefix.substr(0, signature.size()) != signature) return true;
            const auto header = prefix.substr(0, prefix.find_first_of("\r\n"));
            if (offset) OximetryCsv::clock_offset(header, *offset);
            if (period_ms) {
                if (OximetryCsv::live_file(name)) {
                    const auto first_row = header.size() + 2 + sizeof(OximetryCsv::Columns) - 1;
                    const auto rows = prefix.substr(std::min(first_row, prefix.size()));
                    *period_ms = ReportOximetry::live_period(source, header, rows);
                } else {
                    const auto at = header.find(" Interval=");
                    *period_ms = at == header.npos ? 0u : 1000u * OximetryCsv::period_field(header, at + 10);
                }
            }
            uint64_t pos = 0;
            for (;;) {
                const auto end = prefix.find('\n');
                if (end != prefix.npos) {
                    pos += end + 1;
                    prefix.remove_prefix(end + 1);
                    break;
                }
                pos += prefix.size();
                n = std::min<uint64_t>(f.size - pos, sizeof(buf));
                if (!n) return true;
                if (!local.read_at(pos, reinterpret_cast<uint8_t *>(buf), n)) return false;
                prefix = {buf, n};
            }
            constexpr std::string_view columns = OximetryCsv::Columns;
            if (f.size - pos <= columns.size() + 2) return true;
            struct Field { uint64_t offset; std::string_view text; };
            for (auto field : {Field{pos, columns}, Field{f.size - 2, "\r\n"}}) {
                auto cached = prefix.substr(std::min<uint64_t>(field.offset - pos, prefix.size()), field.text.size());
                if (cached != field.text.substr(0, cached.size())) return true;
                field.text.remove_prefix(cached.size());
                if (field.text.empty()) continue;
                if (!local.read_at(field.offset + cached.size(), reinterpret_cast<uint8_t *>(buf), field.text.size()))
                    return false;
                if (memcmp(buf, field.text.data(), field.text.size())) return true;
                prefix = {};
            }
        }
    }
    eligible = true;
    return true;
}

// Per-account progress is derived from the existing file receipts. Losing
// or damaging this checkpoint costs a full inventory, never a lost upload.
struct Progress {
    static constexpr unsigned Pending = 16, Days = 32;
    static constexpr uint32_t SmbPolicy = 1; // An overflow entry includes all sources from its date onward.
    struct Checkpoint {
        uint32_t magic = 0, policy = 0;
        uint64_t archive = 0;
        uint32_t generation = 0, count = 0;
        char device[40]{};
        Day pending[Pending]{};
        uint32_t crc = 0;
    } checkpoint;
    View *view = nullptr;
    Day *days = nullptr;
    uint64_t archive = 0;
    uint32_t generation = 0;
    unsigned count = 0;
    bool full = true, ready = false, overflow = false;

    ~Progress() { aircannect::Memory::free(view); aircannect::Memory::free(days); }
    void release_changes() { aircannect::Memory::free(view); view = nullptr; }
    void add(const Day &day) {
        for (unsigned i=0; i<count; ++i) if (days[i]==day) return;
        if (count==Days) { full=true; return; }
        auto *next = static_cast<Day *>(aircannect::Memory::realloc_large(days, (count+1)*sizeof(Day)));
        if (!next) { full=true; return; }
        days=next; days[count++]=day;
    }
    void pending(const Day &day) {
        for (unsigned i=0; i<checkpoint.count; ++i) if (checkpoint.pending[i]==day) return;
        if (checkpoint.count==Pending) { overflow=true; return; }
        checkpoint.pending[checkpoint.count++]=day;
    }
    void pending_smb(const Day &day) {
        // Keep isolated dates exact, including an old BIN still missing its CSV.
        // On overflow the last slot covers every source from its date onward.
        if (checkpoint.count < Pending) { pending(day); return; }
        auto &tail = checkpoint.pending[Pending-1];
        tail.source[0] = 0;
        tail.date = std::min(tail.date,day.date);
    }
    void begin(const Session &sd,const std::string &account,uint32_t policy,uint32_t *pending_from = nullptr) {
        release_changes();
        view=static_cast<View *>(aircannect::Memory::alloc_large(sizeof(View)));
        if (view) new(view) View{};
        ready=view && changes(*view);
        archive=ready ? view->archive : 0; generation=ready ? view->generation : 0;
        const auto state=read(sd,account+"/ox.progress",checkpoint);
        const bool valid=state==Read::Ok && checkpoint.magic==0x3158504f && checkpoint.policy==policy &&
            checkpoint.count<=Pending && memchr(checkpoint.device,0,sizeof(checkpoint.device)) &&
            checkpoint.crc==crc32_ieee(reinterpret_cast<const uint8_t *>(&checkpoint),offsetof(Checkpoint,crc));
        full=!ready || !valid || checkpoint.archive!=archive ||
            checkpoint.generation<view->changes.floor || checkpoint.generation>generation;
        if (!full) {
            for (unsigned i=0; i<checkpoint.count; ++i) {
                const auto &d=checkpoint.pending[i];
                if (d.date<10000000 || d.date>99999999) { full=true; break; }
                if (pending_from && !d.source[0] && i==Pending-1) *pending_from=d.date;
                else if (memchr(d.source,0,sizeof(d.source)) && O2Ring::valid_source(d.source)) add(d);
                else { full=true; break; }
            }
            for (unsigned i=0; i<view->changes.count; ++i) {
                const auto &e=view->changes.entries[i];
                if (e.generation>checkpoint.generation) add(e.day);
            }
        }
        if (full) { count=0; checkpoint.device[0]=0; if (pending_from) *pending_from=0; }
        checkpoint.count=0;
        checkpoint.policy=policy;
    }
    bool finish(const Session &sd,const std::string &account,bool count_only, bool pending_changed = false) {
        if (count_only || !ready || overflow ||
            (!full && !count && !pending_changed && checkpoint.generation==generation)) return true;
        View now;
        if (!changes(now) || now.archive!=archive || now.generation!=generation) return false;
        checkpoint.magic=0x3158504f;
        checkpoint.archive=archive; checkpoint.generation=generation;
        checkpoint.crc=crc32_ieee(reinterpret_cast<const uint8_t *>(&checkpoint),offsetof(Checkpoint,crc));
        return save(sd,account+"/ox.progress",checkpoint);
    }
};

// The count walks dates in source/month order. Only the current month's
// file receipts are needed. Bank selection and integrity checks belong to Table.
class SmbMonthReceipts {
    struct Entry {
        char name[41];
        uint16_t size;
        File::Stamp stamp;
    };
    // A suspended count also retains its catalog cursor.
    static_assert(sizeof(Entry) <= 72);
    static constexpr size_t MaxEntries = 128;
    OxiArchive::Items<Entry> entries;
    std::optional<ExportRecords::Batch> daily;
    std::string month;
    uint32_t revision = SdStorage::files_revision(SdStorage::FileScope::Export);
    uint32_t mount = SdStorage::mount_revision();

public:
    Read find(const Session &sd, const std::string &source, const std::string &name,
              const std::string &path, File::Stamp &stamp) {
        using namespace ExportRecords;
        Address where;
        if (!sd.valid() || mount != SdStorage::mount_revision() ||
            revision != SdStorage::files_revision(SdStorage::FileScope::Export) ||
            !address(path.c_str(), where)) return Read::Error;
        if (month != where.month) {
            entries.clear();
            daily.reset();
            StorageMonths::Owned<Table> work;
            if (!work.value) return Read::Error;
            if (month.empty()) {
                if (!prepare(sd,path.c_str(),*work.value)) return Read::Error;
                revision = SdStorage::files_revision(SdStorage::FileScope::Export);
            }
            bool overflow = false;
            const auto reset = [&] { entries.count = 0; overflow = false; };
            const auto add = [&](const Table::Row &row) {
                if (overflow) return true;
                std::string_view key(row.key);
                if (key.size() < 15 || key[8] != '/' || key.substr(key.size()-5) != ".done") return true;
                const auto file = key.substr(9,key.size()-14);
                // Both recording names encode their directory date, so the basename
                // uniquely identifies a receipt inside this source/month.
                if (recording(source,key.substr(0,8),file)==Kind::Other) return true;
                Entry entry{};
                file.copy(entry.name,sizeof(entry.name)-1);
                entry.size = row.size;
                if (row.size == sizeof(entry.stamp)) memcpy(&entry.stamp,row.data,row.size);
                if (entries.count == MaxEntries || !entries.push(entry)) {
                    entries.clear();
                    overflow = true;
                }
                return true;
            };
            if (!collect_month(sd,where.month,*work.value,reset,add)) return Read::Error;
            if (overflow) daily.emplace(sd);
            if (entries.count > 1)
                std::sort(entries.p, entries.p + entries.count,
                    [](const Entry &a, const Entry &b) { return strcmp(a.name,b.name) < 0; });
            month = where.month;
        }
        if (daily) return OxiExport::read(sd,path,stamp,&*daily);
        if (!entries.count) return Read::Missing;
        auto *end = entries.p + entries.count;
        const auto *entry = std::lower_bound(entries.p, end, name.c_str(),
            [](const Entry &a, const char *key) { return strcmp(a.name, key) < 0; });
        if (entry == end || name != entry->name) return Read::Missing;
        if (entry->size != sizeof(stamp)) return Read::Error;
        stamp = entry->stamp;
        return Read::Ok;
    }
};

struct SmbListings {
    OxiArchive::SavedNames<3,33> sources;
    OxiArchive::CalendarCursor calendar;
    OxiArchive::SavedNames<3,41> files;
};

// A deferred visitor leaves its day uncommitted. Resume with fresh
// file stamps and receipts on that day, without retaining an SD reader.
struct SmbCursor {
    struct Work : Progress {
        SmbMonthReceipts month;
        size_t file = 0;
        bool complete = true, unsent = false;
    };
    struct Free {
        void operator()(Work *p) const { p->~Work(); aircannect::Memory::free(p); }
    };
    std::unique_ptr<Work,Free> progress;
    uint32_t pending_from = 0, date = 0;
    unsigned index = 0;
    size_t source = 0;
};

template<class Visit, class Stop>
bool walk_smb(const Session &sd, const std::string &account, bool check_only, Visit visit, Stop stop,
              SmbCursor *resume = nullptr, ExportSync::LocalBudget *budget = nullptr,
              SmbListings *saved = nullptr, bool verify_remote = false) {
    using namespace OxiArchive;
    SmbCursor local;
    auto &cursor = resume ? *resume : local;
    auto &progress = cursor.progress;
    auto &pending_from = cursor.pending_from;
    if (!progress) {
        using Work = SmbCursor::Work;
        auto *mem=aircannect::Memory::alloc_large(sizeof(Work),sizeof(Work)<=4096);
        if (!mem) return false;
        progress.reset(new(mem) Work{});
        if (!verify_remote) {
            progress->begin(sd,account,Progress::SmbPolicy,&pending_from);
            progress->release_changes();
        }
    }
    ExportRecords::Batch receipts(sd);
    auto &month = progress->month;
    auto walk_day=[&](const Day &day) {
        if (budget && !budget->left) {
            budget->more = true;
            return false;
        }
        const std::string source=day.source;
        char number[9]; snprintf(number,sizeof(number),"%08u",unsigned(day.date));
        const std::string date=number, dir=OximetryCsv::source_day(source,date);
        const auto state=account+"/ox/"+source+"/"+date;
        if (stop()) return false;
        struct Filename { char text[41]; };
        Items<Filename> files;
        if (!list_names(files, saved ? &saved->files : nullptr, [&] {
            return names(sd,dir,files,false,[&](auto n) { return recording(source,date,n)!=Kind::Other; });
        })) return false;
        auto &complete = progress->complete;
        auto &unsent = progress->unsent;
        if (budget && !files.count && !budget->take()) return false;
        for (auto &i=progress->file; i<files.count; ++i) {
            if (budget && !budget->take()) return false;
            if (stop()) return false;
            const std::string name=files.p[i].text;
            const auto kind=recording(source,date,name);
            if (kind==Kind::Bin) {
                const auto csv=name.substr(0,name.size()-4)+".csv";
                bool found=false;
                for (size_t j=0; j<files.count; ++j) found |= csv==files.p[j].text;
                complete &= found;
            }
            File f{dir+"/"+name,source+"/"+date+"/"+name,state+"/"+name,0,{}};
            bool eligible;
            if (!inspect(sd,source,name,kind,false,f,eligible)) return false;
            if (!eligible) { complete=false; continue; }
            if (verify_remote) {
                if (!visit(f)) return false;
                continue;
            }
            File::Stamp confirmed{};
            const auto path = f.receipt + ".done";
            const auto receipt = check_only ? month.find(sd,source,name,path,confirmed) : read(sd,path,confirmed,&receipts);
            if (receipt==Read::Error) return false;
            if (receipt==Read::Ok && confirmed==f.stamp) continue;
            unsent = check_only;
            if (!visit(f)) return false;
            if (!check_only && (!save(sd,path,f.stamp,&receipts) || !receipts.finish())) return false;
        }
        if (!complete || unsent) progress->pending_smb(day);
        if (saved) saved->files.count = 0;
        progress->file = 0;
        complete = true;
        unsent = false;
        return true;
    };
    if (!progress->full) {
        if (check_only && progress->count>1)
            std::sort(progress->days,progress->days+progress->count,[](const Day &a,const Day &b) {
                const int order=strcmp(a.source,b.source);
                return order ? order<0 : a.date<b.date;
            });
        for (auto &i=cursor.index; i<progress->count; ++i) {
            const auto &day=progress->days[i];
            if (pending_from && day.date >= pending_from) continue;
            if (!walk_day(day)) return false;
        }
    }
    if (progress->full || pending_from) {
        Items<Name> sources;
        if (!list_names(sources, saved ? &saved->sources : nullptr, [&] {
            if (!names(sd,OximetryCsv::Root,sources,true,O2Ring::valid_source)) return false;
            sort_names(sources);
            return true;
        })) return false;
        for (auto &s=cursor.source; s<sources.count; ++s) {
            const auto source=sources.p[s].text;
            const std::string base=std::string(OximetryCsv::Root)+"/"+source;
            if (stop() || !recording_days_with_revisions(base,"",nullptr,[&](const char *date,uint32_t) {
                Day day{};strcpy(day.source,source);day.date=strtoul(date,nullptr,10);
                cursor.date=day.date;
                return walk_day(day);
            }, &sd, std::max(pending_from,cursor.date), saved ? &saved->calendar : nullptr)) return false;
            cursor.date=0;
        }
    }
    if (verify_remote) return !stop();
    const bool already_counted = check_only && !progress->full && progress->checkpoint.generation==progress->generation;
    return !stop() && progress->finish(sd,account,already_counted,pending_from!=0);
}
}

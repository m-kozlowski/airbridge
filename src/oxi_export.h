#pragma once

#include "oxi_archive_walk.h"
#include "oxi_export_path.h"
#include "report_oximetry.h"
#include "crc.h"
#include "oxi_export_changes.h"
#include "export_records.h"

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
    void begin(const Session &sd,const std::string &account,uint32_t policy) {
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
                if (!memchr(d.source,0,sizeof(d.source)) || !O2Ring::valid_source(d.source) ||
                    d.date<10000000 || d.date>99999999) { full=true; break; }
                add(d);
            }
            for (unsigned i=0; i<view->changes.count; ++i) {
                const auto &e=view->changes.entries[i];
                if (e.generation>checkpoint.generation) add(e.day);
            }
        }
        if (full) { count=0; checkpoint.device[0]=0; }
        checkpoint.count=0;
        checkpoint.policy=policy;
    }
    bool finish(const Session &sd,const std::string &account,bool count_only) {
        if (count_only || !ready || overflow ||
            (!full && !count && checkpoint.generation==generation)) return true;
        View now;
        if (!changes(now) || now.archive!=archive || now.generation!=generation) return false;
        checkpoint.magic=0x3158504f;
        checkpoint.archive=archive; checkpoint.generation=generation;
        checkpoint.crc=crc32_ieee(reinterpret_cast<const uint8_t *>(&checkpoint),offsetof(Checkpoint,crc));
        return save(sd,account+"/ox.progress",checkpoint);
    }
};

// Do not hold a directory reader across an upload or a storage yield.
template<class Visit, class Stop>
bool walk_smb(const Session &sd, const std::string &account, bool check_only, Visit visit, Stop stop) {
    using namespace OxiArchive;
    auto *mem=aircannect::Memory::alloc_large(sizeof(Progress),sizeof(Progress)<=4096);
    if (!mem) return false;
    const auto destroy=[](Progress *p) { p->~Progress(); aircannect::Memory::free(p); };
    std::unique_ptr<Progress,decltype(destroy)> progress(new(mem) Progress{},destroy);
    progress->begin(sd,account,0);
    progress->release_changes();
    ExportRecords::Batch receipts(sd);
    auto walk_day=[&](const Day &day,uint64_t rev,bool force) {
        const std::string source=day.source;
        char number[9]; snprintf(number,sizeof(number),"%08u",unsigned(day.date));
        const std::string date=number, dir=OximetryCsv::source_day(source,date);
        const auto state=account+"/ox/"+source+"/"+date;
        uint64_t saved;
        if (stop()) return false;
        const auto prior=read(sd,state+".done",saved,&receipts);
        if (prior==Read::Error) return false;
        if (!force && rev && prior==Read::Ok && saved==rev) return true;
        struct Filename { char text[41]; };
        Items<Filename> files;
        if (!names(sd,dir,files,false,[&](auto n) { return recording(source,date,n)!=Kind::Other; })) return false;
        bool complete=true;
        for (size_t i=0; i<files.count; ++i) {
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
            File::Stamp confirmed{};
            const auto receipt=read(sd,f.receipt+".done",confirmed,&receipts);
            if (receipt==Read::Error) return false;
            if (receipt==Read::Ok && confirmed==f.stamp) continue;
            if (!visit(f) || (!check_only && !save(sd,f.receipt+".done",f.stamp,&receipts))) return false;
        }
        if (!complete) progress->pending(day);
        if (!check_only && complete && rev) {
            uint64_t now;
            if (!revision(sd,dir,now) || now!=rev || !save(sd,state+".done",rev,&receipts)) return false;
        }
        return receipts.finish();
    };
    if (!progress->full) {
        for (unsigned i=0; i<progress->count; ++i) {
            const auto &day=progress->days[i];
            char date[9]; snprintf(date,sizeof(date),"%08u",unsigned(day.date));
            uint64_t rev;
            if (!revision(sd,OximetryCsv::source_day(day.source,date),rev) || !walk_day(day,rev,true)) return false;
        }
    } else {
        Items<Name> sources;
        if (!names(sd,OximetryCsv::Root,sources,true,O2Ring::valid_source)) return false;
        for (size_t s=0; s<sources.count; ++s) {
            const auto source=sources.p[s].text;
            const std::string base=std::string(OximetryCsv::Root)+"/"+source;
            if (stop() || !recording_days_with_revisions(base,"",nullptr,[&](const char *date,uint32_t revision) {
                Day day{};strcpy(day.source,source);day.date=strtoul(date,nullptr,10);
                return walk_day(day,revision,true);
            }, &sd)) return false;
        }
    }
    return !stop() && progress->finish(sd,account,check_only);
}
}

#pragma once

#include "oxi_archive_walk.h"
#include "oxi_export_path.h"
#include "report_oximetry.h"
#include "crc.h"
#include "oxi_export_changes.h"
#include "export_records.h"
#include "export_progress.h"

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
};

inline bool revision(const Session &sd, const std::string &dir, uint64_t &out) {
    Reader r;
    const auto state = open(sd, dir + ".rev", r);
    out = state == Read::Ok ? r.size() : 0; // Archives predating the marker start at zero.
    return state != Read::Error;
}

inline bool inspect(const Session &sd, const std::string &source, const std::string &name,
                    Kind kind, bool csv_only, File &f, bool &eligible,
                    uint32_t *period_ms = nullptr, int64_t *offset = nullptr, uint64_t *csv_offset = nullptr) {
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
            if (csv_offset) *csv_offset = pos;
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
    static constexpr uint32_t SharePolicy = 1;
    struct Checkpoint {
        uint32_t magic = 0, policy = 0;
        uint64_t archive = 0;
        uint32_t generation = 0, count = 0;
        char device[40]{};
        Day pending[Pending]{};
        // A restricted walk proves nothing about earlier dates. The
        // watermark uses the old tail padding, not another progress file.
        uint32_t first_date = 0, crc = 0;

        void keep(Day day) {
            // Keep the oldest exceptions exact regardless of traversal order.
            // A full list folds the two newest dates into one all-source range.
            for (unsigned i=0; i<count; ++i) {
                auto &saved = pending[i];
                if (saved==day) return;
                if (day.date < saved.date) std::swap(day, saved);
            }
            if (count==Pending) pending[Pending-1].source[0] = 0;
            else pending[count++] = day;
        }
    } checkpoint;
    View *view = nullptr;
    Day *days = nullptr;
    uint64_t archive = 0;
    uint32_t generation = 0;
    unsigned count = 0;
    uint32_t pending_from = 0;
    bool full = true, ready = false;

    ~Progress() { aircannect::Memory::free(view); aircannect::Memory::free(days); }
    void release_changes() {
        aircannect::Memory::free(view);
        view = nullptr;
        if (full) {
            aircannect::Memory::free(days);
            days = nullptr;
            count = pending_from = 0;
        }
    }
    bool in_range(uint32_t date) const { return pending_from && date >= pending_from; }
    void add(const Day &day) {
        if (day.date < checkpoint.first_date || in_range(day.date)) return;
        for (unsigned i=0; i<count; ++i) if (days[i]==day) return;
        if (count==Days) { full=true; return; }
        auto *next = static_cast<Day *>(aircannect::Memory::realloc_large(days, (count+1)*sizeof(Day)));
        if (!next) { full=true; return; }
        days=next; days[count++]=day;
    }
    void order_days(bool counting) {
        if (count < 2) return;
        // The sender merges sources by date. A count drains each source
        // separately so its month of receipts stays in memory.
        std::sort(days, days + count, [counting](const Day &a, const Day &b) {
            if (!counting && a.date != b.date) return a.date > b.date;
            const int source = strcmp(a.source, b.source);
            return source ? source < 0 : a.date > b.date;
        });
    }
    void begin(const Session &sd,const std::string &account,uint32_t policy, uint32_t first_date = 0) {
        release_changes();
        view=static_cast<View *>(aircannect::Memory::alloc_large(sizeof(View)));
        if (view) new(view) View{};
        ready=view && changes(*view);
        archive=ready ? view->archive : 0; generation=ready ? view->generation : 0;
        const auto state=read(sd,account+"/ox.progress",checkpoint);
        const bool valid=state==Read::Ok && checkpoint.magic==0x3258504f && checkpoint.policy==policy &&
            checkpoint.first_date<=first_date &&
            checkpoint.count<=Pending && memchr(checkpoint.device,0,sizeof(checkpoint.device)) &&
            checkpoint.crc==crc32_ieee(reinterpret_cast<const uint8_t *>(&checkpoint),offsetof(Checkpoint,crc));
        full=!ready || !valid || checkpoint.archive!=archive ||
            checkpoint.generation<view->changes.floor || checkpoint.generation>generation;
        checkpoint.first_date=first_date;
        if (!full) {
            const auto &last = checkpoint.pending[Pending-1];
            pending_from = checkpoint.count==Pending && !last.source[0] ? std::max(first_date,last.date) : 0;
            for (unsigned i=0; i<checkpoint.count; ++i) {
                const auto &d=checkpoint.pending[i];
                if (d.date<10000000 || d.date>99999999) { full=true; break; }
                if (pending_from && i==Pending-1) break;
                if (memchr(d.source,0,sizeof(d.source)) && O2Ring::valid_source(d.source)) add(d);
                else { full=true; break; }
            }
            for (unsigned i=0; i<view->changes.count; ++i) {
                const auto &e=view->changes.entries[i];
                if (e.generation>checkpoint.generation) add(e.day);
            }
        }
        if (full) { count=pending_from=0; checkpoint.device[0]=0; }
        checkpoint.count=0;
        checkpoint.policy=policy;
    }
    bool finish(const Session &sd,const std::string &account,bool already_counted) {
        if (already_counted || !ready ||
            (!full && !count && !pending_from && checkpoint.generation==generation)) return true;
        View now;
        if (!changes(now) || now.archive!=archive || now.generation!=generation) return false;
        checkpoint.magic=0x3258504f;
        checkpoint.archive=archive; checkpoint.generation=generation;
        checkpoint.crc=crc32_ieee(reinterpret_cast<const uint8_t *>(&checkpoint),offsetof(Checkpoint,crc));
        return save(sd,account+"/ox.progress",checkpoint);
    }
};

struct ShareListings {
    OxiArchive::SavedNames<3,33> sources;
    OxiArchive::SavedNames<3,41> files;
    // Only the active share with a calendar walk needs a month of
    // dates. If space is tight the next turn can reopen the listing.
    using Calendar = OxiArchive::CalendarCursor;
    std::unique_ptr<Calendar, decltype(&aircannect::Memory::free)> calendar{nullptr, aircannect::Memory::free};
};

// A deferred visitor leaves its day uncommitted. Resume with fresh
// file stamps and receipts on that day, without retaining an SD reader.
struct ShareCursor {
    struct Work : Progress {
        struct Source {
            char text[sizeof(Day::source)]{};
            uint32_t month = UINT32_MAX, mask = 0;
        };
        OxiArchive::Items<Source> calendar;
        ExportRecords::Batch::Month month;
        size_t file = 0;
        bool complete = true, unsent = false;
    };
    struct Free {
        void operator()(Work *p) const { p->~Work(); aircannect::Memory::free(p); }
    };
    std::unique_ptr<Work,Free> progress;
    uint32_t date = 0;
    unsigned index = 0;
    size_t source = 0;
};

template<class Visit, class Stop>
bool walk_share(const Session &sd, const std::string &account, bool check_only, Visit visit, Stop stop,
              ShareCursor *resume = nullptr, ExportSync::LocalBudget *budget = nullptr,
              ShareListings *saved = nullptr, bool verify_remote = false, uint32_t first_date = 0) {
    using namespace OxiArchive;
    ShareCursor local;
    auto &cursor = resume ? *resume : local;
    auto &progress = cursor.progress;
    if (!progress) {
        using Work = ShareCursor::Work;
        auto *mem=aircannect::Memory::alloc_large(sizeof(Work),sizeof(Work)<=4096);
        if (!mem) return false;
        progress.reset(new(mem) Work{});
        if (!verify_remote) {
            progress->begin(sd,account,Progress::SharePolicy,first_date);
            progress->release_changes();
        }
    }
    static_assert(sizeof(ShareCursor::Work) + Progress::Days * sizeof(Day) < ExportSync::LocalBudget::MinInventoryBytes);
    const auto bytes = budget ? budget->inventory_bytes : ExportSync::LocalBudget::InventoryBytes;
    const auto available = bytes - sizeof(ShareCursor::Work) - progress->count * sizeof(Day);
    ExportRecords::Batch receipts(sd, check_only ? &progress->month : nullptr, available);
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
            const auto receipt = read(sd,path,confirmed,&receipts);
            if (receipt==Read::Error) return false;
            if (receipt==Read::Ok && confirmed==f.stamp) continue;
            unsent = check_only;
            if (!visit(f)) return false;
            if (!check_only && (!save(sd,path,f.stamp,&receipts) || !receipts.finish())) return false;
        }
        if (!complete || unsent) progress->checkpoint.keep(day);
        if (saved) saved->files.count = 0;
        progress->file = 0;
        complete = true;
        unsent = false;
        return true;
    };
    const auto pending_from = progress->pending_from;
    if (!check_only && (progress->full || pending_from)) {
        auto &sources = progress->calendar;
        if (!sources.count) {
            if (!names(sd,OximetryCsv::Root,sources,true,O2Ring::valid_source)) {
                sources.clear();
                return false;
            }
            sort_names(sources);
        }
        for (;;) {
            Day next{};
            ShareCursor::Work::Source *selected = nullptr;
            for (size_t s = 0; s < sources.count; ++s) {
                auto &source = sources.p[s];
                if (!source.month) continue;
                if (!source.mask) {
                    if (stop() || (budget && !budget->take())) return false;
                    NewestMonth newest{source.month};
                    const auto base = std::string(OximetryCsv::Root) + "/" + source.text;
                    uint32_t month = 0, mask = 0;
                    if (!recording_days_with_revisions(base,"",nullptr,[&](const char *date, uint32_t) {
                        const auto value = strtoul(date, nullptr, 10);
                        const auto d = value % 100;
                        if (!d || d > 31) return false;
                        month = value / 100;
                        mask |= 1u << (d - 1);
                        return true;
                    }, &sd, std::max(first_date,pending_from), nullptr, &newest)) return false;
                    source.month = month;
                    source.mask = mask;
                    if (!mask) continue;
                }
                const auto date = source.month * 100 + 32 - __builtin_clz(source.mask);
                if (date > next.date) {
                    selected = &source;
                    strcpy(next.source, source.text);
                    next.date = date;
                }
            }
            if (!selected) break;
            if (!walk_day(next)) return false;
            selected->mask &= ~(1u << (next.date % 100 - 1));
        }
    } else if (progress->full || pending_from) {
        if (saved && !saved->calendar) {
            if (auto *p = aircannect::Memory::alloc_large(sizeof(ShareListings::Calendar), false))
                saved->calendar.reset(new (p) ShareListings::Calendar{});
        }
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
            }, &sd, std::max({pending_from,first_date,cursor.date}), saved ? saved->calendar.get() : nullptr)) return false;
            cursor.date=0;
        }
    }
    if (saved) saved->calendar.reset();
    if (!progress->full) {
        if (!cursor.index) progress->order_days(check_only);
        for (auto &i=cursor.index; i<progress->count; ++i)
            if (!walk_day(progress->days[i])) return false;
    }
    if (verify_remote) return !stop();
    const bool already_counted = check_only && !progress->full && progress->checkpoint.generation==progress->generation;
    return !stop() && progress->finish(sd,account,already_counted);
}
}

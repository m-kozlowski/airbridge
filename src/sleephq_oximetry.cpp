#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "sleephq_oximetry.h"
#include "oxi_sources.h"
#include "oxi_udp.h"

namespace SleepHqOximetry {
namespace {
struct Imports final : OxiExport::Plan::Imports {
    const CheckUpload &check;
    explicit Imports(const CheckUpload &callback) : check(callback) {}

    bool read(ExportRecords::Batch &records, const std::string &key, Record &out) const override {
        const auto state = records.read((key + ".import").c_str(), out.bytes, sizeof(out.bytes), out.size);
        if (state == ExportRecords::State::Missing) return true;
        if (state != ExportRecords::State::Ready) return false;
        if (!journal(out).id) out.size = 0;
        return true;
    }
    static Journal journal(const Record &record) {
        Journal value{};
        value.decode(record.bytes, record.size);
        return value;
    }
    Claim match(const Record &record, const OxiExport::File::Stamp &file) const override {
        const auto saved = journal(record);
        if (!saved.matches(file.size, file.modified, file.prefix)) return Claim::None;
        return saved.rejected ? Claim::Rejected : Claim::Pending;
    }
    bool uploaded(const char *name, const Record &record, bool &found) const override {
        return check && check(name, journal(record), found);
    }
    bool clear(ExportRecords::Batch &records, const std::string &key) const override {
        return records.write((key + ".import").c_str(), nullptr, 0, false);
    }
};
}

uint16_t ring_number(const Selection &file) {
    const auto &r = file.recording;
    if (OxiUdp::is_source(r.device)) return 0;
    const auto number = ReportOximetry::recorded_ring_number(r.source, file.identity_key);
    return number ? number : OxiSources::advertised_number(r.device);
}

bool sync(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin,
          uint32_t download_policy, const CheckUpload &check_upload, Cursor *resume,
          ExportSync::LocalBudget *budget, uint32_t first_date) {
    Imports imports(check_upload);
    return OxiExport::Plan::walk(sd, account, preference, from, to, count_only, visit, stop, downloads,
                                now, deadline, ready, prefer_bin, download_policy, &imports, resume, budget, {}, first_date);
}
}
#endif

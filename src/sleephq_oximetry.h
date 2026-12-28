#pragma once

#include "oxi_export_plan.h"
#include "sleephq_oximetry_journal.h"

namespace SleepHqOximetry {
using OxiExport::Plan::Cursor;
using OxiExport::Plan::Downloads;
using OxiExport::Plan::Selection;
using OxiExport::Plan::Stop;
using OxiExport::Plan::Visit;
using OxiExport::Plan::VisitResult;
using CheckUpload = std::function<bool(const char *name, const Journal &, bool &found)>;

uint16_t ring_number(const Selection &file);
bool sync(const SdStorage::Session &sd, const std::string &account, std::string_view preference,
          const char *from, const char *to, bool count_only, const Visit &visit, const Stop &stop,
          const Downloads &downloads, time_t now, time_t &deadline, bool &ready, bool prefer_bin = false,
          uint32_t download_policy = 0, const CheckUpload &check_upload = {}, Cursor *resume = nullptr,
          ExportSync::LocalBudget *budget = nullptr, uint32_t first_date = 0);
}

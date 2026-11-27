#include "board.h"
#if AB_STORAGE_HAS_SDCARD && defined(AB_OXI_RESTART_PROBE)
#include "oxi_restart_probe.h"
#include "debug_log.h"
#include "memory_manager.h"
#include "oximetry_csv.h"
#include "report_oximetry.h"
#include <atomic>

namespace OxiRestartProbe {
namespace {
std::atomic<void *> owner{};
Counters counts;
uint32_t start_ms, before_free, before_largest;
const char *mode;
unsigned intents;
}

void Counters::opening(const char *path, bool directory) {
    if (directory) { ++dirs; return; }
    std::string_view name(path);
    name.remove_prefix(name.rfind('/') + 1);
    const auto dot = name.rfind('.');
    const auto ext = dot == name.npos ? std::string_view{} : name.substr(dot);
    if (ext == ".bin") ++bins;
    else if (ext == ".json") ++clocks;
    else if (OximetryCsv::live_file(name)) ++live;
}

Counters *current() {
    auto *task = owner.load(std::memory_order_acquire);
    return task && task == SdStorage::diagnostic_caller() ? &counts : nullptr;
}
void begin() {
    if (Log::get_cat_level(CAT_OXI) < LOG_DEBUG) return;
    counts = {};
    mode = "undecided";
    intents = 0;
    const auto m = aircannect::Memory::status();
    before_free = m.heap_free;
    before_largest = m.heap_max_alloc;
    start_ms = millis();
    owner.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
}
void during(Counters &c) {
    if (c.sampled) return;
    const auto m = aircannect::Memory::status();
    c.mid_free = m.heap_free;
    c.mid_largest = m.heap_max_alloc;
    c.sampled = true;
}
void path(const char *name, unsigned count) {
    if (!current()) return;
    mode = name;
    intents = count;
}
void finish(unsigned pending, uint32_t retry_ms, const char *reason) {
    if (!current()) return;
    const auto end = millis();
    const auto m = aircannect::Memory::status();
    const auto id = ReportOximetry::identity();
    owner.store(nullptr, std::memory_order_release);
    Log::logf(CAT_OXI, LOG_DEBUG, "ring_csv t=%u end=%u mode=%s scopes=%u pending=%u ok=%u id=%llu v=%u\n",
              start_ms, end, mode, intents, pending, unsigned(counts.confirmed), (unsigned long long)id.id, id.version);
    Log::logf(CAT_OXI, LOG_DEBUG, "ring_csv t=%u dirs=%u dir_us=%llu reg=%u read_B=%llu bin=%u live=%u json=%u\n",
              start_ms, counts.dirs, (unsigned long long)counts.dir_us, counts.opens,
              (unsigned long long)counts.bytes, counts.bins, counts.live, counts.clocks);
    Log::logf(CAT_OXI, LOG_DEBUG, "ring_csv t=%u heap before=%u/%u during=%u/%u sampled=%u after=%u/%u\n",
              start_ms, before_free, before_largest, counts.mid_free, counts.mid_largest,
              unsigned(counts.sampled), unsigned(m.heap_free), unsigned(m.heap_max_alloc));
    Log::logf(CAT_OXI, LOG_DEBUG, "ring_csv t=%u min_stack_free_B=%u sd_wait_ms=%u retry_ms=%u reason=%s\n",
              start_ms, unsigned(uxTaskGetStackHighWaterMark(nullptr)), counts.sd_wait_ms, retry_ms, reason);
}
}
#endif

#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_live.h"
#include "o2ring_history.h"
#include "oxi_sources.h"
#include "oxi_udp.h"
#include "oximetry_csv.h"
#include "airsense_state.h"
#include "debug_log.h"
#include "edf_clock_stamp.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "local_work.h"
#include "wifi_setup.h"
#include <FS.h>
#include <array>
#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>
#include <freertos/queue.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>

namespace OxiLive {
namespace {
using namespace SdStorage;
constexpr uint32_t RetryMs = 1000, FlushMs = 15000, GapMs = 120000, DayMs = 86400000;
struct Sample {
    uint32_t utc, tick, media;
    float pi;
    uint16_t ms, pulse, poll_ms;
    int16_t motion = -1;
    uint8_t oxygen;
    int64_t epoch_ms() const { return int64_t(utc) * 1000 + ms; }
    bool measured() const { return oxygen != 255 || pulse != 255 || pi >= 0 || motion >= 0; }
};

struct Segment {
    uint32_t id = 0;
    int64_t start = 0, stop = 0;
    int64_t offset = 0;
    bool active = false, paired = false;
    bool covers(int64_t tick) const { return id && tick >= start && (active || tick < stop); }
};
Segment current, previous;
portMUX_TYPE segment_mux = portMUX_INITIALIZER_UNLOCKED;
int64_t uptime_at(uint32_t tick) {
    const int64_t now = esp_timer_get_time() / 1000;
    return now - uint32_t(uint32_t(now) - tick);
}
Segment segment_at(uint32_t tick) {
    const auto when = uptime_at(tick);
    portENTER_CRITICAL(&segment_mux);
    auto s = current.covers(when) ? current : previous.covers(when) ? previous : Segment{};
    portEXIT_CRITICAL(&segment_mux);
    return s;
}
std::atomic<bool> recorder{false};
TaskHandle_t worker;
uint32_t media = UINT32_MAX;
enum class Result { Idle, More, Busy, Retry, Error };
bool awaiting_publish = false; // Owned by oxi_csv; the directory survives reset.
struct Recording {
    std::string part, final;
    char *buf = nullptr;
    size_t used = 0;
    uint32_t committed = 0, first = 0, last = 0, dirty = 0;
    uint32_t unconfirmed_end = 0, retry_at = 0;
    int64_t last_utc = 0, offset = 0, night = 0;
    uint16_t poll_ms = 0;
    bool paired = false, created = false;
    uint32_t segment = 0;

    void clear() {
        aircannect::Memory::free(buf);
        *this = {};
    }
    bool write_chunk(Session &sd) {
        Writer w;
        if (!created) {
            if (!sd.ensure_parent(part.c_str()) || !sd.run([&](fs::FS &fs) {
                    return !fs.exists(part.c_str()) && !fs.exists(final.c_str());
                }) ||
                !w.open(sd, part.c_str()))
                return false;
            created = true;
        } else {
            const bool retry_prefix = unconfirmed_end || !committed;
            if (retry_prefix) {
                Reader part_file;
                if (!part_file.open(sd, part.c_str()) || part_file.size() > unconfirmed_end) return false;
            }
            if (!w.open(sd, part.c_str(), committed, retry_prefix)) return false;
        }
        unconfirmed_end = committed + used;
        return w.write(reinterpret_cast<const uint8_t *>(buf), used) && w.finish(committed + used);
    }
    Result submit(bool publish) {
        Session sd;
        if (!sd.begin(Access::LiveOximetry)) {
            sd.end();
            return Result::Busy;
        }
        const bool ok = media == mount_revision() && (publish
            ? sd.ensure_parent(final.c_str()) && !sd.publish_file(part.c_str(), final.c_str(), false, nullptr)
            : write_chunk(sd));
        const bool error = !ok && sd.valid();
        sd.end();
        return ok ? Result::Idle : error ? Result::Error : Result::Busy;
    }
    Result flush() {
        if (!used) return Result::Idle;
        const auto result = submit(false);
        if (result != Result::Idle) return result;
        unconfirmed_end = 0;
        committed += used;
        used = 0;
        return Result::Idle;
    }
    Result finish() {
        auto result = flush();
        if (result != Result::Idle) return result;
        if (!recorder.load()) {
            result = submit(true);
            if (result != Result::Idle) return result;
        } else {
            // Defer final names and archive updates until capture ends.
            awaiting_publish = true;
        }
        clear();
        return Result::Idle;
    }
    Result store(uint32_t now, bool closing) {
        if (retry_at && int32_t(now - retry_at) < 0) return Result::Retry;
        const auto result = closing ? finish() : flush();
        if (result == Result::Error) {
            if (!retry_at) Log::logf(CAT_OXI, LOG_WARN, "Retrying live CSV write: %s\n", part.c_str());
            retry_at = (now + RetryMs) | 1u;
            return Result::Retry;
        }
        if (result == Result::Idle) retry_at = 0;
        return result;
    }
    bool start(const Sample &s, int64_t day, int64_t delta, bool edf, uint32_t now,
               const char *source, const char *addr, bool allow_internal) {
        char date[12], id[48];
        time_t utc = s.utc;
        tm local{};
        if (!localtime_r(&utc, &local) || !strftime(date, sizeof(date), "%Y%m%d", &local)) return false;
        snprintf(id, sizeof(id), "live-%s-%lld-%08lx.csv", date, (long long)s.epoch_ms(),
                 (unsigned long)esp_random());
        part = OximetryCsv::day_directory(std::string(PendingDir), date) + "/" + source + "+" + id + ".part";
        final = OximetryCsv::source_day(source, date) + "/" + id;
        buf = static_cast<char *>(aircannect::Memory::alloc_large(WRITE_CHUNK_BYTES, allow_internal));
        if (!buf) return false;
        used = snprintf(buf, WRITE_CHUNK_BYTES,
                        "# Source=%s/%s Version=3 OffsetSeconds=%lld BLE=%s SN= PollMs=%u Axis=0:%lld:%s\r\n%s",
                        source, id, (long long)delta, addr, unsigned(s.poll_ms), (long long)delta, edf ? "edf" : "zone",
                        OximetryCsv::Columns);
        first = last = s.tick;
        dirty = now;
        offset = delta;
        poll_ms = s.poll_ms;
        paired = edf;
        night = day;
        return true;
    }
};

struct Stream {
    Recording file;
    QueueHandle_t queue = nullptr;
    OxiId::Id source{};
    char address[18]{};
    bool allow_internal = true;

    bool init(const char *id = OxiUdp::Legacy, const char *peer = nullptr, bool fallback = true) {
        constexpr unsigned depth = 32;
        strlcpy(source, id, sizeof(source));
        if (peer) strlcpy(address, peer, sizeof(address));
        allow_internal = fallback;
        queue = xQueueCreateWithCaps(depth, sizeof(Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!queue && allow_internal)
            queue = xQueueCreateWithCaps(depth, sizeof(Sample), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        return queue;
    }

    void clear() {
        if (queue) vQueueDeleteWithCaps(queue);
        queue = nullptr;
        file.clear();
    }
};

Stream legacy_udp;
template<size_t N> using Streams = std::array<std::unique_ptr<Stream>, N>;
// A previous peer may still have queued rows or a pending SD retry.
Streams<OxiId::KnownBle + OxiId::BleLinks> peers;
std::mutex sources_mutex;
Streams<OxiSources::Limit> named;

// Only the CSV worker retires streams. Its snapshot remains valid during
// SD operations, which must never hold up either receiver.
auto streams() {
    std::array<Stream *, 1 + peers.size() + named.size()> all{&legacy_udp};
    size_t index = 1;
    std::lock_guard<std::mutex> lock(sources_mutex);
    for (auto &entry : peers) all[index++] = entry.get();
    for (auto &entry : named) all[index++] = entry.get();
    return all;
}

void retire(size_t index) {
    if (!index) return;
    --index;
    std::unique_ptr<Stream> idle;
    {
        std::lock_guard<std::mutex> lock(sources_mutex);
        auto &stream = index < peers.size() ? peers[index] : named[index - peers.size()];
        // A sample may have arrived while the worker closed the file.
        Sample pending;
        if (xQueuePeek(stream->queue, &pending, 0)) return;
        idle = std::move(stream);
    }
    idle->clear();
}

std::atomic<unsigned> lost{};

Result append(Stream &stream, const Sample &s, uint32_t now, const Segment &axis) {
    auto &f = stream.file;
    const auto zone = OximetryCsv::timezone_offset(s.utc);
    const auto offset = axis.paired ? axis.offset : zone;
    const int64_t night = (int64_t(s.utc) + zone - 43200) / 86400;
    const bool split = f.buf && (!s.utc || s.epoch_ms() < f.last_utc ||
                                 s.tick - f.first >= DayMs || s.tick - f.last >= GapMs || f.night != night ||
                                 f.offset != offset || f.segment != axis.id || f.poll_ms != s.poll_ms);
    if (!s.utc || ((!f.buf || split) && !s.measured()))
        return split ? f.store(now, true) : Result::Idle;

    char row[112];
    const auto n = OximetryCsv::format_row(row, s.utc, s.ms, offset, s.oxygen, s.pulse, s.motion, s.pi);
    if (!n) {
        ++lost;
        return Result::Idle;
    }

    if (split) {
        const auto result = f.store(now, true);
        if (result != Result::Idle) return result;
    }
    if (!f.buf && !f.start(s, night, offset, axis.paired, now, stream.source, stream.address, stream.allow_internal))
        return Result::Error;
    f.segment = axis.id;
    if (f.used + n > WRITE_CHUNK_BYTES) {
        const auto result = f.store(now, false);
        if (result != Result::Idle) return result;
    }
    if (!f.used) f.dirty = now;
    memcpy(f.buf + f.used, row, n);
    f.used += n;
    f.last_utc = s.epoch_ms();
    if (s.measured()) f.last = s.tick;
    return Result::Idle;
}

bool recovered = false;
uint32_t next_recovery = 0;

Result step(uint32_t now) {
    const auto generation = mount_revision();
    const auto active = streams();
    if (media != generation) {
        for (auto *stream : active) {
            if (!stream) continue;
            auto &f = stream->file;
            if (f.used) Log::logf(CAT_OXI, LOG_WARN, "SD changed; unflushed live CSV rows lost\n");
            f.clear();
        }
        media = generation;
        recovered = false;
        next_recovery = now;
    }
    if (!mounted() || !local_access_allowed()) return Result::Busy;
    if (!recorder.load() && !AirSenseState::live_oximetry_allowed()) return Result::Busy;
    const uint32_t segment = segment_at(now).id;
    bool consumed = false, queued = false;
    Result waiting = Result::Idle;
    for (size_t i = 0; i < active.size(); ++i) {
        auto *stream = active[i];
        if (!stream) continue;
        auto &f = stream->file;
        Sample s;
        const bool available = xQueuePeek(stream->queue, &s, 0);
        queued |= available;

        Result result = Result::Idle;
        if (f.buf && !available && (now - f.last >= GapMs || now - f.first >= DayMs || segment != f.segment))
            result = f.store(now, true);
        else if (f.used && (f.retry_at || !f.committed || now - f.dirty >= (f.segment ? 60000u : FlushMs)))
            result = f.store(now, false);
        if (result == Result::Busy) return result;
        if (!available) {
            if (!f.buf) retire(i);
            continue;
        }

        if (s.media == media) {
            result = append(*stream, s, now, segment_at(s.tick));
            if (result != Result::Idle) {
                if (result == Result::Busy) return result;
                waiting = result;
                continue;
            }
        } else {
            ++lost;
        }
        xQueueReceive(stream->queue, &s, 0);
        consumed = true;
    }
    if (!queued && (!recovered || awaiting_publish) && !recorder.load() && int32_t(now - next_recovery) >= 0 &&
        TaskCoordination::local_scan() == TaskCoordination::Scan::Ready) {
        if (recover_partials(!recovered)) {
            recovered = true;
            awaiting_publish = false;
        } else next_recovery = now + 5000;
    }
    return consumed ? Result::More : waiting;
}

void task(void *) {
    uint32_t last_warning = 0;
    for (;;) {
        O2Ring::History::service_storage();
        auto now = millis();
        auto result = step(now);
        if ((result == Result::Error || lost.load()) && (!last_warning || now - last_warning >= 60000)) {
            if (result == Result::Error)
                Log::logf(CAT_OXI, LOG_WARN, "Live CSV row could not be buffered; retaining sample\n");
            if (auto n = lost.exchange(0)) Log::logf(CAT_OXI, LOG_WARN, "Live CSV samples lost: %u\n", n);
            last_warning = now;
        }
        if (result == Result::Idle || result == Result::Retry) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        } else if (result != Result::More) {
            vTaskDelay(pdMS_TO_TICKS(result == Result::Busy ? 100 : 1000));
        }
    }
}
}

void start_segment(uint32_t tick, int64_t native, WiFiSetup::WallTime esp) {
    const auto start = uptime_at(tick);
    portENTER_CRITICAL(&segment_mux);
    previous = current;
    current = {current.id + 1,
               start,
               0,
               native - EdfClockStamp::first_second(esp),
               true,
               esp.source != WiFiSetup::ClockSource::Unknown};
    recorder.store(true);
    portEXIT_CRITICAL(&segment_mux);
}

void end_segment(uint32_t tick) {
    const auto stop = uptime_at(tick);
    portENTER_CRITICAL(&segment_mux);
    current.stop = stop;
    current.active = false;
    recorder.store(false);
    portEXIT_CRITICAL(&segment_mux);
    if (worker) xTaskNotifyGive(worker);
}

bool open_partial(const char *path) {
    for (auto *stream : streams())
        if (stream && stream->file.buf && stream->file.part == path) return true;
    return false;
}

void init() {
    if (legacy_udp.queue) return;
    if (legacy_udp.init() &&
        (xTaskCreatePinnedToCoreWithCaps(task, "oxi_csv", 6144, nullptr, 1, &worker, tskNO_AFFINITY,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS ||
         xTaskCreate(task, "oxi_csv", 6144, nullptr, 1, &worker) == pdPASS)) {
        TaskCoordination::subscribe(TaskCoordination::Worker::LiveCsv, [] { xTaskNotifyGive(worker); });
        return;
    }
    legacy_udp.clear();
    Log::logf(CAT_OXI, LOG_WARN, "Live CSV capture unavailable: out of memory\n");
}

template<size_t N>
static bool enqueue(Streams<N> &slots, const char *source, const char *address, const Sample &s) {
    std::lock_guard<std::mutex> lock(sources_mutex);
    size_t empty = slots.size();
    for (size_t i = 0; i < slots.size(); ++i) {
        if (!slots[i]) {
            if (empty == slots.size()) empty = i;
        } else if (!strcmp(slots[i]->source, source)) {
            return xQueueSend(slots[i]->queue, &s, 0);
        }
    }

    if (!s.measured() || !s.utc) return true;
    if (empty == slots.size()) return false;
    auto stream = std::unique_ptr<Stream>(new (std::nothrow) Stream);
    if (!stream) return false;
    // Allow two senders per transport without PSRAM. If PSRAM is present but full,
    // preserve internal memory for UART and BLE.
    constexpr size_t InternalSenders = 2;
    const bool fallback = empty < InternalSenders && !aircannect::Memory::psram_available();
    if (!stream->init(source, address, fallback)) return false;
    slots[empty] = std::move(stream);
    return xQueueSend(slots[empty]->queue, &s, 0);
}

static void submit(const OxiMeasurement &sample, const char *address, uint16_t poll_ms, const char *source,
                   std::optional<uint32_t> received) {
    if (!legacy_udp.queue || !sample.updated || !mounted() || !local_access_allowed()) return;
    Sample s{};
    s.oxygen = sample.has_oxygen() ? sample.oxygen : 255;
    s.pulse = sample.has_pulse() ? sample.pulse : 255;
    s.pi = (sample.updated & OxiMeasurement::Pi) ? sample.pi : -1;
    s.motion = (sample.updated & OxiMeasurement::Motion) ? sample.motion : -1;
    s.poll_ms = poll_ms;
    s.tick = received ? *received : millis();
    const auto wall = WiFiSetup::wall_time_at(s.tick);
    s.utc = wall.seconds;
    s.ms = wall.milliseconds;
    s.media = mount_revision();
    bool queued;
    if (address) queued = enqueue(peers, source, address, s);
    else if (source) queued = enqueue(named, source, nullptr, s);
    else queued = xQueueSend(legacy_udp.queue, &s, 0);
    if (!queued) ++lost;
    else if (worker) xTaskNotifyGive(worker);
}

void observe_ble(const char *peer, const OxiMeasurement &sample, uint16_t poll_ms, std::optional<uint32_t> received) {
    OxiId::Id source;
    if (OxiId::ble_source(peer, source)) submit(sample, peer, poll_ms, source, received);
}

void observe_udp(const char *source, const OxiMeasurement &sample, std::optional<uint32_t> received) {
    submit(sample, nullptr, 0, strcmp(source, OxiUdp::Legacy) ? source : nullptr, received);
}
}
#endif

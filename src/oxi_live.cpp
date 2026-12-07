#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_live.h"
#include "oximetry_csv.h"
#include "airsense_state.h"
#include "debug_log.h"
#include "edf_clock_stamp.h"
#include "memory_manager.h"
#include "sd_storage.h"
#include "wifi_setup.h"
#include <FS.h>
#include <algorithm>
#include <atomic>
#include <cstring>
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
    uint8_t oxygen, peer[6];
    bool ble;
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
uint32_t media = UINT32_MAX; // Owned by the CSV task, frozen while a chunk is pending.
// Only the CSV task submits a chunk. Its paths and buffer stay alive until
// the recorder acknowledges the write, or the task withdraws it unclaimed.
struct Chunk {
    const std::string &part, &final;
    const char *bytes; // null publishes the finished file
    size_t count;
    uint32_t offset;
    bool &created;
    uint32_t &unconfirmed_end;
    bool ok = false;
    std::atomic<bool> done{false};

    bool direct(fs::FS &fs) {
        if (mount_revision() != media) return false;
        if (!bytes) return false; // Only the background session publishes a final name.
        if (!created && (fs.exists(part.c_str()) || fs.exists(final.c_str()))) return false;
        auto f = fs.open(part.c_str(), created ? "r+" : "w", !created);
        if (!f) return false;
        created = true;
        // A failed flush may have left part of this very chunk on disk.
        if (f.size() < offset || f.size() > std::max(offset, unconfirmed_end) || !f.seek(offset)) return false;
        unconfirmed_end = offset + count;
        if (!write_exact(f, reinterpret_cast<const uint8_t *>(bytes), count)) return false;
        f.flush();
        return !f.getWriteError() && f.size() == offset + count;
    }
    bool background(Session &sd) {
        if (!bytes)
            return sd.ensure_parent(final.c_str()) &&
                   !sd.publish_file(part.c_str(), final.c_str(), false, nullptr);
        Writer w;
        if (!created) {
            if (!sd.ensure_parent(part.c_str()) || !sd.run([&](fs::FS &fs) {
                    return !fs.exists(part.c_str()) && !fs.exists(final.c_str());
                }) ||
                !w.open(sd, part.c_str()))
                return false;
            created = true;
        } else {
            const bool retry_prefix = unconfirmed_end || !offset;
            if (retry_prefix) {
                Reader part_file;
                if (!part_file.open(sd, part.c_str()) || part_file.size() > unconfirmed_end) return false;
            }
            if (!w.open(sd, part.c_str(), offset, retry_prefix)) return false;
        }
        unconfirmed_end = offset + count;
        return w.write(reinterpret_cast<const uint8_t *>(bytes), count) && w.finish(offset + count);
    }
};
std::atomic<Chunk *> pending{nullptr};
enum class Result { Idle, More, Busy, Retry, Error };
Result submit(Chunk &chunk) {
    if (!recorder.load()) {
        Session sd;
        const bool granted = sd.begin(Access::LiveOximetry);
        const bool ok = granted && media == mount_revision() && chunk.background(sd);
        const bool error = !ok && sd.valid();
        sd.end();
        return ok ? Result::Idle : error ? Result::Error : Result::Busy;
    }
    pending.store(&chunk);
    while (!chunk.done.load()) {
        Chunk *expected = &chunk;
        if (!recorder.load() && pending.compare_exchange_strong(expected, nullptr)) return Result::Busy;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    }
    return chunk.ok ? Result::Idle : Result::Error;
}

bool awaiting_publish = false; // Owned by oxi_csv; the directory survives reset.
struct Recording {
    std::string part, final;
    uint8_t peer[6]{};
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
    Result flush() {
        if (!used) return Result::Idle;
        Chunk chunk{part, final, buf, used, committed, created, unconfirmed_end};
        auto result = submit(chunk);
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
            // Do not hand a rename to drain() if a new EDF segment starts.
            Session sd;
            if (!sd.begin(Access::LiveOximetry)) return Result::Busy;
            Chunk publish{part, final, nullptr, 0, committed, created, unconfirmed_end};
            const bool ok = media == mount_revision() && publish.background(sd);
            const bool error = !ok && sd.valid();
            sd.end();
            if (!ok) return error ? Result::Error : Result::Busy;
        } else {
            // flush() already closed the complete prefix in PendingDir.
            // No marker, rename or extra sync on the EDF recorder's lease.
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
    bool start(const Sample &s, int64_t day, int64_t delta, bool edf, uint32_t now) {
        char source[18] = "udp", addr[18]{}, date[12], id[48];
        if (s.ble) {
            const auto *p = s.peer;
            snprintf(source, sizeof(source), "ble-%02x%02x%02x%02x%02x%02x", p[5], p[4], p[3], p[2], p[1],
                     p[0]);
            snprintf(addr, sizeof(addr), "%02x:%02x:%02x:%02x:%02x:%02x", p[5], p[4], p[3], p[2], p[1],
                     p[0]);
        }
        time_t utc = s.utc;
        tm local{};
        if (!localtime_r(&utc, &local) || !strftime(date, sizeof(date), "%Y%m%d", &local)) return false;
        snprintf(id, sizeof(id), "live-%s-%lld-%08lx.csv", date, (long long)s.epoch_ms(),
                 (unsigned long)esp_random());
        part = OximetryCsv::day_directory(std::string(PendingDir), date) + "/" + source + "+" + id + ".part";
        final = OximetryCsv::source_day(source, date) + "/" + id;
        buf = static_cast<char *>(aircannect::Memory::alloc_large(WRITE_CHUNK_BYTES));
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
        memcpy(peer, s.peer, sizeof(peer));
        return true;
    }
} files[2]; // One UDP stream and one connected BLE peripheral.

std::atomic<unsigned> lost{};

Result append(const Sample &s, uint32_t now, const Segment &axis) {
    auto &f = files[s.ble];
    const auto zone = OximetryCsv::timezone_offset(s.utc);
    const auto offset = axis.paired ? axis.offset : zone;
    const int64_t night = (int64_t(s.utc) + zone - 43200) / 86400;
    const bool split = f.buf && (memcmp(f.peer, s.peer, sizeof(s.peer)) || !s.utc || s.epoch_ms() < f.last_utc ||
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
    if (!f.buf && !f.start(s, night, offset, axis.paired, now)) return Result::Error;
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

QueueHandle_t input[2]{}; // UDP and BLE keep independent FIFO order across SD retries.
bool recovered = false;
uint32_t next_recovery = 0;

Result step(uint32_t now) {
    const auto generation = mount_revision();
    if (media != generation) {
        for (auto &f : files) {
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
    for (unsigned i = 0; i < 2; ++i) {
        auto &f = files[i];
        Sample s;
        const bool available = xQueuePeek(input[i], &s, 0);
        queued |= available;

        Result result = Result::Idle;
        if (f.buf && !available && (now - f.last >= GapMs || now - f.first >= DayMs || segment != f.segment))
            result = f.store(now, true);
        else if (f.used && (f.retry_at || !f.committed || now - f.dirty >= (f.segment ? 60000u : FlushMs)))
            result = f.store(now, false);
        if (result == Result::Busy) return result;
        if (!available) continue;

        if (s.media == media) {
            result = append(s, now, segment_at(s.tick));
            if (result != Result::Idle) {
                if (result == Result::Busy) return result;
                waiting = result;
                continue;
            }
        } else {
            ++lost;
        }
        xQueueReceive(input[i], &s, 0);
        consumed = true;
    }
    if (!queued && (!recovered || awaiting_publish) && !recorder.load() && int32_t(now - next_recovery) >= 0 &&
        AirSenseState::local_background_allowed()) {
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

void drain(fs::FS &card) {
    if (!pending.load()) return;
    if (auto *chunk = pending.exchange(nullptr)) {
        chunk->ok = chunk->direct(card);
        chunk->done.store(true);
        if (worker) xTaskNotifyGive(worker);
    }
}

bool open_partial(const char *path) {
    return (files[0].buf && files[0].part == path) || (files[1].buf && files[1].part == path);
}

void init() {
    if (input[0]) return;
    for (auto &q : input) {
        q = xQueueCreateWithCaps(32, sizeof(Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!q) q = xQueueCreateWithCaps(32, sizeof(Sample), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (input[0] && input[1] &&
        (xTaskCreatePinnedToCoreWithCaps(task, "oxi_csv", 6144, nullptr, 1, &worker, tskNO_AFFINITY,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS ||
         xTaskCreate(task, "oxi_csv", 6144, nullptr, 1, &worker) == pdPASS))
        return;
    for (auto &q : input) {
        if (q) vQueueDeleteWithCaps(q);
        q = nullptr;
    }
    Log::logf(CAT_OXI, LOG_WARN, "Live CSV capture unavailable: out of memory\n");
}

void observe(const uint8_t *peer, uint8_t oxygen, uint16_t pulse, float pi, int16_t motion,
             uint16_t poll_ms) {
    auto q = input[peer != nullptr];
    if (!q || !mounted() || !local_access_allowed()) return;
    Sample s{};
    s.tick = millis();
    const auto wall = WiFiSetup::wall_time_at(s.tick);
    s.utc = wall.seconds;
    s.ms = wall.milliseconds;
    s.media = mount_revision();
    s.oxygen = oxygen;
    s.pulse = pulse;
    s.pi = pi;
    s.motion = motion;
    s.poll_ms = poll_ms;
    s.ble = peer != nullptr;
    if (peer) memcpy(s.peer, peer, sizeof(s.peer));
    if (!xQueueSend(q, &s, 0)) ++lost;
    else if (worker) xTaskNotifyGive(worker);
}
}
#endif

#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_history.h"
#include "air10_clock.h"
#include "crc.h"
#include "debug_log.h"
#include "json_util.h"
#include "sd_storage.h"
#include "wifi_setup.h"
#include <FS.h>
#include <ctime>

namespace O2Ring {
namespace {
Import history;
std::string peer, serial, source, observation, clock_path, final_path, part_path;
enum class Clock { Probe, NeedInfo, Saving, Done } clock_step;
Command pending = None;
bool probed, charging, remote_open, has_partial;
uint32_t sent, last_live;
uint32_t input_revision;
constexpr size_t Capacity = 4096;
uint8_t live_rx[64];
uint8_t *rx;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
size_t used, want;
bool listening, bad_frame;
uint8_t block[Import::Block];
size_t block_bytes;

bool send_command(Send send, Command cmd, uint32_t now, const uint8_t *data = nullptr, size_t n = 0) {
    portENTER_CRITICAL(&mux);
    used = want = 0;
    bad_frame = false;
    listening = true;
    portEXIT_CRITICAL(&mux);
    pending = cmd;
    sent = now;
    return send(cmd, cmd == Read ? history.offset / Import::Block : 0, data, n);
}

bool info(const uint8_t *p, size_t n, bool before_set, uint32_t now) {
    aircannect::JsonAllocator alloc;
    JsonDocument doc(&alloc);
    if (deserializeJson(doc, p, n)) return false;
    const auto ids = doc["FileList"].as<JsonString>();
    if (ids.isNull()) return false;
    const char *sn = doc["SN"] | "";
    if (valid_source(sn)) serial = source = sn;
    if (!before_set) history.listed({ids.c_str(), ids.size()});

    const auto wall = WiFiSetup::wall_time_at(sent + (now - sent) / 2);
    const char *clock = doc["CurTIME"] | "";
    int y, m, d, h, i, s;
    char date[10], tic[8], month[12], zone[8];
    if (wall.source == WiFiSetup::ClockSource::Unknown || wall.seconds < 1704067200 ||
        strlen(clock) != 19 || sscanf(clock, "%4d-%2d-%2d,%2d:%2d:%2d", &y, &m, &d, &h, &i, &s) != 6 ||
        snprintf(date, sizeof(date), "%02d%02d%04d", d, m, y) != 8 ||
        snprintf(tic, sizeof(tic), "%02d%02d%02d", h, i, s) != 6)
        return !before_set;
    Air10Clock::Calendar civil;
    time_t t = wall.seconds;
    tm local{};
    if (!Air10Clock::parse_calendar(date, tic, civil) || !localtime_r(&t, &local) ||
        !strftime(month, sizeof(month), "%Y/%m", &local) || !strftime(zone, sizeof(zone), "%z", &local))
        return !before_set;

    const int64_t utc = t * INT64_C(1000) + wall.milliseconds;
    JsonDocument obs(&alloc);
    obs["FileList"] = ids;
    obs["utc_ms"] = utc;
    obs["ring_minus_utc_s"] = Air10Clock::civil_seconds(civil) - t;
    obs["reference"] = wall.source == WiFiSetup::ClockSource::Ntp ? "ntp" : "resmed";
    obs["ble"] = peer;
    if (!serial.empty()) obs["serial"] = serial;
    obs["local_offset"] = zone;
    obs["rtt_ms"] = now - sent;
    observation.clear();
    if (obs.overflowed() || serializeJson(obs, observation) != measureJson(obs)) return false;
    clock_path =
        std::string(Root) + "/" + source + "/clock/" + month + "/" + std::to_string(utc) + ".json";
    if (before_set) clock_step = Clock::Saving;
    return true;
}

enum class Result { Busy, Failed, Done };
Result storage(uint32_t now) {
    SdStorage::Session sd;
    if (!sd.begin(SdStorage::Access::Exclusive)) {
        sd.end();
        return Result::Busy;
    }
    bool ok = false;
    if (!observation.empty()) {
        const auto tmp = clock_path + ".part";
        SdStorage::Writer out;
        ok = sd.ensure_parent(clock_path.c_str()) && out.open(sd, tmp.c_str());
        for (size_t off = 0; ok && off < observation.size(); off += SdStorage::WRITE_CHUNK_BYTES)
            ok = out.write(reinterpret_cast<const uint8_t *>(observation.data()) + off,
                           std::min(SdStorage::WRITE_CHUNK_BYTES, observation.size() - off));
        ok = ok && out.finish(observation.size()) &&
             !sd.publish_file(tmp.c_str(), clock_path.c_str(), false, nullptr);
        std::string().swap(observation);
    } else if (history.step == Step::Stat) {
        final_path = std::string(Root) + "/" + source + "/" + std::string(history.id, 8) + "/" +
                     history.id + ".bin";
        part_path = final_path + "." + std::to_string(history.size) + ".part";
        bool conflict = false;
        ok = sd.ensure_parent(final_path.c_str()) && sd.run([&](fs::FS &fs) {
            if (fs.exists(final_path.c_str())) {
                auto final = fs.open(final_path.c_str());
                if (!final) return false;
                conflict = final.isDirectory() || final.size() != history.size;
                history.resume(true, 0, false);
                return true;
            }
            const bool has = fs.exists(part_path.c_str());
            auto part = has ? fs.open(part_path.c_str()) : fs::File{};
            if (has && (!part || part.isDirectory())) return false;
            has_partial = has;
            history.resume(false, has ? part.size() : 0, has);
            return true;
        });
        if (conflict) Log::logf(CAT_OXI, LOG_WARN, "Keeping conflicting SD recording %s\n", history.id);
        input_revision = SdStorage::files_revision(SdStorage::FileScope::Oximetry);
    } else if (input_revision != SdStorage::files_revision(SdStorage::FileScope::Oximetry)) {
        // A new connection must reopen the ring file against the current card.
        ok = false;
    } else if (history.step == Step::Write) {
        SdStorage::Writer out;
        ok = out.open(sd, part_path.c_str(), history.offset, has_partial) &&
             out.write(block, block_bytes) && out.finish(history.offset + block_bytes);
        if (ok) {
            has_partial = true;
            history.written(now, block_bytes);
        }
    } else if (history.step == Step::Publish) {
        ok = !sd.publish_file(part_path.c_str(), final_path.c_str(), false, nullptr);
        if (ok) {
            history.step = Step::Select;
            Log::logf(CAT_OXI, LOG_INFO, "Saved %s\n", final_path.c_str());
        }
    }
    sd.end();
    return ok ? Result::Done : Result::Failed;
}

bool reply(Command cmd, uint32_t now, Sample sample) {
    if (rx[0] != 0x55 || rx[2] != uint8_t(~rx[1]) || crc8_ccitt(rx, want - 1) != rx[want - 1])
        return false;
    const uint8_t *p = rx + 7;
    const size_t n = want - 8;
    if (!history.enabled &&
        (cmd == Open || cmd == Read || cmd == Close || (cmd == Info && clock_step != Clock::NeedInfo))) {
        if (cmd == Open && !rx[1]) remote_open = true;
        if (cmd == Close) remote_open = false;
        return true;
    }
    if (rx[1]) {
        if (cmd == Open) {
            history.skip();
            return true;
        }
        if (cmd == Info && clock_step == Clock::NeedInfo) {
            clock_step = Clock::Done;
            return true;
        }
        return false;
    }
    switch (cmd) {
    case Live:
        if (n < 12) return false;
        charging = p[8] == 1 || p[8] == 2;
        history.contact((p[11] & 1) != 0, charging, now);
        sample(p, charging);
        if (!probed) {
            probed = true;
            clock_step = charging || rx == live_rx ? Clock::Done : Clock::NeedInfo;
        }
        break;
    case Info: {
        bool initial = clock_step == Clock::NeedInfo;
        if (!info(p, n, initial, now)) {
            if (!initial) return false;
            clock_step = Clock::Done;
            Log::logf(CAT_OXI, LOG_WARN, "O2Ring clock not set: invalid observation\n");
        }
        break;
    }
    case Open:
        remote_open = true;
        return n == 4 && history.opened(SdStorage::get_le32(p));
    case Read:
        if (!history.block_matches(SdStorage::get_le16(rx + 3), n)) return false;
        memcpy(block, p, n);
        block_bytes = n;
        history.step = Step::Write;
        break;
    case Close:
        remote_open = false;
        if (history.step == Step::Close) history.step = history.publish ? Step::Publish : Step::Select;
        break;
    default:
        break;
    }
    return true;
}
}

void begin(const char *address) {
    end();
    peer = source = address;
    source.erase(std::remove(source.begin(), source.end(), ':'), source.end());
    rx = static_cast<uint8_t *>(aircannect::Memory::alloc_large(Capacity));
    if (!rx) rx = live_rx;
    clock_step = Clock::Probe;
}

void end() {
    portENTER_CRITICAL(&mux);
    listening = false;
    portEXIT_CRITICAL(&mux);
    if (rx != live_rx) aircannect::Memory::free(rx);
    rx = nullptr;
    history = {};
    std::string().swap(observation);
    serial.clear();
    pending = None;
    probed = remote_open = charging = false;
}

void downloads(bool enabled) {
    enabled &= rx != live_rx;
    if (history.enabled == enabled) return;
    history.enabled = enabled;
    history.stop();
    history.window = Import::Unknown;
}

bool keep_connected(uint32_t now) {
    return history.needs_connection(now);
}

bool off_finger_timeout(uint32_t now) {
    return history.enabled && history.window == Import::Removed && now - history.idle_since >= 30000;
}

void notify(const uint8_t *data, size_t n) {
    portENTER_CRITICAL(&mux);
    if (listening) {
        const size_t cap = rx == live_rx ? sizeof(live_rx) : Capacity;
        if (n > cap - used)
            bad_frame = true;
        else {
            memcpy(rx + used, data, n);
            used += n;
            if (!want && used >= 7) want = 8U + SdStorage::get_le16(rx + 5);
            bad_frame = want && (want > cap || used > want);
        }
        if (bad_frame || (want && want == used)) listening = false;
    }
    portEXIT_CRITICAL(&mux);
}

bool poll(uint32_t now, Send send, Sample sample) {
    if (!rx) return false;
    if (pending != None) {
        portENTER_CRITICAL(&mux);
        const bool waiting = listening, bad = bad_frame;
        portEXIT_CRITICAL(&mux);
        if (waiting) return now - sent < 1500;
        Command cmd = pending;
        pending = None;
        if (bad || !reply(cmd, now, sample)) return false;
    }

    if (!probed || now - last_live >= 2000) {
        last_live = now;
        return send_command(send, Live, now);
    }
    if (clock_step == Clock::NeedInfo) return send_command(send, Info, now);
    if (!observation.empty() || history.step == Step::Stat || history.step == Step::Write ||
        history.step == Step::Publish) {
        const bool saving = clock_step == Clock::Saving;
        auto result = storage(now);
        if (result == Result::Busy) return true;
        if (saving) {
            clock_step = Clock::Done;
            if (result == Result::Done && !charging && WiFiSetup::time_synced()) {
                char json[48];
                time_t t = time(nullptr);
                tm local{};
                if (localtime_r(&t, &local)) {
                    const auto n =
                        strftime(json, sizeof(json), "{\"SetTIME\":\"%Y-%m-%d,%H:%M:%S\"}", &local);
                    if (n) return send_command(send, Set, now, reinterpret_cast<uint8_t *>(json), n);
                }
            }
            if (result == Result::Failed)
                Log::logf(CAT_OXI, LOG_WARN, "O2Ring clock not set: observation not saved\n");
        } else if (result == Result::Failed)
            return false;
    }
    const Command cmd = remote_open && history.step == Step::Idle ? Close : history.next(now);
    if (cmd == None) return true;
    return send_command(send, cmd, now, cmd == Open ? reinterpret_cast<uint8_t *>(history.id) : nullptr,
                        cmd == Open ? 15 : 0);
}
}
#endif

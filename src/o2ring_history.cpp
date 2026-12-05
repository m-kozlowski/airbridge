#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "o2ring_history.h"
#include "air10_clock.h"
#include "crc.h"
#include "debug_log.h"
#include "json_util.h"
#include "sd_storage.h"
#include "ring_bin_layout.h"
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
uint32_t sent;
OxiBleMeasurement::ViatomLive viatom;
uint32_t input_revision;
constexpr size_t Capacity = 8 + 16 * (UINT8_MAX + 1); // Envelope plus a padded 255-entry OxyII list.
uint8_t live_rx[64];
uint8_t *rx;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
size_t used, want;
bool listening, bad_frame;
uint8_t block[Import::Block];
size_t block_bytes;

enum class SStep { Idle, CloseForList, List, Footer, Release };
struct {
    SStep step = SStep::Idle;
    bool need_identity = true, need_clock = true, removed = false;
    int64_t rtc = 0;
    WiFiSetup::WallTime wall{};
    uint32_t rtt = 0, size = 0, read_offset = 0;
} modern;
uint8_t expected_opcode, expected_seq;

void listen(uint8_t cmd = 0, uint8_t seq = 0) {
    portENTER_CRITICAL(&mux);
    used = want = 0;
    bad_frame = false;
    listening = true;
    expected_opcode = cmd;
    expected_seq = seq;
    portEXIT_CRITICAL(&mux);
}

bool send_command(Send send, Command cmd, uint32_t now, const uint8_t *data = nullptr, size_t n = 0) {
    listen();
    pending = cmd;
    sent = now;
    return send(cmd, cmd == Read ? history.offset / Import::Block : 0, data, n);
}

int64_t rtc_seconds(int y, int m, int d, int h, int i, int s) {
    char date[10], tic[8];
    if (y < 2000 || y > 2099 ||
        snprintf(date, sizeof(date), "%02d%02d%04d", d, m, y) != 8 ||
        snprintf(tic, sizeof(tic), "%02d%02d%02d", h, i, s) != 6) return 0;
    Air10Clock::Calendar civil;
    return Air10Clock::parse_calendar(date, tic, civil) ? Air10Clock::civil_seconds(civil) : 0;
}

void identify(std::string_view sn) {
    if (valid_source(sn)) serial = source = sn;
}

bool observe_clock(std::string_view ids, int64_t rtc, WiFiSetup::WallTime wall, uint32_t rtt) {
    if (!rtc || wall.source == WiFiSetup::ClockSource::Unknown || wall.seconds < 1704067200) return false;
    char month[12], zone[8];
    time_t t = wall.seconds;
    tm local{};
    if (!localtime_r(&t, &local) ||
        !strftime(month, sizeof(month), "%Y/%m", &local) || !strftime(zone, sizeof(zone), "%z", &local))
        return false;

    const int64_t utc = t * INT64_C(1000) + wall.milliseconds;
    aircannect::JsonAllocator alloc;
    JsonDocument obs(&alloc);
    obs["FileList"] = ids;
    obs["utc_ms"] = utc;
    obs["ring_minus_utc_s"] = rtc - t;
    obs["reference"] = wall.source == WiFiSetup::ClockSource::Ntp ? "ntp" : "resmed";
    obs["ble"] = peer;
    if (!serial.empty()) obs["serial"] = serial;
    obs["local_offset"] = zone;
    obs["rtt_ms"] = rtt;
    observation.clear();
    if (obs.overflowed() || serializeJson(obs, observation) != measureJson(obs)) {
        observation.clear();
        return false;
    }
    clock_path =
        std::string(Root) + "/" + source + "/clock/" + month + "/" + std::to_string(utc) + ".json";
    return true;
}

bool info(const uint8_t *p, size_t n, bool before_set, uint32_t now) {
    aircannect::JsonAllocator alloc;
    JsonDocument doc(&alloc);
    if (deserializeJson(doc, p, n)) return false;
    const auto names = doc["FileList"].as<JsonString>();
    if (names.isNull()) return false;
    std::string_view ids(names.c_str(), names.size());
    identify(doc["SN"] | "");
    if (!before_set) history.listed(ids);
    const char *clock = doc["CurTIME"] | "";
    int y, m, d, h, i, s;
    const uint32_t rtt = now - sent;
    if (strlen(clock) != 19 || sscanf(clock, "%4d-%2d-%2d,%2d:%2d:%2d", &y, &m, &d, &h, &i, &s) != 6 ||
        !observe_clock(ids, rtc_seconds(y, m, d, h, i, s), WiFiSetup::wall_time_at(sent + rtt / 2), rtt))
        return !before_set;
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
        final_path = OximetryCsv::source_day(source, std::string_view(history.id, 8)) + "/" +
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

void stage_block(const uint8_t *p, size_t n) {
    memcpy(block, p, n);
    block_bytes = n;
    history.step = Step::Write;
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
    case Live: {
        if (n < 12) return false;
        const auto reading = viatom.read(p, now);
        charging = reading.charging;
        history.contact(reading.worn, charging, now);
        sample(reading);
        if (!probed) {
            probed = true;
            clock_step = charging || rx == live_rx ? Clock::Done : Clock::NeedInfo;
        }
        break;
    }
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
        stage_block(p, n);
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

void begin(const char *address, bool byte_addressed) {
    end();
    peer = source = address;
    source.erase(std::remove(source.begin(), source.end(), ':'), source.end());
    rx = static_cast<uint8_t *>(aircannect::Memory::alloc_large(Capacity));
    if (!rx) rx = live_rx;
    viatom = {};
    clock_step = Clock::Probe;
    history.byte_addressed = byte_addressed;
    modern = {};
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

namespace Oxyii {
void expect(uint8_t cmd, uint8_t sequence) {
    listen(cmd, sequence);
}

uint8_t *take_frame(size_t &length) {
    portENTER_CRITICAL(&mux);
    length = !listening && used == want ? used : 0;
    if (length) used = want = 0;
    portEXIT_CRITICAL(&mux);
    return length ? rx : nullptr;
}

void contact(bool measured, uint8_t state, bool on_charger, uint32_t now) {
    // T8520 reports state 3 while serving a file, including on an unworn ring.
    bool worn = measured || (state && !(state == 3 && remote_open && modern.removed));
    modern.removed = on_charger || !worn;
    history.contact(worn, on_charger, now);
    if (!modern.removed) {
        modern.step = SStep::Idle;
        modern.rtc = 0;
    }
}

bool next(uint32_t now, Request &r) {
    r = {};
    if (rx == live_rx) return true;
    if (modern.need_identity) {
        modern.need_identity = false;
        r.cmd = Identity;
        return true;
    }
    if (!observation.empty()) {
        const auto result = storage(now);
        if (result == Result::Done && modern.removed && WiFiSetup::time_synced()) r.cmd = SetTime;
        if (result == Result::Failed)
            Log::logf(CAT_OXI, LOG_WARN, "O2Ring-S clock not set: observation not saved\n");
        return true;
    }
    if (!modern.removed) {
        if (remote_open) r.cmd = Close;
        return true;
    }
    if (modern.step == SStep::CloseForList || modern.step == SStep::Release)
        r.cmd = Close;
    else if (modern.step == SStep::List)
        r.cmd = List;
    else if (remote_open && history.step == Step::Idle) {
        modern.step = SStep::Release;
        r.cmd = Close;
    } else if (modern.step == SStep::Footer) {
        r.cmd = Read;
        SdStorage::put_le32(r.payload, modern.size - RingBinLayout::SFooter);
        r.length = 4;
    } else if (history.step == Step::Stat || history.step == Step::Write ||
               history.step == Step::Publish) {
        return storage(now) != Result::Failed;
    } else {
        const auto work = history.next(now);
        if (work == O2Ring::Info || (modern.need_clock && !history.enabled)) {
            modern.step = SStep::CloseForList;
            r.cmd = modern.need_clock ? Identity : Close;
            modern.need_clock = false;
        } else if (work == O2Ring::Open) {
            r.cmd = Open;
            memcpy(r.payload, history.id, 14);
            r.length = sizeof(r.payload); // 16-byte name followed by file type 0.
        } else if (work == O2Ring::Read) {
            r.cmd = Read;
            modern.read_offset = history.offset;
            SdStorage::put_le32(r.payload, modern.read_offset);
            r.length = 4;
        } else if (work == O2Ring::Close)
            r.cmd = Close;
    }
    return true;
}

bool reply(uint8_t cmd, uint8_t *p, size_t n, uint32_t sent_ms, uint32_t now) {
    if (cmd == Close) {
        remote_open = false;
        if (modern.step == SStep::CloseForList)
            modern.step = SStep::List;
        else {
            if (modern.step == SStep::Idle && history.step == Step::Close)
                history.step = history.publish ? Step::Publish : Step::Select;
            modern.step = SStep::Idle;
        }
        return true;
    }
    if (cmd == Identity) {
        if (n >= 38 && p[37] <= n - 38) identify({reinterpret_cast<const char *>(p + 38), p[37]});
        if (modern.step == SStep::CloseForList && modern.removed) {
            modern.rtc =
                n >= 32 ? rtc_seconds(SdStorage::get_le16(p + 24), p[26], p[27], p[28], p[29], p[30]) : 0;
            modern.rtt = now - sent_ms;
            modern.wall = WiFiSetup::wall_time_at(sent_ms + modern.rtt / 2);
        }
        return true;
    }
    if (cmd == Open) remote_open = true;
    if (!modern.removed) return true;
    if (cmd == List) {
        if (!n || n != 1u + 16u * p[0]) return false;
        const size_t count = p[0];
        for (size_t i = 0; i < count; ++i) {
            const auto *slot = p + 1 + 16 * i;
            if (slot[14] || slot[15] ||
                std::string_view(reinterpret_cast<const char *>(slot), 14)
                        .find_first_not_of("0123456789") != std::string_view::npos)
                return false;
            memmove(p + 15 * i, slot, 14);
            p[15 * i + 14] = ',';
        }
        const std::string_view ids(reinterpret_cast<const char *>(p), 15 * count);
        if (history.step == Step::List) history.listed(ids);
        if (modern.rtc) observe_clock(ids, modern.rtc, modern.wall, modern.rtt);
        modern.rtc = 0;
        modern.step = SStep::Idle;
        return true;
    }
    if (!history.enabled) {
        modern.step = remote_open ? SStep::Release : SStep::Idle;
        return true;
    }
    if (cmd == Open) {
        modern.size = n >= 4 ? SdStorage::get_le32(p) : 0;
        if (modern.size >= RingBinLayout::SMinSize) {
            modern.step = SStep::Footer;
            return true;
        }
    } else if (cmd == Read && modern.step == SStep::Footer) {
        if (RingBinLayout::s_footer_matches(p, n, modern.size)) {
            modern.step = SStep::Idle;
            return history.opened(modern.size);
        }
    } else if (cmd == Read) {
        if (history.step != Step::Read || modern.read_offset != history.offset || !n ||
            n > std::min(Import::Block, history.size - history.offset))
            return false;
        stage_block(p, n);
        return true;
    } else
        return false;

    // Size alone does not mean the ring has finished writing the recording.
    history.skip();
    modern.step = SStep::Release;
    return true;
}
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
        if (bad_frame || (want && want == used)) {
            // A late key offer must reach the BLE worker even after the plaintext timeout.
            const bool auth = !bad_frame && used >= 8 && rx[0] == 0xa5 && rx[1] == 0xff &&
                              rx[2] == 0 && rx[3] == 1 && rx[4] == 0;
            const bool wrong_reply = expected_opcode && !auth &&
                (bad_frame || rx[0] != 0xa5 || rx[1] != expected_opcode || rx[2] != uint8_t(~rx[1]) ||
                 (Oxyii::file_command(rx[1]) && (rx[3] != 1 || rx[4] != expected_seq)));
            if (wrong_reply) {
                used = want = 0;
                bad_frame = false;
            } else listening = false;
        }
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

    if (viatom.take_poll(now)) return send_command(send, Live, now);
    if (!probed || !viatom.room_for_history(now)) return true;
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

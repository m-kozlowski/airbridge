#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

namespace O2Ring {

inline bool model(const char *name) {
    if (!strncmp(name, "O2 ", 3) || !strncmp(name, "O2M ", 4)) {
        const char *number = strchr(name, ' ') + 1;
        return strlen(number) == 4 && strspn(number, "0123456789") == 4;
    }
    return !strcmp(name, "O2Ring") || (!strncmp(name, "O2Ring ", 7) && name[7] >= '0' && name[7] <= '9');
}

inline bool oxyii_model(std::string_view name) {
    for (std::string_view model : {"O2Ring S", "O2Ring-S", "SHQO2Pro", "S8-AW"}) {
        if (name == model || (name.size() > model.size() && name.substr(0, model.size()) == model &&
            (name[model.size()] == ' ' || name[model.size()] == '_'))) return true;
    }
    return name.substr(0, 6) == "T8520_";
}

inline bool supports_recordings(const char *name) { return model(name) || oxyii_model(name); }

inline bool valid_source(std::string_view sn) {
    return !sn.empty() && sn.size() <= 32 &&
           sn.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") ==
               sn.npos;
}

enum Command : uint8_t { None, Open = 3, Read, Close, Info = 0x14, Set = 0x16, Live };
enum class Step { Idle, Settle, Recheck, List, Select, Open, Stat, Read, Write, Close, Publish };

// Legacy replies identify the block, not the command. Only the BLE worker
// advances the import; the next READ follows the confirmed SD write.
struct Import {
    static constexpr uint32_t Block = 512;
    Step step = Step::Idle;
    std::string list;
    size_t cursor = 0, retry_from = SIZE_MAX;
    char id[15]{};
    uint32_t offset = 0, size = 0;
    bool enabled = false, publish = false, recheck = false;
    bool byte_addressed = false;
    enum Window { Unknown, Worn, Removed, Charging } window = Unknown;
    uint32_t idle_since = 0, last_contact = 0, last_write = 0;
    bool wrote = false;

    void stop() {
        step = Step::Idle;
        std::string().swap(list);
        cursor = offset = size = 0;
        retry_from = SIZE_MAX;
        wrote = recheck = publish = false;
    }

    void contact(bool worn, bool charging, uint32_t now) {
        last_contact = now;
        if (!enabled) return;
        const Window next = charging ? Charging : worn ? Worn : Removed;
        if (next != window) {
            if (next == Worn)
                stop();
            else if (window == Unknown || window == Worn) {
                idle_since = now;
                step = Step::Settle;
                recheck = window == Worn;
            } else if (step == Step::Idle) {
                idle_since = now;
                step = Step::List;
            }
            window = next;
        }
        if (step == Step::Settle && now - idle_since >= 12000) step = Step::List;
    }

    bool needs_connection(uint32_t now, bool waiting = false) const {
        return step != Step::Idle && now - last_contact < 10000 &&
               (waiting || now - idle_since < 30000 || (wrote && now - last_write < 3000));
    }

    void listed(std::string_view ids) {
        const size_t checked = std::min(std::min(cursor, retry_from), list.size());
        if (ids != list) {
            const auto end = std::mismatch(ids.begin(), ids.end(), list.begin(), list.end()).first;
            const auto comma = ids.substr(0, end - ids.begin()).rfind(',');
            cursor = comma == ids.npos ? 0 : std::min(checked, comma + 1);
            list.assign(ids.data(), ids.size());
        } else
            cursor = checked;
        retry_from = SIZE_MAX;
        step = Step::Select;
    }

    Command next(uint32_t now) {
        if (recheck && (step == Step::Select || step == Step::Recheck) && now - idle_since >= 25000) {
            recheck = false;
            step = Step::List;
        }
        if (step == Step::Select) {
            while (cursor < list.size()) {
                const auto rest = std::string_view(list).substr(cursor);
                const auto name = rest.substr(0, rest.find(','));
                cursor += name.size() + 1;
                if (name.size() != 14 || name.find_first_not_of("0123456789") != name.npos) continue;
                memcpy(id, name.data(), 14);
                offset = size = 0;
                publish = false;
                step = Step::Open;
                break;
            }
            if (step == Step::Select) {
                if (recheck)
                    step = Step::Recheck;
                else
                    stop();
            }
        }
        switch (step) {
        case Step::List:
            return Info;
        case Step::Open:
            return Open;
        case Step::Read:
            return Read;
        case Step::Close:
            return Close;
        default:
            return None;
        }
    }

    void skip() {
        retry_from = std::min(retry_from, cursor - 15);
        step = Step::Select;
    }

    bool opened(uint32_t length) {
        if (!length || (!byte_addressed && length > Block * 65536U)) return false;
        size = length;
        step = Step::Stat;
        return true;
    }

    void resume(bool exists, uint64_t partial, bool has_partial) {
        publish = !exists && partial <= size;
        if (!publish) {
            step = Step::Close;
            return;
        }
        if (!has_partial) recheck = false;
        offset = static_cast<uint32_t>(partial);
        if (!byte_addressed && offset != size) offset -= offset % Block;
        step = offset == size ? Step::Close : Step::Read;
    }

    bool block_matches(uint16_t index, size_t bytes) const {
        return step == Step::Read && index == offset / Block && bytes == std::min(Block, size - offset);
    }

    void written(uint32_t now, size_t bytes) {
        offset += bytes;
        last_write = now;
        wrote = true;
        step = offset == size ? Step::Close : Step::Read;
    }
};
}

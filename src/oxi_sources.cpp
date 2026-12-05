#include "oxi_sources.h"
#if AB_STORAGE_HAS_SDCARD
#include "oximetry_csv.h"
#include <algorithm>
#include <mutex>
#include <string_view>

namespace OxiSources {
namespace {
std::mutex mutex;
struct Entry {
    char id[39]{}, serial[33]{}, name[32]{};
    int64_t last = 0;
    bool known = false;

    void forget() {
        known = false;
        name[0] = 0;
        if (!last) *this = {};
    }
} entries[Limit];

Entry *slot(const char *id, int64_t time, bool pin) {
    Entry *free = nullptr, *oldest = nullptr;
    for (auto &e : entries) {
        if (!strcmp(e.id, id)) return &e;
        if (!*e.id) { if (!free) free = &e; }
        else if (!e.known && (!oldest || e.last < oldest->last ||
                 (e.last == oldest->last && strcmp(e.id, oldest->id) > 0))) oldest = &e;
    }
    auto *e = free ? free : oldest;
    if (!e || (!free && !pin && (time < e->last || (time == e->last && strcmp(id, e->id) > 0))))
        return nullptr;
    *e = {};
    strlcpy(e->id, id, sizeof(e->id));
    return e;
}
}

ArchiveUpdate::ArchiveUpdate() {
    mutex.lock();
    for (auto &e : entries) {
        if (!e.known) e = {};
        else { e.last = 0; e.serial[0] = 0; }
    }
}

ArchiveUpdate::~ArchiveUpdate() { mutex.unlock(); }

void ArchiveUpdate::recording(const char *id, const char *serial, int64_t utc_ms) {
    if (!*id || !strcmp(id, "udp")) return;
    if (auto *e = slot(id, utc_ms, false)) {
        if (*serial) strlcpy(e->serial, serial, sizeof(e->serial));
        if (utc_ms > e->last) e->last = utc_ms;
    }
}

void set_known(const char *address, const char *name) {
    char id[17];
    if (!OximetryCsv::ble_source(address, id)) return;
    std::lock_guard<std::mutex> lock(mutex);
    if (auto *e = slot(id, 0, true)) {
        e->known = true;
        if (*name) strlcpy(e->name, name, sizeof(e->name));
    }
}

void forget_known(const char *address) {
    char id[17];
    if (!OximetryCsv::ble_source(address, id)) return;
    std::lock_guard<std::mutex> lock(mutex);
    for (auto &e : entries) {
        if (strcmp(e.id, id)) continue;
        e.forget();
        break;
    }
}

void clear_known() {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto &e : entries) e.forget();
}

uint16_t ring_number(const char *device, const char *serial) {
    auto four_digits = [](std::string_view digits) -> uint16_t {
        if (digits.size() != 4) return 0;
        unsigned n = 0;
        for (char c : digits) {
            if (c < '0' || c > '9') return 0;
            n = n * 10 + unsigned(c - '0');
        }
        return uint16_t(n + 1);
    };
    const std::string_view sn(serial);
    if (sn.size() >= 4) {
        const auto number = four_digits(sn.substr(sn.size() - 4));
        if (number) return number;
    }
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto &e : entries) {
        if (!e.known || strcmp(e.id, device)) continue;
        const std::string_view name(e.name);
        const auto sep = name.rfind(' ');
        if (sep == name.npos) return 0;
        const auto model = name.substr(0, sep);
        auto tail = name.substr(sep + 1);
        if (model == "O2Ring S" || model == "O2Ring-S") {
            // O2Ring S A00513 advertises ring number 0513.
            if (tail.size() == 6 && tail[0] == 'A' && tail[1] >= '0' && tail[1] <= '9')
                tail.remove_prefix(2);
        } else if (model != "O2Ring" && model != "O2" && model != "O2M" &&
                   model != "Checkme O2" && model != "Checkme O2 Max") return 0;
        return four_digits(tail);
    }
    return 0;
}

void snapshot(Snapshot &out) {
    std::lock_guard<std::mutex> lock(mutex);
    uint8_t order[Limit];
    static_assert(Limit <= UINT8_MAX);
    out.count = 0;
    for (size_t i = 0; i < Limit; ++i)
        if (*entries[i].id) order[out.count++] = i;

    std::sort(order, order + out.count, [](uint8_t a, uint8_t b) {
        const auto &left = entries[a], &right = entries[b];
        if (left.known != right.known) return left.known;
        if (left.last != right.last) return left.last > right.last;
        return strcmp(left.id, right.id) < 0;
    });
    for (size_t i = 0; i < out.count; ++i) {
        const auto &e = entries[order[i]];
        auto &c = out.choices[i];
        strlcpy(c.id, e.id, sizeof(c.id));
        strlcpy(c.name, *e.name ? e.name : *e.serial ? e.serial : e.id, sizeof(c.name));
    }
}
}
#endif

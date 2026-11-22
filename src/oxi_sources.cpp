#include "oxi_sources.h"
#if AB_STORAGE_HAS_SDCARD
#include "oximetry_csv.h"
#include <algorithm>
#include <mutex>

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

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace OxiExport {
struct Day {
    char source[33]{};
    uint32_t date = 0;
    bool operator==(const Day &b) const { return date == b.date && !strcmp(source,b.source); }
};
struct Change {
    Day day;
    uint32_t generation = 0;
    int64_t from = 0, to = 0;
};
static_assert(sizeof(Change) == 64);

// Part of the registry root: eviction raises the oldest usable checkpoint.
// Old and new UTC windows remain separate when they do not overlap.
struct Changes {
    static constexpr unsigned Limit = 16;
    uint32_t format = 0, floor = 0, count = 0;
    Change entries[Limit]{};
    void reset(uint32_t generation) { floor = generation; count = 0; format = 1; }
    void add(const Day &day, uint32_t generation, int64_t from = 0, int64_t to = 0) {
        for (unsigned i=0; i<count; ++i) {
            auto &e=entries[i];
            if (e.generation!=generation || !(e.day==day)) continue;
            if (!from && !to) return;
            if ((!e.from && !e.to) || (from<=e.to && e.from<=to)) {
                if (!e.from && !e.to) { e.from=from; e.to=to; }
                else { e.from=std::min(e.from,from); e.to=std::max(e.to,to); }
                return;
            }
        }
        if (count==Limit) {
            floor=std::max(floor,entries[0].generation);
            std::move(entries+1,entries+count,entries);
            --count;
        }
        entries[count++]={day,generation,from,to};
    }
};
struct View {
    uint64_t archive = 0;
    uint32_t generation = 0;
    Changes changes;
};
// One copy of the registry owner's published export state. An unavailable
// view authorizes only the existing full inventory, never a checkpoint.
bool changes(View &out);
}

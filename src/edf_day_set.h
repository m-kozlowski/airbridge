#pragma once

#include <algorithm>
#include <iterator>
#include <stdint.h>

// Overflow conservatively includes every date.
struct EdfDaySet {
    uint16_t dates[32] = {};
    uint8_t count = 0;
    bool full = false;

    bool contains(uint16_t day) const {
        return full || std::find(dates, dates + count, day) != dates + count;
    }

    void add(uint16_t day) {
        if (!day || contains(day)) return;
        if (count == std::size(dates)) full = true;
        else dates[count++] = day;
    }
};

#pragma once

#include <string_view>

namespace EdfSessionName {

// Only the spelling of YYYYMMDD_HHMMSS. The therapy day may differ
// from the start date. Calendar conversion belongs to Air10Clock.
constexpr bool digits(std::string_view value) {
    for (char c : value)
        if (c < '0' || c > '9') return false;
    return true;
}

constexpr bool day(std::string_view value) {
    return value.size() == 8 && digits(value);
}

constexpr bool prefix(std::string_view value) {
    return value.size() == 15 && value[8] == '_' && day(value.substr(0, 8)) &&
           digits(value.substr(9));
}

// Fixed-width records must include their terminators even after a torn write.
constexpr bool valid(const char (&date)[9], const char (&name)[16]) {
    return !date[8] && !name[15] && day({date, 8}) && prefix({name, 15});
}

// Each producer validates its own suffix. A seventh time digit is not one.
constexpr bool has_prefix(std::string_view name) {
    return prefix(name.substr(0, 15)) && (name.size() == 15 || name[15] < '0' || name[15] > '9');
}

}  // namespace EdfSessionName

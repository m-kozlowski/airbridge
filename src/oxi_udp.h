#pragma once

#include <string_view>

namespace OxiUdp {
inline constexpr size_t IdBytes = 12;
inline constexpr std::string_view Prefix = "udp-";
inline constexpr char Legacy[] = "udp";
using Source = char[Prefix.size() + IdBytes + 1];

inline bool valid_id(std::string_view id) {
    return !id.empty() && id.size() <= IdBytes && id.front() != '-' && id.front() != '_' &&
           id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_-") == id.npos;
}

inline bool is_source(std::string_view source) {
    return source == Legacy ||
           (source.substr(0, Prefix.size()) == Prefix && valid_id(source.substr(Prefix.size())));
}

void init();
}

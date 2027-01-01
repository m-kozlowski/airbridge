#pragma once

#include "oxi_udp.h"
#include <cctype>
#include <cstdio>
#include <cstring>

namespace OxiId {
// Include the legacy union of three bonds and three known peers.
constexpr size_t KnownBle = 6;
constexpr size_t BleLinks = 2;
constexpr size_t NamedUdp = 16;
using Id = char[17];  // ble- plus six hex octets, or udp- plus a v2 id.
static_assert(sizeof(Id) == sizeof(OxiUdp::Source));

inline bool live_source(std::string_view s) {
    return OxiUdp::is_source(s) || (s.size() == 16 && s.substr(0, 4) == "ble-" &&
                                   s.substr(4).find_first_not_of("0123456789abcdef") == s.npos);
}

inline void address(const uint8_t *bytes, char (&addr)[18]) {
    snprintf(addr, sizeof(addr), "%02x:%02x:%02x:%02x:%02x:%02x",
             bytes[5], bytes[4], bytes[3], bytes[2], bytes[1], bytes[0]);
}

inline bool ble_source(std::string_view address, Id &id) {
    if (address.size() != 17) return false;
    memcpy(id, "ble-", 4);
    size_t n = 4;
    for (size_t i = 0; i < address.size(); ++i) {
        const unsigned char c = address[i];
        if (i % 3 == 2) {
            if (c != ':') return false;
        } else if (isxdigit(c)) id[n++] = tolower(c);
        else return false;
    }
    id[n] = 0;
    return true;
}
}

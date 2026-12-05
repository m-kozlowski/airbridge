#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace Pc60fw {
inline bool model(const char *name) {
    if (!name) return false;
    for (const char *prefix : {"POD-1", "S5W", "PC-60FW", "POD-1W"}) {
        const size_t n = strlen(prefix);
        if (!strncmp(name, prefix, n) && (!name[n] || strchr(" _-", name[n]))) return true;
    }
    return false;
}

class Frames {
    uint8_t bytes[4 + UINT8_MAX]{};
    size_t used = 0;
public:
    void reset() { used = 0; }

    template<class Sample> void append(const uint8_t *input, size_t length, Sample sample) {
        while (length) {
            const size_t take = std::min(length, sizeof(bytes) - used);
            memcpy(bytes + used, input, take);
            used += take;
            input += take;
            length -= take;

            size_t pos = 0;
            while (pos < used) {
                const auto *f = bytes + pos;
                const size_t left = used - pos;
                if (f[0] != 0xaa || (left >= 2 && f[1] != 0x55)) { ++pos; continue; }
                if (left < 4) break;
                const size_t size = 4U + f[3];
                if (left < size) break;
                uint8_t crc = 0;
                for (size_t i = 0; i < size; ++i) {
                    crc ^= f[i];
                    for (unsigned bit = 0; bit < 8; ++bit)
                        crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
                }
                if (crc || f[3] < 2) { ++pos; continue; }
                pos += size;
                if (f[2] == 0x0f && f[4] == 1 && f[3] >= 8)
                    sample(f[5], uint16_t(f[6] | uint16_t(f[7]) << 8), f[8] ? f[8] / 10.0f : -1.0f);
            }
            used -= pos;
            if (used && pos) memmove(bytes, bytes + pos, used);
        }
    }
};
}

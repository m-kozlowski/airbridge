#pragma once
#include "sd_storage.h"
#include <cstring>

namespace O2Ring {
struct RingBinLayout {
    bool oxyii = false;
    static constexpr size_t SHeader = 10, SStride = 3, SFooter = 48;
    static constexpr size_t SMinSize = SHeader + SStride + SFooter;
    static bool s_header(const uint8_t *p) {
        constexpr uint8_t header[] = {1, 3, 0, 0, 0, 0, 0, 0, 4, 0};
        return !memcmp(p, header, sizeof(header));
    }
    static bool s_footer_matches(const uint8_t *p, size_t n, uint64_t size) {
        return n == SFooter && SdStorage::get_le32(p + 4) == 0xda5a1248 &&
               p[16] == 1 && p[17] == 1 && p[18] == 3 && size >= SMinSize &&
               SHeader + uint64_t(SdStorage::get_le32(p + 12)) * SStride + SFooter == size;
    }
    size_t stride() const { return oxyii ? SStride : 5; }
    uint64_t offset(uint32_t i) const { return (oxyii ? SHeader : 40) + uint64_t(i) * stride(); }
    unsigned motion(const uint8_t *p) const { return oxyii ? 2u * p[2] : p[3]; }
};
}

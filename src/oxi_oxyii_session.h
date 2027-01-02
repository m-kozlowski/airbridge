#pragma once
#include <mbedtls/aes.h>
#include <cstddef>
#include <cstdint>

namespace OxyiiSession {
// A live reply can include the PPG waveform after the vital signs.
inline constexpr size_t LiveFrameBytes = 640;

inline constexpr uint8_t Mask[16] = {
    0xC2, 0xA7, 0xCF, 0x50, 0xDA, 0xFE, 0xD8, 0x85,
    0xA8, 0xF8, 0xF7, 0xEA, 0xC4, 0x43, 0x35, 0xF3,
};

struct Cipher {
    bool active = false;
    uint8_t key[16]{};

    bool accept(const uint8_t *data, size_t n, bool pending) {
        const bool offered = n >= 2 && (data[0] ^ Mask[0]) == 1 && (data[1] ^ Mask[1]) == sizeof(key);
        if (!offered && (n == 0 || n == 16)) return true;
        if (!pending || !offered || n < 20) return false;
        for (size_t i = 0; i < sizeof(key); ++i) key[i] = data[4+i] ^ Mask[(4+i) % 16];
        active = true;
        return true;
    }

    bool crypt(uint8_t *data, size_t n, bool encrypt) const {
        if (!n || n % 16) return false;
        mbedtls_aes_context aes;
        mbedtls_aes_init(&aes);
        int rc = encrypt ? mbedtls_aes_setkey_enc(&aes, key, 128)
                         : mbedtls_aes_setkey_dec(&aes, key, 128);
        for (size_t i = 0; !rc && i < n; i += 16) {
            rc = mbedtls_aes_crypt_ecb(&aes, encrypt ? MBEDTLS_AES_ENCRYPT : MBEDTLS_AES_DECRYPT,
                                       data+i, data+i);
        }
        mbedtls_aes_free(&aes);
        return rc == 0;
    }

    bool decode(uint8_t *data, size_t &n) const {
        if (!crypt(data, n, false)) return false;
        const size_t padding = data[n-1];
        if (!padding || padding > 16) return false;
        for (size_t i = n-padding; i < n; ++i) if (data[i] != padding) return false;
        n -= padding;
        return true;
    }
};
}

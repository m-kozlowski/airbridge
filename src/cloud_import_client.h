#pragma once

#include <algorithm>
#include <array>
#include <mbedtls/sha256.h>
#include <string.h>

#include "export_http_client.h"
#include "hex_util.h"
#include "json_util.h"

namespace aircannect {

// Check the complete server message before fitting it into a journal row.
struct ImportReason {
    char text[48];

    static ImportReason from(const char *message, const char *key) {
        if (!message || !*message || strchr(message, '@') || strcasestr(message, "avu_") ||
            strcasestr(message, "slp_") || (key && *key && strstr(message, key))) message = "refused";

        ImportReason result{};
        size_t n = std::min(strlen(message), sizeof(result.text) - 1);
        while (n && (message[n] & 0xc0) == 0x80) --n;
        for (size_t i = 0; i < n; ++i)
            result.text[i] = static_cast<unsigned char>(message[i]) < 32 ? ' ' : message[i];
        return result;
    }

    explicit operator bool() const { return text[0] != 0; }
};

struct ExportAccount {
    std::array<uint8_t, 32> fingerprint{};

    bool assign(const char *name, size_t length) {
        return mbedtls_sha256(reinterpret_cast<const uint8_t *>(name), length, fingerprint.data(), 0) == 0;
    }
};

struct ExportUuid {
    char text[37]{};
    bool assign(const char *value, size_t length);
};

inline bool ExportUuid::assign(const char *value, size_t length) {
    if (!value || length != sizeof(text) - 1) return false;
    for (size_t i = 0; i < length; ++i) {
        const bool dash = i == 8 || i == 13 || i == 18 || i == 23;
        if (dash ? value[i] != '-' : hex_nibble(value[i]) < 0) return false;
    }

    memcpy(text, value, length);
    text[length] = 0;
    return true;
}

struct ExportJsonReply {
    ExportHttpResponse response;
    JsonAllocator allocator{false};
    JsonDocument document{&allocator};

    static bool parse(ExportHttpClient &http, const ExportHttpResponse &response, JsonDocument &document,
                      int expected, const char *error) {
        if (response.status == expected) {
            const auto result = deserializeJson(document, response.body.c_str(), response.body.length());
            if (!result) return true;
            if (result == DeserializationError::NoMemory) error = "response_alloc_failed";
        }
        http.set_error(error);
        return false;
    }

    bool parse(ExportHttpClient &http, int expected, const char *error) {
        return parse(http, response, document, expected, error);
    }
};

class CloudImportClient {
public:
    virtual ~CloudImportClient() = default;
    virtual bool check_account(const char *key, ExportAccount &account,
                               const BackgroundOperationControl *operation) = 0;

    void disconnect() { http_.disconnect(); }
    const char *last_error() const { return http_.last_error(); }
    const char *last_request() const { return http_.last_request(); }
    uint32_t retry_after_ms() const { return http_.retry_after_ms(); }
    bool dropped() const { return http_.drop() != ExportHttpClient::Drop::None; }
    bool upload_active() const { return http_.upload_active(); }

protected:
    CloudImportClient(const char *host, ExportSync::Engine engine, const char *header = nullptr, const char *version = nullptr)
        : http_(host, engine, header, version) {}
    bool upload_refused(ImportReason &reason) const {
        if (upload_active() || strcmp(last_error(), "http_413")) return false;
        reason = {"file_too_large"};
        return true;
    }
    ExportHttpClient http_;
};

}  // namespace aircannect

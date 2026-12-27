#include "board.h"
#if AB_STORAGE_HAS_SDCARD

#include "aerivue_client.h"

#include <ArduinoJson.h>
#include <mbedtls/sha256.h>
#include <string_view>
#include <strings.h>

#include "hex_util.h"

namespace aircannect {
namespace {

bool parse(ExportHttpClient &http, const ExportHttpResponse &response, JsonDocument &document,
           int expected, const char *error) {
    if (response.status == expected) {
        const auto result = deserializeJson(document, response.body.c_str(), response.body.length());
        if (!result) return true;
        if (result == DeserializationError::NoMemory) error = "response_alloc_failed";
    }
    http.set_error(error);
    return false;
}

struct JsonReply {
    ExportHttpResponse response;
    JsonAllocator allocator{false};
    JsonDocument document{&allocator};
};

bool matches_path(const ExportUpload &file, JsonString path) {
    if (!path) return false;
    std::string_view expected(file.path);
    std::string_view actual(path.c_str(), path.size());

    if (!expected.empty()) {
        if (actual.size() <= expected.size() || actual.substr(0, expected.size()) != expected ||
            actual[expected.size()] != '/') return false;
        actual.remove_prefix(expected.size() + 1);
    }
    return actual == file.name;
}

}  // namespace

bool AerivueImportId::assign(const char *value, size_t length) {
    if (!value || length != sizeof(text) - 1) return false;
    for (size_t i = 0; i < length; ++i) {
        const bool dash = i == 8 || i == 13 || i == 18 || i == 23;
        if (dash ? value[i] != '-' : hex_nibble(value[i]) < 0) return false;
    }

    memcpy(text, value, length);
    text[length] = 0;
    return true;
}

AerivueImportResult::Verdict AerivueImportResult::verdict(
    bool stored, const char *recording, const char *&reason) const {
    // A missing time zone is fixable at the account, without changing any file.
    const auto refusal = [&](JsonVariantConst message, Verdict otherwise) {
        reason = message | "refused";
        if (!*reason) reason = "refused";
        return strcasestr(reason, "time zone") || strcasestr(reason, "timezone") ||
               strcasestr(reason, "time_zone") ? Verdict::Retry : otherwise;
    };
    if (state == State::Failed) return refusal(document["error"], Verdict::Failed);
    reason = "no_file_reply";
    // bytesReceived includes retransmissions, so it cannot confirm a file.
    if (!stored || state != State::Done) return Verdict::Retry;
    if (!recording) {
        const auto cpap = document["result"]["cpap"];
        reason = "missing_cpap_result";
        return cpap["sessionsImported"].is<uint32_t>() && cpap["sessionsSkipped"].is<uint32_t>()
            ? Verdict::Confirmed : Verdict::Retry;
    }

    reason = "missing_recording_result";
    JsonVariantConst match;
    for (auto item : document["result"]["oximetry"].as<JsonArrayConst>()) {
        const auto name = item["name"].as<JsonString>();
        if (!name || std::string_view(name.c_str(), name.size()) != recording) continue;
        if (!match.isNull()) return Verdict::Retry;
        match = item;
    }
    if (match["status"] == "imported") return Verdict::Confirmed;
    if (match["status"] == "refused") return refusal(match["error"], Verdict::Refused);
    return Verdict::Retry;
}

bool AerivueClient::check_account(const char *key, AerivueAccount &account,
                                  const BackgroundOperationControl *operation) {
    account = {};
    if (!key || !*key) {
        http_.set_error("not_configured");
        return false;
    }

    JsonReply reply;
    if (!http_.request("GET", "/api/v1/me", nullptr, nullptr, key, reply.response, operation) ||
        !parse(http_, reply.response, reply.document, 200, "invalid_account")) return false;

    const JsonString email = reply.document["account"]["email"].as<JsonString>();
    if (!email.size()) {
        http_.set_error("invalid_account");
        return false;
    }

    if (mbedtls_sha256(reinterpret_cast<const uint8_t *>(email.c_str()),
                       email.size(), account.fingerprint.data(), 0) != 0) {
        http_.set_error("account_hash_failed");
        return false;
    }
    return true;
}

bool AerivueClient::create(const char *key, AerivueImportId &id,
                           const BackgroundOperationControl &operation) {
    JsonReply reply;
    if (!http_.request("POST", "/api/v1/imports", nullptr, nullptr, key, reply.response, &operation) ||
        !parse(http_, reply.response, reply.document, 201, "invalid_import_id")) return false;

    const auto value = reply.document["id"].as<JsonString>();
    if (id.assign(value.c_str(), value.size())) return true;

    http_.set_error("invalid_import_id");
    return false;
}

bool AerivueClient::upload(const char *key, const AerivueImportId &id,
                           const ExportUpload &request, const char *&rejection) {
    char path[64];
    snprintf(path, sizeof(path), "/api/v1/imports/%s/files", id.text);
    JsonReply reply;
    ExportUploadResult upload;
    rejection = nullptr;

    if (!http_.upload_file(path, key, request, upload, reply.response)) {
        if (http_.upload_active() || strcmp(http_.last_error(), "http_413")) return false;
        rejection = "http_413";
        return true;
    }

    if (!parse(http_, reply.response, reply.document, 201, "invalid_file_reply")) return false;
    const auto &doc = reply.document;
    if (!doc["stored"].is<bool>() || !doc["bytes"].is<uint64_t>() ||
        doc["bytes"].as<uint64_t>() != upload.bytes ||
        !matches_path(request, doc["path"].as<JsonString>())) {
        http_.set_error("invalid_file_reply");
        return false;
    }

    if (!doc["stored"].as<bool>()) rejection = "not_stored";
    return true;
}

bool AerivueClient::process(const char *key, const AerivueImportId &id,
                            const BackgroundOperationControl &operation) {
    char path[64];
    snprintf(path, sizeof(path), "/api/v1/imports/%s/process", id.text);
    ExportHttpResponse response;
    if (!http_.request("POST", path, nullptr, nullptr, key, response, &operation)) return false;
    if (response.status == 202) return true;

    http_.set_error("invalid_process_reply");
    return false;
}

bool AerivueClient::status(const char *key, const AerivueImportId &id,
                           AerivueImportResult &result, const BackgroundOperationControl &operation) {
    char path[64];
    snprintf(path, sizeof(path), "/api/v1/imports/%s", id.text);
    ExportHttpResponse response;
    using State = AerivueImportResult::State;
    if (!http_.request("GET", path, nullptr, nullptr, key, response, &operation)) {
        if (strcmp(http_.last_error(), "http_404")) return false;
        result.state = State::Missing;
        return true;
    }

    if (!parse(http_, response, result.document, 200, "invalid_import_reply")) return false;
    const auto status = result.document["status"];
    if (status == "receiving") result.state = State::Receiving;
    else if (status == "importing") result.state = State::Importing;
    else if (status == "failed") result.state = State::Failed;
    else if (status == "done") result.state = State::Done;
    else {
        http_.set_error("unknown_import_status");
        return false;
    }
    return true;
}

}  // namespace aircannect

#endif

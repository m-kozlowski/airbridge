#pragma once

#include <array>
#include "export_http_client.h"
#include "json_util.h"

namespace aircannect {

struct AerivueAccount {
    // The upload API gives us an email address but no account number.
    std::array<uint8_t, 32> fingerprint{};
};

struct AerivueImportId {
    char text[37]{};
    bool assign(const char *value, size_t length);
};

struct AerivueImportResult {
    enum class State { Receiving, Importing, Done, Failed, Missing };
    enum class Verdict { Confirmed, Refused, Failed, Retry };
    State state = State::Receiving;

    // The reason is valid only for the lifetime of this response.
    Verdict verdict(bool stored, const char *recording, const char *&reason) const;

    JsonAllocator allocator{false};
    JsonDocument document{&allocator};
};

class AerivueClient {
public:
    bool check_account(const char *key, AerivueAccount &account,
                       const BackgroundOperationControl *operation);
    bool create(const char *key, AerivueImportId &id, const BackgroundOperationControl &operation);
    bool upload(const char *key, const AerivueImportId &id,
                const ExportUpload &request, const char *&rejection);
    bool process(const char *key, const AerivueImportId &id, const BackgroundOperationControl &operation);
    bool status(const char *key, const AerivueImportId &id,
                AerivueImportResult &result, const BackgroundOperationControl &operation);

    void disconnect() { http_.disconnect(); }
    const char *last_error() const { return http_.last_error(); }
    uint32_t retry_after_ms() const { return http_.retry_after_ms(); }
    bool dropped() const { return http_.drop() != ExportHttpClient::Drop::None; }
    bool upload_active() const { return http_.upload_active(); }

private:
    ExportHttpClient http_{"aerivue.app", "AERIVUE"};
};

}  // namespace aircannect

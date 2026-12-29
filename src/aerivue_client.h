#pragma once

#include "cloud_import_client.h"

namespace aircannect {

struct AerivueImportResult {
    enum class State { Receiving, Importing, Done, Failed, Missing };
    enum class Verdict { Confirmed, Refused, Failed, Retry };
    State state = State::Receiving;

    // The reason is valid only for the lifetime of this response.
    Verdict verdict(bool stored, const char *recording, const char *&reason) const;

    JsonAllocator allocator{false};
    JsonDocument document{&allocator};
};

class AerivueClient final : public CloudImportClient {
public:
    static constexpr ImportFormat Format{ImportFormat::Ids::Import, ImportFormat::MaxRecordings, false};

    AerivueClient() : CloudImportClient("aerivue.app", ExportSync::Engine::Aerivue) {}

    bool check_account(const char *key, ExportAccount &account,
                       const BackgroundOperationControl *operation) override;
    bool create(const char *key, ExportUuid &id, const BackgroundOperationControl &operation);
    bool upload(const char *key, const ExportUuid &id,
                const ExportUpload &request, ImportReason &rejection);
    bool process(const char *key, const ExportUuid &id, const BackgroundOperationControl &operation);
    bool status(const char *key, const ExportUuid &id,
                AerivueImportResult &result, const BackgroundOperationControl &operation);
};

}  // namespace aircannect

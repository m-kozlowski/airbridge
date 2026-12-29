#pragma once

#include <memory>

#include "cloud_import_client.h"

namespace aircannect {

struct BreathingRoomUpload {
    ImportReason refusal{};
    // Two root files and four files per Air10 session, at most 1000 parts.
    static constexpr unsigned MaxSessions = 249;
    std::unique_ptr<ExportUuid[], decltype(&Memory::free)> sessions{nullptr, Memory::free};
    unsigned count = 0;
    bool reserve(unsigned n);
    uint32_t skipped = 0;
    uint32_t deferred = 0;
};

struct BreathingRoomStatus {
    uint32_t total = 0;
    uint32_t completed = 0;
    uint32_t failed = 0;
    uint32_t waiting = 0;
};

class BreathingRoomClient final : public CloudImportClient {
public:
    static constexpr ImportFormat Format{ImportFormat::Ids::Sessions, 1, true};

    BreathingRoomClient() : CloudImportClient("breathingroom.io", ExportSync::Engine::BreathingRoom, "Breathing-Room-Version", "2026-09-28") {}

    bool check_account(const char *token, ExportAccount &account,
                       const BackgroundOperationControl *operation = nullptr) override;
    bool status(const char *token, const ExportUuid *ids, size_t count,
                BreathingRoomStatus &status, const BackgroundOperationControl *operation);
    bool upload(const char *token, const ExportUploadFiles &files, unsigned submitted,
                BreathingRoomUpload &out, const BackgroundOperationControl &operation);

    // Precheck identifies a session by the first 256 bytes of its primary EDF.
    static constexpr unsigned Candidates = 16;
    using Head = std::array<uint8_t, 256>;
    bool precheck(const char *token, const Head *heads, size_t count, bool *existing,
                  const BackgroundOperationControl &operation);

    bool upload_oximetry(const char *token, const ExportUploadFiles &files, ImportReason &rejection,
                         const BackgroundOperationControl &operation);

private:
    bool error(const char *message);
};

}  // namespace aircannect

#pragma once

#include "export_http_client.h"
#include "import_reason.h"
#include "sleephq_protocol.h"

namespace aircannect {

struct SleepHqConfig {
    char client_id[AC_SLEEPHQ_SECRET_MAX] = {};
    char client_secret[AC_SLEEPHQ_SECRET_MAX] = {};
    char team_id[AC_SLEEPHQ_ID_MAX] = {};
    char device_id[AC_SLEEPHQ_ID_MAX] = {};
    bool prefer_bin = false;
    char oximetry_source[39] = {}; // Includes stable "ring:<serial>" IDs.
};

struct SleepHqUploadRequest : ExportUpload {
    uint32_t import_id = 0;
    bool (*reset)(void *ctx) = nullptr;
};

struct SleepHqAttachRequest {
    uint32_t import_id = 0;
    const char *name = nullptr;
    const char *path = nullptr;
    const char *content_hash = nullptr;
};

class SleepHqClient {
public:
    SleepHqClient() = default;
    SleepHqClient(const SleepHqClient &) = delete;
    SleepHqClient &operator=(const SleepHqClient &) = delete;

    bool configure(const SleepHqConfig &config);
    bool configured() const;

    // A false result with another step pending resumes the same operation.
    // Consume this flag before interpreting a failure or advancing a cursor.
    bool take_next_step() {
        const bool next = next_step_;
        next_step_ = false;
        return next;
    }
    bool access_confirmed() const { return access_confirmed_; }
    bool has_transport() const { return http_.has_transport(); }
    bool upload_active() const { return http_.upload_active(); }
    void disconnect() { http_.disconnect(); }
    bool reply_lost() const { return http_.drop() == ExportHttpClient::Drop::BeforeReply; }
    const char *last_error() const { return http_.last_error(); }
    const char *last_request() const { return http_.last_request(); }
    int last_http_status() const { return http_.last_http_status(); }
    uint32_t retry_after_ms() const { return http_.retry_after_ms(); }

    template<size_t N>
    size_t rejection_text(char (&out)[N], const char *message) const {
        return ImportMessage::copy(out, message,
            {config_.client_id, config_.client_secret, access_token_.c_str()}, "\r\n");
    }

    bool authenticate(const BackgroundOperationControl *operation = nullptr);
    bool resolve_team_id(
        uint32_t &team_id,
        const BackgroundOperationControl *operation = nullptr);
    bool create_import(
        uint32_t team_id,
        SleepHqImportInfo &out,
        const BackgroundOperationControl *operation = nullptr, bool oximetry = false);
    bool attach_file(const SleepHqAttachRequest &request,
                     ExportUploadResult &out,
                     const BackgroundOperationControl *operation = nullptr);
    bool upload_file(const SleepHqUploadRequest &request,
                     ExportUploadResult &out);
    // A nonzero import scopes the date to its staged files, including unprocessed ones.
    bool list_day_files(uint32_t team_id, uint32_t page, SleepHqRemoteFileCallback callback,
                        void *ctx, size_t &count, bool &has_more,
                        const BackgroundOperationControl *operation, const char *day_path,
                        uint32_t import_id = 0);
    bool list_import_files(uint32_t import_id, uint32_t page,
                           SleepHqRemoteFileCallback callback, void *ctx,
                           size_t &count, bool &has_more,
                           const BackgroundOperationControl *operation = nullptr);
    bool list_team_machines(uint32_t team_id,
                            uint32_t page,
                            uint32_t per_page,
                            SleepHqMachineCallback callback,
                            void *ctx,
                            size_t &count,
                            bool &has_more,
                            const BackgroundOperationControl *operation = nullptr);
    bool process_import(
        uint32_t import_id,
        const BackgroundOperationControl *operation = nullptr);
    bool get_import(
        uint32_t import_id,
        SleepHqImportInfo &out,
        const BackgroundOperationControl *operation = nullptr);

private:
    bool finish_request(bool ok, bool read_only = false);
    template <typename Attempt>
    bool authorized(const BackgroundOperationControl *operation, ExportHttpResponse &response,
                    Attempt attempt, const SleepHqUploadRequest *upload = nullptr);
    bool defer();
    bool resolve_oximetry_device(const BackgroundOperationControl *operation);
    bool read_list(const char *path, SleepHqRemoteFileListStreamParser &parser,
                   size_t &count, bool &has_more,
                   const BackgroundOperationControl *operation);
    bool request(const char *method,
                 const char *path,
                 const char *body,
                 const char *content_type,
                 ExportHttpResponse &out,
                 ExportHttpBodyCallback body_callback = nullptr,
                 void *body_ctx = nullptr,
                 const BackgroundOperationControl *operation = nullptr);

    bool parse_token(const ExportHttpResponse &response);
    bool parse_team_id(const ExportHttpResponse &response,
                       uint32_t &team_id);
    bool parse_import(const ExportHttpResponse &response,
                      SleepHqImportInfo &out);
    bool parse_machine_list(const ExportHttpResponse &response,
                            uint32_t per_page,
                            SleepHqMachineCallback callback,
                            void *ctx,
                            size_t &count,
                            bool &has_more);

    static bool form_encode_append(LargeTextBuffer &out, const char *value);
    static bool parse_uint32_field(const char *text, uint32_t &out);

    ExportHttpClient http_{"sleephq.com", ExportSync::Engine::SleepHq};
    SleepHqConfig config_;
    LargeTextBuffer access_token_;
    bool next_step_ = false, refreshed_ = false, access_confirmed_ = false;
    uint32_t oximetry_device_id_ = 0, device_page_ = 1;
};

}  // namespace aircannect

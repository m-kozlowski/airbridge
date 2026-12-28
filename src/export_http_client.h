#pragma once

#include <Arduino.h>
#include <array>
#include <esp_http_client.h>
#include <esp_rom_md5.h>
#include <stddef.h>
#include <stdint.h>

#include "background_operation_control.h"
#include "export_log.h"
#include "large_text_buffer.h"
#include "tls_memory.h"

namespace aircannect {

using ExportUploadReadCallback =
    bool (*)(void *ctx, uint8_t *out, size_t len, size_t &read);
using ExportHttpBodyCallback =
    bool (*)(void *ctx, const uint8_t *data, size_t size);

struct ExportUpload {
    const char *name = nullptr;
    const char *path = nullptr;
    const char *content_hash = nullptr;
    uint64_t size = 0;
    ExportUploadReadCallback read = nullptr;
    void *ctx = nullptr;
    const BackgroundOperationControl *operation = nullptr;
    // A resumable source may return success with zero bytes to yield.
    // Rebind its local reader to the bytes already sent on this POST.
    uint64_t *offset = nullptr;
    // Allow CPAP-sized reads even when hashing the body as it is sent.
    bool large_blocks = false;
};

// Describe a part by index without opening its source. A POST can span
// worker turns. The selection identifies the immutable list across turns.
struct ExportUploadFiles {
    unsigned count;
    void *ctx;
    bool (*describe)(void *, unsigned, ExportUpload &);
    std::array<uint8_t, 16> selection;
};

struct ExportUploadResult {
    uint64_t bytes = 0;
    char content_hash[33] = {};
};

struct ExportHttpResponse {
    int status = 0;
    LargeTextBuffer body;
    static constexpr size_t DefaultLimit = 16 * 1024;
    size_t limit = DefaultLimit;
};

// One connection per account. The caller decides which requests can be
// retried after losing a reused connection.
class ExportHttpClient {
public:
    enum class Drop : uint8_t { None, BeforeBody, BeforeReply };

    static constexpr size_t ResponseLimit = ExportHttpResponse::DefaultLimit;

    ExportHttpClient(const char *host, ExportSync::Engine engine, const char *header = nullptr, const char *version = nullptr)
        : host_(host), category_(log_category(engine)), version_header_(header), version_(version) {}
    ~ExportHttpClient();
    ExportHttpClient(const ExportHttpClient &) = delete;
    ExportHttpClient &operator=(const ExportHttpClient &) = delete;

    void reset();
    bool has_transport() const;
    void disconnect();
    bool request(const char *method, const char *path, const char *body,
                 const char *content_type, const char *bearer,
                 ExportHttpResponse &out, const BackgroundOperationControl *operation,
                 ExportHttpBodyCallback body_callback = nullptr, void *body_ctx = nullptr);
    bool attach_hash(const char *api_path, const char *bearer,
                     const ExportUpload &file, ExportHttpResponse &response);
    // False with upload_active() means the reader yielded. Supply the same
    // file and route on the next turn. No reader or buffer survives the call.
    bool upload_file(const char *api_path, const char *bearer,
                     const ExportUpload &request, ExportUploadResult &out,
                     ExportHttpResponse &response);
    bool upload_files(const char *api_path, const char *bearer, const ExportUploadFiles &files,
                      const BackgroundOperationControl &operation, ExportUploadResult &out,
                      ExportHttpResponse &response);
    bool upload_active() const { return upload_.route[0] != 0; }

    bool operation_allows(const BackgroundOperationControl *operation, const char *stage);
    Drop drop() const { return drop_; }
    void clear_drop() { drop_ = Drop::None; }
    void set_error(const char *error);
    const char *last_error() const { return last_error_; }
    const char *last_request() const { return last_request_; }
    int last_http_status() const { return last_http_status_; }
    uint32_t retry_after_ms() const;

private:
    bool multipart(const char *api_path, const char *bearer, const ExportUploadFiles &files,
                   const BackgroundOperationControl *operation, bool metadata,
                   ExportUploadResult &out, ExportHttpResponse &response);
    bool write_part(const ExportUpload &request, ExportUploadResult &out, bool metadata);
    bool read_response(ExportHttpResponse &out,
                       ExportHttpBodyCallback body_callback = nullptr,
                       void *body_ctx = nullptr,
                       const BackgroundOperationControl *operation = nullptr);

    bool open_request(const char *method, const char *path,
                      const char *content_type, const char *bearer,
                      uint64_t content_length,
                      const BackgroundOperationControl *operation);
    static esp_err_t http_event(esp_http_client_event_t *event);
    bool tls_heap_available();
    void log_transport_error(const char *stage, int result, uint32_t started_ms);
    bool finish_open(esp_err_t result, uint32_t started_ms);
    bool write_all(const char *data, size_t len,
                   const BackgroundOperationControl *operation);
    bool write_bytes(const uint8_t *data, size_t len,
                     const BackgroundOperationControl *operation);
    bool consume_body(ExportHttpResponse &out, const uint8_t *data,
                      size_t len, ExportHttpBodyCallback body_callback,
                      void *body_ctx, bool buffer_body);
    bool append_body(ExportHttpResponse &out, const char *data, size_t len);

    struct Multipart {
        char route[64]{};
        uint32_t started = 0, next_log = 0;
        uint64_t sent = 0, size = 0, completed = 0;
        unsigned index = 0, count = 0;
        bool metadata = false;
        char boundary[sizeof("----AirBridge00000000")]{}, name[80]{}, path[40]{}, hash[33]{};
        md5_context_t md5;
    } upload_;
    const char *host_;
    log_cat_t category_;
    const char *version_header_;
    const char *version_;
    esp_http_client_handle_t client_ = nullptr;
#if AB_TLS_PROFILE_ENABLED
    TlsMemory::Measurement tls_measurement_;
#endif
    size_t header_capacity_ = 0;
    uint32_t tls_connections_ = 0, requests_sent_ = 0;
    const BackgroundOperationControl *operation_ = nullptr;
    Drop drop_ = Drop::None;
    bool reused_ = false;
    char last_error_[96] = {};
    char last_request_[128] = {};
    int last_http_status_ = 0;
    char retry_after_[40] = {};
};

}  // namespace aircannect

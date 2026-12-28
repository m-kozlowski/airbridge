#include "export_http_client.h"

#include <algorithm>
#include <errno.h>
#include <esp_transport.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "air10_clock.h"
#include "debug_log.h"
#include "hex_util.h"
#include "memory_manager.h"
#include "string_util.h"
#include "tls_memory.h"

namespace aircannect {
namespace {

// IDF emits ON_HEADER only after parsing a header. A truncated status line
// already counts as a reply. Observe only this task's synchronous header read.
thread_local int *first_read = nullptr;

static constexpr uint32_t CONNECT_TIMEOUT_MS = 10000;
static constexpr uint32_t READ_WAIT_MS = 500;
static constexpr uint32_t HTTP_TIMEOUT_MS = 15000;
static constexpr size_t READ_CHUNK = 384;
static constexpr size_t WRITE_CHUNK = 4096;
// Take one SD turn per block, even when TLS sends it in smaller writes.
static constexpr size_t UPLOAD_CHUNK = 16 * 1024;
static constexpr uint32_t UPLOAD_PROGRESS_INTERVAL_MS = 60000;
static constexpr size_t RESPONSE_BODY_INITIAL_RESERVE = 512;

// The export services use a chain rooted at Google Trust Services Root R4.
static const char *TRUST_ANCHOR_GTS_ROOT_R4_CA =
    "-----BEGIN CERTIFICATE-----\n"
    "MIICCTCCAY6gAwIBAgINAgPlwGjvYxqccpBQUjAKBggqhkjOPQQDAzBHMQswCQYD\n"
    "VQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIG\n"
    "A1UEAxMLR1RTIFJvb3QgUjQwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAw\n"
    "WjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2Vz\n"
    "IExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQwdjAQBgcqhkjOPQIBBgUrgQQAIgNi\n"
    "AATzdHOnaItgrkO4NcWBMHtLSZ37wWHO5t5GvWvVYRg1rkDdc/eJkTBa6zzuhXyi\n"
    "QHY7qca4R9gq55KRanPpsXI5nymfopjTX15YhmUPoYRlBtHci8nHc8iMai/lxKvR\n"
    "HYqjQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQW\n"
    "BBSATNbrdP9JNqPV2Py1PsVq8JQdjDAKBggqhkjOPQQDAwNpADBmAjEA6ED/g94D\n"
    "9J+uHXqnLrmvT/aDHQ4thQEd0dlq7A/Cr8deVl5c1RxYIigL9zC2L7F8AjEA8GE8\n"
    "p/SgguMh1YQdc4acLa/KNJvxn7kjNuK8YAOdgLOaVsjh4rsUecrNIdSUtUlD\n"
    "-----END CERTIFICATE-----\n";

void note_operation_progress(
    const BackgroundOperationControl *operation) {
    if (operation) {
        const_cast<BackgroundOperationControl *>(operation)
            ->note_progress(millis());
    }
}

}  // namespace

extern "C" int __real_esp_transport_read(esp_transport_handle_t, char *, int, int);
extern "C" int __wrap_esp_transport_read(esp_transport_handle_t t, char *buf, int len, int timeout) {
    const int n = __real_esp_transport_read(t, buf, len, timeout);
    if (first_read && !*first_read) *first_read = n;
    return n;
}

ExportHttpClient::~ExportHttpClient() {
    disconnect();
    if (tls_connections_ || requests_sent_)
        Log::logf(category_, LOG_INFO, "HTTPS requests=%u tls_connections=%u\n",
                  unsigned(requests_sent_), unsigned(tls_connections_));
}

void ExportHttpClient::set_error(const char *error) {
    drop_ = Drop::None;
    copy_cstr(last_error_, sizeof(last_error_), error ? error : "");
}

void ExportHttpClient::reset() {
    disconnect();
    set_error("");
    last_request_[0] = 0;
    last_http_status_ = 0;
    retry_after_[0] = 0;
}

bool ExportHttpClient::has_transport() const {
    return client_ != nullptr;
}

void ExportHttpClient::disconnect() {
    upload_.route[0] = 0;
    operation_ = nullptr;
    if (client_) {
        esp_http_client_cleanup(client_);
        client_ = nullptr;
    }
    header_capacity_ = 0;
#if AB_TLS_PROFILE_ENABLED
    tls_measurement_.stop();
#endif
}

bool ExportHttpClient::tls_heap_available() {
    const auto heap = TlsMemory::admission();
    if (heap.available) return true;

    set_error("tls_heap_guard");
    Log::logf(category_, LOG_WARN,
              "TLS heap guard free=%u max_alloc=%u min_free=%u "
              "min_max_alloc=%u psram_tls=%u\n",
              static_cast<unsigned>(heap.internal_free),
              static_cast<unsigned>(heap.internal_largest),
              static_cast<unsigned>(heap.minimum_free),
              static_cast<unsigned>(heap.minimum_largest),
              heap.psram_allocator ? 1u : 0u);
    return false;
}

bool ExportHttpClient::operation_allows(
    const BackgroundOperationControl *operation, const char *stage) {
    if (!operation) return true;

    const uint32_t now = millis();
    const auto reason = operation->stop_reason(now);
    if (reason == BackgroundOperationStop::None) return true;

    // IDF callbacks close the transport. Log once when the blocking call returns.
    if (stage && reason == BackgroundOperationStop::Deadline) {
        Log::logf(category_, LOG_WARN,
                  "timeout stage=%s elapsed_ms=%lu limit_ms=%lu\n",
                  stage, (unsigned long)(now - operation->started_ms),
                  (unsigned long)operation->timeout_ms);
    }
    set_error(background_operation_stop_error(reason));
    return false;
}

esp_err_t ExportHttpClient::http_event(esp_http_client_event_t *event) {
    auto *self = static_cast<ExportHttpClient *>(event->user_data);
    if (!self) return ESP_OK;
    if (event->event_id == HTTP_EVENT_ON_CONNECTED) {
        self->reused_ = false;
        ++self->tls_connections_;
    }
    if (event->event_id == HTTP_EVENT_HEADERS_SENT) ++self->requests_sent_;
    if (event->event_id == HTTP_EVENT_ON_HEADER && event->header_key && event->header_value) {
        const char *value = event->header_value;
        if (!strcasecmp(event->header_key, "Retry-After")) {
            copy_cstr(self->retry_after_, sizeof(self->retry_after_),
                      strlen(value) < sizeof(self->retry_after_) ? value : "");
        } else if (!strcasecmp(event->header_key, "Content-Type")) {
            // Keep only the media type, without parameters or control characters.
            value += strspn(value, " \t");
            const auto n = std::min(sizeof(self->media_type_) - 1,
                strspn(value, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!#$&^_.+-/"));
            memcpy(self->media_type_, value, n);
            self->media_type_[n] = 0;
        }
    }
    // IDF can receive body bytes while fetching headers, before the first read.
    if (event->event_id == HTTP_EVENT_ON_DATA && event->data_len > 0)
        self->received_ += event->data_len;
    if (!self->operation_) return ESP_OK;

    if (event->event_id == HTTP_EVENT_ON_CONNECTED ||
        event->event_id == HTTP_EVENT_ON_HEADER ||
        event->event_id == HTTP_EVENT_ON_DATA) {
        if (!self->operation_allows(self->operation_, nullptr)) {
            // IDF ignores callback errors during synchronous reads.
            esp_http_client_close(event->client);
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

uint32_t ExportHttpClient::retry_after_ms() const {
    if (last_http_status_ != 429 || !retry_after_[0]) return 0;
    char value[sizeof(retry_after_)];
    copy_cstr(value, sizeof(value), retry_after_);
    trim_ascii(value);
    uint32_t delta = 0;
    int64_t seconds;
    if (parse_uint32_decimal(value, delta)) {
        seconds = delta;
    } else {
        struct tm date = {};
        const char *end = strptime(value, "%a, %d %b %Y %H:%M:%S GMT", &date);
        if (!end || *end) return 0;
        const int64_t due = Air10Clock::civil_seconds({date.tm_year + 1900, date.tm_mon + 1,
            date.tm_mday, date.tm_hour, date.tm_min, date.tm_sec});
        seconds = due - time(nullptr);
    }
    // Deadlines use signed millis() differences. Zero would disable retries.
    if (seconds > INT32_MAX / 1000) return 0;
    return seconds > 0 ? uint32_t(seconds) * 1000 : 1000;
}

bool ExportHttpClient::open_request(
    const char *method,
    const char *path,
    const char *content_type,
    const char *bearer,
    uint64_t content_length,
    const BackgroundOperationControl *operation) {
    if (upload_active()) disconnect();
    snprintf(last_request_, sizeof(last_request_), "%s %s",
             method ? method : "GET", path ? path : "/");
    last_http_status_ = 0;
    received_ = 0;
    media_type_[0] = 0;
    retry_after_[0] = 0;
    // A cooperative SD yield here precedes the request. The previous response is drained.
    if (!operation_allows(operation, "prepare")) return false;
    if (content_length > INT_MAX) {
        set_error("request_too_large");
        return false;
    }

    char url[192];
    const int length = snprintf(url, sizeof(url), "https://%s%s",
                                host_, path ? path : "/");
    if (length < 0 || static_cast<size_t>(length) >= sizeof(url)) {
        set_error("request_url_too_long");
        return false;
    }

    // IDF must fit each complete header in its transmit buffer.
    const size_t header_capacity = std::max<size_t>(
        512, bearer ? strlen(bearer) + 32 : 0);
    if (client_ && header_capacity > header_capacity_) disconnect();

    reused_ = client_ != nullptr;
    if (!client_) {
        if (!tls_heap_available()) return false;

        esp_http_client_config_t config = {};
        config.url = url;
        config.cert_pem = TRUST_ANCHOR_GTS_ROOT_R4_CA;
        config.user_agent = "AirBridge";
        config.timeout_ms = CONNECT_TIMEOUT_MS;
        config.buffer_size = 512;
        config.buffer_size_tx = header_capacity;
        config.disable_auto_redirect = true;
        config.max_authorization_retries = -1;
        config.event_handler = http_event;
        config.user_data = this;
#if AB_TLS_PROFILE_ENABLED
        tls_measurement_.start(Log::cat_name(category_));
#endif
        client_ = esp_http_client_init(&config);
        if (!client_) {
            disconnect();
            set_error("http_client_alloc_failed");
            return false;
        }
        header_capacity_ = header_capacity;
    }

    operation_ = operation;
    LargeTextBuffer authorization;
    if (bearer && *bearer) {
        if (!authorization.append("Bearer ") ||
            !authorization.append(bearer)) {
            set_error("request_header_alloc_failed");
            disconnect();
            return false;
        }
    }

    const esp_http_client_method_t http_method =
        method && strcmp(method, "POST") == 0 ? HTTP_METHOD_POST
                                             : HTTP_METHOD_GET;

    const esp_err_t auth_header = authorization.length()
        ? esp_http_client_set_header(client_, "Authorization",
                                     authorization.c_str())
        : esp_http_client_delete_header(client_, "Authorization");

    const bool prepared =
        esp_http_client_set_url(client_, url) == ESP_OK &&
        esp_http_client_set_method(client_, http_method) == ESP_OK &&
        esp_http_client_set_timeout_ms(client_, CONNECT_TIMEOUT_MS) == ESP_OK &&
        esp_http_client_set_header(client_, "Accept",
            "application/vnd.api+json, application/json") == ESP_OK &&
        esp_http_client_set_header(client_, "Accept-Encoding", "identity") == ESP_OK &&
        esp_http_client_set_header(client_, "Connection", "keep-alive") == ESP_OK &&
        esp_http_client_set_header(client_, "Content-Type",
            content_type ? content_type : "application/json") == ESP_OK &&
        (!version_header_ ||
         esp_http_client_set_header(client_, version_header_, version_) == ESP_OK) &&
        (auth_header == ESP_OK ||
         (!authorization.length() && auth_header == ESP_ERR_NOT_FOUND));

    if (!prepared) {
        set_error("request_header_failed");
        disconnect();
        return false;
    }

    const uint32_t connect_started_ms = millis();
    const esp_err_t opened =
        esp_http_client_open(client_, static_cast<int>(content_length));
    if (finish_open(opened, connect_started_ms)) return true;
    // IDF sends only headers in open(). A bodyless POST may already have run.
    if (reused_ && opened == ESP_ERR_HTTP_WRITE_DATA && !strcmp(last_error_, "connect_failed"))
        drop_ = content_length ? Drop::BeforeBody : Drop::BeforeReply;
    return false;
}

void ExportHttpClient::log_transport_error(const char *stage, int result, uint32_t started_ms) {
    // Cleanup releases the socket and its last TLS error.
    if (!strcmp(last_error_, "preempted")) return;
    const int socket_error = esp_http_client_get_errno(client_);
    int tls_error = 0, tls_flags = 0;
    const esp_err_t tls_result = esp_http_client_get_and_clear_last_tls_error(client_, &tls_error, &tls_flags);
    // Only open returns an ESP error code. Reads and writes return byte counts.
    const char *name = result > 0 ? esp_err_to_name(result) : "";
    Log::logf(category_, LOG_WARN, "stage=%s result=%d%s%.28s errno=%d/%.24s elapsed_ms=%lu\n",
              stage, result, *name ? "/" : "", name, socket_error,
              socket_error ? strerror(socket_error) : "none", (unsigned long)(millis() - started_ms));
    if (tls_result || tls_error || tls_flags)
        Log::logf(category_, LOG_WARN, "tls=%s(0x%x) code=%d verify=0x%x\n",
                  esp_err_to_name(tls_result), unsigned(tls_result), tls_error, unsigned(tls_flags));
}

bool ExportHttpClient::finish_open(esp_err_t opened, uint32_t connect_started_ms) {
    if (!operation_allows(operation_, "open") || opened != ESP_OK || last_error_[0]) {
        if (!last_error_[0]) set_error("connect_failed");
        log_transport_error("open", opened, connect_started_ms);
        disconnect();
        return false;
    }

    esp_http_client_set_timeout_ms(client_, HTTP_TIMEOUT_MS);
    return true;
}

bool ExportHttpClient::write_all(
    const char *data,
    size_t len,
    const BackgroundOperationControl *operation) {
    return write_bytes(reinterpret_cast<const uint8_t *>(data), len,
                       operation);
}

bool ExportHttpClient::write_bytes(
    const uint8_t *data,
    size_t len,
    const BackgroundOperationControl *operation) {
    size_t offset = 0;
    while (offset < len) {
        if (!operation_allows(operation, "write")) return false;

        const size_t chunk = std::min(len - offset, WRITE_CHUNK);
        const auto started = millis();
        const int written = esp_http_client_write(
            client_, reinterpret_cast<const char *>(data + offset), chunk);
        if (!operation_allows(operation, "write")) return false;
        if (written <= 0) {
            // A failed IDF write may already have sent part of this chunk.
            set_error("write_failed");
            log_transport_error("write", written, started);
            return false;
        }

        offset += static_cast<size_t>(written);
        note_operation_progress(operation);
    }

    return true;
}

bool ExportHttpClient::request(const char *method, const char *path, const char *body,
                               const char *content_type, const char *bearer,
                               ExportHttpResponse &out, const BackgroundOperationControl *operation,
                               ExportHttpBodyCallback body_callback, void *body_ctx) {
    out.status = 0;
    out.body.clear();
    set_error("");
    const size_t body_len = body ? strlen(body) : 0;
    if (!open_request(method, path, content_type, bearer, body_len, operation)) return false;
    if (body_len && !write_all(body, body_len, operation)) {
        disconnect();
        return false;
    }
    return read_response(out, body_callback, body_ctx, operation);
}

bool ExportHttpClient::read_response(ExportHttpResponse &out,
                                     ExportHttpBodyCallback body_callback,
                                     void *body_ctx,
                                     const BackgroundOperationControl *operation) {
    esp_http_client_set_timeout_ms(client_, READ_WAIT_MS);
    uint32_t progress_ms = millis();
    int64_t content_length = -1;
    int first = 0;
    while (true) {
        if (!operation_allows(operation, "headers")) {
            disconnect();
            return false;
        }

        first_read = &first;
        content_length = esp_http_client_fetch_headers(client_);
        first_read = nullptr;
        if (!operation_allows(operation, "headers") || last_error_[0]) {
            disconnect();
            return false;
        }
        if (content_length >= 0) {
            note_operation_progress(operation);
            break;
        }
        if (content_length != -ESP_ERR_HTTP_EAGAIN ||
            static_cast<uint32_t>(millis() - progress_ms) >=
                HTTP_TIMEOUT_MS) {
            set_error("response_header_failed");
            log_transport_error("headers", int(content_length), progress_ms);
            if (reused_ && first < 0 && first != ERR_TCP_TRANSPORT_NO_MEM)
                drop_ = Drop::BeforeReply;
            disconnect();
            return false;
        }

        vTaskDelay(1);
    }

    out.status = esp_http_client_get_status_code(client_);
    last_http_status_ = out.status;
    const bool successful_status = out.status >= 200 && out.status < 300;
    const auto reject = [&](const char *error) {
        set_error(error);
        disconnect();
        return false;
    };
    const auto oversized = [&] {
        // fetch_headers returns zero for an unknown or chunked length.
        Log::logf(category_, LOG_WARN,
                  "response_too_large status=%d type=%s length=%lld received=%lu limit=%u reused=%u\n",
                  out.status, media_type_[0] ? media_type_ : "-", content_length ? (long long)content_length : -1LL,
                  (unsigned long)received_, unsigned(out.limit), unsigned(reused_));
        return reject("response_too_large");
    };
    if (!body_callback) {
        if (uint64_t(content_length) > out.limit) return oversized();
        if (!out.body.reserve(RESPONSE_BODY_INITIAL_RESERVE)) return reject("response_alloc_failed");
    }

    progress_ms = millis();
    uint8_t buf[READ_CHUNK];
    while (true) {
        if (!operation_allows(operation, "body")) {
            disconnect();
            return false;
        }

        // Drain bytes cached while fetching headers even if IDF reports
        // the message complete already.
        const int count = esp_http_client_read(
            client_, reinterpret_cast<char *>(buf), sizeof(buf));
        if (!operation_allows(operation, "body") || last_error_[0]) {
            disconnect();
            return false;
        }
        if (count > 0) {
            if (!body_callback) {
                if (out.body.length() + count > out.limit) return oversized();
                if (!out.body.append(reinterpret_cast<const char *>(buf), count))
                    return reject("response_alloc_failed");
            } else if (successful_status && !body_callback(body_ctx, buf, count)) {
                return reject("response_body_callback_failed");
            }

            note_operation_progress(operation);
            progress_ms = millis();
            continue;
        }
        if (count == 0 && esp_http_client_is_complete_data_received(client_)) {
            break;
        }
        if ((count < 0 && count != -ESP_ERR_HTTP_EAGAIN) ||
            static_cast<uint32_t>(millis() - progress_ms) >=
                HTTP_TIMEOUT_MS) {
            set_error("response_incomplete");
            log_transport_error("body", count, progress_ms);
            disconnect();
            return false;
        }

        vTaskDelay(1);
    }

    operation_ = nullptr;
    if (!esp_http_client_is_persistent_connection(client_)) {
        Log::logf(category_, LOG_DEBUG, "HTTP response closed connection: %.*s status=%d\n",
                  int(strcspn(last_request_, "?")), last_request_, out.status);
        disconnect();
    }
    if (!successful_status) {
        snprintf(last_error_, sizeof(last_error_), "http_%d", out.status);
        return false;
    }
    return true;
}

namespace {
// The hash is always 32 hex digits, including when computed during transfer.
constexpr char hash_part[] =
    "\r\n--%s\r\nContent-Disposition: form-data; name=\"content_hash\"\r\n\r\n%s\r\n--%s--\r\n";

struct FileForm {
    char type[64], head[512];
    int length;

    template<size_t N>
    void start(char (&boundary)[N]) {
        snprintf(boundary, N, "----AirBridge%08lx", static_cast<unsigned long>(millis()));
        snprintf(type, sizeof(type), "multipart/form-data; boundary=%s", boundary);
    }

    bool prepare(const ExportUpload &file, const char *boundary, bool metadata, bool first,
                 bool attach = false) {
        int fields = 0;
        if (metadata) {
            fields = snprintf(head, sizeof(head),
                "--%s\r\nContent-Disposition: form-data; name=\"name\"\r\n\r\n%s"
                "\r\n--%s\r\nContent-Disposition: form-data; name=\"path\"\r\n\r\n%s",
                boundary, file.name, boundary, file.path);
            if (fields <= 0 || size_t(fields) >= sizeof(head)) return false;
        }
        const auto room = sizeof(head) - fields;
        const int last = attach
            ? snprintf(head + fields, room, hash_part, boundary, file.content_hash, boundary)
            : snprintf(head + fields, room,
                "%s--%s\r\nContent-Disposition: form-data; name=\"%s\"; filename=\"%s\"\r\n"
                "Content-Type: application/octet-stream\r\n\r\n",
                first && !metadata ? "" : "\r\n", boundary, metadata ? "file" : "files", file.name);
        if (last <= 0 || size_t(last) >= room) return false;
        length = fields + last;
        return true;
    }
};
}  // namespace

bool ExportHttpClient::attach_hash(const char *api_path, const char *bearer,
                                   const ExportUpload &file, ExportHttpResponse &response) {
    FileForm form;
    char boundary[sizeof(upload_.boundary)];
    form.start(boundary);
    if (!file.name || !file.path || !file.content_hash || strlen(file.content_hash) != 32 ||
        !form.prepare(file, boundary, true, true, true)) {
        set_error("bad_attach_request");
        return false;
    }
    return request("POST", api_path, form.head, form.type, bearer, response, file.operation);
}

bool ExportHttpClient::upload_file(const char *api_path, const char *bearer,
                                   const ExportUpload &request, ExportUploadResult &out,
                                   ExportHttpResponse &response) {
    const ExportUploadFiles files{1, const_cast<ExportUpload *>(&request),
        [](void *ctx, unsigned, ExportUpload &part) {
            part = *static_cast<const ExportUpload *>(ctx);
            return true;
        }, {}};
    return multipart(api_path, bearer, files, request.operation, true, out, response);
}

bool ExportHttpClient::upload_files(const char *api_path, const char *bearer, const ExportUploadFiles &files,
                                    const BackgroundOperationControl &operation, ExportUploadResult &out,
                                    ExportHttpResponse &response) {
    return multipart(api_path, bearer, files, &operation, false, out, response);
}

bool ExportHttpClient::multipart(const char *api_path, const char *bearer, const ExportUploadFiles &files,
                                 const BackgroundOperationControl *operation, bool metadata,
                                 ExportUploadResult &out, ExportHttpResponse &response) {
    out = {};
    response.status = 0;
    response.body.clear();
    set_error("");
    auto &u = upload_;
    const auto invalid = [&](const char *why) {
        if (upload_active()) disconnect();
        set_error(why);
        return false;
    };
    if (!api_path || !*api_path || strlen(api_path) >= sizeof(u.route) || !files.count ||
        files.count > 1000 || !files.describe) return invalid("bad_upload_request");

    FileForm form;
    ExportUpload part;
    const auto describe = [&](unsigned i) {
        part = {};
        if (!files.describe(files.ctx, i, part) || !part.name || !*part.name ||
            strpbrk(part.name, "\r\n\"") || strlen(part.name) >= sizeof(u.name) || !part.read)
            return false;
        part.operation = operation;
        if (!metadata) return true;
        return part.path && strlen(part.path) < sizeof(u.path) &&
               (!part.content_hash || !*part.content_hash || strlen(part.content_hash) == 32);
    };
    if (upload_active()) {
        if (strcmp(u.route, api_path) || u.metadata != metadata || u.count != files.count ||
            (!metadata && memcmp(u.hash, files.selection.data(), files.selection.size())) ||
            !describe(u.index) || !part.offset || u.size != part.size || strcmp(u.name, part.name) ||
            (metadata && (strcmp(u.path, part.path) || strcmp(u.hash, part.content_hash ? part.content_hash : ""))))
            disconnect();
    }

    constexpr char end[] = "\r\n--%s--\r\n";
    bool continuing = upload_active();
    if (!continuing) {
        form.start(u.boundary);
        const int tail = metadata ? snprintf(nullptr, 0, hash_part, u.boundary, "", u.boundary) + 32
                                  : snprintf(nullptr, 0, end, u.boundary);
        uint64_t length = tail;
        for (unsigned i = 0; i < files.count; ++i) {
            if (!describe(i) || !form.prepare(part, u.boundary, metadata, !i)) return invalid("bad_upload_request");
            if (part.size > INT_MAX || (length += form.length + part.size) > INT_MAX)
                return invalid("request_too_large");
        }
        if (!open_request("POST", api_path, form.type, bearer, length, operation)) return false;
        copy_cstr(u.route, sizeof(u.route), api_path);
        u.started = millis();
        u.next_log = u.started + UPLOAD_PROGRESS_INTERVAL_MS;
        u.index = 0;
        u.completed = 0;
        u.count = files.count;
        u.metadata = metadata;
        if (metadata) {
            copy_cstr(u.path, sizeof(u.path), part.path);
            copy_cstr(u.hash, sizeof(u.hash), part.content_hash ? part.content_hash : "");
            esp_rom_md5_init(&u.md5);
        } else memcpy(u.hash, files.selection.data(), files.selection.size());
    }
    operation_ = operation;
    for (; u.index < files.count; ++u.index) {
        if (!continuing) {
            if (!describe(u.index) || !form.prepare(part, u.boundary, metadata, !u.index))
                return invalid("bad_upload_request");
            if (!write_all(form.head, form.length, operation)) {
                disconnect();
                return false;
            }
            u.sent = 0;
            u.size = part.size;
            copy_cstr(u.name, sizeof(u.name), part.name);
        }
        continuing = false;
        if (part.offset) *part.offset = u.sent;
        if (!write_part(part, out, metadata)) return false;
        u.completed += u.sent;
    }
    out.bytes = u.completed;
    u.route[0] = 0;
    const int len = metadata ? snprintf(form.head, sizeof(form.head), hash_part, u.boundary, out.content_hash, u.boundary)
                             : snprintf(form.head, sizeof(form.head), end, u.boundary);
    if (len <= 0 || size_t(len) >= sizeof(form.head) || !write_all(form.head, len, operation)) {
        disconnect();
        return false;
    }
    const bool ok = read_response(response, nullptr, nullptr, operation);
    const auto elapsed = millis() - u.started;
    if (ok && elapsed >= UPLOAD_PROGRESS_INTERVAL_MS) {
        Log::logf(category_, LOG_INFO, "upload complete file=%s bytes=%llu elapsed_ms=%lu\n",
                  u.name, static_cast<unsigned long long>(out.bytes), static_cast<unsigned long>(elapsed));
    }
    return ok;
}

bool ExportHttpClient::write_part(const ExportUpload &request, ExportUploadResult &out, bool metadata) {
    const bool hash_precomputed = !metadata || (request.content_hash && *request.content_hash);
    // Keep the smaller oximetry working set while its catalog is open.
    size_t block = std::min<uint64_t>(request.size ? request.size : 1,
        metadata && (hash_precomputed || request.large_blocks) ? UPLOAD_CHUNK : WRITE_CHUNK);
    auto *buffer = static_cast<uint8_t *>(Memory::alloc_large(block, false));
    if (!buffer && block > WRITE_CHUNK) {
        block = WRITE_CHUNK;
        buffer = static_cast<uint8_t *>(Memory::alloc_large(block, false));
    }
    if (!buffer) {
        set_error("upload_buffer_alloc");
        disconnect();
        return false;
    }
    auto &md5 = upload_.md5;
    auto &sent = upload_.sent;
    const auto upload_started_ms = upload_.started;
    auto &next_progress_ms = upload_.next_log;
    bool ok = true;
    while (sent < request.size) {
        if (!operation_allows(request.operation, "upload_read")) {
            ok = false;
            break;
        }
        const uint64_t remaining = request.size - sent;
        const size_t wanted = std::min<uint64_t>(remaining, block);
        size_t read = 0;
        const bool available = request.read(request.ctx, buffer, wanted, read);
        if (request.offset && available && !read) {
            Memory::free(buffer);
            operation_ = nullptr;
            return false;
        }
        // A CSV converter may use the last of its storage allowance
        // partway through this chunk. Send those bytes before yielding.
        if (!available || !read || read > wanted || (metadata && read != wanted)) {
            set_error("local_read_short");
            ok = false;
            break;
        }
        if (!hash_precomputed) esp_rom_md5_update(&md5, buffer, read);
        if (!write_bytes(buffer, read, request.operation)) {
            ok = false;
            break;
        }
        sent += read;
        out.bytes = sent;

        const uint32_t now_ms = millis();
        if (static_cast<int32_t>(now_ms - next_progress_ms) >= 0) {
            Log::logf(category_, LOG_INFO,
                      "upload progress %s %llu/%llu B %lums\n",
                      request.name,
                      static_cast<unsigned long long>(sent),
                      static_cast<unsigned long long>(request.size),
                      static_cast<unsigned long>(now_ms - upload_started_ms));
            next_progress_ms = now_ms + UPLOAD_PROGRESS_INTERVAL_MS;
        }
        taskYIELD();
    }
    Memory::free(buffer);
    if (!ok) {
        disconnect();
        return false;
    }

    if (!metadata) return true;
    if (hash_precomputed) {
        copy_cstr(out.content_hash, sizeof(out.content_hash),
                  request.content_hash);
    } else {
        esp_rom_md5_update(&md5,
                           reinterpret_cast<const uint8_t *>(request.name),
                           strlen(request.name));
        uint8_t digest[16];
        esp_rom_md5_final(digest, &md5);
        (void)hex_encode(digest, sizeof(digest), out.content_hash,
                         sizeof(out.content_hash), HexCase::Lower);
    }

    return true;
}

}  // namespace aircannect

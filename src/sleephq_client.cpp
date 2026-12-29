#include "sleephq_client.h"

#include <ArduinoJson.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "debug_log.h"
#include "json_util.h"
#include "string_util.h"

namespace aircannect {
namespace {

static constexpr size_t SLEEPHQ_TOKEN_RESERVE = 2048;
static constexpr size_t SLEEPHQ_AUTH_BODY_RESERVE = 384;
static constexpr size_t SLEEPHQ_CREATE_IMPORT_BODY_RESERVE = 96;

}  // namespace

bool SleepHqClient::configure(const SleepHqConfig &config) {
    http_.reset();
    config_ = config;
    oximetry_device_id_ = 0;
    device_page_ = 1;
    next_step_ = refreshed_ = false;
    access_token_.clear();
    access_confirmed_ = false;
    return configured();
}

bool SleepHqClient::configured() const {
    return config_.client_id[0] && config_.client_secret[0];
}

bool SleepHqClient::finish_request(bool ok, bool read_only) {
    if (ok) return true;
    if (upload_active()) return defer();
    if (http_.drop() == ExportHttpClient::Drop::None || (!read_only && reply_lost())) return false;

    // The failed transport was discarded. Recheck cancellation and TLS RAM
    // on the next open, without replaying a submitted write.
    Log::logf(log_category(ExportSync::Engine::SleepHq), LOG_DEBUG, "reconnecting for %.*s\n",
              int(strcspn(last_request(), "?")), last_request());
    return defer();
}

bool SleepHqClient::defer() {
    http_.set_error("");
    next_step_ = true;
    return false;
}

template <typename Attempt>
bool SleepHqClient::authorized(const BackgroundOperationControl *operation,
                               ExportHttpResponse &response, Attempt attempt,
                               const SleepHqUploadRequest *upload) {
    if (!access_token_.length()) {
        if (!authenticate(operation)) return false;
        return defer();
    }
    const bool ok = attempt();
    if (next_step_) return false;
    if (!ok && response.status == 401 && !refreshed_) {
        if (upload && (!upload->reset || !upload->reset(upload->ctx))) return false;
        access_token_.clear();
        refreshed_ = true;
        return defer();
    }
    refreshed_ = false;
    if (ok) access_confirmed_ = true;
    return ok;
}

bool SleepHqClient::request(const char *method,
                            const char *path,
                            const char *body,
                            const char *content_type,
                            ExportHttpResponse &out,
                            ExportHttpBodyCallback body_callback,
                            void *body_ctx,
                            const BackgroundOperationControl *operation) {
    return authorized(operation, out, [&] {
        return finish_request(http_.request(method, path, body, content_type, access_token_.c_str(),
                                            out, operation, body_callback, body_ctx),
                              !strcmp(method, "GET"));
    });
}

bool SleepHqClient::form_encode_append(LargeTextBuffer &out,
                                       const char *value) {
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    for (const unsigned char *p =
             reinterpret_cast<const unsigned char *>(value ? value : "");
         *p; ++p) {
        const unsigned char c = *p;
        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
            out += static_cast<char>(c);
        } else if (c == ' ') {
            out += '+';
        } else {
            out += '%';
            out += HEX_DIGITS[(c >> 4) & 0x0F];
            out += HEX_DIGITS[c & 0x0F];
        }
        if (out.overflowed()) return false;
    }
    return true;
}

bool SleepHqClient::authenticate(
    const BackgroundOperationControl *operation) {
    if (!configured()) {
        http_.set_error("not_configured");
        return false;
    }

    LargeTextBuffer body;
    if (!body.reserve(SLEEPHQ_AUTH_BODY_RESERVE)) {
        http_.set_error("request_alloc_failed");
        return false;
    }
    body += "grant_type=password&scope=read+write+delete&client_id=";
    if (!form_encode_append(body, config_.client_id)) return false;
    body += "&client_secret=";
    if (!form_encode_append(body, config_.client_secret)) return false;

    ExportHttpResponse response;
    if (!finish_request(http_.request("POST", "/oauth/token", body.c_str(),
                                      "application/x-www-form-urlencoded", nullptr,
                                      response, operation))) {
        // The authorized write has not started.
        http_.clear_drop();
        return false;
    }
    return parse_token(response);
}

bool SleepHqClient::parse_token(const ExportHttpResponse &response) {
    JsonAllocator allocator;
    JsonDocument doc(&allocator);
    DeserializationError err = deserializeJson(doc, response.body.c_str());
    if (err) {
        http_.set_error(err == DeserializationError::NoMemory ? "response_alloc_failed" : "token_json_parse");
        return false;
    }
    const char *token = doc["access_token"] | "";
    if (!token[0]) {
        http_.set_error("token_missing");
        return false;
    }
    access_token_.clear();
    if (!access_token_.reserve(SLEEPHQ_TOKEN_RESERVE) ||
        !access_token_.append(token)) {
        http_.set_error("token_alloc_failed");
        return false;
    }
    return true;
}

bool SleepHqClient::parse_uint32_field(const char *text, uint32_t &out) {
    return parse_uint32_decimal(text, out);
}

bool SleepHqClient::resolve_team_id(
    uint32_t &team_id,
    const BackgroundOperationControl *operation) {
    // A configured team bypasses open_request. Honor an SD yield here
    // too, so the caller checkpoints the day before releasing the card.
    if (config_.team_id[0]) {
        if (!http_.operation_allows(operation, "team")) return false;
        if (parse_uint32_field(config_.team_id, team_id)) {
            http_.set_error("");
            return true;
        }
    }

    ExportHttpResponse response;
    if (!request("GET", "/api/v1/me", nullptr, nullptr, response,
                 nullptr, nullptr, operation)) {
        return false;
    }
    return parse_team_id(response, team_id);
}

bool SleepHqClient::parse_team_id(const ExportHttpResponse &response,
                                  uint32_t &team_id) {
    JsonAllocator allocator;
    JsonDocument doc(&allocator);
    DeserializationError err = deserializeJson(doc, response.body.c_str());
    if (err) {
        http_.set_error(err == DeserializationError::NoMemory ? "response_alloc_failed" : "team_json_parse");
        return false;
    }

    JsonVariantConst v =
        doc["data"]["relationships"]["current_team"]["data"]["id"];
    if (json_variant_to_uint32(v, team_id)) return true;
    v = doc["data"]["attributes"]["current_team_id"];
    if (json_variant_to_uint32(v, team_id)) return true;
    v = doc["data"]["current_team_id"];
    if (json_variant_to_uint32(v, team_id)) return true;
    v = doc["current_team_id"];
    if (json_variant_to_uint32(v, team_id)) return true;

    http_.set_error("team_id_missing");
    return false;
}

bool SleepHqClient::resolve_oximetry_device(const BackgroundOperationControl *operation) {
    if (!device_page_) return true;
    constexpr unsigned page_size = 20;
    char path[72];
    snprintf(path, sizeof(path), "/api/v1/devices?page=%u&per_page=%u", unsigned(device_page_), page_size);
    ExportHttpResponse response;
    if (!request("GET", path, nullptr, nullptr, response, nullptr, nullptr, operation)) return false;
    size_t count = 0;
    char error[AC_SLEEPHQ_ERROR_MAX] = {};
    if (!sleephq_parse_devices_page(response.body.c_str(), oximetry_device_id_, count,
                                   error, sizeof(error))) {
        http_.set_error(error);
        return false;
    }
    if (count < page_size && !oximetry_device_id_) {
        http_.set_error("oximetry_device_missing");
        return false;
    }
    device_page_ = count < page_size ? 0 : device_page_ + 1;
    return defer();
}

bool SleepHqClient::create_import(
    uint32_t team_id,
    SleepHqImportInfo &out,
    const BackgroundOperationControl *operation, bool oximetry) {
    char ring_id[16];
    const char *device = config_.device_id;
    if (oximetry) {
        if (!resolve_oximetry_device(operation)) return false;
        snprintf(ring_id, sizeof(ring_id), "%lu", static_cast<unsigned long>(oximetry_device_id_));
        device = ring_id;
    }
    char path[64];
    snprintf(path, sizeof(path), "/api/v1/teams/%lu/imports",
             static_cast<unsigned long>(team_id));

    LargeTextBuffer body;
    if (!body.reserve(SLEEPHQ_CREATE_IMPORT_BODY_RESERVE)) {
        http_.set_error("request_alloc_failed");
        return false;
    }
    body += "programatic=true";
    if (device[0]) {
        body += "&device_id=";
        if (!form_encode_append(body, device)) return false;
    }
    ExportHttpResponse response;
    if (!request("POST", path, body.c_str(),
                 "application/x-www-form-urlencoded", response,
                 nullptr, nullptr, operation)) {
        return false;
    }
    return parse_import(response, out);
}

bool SleepHqClient::attach_file(const SleepHqAttachRequest &attach,
                                ExportUploadResult &out,
                                const BackgroundOperationControl *operation) {
    out = ExportUploadResult{};
    if (!attach.import_id || !attach.name || !attach.name[0] ||
        !attach.path || !attach.path[0] || !attach.content_hash ||
        strlen(attach.content_hash) != 32) {
        http_.set_error("bad_attach_request");
        return false;
    }

    char api_path[64];
    snprintf(api_path, sizeof(api_path), "/api/v1/imports/%lu/files",
             static_cast<unsigned long>(attach.import_id));
    const ExportUpload file{attach.name, attach.path, attach.content_hash, 0, nullptr, nullptr, operation};
    ExportHttpResponse response;
    if (!authorized(operation, response, [&] {
            return finish_request(http_.attach_hash(api_path, access_token_.c_str(), file, response));
        })) return false;

    copy_cstr(out.content_hash, sizeof(out.content_hash),
              attach.content_hash);
    out.bytes = 0;
    return true;
}

bool SleepHqClient::upload_file(const SleepHqUploadRequest &request,
                                ExportUploadResult &out) {
    if (!request.import_id || !request.path || !*request.path) {
        if (upload_active()) disconnect();
        http_.set_error("bad_upload_request");
        return false;
    }
    char path[48];
    snprintf(path, sizeof(path), "/api/v1/imports/%lu/files",
             static_cast<unsigned long>(request.import_id));
    ExportHttpResponse response;
    return authorized(request.operation, response, [&] {
        return finish_request(http_.upload_file(path, access_token_.c_str(), request, out, response));
    }, &request);
}

bool SleepHqClient::list_day_files(uint32_t team_id, uint32_t page, SleepHqRemoteFileCallback callback,
                                  void *ctx, size_t &count, bool &has_more,
                                  const BackgroundOperationControl *operation,
                                  const char *day_path, uint32_t import_id) {
    count = 0;
    has_more = false;
    if (!day_path || !*day_path || !team_id || !callback) {
        http_.set_error("bad_file_list_request");
        return false;
    }
    char path[96];
    char filter[32] = "processed=true";
    if (import_id) snprintf(filter, sizeof(filter), "import_id=%lu", (unsigned long)import_id);
    snprintf(path, sizeof(path), "/api/v1/teams/%lu/files?page=%lu&per_page=100&%s",
             (unsigned long)team_id, (unsigned long)(page ? page : 1), filter);
    SleepHqRemoteFileListStreamParser parser;
    if (!parser.begin(100, callback, ctx)) {
        http_.set_error("bad_file_list_request");
        return false;
    }
    LargeTextBuffer filtered;
    if (!filtered.append(path) || !filtered.append("&path=") ||
        !form_encode_append(filtered, day_path)) {
        http_.set_error("request_alloc_failed");
        return false;
    }
    return read_list(filtered.c_str(), parser, count, has_more, operation);
}

bool SleepHqClient::list_import_files(uint32_t import_id, uint32_t page,
    SleepHqRemoteFileCallback callback, void *ctx, size_t &count,
    bool &has_more, const BackgroundOperationControl *operation) {
    char path[96];
    snprintf(path, sizeof(path), "/api/v1/imports/%lu/files?page=%lu&per_page=100",
             (unsigned long)import_id, (unsigned long)page);
    SleepHqRemoteFileListStreamParser parser;
    if (!import_id || !parser.begin(100, callback, ctx)) {
        http_.set_error("bad_file_list_request");
        return false;
    }
    return read_list(path, parser, count, has_more, operation);
}

bool SleepHqClient::read_list(const char *path,
    SleepHqRemoteFileListStreamParser &parser, size_t &count, bool &has_more,
    const BackgroundOperationControl *operation) {
    count = 0;
    has_more = false;
    auto feed_parser = [](void *parser_ctx, const uint8_t *data,
                          size_t size) -> bool {
        SleepHqRemoteFileListStreamParser *stream_parser =
            static_cast<SleepHqRemoteFileListStreamParser *>(parser_ctx);
        return stream_parser && stream_parser->feed(data, size);
    };

    ExportHttpResponse response;
    if (!request("GET", path, nullptr, nullptr, response,
                 feed_parser, &parser, operation)) {
        char parser_error[AC_SLEEPHQ_ERROR_MAX] = {};
        size_t ignored_count = 0;
        bool ignored_has_more = false;
        if (!parser.finish(ignored_count, ignored_has_more,
                           parser_error, sizeof(parser_error)) &&
            parser_error[0] &&
            strcmp(last_error(), "response_body_callback_failed") == 0) {
            http_.set_error(parser_error);
        }
        return false;
    }
    char error[AC_SLEEPHQ_ERROR_MAX] = {};
    if (!parser.finish(count, has_more, error, sizeof(error))) {
        http_.set_error(error);
        return false;
    }
    return true;
}

bool SleepHqClient::list_team_machines(uint32_t team_id,
                                       uint32_t page,
                                       uint32_t per_page,
                                       SleepHqMachineCallback callback,
                                       void *ctx,
                                       size_t &count,
                                       bool &has_more,
                                       const BackgroundOperationControl *operation) {
    count = 0;
    has_more = false;
    if (!team_id || !callback || per_page == 0 || per_page > 100) {
        http_.set_error("bad_machine_list_request");
        return false;
    }
    char path[104];
    snprintf(path, sizeof(path),
             "/api/v1/teams/%lu/machines?page=%lu&per_page=%lu",
             static_cast<unsigned long>(team_id),
             static_cast<unsigned long>(page ? page : 1),
             static_cast<unsigned long>(per_page));
    ExportHttpResponse response;
    if (!request("GET", path, nullptr, nullptr, response,
                 nullptr, nullptr, operation)) {
        return false;
    }
    return parse_machine_list(response, per_page, callback, ctx,
                              count, has_more);
}

bool SleepHqClient::process_import(uint32_t import_id,
                                   const BackgroundOperationControl *operation) {
    char path[64];
    snprintf(path, sizeof(path), "/api/v1/imports/%lu/process_files",
             static_cast<unsigned long>(import_id));
    ExportHttpResponse response;
    // A month of file IDs can exceed the buffered response limit. Drain
    // the acknowledgement on this connection. get_import checks the result.
    return request("POST", path, nullptr, nullptr, response,
                   [](void *, const uint8_t *, size_t) { return true; }, nullptr, operation);
}

bool SleepHqClient::get_import(
    uint32_t import_id,
    SleepHqImportInfo &out,
    const BackgroundOperationControl *operation) {
    char path[48];
    snprintf(path, sizeof(path), "/api/v1/imports/%lu",
             static_cast<unsigned long>(import_id));
    SleepHqRemoteFileListStreamParser parser;
    size_t count = 0;
    bool more = false;
    return parser.begin_import(out) && read_list(path, parser, count, more, operation);
}

bool SleepHqClient::parse_machine_list(const ExportHttpResponse &response,
                                       uint32_t per_page,
                                       SleepHqMachineCallback callback,
                                       void *ctx,
                                       size_t &count,
                                       bool &has_more) {
    char error[AC_SLEEPHQ_ERROR_MAX] = {};
    const bool ok = sleephq_parse_machine_list_json(response.body.c_str(),
                                                    per_page,
                                                    callback,
                                                    ctx,
                                                    count,
                                                    has_more,
                                                    error,
                                                    sizeof(error));
    if (!ok) http_.set_error(error);
    return ok;
}

bool SleepHqClient::parse_import(const ExportHttpResponse &response,
                                 SleepHqImportInfo &out) {
    char error[AC_SLEEPHQ_ERROR_MAX] = {};
    const bool ok = sleephq_parse_import_json(response.body.c_str(), out,
                                             error, sizeof(error));
    http_.set_error(error);
    return ok;
}

}  // namespace aircannect

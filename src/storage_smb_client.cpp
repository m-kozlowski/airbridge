#include "storage_smb_client.h"

#include <Arduino.h>
#include <esp_mac.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/poll.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <new>

#include "export_log.h"
#include "string_util.h"

extern "C" {
#include "smb2/smb2.h"
#include "smb2/libsmb2.h"
#include "smb2/libsmb2-raw.h"
}

namespace aircannect {

struct StorageSmbAsyncResult {
    bool finished = false;
    int status = 0;
    void *result = nullptr;
};

struct StorageSmbPendingOperation {
    StorageSmbAsyncResult callback;
    uint32_t compound_error = 0;
    smb2_stat_64 stat = {};
    uint32_t started_ms = 0;
};

namespace {

constexpr auto SmbLog = log_category(ExportSync::Engine::Smb);

static constexpr int SMB_COMMAND_TIMEOUT_SECONDS = 15;
static constexpr size_t SMB_TEMPORARY_PATH_MAX =
    AC_STORAGE_REMOTE_PATH_MAX + sizeof(".airbridge-smb-000000000000.part") - 1;
static constexpr uint32_t SMB_EVENT_LOOP_TIMEOUT_MS =
    SMB_COMMAND_TIMEOUT_SECONDS * 1000UL;

void smb_generic_cb(struct smb2_context *,
                    int status,
                    void *command_data,
                    void *private_data) {
    StorageSmbAsyncResult *cb =
        static_cast<StorageSmbAsyncResult *>(private_data);
    if (!cb) return;
    cb->status = status;
    cb->result = command_data;
    cb->finished = true;
}

void smb_compound_cb(smb2_context *, int status, void *, void *data) {
    // CLOSE completes the request, but cannot undo an earlier failure.
    auto &error = static_cast<StorageSmbPendingOperation *>(data)->compound_error;
    if (!error) error = status;
}

bool is_path_not_found_error(const char *error) {
    return error &&
           (strstr(error, "STATUS_OBJECT_NAME_NOT_FOUND") ||
            strstr(error, "STATUS_OBJECT_PATH_NOT_FOUND") ||
            strstr(error, "STATUS_NO_SUCH_FILE") ||
            strstr(error, "PATH_NOT_FOUND") ||
            strstr(error, "No such file") ||
            strstr(error, "not found"));
}

bool is_path_not_found_status(uint32_t status) {
    return status == SMB2_STATUS_NO_SUCH_FILE ||
           status == SMB2_STATUS_OBJECT_NAME_NOT_FOUND ||
           status == SMB2_STATUS_OBJECT_PATH_NOT_FOUND ||
           status == SMB2_STATUS_OBJECT_PATH_INVALID;
}

bool is_path_not_found_status_hint(int status) {
    return status == -ENOENT || status == -ENOTDIR;
}

bool valid_endpoint_char(char c) {
    const unsigned char u = static_cast<unsigned char>(c);
    return u >= 0x20 && u < 0x7F && c != '\\';
}

bool split_server_authority(const char *server,
                            char *host,
                            size_t host_size,
                            const char **port_suffix) {
    if (!server || !server[0] || !host || host_size == 0 || !port_suffix) {
        return false;
    }

    *port_suffix = "";
    const char *host_start = server;
    size_t host_len = strlen(server);

    if (server[0] == '[') {
        const char *closing = strchr(server + 1, ']');
        if (!closing) return false;

        host_start = server + 1;
        host_len = static_cast<size_t>(closing - host_start);
        if (closing[1] != '\0') {
            if (closing[1] != ':' || closing[2] == '\0') return false;
            *port_suffix = closing + 1;
        }
    } else {
        const char *first_colon = strchr(server, ':');
        const char *last_colon = strrchr(server, ':');
        if (first_colon && first_colon == last_colon) {
            if (first_colon == server || first_colon[1] == '\0') return false;
            host_len = static_cast<size_t>(first_colon - server);
            *port_suffix = first_colon;
        }
    }

    if (host_len == 0 || host_len >= host_size) return false;
    memcpy(host, host_start, host_len);
    host[host_len] = '\0';
    return true;
}

bool append_path_segment(char *path,
                         size_t path_size,
                         const char *segment,
                         size_t segment_len) {
    if (!path || !segment || segment_len == 0) return false;
    const size_t len = strlen(path);
    const size_t slash = len == 0 ? 0 : 1;
    if (len + slash + segment_len >= path_size) return false;
    if (slash) path[len] = '/';
    memcpy(path + len + slash, segment, segment_len);
    path[len + slash + segment_len] = '\0';
    return true;
}

}  // namespace

StorageSmbClient::~StorageSmbClient() {
    abort_connection();
}

void StorageSmbClient::set_error(char *error_out,
                                 size_t error_out_size,
                                 const char *error) const {
    copy_cstr(error_out, error_out_size, error ? error : "");
}

const char *StorageSmbClient::last_error() const {
    if (!ctx_) return "not_connected";
    const char *err = smb2_get_error(ctx_);
    return err && *err ? err : "smb_error";
}

uint32_t StorageSmbClient::last_status(int status_hint) const {
    if (status_hint != 0) {
        return static_cast<uint32_t>(status_hint);
    }
    return ctx_ ? static_cast<uint32_t>(smb2_get_nterror(ctx_)) : 0;
}

void StorageSmbClient::set_smb_error(char *error_out,
                                     size_t error_out_size,
                                     const char *operation,
                                     int status_hint,
                                     uint32_t raw_status) const {
    if (!error_out || error_out_size == 0) return;
    if (!operation || !*operation) operation = "smb";
    if (status_hint == -ECANCELED) {
        set_error(error_out, error_out_size, "preempted");
        return;
    }
    if (status_hint == -ETIMEDOUT) {
        set_error(error_out, error_out_size, "operation_timeout");
        return;
    }

    // libsmb2 maps LOGON_FAILURE and a refused TCP connection to the same errno.
    // Read the server status before formatting (and possibly truncating) its text.
    // Raw compound replies bypass the high-level client's last error.
    const uint32_t server_status = raw_status ? raw_status : last_status();
    switch (server_status) {
        case SMB2_STATUS_IO_TIMEOUT:
        case SMB2_STATUS_NETWORK_NAME_DELETED:
        case SMB2_STATUS_REMOTE_DISCONNECT:
        case SMB2_STATUS_CONNECTION_DISCONNECTED:
        case SMB2_STATUS_CONNECTION_RESET:
        case SMB2_STATUS_CONNECTION_ABORTED:
            set_error(error_out, error_out_size, "smb_transport");
            return;
        case SMB2_STATUS_LOGON_FAILURE:
        case SMB2_STATUS_ACCESS_DENIED:
        case SMB2_STATUS_WRONG_PASSWORD:
        case SMB2_STATUS_NO_SUCH_USER:
        case SMB2_STATUS_ACCOUNT_RESTRICTION:
        case SMB2_STATUS_ACCOUNT_DISABLED:
        case SMB2_STATUS_ACCOUNT_LOCKED_OUT:
        case SMB2_STATUS_INVALID_LOGON_HOURS:
        case SMB2_STATUS_INVALID_WORKSTATION:
        case SMB2_STATUS_ACCOUNT_EXPIRED:
        case SMB2_STATUS_PASSWORD_EXPIRED:
        case SMB2_STATUS_PASSWORD_MUST_CHANGE:
            log_remote_field(LOG_DEBUG, SmbLog, operation,
                             raw_status ? nterror_to_str(raw_status) : last_error());
            set_error(error_out, error_out_size, "smb_access_denied");
            return;
    }
    if (status_hint == -ECONNRESET || status_hint == -EPIPE || status_hint == -ENOTCONN ||
        status_hint == -ENETDOWN || status_hint == -EHOSTUNREACH || status_hint == -ENETUNREACH) {
        set_error(error_out, error_out_size, "smb_transport");
        return;
    }

    const char *err = raw_status ? nterror_to_str(raw_status) : (ctx_ ? smb2_get_error(ctx_) : "");
    if (err && *err) {
        snprintf(error_out, error_out_size, "%s:%s", operation, err);
        return;
    }

    if (status_hint < 0 && status_hint > -4096 &&
        (!ctx_ || smb2_get_nterror(ctx_) == 0)) {
        const int local_errno = -status_hint;
        snprintf(error_out, error_out_size, "%s:errno_%d:%s",
                 operation, local_errno, strerror(local_errno));
        return;
    }

    const uint32_t status = last_status(status_hint);
    if (status != 0) {
        const char *name = nterror_to_str(status);
        if (name && *name && strcmp(name, "Unknown error") != 0) {
            snprintf(error_out, error_out_size, "%s:%s", operation, name);
        } else {
            snprintf(error_out, error_out_size, "%s:0x%08lx", operation,
                     static_cast<unsigned long>(status));
        }
        return;
    }

    snprintf(error_out, error_out_size, "%s:smb_error", operation);
}

bool StorageSmbClient::parse_endpoint(const char *endpoint,
                                      char *error_out,
                                      size_t error_out_size) {
    server_[0] = '\0';
    share_[0] = '\0';
    base_path_[0] = '\0';

    if (!endpoint || strncmp(endpoint, "//", 2) != 0) {
        set_error(error_out, error_out_size, "bad_endpoint");
        return false;
    }
    for (const char *p = endpoint; *p; ++p) {
        if (!valid_endpoint_char(*p)) {
            set_error(error_out, error_out_size, "bad_endpoint_char");
            return false;
        }
    }

    const char *host_start = endpoint + 2;
    const char *share_start = strchr(host_start, '/');
    if (!share_start || share_start == host_start) {
        set_error(error_out, error_out_size, "missing_smb_host");
        return false;
    }
    const size_t host_len = static_cast<size_t>(share_start - host_start);
    if (host_len >= sizeof(server_)) {
        set_error(error_out, error_out_size, "smb_host_too_long");
        return false;
    }
    memcpy(server_, host_start, host_len);
    server_[host_len] = '\0';

    share_start++;
    const char *base_start = strchr(share_start, '/');
    const size_t share_len =
        base_start ? static_cast<size_t>(base_start - share_start)
                   : strlen(share_start);
    if (share_len == 0 || share_len >= sizeof(share_)) {
        set_error(error_out, error_out_size, "bad_smb_share");
        return false;
    }
    memcpy(share_, share_start, share_len);
    share_[share_len] = '\0';

    if (base_start && base_start[1] != '\0') {
        base_start++;
        size_t base_len = strlen(base_start);
        while (base_len > 0 && base_start[base_len - 1] == '/') base_len--;
        if (base_len >= sizeof(base_path_)) {
            set_error(error_out, error_out_size, "smb_base_too_long");
            return false;
        }
        memcpy(base_path_, base_start, base_len);
        base_path_[base_len] = '\0';
    }

    return true;
}

bool StorageSmbClient::configure(const char *endpoint,
                                 const char *user,
                                 const char *password,
                                 char *error_out,
                                 size_t error_out_size) {
    abort_connection();
    if (!parse_endpoint(endpoint, error_out, error_out_size)) return false;
    copy_cstr(user_, sizeof(user_), user);
    copy_cstr(password_, sizeof(password_), password);

    set_error(error_out, error_out_size, "");
    return true;
}

StorageRemoteResult StorageSmbClient::resolve_host(char *error, size_t size) {
    char host[AC_STORAGE_REMOTE_HOST_MAX] = {};
    const char *port = "";
    if (!split_server_authority(server_, host, sizeof(host), &port)) {
        set_error(error, size, "bad_smb_host");
        return StorageRemoteResult::Error;
    }
    const auto result = resolver_.step(SmbLog, host, error, size);
    if (result != StorageRemoteResult::Ready) return result;

    const char *address = resolver_.address();
    const int n = snprintf(resolved_server_, sizeof(resolved_server_),
                           strchr(address, ':') ? "[%s]%s" : "%s%s", address, port);
    if (n < 0 || size_t(n) >= sizeof(resolved_server_)) {
        set_error(error, size, "resolved_host_too_long");
        return StorageRemoteResult::Error;
    }
    return StorageRemoteResult::Ready;
}

bool StorageSmbClient::configure_socket_options(
    int fd, char *error_out, size_t error_out_size) {
    if (fd < 0) {
        set_error(error_out, error_out_size, "socket_unavailable");
        return false;
    }

    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || (!(flags & O_NONBLOCK) &&
                      fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0)) {
        set_error(error_out, error_out_size, "socket_nonblocking_failed");
        Log::logf(SmbLog,
                  LOG_ERROR,
                  "failed to configure nonblocking socket fd=%d "
                  "errno=%d\n",
                  fd,
                  errno);
        return false;
    }
    if (configured_socket_ == fd) return true;

    const int one = 1;
    if (setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0) {
        Log::logf(SmbLog,
                  LOG_WARN,
                  "setsockopt(TCP_NODELAY) errno=%d\n",
                  errno);
    }

    configured_socket_ = fd;
    return true;
}

bool StorageSmbClient::begin_operation(OperationKind kind,
                                       char *error_out,
                                       size_t error_out_size) {
    if (operation_) {
        if (operation_kind_ == kind) return true;
        set_error(error_out, error_out_size, "operation_busy");
        return false;
    }

    operation_ = new (std::nothrow) StorageSmbPendingOperation();
    if (!operation_) {
        set_error(error_out, error_out_size, "smb_operation_alloc");
        return false;
    }

    operation_kind_ = kind;
    modifying_ = kind != OperationKind::Connect && kind != OperationKind::Disconnect &&
                 kind != OperationKind::Stat;
    operation_->started_ms = millis();
    return true;
}

StorageRemoteResult StorageSmbClient::poll_operation(
    OperationKind kind,
    int &status_out,
    const BackgroundOperationControl *control,
    char *error_out,
    size_t error_out_size) {
    status_out = 0;
    if (!operation_ || operation_kind_ != kind) {
        set_error(error_out, error_out_size, "operation_state_mismatch");
        return StorageRemoteResult::Error;
    }
    if (operation_->callback.finished) {
        status_out = operation_->callback.status;
        return StorageRemoteResult::Ready;
    }

    const uint32_t now_ms = millis();
    if (control) {
        const BackgroundOperationStop reason = control->stop_reason(now_ms);
        if (reason == BackgroundOperationStop::Aborted) {
            set_error(error_out, error_out_size, "preempted");
            abort_connection();
            return StorageRemoteResult::Error;
        }
        if (reason == BackgroundOperationStop::Deadline) {
            set_error(error_out, error_out_size, "operation_timeout");
            abort_connection();
            return StorageRemoteResult::Error;
        }
    }
    if (static_cast<uint32_t>(now_ms - operation_->started_ms) >=
        SMB_EVENT_LOOP_TIMEOUT_MS) {
        set_error(error_out, error_out_size, "operation_timeout");
        abort_connection();
        return StorageRemoteResult::Error;
    }

    const int fd = smb2_get_fd(ctx_);
    if (fd < 0) {
        set_error(error_out, error_out_size, "socket_unavailable");
        abort_connection();
        return StorageRemoteResult::Error;
    }
    if (!configure_socket_options(fd, error_out, error_out_size)) {
        abort_connection();
        return StorageRemoteResult::Error;
    }

    pollfd pfd = {};
    pfd.fd = fd;
    pfd.events = smb2_which_events(ctx_);
    const int poll_status = poll(&pfd, 1, 0);
    if (poll_status < 0) {
        set_smb_error(error_out, error_out_size, "poll",
                      errno ? -errno : -EIO);
        abort_connection();
        return StorageRemoteResult::Error;
    }

    if (pfd.revents) {
        // libsmb2 drains all immediately available socket work in one call.
        // Run at most one such call per export tick so core 0 can run idle.
        const int service_status = smb2_service(ctx_, pfd.revents);
        if (service_status < 0 && !operation_->callback.finished) {
            set_smb_error(error_out, error_out_size,
                          "service", service_status);
            abort_connection();
            return StorageRemoteResult::Error;
        }
    }

    if (!operation_ || !operation_->callback.finished) {
        return StorageRemoteResult::Waiting;
    }

    status_out = operation_->callback.status;
    return StorageRemoteResult::Ready;
}

void StorageSmbClient::clear_operation() {
    delete operation_;
    operation_ = nullptr;
    operation_kind_ = OperationKind::None;
}

StorageRemoteResult StorageSmbClient::step_connect(
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *operation) {
    if (connected_) return StorageRemoteResult::Ready;
    if (!server_[0] || !share_[0]) {
        set_error(error_out, error_out_size, "not_configured");
        return StorageRemoteResult::Error;
    }
    if (!resolved_server_[0]) {
        set_error(error_out, error_out_size, "host_not_resolved");
        return StorageRemoteResult::Error;
    }

    if (!operation_) {
        ctx_ = smb2_init_context();
        if (!ctx_) {
            set_error(error_out, error_out_size, "smb_context_alloc");
            Log::logf(SmbLog, LOG_ERROR,
                      "context allocation failed\n");
            return StorageRemoteResult::Error;
        }

        smb2_set_timeout(ctx_, SMB_COMMAND_TIMEOUT_SECONDS);
        smb2_set_security_mode(ctx_, SMB2_NEGOTIATE_SIGNING_ENABLED);
        if (user_[0]) {
            smb2_set_user(ctx_, user_);
            smb2_set_password(ctx_, password_);
        }

        if (!begin_operation(OperationKind::Connect,
                             error_out, error_out_size)) {
            smb2_destroy_context(ctx_);
            ctx_ = nullptr;
            return StorageRemoteResult::Error;
        }

        Log::logf(SmbLog, LOG_DEBUG, "connecting server=%s\n", server_);
        Log::logf(SmbLog, LOG_DEBUG, "share=%s\n", share_);

        const int rc = smb2_connect_share_async(
            ctx_, resolved_server_, share_, nullptr,
            smb_generic_cb, &operation_->callback);
        if (rc < 0) {
            operation_->callback.status = rc;
            operation_->callback.finished = true;
        }
    }

    int status = 0;
    const StorageRemoteResult result = poll_operation(
        OperationKind::Connect, status, operation,
        error_out, error_out_size);
    if (result != StorageRemoteResult::Ready) return result;

    clear_operation();
    if (status != 0) {
        char error[AC_STORAGE_ERROR_MAX] = {};
        set_smb_error(error, sizeof(error), "connect", status);
        set_error(error_out, error_out_size, error);
        Log::logf(SmbLog, LOG_DEBUG,
                  "connect failed error=%s\n", error);
        smb2_destroy_context(ctx_);
        ctx_ = nullptr;
        return StorageRemoteResult::Error;
    }

    connected_ = true;
    set_error(error_out, error_out_size, "");
    return StorageRemoteResult::Ready;
}

StorageRemoteResult StorageSmbClient::step_disconnect(
    const BackgroundOperationControl *control) {
    if (!ctx_) {
        connected_ = false;
        writer_ = nullptr;
        return StorageRemoteResult::Ready;
    }
    if (writer_) {
        abort_connection();
        return StorageRemoteResult::Ready;
    }
    if (!connected_) {
        abort_connection();
        return StorageRemoteResult::Ready;
    }

    if (!operation_) {
        if (!begin_operation(OperationKind::Disconnect, nullptr, 0)) {
            abort_connection();
            return StorageRemoteResult::Ready;
        }

        const int rc = smb2_disconnect_share_async(
            ctx_, smb_generic_cb, &operation_->callback);
        if (rc < 0) {
            operation_->callback.status = rc;
            operation_->callback.finished = true;
        }
    }

    int status = 0;
    const StorageRemoteResult result = poll_operation(
        OperationKind::Disconnect, status, control, nullptr, 0);
    if (result == StorageRemoteResult::Waiting) return result;
    if (result == StorageRemoteResult::Error) {
        return StorageRemoteResult::Ready;
    }

    clear_operation();
    reset_ensure_directory();
    smb2_destroy_context(ctx_);
    ctx_ = nullptr;
    connected_ = false;
    return StorageRemoteResult::Ready;
}

StorageRemoteResult StorageSmbClient::step_check(bool create_directory, char *error, size_t size,
                                                  const BackgroundOperationControl *control) {
    if (create_directory) return step_ensure_directory(base_path_, error, size, control);

    StorageRemoteStat stat{};
    const auto result = step_stat(base_path_, stat, error, size, control);
    if (result != StorageRemoteResult::Ready) return result;
    if (stat.exists && stat.directory) return StorageRemoteResult::Ready;
    set_error(error, size, "directory_missing");
    return StorageRemoteResult::Error;
}

StorageRemoteResult StorageSmbClient::step_stat(
    const char *remote_path,
    StorageRemoteStat &out,
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *control) {
    out = StorageRemoteStat();
    if (!connected_ || !ctx_) {
        set_error(error_out, error_out_size, "not_connected");
        return StorageRemoteResult::Error;
    }
    if (!remote_path || remote_path[0] == '\0') {
        out.exists = true;
        out.directory = true;
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }

    if (!operation_) {
        if (!begin_operation(OperationKind::Stat,
                             error_out, error_out_size)) {
            return StorageRemoteResult::Error;
        }

        const int rc = smb2_stat_async(
            ctx_, remote_path, &operation_->stat,
            smb_generic_cb, &operation_->callback);
        if (rc < 0) {
            operation_->callback.status = rc;
            operation_->callback.finished = true;
        }
    }

    int status = 0;
    const StorageRemoteResult result = poll_operation(
        OperationKind::Stat, status, control,
        error_out, error_out_size);
    if (result != StorageRemoteResult::Ready) return result;

    const smb2_stat_64 native = operation_->stat;
    if (status == 0) {
        out.exists = true;
        out.directory = native.smb2_type == SMB2_TYPE_DIRECTORY;
        out.size = native.smb2_size;
        clear_operation();
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }

    const char *err = last_error();
    if (is_path_not_found_status_hint(status) ||
        is_path_not_found_error(err) ||
        is_path_not_found_status(last_status(status))) {
        clear_operation();
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }

    set_smb_error(error_out, error_out_size, "stat", status);
    clear_operation();
    return StorageRemoteResult::Error;
}

StorageRemoteResult StorageSmbClient::step_mkdir(
    const char *remote_path,
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *control) {
    if (!connected_ || !ctx_) {
        set_error(error_out, error_out_size, "not_connected");
        return StorageRemoteResult::Error;
    }
    if (!remote_path || !remote_path[0]) {
        set_error(error_out, error_out_size, "bad_remote_path");
        return StorageRemoteResult::Error;
    }

    if (!operation_) {
        if (!begin_operation(OperationKind::Mkdir,
                             error_out, error_out_size)) {
            return StorageRemoteResult::Error;
        }

        const int rc = smb2_mkdir_async(
            ctx_, remote_path, smb_generic_cb, &operation_->callback);
        if (rc < 0) {
            operation_->callback.status = rc;
            operation_->callback.finished = true;
        }
    }

    int status = 0;
    const StorageRemoteResult result = poll_operation(
        OperationKind::Mkdir, status, control,
        error_out, error_out_size);
    if (result != StorageRemoteResult::Ready) return result;

    if (status == 0) {
        clear_operation();
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }

    set_smb_error(error_out, error_out_size, "mkdir", status);
    clear_operation();
    Log::logf(SmbLog, LOG_DEBUG, "mkdir failed error=%s\n",
              error_out && error_out[0] ? error_out : "mkdir_failed");
    log_remote_field(LOG_DEBUG, SmbLog, "directory", remote_path);
    return StorageRemoteResult::Error;
}

bool StorageSmbClient::begin_ensure_directory(const char *remote_path,
                                              char *error_out,
                                              size_t error_out_size) {
    // A matching target resumes a walk, or hits the last completed one.
    if (!strcmp(ensure_target_, remote_path)) return true;
    if (ensure_phase_ != EnsureDirectoryPhase::Idle) {
        set_error(error_out, error_out_size, "operation_busy");
        return false;
    }
    if (strlen(remote_path) >= sizeof(ensure_target_)) {
        set_error(error_out, error_out_size, "remote_path_too_long");
        return false;
    }

    copy_cstr(ensure_target_, sizeof(ensure_target_), remote_path);
    return advance_ensure_directory(error_out, error_out_size);
}

bool StorageSmbClient::advance_ensure_directory(char *error_out,
                                                size_t error_out_size) {
    if (ensure_phase_ == EnsureDirectoryPhase::Idle) {
        active_path_[0] = '\0';
        ensure_mkdir_error_[0] = '\0';
        ensure_cursor_ = 0;
    }
    while (ensure_target_[ensure_cursor_] == '/') ensure_cursor_++;
    if (ensure_target_[ensure_cursor_] == '\0') {
        ensure_phase_ = EnsureDirectoryPhase::Idle;
        return true;
    }

    const size_t segment_start = ensure_cursor_;
    while (ensure_target_[ensure_cursor_] != '/' &&
           ensure_target_[ensure_cursor_] != '\0') {
        ensure_cursor_++;
    }
    const size_t segment_len = ensure_cursor_ - segment_start;
    if (!append_path_segment(active_path_, sizeof(active_path_),
                             ensure_target_ + segment_start, segment_len)) {
        set_error(error_out, error_out_size, "remote_path_too_long");
        reset_ensure_directory();
        return false;
    }

    ensure_phase_ = EnsureDirectoryPhase::Stat;
    return true;
}

void StorageSmbClient::reset_ensure_directory() {
    ensure_target_[0] = '\0';
    ensure_phase_ = EnsureDirectoryPhase::Idle;
}

StorageRemoteResult StorageSmbClient::step_ensure_directory(
    const char *remote_path,
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *control) {
    if (!connected_ || !ctx_) {
        set_error(error_out, error_out_size, "not_connected");
        return StorageRemoteResult::Error;
    }
    if (!remote_path || !remote_path[0]) {
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }
    if (writer_ || (operation_ && ensure_phase_ == EnsureDirectoryPhase::Idle)) {
        set_error(error_out, error_out_size, "operation_busy");
        return StorageRemoteResult::Error;
    }
    if (!begin_ensure_directory(remote_path, error_out, error_out_size)) {
        return StorageRemoteResult::Error;
    }
    if (ensure_phase_ == EnsureDirectoryPhase::Idle) {
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }

    StorageRemoteStat remote;
    StorageRemoteResult result = StorageRemoteResult::Waiting;
    switch (ensure_phase_) {
        case EnsureDirectoryPhase::Stat:
            result = step_stat(active_path_, remote,
                               error_out, error_out_size, control);
            if (result == StorageRemoteResult::Error) reset_ensure_directory();
            if (result != StorageRemoteResult::Ready) return result;
            if (remote.exists && !remote.directory) {
                set_error(error_out, error_out_size,
                          "remote_not_directory");
                reset_ensure_directory();
                return StorageRemoteResult::Error;
            }
            if (!remote.exists) {
                ensure_phase_ = EnsureDirectoryPhase::Mkdir;
                return StorageRemoteResult::Waiting;
            }
            if (!advance_ensure_directory(error_out, error_out_size)) {
                return StorageRemoteResult::Error;
            }
            break;

        case EnsureDirectoryPhase::Mkdir:
            result = step_mkdir(active_path_,
                                error_out, error_out_size, control);
            if (result == StorageRemoteResult::Waiting) return result;
            if (result == StorageRemoteResult::Error) {
                if (!connected_) {
                    reset_ensure_directory();
                    return result;
                }
                copy_cstr(ensure_mkdir_error_,
                          sizeof(ensure_mkdir_error_),
                          error_out);
                ensure_phase_ = EnsureDirectoryPhase::Verify;
                return StorageRemoteResult::Waiting;
            }
            if (!advance_ensure_directory(error_out, error_out_size)) {
                return StorageRemoteResult::Error;
            }
            break;

        case EnsureDirectoryPhase::Verify:
            result = step_stat(active_path_, remote,
                               error_out, error_out_size, control);
            if (result == StorageRemoteResult::Waiting) return result;
            if (result == StorageRemoteResult::Ready &&
                remote.exists && remote.directory) {
                if (!advance_ensure_directory(error_out, error_out_size)) {
                    return StorageRemoteResult::Error;
                }
                break;
            }
            set_error(error_out, error_out_size,
                      ensure_mkdir_error_[0]
                          ? ensure_mkdir_error_ : "mkdir_failed");
            reset_ensure_directory();
            return StorageRemoteResult::Error;

        case EnsureDirectoryPhase::Idle:
            break;
    }

    if (ensure_phase_ == EnsureDirectoryPhase::Idle) {
        set_error(error_out, error_out_size, "");
        return StorageRemoteResult::Ready;
    }
    return StorageRemoteResult::Waiting;
}

bool StorageSmbClient::temporary_path(char *path, size_t capacity, char *error, size_t size) const {
    // One scratch file per device and directory, separate from NFS on the same share.
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        set_error(error, size, "smb_device_id");
        return false;
    }

    const char *slash = strrchr(active_path_, '\\');
    const int prefix = slash ? int(slash + 1 - active_path_) : 0;
    const int n = snprintf(path, capacity, "%.*s.airbridge-smb-%02x%02x%02x%02x%02x%02x.part",
                           prefix, active_path_, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (n < 0 || size_t(n) >= capacity || !strcasecmp(path, active_path_)) {
        set_error(error, size, "bad_remote_path");
        return false;
    }
    return true;
}

StorageRemoteResult StorageSmbClient::step_file_action(
    OperationKind kind, char *error, size_t size,
    const BackgroundOperationControl *control) {
    using Result = StorageRemoteResult;
    const bool publish = kind == OperationKind::Publish;

    if (!operation_) {
        char temporary[SMB_TEMPORARY_PATH_MAX];
        if (!temporary_path(temporary, sizeof(temporary), error, size) ||
            !begin_operation(kind, error, size)) return Result::Error;

        smb2_create_request create = {};
        create.impersonation_level = SMB2_IMPERSONATION_IMPERSONATION;
        create.desired_access = SMB2_DELETE;
        create.file_attributes = SMB2_FILE_ATTRIBUTE_NORMAL;
        create.create_disposition = SMB2_FILE_OPEN;
        create.create_options = SMB2_FILE_NON_DIRECTORY_FILE | SMB2_FILE_OPEN_REPARSE_POINT;
        if (!publish) create.create_options |= SMB2_FILE_DELETE_ON_CLOSE;
        create.name = temporary;

        auto *open = smb2_cmd_create_async(ctx_, &create, smb_compound_cb, operation_);
        if (open && publish) {
            // libsmb2's smb2_rename_async always sets ReplaceIfExists to zero.
            smb2_file_rename_info rename = {};
            rename.replace_if_exist = 1;
            rename.file_name = reinterpret_cast<const uint8_t *>(active_path_);

            smb2_set_info_request info = {};
            info.info_type = SMB2_0_INFO_FILE;
            info.file_info_class = SMB2_FILE_RENAME_INFORMATION;
            memcpy(info.file_id, compound_file_id, SMB2_FD_SIZE);
            info.input_data = &rename;

            auto *replace = smb2_cmd_set_info_async(ctx_, &info, smb_compound_cb, operation_);
            if (!replace) {
                smb2_free_pdu(ctx_, open);
                open = nullptr;
            } else {
                smb2_add_compound_pdu(ctx_, open, replace);
            }
        }

        smb2_close_request close = {};
        memcpy(close.file_id, compound_file_id, SMB2_FD_SIZE);
        auto *end = open ? smb2_cmd_close_async(ctx_, &close, smb_generic_cb,
                                                &operation_->callback) : nullptr;
        if (!end) {
            if (open) smb2_free_pdu(ctx_, open);
            clear_operation();
            set_error(error, size, "request_alloc_failed");
            return Result::Error;
        }

        smb2_add_compound_pdu(ctx_, open, end);
        smb2_queue_pdu(ctx_, open);
        return Result::Waiting;
    }

    int status = 0;
    const auto result = poll_operation(kind, status, control, error, size);
    if (result != Result::Ready) return result;

    const uint32_t failure = operation_->compound_error ? operation_->compound_error : uint32_t(status);
    clear_operation();
    if (!failure) {
        set_error(error, size, "");
        return Result::Ready;
    }

    set_smb_error(error, size, publish ? "rename" : "remove_partial", 0, failure);
    return Result::Error;
}

StorageRemoteResult StorageSmbClient::step_open_writer(
    const char *remote_path,
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *control) {
    if (!connected_ || !ctx_) {
        set_error(error_out, error_out_size, "not_connected");
        return StorageRemoteResult::Error;
    }
    if (writer_) {
        set_error(error_out, error_out_size, "writer_busy");
        return StorageRemoteResult::Error;
    }
    if (!remote_path || !remote_path[0] || strlen(remote_path) >= sizeof(active_path_)) {
        set_error(error_out, error_out_size, "bad_remote_path");
        return StorageRemoteResult::Error;
    }

    using Result = StorageRemoteResult;
    const auto same_parent = [&] {
        const char *slash = strrchr(remote_path, '/');
        return slash && slash != remote_path && size_t(slash - remote_path) == strlen(ensure_target_) &&
               !strncmp(remote_path, ensure_target_, slash - remote_path);
    };
    const bool walking = ensure_phase_ != EnsureDirectoryPhase::Idle;
    const bool retry = walking || operation_kind_ == OperationKind::RemovePartial ||
                       operation_kind_ == OperationKind::Reopen;
    const auto kind = retry ? OperationKind::Reopen : OperationKind::Open;

    if (walking) {
        if (!same_parent()) {
            set_error(error_out, error_out_size, "operation_busy");
            return Result::Error;
        }
        const auto result = step_ensure_directory(ensure_target_, error_out, error_out_size, control);
        if (result != Result::Ready) return result;
    } else if (operation_kind_ == OperationKind::RemovePartial) {
        const auto result = step_file_action(operation_kind_, error_out, error_out_size, control);
        if (result != Result::Ready) return result;
    }

    if (!operation_) {
        copy_cstr(active_path_, sizeof(active_path_), remote_path);
        for (char *p = active_path_; *p; ++p) {
            if (*p == '/') *p = '\\';
        }

        char temporary[SMB_TEMPORARY_PATH_MAX];
        if (!temporary_path(temporary, sizeof(temporary), error_out, error_out_size) ||
            !begin_operation(kind, error_out, error_out_size)) return Result::Error;

        const int rc = smb2_open_async(
            ctx_, temporary, O_WRONLY | O_CREAT | O_EXCL,
            smb_generic_cb, &operation_->callback);

        if (rc < 0) {
            set_smb_error(error_out, error_out_size, "open", rc);
            clear_operation();
            return Result::Error;
        }
        return Result::Waiting;
    }

    int status = 0;
    const auto result = poll_operation(kind, status, control, error_out, error_out_size);
    if (result != Result::Ready) return result;

    // Never truncate an existing path. Remove a leftover from a previous
    // connection and try an exclusive create just once more.
    if (!retry && status == -EEXIST) {
        clear_operation();
        return step_file_action(OperationKind::RemovePartial, error_out, error_out_size, control);
    }

    // A folder may disappear between uploads. Recheck that exact parent
    // once, using the same directory walk as the first upload.
    if (!retry && status == -ENOENT && same_parent()) {
        clear_operation();
        return advance_ensure_directory(error_out, error_out_size) ? Result::Waiting : Result::Error;
    }

    struct smb2fh *opened = static_cast<struct smb2fh *>(
        operation_->callback.result);
    if (status < 0 || !opened) {
        reset_ensure_directory();
        set_smb_error(error_out, error_out_size, "open", status);
        clear_operation();
        return StorageRemoteResult::Error;
    }

    writer_ = opened;
    clear_operation();
    set_error(error_out, error_out_size, "");
    return StorageRemoteResult::Ready;
}

StorageRemoteResult StorageSmbClient::step_write(
    const uint8_t *data,
    size_t len,
    size_t &written_out,
    char *error_out,
    size_t error_out_size,
    const BackgroundOperationControl *control) {
    written_out = 0;
    if (!connected_ || !ctx_ || !writer_) {
        set_error(error_out, error_out_size, "writer_not_open");
        return StorageRemoteResult::Error;
    }
    if (!data || len == 0 || len > UINT32_MAX) {
        set_error(error_out, error_out_size, "bad_write");
        return StorageRemoteResult::Error;
    }

    if (write_size_ == 0) {
        write_data_ = data;
        write_size_ = len;
        write_offset_ = 0;
    } else if (write_data_ != data || write_size_ != len) {
        set_error(error_out, error_out_size, "operation_busy");
        return StorageRemoteResult::Error;
    }

    if (!operation_) {
        if (!begin_operation(OperationKind::Write,
                             error_out, error_out_size)) {
            return StorageRemoteResult::Error;
        }

        uint32_t max_write = smb2_get_max_write_size(ctx_);
        if (max_write == 0) max_write = UINT32_MAX;
        size_t chunk = write_size_ - write_offset_;
        if (chunk > max_write) chunk = max_write;
        if (chunk > UINT32_MAX) chunk = UINT32_MAX;
        write_chunk_size_ = chunk;

        const int rc = smb2_write_async(
            ctx_, writer_, write_data_ + write_offset_,
            static_cast<uint32_t>(chunk),
            smb_generic_cb, &operation_->callback);
        if (rc < 0) {
            operation_->callback.status = rc;
            operation_->callback.finished = true;
        }
    }

    int status = 0;
    const StorageRemoteResult result = poll_operation(
        OperationKind::Write, status, control,
        error_out, error_out_size);
    if (result == StorageRemoteResult::Waiting) return result;
    if (result == StorageRemoteResult::Error) {
        write_data_ = nullptr;
        write_size_ = 0;
        write_offset_ = 0;
        write_chunk_size_ = 0;
        return result;
    }

    clear_operation();
    if (status <= 0 || static_cast<size_t>(status) > write_chunk_size_) {
        if (status < 0) {
            set_smb_error(error_out, error_out_size, "write", status);
        } else {
            set_error(error_out, error_out_size, "write_short");
        }
        write_data_ = nullptr;
        write_size_ = 0;
        write_offset_ = 0;
        write_chunk_size_ = 0;
        return StorageRemoteResult::Error;
    }

    write_offset_ += static_cast<size_t>(status);
    write_chunk_size_ = 0;
    if (write_offset_ < write_size_) {
        return StorageRemoteResult::Waiting;
    }

    written_out = write_offset_;
    write_data_ = nullptr;
    write_size_ = 0;
    write_offset_ = 0;
    set_error(error_out, error_out_size, "");
    return StorageRemoteResult::Ready;
}

StorageRemoteResult StorageSmbClient::step_close_writer(
    bool publish, char *error, size_t size, const BackgroundOperationControl *control) {
    using Result = StorageRemoteResult;
    if (operation_kind_ == OperationKind::Publish || operation_kind_ == OperationKind::RemovePartial) {
        return step_file_action(operation_kind_, error, size, control);
    }
    if (!ctx_ || !writer_ || write_size_) {
        set_error(error, size, write_size_ ? "incomplete_write" : "writer_not_open");
        return Result::Error;
    }

    const bool flush = publish && !operation_;
    if (operation_) {
        const bool closing = operation_kind_ == OperationKind::Close;
        const auto kind = closing ? OperationKind::Close : OperationKind::Flush;
        int status = 0;
        const auto result = poll_operation(kind, status, control, error, size);
        if (result != Result::Ready) return result;

        if (closing) writer_ = nullptr;
        clear_operation();
        if (status < 0) {
            set_smb_error(error, size, closing ? "close" : "flush", status);
            return Result::Error;
        }
        if (closing) {
            return step_file_action(publish ? OperationKind::Publish : OperationKind::RemovePartial,
                                    error, size, control);
        }
    }

    if (!begin_operation(flush ? OperationKind::Flush : OperationKind::Close, error, size))
        return Result::Error;

    const int rc = flush ? smb2_fsync_async(ctx_, writer_, smb_generic_cb, &operation_->callback)
                         : smb2_close_async(ctx_, writer_, smb_generic_cb, &operation_->callback);
    if (rc < 0) {
        set_smb_error(error, size, flush ? "flush" : "close", rc);
        clear_operation();
        return Result::Error;
    }
    return Result::Waiting;
}

void StorageSmbClient::abort_connection() {
    resolver_.reset();
    resolved_server_[0] = '\0';
    // destroy_context cancels pending requests and frees open handles.
    // Queuing CLOSE here would replace the callback of an outstanding FLUSH.
    if (ctx_) smb2_destroy_context(ctx_);
    ctx_ = nullptr;
    writer_ = nullptr;
    connected_ = false;
    clear_operation();
    reset_ensure_directory();
    write_data_ = nullptr;
    write_size_ = 0;
    write_offset_ = 0;
    write_chunk_size_ = 0;
    configured_socket_ = -1;
}

}  // namespace aircannect

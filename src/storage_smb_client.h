#pragma once

#include "storage_remote_client.h"

struct smb2_context;
struct smb2fh;

namespace aircannect {

struct StorageSmbPendingOperation;

static constexpr size_t AC_STORAGE_SMB_SHARE_MAX = 64;
static constexpr size_t AC_STORAGE_SMB_USER_MAX = 65;
static constexpr size_t AC_STORAGE_SMB_PASSWORD_MAX = 129;

class StorageSmbClient final : public StorageRemoteClient {
public:
    StorageSmbClient() = default;
    ~StorageSmbClient() override;

    bool configure(const char *endpoint,
                   const char *user,
                   const char *password,
                   char *error_out = nullptr,
                   size_t error_out_size = 0);

    StorageRemoteResult resolve_host(char *error_out = nullptr,
                                     size_t error_out_size = 0) override;
    StorageRemoteResult step_connect(
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;
    StorageRemoteResult step_disconnect(
        const BackgroundOperationControl *operation = nullptr) override;
    bool connected() const { return connected_; }

    StorageRemoteResult step_check(bool create_directory, char *error, size_t size,
                                   const BackgroundOperationControl *control) override;
    StorageRemoteResult step_stat(
        const char *remote_path,
        StorageRemoteStat &out,
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;
    StorageRemoteResult step_ensure_directory(
        const char *remote_path,
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;

    StorageRemoteResult step_open_writer(
        const char *remote_path,
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;
    StorageRemoteResult step_write(
        const uint8_t *data,
        size_t len,
        size_t &written_out,
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;
    StorageRemoteResult step_close_writer(
        bool publish,
        char *error_out = nullptr,
        size_t error_out_size = 0,
        const BackgroundOperationControl *operation = nullptr) override;
    void abort_connection() override;

private:
    enum class OperationKind : uint8_t {
        None,
        Connect,
        Stat,
        Mkdir,
        Open,
        RemovePartial,
        Reopen,
        Write,
        Flush,
        Close,
        Publish,
        Disconnect,
    };

    enum class EnsureDirectoryPhase : uint8_t {
        Idle,
        Stat,
        Mkdir,
        Verify,
    };

    bool parse_endpoint(const char *endpoint,
                        char *error_out,
                        size_t error_out_size);
    bool begin_operation(OperationKind kind,
                         char *error_out,
                         size_t error_out_size);
    StorageRemoteResult poll_operation(
        OperationKind kind,
        int &status_out,
        const BackgroundOperationControl *operation,
        char *error_out,
        size_t error_out_size);
    void clear_operation();
    StorageRemoteResult step_mkdir(
        const char *remote_path,
        char *error_out,
        size_t error_out_size,
        const BackgroundOperationControl *operation);
    bool begin_ensure_directory(const char *remote_path,
                                char *error_out,
                                size_t error_out_size);
    bool advance_ensure_directory(char *error_out,
                                  size_t error_out_size);
    void reset_ensure_directory();
    bool temporary_path(char *path, size_t capacity, char *error, size_t size) const;
    StorageRemoteResult step_file_action(
        OperationKind kind, char *error, size_t size,
        const BackgroundOperationControl *control);
    void set_error(char *error_out,
                   size_t error_out_size,
                   const char *error) const;
    const char *last_error() const;
    uint32_t last_status(int status_hint = 0) const;
    void set_smb_error(char *error_out,
                       size_t error_out_size,
                       const char *operation,
                       int status_hint = 0,
                       uint32_t raw_status = 0) const;
    bool configure_socket_options(int fd, char *error_out, size_t error_out_size);

    char server_[AC_STORAGE_REMOTE_HOST_MAX] = {};
    char share_[AC_STORAGE_SMB_SHARE_MAX] = {};
    char user_[AC_STORAGE_SMB_USER_MAX] = {};
    char password_[AC_STORAGE_SMB_PASSWORD_MAX] = {};

    char resolved_server_[AC_STORAGE_REMOTE_HOST_MAX] = {};

    smb2_context *ctx_ = nullptr;
    struct smb2fh *writer_ = nullptr;
    StorageSmbPendingOperation *operation_ = nullptr;
    OperationKind operation_kind_ = OperationKind::None;
    int configured_socket_ = -1;
    bool connected_ = false;

    char ensure_target_[AC_STORAGE_REMOTE_PATH_MAX] = {};
    // A directory walk and an open writer never overlap on this client.
    char active_path_[AC_STORAGE_REMOTE_PATH_MAX] = {};
    char ensure_mkdir_error_[AC_STORAGE_ERROR_MAX] = {};
    size_t ensure_cursor_ = 0;
    EnsureDirectoryPhase ensure_phase_ = EnsureDirectoryPhase::Idle;

    const uint8_t *write_data_ = nullptr;
    size_t write_size_ = 0;
    size_t write_offset_ = 0;
    size_t write_chunk_size_ = 0;
};

}  // namespace aircannect

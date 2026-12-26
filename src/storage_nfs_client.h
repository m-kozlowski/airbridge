#pragma once

#include "storage_remote_client.h"

namespace aircannect {

struct NfsExportConfig {
    char host[AC_STORAGE_REMOTE_HOST_MAX] = {};
    char export_path[AC_STORAGE_NFS_EXPORT_MAX] = {};
    char directory[AC_STORAGE_REMOTE_BASE_MAX] = {};
    uint32_t uid = 65534;
    uint32_t gid = 65534;
};

class StorageNfsClient final : public StorageRemoteClient {
public:
    ~StorageNfsClient() override;

    // The transfer owns this immutable configuration through disconnect.
    bool configure(const NfsExportConfig &settings, char *error, size_t size);
    StorageRemoteResult resolve_host(char *error, size_t size) override;
    StorageRemoteResult step_connect(char *error, size_t size,
                                     const BackgroundOperationControl *control) override;
    StorageRemoteResult step_check(bool create_directory, char *error, size_t size,
                                   const BackgroundOperationControl *control) override;
    StorageRemoteResult step_disconnect(const BackgroundOperationControl *control) override;
    void abort_connection() override;

    StorageRemoteResult step_stat(const char *path, StorageRemoteStat &stat,
                                  char *error, size_t size,
                                  const BackgroundOperationControl *control) override;
    StorageRemoteResult step_ensure_directory(const char *path, char *error, size_t size,
                                              const BackgroundOperationControl *control) override;

    StorageRemoteResult step_open_writer(const char *path, char *error, size_t size,
                                         const BackgroundOperationControl *control) override;
    StorageRemoteResult step_write(const uint8_t *data, size_t length, size_t &written,
                                   char *error, size_t size,
                                   const BackgroundOperationControl *control) override;
    StorageRemoteResult step_close_writer(bool publish, char *error, size_t size,
                                          const BackgroundOperationControl *control) override;

private:
    struct Session;

    Session *session_ = nullptr;
};

}  // namespace aircannect

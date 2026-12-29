#pragma once

#include <stddef.h>
#include <stdint.h>

#include "background_operation_control.h"
#include "debug_log.h"
#include "storage_path.h"

namespace aircannect {

inline constexpr uint32_t AC_STORAGE_REMOTE_TIMEOUT_MS = 15000;

struct StorageRemoteStat {
    bool exists = false;
    bool directory = false;
    uint64_t size = 0;
};

enum class StorageRemoteResult : uint8_t { Waiting, Ready, Error };

void log_remote_field(log_level_t level, log_cat_t category, const char *key, const char *value);

// A cancelled request detaches from its DNS result. The callback can
// complete even after the export worker has discarded the entire client.
class StorageRemoteHost {
public:
    StorageRemoteHost() = default;
    StorageRemoteHost(const StorageRemoteHost &) = delete;
    ~StorageRemoteHost() { reset(); }
    void reset();
    StorageRemoteResult step(log_cat_t category, const char *host, char *error, size_t size);
    const char *address() const { return address_; }

private:
    struct Lookup;
    Lookup *pending_ = nullptr;
    char address_[AC_STORAGE_REMOTE_HOST_MAX] = {};
    uint32_t started_ms_ = 0;
};

// One outstanding operation per client. WRITE borrows its buffer until
// completion or abort. A successful close publishes the whole file.
class StorageRemoteClient {
public:
    // A check or ensure-directory may issue either a lookup or a write.
    // Report the sub-operation even after the failed request is released.
    bool modifying() const { return modifying_; }

    virtual ~StorageRemoteClient() = default;
    virtual StorageRemoteResult resolve_host(char *error, size_t size) = 0;
    virtual StorageRemoteResult step_connect(char *error, size_t size,
                                             const BackgroundOperationControl *control) = 0;
    // Automatic checks can prepare the destination inside an existing share.
    virtual StorageRemoteResult step_check(bool create_directory, char *error, size_t size,
                                           const BackgroundOperationControl *control) = 0;
    virtual StorageRemoteResult step_disconnect(const BackgroundOperationControl *control) = 0;
    virtual void abort_connection() = 0;

    bool make_remote_path(const char *path, char *out, size_t size) const;
    virtual StorageRemoteResult step_stat(const char *path, StorageRemoteStat &stat,
                                          char *error, size_t size,
                                          const BackgroundOperationControl *control) = 0;
    virtual StorageRemoteResult step_ensure_directory(const char *path, char *error, size_t size,
                                                       const BackgroundOperationControl *control) = 0;
    virtual StorageRemoteResult step_open_writer(const char *path, char *error, size_t size,
                                                 const BackgroundOperationControl *control) = 0;
    virtual StorageRemoteResult step_write(const uint8_t *data, size_t length, size_t &written,
                                          char *error, size_t size,
                                          const BackgroundOperationControl *control) = 0;
    virtual StorageRemoteResult step_close_writer(bool publish, char *error, size_t size,
                                                  const BackgroundOperationControl *control) = 0;

protected:
    bool modifying_ = false;
    StorageRemoteHost resolver_;
    char base_path_[AC_STORAGE_REMOTE_BASE_MAX] = {};
};

}  // namespace aircannect

#pragma once

#include <stddef.h>
#include <stdint.h>

struct nfs_context;
struct nfsfh;

namespace aircannect {

struct StorageNfsRemoteStat {
    bool exists = false;
    bool directory = false;
    uint64_t size = 0;
};

class StorageNfsClient {
public:
    StorageNfsClient() = default;
    ~StorageNfsClient();
    StorageNfsClient(const StorageNfsClient &) = delete;
    StorageNfsClient &operator=(const StorageNfsClient &) = delete;

    bool configure(const char *endpoint, char *error, size_t error_size);
    bool connect(char *error, size_t error_size);
    bool connected() const { return mounted_; }
    bool make_remote_path(const char *absolute_path, char *out, size_t out_size) const;
    bool stat(const char *path, StorageNfsRemoteStat &out,
              char *error, size_t error_size);
    bool ensure_directory(const char *path, char *error, size_t error_size);
    bool open_writer(const char *path, char *error, size_t error_size);
    bool write(const uint8_t *data, size_t size, uint64_t offset,
               size_t &written, char *error, size_t error_size);
    bool close_writer(char *error, size_t error_size);
    void disconnect();

private:
    void set_error(char *out, size_t size, const char *text) const;
    void set_nfs_error(char *out, size_t size, const char *operation) const;

    nfs_context *context_ = nullptr;
    nfsfh *writer_ = nullptr;
    char server_[96] = {};
    char export_[128] = {};
    char base_path_[128] = {};
    bool mounted_ = false;
};

}  // namespace aircannect

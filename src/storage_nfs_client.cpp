#include "storage_nfs_client.h"

#include <Arduino.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

extern "C" {
#include <nfsc/libnfs.h>
}

namespace aircannect {

StorageNfsClient::~StorageNfsClient() {
    disconnect();
}

void StorageNfsClient::set_error(char *out, size_t size, const char *text) const {
    if (out && size) snprintf(out, size, "%s", text ? text : "nfs_error");
}

void StorageNfsClient::set_nfs_error(char *out, size_t size,
                                     const char *operation) const {
    if (!out || !size) return;
    const char *detail = context_ ? nfs_get_error(context_) : nullptr;
    snprintf(out, size, "%s:%s", operation ? operation : "nfs",
             detail && *detail ? detail : "nfs_error");
}

bool StorageNfsClient::configure(const char *endpoint, char *error,
                                 size_t error_size) {
    disconnect();
    server_[0] = export_[0] = base_path_[0] = '\0';
    if (!endpoint || strncmp(endpoint, "nfs://", 6) != 0) {
        set_error(error, error_size, "bad_nfs_endpoint");
        return false;
    }
    const char *host = endpoint + 6;
    const char *path = strchr(host, '/');
    if (!path || path == host || !path[1]) {
        set_error(error, error_size, "bad_nfs_endpoint");
        return false;
    }
    size_t host_len = static_cast<size_t>(path - host);
    if (host_len >= sizeof(server_)) {
        set_error(error, error_size, "nfs_host_too_long");
        return false;
    }
    memcpy(server_, host, host_len);
    server_[host_len] = '\0';

    ++path;
    const char *slash = strchr(path, '/');
    const size_t export_len = slash ? static_cast<size_t>(slash - path) : strlen(path);
    if (!export_len || export_len + 1 >= sizeof(export_)) {
        set_error(error, error_size, "bad_nfs_export");
        return false;
    }
    export_[0] = '/';
    memcpy(export_ + 1, path, export_len);
    export_[export_len + 1] = '\0';
    if (slash && slash[1]) {
        size_t base_len = strlen(slash);
        while (base_len && slash[base_len - 1] == '/') --base_len;
        if (base_len >= sizeof(base_path_)) {
            set_error(error, error_size, "nfs_base_too_long");
            return false;
        }
        memcpy(base_path_, slash, base_len);
        base_path_[base_len] = '\0';
    }

    context_ = nfs_init_context();
    if (!context_) {
        set_error(error, error_size, "nfs_context_alloc");
        return false;
    }
    nfs_set_timeout(context_, 15000);
    return true;
}

bool StorageNfsClient::connect(char *error, size_t error_size) {
    if (mounted_) return true;
    if (!context_) {
        set_error(error, error_size, "nfs_not_configured");
        return false;
    }
    const int rc = nfs_mount(context_, server_, export_);
    if (rc < 0) {
        set_nfs_error(error, error_size, "mount");
        return false;
    }
    mounted_ = true;
    return true;
}

bool StorageNfsClient::make_remote_path(const char *absolute_path,
                                        char *out, size_t out_size) const {
    if (!absolute_path || absolute_path[0] != '/' || !out || !out_size) return false;
    const size_t base_len = strlen(base_path_);
    const size_t path_len = strlen(absolute_path);
    if (base_len + path_len >= out_size) return false;
    memcpy(out, base_path_, base_len);
    memcpy(out + base_len, absolute_path, path_len + 1);
    if (!out[0]) snprintf(out, out_size, "/");
    return true;
}

bool StorageNfsClient::stat(const char *path, StorageNfsRemoteStat &out,
                            char *error, size_t error_size) {
    out = {};
    struct nfs_stat_64 info = {};
    const int rc = nfs_stat64(context_, path, &info);
    if (rc == -ENOENT || rc == -ENOTDIR) return true;
    if (rc < 0) {
        set_nfs_error(error, error_size, "stat");
        return false;
    }
    out.exists = true;
    out.directory = S_ISDIR(static_cast<mode_t>(info.nfs_mode));
    out.size = info.nfs_size;
    return true;
}

bool StorageNfsClient::ensure_directory(const char *path, char *error,
                                        size_t error_size) {
    if (!path || !path[0] || !strcmp(path, "/")) return true;
    char current[256] = {};
    size_t length = 0;
    if (path[0] == '/') current[length++] = '/';
    for (const char *p = path + (path[0] == '/' ? 1 : 0); ; ++p) {
        if (*p == '/' || *p == '\0') {
            if (length > 1) {
                StorageNfsRemoteStat info;
                if (!stat(current, info, error, error_size)) return false;
                if (!info.exists) {
                    if (nfs_mkdir(context_, current) < 0) {
                        // Another client may have created the directory after stat.
                        if (!stat(current, info, error, error_size) || !info.exists || !info.directory) {
                            set_nfs_error(error, error_size, "mkdir");
                            return false;
                        }
                    }
                } else if (!info.directory) {
                    set_error(error, error_size, "remote_path_not_directory");
                    return false;
                }
            }
            if (!*p) break;
        } else {
            if (length + 1 >= sizeof(current)) {
                set_error(error, error_size, "nfs_path_too_long");
                return false;
            }
            current[length++] = *p;
            current[length] = '\0';
        }
    }
    return true;
}

bool StorageNfsClient::open_writer(const char *path, char *error,
                                   size_t error_size) {
    if (writer_) close_writer(nullptr, 0);
    if (nfs_open2(context_, path, O_WRONLY | O_CREAT | O_TRUNC, 0664, &writer_) < 0) {
        set_nfs_error(error, error_size, "open");
        return false;
    }
    return true;
}

bool StorageNfsClient::write(const uint8_t *data, size_t size, uint64_t offset,
                             size_t &written, char *error, size_t error_size) {
    written = 0;
    if (!writer_) {
        set_error(error, error_size, "nfs_writer_missing");
        return false;
    }
    const int rc = nfs_pwrite(context_, writer_, data, size, offset);
    if (rc < 0) {
        set_nfs_error(error, error_size, "write");
        return false;
    }
    written = static_cast<size_t>(rc);
    return true;
}

bool StorageNfsClient::close_writer(char *error, size_t error_size) {
    if (!writer_) return true;
    nfsfh *handle = writer_;
    writer_ = nullptr;
    if (nfs_close(context_, handle) < 0) {
        set_nfs_error(error, error_size, "close");
        return false;
    }
    return true;
}

void StorageNfsClient::disconnect() {
    if (writer_) close_writer(nullptr, 0);
    if (context_) {
        if (mounted_) nfs_umount(context_);
        nfs_destroy_context(context_);
    }
    writer_ = nullptr;
    context_ = nullptr;
    mounted_ = false;
}

}  // namespace aircannect

#include "storage_nfs_client.h"

#include <Arduino.h>
#include <esp_mac.h>
#include <sys/poll.h>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <new>
#include <string_view>
#include <type_traits>

#include <nfsc/nfs3.h>

#include "export_log.h"
#include "memory_manager.h"
#include "string_util.h"

namespace aircannect {
namespace {

constexpr auto NfsLog = log_category(ExportSync::Engine::Nfs);

using Result = StorageRemoteResult;

struct Step {
    char *error;
    size_t size;
    const BackgroundOperationControl *control;
    bool &modifying;

    Step write() const {
        modifying = true;
        return *this;
    }

    Result fail(const char *reason) const {
        copy_cstr(error, size, reason);
        return Result::Error;
    }

    bool stopped() const {
        if (!control) return false;
        const auto reason = control->stop_reason(millis());
        if (reason == BackgroundOperationStop::None) return false;

        fail(background_operation_stop_error(reason));
        return true;
    }
};

// libnfs releases decoded handles when the RPC callback returns.
struct Handle {
    uint32_t length = 0;
    char bytes[NFS3_FHSIZE] = {};

    bool assign(const char *data, uint32_t len) {
        if (!len || len > sizeof(bytes) || !data) return false;
        length = len;
        memcpy(bytes, data, len);
        return true;
    }

    nfs_fh3 view() { return {{length, bytes}}; }
};

}  // namespace

// ExportSync drives one outstanding RPC. The library owns the network buffers
// and borrows just the WRITE payload from the transfer until completion.
struct StorageNfsClient::Session {
    enum class Link { MountServer, Mount, FileServer, Info, Ready, UnmountServer, Unmount };
    enum class Directory { Lookup, Make, Verify };
    enum class Writer { Create, CheckStale, RemoveStale, Recreate, Lookup, Writing, Rename };

    explicit Session(const NfsExportConfig &settings) : config(settings) {}
    ~Session() {
        if (!rpc) return;

        // Destroying the context alone leaves a pending TCP connect callback allocated.
        if (pending) rpc_disconnect(rpc, "cancelled");
        rpc_destroy_context(rpc);
    }

    Result connect(const char *address, Step step);
    Result lookup(char *name, Step step);
    Result directory(std::string_view path, bool create, Step step);
    Result select_file(const char *path, bool create_parent, Step step);
    Result open(Step step, bool test);
    Result remove(Step step);

    template <class Response>
    static void reply(rpc_context *, int status, void *data, void *opaque);

    Result poll(Step step, const char *label, nfsstat3 allowed = NFS3_OK);

    template <class Response, class Args>
    Result request(Step step, const char *label,
                   rpc_pdu *(*submit)(rpc_context *, rpc_cb, Args *, void *),
                   Args *args, nfsstat3 allowed = NFS3_OK) {
        if (step.stopped()) return Result::Error;
        if (!pending && !submit(rpc, reply<Response>, args, this)) {
            return rpc_error(step, label, "rpc_submit");
        }
        return poll(step, label, allowed);
    }

    Result rpc_error(Step step, const char *label, const char *fallback) const;
    void receive(const LOOKUP3res &res);
    void receive(const GETATTR3res &res);
    void receive(const FSINFO3res &res);
    void receive(const CREATE3res &res);
    void receive(const WRITE3res &res);
    void receive(const COMMIT3res &res);
    void receive(const mountres3 &res);

    const NfsExportConfig &config;
    rpc_context *rpc = nullptr;
    Link link = Link::MountServer;
    Handle root;
    uint32_t write_max = 0;

    bool pending = false;
    int rpc_status = RPC_STATUS_SUCCESS;
    uint32_t started_ms = 0;
    const char *failure = nullptr;
    nfsstat3 status = NFS3_OK;

    // One cached parent, scoped to this mount. Never follow a symlink.
    Directory dir_phase = Directory::Lookup;
    Handle parent;
    char parent_path[AC_STORAGE_REMOTE_PATH_MAX] = {};
    Handle found;
    fattr3 attributes = {};
    bool need_attributes = false;
    bool missing_parent = false;

    Writer writer = Writer::Create;
    Handle file;
    char temporary[48] = {};
    char destination[AC_STORAGE_REMOTE_PATH_MAX] = {};
    uint64_t offset = 0;
    size_t chunk_sent = 0;
    uint32_t requested = 0;
    writeverf3 verifier = {};
};

Result StorageNfsClient::Session::rpc_error(Step step, const char *label,
                                             const char *fallback) const {
    const char *reason = rpc_get_error(rpc);
    Log::logf(NfsLog, LOG_DEBUG, "%s: %s\n", label, reason && *reason ? reason : fallback);
    return step.fail("nfs_transport");
}

template <class Response>
void StorageNfsClient::Session::reply(rpc_context *, int result, void *data, void *opaque) {
    auto &s = *static_cast<Session *>(opaque);
    s.pending = false;
    s.rpc_status = result;
    if (result != RPC_STATUS_SUCCESS) return;

    if constexpr (!std::is_void_v<Response>) {
        const auto &res = *static_cast<Response *>(data);
        if constexpr (std::is_same_v<Response, mountres3>) {
            s.receive(res);
        } else {
            s.status = res.status;
            if constexpr (!std::is_same_v<Response, MKDIR3res> &&
                          !std::is_same_v<Response, RENAME3res> &&
                          !std::is_same_v<Response, REMOVE3res>) {
                if (res.status == NFS3_OK) s.receive(res);
            }
        }
    }
}

Result StorageNfsClient::Session::poll(Step step, const char *label, nfsstat3 allowed) {
    const uint32_t now = millis();
    if (!pending) {
        pending = true;
        status = NFS3_OK;
        failure = nullptr;
        started_ms = now;
    }

    if (now - started_ms >= AC_STORAGE_REMOTE_TIMEOUT_MS) return step.fail("operation_timeout");

    pollfd fd{rpc_get_fd(rpc), static_cast<short>(rpc_which_events(rpc)), 0};
    if (fd.fd < 0) return step.fail("nfs_disconnected");
    if (::poll(&fd, 1, 0) < 0) {
        if (errno == EINTR) return Result::Waiting;
        return step.fail("nfs_poll_failed");
    }

    if (rpc_service(rpc, fd.revents) < 0) return rpc_error(step, label, "rpc_failed");
    if (pending) return Result::Waiting;
    if (rpc_status == RPC_STATUS_TIMEOUT) return step.fail("operation_timeout");
    if (rpc_status != RPC_STATUS_SUCCESS) return rpc_error(step, label, "rpc_failed");

    if (status == NFS3ERR_PERM || status == NFS3ERR_ACCES || status == NFS3ERR_ROFS ||
        (failure && !strcmp(failure, "nfs_access_denied"))) return step.fail("nfs_access_denied");
    if (status == NFS3ERR_STALE || status == NFS3ERR_JUKEBOX) return step.fail("nfs_transport");
    if (status != NFS3_OK && status != allowed) failure = nfsstat3_to_str(status);
    if (failure) {
        snprintf(step.error, step.size, "%s:%s", label, failure);
        return Result::Error;
    }
    return Result::Ready;
}

void StorageNfsClient::Session::receive(const mountres3 &res) {
    if (res.fhs_status != MNT3_OK) {
        failure = res.fhs_status == MNT3ERR_ACCES || res.fhs_status == MNT3ERR_PERM ?
            "nfs_access_denied" : mountstat3_to_str(res.fhs_status);
        return;
    }

    const auto &info = res.mountres3_u.mountinfo;
    const auto &fh = info.fhandle;
    if (!root.assign(fh.fhandle3_val, fh.fhandle3_len)) {
        failure = "invalid_root_handle";
        return;
    }

    const auto &auth = info.auth_flavors;
    for (uint32_t i = 0; i < auth.auth_flavors_len; ++i) {
        if (auth.auth_flavors_val[i] == AUTH_SYS) return;
    }
    if (auth.auth_flavors_len) failure = "auth_sys_unavailable";
}

void StorageNfsClient::Session::receive(const FSINFO3res &res) {
    write_max = res.FSINFO3res_u.resok.wtmax;
    if (!write_max) failure = "invalid_wtmax";
}

Result StorageNfsClient::Session::connect(const char *address, Step step) {
    step.modifying = false;
    if (step.stopped()) return Result::Error;

    if (!rpc) {
        rpc = rpc_init_context();
        if (!rpc) return step.fail("nfs_context_alloc");

        auto *auth = libnfs_authunix_create("airbridge", config.uid, config.gid, 0, nullptr);
        if (!auth) return step.fail("nfs_auth_alloc");
        rpc_set_auth(rpc, auth);
    }

    // The mount stubs encode this path but predate const-correct XDR arguments.
    auto *path = const_cast<char *>(config.export_path);
    switch (link) {
        case Link::MountServer:
        case Link::FileServer:
        case Link::UnmountServer: {
            const bool nfs = link == Link::FileServer;
            const int program = nfs ? NFS_PROGRAM : MOUNT_PROGRAM;
            const int version = nfs ? NFS_V3 : MOUNT_V3;
            const char *label = nfs ? "nfs_connect" : "mount_connect";

            if (!pending &&
                rpc_connect_program_async(rpc, address, program, version, reply<void>, this) < 0) {
                return rpc_error(step, label, "rpc_connect");
            }

            const auto result = poll(step, label);
            if (result != Result::Ready) return result;
            if (link == Link::UnmountServer) link = Link::Unmount;
            else link = nfs ? Link::Info : Link::Mount;
            return Result::Waiting;
        }

        case Link::Mount: {
            const auto result = request<mountres3>(step, "mount", rpc_mount3_mnt_task, path);
            if (result != Result::Ready) return result;
            rpc_disconnect(rpc, "mounted");
            link = Link::FileServer;
            return Result::Waiting;
        }

        case Link::Info: {
            FSINFO3args args{root.view()};
            const auto result = request<FSINFO3res>(step, "fsinfo", rpc_nfs3_fsinfo_task, &args);
            if (result != Result::Ready) return result;
            parent = root;
            link = Link::Ready;
            return Result::Ready;
        }

        case Link::Ready:
            return Result::Ready;
        case Link::Unmount:
            return request<void>(step, "unmount", rpc_mount3_umnt_task, path);
    }
    return step.fail("nfs_invalid_state");
}

void StorageNfsClient::Session::receive(const LOOKUP3res &res) {
    const auto &info = res.LOOKUP3res_u.resok;
    if (!found.assign(info.object.data.data_val, info.object.data.data_len)) {
        failure = "invalid_lookup_handle";
        return;
    }
    need_attributes = !info.obj_attributes.attributes_follow;
    if (!need_attributes) attributes = info.obj_attributes.post_op_attr_u.attributes;
}

void StorageNfsClient::Session::receive(const GETATTR3res &res) {
    attributes = res.GETATTR3res_u.resok.obj_attributes;
}

Result StorageNfsClient::Session::lookup(char *name, Step step) {
    step.modifying = false;
    if (need_attributes) {
        GETATTR3args args{found.view()};
        const auto result = request<GETATTR3res>(step, "getattr", rpc_nfs3_getattr_task, &args);
        if (result == Result::Ready) need_attributes = false;
        return result;
    }

    LOOKUP3args args{{parent.view(), name}};
    const auto result = request<LOOKUP3res>(step, "lookup", rpc_nfs3_lookup_task, &args, NFS3ERR_NOENT);

    return result == Result::Ready && need_attributes ? Result::Waiting : result;
}

Result StorageNfsClient::Session::directory(std::string_view path, bool create, Step step) {
    missing_parent = false;
    size_t cursor = strlen(parent_path);
    if (path.substr(0, cursor) != parent_path || (cursor && path.size() > cursor &&
                                                  path[cursor] != '/')) {
        parent = root;
        parent_path[0] = '\0';
        cursor = 0;
    }
    if (cursor == path.size()) return Result::Ready;
    if (cursor) ++cursor;

    const auto end = path.find('/', cursor);
    const auto segment = path.substr(cursor, end - cursor);
    char name[AC_STORAGE_REMOTE_PATH_MAX] = {};
    if (path.size() >= sizeof(parent_path)) return step.fail("remote_path_too_long");
    segment.copy(name, segment.size());
    if (segment.empty() || segment == "." || segment == "..") return step.fail("invalid_nfs_directory");

    if (dir_phase == Directory::Make) {
        MKDIR3args args{};
        args.where = {parent.view(), name};
        args.attributes.mode = {1, {0755}};

        const auto result = request<MKDIR3res>(step.write(), "mkdir", rpc_nfs3_mkdir_task,
                                               &args, NFS3ERR_EXIST);
        if (result != Result::Ready) return result;
        dir_phase = Directory::Verify;
        return Result::Waiting;
    }

    const auto result = lookup(name, step);
    if (result != Result::Ready) return result;
    if (status == NFS3ERR_NOENT) {
        if (!create) {
            missing_parent = true;
            return Result::Ready;
        }
        if (dir_phase == Directory::Verify) return step.fail("nfs_directory_missing");
        dir_phase = Directory::Make;
        return Result::Waiting;
    }

    if (attributes.type != NF3DIR) return step.fail("nfs_not_directory");
    parent = found;
    const auto length = path.copy(parent_path, end);
    parent_path[length] = '\0';
    dir_phase = Directory::Lookup;
    return length == path.size() ? Result::Ready : Result::Waiting;
}

Result StorageNfsClient::Session::select_file(const char *path, bool create_parent, Step step) {
    const char *slash = strrchr(path, '/');
    const char *name = slash ? slash + 1 : path;
    if (!*name || !strcmp(name, ".") || !strcmp(name, "..")) return step.fail("invalid_nfs_filename");

    // Both names come from a bounded path produced by make_remote_path.
    copy_cstr(destination, sizeof(destination), name);
    const size_t length = name == path ? 0 : name - path - 1;
    return directory({path, length}, create_parent, step);
}

void StorageNfsClient::Session::receive(const CREATE3res &res) {
    const auto &obj = res.CREATE3res_u.resok.obj;
    if (!obj.handle_follows) {
        file.length = 0;
        return;
    }
    const auto &handle = obj.post_op_fh3_u.handle.data;
    if (!file.assign(handle.data_val, handle.data_len)) failure = "invalid_create_handle";
}

Result StorageNfsClient::Session::remove(Step step) {
    REMOVE3args args{{parent.view(), temporary}};
    return request<REMOVE3res>(step.write(), "remove", rpc_nfs3_remove_task, &args, NFS3ERR_NOENT);
}

Result StorageNfsClient::Session::open(Step step, bool test) {
    if (!temporary[0]) {
        // One private scratch name per device and directory bounds leftovers
        // after power loss. A retry always starts with a guarded create.
        uint8_t mac[6];
        if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) return step.fail("nfs_device_id");

        snprintf(temporary, sizeof(temporary), ".airbridge-%s%02x%02x%02x%02x%02x%02x.%s",
                 test ? "test-" : "", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                 test ? "tmp" : "part");
    }
    if (!test && !strcmp(destination, temporary)) return step.fail("invalid_nfs_filename");

    if (writer == Writer::CheckStale || writer == Writer::Lookup) {
        const auto result = lookup(temporary, step);
        if (result != Result::Ready) return result;

        // A probe can leave an empty file. An interrupted upload can also
        // leave a partial regular file. Never follow or remove a symlink.
        const bool stale = writer == Writer::CheckStale;
        if (status == NFS3ERR_NOENT && stale) {
            writer = Writer::Recreate;
            return Result::Waiting;
        }
        if (status != NFS3_OK || attributes.type != NF3REG ||
            (attributes.size && (test || !stale))) {
            return step.fail("nfs_temporary_file_changed");
        }
        if (stale) {
            writer = Writer::RemoveStale;
            return Result::Waiting;
        }
        file = found;
    }

    if (writer == Writer::RemoveStale) {
        const auto result = remove(step);
        if (result != Result::Ready) return result;
        writer = Writer::Recreate;
        return Result::Waiting;
    }

    if (writer != Writer::Lookup) {
        CREATE3args args{};
        args.where = {parent.view(), temporary};
        args.how.mode = GUARDED;
        args.how.createhow3_u.g_obj_attributes.mode = {1, {0644}};

        const bool recover = writer == Writer::Create;
        const auto result = request<CREATE3res>(step.write(), "create", rpc_nfs3_create_task,
                                                &args, recover ? NFS3ERR_EXIST : NFS3_OK);
        if (result != Result::Ready) return result;
        if (status == NFS3ERR_EXIST) {
            writer = Writer::CheckStale;
            return Result::Waiting;
        }
        if (!file.length && !test) {
            writer = Writer::Lookup;
            return Result::Waiting;
        }
    }

    offset = 0;
    chunk_sent = 0;
    writer = Writer::Writing;
    return Result::Ready;
}

// RFC 1813 sections 3.3.7 and 3.3.21. A different verifier can mean that
// the server lost unstable bytes. Let the engine retry the entire file.
void StorageNfsClient::Session::receive(const WRITE3res &res) {
    const auto &write = res.WRITE3res_u.resok;
    if (!write.count || write.count > requested) {
        failure = "invalid_write_count";
        return;
    }
    if (offset && memcmp(verifier, write.verf, sizeof(verifier))) {
        failure = "verifier_changed";
        return;
    }

    memcpy(verifier, write.verf, sizeof(verifier));
    chunk_sent += write.count;
    offset += write.count;
}

void StorageNfsClient::Session::receive(const COMMIT3res &res) {
    if (memcmp(verifier, res.COMMIT3res_u.resok.verf, sizeof(verifier))) {
        failure = "verifier_changed";
    }
}

StorageNfsClient::~StorageNfsClient() {
    abort_connection();
}

bool StorageNfsClient::configure(const NfsExportConfig &settings, char *error, size_t size) {
    abort_connection();
    auto *memory = Memory::alloc_large(sizeof(Session), false);
    if (!memory) {
        copy_cstr(error, size, "nfs_session_alloc");
        return false;
    }
    session_ = new (memory) Session(settings);
    copy_cstr(base_path_, sizeof(base_path_), settings.directory);
    return true;
}

Result StorageNfsClient::resolve_host(char *error, size_t size) {
    return resolver_.step(NfsLog, session_->config.host, error, size);
}

Result StorageNfsClient::step_connect(char *error, size_t size,
                                      const BackgroundOperationControl *control) {
    return session_->connect(resolver_.address(), {error, size, control, modifying_});
}

Result StorageNfsClient::step_disconnect(const BackgroundOperationControl *control) {
    if (!session_) return Result::Ready;
    if (session_->link == Session::Link::Ready) {
        rpc_disconnect(session_->rpc, "finished");
        session_->link = Session::Link::UnmountServer;
    } else if (session_->link != Session::Link::UnmountServer &&
               session_->link != Session::Link::Unmount) {
        abort_connection();
        return Result::Ready;
    }

    // UMNT only updates mountd's records. It cannot undo a successful
    // RENAME or the removal of a connection probe.
    char error[AC_STORAGE_ERROR_MAX] = {};
    const auto result = step_connect(error, sizeof(error), control);
    if (result == Result::Waiting) return result;
    if (result == Result::Error) {
        Log::logf(NfsLog, LOG_DEBUG, "unmount failed error=%s\n", error);
    }

    abort_connection();
    return Result::Ready;
}

void StorageNfsClient::abort_connection() {
    resolver_.reset();
    if (!session_) return;
    session_->~Session();
    Memory::free(session_);
    session_ = nullptr;
}

Result StorageNfsClient::step_stat(const char *path, StorageRemoteStat &stat,
                                   char *error, size_t size,
                                   const BackgroundOperationControl *control) {
    const Step step{error, size, control, modifying_};
    auto &s = *session_;
    stat = {};

    const auto dir = s.select_file(path, false, step);
    if (dir != Result::Ready || s.missing_parent) return dir;

    const auto result = s.lookup(s.destination, step);
    if (result != Result::Ready || s.status == NFS3ERR_NOENT) return result;
    if (s.attributes.type != NF3REG && s.attributes.type != NF3DIR) {
        return step.fail("nfs_unsupported_file_type");
    }
    stat = {true, s.attributes.type == NF3DIR, s.attributes.size};
    return Result::Ready;
}

Result StorageNfsClient::step_ensure_directory(const char *path, char *error, size_t size,
                                               const BackgroundOperationControl *control) {
    return session_->directory(path, true, {error, size, control, modifying_});
}

Result StorageNfsClient::step_open_writer(const char *path, char *error, size_t size,
                                          const BackgroundOperationControl *control) {
    auto &s = *session_;
    const Step step{error, size, control, modifying_};
    const auto dir = s.select_file(path, true, step);
    if (dir != Result::Ready) return dir;

    return s.open(step, false);
}

Result StorageNfsClient::step_write(const uint8_t *data, size_t length, size_t &written,
                                    char *error, size_t size,
                                    const BackgroundOperationControl *control) {
    const Step step{error, size, control, modifying_};
    auto &s = *session_;
    written = 0;
    if (s.writer != Session::Writer::Writing) return step.fail("writer_not_open");
    if (s.chunk_sent >= length) return step.fail("nfs_incomplete_write");

    s.requested = std::min<size_t>(length - s.chunk_sent, s.write_max);
    WRITE3args args{};
    args.file = s.file.view();
    args.offset = s.offset;
    args.count = s.requested;
    args.stable = UNSTABLE;
    args.data = {s.requested, reinterpret_cast<char *>(const_cast<uint8_t *>(data + s.chunk_sent))};

    const auto result = s.request<WRITE3res>(step.write(), "write", rpc_nfs3_write_task, &args);
    if (result != Result::Ready) return result;
    if (s.chunk_sent < length) return Result::Waiting;

    written = s.chunk_sent;
    s.chunk_sent = 0;
    return Result::Ready;
}

Result StorageNfsClient::step_close_writer(bool publish, char *error, size_t size,
                                           const BackgroundOperationControl *control) {
    auto &s = *session_;
    const Step step{error, size, control, modifying_};
    if (s.writer == Session::Writer::Writing) {
        // An SD revision can invalidate the file between two blocks.
        if (!publish) {
            const auto result = s.remove(step);
            if (result == Result::Ready) s.writer = Session::Writer::Create;
            return result;
        }
        if (s.chunk_sent) return step.fail("nfs_incomplete_write");
        if (s.offset) {
            COMMIT3args args{s.file.view(), 0, 0};
            const auto result = s.request<COMMIT3res>(step.write(), "commit", rpc_nfs3_commit_task, &args);
            if (result != Result::Ready) return result;
        }
        s.writer = Session::Writer::Rename;
        return Result::Waiting;
    }
    if (s.writer != Session::Writer::Rename) return step.fail("writer_not_open");

    RENAME3args args{{s.parent.view(), s.temporary}, {s.parent.view(), s.destination}};
    const auto result = s.request<RENAME3res>(step.write(), "rename", rpc_nfs3_rename_task, &args);
    if (result == Result::Ready) s.writer = Session::Writer::Create;
    return result;
}

Result StorageNfsClient::step_check(bool create_directory, char *error, size_t size,
                                      const BackgroundOperationControl *control) {
    auto &s = *session_;
    const Step step{error, size, control, modifying_};
    const auto dir = s.directory(base_path_, create_directory, step);
    if (dir != Result::Ready) return dir;
    if (s.missing_parent) return step.fail("nfs_directory_missing");

    if (s.writer == Session::Writer::Writing) return s.remove(step);
    const auto result = s.open(step, true);
    return result == Result::Ready ? Result::Waiting : result;
}

}  // namespace aircannect

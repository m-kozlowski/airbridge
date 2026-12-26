#include "storage_remote_client.h"

#include <Arduino.h>
#include <atomic>
#include <new>
#include <lwip/dns.h>
#include <lwip/ip_addr.h>

#include "lwip_core_guard.h"
#include "string_util.h"

namespace aircannect {

void log_remote_field(log_level_t level, const char *tag, const char *key, const char *value) {
    // Leave room for the prefix, continuation sign, newline and terminator.
    if (!value) return;
    const char *end = value + strlen(value);
    for (const char *p = value; p < end;) {
        const char *next = end - p > 104 ? p + 104 : end;
        while (next > p && (static_cast<unsigned char>(*next) & 0xc0) == 0x80) --next;
        if (next == p) next = p + 104; // Malformed input from the server.
        Log::logf(CAT_EXPORT, level, "[%s] %s%s=%.*s\n", tag, key, p == value ? "" : "+",
                  int(next - p), p);
        p = next;
    }
}

struct StorageRemoteHost::Lookup {
    // The client and lwIP each own a reference until detach/completion.
    std::atomic<unsigned> references{2};
    std::atomic<bool> finished{false};
    ip_addr_t address = {};
    int error = ERR_OK;

    void release() {
        if (references.fetch_sub(1, std::memory_order_acq_rel) == 1)
            delete this;
    }
};

void StorageRemoteHost::reset() {
    if (pending_) pending_->release();
    pending_ = nullptr;
    address_[0] = '\0';
}

StorageRemoteResult StorageRemoteHost::step(const char *tag, const char *host,
                                            char *error, size_t size) {
    using Result = StorageRemoteResult;
    if (address_[0]) return Result::Ready;
    if (!pending_) {
        pending_ = new (std::nothrow) Lookup;
        if (!pending_) {
            copy_cstr(error, size, "dns_out_of_memory");
            return Result::Error;
        }
        started_ms_ = millis();
        Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] resolving host=%s\n", tag, host);
        auto complete = [](const char *, const ip_addr_t *ip, void *arg) {
            auto *lookup = static_cast<Lookup *>(arg);
            if (ip) lookup->address = *ip;
            lookup->error = ip ? ERR_OK : ERR_TIMEOUT;
            lookup->finished.store(true, std::memory_order_release);
            lookup->release();
        };
        ip_addr_t ip{};
        err_t result;
        {
            LwipCoreGuard guard;
            result = dns_gethostbyname_addrtype(host, &ip, complete, pending_, LWIP_DNS_ADDRTYPE_IPV4_IPV6);
        }
        if (result == ERR_INPROGRESS) return Result::Waiting;
        // A synchronous result never gets a callback.
        pending_->address = ip;
        pending_->error = result;
        pending_->release();
    } else if (!pending_->finished.load(std::memory_order_acquire)) {
        if (uint32_t(millis() - started_ms_) < AC_STORAGE_REMOTE_TIMEOUT_MS) return Result::Waiting;
        reset();
        copy_cstr(error, size, "dns_timeout");
        return Result::Error;
    }

    int rc = pending_->error;
    if (rc == ERR_OK && !ipaddr_ntoa_r(&pending_->address, address_, sizeof(address_))) rc = ERR_VAL;
    pending_->release();
    pending_ = nullptr;
    if (rc != ERR_OK) {
        address_[0] = '\0';
        if (error && size) snprintf(error, size, "dns_lookup_failed:%d", rc);
        return Result::Error;
    }
    Log::logf(CAT_EXPORT, LOG_DEBUG, "[%s] resolved address=%s ms=%lu\n",
              tag, address_, (unsigned long)(millis() - started_ms_));
    return Result::Ready;
}

bool StorageRemoteClient::make_remote_path(const char *path, char *out, size_t size) const {
    if (!path || *path != '/' || !out || !size) return false;
    const int n = snprintf(out, size, "%s%s%s", base_path_, *base_path_ && path[1] ? "/" : "", path + 1);
    return n >= 0 && size_t(n) < size;
}

}  // namespace aircannect

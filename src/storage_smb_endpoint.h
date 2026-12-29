#pragma once

#include "storage_path.h"

#include <string_view>
#include <strings.h>

namespace aircannect {

constexpr size_t AC_STORAGE_SMB_SHARE_MAX = 64;

struct SmbEndpoint {
    std::string_view server, share, base;

    const char *parse(const char *endpoint) {
        std::string_view path(endpoint ? endpoint : "");
        if (path.substr(0, 2) != "//") return "bad_endpoint";
        for (unsigned char c : path)
            if (c < 0x20 || c >= 0x7f || c == '\\') return "bad_endpoint_char";

        path.remove_prefix(2);
        const auto slash = path.find('/');
        if (!slash || slash == path.npos) return "missing_smb_host";
        server = path.substr(0, slash);
        if (server.size() >= AC_STORAGE_REMOTE_HOST_MAX) return "smb_host_too_long";

        path.remove_prefix(slash + 1);
        share = path.substr(0, path.find('/'));
        if (share.empty() || share.size() >= AC_STORAGE_SMB_SHARE_MAX) return "bad_smb_share";

        base = path.substr(share.size());
        if (!base.empty()) base.remove_prefix(1);
        while (!base.empty() && base.back() == '/') base.remove_suffix(1);
        if (base.size() >= AC_STORAGE_REMOTE_BASE_MAX) return "smb_base_too_long";
        return nullptr;
    }

    // Include the optional port. Never equate different names via DNS.
    static bool same_server(const char *saved, const char *proposed) {
        SmbEndpoint a, b;
        return !a.parse(saved) && !b.parse(proposed) && a.server.size() == b.server.size() &&
               !strncasecmp(a.server.data(), b.server.data(), a.server.size());
    }
};

}  // namespace aircannect

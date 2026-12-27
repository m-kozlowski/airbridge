#pragma once

#include <WString.h>
#include "export_sync.h"

namespace ExportSync {

enum ExportFields : uint8_t {
    EXPORT_RUN = 1, EXPORT_CHECK = 2, EXPORT_BACKLOG = 4,
    EXPORT_META = 8, EXPORT_ACTIONS = 16, EXPORT_ACTIVITY = 32,
    EXPORT_LAST_RUN = 64, EXPORT_ALL = 127,
};

struct Destination {
    Status status{};
    ImportStatus imports{};
    const char *name = nullptr;
    String endpoint, team, device;
    bool has_endpoint = false, has_imports = false, has_team = false, uuid_imports = false;
    bool enabled = false, configured = false, automatic = false;
    const char *sync_blocked = nullptr, *check_blocked = nullptr, *backlog_state = nullptr;
};

struct Snapshot {
    using Fields = std::array<uint8_t, size_t(Engine::Count)>;
    std::array<Destination, size_t(Engine::Count)> destinations;
    uint32_t config_revision = 0;
    bool mounted = false, idle = false, online = false;

    void capture(Fields *delta = nullptr);
};

// Compare and deliver the exact same values even if the worker completes
// another transfer between choosing an SSE delta and serializing its body.
struct Publication {
    using Fields = Snapshot::Fields;
    Snapshot snapshot;
    Fields fields{};
    uint32_t revision = 1;

    void refresh();

private:
    PublicationStamp stamp{};
    bool observed = false;
};

}  // namespace ExportSync

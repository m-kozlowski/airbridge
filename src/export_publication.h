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
    bool enabled = false, configured = false, automatic = false;
    const char *sync_blocked = nullptr, *check_blocked = nullptr, *backlog_state = nullptr;
};

struct Snapshot {
    std::array<Destination, size_t(Engine::Count)> destinations;
    ImportStatus imports{};
    String endpoint, team, device;
    uint32_t config_revision = 0;
    bool mounted = false, idle = false, online = false;

    void capture();
};

// Compare and deliver the exact same values even if the worker completes
// another transfer between choosing an SSE delta and serializing its body.
struct Publication {
    using Fields = std::array<uint8_t, size_t(Engine::Count)>;
    Snapshot snapshot;
    Fields fields{};
    uint32_t revision = 1;

    void refresh();

private:
    PublicationStamp stamp{};
    bool observed = false;
};

}  // namespace ExportSync

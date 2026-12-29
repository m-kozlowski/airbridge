#pragma once

#include <WString.h>
#include <memory>
#include "memory_manager.h"
#include "export_sync.h"

namespace ExportSync {

enum ExportFields : uint8_t {
    EXPORT_RUN = 1, EXPORT_CHECK = 2, EXPORT_BACKLOG = 4,
    EXPORT_META = 8, EXPORT_ACTIONS = 16, EXPORT_ACTIVITY = 32,
    EXPORT_LAST_RUN = 64, EXPORT_TEST = 128, EXPORT_ALL = 255,
};

struct Destination {
    // Cold destinations share the immutable disabled values in flash.
    // Reuse storage between SSE revisions, including while a peer changes.
    struct FreeFields {
        void operator()(void *ptr) const { aircannect::Memory::free(ptr); }
    };
    template<class T>
    using Fields = std::unique_ptr<T, FreeFields>;
    Fields<Status> run;
    Fields<ImportStatus> cloud;
    Fields<TestStatus> test;

    const Status &status() const {
        static constexpr Status disabled{true, State::Disabled};
        return run ? *run : disabled;
    }
    const ImportStatus &imports() const {
        static constexpr ImportStatus empty{};
        return cloud ? *cloud : empty;
    }

    const char *name = nullptr;
    String endpoint, team, device;
    bool has_endpoint = false, has_imports = false, has_team = false;
    ImportFields import_fields{};
    bool enabled = false, configured = false, automatic = false;
    const char *sync_blocked = nullptr, *check_blocked = nullptr, *backlog_state = nullptr;
};

struct Snapshot {
    using Fields = std::array<uint8_t, size_t(Engine::Count)>;
    std::array<Destination, size_t(Engine::Count)> destinations;
    uint32_t config_revision = 0;
    bool mounted = false, idle = false, online = false;

    bool capture(Fields *delta = nullptr);
};

// Compare and deliver the exact same values even if the worker completes
// another transfer between choosing an SSE delta and serializing its body.
struct Publication {
    using Fields = Snapshot::Fields;
    Snapshot snapshot;
    Fields fields{};
    uint32_t revision = 1;

    bool refresh();

private:
    PublicationStamp stamp{};
    bool observed = false;
};

}  // namespace ExportSync

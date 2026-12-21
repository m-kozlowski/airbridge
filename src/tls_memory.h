#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef AB_TLS_PROFILE_ENABLED
#define AB_TLS_PROFILE_ENABLED 0
#endif

namespace aircannect {

struct TlsMemoryStatus {
    bool installed = false;
    bool psram_enabled = false;
    int install_result = 0;
    size_t large_threshold = 0;
    uint32_t large_psram = 0;
    uint32_t large_internal_fallback = 0;
    uint32_t large_internal_no_psram = 0;
    uint32_t large_fail = 0;
    uint32_t small_internal = 0;
    uint32_t small_fail = 0;
    uint32_t frees = 0;
};

struct TlsMemoryAdmission {
    bool available = false;
    bool psram_allocator = false;
    size_t internal_free = 0;
    size_t internal_largest = 0;
    size_t minimum_free = 0;
    size_t minimum_largest = 0;
};

namespace TlsMemory {

// Install once during setup, before any task can allocate TLS contexts.
bool begin();
TlsMemoryStatus status();
TlsMemoryAdmission admission();

#if AB_TLS_PROFILE_ENABLED
class Measurement {
public:
    Measurement() = default;
    ~Measurement();
    Measurement(const Measurement &) = delete;
    Measurement &operator=(const Measurement &) = delete;

    void start(const char *owner);
    void stop();

private:
    const char *owner_ = nullptr;
};
#endif

}  // namespace TlsMemory
}  // namespace aircannect

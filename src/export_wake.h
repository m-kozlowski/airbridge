#pragma once

#include <atomic>

namespace ExportSync {

// The single worker installs this once before checking its inputs. Owners
// signal after publication, including from callbacks. No payload or I/O.
inline std::atomic<void (*)()> notify_worker{nullptr};

inline void wake() {
    if (auto notify = notify_worker.load()) notify();
}

}  // namespace ExportSync

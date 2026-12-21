#pragma once

#include <stddef.h>
#include <stdint.h>
#include <functional>
#include <memory>

#include "read_signal.h"

namespace SdStorage { class Session; class Reader; }

namespace StorageBrowser {

constexpr uint32_t LIST_PAGE_SIZE = 32;

enum class Kind : uint8_t { List, File, Archive, Rename, Delete, Immutable };
enum class StartResult { Started, BadRequest, Busy, Unavailable };

struct Request {
    Kind kind;
    char path[256];
    char selection[2048]; // Child names separated by newlines, or destination for Rename.
    uint16_t report_day = 0; // Verified immutable selector from EdfReport.
    union {
        uint32_t level = 0; // Immutable Flow, in samples per cell.
        uint32_t offset;    // List page.
    };
    struct Range { uint32_t first = 0, last = 0; } ranges[8];
    uint8_t range_count = 0;
    bool firmware_repository = false, head = false, unchanged = false;
};

class Transfer {
public:
    virtual ~Transfer() = default;
    // Set once by Ready before handing the transfer to its consumer.
    void set_reader(const std::shared_ptr<aircannect::ReadSignal> &reader) { reader_ = reader; }
    virtual size_t read(uint8_t *out, size_t capacity) = 0;
    virtual bool failed() const = 0;
    virtual bool finished() const = 0;
    virtual void cancel() = 0;
    virtual uint64_t representation_size() const { return 0; }

protected:
    std::weak_ptr<aircannect::ReadSignal> reader_;
};

using Ready = std::function<void(int code, const char *error,
    std::shared_ptr<Transfer> transfer, uint64_t size)>;
using Released = void (*)();
// Owner resolution runs in the admitted worker, before an immutable read.
// Resolve the logical token to a path and optionally verify the opened file.
using CheckFile = bool (*)(SdStorage::Reader &);
using Resolve = bool (*)(const SdStorage::Session &, Request &, CheckFile &);
// Optional metadata consumer instead of a JSON transfer. A null path marks the
// end of the page; more then indicates another page. Runs in the list worker.
using ListSink = std::function<bool(const char *path, uint64_t size,
    int64_t modified, bool directory, bool more)>;

struct MutationStatus {
    bool active;
    bool succeeded;
    uint32_t changed;
    char error[48];
};

// At most two active read responses and four FIFO waiting descriptors. Waiting
// reads have no worker, transfer buffers or SD admission. Started includes
// queued work; activation failures are delivered through Ready. Cancellation
// removes a waiting descriptor immediately. Mutations are not queued.
// Ready runs outside the SD executor, including immediate activation failure.
// Size zero for archives denotes HTTP chunked transfer.
// Mutations return no Transfer; Ready runs after releasing SD and admission.
// Completion is also retained for the CLI.
// Released runs once after ending SD access, or without a session for work
// cancelled/failed before activation. It is not called unless start returns
// Started. An active slot outlives the producer until its response is released.
StartResult start(const Request &request, Ready ready, std::weak_ptr<Transfer> &active,
                  Released released = nullptr, ListSink listing = {}, Resolve resolve = nullptr);
// File and archive producers can release SD before their HTTP response drains.
// Wake the report worker when the last queued or running download releases SD.
bool downloading(Released wake_on_end = nullptr);
void mutation_status(MutationStatus &out);

}  // namespace StorageBrowser

#pragma once

#include "debug_log.h"
#include "export_destination.h"

namespace ExportSync {

// The queue carries the category byte. Only the output sinks format the tag.
constexpr log_cat_t log_category(Engine engine) {
    return engine < Engine::Count ? log_cat_t(CAT_COUNT + unsigned(engine)) : CAT_EXPORT;
}

}  // namespace ExportSync

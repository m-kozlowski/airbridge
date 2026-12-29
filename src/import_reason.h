#pragma once

#include <algorithm>
#include <initializer_list>
#include <string.h>

namespace aircannect::ImportMessage {

inline size_t prefix(const char *text, size_t limit) {
    size_t n = std::min(strlen(text), limit);
    while (n && (text[n] & 0xc0) == 0x80) --n;
    return n;
}

// Check the entire reply, including anything beyond the log or journal field.
template<size_t N>
size_t copy(char (&out)[N], const char *text, std::initializer_list<const char *> keys,
            const char *delimiters = "") {
    if (!text || !*text || strchr(text, '@') || strcasestr(text, "avu_") ||
        strcasestr(text, "slp_") || std::any_of(keys.begin(), keys.end(), [&](const char *key) {
            return key && *key && strstr(text, key);
        })) text = "refused";

    const size_t n = prefix(text, std::min(N - 1, strcspn(text, delimiters)));
    for (size_t i = 0; i < n; ++i) {
        const auto ch = static_cast<unsigned char>(text[i]);
        out[i] = ch < 32 || ch == 127 ? ' ' : text[i];
    }
    out[n] = 0;
    return n;
}

}  // namespace aircannect::ImportMessage

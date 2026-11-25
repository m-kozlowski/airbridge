#include "large_text_buffer.h"

#include <algorithm>
#include <stdint.h>
#include <string.h>

#include "memory_manager.h"


namespace aircannect {

LargeTextBuffer::~LargeTextBuffer() {
    Memory::free(data_);
}

bool LargeTextBuffer::reserve(size_t capacity) {
    return ensure_capacity(capacity);
}

void LargeTextBuffer::clear() {
    length_ = 0;
    overflowed_ = false;
    if (data_) data_[0] = 0;
}

void LargeTextBuffer::reverse_suffix(size_t start) {
    if (start < length_) std::reverse(data_ + start, data_ + length_);
}

void LargeTextBuffer::swap(LargeTextBuffer &other) {
    char *data = data_;
    data_ = other.data_;
    other.data_ = data;

    size_t length = length_;
    length_ = other.length_;
    other.length_ = length;

    size_t capacity = capacity_;
    capacity_ = other.capacity_;
    other.capacity_ = capacity;

    bool overflowed = overflowed_;
    overflowed_ = other.overflowed_;
    other.overflowed_ = overflowed;

    size_t maximum = max_capacity_;
    max_capacity_ = other.max_capacity_;
    other.max_capacity_ = maximum;

    size_t fallback = internal_fallback_limit_;
    internal_fallback_limit_ = other.internal_fallback_limit_;
    other.internal_fallback_limit_ = fallback;
}

LargeTextBuffer &LargeTextBuffer::operator=(const char *text) {
    clear();
    append(text);
    return *this;
}

LargeTextBuffer &LargeTextBuffer::operator+=(const char *text) {
    append(text);
    return *this;
}

LargeTextBuffer &LargeTextBuffer::operator+=(char c) {
    append(&c, 1);
    return *this;
}

bool LargeTextBuffer::append(const char *text) {
    return append(text, text ? strlen(text) : 0);
}

bool LargeTextBuffer::append(const char *text, size_t len) {
    if (!text || len == 0) return true;
    if (len > SIZE_MAX - length_ - 1) {
        overflowed_ = true;
        return false;
    }
    const size_t needed = length_ + len;
    if (!ensure_capacity(needed)) {
        overflowed_ = true;
        return false;
    }
    memcpy(data_ + length_, text, len);
    length_ = needed;
    data_[length_] = 0;
    return true;
}

bool LargeTextBuffer::ensure_capacity(size_t needed) {
    if (needed > max_capacity_ || needed == SIZE_MAX) {
        overflowed_ = true;
        return false;
    }
    if (needed <= capacity_) return true;

    size_t target = capacity_ ? capacity_ : 256;
    if (target > max_capacity_) target = max_capacity_;
    while (target < needed) {
        if (target > SIZE_MAX / 2) {
            target = needed;
            break;
        }
        target *= 2;
        if (target > max_capacity_) target = max_capacity_;
    }

    char *next = static_cast<char *>(Memory::realloc_large(
        data_, target + 1, target + 1 <= internal_fallback_limit_));
    if (!next) return false;
    next[length_] = 0;
    data_ = next;
    capacity_ = target;
    return true;
}

}  // namespace aircannect

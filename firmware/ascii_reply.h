#pragma once

// One ASCII CAT reply line in a fixed buffer, so polling the radio does not allocate.

#include <ctype.h>
#include <stddef.h>
#include <string.h>

class AsciiReply {
 public:
  // Longer than any reply the profiles read (a Kenwood IF; is 38 characters).
  static constexpr size_t kCapacity = 95;

  void clear() {
    length_ = 0;
    text_[0] = '\0';
    overflowed_ = false;
  }

  // Adds c. A character past kCapacity is dropped and marks the reply overflowed.
  void append(char c) {
    if (length_ >= kCapacity) {
      overflowed_ = true;
      return;
    }
    text_[length_++] = c;
    text_[length_] = '\0';
  }

  bool overflowed() const { return overflowed_; }
  const char* c_str() const { return text_; }
  size_t length() const { return length_; }
  // The character at i, or '\0' past the end.
  char operator[](size_t i) const { return i < length_ ? text_[i] : '\0'; }

  bool startsWith(const char* prefix) const {
    return prefix && strncmp(text_, prefix, strlen(prefix)) == 0;
  }

  // Drops white space at both ends.
  void trim() {
    size_t first = 0;
    while (first < length_ && isspace((unsigned char)text_[first])) ++first;
    size_t last = length_;
    while (last > first && isspace((unsigned char)text_[last - 1])) --last;
    length_ = last - first;
    memmove(text_, text_ + first, length_);
    text_[length_] = '\0';
  }

  // Drops the first n characters.
  void dropFront(size_t n) {
    if (n > length_) n = length_;
    length_ -= n;
    memmove(text_, text_ + n, length_);
    text_[length_] = '\0';
  }

  // Copies the field from start up to the first ';' (or the end) into out, white space at both
  // ends dropped. False when it does not fit in outSize, its terminating '\0' included.
  bool field(size_t start, char* out, size_t outSize) const {
    if (!out || !outSize) return false;
    if (start > length_) start = length_;
    const char* semi = static_cast<const char*>(memchr(text_ + start, ';', length_ - start));
    size_t end = semi ? (size_t)(semi - text_) : length_;
    while (start < end && isspace((unsigned char)text_[start])) ++start;
    while (end > start && isspace((unsigned char)text_[end - 1])) --end;
    const size_t n = end - start;
    if (n >= outSize) return false;
    memcpy(out, text_ + start, n);
    out[n] = '\0';
    return true;
  }

 private:
  char text_[kCapacity + 1] = {};
  size_t length_ = 0;
  bool overflowed_ = false;
};

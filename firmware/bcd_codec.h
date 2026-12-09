#pragma once

// Packed BCD as the radios use it: two decimal digits per byte, the tens digit in the high
// nibble. Icom CI-V sends multi-byte values least significant byte first (a frequency) or most
// significant byte first (a level, 0255 = 02 55); Yaesu CAT sends them most significant first.

#include <stddef.h>
#include <stdint.h>

// True when both nibbles of b are decimal digits.
constexpr bool bcdByteValid(uint8_t b) {
  return (b >> 4) <= 9 && (b & 0x0F) <= 9;
}

// 0..99 from one byte. Check bcdByteValid first where a bad byte matters.
constexpr uint8_t bcdByteDecode(uint8_t b) {
  return (uint8_t)((b >> 4) * 10 + (b & 0x0F));
}

// One byte from the last two decimal digits of value.
constexpr uint8_t bcdByteEncode(uint32_t value) {
  return (uint8_t)((((value / 10) % 10) << 4) | (value % 10));
}

inline bool bcdBytesValid(const uint8_t* bytes, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    if (!bcdByteValid(bytes[i])) return false;
  }
  return true;
}

// Most significant byte first. Check bcdBytesValid first where a bad byte matters.
inline uint64_t bcdDecodeMsbFirst(const uint8_t* bytes, size_t count) {
  uint64_t value = 0;
  for (size_t i = 0; i < count; ++i) value = value * 100U + bcdByteDecode(bytes[i]);
  return value;
}

// Least significant byte first. Check bcdBytesValid first where a bad byte matters.
inline uint64_t bcdDecodeLsbFirst(const uint8_t* bytes, size_t count) {
  uint64_t value = 0;
  for (size_t i = count; i > 0; --i) value = value * 100U + bcdByteDecode(bytes[i - 1]);
  return value;
}

// The last 2 * count decimal digits of value, most significant byte first.
inline void bcdEncodeMsbFirst(uint64_t value, uint8_t* out, size_t count) {
  for (size_t i = count; i > 0; --i) {
    out[i - 1] = bcdByteEncode((uint32_t)(value % 100U));
    value /= 100U;
  }
}

// The last 2 * count decimal digits of value, least significant byte first.
inline void bcdEncodeLsbFirst(uint64_t value, uint8_t* out, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    out[i] = bcdByteEncode((uint32_t)(value % 100U));
    value /= 100U;
  }
}

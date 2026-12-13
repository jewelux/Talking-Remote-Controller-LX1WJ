#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>

// Frame delimiters.
static constexpr uint8_t kCivPreamble = 0xFE;
static constexpr uint8_t kCivEndOfFrame = 0xFD;
// Sent by a station that detected a collision on the bus.
static constexpr uint8_t kCivCollisionCode = 0xFC;

// Addresses with a fixed role: 00 reaches every radio (transceive broadcasts are sent to it),
// E0 is HamTRC's own controller address.
static constexpr uint8_t kCivBroadcastAddr = 0x00;
static constexpr uint8_t kCivControllerAddr = 0xE0;

// True when addr can be a radio's own address. The broadcast and controller addresses are
// taken, and FC and up are the collision and frame codes (FF goes with them; no radio uses it).
constexpr bool civIsRadioAddress(uint8_t addr) {
  return addr != kCivBroadcastAddr && addr != kCivControllerAddr && addr < kCivCollisionCode;
}

// Longest CI-V frame we read: FE FE to from cmd <payload> FD.
static constexpr size_t kCivMaxFrame = 96;
static constexpr size_t kCivFrameOverhead = 6;
static constexpr size_t kCivMaxPayload = kCivMaxFrame - kCivFrameOverhead;

// A decoded CI-V frame. It owns a copy of its payload, so it stays valid after
// the buffer it was read into is reused or goes out of scope.
struct CivFrame {
  uint8_t to = 0;
  uint8_t from = 0;
  uint8_t cmd = 0;
  std::array<uint8_t, kCivMaxPayload> payload{};
  size_t payloadLen = 0;

  // Drops the first n payload bytes, such as an echoed sub-command. Returns
  // false and leaves the frame as it was when the payload is shorter than n.
  bool dropPayloadPrefix(size_t n);
};

// Decodes the n bytes of one frame. Empty when they are not a whole frame or
// the payload does not fit in CivFrame.
std::optional<CivFrame> civDecodeFrame(const uint8_t* buf, size_t n);

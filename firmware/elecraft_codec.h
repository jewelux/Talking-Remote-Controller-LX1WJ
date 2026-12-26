#pragma once

// How the Elecraft KX2 answers its display, decoded text and passband reads (the K3S/K3/KX3/KX2
// programmer's reference). No Arduino.h, so the host tests (tests/cat) can build it.

#include <stddef.h>
#include <stdint.h>

// ---- DS and DB, the display ----

// A DS answer after "DS": 8 characters of the VFO A line, the icons, their flash state.
inline constexpr size_t kElecraftDisplayChars = 8;
inline constexpr size_t kElecraftDisplayReplyBytes = kElecraftDisplayChars + 2;
// A decimal point before each character, the longest name of one ("lambda"), and the end.
inline constexpr size_t kElecraftDisplayTextSize = kElecraftDisplayChars * 7 + 1;

// The MN numbers of the menu entries RX EQ and TX EQ, where the VFO A line is 8 bar graphs.
bool elecraftMenuIsEq(uint16_t menu);

// The VFO A line as text: bit 7 of a character is a decimal point to its left, and some characters
// stand for others (the reference, Table 3). In an EQ menu (eqMenu) the bars of the 8 bands, -2..+2
// apart by a space. White space at both ends is dropped.
bool elecraftVfoADisplayDecode(const uint8_t* chars, bool eqMenu, char* out, size_t size);
// The VFO B line, from a DB answer after "DB" (';' may follow): its lower-case letters stand for
// symbols, "d" for itself.
bool elecraftVfoBDisplayDecode(const char* text, char* out, size_t size);

// ---- TB, the decoded text ----

// A TB answer after "TB": the count of characters still to transmit (one digit), of received ones
// (two), then those.
inline constexpr size_t kElecraftTextHeaderBytes = 3;
inline constexpr size_t kElecraftTextMaxChars = 40;
bool elecraftTextCountDecode(const uint8_t* header, size_t& receivedOut);

// ---- IS, the audio center frequency of the passband ----

inline constexpr uint16_t kElecraftIfCenterMinHz = 1;
inline constexpr uint16_t kElecraftIfCenterMaxHz = 9998;  // 9999 centers the passband
// What follows "IS": a space and 4 digits, in Hz.
bool elecraftIfCenterDecode(const char* text, uint16_t& hzOut);

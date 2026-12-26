#pragma once

// The menu items of the Yaesu CAT radios, by their number in the CAT manual's EX table: which HamTRC
// reads and sets, and how a value is sent. No Arduino.h, so the host tests (tests/cat) can build it.
//
// Sources: the FTDX10 (2204-D), FTDX101MP (1912-D), FTDX101D (1904-A) and FT-891 (1710-B) CAT manuals;
// EX itself also in Hamlib newcat.c and the HamPod Yaesu firmware.

#include <stddef.h>
#include <stdint.h>

#include "radio_setting_types.h"

// The digits of an item's number: 6 on the FTDX10 and FTDX101, 4 on the FT-891.
inline constexpr size_t kYaesuMenuItemMaxDigits = 6;
// The longest value, MY CALL with 12 characters.
inline constexpr size_t kYaesuMenuValueMaxChars = 12;

enum class YaesuMenuAccess : uint8_t {
  Invalid,    // not an item number of the radio
  Blocked,    // an action (resets, SD card, firmware update, calibration): never sent
  ReadOnly,   // a version, or the CAT link itself, which a set would cut
  ReadWrite,
};

// item: the digits alone.
YaesuMenuAccess yaesuMenuAccess(YaesuMenu menu, const char* item);

// value written as the radio writes current: as many digits, and a sign where current has one. False
// where current is not a number (MY CALL), or value has a minus or digits current has no room for.
bool yaesuMenuValueEncode(const char* current, int32_t value, char* out, size_t size);

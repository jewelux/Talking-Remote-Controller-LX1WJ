#pragma once

#include <Arduino.h>

#include "ft8x7_codec.h"
#include "radio_globals.h"

void yaesuCatFlushInput();
// Makes the next transaction wait out stray bytes (after a timeout or a misaligned frame).
void yaesuCatMarkLineDirty();
// Call after (re)opening the UART: the first command then keeps the same minimum gap as between
// commands, so it never follows a line change immediately.
void yaesuCatNoteLineOpened();
void yaesuCatSend5(const uint8_t data[5]);
// After a command the radio does not answer, before the next command may follow.
static constexpr uint32_t YAESU_CAT_WRITE_SETTLE_MS = 60;
// Sends a command the radio does not answer, then waits YAESU_CAT_WRITE_SETTLE_MS.
void yaesuCatSendWriteOnly(const uint8_t cmd[5]);
bool yaesuCatRead1(uint8_t& out, uint32_t timeoutMs);
bool yaesuCatRead5(uint8_t out[5], uint32_t timeoutMs);
bool yaesuCatTransact1(const uint8_t cmd[5], uint8_t& rsp, uint32_t timeoutMs);
bool yaesuCatTransact5(const uint8_t cmd[5], uint8_t rsp[5], uint32_t timeoutMs);
void yaesuCatSniff(uint32_t windowMs);
void yaesuCatPrintFrame(const uint8_t data[5]);
// One byte as hex, "0".."FF", white space around it allowed.
bool parseHexByte(const char* s, uint8_t& valueOut);
bool parseHexByteString(const String& s, uint8_t& valueOut);
// Two upper-case hex digits.
void formatHexByte(uint8_t v, char out[3]);
String byteToUpperHex(uint8_t v);

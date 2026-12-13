#pragma once

#include <Arduino.h>

#include "ascii_reply.h"
#include "radio_globals.h"

// Sends cmd and reads its reply, trimmed; false when none comes or it does not start with
// expectPrefix.
bool transactAsciiCommand(const char* cmd, AsciiReply& out, const char* expectPrefix, uint32_t timeoutMs);
// The number after prefix, up to ';': digits only, the signed one with an optional + or -.
bool parseAsciiUnsignedResponse(const AsciiReply& line, const char* prefix, uint64_t& valueOut);
bool parseAsciiSignedResponse(const AsciiReply& line, const char* prefix, int32_t& valueOut);
// The profile's code for an internal mode, or nullptr when the radio lacks the mode.
const char* profileModeCodeForInternal(const RadioProfile& sp, uint8_t mode);
// The internal mode for a code the radio reported; false for an empty or unknown code.
bool profileInternalModeForCode(const RadioProfile& sp, const char* code, uint8_t& modeOut);

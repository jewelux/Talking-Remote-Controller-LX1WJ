#pragma once

// Console helpers shared by the ui_console*.cpp files (defined in ui_console.cpp); not for other
// callers.

#include "radio_features.h"
#include "radio_globals.h"

// One console line for a command handler: as typed, and in upper case.
struct ConsoleInput {
  const String& line;
  const String& upper;
};

// A shared feature operation (radio_features.h) that did not succeed: prints why, with the speech
// the other console commands give. Ok: false.
bool reportFeatureFailure(FeatureStatus status, const char* label);
// Prints message and says "not available".
void reportNotAvailable(const char* message);
// "<prefix><n>" with n an optional sign and digits, e.g. "RIT STEP -100".
bool parseStepArg(const String& line, const String& upper, const char* prefix, int32_t& stepOut);
// "<prefix><n>" with n a whole number lo..hi, e.g. "NBLEVEL 50".
bool parseRangedIntArg(const String& upper, const char* prefix, long lo, long hi, long& out);

// "<name>?", "<name> OFF", "<name> ON" or "<name> TOGGLE"; None for any other line.
enum class SwitchCommand : uint8_t { None, Query, Off, On, Toggle };
SwitchCommand parseSwitchCommand(const String& upper, const char* name);

// The reply to a feature command: the failure, or value printed with text and spoken with speak.
// value is read after the operation that filled it. Always true (the command is handled).
template <typename T, typename TextFn, typename SpeakFn>
bool replyFeature(FeatureStatus status, const char* label, const T& value, TextFn text, SpeakFn speak) {
  if (reportFeatureFailure(status, label)) return true;
  Serial.println(text(value));
  speak(value);
  return true;
}

// A meter that reads nothing in receive: "<label>: TX only", and says so with meterToken.
void reportMeterInReceive(const char* label, const char* meterToken);
// Says a switch with its offset: "rit on plus one two zero hertz".
void speakOffsetState(const char* token, bool on, int32_t offset);

#include "kenwood_codec.h"

#include <string.h>

namespace {

constexpr size_t kStatusLength = 38;

// Where the fields of an IF reply start. The offset and the frequency step before it (blank on
// the TS-480) have different lengths on the two radios, but share characters 13 to 22.
constexpr size_t kOffsetAt = 17;
constexpr size_t kOffsetEnd = 23;
constexpr size_t kRitAt = 23;
constexpr size_t kXitAt = 24;
constexpr size_t kTxAt = 28;
constexpr size_t kSplitAt = 32;

bool isDigit(char c) { return c >= '0' && c <= '9'; }

bool flagDecode(char c, bool& onOut) {
  if (c != '0' && c != '1') return false;
  onOut = c == '1';
  return true;
}

// The TS-480 sends a blank, the sign and four digits, the TS-2000 the sign and five. Some Kenwoods
// send a blank for plus, so a missing sign is plus.
bool offsetDecode(const char* reply, int32_t& hzOut) {
  size_t i = kOffsetAt;
  while (i < kOffsetEnd && reply[i] == ' ') ++i;
  const bool minus = i < kOffsetEnd && reply[i] == '-';
  if (i < kOffsetEnd && (reply[i] == '+' || reply[i] == '-')) ++i;
  if (i == kOffsetEnd) return false;
  int32_t hz = 0;
  for (; i < kOffsetEnd; ++i) {
    if (!isDigit(reply[i])) return false;
    hz = hz * 10 + (reply[i] - '0');
  }
  hzOut = minus ? -hz : hz;
  return true;
}

}  // namespace

bool kenwoodStatusDecode(const char* reply, KenwoodStatus& out) {
  if (!reply || strlen(reply) != kStatusLength) return false;
  if (strncmp(reply, "IF", 2) != 0 || reply[kStatusLength - 1] != ';') return false;
  KenwoodStatus status;
  if (!offsetDecode(reply, status.ritHz) || !flagDecode(reply[kRitAt], status.ritOn) ||
      !flagDecode(reply[kXitAt], status.xitOn) || !flagDecode(reply[kTxAt], status.tx) ||
      !flagDecode(reply[kSplitAt], status.split)) {
    return false;
  }
  out = status;
  return true;
}

bool kenwoodTunerDecode(const char* digits, bool& onOut) {
  if (!digits || strlen(digits) != 4 || digits[3] != ';') return false;
  if (!isDigit(digits[0]) || !isDigit(digits[2])) return false;
  return flagDecode(digits[1], onOut);
}

bool kenwoodSatelliteDecode(const char* fields, KenwoodSatellite& out) {
  // Through the MULTI/CH control; the name after it is not used.
  if (!fields || strlen(fields) < 7) return false;
  KenwoodSatellite satellite;
  if (!flagDecode(fields[0], satellite.on)) return false;
  if (satellite.on && (!flagDecode(fields[2], satellite.uplinkOnSub) || !flagDecode(fields[3], satellite.controlOnSub) ||
                       !flagDecode(fields[4], satellite.trace) || !flagDecode(fields[5], satellite.traceReverse))) {
    return false;
  }
  out = satellite;
  return true;
}

bool kenwoodBandsDecode(const char* digits, KenwoodBands& out) {
  if (!digits || strlen(digits) != 3 || digits[2] != ';') return false;
  KenwoodBands bands;
  if (!flagDecode(digits[0], bands.txOnSub) || !flagDecode(digits[1], bands.controlOnSub)) return false;
  out = bands;
  return true;
}

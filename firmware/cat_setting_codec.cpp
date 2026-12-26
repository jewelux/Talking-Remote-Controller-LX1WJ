#include "cat_setting_codec.h"

#include "bcd_codec.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The TS-2000 AGC time constants HamTRC sets, as Hamlib; a constant between two reads as the
// slower one.
static constexpr int kGtTimeFast = 5;
static constexpr int kGtTimeMid = 10;
static constexpr int kGtTimeSlow = 20;

uint8_t levelScaleToPercent(LevelScale scale, uint16_t raw) {
  if (raw <= scale.rawMin || scale.rawMax <= scale.rawMin) return 0;
  if (raw >= scale.rawMax) return 100;
  const uint32_t span = scale.rawMax - scale.rawMin;
  return (uint8_t)(((uint32_t)(raw - scale.rawMin) * 100U + span / 2U) / span);
}

uint16_t levelScaleFromPercent(LevelScale scale, int percent) {
  if (scale.rawMax <= scale.rawMin) return scale.rawMin;
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  const uint32_t span = scale.rawMax - scale.rawMin;
  return (uint16_t)(scale.rawMin + ((uint32_t)percent * span + 50U) / 100U);
}

uint16_t levelScaleStep(LevelScale scale, uint16_t raw, int deltaPercent) {
  if (raw < scale.rawMin) raw = scale.rawMin;
  if (raw > scale.rawMax) raw = scale.rawMax;
  if (deltaPercent > 100) deltaPercent = 100;
  if (deltaPercent < -100) deltaPercent = -100;
  // No step: raw as it is. The way through percent does not come back to every raw value of a
  // scale wider than 100 (0..255: raw 2 is 1 %, which is raw 3).
  if (deltaPercent == 0) return raw;
  const uint16_t next = levelScaleFromPercent(scale, levelScaleToPercent(scale, raw) + deltaPercent);
  if (next != raw) return next;
  if (deltaPercent > 0) return raw < scale.rawMax ? (uint16_t)(raw + 1) : raw;
  return raw > scale.rawMin ? (uint16_t)(raw - 1) : raw;
}

uint8_t levelRawToPercent(uint16_t raw) {
  return levelScaleToPercent(LevelScale{0, 255}, raw);
}

uint16_t levelPercentToRaw(int percent) {
  return levelScaleFromPercent(LevelScale{0, 255}, percent);
}

uint16_t rfPowerRawToTenths(uint16_t raw, uint16_t maxWatts) {
  if (!maxWatts) maxWatts = 100;
  if (raw >= 255) return (uint16_t)(maxWatts * 10U);
  return (uint16_t)((raw * (uint32_t)maxWatts * 10U + 127U) / 255U);
}

uint16_t rfPowerWattsToRaw(int watts, uint16_t maxWatts) {
  if (!maxWatts) maxWatts = 100;
  if (watts < 0) watts = 0;
  if (watts > maxWatts) watts = maxWatts;
  return (uint16_t)((watts * 255UL + (maxWatts / 2U)) / maxWatts);
}

uint16_t yaesuAsciiVoxDelayStepMs(uint8_t step) {
  static constexpr uint16_t kFirstSteps[] = {30, 50, 100, 150, 200, 250};
  if (step >= kYaesuAsciiVoxDelaySteps) step = kYaesuAsciiVoxDelaySteps - 1;
  return step < 6 ? kFirstSteps[step] : (uint16_t)(300 + (step - 6) * 100);
}

uint8_t yaesuAsciiVoxDelayNearestStep(uint16_t ms) {
  uint8_t best = 0;
  for (uint8_t step = 1; step < kYaesuAsciiVoxDelaySteps; ++step) {
    const int distance = abs((int)yaesuAsciiVoxDelayStepMs(step) - (int)ms);
    if (distance < abs((int)yaesuAsciiVoxDelayStepMs(best) - (int)ms)) best = step;
  }
  return best;
}

uint16_t yaesuAsciiVoxDelayStepBy(uint16_t ms, int steps) {
  const int limit = kYaesuAsciiVoxDelaySteps - 1;
  if (steps > limit) steps = limit;
  if (steps < -limit) steps = -limit;
  const int step = yaesuAsciiVoxDelayNearestStep(ms) + steps;
  return yaesuAsciiVoxDelayStepMs((uint8_t)(step < 0 ? 0 : step > limit ? limit : step));
}

uint16_t asciiVoxDelayMsRound(uint16_t ms, uint16_t minMs, uint16_t maxMs, uint16_t stepMs) {
  if (!stepMs) stepMs = 1;
  uint32_t rounded = ((uint32_t)ms + stepMs / 2) / stepMs * stepMs;
  if (rounded < minMs) rounded = minMs;
  if (rounded > maxMs) rounded = maxMs;
  return (uint16_t)rounded;
}

uint16_t asciiVoxDelayMsStepBy(uint16_t ms, int steps, uint16_t minMs, uint16_t maxMs, uint16_t stepMs) {
  const int stride = stepMs < 100 ? 100 : stepMs;
  if (steps > 100) steps = 100;
  if (steps < -100) steps = -100;
  const int stepped = (int)ms + steps * stride;
  return asciiVoxDelayMsRound((uint16_t)(stepped < 0 ? 0 : stepped > 60000 ? 60000 : stepped), minMs, maxMs, stepMs);
}

// n digits, then the end or ';'.
static bool exactDigits(const char* s, size_t n, int& valueOut) {
  if (!s) return false;
  int value = 0;
  for (size_t i = 0; i < n; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    value = value * 10 + (s[i] - '0');
  }
  if (s[n] != '\0' && s[n] != ';') return false;
  valueOut = value;
  return true;
}

bool kenwoodProcLevelsDecode(const char* digits, uint8_t& inputOut, uint8_t& outputOut) {
  int both = 0;
  if (!exactDigits(digits, 6, both)) return false;
  const int input = both / 1000;
  const int output = both % 1000;
  if (input > 100 || output > 100) return false;
  inputOut = (uint8_t)input;
  outputOut = (uint8_t)output;
  return true;
}

AgcMode ft8x7AgcToMode(YaesuAgc agc) {
  switch (agc) {
    case YaesuAgc::Fast: return AgcMode::Fast;
    case YaesuAgc::Slow: return AgcMode::Slow;
    case YaesuAgc::Auto: return AgcMode::Auto;
    case YaesuAgc::Off: break;
  }
  return AgcMode::Off;
}

bool ft8x7AgcFromMode(AgcMode mode, YaesuAgc& out) {
  switch (mode) {
    case AgcMode::Off: out = YaesuAgc::Off; return true;
    case AgcMode::Fast: out = YaesuAgc::Fast; return true;
    case AgcMode::Slow: out = YaesuAgc::Slow; return true;
    case AgcMode::Auto: out = YaesuAgc::Auto; return true;
    case AgcMode::Mid: break;
  }
  return false;
}

bool civAgcDecode(uint8_t raw, AgcMode& out) {
  switch (raw) {
    case 0x01: out = AgcMode::Fast; return true;
    case 0x02: out = AgcMode::Mid; return true;
    case 0x03: out = AgcMode::Slow; return true;
    default: return false;
  }
}

bool civAgcEncode(AgcMode mode, uint8_t& rawOut) {
  switch (mode) {
    case AgcMode::Fast: rawOut = 0x01; return true;
    case AgcMode::Mid: rawOut = 0x02; return true;
    case AgcMode::Slow: rawOut = 0x03; return true;
    default: return false;
  }
}

const char* asciiAgcReadCommand(AgcEncoding encoding) {
  switch (encoding) {
    case AgcEncoding::YaesuGt0: return "GT0;";
    case AgcEncoding::KenwoodGt:
    case AgcEncoding::KenwoodGtTime:
    case AgcEncoding::ElecraftGt: return "GT;";
    case AgcEncoding::None: break;
  }
  return nullptr;
}

bool asciiAgcDecode(AgcEncoding encoding, const char* digits, AgcMode& out) {
  int value = 0;
  switch (encoding) {
    case AgcEncoding::YaesuGt0: {
      if (!digits || digits[0] != '0' || !exactDigits(digits + 1, 1, value)) return false;
      static constexpr AgcMode kModes[] = {AgcMode::Off, AgcMode::Fast, AgcMode::Mid, AgcMode::Slow,
                                           AgcMode::Auto, AgcMode::Auto, AgcMode::Auto};
      if (value > 6) return false;
      out = kModes[value];
      return true;
    }
    case AgcEncoding::KenwoodGt:
      if (!exactDigits(digits, 3, value) || value > 2) return false;
      out = value == 0 ? AgcMode::Off : value == 1 ? AgcMode::Fast : AgcMode::Slow;
      return true;
    case AgcEncoding::KenwoodGtTime:
      if (!exactDigits(digits, 3, value) || value > kGtTimeSlow) return false;
      out = value == 0             ? AgcMode::Off
            : value <= kGtTimeFast ? AgcMode::Fast
            : value <= kGtTimeMid  ? AgcMode::Mid
                                   : AgcMode::Slow;
      return true;
    case AgcEncoding::ElecraftGt:
      if (!exactDigits(digits, 3, value) || (value != 2 && value != 4)) return false;
      out = value == 2 ? AgcMode::Fast : AgcMode::Slow;
      return true;
    case AgcEncoding::None: break;
  }
  return false;
}

bool asciiAgcEncode(AgcEncoding encoding, AgcMode mode, char* out, size_t size) {
  int code = -1;
  switch (encoding) {
    case AgcEncoding::YaesuGt0:
      switch (mode) {
        case AgcMode::Off: code = 0; break;
        case AgcMode::Fast: code = 1; break;
        case AgcMode::Mid: code = 2; break;
        case AgcMode::Slow: code = 3; break;
        case AgcMode::Auto: code = 4; break;
      }
      return snprintf(out, size, "GT0%d;", code) == 5;
    case AgcEncoding::KenwoodGt:
      if (mode == AgcMode::Off) code = 0;
      else if (mode == AgcMode::Fast) code = 1;
      else if (mode == AgcMode::Slow) code = 2;
      break;
    case AgcEncoding::KenwoodGtTime:
      if (mode == AgcMode::Off) code = 0;
      else if (mode == AgcMode::Fast) code = kGtTimeFast;
      else if (mode == AgcMode::Mid) code = kGtTimeMid;
      else if (mode == AgcMode::Slow) code = kGtTimeSlow;
      break;
    case AgcEncoding::ElecraftGt:
      if (mode == AgcMode::Fast) code = 2;
      else if (mode == AgcMode::Slow) code = 4;
      break;
    case AgcEncoding::None: break;
  }
  return code >= 0 && snprintf(out, size, "GT%03d;", code) == 6;
}

bool civPreampDecode(uint8_t raw, uint8_t levels, uint8_t& levelOut) {
  if (!levels || raw > levels) return false;
  levelOut = raw;
  return true;
}

bool civAttDecode(uint8_t raw, uint8_t& dbOut) {
  if (!bcdByteValid(raw)) return false;
  dbOut = bcdByteDecode(raw);
  return true;
}

uint8_t civAttEncode(uint8_t db) {
  return bcdByteEncode(db > 99 ? 99 : db);
}

const char* asciiPreampReadCommand(FrontEndEncoding encoding) {
  switch (encoding) {
    case FrontEndEncoding::Yaesu: return "PA0;";
    case FrontEndEncoding::Kenwood: return "PA;";
    case FrontEndEncoding::None: break;
  }
  return nullptr;
}

const char* asciiAttReadCommand(FrontEndEncoding encoding) {
  switch (encoding) {
    case FrontEndEncoding::Yaesu: return "RA0;";
    case FrontEndEncoding::Kenwood: return "RA;";
    case FrontEndEncoding::None: break;
  }
  return nullptr;
}

// What follows PA or RA: Yaesu "0n"; Kenwood width digits, which the TS-480 follows with width
// zeros and the TS-2000 with the sub receiver's setting (its PC control command table). Hamlib
// too reads the first value only.
static bool frontEndDecode(FrontEndEncoding encoding, size_t width, const char* digits, uint8_t max,
                           uint8_t& out) {
  int value = 0;
  if (encoding == FrontEndEncoding::Yaesu) {
    if (!digits || digits[0] != '0' || !exactDigits(digits + 1, 1, value)) return false;
  } else if (encoding == FrontEndEncoding::Kenwood) {
    const int scale = width == 1 ? 10 : 100;
    int both = 0;
    if (!exactDigits(digits, width, value)) {
      if (!exactDigits(digits, width * 2, both)) return false;
      value = both / scale;
    }
  } else {
    return false;
  }
  if (!max || value > max) return false;
  out = (uint8_t)value;
  return true;
}

static bool frontEndEncode(FrontEndEncoding encoding, const char* letters, size_t width, uint8_t levels,
                           uint8_t value, char* out, size_t size) {
  if (!levels || value > levels) return false;
  if (encoding == FrontEndEncoding::Yaesu) return snprintf(out, size, "%s0%u;", letters, (unsigned)value) == 5;
  if (encoding != FrontEndEncoding::Kenwood) return false;
  return snprintf(out, size, "%s%0*u;", letters, (int)width, (unsigned)value) == (int)(3 + width);
}

bool asciiPreampDecode(FrontEndEncoding encoding, uint8_t levels, const char* digits, uint8_t& levelOut) {
  return frontEndDecode(encoding, 1, digits, levels, levelOut);
}

bool asciiPreampEncode(FrontEndEncoding encoding, uint8_t levels, uint8_t level, char* out, size_t size) {
  return frontEndEncode(encoding, "PA", 1, levels, level, out, size);
}

bool asciiAttDecode(FrontEndEncoding encoding, uint8_t levels, const char* digits, uint8_t& stepOut) {
  return frontEndDecode(encoding, 2, digits, levels, stepOut);
}

bool asciiAttEncode(FrontEndEncoding encoding, uint8_t levels, uint8_t step, char* out, size_t size) {
  return frontEndEncode(encoding, "RA", 2, levels, step, out, size);
}

uint8_t attNextStep(const uint8_t* attDb, uint8_t levels, bool on, uint8_t db) {
  if (!levels) return 0;
  if (!on) return 1;
  for (uint8_t i = 0; i < levels; ++i) {
    if (attDb[i] == db) return i + 1 < levels ? (uint8_t)(i + 2) : 0;
    if (attDb[i] > db) return (uint8_t)(i + 1);
  }
  return 0;
}

uint8_t attStepOfDb(const uint8_t* attDb, uint8_t levels, uint8_t db) {
  for (uint8_t i = 0; i < levels; ++i) {
    if (attDb[i] == db) return (uint8_t)(i + 1);
  }
  return 0;
}

bool asciiRfPowerDecode(const char* digits, uint16_t& tenthsOut) {
  int value = 0;
  if (exactDigits(digits, 3, value)) {
    tenthsOut = (uint16_t)(value * 10);
    return true;
  }
  int range = 0;
  if (!exactDigits(digits, 4, range)) return false;
  value = range / 10;
  if (range % 10 > 1) return false;
  tenthsOut = (uint16_t)(range % 10 ? value * 10 : value);
  return true;
}

bool asciiRfPowerEncode(uint16_t watts, char* out, size_t size) {
  return watts <= 999 && snprintf(out, size, "PC%03u;", (unsigned)watts) == 6;
}

bool rfGainScaleFor(RfGainEncoding encoding, LevelScale& out) {
  switch (encoding) {
    case RfGainEncoding::Civ:
    case RfGainEncoding::YaesuRg0:
    case RfGainEncoding::KenwoodRg255: out = {0, 255}; return true;
    case RfGainEncoding::YaesuRg0Ft891: out = {0, 30}; return true;
    case RfGainEncoding::KenwoodRg: out = {0, 100}; return true;
    case RfGainEncoding::ElecraftRg: out = {190, 250}; return true;
    case RfGainEncoding::None: break;
  }
  return false;
}

const char* rfGainReplyPrefix(RfGainEncoding encoding) {
  switch (encoding) {
    case RfGainEncoding::YaesuRg0:
    case RfGainEncoding::YaesuRg0Ft891: return "RG0";
    case RfGainEncoding::KenwoodRg:
    case RfGainEncoding::KenwoodRg255:
    case RfGainEncoding::ElecraftRg: return "RG";
    case RfGainEncoding::Civ:
    case RfGainEncoding::None: break;
  }
  return nullptr;
}

const char* rfGainReadCommand(RfGainEncoding encoding) {
  switch (encoding) {
    case RfGainEncoding::YaesuRg0:
    case RfGainEncoding::YaesuRg0Ft891: return "RG0;";
    case RfGainEncoding::KenwoodRg:
    case RfGainEncoding::KenwoodRg255:
    case RfGainEncoding::ElecraftRg: return "RG;";
    case RfGainEncoding::Civ:
    case RfGainEncoding::None: break;
  }
  return nullptr;
}

bool rfGainDecode(RfGainEncoding encoding, const char* digits, uint16_t& rawOut) {
  LevelScale scale{};
  int value = 0;
  if (!rfGainReplyPrefix(encoding) || !rfGainScaleFor(encoding, scale) || !exactDigits(digits, 3, value) ||
      value < scale.rawMin || value > scale.rawMax) {
    return false;
  }
  rawOut = (uint16_t)value;
  return true;
}

bool rfGainEncode(RfGainEncoding encoding, uint16_t raw, char* out, size_t size) {
  const char* prefix = rfGainReplyPrefix(encoding);
  LevelScale scale{};
  if (!prefix || !out || !rfGainScaleFor(encoding, scale) || raw < scale.rawMin || raw > scale.rawMax) return false;
  const int n = snprintf(out, size, "%s%03u;", prefix, (unsigned)raw);
  return n > 0 && (size_t)n < size;
}

bool civApfWidthDecode(uint8_t raw, ApfWidth& out) {
  if (raw > (uint8_t)ApfWidth::Narrow) return false;
  out = (ApfWidth)raw;
  return true;
}

bool civBreakInDecode(uint8_t raw, BreakInMode& out) {
  switch (raw) {
    case 0x00: out = BreakInMode::Off; return true;
    case 0x01: out = BreakInMode::Semi; return true;
    case 0x02: out = BreakInMode::Full; return true;
    default: return false;
  }
}

bool civBreakInEncode(BreakInMode mode, uint8_t& rawOut) {
  switch (mode) {
    case BreakInMode::Off: rawOut = 0x00; return true;
    case BreakInMode::Semi: rawOut = 0x01; return true;
    case BreakInMode::Full: rawOut = 0x02; return true;
    case BreakInMode::On: break;
  }
  return false;
}

bool asciiOnOffDigitDecode(const char* digits, bool& onOut) {
  int value = 0;
  if (!exactDigits(digits, 1, value) || value > 1) return false;
  onOut = value == 1;
  return true;
}

// A sign, or with spaceIsPlus a space for +, then 4 digits.
static bool signedOffsetDecode(const char* text, bool spaceIsPlus, int16_t& hzOut) {
  const char sign = text[0];
  if (sign != '+' && sign != '-' && !(spaceIsPlus && sign == ' ')) return false;
  int value = 0;
  for (size_t i = 1; i <= 4; ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    value = value * 10 + (text[i] - '0');
  }
  hzOut = (int16_t)(sign == '-' ? -value : value);
  return true;
}

bool yaesuClarifierDecode(const char* reply, YaesuClarifier& out) {
  const size_t len = strlen(reply);
  if (strncmp(reply, "IF", 2) != 0 || len < 27 || len > 28 || (len == 28 && reply[27] != ';')) return false;
  const char on = reply[19];
  int16_t hz = 0;
  if ((on != '0' && on != '1') || !signedOffsetDecode(reply + 14, false, hz)) return false;
  out.hz = hz;
  out.rxOn = on == '1';
  return true;
}

bool elecraftRitOffsetDecode(const char* text, int16_t& hzOut) {
  int16_t hz = 0;
  if (!signedOffsetDecode(text, true, hz) || (text[5] && text[5] != ';')) return false;
  hzOut = hz;
  return true;
}

bool yaesuProcDecode(bool oneIsOff, char digit, bool& onOut) {
  if (digit != '0' && digit != '1' && digit != '2') return false;
  if (oneIsOff && digit == '0') return false;
  onOut = digit > (oneIsOff ? '1' : '0');
  return true;
}

uint16_t civCwPitchRawToHz(uint16_t raw) {
  if (raw > 255) raw = 255;
  const uint32_t hz = 300 + (raw * 600U + 127U) / 255U;
  return (uint16_t)((hz + 2) / 5 * 5);
}

uint16_t civCwPitchHzToRaw(uint16_t hz) {
  if (hz < 300) hz = 300;
  if (hz > 900) hz = 900;
  return (uint16_t)(((hz - 300) * 255U + 300U) / 600U);
}

uint16_t civCwSpeedRawToWpm(uint16_t raw) {
  if (raw > 255) raw = 255;
  return (uint16_t)(kCivCwSpeedMinWpm + (raw + 5U) * (kCivCwSpeedMaxWpm - kCivCwSpeedMinWpm) / 255U);
}

uint16_t civCwSpeedWpmToRaw(uint16_t wpm) {
  constexpr uint32_t kSpan = kCivCwSpeedMaxWpm - kCivCwSpeedMinWpm;
  if (wpm < kCivCwSpeedMinWpm) wpm = kCivCwSpeedMinWpm;
  if (wpm > kCivCwSpeedMaxWpm) wpm = kCivCwSpeedMaxWpm;
  // Rounded up, so it never falls short of the speed.
  return (uint16_t)(((wpm - kCivCwSpeedMinWpm) * 255U + kSpan - 1) / kSpan);
}

bool yaesuKpDecode(const char* digits, uint16_t& hzOut) {
  int value = 0;
  if (!exactDigits(digits, 2, value) || value > 75) return false;
  hzOut = (uint16_t)(300 + value * 10);
  return true;
}

bool yaesuKpEncode(uint16_t hz, char* out, size_t size) {
  if (hz < 300) hz = 300;
  if (hz > 1050) hz = 1050;
  const unsigned step = (unsigned)((hz - 300 + 5) / 10);
  return snprintf(out, size, "KP%02u;", step) == 5;
}

uint16_t civBreakInDelayRawToTenths(uint16_t raw) {
  constexpr uint32_t kSpan = kCivBreakInDelayMaxTenths - kCivBreakInDelayMinTenths;
  if (raw > 255) raw = 255;
  return (uint16_t)(kCivBreakInDelayMinTenths + (raw * kSpan + 127U) / 255U);
}

uint16_t civBreakInDelayTenthsToRaw(uint16_t tenths) {
  constexpr uint32_t kSpan = kCivBreakInDelayMaxTenths - kCivBreakInDelayMinTenths;
  if (tenths < kCivBreakInDelayMinTenths) tenths = kCivBreakInDelayMinTenths;
  if (tenths > kCivBreakInDelayMaxTenths) tenths = kCivBreakInDelayMaxTenths;
  return (uint16_t)(((tenths - kCivBreakInDelayMinTenths) * 255U + kSpan / 2) / kSpan);
}

bool ts480CwPitchDecode(const char* digits, uint16_t& hzOut, uint8_t& digitsOut) {
  int value = 0;
  if (exactDigits(digits, 2, value)) digitsOut = 2;
  else if (exactDigits(digits, 1, value)) digitsOut = 1;
  else return false;
  const uint16_t hz = (uint16_t)(kTs480CwPitchMinHz + value * kTs480CwPitchStepHz);
  if (hz > kTs480CwPitchMaxHz) return false;
  hzOut = hz;
  return true;
}

bool ts480CwPitchEncode(uint16_t hz, uint8_t digits, char* out, size_t size) {
  if (hz < kTs480CwPitchMinHz || hz > kTs480CwPitchMaxHz || (hz - kTs480CwPitchMinHz) % kTs480CwPitchStepHz) {
    return false;
  }
  const unsigned value = (unsigned)((hz - kTs480CwPitchMinHz) / kTs480CwPitchStepHz);
  const int width = digits == 1 && value <= 9 ? 1 : 2;
  const int n = snprintf(out, size, "EX0340000%0*u;", width, value);
  return n > 0 && (size_t)n < size;
}

bool asciiDigitsDecode(const char* digits, size_t n, uint16_t& valueOut) {
  int value = 0;
  if (!exactDigits(digits, n, value)) return false;
  valueOut = (uint16_t)value;
  return true;
}

bool yaesuMeterDecode(const char* digits, uint16_t& rawOut) {
  int value = 0;
  int both = 0;
  if (exactDigits(digits, 3, value)) {
    // value as read
  } else if (exactDigits(digits, 6, both)) {
    value = both / 1000;
  } else {
    return false;
  }
  if (value > 255) return false;
  rawOut = (uint16_t)value;
  return true;
}

bool yaesuTxStateDecode(const char* digits, bool& txOut) {
  if (!digits || digits[0] < '0' || digits[0] > '2') return false;
  if (digits[1] != '\0' && digits[1] != ';') return false;
  txOut = digits[0] != '0';
  return true;
}

bool yaesuNewcatReadOnlyMode(const char* code, uint8_t& modeOut) {
  if (!code || !code[0] || code[1] != '\0') return false;
  switch (code[0]) {
    case 'B': case 'b': modeOut = 0x05; return true;  // FM-N
    case 'D': case 'd': modeOut = 0x02; return true;  // AM-N
    case 'A': case 'a':                                // DATA-FM
    case 'C': case 'c':                                // DATA-U
    case 'E': case 'e':                                // PSK
    case 'F': case 'f': modeOut = 0x11; return true;  // DATA-FM-N
    default: return false;
  }
}

uint8_t meterPercent(uint16_t raw, uint16_t fullScale) {
  if (!fullScale) return 0;
  if (raw >= fullScale) return 100;
  return (uint8_t)((raw * 100U + fullScale / 2U) / fullScale);
}

void civToneEncode(uint16_t tenths, uint8_t out[3]) {
  if (tenths > 9999) tenths = 9999;
  bcdEncodeMsbFirst(tenths, out, 3);
}

bool civToneDecode(const uint8_t* bcd, uint16_t& tenthsOut) {
  if (bcd[0] != 0x00 || !bcdBytesValid(bcd + 1, 2)) return false;
  tenthsOut = (uint16_t)bcdDecodeMsbFirst(bcd + 1, 2);
  return true;
}

bool asciiLockDecode(const char* digits, const char* offDigits, bool& onOut) {
  if (!digits || !digits[0] || digits[0] == ';') return false;
  bool on = false;
  for (const char* c = digits; *c && *c != ';'; ++c) {
    if (*c < '0' || *c > '9') return false;
    if (!strchr(offDigits, *c)) on = true;
  }
  onOut = on;
  return true;
}

namespace {

constexpr RfSqlKnob kIcomRfSqlKnob[] = {RfSqlKnob::Auto, RfSqlKnob::Squelch, RfSqlKnob::Both};
constexpr RfSqlKnob kYaesuRfSqlKnob[] = {RfSqlKnob::RfGain, RfSqlKnob::Squelch};

}  // namespace

uint8_t rfSqlKnobCount(bool icom) {
  return icom ? sizeof(kIcomRfSqlKnob) / sizeof(kIcomRfSqlKnob[0])
              : sizeof(kYaesuRfSqlKnob) / sizeof(kYaesuRfSqlKnob[0]);
}

bool rfSqlKnobAt(bool icom, uint8_t code, RfSqlKnob& out) {
  if (code >= rfSqlKnobCount(icom)) return false;
  out = icom ? kIcomRfSqlKnob[code] : kYaesuRfSqlKnob[code];
  return true;
}

bool rfSqlKnobCode(bool icom, RfSqlKnob knob, uint8_t& codeOut) {
  RfSqlKnob at = RfSqlKnob::RfGain;
  for (uint8_t code = 0; rfSqlKnobAt(icom, code, at); ++code) {
    if (at != knob) continue;
    codeOut = code;
    return true;
  }
  return false;
}

namespace {

// The TS-2000 PC control command table and Hamlib ts2000_ctcss_list: TN/CN 01..38.
constexpr uint16_t kKenwoodTs2000Tenths[] = {
    670,  719,  744,  770,  797,  825,  854,  885,  915,  948,  974,  1000, 1035,
    1072, 1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1622,
    1679, 1738, 1799, 1862, 1928, 2035, 2107, 2181, 2257, 2336, 2418, 2503,
};

// The TS-480 instruction manual's tone and CTCSS tables (TN 00..42, CN 00..41; its PC command
// reference gives the ranges) and Hamlib kenwood42_ctcss_list: 00..41.
constexpr uint16_t kKenwoodTs480Tenths[] = {
    670,  693,  719,  744,  770,  797,  825,  854,  885,  915,  948,  974,  1000, 1035,
    1072, 1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1622, 1679,
    1738, 1799, 1862, 1928, 2035, 2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541,
};

struct ToneTable {
  const uint16_t* tenths = nullptr;
  uint8_t count = 0;
  uint8_t firstNumber = 0;
};

ToneTable toneTableOf(KenwoodToneTable table) {
  switch (table) {
    case KenwoodToneTable::Ts2000:
      return {kKenwoodTs2000Tenths, (uint8_t)(sizeof(kKenwoodTs2000Tenths) / sizeof(kKenwoodTs2000Tenths[0])), 1};
    case KenwoodToneTable::Ts480:
      return {kKenwoodTs480Tenths, (uint8_t)(sizeof(kKenwoodTs480Tenths) / sizeof(kKenwoodTs480Tenths[0])), 0};
    case KenwoodToneTable::None: break;
  }
  return {};
}

}  // namespace

bool kenwoodCtcssToneNumber(KenwoodToneTable table, uint16_t tenths, uint8_t& numberOut) {
  const ToneTable t = toneTableOf(table);
  for (uint8_t i = 0; i < t.count; ++i) {
    if (t.tenths[i] != tenths) continue;
    numberOut = (uint8_t)(i + t.firstNumber);
    return true;
  }
  return false;
}

bool kenwoodCtcssToneAt(KenwoodToneTable table, uint8_t number, uint16_t& tenthsOut) {
  const ToneTable t = toneTableOf(table);
  if (t.count == 0 || number < t.firstNumber || number - t.firstNumber >= t.count) return false;
  tenthsOut = t.tenths[number - t.firstNumber];
  return true;
}

uint16_t kenwoodCtcssToneStep(KenwoodToneTable table, uint16_t tenths, int8_t dir) {
  const ToneTable t = toneTableOf(table);
  if (t.count == 0) return tenths;
  if (dir > 0) {
    for (uint8_t i = 0; i < t.count; ++i) {
      if (t.tenths[i] > tenths) return t.tenths[i];
    }
    return t.tenths[t.count - 1];
  }
  if (dir < 0) {
    for (uint8_t i = t.count; i-- > 0;) {
      if (t.tenths[i] < tenths) return t.tenths[i];
    }
    return t.tenths[0];
  }
  return tenths;
}

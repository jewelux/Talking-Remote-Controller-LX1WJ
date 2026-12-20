#include "ui_console.h"

#include "radio_catalog.h"
#include "radio_frequency.h"
#include "radio_mode.h"
#include "radio_monitor.h"
#include "packet_ascii.h"
#include "protocol_ascii.h"
#include "protocol_civ.h"
#include "ui_console_ft847.h"
#include "ui_console_internal.h"
#include "ui_console_rf_gain.h"
#include "ui_console_rx_filter.h"
#include "protocol_ops_ascii.h"
#include "protocol_ops_yaesu.h"
#include "protocol_yaesu_cat.h"
#include "qmx_codec.h"
#include "qmx_menu.h"
#include "radio_profile.h"
#include "radio_prefs.h"
#include "radio_protocol.h"
#include "radio_runtime.h"
#include "radio_state.h"
#include "radio_utils.h"
#include "transport_serial.h"
#include "transport_usb_host.h"
#include "nanovna_client.h"
#include "ui_features.h"
#include "ui_speech.h"
#include "ui_console_support.h"
#include "ui_keypad.h"
#include "ui_keypad_common.h"
#include "firmware_version.h"
#include "console_command_scope.h"

static int pbtRawToOffset(uint16_t raw) {
  if (raw > 255) raw = 255;
  return (int)raw - 128;
}

static void printYaesuProbeByte(const char* label, bool ok, uint8_t raw) {
  Serial.print(label);
  if (!ok) {
    Serial.println("no reply");
    return;
  }
  Serial.print("0x");
  if (raw < 0x10) Serial.print('0');
  Serial.println(raw, HEX);
}

static void probeYaesuFt817ModeTxRx(const char* phaseLabel) {
  uint8_t raw = 0;
  Serial.println(phaseLabel);
  yaesuCatFlushInput();
  delay(90);
  printYaesuProbeByte("  MODE: ", yaesuCatQueryModeRawByte(raw, kCatReplyTimeoutMs), raw);
  yaesuCatFlushInput();
  delay(90);
  printYaesuProbeByte("  TX:   ", yaesuCatQueryTxStatusRaw(raw, kCatReplyTimeoutMs), raw);
  yaesuCatFlushInput();
  delay(90);
  printYaesuProbeByte("  RX:   ", yaesuCatQueryRxStatusRaw(raw, kCatReplyTimeoutMs), raw);
}

static void printLiveToneStateSummary() {
  Serial.print("  CTCSS cache: ");
  if (!live.ctcssValid) {
    Serial.println("unknown");
  } else {
    Serial.print((double)live.ctcssTenths / 10.0, 1);
    Serial.println(" Hz");
  }
  Serial.print("  DCS cache:   ");
  if (!live.dcsValid) {
    Serial.println("unknown");
  } else {
    char label[6];
    snprintf(label, sizeof(label), "%03u", (unsigned)live.dcsCode);
    Serial.println(label);
  }
}

static constexpr uint32_t FT817_DEBUG_POLL_HOLD_MS = 2500;

// Holds polling for a multi-step FT-817 debug exchange, then restores the
// previous hold. Does nothing when active is false.
class Ft817DebugPollingHold {
 public:
  explicit Ft817DebugPollingHold(bool active = true)
      : active_(active), savedUntilMs_(g_suspendPollingUntilMs) {
    if (active_) g_suspendPollingUntilMs = millis() + FT817_DEBUG_POLL_HOLD_MS;
  }
  ~Ft817DebugPollingHold() {
    if (active_) g_suspendPollingUntilMs = savedUntilMs_;
  }
  Ft817DebugPollingHold(const Ft817DebugPollingHold&) = delete;
  Ft817DebugPollingHold& operator=(const Ft817DebugPollingHold&) = delete;

 private:
  const bool active_;
  const uint32_t savedUntilMs_;
};

static void printYaesuFt817FmContext() {
  const Ft817DebugPollingHold pollingHold;
  Serial.println("[FT-817 FM CONTEXT]");

  uint64_t hz = 0;
  if (queryFrequency(hz, kCatReplyTimeoutMs)) {
    Serial.print("  FREQ:        ");
    Serial.print(hzToMHzString3(hz));
    Serial.println(" MHz");
  } else {
    Serial.println("  FREQ:        no reply");
  }

  uint8_t mode = 0xFF;
  if (queryMode(mode, kCatReplyTimeoutMs)) {
    Serial.print("  MODE:        ");
    Serial.println(modeToString(mode));
  } else {
    Serial.println("  MODE:        no reply");
  }

  uint8_t raw = 0;
  if (yaesuCatQueryModeRawByte(raw, kCatReplyTimeoutMs)) {
    Serial.print("  MODE RAW:    0x");
    if (raw < 0x10) Serial.print('0');
    Serial.println(raw, HEX);
  } else {
    Serial.println("  MODE RAW:    no reply");
  }

  if (yaesuCatQueryTxStatusRaw(raw, kCatReplyTimeoutMs)) {
    Serial.print("  TX RAW:      0x");
    if (raw < 0x10) Serial.print('0');
    Serial.println(raw, HEX);
  } else {
    Serial.println("  TX RAW:      no reply");
  }

  if (yaesuCatQueryRxStatusRaw(raw, kCatReplyTimeoutMs)) {
    Serial.print("  RX RAW:      0x");
    if (raw < 0x10) Serial.print('0');
    Serial.println(raw, HEX);
  } else {
    Serial.println("  RX RAW:      no reply");
  }

  bool splitOn = false;
  if (querySplit(splitOn, kCatReplyTimeoutMs)) {
    Serial.print("  SPLIT:       ");
    Serial.println(splitOn ? "on" : "off");
  } else {
    Serial.println("  SPLIT:       no reply");
  }

  printLiveToneStateSummary();
  Serial.print("  TRACE:       ");
  Serial.println(g_yaesuCatTrace ? "on" : "off");
}

static uint16_t pbtOffsetToRaw(int offset) {
  if (offset < -128) offset = -128;
  if (offset > 127) offset = 127;
  return (uint16_t)(offset + 128);
}

static bool queryCurrentModeValue(uint8_t& modeOut) {
  if (live.modeValid) {
    modeOut = live.mode;
    return true;
  }
  return queryMode(modeOut, kCatReplyTimeoutMs);
}

static bool queryCurrentFilterSlot(uint8_t& filterOut) {
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  const bool hadKnown = live.activeVfoKnown;
  if (!hadKnown) {
    if (!queryVfoMode(true, mode, filter, kCatReplyTimeoutMs)) return false;
  }
  if (live.activeVfoKnown) {
    return queryVfoMode(live.activeVfoA, mode, filterOut, kCatReplyTimeoutMs);
  }
  filterOut = filter;
  return true;
}

static bool bandCodeFromFrequency(uint64_t hz, uint8_t& bandCodeOut) {
  if (hz >= 1800000ULL && hz <= 1999999ULL) { bandCodeOut = 0x01; return true; }
  if (hz >= 3400000ULL && hz <= 4099999ULL) { bandCodeOut = 0x02; return true; }
  if (hz >= 6900000ULL && hz <= 7499999ULL) { bandCodeOut = 0x03; return true; }
  if (hz >= 9900000ULL && hz <= 10499999ULL) { bandCodeOut = 0x04; return true; }
  if (hz >= 13900000ULL && hz <= 14499999ULL) { bandCodeOut = 0x05; return true; }
  if (hz >= 17900000ULL && hz <= 18499999ULL) { bandCodeOut = 0x06; return true; }
  if (hz >= 20900000ULL && hz <= 21499999ULL) { bandCodeOut = 0x07; return true; }
  if (hz >= 24400000ULL && hz <= 25099999ULL) { bandCodeOut = 0x08; return true; }
  if (hz >= 28000000ULL && hz <= 29999999ULL) { bandCodeOut = 0x09; return true; }
  if (hz >= 50000000ULL && hz <= 54000000ULL) { bandCodeOut = 0x0A; return true; }
  bandCodeOut = 0x0B;
  return true;
}

static const char* bandLabelForCode(uint8_t bandCode) {
  switch (bandCode) {
    case 0x01: return "1.8";
    case 0x02: return "3.5";
    case 0x03: return "7";
    case 0x04: return "10";
    case 0x05: return "14";
    case 0x06: return "18";
    case 0x07: return "21";
    case 0x08: return "24";
    case 0x09: return "28";
    case 0x0A: return "50";
    case 0x0B: return "GENE";
    default: return "?";
  }
}

// Bytes the transport had written when the current command started.
static uint32_t s_writesBeforeCommand = 0;

// A failure the console only prints. Run by a key it says "error": every key answers
// (KeypadAnswer has already said the key's name).
static void speakOtherFailure() {
  if (g_keypadExecuting && g_speechEnabled) speakError();
}

// Report a failed radio command. If the radio never answered, say "timeout". If nothing was
// sent, the profile has no command for it: say "not available". Other failures stay silent.
static void reportCommandFailure(const char* label, const char* reason, Print& output = Serial) {
  output.print(label);
  if (radioReplyTimedOut()) {
    output.println(" -> timeout");
    if (g_speechEnabled) speakTimeout();
    return;
  }
  if (serialTransportWriteCount() == s_writesBeforeCommand) {
    output.println(" -> not available");
    if (g_speechEnabled) speakNotAvailable();
    return;
  }
  output.print(" -> ");
  output.println(reason);
  speakOtherFailure();
}

// SM? on the console.
static void answerSmeterQuery(Print& output) {
  if (!refreshLiveSmeter()) { reportCommandFailure("SM?", "no reply", output); return; }
  output.print("SM: raw=");
  output.print(live.smRaw);
  output.print("  ");
  output.println(live.sm.toString());
  if (g_speechEnabled) speakSValue(live.sm);
}

// Transmit meters read nothing in receive (FT-8x7, QMX, and SWR? where the radio reports RX/TX):
// say "<meter> tx only".
static void reportTxMeterInReceive(const char* label, const char* meterToken, Print& output = Serial) {
  output.print(label);
  output.println(": TX only (not transmitting)");
  if (!g_speechEnabled) return;
  speakLabel(meterToken);
  speakToken("tx only");
}

// QMX PO? and SWR? on the console: PC in tenths of
// a watt, SW in hundredths, both measured only while transmitting.
static void answerQmxTxMeter(bool swr, Print& output) {
  const char* command = swr ? "SWR?" : "PO?";
  const char* label = swr ? "SWR" : "PO";
  const char* token = swr ? "swr" : "power";
  bool transmitting = false;
  int32_t value = 0;
  const bool ok = swr ? queryQmxSwrHundredths(transmitting, value) : queryQmxPowerTenths(transmitting, value);
  if (!ok) { reportCommandFailure(command, "no reply", output); return; }
  if (!transmitting) { reportTxMeterInReceive(label, token, output); return; }
  if (swr) {
    rememberLiveSwr(value, millis());
  } else {
    rememberLivePower(value, millis());
  }
  char text[16];
  qmxFormatFixed((uint32_t)value, swr ? 2 : 1, text, sizeof(text));
  output.print(label);
  output.print(": ");
  output.print(text);
  output.println(swr ? "" : " W");
  if (!g_speechEnabled) return;
  speakLabel(token);
  speakDigitsAndPoint(String(text));
  if (swr) return;
  playSilenceMs(60);
  speakToken("watts");
}

static void printTenthsVolts(uint16_t tenths, Print& output) {
  char text[8];
  qmxFormatFixed(tenths, 1, text, sizeof(text));
  output.print(text);
  output.println(" V");
}

// QMX PAVOLT? and PAVOLT <V> on the console: the
// Max. PA voltage of its Protection menu, which sets the output power (qmx_menu.*).
static void answerQmxPaVolt(const String& line, const String& upper, Print& output) {
  const bool query = upper == "PAVOLT?";
  const char* label = query ? "PAVOLT?" : "PAVOLT";
  if (currentRadioModel() != RadioModel::Qmx) {
    output.print(label);
    output.println(" -> unsupported");
    if (g_speechEnabled) speakNotAvailable();
    return;
  }
  QmxPaVoltResult result;
  result.status = QmxPaVoltStatus::Invalid;
  if (query) {
    result = queryQmxPaVolt();
  } else {
    String volts = line.substring(7);
    volts.trim();
    uint16_t wanted = 0;
    if (qmxParseVolts(volts.c_str(), wanted)) result = setQmxPaVolt(wanted);
  }
  if (result.status == QmxPaVoltStatus::Ok) {
    output.print("PAVOLT ");
    printTenthsVolts(result.tenths, output);
    if (!g_speechEnabled) return;
    char text[8];
    qmxFormatFixed(result.tenths, 1, text, sizeof(text));
    speakLabel("pa");
    speakDigitsAndPoint(String(text));
    playSilenceMs(60);
    speakToken("volts");
    return;
  }
  output.print(label);
  switch (result.status) {
    case QmxPaVoltStatus::NoReply:
      output.println(" -> timeout");
      if (g_speechEnabled) speakTimeout();
      return;
    case QmxPaVoltStatus::Invalid:
      output.println(" -> invalid (use 1.0..15.0 V, one decimal at most)");
      break;
    case QmxPaVoltStatus::Refused:
      output.println(" -> refused by the radio");
      break;
    case QmxPaVoltStatus::Unexpected:
      output.print(" -> unexpected reply: ");
      output.println(result.reply);
      break;
    case QmxPaVoltStatus::Mismatch:
      output.print(" -> the radio holds ");
      printTenthsVolts(result.tenths, output);
      break;
    case QmxPaVoltStatus::Ok:
      break;
  }
  if (g_speechEnabled) speakError();
}

// Report a command the radio or profile cannot do, and say "not available".
void reportNotAvailable(const char* message) {
  Serial.println(message);
  if (g_speechEnabled) speakNotAvailable();
}

// Report a command that needs EXPERIMENTAL ON while it is off, and say "experimental".
static void reportExperimental(const char* label) {
  Serial.print(label);
  Serial.println(" -> experimental (EXPERIMENTAL ON to allow)");
  if (g_speechEnabled) speakToken("experimental");
}

// A shared feature operation (radio_features.h) that did not succeed: print
// why, with the speech the other console commands give. Ok: false.
bool reportFeatureFailure(FeatureStatus status, const char* label) {
  switch (status) {
    case FeatureStatus::Ok: return false;
    case FeatureStatus::Unsupported:
      reportNotAvailable((String(label) + " -> unsupported").c_str());
      return true;
    case FeatureStatus::Experimental:
      reportExperimental(label);
      return true;
    case FeatureStatus::Timeout:
      Serial.print(label);
      Serial.println(" -> timeout");
      if (g_speechEnabled) speakTimeout();
      return true;
    default:
      Serial.print(label);
      Serial.print(" -> ");
      Serial.println(featureStatusText(status));
      speakOtherFailure();
      return true;
  }
}

// The reply to a feature command: the failure, or value printed with text and spoken with speak.
// value is read after the operation that filled it. Always true (the command is handled).
template <typename T, typename TextFn, typename SpeakFn>
static bool replyFeature(FeatureStatus status, const char* label, const T& value, TextFn text, SpeakFn speak) {
  if (reportFeatureFailure(status, label)) return true;
  Serial.println(text(value));
  speak(value);
  return true;
}

// "<name> -> invalid (use min..max)".
static void printInvalidRange(const String& name, const String& min, const String& max) {
  Serial.print(name);
  Serial.print(" -> invalid (use ");
  Serial.print(min);
  Serial.print("..");
  Serial.print(max);
  Serial.println(")");
}

static void printInvalidRange(const String& name, unsigned min, unsigned max) {
  printInvalidRange(name, String(min), String(max));
}

static void printNrState(const NrState& state) {
  Serial.println(nrStateText(state));
  speakNrState(state);
}

static void printNbState(bool on) {
  Serial.println(nbStateText(on));
  speakNbState(on);
}

static void printNotchState(const NotchState& state) {
  Serial.println(notchStateText(state));
  speakNotchState(state);
}

// NR, NB and NOTCH: the same operations as the Bank 2 keys. NR <n> sets a
// level on radios that have them (TS-480: NR 0, NR 1, NR 2).

static bool cmdNrQueryOrToggle(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  NrState state;
  if (!reportFeatureFailure(upper == "NR?" ? nrQuery(state) : nrToggle(state), label)) printNrState(state);
  return true;
}

static bool cmdNrSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  NrState state;
  state.on = upper == "NR ON";
  if (!reportFeatureFailure(nrSet(state.on), label)) printNrState(state);
  return true;
}

static bool cmdNrArg(const ConsoleInput& in) {
  const String& upper = in.upper;
  if (upper.length() != 4 || !isDigit(upper[3])) return false;
  const char* label = upper.c_str();
  const uint8_t level = (uint8_t)(upper[3] - '0');
  if (nrLevelCount() > 0 && level > nrLevelCount()) {
    Serial.print("NR -> invalid (use 0..");
    Serial.print((int)nrLevelCount());
    Serial.println(")");
    return true;
  }
  NrState state;
  if (!reportFeatureFailure(nrSetLevel(level, state), label)) printNrState(state);
  return true;
}

static bool cmdNbQueryOrToggle(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  bool on = false;
  if (!reportFeatureFailure(upper == "NB?" ? nbQuery(on) : nbToggle(on), label)) printNbState(on);
  return true;
}

static bool cmdNbSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  const bool on = upper == "NB ON";
  if (!reportFeatureFailure(nbSet(on), label)) printNbState(on);
  return true;
}

static bool cmdNotchQueryOrToggle(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  NotchState state;
  if (!reportFeatureFailure(upper == "NOTCH?" ? notchQuery(state) : notchToggle(state), label)) printNotchState(state);
  return true;
}

static bool cmdNotchSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  NotchState state;
  state.on = upper == "NOTCH ON";
  if (!reportFeatureFailure(notchSet(state.on), label)) printNotchState(state);
  return true;
}

static bool cmdNotchWidthSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  NotchState state;
  state.on = true;
  state.width = upper == "NOTCH NAR" ? NOTCH_WIDTH_NAR : upper == "NOTCH MID" ? NOTCH_WIDTH_MID : NOTCH_WIDTH_WIDE;
  if (!reportFeatureFailure(notchSetWidth(state.width), label)) printNotchState(state);
  return true;
}

static bool cmdProcQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  bool on = false;
  if (reportFeatureFailure(procQuery(on), label)) return true;
  Serial.println(procStateText(on));
  speakProcState(on);
  return true;
}

static bool cmdProclevelQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  uint8_t level = 0;
  if (reportFeatureFailure(procLevelQuery(level), label)) return true;
  Serial.println(procLevelText(level));
  speakProcLevel(level);
  return true;
}

static bool cmdMicgainQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  uint8_t level = 0;
  if (reportFeatureFailure(micGainQuery(level), label)) return true;
  Serial.println(micGainText(level));
  speakMicGain(level);
  return true;
}

static bool cmdVoxQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  bool on = false;
  if (reportFeatureFailure(voxQuery(on), label)) return true;
  Serial.println(voxStateText(on));
  speakVoxState(on);
  return true;
}

static bool cmdVoxgainQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  uint8_t level = 0;
  if (reportFeatureFailure(voxGainQuery(level), label)) return true;
  Serial.println(voxGainText(level));
  speakVoxGain(level);
  return true;
}

static bool cmdVoxdelayQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  uint16_t ms = 0;
  if (reportFeatureFailure(voxDelayQuery(ms), label)) return true;
  Serial.println(voxDelayText(ms));
  speakVoxDelay(ms);
  return true;
}

static bool cmdToneQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  YaesuToneMode mode;
  if (reportFeatureFailure(toneModeQuery(mode), label)) return true;
  Serial.println(toneTypeText(mode));
  speakToneType(mode);
  return true;
}

static bool cmdTonedirQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  YaesuToneMode mode;
  if (reportFeatureFailure(toneModeQuery(mode), label)) return true;
  Serial.println(toneDirText(mode));
  speakToneDir(mode);
  return true;
}

static bool cmdToneModeSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  YaesuToneMode mode;
  FeatureStatus status = FeatureStatus::Ok;
  if (upper == "TONE OFF") status = toneOff();
  else if (upper == "TONEDIR NEXT") status = toneDirStep(mode);
  else status = toneTypeSet(upper == "TONE CTCSS" ? YaesuToneType::Ctcss : YaesuToneType::Dcs, mode);
  if (reportFeatureFailure(status, label)) return true;
  Serial.println(toneModeText(mode));
  speakToneMode(mode);
  return true;
}

static bool cmdSplittoneQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  const char* label = upper.c_str();
  bool on = false;
  if (reportFeatureFailure(splitToneQuery(on), label)) return true;
  Serial.println(splitToneText(on));
  speakSplitTone(on);
  return true;
}


static void speakRitStateAndOffset(bool on, int32_t offset) {
  if (!g_speechEnabled) return;
  speakTokenState("rit", on);
  if (offset == 0) return;
  playSilenceMs(60);
  if (offset > 0) {
    speakToken("plus");
    playSilenceMs(60);
  } else {
    speakToken("minus");
    playSilenceMs(60);
    offset = -offset;
  }
  speakNumber(String(offset));
  playSilenceMs(60);
  speakToken("hertz");
}

static void speakSignedStepValue(const String& label, int value) {
  if (!g_speechEnabled) return;
  speakLabel(label);
  if (value < 0) {
    speakToken("minus");
    playSilenceMs(60);
    value = -value;
  }
  speakNumber(String(value));
  playSilenceMs(60);
  speakToken("step");
}

// "<prefix><n>" with n an optional sign and digits, e.g. "RIT STEP -100".
bool parseStepArg(const String& line, const String& upper, const char* prefix, int32_t& stepOut) {
  if (!upper.startsWith(prefix)) return false;
  String arg = line.substring(strlen(prefix));
  arg.trim();
  const int first = (arg.startsWith("+") || arg.startsWith("-")) ? 1 : 0;
  if ((int)arg.length() <= first) return false;
  for (int i = first; i < (int)arg.length(); ++i) {
    if (!isDigit(arg[i])) return false;
  }
  stepOut = arg.toInt();
  return true;
}

// "<prefix><n>" with n a whole number lo..hi, e.g. "NBLEVEL 50".
bool parseRangedIntArg(const String& upper, const char* prefix, long lo, long hi, long& out) {
  if (!upper.startsWith(prefix)) return false;
  String arg = upper.substring(strlen(prefix));
  arg.trim();
  const long value = arg.toInt();
  if (!arg.length() || String(value) != arg || value < lo || value > hi) return false;
  out = value;
  return true;
}

// A number with at most one decimal ("3", "3.1", also "1:3.1" as a ratio), in tenths, within
// lo..hi tenths.
static bool parseRangedTenthsArg(const String& upper, const char* prefix, long lo, long hi, long& out) {
  if (!upper.startsWith(prefix)) return false;
  String arg = upper.substring(strlen(prefix));
  arg.trim();
  if (arg.startsWith("1:")) arg = arg.substring(2);
  const int point = arg.indexOf('.');
  const String whole = point < 0 ? arg : arg.substring(0, point);
  const String tenth = point < 0 ? String("0") : arg.substring(point + 1);
  const long w = whole.toInt();
  const long t = tenth.toInt();
  if (!whole.length() || String(w) != whole || tenth.length() != 1 || String(t) != tenth) return false;
  const long value = w * 10 + t;
  if (value < lo || value > hi) return false;
  out = value;
  return true;
}

static int32_t clampInt32(int32_t value, int32_t lo, int32_t hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

static void speakBandStackLabel(uint8_t reg) {
  if (!g_speechEnabled) return;
  speakLabel("b stack");
  playDigit((int)reg);
}

static void printAsciiReplyPayload(const AsciiReply& line, const char* prefix) {
  char value[AsciiReply::kCapacity + 1];
  if (!line.field(prefix ? strlen(prefix) : 0, value, sizeof(value))) value[0] = '\0';
  Serial.println(value);
}

static bool parseHexNybbleString(String s, uint8_t* out, size_t count) {
  s.replace(" ", "");
  s.replace("-", "");
  s.replace(":", "");
  s.trim();
  if (s.length() != (int)(count * 2)) return false;
  for (size_t i = 0; i < count; ++i) {
    if (!parseHexByteString(s.substring((int)(i * 2), (int)(i * 2 + 2)), out[i])) return false;
  }
  return true;
}

static bool parseTwoHexByteArgs(const String& input, uint8_t& firstOut, uint8_t& secondOut) {
  String s = input;
  s.trim();
  int sep = s.indexOf(' ');
  if (sep < 0) sep = s.indexOf(',');
  if (sep < 0) sep = s.indexOf('-');
  if (sep < 0) return false;
  String a = s.substring(0, sep);
  String b = s.substring(sep + 1);
  a.trim();
  b.trim();
  return parseHexByteString(a, firstOut) && parseHexByteString(b, secondOut);
}

static void printHexByte2(uint8_t b, Print& out = Serial) {
  if (b < 0x10) out.print('0');
  out.print(b, HEX);
}

static bool parseCivRawArgs(String args, uint8_t& cmdOut, uint8_t* payloadOut, size_t& payloadLenOut, size_t payloadMax) {
  args.trim();
  if (!args.length()) return false;
  payloadLenOut = 0;

  int sep = args.indexOf(' ');
  String cmdToken = sep < 0 ? args : args.substring(0, sep);
  cmdToken.trim();
  if (!parseHexByteString(cmdToken, cmdOut)) return false;
  if (sep < 0) return true;

  String rest = args.substring(sep + 1);
  rest.trim();
  while (rest.length()) {
    if (payloadLenOut >= payloadMax) return false;
    int next = rest.indexOf(' ');
    String token = next < 0 ? rest : rest.substring(0, next);
    token.trim();
    if (token.length()) {
      if (!parseHexByteString(token, payloadOut[payloadLenOut])) return false;
      ++payloadLenOut;
    }
    if (next < 0) break;
    rest = rest.substring(next + 1);
    rest.trim();
  }
  return true;
}

// Frames from any address but HamTRC's own (an echo) are shown, so a radio set to another CI-V
// address shows itself, e.g. in its transceive frames to 00.
static bool printCivRawTransaction(uint8_t cmd, const uint8_t* payload, size_t payloadLen, bool query,
                                   Print& out) {
  civFlushInput();
  civSend(cmd, payload, payloadLen);
  out.print(query ? "CIVRAW? TX: " : "CIVRAW TX: ");
  printHexByte2(cmd, out);
  for (size_t i = 0; i < payloadLen; ++i) {
    out.print(' ');
    printHexByte2(payload[i], out);
  }
  out.println();

  const uint32_t start = millis();
  bool any = false;
  uint8_t buf[kCivMaxFrame];
  while (millis() - start < 1000) {
    size_t n = civReadFrame(buf, sizeof(buf), 80);
    if (!n) continue;
    const std::optional<CivFrame> d = civDecode(buf, n);
    if (!d) continue;
    if (d->from == CIV_CTRL_ADDR) continue;
    any = true;
    out.print("CIVRAW RX: to=");
    printHexByte2(d->to, out);
    out.print(" from=");
    printHexByte2(d->from, out);
    out.print(" cmd=");
    printHexByte2(d->cmd, out);
    out.print(" payload=");
    if (!d->payloadLen) {
      out.print("(none)");
    } else {
      for (size_t i = 0; i < d->payloadLen; ++i) {
        if (i) out.print(' ');
        printHexByte2(d->payload[i], out);
      }
    }
    out.println();
  }
  if (!any) out.println("CIVRAW RX: no reply");
  return true;
}

// CIVRAW? <cmd> [data] and CIVRAW <cmd> [data]: one raw CI-V frame and what came back. On the
// console.
static bool handleCivRaw(const String& upper, Print& out) {
  if (!upper.startsWith("CIVRAW? ") && !upper.startsWith("CIVRAW ")) return false;
  uint8_t cmd = 0;
  uint8_t payload[32] = {0};
  size_t payloadLen = 0;
  const bool query = upper.startsWith("CIVRAW? ");
  const int prefixLen = query ? 8 : 7;
  if (currentProtocolType() != PROTO_CIV) {
    out.println("CIVRAW -> CI-V profile required");
    return true;
  }
  if (!parseCivRawArgs(upper.substring(prefixLen), cmd, payload, payloadLen, sizeof(payload))) {
    out.println(query ? "CIVRAW? -> use: CIVRAW? 14 0A" : "CIVRAW -> use: CIVRAW 14 0A 00 26");
    return true;
  }
  printCivRawTransaction(cmd, payload, payloadLen, query, out);
  return true;
}

// The longest console line taken; a longer one is dropped whole.
static constexpr size_t kConsoleMaxLineLength = 96;

// A console line being received.
static String s_consoleLine;
// The line grew too long: the rest of it is dropped up to its newline.
static bool s_consoleLineDiscarding = false;

String readLine() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (s_consoleLineDiscarding) {
        // Never run the end of a cut line: it could be a different command.
        s_consoleLineDiscarding = false;
        Serial.print("Line too long (max ");
        Serial.print((unsigned)kConsoleMaxLineLength);
        Serial.println(" characters), ignored");
        continue;
      }
      String r = s_consoleLine;
      s_consoleLine = "";
      r.trim();
      return r;
    }
    if (s_consoleLineDiscarding) continue;
    if (s_consoleLine.length() < kConsoleMaxLineLength) {
      s_consoleLine += c;
    } else {
      s_consoleLine = "";
      s_consoleLineDiscarding = true;
    }
  }
  return "";
}

String upperCopy(String s) {
  s.toUpperCase();
  return s;
}

static bool isFtdx10ConsoleProfile() {
  return currentRadioModel() == RadioModel::Ftdx10;
}

// No filter width over Yaesu ASCII CAT: MD carries only the mode, so FILWIDTH would just send
// back the mode it read, and a read-only one (DATA-U, FM-N, AM-N) would change.
static bool cmdYaesuAsciiBlockedFilwidth(const ConsoleInput&) {
  reportNotAvailable("FILWIDTH -> not available on Yaesu ASCII radios");
  return true;
}

static bool cmdFtdx10BlockedTransceive(const ConsoleInput&) {
  reportNotAvailable("TRANSCEIVE -> hidden on FTDX10 (no clean Yaesu path here)");
  return true;
}

static bool cmdFtdx10BlockedPbt1(const ConsoleInput&) {
  reportNotAvailable("PBT1 -> hidden on FTDX10 (use documented Yaesu CAT later)");
  return true;
}

static bool cmdFtdx10BlockedPbt2(const ConsoleInput&) {
  reportNotAvailable("PBT2 -> hidden on FTDX10 (use documented Yaesu CAT later)");
  return true;
}

static bool cmdFtdx10BlockedFilshape(const ConsoleInput&) {
  reportNotAvailable("FILSHAPE -> hidden on FTDX10 (use documented Yaesu CAT later)");
  return true;
}

static bool cmdFtdx10BlockedRit(const ConsoleInput&) {
  reportNotAvailable("RIT -> hidden on FTDX10 (no clean Yaesu path here)");
  return true;
}

static bool cmdFtdx10BlockedNotchWidth(const ConsoleInput&) {
  reportNotAvailable("NOTCH width -> hidden on FTDX10 (only clean ON/OFF path is exposed)");
  return true;
}

static bool parseConsoleModeToken(String token, uint8_t& modeOut) {
  token.trim();
  if (!token.length()) return false;

  if (token.length() == 1 && modeFromDigit(token[0], modeOut)) return true;

  String upper = upperCopy(token);
  if (upper == "LSB") { modeOut = 0x00; return true; }
  if (upper == "USB") { modeOut = 0x01; return true; }
  if (upper == "AM") { modeOut = 0x02; return true; }
  if (upper == "CW") { modeOut = 0x03; return true; }
  if (upper == "RTTY") { modeOut = 0x04; return true; }
  if (upper == "FM") { modeOut = 0x05; return true; }
  if (upper == "WFM") { modeOut = 0x06; return true; }
  if (upper == "CWR") { modeOut = 0x07; return true; }
  if (upper == "RTTY-R" || upper == "RTTYR") { modeOut = 0x08; return true; }
  if (upper == "DIGI" || upper == "DIG") { modeOut = 0x11; return true; }
  // PKT is packet where the profile has it, else DIGI as before.
  if (upper == "PKT") { modeOut = currentProfile().modes->pkt[0] ? 0x12 : 0x11; return true; }
  return false;
}

// HELP output goes through helpLine(): it prints a line when its section was asked for, or when
// the HELP search word is in it. A section title is printed before its first shown line.
static uint8_t s_helpWant = 0;
static String s_helpFind;
static uint8_t s_helpSection = 0;
static const char* s_helpTitle = nullptr;
static bool s_helpFound = false;

void helpHeading(HelpSection section, const char* title) {
  s_helpSection = section;
  s_helpTitle = title;
}

void helpLine(const char* text) {
  if (s_helpFind.length()) {
    if (upperCopy(String(text)).indexOf(s_helpFind) < 0) return;
  } else {
    if (!(s_helpWant & s_helpSection)) return;
    if (s_helpTitle) {
      Serial.println();
      Serial.print("  ");
      Serial.println(s_helpTitle);
      s_helpTitle = nullptr;
    }
  }
  s_helpFound = true;
  Serial.print("    ");
  Serial.println(text);
}

// AGC? and the speeds the radio can be set to.
static void printAgcHelp() {
  if (!currentProfile().caps.getAgc) return;
  String text = "AGC?";
  const char* separator = " | AGC ";
  for (const AgcMode mode : {AgcMode::Off, AgcMode::Fast, AgcMode::Mid, AgcMode::Slow, AgcMode::Auto}) {
    if (!agcCanSet(mode)) continue;
    text += separator;
    text += agcModeName(mode);
    separator = " | ";
  }
  helpLine(text.c_str());
}

// PREAMP and ATT over CAT, with the radio's levels and steps, and the auto notch.
static void printFrontEndHelp() {
  const RadioCapabilities& caps = currentProfile().caps;
  if (caps.getAutoNotch) {
    helpLine(!caps.setAutoNotch        ? "ANOTCH?  (auto notch)"
             : autoNotchLevelCount() ? "ANOTCH? | ANOTCH OFF | ON | 1 | 2 | TOGGLE  (auto notch)"
                                     : "ANOTCH? | ANOTCH OFF | ON | TOGGLE  (auto notch)");
  }
  if (caps.getAutoBeatCancel) {
    helpLine("BEATCANCEL? | BEATCANCEL OFF | ON | TOGGLE  (auto beat cancel; on switches the manual NOTCH off)");
  }
  if (caps.getPanelLock) helpLine("PANELLOCK? | PANELLOCK OFF | ON | TOGGLE  (the keys and controls too, not only the dial)");
  if (rfSqlKnobHas(RfSqlKnob::Auto)) {
    helpLine("KNOB? | KNOB AUTO | SQL | RFSQL | TOGGLE  (RF/SQL knob: by mode, squelch, RF gain and squelch)");
  } else if (rfSqlKnobHas(RfSqlKnob::RfGain)) {
    helpLine("KNOB? | KNOB RFGAIN | SQL | TOGGLE  (RF/SQL knob: RF gain or squelch)");
  }
  const uint8_t levels = preampLevels();
  if (levels) {
    const bool set = currentProfile().caps.setPreamp;
    helpLine(!set ? "PREAMP?" : levels == 1 ? "PREAMP? | PREAMP OFF | ON" : "PREAMP? | PREAMP OFF | 1 | 2");
  }
  const uint8_t steps = attSteps();
  if (!steps) return;
  String text = "ATT? | ATT OFF | ON";
  if (attStepDb(1)) {
    text = "ATT? | ATT OFF";
    for (uint8_t s = 1; s <= steps; ++s) {
      text += " | ";
      text += String((int)attStepDb(s));
    }
    text += "  (dB)";
  }
  helpLine(text.c_str());
}

// TONE, TONEDIR, CTCSS and RPT over CAT, as far as the profile has them.
static void printCatToneHelp() {
  if (currentProtocolType() == PROTO_YAESU_FT8X7) return;
  const RadioCapabilities& caps = currentProfile().caps;
  if (caps.getTone) {
    helpLine(!caps.setTone  ? "TONE?  (tone squelch)"
             : caps.setDcs ? "TONE? | TONE OFF | CTCSS | DCS  (tone squelch)"
                           : "TONE? | TONE OFF | CTCSS  (tone squelch)");
    helpLine(caps.setTone ? "TONEDIR? | TONEDIR NEXT  (BOTH or encode only TX)" : "TONEDIR?");
  }
  if (caps.getCtcss) helpLine(caps.setCtcss ? "CTCSS? | CTCSS <Hz>  (a standard tone)" : "CTCSS?");
  if (caps.getDcs) helpLine(caps.setDcs ? "DCS? | DCS <code>  (a standard code)" : "DCS?");
  if (caps.getRptShift) helpLine(caps.setRptShift ? "RPT? | RPT SIMPLEX | PLUS | MINUS  (repeater shift, FM)" : "RPT?");
}

// NRLEVEL, NBLEVEL and MONLEVEL on the ASCII radios, in their steps.
static void printSteppedLevelHelp() {
  for (const RxLevel level : {RxLevel::Nr, RxLevel::Nb, RxLevel::Monitor}) {
    uint16_t min = 0;
    uint16_t max = 0;
    if (!steppedLevelSetRange(level, min, max)) continue;
    const String name = rxLevelName(level);
    helpLine((name + "? | " + name + " <" + String((int)min) + ".." + String((int)max) + "> | " + name + " STEP <+-n>").c_str());
  }
}

// BK and KYR over CAT, as far as the profile has them.
static void printCwSwitchHelp() {
  const RadioCapabilities& caps = currentProfile().caps;
  if (currentProtocolType() == PROTO_YAESU_FT8X7) return;
  if (caps.getBreakIn) {
    if (breakInCanSet(BreakInMode::Full)) helpLine("BK? | BK OFF | ON | SEMI | FULL | TOGGLE  (CW break-in, ON is SEMI)");
    else if (breakInCanSet(BreakInMode::On)) helpLine("BK? | BK OFF | ON | TOGGLE  (CW break-in)");
    else helpLine("BK?  (CW break-in)");
  }
  if (caps.getKeyer) helpLine(caps.setKeyer ? "KYR? | KYR OFF | ON | TOGGLE  (CW keyer)" : "KYR?  (CW keyer)");
}

// CWSPEED, CWPITCH and CWDELAY over CAT, with the radio's ranges.
static void printCwLevelHelp() {
  if (currentProtocolType() == PROTO_YAESU_FT8X7) return;
  const RadioCapabilities& caps = currentProfile().caps;
  const struct {
    CwLevel level;
    const char* unit;
    bool has;
  } kLevels[] = {{CwLevel::Speed, "WPM", caps.getCwSpeed}, {CwLevel::Pitch, "Hz", caps.getCwPitch},
                 {CwLevel::Delay, "ms", caps.getCwDelay}};
  for (const auto& l : kLevels) {
    if (!l.has) continue;
    const char* name = cwLevelName(l.level);
    char line[96];
    uint16_t min = 0;
    uint16_t max = 0;
    if (l.level == CwLevel::Delay && cwDelayInDots() && cwLevelRange(l.level, min, max)) {
      snprintf(line, sizeof(line), "%s? | %s <%s..%s> | %s STEP <+-n>  (dots, STEP in tenths)", name, name,
               tenthsText(min).c_str(), tenthsText(max).c_str(), name);
    } else if (cwLevelRange(l.level, min, max)) {
      snprintf(line, sizeof(line), "%s? | %s <%u..%u> | %s STEP <+-n>  (%s%s)", name, name, (unsigned)min,
               (unsigned)max, name, l.unit, l.level == CwLevel::Delay && min == 0 ? ", 0 or FULL is full break-in" : "");
    } else {
      snprintf(line, sizeof(line), "%s?", name);
    }
    helpLine(line);
  }
  uint16_t min = 0;
  uint16_t max = 0;
  if (civSidetoneSupported()) {
    helpLine("SIDETONE? | SIDETONE <0..100> | SIDETONE STEP <+-n>  (CW sidetone level, %)");
  } else if (steppedLevelRange(RxLevel::Sidetone, min, max)) {
    char line[112];
    snprintf(line, sizeof(line), "SIDETONE? | SIDETONE <%u..%u> | SIDETONE STEP <+-n>  (CW sidetone level%s)",
             (unsigned)min, (unsigned)max,
             currentProtocolType() == PROTO_ELECRAFT_ASCII ? ", in CW only" : max == 9 ? ", 0 off" : "");
    helpLine(line);
  }
}

// RF power over CAT, with the radio's range.
static void printRfPowerHelp() {
  if (!currentProfile().caps.getRfPower || currentProtocolType() == PROTO_YAESU_FT8X7) return;
  uint16_t min = 0;
  uint16_t max = 0;
  if (!rfPowerRange(min, max)) {
    helpLine("RFPOWER?");
    return;
  }
  char line[48];
  snprintf(line, sizeof(line), "RFPOWER? | RFPOWER <%u..%u W>", (unsigned)min, (unsigned)max);
  helpLine(line);
}

// PROC, mic gain and VOX over CAT, as far as the profile has them, with the radio's ranges.
static void printTxSettingsHelp() {
  const RadioCapabilities& caps = currentProfile().caps;
  if (caps.getProc) {
    helpLine(caps.setProc ? "PROC? | PROC OFF | ON | TOGGLE  (speech processor)" : "PROC?  (speech processor)");
    helpLine(caps.setProc ? "PROCLEVEL? | PROCLEVEL <0..100> | PROCLEVEL STEP <+-n>" : "PROCLEVEL?");
  }
  if (caps.getMicGain) {
    helpLine(caps.setMicGain ? "MICGAIN? | MICGAIN <0..100> | MICGAIN STEP <+-n>" : "MICGAIN?");
  }
  if (!caps.getVox) return;
  char line[112];
  uint8_t gainLo = 0;
  uint8_t gainHi = 0;
  if (voxGainRange(gainLo, gainHi)) {
    helpLine("VOX? | VOX OFF | ON | TOGGLE");
    snprintf(line, sizeof(line), "VOXGAIN? | VOXGAIN <%u..%u> | VOXGAIN STEP <+-n>", (unsigned)gainLo, (unsigned)gainHi);
    helpLine(line);
  } else {
    helpLine("VOX? | VOXGAIN?");
  }
  uint16_t delayLo = 0;
  uint16_t delayHi = 0;
  if (voxDelayRange(delayLo, delayHi)) {
    snprintf(line, sizeof(line), "VOXDELAY? | VOXDELAY <%u..%u> | VOXDELAY STEP <+-n>  (ms, to the radio's nearest step)",
             (unsigned)delayLo, (unsigned)delayHi);
    helpLine(line);
  }
}

// The CAT settings the profile has: AGC, front end, RF gain, RF power, CW, tone, receive filter,
// ALC, PROC, mic gain, VOX.
static void printCatSettingsHelp() {
  printAgcHelp();
  printFrontEndHelp();
  printRfGainHelp();
  printRfPowerHelp();
  printCwSwitchHelp();
  printCwLevelHelp();
  printCatToneHelp();
  printRxFilterHelp();
  if (currentProfile().caps.getAlc) helpLine("ALC?  (while transmitting, percent of full scale)");
  printTxSettingsHelp();
}

static void printHelpIndex() {
  Serial.println("HELP GENERAL   bank, profile, speech, volume, frequency, mode");
  Serial.print("HELP RADIO     commands for ");
  Serial.println(currentProfile().name);
  Serial.println("HELP DIAG      raw CAT, CI-V and EEPROM diagnostics");
  Serial.println("HELP ALL       everything");
  Serial.println("HELP <word>    lines containing a word, e.g. HELP TONE");
}

void printHelp(const String& topicArg) {
  String topic = upperCopy(topicArg);
  topic.trim();
  if (topic.length() == 0) {
    printHelpIndex();
    return;
  }
  s_helpFind = "";
  if (topic == "GENERAL") s_helpWant = HELP_GENERAL;
  else if (topic == "RADIO") s_helpWant = HELP_RADIO;
  else if (topic == "DIAG") s_helpWant = HELP_DIAG;
  else if (topic == "ALL") s_helpWant = HELP_GENERAL | HELP_RADIO | HELP_DIAG;
  else {
    s_helpWant = 0;
    s_helpFind = topic;
  }
  s_helpFound = false;

  const bool ftdx10 = isFtdx10ConsoleProfile();
  const bool ft8x7 = currentProtocolType() == PROTO_YAESU_FT8X7;
  const bool ft817 = ft8x7 && currentIsFt817Family();
  const bool ft857Family = ft8x7 && currentIsFt857Family();
  const bool ft847 = currentProtocolType() == PROTO_YAESU_FT847;
  const bool otherRadio = !ftdx10 && !ft8x7 && !ft847;

  helpHeading(HELP_GENERAL, "General (case-insensitive):");
  helpLine("AK?");
  helpLine("BANK? | BANK <1..9> | NEXT | PREV");
  helpLine("BAUD? | BAUD <rate>");
  helpLine("EXPERIMENTAL? | EXPERIMENTAL ON | OFF | TOGGLE  (all caps on for testing, not saved)");
  helpLine("FB? | FB <kHz> | FBMHZ <MHz>");
  helpLine("FREQ? | FREQ <kHz> | FREQMHZ <MHz>");
  helpLine("FR? | FR0");
  helpLine("FT? | FT A | FT B");
  helpLine("HELP | HELP GENERAL | RADIO | DIAG | ALL | <word>");
  helpLine("ID? | IF? | OM?");
  helpLine("LFREQ");
  helpLine("LISTVOICES");
  helpLine("MODE? | MODE <n|name> | MODE LIST");
  helpLine("PROFILE? | PROFILE <slot> | NEXT | PREV  (SLOTS? lists them)");
  helpLine("PROFILE RESET [ALL]  (saved baud and CI-V address back to the defaults)");
  helpLine("QUIET? | QUIET OFF | ON");
  helpLine("PAVOLT? | PAVOLT <1.0..15.0>  (QMX profile: Max. PA voltage, which sets the output power; the set writes it to the QMX's memory)");
  helpLine("ROUND [<Hz>]  (round the frequency, default 500 Hz)");
  helpLine("RX | TX");
  helpLine("SAY <digits>");
  helpLine("SLOTS?");
  helpLine("SPEECH? | SPEECH OFF | ON");
  helpLine("SPEED? | SPEED SLOW | NORMAL | FAST");
  helpLine("STATUS?");
  helpLine("SWT <nn> | SWH <nn>");
  helpLine("TEST");
  helpLine("TUNINGSPEECH? | TUNINGSPEECH OFF | ON | TOGGLE");
  helpLine("VERBOSE? | VERBOSE OFF | ON | TOGGLE");
  helpLine("VOICE <name>");
  helpLine("VOLUME? | VOLUME <1..9> | VOLUME STEP <+-n>");

  if (otherRadio) {
    const bool civ = currentProtocolType() == PROTO_CIV;
    helpHeading(HELP_RADIO, "IC-7300 / CI-V extensions:");
    helpLine("CIVADDR? | CIVADDR <hex>");
    if (!civ) printSteppedLevelHelp();
    if (civ) helpLine("NBLEVEL? | NBLEVEL <0..100> | NBLEVEL STEP <+-n>");
    helpLine("NB? | NB OFF | ON | TOGGLE");
    helpLine("FILSHAPE? | FILSHAPE SHARP | SOFT | TOGGLE");
    helpLine("FILWIDTH? | FILWIDTH <1..3> | NEXT | PREV");
    helpLine("LOCK? | LOCK OFF | ON | TOGGLE");
    helpLine("MONITOR? | MONITOR OFF | ON | TOGGLE");
    if (civ) helpLine("MONLEVEL? | MONLEVEL <0..100> | MONLEVEL STEP <+-n>");
    helpLine(civ ? "NOTCH? | NOTCH OFF | ON | TOGGLE | MID | NAR | WIDE" : "NOTCH? | NOTCH OFF | ON | TOGGLE");
    if (civ) helpLine("NRLEVEL? | NRLEVEL <0..100> | NRLEVEL STEP <+-n>");
    helpLine("NR? | NR OFF | ON | TOGGLE");
    helpLine("PBT1? | PBT1 <-128..127> | CENTER | STEP <+-n>");
    helpLine("PBT2? | PBT2 <-128..127> | CENTER | STEP <+-n>");
    printCatSettingsHelp();
    helpLine("RIT? | RIT <Hz> | RIT STEP <+-Hz> | RIT OFF | ON | TOGGLE");
    helpLine("RXTX?");
    helpLine("SPLIT? | SPLIT OFF | ON | TOGGLE");
    helpLine("TUNE");
    helpLine("TRANSCEIVE? | TRANSCEIVE OFF | ON | TOGGLE");
    helpLine("TUNER? | TUNER OFF | ON | TOGGLE");
    helpLine("TXFREQ?");
    helpLine("VFO A | B");
    helpLine("MAIN? | MAIN <kHz> | MAIN MODE? | MAIN MODE <n>");
    helpLine("SUB? | SUB <kHz> | SUB MODE? | SUB MODE <n>");
    helpLine("VFOA? | VFOA <kHz> | VFOA MODE? | VFOA MODE <n>");
    helpLine("VFOB? | VFOB <kHz> | VFOB MODE? | VFOB MODE <n>");
    helpHeading(HELP_RADIO, "ASCII / Yaesu extensions:");
    helpLine("VOL? | SQL?");
    helpLine("PS? | PS OFF | ON");
    helpLine("PTT OFF | ON");
    helpLine("SM?");
    helpLine("SWR?");
    helpLine("VFO TOGGLE | A | B");
    helpLine("YPOWER OFF | ON");
  } else if (ft847) {
    printFt847ConsoleHelp();
  } else if (ft8x7) {
    helpHeading(HELP_RADIO, "Yaesu FT8x7:");
    helpLine("RXTX?");
    helpLine("SPLIT? | SPLIT OFF | ON | TOGGLE");
    helpLine("PTT OFF | ON");
    helpLine("SM?");
    helpLine("SWR?");
    helpLine("RIT OFFSET <8 hex digits>");
    if (ft817 || ft857Family) helpLine("IFSHIFT?  (IF shift on or off, which CAT cannot switch; not spoken)");
    if (ft817 || ft857Family) helpLine("RIT? | RIT OFF | ON | TOGGLE");
    helpLine("CTCSS? | CTCSS <Hz>");
    helpLine("DCS? | DCS <code>");
    helpLine(ft857Family ? "TONE? | TONE OFF | CTCSS | DCS  (read from the radio)"
                         : "TONE? | TONE OFF | CTCSS | DCS  (TONE? says the mode last set)");
    helpLine(currentProfile().caps.setToneDecodeOnly
                 ? "TONEDIR? | TONEDIR NEXT  (BOTH, encode only TX, decode only RX in turn)"
                 : "TONEDIR? | TONEDIR NEXT  (BOTH or encode only TX)");
    if (ft857Family) helpLine("SPLITTONE?  (menu 79 of the current band, read only)");
    helpLine("PS? | PS OFF | ON");
    if (ft817 || ft857Family) helpLine("VFO SYNC A | B  (set the tracked VFO)");
    if (ft817) {
      helpLine("VOL? | SQL?");
      helpLine("VFO TOGGLE | A | B");
      helpLine("VFO A=B  (copy the active VFO to the other)");
      helpLine("YPOWER OFF | ON");
    } else if (ft857Family) {
      helpLine("VFO TOGGLE  (raw)");
    }
    helpLine("ALC? | MOD?");
    helpLine(ft817 ? "AGC? | BK? | KYR? | ANT?  (radio settings)"
                   : "AGC? | IPO? | ATT? | DBF? | BK? | KYR?  (radio settings)");
    helpLine("AGC AUTO | FAST | SLOW | OFF  (experimental: writes it to the EEPROM)");
    if (!ft817) helpLine("DBF ON | OFF | TOGGLE  (experimental: DSP bandpass filter, writes it to the EEPROM)");
    helpLine("BK | KYR ON | OFF | TOGGLE  (experimental: break-in and keyer, write them to the EEPROM)");
    if (ft817) helpLine("ANT FRONT | REAR | TOGGLE  (experimental: menu 07 jack of the current band group)");
    helpLine(ft817 ? "KNOB? | KNOB SQL | RFGAIN | TOGGLE  (RF/SQL knob, menu 45; setting it is experimental)"
                   : "KNOB? | KNOB SQL | RFGAIN | TOGGLE  (RF/SQL knob, menu 80; setting it is experimental)");
    helpLine("AMFMDIAL? | AMFMDIAL ON | OFF | TOGGLE  (main dial in AM and FM, menu 04; setting it is experimental)");
    helpLine(ft817 ? "CWSPEED? | CWPITCH? | CWDELAY? | CWWEIGHT? | SIDETONE? | KEYREV?  (CW menus)"
                   : "CWSPEED? | CWPITCH? | CWDELAY? | CWWEIGHT? | SIDETONE? | QSK? | KEYREV? | CWAUTO? | PADDLE? | CWBFO?  (CW menus 22..32)");
    helpLine(ft817 ? "CWSPEED <4..60> | CWPITCH <300..1000> | CWWEIGHT <2.5..4.5> | SIDETONE <0..100>  (experimental: CW menus, to the nearest step)"
                   : "CWSPEED <4..60> | CWPITCH <400..800> | CWWEIGHT <2.5..4.5> | SIDETONE <0..100>  (experimental: CW menus, to the nearest step)");
    helpLine(ft817 ? "CWDELAY <10..2500>  (experimental: ms, 10 ms steps)"
                   : "CWDELAY FULL | <30..3000> | QSK <10..30>  (experimental: ms, 10 and 5 ms steps)");
    helpLine(ft817 ? "CWSPEED | CWPITCH | CWDELAY | CWWEIGHT | SIDETONE STEP <+-n>  (experimental: menu steps)"
                   : "CWSPEED | CWPITCH | CWDELAY | CWWEIGHT | SIDETONE | QSK STEP <+-n>  (experimental: menu steps)");
    helpLine(ft817 ? "KEYREV ON | OFF | TOGGLE  (experimental: dot and dash swapped)"
                   : "KEYREV | CWAUTO ON | OFF | TOGGLE  (experimental: menus 25 and 22)");
    if (!ft817) helpLine("PADDLE ELEKEY | MICKEY | TOGGLE | CWBFO USB | LSB | AUTO  (experimental: menus 26 and 23)");
    helpLine(ft817 ? "NB?" : "NR? | NB? | NOTCH?");
    helpLine(ft817 ? "NB OFF | ON | TOGGLE  (experimental: writes it to the EEPROM)"
                   : "NR | NB | NOTCH (auto notch) OFF | ON | TOGGLE  (experimental: writes them to the EEPROM)");
    if (!ft817) {
      helpLine("NRLEVEL? | NBLEVEL? | BPF? | MICEQ?  (DSP menu settings)");
      helpLine("NRLEVEL <1..16> | NBLEVEL <0..100> | NRLEVEL STEP | NBLEVEL STEP <+-n>  (experimental: menus 49 and 63)");
      helpLine("BPF 60 | 120 | 240 | BPF STEP <+-n>  (experimental: DSP bandpass width in Hz, menu 45; STEP moves by whole widths)");
      printRxFilterHelp();
      helpLine("MICEQ OFF | LPF | HPF | BOTH  (experimental: TX equalizer, menu 48)");
      helpLine("PROC? | PROCLEVEL?  (speech processor and menu 74)");
      helpLine("PROC ON | OFF | TOGGLE | PROCLEVEL <0..100> | PROCLEVEL STEP <+-n>  (experimental: writes them to the EEPROM)");
    }
    helpLine(ft817 ? "MICGAIN?  (mic gain of the mode: SSB, AM, FM, DIG or PKT menu)"
                   : "MICGAIN?  (mic gain of the mode: SSB, AM, FM or DIG menu)");
    helpLine("MICGAIN <0..100> | MICGAIN STEP <+-n>  (experimental: the mode's mic gain, writes it to the EEPROM)");
    helpLine(ft817 ? "VOX? | VOXGAIN? | VOXDELAY?  (VOX, menus 51 and 50)"
                   : "VOX? | VOXGAIN? | VOXDELAY?  (VOX, menus 88 and 87)");
    helpLine("VOX ON | OFF | TOGGLE | VOXGAIN <1..100> | VOXGAIN STEP <+-n>  (experimental: writes them to the EEPROM)");
    helpLine(ft817 ? "VOXDELAY <100..2500> | VOXDELAY STEP <+-n>  (experimental: ms, 100 ms steps)"
                   : "VOXDELAY <100..3000> | VOXDELAY STEP <+-n>  (experimental: ms, 100 ms steps)");
    helpLine(ft817 ? "RFPOWER?  (the TX power level, and its watts on an external supply)" : "RFPOWER?  (menu 75 power of the current band)");
    helpLine(ft817 ? "RFPOWER HIGH | L3 | L2 | L1  (experimental: writes it to the EEPROM)"
                   : "RFPOWER <W>  (experimental: menu 75 of the current band, HF and 6 m 5..100, VHF 5..50, UHF 2..20)");
    helpLine("MENU? | ROW?  (menu item and soft key row, saved when the radio's menu is exited)");
    helpLine("MENU <n> | ROW <n>  (experimental: writes them to the EEPROM, from 1)");
  } else {
    helpHeading(HELP_RADIO, "FTDX10:");
    helpLine("LOCK? | LOCK OFF | ON | TOGGLE");
    helpLine("MONITOR? | MONITOR OFF | ON | TOGGLE");
    helpLine("NB? | NB OFF | ON | TOGGLE");
    helpLine("NOTCH? | NOTCH OFF | ON | TOGGLE");
    helpLine("NR? | NR OFF | ON | TOGGLE");
    printSteppedLevelHelp();
    printCatSettingsHelp();
    helpLine("RXTX?");
    helpLine("SPLIT? | SPLIT OFF | ON | TOGGLE");
    helpLine("TUNE");
    helpLine("TUNER? | TUNER OFF | ON | TOGGLE");
    helpLine("TXFREQ?");
    helpLine("VFO A | B");
    helpLine("VFOA? | VFOA <kHz> | VFOA MODE? | VFOA MODE <n>");
    helpLine("VFOB? | VFOB <kHz> | VFOB MODE? | VFOB MODE <n>");
    helpLine("PS? | PS OFF | ON");
    helpLine("SM?");
    helpLine("SWR?");
  }

  helpHeading(HELP_DIAG, "Diagnostics:");
  if (!ftdx10) helpLine("BSTACK <1..3> | BSTACK? <1..3>  (hamTRC internal)");
  helpLine("USB?  (USB host and the radio on the native USB socket; also on the UART socket, as are SM? and, for the QMX, PO?, SWR? and PAVOLT)");
  helpLine("VNA? | VNA <shell command> | VNASCAN | VNAREGION? | VNAREGION 1|2|3  (NanoVNA profile)");
  if (ft847) {
    printFt847ConsoleDiagHelp();
  } else if (otherRadio || ft8x7) {
    if (ft8x7) helpLine("AGC <hex byte>  (raw CAT AGC mode byte)");
    helpLine("CIVRAW | CIVRAW? <cmd hex> [payload hex bytes]");
    if (otherRadio) helpLine("LOCKDOC OFF | ON");
    helpLine("YALL?");
    helpLine("YDCS <hex>");
    helpLine("YRPT MINUS | PLUS | SIMPLEX");
    helpLine("YRPTSHIFT <MHz>");
    helpLine("YLOCKRAW OFF | ON");
    helpLine("YMODEBYTE?");
    if (otherRadio || ft817) helpLine("YFMCTX?");
    helpLine("YSETMODE | YSETMODEQ <hex byte>  (YSETMODEQ: quiet write, then wait)");
    helpLine("YRXSTATUS? | YTXSTATUS? | YSTATUS? | YVAR?");
    helpLine("YTRACE OFF | ON");
    helpLine("YTMODE <name|hex>");
    helpLine("YTONE <hex>");
    helpLine("YCAT | YCAT? <10 hex digits>");
    helpLine("YCAT1? <hex byte>");
    if (ft8x7) {
      helpLine("YEEPROM? <start hex> [count 1..32]  (read only; not while operating the radio)");
      helpLine("YEEPROM! <addr hex> <byte hex> <byte hex> [FORCE]  (CAUTION: writes addr and addr+1; below 0066 only with FORCE)");
      helpLine("YSETTINGS?  (settings read from the EEPROM)");
    }
    helpLine("YSCAN1 <start hex> <end hex>");
    helpLine("YSNIFF <ms>");
  }

  if (!s_helpFound) {
    if (s_helpFind.length()) {
      Serial.print("HELP: no command contains ");
      Serial.println(s_helpFind);
    } else {
      Serial.print("HELP: no commands in this topic for ");
      Serial.println(currentProfile().name);
    }
  }
  s_helpFind = "";
  s_helpTitle = nullptr;
}

static bool cmdHelp(const ConsoleInput&) {
  printHelp("");
  return true;
}

static bool cmdHelpArg(const ConsoleInput& in) {
  const String& upper = in.upper;
  printHelp(upper.substring(5));
  return true;
}

static bool cmdStatusQuery(const ConsoleInput&) {
  printStatusSummary();
  return true;
}

static bool cmdModeList(const ConsoleInput&) {
  printModeList();
  return true;
}

static bool cmdCivraw(const ConsoleInput& in) { return handleCivRaw(in.upper, Serial); }

static bool cmdExperimentalQuery(const ConsoleInput&) {
  Serial.print("EXPERIMENTAL ");
  Serial.println(g_experimentalCaps ? "ON" : "OFF");
  speakExperimentalState();
  return true;
}

static bool cmdQuietQuery(const ConsoleInput&) {
  Serial.print("QUIET ");
  Serial.println(g_quiet ? "ON" : "OFF");
  return true;
}

static bool cmdSpeechQuery(const ConsoleInput&) {
  Serial.print("SPEECH ");
  Serial.println(g_speechEnabled ? "ON" : "OFF");
  return true;
}

static bool cmdBankQuery(const ConsoleInput&) {
  Serial.print("BANK ");
  Serial.println((int)uiGetBank());
  if (g_speechEnabled) speakBankNumber();
  return true;
}

static bool cmdProfileQuery(const ConsoleInput&) {
  printActiveProfileDetails();
  return true;
}

static bool cmdSlotsQuery(const ConsoleInput&) {
  printProfileSlots();
  return true;
}

static bool cmdListvoices(const ConsoleInput&) {
  listVoices();
  return true;
}

static bool cmdTuningspeechQuery(const ConsoleInput&) {
  Serial.print("TUNINGSPEECH ");
  Serial.println(g_tuningSpeakEnabled ? "ON" : "OFF");
  speakTuningSpeechState();
  return true;
}

static bool cmdVerboseQuery(const ConsoleInput&) {
  Serial.print("VERBOSE ");
  Serial.println(g_verboseSpeech ? "ON" : "OFF");
  speakVerboseState();
  return true;
}

static bool cmdVolumeQuery(const ConsoleInput&) {
  Serial.print("VOLUME ");
  Serial.println((int)g_volumeLevel);
  if (g_speechEnabled) speakVolumeLevel(g_volumeLevel);
  return true;
}

static bool cmdSpeedQuery(const ConsoleInput&) {
  Serial.print("SPEED ");
  Serial.println(speechSpeedName(g_speechSpeed));
  speakSpeechSpeed();
  return true;
}


static void printConnectionSettings(const char* prefix) {
  const ConnectionProfile& link = currentConnectionProfile();
  Serial.print(prefix);
  Serial.print("BAUD ");
  Serial.print((unsigned long)link.baud);
  if (currentProtocolType() == PROTO_CIV) {
    char hex[3] = "";
    formatHexByte(link.civAddr, hex, sizeof(hex));
    Serial.print(" CIVADDR ");
    Serial.print(hex);
  }
  Serial.println();
}

static bool cmdProfileReset(const ConsoleInput&) {
  resetCurrentConnection();
  printConnectionSettings("OK PROFILE RESET  ");
  speakProfileReset();
  return true;
}

static bool cmdProfileResetAll(const ConsoleInput&) {
  resetAllConnections();
  printConnectionSettings("OK PROFILE RESET ALL  active: ");
  speakProfileReset();
  return true;
}

static bool cmdProfileNext(const ConsoleInput&) {
  uint8_t next = adjacentProfileSlot(g_profileId, 1);
  applyProfile(next);
  Serial.print("OK PROFILE ");
  Serial.println((int)next);
  speakCurrentProfile();
  return true;
}

static bool cmdProfilePrev(const ConsoleInput&) {
  uint8_t prev = adjacentProfileSlot(g_profileId, -1);
  applyProfile(prev);
  Serial.print("OK PROFILE ");
  Serial.println((int)prev);
  speakCurrentProfile();
  return true;
}

static bool cmdProfileArg(const ConsoleInput& in) {
  const String& line = in.line;
  int slot = line.substring(8).toInt();
  if (slot < 1 || slot > 255 || !profileForSlot((uint8_t)slot)) {
    Serial.println("PROFILE -> invalid or empty slot");
    speakError();
    return true;
  }
  applyProfile((uint8_t)slot);
  Serial.print("OK PROFILE ");
  Serial.println(slot);
  speakCurrentProfile();
  return true;
}

static bool cmdBstackQueryArg(const ConsoleInput& in) {
  const String& line = in.line;
  if (isFtdx10ConsoleProfile()) {
    reportNotAvailable("BSTACK? -> hidden on FTDX10 (hamTRC internal, not Yaesu CAT)");
    return true;
  }
  // Before the frequency is read, which would make this an error.
  if (!protocolSupportsBandStack()) { reportNotAvailable("BSTACK? -> not available"); return true; }
  int reg = line.substring(8).toInt();
  uint64_t hz = 0;
  uint8_t bandCode = 0;
  BandStackEntry entry;
  if (reg < 1 || reg > 3) { Serial.println("BSTACK? -> invalid register (use 1..3)"); return true; }
  if (!queryFrequency(hz, kCatReplyTimeoutMs) || !bandCodeFromFrequency(hz, bandCode)) { reportCommandFailure("BSTACK?", "no current band"); return true; }
  if (!queryBandStackEntry(bandCode, (uint8_t)reg, entry, kCatReplyTimeoutMs)) { reportCommandFailure("BSTACK?", "no reply"); return true; }
  Serial.print("BSTACK ");
  Serial.print(bandLabelForCode(entry.bandCode));
  Serial.print("M REG");
  Serial.print((int)entry.registerCode);
  Serial.print(": ");
  Serial.print(hzToMHzString3(entry.freqHz));
  Serial.print(" MHz ");
  Serial.print(modeToString(entry.mode));
  Serial.print(" FIL");
  Serial.println((int)entry.filter);
  if (g_speechEnabled) {
    speakBandStackLabel((uint8_t)reg);
    playSilenceMs(60);
    speakDigitsAndPoint(hzToMHzString3(entry.freqHz));
    speakModeName(entry.mode);
  }
  return true;
}

static bool cmdBstackArg(const ConsoleInput& in) {
  const String& line = in.line;
  if (isFtdx10ConsoleProfile()) {
    reportNotAvailable("BSTACK -> hidden on FTDX10 (hamTRC internal, not Yaesu CAT)");
    return true;
  }
  if (!protocolSupportsBandStack()) { reportNotAvailable("BSTACK -> not available"); return true; }
  int reg = line.substring(7).toInt();
  uint64_t hz = 0;
  uint8_t bandCode = 0;
  BandStackEntry entry;
  if (reg < 1 || reg > 3) { Serial.println("BSTACK -> invalid register (use 1..3)"); return true; }
  if (!queryFrequency(hz, kCatReplyTimeoutMs) || !bandCodeFromFrequency(hz, bandCode)) { reportCommandFailure("BSTACK", "no current band"); return true; }
  if (!queryBandStackEntry(bandCode, (uint8_t)reg, entry, kCatReplyTimeoutMs)) { reportCommandFailure("BSTACK", "no reply"); return true; }
  if (!applyFrequencyAndTrack(entry.freqHz, true) || !applyModeAndTrack(entry.mode, entry.filter)) { reportCommandFailure("BSTACK", "failed"); return true; }
  Serial.print("BSTACK ");
  Serial.print(bandLabelForCode(entry.bandCode));
  Serial.print("M REG");
  Serial.print((int)entry.registerCode);
  Serial.print(": ");
  Serial.print(hzToMHzString3(entry.freqHz));
  Serial.print(" MHz ");
  Serial.print(modeToString(entry.mode));
  Serial.print(" FIL");
  Serial.println((int)entry.filter);
  if (g_speechEnabled) {
    speakBandStackLabel((uint8_t)reg);
    playSilenceMs(60);
    speakDigitsAndPoint(hzToMHzString3(entry.freqHz));
    speakModeName(entry.mode);
  }
  return true;
}


static void printCivAddress(const char* prefix, uint8_t addr) {
  char hex[3] = "";
  formatHexByte(addr, hex, sizeof(hex));
  Serial.print(prefix);
  Serial.println(hex);
}

// Baud and CI-V address of the current profile, saved for its slot.
static bool handleConsoleConnectionCommands(const String& line, const String& upper) {
  const bool civAddrCmd = upper == "CIVADDR?" || upper.startsWith("CIVADDR ");
  const bool baudCmd = upper == "BAUD?" || upper.startsWith("BAUD ");
  if (!civAddrCmd && !baudCmd) return false;
  if (civAddrCmd && currentProtocolType() != PROTO_CIV) {
    reportNotAvailable("CIVADDR -> CI-V profile required");
    return true;
  }
  const ConnectionProfile& p = currentConnectionProfile();
  if (upper == "CIVADDR?") {
    printCivAddress("CIVADDR ", p.civAddr);
    speakCivAddressValue(p.civAddr, false);
    return true;
  }
  if (civAddrCmd) {
    String arg = line.substring(8);
    arg.trim();
    uint8_t addr = 0;
    if (!parseHexByteString(arg, addr)) {
      Serial.println("CIVADDR -> use a hex byte, e.g. CIVADDR 94");
      return true;
    }
    if (!setCurrentCivAddress(addr)) {
      Serial.println("CIVADDR -> 00, E0 and FC..FF are reserved");
      return true;
    }
    printCivAddress("OK CIVADDR ", addr);
    speakCivAddressValue(addr, true);
    return true;
  }
  if (upper == "BAUD?") {
    Serial.print("BAUD ");
    Serial.println((unsigned long)p.baud);
    speakBaudValue(p.baud, false);
    return true;
  }
  const uint32_t baud = (uint32_t)line.substring(5).toInt();
  if (!setCurrentBaud(baud)) {
    const BaudRates& bauds = currentProfile().link.bauds;
    Serial.print("BAUD -> invalid (use");
    for (uint8_t i = 0; i < bauds.count; ++i) {
      Serial.print(i ? ", " : " ");
      Serial.print((unsigned long)bauds.rates[i]);
    }
    Serial.println(")");
    return true;
  }
  Serial.print("OK BAUD ");
  Serial.println((unsigned long)baud);
  speakBaudValue(baud, true);
  return true;
}

static bool cmdExperimentalSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  if (upper == "EXPERIMENTAL TOGGLE") setExperimentalCaps(!g_experimentalCaps);
  else setExperimentalCaps(upper == "EXPERIMENTAL ON");
  Serial.println(g_experimentalCaps ? "OK EXPERIMENTAL ON  (all caps on until OFF or restart)" : "OK EXPERIMENTAL OFF");
  speakExperimentalState();
  return true;
}

static bool cmdQuietOn(const ConsoleInput&) {
  g_quiet = true;
  Serial.println("OK QUIET ON");
  return true;
}

static bool cmdQuietOff(const ConsoleInput&) {
  g_quiet = false;
  Serial.println("OK QUIET OFF");
  return true;
}

static bool cmdSpeechOn(const ConsoleInput&) {
  g_speechEnabled = true;
  Serial.println("OK SPEECH ON");
  return true;
}

static bool cmdSpeechOff(const ConsoleInput&) {
  g_speechEnabled = false;
  Serial.println("OK SPEECH OFF");
  return true;
}

static bool cmdTuningspeechOn(const ConsoleInput&) {
  setTuningSpeechEnabled(true);
  Serial.println("OK TUNINGSPEECH ON");
  speakTuningSpeechState();
  return true;
}

static bool cmdTuningspeechOff(const ConsoleInput&) {
  setTuningSpeechEnabled(false);
  Serial.println("OK TUNINGSPEECH OFF");
  speakTuningSpeechState();
  return true;
}

static bool cmdTuningspeechToggle(const ConsoleInput&) {
  setTuningSpeechEnabled(!g_tuningSpeakEnabled);
  Serial.println(g_tuningSpeakEnabled ? "OK TUNINGSPEECH ON" : "OK TUNINGSPEECH OFF");
  speakTuningSpeechState();
  return true;
}

static bool cmdVerboseSet(const ConsoleInput& in) {
  const String& upper = in.upper;
  if (upper == "VERBOSE TOGGLE") setVerboseSpeech(!g_verboseSpeech);
  else setVerboseSpeech(upper == "VERBOSE ON");
  Serial.println(g_verboseSpeech ? "OK VERBOSE ON" : "OK VERBOSE OFF");
  speakVerboseState();
  return true;
}

static bool cmdSpeedArg(const ConsoleInput& in) {
  const String& upper = in.upper;
  SpeechSpeed speed;
  if (!parseSpeechSpeed(upper.substring(6), speed)) {
    Serial.println("SPEED -> invalid (use SLOW, NORMAL or FAST)");
    speakError();
    return true;
  }
  applySpeechSpeed(speed);
  saveSpeechSpeedToNvs((uint8_t)speed);
  Serial.print("OK SPEED ");
  Serial.println(speechSpeedName(speed));
  speakSpeechSpeed();
  speakValueOk();
  return true;
}

static bool cmdVolumeStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  if (!parseStepArg(line, upper, "VOLUME STEP ", step)) {
    Serial.println("VOLUME STEP -> use a signed step, e.g. VOLUME STEP -1");
    return true;
  }
  const uint8_t lvl = (uint8_t)clampInt32((int32_t)g_volumeLevel + step, 1, 9);
  applyVolumeLevel(lvl);
  saveVolumeToNvs(lvl);
  Serial.print("OK VOLUME ");
  Serial.println((int)lvl);
  if (g_speechEnabled) {
    speakVolumeLevel(lvl);
    speakValueOk();
  }
  return true;
}

static bool cmdVolumeArg(const ConsoleInput& in) {
  const String& line = in.line;
  int lvl = line.substring(7).toInt();
  if (lvl < 1 || lvl > 9) {
    Serial.println("VOLUME -> invalid (use 1..9)");
    speakError();
    return true;
  }
  applyVolumeLevel((uint8_t)lvl);
  saveVolumeToNvs((uint8_t)lvl);
  Serial.print("OK VOLUME ");
  Serial.println(lvl);
  if (g_speechEnabled) {
    speakVolumeLevel((uint8_t)lvl);
    speakValueOk();
  }
  return true;
}

static bool cmdVoiceArg(const ConsoleInput& in) {
  const String& line = in.line;
  playNamedVoice(line.substring(6));
  return true;
}

static bool cmdTest(const ConsoleInput&) {
  voiceTest();
  return true;
}

static bool cmdSayArg(const ConsoleInput& in) {
  const String& line = in.line;
  if (g_speechEnabled) speakDigitsAndPoint(line.substring(4));
  return true;
}


// SWR? on every radio: "SWR: 1.5  (raw 48)", the raw answer kept for tuning a radio's scale.
// Returns the SWR as spoken, "1.5".
static String printSwr(int32_t raw, bool highSwr) {
  const uint16_t tenths = swrTenthsFromRaw(currentProfile().swrScale, raw);
  const String swr = String(tenths / 10) + "." + String(tenths % 10);
  Serial.print("SWR: ");
  Serial.print(swr);
  Serial.print("  (raw ");
  Serial.print(raw);
  Serial.println(highSwr ? ", HIGH SWR)" : ")");
  return swr;
}

// ALC? and MOD?: a 0..15 meter of 0xBD. Said with meterToken, printed only without it.
static void reportFt8x7BdMeter(const char* command, const char* label, uint8_t YaesuTxMeters::*meter,
                               const char* meterToken) {
  YaesuTxMeters meters;
  if (!yaesuCatQueryTxMeters(meters, true, kCatReplyTimeoutMs)) {
    reportCommandFailure(command, "no reply");
    return;
  }
  if (!meters.transmitting) {
    if (meterToken) {
      reportTxMeterInReceive(label, meterToken);
      return;
    }
    Serial.print(label);
    Serial.println(": TX only (not transmitting)");
    return;
  }
  Serial.print(label);
  Serial.print(": ");
  Serial.print(meters.*meter);
  Serial.println(" of 15");
  if (g_speechEnabled && meterToken) {
    speakLabel(meterToken);
    speakDigitsAndPoint(String(meters.*meter));
  }
}

static void speakFt8x7HighSwr() {
  speakToken("swr");
  playSilenceMs(60);
  speakToken("high");
}

static bool handleConsoleFt8x7Meters(const String& upper) {
  if (upper == "PO?") {
    if (!currentProfile().caps.getPower) { reportNotAvailable("PO? -> not enabled in this profile"); return true; }
    YaesuTxMeters meters;
    if (!yaesuCatQueryTxMeters(meters, false, kCatReplyTimeoutMs)) { reportCommandFailure("PO?", "no reply"); return true; }
    if (!meters.transmitting) { reportTxMeterInReceive("PO", "power"); return true; }
    rememberLivePower(meters.po, millis());
    Serial.print("PO: ");
    Serial.print(meters.po);
    Serial.println(meters.highSwr ? " of 15  HIGH SWR" : " of 15");
    if (g_speechEnabled) {
      speakLabel("power");
      speakDigitsAndPoint(String(meters.po));
      if (meters.highSwr) {
        playSilenceMs(120);
        speakFt8x7HighSwr();
      }
    }
    return true;
  }
  if (upper == "SWR?") {
    if (!currentProfile().caps.getSwr) { reportNotAvailable("SWR? -> not enabled in this profile"); return true; }
    YaesuTxMeters meters;
    if (!yaesuCatQueryTxMeters(meters, true, kCatReplyTimeoutMs)) { reportCommandFailure("SWR?", "no reply"); return true; }
    if (!meters.transmitting) { reportTxMeterInReceive("SWR", "swr"); return true; }
    rememberLiveSwr(meters.swr, millis());
    const String swr = printSwr(meters.swr, meters.highSwr);
    if (g_speechEnabled) {
      // The warning stays with verbose off.
      if (meters.highSwr) {
        speakFt8x7HighSwr();
        playSilenceMs(60);
      } else {
        speakLabel("swr");
      }
      speakDigitsAndPoint(swr);
    }
    return true;
  }
  if (upper == "ALC?") {
    reportFt8x7BdMeter("ALC?", "ALC", &YaesuTxMeters::alc, "alc");
    return true;
  }
  if (upper == "MOD?") {
    reportFt8x7BdMeter("MOD?", "MOD", &YaesuTxMeters::mod, nullptr);
    return true;
  }
  return false;
}

// FT-8x7 settings read from the EEPROM, like the Bank 2 and Bank 8 keys. NAR, HPF and LPF go
// through the shared receive filter commands (ui_console_rx_filter.cpp).
static bool handleConsoleFt8x7Settings(const String& upper) {
  static constexpr Ft8x7Setting kSettings[] = {
    Ft8x7Setting::Ipo, Ft8x7Setting::Dbf, Ft8x7Setting::RfPower,
    Ft8x7Setting::Menu, Ft8x7Setting::Row, Ft8x7Setting::IfShift, Ft8x7Setting::NrLevel,
    Ft8x7Setting::NbLevel, Ft8x7Setting::BpfWidth, Ft8x7Setting::MicEq, Ft8x7Setting::Antenna, Ft8x7Setting::CwSpeed, Ft8x7Setting::CwPitch,
    Ft8x7Setting::CwDelay, Ft8x7Setting::CwWeight, Ft8x7Setting::Sidetone, Ft8x7Setting::Qsk,
    Ft8x7Setting::KeyReverse, Ft8x7Setting::CwAutoMode, Ft8x7Setting::Paddle, Ft8x7Setting::CwBfo,
    Ft8x7Setting::Knob, Ft8x7Setting::AmFmDial,
  };
  for (Ft8x7Setting setting : kSettings) {
    const char* label = ft8x7SettingLabel(setting);
    if (upper != label) continue;
    Ft8x7SettingState state;
    if (reportFeatureFailure(ft8x7SettingQuery(setting, state), label)) return true;
    Serial.println(ft8x7SettingText(state));
    speakFt8x7Setting(state);
    return true;
  }
  // Experimental: MENU <n>, ROW <n>.
  const bool row = upper.startsWith("ROW ");
  if (!row && !upper.startsWith("MENU ")) return false;
  const char* label = row ? "ROW" : "MENU";
  long number = 0;
  if (!parseRangedIntArg(upper, row ? "ROW " : "MENU ", 1, 255, number)) {
    Serial.print(label);
    Serial.print(" -> use a number from 1, e.g. ");
    Serial.print(label);
    Serial.println(" 12");
    return true;
  }
  Ft8x7SettingState state;
  if (reportFeatureFailure(ft8x7MenuRowSet(row ? Ft8x7Setting::Row : Ft8x7Setting::Menu, (uint8_t)number, state),
                           label)) {
    return true;
  }
  Serial.println(ft8x7SettingText(state));
  speakFt8x7Setting(state);
  return true;
}

// Experimental, FT-857/897: NRLEVEL <1..16>, NBLEVEL <0..100> and <name> STEP <+-n> in the
// radio's steps, like Bank 2 `7` and `8` long and double; BPF 60 | 120 | 240 (menu 45, Hz) console
// only. HPF and LPF are the shared receive filter commands (ui_console_rx_filter.cpp).
// The CW menus the same, on the FT-817/818 too: CWSPEED, CWPITCH (Hz), CWDELAY (ms, or FULL),
// CWWEIGHT (2.5..4.5), SIDETONE and QSK (ms).
static bool handleConsoleFt8x7LevelSet(const String& line, const String& upper) {
  struct LevelCommand {
    const char* name;
    Ft8x7Setting setting;
    const char* example;
    const char* stepExample;
  };
  static const LevelCommand kCommands[] = {
    {"NRLEVEL", Ft8x7Setting::NrLevel, "8", "-1"},
    {"NBLEVEL", Ft8x7Setting::NbLevel, "50", "10"},
    {"BPF", Ft8x7Setting::BpfWidth, "240", "-1"},
    {"CWSPEED", Ft8x7Setting::CwSpeed, "20", "2"},
    {"CWPITCH", Ft8x7Setting::CwPitch, "600", "1"},
    {"CWDELAY", Ft8x7Setting::CwDelay, "250", "-5"},
    {"CWWEIGHT", Ft8x7Setting::CwWeight, "3.0", "1"},
    {"SIDETONE", Ft8x7Setting::Sidetone, "50", "-5"},
    {"QSK", Ft8x7Setting::Qsk, "15", "1"},
  };
  for (const LevelCommand& c : kCommands) {
    const String prefix = String(c.name) + " ";
    if (!upper.startsWith(prefix)) continue;
    const String stepPrefix = prefix + "STEP";
    Ft8x7SettingState state;
    FeatureStatus status = FeatureStatus::Ok;
    if (upper.startsWith(stepPrefix)) {
      int32_t step = 0;
      if (!parseStepArg(line, upper, (stepPrefix + " ").c_str(), step)) {
        Serial.print(c.name);
        Serial.print(c.setting == Ft8x7Setting::BpfWidth ? " STEP -> use a signed number of widths, 1 = one wider, e.g. "
                                                         : " STEP -> use a signed number of steps, e.g. ");
        Serial.print(c.name);
        Serial.print(" STEP ");
        Serial.println(c.stepExample);
        return true;
      }
      status = ft8x7LevelStep(c.setting, (int)clampInt32(step, -100, 100), state);
    } else {
      uint16_t lo = 0;
      uint16_t hi = 0;
      // A CW level the radio does not keep has no range.
      if (!ft8x7LevelRange(c.setting, lo, hi)) {
        reportFeatureFailure(FeatureStatus::Unsupported, c.name);
        return true;
      }
      const bool weight = c.setting == Ft8x7Setting::CwWeight;
      long value = 0;
      if (c.setting == Ft8x7Setting::CwDelay && upper == prefix + "FULL") {
        value = 0;  // FULL; refused where the radio has none
      } else if (weight ? !parseRangedTenthsArg(upper, prefix.c_str(), lo, hi, value)
                        : !parseRangedIntArg(upper, prefix.c_str(), lo, hi, value)) {
        // The BPF has three widths, not a range to pick from.
        if (c.setting == Ft8x7Setting::BpfWidth) {
          Serial.println("BPF -> use 60, 120 or 240 (Hz), e.g. BPF 240");
          return true;
        }
        Serial.print(c.name);
        Serial.print(" -> use ");
        if (c.setting == Ft8x7Setting::CwDelay && ft8x7CwDelayHasFull(currentFt8x7Model())) Serial.print("FULL or ");
        Serial.print(weight ? tenthsText(lo) : String(lo));
        Serial.print("..");
        Serial.print(weight ? tenthsText(hi) : String(hi));
        Serial.print(", e.g. ");
        Serial.print(c.name);
        Serial.print(' ');
        Serial.println(c.example);
        return true;
      }
      status = ft8x7LevelSet(c.setting, (uint16_t)value, state);
    }
    if (reportFeatureFailure(status, c.name)) return true;
    Serial.println(ft8x7SettingText(state));
    speakFt8x7Setting(state);
    return true;
  }
  return false;
}

// Experimental: RFPOWER <W> on the FT-857/897 (menu 75 of the current band), RFPOWER HIGH | L3 |
// L2 | L1 on the FT-817/818, like Bank 1 `6` long.
static bool handleConsoleFt8x7RfPowerSet(const String& upper) {
  if (!upper.startsWith("RFPOWER ")) return false;
  String arg = upper.substring(8);
  arg.trim();
  Ft8x7SettingState state;
  FeatureStatus status = FeatureStatus::Invalid;
  if (currentIsFt817Family()) {
    for (const Ft817PowerLevel level :
         {Ft817PowerLevel::High, Ft817PowerLevel::L3, Ft817PowerLevel::L2, Ft817PowerLevel::L1}) {
      if (arg == ft817PowerLevelName(level)) status = ft817PowerLevelSet(level, state);
    }
    if (status == FeatureStatus::Invalid) {
      Serial.println("RFPOWER -> use HIGH, L3, L2 or L1");
      return true;
    }
  } else {
    long watts = 0;
    if (parseRangedIntArg(upper, "RFPOWER ", 1, 255, watts)) status = ft8x7RfPowerSet((uint16_t)watts, state);
    if (status == FeatureStatus::Invalid) {
      Serial.println("RFPOWER -> use whole watts, HF and 6 m 5..100, VHF 5..50, UHF 2..20");
      return true;
    }
  }
  if (reportFeatureFailure(status, "RFPOWER")) return true;
  Serial.println(ft8x7SettingText(state));
  speakFt8x7Setting(state);
  return true;
}

// AGC? and AGC OFF | FAST | MID | SLOW | AUTO, like Bank 2 `A` short and long; on the FT-8x7
// experimental. Other arguments fall through to the raw CAT AGC <hex byte>.
static bool handleConsoleAgc(const String& upper) {
  AgcMode mode = AgcMode::Off;
  if (upper == "AGC?") return replyFeature(agcQuery(mode), "AGC?", mode, agcText, speakAgc);
  if (!upper.startsWith("AGC ")) return false;
  String arg = upper.substring(4);
  arg.trim();
  for (const AgcMode want : {AgcMode::Off, AgcMode::Fast, AgcMode::Mid, AgcMode::Slow, AgcMode::Auto}) {
    if (arg == agcModeName(want)) return replyFeature(agcSet(want, mode), "AGC", mode, agcText, speakAgc);
  }
  return false;
}

// ATT? | ATT OFF | ON | <dB>, ON the first step, <dB> one of the radio's steps; PREAMP? |
// PREAMP OFF | ON | <level>, ON level 1; ANOTCH? | ANOTCH OFF | ON | TOGGLE, on the TS-480 also
// ANOTCH 0 | 1 | 2, ON its 1; BEATCANCEL? | BEATCANCEL OFF | ON | TOGGLE (TS-2000).
static bool handleConsoleFrontEnd(const String& upper) {
  AttState state;
  AutoNotchState notch;
  bool on = false;
  uint8_t level = 0;
  if (upper == "ATT?") return replyFeature(attQuery(state), "ATT?", state, attText, speakAtt);
  if (upper == "ANOTCH?") return replyFeature(autoNotchQuery(notch), "ANOTCH?", notch, autoNotchText, speakAutoNotch);
  if (upper.startsWith("ANOTCH ")) {
    String arg = upper.substring(7);
    arg.trim();
    FeatureStatus status = FeatureStatus::Invalid;
    if (arg == "TOGGLE") status = autoNotchToggle(notch);
    else if (arg == "ON" || arg == "OFF") status = autoNotchSet(arg == "ON", notch);
    else if (arg.length() == 1 && isDigit(arg[0])) status = autoNotchSetLevel((uint8_t)(arg[0] - '0'), notch);
    else return false;
    return replyFeature(status, "ANOTCH", notch, autoNotchText, speakAutoNotch);
  }
  if (upper == "BEATCANCEL?") {
    return replyFeature(autoBeatCancelQuery(on), "BEATCANCEL?", on, autoBeatCancelText, speakAutoBeatCancel);
  }
  if (upper == "BEATCANCEL ON" || upper == "BEATCANCEL OFF" || upper == "BEATCANCEL TOGGLE") {
    on = upper == "BEATCANCEL ON";
    const FeatureStatus status = upper == "BEATCANCEL TOGGLE" ? autoBeatCancelToggle(on) : autoBeatCancelSet(on);
    return replyFeature(status, "BEATCANCEL", on, autoBeatCancelText, speakAutoBeatCancel);
  }
  if (upper == "PREAMP?") return replyFeature(preampQuery(level), "PREAMP?", level, preampText, speakPreamp);
  if (upper.startsWith("ATT ")) {
    String arg = upper.substring(4);
    arg.trim();
    uint8_t step = 0;
    if (arg == "ON") {
      step = 1;
    } else if (arg.length() && arg.length() <= 2 && isDigit(arg[0]) && (arg.length() == 1 || isDigit(arg[1]))) {
      // Unsupported where the radio cannot set it, else one of its steps in dB.
      if (!attSteps()) return replyFeature(FeatureStatus::Unsupported, "ATT", state, attText, speakAtt);
      const int db = arg.toInt();
      for (uint8_t s = 1; s <= attSteps(); ++s) {
        if (attStepDb(s) && attStepDb(s) == db) step = s;
      }
      if (!step) {
        Serial.println("ATT -> use OFF, ON or the radio's dB (HELP)");
        return true;
      }
    } else if (arg != "OFF") {
      return false;
    }
    return replyFeature(attSet(step, state), "ATT", state, attText, speakAtt);
  }
  if (upper.startsWith("PREAMP ")) {
    String arg = upper.substring(7);
    arg.trim();
    uint8_t want = 0;
    if (arg == "OFF") want = 0;
    else if (arg == "ON") want = 1;
    else if (arg.length() == 1 && arg[0] >= '0' && arg[0] <= '9') want = (uint8_t)(arg[0] - '0');
    else return false;
    return replyFeature(preampSet(want, level), "PREAMP", level, preampText, speakPreamp);
  }
  return false;
}

// BK? | BK OFF | ON | SEMI | FULL | TOGGLE, KYR? | KYR OFF | ON | TOGGLE.
static bool handleConsoleCwSwitches(const String& upper) {
  BreakInMode mode = BreakInMode::Off;
  bool on = false;
  if (upper == "BK?") return replyFeature(breakInQuery(mode), "BK?", mode, breakInText, speakBreakIn);
  if (upper.startsWith("BK ")) {
    String arg = upper.substring(3);
    arg.trim();
    if (arg == "TOGGLE") return replyFeature(breakInToggle(mode), "BK", mode, breakInText, speakBreakIn);
    for (const BreakInMode want : {BreakInMode::Off, BreakInMode::On, BreakInMode::Semi, BreakInMode::Full}) {
      if (arg == breakInModeName(want)) return replyFeature(breakInSet(want, mode), "BK", mode, breakInText, speakBreakIn);
    }
    return false;
  }
  if (upper == "KYR?") return replyFeature(keyerQuery(on), "KYR?", on, keyerText, speakKeyer);
  if (upper.startsWith("KYR ")) {
    String arg = upper.substring(4);
    arg.trim();
    if (arg == "TOGGLE") return replyFeature(keyerToggle(on), "KYR", on, keyerText, speakKeyer);
    if (arg == "ON" || arg == "OFF") return replyFeature(keyerSet(arg == "ON", on), "KYR", on, keyerText, speakKeyer);
    return false;
  }
  return false;
}

// NRLEVEL, NBLEVEL, MONLEVEL and SIDETONE on the ASCII radios, in their steps: ? | <n> | STEP <+-n>.
// CI-V has its own in percent (the commands of the same name), the FT-8x7 its menus.
static bool handleConsoleSteppedLevels(const String& line, const String& upper) {
  for (const RxLevel level : {RxLevel::Nr, RxLevel::Nb, RxLevel::Monitor, RxLevel::Sidetone}) {
    const String name = rxLevelName(level);
    uint16_t value = 0;
    if (upper == name + "?") {
      if (reportFeatureFailure(steppedLevelQuery(level, value), (name + "?").c_str())) return true;
    } else if (upper.startsWith(name + " STEP ")) {
      int32_t delta = 0;
      if (!parseStepArg(line, upper, (name + " STEP ").c_str(), delta)) return false;
      if (reportFeatureFailure(steppedLevelStep(level, (int)delta, value), name.c_str())) return true;
    } else if (upper.startsWith(name + " ")) {
      long want = 0;
      uint16_t min = 0;
      uint16_t max = 0;
      const bool ranged = steppedLevelRange(level, min, max);
      if (!parseRangedIntArg(upper, (name + " ").c_str(), ranged ? min : 0, ranged ? max : 99, want)) {
        printInvalidRange(name, min, max);
        return true;
      }
      if (reportFeatureFailure(steppedLevelSet(level, (uint16_t)want, value), name.c_str())) return true;
    } else {
      continue;
    }
    Serial.println(rxLevelText(level, value));
    speakRxLevel(level, value);
    return true;
  }
  return false;
}

// SIDETONE? | SIDETONE <0..100> | SIDETONE STEP <+-n> on the Icoms, in percent. The ASCII radios
// have it in handleConsoleSteppedLevels, the FT-8x7 in its menus.
static String civSidetoneText(uint16_t percent) { return "SIDETONE " + String((int)percent) + "%"; }

static void speakCivSidetone(uint16_t percent) {
  if (!g_speechEnabled) return;
  speakLabel("sidetone");
  speakDigitsAndPoint(String((int)percent));
}

static bool handleConsoleCivSidetone(const String& line, const String& upper) {
  if (currentProtocolType() != PROTO_CIV) return false;
  uint16_t percent = 0;
  if (upper == "SIDETONE?") {
    return replyFeature(civSidetoneQuery(percent), "SIDETONE?", percent, civSidetoneText, speakCivSidetone);
  }
  if (upper.startsWith("SIDETONE STEP ")) {
    int32_t delta = 0;
    if (!parseStepArg(line, upper, "SIDETONE STEP ", delta)) return false;
    return replyFeature(civSidetoneStep((int)delta, percent), "SIDETONE", percent, civSidetoneText, speakCivSidetone);
  }
  if (!upper.startsWith("SIDETONE ")) return false;
  long want = 0;
  if (!parseRangedIntArg(upper, "SIDETONE ", 0, 100, want)) {
    printInvalidRange("SIDETONE", 0, 100);
    return true;
  }
  return replyFeature(civSidetoneSet((uint16_t)want, percent), "SIDETONE", percent, civSidetoneText, speakCivSidetone);
}

// CTCSS? | CTCSS <Hz>, DCS? | DCS <code> and RPT? | RPT SIMPLEX | PLUS | MINUS on the CAT radios;
// the FT-8x7 has its own (the FT-8x7 CTCSS, DCS and RPT commands, Bank 6). TONE and TONEDIR are shared.
static bool handleConsoleCatTone(const String& line, const String& upper) {
  uint16_t tenths = 0;
  uint16_t code = 0;
  RptShift shift = RptShift::Simplex;
  if (upper == "CTCSS?") return replyFeature(ctcssToneQuery(tenths), "CTCSS?", tenths, ctcssText, speakCtcss);
  if (upper.startsWith("CTCSS ")) {
    const float hz = line.substring(6).toFloat();
    const FeatureStatus status =
        hz > 0.0f && hz < 1000.0f ? ctcssToneSet((uint16_t)(hz * 10.0f + 0.5f), tenths) : FeatureStatus::Invalid;
    if (status == FeatureStatus::Invalid) {
      Serial.println("CTCSS -> invalid (use a standard tone in Hz, e.g. 88.5)");
      return true;
    }
    return replyFeature(status, "CTCSS", tenths, ctcssText, speakCtcss);
  }
  if (upper == "DCS?") return replyFeature(dcsCodeQuery(code), "DCS?", code, dcsText, speakDcs);
  if (upper.startsWith("DCS ")) {
    const long want = line.substring(4).toInt();
    const FeatureStatus status = want > 0 && want <= 999 ? dcsCodeSet((uint16_t)want, code) : FeatureStatus::Invalid;
    if (status == FeatureStatus::Invalid) {
      Serial.println("DCS -> invalid (use a standard code, e.g. 023)");
      return true;
    }
    return replyFeature(status, "DCS", code, dcsText, speakDcs);
  }
  if (upper == "RPT?") return replyFeature(rptShiftQuery(shift), "RPT?", shift, rptShiftText, speakRptShift);
  if (upper.startsWith("RPT ")) {
    String arg = upper.substring(4);
    arg.trim();
    for (const RptShift want : {RptShift::Simplex, RptShift::Plus, RptShift::Minus}) {
      if (arg == rptShiftName(want)) return replyFeature(rptShiftSet(want), "RPT", want, rptShiftText, speakRptShift);
    }
    return false;
  }
  return false;
}

// ALC?, and CWSPEED, CWPITCH, CWDELAY on the CAT radios: ? | <value> | STEP <+-n>, CWDELAY FULL
// where the radio has it. The FT-8x7 keeps its own (handleConsoleFt8x7Meters,
// handleConsoleFt8x7LevelSet).
static bool handleConsoleCwLevels(const String& line, const String& upper) {
  uint8_t percent = 0;
  if (upper == "ALC?") return replyFeature(alcQuery(percent), "ALC?", percent, alcText, speakAlc);
  for (const CwLevel level : {CwLevel::Speed, CwLevel::Pitch, CwLevel::Delay}) {
    const String name = cwLevelName(level);
    uint16_t value = 0;
    FeatureStatus status = FeatureStatus::Unsupported;
    if (upper == name + "?") {
      status = cwLevelQuery(level, value);
      if (reportFeatureFailure(status, (name + "?").c_str())) return true;
    } else if (upper.startsWith(name + " STEP ")) {
      int32_t delta = 0;
      if (!parseStepArg(line, upper, (name + " STEP ").c_str(), delta)) return false;
      status = cwLevelStep(level, (int)delta, value);
      if (reportFeatureFailure(status, name.c_str())) return true;
    } else if (upper.startsWith(name + " ")) {
      String arg = upper.substring(name.length() + 1);
      arg.trim();
      // The Icom delay in dots, with one decimal; FULL refused where the radio has none.
      const bool dots = level == CwLevel::Delay && cwDelayInDots();
      long want = 0;
      if (level == CwLevel::Delay && arg == "FULL") {
        want = 0;
      } else if (dots ? !parseRangedTenthsArg(upper, (name + " ").c_str(), 0, 9999, want)
                      : !parseRangedIntArg(upper, (name + " ").c_str(), 0, 9999, want)) {
        return false;
      }
      status = cwLevelSet(level, (uint16_t)want, value);
      if (status == FeatureStatus::Invalid) {
        uint16_t min = 0;
        uint16_t max = 0;
        (void)cwLevelRange(level, min, max);
        if (dots) printInvalidRange(name, tenthsText(min), tenthsText(max));
        else printInvalidRange(name, min, max);
        return true;
      }
      if (reportFeatureFailure(status, name.c_str())) return true;
    } else {
      continue;
    }
    Serial.println(cwLevelText(level, value));
    speakCwLevel(level, value);
    return true;
  }
  return false;
}

// PANELLOCK? | PANELLOCK OFF | ON | TOGGLE, where the radio has a panel lock.
static bool handleConsolePanelLock(const String& upper) {
  bool on = false;
  if (upper == "PANELLOCK?") return replyFeature(panelLockQuery(on), "PANELLOCK?", on, panelLockText, speakPanelLock);
  if (upper != "PANELLOCK ON" && upper != "PANELLOCK OFF" && upper != "PANELLOCK TOGGLE") return false;
  on = upper == "PANELLOCK ON";
  const FeatureStatus status = upper == "PANELLOCK TOGGLE" ? panelLockToggle(on) : panelLockSet(on);
  return replyFeature(status, "PANELLOCK", on, panelLockText, speakPanelLock);
}

// KNOB? | KNOB AUTO | SQL | RFSQL | RFGAIN | TOGGLE over CAT, those the radio has; TOGGLE the next
// one. The FT-8x7 has its own (handleConsoleFt8x7FlagSet).
static bool handleConsoleRfSqlKnob(const String& upper) {
  if (currentProtocolType() == PROTO_YAESU_FT8X7) return false;
  RfSqlKnob knob = RfSqlKnob::RfGain;
  if (upper == "KNOB?") return replyFeature(rfSqlKnobQuery(knob), "KNOB?", knob, rfSqlKnobText, speakRfSqlKnob);
  if (upper == "KNOB TOGGLE") return replyFeature(rfSqlKnobNext(knob), "KNOB", knob, rfSqlKnobText, speakRfSqlKnob);
  for (RfSqlKnob want : {RfSqlKnob::RfGain, RfSqlKnob::Squelch, RfSqlKnob::Auto, RfSqlKnob::Both}) {
    if (upper != rfSqlKnobText(want)) continue;
    return replyFeature(rfSqlKnobSet(want), "KNOB", want, rfSqlKnobText, speakRfSqlKnob);
  }
  return false;
}

// Experimental: DBF ON | OFF | TOGGLE on the FT-857/897, like Bank 2 `6` long; BK, KYR, KEYREV
// and CWAUTO the same, PADDLE ELEKEY | MICKEY | TOGGLE (on = MICKEY), KNOB SQL | RFGAIN |
// TOGGLE (Bank 2 `9` short then hold) and AMFMDIAL ON | OFF | TOGGLE (Bank 1 `3` short then hold).
static bool handleConsoleFt8x7FlagSet(const String& upper) {
  struct FlagCommand {
    const char* name;
    Ft8x7Setting setting;
    const char* onWord;
    const char* offWord;
  };
  static const FlagCommand kCommands[] = {
    {"DBF", Ft8x7Setting::Dbf, "ON", "OFF"},
    {"KEYREV", Ft8x7Setting::KeyReverse, "ON", "OFF"},
    {"CWAUTO", Ft8x7Setting::CwAutoMode, "ON", "OFF"},
    {"PADDLE", Ft8x7Setting::Paddle, "MICKEY", "ELEKEY"},
    {"KNOB", Ft8x7Setting::Knob, "SQL", "RFGAIN"},
    {"AMFMDIAL", Ft8x7Setting::AmFmDial, "ON", "OFF"},
  };
  for (const FlagCommand& c : kCommands) {
    const String prefix = String(c.name) + " ";
    if (!upper.startsWith(prefix)) continue;
    const String arg = upper.substring(prefix.length());
    if (arg != c.onWord && arg != c.offWord && arg != "TOGGLE") return false;
    Ft8x7SettingState state;
    const FeatureStatus status = arg == "TOGGLE" ? ft8x7FlagSettingToggle(c.setting, state)
                                                 : ft8x7FlagSettingSet(c.setting, arg == c.onWord, state);
    if (reportFeatureFailure(status, c.name)) return true;
    Serial.println(ft8x7SettingText(state));
    speakFt8x7Setting(state);
    return true;
  }
  return false;
}

// Experimental, FT-857/897: CWBFO USB | LSB | AUTO (menu 23).
static bool handleConsoleFt8x7CwBfoSet(const String& upper) {
  if (!upper.startsWith("CWBFO ")) return false;
  String arg = upper.substring(6);
  arg.trim();
  for (const Ft857CwBfo bfo : {Ft857CwBfo::Usb, Ft857CwBfo::Lsb, Ft857CwBfo::Auto}) {
    if (arg != ft857CwBfoName(bfo)) continue;
    Ft8x7SettingState state;
    if (reportFeatureFailure(ft8x7CwBfoSet(bfo, state), "CWBFO")) return true;
    Serial.println(ft8x7SettingText(state));
    speakFt8x7Setting(state);
    return true;
  }
  Serial.println("CWBFO -> use USB, LSB or AUTO");
  return true;
}

// Experimental, FT-817/818: ANT FRONT | REAR | TOGGLE, the jack of the current band group.
static bool handleConsoleFt817AntennaSet(const String& upper) {
  if (upper != "ANT FRONT" && upper != "ANT REAR" && upper != "ANT TOGGLE") return false;
  Ft8x7SettingState state;
  const FeatureStatus status =
      upper == "ANT TOGGLE" ? ft817AntennaToggle(state) : ft817AntennaSet(upper == "ANT REAR", state);
  if (reportFeatureFailure(status, "ANT")) return true;
  Serial.println(ft8x7SettingText(state));
  speakFt8x7Setting(state);
  return true;
}

// PROC and VOX ON | OFF | TOGGLE; PROCLEVEL, MICGAIN and VOXGAIN <n> | STEP <+-n>, VOXDELAY <ms> |
// STEP <+-n> in the radio's steps. Over CAT where the profile can set them; on the FT-8x7
// experimental, in the EEPROM (PROC and PROCLEVEL on the FT-857/897 only, MICGAIN the current
// mode's).
static bool handleConsoleTxAudioSet(const String& line, const String& upper) {
  const bool vox = upper.startsWith("VOX ");
  if (vox || upper.startsWith("PROC ")) {
    const char* name = vox ? "VOX" : "PROC";
    const String arg = upper.substring(vox ? 4 : 5);
    if (arg != "ON" && arg != "OFF" && arg != "TOGGLE") return false;
    bool on = arg == "ON";
    const FeatureStatus status = vox ? (arg == "TOGGLE" ? voxToggle(on) : voxSet(on))
                                     : (arg == "TOGGLE" ? procToggle(on) : procSet(on));
    if (reportFeatureFailure(status, name)) return true;
    Serial.println(vox ? voxStateText(on) : procStateText(on));
    if (vox) speakVoxState(on);
    else speakProcState(on);
    return true;
  }
  enum class Level : uint8_t { Proc, Mic, VoxGain, VoxDelay };
  Level level = Level::Proc;
  const char* name = nullptr;
  if (upper.startsWith("PROCLEVEL ")) name = "PROCLEVEL";
  else if (upper.startsWith("MICGAIN ")) name = "MICGAIN", level = Level::Mic;
  else if (upper.startsWith("VOXGAIN ")) name = "VOXGAIN", level = Level::VoxGain;
  else if (upper.startsWith("VOXDELAY ")) name = "VOXDELAY", level = Level::VoxDelay;
  else return false;
  const String prefix = String(name) + " ";
  uint8_t percent = 0;
  uint16_t ms = 0;
  FeatureStatus status = FeatureStatus::Ok;
  if (upper.startsWith(prefix + "STEP")) {
    int32_t step = 0;
    if (!parseStepArg(line, upper, (prefix + "STEP ").c_str(), step)) {
      Serial.print(name);
      Serial.print(" STEP -> use a signed number, e.g. ");
      Serial.print(name);
      Serial.println(" STEP -5");
      return true;
    }
    const int delta = (int)clampInt32(step, -100, 100);
    switch (level) {
      case Level::Proc: status = procLevelStep(delta, percent); break;
      case Level::Mic: status = micGainStep(delta, percent); break;
      case Level::VoxGain: status = voxGainStep(delta, percent); break;
      case Level::VoxDelay: status = voxDelayStep(delta, ms); break;
    }
  } else {
    uint16_t lo = 0;
    uint16_t hi = 100;
    if (level == Level::VoxGain) {
      uint8_t gainLo = 0;
      uint8_t gainHi = 100;
      if (voxGainRange(gainLo, gainHi)) lo = gainLo, hi = gainHi;
    } else if (level == Level::VoxDelay) {
      hi = 3000;
      (void)voxDelayRange(lo, hi);
    }
    long value = 0;
    if (!parseRangedIntArg(upper, prefix.c_str(), lo, hi, value)) {
      Serial.print(name);
      Serial.print(" -> use ");
      Serial.print(lo);
      Serial.print("..");
      Serial.print(hi);
      Serial.print(level == Level::VoxDelay ? " ms, e.g. " : ", e.g. ");
      Serial.print(name);
      Serial.println(level == Level::VoxDelay ? " 500" : " 50");
      return true;
    }
    switch (level) {
      case Level::Proc: status = procLevelSet((uint8_t)value, percent); break;
      case Level::Mic: status = micGainSet((uint8_t)value, percent); break;
      case Level::VoxGain: status = voxGainSet((uint8_t)value, percent); break;
      case Level::VoxDelay: status = voxDelaySet((uint16_t)value, ms); break;
    }
  }
  if (reportFeatureFailure(status, name)) return true;
  switch (level) {
    case Level::Proc:
      Serial.println(procLevelText(percent));
      speakProcLevel(percent);
      break;
    case Level::Mic:
      Serial.println(micGainText(percent));
      speakMicGain(percent);
      break;
    case Level::VoxGain:
      Serial.println(voxGainText(percent));
      speakVoxGain(percent);
      break;
    case Level::VoxDelay:
      Serial.println(voxDelayText(ms));
      speakVoxDelay(ms);
      break;
  }
  return true;
}

// Experimental, FT-857/897: MICEQ OFF | LPF | HPF | BOTH (menu 48).
static bool handleConsoleFt8x7MicEqSet(const String& upper) {
  if (!upper.startsWith("MICEQ ")) return false;
  String arg = upper.substring(6);
  arg.trim();
  for (const YaesuFt857MicEq eq : {YaesuFt857MicEq::Off, YaesuFt857MicEq::Lpf, YaesuFt857MicEq::Hpf,
                                   YaesuFt857MicEq::Both}) {
    if (arg != ft8x7MicEqName(eq)) continue;
    Ft8x7SettingState state;
    if (reportFeatureFailure(ft8x7MicEqSet(eq, state), "MICEQ")) return true;
    Serial.println(ft8x7SettingText(state));
    speakFt8x7Setting(state);
    return true;
  }
  Serial.println("MICEQ -> use OFF, LPF, HPF or BOTH");
  return true;
}

static bool cmdFt8x7YallQuery(const ConsoleInput&) {
  Serial.println("[YAESU FT8X7]");
  Serial.print("  MODEL: ");
  Serial.println(radioModelName(currentRadioModel()));
  const bool isFt817 = currentIsFt817Family();
  const bool isFt857Family = currentIsFt857Family();

  uint64_t hz = 0;
  if (queryFrequency(hz, kCatReplyTimeoutMs)) {
    Serial.print("  FREQ: ");
    Serial.print(hzToMHzString3(hz));
    Serial.println(" MHz");
  } else {
    Serial.println("  FREQ: no reply");
  }

  uint8_t mode = 0xFF;
  if (queryMode(mode, kCatReplyTimeoutMs)) {
    Serial.print("  MODE: ");
    Serial.println(modeToString(mode));
  } else {
    Serial.println("  MODE: no reply");
  }

  int32_t raw = 0;
  if (yaesuCatQuerySMeterRaw(currentProfile(), raw, kCatReplyTimeoutMs)) {
    Serial.print("  SM: ");
    Serial.println(raw);
  } else {
    Serial.println("  SM: no reply");
  }
  if (yaesuCatQueryPoMeterRaw(currentProfile(), raw, kCatReplyTimeoutMs)) {
    Serial.print("  PO: ");
    Serial.println(raw);
  } else {
    Serial.println("  PO: no reply");
  }
  if (yaesuCatQuerySWRRaw(currentProfile(), raw, kCatReplyTimeoutMs)) {
    Serial.print("  SWR: ");
    Serial.println(raw);
  } else {
    Serial.println("  SWR: no reply");
  }
  if (yaesuCatQueryAlcRaw(raw, kCatReplyTimeoutMs)) {
    Serial.print("  ALC: ");
    Serial.println(raw);
  } else {
    Serial.println("  ALC: no reply");
  }
  if (isFt817) {
    if (yaesuCatQueryVolumeRaw(raw, kCatReplyTimeoutMs)) {
      Serial.print("  VOL: ");
      Serial.println(raw);
    } else {
      Serial.println("  VOL: no reply");
    }
  } else if (isFt857Family) {
    Serial.println("  VOL: unsupported on verified FT-857/897 path");
  } else {
    Serial.println("  VOL: model unknown");
  }
  if (isFt817) {
    if (yaesuCatQuerySquelchRaw(raw, kCatReplyTimeoutMs)) {
      Serial.print("  SQL: ");
      Serial.println(raw);
    } else {
      Serial.println("  SQL: no reply");
    }
  } else if (isFt857Family) {
    Serial.println("  SQL: unsupported on verified FT-857/897 path");
  } else {
    Serial.println("  SQL: model unknown");
  }

  if (isFt817 || isFt857Family) {
    uint8_t status = 0;
    if (yaesuCatQueryTxStatusRaw(status, kCatReplyTimeoutMs)) {
      Serial.print("  STATUS: 0x");
      if (status < 0x10) Serial.print('0');
      Serial.println(status, HEX);
    } else {
      Serial.println("  STATUS: no reply");
    }
  } else {
    Serial.println("  STATUS: model unknown");
  }
  return true;
}

static bool cmdFt8x7YvarQuery(const ConsoleInput&) {
  Serial.print("YVAR: ");
  Serial.println(radioModelName(currentRadioModel()));
  if (currentIsFt817Family()) {
    Serial.println("  Tone/DCS family: FT-817 style (simple Tone/DCS layout)");
  } else if (currentIsFt857Family()) {
    Serial.println("  Tone/DCS family: FT-857/897 style (separate TX/RX Tone/DCS layout)");
  } else {
    Serial.println("  Tone/DCS family: unknown model");
  }
  return true;
}

static bool cmdFt8x7YtmodeArg(const ConsoleInput& in) {
  const String& line = in.line;
  String arg = line.substring(7);
  arg.trim();
  String modeName = arg;
  modeName.toUpperCase();
  uint8_t modeByte = 0;
  bool known = true;
  if (modeName == "DCS") modeByte = 0x0A;
  else if (modeName == "DCSDEC" || modeName == "DCS_DEC" || modeName == "DCS-DEC") modeByte = 0x0B;
  else if (modeName == "DCSENC" || modeName == "DCS_ENC" || modeName == "DCS-ENC") modeByte = 0x0C;
  else if (modeName == "CTCSS") modeByte = 0x2A;
  else if (modeName == "CTCSSDEC" || modeName == "CTCSS_DEC" || modeName == "CTCSS-DEC") modeByte = 0x3A;
  else if (modeName == "CTCSSENC" || modeName == "CTCSS_ENC" || modeName == "CTCSS-ENC" || modeName == "ENCODER") modeByte = 0x4A;
  else if (modeName == "OFF") modeByte = 0x8A;
  else known = parseHexByteString(arg, modeByte);
  if (!known) {
    Serial.println("YTMODE -> use DCS, DCSDEC, DCSENC, CTCSS, CTCSSDEC, CTCSSENC, OFF, or hex byte");
    return true;
  }
  if (currentIsFt817Family()) {
    if (!(modeByte == 0x0A || modeByte == 0x2A || modeByte == 0x4A || modeByte == 0x8A)) {
      Serial.println("YTMODE -> mode not documented for the FT-817");
      return true;
    }
  } else if (currentIsFt857Family()) {
    if (!(modeByte == 0x0A || modeByte == 0x0B || modeByte == 0x0C || modeByte == 0x2A || modeByte == 0x3A || modeByte == 0x4A || modeByte == 0x8A)) {
      Serial.println("YTMODE -> mode not documented for the FT-857/897");
      return true;
    }
  } else {
    Serial.println("YTMODE -> unknown FT-8x7 model");
    return true;
  }
  // The FT-817/818 keeps the tone mode per band: remember the band it is set on.
  uint64_t hz = 0;
  if (currentIsFt817Family() && !queryFrequency(hz, kCatReplyTimeoutMs)) hz = 0;  // not known
  yaesuCatSetToneDcsModeRaw(modeByte, hz);
  Serial.print("YTMODE 0x");
  if (modeByte < 0x10) Serial.print('0');
  Serial.println(modeByte, HEX);
  return true;
}

static bool cmdFt8x7YtoneArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t data[4] = {0};
  String arg = line.substring(6);
  bool ok = false;
  if (currentIsFt817Family()) {
    uint8_t pair[2] = {0};
    ok = parseHexNybbleString(arg, pair, 2);
    data[0] = pair[0];
    data[1] = pair[1];
  } else if (currentIsFt857Family()) {
    ok = parseHexNybbleString(arg, data, 4);
  }
  if (!ok) {
    if (currentIsFt817Family()) Serial.println("YTONE -> FT-817 expects 4 hex digits, e.g. 0885");
    else Serial.println("YTONE -> FT-857/897 expects 8 hex digits, e.g. 08851000");
    return true;
  }
  yaesuCatSetCtcssToneRaw(data);
  Serial.print("YTONE RAW: ");
  const uint8_t frame[5] = {data[0], data[1], data[2], data[3], 0x0B};
  yaesuCatPrintFrame(frame);
  Serial.println();
  return true;
}

static bool cmdFt8x7CtcssQuery(const ConsoleInput&) {
  const uint16_t toneTenths =
      live.ctcssValid ? live.ctcssTenths : currentProfile().ft8x7Bank6.ctcssDefaultTenths;
  char label[12] = "";
  formatCtcssTenthsLabel(toneTenths, label, sizeof(label));
  Serial.print("CTCSS ");
  Serial.print(label);
  Serial.println(live.ctcssValid ? " Hz (last set)" : " Hz (profile default)");
  if (g_speechEnabled) {
    speakLabel("ctcss");
    speakDigitsAndPoint(label);
  }
  return true;
}

static bool cmdFt8x7CtcssArg(const ConsoleInput& in) {
  const String& line = in.line;
  const float hz = line.substring(6).toFloat();
  const uint16_t toneTenths = (uint16_t)(hz * 10.0f + 0.5f);
  if (!yaesuCtcssTenthsValid(toneTenths)) {
    Serial.println("CTCSS -> invalid (use a standard tone in Hz, e.g. 88.5)");
    return true;
  }
  if (!yaesuCatSetCtcssTenths(toneTenths)) { reportCommandFailure("CTCSS", "failed"); return true; }
  char label[12] = "";
  formatCtcssTenthsLabel(toneTenths, label, sizeof(label));
  Serial.print("CTCSS ");
  Serial.print(label);
  Serial.println(" Hz");
  if (g_speechEnabled) {
    speakLabel("ctcss");
    speakDigitsAndPoint(label);
  }
  return true;
}

static bool cmdFt8x7DcsQuery(const ConsoleInput&) {
  const uint16_t dcsCode = live.dcsValid ? live.dcsCode : currentProfile().ft8x7Bank6.dcsDefaultCode;
  char label[8] = "";
  snprintf(label, sizeof(label), "%03u", (unsigned)dcsCode);
  Serial.print("DCS ");
  Serial.print(label);
  Serial.println(live.dcsValid ? " (last set)" : " (profile default)");
  if (g_speechEnabled) {
    speakLabel("dcs");
    speakDigitsAndPoint(label);
  }
  return true;
}

static bool cmdFt8x7DcsArg(const ConsoleInput& in) {
  const String& line = in.line;
  const uint16_t dcsCode = (uint16_t)line.substring(4).toInt();
  if (!yaesuDcsCodeValid(dcsCode)) {
    Serial.println("DCS -> invalid (use a standard code, e.g. 023)");
    return true;
  }
  if (!yaesuCatSetDcsCode(dcsCode)) { reportCommandFailure("DCS", "failed"); return true; }
  char label[8] = "";
  snprintf(label, sizeof(label), "%03u", (unsigned)dcsCode);
  Serial.print("DCS ");
  Serial.println(label);
  if (g_speechEnabled) {
    speakLabel("dcs");
    speakDigitsAndPoint(label);
  }
  return true;
}

// The FT-817 cannot report the active VFO; this corrects the local tracking.
static bool cmdFt8x7VfoSync(const ConsoleInput& in) {
  const String& upper = in.upper;
  const bool vfoA = upper == "VFO SYNC A";
  rememberActiveVfo(vfoA);
  Serial.println(vfoA ? "SYNC VFOA" : "SYNC VFOB");
  if (g_speechEnabled) {
    speakToken("sync");
    playSilenceMs(60);
    speakVfoLabel(vfoA ? 'A' : 'B');
  }
  return true;
}

static bool cmdFt8x7YdcsArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t data[4] = {0};
  String arg = line.substring(5);
  bool ok = false;
  if (currentIsFt817Family()) {
    uint8_t pair[2] = {0};
    ok = parseHexNybbleString(arg, pair, 2);
    data[0] = pair[0];
    data[1] = pair[1];
  } else if (currentIsFt857Family()) {
    ok = parseHexNybbleString(arg, data, 4);
  }
  if (!ok) {
    if (currentIsFt817Family()) Serial.println("YDCS -> FT-817 expects 4 hex digits, e.g. 0023");
    else Serial.println("YDCS -> FT-857/897 expects 8 hex digits, e.g. 00230371");
    return true;
  }
  yaesuCatSetDcsCodeRaw(data);
  Serial.print("YDCS RAW: ");
  const uint8_t frame[5] = {data[0], data[1], data[2], data[3], 0x0C};
  yaesuCatPrintFrame(frame);
  Serial.println();
  return true;
}

static bool cmdFt8x7Ypower(const ConsoleInput& in) {
  const String& upper = in.upper;
  if (!currentIsFt817Family()) {
    Serial.println("YPOWER -> documented only for the FT-817/818");
    return true;
  }
  const bool on = (upper == "YPOWER ON");
  yaesuCatSetPowerDocumentedRaw(on);
  Serial.println(on ? "YPOWER ON" : "YPOWER OFF");
  return true;
}

static bool cmdFt8x7Yrpt(const ConsoleInput& in) {
  const String& upper = in.upper;
  uint8_t shiftByte = 0x89;
  if (upper == "YRPT MINUS") shiftByte = 0x09;
  else if (upper == "YRPT PLUS") shiftByte = 0x49;
  yaesuCatSetRepeaterShiftRaw(shiftByte);
  Serial.print("YRPT RAW: ");
  const uint8_t frame[5] = {shiftByte, 0x00, 0x00, 0x00, 0x09};
  yaesuCatPrintFrame(frame);
  Serial.println();
  return true;
}

static bool cmdFt8x7YrptshiftArg(const ConsoleInput& in) {
  const String& line = in.line;
  String arg = line.substring(10);
  arg.trim();
  char* endPtr = nullptr;
  const double mhz = strtod(arg.c_str(), &endPtr);
  if (!arg.length() || *endPtr != '\0' || mhz < 0.0) {
    Serial.println("YRPTSHIFT -> use MHz, e.g. 0, 0.600 or 5.000");
    return true;
  }
  uint64_t hz = (uint64_t)(mhz * 1000000.0 + 0.5);
  yaesuCatSetRepeaterOffsetHzRaw(hz);
  uint8_t frame[5] = {0x00, 0x00, 0x00, 0x00, 0xF9};
  yaesuCatEncodeFreqHz(hz, frame);
  Serial.print("YRPTSHIFT RAW: ");
  yaesuCatPrintFrame(frame);
  Serial.print("  (");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz)");
  return true;
}

static bool cmdFt8x7Ylockraw(const ConsoleInput& in) {
  const String& upper = in.upper;
  const bool on = (upper == "YLOCKRAW ON");
  yaesuCatSetLockDocumentedRaw(on);
  rememberDialLockState(on);
  Serial.println(on ? "YLOCKRAW ON -> sent documented FT8x7 raw bytes 00 00 00 00 00"
                    : "YLOCKRAW OFF -> sent documented FT8x7 raw bytes 00 00 00 00 80");
  return true;
}

static bool cmdFt8x7YmodebyteQuery(const ConsoleInput&) {
  uint8_t modeByte = 0;
  if (!yaesuCatQueryModeRawByte(modeByte, kCatReplyTimeoutMs)) {
    reportCommandFailure("YMODEBYTE?", "no reply");
    return true;
  }
  Serial.print("YMODEBYTE: 0x");
  if (modeByte < 0x10) Serial.print('0');
  Serial.println(modeByte, HEX);
  return true;
}

static bool cmdFt8x7YsetmodeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t modeByte = 0;
  if (!parseHexByteString(line.substring(9), modeByte)) {
    Serial.println("YSETMODE -> use hex byte, e.g. 08, 88, 0A, 0C");
    return true;
  }
  const bool ft817Debug = currentIsFt817Family();
  const Ft817DebugPollingHold pollingHold(ft817Debug);
  if (ft817Debug) {
    const uint8_t cmd[5] = {modeByte, 0x00, 0x00, 0x00, 0x07};
    Serial.print("YSETMODE CMD: ");
    yaesuCatPrintFrame(cmd);
    Serial.println();
    probeYaesuFt817ModeTxRx("YSETMODE BEFORE");
  }
  yaesuCatSetModeRawByte(modeByte);
  Serial.print("YSETMODE 0x");
  if (modeByte < 0x10) Serial.print('0');
  Serial.println(modeByte, HEX);
  if (ft817Debug) {
    delay(320);
    probeYaesuFt817ModeTxRx("YSETMODE AFTER");
  }
  return true;
}

static bool cmdFt8x7YsetmodeqArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t modeByte = 0;
  if (!parseHexByteString(line.substring(10), modeByte)) {
    Serial.println("YSETMODEQ -> use hex byte, e.g. 08, 04, 02");
    return true;
  }
  const bool ft817Quiet = currentIsFt817Family();
  const Ft817DebugPollingHold pollingHold(ft817Quiet);
  yaesuCatFlushInput();
  delay(120);
  yaesuCatSetModeRawByte(modeByte);
  Serial.print("YSETMODEQ 0x");
  if (modeByte < 0x10) Serial.print('0');
  Serial.println(modeByte, HEX);
  Serial.println("  quiet wait...");
  delay(ft817Quiet ? 1400 : 600);
  return true;
}

static bool cmdFt8x7YfmctxQuery(const ConsoleInput&) {
  if (!currentIsFt817Family()) {
    Serial.println("YFMCTX? -> FT-817 only");
    return true;
  }
  printYaesuFt817FmContext();
  return true;
}

static bool cmdFt8x7Ytrace(const ConsoleInput& in) {
  const String& upper = in.upper;
  g_yaesuCatTrace = (upper == "YTRACE ON");
  Serial.println(g_yaesuCatTrace ? "YTRACE ON" : "YTRACE OFF");
  return true;
}

static bool cmdFt8x7Ysniff(const ConsoleInput& in) {
  const String& line = in.line;
  uint32_t windowMs = 1000;
  String arg = line.substring(6);
  arg.trim();
  if (arg.length()) windowMs = (uint32_t)constrain(arg.toInt(), 1, 10000);
  bool savedTrace = g_yaesuCatTrace;
  g_yaesuCatTrace = true;
  Serial.print("YSNIFF ");
  Serial.print(windowMs);
  Serial.println(" ms");
  yaesuCatSniff(windowMs);
  g_yaesuCatTrace = savedTrace;
  return true;
}

static bool cmdFt8x7YrxstatusQuery(const ConsoleInput&) {
  uint8_t raw = 0;
  if (!yaesuCatQueryRxStatusRaw(raw, kCatReplyTimeoutMs)) { reportCommandFailure("YRXSTATUS?", "no reply"); return true; }
  Serial.print("YRXSTATUS: 0x");
  if (raw < 0x10) Serial.print('0');
  Serial.println(raw, HEX);
  return true;
}

static bool cmdFt8x7YtxstatusQuery(const ConsoleInput& in) {
  const String& upper = in.upper;
  uint8_t raw = 0;
  if (!yaesuCatQueryTxStatusRaw(raw, kCatReplyTimeoutMs)) {
    reportCommandFailure((upper == "YSTATUS?") ? "YSTATUS?" : "YTXSTATUS?", "no reply");
    return true;
  }
  Serial.print((upper == "YSTATUS?") ? "YSTATUS: 0x" : "YTXSTATUS: 0x");
  if (raw < 0x10) Serial.print('0');
  Serial.println(raw, HEX);
  return true;
}

static bool cmdFt8x7RxtxQuery(const ConsoleInput&) {
  bool tx = false;
  if (!queryRxTxStatus(tx, kCatReplyTimeoutMs)) { reportCommandFailure("RXTX?", "no reply"); return true; }
  Serial.println(tx ? "TX" : "RX");
  return true;
}

static bool cmdFt8x7VolQuery(const ConsoleInput&) {
  if (currentIsFt857Family()) {
    reportNotAvailable("VOL? -> unsupported on verified FT-857/897 path");
    return true;
  }
  int32_t raw = 0;
  if (!yaesuCatQueryVolumeRaw(raw, kCatReplyTimeoutMs)) { reportCommandFailure("VOL?", "no reply"); return true; }
  Serial.print("VOL: ");
  Serial.println(raw);
  return true;
}

static bool cmdFt8x7SqlQuery(const ConsoleInput&) {
  if (currentIsFt857Family()) {
    reportNotAvailable("SQL? -> unsupported on verified FT-857/897 path");
    return true;
  }
  int32_t raw = 0;
  if (!yaesuCatQuerySquelchRaw(raw, kCatReplyTimeoutMs)) { reportCommandFailure("SQL?", "no reply"); return true; }
  Serial.print("SQL: ");
  Serial.println(raw);
  return true;
}

static bool cmdFt8x7VfoToggle(const ConsoleInput&) {
  yaesuCatToggleVfo();
  Serial.println("VFO TOGGLE");
  return true;
}

static bool cmdFt8x7VfoAEqB(const ConsoleInput&) {
  if (!currentIsFt817Family()) {
    Serial.println("VFO A=B -> enabled only for FT-817");
    return true;
  }
  if (!ft8x7CopyActiveVfoToOther()) { reportCommandFailure("VFO A=B", "failed"); return true; }
  Serial.println("A=B");
  if (g_speechEnabled) {
    speakToken("a");
    playSilenceMs(60);
    speakToken("equals");
    playSilenceMs(60);
    speakToken("b");
  }
  return true;
}

static bool cmdFt8x7VfoA(const ConsoleInput&) {
  if (!currentIsFt817Family()) {
    Serial.println("VFO A -> raw FT8x7 VFO select is currently enabled only for FT-817");
    return true;
  }
  yaesuCatSelectVfoA();
  Serial.println("VFO A");
  return true;
}

static bool cmdFt8x7VfoB(const ConsoleInput&) {
  if (!currentIsFt817Family()) {
    Serial.println("VFO B -> raw FT8x7 VFO select is currently enabled only for FT-817");
    return true;
  }
  yaesuCatSelectVfoB();
  Serial.println("VFO B");
  return true;
}

static bool cmdFt8x7PttOn(const ConsoleInput&) {
  yaesuCatSetPtt(true);
  Serial.println("PTT ON");
  return true;
}

static bool cmdFt8x7PttOff(const ConsoleInput&) {
  yaesuCatSetPtt(false);
  Serial.println("PTT OFF");
  return true;
}

static bool cmdFt8x7SplitOn(const ConsoleInput&) {
  yaesuCatSetSplit(true);
  Serial.println("SPLIT ON");
  return true;
}

static bool cmdFt8x7SplitOff(const ConsoleInput&) {
  yaesuCatSetSplit(false);
  Serial.println("SPLIT OFF");
  return true;
}

static bool cmdFt8x7RitOffsetArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t data[4] = {0};
  if (!parseHexNybbleString(line.substring(11), data, 4)) {
    Serial.println("RIT OFFSET -> use 8 hex digits, e.g. 00000123");
    return true;
  }
  yaesuCatSetRitOffsetRaw(data);
  Serial.print("RIT OFFSET RAW: ");
  const uint8_t frame[5] = {data[0], data[1], data[2], data[3], 0xF5};
  yaesuCatPrintFrame(frame);
  Serial.println();
  return true;
}

static bool cmdFt8x7LockdocOn(const ConsoleInput&) {
  yaesuCatSetLockDocumentedRaw(true);
  rememberDialLockState(true);
  Serial.println("LOCKDOC ON -> sent documented raw bytes 00 00 00 00 00");
  return true;
}

static bool cmdFt8x7LockdocOff(const ConsoleInput&) {
  yaesuCatSetLockDocumentedRaw(false);
  rememberDialLockState(false);
  Serial.println("LOCKDOC OFF -> sent documented raw bytes 00 00 00 00 80");
  return true;
}

static bool cmdFt8x7MemWrite(const ConsoleInput&) {
  reportNotAvailable("MEM WRITE -> unsupported on FT8x7 CAT; command disabled to protect radio settings");
  return true;
}

static bool cmdFt8x7MemReadRaw(const ConsoleInput&) {
  reportNotAvailable("MEM READ RAW -> unsupported on FT8x7 CAT; opcode is write-only tone data, not memory read");
  return true;
}

static bool cmdFt8x7AgcArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t modeByte = 0;
  if (!parseHexByteString(line.substring(4), modeByte)) {
    Serial.println("AGC -> use hex byte, e.g. 00 or 02");
    return true;
  }
  yaesuCatSetAgcMode(modeByte);
  Serial.print("AGC 0x");
  if (modeByte < 0x10) Serial.print('0');
  Serial.println(modeByte, HEX);
  return true;
}

static bool cmdFt8x7YcatArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t cmd[5] = {0};
  if (!parseHexNybbleString(line.substring(5), cmd, 5)) {
    Serial.println("YCAT -> use 10 hex digits, e.g. 0000000003");
    return true;
  }
  yaesuCatFlushInput();
  yaesuCatSend5(cmd);
  Serial.print("YCAT SENT: ");
  yaesuCatPrintFrame(cmd);
  Serial.println();
  return true;
}

static bool cmdFt8x7YcatQueryArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t cmd[5] = {0};
  uint8_t rsp[5] = {0};
  if (!parseHexNybbleString(line.substring(6), cmd, 5)) {
    Serial.println("YCAT? -> use 10 hex digits, e.g. 0000000003");
    return true;
  }
  if (!yaesuCatTransact5(cmd, rsp, kCatReplyTimeoutMs)) {
    reportCommandFailure("YCAT?", "no reply");
    return true;
  }
  Serial.print("YCAT RX: ");
  yaesuCatPrintFrame(rsp);
  Serial.println();
  return true;
}

static bool cmdFt8x7Ycat1QueryArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t opcode = 0;
  if (!parseHexByteString(line.substring(7), opcode)) {
    Serial.println("YCAT1? -> use hex byte, e.g. E7 or F7");
    return true;
  }
  const uint8_t cmd[5] = {0x00, 0x00, 0x00, 0x00, opcode};
  uint8_t rsp = 0;
  if (!yaesuCatTransact1(cmd, rsp, kCatReplyTimeoutMs)) {
    reportCommandFailure("YCAT1?", "no reply");
    return true;
  }
  Serial.print("YCAT1 RX 0x");
  if (opcode < 0x10) Serial.print('0');
  Serial.print(opcode, HEX);
  Serial.print(": 0x");
  if (rsp < 0x10) Serial.print('0');
  Serial.println(rsp, HEX);
  return true;
}

static bool cmdFt8x7YsettingsQuery(const ConsoleInput&) {
  // The on/off settings the model keeps.
  struct NamedFlag { const char* name; Ft8x7Flag flag; };
  static const NamedFlag flags[] = {
    {"VOX", Ft8x7Flag::Vox},       {"PROC", Ft8x7Flag::Proc},   {"LOCK", Ft8x7Flag::Lock},
    {"FAST", Ft8x7Flag::FastTuning}, {"NB", Ft8x7Flag::Nb},      {"BK", Ft8x7Flag::BreakIn},
    {"KYR", Ft8x7Flag::Keyer},     {"DSPROW", Ft8x7Flag::DspRow}, {"IFSHIFT", Ft8x7Flag::IfShift},
    {"AMFMDIAL", Ft8x7Flag::AmFmDial},
  };
  for (const NamedFlag& f : flags) {
    if (!yaesuFt8x7HasFlag(f.flag)) continue;
    bool on = false;
    Serial.print(f.name);
    Serial.println(yaesuFt8x7QueryFlag(f.flag, on, 300) ? (on ? " ON" : " OFF") : " --");
  }
  if (!currentIsFt857Family()) return true;
  bool on = false;
  Serial.print("FILTER ");
  Serial.println(yaesuFt8x7QueryFlag(Ft8x7Flag::Filter2, on, 300) ? (on ? "2" : "BUILTIN") : "--");
  Serial.print("KNOB ");
  Serial.println(yaesuFt8x7QueryFlag(Ft8x7Flag::KnobIsSquelch, on, 300) ? (on ? "SQL" : "RFGAIN") : "--");
  YaesuFt857MicEq micEq = YaesuFt857MicEq::Off;
  Serial.print("MICEQ ");
  Serial.println(yaesuFt857QueryMicEq(micEq, 300) ? ft8x7MicEqName(micEq) : "--");
  uint16_t cwSpeed = 0;
  Serial.print("CWSPEED ");
  if (yaesuFt8x7QueryCwLevel(Ft8x7CwLevel::Speed, cwSpeed, 300) == YaesuEepromRead::Ok) Serial.println(cwSpeed);
  else Serial.println("--");
  struct NamedLevel { const char* name; YaesuFt857Level level; };
  static const NamedLevel levels[] = {
    {"AMMIC", YaesuFt857Level::AmMicGain},
    {"DIGGAIN", YaesuFt857Level::DigGain},     {"DIGVOX", YaesuFt857Level::DigVox},
    {"BPF", YaesuFt857Level::BpfWidth},        {"HPF", YaesuFt857Level::HpfCutoff},
    {"LPF", YaesuFt857Level::LpfCutoff},       {"NRLEVEL", YaesuFt857Level::NrLevel},
    {"FMMIC", YaesuFt857Level::FmMicGain},     {"NBLEVEL", YaesuFt857Level::NbLevel},
    {"PKT1200", YaesuFt857Level::Pkt1200},     {"PKT9600", YaesuFt857Level::Pkt9600},
    {"PROCLEVEL", YaesuFt857Level::ProcLevel}, {"SSBMIC", YaesuFt857Level::SsbMicGain},
    {"VOXDELAY", YaesuFt857Level::VoxDelay},   {"VOXGAIN", YaesuFt857Level::VoxGain},
  };
  for (const NamedLevel& l : levels) {
    uint16_t value = 0;
    Serial.print(l.name);
    Serial.print(' ');
    if (yaesuFt857QueryLevel(l.level, value, 300)) Serial.println(value);
    else Serial.println("--");
  }
  int32_t offset = 0;
  Serial.print("RITOFFSET ");
  if (yaesuFt857QueryRitOffsetHz(offset, 300)) Serial.println(offset);
  else Serial.println("--");
  return true;
}

// Few bytes at a time: an FT-897 hung when a logger read 192 bytes every 5 s while the dial
// was being turned (the radio writes its EEPROM as it tunes).
static bool cmdFt8x7YeepromQueryArg(const ConsoleInput& in) {
  const String& line = in.line;
  String args = line.substring(9);
  args.trim();
  const int space = args.indexOf(' ');
  const String addrArg = space < 0 ? args : args.substring(0, space);
  char* endPtr = nullptr;
  const long start = strtol(addrArg.c_str(), &endPtr, 16);
  const long count = space < 0 ? 16 : args.substring(space + 1).toInt();
  if (!addrArg.length() || *endPtr != '\0' || start < 0 || start > 0xFFFF || count < 1 || count > 32) {
    Serial.println("YEEPROM? -> use <start hex> [count 1..32], e.g. YEEPROM? 0068 16");
    return true;
  }
  uint8_t word[2] = {0};
  long wordAddr = -1;
  for (long addr = start; addr < start + count && addr <= 0xFFFF; ++addr) {
    if ((addr - start) % 16 == 0) {
      if (addr != start) Serial.println();
      char buf[8];
      snprintf(buf, sizeof(buf), "%04lX:", addr);
      Serial.print(buf);
    }
    if ((addr & ~1L) != wordAddr) {
      wordAddr = addr & ~1L;
      if (!yaesuCatReadEepromWord((uint16_t)wordAddr, word, 300)) {
        Serial.println(" --");
        reportCommandFailure("YEEPROM?", "no reply");
        return true;
      }
    }
    Serial.print(' ');
    Serial.print(byteToUpperHex(word[addr & 1]));
  }
  Serial.println();
  return true;
}

// CAUTION: writes two EEPROM bytes, at addr and addr + 1. A bad write can wipe the radio's
// memories and calibration, so below FT8X7_EEPROM_PROTECTED_END it needs FORCE.
static bool cmdFt8x7YeepromWriteArg(const ConsoleInput& in) {
  const String& line = in.line;
  String args = line.substring(9);
  args.trim();
  const bool force = upperCopy(args).endsWith(" FORCE");
  if (force) {
    args.remove(args.length() - 6);
    args.trim();
  }
  const int space = args.indexOf(' ');
  const String addrArg = space < 0 ? args : args.substring(0, space);
  char* endPtr = nullptr;
  const long addr = strtol(addrArg.c_str(), &endPtr, 16);
  uint8_t data[2] = {0};
  if (!addrArg.length() || *endPtr != '\0' || addr < 0 || addr > 0xFFFE || space < 0 ||
      !parseTwoHexByteArgs(args.substring(space + 1), data[0], data[1])) {
    Serial.println("YEEPROM! -> use <addr hex> <byte hex> <byte hex> [FORCE], e.g. YEEPROM! 0068 1F 00");
    return true;
  }
  if (addr < FT8X7_EEPROM_PROTECTED_END && !force) {
    char buf[96];
    snprintf(buf, sizeof(buf),
             "YEEPROM! -> 0000..%04X is most likely the calibration; add FORCE to write there",
             (unsigned)(FT8X7_EEPROM_PROTECTED_END - 1));
    Serial.println(buf);
    return true;
  }
  uint8_t txStatus = 0;
  if (!yaesuCatQueryTxStatusRaw(txStatus, 300)) {
    reportCommandFailure("YEEPROM!", "no reply");
    return true;
  }
  if (yaesuCatTxStatusTransmitting(txStatus)) {
    Serial.println("YEEPROM! -> not while transmitting");
    return true;
  }
  yaesuCatWriteEeprom2((uint16_t)addr, data);
  char buf[32];
  snprintf(buf, sizeof(buf), "YEEPROM! %04X: %02X %02X", (unsigned)addr, data[0], data[1]);
  Serial.println(buf);
  return true;
}

static bool cmdFt8x7Yscan1Arg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t first = 0;
  uint8_t last = 0;
  if (!parseTwoHexByteArgs(line.substring(7), first, last)) {
    Serial.println("YSCAN1 -> use two hex bytes, e.g. E0 EF or 00 1F");
    return true;
  }
  if (first > last) {
    uint8_t tmp = first;
    first = last;
    last = tmp;
  }
  Serial.print("YSCAN1 0x");
  if (first < 0x10) Serial.print('0');
  Serial.print(first, HEX);
  Serial.print("..0x");
  if (last < 0x10) Serial.print('0');
  Serial.println(last, HEX);
  for (uint16_t op = first; op <= last; ++op) {
    const uint8_t cmd[5] = {0x00, 0x00, 0x00, 0x00, (uint8_t)op};
    uint8_t rsp = 0;
    Serial.print("  0x");
    if (op < 0x10) Serial.print('0');
    Serial.print(op, HEX);
    Serial.print(" -> ");
    // 0xBC writes the EEPROM and 0xBE is a factory reset.
    if (op == 0xBC || op == 0xBE) {
      Serial.println("skipped");
      continue;
    }
    if (!yaesuCatTransact1(cmd, rsp, 160)) {
      Serial.println("--");
    } else {
      Serial.print("0x");
      if (rsp < 0x10) Serial.print('0');
      Serial.println(rsp, HEX);
    }
    delay(10);
  }
  return true;
}


// Relative and toggle forms of radio settings: what a keypad key does with a
// fixed step, here with the step as an argument.

static bool cmdRound(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  uint32_t stepHz = 500;
  if (upper != "ROUND") {
    if (!parseStepArg(line, upper, "ROUND ", step) || step < 1 || step > 1000000) {
      Serial.println("ROUND -> invalid (use 1..1000000 Hz)");
      return true;
    }
    stepHz = (uint32_t)step;
  }
  uint64_t hz = 0;
  if (!queryFrequency(hz, kCatReplyTimeoutMs)) { reportCommandFailure("ROUND", "no reply"); return true; }
  const uint64_t rounded = RadioFrequency::fromHz(hz).roundedTo(stepHz).hz();
  if (rounded != hz && !applyFrequencyAndTrack(rounded, true)) { reportCommandFailure("ROUND", "failed"); return true; }
  Serial.print("ROUND: ");
  Serial.print(hzToMHzString3(hz));
  Serial.print(" -> ");
  Serial.print(hzToMHzString3(rounded));
  Serial.println(" MHz");
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(rounded));
  rememberAnnouncedFrequency(rounded);
  return true;
}

static bool cmdNrlevelStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  if (!parseStepArg(line, upper, "NRLEVEL STEP ", step)) { Serial.println("NRLEVEL STEP -> use a signed percent, e.g. NRLEVEL STEP 10"); return true; }
  uint16_t raw = 0;
  if (!queryNrLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("NRLEVEL STEP", "no reply"); return true; }
  const int percent = (int)clampInt32((int32_t)levelRawToPercent(raw) + step, 0, 100);
  bool wrote = setNrLevel(levelPercentToRaw(percent));
  if (!wrote) {
    // Some radios take the level only while NR is on.
    bool nrOn = false;
    if (queryNr(nrOn, kCatReplyTimeoutMs) && !nrOn && setNr(true)) wrote = setNrLevel(levelPercentToRaw(percent));
  }
  if (!wrote) { reportCommandFailure("NRLEVEL STEP", "failed"); return true; }
  Serial.print("NRLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  speakFeatureValue("noisereduction", (uint8_t)percent);
  return true;
}

static bool cmdNblevelStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  if (!parseStepArg(line, upper, "NBLEVEL STEP ", step)) { Serial.println("NBLEVEL STEP -> use a signed percent, e.g. NBLEVEL STEP 10"); return true; }
  uint16_t raw = 0;
  if (!queryNbLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("NBLEVEL STEP", "no reply"); return true; }
  const int percent = (int)clampInt32((int32_t)levelRawToPercent(raw) + step, 0, 100);
  if (!setNbLevel(levelPercentToRaw(percent))) { reportCommandFailure("NBLEVEL STEP", "failed"); return true; }
  Serial.print("NBLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  speakTokenPercent("noiseblanker", (uint8_t)percent);
  return true;
}

static bool cmdMonlevelStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  if (!parseStepArg(line, upper, "MONLEVEL STEP ", step)) { Serial.println("MONLEVEL STEP -> use a signed percent, e.g. MONLEVEL STEP 10"); return true; }
  uint16_t raw = 0;
  if (!queryMonitorLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("MONLEVEL STEP", "no reply"); return true; }
  const int percent = (int)clampInt32((int32_t)levelRawToPercent(raw) + step, 0, 100);
  if (!setMonitorLevel(levelPercentToRaw(percent))) { reportCommandFailure("MONLEVEL STEP", "failed"); return true; }
  Serial.print("MONLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  speakFeatureValue("monitor", (uint8_t)percent);
  return true;
}

static bool cmdPbtStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  const bool pbt1Step = upper.startsWith("PBT1 STEP");
  const char* label = pbt1Step ? "PBT1" : "PBT2";
  if (!parseStepArg(line, upper, pbt1Step ? "PBT1 STEP " : "PBT2 STEP ", step)) {
    Serial.print(label);
    Serial.println(" STEP -> use a signed step, e.g. STEP -10");
    return true;
  }
  uint16_t raw = 0;
  if (!(pbt1Step ? queryPbtInner(raw, kCatReplyTimeoutMs) : queryPbtOuter(raw, kCatReplyTimeoutMs))) { reportCommandFailure(label, "no reply"); return true; }
  const int value = (int)clampInt32((int32_t)pbtRawToOffset(raw) + step, -128, 127);
  if (!(pbt1Step ? setPbtInner(pbtOffsetToRaw(value)) : setPbtOuter(pbtOffsetToRaw(value)))) { reportCommandFailure(label, "failed"); return true; }
  Serial.print(label);
  Serial.print(' ');
  Serial.print(value);
  Serial.println(" step");
  speakSignedStepValue("pbt", value);
  return true;
}

static bool cmdRitStep(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  int32_t step = 0;
  if (!parseStepArg(line, upper, "RIT STEP ", step)) { Serial.println("RIT STEP -> use signed Hz, e.g. RIT STEP -100"); return true; }
  int32_t offset = 0;
  if (!queryRitOffsetHz(offset, kCatReplyTimeoutMs)) { reportCommandFailure("RIT STEP", "no reply"); return true; }
  const int32_t hz = clampInt32(offset + step, -9999, 9999);
  if (!setRitOffsetHz(hz)) { reportCommandFailure("RIT STEP", "failed"); return true; }
  Serial.print("RIT ");
  Serial.print(hz);
  Serial.println(" Hz");
  speakRitStateAndOffset(true, hz);
  return true;
}

static bool cmdRitToggle(const ConsoleInput&) {
  bool on = false;
  if (!toggleRitEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("RIT TOGGLE", "failed"); return true; }
  Serial.println(on ? "RIT ON" : "RIT OFF");
  speakTokenState("rit", on);
  return true;
}

static bool cmdMonitorToggle(const ConsoleInput&) {
  bool on = false;
  if (!queryMonitorEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("MONITOR TOGGLE", "no reply"); return true; }
  if (!setMonitorEnabled(!on)) { reportCommandFailure("MONITOR TOGGLE", "failed"); return true; }
  Serial.println(!on ? "MONITOR ON" : "MONITOR OFF");
  if (g_speechEnabled) speakTokenState("monitor", !on);
  return true;
}

static bool cmdTransceiveToggle(const ConsoleInput&) {
  bool on = false;
  if (!queryTransceiveEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("TRANSCEIVE TOGGLE", "no reply"); return true; }
  if (!setTransceiveEnabled(!on)) { reportCommandFailure("TRANSCEIVE TOGGLE", "failed"); return true; }
  Serial.println(!on ? "TRANSCEIVE ON" : "TRANSCEIVE OFF");
  if (g_speechEnabled) speakTokenState("transceiver", !on);
  return true;
}

static bool cmdFilshapeToggle(const ConsoleInput&) {
  bool soft = false;
  if (!queryFilterShape(soft, kCatReplyTimeoutMs)) { reportCommandFailure("FILSHAPE TOGGLE", "no reply"); return true; }
  if (!setFilterShape(!soft)) { reportCommandFailure("FILSHAPE TOGGLE", "failed"); return true; }
  Serial.println(!soft ? "FILSHAPE SOFT" : "FILSHAPE SHARP");
  if (g_speechEnabled) {
    speakLabel("filtershape");
    speakToken(!soft ? "soft" : "sharp");
  }
  return true;
}

static bool cmdFilwidthStep(const ConsoleInput& in) {
  const String& upper = in.upper;
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  if (!queryCurrentFilterSlot(filter) || !queryCurrentModeValue(mode)) { reportCommandFailure("FILWIDTH", "no reply"); return true; }
  int next = (int)filter + (upper == "FILWIDTH NEXT" ? 1 : -1);
  if (next < 1) next = 3;
  if (next > 3) next = 1;
  if (!setMode(mode, (uint8_t)next)) { reportCommandFailure("FILWIDTH", "failed"); return true; }
  Serial.print("FILWIDTH ");
  Serial.println(next);
  if (g_speechEnabled) {
    speakLabel("filterwidth");
    playDigit((uint8_t)next);
  }
  return true;
}


// VFO B as FB with the profile's digit count (11 on Kenwood/Elecraft, 9 on Yaesu).
static bool sendAsciiVfoBFrequency(uint64_t hz) {
  const char* format = currentProfile().commands->vfoBSetFormat;
  char cmd[24];
  snprintf(cmd, sizeof(cmd), format[0] ? format : "FB%011llu;", (unsigned long long)hz);
  return asciiPacketSendCommand(cmd);
}

static bool cmdLfreq(const ConsoleInput&) {
  if (!live.freqValid) { Serial.println("No live frequency yet."); return true; }
  Serial.print("Last live: ");
  Serial.print(hzToMHzString3(live.freqHz));
  Serial.println(" MHz");
  return true;
}

static bool cmdFreqQuery(const ConsoleInput&) {
  if (!refreshLiveFrequency()) { reportCommandFailure("FREQ?", "no reply"); return true; }
  Serial.print("Query FREQ: ");
  Serial.print(hzToMHzString3(live.freqHz));
  Serial.println(" MHz");
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(live.freqHz));
  return true;
}

static bool cmdFreqmhzArg(const ConsoleInput& in) {
  const String& line = in.line;
  double mhz = line.substring(8).toDouble();
  if (mhz <= 0.0) { Serial.println("FREQMHZ -> invalid value"); return true; }
  uint64_t hzSet = (uint64_t)(mhz * 1000000.0 + 0.5);
  if (!applyFrequencyAndTrack(hzSet, true)) { reportCommandFailure("SET FREQ", "no reply"); return true; }
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hzSet));
  return true;
}

static bool cmdFreqhzArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t hzSet = strtoull(line.substring(7).c_str(), nullptr, 10);
  if (hzSet == 0) { Serial.println("FREQHZ -> invalid value"); return true; }
  if (!applyFrequencyAndTrack(hzSet, true)) { reportCommandFailure("SET FREQ", "no reply"); return true; }
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hzSet));
  return true;
}

static bool cmdFreqArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(5).c_str(), nullptr, 10);
  uint64_t hzSet = khz * 1000ULL;
  if (!applyFrequencyAndTrack(hzSet, true)) { reportCommandFailure("SET FREQ", "no reply"); return true; }
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hzSet));
  return true;
}

static bool cmdModeQuery(const ConsoleInput&) {
  if (!refreshLiveMode()) { reportCommandFailure("MODE?", "no reply"); return true; }
  Serial.println(modeToString(live.mode));
  speakMode(live.mode);
  return true;
}

static bool cmdModeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t mode = 0xFF;
  if (!parseConsoleModeToken(line.substring(5), mode) || !applyModeAndTrack(mode, 1)) {
    reportCommandFailure("SET MODE", "failed");
    return true;
  }
  Serial.println("SET MODE -> command sent");
  speakMode(mode);
  return true;
}

static bool cmdFbQuery(const ConsoleInput&) {
  AsciiReply rsp;
  uint64_t hz = 0;
  if (!transactAsciiCommand("FB;", rsp, "FB", kCatReplyTimeoutMs) || !parseAsciiUnsignedResponse(rsp, "FB", hz)) {
    reportCommandFailure("FB?", "no reply");
    return true;
  }
  Serial.print("FB: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  return true;
}

static bool cmdFbmhzArg(const ConsoleInput& in) {
  const String& line = in.line;
  double mhz = line.substring(6).toDouble();
  if (mhz <= 0.0) { Serial.println("FBMHZ -> invalid value"); return true; }
  uint64_t hzSet = (uint64_t)(mhz * 1000000.0 + 0.5);
  if (!sendAsciiVfoBFrequency(hzSet)) { reportCommandFailure("SET FB", "failed"); return true; }
  Serial.println("SET FB -> command sent");
  return true;
}

static bool cmdFbArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(3).c_str(), nullptr, 10);
  uint64_t hzSet = khz * 1000ULL;
  if (!sendAsciiVfoBFrequency(hzSet)) { reportCommandFailure("SET FB", "failed"); return true; }
  Serial.println("SET FB -> command sent");
  return true;
}

static bool cmdIfQuery(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  AsciiReply rsp;
  if (!asciiQueryStatusLine(sp, rsp, kCatReplyTimeoutMs)) { reportCommandFailure("IF?", "no reply"); return true; }
  Serial.print("IF: ");
  Serial.println(rsp.c_str());
  speakDone("if");
  return true;
}

static bool cmdIdQuery(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  AsciiReply rsp;
  if (!asciiQueryIdLine(sp, rsp, kCatReplyTimeoutMs)) { reportCommandFailure("ID?", "no reply"); return true; }
  Serial.print("ID: ");
  printAsciiReplyPayload(rsp, sp.commands->idReplyPrefix);
  speakDone("id");
  return true;
}

static bool cmdOmQuery(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  AsciiReply rsp;
  if (!asciiQueryOmLine(sp, rsp, kCatReplyTimeoutMs)) { reportCommandFailure("OM?", "no reply"); return true; }
  Serial.print("OM: ");
  printAsciiReplyPayload(rsp, sp.commands->omReplyPrefix);
  return true;
}

static bool cmdFrQuery(const ConsoleInput&) {
  AsciiReply rsp;
  if (!transactAsciiCommand("FR;", rsp, "FR", kCatReplyTimeoutMs)) { reportCommandFailure("FR?", "no reply"); return true; }
  Serial.print("FR: ");
  printAsciiReplyPayload(rsp, "FR");
  return true;
}

static bool cmdFr0(const ConsoleInput&) {
  if (!asciiPacketSendCommand("FR0;")) { reportCommandFailure("FR0", "failed"); return true; }
  Serial.println("FR0");
  return true;
}

static bool cmdFtQuery(const ConsoleInput&) {
  AsciiReply rsp;
  if (!transactAsciiCommand("FT;", rsp, "FT", kCatReplyTimeoutMs)) { reportCommandFailure("FT?", "no reply"); return true; }
  Serial.print("FT: ");
  printAsciiReplyPayload(rsp, "FT");
  return true;
}

static bool cmdFtA(const ConsoleInput&) {
  if (!asciiPacketSendCommand("FT0;")) { reportCommandFailure("FT A", "failed"); return true; }
  Serial.println("FT A");
  return true;
}

static bool cmdFtB(const ConsoleInput&) {
  if (!asciiPacketSendCommand("FT1;")) { reportCommandFailure("FT B", "failed"); return true; }
  Serial.println("FT B");
  return true;
}

static bool cmdRx(const ConsoleInput&) {
  if (!asciiPacketSendCommand("RX;")) { reportCommandFailure("RX", "failed"); return true; }
  Serial.println("RX");
  return true;
}

static bool cmdTx(const ConsoleInput&) {
  if (!asciiPacketSendCommand("TX;")) { reportCommandFailure("TX", "failed"); return true; }
  Serial.println("TX");
  return true;
}

static bool cmdAkQuery(const ConsoleInput&) {
  AsciiReply rsp;
  if (!transactAsciiCommand("AK;", rsp, "AK", kCatReplyTimeoutMs)) { reportCommandFailure("AK?", "no reply"); return true; }
  Serial.print("AK: ");
  printAsciiReplyPayload(rsp, "AK");
  return true;
}

static bool cmdSwtArg(const ConsoleInput& in) {
  const String& line = in.line;
  int nn = line.substring(4).toInt();
  if (nn < 0 || nn > 99) { Serial.println("SWT -> invalid (use 00..99)"); return true; }
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "SWT%02d;", nn);
  if (!asciiPacketSendCommand(cmd)) { reportCommandFailure("SWT", "failed"); return true; }
  Serial.print("SENT ");
  Serial.println(cmd);
  return true;
}

static bool cmdSwhArg(const ConsoleInput& in) {
  const String& line = in.line;
  int nn = line.substring(4).toInt();
  if (nn < 0 || nn > 99) { Serial.println("SWH -> invalid (use 00..99)"); return true; }
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "SWH%02d;", nn);
  if (!asciiPacketSendCommand(cmd)) { reportCommandFailure("SWH", "failed"); return true; }
  Serial.print("SENT ");
  Serial.println(cmd);
  return true;
}

static bool cmdSmQuery(const ConsoleInput&) {
  answerSmeterQuery(Serial);
  return true;
}

static bool cmdSwrQuery(const ConsoleInput&) {
  if (currentRadioModel() == RadioModel::Qmx) {
    answerQmxTxMeter(true, Serial);
    return true;
  }
  if (currentProfile().caps.getRxTx) {
    bool tx = false;
    if (queryRxTxStatus(tx) && !tx) { reportTxMeterInReceive("SWR", "swr"); return true; }
  }
  if (!refreshLiveSwr()) { reportCommandFailure("SWR?", "no reply"); return true; }
  const String swr = printSwr(live.swrRaw, false);
  if (g_speechEnabled) {
    speakLabel("swr");
    speakDigitsAndPoint(swr);
  }
  return true;
}

static bool cmdPoQuery(const ConsoleInput&) {
  if (currentRadioModel() == RadioModel::Qmx) {
    answerQmxTxMeter(false, Serial);
    return true;
  }
  if (!refreshLivePower()) { reportCommandFailure("PO?", "no reply"); return true; }
  Serial.println(live.powerRaw);
  if (g_speechEnabled) {
    speakLabel("power");
    speakDigitsAndPoint(String(live.powerRaw));
  }
  return true;
}

// PAVOLT? and PAVOLT <V>: the QMX's Max. PA voltage.
static bool cmdPavolt(const ConsoleInput& in) {
  answerQmxPaVolt(in.line, in.upper, Serial);
  return true;
}

static bool cmdRfpowerQuery(const ConsoleInput&) {
  uint16_t tenths = 0;
  if (reportFeatureFailure(rfPowerQuery(tenths), "RFPOWER?")) return true;
  Serial.println(rfPowerText(tenths));
  speakRfPower(tenths);
  return true;
}

static bool cmdRfpowerArg(const ConsoleInput& in) {
  const String& upper = in.upper;
  uint16_t min = 0;
  uint16_t max = 0;
  long watts = 0;
  if (rfPowerRange(min, max) && !parseRangedIntArg(upper, "RFPOWER ", min, max, watts)) {
    Serial.print("RFPOWER -> invalid (use ");
    Serial.print((int)min);
    Serial.print("..");
    Serial.print((int)max);
    Serial.println(" W)");
    return true;
  }
  uint16_t tenths = 0;
  if (reportFeatureFailure(rfPowerSet((uint16_t)watts, tenths), "RFPOWER")) return true;
  Serial.println(rfPowerText(tenths));
  speakRfPower(tenths);
  return true;
}

static bool cmdTunerQuery(const ConsoleInput&) {
  bool on = false;
  if (!queryTuner(on, kCatReplyTimeoutMs)) { reportCommandFailure("TUNER?", "no reply"); return true; }
  Serial.println(on ? "TUNER ON" : "TUNER OFF");
  speakTokenState("tuner", on);
  return true;
}

static bool cmdTunerOn(const ConsoleInput&) {
  if (!setTuner(true)) { reportCommandFailure("TUNER ON", "failed"); return true; }
  Serial.println("TUNER ON");
  speakTokenState("tuner", true);
  return true;
}

static bool cmdTunerOff(const ConsoleInput&) {
  if (!setTuner(false)) { reportCommandFailure("TUNER OFF", "failed"); return true; }
  Serial.println("TUNER OFF");
  speakTokenState("tuner", false);
  return true;
}

static bool cmdTunerToggle(const ConsoleInput&) {
  bool on = false;
  if (!queryTuner(on, kCatReplyTimeoutMs)) { reportCommandFailure("TUNER TOGGLE", "no reply"); return true; }
  if (!setTuner(!on)) { reportCommandFailure("TUNER TOGGLE", "failed"); return true; }
  Serial.println(!on ? "TUNER ON" : "TUNER OFF");
  speakTokenState("tuner", !on);
  return true;
}

static bool cmdTune(const ConsoleInput&) {
  if (!startTune()) { reportCommandFailure("TUNE", "failed"); return true; }
  Serial.println("TUNE");
  speakDone("tune");
  return true;
}

static bool cmdRxtxQuery(const ConsoleInput&) {
  bool tx = false;
  if (!queryRxTxStatus(tx, kCatReplyTimeoutMs)) { reportCommandFailure("RXTX?", "no reply"); return true; }
  Serial.println(tx ? "TX" : "RX");
  if (g_speechEnabled) speakToken(tx ? "tx" : "rx");
  return true;
}

static bool cmdTxfreqQuery(const ConsoleInput&) {
  uint64_t hz = 0;
  if (!queryTxFrequency(hz, kCatReplyTimeoutMs)) { reportCommandFailure("TXFREQ?", "no reply"); return true; }
  Serial.print("TXFREQ: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hz));
  return true;
}

static bool cmdVfoA(const ConsoleInput&) {
  if (!selectVfoA()) { reportCommandFailure("VFO A", "failed"); return true; }
  Serial.println("VFO A");
  speakDone("vfo a");
  return true;
}

static bool cmdVfoB(const ConsoleInput&) {
  if (!selectVfoB()) { reportCommandFailure("VFO B", "failed"); return true; }
  Serial.println("VFO B");
  speakDone("vfo b");
  return true;
}

static bool cmdMainQuery(const ConsoleInput&) {
  uint64_t hz = 0;
  if (!queryVfoFrequency(true, hz, kCatReplyTimeoutMs)) { reportCommandFailure("MAIN?", "no reply"); return true; }
  Serial.print("MAIN: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hz));
  return true;
}

static bool cmdSubQuery(const ConsoleInput&) {
  uint64_t hz = 0;
  if (!queryVfoFrequency(false, hz, kCatReplyTimeoutMs)) { reportCommandFailure("SUB?", "no reply"); return true; }
  Serial.print("SUB: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  if (g_speechEnabled) speakDigitsAndPoint(hzToMHzString3(hz));
  return true;
}

static bool cmdMainModeQuery(const ConsoleInput&) {
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  if (!queryVfoMode(true, mode, filter, kCatReplyTimeoutMs)) { reportCommandFailure("MAIN MODE?", "no reply"); return true; }
  Serial.print("MAIN MODE: ");
  Serial.println(modeToString(mode));
  speakMode(mode);
  return true;
}

static bool cmdSubModeQuery(const ConsoleInput&) {
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  if (!queryVfoMode(false, mode, filter, kCatReplyTimeoutMs)) { reportCommandFailure("SUB MODE?", "no reply"); return true; }
  Serial.print("SUB MODE: ");
  Serial.println(modeToString(mode));
  speakMode(mode);
  return true;
}

static bool cmdMainModeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t mode = 0xFF;
  if (!parseConsoleModeToken(line.substring(10), mode) || !setVfoMode(true, mode, 1)) { reportCommandFailure("MAIN MODE", "failed"); return true; }
  Serial.println("MAIN MODE -> command sent");
  return true;
}

static bool cmdSubModeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t mode = 0xFF;
  if (!parseConsoleModeToken(line.substring(9), mode) || !setVfoMode(false, mode, 1)) { reportCommandFailure("SUB MODE", "failed"); return true; }
  Serial.println("SUB MODE -> command sent");
  return true;
}

static bool cmdMainArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(5).c_str(), nullptr, 10);
  if (!setVfoFrequency(true, khz * 1000ULL)) { reportCommandFailure("MAIN", "failed"); return true; }
  return true;
}

static bool cmdSubArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(4).c_str(), nullptr, 10);
  if (!setVfoFrequency(false, khz * 1000ULL)) { reportCommandFailure("SUB", "failed"); return true; }
  return true;
}

static bool cmdVfoaQuery(const ConsoleInput&) {
  uint64_t hz = 0;
  if (!queryVfoFrequency(true, hz, kCatReplyTimeoutMs)) { reportCommandFailure("VFOA?", "no reply"); return true; }
  Serial.print("VFOA: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  speakVfoFrequency('A', hz);
  return true;
}

static bool cmdVfobQuery(const ConsoleInput&) {
  uint64_t hz = 0;
  if (!queryVfoFrequency(false, hz, kCatReplyTimeoutMs)) { reportCommandFailure("VFOB?", "no reply"); return true; }
  Serial.print("VFOB: ");
  Serial.print(hzToMHzString3(hz));
  Serial.println(" MHz");
  speakVfoFrequency('B', hz);
  return true;
}

static bool cmdVfoaModeQuery(const ConsoleInput&) {
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  if (!queryVfoMode(true, mode, filter, kCatReplyTimeoutMs)) { reportCommandFailure("VFOA MODE?", "no reply"); return true; }
  Serial.print("VFOA MODE: ");
  Serial.println(modeToString(mode));
  speakMode(mode);
  return true;
}

static bool cmdVfobModeQuery(const ConsoleInput&) {
  uint8_t mode = 0xFF;
  uint8_t filter = 0xFF;
  if (!queryVfoMode(false, mode, filter, kCatReplyTimeoutMs)) { reportCommandFailure("VFOB MODE?", "no reply"); return true; }
  Serial.print("VFOB MODE: ");
  Serial.println(modeToString(mode));
  speakMode(mode);
  return true;
}

static bool cmdVfoaModeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t mode = 0xFF;
  if (!parseConsoleModeToken(line.substring(10), mode) || !setVfoMode(true, mode, 1)) { reportCommandFailure("VFOA MODE", "failed"); return true; }
  Serial.println("VFOA MODE -> command sent");
  return true;
}

static bool cmdVfobModeArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint8_t mode = 0xFF;
  if (!parseConsoleModeToken(line.substring(10), mode) || !setVfoMode(false, mode, 1)) { reportCommandFailure("VFOB MODE", "failed"); return true; }
  Serial.println("VFOB MODE -> command sent");
  return true;
}

static bool cmdVfoahzArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t hzSet = strtoull(line.substring(7).c_str(), nullptr, 10);
  if (!setVfoFrequency(true, hzSet)) { reportCommandFailure("VFOA", "failed"); return true; }
  return true;
}

static bool cmdVfobhzArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t hzSet = strtoull(line.substring(7).c_str(), nullptr, 10);
  if (!setVfoFrequency(false, hzSet)) { reportCommandFailure("VFOB", "failed"); return true; }
  return true;
}

static bool cmdVfoaArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(5).c_str(), nullptr, 10);
  uint64_t hzSet = khz * 1000ULL;
  if (!setVfoFrequency(true, hzSet)) { reportCommandFailure("VFOA", "failed"); return true; }
  return true;
}

static bool cmdVfobArg(const ConsoleInput& in) {
  const String& line = in.line;
  uint64_t khz = strtoull(line.substring(5).c_str(), nullptr, 10);
  uint64_t hzSet = khz * 1000ULL;
  if (!setVfoFrequency(false, hzSet)) { reportCommandFailure("VFOB", "failed"); return true; }
  return true;
}

static bool cmdSplitQuery(const ConsoleInput&) {
  bool on = false;
  if (!querySplit(on, kCatReplyTimeoutMs)) { reportCommandFailure("SPLIT?", "no reply"); return true; }
  Serial.println(on ? "SPLIT ON" : "SPLIT OFF");
  speakTokenState("split", on);
  return true;
}

static bool cmdSplitOn(const ConsoleInput&) {
  if (!setSplit(true)) { reportCommandFailure("SPLIT ON", "failed"); return true; }
  Serial.println("SPLIT ON");
  speakTokenState("split", true);
  return true;
}

static bool cmdSplitOff(const ConsoleInput&) {
  if (!setSplit(false)) { reportCommandFailure("SPLIT OFF", "failed"); return true; }
  Serial.println("SPLIT OFF");
  speakTokenState("split", false);
  return true;
}

static bool cmdRitQuery(const ConsoleInput&) {
  bool on = false;
  int32_t offset = 0;
  if (!queryRitEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("RIT?", "no reply"); return true; }
  if (!queryRitOffsetHz(offset, kCatReplyTimeoutMs)) {
    Serial.println(on ? "RIT ON" : "RIT OFF");
    speakTokenState("rit", on);
    return true;
  }
  Serial.print(on ? "RIT ON " : "RIT OFF ");
  Serial.print(offset);
  Serial.println(" Hz");
  speakRitStateAndOffset(on, offset);
  return true;
}

static bool cmdRitOn(const ConsoleInput&) {
  if (!setRitEnabled(true)) { reportCommandFailure("RIT ON", "failed"); return true; }
  Serial.println("RIT ON");
  speakTokenState("rit", true);
  return true;
}

static bool cmdRitOff(const ConsoleInput&) {
  if (!setRitEnabled(false)) { reportCommandFailure("RIT OFF", "failed"); return true; }
  Serial.println("RIT OFF");
  speakTokenState("rit", false);
  return true;
}

static bool cmdRitArg(const ConsoleInput& in) {
  const String& line = in.line;
  int32_t hz = line.substring(4).toInt();
  if (hz < -9999 || hz > 9999) { Serial.println("RIT -> invalid (use -9999..9999 Hz)"); return true; }
  if (!setRitOffsetHz(hz)) { reportCommandFailure("RIT", "failed"); return true; }
  Serial.print("RIT ");
  Serial.print(hz);
  Serial.println(" Hz");
  speakRitStateAndOffset(true, hz);
  return true;
}

static bool cmdPbt1Query(const ConsoleInput&) {
  uint16_t raw = 0;
  if (!queryPbtInner(raw, kCatReplyTimeoutMs)) { reportCommandFailure("PBT1?", "no reply"); return true; }
  Serial.print("PBT1 ");
  Serial.print(pbtRawToOffset(raw));
  Serial.println(" step");
  speakSignedStepValue("pbt", pbtRawToOffset(raw));
  return true;
}

static bool cmdPbt2Query(const ConsoleInput&) {
  uint16_t raw = 0;
  if (!queryPbtOuter(raw, kCatReplyTimeoutMs)) { reportCommandFailure("PBT2?", "no reply"); return true; }
  Serial.print("PBT2 ");
  Serial.print(pbtRawToOffset(raw));
  Serial.println(" step");
  speakSignedStepValue("pbt", pbtRawToOffset(raw));
  return true;
}

static bool cmdLockQuery(const ConsoleInput&) {
  bool on = false;
  if (!queryDialLock(on, kCatReplyTimeoutMs)) { reportCommandFailure("LOCK?", "no reply"); return true; }
  Serial.println(on ? "LOCK ON" : "LOCK OFF");
  speakTokenState("lock", on);
  return true;
}

static bool cmdLockOn(const ConsoleInput&) {
  if (!setDialLock(true)) { reportCommandFailure("LOCK ON", "failed"); return true; }
  Serial.println("LOCK ON");
  speakTokenState("lock", true);
  return true;
}

static bool cmdLockOff(const ConsoleInput&) {
  if (!setDialLock(false)) { reportCommandFailure("LOCK OFF", "failed"); return true; }
  Serial.println("LOCK OFF");
  speakTokenState("lock", false);
  return true;
}

static bool cmdLockToggle(const ConsoleInput&) {
  bool on = false;
  if (!queryDialLock(on, kCatReplyTimeoutMs)) { reportCommandFailure("LOCK TOGGLE", "no reply"); return true; }
  if (!setDialLock(!on)) { reportCommandFailure("LOCK TOGGLE", "failed"); return true; }
  Serial.println(!on ? "LOCK ON" : "LOCK OFF");
  speakTokenState("lock", !on);
  return true;
}

static bool cmdFilshapeQuery(const ConsoleInput&) {
  bool soft = false;
  if (!queryFilterShape(soft, kCatReplyTimeoutMs)) { reportCommandFailure("FILSHAPE?", "no reply"); return true; }
  Serial.println(soft ? "FILSHAPE SOFT" : "FILSHAPE SHARP");
  if (g_speechEnabled) {
    speakLabel("filtershape");
    speakToken(soft ? "soft" : "sharp");
  }
  return true;
}

static bool cmdFilshapeSharp(const ConsoleInput&) {
  if (!setFilterShape(false)) { reportCommandFailure("FILSHAPE SHARP", "failed"); return true; }
  Serial.println("FILSHAPE SHARP");
  if (g_speechEnabled) {
    speakLabel("filtershape");
    speakToken("sharp");
  }
  return true;
}

static bool cmdFilshapeSoft(const ConsoleInput&) {
  if (!setFilterShape(true)) { reportCommandFailure("FILSHAPE SOFT", "failed"); return true; }
  Serial.println("FILSHAPE SOFT");
  if (g_speechEnabled) {
    speakLabel("filtershape");
    speakToken("soft");
  }
  return true;
}

static bool cmdFilwidthQuery(const ConsoleInput&) {
  uint8_t filter = 0xFF;
  if (!queryCurrentFilterSlot(filter)) { reportCommandFailure("FILWIDTH?", "no reply"); return true; }
  Serial.print("FILWIDTH ");
  Serial.println((int)filter);
  if (g_speechEnabled) {
    speakLabel("filterwidth");
    playDigit(filter);
  }
  return true;
}

static bool cmdMonitorQuery(const ConsoleInput&) {
  bool on = false;
  if (!queryMonitorEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("MONITOR?", "no reply"); return true; }
  Serial.println(on ? "MONITOR ON" : "MONITOR OFF");
  if (g_speechEnabled) speakTokenState("monitor", on);
  return true;
}

static bool cmdMonitorOn(const ConsoleInput&) {
  if (!setMonitorEnabled(true)) { reportCommandFailure("MONITOR ON", "failed"); return true; }
  Serial.println("MONITOR ON");
  if (g_speechEnabled) speakTokenState("monitor", true);
  return true;
}

static bool cmdMonitorOff(const ConsoleInput&) {
  if (!setMonitorEnabled(false)) { reportCommandFailure("MONITOR OFF", "failed"); return true; }
  Serial.println("MONITOR OFF");
  if (g_speechEnabled) speakTokenState("monitor", false);
  return true;
}

static bool cmdMonlevelQuery(const ConsoleInput&) {
  uint16_t raw = 0;
  if (!queryMonitorLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("MONLEVEL?", "no reply"); return true; }
  Serial.print("MONLEVEL ");
  Serial.print((int)levelRawToPercent(raw));
  Serial.println("%");
  speakFeatureValue("monitor", levelRawToPercent(raw));
  return true;
}

static bool cmdTransceiveQuery(const ConsoleInput&) {
  bool on = false;
  if (!queryTransceiveEnabled(on, kCatReplyTimeoutMs)) { reportCommandFailure("TRANSCEIVE?", "no reply"); return true; }
  Serial.println(on ? "TRANSCEIVE ON" : "TRANSCEIVE OFF");
  if (g_speechEnabled) speakTokenState("transceiver", on);
  return true;
}

static bool cmdNrlevelQuery(const ConsoleInput&) {
  uint16_t raw = 0;
  if (!queryNrLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("NRLEVEL?", "no reply"); return true; }
  Serial.print("NRLEVEL ");
  Serial.print((int)levelRawToPercent(raw));
  Serial.println("%");
  speakFeatureValue("noisereduction", levelRawToPercent(raw));
  return true;
}

static bool cmdNrlevelArg(const ConsoleInput& in) {
  const String& line = in.line;
  int percent = line.substring(8).toInt();
  if (percent < 0 || percent > 100) { Serial.println("NRLEVEL -> invalid (use 0..100)"); return true; }
  if (!setNrLevel(levelPercentToRaw(percent))) { reportCommandFailure("NRLEVEL", "failed"); return true; }
  Serial.print("NRLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  speakFeatureValue("noisereduction", (uint8_t)percent);
  return true;
}

static bool cmdNblevelQuery(const ConsoleInput&) {
  uint16_t raw = 0;
  if (!queryNbLevel(raw, kCatReplyTimeoutMs)) { reportCommandFailure("NBLEVEL?", "no reply"); return true; }
  Serial.print("NBLEVEL ");
  Serial.print((int)levelRawToPercent(raw));
  Serial.println("%");
  if (g_speechEnabled) {
    speakLabel("noiseblanker");
    speakNumber(String((int)levelRawToPercent(raw)));
    playSilenceMs(60);
    speakToken("percent");
  }
  return true;
}

static bool cmdNblevelArg(const ConsoleInput& in) {
  const String& line = in.line;
  int percent = line.substring(8).toInt();
  if (percent < 0 || percent > 100) { Serial.println("NBLEVEL -> invalid (use 0..100)"); return true; }
  if (!setNbLevel(levelPercentToRaw(percent))) { reportCommandFailure("NBLEVEL", "failed"); return true; }
  Serial.print("NBLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  if (g_speechEnabled) {
    speakLabel("noiseblanker");
    speakNumber(String(percent));
    playSilenceMs(60);
    speakToken("percent");
  }
  return true;
}

static bool cmdPbt1Arg(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  String arg = upper.substring(5);
  int value = (arg == "CENTER") ? 0 : line.substring(5).toInt();
  if (arg != "CENTER" && (value < -128 || value > 127)) { Serial.println("PBT1 -> invalid (use CENTER or -128..127)"); return true; }
  if (!setPbtInner(pbtOffsetToRaw(value))) { reportCommandFailure("PBT1", "failed"); return true; }
  Serial.print("PBT1 ");
  Serial.print(value);
  Serial.println(" step");
  speakSignedStepValue("pbt", value);
  return true;
}

static bool cmdPbt2Arg(const ConsoleInput& in) {
  const String& line = in.line;
  const String& upper = in.upper;
  String arg = upper.substring(5);
  int value = (arg == "CENTER") ? 0 : line.substring(5).toInt();
  if (arg != "CENTER" && (value < -128 || value > 127)) { Serial.println("PBT2 -> invalid (use CENTER or -128..127)"); return true; }
  if (!setPbtOuter(pbtOffsetToRaw(value))) { reportCommandFailure("PBT2", "failed"); return true; }
  Serial.print("PBT2 ");
  Serial.print(value);
  Serial.println(" step");
  speakSignedStepValue("pbt", value);
  return true;
}

static bool cmdFilwidthArg(const ConsoleInput& in) {
  const String& line = in.line;
  int filter = line.substring(9).toInt();
  uint8_t mode = 0xFF;
  if (filter < 1 || filter > 3) { Serial.println("FILWIDTH -> invalid (use 1..3)"); return true; }
  if (!queryCurrentModeValue(mode)) { Serial.println("FILWIDTH -> no mode"); return true; }
  if (!setMode(mode, (uint8_t)filter)) { reportCommandFailure("FILWIDTH", "failed"); return true; }
  Serial.print("FILWIDTH ");
  Serial.println(filter);
  if (g_speechEnabled) {
    speakLabel("filterwidth");
    playDigit((uint8_t)filter);
  }
  return true;
}

static bool cmdMonlevelArg(const ConsoleInput& in) {
  const String& line = in.line;
  int percent = line.substring(9).toInt();
  if (percent < 0 || percent > 100) { Serial.println("MONLEVEL -> invalid (use 0..100)"); return true; }
  if (!setMonitorLevel(levelPercentToRaw(percent))) { reportCommandFailure("MONLEVEL", "failed"); return true; }
  Serial.print("MONLEVEL ");
  Serial.print(percent);
  Serial.println("%");
  speakFeatureValue("monitor", (uint8_t)percent);
  return true;
}

static bool cmdTransceiveOn(const ConsoleInput&) {
  if (!setTransceiveEnabled(true)) { reportCommandFailure("TRANSCEIVE ON", "failed"); return true; }
  Serial.println("TRANSCEIVE ON");
  if (g_speechEnabled) speakTokenState("transceiver", true);
  return true;
}

static bool cmdTransceiveOff(const ConsoleInput&) {
  if (!setTransceiveEnabled(false)) { reportCommandFailure("TRANSCEIVE OFF", "failed"); return true; }
  Serial.println("TRANSCEIVE OFF");
  if (g_speechEnabled) speakTokenState("transceiver", false);
  return true;
}

static bool cmdPsQuery(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  bool on = false;
  if (!asciiQueryPowerState(sp, on, kCatReplyTimeoutMs)) { reportCommandFailure("PS?", "no reply"); return true; }
  Serial.println(on ? "PS ON" : "PS OFF");
  if (g_speechEnabled) speakTokenState("ps", on);
  return true;
}

static bool cmdPsOn(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  if (!asciiSetPowerState(sp, true)) { reportCommandFailure("PS ON", "failed"); return true; }
  Serial.println("PS ON");
  if (g_speechEnabled) speakTokenState("ps", true);
  return true;
}

static bool cmdPsOff(const ConsoleInput&) {
  const RadioProfile& sp = currentProfile();
  if (!asciiSetPowerState(sp, false)) { reportCommandFailure("PS OFF", "failed"); return true; }
  Serial.println("PS OFF");
  if (g_speechEnabled) speakTokenState("ps", false);
  return true;
}

static bool cmdSplitToggle(const ConsoleInput&) {
  bool on = false;
  if (!querySplit(on, kCatReplyTimeoutMs)) { reportCommandFailure("SPLIT TOGGLE", "no reply"); return true; }
  if (!setSplit(!on)) { reportCommandFailure("SPLIT TOGGLE", "failed"); return true; }
  Serial.println(!on ? "SPLIT ON" : "SPLIT OFF");
  speakTokenState("split", !on);
  return true;
}


static bool cmdBankNext(const ConsoleInput&) {
  uint8_t nextBank = (uiGetBank() >= 9) ? 1 : (uint8_t)(uiGetBank() + 1);
  uiSetBank(nextBank);
  Serial.print("OK BANK ");
  Serial.println((int)nextBank);
  speakBankNumber();
  return true;
}

static bool cmdBankPrev(const ConsoleInput&) {
  uint8_t prevBank = (uiGetBank() <= 1) ? 9 : (uint8_t)(uiGetBank() - 1);
  uiSetBank(prevBank);
  Serial.print("OK BANK ");
  Serial.println((int)prevBank);
  speakBankNumber();
  return true;
}

static bool cmdBankArg(const ConsoleInput& in) {
  const String& line = in.line;
  int b = line.substring(5).toInt();
  if (b < 1 || b > 9) { Serial.println("BANK -> invalid (use 1..9)"); speakError(); return true; }
  uiSetBank((uint8_t)b);
  Serial.print("OK BANK ");
  Serial.println((int)b);
  speakBankNumber();
  return true;
}


// Keeps polling off the radio line while the device restarts into the bootloader.
static constexpr uint32_t BOOTLOADER_POLL_HOLD_MS = 5000;

static bool handleHamtrcServiceCommand(const String& upper) {
  if (upper == "HAMTRC?") {
    Serial.print("LX1WJ-HAMTRC;protocol=1;chip=esp32;version=");
    Serial.println(HAMTRC_FIRMWARE_VERSION);
    return true;
  }

  if (upper == "USB?") {
    usbHostPrintStatus(Serial);
    return true;
  }

  if (upper == "HAMTRC_BOOTLOADER") {
    if (g_audioPlaying) audioAbortNow();
    holdPollingForMs(BOOTLOADER_POLL_HOLD_MS);
    serialTransportFlushInput();
    serialTransportFlushOutput();
    Serial.println("OK HAMTRC_BOOTLOADER;action=restarting");
    Serial.flush();
    delay(200);
    ESP.restart();
    return true;
  }

  return false;
}

// The end of a NanoVNA job started from the console, after its own lines.
static void reportNanoVnaConsoleJob(const NanoVnaResult& result) {
  Serial.print("VNA -> ");
  Serial.println(nanoVnaStatusName(result.status));
}

static void reportNanoVnaNotStarted(NanoVnaStatus status, Print& output) {
  if (status == NanoVnaStatus::Ok) return;
  output.print("VNA -> ");
  output.println(nanoVnaStatusName(status));
}

// The NanoVNA on the console:
// VNA? the setup and last result, VNASCAN a measurement as on the keys, VNAREGION? and
// VNAREGION <1-3> the IARU region of the band presets, VNA <command> any shell command as typed
// (the F V2 has upper-case ones, such as SN), its reply printed.
static bool handleNanoVnaServiceCommand(const String& line, const String& upper, Print& output) {
  if (upper == "VNA?") {
    nanoVnaPrintStatus(output);
    return true;
  }
  if (upper == "VNAREGION?") {
    output.printf("VNAREGION: %u\n", (unsigned)nanoVnaSetup().region);
    return true;
  }
  if (upper == "VNAREGION" || upper.startsWith("VNAREGION ")) {
    String value = upper.substring(10);
    value.trim();
    if (value.length() != 1 || !nanoVnaRegionValid((uint8_t)(value[0] - '0'))) {
      output.println("VNAREGION -> usage: VNAREGION 1|2|3");
      return true;
    }
    nanoVnaSetRegion((NanoVnaRegion)(value[0] - '0'));
    output.println("VNAREGION -> ok");
    return true;
  }
  if (upper == "VNASCAN") {
    reportNanoVnaNotStarted(nanoVnaStartMeasure(reportNanoVnaConsoleJob), output);
    return true;
  }
  if (!upper.startsWith("VNA ")) return false;
  String command = line.substring(4);
  command.trim();
  if (!command.length()) {
    output.println("VNA -> usage: VNA <shell command>");
    return true;
  }
  reportNanoVnaNotStarted(nanoVnaStartRaw(command.c_str(), output, reportNanoVnaConsoleJob), output);
  return true;
}

// ---- The command table ----

// A command handler: true when it took the line, false when it declined it (a bad argument).
using ConsoleHandler = bool (*)(const ConsoleInput&);

struct ConsoleCommand {
  const char* pattern;  // nullptr for a family
  ConsoleMatch match;
  ConsoleScope scope;
  ConsoleHandler handler;
};

// The family handlers take the line, the upper-case line, or both.
template <bool (*Handler)(const String&)>
static bool runFamily(const ConsoleInput& in) {
  return Handler(in.upper);
}

template <bool (*Handler)(const String&, const String&)>
static bool runFamily(const ConsoleInput& in) {
  return Handler(in.line, in.upper);
}

// In the order the commands are tried (ui_console_commands.inc).
static constexpr ConsoleCommand kConsoleCommands[] = {
#define CONSOLE_WORD(handler, pattern, match, scope) {pattern, ConsoleMatch::match, ConsoleScope::scope, handler},
#define CONSOLE_FAMILY(handler, scope) {nullptr, ConsoleMatch::Family, ConsoleScope::scope, runFamily<handler>},
#include "ui_console_commands.inc"
#undef CONSOLE_WORD
#undef CONSOLE_FAMILY
};

void processCommand(String line) {
  line.trim();
  if (!line.length()) return;
  // A timeout left by background polling must not be blamed on this command.
  clearRadioReplyTimeout();
  s_writesBeforeCommand = serialTransportWriteCount();

  String upper = upperCopy(line);
  if (handleHamtrcServiceCommand(upper)) return;
  if (handleNanoVnaServiceCommand(line, upper, Serial)) return;

  // Typed input interrupts speech like a key press does. Keypad-issued commands
  // were already interrupted at the key press and may have queued their label.
  if (!g_keypadExecuting) audioAbortNow();

  Serial.print("> ");
  Serial.println(line);

  const ConsoleInput in{line, upper};
  const RadioProfile& profile = currentProfile();
  // The first command for this radio that takes the line runs. A word command only for other
  // radios is kept for the answer below; one for this radio that declined (a bad argument) means
  // the line is unknown here rather than not available.
  const ConsoleCommand* elsewhere = nullptr;
  bool declinedHere = false;
  for (const ConsoleCommand& command : kConsoleCommands) {
    const bool family = command.match == ConsoleMatch::Family;
    if (!family && !consolePatternMatches(command.pattern, command.match, upper.c_str())) continue;
    if (!consoleScopeIncludes(command.scope, profile)) {
      if (!family && !elsewhere) elsewhere = &command;
      continue;
    }
    if (command.handler(in)) return;
    if (!family) declinedHere = true;
  }
  if (elsewhere && !declinedHere) {
    reportNotAvailable((upper + " -> " + consoleScopeRadios(elsewhere->scope) + " only").c_str());
    return;
  }
  Serial.println("Unknown. Type HELP");
}

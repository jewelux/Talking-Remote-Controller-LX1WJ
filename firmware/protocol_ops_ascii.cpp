#include "protocol_ops_ascii.h"

#include "cat_setting_codec.h"
#include "ft8x7_codec.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii_internal.h"
#include "radio_protocol.h"
#include "transport_serial.h"

static bool asciiParseOnOffResponse(const AsciiReply& line, const char* prefix, bool& onOut) {
  char value[24];
  if (!line.field(strlen(prefix), value, sizeof(value))) return false;
  if (!strcmp(value, "0") || !strcmp(value, "OFF")) { onOut = false; return true; }
  if (!strcmp(value, "1") || !strcmp(value, "ON")) { onOut = true; return true; }
  bool digitsOnly = value[0] != '\0';
  for (const char* c = value; *c; ++c) {
    if (!isDigit(*c)) {
      digitsOnly = false;
      break;
    }
  }
  if (digitsOnly) {
    onOut = strtol(value, nullptr, 10) != 0;
    return true;
  }
  return false;
}

// Whether the profile reads the setting back: the query's own condition, which the setter uses
// to decide between set-and-verify and only sending.
static bool asciiFrequencyReadable(const RadioProfile& sp) {
  return sp.caps.getFreq && sp.commands->freqGet[0];
}
static bool asciiModeReadable(const RadioProfile& sp) {
  return sp.caps.getMode && sp.commands->modeGet[0];
}
static bool asciiSplitReadable(const RadioProfile& sp) {
  return sp.commands->splitGet[0] && sp.commands->splitReplyPrefix[0];
}
static bool asciiNrReadable(const RadioProfile& sp) {
  return sp.caps.getNr && sp.commands->nrGet[0] && sp.commands->nrReplyPrefix[0];
}
static bool asciiNbReadable(const RadioProfile& sp) {
  return sp.caps.getNb && sp.commands->nbGet[0] && sp.commands->nbReplyPrefix[0];
}
static bool asciiNotchReadable(const RadioProfile& sp) {
  return sp.caps.getNotch && sp.commands->notchGet[0] && sp.commands->notchReplyPrefix[0];
}
static bool asciiAutoNotchReadable(const RadioProfile& sp) {
  return sp.caps.getAutoNotch && sp.commands->autoNotchGet[0] && sp.commands->autoNotchReplyPrefix[0];
}
static bool asciiLockReadable(const RadioProfile& sp) {
  return sp.caps.getDialLock && sp.commands->lockGet[0] && sp.commands->lockReplyPrefix[0];
}
static const char* asciiVfoFrequencyGet(const RadioProfile& sp, bool vfoA) {
  return vfoA ? sp.commands->vfoAGet : sp.commands->vfoBGet;
}

static bool asciiQueryRawLine(const char* cmd, const char* prefix, AsciiReply& lineOut, uint32_t timeoutMs) {
  if (!cmd || !cmd[0]) return false;
  return transactAsciiCommand(cmd, lineOut, prefix, timeoutMs);
}

bool asciiQueryFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  if (!asciiFrequencyReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->freqGet, line, sp.commands->freqReplyPrefix, timeoutMs)) return false;
  return parseAsciiUnsignedResponse(line, sp.commands->freqReplyPrefix, hzOut);
}

bool asciiSetFrequency(const RadioProfile& sp, uint64_t hz) {
  if (!sp.caps.setFreq || !sp.commands->freqSetFormat[0]) return false;
  char buf[32];
  snprintf(buf, sizeof(buf), sp.commands->freqSetFormat, (unsigned long long)hz);
  if (!asciiSendSimpleCommand(buf)) return false;
  if (!asciiFrequencyReadable(sp)) return true;
  delay(40);
  uint64_t readHz = 0;
  return asciiQueryFrequency(sp, readHz, kCatReplyTimeoutMs) && readHz == hz;
}

bool asciiQueryMode(const RadioProfile& sp, uint8_t& modeOut, uint32_t timeoutMs) {
  if (!asciiModeReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->modeGet, line, sp.commands->modeReplyPrefix, timeoutMs)) return false;
  char code[8];
  return line.field(strlen(sp.commands->modeReplyPrefix), code, sizeof(code)) &&
         profileInternalModeForCode(sp, code, modeOut);
}

bool asciiSetMode(const RadioProfile& sp, uint8_t mode) {
  if (!sp.caps.setMode || !sp.commands->modeSetFormat[0]) return false;
  const char* code = profileModeCodeForInternal(sp, mode);
  if (!code) return false;
  char cmd[24];
  snprintf(cmd, sizeof(cmd), sp.commands->modeSetFormat, code);
  return asciiSendAndVerifyIfReadable(sp, cmd, asciiModeReadable(sp), asciiQueryMode, mode);
}

// RM5 / RM6 on the FTDX10: RMnPPP000, three meter digits and three zeros (the CAT manual);
// three digits are read too. The same decoding as the ALC meter.
static bool asciiYaesuMeterRaw(const AsciiReply& line, const char* prefix, int32_t& rawOut) {
  uint16_t raw = 0;
  if (!yaesuMeterDecode(line.c_str() + strlen(prefix), raw)) return false;
  rawOut = raw;
  return true;
}

bool asciiQuerySMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  if (!sp.caps.getSmeter || !sp.commands->smeterGet[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->smeterGet, line, sp.commands->smeterReplyPrefix, timeoutMs)) return false;
  return parseAsciiSignedResponse(line, sp.commands->smeterReplyPrefix, rawOut);
}

bool asciiQueryPoMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  if (!sp.caps.getPower || !sp.commands->powerGet[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->powerGet, line, sp.commands->powerReplyPrefix, timeoutMs)) return false;
  if (sp.protocol == PROTO_YAESU_FTDX_ASCII) return asciiYaesuMeterRaw(line, sp.commands->powerReplyPrefix, rawOut);
  return parseAsciiSignedResponse(line, sp.commands->powerReplyPrefix, rawOut);
}

bool asciiQuerySWRRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  if (!sp.caps.getSwr || !sp.commands->swrGet[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->swrGet, line, sp.commands->swrReplyPrefix, timeoutMs)) return false;
  if (sp.protocol == PROTO_YAESU_FTDX_ASCII) return asciiYaesuMeterRaw(line, sp.commands->swrReplyPrefix, rawOut);
  return parseAsciiSignedResponse(line, sp.commands->swrReplyPrefix, rawOut);
}

bool asciiQueryStatusLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs) {
  return asciiQueryRawLine(sp.commands->ifGet, sp.commands->ifReplyPrefix, lineOut, timeoutMs);
}

bool asciiQueryIdLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs) {
  return asciiQueryRawLine(sp.commands->idGet, sp.commands->idReplyPrefix, lineOut, timeoutMs);
}

bool asciiQueryOmLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs) {
  return asciiQueryRawLine(sp.commands->omGet, sp.commands->omReplyPrefix, lineOut, timeoutMs);
}

// PA and RA as settings.frontEnd encodes them (cat_setting_codec.h).
bool asciiQueryPreampLevel(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  const char* cmd = asciiPreampReadCommand(sp.settings.frontEnd);
  if (!sp.caps.getPreamp || !cmd) return false;
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, "PA", timeoutMs)) return false;
  return asciiPreampDecode(sp.settings.frontEnd, sp.settings.preampLevels, line.c_str() + 2, levelOut);
}

bool asciiSetPreampLevel(const RadioProfile& sp, uint8_t level) {
  char cmd[8];
  if (!sp.caps.setPreamp ||
      !asciiPreampEncode(sp.settings.frontEnd, sp.settings.preampLevels, level, cmd, sizeof(cmd))) {
    return false;
  }
  return asciiSendAndVerify(sp, cmd, asciiQueryPreampLevel, level);
}

bool asciiQueryAttStep(const RadioProfile& sp, uint8_t& stepOut, uint32_t timeoutMs) {
  const char* cmd = asciiAttReadCommand(sp.settings.frontEnd);
  if (!sp.caps.getAtt || !cmd) return false;
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, "RA", timeoutMs)) return false;
  return asciiAttDecode(sp.settings.frontEnd, sp.settings.attLevels, line.c_str() + 2, stepOut);
}

bool asciiSetAttStep(const RadioProfile& sp, uint8_t step) {
  char cmd[8];
  if (!sp.caps.setAtt || !asciiAttEncode(sp.settings.frontEnd, sp.settings.attLevels, step, cmd, sizeof(cmd))) {
    return false;
  }
  return asciiSendAndVerify(sp, cmd, asciiQueryAttStep, step);
}

// GT, as the profile's settings.agc encodes it (cat_setting_codec.h).
bool asciiQueryAgc(const RadioProfile& sp, AgcMode& out, uint32_t timeoutMs) {
  const char* cmd = asciiAgcReadCommand(sp.settings.agc);
  if (!sp.caps.getAgc || !cmd) return false;
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, "GT", timeoutMs)) return false;
  return asciiAgcDecode(sp.settings.agc, line.c_str() + 2, out);
}

bool asciiSetAgc(const RadioProfile& sp, AgcMode mode) {
  char cmd[8];
  if (!sp.caps.setAgc || !asciiAgcEncode(sp.settings.agc, mode, cmd, sizeof(cmd))) return false;
  return asciiSendAndVerify(sp, cmd, asciiQueryAgc, mode);
}

// PC in watts (the CAT manuals and PC command reference, Hamlib and flrig; Elecraft's reference
// and Hamlib for the KX2).
bool asciiQueryRfPowerTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs) {
  if (!sp.caps.getRfPower || sp.settings.rfPower == RfPowerEncoding::None) return false;
  AsciiReply line;
  if (!transactAsciiCommand("PC;", line, "PC", timeoutMs)) return false;
  return asciiRfPowerDecode(line.c_str() + 2, tenthsOut);
}

bool asciiSetRfPowerWatts(const RadioProfile& sp, uint16_t watts) {
  char cmd[8];
  if (!sp.caps.setRfPower || sp.settings.rfPower == RfPowerEncoding::None ||
      !asciiRfPowerEncode(watts, cmd, sizeof(cmd))) {
    return false;
  }
  return asciiSendAndVerify(sp, cmd, asciiQueryRfPowerTenths, watts * 10);
}

// RG0 or RG as settings.rfGain says (cat_setting_codec.h rfGainScaleFor for the ranges).
bool asciiQueryRfGainRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs) {
  const char* cmd = rfGainReadCommand(sp.settings.rfGain);
  const char* prefix = rfGainReplyPrefix(sp.settings.rfGain);
  if (!sp.caps.getRfGain || !cmd || !prefix) return false;
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, prefix, timeoutMs)) return false;
  return rfGainDecode(sp.settings.rfGain, line.c_str() + strlen(prefix), rawOut);
}

bool asciiSetRfGainRaw(const RadioProfile& sp, uint16_t raw) {
  char cmd[10];
  if (!sp.caps.setRfGain || !rfGainEncode(sp.settings.rfGain, raw, cmd, sizeof(cmd))) return false;
  return asciiSendAndVerify(sp, cmd, asciiQueryRfGainRaw, raw);
}

// BI and KR, 0 off and 1 on (the FTDX10, FTDX101 and FT-891 CAT manuals, Hamlib newcat).
static bool asciiQueryOnOff(const char* cmd, const char* prefix, bool& onOut, uint32_t timeoutMs) {
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, prefix, timeoutMs)) return false;
  return asciiOnOffDigitDecode(line.c_str() + strlen(prefix), onOut);
}

bool asciiQueryBreakIn(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getBreakIn) return false;
  return asciiQueryOnOff("BI;", "BI", onOut, timeoutMs);
}

bool asciiSetBreakIn(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setBreakIn) return false;
  return asciiSendAndVerify(sp, on ? "BI1;" : "BI0;", asciiQueryBreakIn, on);
}

// ML0nnn, 000 off and 001 on; ML1nnn is its level (the FTDX10, FTDX101 and FT-891 CAT manuals,
// Hamlib newcat).
bool asciiQueryMonitorEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getMonitor) return false;
  AsciiReply line;
  return transactAsciiCommand("ML0;", line, "ML0", timeoutMs) && asciiParseOnOffResponse(line, "ML0", onOut);
}

bool asciiSetMonitorEnabled(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setMonitor) return false;
  return asciiSendAndVerify(sp, on ? "ML0001;" : "ML0000;", asciiQueryMonitorEnabled, on);
}

static bool rxLevelCap(const RadioCapabilities& caps, RxLevel level, bool set) {
  switch (level) {
    case RxLevel::Nr: return set ? caps.setNrLevel : caps.getNrLevel;
    case RxLevel::Nb: return set ? caps.setNbLevel : caps.getNbLevel;
    case RxLevel::Monitor: return set ? caps.setMonitorLevel : caps.getMonitorLevel;
    case RxLevel::Sidetone: return set ? caps.setSidetone : caps.getSidetone;
  }
  return false;
}

// How a radio's level command looks: its code, the digits of the value (1 to 3), its range, and the digits
// of another setting after it, which a set keeps as they are.
struct RxLevelCommand {
  const char* code;
  uint8_t digits;
  uint16_t min;
  uint16_t max;
  uint8_t tailDigits = 0;
};

// Yaesu: the FTDX10, FTDX101 (its main band) and FT-891 CAT manuals, Hamlib newcat. Kenwood: the
// TS-480 PC command reference, the TS-2000 command table, Hamlib ts480.c and ts2000.c.
//
// The sidetone: on the Yaesus the monitor level, ML1 (the FTDX10 and FTDX101 manuals set the CW
// sidetone with MONI LEVEL, the FT-891 Advance Manual with MONITOR). Kenwood menu 13, TX sidetone
// volume, 0 off, 1..9: EX P1 (013) P2 (00) P3 (0) P4 (0) P5 (the TS-480 PC command reference,
// Hamlib ts2000.c). Elecraft ML, 000..060, the level of the current mode, the sidetone in CW (the
// K3S/K3/KX3/KX2 programmer's reference), so radio_features has it as the sidetone in CW and as the
// monitor level in the other modes. Elecraft NL, the DSP blanker 00..21 and the IF blanker, which only the
// K3 has (the reference, Hamlib k3.c).
static bool rxLevelCommand(const RadioProfile& sp, RxLevel level, RxLevelCommand& out) {
  if (sp.protocol == PROTO_ELECRAFT_ASCII) {
    if (level == RxLevel::Nr) return false;
    out = level == RxLevel::Nb ? RxLevelCommand{"NL", 2, 0, 21, 2} : RxLevelCommand{"ML", 3, 0, 60};
    return true;
  }
  const bool kenwood = sp.protocol == PROTO_KENWOOD_ASCII;
  if (!kenwood && sp.protocol != PROTO_YAESU_FTDX_ASCII) return false;
  switch (level) {
    case RxLevel::Nr: out = kenwood ? RxLevelCommand{"RL", 2, 0, 9} : RxLevelCommand{"RL0", 2, 1, 15}; return true;
    case RxLevel::Nb: out = kenwood ? RxLevelCommand{"NL", 3, 1, 10} : RxLevelCommand{"NL0", 3, 0, 10}; return true;
    case RxLevel::Monitor:
      out = kenwood ? RxLevelCommand{"ML", 3, 0, 9} : RxLevelCommand{"ML1", 3, 0, 100};
      return true;
    case RxLevel::Sidetone:
      out = kenwood ? RxLevelCommand{"EX0130000", 1, 0, 9} : RxLevelCommand{"ML1", 3, 0, 100};
      return true;
  }
  return false;
}

bool asciiRxLevelRange(const RadioProfile& sp, RxLevel level, bool set, uint16_t& minOut, uint16_t& maxOut) {
  RxLevelCommand command;
  if (!rxLevelCap(sp.caps, level, set) || !rxLevelCommand(sp, level, command)) return false;
  minOut = command.min;
  maxOut = command.max;
  return true;
}

static uint16_t tailScale(const RxLevelCommand& command) {
  uint16_t scale = 1;
  for (uint8_t i = 0; i < command.tailDigits; ++i) scale *= 10;
  return scale;
}

// The value and, after it, the setting a set keeps.
static bool queryRxLevelCommand(const RxLevelCommand& command, uint16_t& valueOut, uint16_t& tailOut,
                                uint32_t timeoutMs) {
  char cmd[16];
  snprintf(cmd, sizeof(cmd), "%s;", command.code);
  AsciiReply line;
  uint16_t digits = 0;
  if (!transactAsciiCommand(cmd, line, command.code, timeoutMs) ||
      !asciiDigitsDecode(line.c_str() + strlen(command.code), command.digits + command.tailDigits, digits)) {
    return false;
  }
  const uint16_t value = digits / tailScale(command);
  if (value < command.min || value > command.max) return false;
  valueOut = value;
  tailOut = digits % tailScale(command);
  return true;
}

bool asciiQueryRxLevel(const RadioProfile& sp, RxLevel level, uint16_t& valueOut, uint32_t timeoutMs) {
  RxLevelCommand command;
  uint16_t tail = 0;
  return rxLevelCap(sp.caps, level, false) && rxLevelCommand(sp, level, command) &&
         queryRxLevelCommand(command, valueOut, tail, timeoutMs);
}

bool asciiSetRxLevel(const RadioProfile& sp, RxLevel level, uint16_t value) {
  RxLevelCommand command;
  if (!rxLevelCap(sp.caps, level, true) || !rxLevelCommand(sp, level, command)) return false;
  if (value < command.min || value > command.max) return false;
  uint16_t before = 0;
  uint16_t tail = 0;
  if (command.tailDigits && !queryRxLevelCommand(command, before, tail, kCatReplyTimeoutMs)) return false;
  char cmd[16];
  const int len = snprintf(cmd, sizeof(cmd), "%s%0*u;", command.code, command.digits + command.tailDigits,
                           (unsigned)(value * tailScale(command) + tail));
  if (len < 0 || (size_t)len >= sizeof(cmd) || !asciiSendSimpleCommand(cmd)) return false;
  uint16_t readBack = 0;
  return asciiQueryRxLevel(sp, level, readBack, kCatReplyTimeoutMs) && readBack == value;
}

// Kenwood TO, CT, DQ, TN, CN and OS (the TS-2000 PC control command table, the TS-480 PC command
// reference and instruction manual; Hamlib kenwood.c and ts2000.c). The TS-480 has no DQ or OS. TO
// is the tone (encode only) with its tone TN, CT the CTCSS (encode and decode) with its tone CN, DQ
// the DCS; the radio has one of them on at a time. HamTRC sets TN and CN to the same tone, so
// either mode sends it. Read with a single digit (TO, CT, DQ, OS) or two (TN, CN).
namespace {

bool kenwoodQueryDigits(const char* cmd, const char* prefix, size_t n, uint16_t& valueOut, uint32_t timeoutMs) {
  AsciiReply line;
  return transactAsciiCommand(cmd, line, prefix, timeoutMs) && asciiDigitsDecode(line.c_str() + 2, n, valueOut);
}

bool kenwoodQueryOnOff(const char* cmd, const char* prefix, bool& onOut, uint32_t timeoutMs) {
  uint16_t value = 0;
  if (!kenwoodQueryDigits(cmd, prefix, 1, value, timeoutMs) || value > 1) return false;
  onOut = value == 1;
  return true;
}

bool kenwoodHasDcs(const RadioProfile& sp) { return sp.settings.kenwoodTone == KenwoodToneTable::Ts2000; }

// Codes as the Yaesu CT0: 0 off, 1 CTCSS (CT1), 2 tone (TO1), 3 DCS (DQ1, on the TS-2000 only,
// read when both are off). Without the DQ answer the mode is not known, so that is a failure.
bool kenwoodQueryToneCode(const RadioProfile& sp, uint8_t& codeOut, uint32_t timeoutMs) {
  bool tone = false;
  bool ctcss = false;
  if (!kenwoodQueryOnOff("TO;", "TO", tone, timeoutMs) || !kenwoodQueryOnOff("CT;", "CT", ctcss, timeoutMs)) {
    return false;
  }
  bool dcs = false;
  if (!ctcss && !tone && kenwoodHasDcs(sp) && !kenwoodQueryOnOff("DQ;", "DQ", dcs, timeoutMs)) return false;
  codeOut = ctcss ? 1 : tone ? 2 : dcs ? 3 : 0;
  return true;
}

}  // namespace

// CT0n, CN00nnn, OS0n (the FTDX10, FTDX101 and FT-891 CAT manuals, Hamlib newcat); the FTDX101
// main band.
bool asciiQueryToneCode(const RadioProfile& sp, uint8_t& codeOut, uint32_t timeoutMs) {
  if (sp.protocol == PROTO_KENWOOD_ASCII && sp.caps.getTone) return kenwoodQueryToneCode(sp, codeOut, timeoutMs);
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getTone) return false;
  AsciiReply line;
  if (!transactAsciiCommand("CT0;", line, "CT0", timeoutMs)) return false;
  uint16_t code = 0;
  if (!asciiDigitsDecode(line.c_str() + 3, 1, code) || code > 3) return false;
  codeOut = (uint8_t)code;
  return true;
}

bool asciiSetToneCode(const RadioProfile& sp, uint8_t code) {
  if (sp.protocol == PROTO_KENWOOD_ASCII) {
    const bool dcs = kenwoodHasDcs(sp);
    if (!sp.caps.setTone || code > 3 || (code == 3 && (!dcs || !sp.caps.setDcs))) return false;
    // The others go off first, so the radio never has two on.
    char cmd[20];
    snprintf(cmd, sizeof(cmd), "%s%s%s%s", code == 2 ? "" : "TO0;", code == 1 ? "" : "CT0;",
             dcs && code != 3 ? "DQ0;" : "",
             code == 1 ? "CT1;" : code == 2 ? "TO1;" : code == 3 ? "DQ1;" : "");
    return asciiSendAndVerify(sp, cmd, asciiQueryToneCode, code);
  }
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setTone || code > 2) return false;
  char cmd[6];
  snprintf(cmd, sizeof(cmd), "CT0%u;", (unsigned)code);
  return asciiSendAndVerify(sp, cmd, asciiQueryToneCode, code);
}

bool asciiQueryCtcssTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs) {
  if (sp.protocol == PROTO_KENWOOD_ASCII && sp.caps.getCtcss) {
    // The tone of the mode that is on: TN with TO on, else CN.
    bool tone = false;
    if (!kenwoodQueryOnOff("TO;", "TO", tone, timeoutMs)) return false;
    uint16_t number = 0;
    return kenwoodQueryDigits(tone ? "TN;" : "CN;", tone ? "TN" : "CN", 2, number, timeoutMs) &&
           kenwoodCtcssToneAt(sp.settings.kenwoodTone, (uint8_t)number, tenthsOut);
  }
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getCtcss) return false;
  AsciiReply line;
  if (!transactAsciiCommand("CN00;", line, "CN00", timeoutMs)) return false;
  uint16_t index = 0;
  return asciiDigitsDecode(line.c_str() + 4, 3, index) && index <= 255 && yaesuCtcssToneAt((uint8_t)index, tenthsOut);
}

bool asciiSetCtcssTenths(const RadioProfile& sp, uint16_t tenths) {
  if (sp.protocol == PROTO_KENWOOD_ASCII) {
    uint8_t number = 0;
    if (!sp.caps.setCtcss || !kenwoodCtcssToneNumber(sp.settings.kenwoodTone, tenths, number)) return false;
    char cmd[14];
    snprintf(cmd, sizeof(cmd), "TN%02u;CN%02u;", (unsigned)number, (unsigned)number);
    return asciiSendAndVerify(sp, cmd, asciiQueryCtcssTenths, tenths);
  }
  uint8_t index = 0;
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setCtcss || !yaesuCtcssToneIndex(tenths, index)) return false;
  char cmd[10];
  snprintf(cmd, sizeof(cmd), "CN00%03u;", (unsigned)index);
  return asciiSendAndVerify(sp, cmd, asciiQueryCtcssTenths, tenths);
}

bool asciiQueryRptShift(const RadioProfile& sp, RptShift& out, uint32_t timeoutMs) {
  if (sp.protocol == PROTO_KENWOOD_ASCII && sp.caps.getRptShift) {
    // OS 0 simplex, 1 plus, 2 minus. 3 (the TS-2000's "=" shift) is not reported as one of them.
    uint16_t code = 0;
    if (!kenwoodQueryDigits("OS;", "OS", 1, code, timeoutMs) || code > 2) return false;
    out = code == 1 ? RptShift::Plus : code == 2 ? RptShift::Minus : RptShift::Simplex;
    return true;
  }
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getRptShift) return false;
  AsciiReply line;
  if (!transactAsciiCommand("OS0;", line, "OS0", timeoutMs)) return false;
  uint16_t code = 0;
  if (!asciiDigitsDecode(line.c_str() + 3, 1, code) || code > 2) return false;
  out = code == 1 ? RptShift::Plus : code == 2 ? RptShift::Minus : RptShift::Simplex;
  return true;
}

bool asciiSetRptShift(const RadioProfile& sp, RptShift shift) {
  if (sp.protocol == PROTO_KENWOOD_ASCII && sp.caps.setRptShift) {
    const char* cmd = shift == RptShift::Plus ? "OS1;" : shift == RptShift::Minus ? "OS2;" : "OS0;";
    return asciiSendAndVerify(sp, cmd, asciiQueryRptShift, shift);
  }
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setRptShift) return false;
  const char* cmd = shift == RptShift::Plus ? "OS01;" : shift == RptShift::Minus ? "OS02;" : "OS00;";
  return asciiSendAndVerify(sp, cmd, asciiQueryRptShift, shift);
}

uint8_t asciiAutoNotchLevels(const RadioProfile& sp) {
  return sp.commands->autoNotchOn2Cmd[0] ? 2 : 1;
}

bool asciiQueryAutoNotch(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  if (!asciiAutoNotchReadable(sp)) return false;
  const char* prefix = sp.commands->autoNotchReplyPrefix;
  AsciiReply line;
  int32_t value = 0;
  if (!transactAsciiCommand(sp.commands->autoNotchGet, line, prefix, timeoutMs) ||
      !parseAsciiSignedResponse(line, prefix, value) || value < 0 || value > asciiAutoNotchLevels(sp)) {
    return false;
  }
  levelOut = (uint8_t)value;
  return true;
}

bool asciiSetAutoNotch(const RadioProfile& sp, uint8_t level) {
  if (!sp.caps.setAutoNotch || !asciiAutoNotchReadable(sp) || level > asciiAutoNotchLevels(sp)) return false;
  const AsciiCommandSet& commands = *sp.commands;
  const char* cmd = level == 0 ? commands.autoNotchOffCmd : level == 1 ? commands.autoNotchOnCmd : commands.autoNotchOn2Cmd;
  return asciiSendAndVerify(sp, cmd, asciiQueryAutoNotch, level);
}

bool asciiQueryKeyer(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getKeyer) return false;
  return asciiQueryOnOff("KR;", "KR", onOut, timeoutMs);
}

bool asciiSetKeyer(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.setKeyer) return false;
  return asciiSendAndVerify(sp, on ? "KR1;" : "KR0;", asciiQueryKeyer, on);
}

// RM4: the ALC meter, 0..255 (the FTDX10, FTDX101 and FT-891 CAT manuals; Hamlib and flrig read
// RM4 too).
bool asciiQueryAlcRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.caps.getAlc) return false;
  AsciiReply line;
  if (!transactAsciiCommand("RM4;", line, "RM4", timeoutMs)) return false;
  return yaesuMeterDecode(line.c_str() + 3, rawOut);
}

// KS, three digits in WPM (the Yaesu CAT manuals, the TS-480 PC command reference, Elecraft's
// reference; Hamlib).
bool asciiQueryCwSpeed(const RadioProfile& sp, uint16_t& wpmOut, uint32_t timeoutMs) {
  const SettingEncodings& enc = sp.settings;
  if (!sp.caps.getCwSpeed || !enc.cwSpeedMaxWpm) return false;
  AsciiReply line;
  if (!transactAsciiCommand("KS;", line, "KS", timeoutMs)) return false;
  uint16_t wpm = 0;
  if (!asciiDigitsDecode(line.c_str() + 2, 3, wpm) || wpm > enc.cwSpeedMaxWpm) return false;
  wpmOut = wpm;
  return true;
}

bool asciiSetCwSpeed(const RadioProfile& sp, uint16_t wpm) {
  const SettingEncodings& enc = sp.settings;
  if (!sp.caps.setCwSpeed || !enc.cwSpeedMaxWpm || wpm < enc.cwSpeedMinWpm || wpm > enc.cwSpeedMaxWpm) {
    return false;
  }
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "KS%03u;", (unsigned)wpm);
  return asciiSendAndVerify(sp, cmd, asciiQueryCwSpeed, wpm);
}

// The TS-480's menu 34 and the digits it answers with, which a set sends back the same way.
static constexpr char kTs480CwPitchMenu[] = "EX0340000";

static bool ts480QueryCwPitch(uint16_t& hzOut, uint8_t& digitsOut, uint32_t timeoutMs) {
  AsciiReply line;
  if (!transactAsciiCommand("EX0340000;", line, kTs480CwPitchMenu, timeoutMs)) return false;
  return ts480CwPitchDecode(line.c_str() + strlen(kTs480CwPitchMenu), hzOut, digitsOut);
}

// The Yaesu KP, 00..75 = 300..1050 Hz (the Yaesu CAT manuals, Hamlib newcat); the TS-480's menu 34
// (cat_setting_codec.h).
bool asciiQueryCwPitch(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getCwPitch) return false;
  switch (sp.settings.cwPitch) {
    case CwPitchEncoding::YaesuKp: {
      if (sp.protocol != PROTO_YAESU_FTDX_ASCII) return false;
      AsciiReply line;
      if (!transactAsciiCommand("KP;", line, "KP", timeoutMs)) return false;
      return yaesuKpDecode(line.c_str() + 2, hzOut);
    }
    case CwPitchEncoding::Ts480Menu34: {
      uint8_t digits = 0;
      return sp.protocol == PROTO_KENWOOD_ASCII && ts480QueryCwPitch(hzOut, digits, timeoutMs);
    }
    case CwPitchEncoding::None: break;
  }
  return false;
}

bool asciiSetCwPitch(const RadioProfile& sp, uint16_t hz) {
  if (!sp.caps.setCwPitch) return false;
  char cmd[16];
  switch (sp.settings.cwPitch) {
    case CwPitchEncoding::YaesuKp:
      if (sp.protocol != PROTO_YAESU_FTDX_ASCII || hz < 300 || hz > 1050 || hz % 10 ||
          !yaesuKpEncode(hz, cmd, sizeof(cmd))) {
        return false;
      }
      return asciiSendAndVerify(sp, cmd, asciiQueryCwPitch, hz);
    case CwPitchEncoding::Ts480Menu34: {
      uint16_t now = 0;
      uint8_t digits = 0;
      if (sp.protocol != PROTO_KENWOOD_ASCII || !ts480QueryCwPitch(now, digits, kCatReplyTimeoutMs) ||
          !ts480CwPitchEncode(hz, digits, cmd, sizeof(cmd))) {
        return false;
      }
      return asciiSendAndVerify(sp, cmd, asciiQueryCwPitch, hz);
    }
    case CwPitchEncoding::None: break;
  }
  return false;
}

// SD: on the FTDX10 a step of the VD table, on the FTDX101, FT-891 and TS-480 ms (settings.cwDelay).
bool asciiQueryCwDelayMs(const RadioProfile& sp, uint16_t& msOut, uint32_t timeoutMs) {
  const SettingEncodings& enc = sp.settings;
  if (!sp.caps.getCwDelay || enc.cwDelay == VoxDelayEncoding::None) return false;
  AsciiReply line;
  if (!transactAsciiCommand("SD;", line, "SD", timeoutMs)) return false;
  uint16_t value = 0;
  if (enc.cwDelay == VoxDelayEncoding::YaesuSteps) {
    if (!asciiDigitsDecode(line.c_str() + 2, 2, value) || value >= kYaesuAsciiVoxDelaySteps) return false;
    msOut = yaesuAsciiVoxDelayStepMs((uint8_t)value);
    return true;
  }
  if (!asciiDigitsDecode(line.c_str() + 2, 4, value) || value > enc.cwDelayMaxMs) return false;
  msOut = value;
  return true;
}

bool asciiSetCwDelayMs(const RadioProfile& sp, uint16_t ms) {
  const SettingEncodings& enc = sp.settings;
  if (!sp.caps.setCwDelay || enc.cwDelay == VoxDelayEncoding::None) return false;
  char cmd[10];
  uint16_t expected = 0;
  if (enc.cwDelay == VoxDelayEncoding::YaesuSteps) {
    const uint8_t step = yaesuAsciiVoxDelayNearestStep(ms);
    snprintf(cmd, sizeof(cmd), "SD%02u;", (unsigned)step);
    expected = yaesuAsciiVoxDelayStepMs(step);
  } else {
    expected = asciiVoxDelayMsRound(ms, enc.cwDelayMinMs, enc.cwDelayMaxMs, enc.cwDelayStepMs);
    snprintf(cmd, sizeof(cmd), "SD%04u;", (unsigned)expected);
  }
  return asciiSendAndVerify(sp, cmd, asciiQueryCwDelayMs, expected);
}

bool asciiQueryPowerState(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.commands->powerStateGet[0] || !sp.commands->powerStateReplyPrefix[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->powerStateGet, line, sp.commands->powerStateReplyPrefix, timeoutMs)) return false;
  return asciiParseOnOffResponse(line, sp.commands->powerStateReplyPrefix, onOut);
}

bool asciiSetPowerState(const RadioProfile& sp, bool on) {
  const char* cmd = on ? sp.commands->powerStateOnCmd : sp.commands->powerStateOffCmd;
  if (!cmd || !cmd[0]) return false;
  if (sp.protocol == PROTO_YAESU_FTDX_ASCII && on) {
    // FTDX10/101 CAT power-on requires the documented double-send timing window.
    if (!asciiSendSimpleCommand(cmd)) return false;
    delay(1100);
    return asciiSendSimpleCommand(cmd);
  }
  return asciiSendSimpleCommand(cmd);
}

bool asciiQueryTuner(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.commands->tunerGet[0] || !sp.commands->tunerReplyPrefix[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->tunerGet, line, sp.commands->tunerReplyPrefix, timeoutMs)) {
    delay(40);
    if (!transactAsciiCommand(sp.commands->tunerGet, line, sp.commands->tunerReplyPrefix, timeoutMs)) return false;
  }
  return asciiParseOnOffResponse(line, sp.commands->tunerReplyPrefix, onOut);
}

bool asciiSetTuner(const RadioProfile& sp, bool on) {
  if (!asciiSendSimpleCommand(on ? sp.commands->tunerOnCmd : sp.commands->tunerOffCmd)) return false;
  delay(50);
  return true;
}

bool asciiStartTune(const RadioProfile& sp) {
  return asciiSendSimpleCommand(sp.commands->tuneStartCmd);
}

bool asciiQuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiSplitReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->splitGet, line, sp.commands->splitReplyPrefix, timeoutMs)) return false;
  return asciiParseOnOffResponse(line, sp.commands->splitReplyPrefix, onOut);
}

bool asciiSetSplit(const RadioProfile& sp, bool on) {
  return asciiSendAndVerifyIfReadable(sp, on ? sp.commands->splitOnCmd : sp.commands->splitOffCmd,
                                      asciiSplitReadable(sp), asciiQuerySplit, on);
}

bool asciiQueryNr(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiNrReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->nrGet, line, sp.commands->nrReplyPrefix, timeoutMs)) return false;
  return asciiParseOnOffResponse(line, sp.commands->nrReplyPrefix, onOut);
}

bool asciiSetNr(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNr) return false;
  return asciiSendAndVerifyIfReadable(sp, on ? sp.commands->nrOnCmd : sp.commands->nrOffCmd, asciiNrReadable(sp),
                                      asciiQueryNr, on);
}

bool asciiQueryNb(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiNbReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->nbGet, line, sp.commands->nbReplyPrefix, timeoutMs)) return false;
  return asciiParseOnOffResponse(line, sp.commands->nbReplyPrefix, onOut);
}

bool asciiSetNb(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNb) return false;
  return asciiSendAndVerifyIfReadable(sp, on ? sp.commands->nbOnCmd : sp.commands->nbOffCmd, asciiNbReadable(sp),
                                      asciiQueryNb, on);
}

bool asciiQueryNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiNotchReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->notchGet, line, sp.commands->notchReplyPrefix, timeoutMs)) return false;
  return asciiParseOnOffResponse(line, sp.commands->notchReplyPrefix, onOut);
}

bool asciiSetNotch(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNotch) return false;
  return asciiSendAndVerifyIfReadable(sp, on ? sp.commands->notchOnCmd : sp.commands->notchOffCmd,
                                      asciiNotchReadable(sp), asciiQueryNotch, on);
}

bool asciiQueryLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiLockReadable(sp)) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->lockGet, line, sp.commands->lockReplyPrefix, timeoutMs)) return false;
  return asciiLockDecode(line.c_str() + strlen(sp.commands->lockReplyPrefix), sp.commands->lockOffDigits, onOut);
}

bool asciiSetLock(const RadioProfile& sp, bool on) {
  if (!sp.caps.setDialLock) return false;
  return asciiSendAndVerifyIfReadable(sp, on ? sp.commands->lockOnCmd : sp.commands->lockOffCmd,
                                      asciiLockReadable(sp), asciiQueryLock, on);
}

bool asciiQueryRfSqlKnob(const RadioProfile& sp, RfSqlKnob& out, uint32_t timeoutMs) {
  const char* menu = sp.commands->rfSqlKnobMenu;
  if (!sp.caps.getRfSqlKnob || !menu[0]) return false;
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "%s;", menu);
  AsciiReply line;
  uint16_t code = 0;
  return transactAsciiCommand(cmd, line, menu, timeoutMs) &&
         asciiDigitsDecode(line.c_str() + strlen(menu), 1, code) && rfSqlKnobAt(false, (uint8_t)code, out);
}

bool asciiSetRfSqlKnob(const RadioProfile& sp, RfSqlKnob knob) {
  const char* menu = sp.commands->rfSqlKnobMenu;
  uint8_t code = 0;
  if (!sp.caps.setRfSqlKnob || !menu[0] || !rfSqlKnobCode(false, knob, code)) return false;
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "%s%u;", menu, (unsigned)code);
  return asciiSendAndVerify(sp, cmd, asciiQueryRfSqlKnob, knob);
}

// TX;: 0 receive, 1 CAT TX on, 2 radio TX on (the FTDX10, FTDX101 and FT-891 CAT manuals).
bool asciiQueryYaesuTxState(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII) return false;
  AsciiReply line;
  if (!transactAsciiCommand("TX;", line, "TX", timeoutMs)) return false;
  return yaesuTxStateDecode(line.c_str() + 2, txOut);
}

// PROC, mic gain and VOX on the Yaesu ASCII radios and the TS-480, by the profile's caps; the KX2 has
// MG and reads VX (the programmer's reference, Hamlib). The others all use MG, VX, VG and VD;
// the Yaesus answer PR0 and PL with one level, the TS-480 PR, and PL with an input and an
// output level (its PC command reference; Hamlib kenwood.c agrees).
static bool asciiHasTxSetting(const RadioProfile& sp, bool cap) {
  return isAsciiProtocol(sp.protocol) && cap;
}

static bool isKenwood(const RadioProfile& sp) {
  return sp.protocol == PROTO_KENWOOD_ASCII;
}

// PR: not on an Elecraft, whatever the caps (EXPERIMENTAL ON has them all).
static bool asciiHasProcSwitch(const RadioProfile& sp, bool cap) {
  return asciiHasTxSetting(sp, cap) && sp.settings.procSwitch;
}

// The FTDX10, FTDX101 and FT-891 manuals say 1 = off and 2 = on. The HamPod Yaesu firmware does so on
// the FTDX10 and FTDX101 (settings.procOneIsOff); Hamlib has 0 = off and 1 = on for all three, and
// flrig reads the FT-891 so. The TS-480 answers PR0 or PR1.
bool asciiQueryProc(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!asciiHasProcSwitch(sp, sp.caps.getProc)) return false;
  const char* prefix = isKenwood(sp) ? "PR" : "PR0";
  AsciiReply line;
  if (!transactAsciiCommand(isKenwood(sp) ? "PR;" : "PR0;", line, prefix, timeoutMs)) return false;
  const size_t at = strlen(prefix);
  if (line.length() <= at) return false;
  const char state = line[at];
  if (!isKenwood(sp)) return yaesuProcDecode(sp.settings.procOneIsOff, state, onOut);
  if (state != '0' && state != '1') return false;
  onOut = state == '1';
  return true;
}

// The TS-480's PL: the input level, which Hamlib reads as the processor level, and the output
// level.
static bool kenwoodQueryProcLevels(uint8_t& inputOut, uint8_t& outputOut, uint32_t timeoutMs) {
  AsciiReply line;
  if (!transactAsciiCommand("PL;", line, "PL", timeoutMs)) return false;
  return kenwoodProcLevelsDecode(line.c_str() + 2, inputOut, outputOut);
}

// Reads "<code><level>;", 0..max.
static bool asciiQueryLevel(const char* code, uint8_t max, uint8_t& levelOut, uint32_t timeoutMs) {
  char cmd[6];
  snprintf(cmd, sizeof(cmd), "%s;", code);
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, code, timeoutMs)) return false;
  uint64_t value = 0;
  if (!parseAsciiUnsignedResponse(line, code, value) || value > max) return false;
  levelOut = (uint8_t)value;
  return true;
}

// The processor level of a radio with only one: the Yaesu PL, the Elecraft CP.
static const char* procLevelCode(const RadioProfile& sp) {
  return sp.protocol == PROTO_ELECRAFT_ASCII ? "CP" : "PL";
}

bool asciiQueryProcLevel(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  if (!asciiHasTxSetting(sp, sp.caps.getProc)) return false;
  if (isKenwood(sp)) {
    uint8_t output = 0;
    return kenwoodQueryProcLevels(levelOut, output, timeoutMs);
  }
  return asciiQueryLevel(procLevelCode(sp), sp.settings.procLevelMax, levelOut, timeoutMs);
}

// Up to 100 whatever settings.micGainMax: a KX2 set above 60 at its knob is read as it is.
bool asciiQueryMicGain(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  return asciiHasTxSetting(sp, sp.caps.getMicGain) && asciiQueryLevel("MG", 100, levelOut, timeoutMs);
}

bool asciiQueryVox(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  uint8_t value = 0;
  if (!asciiHasTxSetting(sp, sp.caps.getVox) || !asciiQueryLevel("VX", 1, value, timeoutMs)) return false;
  onOut = value == 1;
  return true;
}

bool asciiQueryVoxGain(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  return asciiHasTxSetting(sp, sp.caps.getVox && sp.settings.voxGainMax > 0) &&
         asciiQueryLevel("VG", sp.settings.voxGainMax, levelOut, timeoutMs);
}

// VD answers a step (cat_setting_codec.h) or ms, as the profile's settings say.
bool asciiQueryVoxDelayMs(const RadioProfile& sp, uint16_t& msOut, uint32_t timeoutMs) {
  const VoxDelayEncoding encoding = sp.settings.voxDelay;
  if (!asciiHasTxSetting(sp, sp.caps.getVox) || encoding == VoxDelayEncoding::None) return false;
  AsciiReply line;
  if (!transactAsciiCommand("VD;", line, "VD", timeoutMs)) return false;
  uint64_t value = 0;
  if (!parseAsciiUnsignedResponse(line, "VD", value)) return false;
  if (encoding == VoxDelayEncoding::YaesuSteps) {
    if (value >= kYaesuAsciiVoxDelaySteps) return false;
    msOut = yaesuAsciiVoxDelayStepMs((uint8_t)value);
    return true;
  }
  if (value > sp.settings.voxDelayMaxMs) return false;
  msOut = (uint16_t)value;
  return true;
}

// Sends "<code><level, 3 digits>;" and reads it back with query.
template <typename Query>
static bool asciiSetLevel(const RadioProfile& sp, const char* code, uint8_t level, uint8_t max, Query query) {
  if (!isAsciiProtocol(sp.protocol) || level > max) return false;
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "%s%03u;", code, (unsigned)level);
  return asciiSendAndVerify(sp, cmd, query, level);
}

// FTDX10 and FTDX101: PR02 / PR01. FT-891: PR01 / PR00 as Hamlib and flrig send; its manual's 2 = on is
// tried when 1 does not read back as on. TS-480: PR1 / PR0.
bool asciiSetProc(const RadioProfile& sp, bool on) {
  if (!asciiHasProcSwitch(sp, sp.caps.setProc)) return false;
  if (isKenwood(sp)) return asciiSendAndVerify(sp, on ? "PR1;" : "PR0;", asciiQueryProc, on);
  if (sp.settings.procOneIsOff) return asciiSendAndVerify(sp, on ? "PR02;" : "PR01;", asciiQueryProc, on);
  if (asciiSendAndVerify(sp, on ? "PR01;" : "PR00;", asciiQueryProc, on)) return true;
  return on && asciiSendAndVerify(sp, "PR02;", asciiQueryProc, true);
}

// The TS-480 sets the input level and keeps the output level it has (Hamlib sets both to the
// one value).
bool asciiSetProcLevel(const RadioProfile& sp, uint8_t level) {
  if (!asciiHasTxSetting(sp, sp.caps.setProc)) return false;
  if (!isKenwood(sp)) {
    return asciiSetLevel(sp, procLevelCode(sp), level, sp.settings.procLevelMax, asciiQueryProcLevel);
  }
  if (level > 100) return false;
  uint8_t input = 0;
  uint8_t output = 0;
  if (!kenwoodQueryProcLevels(input, output, kCatReplyTimeoutMs)) return false;
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "PL%03u%03u;", (unsigned)level, (unsigned)output);
  if (!asciiSendSimpleCommand(cmd)) return false;
  uint8_t outputBack = 0;
  return kenwoodQueryProcLevels(input, outputBack, kCatReplyTimeoutMs) && input == level && outputBack == output;
}

bool asciiSetMicGain(const RadioProfile& sp, uint8_t level) {
  if (!sp.caps.setMicGain) return false;
  return asciiSetLevel(sp, "MG", level, sp.settings.micGainMax, asciiQueryMicGain);
}

bool asciiSetVox(const RadioProfile& sp, bool on) {
  if (!asciiHasTxSetting(sp, sp.caps.setVox)) return false;
  return asciiSendAndVerify(sp, on ? "VX1;" : "VX0;", asciiQueryVox, on);
}

bool asciiSetVoxGain(const RadioProfile& sp, uint8_t level) {
  if (!sp.caps.setVox || sp.settings.voxGainMax == 0) return false;
  return asciiSetLevel(sp, "VG", level, sp.settings.voxGainMax, asciiQueryVoxGain);
}

bool asciiSetVoxDelayMs(const RadioProfile& sp, uint16_t ms) {
  const SettingEncodings& enc = sp.settings;
  if (!asciiHasTxSetting(sp, sp.caps.setVox) || enc.voxDelay == VoxDelayEncoding::None) return false;
  char cmd[10];
  uint16_t expected = 0;
  if (enc.voxDelay == VoxDelayEncoding::YaesuSteps) {
    const uint8_t best = yaesuAsciiVoxDelayNearestStep(ms);
    snprintf(cmd, sizeof(cmd), "VD%02u;", (unsigned)best);
    expected = yaesuAsciiVoxDelayStepMs(best);
  } else {
    expected = asciiVoxDelayMsRound(ms, enc.voxDelayMinMs, enc.voxDelayMaxMs, enc.voxDelayStepMs);
    snprintf(cmd, sizeof(cmd), "VD%04u;", (unsigned)expected);
  }
  return asciiSendAndVerify(sp, cmd, asciiQueryVoxDelayMs, expected);
}

bool asciiQueryActiveVfoA(const RadioProfile& sp, bool& vfoAOut, uint32_t timeoutMs) {
  if (!sp.commands->vfoGet[0] || !sp.commands->vfoReplyPrefix[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->vfoGet, line, sp.commands->vfoReplyPrefix, timeoutMs)) return false;
  char value[8];
  if (!line.field(strlen(sp.commands->vfoReplyPrefix), value, sizeof(value))) return false;
  if (!strcmp(value, "0")) { vfoAOut = true; return true; }
  if (!strcmp(value, "1")) { vfoAOut = false; return true; }
  return false;
}

bool asciiSelectVfoA(const RadioProfile& sp) {
  return asciiSendSimpleCommand(sp.commands->vfoACmd);
}

bool asciiSelectVfoB(const RadioProfile& sp) {
  return asciiSendSimpleCommand(sp.commands->vfoBCmd);
}

bool asciiQueryVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t& hzOut, uint32_t timeoutMs) {
  const char* cmd = asciiVfoFrequencyGet(sp, targetVfoA);
  const char* prefix = targetVfoA ? "FA" : "FB";
  if (!cmd[0]) return false;
  AsciiReply line;
  if (!transactAsciiCommand(cmd, line, prefix, timeoutMs)) return false;
  return parseAsciiUnsignedResponse(line, prefix, hzOut);
}

bool asciiSetVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t hz) {
  const char* format = targetVfoA ? sp.commands->vfoASetFormat : sp.commands->vfoBSetFormat;
  if (!format[0]) return false;
  char buf[32];
  snprintf(buf, sizeof(buf), format, (unsigned long long)hz);
  if (!asciiSendSimpleCommand(buf)) return false;
  if (!asciiVfoFrequencyGet(sp, targetVfoA)[0]) return true;
  delay(40);
  uint64_t readHz = 0;
  return asciiQueryVfoFrequency(sp, targetVfoA, readHz, kCatReplyTimeoutMs) && readHz == hz;
}

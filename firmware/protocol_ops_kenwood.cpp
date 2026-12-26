#include "protocol_ops_kenwood.h"

#include "cat_setting_codec.h"
#include "ft8x7_codec.h"
#include "kenwood_codec.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii.h"
#include "protocol_ops_ascii_internal.h"

static bool queryStatus(KenwoodStatus& out, uint32_t timeoutMs) {
  AsciiReply line;
  return transactAsciiCommand("IF;", line, "IF", timeoutMs) && kenwoodStatusDecode(line.c_str(), out);
}

// ---- VFO and split ----

// The answer to FR and FT: a VFO, or a memory or call channel.
enum class VfoChoice : uint8_t { A, B, Memory };

static bool queryVfoChoice(const char* cmd, const char* prefix, VfoChoice& out, uint32_t timeoutMs) {
  AsciiReply line;
  uint64_t value = 0;
  if (!transactAsciiCommand(cmd, line, prefix, timeoutMs)) return false;
  if (!parseAsciiUnsignedResponse(line, prefix, value)) return false;
  out = value == 0 ? VfoChoice::A : value == 1 ? VfoChoice::B : VfoChoice::Memory;
  return true;
}

static bool queryRxVfo(VfoChoice& out, uint32_t timeoutMs) { return queryVfoChoice("FR;", "FR", out, timeoutMs); }
static bool queryTxVfo(VfoChoice& out, uint32_t timeoutMs) { return queryVfoChoice("FT;", "FT", out, timeoutMs); }

static VfoChoice otherVfo(VfoChoice vfo) { return vfo == VfoChoice::A ? VfoChoice::B : VfoChoice::A; }

// rx is VFO A or B. FR may end split on some Kenwoods (Hamlib), so FT is always sent after it.
static bool setVfos(VfoChoice rx, bool split) {
  const VfoChoice tx = split ? otherVfo(rx) : rx;
  char cmd[10];
  snprintf(cmd, sizeof(cmd), "FR%c;FT%c;", rx == VfoChoice::A ? '0' : '1', tx == VfoChoice::A ? '0' : '1');
  if (!asciiSendSimpleCommand(cmd)) return false;
  VfoChoice rxBack = VfoChoice::Memory;
  VfoChoice txBack = VfoChoice::Memory;
  return queryRxVfo(rxBack, kCatReplyTimeoutMs) && rxBack == rx && queryTxVfo(txBack, kCatReplyTimeoutMs) &&
         txBack == tx;
}

static bool selectVfo(const RadioProfile& sp, VfoChoice target) {
  if (!sp.caps.setVfo) return false;
  VfoChoice rx = VfoChoice::Memory;
  VfoChoice tx = VfoChoice::Memory;
  if (!queryRxVfo(rx, kCatReplyTimeoutMs)) return false;
  // Out of a memory channel there is no split to keep, and the TS-480 takes no FT on one.
  if (rx == VfoChoice::Memory) return setVfos(target, false);
  if (!queryTxVfo(tx, kCatReplyTimeoutMs)) return false;
  return setVfos(target, tx == otherVfo(rx));
}

bool kenwoodSelectVfoA(const RadioProfile& sp) { return selectVfo(sp, VfoChoice::A); }
bool kenwoodSelectVfoB(const RadioProfile& sp) { return selectVfo(sp, VfoChoice::B); }

bool kenwoodQuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  KenwoodStatus status;
  if (!sp.caps.getSplit || !queryStatus(status, timeoutMs)) return false;
  onOut = status.split;
  return true;
}

bool kenwoodSetSplit(const RadioProfile& sp, bool on) {
  if (!sp.caps.setSplit) return false;
  VfoChoice rx = VfoChoice::Memory;
  if (!queryRxVfo(rx, kCatReplyTimeoutMs) || rx == VfoChoice::Memory) return false;
  return setVfos(rx, on);
}

bool kenwoodQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getTxFreq) return false;
  VfoChoice tx = VfoChoice::Memory;
  if (!queryTxVfo(tx, timeoutMs) || tx == VfoChoice::Memory) return false;
  return asciiQueryVfoFrequency(sp, tx == VfoChoice::A, hzOut, timeoutMs);
}

bool kenwoodQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  KenwoodStatus status;
  if (!sp.caps.getRxTx || !queryStatus(status, timeoutMs)) return false;
  txOut = status.tx;
  return true;
}

// ---- Antenna tuner ----

bool kenwoodQueryTuner(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getTuner) return false;
  AsciiReply line;
  return transactAsciiCommand(sp.commands->tunerGet, line, sp.commands->tunerReplyPrefix, timeoutMs) &&
         kenwoodTunerDecode(line.c_str() + strlen(sp.commands->tunerReplyPrefix), onOut);
}

bool kenwoodSetTuner(const RadioProfile& sp, bool on) {
  if (!sp.caps.setTuner) return false;
  return asciiSendAndVerify(sp, on ? sp.commands->tunerOnCmd : sp.commands->tunerOffCmd, kenwoodQueryTuner, on);
}

// ---- RIT ----

bool kenwoodQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  KenwoodStatus status;
  if (!sp.caps.getRit || !queryStatus(status, timeoutMs)) return false;
  onOut = status.ritOn;
  return true;
}

bool kenwoodSetRitEnabled(const RadioProfile& sp, bool on) {
  if (!sp.caps.setRit) return false;
  return asciiSendAndVerify(sp, on ? "RT1;" : "RT0;", kenwoodQueryRitEnabled, on);
}

bool kenwoodQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs) {
  KenwoodStatus status;
  if (!sp.caps.getRit || !queryStatus(status, timeoutMs)) return false;
  hzOut = status.ritHz;
  return true;
}

// RC clears the offset and RU or RD then moves it up or down by so many Hz.
static bool moveRitOffset(int32_t hz) {
  if (!asciiSendSimpleCommand("RC;")) return false;
  if (hz != 0) {
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "R%c%05ld;", hz > 0 ? 'U' : 'D', labs((long)hz));
    if (!asciiSendSimpleCommand(cmd)) return false;
  }
  KenwoodStatus status;
  return queryStatus(status, kCatReplyTimeoutMs) && labs((long)(status.ritHz - hz)) < 10;
}

bool kenwoodSetRitOffsetHz(const RadioProfile& sp, int32_t hz) {
  if (!sp.caps.setRit || hz < -9999 || hz > 9999) return false;
  KenwoodStatus status;
  if (!queryStatus(status, kCatReplyTimeoutMs)) return false;
  // RC works only with RIT or XIT on (Hamlib).
  const bool switchOn = !status.ritOn && !status.xitOn;
  if (switchOn && !kenwoodSetRitEnabled(sp, true)) return false;
  const bool moved = moveRitOffset(hz);
  const bool restored = !switchOn || kenwoodSetRitEnabled(sp, false);
  return moved && restored;
}

// ---- XIT ----

bool kenwoodQueryXitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  KenwoodStatus status;
  if (!sp.caps.getXit || !queryStatus(status, timeoutMs)) return false;
  onOut = status.xitOn;
  return true;
}

bool kenwoodSetXitEnabled(const RadioProfile& sp, bool on) {
  return sp.caps.setXit && asciiSendAndVerify(sp, on ? "XT1;" : "XT0;", kenwoodQueryXitEnabled, on);
}

// ---- TX monitor ----

bool kenwoodQueryMonitorEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  uint16_t level = 0;
  if (!asciiQueryRxLevel(sp, RxLevel::Monitor, level, timeoutMs)) return false;
  onOut = level != 0;
  return true;
}

bool kenwoodSetMonitorEnabled(const RadioProfile& sp, bool on) {
  uint16_t level = 0;
  if (!asciiQueryRxLevel(sp, RxLevel::Monitor, level, kCatReplyTimeoutMs)) return false;
  if (on == (level != 0)) return true;
  if (on) return asciiSetRxLevel(sp, RxLevel::Monitor, live.monitorOnLevel ? live.monitorOnLevel : 1);
  if (!asciiSetRxLevel(sp, RxLevel::Monitor, 0)) return false;
  live.monitorOnLevel = level;
  return true;
}

// ---- Panel and tuning control lock ----

// LK P1 P2 (the TS-2000's PC control command table): P1 0 off, 1 F.LOCK, 2 A.LOCK (Lock All); P2 the
// lock of an RC-2000 panel, set along with it, as Hamlib does for the frequency lock.
bool kenwoodQueryPanelLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getPanelLock || sp.model != RadioModel::Ts2000) return false;
  AsciiReply line;
  uint16_t digits = 0;
  if (!transactAsciiCommand("LK;", line, "LK", timeoutMs) || !asciiDigitsDecode(line.c_str() + 2, 2, digits)) {
    return false;
  }
  onOut = digits / 10 == 2;
  return true;
}

bool kenwoodSetPanelLock(const RadioProfile& sp, bool on) {
  if (!sp.caps.setPanelLock || sp.model != RadioModel::Ts2000) return false;
  bool isOn = false;
  if (!kenwoodQueryPanelLock(sp, isOn, kCatReplyTimeoutMs)) return false;
  // Nothing to send; LK00 would switch a frequency lock off.
  if (isOn == on) return true;
  return asciiSendAndVerify(sp, on ? "LK21;" : "LK00;", kenwoodQueryPanelLock, on);
}

bool kenwoodQueryTuningLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getTuningLock || sp.model != RadioModel::Ts480) return false;
  AsciiReply line;
  return transactAsciiCommand("LK;", line, "LK", timeoutMs) && line.length() > 3 &&
         asciiOnOffDigitDecode(line.c_str() + 3, onOut);
}

// ---- Fine tuning ----

bool kenwoodQueryFineTuning(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_KENWOOD_ASCII || !sp.caps.getFineTuning) return false;
  AsciiReply line;
  return transactAsciiCommand("FS;", line, "FS", timeoutMs) && asciiOnOffDigitDecode(line.c_str() + 2, onOut);
}

bool kenwoodSetFineTuning(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_KENWOOD_ASCII || !sp.caps.setFineTuning) return false;
  return asciiSendAndVerify(sp, on ? "FS1;" : "FS0;", kenwoodQueryFineTuning, on);
}

// ---- Satellite mode and bands ----

static bool hasSatellite(const RadioProfile& sp) {
  return sp.caps.getSatellite && sp.model == RadioModel::Ts2000;
}

bool kenwoodQuerySatellite(const RadioProfile& sp, KenwoodSatellite& out, uint32_t timeoutMs) {
  AsciiReply line;
  return hasSatellite(sp) && transactAsciiCommand("SA;", line, "SA", timeoutMs) &&
         kenwoodSatelliteDecode(line.c_str() + 2, out);
}

bool kenwoodQueryBands(const RadioProfile& sp, KenwoodBands& out, uint32_t timeoutMs) {
  AsciiReply line;
  return hasSatellite(sp) && transactAsciiCommand("DC;", line, "DC", timeoutMs) &&
         kenwoodBandsDecode(line.c_str() + 2, out);
}

// ---- Beat cancel and manual notch ----

// The BC digit on the TS-2000.
enum class BeatCancel : uint8_t { Off = 0, Auto = 1, Manual = 2 };

static bool queryBeatCancel(const RadioProfile& sp, BeatCancel& out, uint32_t timeoutMs) {
  if (sp.model != RadioModel::Ts2000) return false;
  AsciiReply line;
  uint16_t digit = 0;
  if (!transactAsciiCommand("BC;", line, "BC", timeoutMs) || !asciiDigitsDecode(line.c_str() + 2, 1, digit) ||
      digit > (uint16_t)BeatCancel::Manual) {
    return false;
  }
  out = (BeatCancel)digit;
  return true;
}

static bool queryBeatCancelIs(const RadioProfile& sp, BeatCancel which, bool& onOut, uint32_t timeoutMs) {
  BeatCancel now = BeatCancel::Off;
  if (!queryBeatCancel(sp, now, timeoutMs)) return false;
  onOut = now == which;
  return true;
}

static bool setBeatCancelOn(const RadioProfile& sp, BeatCancel which, bool on) {
  bool isOn = false;
  if (!queryBeatCancelIs(sp, which, isOn, kCatReplyTimeoutMs)) return false;
  // Nothing to send; BC0 for one that is off would switch the other off.
  if (isOn == on) return true;
  const BeatCancel target = on ? which : BeatCancel::Off;
  const char cmd[] = {'B', 'C', (char)('0' + (uint8_t)target), ';', '\0'};
  return asciiSendAndVerify(sp, cmd, queryBeatCancel, target);
}

bool kenwoodQueryNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  return sp.caps.getNotch && queryBeatCancelIs(sp, BeatCancel::Manual, onOut, timeoutMs);
}

bool kenwoodSetNotch(const RadioProfile& sp, bool on) {
  return sp.caps.setNotch && setBeatCancelOn(sp, BeatCancel::Manual, on);
}

bool kenwoodQueryAutoBeatCancel(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  return sp.caps.getAutoBeatCancel && queryBeatCancelIs(sp, BeatCancel::Auto, onOut, timeoutMs);
}

bool kenwoodSetAutoBeatCancel(const RadioProfile& sp, bool on) {
  return sp.caps.setAutoBeatCancel && setBeatCancelOn(sp, BeatCancel::Auto, on);
}

// ---- DCS code ----

bool kenwoodQueryDcsCode(const RadioProfile& sp, uint16_t& codeOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_KENWOOD_ASCII || !sp.caps.getDcs) return false;
  AsciiReply line;
  uint16_t index = 0;
  return transactAsciiCommand("QC;", line, "QC", timeoutMs) && asciiDigitsDecode(line.c_str() + 2, 3, index) &&
         index <= 255 && yaesuDcsCodeAt((uint8_t)index, codeOut);
}

bool kenwoodSetDcsCode(const RadioProfile& sp, uint16_t code) {
  uint8_t index = 0;
  if (sp.protocol != PROTO_KENWOOD_ASCII || !sp.caps.setDcs || !yaesuDcsCodeIndex(code, index)) return false;
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "QC%03u;", (unsigned)index);
  return asciiSendAndVerify(sp, cmd, kenwoodQueryDcsCode, code);
}

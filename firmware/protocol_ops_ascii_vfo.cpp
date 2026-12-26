// The band change, the VFO copy and swap, the antenna, RIT and XIT and the Yaesu menu items over ASCII CAT:
// the Yaesu newcat BS, AB, SV, AN, clarifier and EX, the Elecraft BN, RT, XT, RO and TQ, the Kenwood BU, BD
// and VV. Every set is read back. Not yet tested on a radio.

#include "protocol_ops_ascii.h"

#include "cat_setting_codec.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii_internal.h"
#include "radio_band_codec.h"
#include "yaesu_menu_codec.h"

// ---- Band ----

// On the FTDX10 and FTDX101 BS changes the VFO in use (Hamlib newcat), and FA stays VFO A. The FT-891
// has the VFO in use in FA (flrig) and cannot tell which one it is.
bool asciiQueryBandFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  const RadioBandEncoding encoding = sp.settings.band;
  if (encoding != RadioBandEncoding::YaesuFtdx10 && encoding != RadioBandEncoding::YaesuFtdx101) {
    return asciiQueryFrequency(sp, hzOut, timeoutMs);
  }
  bool vfoA = true;
  return asciiQueryActiveVfoA(sp, vfoA, timeoutMs) && asciiQueryVfoFrequency(sp, vfoA, hzOut, timeoutMs);
}

namespace {

bool queryBandHz(const RadioProfile& sp, uint64_t& hzOut) {
  return asciiQueryBandFrequency(sp, hzOut, kCatReplyTimeoutMs);
}

// A band change takes the radio a moment (300 ms on the KX2, its reference): up to about a second.
// Stops at once when the radio does not answer.
bool waitForBand(const RadioProfile& sp, uint8_t band) {
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    delay(300);
    uint64_t hz = 0;
    if (!queryBandHz(sp, hz)) return false;
    if (bandAt(hz) == band) return true;
  }
  return false;
}

// BU or BD until the radio is on band. The radio goes round at the end and may have other stops (60 m,
// general coverage), so it stops after kMaxBandSteps.
constexpr uint8_t kMaxBandSteps = 16;

bool stepToBand(const RadioProfile& sp, uint8_t band) {
  uint64_t hz = 0;
  if (!queryBandHz(sp, hz)) return false;
  const char* cmd = bandLowHz(band) > hz ? "BU;" : "BD;";
  for (uint8_t i = 0; i < kMaxBandSteps; ++i) {
    if (bandAt(hz) == band) return true;
    if (!asciiSendSimpleCommand(cmd)) return false;
    delay(100);
    if (!queryBandHz(sp, hz)) return false;
  }
  return bandAt(hz) == band;
}

}  // namespace

bool asciiSelectBand(const RadioProfile& sp, uint8_t band) {
  const RadioBandEncoding encoding = sp.settings.band;
  if (!sp.caps.setFreq || !bandSelectable(encoding, band)) return false;
  if (sp.protocol == PROTO_KENWOOD_ASCII) return stepToBand(sp, band);
  char cmd[8];
  return bandSelectCommand(encoding, band, cmd, sizeof(cmd)) && asciiSendSimpleCommand(cmd) && waitForBand(sp, band);
}

// ---- VFO A = B, and the swap ----

namespace {

bool queryBothVfos(const RadioProfile& sp, uint64_t& a, uint64_t& b) {
  return asciiQueryVfoFrequency(sp, true, a, kCatReplyTimeoutMs) &&
         asciiQueryVfoFrequency(sp, false, b, kCatReplyTimeoutMs);
}

constexpr uint32_t kVfoSettleMs = 100;

}  // namespace

bool asciiCopyVfo(const RadioProfile& sp) {
  if (!sp.caps.copyVfo || !asciiSendSimpleCommand(sp.commands->vfoCopyCmd)) return false;
  delay(kVfoSettleMs);
  uint64_t a = 0;
  uint64_t b = 0;
  return queryBothVfos(sp, a, b) && a == b;
}

bool asciiSwapVfo(const RadioProfile& sp) {
  const char* cmd = sp.commands->vfoSwapCmd;
  uint64_t a = 0;
  uint64_t b = 0;
  if (!sp.caps.swapVfo || !cmd[0] || !queryBothVfos(sp, a, b) || !asciiSendSimpleCommand(cmd)) return false;
  delay(kVfoSettleMs);
  uint64_t newA = 0;
  uint64_t newB = 0;
  return queryBothVfos(sp, newA, newB) && newA == b && newB == a;
}

// ---- The Yaesu antenna, AN0 (FTDX101) ----

bool yaesuQueryAntenna(const RadioProfile& sp, uint8_t& numberOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_YAESU_FTDX_ASCII || !sp.settings.antennas) return false;
  AsciiReply line;
  if (!transactAsciiCommand("AN0;", line, "AN0", timeoutMs)) return false;
  const int number = line.c_str()[3] - '0';
  if (number < 1 || number > sp.settings.antennas) return false;
  numberOut = (uint8_t)number;
  return true;
}

bool yaesuSetAntenna(const RadioProfile& sp, uint8_t number) {
  if (number < 1 || number > sp.settings.antennas) return false;
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "AN0%u;", (unsigned)number);
  return asciiSendAndVerify(sp, cmd, yaesuQueryAntenna, number);
}

// ---- The Yaesu menu items, EX ----

bool yaesuQueryMenuItem(const RadioProfile& sp, const char* item, char* valueOut, size_t size, uint32_t timeoutMs) {
  const YaesuMenuAccess access = yaesuMenuAccess(sp.settings.menu, item);
  if (access != YaesuMenuAccess::ReadOnly && access != YaesuMenuAccess::ReadWrite) return false;
  char prefix[2 + kYaesuMenuItemMaxDigits + 1];
  char cmd[sizeof(prefix) + 1];
  snprintf(prefix, sizeof(prefix), "EX%s", item);
  snprintf(cmd, sizeof(cmd), "%s;", prefix);
  AsciiReply line;
  return transactAsciiCommand(cmd, line, prefix, timeoutMs) && line.field(strlen(prefix), valueOut, size);
}

bool yaesuSetMenuItem(const RadioProfile& sp, const char* item, const char* value) {
  if (yaesuMenuAccess(sp.settings.menu, item) != YaesuMenuAccess::ReadWrite) return false;
  char cmd[2 + kYaesuMenuItemMaxDigits + kYaesuMenuValueMaxChars + 2];
  const int written = snprintf(cmd, sizeof(cmd), "EX%s%s;", item, value);
  if (written < 0 || (size_t)written >= sizeof(cmd) || !asciiSendSimpleCommand(cmd)) return false;
  char readBack[kYaesuMenuValueMaxChars + 1];
  return yaesuQueryMenuItem(sp, item, readBack, sizeof(readBack), kCatReplyTimeoutMs) && strcmp(readBack, value) == 0;
}

// ---- The Yaesu clarifier (RIT): on and off by RT, on the FT-891 by CF, which only its manual has ----

static bool queryClarifier(YaesuClarifier& out, uint32_t timeoutMs) {
  AsciiReply line;
  return transactAsciiCommand("IF;", line, "IF", timeoutMs) && yaesuClarifierDecode(line.c_str(), out);
}

bool yaesuQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  YaesuClarifier clar;
  if (!sp.caps.getRit || !queryClarifier(clar, timeoutMs)) return false;
  onOut = clar.rxOn;
  return true;
}

bool yaesuSetRitEnabled(const RadioProfile& sp, bool on) {
  if (!sp.caps.setRit) return false;
  return asciiSendAndVerify(sp, on ? sp.commands->ritOnCmd : sp.commands->ritOffCmd, yaesuQueryRitEnabled, on);
}

bool yaesuQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs) {
  YaesuClarifier clar;
  if (!sp.caps.getRit || !queryClarifier(clar, timeoutMs)) return false;
  hzOut = clar.hz;
  return true;
}

// RC clears the offset and RU or RD then moves it up or down by so many Hz (the CAT manuals, Hamlib
// newcat). The radio may round it to 10 Hz.
bool yaesuSetRitOffsetHz(const RadioProfile& sp, int32_t hz) {
  if (!sp.caps.setRit || hz < -9999 || hz > 9999) return false;
  YaesuClarifier before;
  if (!queryClarifier(before, kCatReplyTimeoutMs) || !asciiSendSimpleCommand("RC;")) return false;
  if (hz != 0) {
    char cmd[12];
    snprintf(cmd, sizeof(cmd), "R%c%04ld;", hz > 0 ? 'U' : 'D', labs((long)hz));
    if (!asciiSendSimpleCommand(cmd)) return false;
  }
  YaesuClarifier after;
  if (!queryClarifier(after, kCatReplyTimeoutMs) || labs((long)(after.hz - hz)) >= 10) return false;
  // RIT stays on or off as it was.
  return after.rxOn == before.rxOn || yaesuSetRitEnabled(sp, before.rxOn);
}

// ---- Elecraft: RT, XT, RO and TQ (the K3S/K3/KX3/KX2 programmer's reference, Hamlib k3.c) ----

static bool queryDigit(const char* cmd, const char* prefix, bool& onOut, uint32_t timeoutMs) {
  AsciiReply line;
  return transactAsciiCommand(cmd, line, prefix, timeoutMs) &&
         asciiOnOffDigitDecode(line.c_str() + strlen(prefix), onOut);
}

bool elecraftQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  return sp.caps.getRxTx && queryDigit("TQ;", "TQ", txOut, timeoutMs);
}

// It receives on VFO A, and transmits on VFO B with split on.
bool elecraftQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  bool split = false;
  return sp.caps.getTxFreq && asciiQuerySplit(sp, split, timeoutMs) &&
         asciiQueryVfoFrequency(sp, !split, hzOut, timeoutMs);
}

bool elecraftQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  return sp.caps.getRit && queryDigit("RT;", "RT", onOut, timeoutMs);
}

bool elecraftSetRitEnabled(const RadioProfile& sp, bool on) {
  return sp.caps.setRit && asciiSendAndVerify(sp, on ? "RT1;" : "RT0;", elecraftQueryRitEnabled, on);
}

bool elecraftQueryXitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  return sp.caps.getXit && queryDigit("XT;", "XT", onOut, timeoutMs);
}

bool elecraftSetXitEnabled(const RadioProfile& sp, bool on) {
  return sp.caps.setXit && asciiSendAndVerify(sp, on ? "XT1;" : "XT0;", elecraftQueryXitEnabled, on);
}

bool elecraftQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getRit) return false;
  AsciiReply line;
  int16_t hz = 0;
  if (!transactAsciiCommand("RO;", line, "RO", timeoutMs) || !elecraftRitOffsetDecode(line.c_str() + 2, hz)) {
    return false;
  }
  hzOut = hz;
  return true;
}

bool elecraftSetRitOffsetHz(const RadioProfile& sp, int32_t hz) {
  if (!sp.caps.setRit || hz < -9999 || hz > 9999) return false;
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "RO%c%04ld;", hz < 0 ? '-' : '+', labs((long)hz));
  if (!asciiSendSimpleCommand(cmd)) return false;
  int32_t readBack = 0;
  return elecraftQueryRitOffsetHz(sp, readBack, kCatReplyTimeoutMs) && labs((long)(readBack - hz)) < 10;
}

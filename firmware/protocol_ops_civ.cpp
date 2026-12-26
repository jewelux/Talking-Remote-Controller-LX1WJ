#include "protocol_ops_civ.h"

#include "bcd_codec.h"
#include "cat_setting_codec.h"
#include "engine_civ.h"
#include "protocol_ascii.h"
#include "protocol_civ.h"
#include "radio_band_codec.h"
#include "radio_protocol.h"
#include "radio_state.h"
#include "rx_filter_codec.h"

#include <string.h>

// A sub-command that answers one value byte: cmd sub -> cmd sub value (16, 1C, 21 ...).
static bool civQuerySubByte(uint8_t cmd, uint8_t subcmd, uint8_t& valueOut, uint32_t timeoutMs) {
  civFlushInput();
  const uint8_t sub[] = {subcmd};
  civSend(cmd, sub, 1);
  const std::optional<CivFrame> d = waitReply(cmd, timeoutMs);
  if (!d || d->payloadLen < 2 || d->payload[0] != subcmd) return false;
  valueOut = d->payload[1];
  return true;
}

static bool civSetSubByte(uint8_t cmd, uint8_t subcmd, uint8_t value) {
  civFlushInput();
  const uint8_t pl[] = {subcmd, value};
  civSend(cmd, pl, 2);
  return true;
}

// An on/off sub-command: any value byte but 00 is on.
static bool civQuerySubFlag(uint8_t cmd, uint8_t subcmd, bool& onOut, uint32_t timeoutMs) {
  uint8_t value = 0;
  if (!civQuerySubByte(cmd, subcmd, value, timeoutMs)) return false;
  onOut = value != 0x00;
  return true;
}

static bool civSetSubFlag(uint8_t cmd, uint8_t subcmd, bool on) {
  return civSetSubByte(cmd, subcmd, on ? 0x01 : 0x00);
}

static void civSettleAfterWrite() {
  delay(40);
  pumpIncoming(40);
}

static bool civWriteRitOffsetFrame(const uint8_t* payload, size_t payloadLen) {
  civFlushInput();
  civSend(0x21, payload, payloadLen);
  civSettleAfterWrite();
  return true;
}

// After a write: settles, then reads the setting back with query; true when the radio has expected.
template <typename T, typename U>
static bool civSettleAndVerify(const RadioProfile& sp, bool (*query)(const RadioProfile&, T&, uint32_t),
                               const U& expected) {
  civSettleAfterWrite();
  T readBack{};
  return query(sp, readBack, kCatReplyTimeoutMs) && readBack == expected;
}

// The data bytes of a 1A menu item: 1A group item -> 1A group item data (len bytes, at most 2).
static bool civQueryMenuData(uint8_t group, uint16_t item, uint8_t* dataOut, uint8_t len, uint32_t timeoutMs) {
  civFlushInput();
  const uint8_t sub[] = {group, (uint8_t)((item >> 8) & 0xFF), (uint8_t)(item & 0xFF)};
  civSend(0x1A, sub, 3);
  const std::optional<CivFrame> d = waitReply(0x1A, timeoutMs);
  if (!d || d->payloadLen < 3 + len) return false;
  if (d->payload[0] != group || d->payload[1] != ((item >> 8) & 0xFF) || d->payload[2] != (item & 0xFF)) return false;
  memcpy(dataOut, d->payload.data() + 3, len);
  return true;
}

static bool civSetMenuData(uint8_t group, uint16_t item, const uint8_t* data, uint8_t len) {
  uint8_t pl[5] = {group, (uint8_t)((item >> 8) & 0xFF), (uint8_t)(item & 0xFF)};
  if (len > sizeof(pl) - 3) return false;
  memcpy(pl + 3, data, len);
  civFlushInput();
  civSend(0x1A, pl, 3u + len);
  return true;
}

static bool civQueryMenuByte(uint8_t group, uint16_t item, uint8_t& valueOut, uint32_t timeoutMs) {
  return civQueryMenuData(group, item, &valueOut, 1, timeoutMs);
}

static bool civSetMenuByte(uint8_t group, uint16_t item, uint8_t value) {
  return civSetMenuData(group, item, &value, 1);
}

// A menu level as two BCD bytes, 0000..0255: 1A group item -> 1A group item hi lo.
static bool civQueryMenuLevel(uint8_t group, uint16_t item, uint16_t& valueOut, uint32_t timeoutMs) {
  uint8_t data[2] = {};
  if (!civQueryMenuData(group, item, data, sizeof(data), timeoutMs) || !bcdBytesValid(data, 2)) return false;
  const uint64_t value = bcdDecodeMsbFirst(data, 2);
  if (value > 255) return false;
  valueOut = (uint16_t)value;
  return true;
}

static bool civSetMenuLevel(uint8_t group, uint16_t item, uint16_t value) {
  if (value > 255) return false;
  uint8_t data[2] = {};
  bcdEncodeMsbFirst(value, data, 2);
  return civSetMenuData(group, item, data, sizeof(data));
}

// A level as two BCD bytes after the sub-command, 0000..0255: cmd sub -> cmd sub hi lo (14, 15).
static bool civQuerySubLevel(uint8_t cmd, uint8_t subcmd, uint16_t& valueOut, uint32_t timeoutMs) {
  civFlushInput();
  const uint8_t sub[] = {subcmd};
  civSend(cmd, sub, 1);
  const std::optional<CivFrame> d = waitReply(cmd, timeoutMs);
  if (!d || d->payloadLen < 3 || d->payload[0] != subcmd || !bcdBytesValid(d->payload.data() + 1, 2)) return false;
  const uint64_t value = bcdDecodeMsbFirst(d->payload.data() + 1, 2);
  if (value > 255) return false;
  valueOut = (uint16_t)value;
  return true;
}

static bool civQuery14Value(uint8_t subcmd, uint16_t& valueOut, uint32_t timeoutMs) {
  return civQuerySubLevel(0x14, subcmd, valueOut, timeoutMs);
}

static bool civSet14Value(uint8_t subcmd, uint16_t value) {
  if (value > 255) return false;
  uint8_t pl[] = {subcmd, 0x00, 0x00};
  bcdEncodeMsbFirst(value, pl + 1, 2);
  civFlushInput();
  civSend(0x14, pl, 3);
  return true;
}

static bool isIcom7760Profile(const RadioProfile& sp) {
  return sp.model == RadioModel::Ic7760;
}

static uint8_t civMainSubSelector(bool main) {
  return main ? 0x00 : 0x01;
}

static void civSendMainSub(uint8_t mainSub, uint8_t cmd, const uint8_t* data, size_t dataLen) {
  uint8_t pl[32];
  if (dataLen + 2 > sizeof(pl)) return;
  pl[0] = mainSub;
  pl[1] = cmd;
  if (data && dataLen) memcpy(pl + 2, data, dataLen);
  civSend(0x29, pl, dataLen + 2);
}

// The reply to a 0x29 command, with the echoed main/sub selector and inner
// command removed from the payload.
static std::optional<CivFrame> waitMainSubReply(uint8_t mainSub, uint8_t innerCmd, uint32_t timeoutMs) {
  std::optional<CivFrame> d = waitReply(0x29, timeoutMs);
  if (!d || d->payloadLen < 2) return std::nullopt;
  if (d->payload[0] != mainSub || d->payload[1] != innerCmd) return std::nullopt;
  d->dropPayloadPrefix(2);
  return d;
}

static bool civQueryMainSubFrequency(uint8_t mainSub, uint64_t& hzOut, uint32_t timeoutMs) {
  civFlushInput();
  civSendMainSub(mainSub, 0x03, nullptr, 0);
  const std::optional<CivFrame> d = waitMainSubReply(mainSub, 0x03, timeoutMs);
  return d && d->payloadLen >= 5 && civDecodeFrequency(d->payload.data(), hzOut);
}

static bool civSetMainSubFrequency(uint8_t mainSub, uint64_t hz) {
  uint8_t bcd[5] = {0};
  bcdEncodeLsbFirst(hz, bcd, 5);
  civFlushInput();
  civSendMainSub(mainSub, 0x05, bcd, 5);
  civSettleAfterWrite();
  uint64_t readBack = 0;
  return civQueryMainSubFrequency(mainSub, readBack, kCatReplyTimeoutMs) && readBack == hz;
}

static bool civQueryMainSubMode(uint8_t mainSub, uint8_t& modeOut, uint8_t& filterOut, uint32_t timeoutMs) {
  civFlushInput();
  civSendMainSub(mainSub, 0x04, nullptr, 0);
  const std::optional<CivFrame> d = waitMainSubReply(mainSub, 0x04, timeoutMs);
  if (!d || d->payloadLen < 1) return false;
  modeOut = d->payload[0];
  filterOut = d->payloadLen >= 2 ? d->payload[1] : 1;
  return true;
}

static bool civSetMainSubMode(uint8_t mainSub, uint8_t mode, uint8_t filter) {
  const uint8_t pl[] = {mode, filter};
  civFlushInput();
  civSendMainSub(mainSub, 0x06, pl, 2);
  civSettleAfterWrite();
  uint8_t readMode = 0xFF;
  uint8_t readFilter = 0xFF;
  return civQueryMainSubMode(mainSub, readMode, readFilter, kCatReplyTimeoutMs) &&
         readMode == mode &&
         readFilter == filter;
}

static bool decodeIcomNotchWidth(uint8_t raw, NotchWidth& widthOut) {
  switch (raw) {
    case 0x00: widthOut = NOTCH_WIDTH_WIDE; return true;
    case 0x01: widthOut = NOTCH_WIDTH_MID; return true;
    case 0x02: widthOut = NOTCH_WIDTH_NAR; return true;
    default: return false;
  }
}

static uint8_t encodeIcomNotchWidth(NotchWidth width) {
  switch (width) {
    case NOTCH_WIDTH_WIDE: return 0x00;
    case NOTCH_WIDTH_MID: return 0x01;
    case NOTCH_WIDTH_NAR: return 0x02;
    default: return 0x02;
  }
}

bool civQueryFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getFreq) return false;
  civFlushInput();
  civSend(0x03, nullptr, 0);
  const std::optional<CivFrame> d = waitReply(0x03, timeoutMs);
  return d && d->payloadLen >= 5 && civDecodeFrequency(d->payload.data(), hzOut);
}

bool civSetFrequency(const RadioProfile& sp, uint64_t hz) {
  if (!sp.caps.setFreq) return false;
  uint8_t bcd[5] = {0};
  bcdEncodeLsbFirst(hz, bcd, 5);
  civFlushInput();
  civSend(0x05, bcd, 5);
  return civSettleAndVerify(sp, civQueryFrequency, hz);
}

bool civQueryMode(const RadioProfile& sp, uint8_t& modeOut, uint32_t timeoutMs) {
  if (!sp.caps.getMode) return false;
  civFlushInput();
  civSend(0x04, nullptr, 0);
  const std::optional<CivFrame> d = waitReply(0x04, timeoutMs);
  if (!d || d->payloadLen < 1) return false;
  modeOut = d->payload[0];
  return true;
}

bool civSetMode(const RadioProfile& sp, uint8_t mode, uint8_t filter) {
  if (!sp.caps.setMode) return false;
  uint8_t pl[2] = {mode, filter};
  civFlushInput();
  civSend(0x06, pl, 2);
  // Only the mode is compared: the filter byte of the 04 reply is optional.
  if (!sp.caps.getMode) return true;
  return civSettleAndVerify(sp, civQueryMode, mode);
}

bool civQuerySMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  uint16_t raw = 0;
  if (!sp.caps.getSmeter || !civQuerySubLevel(0x15, 0x02, raw, timeoutMs)) return false;
  rawOut = raw;
  return true;
}

bool civQueryPoMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  uint16_t raw = 0;
  if (!sp.caps.getPower || !civQuerySubLevel(0x15, 0x11, raw, timeoutMs)) return false;
  rawOut = raw;
  return true;
}

bool civQuerySWRRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs) {
  uint16_t raw = 0;
  if (!sp.caps.getSwr || !civQuerySubLevel(0x15, 0x12, raw, timeoutMs)) return false;
  rawOut = raw;
  return true;
}

bool civQueryCompRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs) {
  return sp.protocol == PROTO_CIV && sp.caps.getComp && civQuerySubLevel(0x15, 0x14, rawOut, timeoutMs);
}

// 15 13: 0000 minimum, 0120 maximum (the IC-7300 manual, the IC-705 and IC-7760 CI-V guides;
// Hamlib's ALC table).
bool civQueryAlcRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getAlc) return false;
  return civQuerySubLevel(0x15, 0x13, rawOut, timeoutMs);
}

bool civQueryRfPowerLevel(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (!sp.caps.getRfPower) return false;
  return civQuery14Value(0x0A, valueOut, timeoutMs);
}

bool civSetRfPowerLevel(const RadioProfile& sp, uint16_t value) {
  if (!sp.caps.setRfPower) return false;
  if (!civSet14Value(0x0A, value)) return false;
  return civSettleAndVerify(sp, civQueryRfPowerLevel, value);
}

bool civQueryNr(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getNr) return false;
  return civQuerySubFlag(0x16, 0x40, onOut, timeoutMs);
}

bool civSetNr(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNr) return false;
  if (!civSetSubFlag(0x16, 0x40, on)) return false;
  return civSettleAndVerify(sp, civQueryNr, on);
}

bool civQueryNrLevel(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getNrLevel) return false;
  return civQuery14Value(0x06, valueOut, timeoutMs);
}

// Writes the NR level and reads it back; within one step counts as set.
static bool civWriteNrLevel(const RadioProfile& sp, uint16_t value) {
  if (!civSet14Value(0x06, value)) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQueryNrLevel(sp, readBack, kCatReplyTimeoutMs) && readBack + 1 >= value && readBack <= value + 1;
}

// An Icom with NR off may refuse the level: NR is then switched on for it, and back off when the
// level is still refused, so a failed write leaves NR as it was.
bool civSetNrLevel(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setNrLevel) return false;
  if (civWriteNrLevel(sp, value)) return true;
  bool nrOn = false;
  if (!civQueryNr(sp, nrOn, kCatReplyTimeoutMs) || nrOn) return false;
  if (civSetNr(sp, true) && civWriteNrLevel(sp, value)) return true;
  civSetNr(sp, false);
  return false;
}

bool civQueryNb(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getNb) return false;
  return civQuerySubFlag(0x16, 0x22, onOut, timeoutMs);
}

bool civSetNb(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNb) return false;
  if (!civSetSubFlag(0x16, 0x22, on)) return false;
  return civSettleAndVerify(sp, civQueryNb, on);
}

bool civQueryNbLevel(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getNbLevel) return false;
  return civQuery14Value(0x12, valueOut, timeoutMs);
}

bool civSetNbLevel(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setNbLevel) return false;
  if (!civSet14Value(0x12, value)) return false;
  return civSettleAndVerify(sp, civQueryNbLevel, value);
}

bool civQueryProc(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getProc) return false;
  return civQuerySubFlag(0x16, 0x44, onOut, timeoutMs);
}

bool civQueryProcLevel(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getProc) return false;
  return civQuery14Value(0x0E, valueOut, timeoutMs);
}

bool civQueryMicGain(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getMicGain) return false;
  return civQuery14Value(0x0B, valueOut, timeoutMs);
}

bool civQueryVox(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getVox) return false;
  return civQuerySubFlag(0x16, 0x46, onOut, timeoutMs);
}

bool civQueryVoxGain(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getVox) return false;
  return civQuery14Value(0x16, valueOut, timeoutMs);
}

// The 1A 05 menu address of the VOX delay, where Hamlib's VOXDELAY and the model's CI-V guide
// agree (on the IC-7100, 0165 in both), else from the guide alone: the IC-7110 at 0425, the IC-7760
// at 0365 (Function > VOX; Hamlib's 0182 is its Internet access line). Other models keep it
// elsewhere (the IC-7300 MK2 at 0267, the IC-9700 at 0330).
bool civVoxDelayAddr(RadioModel model, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300: addrOut = 0x0191; return true;
    case RadioModel::Ic705: addrOut = 0x0359; return true;
    case RadioModel::Ic7100: addrOut = 0x0165; return true;
    case RadioModel::Ic7110: addrOut = 0x0425; return true;
    case RadioModel::Ic7760: addrOut = 0x0365; return true;
    default: return false;
  }
}

// 00..20 in BCD, tenths of a second.
bool civQueryVoxDelayMs(const RadioProfile& sp, uint16_t& msOut, uint32_t timeoutMs) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.getVox || !civVoxDelayAddr(sp.model, addr)) return false;
  uint8_t raw = 0;
  if (!civQueryMenuByte(0x05, addr, raw, timeoutMs)) return false;
  if (!bcdByteValid(raw)) return false;
  const uint8_t tenths = bcdByteDecode(raw);
  if (tenths > 20) return false;
  msOut = (uint16_t)(tenths * 100);
  return true;
}

// Sets a 16 on/off function and reads it back.
static bool civSetToggleSubChecked(uint8_t subcmd, bool on) {
  if (!civSetSubFlag(0x16, subcmd, on)) return false;
  civSettleAfterWrite();
  bool readBack = false;
  return civQuerySubFlag(0x16, subcmd, readBack, kCatReplyTimeoutMs) && readBack == on;
}

// Sets a 14 level and reads it back.
static bool civSet14ValueChecked(uint8_t subcmd, uint16_t value) {
  if (!civSet14Value(subcmd, value)) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQuery14Value(subcmd, readBack, kCatReplyTimeoutMs) && readBack == value;
}

bool civSetProc(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setProc) return false;
  return civSetToggleSubChecked(0x44, on);
}

bool civSetProcLevel(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setProc) return false;
  return civSet14ValueChecked(0x0E, value);
}

bool civSetMicGain(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setMicGain) return false;
  return civSet14ValueChecked(0x0B, value);
}

// 14 02, the RF gain, 0000..0255 (the IC-7300, IC-705 and IC-7760 CI-V guides).
bool civQueryRfGain(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getRfGain || sp.settings.rfGain != RfGainEncoding::Civ) return false;
  return civQuery14Value(0x02, rawOut, timeoutMs);
}

bool civSetRfGain(const RadioProfile& sp, uint16_t raw) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setRfGain || sp.settings.rfGain != RfGainEncoding::Civ) return false;
  return civSet14ValueChecked(0x02, raw);
}

bool civSetVox(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVox) return false;
  return civSetToggleSubChecked(0x46, on);
}

bool civSetVoxGain(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVox) return false;
  return civSet14ValueChecked(0x16, value);
}

bool civSetVoxDelayMs(const RadioProfile& sp, uint16_t ms) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setVox || !civVoxDelayAddr(sp.model, addr) || ms > 2000) return false;
  const uint8_t tenths = (uint8_t)((ms + 50) / 100);
  if (!civSetMenuByte(0x05, addr, bcdByteEncode(tenths))) return false;
  return civSettleAndVerify(sp, civQueryVoxDelayMs, tenths * 100);
}

bool civQueryNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getNotch) return false;
  return civQuerySubFlag(0x16, 0x48, onOut, timeoutMs);
}

bool civSetNotch(const RadioProfile& sp, bool on) {
  if (!sp.caps.setNotch) return false;
  if (!civSetSubFlag(0x16, 0x48, on)) return false;
  return civSettleAndVerify(sp, civQueryNotch, on);
}

// 16 57: the manual notch width (00 wide, 01 mid, 02 narrow).
bool civQueryNotchWidth(const RadioProfile& sp, NotchWidth& widthOut, uint32_t timeoutMs) {
  if (!sp.caps.getNotchWidth) return false;
  uint8_t raw = 0;
  if (!civQuerySubByte(0x16, 0x57, raw, timeoutMs)) return false;
  return decodeIcomNotchWidth(raw, widthOut);
}

bool civSetNotchWidth(const RadioProfile& sp, NotchWidth width) {
  if (!sp.caps.setNotchWidth || width == NOTCH_WIDTH_UNKNOWN) return false;
  if (!civSetSubByte(0x16, 0x57, encodeIcomNotchWidth(width))) return false;
  return civSettleAndVerify(sp, civQueryNotchWidth, width);
}

bool civQueryPbtInner(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getPbtInner) return false;
  return civQuery14Value(0x07, valueOut, timeoutMs);
}

bool civSetPbtInner(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setPbtInner) return false;
  if (!civSet14Value(0x07, value)) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQueryPbtInner(sp, readBack, kCatReplyTimeoutMs) &&
         readBack >= (value > 1 ? value - 1 : 0) &&
         readBack <= value + 1;
}

bool civQueryPbtOuter(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getPbtOuter) return false;
  return civQuery14Value(0x08, valueOut, timeoutMs);
}

bool civSetPbtOuter(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setPbtOuter) return false;
  if (!civSet14Value(0x08, value)) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQueryPbtOuter(sp, readBack, kCatReplyTimeoutMs) &&
         readBack >= (value > 1 ? value - 1 : 0) &&
         readBack <= value + 1;
}

// 16 12: the AGC time constant preset, 01 fast, 02 mid, 03 slow (the IC-7300, IC-705 and IC-7760
// CI-V guides, Hamlib).
bool civQueryAgc(const RadioProfile& sp, AgcMode& out, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getAgc) return false;
  uint8_t raw = 0;
  return civQuerySubByte(0x16, 0x12, raw, timeoutMs) && civAgcDecode(raw, out);
}

bool civSetAgc(const RadioProfile& sp, AgcMode mode) {
  uint8_t raw = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setAgc || !civAgcEncode(mode, raw)) return false;
  if (!civSetSubByte(0x16, 0x12, raw)) return false;
  return civSettleAndVerify(sp, civQueryAgc, mode);
}

// 16 02: 00 off, 01 P.AMP1, 02 P.AMP2 (the IC-7300, IC-705 and IC-7760 CI-V guides, Hamlib).
bool civQueryPreampLevel(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getPreamp) return false;
  uint8_t raw = 0;
  return civQuerySubByte(0x16, 0x02, raw, timeoutMs) && civPreampDecode(raw, sp.settings.preampLevels, levelOut);
}

bool civSetPreampLevel(const RadioProfile& sp, uint8_t level) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setPreamp || level > sp.settings.preampLevels) return false;
  if (!civSetSubByte(0x16, 0x02, level)) return false;
  return civSettleAndVerify(sp, civQueryPreampLevel, level);
}

// 11: the attenuator in dB, BCD, with no sub command (the CI-V guides, Hamlib).
bool civQueryAttDb(const RadioProfile& sp, uint8_t& dbOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getAtt) return false;
  civFlushInput();
  civSend(0x11, nullptr, 0);
  const std::optional<CivFrame> d = waitReply(0x11, timeoutMs);
  if (!d || d->payloadLen < 1) return false;
  return civAttDecode(d->payload[0], dbOut);
}

bool civSetAttDb(const RadioProfile& sp, uint8_t db) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setAtt) return false;
  if (db != 0 && !attStepOfDb(sp.settings.attDb, sp.settings.attLevels, db)) return false;
  civFlushInput();
  const uint8_t pl[] = {civAttEncode(db)};
  civSend(0x11, pl, 1);
  return civSettleAndVerify(sp, civQueryAttDb, db);
}

// 16 47: 00 off, 01 semi, 02 full (the IC-7300 manual, the IC-705 and IC-7760 CI-V guides,
// Hamlib, flrig).
bool civQueryBreakIn(const RadioProfile& sp, BreakInMode& out, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getBreakIn) return false;
  uint8_t raw = 0;
  return civQuerySubByte(0x16, 0x47, raw, timeoutMs) && civBreakInDecode(raw, out);
}

bool civSetBreakIn(const RadioProfile& sp, BreakInMode mode) {
  uint8_t raw = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setBreakIn || !civBreakInEncode(mode, raw)) return false;
  if (!civSetSubByte(0x16, 0x47, raw)) return false;
  return civSettleAndVerify(sp, civQueryBreakIn, mode);
}

// 14 09: 0000 = 300 Hz, 0128 = 600 Hz, 0255 = 900 Hz (the IC-7300 manual, the IC-705 and IC-7760
// CI-V guides, Hamlib).
bool civQueryCwPitchHz(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getCwPitch) return false;
  uint16_t raw = 0;
  if (!civQuery14Value(0x09, raw, timeoutMs) || raw > 255) return false;
  hzOut = civCwPitchRawToHz(raw);
  return true;
}

bool civSetCwPitchHz(const RadioProfile& sp, uint16_t hz) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setCwPitch || hz < 300 || hz > 900) return false;
  if (!civSet14Value(0x09, civCwPitchHzToRaw(hz))) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  if (!civQueryCwPitchHz(sp, readBack, kCatReplyTimeoutMs)) return false;
  return readBack + 5 >= hz && readBack <= hz + 5;
}

// 14 0C: 0000 = 6 WPM, 0255 = 48 WPM (the IC-7300 and IC-7100 manuals, the IC-705 CI-V guide,
// flrig, Hamlib; Hamlib alone for the IC-7760's range, none checked for the IC-7110's).
bool civQueryCwSpeedWpm(const RadioProfile& sp, uint16_t& wpmOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getCwSpeed) return false;
  uint16_t raw = 0;
  if (!civQuery14Value(0x0C, raw, timeoutMs) || raw > 255) return false;
  wpmOut = civCwSpeedRawToWpm(raw);
  return true;
}

bool civSetCwSpeedWpm(const RadioProfile& sp, uint16_t wpm) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setCwSpeed) return false;
  if (wpm < kCivCwSpeedMinWpm || wpm > kCivCwSpeedMaxWpm) return false;
  if (!civSet14Value(0x0C, civCwSpeedWpmToRaw(wpm))) return false;
  return civSettleAndVerify(sp, civQueryCwSpeedWpm, wpm);
}

// 16 32, the IC-7760's APF (its CI-V reference guide).
bool civQueryApfWidth(const RadioProfile& sp, ApfWidth& out, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getApfWidth) return false;
  uint8_t raw = 0;
  return civQuerySubByte(0x16, 0x32, raw, timeoutMs) && civApfWidthDecode(raw, out);
}

bool civSetApfWidth(const RadioProfile& sp, ApfWidth width) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setApfWidth) return false;
  if (!civSetSubByte(0x16, 0x32, (uint8_t)width)) return false;
  return civSettleAndVerify(sp, civQueryApfWidth, width);
}

// 16 58: 00 wide, 01 mid, 02 narrow (the IC-7300 manual, the IC-705, IC-7110 and IC-7760 CI-V guides;
// Hamlib and the HamPod Icom firmware have the command).
bool civQueryTxBandwidth(const RadioProfile& sp, TxBandwidth& out, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getTxBandwidth) return false;
  uint8_t raw = 0;
  if (!civQuerySubByte(0x16, 0x58, raw, timeoutMs) || raw > (uint8_t)TxBandwidth::Narrow) return false;
  out = (TxBandwidth)raw;
  return true;
}

bool civSetTxBandwidth(const RadioProfile& sp, TxBandwidth width) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setTxBandwidth) return false;
  return civSetSubByte(0x16, 0x58, (uint8_t)width) && civSettleAndVerify(sp, civQueryTxBandwidth, width);
}

// 14 0F: 0000 = 2.0 dots, 0255 = 13.0 dots (the IC-7300, IC-705, IC-7760, IC-7100 and IC-7110 CI-V
// guides; Hamlib).
bool civQueryCwDelayTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getCwDelay) return false;
  uint16_t raw = 0;
  if (!civQuery14Value(0x0F, raw, timeoutMs) || raw > 255) return false;
  tenthsOut = civBreakInDelayRawToTenths(raw);
  return true;
}

bool civSetCwDelayTenths(const RadioProfile& sp, uint16_t tenths) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setCwDelay) return false;
  if (tenths < kCivBreakInDelayMinTenths || tenths > kCivBreakInDelayMaxTenths) return false;
  if (!civSet14Value(0x0F, civBreakInDelayTenthsToRaw(tenths))) return false;
  return civSettleAndVerify(sp, civQueryCwDelayTenths, tenths);
}

// A 16 function that is only off (00) or on (01); any other byte is not a valid reply.
static bool civQuery16OnOff(uint8_t subcmd, bool& onOut, uint32_t timeoutMs) {
  uint8_t raw = 0;
  if (!civQuerySubByte(0x16, subcmd, raw, timeoutMs)) return false;
  if (raw > 0x01) return false;
  onOut = raw == 0x01;
  return true;
}

// 16 41: the auto notch, 00 off, 01 on (the IC-7300 manual, the IC-705 and IC-7760 CI-V guides,
// Hamlib).
bool civQueryAutoNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getAutoNotch) return false;
  return civQuery16OnOff(0x41, onOut, timeoutMs);
}

bool civSetAutoNotch(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setAutoNotch) return false;
  if (!civSetSubFlag(0x16, 0x41, on)) return false;
  return civSettleAndVerify(sp, civQueryAutoNotch, on);
}

// 16 42 and 16 43 (the IC-7300 manual, the IC-705 and IC-7760 CI-V guides, Hamlib).
bool civQueryTone(const RadioProfile& sp, bool& toneOut, bool& tsqlOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getTone) return false;
  return civQuery16OnOff(0x42, toneOut, timeoutMs) && civQuery16OnOff(0x43, tsqlOut, timeoutMs);
}

bool civSetTone(const RadioProfile& sp, bool tone, bool tsql) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setTone || (tone && tsql)) return false;
  // The one turned off first, so the two are never on together.
  const uint8_t offFirst = tone ? 0x43 : 0x42;
  if (!civSetSubFlag(0x16, offFirst, false)) return false;
  civSettleAfterWrite();
  if (!civSetSubFlag(0x16, tone ? 0x42 : 0x43, tone || tsql)) return false;
  civSettleAfterWrite();
  bool toneBack = !tone;
  bool tsqlBack = !tsql;
  return civQueryTone(sp, toneBack, tsqlBack, kCatReplyTimeoutMs) && toneBack == tone && tsqlBack == tsql;
}

// 1B 00 and 1B 01: 00 08 85 = 88.5 Hz (the CI-V guides, Hamlib).
static bool civQueryToneFreq(uint8_t subcmd, uint16_t& tenthsOut, uint32_t timeoutMs) {
  civFlushInput();
  const uint8_t sub[] = {subcmd};
  civSend(0x1B, sub, 1);
  const std::optional<CivFrame> d = waitReply(0x1B, timeoutMs);
  if (!d || d->payloadLen < 4 || d->payload[0] != subcmd) return false;
  return civToneDecode(d->payload.data() + 1, tenthsOut);
}

static void civSetToneFreq(uint8_t subcmd, uint16_t tenths) {
  uint8_t pl[4] = {subcmd};
  civToneEncode(tenths, pl + 1);
  civFlushInput();
  civSend(0x1B, pl, sizeof(pl));
  civSettleAfterWrite();
}

bool civQueryCtcssTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getCtcss) return false;
  return civQueryToneFreq(0x00, tenthsOut, timeoutMs);
}

bool civSetCtcssTenths(const RadioProfile& sp, uint16_t tenths) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setCtcss) return false;
  civSetToneFreq(0x00, tenths);
  civSetToneFreq(0x01, tenths);
  uint16_t rptBack = 0;
  uint16_t sqlBack = 0;
  return civQueryToneFreq(0x00, rptBack, kCatReplyTimeoutMs) && civQueryToneFreq(0x01, sqlBack, kCatReplyTimeoutMs) && rptBack == tenths &&
         sqlBack == tenths;
}

// 0F: the IC-705 CI-V guide and Hamlib.
bool civQueryRptShift(const RadioProfile& sp, RptShift& out, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getRptShift) return false;
  civFlushInput();
  civSend(0x0F, nullptr, 0);
  const std::optional<CivFrame> d = waitReply(0x0F, timeoutMs);
  if (!d || d->payloadLen < 1) return false;
  switch (d->payload[0]) {
    case 0x00:
    case 0x01:
    case 0x10: out = RptShift::Simplex; return true;
    case 0x11: out = RptShift::Minus; return true;
    case 0x12: out = RptShift::Plus; return true;
    default: return false;
  }
}

bool civSetRptShift(const RadioProfile& sp, RptShift shift) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setRptShift) return false;
  const uint8_t pl[] = {(uint8_t)(shift == RptShift::Minus ? 0x11 : shift == RptShift::Plus ? 0x12 : 0x10)};
  civFlushInput();
  civSend(0x0F, pl, 1);
  return civSettleAndVerify(sp, civQueryRptShift, shift);
}

// 16 50: the dial lock.
bool civQueryDialLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getDialLock) return false;
  return civQuery16OnOff(0x50, onOut, timeoutMs);
}

bool civSetDialLock(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setDialLock) return false;
  if (!civSetSubFlag(0x16, 0x50, on)) return false;
  return civSettleAndVerify(sp, civQueryDialLock, on);
}

// The 1A 05 menu address of the Lock Function (00 MAIN DIAL, 01 PANEL), which says what 16 50 locks:
// the command tables of the IC-7300 and IC-7100 manuals, the IC-705 and IC-7110 CI-V guides and the
// IC-7760 reference manual. Hamlib has none of them.
static bool civLockFunctionAddr(RadioModel model, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300: addrOut = 0x0045; return true;
    case RadioModel::Ic705: addrOut = 0x0063; return true;
    case RadioModel::Ic7100: addrOut = 0x0025; return true;
    case RadioModel::Ic7760: addrOut = 0x0077; return true;
    case RadioModel::Ic7110: addrOut = 0x0064; return true;
    default: return false;
  }
}

static bool civQueryLockFunctionPanel(const RadioProfile& sp, bool& panelOut, uint32_t timeoutMs) {
  uint16_t addr = 0;
  uint8_t raw = 0;
  if (!civLockFunctionAddr(sp.model, addr) || !civQueryMenuByte(0x05, addr, raw, timeoutMs) || raw > 0x01) return false;
  panelOut = raw == 0x01;
  return true;
}

static bool civSetLockFunctionPanel(const RadioProfile& sp, bool panel) {
  uint16_t addr = 0;
  if (!civLockFunctionAddr(sp.model, addr)) return false;
  if (!civSetMenuByte(0x05, addr, panel ? 0x01 : 0x00)) return false;
  return civSettleAndVerify(sp, civQueryLockFunctionPanel, panel);
}

bool civQueryPanelLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getPanelLock) return false;
  bool locked = false;
  bool panel = false;
  if (!civQueryDialLock(sp, locked, timeoutMs) || !civQueryLockFunctionPanel(sp, panel, timeoutMs)) return false;
  onOut = locked && panel;
  return true;
}

bool civSetPanelLock(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setPanelLock) return false;
  if (on) return civSetLockFunctionPanel(sp, true) && civSetDialLock(sp, true);
  bool panel = false;
  if (!civQueryLockFunctionPanel(sp, panel, kCatReplyTimeoutMs)) return false;
  return !panel || (civSetDialLock(sp, false) && civSetLockFunctionPanel(sp, false));
}

// The 1A 05 menu address of the RF/SQL Control, from the same manuals. The IC-705's guide has none.
static bool civRfSqlKnobAddr(RadioModel model, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300: addrOut = 0x0025; return true;
    case RadioModel::Ic7100: addrOut = 0x0007; return true;
    case RadioModel::Ic7760: addrOut = 0x0030; return true;
    case RadioModel::Ic7110: addrOut = 0x0036; return true;
    default: return false;
  }
}

bool civQueryRfSqlKnob(const RadioProfile& sp, RfSqlKnob& out, uint32_t timeoutMs) {
  uint16_t addr = 0;
  uint8_t code = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.getRfSqlKnob || !civRfSqlKnobAddr(sp.model, addr)) return false;
  return civQueryMenuByte(0x05, addr, code, timeoutMs) && rfSqlKnobAt(true, code, out);
}

bool civSetRfSqlKnob(const RadioProfile& sp, RfSqlKnob knob) {
  uint16_t addr = 0;
  uint8_t code = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setRfSqlKnob || !civRfSqlKnobAddr(sp.model, addr)) return false;
  if (!rfSqlKnobCode(true, knob, code) || !civSetMenuByte(0x05, addr, code)) return false;
  return civSettleAndVerify(sp, civQueryRfSqlKnob, knob);
}

// 16 56: the DSP filter type (00 sharp, 01 soft).
bool civQueryFilterShape(const RadioProfile& sp, bool& softOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getFilterShape) return false;
  return civQuery16OnOff(0x56, softOut, timeoutMs);
}

bool civSetFilterShape(const RadioProfile& sp, bool soft) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setFilterShape) return false;
  if (!civSetSubFlag(0x16, 0x56, soft)) return false;
  return civSettleAndVerify(sp, civQueryFilterShape, soft);
}

// The mode group the receive filter width is read in (rx_filter_codec.h).
bool civQueryFilterModeGroup(const RadioProfile& sp, FilterModeGroup& out, uint32_t timeoutMs) {
  uint8_t mode = 0;
  if (sp.protocol != PROTO_CIV || !civQueryMode(sp, mode, timeoutMs)) return false;
  out = civFilterModeGroup(mode);
  return true;
}

// 1A 03: the width of the current filter as a BCD index (the IC-7300, IC-705 and IC-7760 CI-V
// guides, Hamlib icom.c), in Hz on the scale of group.
RxFilterRead civQueryRxWidth(const RadioProfile& sp, FilterModeGroup group, uint16_t& hzOut, uint32_t timeoutMs) {
  RxFilterScale scale;
  if (sp.protocol != PROTO_CIV || !sp.caps.getRxWidth ||
      !rxFilterScaleFor(RxFilterEncoding::Icom, RxFilterLevel::Width, group, scale)) {
    return RxFilterRead::NoReply;
  }
  civFlushInput();
  const uint8_t sub[] = {0x03};
  civSend(0x1A, sub, 1);
  const std::optional<CivFrame> d = waitReply(0x1A, timeoutMs);
  uint8_t code = 0;
  if (!d || d->payloadLen < 2 || d->payload[0] != 0x03) return RxFilterRead::NoReply;
  if (!civWidthCodeDecode(d->payload[1], code) || !scale.has(code)) return RxFilterRead::Unknown;
  hzOut = scale.valueOf(code);
  return RxFilterRead::Ok;
}

bool civSetRxWidth(const RadioProfile& sp, FilterModeGroup group, uint16_t hz) {
  RxFilterScale scale;
  if (sp.protocol != PROTO_CIV || !sp.caps.setRxWidth ||
      !rxFilterScaleFor(RxFilterEncoding::Icom, RxFilterLevel::Width, group, scale)) {
    return false;
  }
  const uint8_t code = rxFilterScaleCodeOf(scale, hz);
  if (scale.valueOf(code) != hz) return false;
  civFlushInput();
  const uint8_t pl[] = {0x03, civWidthCodeEncode(code)};
  civSend(0x1A, pl, 2);
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQueryRxWidth(sp, group, readBack, kCatReplyTimeoutMs) == RxFilterRead::Ok && readBack == hz;
}

// The 1A 05 RX HPF/LPF menu item of group: the IC-7300 manual, the IC-705, IC-7110 and IC-7760 CI-V
// guides, the IC-7100 manual. Hamlib has none of them. The IC-7100's table gives its CW (0070) and
// RTTY (0071) items the data of a tone level, not the cuts, so they are left out.
static bool civRxCutAddr(RadioModel model, FilterModeGroup group, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300:
    case RadioModel::Ic7760:
    case RadioModel::Ic705:
    case RadioModel::Ic7110: {
      const bool cwAt10 = model == RadioModel::Ic7300 || model == RadioModel::Ic7760;
      switch (group) {
        case FilterModeGroup::Ssb: addrOut = 0x0001; return true;
        case FilterModeGroup::Am: addrOut = 0x0004; return true;
        case FilterModeGroup::Fm: addrOut = 0x0007; return true;
        case FilterModeGroup::Cw: addrOut = cwAt10 ? 0x0010 : 0x0015; return true;
        case FilterModeGroup::Rtty: addrOut = cwAt10 ? 0x0011 : 0x0016; return true;
        default: return false;
      }
    }
    case RadioModel::Ic7100:
      switch (group) {
        case FilterModeGroup::Ssb: addrOut = 0x0056; return true;
        case FilterModeGroup::Am: addrOut = 0x0059; return true;
        case FilterModeGroup::Fm: addrOut = 0x0062; return true;
        default: return false;
      }
    default: return false;
  }
}

bool civRxCutAvailable(const RadioProfile& sp, FilterModeGroup group) {
  uint16_t addr = 0;
  return sp.protocol == PROTO_CIV && civRxCutAddr(sp.model, group, addr);
}

// Both cuts of a mode's menu item as the codes of their scales.
struct CivCuts {
  uint8_t low = 0;
  uint8_t high = 0;
};

static RxFilterRead civQueryCuts(uint16_t addr, CivCuts& out, uint32_t timeoutMs) {
  uint8_t data[2] = {};
  if (!civQueryMenuData(0x05, addr, data, sizeof(data), timeoutMs)) return RxFilterRead::NoReply;
  if (!civCutDecode(RxFilterLevel::LowCut, data[0], out.low) || !civCutDecode(RxFilterLevel::HighCut, data[1], out.high)) {
    return RxFilterRead::Unknown;
  }
  return RxFilterRead::Ok;
}

static bool civIsCutLevel(RxFilterLevel level) {
  return level == RxFilterLevel::LowCut || level == RxFilterLevel::HighCut;
}

RxFilterRead civQueryRxCut(const RadioProfile& sp, RxFilterLevel level, FilterModeGroup group, uint16_t& hzOut,
                           uint32_t timeoutMs) {
  uint16_t addr = 0;
  RxFilterScale scale;
  if (sp.protocol != PROTO_CIV || !sp.caps.getRxCut || !civIsCutLevel(level) || !civRxCutAddr(sp.model, group, addr) ||
      !rxFilterScaleFor(RxFilterEncoding::Icom, level, group, scale)) {
    return RxFilterRead::NoReply;
  }
  CivCuts cuts;
  const RxFilterRead read = civQueryCuts(addr, cuts, timeoutMs);
  if (read != RxFilterRead::Ok) return read;
  hzOut = scale.valueOf(level == RxFilterLevel::LowCut ? cuts.low : cuts.high);
  return RxFilterRead::Ok;
}

// The command sets both cuts: the other one is read first and sent back as it was. A low cut at or
// above the high cut is refused, as the guides ask for the low cut below the high.
bool civSetRxCut(const RadioProfile& sp, RxFilterLevel level, FilterModeGroup group, uint16_t hz) {
  uint16_t addr = 0;
  RxFilterScale lowScale;
  RxFilterScale highScale;
  if (sp.protocol != PROTO_CIV || !sp.caps.setRxCut || !civIsCutLevel(level) || !civRxCutAddr(sp.model, group, addr) ||
      !rxFilterScaleFor(RxFilterEncoding::Icom, RxFilterLevel::LowCut, group, lowScale) ||
      !rxFilterScaleFor(RxFilterEncoding::Icom, RxFilterLevel::HighCut, group, highScale)) {
    return false;
  }
  const bool low = level == RxFilterLevel::LowCut;
  const RxFilterScale& scale = low ? lowScale : highScale;
  const uint8_t code = rxFilterScaleCodeOf(scale, hz);
  if (scale.valueOf(code) != hz) return false;
  CivCuts cuts;
  if (civQueryCuts(addr, cuts, kCatReplyTimeoutMs) != RxFilterRead::Ok) return false;
  (low ? cuts.low : cuts.high) = code;
  const uint16_t lowHz = lowScale.valueOf(cuts.low);
  const uint16_t highHz = highScale.valueOf(cuts.high);
  if (lowHz != 0 && highHz != 0 && lowHz >= highHz) return false;
  uint8_t data[2] = {};
  if (!civCutEncode(RxFilterLevel::LowCut, cuts.low, data[0]) || !civCutEncode(RxFilterLevel::HighCut, cuts.high, data[1])) {
    return false;
  }
  if (!civSetMenuData(0x05, addr, data, sizeof(data))) return false;
  civSettleAfterWrite();
  uint16_t readBack = 0;
  return civQueryRxCut(sp, level, group, readBack, kCatReplyTimeoutMs) == RxFilterRead::Ok && readBack == hz;
}

// 16 45: the monitor (1C 02 is the transmit frequency monitor, a different function).
bool civQueryMonitorEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getMonitor) return false;
  return civQuery16OnOff(0x45, onOut, timeoutMs);
}

bool civSetMonitorEnabled(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setMonitor) return false;
  if (!civSetSubFlag(0x16, 0x45, on)) return false;
  return civSettleAndVerify(sp, civQueryMonitorEnabled, on);
}

bool civQueryMonitorLevel(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getMonitorLevel) return false;
  return civQuery14Value(0x15, valueOut, timeoutMs);
}

bool civSetMonitorLevel(const RadioProfile& sp, uint16_t value) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setMonitorLevel) return false;
  if (!civSet14Value(0x15, value)) return false;
  return civSettleAndVerify(sp, civQueryMonitorLevel, value);
}

// The 1A 05 menu address of the CW Side Tone Level (KEYER > EDIT/SET > CW-KEY SET), 0000..0255 for
// 0..100 %: the command tables of the IC-7300 Full Manual ("CW side tone gain") and the IC-7100
// Full Manual, and the IC-705, IC-7110 and IC-7760 CI-V reference guides. Hamlib has none of them.
// The IC-7300 MK2 keeps it at 0218.
bool civSidetoneAddr(RadioModel model, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300: addrOut = 0x0158; return true;
    case RadioModel::Ic705: addrOut = 0x0249; return true;
    case RadioModel::Ic7100: addrOut = 0x0132; return true;
    case RadioModel::Ic7110: addrOut = 0x0291; return true;
    case RadioModel::Ic7760: addrOut = 0x0286; return true;
    default: return false;
  }
}

bool civQuerySidetone(const RadioProfile& sp, uint16_t& valueOut, uint32_t timeoutMs) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.getSidetone || !civSidetoneAddr(sp.model, addr)) return false;
  return civQueryMenuLevel(0x05, addr, valueOut, timeoutMs);
}

bool civSetSidetone(const RadioProfile& sp, uint16_t value) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setSidetone || !civSidetoneAddr(sp.model, addr)) return false;
  if (!civSetMenuLevel(0x05, addr, value)) return false;
  return civSettleAndVerify(sp, civQuerySidetone, value);
}

// The 1A 05 menu address of the CI-V transceive setting, as the model's CI-V guide and Hamlib
// give it. The IC-7760's guide says 0150, but Hamlib has none for it. The IC-7100's is from its
// Advanced Instructions alone (0095), the IC-7110's from its CI-V reference guide (0136); Hamlib
// has neither.
static bool civTransceiveAddr(RadioModel model, uint16_t& addrOut) {
  switch (model) {
    case RadioModel::Ic7300: addrOut = 0x0071; return true;
    case RadioModel::Ic705: addrOut = 0x0131; return true;
    case RadioModel::Ic7100: addrOut = 0x0095; return true;
    case RadioModel::Ic7110: addrOut = 0x0136; return true;
    default: return false;
  }
}

bool civQueryTransceiveEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.getTransceive || !civTransceiveAddr(sp.model, addr)) return false;
  uint8_t raw = 0;
  if (!civQueryMenuByte(0x05, addr, raw, timeoutMs)) return false;
  if (raw > 0x01) return false;
  onOut = raw == 0x01;
  return true;
}

bool civSetTransceiveEnabled(const RadioProfile& sp, bool on) {
  uint16_t addr = 0;
  if (sp.protocol != PROTO_CIV || !sp.caps.setTransceive || !civTransceiveAddr(sp.model, addr)) return false;
  if (!civSetMenuByte(0x05, addr, on ? 0x01 : 0x00)) return false;
  return civSettleAndVerify(sp, civQueryTransceiveEnabled, on);
}

bool civQueryBandStackEntry(const RadioProfile& sp, uint8_t bandCode, uint8_t registerCode, BandStackEntry& entryOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getBandStack) return false;
  if (!bcdByteValid(bandCode) || bandCode < 0x01 || bandCode > 0x15) return false;
  if (registerCode < 0x01 || registerCode > 0x03) return false;
  civFlushInput();
  const uint8_t sub[] = {0x01, bandCode, registerCode};
  civSend(0x1A, sub, 3);
  const std::optional<CivFrame> d = waitReply(0x1A, timeoutMs);
  if (!d || d->payloadLen < 10) return false;
  if (d->payload[0] != 0x01 || d->payload[1] != bandCode || d->payload[2] != registerCode) return false;
  if (!civDecodeFrequency(d->payload.data() + 3, entryOut.freqHz)) return false;
  entryOut.bandCode = bandCode;
  entryOut.registerCode = registerCode;
  entryOut.mode = d->payload[8];
  entryOut.filter = d->payload[9];
  entryOut.dataMode = 0xFF;
  if (sp.settings.dataModes && d->payloadLen > 10) {
    const uint8_t dataMode = civBandStackDataMode(sp.settings.band, d->payload[10]);
    if (dataMode <= sp.settings.dataModes) entryOut.dataMode = dataMode;
  }
  return true;
}

bool civQueryTuner(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getTuner) return false;
  uint8_t value = 0;
  if (!civQuerySubByte(0x1C, 0x01, value, timeoutMs)) return false;
  if (value > 0x02) return false;
  onOut = value != 0x00;
  return true;
}

bool civSetTuner(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setTuner) return false;
  if (!civSetSubByte(0x1C, 0x01, on ? 0x01 : 0x00)) return false;
  return civSettleAndVerify(sp, civQueryTuner, on);
}

bool civStartTune(const RadioProfile& sp) {
  if (sp.protocol != PROTO_CIV || !sp.caps.startTune) return false;
  if (!civSetSubByte(0x1C, 0x01, 0x02)) return false;
  civSettleAfterWrite();
  return true;
}

bool civQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getRxTx) return false;
  uint8_t value = 0;
  if (!civQuerySubByte(0x1C, 0x00, value, timeoutMs)) return false;
  if (value > 0x01) return false;
  txOut = value == 0x01;
  return true;
}

bool civQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getTxFreq) return false;
  civFlushInput();
  const uint8_t sub[] = {0x03};
  civSend(0x1C, sub, 1);
  const std::optional<CivFrame> d = waitReply(0x1C, timeoutMs);
  return d && d->payloadLen >= 6 && d->payload[0] == 0x03 && civDecodeFrequency(d->payload.data() + 1, hzOut);
}

bool civSelectVfoA(const RadioProfile& sp) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVfo) return false;
  if (isIcom7760Profile(sp)) {
    rememberActiveVfo(true);
    return true;
  }
  civFlushInput();
  const uint8_t sub[] = {0x00};
  civSend(0x07, sub, 1);
  civSettleAfterWrite();
  rememberActiveVfo(true);
  return true;
}

bool civSelectVfoB(const RadioProfile& sp) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVfo) return false;
  if (isIcom7760Profile(sp)) {
    rememberActiveVfo(false);
    return true;
  }
  civFlushInput();
  const uint8_t sub[] = {0x01};
  civSend(0x07, sub, 1);
  civSettleAfterWrite();
  rememberActiveVfo(false);
  return true;
}

static uint8_t civEncodeVfoSelector(bool targetVfoA) {
  if (!live.activeVfoKnown) return targetVfoA ? 0x00 : 0x01;
  return (targetVfoA == live.activeVfoA) ? 0x00 : 0x01;
}

static bool civQuerySelectedOrUnselectedFrequencyRaw(uint8_t selector, uint64_t& hzOut, uint32_t timeoutMs) {
  civFlushInput();
  civSend(0x25, &selector, 1);
  const std::optional<CivFrame> d = waitReply(0x25, timeoutMs);
  if (!d || d->payloadLen < 6) return false;
  return d->payload[0] == selector && civDecodeFrequency(d->payload.data() + 1, hzOut);
}

// What the radio is tuned to: frequency, and mode when the profile reads it.
struct CivTuning {
  uint64_t hz = 0;
  uint8_t mode = 0;
  bool operator==(const CivTuning&) const = default;
};

static bool civQueryTuning(const RadioProfile& sp, CivTuning& out) {
  if (!civQueryFrequency(sp, out.hz, kCatReplyTimeoutMs)) return false;
  return !sp.caps.getMode || civQueryMode(sp, out.mode, kCatReplyTimeoutMs);
}

// CI-V cannot report the selected VFO, so it is found by selecting A, then B, until one is tuned
// like the radio was. When neither is, the radio was in memory mode: it is sent back there (08),
// with B selected underneath. When A is tuned like the radio was (B alike, or a memory channel
// alike), A stays selected; that sounds the same.
static bool civEnsureActiveVfoKnown(const RadioProfile& sp) {
  if (live.activeVfoKnown) return true;
  if (sp.protocol != PROTO_CIV) return false;

  CivTuning before;
  if (!civQueryTuning(sp, before)) return false;

  CivTuning now;
  if (!civSelectVfoA(sp) || !civQueryTuning(sp, now)) return false;
  if (now == before) return true;
  if (!civSelectVfoB(sp) || !civQueryTuning(sp, now)) return false;
  if (now == before) return true;

  civFlushInput();
  civSend(0x08, nullptr, 0);
  civSettleAfterWrite();
  return true;
}

// 1A 06 and two bytes: the data mode and the filter, which is 00 with it off (the CI-V guides, Hamlib
// icom.c).
bool civQueryDataMode(const RadioProfile& sp, uint8_t& modeOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.settings.dataModes) return false;
  const uint8_t sub = 0x06;
  civFlushInput();
  civSend(0x1A, &sub, 1);
  const std::optional<CivFrame> d = waitReply(0x1A, timeoutMs);
  if (!d || d->payloadLen < 2 || d->payload[0] != sub || d->payload[1] > sp.settings.dataModes) return false;
  modeOut = d->payload[1];
  return true;
}

bool civSetDataMode(const RadioProfile& sp, uint8_t mode) {
  if (sp.protocol != PROTO_CIV || mode > sp.settings.dataModes) return false;
  uint8_t filter = 0;
  if (mode) {
    civFlushInput();
    civSend(0x04, nullptr, 0);
    const std::optional<CivFrame> d = waitReply(0x04, kCatReplyTimeoutMs);
    if (!d || d->payloadLen < 2 || d->payload[1] < 1 || d->payload[1] > 3) return false;
    filter = d->payload[1];
  }
  const uint8_t data[] = {0x06, mode, filter};
  civFlushInput();
  civSend(0x1A, data, sizeof(data));
  return civSettleAndVerify(sp, civQueryDataMode, mode);
}

// The VFO in use and the other one, by 25 00 and 25 01; the main and sub bands on the IC-7760.
static bool civQueryVfoPair(const RadioProfile& sp, uint64_t& selected, uint64_t& other) {
  if (isIcom7760Profile(sp)) {
    return civQueryMainSubFrequency(civMainSubSelector(true), selected, kCatReplyTimeoutMs) &&
           civQueryMainSubFrequency(civMainSubSelector(false), other, kCatReplyTimeoutMs);
  }
  return civQuerySelectedOrUnselectedFrequencyRaw(0x00, selected, kCatReplyTimeoutMs) &&
         civQuerySelectedOrUnselectedFrequencyRaw(0x01, other, kCatReplyTimeoutMs);
}

static void civSendVfoCommand(uint8_t sub) {
  civFlushInput();
  civSend(0x07, &sub, 1);
  civSettleAfterWrite();
}

bool civCopyVfo(const RadioProfile& sp) {
  if (sp.protocol != PROTO_CIV || !sp.caps.copyVfo) return false;
  civSendVfoCommand(isIcom7760Profile(sp) ? 0xB1 : 0xA0);
  uint64_t selected = 0;
  uint64_t other = 0;
  return civQueryVfoPair(sp, selected, other) && selected == other;
}

bool civSwapVfo(const RadioProfile& sp) {
  if (sp.protocol != PROTO_CIV || !sp.caps.swapVfo) return false;
  uint64_t selected = 0;
  uint64_t other = 0;
  if (!civQueryVfoPair(sp, selected, other)) return false;
  civSendVfoCommand(0xB0);
  // Whether the radio changed the VFOs' contents or the VFO in use, it is not told: ask again next time.
  if (!isIcom7760Profile(sp)) live.activeVfoKnown = false;
  uint64_t newSelected = 0;
  uint64_t newOther = 0;
  return civQueryVfoPair(sp, newSelected, newOther) && newSelected == other && newOther == selected;
}

bool civQueryVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t& hzOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getVfo) return false;
  if (isIcom7760Profile(sp)) return civQueryMainSubFrequency(civMainSubSelector(targetVfoA), hzOut, timeoutMs);
  if (!civEnsureActiveVfoKnown(sp)) return false;
  const uint8_t selector = civEncodeVfoSelector(targetVfoA);
  return civQuerySelectedOrUnselectedFrequencyRaw(selector, hzOut, timeoutMs);
}

bool civSetVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t hz) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVfo) return false;
  if (isIcom7760Profile(sp)) return civSetMainSubFrequency(civMainSubSelector(targetVfoA), hz);
  if (!civEnsureActiveVfoKnown(sp)) return false;
  uint8_t pl[6] = {0};
  pl[0] = civEncodeVfoSelector(targetVfoA);
  bcdEncodeLsbFirst(hz, pl + 1, 5);
  civFlushInput();
  civSend(0x25, pl, 6);
  civSettleAfterWrite();
  uint64_t readBack = 0;
  return civQueryVfoFrequency(sp, targetVfoA, readBack, kCatReplyTimeoutMs) && readBack == hz;
}

bool civQueryVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t& modeOut, uint8_t& filterOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getVfoMode) return false;
  if (isIcom7760Profile(sp)) return civQueryMainSubMode(civMainSubSelector(targetVfoA), modeOut, filterOut, timeoutMs);
  if (!civEnsureActiveVfoKnown(sp)) return false;
  const uint8_t selector = civEncodeVfoSelector(targetVfoA);
  civFlushInput();
  civSend(0x26, &selector, 1);
  const std::optional<CivFrame> d = waitReply(0x26, timeoutMs);
  if (!d || d->payloadLen < 4) return false;
  if (d->payload[0] != selector) return false;
  modeOut = d->payload[1];
  filterOut = d->payload[3];
  return true;
}

bool civSetVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t mode, uint8_t filter) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setVfoMode) return false;
  if (isIcom7760Profile(sp)) return civSetMainSubMode(civMainSubSelector(targetVfoA), mode, filter);
  if (!civEnsureActiveVfoKnown(sp)) return false;
  const uint8_t pl[] = {civEncodeVfoSelector(targetVfoA), mode, 0x00, filter};
  civFlushInput();
  civSend(0x26, pl, 4);
  civSettleAfterWrite();
  uint8_t readMode = 0xFF;
  uint8_t readFilter = 0xFF;
  return civQueryVfoMode(sp, targetVfoA, readMode, readFilter, kCatReplyTimeoutMs) &&
         readMode == mode &&
         readFilter == filter;
}

bool civQuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getSplit) return false;
  civFlushInput();
  civSend(0x0F, nullptr, 0);
  const std::optional<CivFrame> d = waitReply(0x0F, timeoutMs);
  if (!d || d->payloadLen < 1) return false;
  if (d->payload[0] > 0x01) return false;
  onOut = d->payload[0] == 0x01;
  return true;
}

bool civSetSplit(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setSplit) return false;
  civFlushInput();
  const uint8_t data[] = {(uint8_t)(on ? 0x01 : 0x00)};
  civSend(0x0F, data, 1);
  return civSettleAndVerify(sp, civQuerySplit, on);
}

bool civQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getRit) return false;
  uint8_t value = 0;
  if (!civQuerySubByte(0x21, 0x01, value, timeoutMs)) return false;
  if (value > 0x01) return false;
  onOut = value == 0x01;
  return true;
}

bool civSetRitEnabled(const RadioProfile& sp, bool on) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setRit) return false;
  if (!civSetSubByte(0x21, 0x01, on ? 0x01 : 0x00)) return false;
  return civSettleAndVerify(sp, civQueryRitEnabled, on);
}

bool civQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs) {
  if (sp.protocol != PROTO_CIV || !sp.caps.getRit) return false;
  civFlushInput();
  const uint8_t sub[] = {0x00};
  civSend(0x21, sub, 1);
  const std::optional<CivFrame> d = waitReply(0x21, timeoutMs);
  if (!d || d->payloadLen < 4 || d->payload[0] != 0x00 || !bcdBytesValid(d->payload.data() + 1, 2)) return false;
  const int32_t magnitude = (int32_t)bcdDecodeLsbFirst(d->payload.data() + 1, 2);
  const uint8_t sign = d->payload[3];
  if (sign > 0x01) return false;
  hzOut = sign == 0x01 ? -magnitude : magnitude;
  return true;
}

bool civSetRitOffsetHz(const RadioProfile& sp, int32_t hz) {
  if (sp.protocol != PROTO_CIV || !sp.caps.setRit) return false;
  if (hz < -9999 || hz > 9999) return false;

  const uint16_t magnitude = (uint16_t)(hz < 0 ? -hz : hz);
  uint8_t pl[] = {0x00, 0x00, 0x00, (uint8_t)(hz < 0 ? 0x01 : 0x00)};
  bcdEncodeLsbFirst(magnitude, pl + 1, 2);

  (void)civWriteRitOffsetFrame(pl, sizeof(pl));
  int32_t readBack = 0;
  return civQueryRitOffsetHz(sp, readBack, kCatReplyTimeoutMs) && (readBack == hz);
}

#include "radio_catalog.h"
#include "civ_smeter.h"
#include "meter_scale.h"
#include "radio_globals.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii.h"
#include "protocol_ops_civ.h"
#include "protocol_ops_kenwood.h"
#include "protocol_ft847.h"
#include "protocol_ops_yaesu.h"
#include "radio_protocol.h"
#include "radio_state.h"
#include "radio_utils.h"

#include <utility>

static bool isYaesuFtdxAsciiProfile(const RadioProfile& sp) {
  return sp.protocol == PROTO_YAESU_FTDX_ASCII;
}

// Asked every time: A/B on the radio's panel changes it unseen.
static bool readYaesuFtdxActiveVfo(const RadioProfile& sp, uint32_t timeoutMs) {
  if (!isYaesuFtdxAsciiProfile(sp)) return false;
  bool activeVfoA = true;
  if (!asciiQueryActiveVfoA(sp, activeVfoA, timeoutMs)) return false;
  rememberActiveVfo(activeVfoA);
  return true;
}

static bool selectYaesuFtdxVfo(const RadioProfile& sp, bool targetVfoA) {
  if (!isYaesuFtdxAsciiProfile(sp)) return false;
  if (!(targetVfoA ? asciiSelectVfoA(sp) : asciiSelectVfoB(sp))) return false;
  rememberActiveVfo(targetVfoA);
  delay(60);
  return true;
}

// Runs op once, or twice when retry is set and the first try fails.
template <typename Op>
static bool ft8x7RunWithRetry(bool retry, Op op) {
  bool ok = op();
  if (!ok && retry) {
    delay(YAESU_CAT_VFO_SETTLE_MS);
    ok = op();
  }
  return ok;
}

// Runs op on the other VFO, then switches back, keeping the tracked VFO right throughout. A
// query (retry) gets one more try. False when op failed.
template <typename Op>
static bool ft8x7OnOtherVfo(bool retry, Op op) {
  if (!live.activeVfoKnown) rememberActiveVfo(true);
  const bool priorVfoA = live.activeVfoA;
  yaesuCatToggleVfo();
  rememberActiveVfo(!priorVfoA);
  delay(YAESU_CAT_VFO_SETTLE_MS);
  const bool ok = ft8x7RunWithRetry(retry, op);
  delay(YAESU_CAT_VFO_RETURN_GAP_MS);
  yaesuCatToggleVfo();
  rememberActiveVfo(priorVfoA);
  delay(YAESU_CAT_VFO_RETURN_GAP_MS);
  return ok;
}

// Runs op on the target VFO, switching to it and back when it is not the active one. The
// FT-817 cannot report its VFO (0x55 bit 0, which Hamlib reads, does not follow A/B while the
// radio runs), so this goes by the tracked one.
template <typename Op>
static bool ft8x7OnVfo(bool targetVfoA, bool retry, Op op) {
  if (!live.activeVfoKnown) rememberActiveVfo(true);
  if (live.activeVfoA == targetVfoA) return ft8x7RunWithRetry(retry, op);
  return ft8x7OnOtherVfo(retry, op);
}

// ---- Adapters: protocol behaviour that is more than one call, and per-protocol checks ----

// CI-V sends the mode as it is; the others need the profile's code for it.
static bool civCanSetMode(const RadioProfile&, uint8_t) { return true; }
static bool asciiCanSetMode(const RadioProfile& sp, uint8_t mode) {
  return sp.commands->modeSetFormat[0] && profileModeCodeForInternal(sp, mode);
}
static bool yaesuBinaryCanSetMode(const RadioProfile& sp, uint8_t mode) {
  return profileModeCodeForInternal(sp, mode) != nullptr;
}

static SMeterReading civSMeterReading(int32_t raw) {
  SMeterReading reading;
  civDecodeSMeter(raw, reading.sUnits, reading.dbOverS9);
  return reading;
}
static SMeterReading ft8x7SMeterReading(int32_t raw) { return yaesuCatDecodeSMeter((uint8_t)raw); }
static SMeterReading ft847SMeterReading(int32_t raw) { return ft847SMeterFromRaw((uint8_t)raw); }

static bool civCanSetVfoFrequency(const RadioProfile& sp, bool) { return sp.caps.setVfo; }
static bool asciiCanSetVfoFrequency(const RadioProfile& sp, bool targetVfoA) {
  return (targetVfoA ? sp.commands->vfoASetFormat : sp.commands->vfoBSetFormat)[0] != '\0';
}
static bool capsCanSetVfoMode(const RadioProfile& sp) { return sp.caps.setVfoMode; }

static bool asciiSetModeIgnoringFilter(const RadioProfile& sp, uint8_t mode, uint8_t) { return asciiSetMode(sp, mode); }
static bool yaesuCatSetModeIgnoringFilter(const RadioProfile& sp, uint8_t mode, uint8_t) { return yaesuCatSetMode(sp, mode); }
static bool ft847SetModeIgnoringFilter(const RadioProfile& sp, uint8_t mode, uint8_t) { return ft847SetMode(sp, mode); }

static bool ftdxSelectVfoA(const RadioProfile& sp) { return selectYaesuFtdxVfo(sp, true); }
static bool ftdxSelectVfoB(const RadioProfile& sp) { return selectYaesuFtdxVfo(sp, false); }

static bool ftdxQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  return sp.caps.getRxTx && asciiQueryYaesuTxState(sp, txOut, timeoutMs);
}

static bool ftdxQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getTxFreq) return false;
  bool splitOn = false;
  if (querySplit(splitOn, timeoutMs) && splitOn) return queryVfoFrequency(false, hzOut, timeoutMs);
  return queryVfoFrequency(true, hzOut, timeoutMs);
}

static bool ftdxQueryVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t& modeOut, uint8_t& filterOut,
                             uint32_t timeoutMs) {
  if (!sp.caps.getVfoMode) return false;
  if (!readYaesuFtdxActiveVfo(sp, timeoutMs)) return false;
  const bool priorVfoA = live.activeVfoA;
  if (priorVfoA != targetVfoA && !selectYaesuFtdxVfo(sp, targetVfoA)) return false;
  delay(40);
  bool ok = queryMode(modeOut, timeoutMs);
  if (!ok) {
    delay(60);
    ok = queryMode(modeOut, timeoutMs);
  }
  if (priorVfoA != targetVfoA) (void)selectYaesuFtdxVfo(sp, priorVfoA);
  if (!ok) return false;
  filterOut = 1;
  return true;
}

static bool ftdxSetVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t mode, uint8_t) {
  if (!sp.caps.setVfoMode) return false;
  if (!readYaesuFtdxActiveVfo(sp, kCatReplyTimeoutMs)) return false;
  const bool priorVfoA = live.activeVfoA;
  if (priorVfoA != targetVfoA && !selectYaesuFtdxVfo(sp, targetVfoA)) return false;
  delay(40);
  const bool ok = setMode(mode, 1);
  if (priorVfoA != targetVfoA) (void)selectYaesuFtdxVfo(sp, priorVfoA);
  return ok;
}

static bool ft8x7QueryNr(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  return yaesuFt8x7QueryFlag(Ft8x7Flag::Dnr, onOut, timeoutMs);
}
static bool ft8x7SetNr(const RadioProfile&, bool on) {
  return yaesuFt8x7SetFlag(Ft8x7Flag::Dnr, on, YAESU_CAT_REPLY_TIMEOUT_MS) == YaesuEepromWrite::Ok;
}
static bool ft8x7QueryNb(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  return yaesuFt8x7QueryFlag(Ft8x7Flag::Nb, onOut, timeoutMs);
}
static bool ft8x7SetNb(const RadioProfile&, bool on) {
  return yaesuFt8x7SetFlag(Ft8x7Flag::Nb, on, YAESU_CAT_REPLY_TIMEOUT_MS) == YaesuEepromWrite::Ok;
}
static bool ft8x7QueryNotch(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  return yaesuFt8x7QueryFlag(Ft8x7Flag::Dnf, onOut, timeoutMs);
}
static bool ft8x7SetNotch(const RadioProfile&, bool on) {
  return yaesuFt8x7SetFlag(Ft8x7Flag::Dnf, on, YAESU_CAT_REPLY_TIMEOUT_MS) == YaesuEepromWrite::Ok;
}

static bool ft8x7QueryActiveVfo(const RadioProfile& sp, bool& vfoAOut, uint32_t timeoutMs) {
  if (!sp.caps.getVfo) return false;
  bool vfoB = false;
  if (!yaesuFt8x7QueryFlag(Ft8x7Flag::VfoB, vfoB, timeoutMs)) return false;
  vfoAOut = !vfoB;
  rememberActiveVfo(vfoAOut);
  return true;
}

static bool ft8x7QueryDialLock(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  // The FT-817/818 and FT-857/897 keep the lock in their EEPROM, so a lock set on the front
  // panel counts too. Other models get the state HamTRC last set.
  if (!yaesuFt8x7HasFlag(Ft8x7Flag::Lock)) {
    if (!live.lockKnown) return false;
    onOut = live.lockOn;
    return true;
  }
  if (!yaesuFt8x7QueryFlag(Ft8x7Flag::Lock, onOut, timeoutMs)) return false;
  rememberDialLockState(onOut);
  return true;
}

static bool ft8x7SetDialLock(const RadioProfile&, bool on) {
  yaesuCatSetLockDocumentedRaw(on);
  rememberDialLockState(on);
  return true;
}

static bool ft8x7QueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs) {
  if (!sp.caps.getRxTx) return false;
  uint8_t raw = 0;
  if (!yaesuCatQueryTxStatusRaw(raw, timeoutMs)) return false;
  txOut = yaesuCatTxStatusTransmitting(raw);
  return true;
}

// The FT-817/818 picks its VFO over CAT; the FT-857/897 does not.
static bool ft8x7CanPickVfo(const RadioProfile& sp) {
  return sp.caps.setVfo && currentIsFt817Family();
}

static bool ft8x7SelectVfoA(const RadioProfile& sp) {
  if (!ft8x7CanPickVfo(sp)) return false;
  yaesuCatSelectVfoA();
  return true;
}

static bool ft8x7SelectVfoB(const RadioProfile& sp) {
  if (!ft8x7CanPickVfo(sp)) return false;
  yaesuCatSelectVfoB();
  return true;
}

static bool ft8x7CanSetVfoFrequency(const RadioProfile& sp, bool) {
  return sp.caps.setFreq && ft8x7CanPickVfo(sp);
}

static bool ft8x7CanSetVfoMode(const RadioProfile& sp) {
  return sp.caps.setVfoMode && ft8x7CanPickVfo(sp);
}

static bool ft8x7QueryVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t& hzOut, uint32_t timeoutMs) {
  if (!sp.caps.getVfo || !ft8x7CanPickVfo(sp)) return false;
  return ft8x7OnVfo(targetVfoA, true, [&] { return queryFrequency(hzOut, timeoutMs); });
}

static bool ft8x7SetVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t hz) {
  if (!ft8x7CanSetVfoFrequency(sp, targetVfoA)) return false;
  return ft8x7OnVfo(targetVfoA, false, [&] { return setFrequency(hz); });
}

static bool ft8x7QueryVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t& modeOut, uint8_t& filterOut,
                              uint32_t timeoutMs) {
  if (!sp.caps.getVfoMode || !ft8x7CanPickVfo(sp)) return false;
  filterOut = 1;
  return ft8x7OnVfo(targetVfoA, true, [&] { return queryMode(modeOut, timeoutMs); });
}

static bool ft8x7SetVfoMode(const RadioProfile& sp, bool targetVfoA, uint8_t mode, uint8_t filter) {
  if (!ft8x7CanSetVfoMode(sp)) return false;
  return ft8x7OnVfo(targetVfoA, false, [&] { return setMode(mode, filter); });
}

static bool ft8x7QuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  return sp.caps.getSplit && yaesuCatQuerySplit(onOut, timeoutMs);
}

static bool ft8x7SetSplit(const RadioProfile&, bool on) {
  yaesuCatSetSplit(on);
  return true;
}

static bool ft8x7QueryRitEnabled(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  return yaesuFt8x7QueryRit(onOut, timeoutMs);
}

static bool ft8x7SetRitEnabled(const RadioProfile&, bool on) {
  return yaesuFt8x7SetRit(on, 300);
}

static bool ft8x7ToggleRitEnabled(const RadioProfile&, bool& onOut, uint32_t timeoutMs) {
  return yaesuFt8x7ToggleRit(onOut, timeoutMs);
}

// ---- The protocol tables ----

// What each protocol does for the radio_protocol.h calls. A null entry is a call the protocol
// lacks: it fails without talking to the radio, and protocolSupports*() reads it.
struct ProtocolOps {
  bool (*queryFrequency)(const RadioProfile&, uint64_t&, uint32_t) = nullptr;
  bool (*setFrequency)(const RadioProfile&, uint64_t) = nullptr;
  bool (*queryMode)(const RadioProfile&, uint8_t&, uint32_t) = nullptr;
  bool (*setMode)(const RadioProfile&, uint8_t, uint8_t) = nullptr;
  // Whether setMode can send this mode (caps.setMode is checked before).
  bool (*canSetMode)(const RadioProfile&, uint8_t) = nullptr;
  bool (*querySMeterRaw)(const RadioProfile&, int32_t&, uint32_t) = nullptr;
  // The protocol's S-meter decoder; null: smRawToS. A profile's own scale comes first.
  SMeterReading (*sMeterFromRaw)(int32_t) = nullptr;
  bool (*queryPoMeterRaw)(const RadioProfile&, int32_t&, uint32_t) = nullptr;
  bool (*querySWRRaw)(const RadioProfile&, int32_t&, uint32_t) = nullptr;
  bool (*queryNr)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setNr)(const RadioProfile&, bool) = nullptr;
  bool (*queryNrLevel)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setNrLevel)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryNb)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setNb)(const RadioProfile&, bool) = nullptr;
  bool (*queryNbLevel)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setNbLevel)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryNotch)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setNotch)(const RadioProfile&, bool) = nullptr;
  bool (*queryNotchWidth)(const RadioProfile&, NotchWidth&, uint32_t) = nullptr;
  bool (*setNotchWidth)(const RadioProfile&, NotchWidth) = nullptr;
  bool (*queryPbtInner)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setPbtInner)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryPbtOuter)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setPbtOuter)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryActiveVfo)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*queryDialLock)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setDialLock)(const RadioProfile&, bool) = nullptr;
  bool (*queryPanelLock)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setPanelLock)(const RadioProfile&, bool) = nullptr;
  bool (*queryRfSqlKnob)(const RadioProfile&, RfSqlKnob&, uint32_t) = nullptr;
  bool (*setRfSqlKnob)(const RadioProfile&, RfSqlKnob) = nullptr;
  bool (*queryFilterShape)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setFilterShape)(const RadioProfile&, bool) = nullptr;
  bool (*queryMonitorEnabled)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setMonitorEnabled)(const RadioProfile&, bool) = nullptr;
  bool (*queryMonitorLevel)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setMonitorLevel)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryTransceiveEnabled)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setTransceiveEnabled)(const RadioProfile&, bool) = nullptr;
  bool (*queryBandStackEntry)(const RadioProfile&, uint8_t, uint8_t, BandStackEntry&, uint32_t) = nullptr;
  bool (*queryTuner)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setTuner)(const RadioProfile&, bool) = nullptr;
  bool (*startTune)(const RadioProfile&) = nullptr;
  bool (*queryRxTxStatus)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*queryTxFrequency)(const RadioProfile&, uint64_t&, uint32_t) = nullptr;
  bool (*selectVfoA)(const RadioProfile&) = nullptr;
  bool (*selectVfoB)(const RadioProfile&) = nullptr;
  bool (*copyVfo)(const RadioProfile&) = nullptr;
  bool (*swapVfo)(const RadioProfile&) = nullptr;
  bool (*selectBand)(const RadioProfile&, uint8_t) = nullptr;
  // Null: queryFrequency.
  bool (*queryBandFrequency)(const RadioProfile&, uint64_t&, uint32_t) = nullptr;
  bool (*queryDataMode)(const RadioProfile&, uint8_t&, uint32_t) = nullptr;
  bool (*setDataMode)(const RadioProfile&, uint8_t) = nullptr;
  bool (*queryRoofing)(const RadioProfile&, uint16_t&, uint32_t) = nullptr;
  bool (*setRoofing)(const RadioProfile&, uint16_t) = nullptr;
  bool (*queryAntenna)(const RadioProfile&, uint8_t&, uint32_t) = nullptr;
  bool (*setAntenna)(const RadioProfile&, uint8_t) = nullptr;
  bool (*queryVfoFrequency)(const RadioProfile&, bool, uint64_t&, uint32_t) = nullptr;
  bool (*setVfoFrequency)(const RadioProfile&, bool, uint64_t) = nullptr;
  bool (*canSetVfoFrequency)(const RadioProfile&, bool) = nullptr;
  bool (*queryVfoMode)(const RadioProfile&, bool, uint8_t&, uint8_t&, uint32_t) = nullptr;
  bool (*setVfoMode)(const RadioProfile&, bool, uint8_t, uint8_t) = nullptr;
  bool (*canSetVfoMode)(const RadioProfile&) = nullptr;
  bool (*querySplit)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setSplit)(const RadioProfile&, bool) = nullptr;
  bool (*queryRitEnabled)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setRitEnabled)(const RadioProfile&, bool) = nullptr;
  // null: queryRitEnabled, then setRitEnabled.
  bool (*toggleRitEnabled)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*queryRitOffsetHz)(const RadioProfile&, int32_t&, uint32_t) = nullptr;
  bool (*setRitOffsetHz)(const RadioProfile&, int32_t) = nullptr;
  bool (*queryXitEnabled)(const RadioProfile&, bool&, uint32_t) = nullptr;
  bool (*setXitEnabled)(const RadioProfile&, bool) = nullptr;
};

static constexpr ProtocolOps kCivOps = {
    .queryFrequency = civQueryFrequency,
    .setFrequency = civSetFrequency,
    .queryMode = civQueryMode,
    .setMode = civSetMode,
    .canSetMode = civCanSetMode,
    .querySMeterRaw = civQuerySMeterRaw,
    .sMeterFromRaw = civSMeterReading,
    .queryPoMeterRaw = civQueryPoMeterRaw,
    .querySWRRaw = civQuerySWRRaw,
    .queryNr = civQueryNr,
    .setNr = civSetNr,
    .queryNrLevel = civQueryNrLevel,
    .setNrLevel = civSetNrLevel,
    .queryNb = civQueryNb,
    .setNb = civSetNb,
    .queryNbLevel = civQueryNbLevel,
    .setNbLevel = civSetNbLevel,
    .queryNotch = civQueryNotch,
    .setNotch = civSetNotch,
    .queryNotchWidth = civQueryNotchWidth,
    .setNotchWidth = civSetNotchWidth,
    .queryPbtInner = civQueryPbtInner,
    .setPbtInner = civSetPbtInner,
    .queryPbtOuter = civQueryPbtOuter,
    .setPbtOuter = civSetPbtOuter,
    .queryDialLock = civQueryDialLock,
    .setDialLock = civSetDialLock,
    .queryPanelLock = civQueryPanelLock,
    .setPanelLock = civSetPanelLock,
    .queryRfSqlKnob = civQueryRfSqlKnob,
    .setRfSqlKnob = civSetRfSqlKnob,
    .queryFilterShape = civQueryFilterShape,
    .setFilterShape = civSetFilterShape,
    .queryMonitorEnabled = civQueryMonitorEnabled,
    .setMonitorEnabled = civSetMonitorEnabled,
    .queryMonitorLevel = civQueryMonitorLevel,
    .setMonitorLevel = civSetMonitorLevel,
    .queryTransceiveEnabled = civQueryTransceiveEnabled,
    .setTransceiveEnabled = civSetTransceiveEnabled,
    .queryBandStackEntry = civQueryBandStackEntry,
    .queryTuner = civQueryTuner,
    .setTuner = civSetTuner,
    .startTune = civStartTune,
    .queryRxTxStatus = civQueryRxTxStatus,
    .queryTxFrequency = civQueryTxFrequency,
    .selectVfoA = civSelectVfoA,
    .selectVfoB = civSelectVfoB,
    .copyVfo = civCopyVfo,
    .swapVfo = civSwapVfo,
    .queryDataMode = civQueryDataMode,
    .setDataMode = civSetDataMode,
    .queryVfoFrequency = civQueryVfoFrequency,
    .setVfoFrequency = civSetVfoFrequency,
    .canSetVfoFrequency = civCanSetVfoFrequency,
    .queryVfoMode = civQueryVfoMode,
    .setVfoMode = civSetVfoMode,
    .canSetVfoMode = capsCanSetVfoMode,
    .querySplit = civQuerySplit,
    .setSplit = civSetSplit,
    .queryRitEnabled = civQueryRitEnabled,
    .setRitEnabled = civSetRitEnabled,
    .queryRitOffsetHz = civQueryRitOffsetHz,
    .setRitOffsetHz = civSetRitOffsetHz,
};

// The base of the ASCII radios.
static constexpr ProtocolOps kAsciiOps = {
    .queryFrequency = asciiQueryFrequency,
    .setFrequency = asciiSetFrequency,
    .queryMode = asciiQueryMode,
    .setMode = asciiSetModeIgnoringFilter,
    .canSetMode = asciiCanSetMode,
    .querySMeterRaw = asciiQuerySMeterRaw,
    .queryPoMeterRaw = asciiQueryPoMeterRaw,
    .querySWRRaw = asciiQuerySWRRaw,
    .queryNr = asciiQueryNr,
    .setNr = asciiSetNr,
    .queryNb = asciiQueryNb,
    .setNb = asciiSetNb,
    .queryNotch = asciiQueryNotch,
    .setNotch = asciiSetNotch,
    .queryDialLock = asciiQueryLock,
    .setDialLock = asciiSetLock,
    .queryTuner = asciiQueryTuner,
    .setTuner = asciiSetTuner,
    .startTune = asciiStartTune,
    .selectVfoA = asciiSelectVfoA,
    .selectVfoB = asciiSelectVfoB,
    .copyVfo = asciiCopyVfo,
    .swapVfo = asciiSwapVfo,
    .selectBand = asciiSelectBand,
    .queryBandFrequency = asciiQueryBandFrequency,
    .queryVfoFrequency = asciiQueryVfoFrequency,
    .setVfoFrequency = asciiSetVfoFrequency,
    .canSetVfoFrequency = asciiCanSetVfoFrequency,
    .querySplit = asciiQuerySplit,
    .setSplit = asciiSetSplit,
};

// Elecraft: the ASCII calls, with its own TX state, TX frequency, RIT and XIT.
static constexpr ProtocolOps kElecraftOps = [] {
  ProtocolOps ops = kAsciiOps;
  ops.queryRxTxStatus = elecraftQueryRxTxStatus;
  ops.queryTxFrequency = elecraftQueryTxFrequency;
  ops.queryRitEnabled = elecraftQueryRitEnabled;
  ops.setRitEnabled = elecraftSetRitEnabled;
  ops.queryRitOffsetHz = elecraftQueryRitOffsetHz;
  ops.setRitOffsetHz = elecraftSetRitOffsetHz;
  ops.queryXitEnabled = elecraftQueryXitEnabled;
  ops.setXitEnabled = elecraftSetXitEnabled;
  return ops;
}();

// The Yaesu FTDX family: the ASCII calls, with its own VFO handling, TX state, TX frequency, RIT, TX
// monitor and RF/SQL knob.
static constexpr ProtocolOps kYaesuFtdxOps = [] {
  ProtocolOps ops = kAsciiOps;
  ops.queryRxTxStatus = ftdxQueryRxTxStatus;
  ops.queryTxFrequency = ftdxQueryTxFrequency;
  ops.selectVfoA = ftdxSelectVfoA;
  ops.selectVfoB = ftdxSelectVfoB;
  ops.queryVfoMode = ftdxQueryVfoMode;
  ops.setVfoMode = ftdxSetVfoMode;
  ops.canSetVfoMode = capsCanSetVfoMode;
  ops.queryMonitorEnabled = asciiQueryMonitorEnabled;
  ops.setMonitorEnabled = asciiSetMonitorEnabled;
  ops.queryRoofing = yaesuQueryRoofing;
  ops.setRoofing = yaesuSetRoofing;
  ops.queryAntenna = yaesuQueryAntenna;
  ops.setAntenna = yaesuSetAntenna;
  ops.queryRitEnabled = yaesuQueryRitEnabled;
  ops.setRitEnabled = yaesuSetRitEnabled;
  ops.queryRitOffsetHz = yaesuQueryRitOffsetHz;
  ops.setRitOffsetHz = yaesuSetRitOffsetHz;
  ops.queryRfSqlKnob = asciiQueryRfSqlKnob;
  ops.setRfSqlKnob = asciiSetRfSqlKnob;
  return ops;
}();

// Kenwood: its own VFO and split commands, status line, tuner, RIT, XIT, TX monitor, manual notch and
// panel lock.
static constexpr ProtocolOps kKenwoodOps = [] {
  ProtocolOps ops = kAsciiOps;
  ops.selectVfoA = kenwoodSelectVfoA;
  ops.selectVfoB = kenwoodSelectVfoB;
  ops.querySplit = kenwoodQuerySplit;
  ops.setSplit = kenwoodSetSplit;
  ops.queryTxFrequency = kenwoodQueryTxFrequency;
  ops.queryRxTxStatus = kenwoodQueryRxTxStatus;
  ops.queryTuner = kenwoodQueryTuner;
  ops.setTuner = kenwoodSetTuner;
  ops.queryRitEnabled = kenwoodQueryRitEnabled;
  ops.setRitEnabled = kenwoodSetRitEnabled;
  ops.queryRitOffsetHz = kenwoodQueryRitOffsetHz;
  ops.setRitOffsetHz = kenwoodSetRitOffsetHz;
  ops.queryXitEnabled = kenwoodQueryXitEnabled;
  ops.setXitEnabled = kenwoodSetXitEnabled;
  ops.queryMonitorEnabled = kenwoodQueryMonitorEnabled;
  ops.setMonitorEnabled = kenwoodSetMonitorEnabled;
  ops.queryNotch = kenwoodQueryNotch;
  ops.setNotch = kenwoodSetNotch;
  ops.queryPanelLock = kenwoodQueryPanelLock;
  ops.setPanelLock = kenwoodSetPanelLock;
  return ops;
}();

static constexpr ProtocolOps kFt8x7Ops = {
    .queryFrequency = yaesuCatQueryFrequency,
    .setFrequency = yaesuCatSetFrequency,
    .queryMode = yaesuCatQueryMode,
    .setMode = yaesuCatSetModeIgnoringFilter,
    .canSetMode = yaesuBinaryCanSetMode,
    .querySMeterRaw = yaesuCatQuerySMeterRaw,
    .sMeterFromRaw = ft8x7SMeterReading,
    .queryPoMeterRaw = yaesuCatQueryPoMeterRaw,
    .querySWRRaw = yaesuCatQuerySWRRaw,
    .queryNr = ft8x7QueryNr,
    .setNr = ft8x7SetNr,
    .queryNb = ft8x7QueryNb,
    .setNb = ft8x7SetNb,
    .queryNotch = ft8x7QueryNotch,
    .setNotch = ft8x7SetNotch,
    .queryActiveVfo = ft8x7QueryActiveVfo,
    .queryDialLock = ft8x7QueryDialLock,
    .setDialLock = ft8x7SetDialLock,
    .queryRxTxStatus = ft8x7QueryRxTxStatus,
    .selectVfoA = ft8x7SelectVfoA,
    .selectVfoB = ft8x7SelectVfoB,
    .queryVfoFrequency = ft8x7QueryVfoFrequency,
    .setVfoFrequency = ft8x7SetVfoFrequency,
    .canSetVfoFrequency = ft8x7CanSetVfoFrequency,
    .queryVfoMode = ft8x7QueryVfoMode,
    .setVfoMode = ft8x7SetVfoMode,
    .canSetVfoMode = ft8x7CanSetVfoMode,
    .querySplit = ft8x7QuerySplit,
    .setSplit = ft8x7SetSplit,
    .queryRitEnabled = ft8x7QueryRitEnabled,
    .setRitEnabled = ft8x7SetRitEnabled,
    .toggleRitEnabled = ft8x7ToggleRitEnabled,
};

static constexpr ProtocolOps kFt847Ops = {
    .queryFrequency = ft847QueryFrequency,
    .setFrequency = ft847SetFrequency,
    .queryMode = ft847QueryMode,
    .setMode = ft847SetModeIgnoringFilter,
    .canSetMode = yaesuBinaryCanSetMode,
    .querySMeterRaw = ft847QuerySMeterRaw,
    .sMeterFromRaw = ft847SMeterReading,
    .queryRxTxStatus = ft847QueryRxTx,
};

static const ProtocolOps& currentOps() {
  static constexpr ProtocolOps kNoOps = {};
  switch (currentProtocolType()) {
    case PROTO_CIV: return kCivOps;
    case PROTO_KENWOOD_ASCII: return kKenwoodOps;
    case PROTO_ELECRAFT_ASCII: return kElecraftOps;
    case PROTO_YAESU_FTDX_ASCII: return kYaesuFtdxOps;
    case PROTO_YAESU_FT8X7: return kFt8x7Ops;
    case PROTO_YAESU_FT847: return kFt847Ops;
  }
  return kNoOps;
}

// Calls the current protocol's Op with the current profile; false when the protocol lacks it.
template <auto Op, typename... Args>
static bool callOp(Args&&... args) {
  const auto op = currentOps().*Op;
  return op && op(currentProfile(), std::forward<Args>(args)...);
}

bool protocolSupportsTuner() { return currentOps().queryTuner != nullptr; }
bool protocolSupportsMonitor() { return currentOps().queryMonitorEnabled != nullptr; }
bool protocolSupportsTransceive() { return currentOps().queryTransceiveEnabled != nullptr; }
bool protocolSupportsBandStack() {
  const RadioProfile& sp = currentProfile();
  return currentOps().queryBandStackEntry && sp.caps.getBandStack && sp.settings.band != RadioBandEncoding::None;
}
// The RIT offset keys too. The FT-8x7 has RIT on/off only (queryRitEnabled, setRitEnabled).
bool protocolSupportsRit() { return currentOps().setRitOffsetHz != nullptr && currentProfile().caps.getRit; }
bool protocolSupportsXit() { return currentOps().setXitEnabled != nullptr && currentProfile().caps.getXit; }

// ---- radio_protocol.h ----

bool queryFrequency(uint64_t& hzOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryFrequency>(hzOut, timeoutMs); }
bool setFrequency(uint64_t hz) { return callOp<&ProtocolOps::setFrequency>(hz); }
bool queryMode(uint8_t& modeOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryMode>(modeOut, timeoutMs); }
bool setMode(uint8_t mode, uint8_t filter) { return callOp<&ProtocolOps::setMode>(mode, filter); }

bool canSetMode(uint8_t mode) {
  return currentProfile().caps.setMode && callOp<&ProtocolOps::canSetMode>(mode);
}

bool querySMeterRaw(int32_t& rawOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::querySMeterRaw>(rawOut, timeoutMs); }

SMeterReading sMeterFromRaw(int32_t raw) {
  SMeterReading reading;
  // A profile's own scale comes before its protocol's decoder.
  if (const MeterScale& scale = currentProfile().smeterScale; !scale.empty()) {
    smeterScaleDecode(scale, raw, reading.sUnits, reading.dbOverS9);
    return reading;
  }
  if (const auto decode = currentOps().sMeterFromRaw) return decode(raw);
  reading.sUnits = smRawToS(raw);
  return reading;
}

bool queryPoMeterRaw(int32_t& rawOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryPoMeterRaw>(rawOut, timeoutMs); }
bool querySWRRaw(int32_t& rawOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::querySWRRaw>(rawOut, timeoutMs); }
bool queryNr(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNr>(onOut, timeoutMs); }
bool setNr(bool on) { return callOp<&ProtocolOps::setNr>(on); }
bool queryNrLevel(uint16_t& valueOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNrLevel>(valueOut, timeoutMs); }
bool setNrLevel(uint16_t value) { return callOp<&ProtocolOps::setNrLevel>(value); }
bool queryNb(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNb>(onOut, timeoutMs); }
bool setNb(bool on) { return callOp<&ProtocolOps::setNb>(on); }
bool queryNbLevel(uint16_t& valueOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNbLevel>(valueOut, timeoutMs); }
bool setNbLevel(uint16_t value) { return callOp<&ProtocolOps::setNbLevel>(value); }
bool queryNotch(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNotch>(onOut, timeoutMs); }
bool setNotch(bool on) { return callOp<&ProtocolOps::setNotch>(on); }
bool queryNotchWidth(NotchWidth& widthOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryNotchWidth>(widthOut, timeoutMs); }
bool setNotchWidth(NotchWidth width) { return callOp<&ProtocolOps::setNotchWidth>(width); }
bool queryPbtInner(uint16_t& valueOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryPbtInner>(valueOut, timeoutMs); }
bool setPbtInner(uint16_t value) { return callOp<&ProtocolOps::setPbtInner>(value); }
bool queryPbtOuter(uint16_t& valueOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryPbtOuter>(valueOut, timeoutMs); }
bool setPbtOuter(uint16_t value) { return callOp<&ProtocolOps::setPbtOuter>(value); }
bool queryActiveVfo(bool& vfoAOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryActiveVfo>(vfoAOut, timeoutMs); }
bool queryDialLock(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryDialLock>(onOut, timeoutMs); }
bool setDialLock(bool on) { return callOp<&ProtocolOps::setDialLock>(on); }
bool queryPanelLock(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryPanelLock>(onOut, timeoutMs); }
bool setPanelLock(bool on) { return callOp<&ProtocolOps::setPanelLock>(on); }
bool queryRfSqlKnob(RfSqlKnob& out, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryRfSqlKnob>(out, timeoutMs); }
bool setRfSqlKnob(RfSqlKnob knob) { return callOp<&ProtocolOps::setRfSqlKnob>(knob); }
bool queryFilterShape(bool& softOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryFilterShape>(softOut, timeoutMs); }
bool setFilterShape(bool soft) { return callOp<&ProtocolOps::setFilterShape>(soft); }
bool queryMonitorEnabled(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryMonitorEnabled>(onOut, timeoutMs); }
bool setMonitorEnabled(bool on) { return callOp<&ProtocolOps::setMonitorEnabled>(on); }
bool queryMonitorLevel(uint16_t& valueOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryMonitorLevel>(valueOut, timeoutMs); }
bool setMonitorLevel(uint16_t value) { return callOp<&ProtocolOps::setMonitorLevel>(value); }
bool queryTransceiveEnabled(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryTransceiveEnabled>(onOut, timeoutMs); }
bool setTransceiveEnabled(bool on) { return callOp<&ProtocolOps::setTransceiveEnabled>(on); }

bool queryBandStackEntry(uint8_t bandCode, uint8_t registerCode, BandStackEntry& entryOut, uint32_t timeoutMs) {
  return callOp<&ProtocolOps::queryBandStackEntry>(bandCode, registerCode, entryOut, timeoutMs);
}

bool queryTuner(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryTuner>(onOut, timeoutMs); }
bool setTuner(bool on) { return callOp<&ProtocolOps::setTuner>(on); }
bool startTune() { return callOp<&ProtocolOps::startTune>(); }
bool queryRxTxStatus(bool& txOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryRxTxStatus>(txOut, timeoutMs); }
bool queryTxFrequency(uint64_t& hzOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryTxFrequency>(hzOut, timeoutMs); }
bool selectVfoA() { return callOp<&ProtocolOps::selectVfoA>(); }
bool selectVfoB() { return callOp<&ProtocolOps::selectVfoB>(); }
bool copyVfo() { return callOp<&ProtocolOps::copyVfo>(); }
bool swapVfo() { return callOp<&ProtocolOps::swapVfo>(); }
bool queryDataMode(uint8_t& modeOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryDataMode>(modeOut, timeoutMs); }
bool setDataMode(uint8_t mode) { return callOp<&ProtocolOps::setDataMode>(mode); }
bool queryRoofing(uint16_t& hzOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryRoofing>(hzOut, timeoutMs); }
bool setRoofing(uint16_t hz) { return callOp<&ProtocolOps::setRoofing>(hz); }
bool queryAntenna(uint8_t& numberOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryAntenna>(numberOut, timeoutMs); }
bool setAntenna(uint8_t number) { return callOp<&ProtocolOps::setAntenna>(number); }
bool selectBand(uint8_t band) { return callOp<&ProtocolOps::selectBand>(band); }
bool queryBandFrequency(uint64_t& hzOut, uint32_t timeoutMs) {
  if (!currentOps().queryBandFrequency) return queryFrequency(hzOut, timeoutMs);
  return callOp<&ProtocolOps::queryBandFrequency>(hzOut, timeoutMs);
}

bool queryVfoFrequency(bool targetVfoA, uint64_t& hzOut, uint32_t timeoutMs) {
  return callOp<&ProtocolOps::queryVfoFrequency>(targetVfoA, hzOut, timeoutMs);
}

bool setVfoFrequency(bool targetVfoA, uint64_t hz) { return callOp<&ProtocolOps::setVfoFrequency>(targetVfoA, hz); }

bool queryVfoMode(bool targetVfoA, uint8_t& modeOut, uint8_t& filterOut, uint32_t timeoutMs) {
  return callOp<&ProtocolOps::queryVfoMode>(targetVfoA, modeOut, filterOut, timeoutMs);
}

bool setVfoMode(bool targetVfoA, uint8_t mode, uint8_t filter) {
  return callOp<&ProtocolOps::setVfoMode>(targetVfoA, mode, filter);
}

bool canSetVfoFrequency(bool targetVfoA) { return callOp<&ProtocolOps::canSetVfoFrequency>(targetVfoA); }
bool canSetVfoMode() { return callOp<&ProtocolOps::canSetVfoMode>(); }

bool ft8x7CopyActiveVfoToOther() {
  if (currentProtocolType() != PROTO_YAESU_FT8X7) return false;
  uint64_t hz = 0;
  uint8_t mode = 0xFF;
  if (!queryFrequency(hz, kCatReplyTimeoutMs)) return false;
  if (!queryMode(mode, kCatReplyTimeoutMs)) return false;
  return ft8x7OnOtherVfo(false, [&] {
    if (!setFrequency(hz)) return false;
    delay(YAESU_CAT_VFO_SETTLE_MS);
    return setMode(mode, 1);
  });
}

bool ft8x7QueryOtherVfoFrequency(uint64_t& hzOut, uint32_t timeoutMs) {
  if (currentProtocolType() != PROTO_YAESU_FT8X7) return false;
  return ft8x7OnOtherVfo(true, [&] { return queryFrequency(hzOut, timeoutMs); });
}

bool ft8x7SetOtherVfoFrequency(uint64_t hz) {
  if (currentProtocolType() != PROTO_YAESU_FT8X7) return false;
  return ft8x7OnOtherVfo(false, [&] { return setFrequency(hz); });
}

bool querySplit(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::querySplit>(onOut, timeoutMs); }
bool setSplit(bool on) { return callOp<&ProtocolOps::setSplit>(on); }
bool queryRitEnabled(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryRitEnabled>(onOut, timeoutMs); }
bool setRitEnabled(bool on) { return callOp<&ProtocolOps::setRitEnabled>(on); }

bool toggleRitEnabled(bool& onOut, uint32_t timeoutMs) {
  if (currentOps().toggleRitEnabled) return callOp<&ProtocolOps::toggleRitEnabled>(onOut, timeoutMs);
  bool on = false;
  if (!queryRitEnabled(on, timeoutMs) || !setRitEnabled(!on)) return false;
  onOut = !on;
  return true;
}

bool queryRitOffsetHz(int32_t& hzOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryRitOffsetHz>(hzOut, timeoutMs); }
bool setRitOffsetHz(int32_t hz) { return callOp<&ProtocolOps::setRitOffsetHz>(hz); }
bool queryXitEnabled(bool& onOut, uint32_t timeoutMs) { return callOp<&ProtocolOps::queryXitEnabled>(onOut, timeoutMs); }
bool setXitEnabled(bool on) { return callOp<&ProtocolOps::setXitEnabled>(on); }

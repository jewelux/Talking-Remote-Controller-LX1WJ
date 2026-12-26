#include "radio_features.h"
#include "radio_features_internal.h"
#include "cat_setting_codec.h"
#include "packet_ascii.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii.h"
#include "protocol_ops_civ.h"
#include "protocol_ops_kenwood.h"
#include "radio_catalog.h"
#include "radio_globals.h"
#include "radio_protocol.h"
#include "radio_runtime.h"
#include "radio_state.h"
#include "radio_utils.h"

// Receive features: noise reduction, noise blanker and notch. The transmit settings are in
// radio_features_tx.cpp, the FT-8x7 EEPROM settings in radio_features_ft8x7.cpp and tone squelch
// in radio_features_tone.cpp.

// The FT-817/818 has no DSP: no noise reduction and no notch, whatever the profile says.
static bool isFt817WithoutDsp() {
  return currentIsFt817Family();
}

// The TS-480 and TS-2000: NR0 off, NR1 and NR2 the two levels.
static bool hasKenwoodTwoLevelNr() {
  const RadioModel model = currentRadioModel();
  return model == RadioModel::Ts480 || model == RadioModel::Ts2000;
}

// ---- AGC ----

// The ASCII radios with a GT encoding in their profile.
static bool isAsciiAgc() {
  const ProtocolType pt = currentProtocolType();
  return isAsciiProtocol(pt) &&
         currentProfile().settings.agc != AgcEncoding::None;
}

FeatureStatus agcQuery(AgcMode& out) {
  const RadioProfile& sp = currentProfile();
  if (!sp.caps.getAgc) return FeatureStatus::Unsupported;
  bool ok = false;
  if (currentProtocolType() == PROTO_CIV) {
    ok = civQueryAgc(sp, out, kCatReplyTimeoutMs);
  } else if (isAsciiAgc()) {
    ok = asciiQueryAgc(sp, out, kCatReplyTimeoutMs);
  } else if (isFt8x7()) {
    Ft8x7SettingState state;
    const FeatureStatus status = ft8x7SettingQuery(Ft8x7Setting::Agc, state);
    if (status == FeatureStatus::Ok) out = ft8x7AgcToMode(state.agc);
    return status;
  } else {
    return FeatureStatus::Unsupported;
  }
  return ok ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

static bool agcCanSet(AgcMode mode, const RadioCapabilities& caps) {
  if (!caps.getAgc) return false;
  if (currentProtocolType() == PROTO_CIV) {
    uint8_t raw = 0;
    return caps.setAgc && civAgcEncode(mode, raw);
  }
  if (isAsciiAgc()) {
    char cmd[8];
    return caps.setAgc && asciiAgcEncode(currentProfile().settings.agc, mode, cmd, sizeof(cmd));
  }
  if (!isFt8x7()) return false;
  YaesuAgc agc = YaesuAgc::Off;
  return caps.setRadioMenu && currentFt8x7Model() != Ft8x7Model::None && ft8x7AgcFromMode(mode, agc);
}

bool agcCanSet(AgcMode mode) { return agcCanSet(mode, currentProfile().caps); }

FeatureStatus agcWriteAccess() {
  return writeAccess([](const RadioCapabilities& caps) {
    for (const AgcMode mode : {AgcMode::Off, AgcMode::Fast, AgcMode::Mid, AgcMode::Slow, AgcMode::Auto}) {
      if (agcCanSet(mode, caps)) return true;
    }
    return false;
  });
}

FeatureStatus agcSet(AgcMode mode, AgcMode& out) {
  if (!agcCanSet(mode)) {
    return writeAccess([mode](const RadioCapabilities& caps) { return agcCanSet(mode, caps); });
  }
  const RadioProfile& sp = currentProfile();
  if (!isFt8x7()) {
    const bool ok = currentProtocolType() == PROTO_CIV ? civSetAgc(sp, mode) : asciiSetAgc(sp, mode);
    if (!ok) return failure(FeatureStatus::Failed);
    out = mode;
    return FeatureStatus::Ok;
  }
  YaesuAgc agc = YaesuAgc::Off;
  (void)ft8x7AgcFromMode(mode, agc);
  Ft8x7SettingState state;
  const FeatureStatus status = ft8x7AgcSet(agc, state);
  if (status == FeatureStatus::Ok) out = ft8x7AgcToMode(state.agc);
  return status;
}

// ---- ASCII levels in the radio's steps ----

bool steppedLevelRange(RxLevel level, uint16_t& minOut, uint16_t& maxOut) {
  return asciiRxLevelRange(currentProfile(), level, false, minOut, maxOut);
}

bool steppedLevelSetRange(RxLevel level, uint16_t& minOut, uint16_t& maxOut) {
  return asciiRxLevelRange(currentProfile(), level, true, minOut, maxOut);
}

// The Elecraft ML is the level of the mode the radio is in: the sidetone in CW and CW-R, the monitor level
// in the others.
static FeatureStatus steppedLevelModeReady(RxLevel level) {
  if (currentProtocolType() != PROTO_ELECRAFT_ASCII) return FeatureStatus::Ok;
  if (level != RxLevel::Sidetone && level != RxLevel::Monitor) return FeatureStatus::Ok;
  uint8_t mode = 0;
  if (!queryMode(mode, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
  const bool cw = mode == 0x03 || mode == 0x07;
  return cw == (level == RxLevel::Sidetone) ? FeatureStatus::Ok : FeatureStatus::Unsupported;
}

FeatureStatus steppedLevelQuery(RxLevel level, uint16_t& valueOut) {
  uint16_t min = 0;
  uint16_t max = 0;
  if (!steppedLevelRange(level, min, max)) return FeatureStatus::Unsupported;
  const FeatureStatus ready = steppedLevelModeReady(level);
  if (ready != FeatureStatus::Ok) return ready;
  return asciiQueryRxLevel(currentProfile(), level, valueOut, kCatReplyTimeoutMs) ? FeatureStatus::Ok
                                                                     : failure(FeatureStatus::NoReply);
}

FeatureStatus steppedLevelSet(RxLevel level, uint16_t value, uint16_t& valueOut) {
  uint16_t min = 0;
  uint16_t max = 0;
  if (!steppedLevelSetRange(level, min, max)) return FeatureStatus::Unsupported;
  if (value < min || value > max) return FeatureStatus::Invalid;
  const FeatureStatus ready = steppedLevelModeReady(level);
  if (ready != FeatureStatus::Ok) return ready;
  if (!asciiSetRxLevel(currentProfile(), level, value)) return failure(FeatureStatus::Failed);
  valueOut = value;
  return FeatureStatus::Ok;
}

FeatureStatus steppedLevelStep(RxLevel level, int delta, uint16_t& valueOut) {
  uint16_t min = 0;
  uint16_t max = 0;
  if (!steppedLevelRange(level, min, max)) return FeatureStatus::Unsupported;
  uint16_t now = 0;
  const FeatureStatus status = steppedLevelQuery(level, now);
  if (status != FeatureStatus::Ok) return status;
  int next = (int)now + delta;
  if (next < min) next = min;
  if (next > max) next = max;
  return steppedLevelSet(level, (uint16_t)next, valueOut);
}

// ---- CI-V sidetone level, in percent ----

bool civSidetoneSupported() {
  uint16_t addr = 0;
  return isCiv() && currentProfile().caps.getSidetone && civSidetoneAddr(currentRadioModel(), addr);
}

FeatureStatus civSidetoneQuery(uint16_t& percentOut) {
  if (!civSidetoneSupported()) return FeatureStatus::Unsupported;
  uint16_t raw = 0;
  if (!civQuerySidetone(currentProfile(), raw, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
  percentOut = levelRawToPercent(raw);
  return FeatureStatus::Ok;
}

FeatureStatus civSidetoneSet(uint16_t percent, uint16_t& percentOut) {
  if (!civSidetoneSupported() || !currentProfile().caps.setSidetone) return FeatureStatus::Unsupported;
  if (percent > 100) return FeatureStatus::Invalid;
  if (!civSetSidetone(currentProfile(), levelPercentToRaw(percent))) return failure(FeatureStatus::Failed);
  if (civSidetoneQuery(percentOut) != FeatureStatus::Ok) percentOut = percent;
  return FeatureStatus::Ok;
}

FeatureStatus civSidetoneStep(int delta, uint16_t& percentOut) {
  uint16_t now = 0;
  const FeatureStatus status = civSidetoneQuery(now);
  if (status != FeatureStatus::Ok) return status;
  int next = (int)now + delta;
  if (next < 0) next = 0;
  if (next > 100) next = 100;
  return civSidetoneSet((uint16_t)next, percentOut);
}

// ---- Auto notch ----

uint8_t autoNotchLevelCount() {
  const RadioProfile& sp = currentProfile();
  if (!sp.caps.getAutoNotch || !isAsciiProtocol(currentProtocolType())) return 0;
  const uint8_t levels = asciiAutoNotchLevels(sp);
  return levels > 1 ? levels : 0;
}

// The radio's value: 0 off, 1 on or the first auto notch, 2 the second.
static AutoNotchState autoNotchState(uint8_t value) {
  return {value != 0, autoNotchLevelCount() ? value : (uint8_t)0};
}

static FeatureStatus autoNotchRead(uint8_t& value) {
  const RadioProfile& sp = currentProfile();
  if (!sp.caps.getAutoNotch) return FeatureStatus::Unsupported;
  bool ok = false;
  if (currentProtocolType() == PROTO_CIV) {
    bool on = false;
    ok = civQueryAutoNotch(sp, on, kCatReplyTimeoutMs);
    value = on ? 1 : 0;
  } else if (isAsciiProtocol(currentProtocolType())) {
    ok = asciiQueryAutoNotch(sp, value, kCatReplyTimeoutMs);
  } else {
    return FeatureStatus::Unsupported;
  }
  return ok ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

static FeatureStatus autoNotchWrite(uint8_t value, AutoNotchState& out) {
  const RadioProfile& sp = currentProfile();
  if (!sp.caps.getAutoNotch || !sp.caps.setAutoNotch) return FeatureStatus::Unsupported;
  bool ok = false;
  if (currentProtocolType() == PROTO_CIV) ok = civSetAutoNotch(sp, value != 0);
  else if (isAsciiProtocol(currentProtocolType())) ok = asciiSetAutoNotch(sp, value);
  else return FeatureStatus::Unsupported;
  if (!ok) return failure(FeatureStatus::Failed);
  out = autoNotchState(value);
  return FeatureStatus::Ok;
}

FeatureStatus autoNotchQuery(AutoNotchState& out) {
  uint8_t value = 0;
  const FeatureStatus status = autoNotchRead(value);
  if (status == FeatureStatus::Ok) out = autoNotchState(value);
  return status;
}

FeatureStatus autoNotchSet(bool on, AutoNotchState& out) {
  return autoNotchWrite(on ? 1 : 0, out);
}

FeatureStatus autoNotchSetLevel(uint8_t level, AutoNotchState& out) {
  const uint8_t levels = autoNotchLevelCount();
  if (!levels) return FeatureStatus::Unsupported;
  if (level > levels) return FeatureStatus::Invalid;
  return autoNotchWrite(level, out);
}

FeatureStatus autoNotchToggle(AutoNotchState& out) {
  if (!currentProfile().caps.setAutoNotch) return FeatureStatus::Unsupported;
  uint8_t value = 0;
  const FeatureStatus status = autoNotchRead(value);
  if (status != FeatureStatus::Ok) return status;
  const uint8_t last = autoNotchLevelCount() ? autoNotchLevelCount() : 1;
  return autoNotchWrite(value >= last ? 0 : value + 1, out);
}

// ---- Auto beat cancel ----

// With EXPERIMENTAL every cap is on, but only the TS-2000 has it.
static bool hasAutoBeatCancel() {
  return currentRadioModel() == RadioModel::Ts2000 && currentProfile().caps.getAutoBeatCancel;
}

FeatureStatus autoBeatCancelQuery(bool& on) {
  if (!hasAutoBeatCancel()) return FeatureStatus::Unsupported;
  return kenwoodQueryAutoBeatCancel(currentProfile(), on, kCatReplyTimeoutMs) ? FeatureStatus::Ok
                                                                              : failure(FeatureStatus::NoReply);
}

FeatureStatus autoBeatCancelSet(bool on) {
  if (!hasAutoBeatCancel() || !currentProfile().caps.setAutoBeatCancel) return FeatureStatus::Unsupported;
  return kenwoodSetAutoBeatCancel(currentProfile(), on) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

FeatureStatus autoBeatCancelToggle(bool& on) {
  bool now = false;
  const FeatureStatus status = autoBeatCancelQuery(now);
  if (status != FeatureStatus::Ok) return status;
  const FeatureStatus set = autoBeatCancelSet(!now);
  if (set == FeatureStatus::Ok) on = !now;
  return set;
}

// ---- Panel lock ----

// By protocol and model too: with EXPERIMENTAL every cap is on.
static bool hasPanelLock() {
  return (isCiv() || currentRadioModel() == RadioModel::Ts2000) && currentProfile().caps.getPanelLock;
}

FeatureStatus panelLockQuery(bool& on) {
  if (!hasPanelLock()) return FeatureStatus::Unsupported;
  return queryPanelLock(on, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

// now: the panel lock read before.
static FeatureStatus panelLockChange(bool now, bool on) {
  if (!currentProfile().caps.setPanelLock) return FeatureStatus::Unsupported;
  if (!setPanelLock(on)) return failure(FeatureStatus::Failed);
  if (on || now) rememberDialLockState(on);
  return FeatureStatus::Ok;
}

FeatureStatus panelLockSet(bool on) {
  bool now = false;
  const FeatureStatus status = panelLockQuery(now);
  return status == FeatureStatus::Ok ? panelLockChange(now, on) : status;
}

FeatureStatus panelLockToggle(bool& on) {
  bool now = false;
  FeatureStatus status = panelLockQuery(now);
  if (status == FeatureStatus::Ok) status = panelLockChange(now, !now);
  if (status == FeatureStatus::Ok) on = !now;
  return status;
}

// ---- Data mode, roofing filter, antenna ----

FeatureStatus tuningLockQuery(bool& on) {
  if (!currentProfile().caps.getTuningLock || currentRadioModel() != RadioModel::Ts480) return FeatureStatus::Unsupported;
  return readStatus(kenwoodQueryTuningLock(currentProfile(), on, kCatReplyTimeoutMs));
}

FeatureStatus fineTuningQuery(bool& on) {
  if (!currentProfile().caps.getFineTuning || currentProtocolType() != PROTO_KENWOOD_ASCII) return FeatureStatus::Unsupported;
  return readStatus(kenwoodQueryFineTuning(currentProfile(), on, kCatReplyTimeoutMs));
}

FeatureStatus fineTuningSet(bool on) {
  if (!currentProfile().caps.setFineTuning || currentProtocolType() != PROTO_KENWOOD_ASCII) return FeatureStatus::Unsupported;
  return writeStatus(kenwoodSetFineTuning(currentProfile(), on));
}

FeatureStatus fineTuningToggle(bool& on) { return toggleSwitch(fineTuningQuery, fineTuningSet, on); }

static bool hasSatellite() {
  return currentProfile().caps.getSatellite && currentRadioModel() == RadioModel::Ts2000;
}

FeatureStatus satelliteQuery(KenwoodSatellite& out) {
  if (!hasSatellite()) return FeatureStatus::Unsupported;
  return readStatus(kenwoodQuerySatellite(currentProfile(), out, kCatReplyTimeoutMs));
}

FeatureStatus bandsQuery(KenwoodBands& out) {
  if (!hasSatellite()) return FeatureStatus::Unsupported;
  return readStatus(kenwoodQueryBands(currentProfile(), out, kCatReplyTimeoutMs));
}

// ---- Yaesu menu items ----

FeatureStatus menuItemQuery(const char* item, MenuItemValue& out) {
  switch (yaesuMenuAccess(currentProfile().settings.menu, item)) {
    case YaesuMenuAccess::Invalid: return FeatureStatus::Invalid;
    case YaesuMenuAccess::Blocked: return FeatureStatus::Unsupported;
    case YaesuMenuAccess::ReadOnly:
    case YaesuMenuAccess::ReadWrite: break;
  }
  return readStatus(yaesuQueryMenuItem(currentProfile(), item, out.text, sizeof(out.text), kCatReplyTimeoutMs));
}

// The number of digits and the sign differ from item to item, so the value read says how to write it.
FeatureStatus menuItemSet(const char* item, int32_t value, MenuItemValue& out) {
  const YaesuMenuAccess access = yaesuMenuAccess(currentProfile().settings.menu, item);
  if (access == YaesuMenuAccess::Invalid) return FeatureStatus::Invalid;
  if (access != YaesuMenuAccess::ReadWrite) return FeatureStatus::Unsupported;
  MenuItemValue now;
  const FeatureStatus status = menuItemQuery(item, now);
  if (status != FeatureStatus::Ok) return status;
  MenuItemValue wanted;
  if (!yaesuMenuValueEncode(now.text, value, wanted.text, sizeof(wanted.text))) return FeatureStatus::Invalid;
  if (!yaesuSetMenuItem(currentProfile(), item, wanted.text)) return failure(FeatureStatus::Failed);
  out = wanted;
  return FeatureStatus::Ok;
}

FeatureStatus dataModeQuery(uint8_t& mode) {
  if (!currentProfile().settings.dataModes) return FeatureStatus::Unsupported;
  return queryDataMode(mode, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

FeatureStatus dataModeSet(uint8_t mode) {
  const uint8_t modes = currentProfile().settings.dataModes;
  if (!modes) return FeatureStatus::Unsupported;
  if (mode > modes) return FeatureStatus::Invalid;
  return setDataMode(mode) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

FeatureStatus roofingQuery(uint16_t& hz) {
  if (!currentProfile().settings.roofingHz[0]) return FeatureStatus::Unsupported;
  return queryRoofing(hz, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

FeatureStatus roofingSet(uint16_t hz) {
  const uint16_t(&filters)[5] = currentProfile().settings.roofingHz;
  if (!filters[0]) return FeatureStatus::Unsupported;
  bool known = false;
  for (const uint16_t filter : filters) known |= hz && filter == hz;
  if (!known) return FeatureStatus::Invalid;
  return setRoofing(hz) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

FeatureStatus antennaQuery(uint8_t& number) {
  if (!currentProfile().settings.antennas) return FeatureStatus::Unsupported;
  return queryAntenna(number, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

FeatureStatus antennaSet(uint8_t number) {
  const uint8_t antennas = currentProfile().settings.antennas;
  if (!antennas) return FeatureStatus::Unsupported;
  if (number < 1 || number > antennas) return FeatureStatus::Invalid;
  return setAntenna(number) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

// ---- RF/SQL knob ----

static bool hasRfSqlKnob() {
  return (isCiv() || currentProtocolType() == PROTO_YAESU_FTDX_ASCII) && currentProfile().caps.getRfSqlKnob;
}

FeatureStatus rfSqlKnobQuery(RfSqlKnob& out) {
  if (!hasRfSqlKnob()) return FeatureStatus::Unsupported;
  return queryRfSqlKnob(out, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

bool rfSqlKnobHas(RfSqlKnob knob) {
  uint8_t code = 0;
  return hasRfSqlKnob() && rfSqlKnobCode(isCiv(), knob, code);
}

FeatureStatus rfSqlKnobSet(RfSqlKnob knob) {
  if (!rfSqlKnobHas(knob) || !currentProfile().caps.setRfSqlKnob) return FeatureStatus::Unsupported;
  return setRfSqlKnob(knob) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

FeatureStatus rfSqlKnobNext(RfSqlKnob& out) {
  RfSqlKnob knob = RfSqlKnob::RfGain;
  FeatureStatus status = rfSqlKnobQuery(knob);
  if (status != FeatureStatus::Ok) return status;
  uint8_t code = 0;
  rfSqlKnobCode(isCiv(), knob, code);
  rfSqlKnobAt(isCiv(), (uint8_t)((code + 1) % rfSqlKnobCount(isCiv())), knob);
  status = rfSqlKnobSet(knob);
  if (status == FeatureStatus::Ok) out = knob;
  return status;
}

// ---- Attenuator ----

// The ASCII radios with a PA/RA encoding in their profile.
static bool isAsciiFrontEnd() {
  const ProtocolType pt = currentProtocolType();
  return isAsciiProtocol(pt) &&
         currentProfile().settings.frontEnd != FrontEndEncoding::None;
}

// The CAT radios whose profile gives the attenuator's steps.
static bool hasCatAtt() {
  return currentProfile().settings.attLevels && (currentProtocolType() == PROTO_CIV || isAsciiFrontEnd());
}

FeatureStatus attQuery(AttState& out) {
  const RadioProfile& sp = currentProfile();
  if (!sp.caps.getAtt) return FeatureStatus::Unsupported;
  if (isFt8x7()) {
    Ft8x7SettingState state;
    const FeatureStatus status = ft8x7SettingQuery(Ft8x7Setting::Att, state);
    if (status != FeatureStatus::Ok) return status;
    out.on = state.on;
    out.db = 0;
    return FeatureStatus::Ok;
  }
  if (!hasCatAtt()) return FeatureStatus::Unsupported;
  if (currentProtocolType() == PROTO_CIV) {
    uint8_t db = 0;
    if (!civQueryAttDb(sp, db, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
    out.on = db != 0;
    out.db = db;
    return FeatureStatus::Ok;
  }
  uint8_t step = 0;
  if (!asciiQueryAttStep(sp, step, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
  out.on = step != 0;
  out.db = attStepDb(step);
  return FeatureStatus::Ok;
}

uint8_t attSteps() {
  const RadioProfile& sp = currentProfile();
  return sp.caps.getAtt && sp.caps.setAtt && hasCatAtt() ? sp.settings.attLevels : 0;
}

uint8_t attStepDb(uint8_t step) {
  const SettingEncodings& enc = currentProfile().settings;
  return step >= 1 && step <= enc.attLevels && step <= sizeof(enc.attDb) ? enc.attDb[step - 1] : 0;
}

FeatureStatus attSet(uint8_t step, AttState& out) {
  if (!attSteps()) return FeatureStatus::Unsupported;
  if (step > attSteps()) return FeatureStatus::Invalid;
  const RadioProfile& sp = currentProfile();
  const bool ok = currentProtocolType() == PROTO_CIV ? civSetAttDb(sp, attStepDb(step)) : asciiSetAttStep(sp, step);
  if (!ok) return failure(FeatureStatus::Failed);
  out.on = step != 0;
  out.db = attStepDb(step);
  return FeatureStatus::Ok;
}

FeatureStatus attStep(AttState& out) {
  if (!attSteps()) return FeatureStatus::Unsupported;
  AttState now;
  const FeatureStatus status = attQuery(now);
  if (status != FeatureStatus::Ok) return status;
  const SettingEncodings& enc = currentProfile().settings;
  return attSet(attNextStep(enc.attDb, enc.attLevels, now.on, now.db), out);
}

// ---- Preamp ----

static bool hasCatPreamp() {
  return currentProfile().settings.preampLevels && (currentProtocolType() == PROTO_CIV || isAsciiFrontEnd());
}

uint8_t preampLevels() {
  const RadioProfile& sp = currentProfile();
  return sp.caps.getPreamp && hasCatPreamp() ? sp.settings.preampLevels : 0;
}

FeatureStatus preampQuery(uint8_t& levelOut) {
  if (!preampLevels()) return FeatureStatus::Unsupported;
  const RadioProfile& sp = currentProfile();
  const bool ok = currentProtocolType() == PROTO_CIV ? civQueryPreampLevel(sp, levelOut, kCatReplyTimeoutMs)
                                                     : asciiQueryPreampLevel(sp, levelOut, kCatReplyTimeoutMs);
  return ok ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

FeatureStatus preampSet(uint8_t level, uint8_t& levelOut) {
  if (!preampLevels() || !currentProfile().caps.setPreamp) return FeatureStatus::Unsupported;
  if (level > preampLevels()) return FeatureStatus::Invalid;
  const RadioProfile& sp = currentProfile();
  const bool ok = currentProtocolType() == PROTO_CIV ? civSetPreampLevel(sp, level) : asciiSetPreampLevel(sp, level);
  if (!ok) return failure(FeatureStatus::Failed);
  levelOut = level;
  return FeatureStatus::Ok;
}

FeatureStatus preampStep(uint8_t& levelOut) {
  if (!preampLevels() || !currentProfile().caps.setPreamp) return FeatureStatus::Unsupported;
  uint8_t now = 0;
  const FeatureStatus status = preampQuery(now);
  if (status != FeatureStatus::Ok) return status;
  return preampSet(now >= preampLevels() ? 0 : now + 1, levelOut);
}

// ---- RF gain ----

// Ok, with scaleOut the raw range of the radio's RF gain command, where it has one: caps.getRfGain
// and settings.rfGain. EXPERIMENTAL ON turns every cap on, never the encoding, and the
// radio_profile_table.cpp static_assert keeps that one to the radio's protocol.
static FeatureStatus rfGainReadable(LevelScale& scaleOut) {
  const RadioProfile& sp = currentProfile();
  return sp.caps.getRfGain && rfGainScaleFor(sp.settings.rfGain, scaleOut) ? FeatureStatus::Ok
                                                                           : FeatureStatus::Unsupported;
}

// rfGainReadable, then whether it may be set (caps.setRfGain, or EXPERIMENTAL ON).
static FeatureStatus rfGainWritable(LevelScale& scaleOut) {
  const FeatureStatus status = rfGainReadable(scaleOut);
  return status == FeatureStatus::Ok ? capWriteAccess(&RadioCapabilities::setRfGain) : status;
}

bool rfGainSupported() {
  LevelScale scale{};
  return rfGainReadable(scale) == FeatureStatus::Ok;
}

FeatureStatus rfGainWriteAccess() {
  LevelScale scale{};
  return rfGainWritable(scale);
}

static FeatureStatus rfGainQueryRaw(uint16_t& rawOut) {
  const RadioProfile& sp = currentProfile();
  const bool ok = isCiv() ? civQueryRfGain(sp, rawOut, kCatReplyTimeoutMs)
                          : asciiQueryRfGainRaw(sp, rawOut, kCatReplyTimeoutMs);
  return ok ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

// Sets raw, which the radio confirms on a read-back; percentOut is its percent of scale.
static FeatureStatus rfGainSetRaw(LevelScale scale, uint16_t raw, uint8_t& percentOut) {
  const RadioProfile& sp = currentProfile();
  const bool ok = isCiv() ? civSetRfGain(sp, raw) : asciiSetRfGainRaw(sp, raw);
  if (!ok) return failure(FeatureStatus::Failed);
  percentOut = levelScaleToPercent(scale, raw);
  return FeatureStatus::Ok;
}

FeatureStatus rfGainQuery(uint8_t& percentOut) {
  LevelScale scale{};
  const FeatureStatus access = rfGainReadable(scale);
  if (access != FeatureStatus::Ok) return access;
  uint16_t raw = 0;
  const FeatureStatus status = rfGainQueryRaw(raw);
  if (status == FeatureStatus::Ok) percentOut = levelScaleToPercent(scale, raw);
  return status;
}

FeatureStatus rfGainSet(uint8_t percent, uint8_t& percentOut) {
  LevelScale scale{};
  const FeatureStatus access = rfGainWritable(scale);
  if (access != FeatureStatus::Ok) return access;
  if (percent > 100) return FeatureStatus::Invalid;
  return rfGainSetRaw(scale, levelScaleFromPercent(scale, percent), percentOut);
}

FeatureStatus rfGainStep(int deltaPercent, uint8_t& percentOut) {
  LevelScale scale{};
  const FeatureStatus access = rfGainWritable(scale);
  if (access != FeatureStatus::Ok) return access;
  uint16_t raw = 0;
  const FeatureStatus status = rfGainQueryRaw(raw);
  if (status != FeatureStatus::Ok) return status;
  const uint16_t next = levelScaleStep(scale, raw, deltaPercent);
  // At an end of the range, or no step: nothing to send.
  if (next == raw) {
    percentOut = levelScaleToPercent(scale, raw);
    return FeatureStatus::Ok;
  }
  return rfGainSetRaw(scale, next, percentOut);
}

// The toggles below start from the radio's state, read each time: nothing keeps the remembered
// one up to date when the radio's own keys change it.

// ---- Noise reduction ----

// The TS-480 and TS-2000 NR has two levels, which the plain on/off commands cannot reach.
static constexpr uint8_t kTs480NrLevels = 2;

static bool ts480ReadNrLevel(uint8_t& level) {
  const RadioProfile& sp = currentProfile();
  int32_t parsed = 0;
  AsciiReply line;
  if (!transactAsciiCommand(sp.commands->nrGet, line, sp.commands->nrReplyPrefix, kCatReplyTimeoutMs) ||
      !parseAsciiSignedResponse(line, sp.commands->nrReplyPrefix, parsed)) {
    return false;
  }
  level = parsed <= 0 ? 0 : parsed >= kTs480NrLevels ? kTs480NrLevels : (uint8_t)parsed;
  return true;
}

static FeatureStatus ts480WriteNrLevel(uint8_t level, NrState& out) {
  char cmd[] = "NR0;";
  cmd[2] = (char)('0' + level);
  if (!asciiPacketSendCommand(cmd)) return failure(FeatureStatus::Failed);
  rememberLiveNr(level != 0, millis());
  out.on = level != 0;
  out.level = level;
  return FeatureStatus::Ok;
}

// Steps off -> 1 -> 2 -> off from the level the radio reports; nothing is sent
// when it does not answer.
static FeatureStatus ts480NrStep(NrState& out) {
  uint8_t level = 0;
  if (!ts480ReadNrLevel(level)) return failure(FeatureStatus::NoReply);
  return ts480WriteNrLevel(level >= kTs480NrLevels ? 0 : level + 1, out);
}

FeatureStatus nrQuery(NrState& out) {
  if (!currentProfile().caps.getNr || isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (hasKenwoodTwoLevelNr()) {
    uint8_t level = 0;
    if (!ts480ReadNrLevel(level)) return failure(FeatureStatus::NoReply);
    rememberLiveNr(level != 0, millis());
    out.on = level != 0;
    out.level = level;
    return FeatureStatus::Ok;
  }
  if (!refreshLiveNr()) return failure(FeatureStatus::NoReply);
  out.on = live.nrOn;
  out.level = 0;
  return FeatureStatus::Ok;
}

FeatureStatus nrSet(bool on) {
  if (isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (!currentProfile().caps.setNr) return capWriteAccess(&RadioCapabilities::setNr);
  if (!applyNrAndTrack(on)) return failure(FeatureStatus::Failed);
  return FeatureStatus::Ok;
}

uint8_t nrLevelCount() {
  return hasKenwoodTwoLevelNr() ? kTs480NrLevels : 0;
}

FeatureStatus nrSetLevel(uint8_t level, NrState& out) {
  if (!currentProfile().caps.setNr || nrLevelCount() == 0 || level > nrLevelCount()) return FeatureStatus::Unsupported;
  return ts480WriteNrLevel(level, out);
}

FeatureStatus nrToggle(NrState& out) {
  if (isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (!currentProfile().caps.setNr) return capWriteAccess(&RadioCapabilities::setNr);
  if (hasKenwoodTwoLevelNr()) return ts480NrStep(out);
  bool next = false;
  if (isFt8x7()) {
    const FeatureStatus status = ft8x7ToggleFlag(Ft8x7Flag::Dnr, next);
    if (status != FeatureStatus::Ok) return status;
    rememberLiveNr(next, millis());
  } else {
    if (!refreshLiveNr()) return failure(FeatureStatus::NoReply);
    next = !live.nrOn;
    if (!applyNrAndTrack(next)) return failure(FeatureStatus::Failed);
  }
  out.on = next;
  out.level = 0;
  return FeatureStatus::Ok;
}

// ---- Noise blanker ----

FeatureStatus nbQuery(bool& on) {
  if (!currentProfile().caps.getNb) return FeatureStatus::Unsupported;
  if (!refreshLiveNb()) return failure(FeatureStatus::NoReply);
  on = live.nbOn;
  return FeatureStatus::Ok;
}

FeatureStatus nbSet(bool on) {
  if (!currentProfile().caps.setNb) return capWriteAccess(&RadioCapabilities::setNb);
  if (!applyNbAndTrack(on)) return failure(FeatureStatus::Failed);
  return FeatureStatus::Ok;
}

FeatureStatus nbToggle(bool& on) {
  if (!currentProfile().caps.setNb) return capWriteAccess(&RadioCapabilities::setNb);
  if (isFt8x7()) {
    const FeatureStatus status = ft8x7ToggleFlag(Ft8x7Flag::Nb, on);
    if (status == FeatureStatus::Ok) rememberLiveNb(on, millis());
    return status;
  }
  if (!refreshLiveNb()) return failure(FeatureStatus::NoReply);
  const bool next = !live.nbOn;
  if (!applyNbAndTrack(next)) return failure(FeatureStatus::Failed);
  on = next;
  return FeatureStatus::Ok;
}

// ---- Notch filter ----

FeatureStatus notchQuery(NotchState& out) {
  if (!currentProfile().caps.getNotch || isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (!refreshLiveNotch()) return failure(FeatureStatus::NoReply);
  out.on = live.notchOn;
  out.width = (live.notchOn && live.notchWidthValid) ? live.notchWidth : NOTCH_WIDTH_UNKNOWN;
  return FeatureStatus::Ok;
}

FeatureStatus notchSet(bool on) {
  if (isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (!currentProfile().caps.setNotch) return capWriteAccess(&RadioCapabilities::setNotch);
  if (!applyNotchAndTrack(on)) return failure(FeatureStatus::Failed);
  return FeatureStatus::Ok;
}

FeatureStatus notchSetWidth(NotchWidth width) {
  if (currentProtocolType() != PROTO_CIV || !currentProfile().caps.setNotchWidth) return FeatureStatus::Unsupported;
  if (!applyNotchAndTrack(true) || !applyNotchWidthAndTrack(width)) return failure(FeatureStatus::Failed);
  return FeatureStatus::Ok;
}

// Sets the notch and reports it in out.
static FeatureStatus applyNotchState(bool on, NotchWidth width, NotchState& out) {
  if (!applyNotchAndTrack(on)) return failure(FeatureStatus::Failed);
  if (on && width != NOTCH_WIDTH_UNKNOWN && !applyNotchWidthAndTrack(width)) return failure(FeatureStatus::Failed);
  out.on = on;
  out.width = on ? width : NOTCH_WIDTH_UNKNOWN;
  return FeatureStatus::Ok;
}

// Moves a notch that is on to width.
static FeatureStatus applyNotchWidth(NotchWidth width, NotchState& out) {
  if (!applyNotchWidthAndTrack(width)) return failure(FeatureStatus::Failed);
  out.on = true;
  out.width = width;
  return FeatureStatus::Ok;
}

FeatureStatus notchToggle(NotchState& out) {
  if (isFt817WithoutDsp()) return FeatureStatus::Unsupported;
  if (!currentProfile().caps.setNotch) return capWriteAccess(&RadioCapabilities::setNotch);
  if (isFt8x7()) {
    bool on = false;
    const FeatureStatus status = ft8x7ToggleFlag(Ft8x7Flag::Dnf, on);
    if (status != FeatureStatus::Ok) return status;
    rememberLiveNotch(on, millis(), false, NOTCH_WIDTH_UNKNOWN);
    out.on = on;
    out.width = NOTCH_WIDTH_UNKNOWN;
    return FeatureStatus::Ok;
  }
  if (!refreshLiveNotch()) return failure(FeatureStatus::NoReply);
  // Without a notch width the toggle is just on and off; an Icom with widths steps through them.
  if (currentProtocolType() != PROTO_CIV || !currentProfile().caps.setNotchWidth) {
    return applyNotchState(!live.notchOn, NOTCH_WIDTH_UNKNOWN, out);
  }

  if (!live.notchOn) return applyNotchState(true, NOTCH_WIDTH_NAR, out);
  if (!live.notchWidthValid && !refreshLiveNotchWidth()) return failure(FeatureStatus::NoReply);
  if (live.notchWidth == NOTCH_WIDTH_NAR) return applyNotchWidth(NOTCH_WIDTH_MID, out);
  if (live.notchWidth == NOTCH_WIDTH_MID) return applyNotchWidth(NOTCH_WIDTH_WIDE, out);
  return applyNotchState(false, NOTCH_WIDTH_UNKNOWN, out);
}

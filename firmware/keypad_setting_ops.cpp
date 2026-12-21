// The settings the keypad steps and enters, one SettingOps each.
#include "keypad_setting_ops.h"

#include "cat_setting_codec.h"
#include "radio_band_codec.h"
#include "ft8x7_codec.h"
#include "radio_catalog.h"
#include "radio_features_internal.h"
#include "radio_globals.h"
#include "radio_prefs.h"
#include "radio_protocol.h"
#include "ui_features.h"
#include "ui_speech.h"

namespace {



// ---- RF power, in tenths of a watt ----
//
// Whole watts are typed: the radios are set in watts. The IC-705 reads tenths.

// The FT-857/897 band group the entry was opened on: the power of that group is set, even
// after a band change.
uint64_t s_rfPowerHz = 0;

// 1 W up to 20 W, 5 W above.
int32_t stepRfPower(int32_t tenths, int8_t dir) {
  if (dir > 0) return tenths < 200 ? tenths + 10 : (tenths / 50 + 1) * 50;
  return tenths <= 200 ? tenths - 10 : (tenths - 1) / 50 * 50;
}

// The FT-8x7 too, where it is set only experimentally: its limits say so.
bool rfPowerAvailable() { return currentProfile().caps.setRfPower || currentFt8x7Model() != Ft8x7Model::None; }

FeatureStatus rfPowerLimits(ValueSpec& spec) {
  uint16_t min = 0;
  uint16_t max = 0;
  if (isFt8x7()) {
    const FeatureStatus status = ft8x7RfPowerRange(s_rfPowerHz, min, max);
    if (status != FeatureStatus::Ok) return status;
  } else if (!rfPowerRange(min, max)) {
    return FeatureStatus::Unsupported;
  }
  spec.min = min * 10;
  spec.max = max * 10;
  spec.scale = 1;
  spec.maxDigits = 3;
  spec.stepFn = stepRfPower;
  spec.unit = " W";
  return FeatureStatus::Ok;
}

FeatureStatus rfPowerRead(int32_t& value) {
  uint16_t tenths = 0;
  FeatureStatus status;
  if (isFt8x7()) {
    Ft8x7SettingState state;
    status = ft8x7SettingQuery(Ft8x7Setting::RfPower, state);
    tenths = state.wattsTenths;
  } else {
    status = rfPowerQuery(tenths);
  }
  value = tenths;
  return status;
}

FeatureStatus rfPowerWrite(int32_t value, int32_t& readBack) {
  const uint16_t watts = (uint16_t)((value + 5) / 10);
  if (isFt8x7()) {
    Ft8x7SettingState state;
    const FeatureStatus status = ft8x7RfPowerSet(watts, state, s_rfPowerHz);
    readBack = state.wattsTenths;
    return status;
  }
  uint16_t tenths = 0;
  const FeatureStatus status = rfPowerSet(watts, tenths);
  readBack = tenths;
  return status;
}

String rfPowerTextOf(int32_t value) { return rfPowerText((uint16_t)value); }
void speakRfPowerOf(int32_t value) { speakRfPower((uint16_t)value); }

// ---- Panel lock ----

bool panelLockAvailable() { return !isFt8x7() && currentProfile().caps.getPanelLock; }

FeatureStatus panelLockLimits(ValueSpec& spec) {
  return switchSettingLimits(spec, [] {
    return panelLockAvailable() && currentProfile().caps.setPanelLock ? FeatureStatus::Ok : FeatureStatus::Unsupported;
  });
}

FeatureStatus panelLockRead(int32_t& value) {
  bool on = false;
  const FeatureStatus status = panelLockQuery(on);
  value = on;
  return status;
}

// Read back by the set.
FeatureStatus panelLockWrite(int32_t value, int32_t& readBack) {
  readBack = value;
  return panelLockSet(value != 0);
}

String panelLockTextOf(int32_t value) { return panelLockText(value != 0); }
void speakPanelLockOf(int32_t value) { speakPanelLock(value != 0); }

// ---- Band: 160..2 in metres, 70 for 70 cm, 0 outside the bands ----

// The frequency last read, which a value of 0 is said as and stepped from.
uint64_t s_bandHz = 0;

BandState bandStateOf(int32_t value) {
  BandState state;
  state.band = (uint8_t)value;
  state.hz = s_bandHz;
  return state;
}

// B is up in frequency. A number that is no band has no step.
int32_t stepBand(int32_t value, int8_t dir) {
  if (value != 0 && !bandLowHz((uint8_t)value)) return value;
  const uint8_t next = bandBeside(bandStateOf(value), dir);
  return next ? next : value;
}

FeatureStatus bandLimits(ValueSpec& spec) {
  if (!bandSetSupported()) return FeatureStatus::Unsupported;
  spec.min = 0;
  spec.max = 160;
  spec.maxDigits = 3;
  spec.stepFn = stepBand;
  spec.bigSteps = 1;
  return FeatureStatus::Ok;
}

FeatureStatus bandRead(int32_t& value) {
  BandState state;
  const FeatureStatus status = bandQuery(state);
  s_bandHz = state.hz;
  value = state.band;
  return status;
}

FeatureStatus bandWrite(int32_t value, int32_t& readBack) {
  BandState state;
  const FeatureStatus status = bandSet((uint8_t)value, state);
  s_bandHz = state.hz;
  readBack = state.band;
  return status;
}

String bandTextOf(int32_t value) { return bandText(bandStateOf(value)); }
void speakBandOf(int32_t value) { speakBand(bandStateOf(value)); }

// ---- CTCSS tone, in tenths of a Hz ----
//
// The FT-8x7 cannot read its tone: the one HamTRC last set, else the profile's default. Its
// write fails only for a tone that is not a standard one.

bool ctcssAvailable() { return isFt8x7() || currentProfile().caps.setCtcss; }

// A Kenwood steps through the tones of its own table only.
int32_t stepCtcss(int32_t tenths, int8_t dir) {
  const KenwoodToneTable table = currentProfile().settings.kenwoodTone;
  if (table != KenwoodToneTable::None) return kenwoodCtcssToneStep(table, (uint16_t)tenths, dir);
  return yaesuCtcssToneStep((uint16_t)tenths, dir);
}

FeatureStatus ctcssLimits(ValueSpec& spec) {
  if (!ctcssAvailable()) return FeatureStatus::Unsupported;
  uint16_t first = 0;
  uint16_t last = 0;
  yaesuCtcssToneAt(0, first);
  yaesuCtcssToneAt(49, last);
  spec.min = first;
  spec.max = last;
  spec.scale = 1;
  spec.pointDigits = 1;
  spec.bareInUnits = true;
  spec.maxDigits = 4;
  // No unit while typing: "885" is 88.5 Hz.
  spec.stepFn = stepCtcss;
  return FeatureStatus::Ok;
}

FeatureStatus ctcssRead(int32_t& value) {
  if (isFt8x7()) {
    value = live.ctcssValid ? live.ctcssTenths : currentProfile().ft8x7Bank6.ctcssDefaultTenths;
    return FeatureStatus::Ok;
  }
  uint16_t tenths = 0;
  const FeatureStatus status = ctcssToneQuery(tenths);
  value = tenths;
  return status;
}

FeatureStatus ctcssWrite(int32_t value, int32_t& readBack) {
  if (isFt8x7()) {
    if (!yaesuCatSetCtcssTenths((uint16_t)value)) return FeatureStatus::Invalid;
    readBack = value;
    return FeatureStatus::Ok;
  }
  uint16_t tenths = 0;
  const FeatureStatus status = ctcssToneSet((uint16_t)value, tenths);
  readBack = tenths;
  return status;
}

String ctcssTextOf(int32_t value) { return ctcssText((uint16_t)value); }
void speakCtcssOf(int32_t value) { speakCtcss((uint16_t)value); }

// ---- DCS code: the FT-8x7, written like the tone, and the TS-2000 ----

bool dcsAvailable() { return isFt8x7() || currentProfile().caps.setDcs; }

int32_t stepDcs(int32_t code, int8_t dir) { return yaesuDcsCodeStep((uint16_t)code, dir); }

FeatureStatus dcsLimits(ValueSpec& spec) {
  if (!dcsAvailable()) return FeatureStatus::Unsupported;
  uint16_t first = 0;
  uint16_t last = 0;
  yaesuDcsCodeAt(0, first);
  yaesuDcsCodeAt(103, last);
  spec.min = first;
  spec.max = last;
  spec.maxDigits = 3;
  spec.stepFn = stepDcs;
  return FeatureStatus::Ok;
}

FeatureStatus dcsRead(int32_t& value) {
  if (isFt8x7()) {
    value = live.dcsValid ? live.dcsCode : currentProfile().ft8x7Bank6.dcsDefaultCode;
    return FeatureStatus::Ok;
  }
  uint16_t code = 0;
  const FeatureStatus status = dcsCodeQuery(code);
  value = code;
  return status;
}

FeatureStatus dcsWrite(int32_t value, int32_t& readBack) {
  if (isFt8x7()) {
    if (!yaesuCatSetDcsCode((uint16_t)value)) return FeatureStatus::Invalid;
    readBack = value;
    return FeatureStatus::Ok;
  }
  uint16_t code = 0;
  const FeatureStatus status = dcsCodeSet((uint16_t)value, code);
  readBack = code;
  return status;
}

String dcsTextOf(int32_t value) { return dcsText((uint16_t)value); }
void speakDcsOf(int32_t value) { speakDcs((uint16_t)value); }

// ---- RIT offset in Hz: CI-V and the ASCII radios ----

bool ritOffsetAvailable() { return protocolSupportsRit(); }

FeatureStatus ritOffsetLimits(ValueSpec& spec) {
  if (!ritOffsetAvailable()) return FeatureStatus::Unsupported;
  spec.min = -9999;
  spec.max = 9999;
  spec.sign = true;
  spec.maxDigits = 4;
  spec.step = 10;
  spec.bigSteps = 10;
  spec.unit = " Hz";
  return FeatureStatus::Ok;
}

FeatureStatus ritOffsetRead(int32_t& value) {
  return queryRitOffsetHz(value, kCatReplyTimeoutMs) ? FeatureStatus::Ok : failure(FeatureStatus::NoReply);
}

FeatureStatus ritOffsetWrite(int32_t value, int32_t& readBack) {
  if (!setRitOffsetHz(value)) return failure(FeatureStatus::Failed);
  if (!queryRitOffsetHz(readBack, kCatReplyTimeoutMs)) readBack = value;
  return FeatureStatus::Ok;
}

String ritOffsetText(int32_t value) { return "RIT " + String(value) + " Hz"; }

void speakRitOffset(int32_t hz) {
  if (!g_speechEnabled) return;
  speakLabel("rit");
  if (hz != 0) {
    speakToken(hz > 0 ? "plus" : "minus");
    playSilenceMs(60);
  }
  speakNumber(String(hz < 0 ? -hz : hz));
  playSilenceMs(60);
  speakToken("hertz");
}

// ---- Speech volume 1..9 and speed, kept by HamTRC ----

FeatureStatus volumeLimits(ValueSpec& spec) {
  spec.min = 1;
  spec.max = 9;
  spec.maxDigits = 1;
  spec.bigSteps = 2;
  return FeatureStatus::Ok;
}

FeatureStatus volumeRead(int32_t& value) {
  value = g_volumeLevel;
  return FeatureStatus::Ok;
}

FeatureStatus volumeWrite(int32_t value, int32_t& readBack) {
  applyVolumeLevel((uint8_t)value);
  saveVolumeToNvs((uint8_t)value);
  readBack = g_volumeLevel;
  return FeatureStatus::Ok;
}

String volumeText(int32_t value) { return "VOLUME " + String(value); }

void speakVolume(int32_t value) {
  if (!g_speechEnabled) return;
  speakLabel("volume");
  speakVolumeLevel((uint8_t)value);
}

FeatureStatus speedLimits(ValueSpec& spec) {
  spec.min = (int32_t)SpeechSpeed::Slow;
  spec.max = (int32_t)SpeechSpeed::Fast;
  spec.maxDigits = 1;
  spec.bigSteps = 1;
  return FeatureStatus::Ok;
}

FeatureStatus speedRead(int32_t& value) {
  value = (int32_t)g_speechSpeed;
  return FeatureStatus::Ok;
}

FeatureStatus speedWrite(int32_t value, int32_t& readBack) {
  applySpeechSpeed((SpeechSpeed)value);
  saveSpeechSpeedToNvs((uint8_t)g_speechSpeed);
  readBack = (int32_t)g_speechSpeed;
  return FeatureStatus::Ok;
}

String speedText(int32_t value) { return String("SPEED ") + speechSpeedName((SpeechSpeed)value); }

// Said at the new speed.
void speakSpeed(int32_t value) {
  if (!g_speechEnabled) return;
  speakLabel("speed");
  speakToken(speechSpeedName((SpeechSpeed)value));
}

FeatureStatus voiceLimits(ValueSpec& spec) {
  spec.min = 0;
  spec.max = SPEECH_VOICE_COUNT - 1;
  spec.maxDigits = 1;
  spec.bigSteps = 1;
  return FeatureStatus::Ok;
}

FeatureStatus voiceRead(int32_t& value) {
  value = (int32_t)g_speechVoice;
  return FeatureStatus::Ok;
}

FeatureStatus voiceWrite(int32_t value, int32_t& readBack) {
  applySpeechVoice((SpeechVoice)value);
  saveSpeechVoiceToNvs((uint8_t)g_speechVoice);
  readBack = (int32_t)g_speechVoice;
  return FeatureStatus::Ok;
}

String voiceText(int32_t value) { return String("TTSVOICE ") + speechVoiceName((SpeechVoice)value); }

// Said in the new voice.
void speakVoice(int32_t value) {
  if (!g_speechEnabled) return;
  speakLabel("voice");
  speakToken(speechVoiceName((SpeechVoice)value));
}

constexpr SettingOps kOps[] = {
    {Setting::RfPower, rfPowerAvailable, rfPowerLimits, rfPowerRead, rfPowerWrite, rfPowerTextOf,
     speakRfPowerOf, always},
    {Setting::PanelLock, panelLockAvailable, panelLockLimits, panelLockRead, panelLockWrite, panelLockTextOf,
     speakPanelLockOf},
    {Setting::Band, bandSetSupported, bandLimits, bandRead, bandWrite, bandTextOf, speakBandOf},
    {Setting::Ctcss, ctcssAvailable, ctcssLimits, ctcssRead, ctcssWrite, ctcssTextOf, speakCtcssOf},
    {Setting::Dcs, dcsAvailable, dcsLimits, dcsRead, dcsWrite, dcsTextOf, speakDcsOf},
    {Setting::RitOffset, ritOffsetAvailable, ritOffsetLimits, ritOffsetRead, ritOffsetWrite,
     ritOffsetText, speakRitOffset},
    {Setting::Volume, always, volumeLimits, volumeRead, volumeWrite, volumeText, speakVolume},
    {Setting::SpeechSpeed, always, speedLimits, speedRead, speedWrite, speedText, speakSpeed, nullptr,
     (int32_t)SpeechSpeed::Normal},
    {Setting::SpeechVoice, always, voiceLimits, voiceRead, voiceWrite, voiceText, speakVoice, nullptr,
     (int32_t)SpeechVoice::Default},
};

}  // namespace

const SettingOps* settingOps(Setting setting) {
  for (const SettingOps& ops : kOps) {
    if (ops.setting == setting) return &ops;
  }
  if (const SettingOps* rx = rxSettingOps(setting)) return rx;
  if (const SettingOps* tx = txSettingOps(setting)) return tx;
  return cwSettingOps(setting);
}

FeatureStatus levelSettingLimits(ValueSpec& spec, int32_t min, int32_t max, const char* unit) {
  spec.min = min;
  spec.max = max;
  spec.maxDigits = 3;
  spec.step = max <= 9 ? 1 : 5;
  spec.unit = unit;
  return FeatureStatus::Ok;
}

FeatureStatus steppedLevelLimits(ValueSpec& spec, RxLevel level) {
  uint16_t min = 0;
  uint16_t max = 0;
  if (!steppedLevelSetRange(level, min, max)) return FeatureStatus::Unsupported;
  if (max == 100) return levelSettingLimits(spec, min, max);
  spec.min = min;
  spec.max = max;
  spec.maxDigits = max > 9 ? 2 : 1;
  return FeatureStatus::Ok;
}

FeatureStatus switchSettingLimits(ValueSpec& spec, FeatureStatus (*writeAccess)()) {
  const FeatureStatus access = writeAccess();
  if (access != FeatureStatus::Ok) return access;
  spec.min = 0;
  spec.max = 1;
  spec.maxDigits = 1;
  spec.bigSteps = 1;
  return FeatureStatus::Ok;
}

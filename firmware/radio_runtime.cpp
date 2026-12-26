#include "radio_runtime.h"

#include "engine_civ.h"
#include "radio_protocol.h"
#include "radio_state.h"

bool refreshLiveFrequency() {
  uint64_t hz = 0;
  if (!retryBadReply([&] { return queryFrequency(hz); })) return false;
  rememberLiveFrequency(hz, millis());
  return true;
}

bool refreshLiveMode() {
  uint8_t mode = 0xFF;
  if (!retryBadReply([&] { return queryMode(mode); })) return false;
  rememberLiveMode(mode, millis());
  return true;
}

void refreshModeAfterVfoChange() {
  live.modeValid = false;
  (void)refreshLiveMode();
}

bool refreshTuningAfterOwnChange() {
  const bool ok = refreshLiveFrequency();
  if (ok) rememberAnnouncedFrequency(live.freqHz);
  refreshModeAfterVfoChange();
  return ok;
}

bool refreshLiveSmeter() {
  int32_t raw = 0;
  if (!querySMeterRaw(raw)) return false;
  rememberLiveSmeter(raw, sMeterFromRaw(raw), millis());
  return true;
}

bool refreshLivePower() {
  int32_t raw = 0;
  if (!queryPoMeterRaw(raw)) return false;
  rememberLivePower(raw, millis());
  return true;
}

bool refreshLiveSwr() {
  int32_t raw = 0;
  if (!querySWRRaw(raw)) return false;
  rememberLiveSwr(raw, millis());
  return true;
}

bool refreshLiveNr() {
  bool on = false;
  if (!queryNr(on)) return false;
  rememberLiveNr(on, millis());
  return true;
}

bool refreshLiveNb() {
  bool on = false;
  if (!queryNb(on)) return false;
  rememberLiveNb(on, millis());
  return true;
}

bool refreshLiveNotch() {
  bool on = false;
  if (!queryNotch(on)) return false;
  bool widthValid = false;
  NotchWidth width = NOTCH_WIDTH_UNKNOWN;
  if (on) widthValid = queryNotchWidth(width);
  rememberLiveNotch(on, millis(), widthValid, width);
  return true;
}

bool refreshLiveNotchWidth() {
  if (!live.notchOn) return false;
  NotchWidth width = NOTCH_WIDTH_UNKNOWN;
  if (!queryNotchWidth(width)) return false;
  rememberLiveNotch(true, millis(), true, width);
  return true;
}

bool applyFrequencyAndTrack(uint64_t hz, bool suppressSpeechWindow) {
  if (!setFrequency(hz)) return false;
  if (suppressSpeechWindow) muteTuningSpeechAfterOwnChange();
  rememberAnnouncedFrequency(hz);
  rememberLiveFrequency(hz, millis());
  return true;
}

bool applyModeAndTrack(uint8_t mode, uint8_t filter) {
  if (!setMode(mode, filter)) return false;
  rememberLiveMode(mode, millis());
  return true;
}

bool applyVfoModeAndTrack(bool targetVfoA, uint8_t mode, uint8_t filter) {
  if (!setVfoMode(targetVfoA, mode, filter)) return false;
  refreshModeAfterVfoChange();
  return true;
}

bool applyNrAndTrack(bool on) {
  if (!setNr(on)) return false;
  rememberLiveNr(on, millis());
  return true;
}

bool applyNbAndTrack(bool on) {
  if (!setNb(on)) return false;
  rememberLiveNb(on, millis());
  return true;
}

bool applyNotchAndTrack(bool on) {
  if (!setNotch(on)) return false;
  bool widthValid = false;
  NotchWidth width = NOTCH_WIDTH_UNKNOWN;
  if (on) widthValid = queryNotchWidth(width);
  rememberLiveNotch(on, millis(), widthValid, width);
  return true;
}

bool applyNotchWidthAndTrack(NotchWidth width) {
  if (width == NOTCH_WIDTH_UNKNOWN) return false;
  if (!setNotchWidth(width)) return false;
  rememberLiveNotch(true, millis(), true, width);
  return true;
}

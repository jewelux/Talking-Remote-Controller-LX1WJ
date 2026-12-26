// The band (radio_features.h bandQuery, bandSet): what the frequency is in, and the change to another
// by the radio's own band memory: the newest band stacking register on an Icom, a band command on the
// ASCII radios.

#include "radio_features.h"
#include "radio_features_internal.h"
#include "radio_band_codec.h"
#include "radio_protocol.h"
#include "radio_runtime.h"
#include "radio_state.h"

static RadioBandEncoding encoding() {
  return currentProfile().settings.band;
}

bool bandSetSupported() {
  if (isCiv()) return encoding() != RadioBandEncoding::None && protocolSupportsBandStack();
  return isAsciiRadio() && encoding() != RadioBandEncoding::None;
}

FeatureStatus bandQuery(BandState& out) {
  uint64_t hz = 0;
  if (!queryBandFrequency(hz, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
  out.hz = hz;
  out.band = bandAt(hz);
  return FeatureStatus::Ok;
}

// The data mode goes off before the mode is set and on after it: setting it on keeps the filter, off
// does not have to. One that cannot be read counts as off, as in modes that have none.
FeatureStatus bandStackRecall(const BandStackEntry& entry) {
  if (!applyFrequencyAndTrack(entry.freqHz, true)) return failure(FeatureStatus::Failed);
  uint8_t dataMode = 0;
  if (entry.dataMode == 0 && queryDataMode(dataMode, kCatReplyTimeoutMs) && dataMode && !setDataMode(0)) {
    return failure(FeatureStatus::Failed);
  }
  if (!applyModeAndTrack(entry.mode, entry.filter)) return failure(FeatureStatus::Failed);
  const bool dataOn = entry.dataMode != 0 && entry.dataMode != 0xFF;
  return !dataOn || setDataMode(entry.dataMode) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
}

// The frequency and mode the radio last had on band.
static FeatureStatus recallNewestBandStack(uint8_t band) {
  uint8_t code = 0;
  BandStackEntry entry;
  if (!civBandStackCode(encoding(), bandLowHz(band), code)) return FeatureStatus::Unsupported;
  if (!queryBandStackEntry(code, 1, entry, kCatReplyTimeoutMs)) return failure(FeatureStatus::NoReply);
  if (bandAt(entry.freqHz) != band) return FeatureStatus::Unexpected;
  return bandStackRecall(entry);
}

FeatureStatus bandSet(uint8_t band, BandState& out) {
  if (!bandLowHz(band)) return FeatureStatus::Invalid;
  if (!bandSetSupported() || !bandSelectable(encoding(), band)) return FeatureStatus::Unsupported;
  FeatureStatus status = bandQuery(out);
  // Already there: a radio's band command would go to the next register of its band stack.
  if (status != FeatureStatus::Ok || out.band == band) return status;
  muteTuningSpeechAfterOwnChange();
  if (isCiv()) status = recallNewestBandStack(band);
  else status = selectBand(band) ? FeatureStatus::Ok : failure(FeatureStatus::Failed);
  if (status == FeatureStatus::Ok) status = bandQuery(out);
  if (status != FeatureStatus::Ok) return status;
  muteTuningSpeechAfterOwnChange();
  (void)refreshTuningAfterOwnChange();
  return out.band == band ? FeatureStatus::Ok : FeatureStatus::Failed;
}

uint8_t bandBeside(const BandState& from, int8_t dir) {
  return bandNext(encoding(), from.band ? bandLowHz(from.band) : from.hz, dir);
}

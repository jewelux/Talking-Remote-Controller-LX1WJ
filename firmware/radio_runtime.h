#pragma once

#include "radio_globals.h"
#include "engine_civ.h"

// Runs query, a radio read that is true on a good reply, up to 3 times: again after a garbled or
// unexpected reply, never after a timeout, so a radio that does not answer costs one wait.
template <typename Query>
bool retryBadReply(Query query) {
  for (uint8_t attempt = 0;; ++attempt) {
    if (query()) return true;
    if (radioReplyTimedOut() || attempt == 2) return false;
    pumpIncoming(20);
    delay(25);
  }
}

bool refreshLiveFrequency();
bool refreshLiveMode();
// After HamTRC changed the VFO in use: reads the mode, and forgets the old one when that fails.
void refreshModeAfterVfoChange();
// After HamTRC changed the VFO's frequency and mode by one command: reads both, the frequency as already
// announced. False without the frequency; without the mode, it is forgotten.
bool refreshTuningAfterOwnChange();
bool refreshLiveSmeter();
bool refreshLivePower();
bool refreshLiveSwr();
bool refreshLiveNr();
bool refreshLiveNb();
bool refreshLiveNotch();
bool refreshLiveNotchWidth();
bool applyFrequencyAndTrack(uint64_t hz, bool suppressSpeechWindow);
bool applyModeAndTrack(uint8_t mode, uint8_t filter);
// Sets the mode of VFO A or B, then reads that of the VFO in use, which may be the one set.
bool applyVfoModeAndTrack(bool targetVfoA, uint8_t mode, uint8_t filter);
bool applyNrAndTrack(bool on);
bool applyNbAndTrack(bool on);
bool applyNotchAndTrack(bool on);
bool applyNotchWidthAndTrack(NotchWidth width);

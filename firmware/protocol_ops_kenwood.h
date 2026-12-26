#pragma once

// The TS-480 and TS-2000 commands that differ from the other ASCII radios (the TS-480 PC command
// reference, the TS-2000 command table, Hamlib ts480.c, ts2000.c and kenwood.c). Every set but
// the start of a tune is read back. Not yet tested on a radio.

#include "kenwood_codec.h"
#include "radio_globals.h"

// FR and FT pick the VFO that receives and the one that transmits; split is two different ones.
// Picking a VFO keeps split. False while the radio is on a memory channel, for a split set and
// the TX frequency.
bool kenwoodSelectVfoA(const RadioProfile& sp);
bool kenwoodSelectVfoB(const RadioProfile& sp);
bool kenwoodQuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetSplit(const RadioProfile& sp, bool on);
bool kenwoodQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs);

bool kenwoodQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs);

bool kenwoodQueryTuner(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetTuner(const RadioProfile& sp, bool on);

bool kenwoodQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetRitEnabled(const RadioProfile& sp, bool on);
bool kenwoodQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs);
// -9999..9999 Hz. The radio may round it to its 10 Hz steps. RIT stays on or off as it was.
bool kenwoodSetRitOffsetHz(const RadioProfile& sp, int32_t hz);

// The TX monitor is one setting on the radio, ML000 off and 001..009 the level
// (RxLevel::Monitor). On takes the level it had when HamTRC switched it off, else 1 as Hamlib.
bool kenwoodQueryMonitorEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetMonitorEnabled(const RadioProfile& sp, bool on);

// BC, the TS-2000's beat cancel, one setting: off, auto (BC1) or manual (BC2), the manual one its
// manual notch (its frequency is RxFilterLevel::NotchFreq). Switching one on switches the other off;
// switching one off leaves the other as it is. False on the TS-480, whose BC is two automatic ones.
bool kenwoodQueryNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetNotch(const RadioProfile& sp, bool on);
bool kenwoodQueryAutoBeatCancel(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetAutoBeatCancel(const RadioProfile& sp, bool on);

// LK2, the TS-2000's Lock All: every key and control. The dial lock (asciiSetLock) is its frequency
// lock, LK1, which switching Lock All off leaves as it is when only that is on. False on the TS-480,
// whose LK has no such lock.
bool kenwoodQueryPanelLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetPanelLock(const RadioProfile& sp, bool on);
// The second digit of LK, the TS-480's tuning control lock (its PC command reference, Hamlib).
bool kenwoodQueryTuningLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);

// FS, the fine tuning (the TS-2000 command table, Hamlib kenwood.c, the HamPod Kenwood firmware).
bool kenwoodQueryFineTuning(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetFineTuning(const RadioProfile& sp, bool on);

// SA and DC, the TS-2000's satellite mode and its transmit and control bands (caps.getSatellite).
bool kenwoodQuerySatellite(const RadioProfile& sp, KenwoodSatellite& out, uint32_t timeoutMs);
bool kenwoodQueryBands(const RadioProfile& sp, KenwoodBands& out, uint32_t timeoutMs);

// XT, the transmit offset (the TS-2000 command table, Hamlib kenwood.c); its Hz are RIT's.
bool kenwoodQueryXitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool kenwoodSetXitEnabled(const RadioProfile& sp, bool on);

// QC, the TS-2000's DCS code (caps.getDcs, setDcs), sent as its place among the 104 standard codes:
// 000 is 023, 103 is 754 (the command table, Hamlib ts2000.c). DCS on and off is asciiSetToneCode.
bool kenwoodQueryDcsCode(const RadioProfile& sp, uint16_t& codeOut, uint32_t timeoutMs);
bool kenwoodSetDcsCode(const RadioProfile& sp, uint16_t code);

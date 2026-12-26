#pragma once

#include "ascii_reply.h"
#include "radio_globals.h"
#include "rx_filter_codec.h"

bool asciiQueryFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs);
bool asciiSetFrequency(const RadioProfile& sp, uint64_t hz);
bool asciiQueryMode(const RadioProfile& sp, uint8_t& modeOut, uint32_t timeoutMs);
bool asciiSetMode(const RadioProfile& sp, uint8_t mode);
bool asciiQuerySMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs);
bool asciiQueryPoMeterRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs);
bool asciiQuerySWRRaw(const RadioProfile& sp, int32_t& rawOut, uint32_t timeoutMs);
bool asciiQueryStatusLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs);
bool asciiQueryIdLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs);
bool asciiQueryOmLine(const RadioProfile& sp, AsciiReply& lineOut, uint32_t timeoutMs);
// The preamp level (PA, 0..settings.preampLevels) and the attenuator step (RA,
// 0..settings.attLevels) by settings.frontEnd (caps.getPreamp, setPreamp, getAtt, setAtt); the
// sets are read back.
bool asciiQueryPreampLevel(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs);
bool asciiSetPreampLevel(const RadioProfile& sp, uint8_t level);
bool asciiQueryAttStep(const RadioProfile& sp, uint8_t& stepOut, uint32_t timeoutMs);
bool asciiSetAttStep(const RadioProfile& sp, uint8_t step);
// The RF power by settings.rfPower (caps.getRfPower, setRfPower), in tenths of a watt; the set,
// in watts, is read back.
bool asciiQueryRfPowerTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs);
bool asciiSetRfPowerWatts(const RadioProfile& sp, uint16_t watts);
// Yaesu BI (break-in, caps.getBreakIn, setBreakIn) and KR (keyer, caps.getKeyer, setKeyer), on
// or off; the sets are read back.
bool asciiQueryBreakIn(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetBreakIn(const RadioProfile& sp, bool on);
// Yaesu ML0, the TX monitor on or off (caps.getMonitor, setMonitor); the set is read back. The
// Kenwoods have one setting for it and its level (protocol_ops_kenwood.h).
bool asciiQueryMonitorEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetMonitorEnabled(const RadioProfile& sp, bool on);
// The NR level (Yaesu RL0 1..15, Kenwood RL 0..9) and the NB level (Yaesu NL0 0..10, Kenwood NL
// 1..10), caps.getNrLevel, setNrLevel, getNbLevel, setNbLevel, and the TX monitor level (Yaesu ML1
// 0..100, Kenwood ML 0 off, 1..9), caps.getMonitorLevel, setMonitorLevel; the set is read back.
// The range to read a level, or with set to set it; false where the radio cannot.
bool asciiRxLevelRange(const RadioProfile& sp, RxLevel level, bool set, uint16_t& minOut, uint16_t& maxOut);
bool asciiQueryRxLevel(const RadioProfile& sp, RxLevel level, uint16_t& valueOut, uint32_t timeoutMs);
bool asciiSetRxLevel(const RadioProfile& sp, RxLevel level, uint16_t value);
// Yaesu CT0 (0 off, 1 CTCSS encode and decode, 2 CTCSS encode; the FT-891 answers 3 for DCS),
// CN00 (the CTCSS tone, in tenths of a Hz) and OS0 (repeater shift, FM only): caps.getTone,
// getCtcss, getRptShift and their sets, read back. Kenwood (TS-2000, TS-480): TO, CT (and the
// TS-2000's DQ, which can set 3 too) give the same codes, TN and CN the tone in
// settings.kenwoodTone's numbers, OS the shift (TS-2000 only; protocol_ops_ascii.cpp).
bool asciiQueryToneCode(const RadioProfile& sp, uint8_t& codeOut, uint32_t timeoutMs);
bool asciiSetToneCode(const RadioProfile& sp, uint8_t code);
bool asciiQueryCtcssTenths(const RadioProfile& sp, uint16_t& tenthsOut, uint32_t timeoutMs);
bool asciiSetCtcssTenths(const RadioProfile& sp, uint16_t tenths);
bool asciiQueryRptShift(const RadioProfile& sp, RptShift& out, uint32_t timeoutMs);
bool asciiSetRptShift(const RadioProfile& sp, RptShift shift);
// The auto notch, the profile's commands->autoNotchGet (Yaesu BC0, TS-480 BC, TS-2000 NT; caps.getAutoNotch,
// setAutoNotch): 0 off, 1 on, and 2 the second one where the radio has it (asciiAutoNotchLevels: 1 or
// 2). The set is read back.
uint8_t asciiAutoNotchLevels(const RadioProfile& sp);
bool asciiQueryAutoNotch(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs);
bool asciiSetAutoNotch(const RadioProfile& sp, uint8_t level);
bool asciiQueryKeyer(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetKeyer(const RadioProfile& sp, bool on);
// The CW keyer speed (KS, WPM), pitch (Yaesu KP, Hz) and break-in delay (SD, ms) by the
// profile's settings (caps.getCwSpeed ... setCwDelay); the sets are read back, the delay set to
// the radio's step nearest ms.
// Yaesu RM4, the ALC meter, 0..255 (caps.getAlc).
bool asciiQueryAlcRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs);
bool asciiQueryCwSpeed(const RadioProfile& sp, uint16_t& wpmOut, uint32_t timeoutMs);
bool asciiSetCwSpeed(const RadioProfile& sp, uint16_t wpm);
bool asciiQueryCwPitch(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs);
bool asciiSetCwPitch(const RadioProfile& sp, uint16_t hz);
bool asciiQueryCwDelayMs(const RadioProfile& sp, uint16_t& msOut, uint32_t timeoutMs);
bool asciiSetCwDelayMs(const RadioProfile& sp, uint16_t ms);
// AGC by settings.agc (caps.getAgc, setAgc); the set is read back. AUTO reads back as AUTO.
bool asciiQueryAgc(const RadioProfile& sp, AgcMode& out, uint32_t timeoutMs);
bool asciiSetAgc(const RadioProfile& sp, AgcMode mode);
bool asciiQueryPowerState(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetPowerState(const RadioProfile& sp, bool on);
bool asciiQueryTuner(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetTuner(const RadioProfile& sp, bool on);
bool asciiStartTune(const RadioProfile& sp);
bool asciiQuerySplit(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetSplit(const RadioProfile& sp, bool on);
bool asciiQueryNr(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetNr(const RadioProfile& sp, bool on);
bool asciiQueryNb(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetNb(const RadioProfile& sp, bool on);
bool asciiQueryNotch(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetNotch(const RadioProfile& sp, bool on);
bool asciiQueryLock(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiSetLock(const RadioProfile& sp, bool on);
// What the RF/SQL knob does (the Yaesu menu commands->rfSqlKnobMenu).
bool asciiQueryRfSqlKnob(const RadioProfile& sp, RfSqlKnob& out, uint32_t timeoutMs);
bool asciiSetRfSqlKnob(const RadioProfile& sp, RfSqlKnob knob);
bool asciiQueryYaesuTxState(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs);
// Speech processor (Yaesu PR0, TS-480 PR) and its level (PL, 0..100; on the TS-480 the input
// level), mic gain (MG, set 0..settings.micGainMax), VOX (VX), its gain (VG, 0..settings.voxGainMax)
// and delay (VD, in ms, as settings.voxDelay says): the Yaesu ASCII radios and the TS-480, by the caps
// getProc, getMicGain and getVox; on the KX2 the mic gain and the VOX state.
// The RF gain, raw, on the scale settings.rfGain gives (caps.getRfGain, setRfGain): RG0 on the Yaesu
// newcat radios, RG on the TS-480 and KX2. The set is read back.
bool asciiQueryRfGainRaw(const RadioProfile& sp, uint16_t& rawOut, uint32_t timeoutMs);
bool asciiSetRfGainRaw(const RadioProfile& sp, uint16_t raw);
bool asciiQueryProc(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiQueryProcLevel(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs);
bool asciiQueryMicGain(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs);
bool asciiQueryVox(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool asciiQueryVoxGain(const RadioProfile& sp, uint8_t& levelOut, uint32_t timeoutMs);
bool asciiQueryVoxDelayMs(const RadioProfile& sp, uint16_t& msOut, uint32_t timeoutMs);
// The writes of the above, each read back: caps.setProc, setMicGain, setVox. The VOX delay goes
// to the radio's step nearest ms. Not yet tested on a radio.
bool asciiSetProc(const RadioProfile& sp, bool on);
bool asciiSetProcLevel(const RadioProfile& sp, uint8_t level);
bool asciiSetMicGain(const RadioProfile& sp, uint8_t level);
bool asciiSetVox(const RadioProfile& sp, bool on);
bool asciiSetVoxGain(const RadioProfile& sp, uint8_t level);
bool asciiSetVoxDelayMs(const RadioProfile& sp, uint16_t ms);
// The receive filter settings by settings.rxFilter (caps.getIfShift ... setRxCut,
// protocol_ops_ascii_filter.cpp): the Yaesu newcat radios and the TS-480's cuts. The mode group is
// the one the width and the cuts are read in (asciiQueryFilterModeGroup); the other levels ignore
// it. A level set takes a value the radio has (rx_filter_codec.h), and every set is read back.
// A level read is Unknown when the radio answers with a code its scale does not have.
bool asciiQueryFilterModeGroup(const RadioProfile& sp, FilterModeGroup& out, uint32_t timeoutMs);
RxFilterRead asciiQueryRxFilterLevel(const RadioProfile& sp, RxFilterLevel level, FilterModeGroup group,
                                     int16_t& valueOut, uint32_t timeoutMs);
bool asciiSetRxFilterLevel(const RadioProfile& sp, RxFilterLevel level, FilterModeGroup group, int16_t value);
bool asciiQueryRxFilterSwitch(const RadioProfile& sp, RxFilterSwitch sw, bool& onOut, uint32_t timeoutMs);
bool asciiSetRxFilterSwitch(const RadioProfile& sp, RxFilterSwitch sw, bool on);
bool asciiQueryActiveVfoA(const RadioProfile& sp, bool& vfoAOut, uint32_t timeoutMs);
bool asciiSelectVfoA(const RadioProfile& sp);
bool asciiSelectVfoB(const RadioProfile& sp);
// VFO A = B (commands->vfoCopyCmd: on a Yaesu A to B) and the two swapped (vfoSwapCmd): caps.copyVfo,
// swapVfo; both VFOs are read back.
bool asciiCopyVfo(const RadioProfile& sp);
bool asciiSwapVfo(const RadioProfile& sp);
// The band by settings.band (radio_band_codec.h), then the frequency read until it is on it. A Kenwood
// steps there band by band.
bool asciiSelectBand(const RadioProfile& sp, uint8_t band);
// The frequency asciiSelectBand changes: that of the VFO in use.
bool asciiQueryBandFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs);
// The Yaesu roofing filter in Hz (settings.roofingHz) and antenna 1..settings.antennas; read back.
bool yaesuQueryRoofing(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs);
bool yaesuSetRoofing(const RadioProfile& sp, uint16_t hz);
bool yaesuQueryAntenna(const RadioProfile& sp, uint8_t& numberOut, uint32_t timeoutMs);
bool yaesuSetAntenna(const RadioProfile& sp, uint8_t number);
// The value of a menu item (EX) as the radio writes it. Items yaesuMenuAccess (yaesu_menu_codec.h) does
// not let through are not sent. valueOut holds kYaesuMenuValueMaxChars and the end.
bool yaesuQueryMenuItem(const RadioProfile& sp, const char* item, char* valueOut, size_t size, uint32_t timeoutMs);
// Sends value as it is; true when the radio reads it back.
bool yaesuSetMenuItem(const RadioProfile& sp, const char* item, const char* value);
// The Yaesu clarifier and the Elecraft RIT (caps.getRit, setRit), its offset -9999..9999 Hz; the radio
// may round it to its 10 Hz steps. Setting the offset leaves RIT on or off as it was.
bool yaesuQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool yaesuSetRitEnabled(const RadioProfile& sp, bool on);
bool yaesuQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs);
bool yaesuSetRitOffsetHz(const RadioProfile& sp, int32_t hz);
bool elecraftQueryRitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool elecraftSetRitEnabled(const RadioProfile& sp, bool on);
bool elecraftQueryRitOffsetHz(const RadioProfile& sp, int32_t& hzOut, uint32_t timeoutMs);
bool elecraftSetRitOffsetHz(const RadioProfile& sp, int32_t hz);
bool elecraftQueryXitEnabled(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs);
bool elecraftSetXitEnabled(const RadioProfile& sp, bool on);
bool elecraftQueryRxTxStatus(const RadioProfile& sp, bool& txOut, uint32_t timeoutMs);
bool elecraftQueryTxFrequency(const RadioProfile& sp, uint64_t& hzOut, uint32_t timeoutMs);
bool asciiQueryVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t& hzOut, uint32_t timeoutMs);
bool asciiSetVfoFrequency(const RadioProfile& sp, bool targetVfoA, uint64_t hz);

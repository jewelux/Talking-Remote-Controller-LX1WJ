#pragma once

// How CAT radios encode setting values: CI-V levels and other level scales, the RF gain, RF power,
// the ASCII VOX delay, the TS-480 processor levels, AGC, the preamp and attenuator, and the ASCII
// lock reply. No Arduino.h, so the host tests (tests/cat) can build it.

#include <stddef.h>
#include <stdint.h>

#include "ft8x7_eeprom_map.h"
#include "radio_setting_types.h"

// A level the radio takes as rawMin..rawMax, shown as 0..100 % of that range.
struct LevelScale {
  uint16_t rawMin;
  uint16_t rawMax;
};

// raw as a percent of scale, rounded: below rawMin 0, at or above rawMax 100.
uint8_t levelScaleToPercent(LevelScale scale, uint16_t raw);
// percent (clamped to 0..100) as the nearest raw value of scale.
uint16_t levelScaleFromPercent(LevelScale scale, int percent);
// The raw value deltaPercent from raw, kept within scale; raw itself for 0. A step of a coarse
// scale that would land on raw again moves one raw value instead, so a step never sticks (FT-891
// 0..30 in 5 % steps).
uint16_t levelScaleStep(LevelScale scale, uint16_t raw, int deltaPercent);

// A CI-V 0x14 level (0..255) as 0..100 %, and back: the LevelScale conversions on 0..255.
uint8_t levelRawToPercent(uint16_t raw);
uint16_t levelPercentToRaw(int percent);

// The RF gain's raw range on a radio of encoding; false for None.
bool rfGainScaleFor(RfGainEncoding encoding, LevelScale& out);
// The ASCII command that reads the RF gain ("RG0;" Yaesu, "RG;" Kenwood and Elecraft) and the
// prefix of its reply ("RG0", "RG"); nullptr for None and Civ.
const char* rfGainReadCommand(RfGainEncoding encoding);
const char* rfGainReplyPrefix(RfGainEncoding encoding);
// The raw RF gain of a reply, given what follows its prefix: three digits (the ';' may be left
// out) within the scale. False on anything else (a KX2 below 190 too) and for None and Civ.
bool rfGainDecode(RfGainEncoding encoding, const char* digits, uint16_t& rawOut);
// The command that sets raw ("RG0nnn;", "RGnnn;"), into out; false outside the scale.
bool rfGainEncode(RfGainEncoding encoding, uint16_t raw, char* out, size_t size);

// A CI-V RF power level (0..255) as tenths of a watt on a radio of maxWatts (0 counts as 100), so
// a QRP radio keeps its fractions; and watts back to the level.
uint16_t rfPowerRawToTenths(uint16_t raw, uint16_t maxWatts);
uint16_t rfPowerWattsToRaw(int watts, uint16_t maxWatts);

// Yaesu ASCII (newcat) VD answers a step, not ms: 00..05 = 30, 50, 100, 150, 200, 250 ms, then
// 06..33 = 300..3000 ms in 100 ms steps (Hamlib maps it so on the FTDX10, FTDX101 and FT-710).
inline constexpr uint8_t kYaesuAsciiVoxDelaySteps = 34;
uint16_t yaesuAsciiVoxDelayStepMs(uint8_t step);
// The step nearest ms; the lower one on a tie.
uint8_t yaesuAsciiVoxDelayNearestStep(uint16_t ms);
// The ms of the step nearest ms, moved by steps and kept within the table.
uint16_t yaesuAsciiVoxDelayStepBy(uint16_t ms, int steps);

// A VOX delay sent in ms (VDnnnn, FT-891 and TS-480): ms rounded to the nearest multiple of
// stepMs and kept within minMs..maxMs.
uint16_t asciiVoxDelayMsRound(uint16_t ms, uint16_t minMs, uint16_t maxMs, uint16_t stepMs);
// ms moved by steps of stepMs, at least 100 ms each, then rounded and kept as above.
uint16_t asciiVoxDelayMsStepBy(uint16_t ms, int steps, uint16_t minMs, uint16_t maxMs, uint16_t stepMs);

// The TS-480 PL reply after "PL": the processor input level, then its output level, three digits
// and 0..100 each. False on anything else.
bool kenwoodProcLevelsDecode(const char* digits, uint8_t& inputOut, uint8_t& outputOut);

// The FT-8x7's AGC (its EEPROM menu) as an AgcMode, and back; the FT-8x7 has no MID.
AgcMode ft8x7AgcToMode(YaesuAgc agc);
bool ft8x7AgcFromMode(AgcMode mode, YaesuAgc& out);

// Icom 16 12: 01 fast, 02 mid, 03 slow. Hamlib turns AGC off through the time constant
// instead, so OFF is not offered.
bool civAgcDecode(uint8_t raw, AgcMode& out);
bool civAgcEncode(AgcMode mode, uint8_t& rawOut);

// The GT command that reads AGC ("GT0;" on the Yaesus, "GT;" on the others), or nullptr.
const char* asciiAgcReadCommand(AgcEncoding encoding);
// The AGC of a GT reply, given what follows "GT" ("0n;" Yaesu, "nnn;" Kenwood and Elecraft; the
// ';' may be left out). False on anything else.
bool asciiAgcDecode(AgcEncoding encoding, const char* digits, AgcMode& out);
// The GT command that sets mode, into out; false where the radio has no such speed.
bool asciiAgcEncode(AgcEncoding encoding, AgcMode mode, char* out, size_t size);

// Icom 16 02: the preamp level, 00 off, 01 P.AMP1, 02 P.AMP2; false above levels.
bool civPreampDecode(uint8_t raw, uint8_t levels, uint8_t& levelOut);
// Icom 11: the attenuator in dB as two BCD digits, 00 off. False on a byte that is not BCD.
bool civAttDecode(uint8_t raw, uint8_t& dbOut);
// db (0..99) as that byte.
uint8_t civAttEncode(uint8_t db);

// The PA and RA commands that read the preamp and the attenuator, or nullptr.
const char* asciiPreampReadCommand(FrontEndEncoding encoding);
const char* asciiAttReadCommand(FrontEndEncoding encoding);
// The preamp level of a PA reply, given what follows "PA" (the ';' may be left out), 0..levels.
// False on anything else.
bool asciiPreampDecode(FrontEndEncoding encoding, uint8_t levels, const char* digits, uint8_t& levelOut);
// The PA command that sets level (0..levels), into out.
bool asciiPreampEncode(FrontEndEncoding encoding, uint8_t levels, uint8_t level, char* out, size_t size);
// The attenuator step of an RA reply, given what follows "RA", 0..levels.
bool asciiAttDecode(FrontEndEncoding encoding, uint8_t levels, const char* digits, uint8_t& stepOut);
// The RA command that sets step (0..levels), into out.
bool asciiAttEncode(FrontEndEncoding encoding, uint8_t levels, uint8_t step, char* out, size_t size);

// The attenuator step after the one at db (attDb as in SettingEncodings): off goes to step 1, the
// last step to off (0). A db between steps, which a radio's own keys may set, goes to the next
// step above it.
uint8_t attNextStep(const uint8_t* attDb, uint8_t levels, bool on, uint8_t db);
// The step of attDb that is db dB, from 1; 0 where none is.
uint8_t attStepOfDb(const uint8_t* attDb, uint8_t levels, uint8_t db);

// The RF power of a PC reply in tenths of a watt, given what follows "PC": nnn watts, or the
// Elecraft K22 nnnx, x 0 for tenths and 1 for watts (the ';' may be left out). False on anything
// else.
bool asciiRfPowerDecode(const char* digits, uint16_t& tenthsOut);
// "PCnnn;" for watts (0..999), into out.
bool asciiRfPowerEncode(uint16_t watts, char* out, size_t size);

// IC-7760 16 32, the APF: 00 off, 01 wide, 02 mid, 03 narrow; the code is the ApfWidth's value.
bool civApfWidthDecode(uint8_t raw, ApfWidth& out);
// Icom 16 47: 00 off, 01 semi, 02 full break-in. Encode takes OFF, SEMI and FULL.
bool civBreakInDecode(uint8_t raw, BreakInMode& out);
bool civBreakInEncode(BreakInMode mode, uint8_t& rawOut);
// One digit, 0 off or 1 on, then the end or ';' (Yaesu BI and KR, after the two letters).
bool asciiOnOffDigitDecode(const char* digits, bool& onOut);

// The clarifier in a whole Yaesu IF reply, 28 characters: "IF", the memory channel (3), VFO A (9), the
// offset (a sign and 4 digits), RX clarifier on, TX clarifier on, and 6 more (the FTDX10, FTDX101 and
// FT-891 CAT manuals, Hamlib newcat).
struct YaesuClarifier {
  int16_t hz = 0;
  bool rxOn = false;
};
bool yaesuClarifierDecode(const char* reply, YaesuClarifier& out);

// The Elecraft RO after its two letters: a sign, + - or a space for +, and 4 digits.
bool elecraftRitOffsetDecode(const char* text, int16_t& hzOut);

// The Yaesu speech processor's PR0 digit: 0 off and 1 on, or with oneIsOff (the FTDX10 and FTDX101) 1
// off and 2 on. Without it 2 reads as on too: it can only mean that.
bool yaesuProcDecode(bool oneIsOff, char digit, bool& onOut);

// Icom 14 09: 0..255 = 300..900 Hz, linear; the radio keeps 5 Hz steps, so the Hz is rounded
// to 5. The raw value of hz, kept within 300..900.
uint16_t civCwPitchRawToHz(uint16_t raw);
uint16_t civCwPitchHzToRaw(uint16_t hz);
// Icom 14 0C, the keyer speed: 0..255 = 6..48 WPM, linear. The radio goes to a speed up to 5 raw
// below its linear value (Hamlib's cw_lookup table, which decode gives at every point). Encode
// keeps the WPM within the range.
inline constexpr uint16_t kCivCwSpeedMinWpm = 6;
inline constexpr uint16_t kCivCwSpeedMaxWpm = 48;
uint16_t civCwSpeedRawToWpm(uint16_t raw);
uint16_t civCwSpeedWpmToRaw(uint16_t wpm);
// Icom 14 0F, the break-in delay: 0..255 = 2.0..13.0 dots (every Icom CI-V guide), linear between
// them as Icom's other 0..255 levels; Hamlib sends the raw value. In tenths of a dot, each of which
// has a raw value of its own, so a tenth set reads back as itself. Encode keeps it within the range.
inline constexpr uint16_t kCivBreakInDelayMinTenths = 20;
inline constexpr uint16_t kCivBreakInDelayMaxTenths = 130;
uint16_t civBreakInDelayRawToTenths(uint16_t raw);
uint16_t civBreakInDelayTenthsToRaw(uint16_t tenths);
// Yaesu KP: 00..75 = 300..1050 Hz in 10 Hz steps. Decode takes the two digits after "KP"; encode
// the nearest step, kept within the range.
bool yaesuKpDecode(const char* digits, uint16_t& hzOut);
bool yaesuKpEncode(uint16_t hz, char* out, size_t size);
// TS-480 menu 34, the CW pitch (RX pitch and TX sidetone): EX0340000 then 00..12 = 400..1000 Hz in
// 50 Hz steps (the PC command reference's menu table, Hamlib ts480.c). The reference says the menu
// sends one digit, Hamlib two, and thirteen values need two: decode takes one or two digits after
// "EX0340000" and says how many in digitsOut; encode writes digits of them, or two where one does
// not hold the value. False off the 50 Hz steps or outside the range.
inline constexpr uint16_t kTs480CwPitchMinHz = 400;
inline constexpr uint16_t kTs480CwPitchMaxHz = 1000;
inline constexpr uint16_t kTs480CwPitchStepHz = 50;
bool ts480CwPitchDecode(const char* digits, uint16_t& hzOut, uint8_t& digitsOut);
bool ts480CwPitchEncode(uint16_t hz, uint8_t digits, char* out, size_t size);
// The value of a reply of exactly n digits after its letters (the ';' may be left out).
bool asciiDigitsDecode(const char* digits, size_t n, uint16_t& valueOut);

// A Yaesu RM reply after "RMn": the meter, three digits 0..255, which the FTDX10 and FTDX101
// follow with three more (a second meter, or 000).
bool yaesuMeterDecode(const char* digits, uint16_t& rawOut);

// Yaesu newcat TX answer digit (the FTDX10 CAT manual): 0 receive, 1 CAT TX on, 2 radio TX
// on. True when the digit is one of these; txOut is true for 1 and 2.
bool yaesuTxStateDecode(const char* digits, bool& txOut);

// Yaesu newcat MD answer codes HamTRC reads but never sets (the FTDX10, FTDX101 and FT-891
// CAT manuals): A DATA-FM, B FM-N, C DATA-U, D AM-N, E PSK, F DATA-FM-N. Gives the internal
// mode they are announced as: FM-N as FM, AM-N as AM, the data modes as DIGI.
bool yaesuNewcatReadOnlyMode(const char* code, uint8_t& modeOut);
// raw of fullScale as 0..100 %, rounded; above fullScale is 100.
uint8_t meterPercent(uint16_t raw, uint16_t fullScale);

// Icom 1B 00 / 01: a tone in tenths of a Hz as three BCD bytes, 88.5 Hz = 00 08 85. Decode is
// false unless the first byte is 00.
void civToneEncode(uint16_t tenths, uint8_t out[3]);
bool civToneDecode(const uint8_t* bcd, uint16_t& tenthsOut);

// An ASCII lock reply after its letters: on when any digit is not one of offDigits ("0", or "04"
// on the FTDX101; the Kenwoods answer two digits for two locks). False on anything but digits (the
// ';' may be left out).
bool asciiLockDecode(const char* digits, const char* offDigits, bool& onOut);

// What the RF/SQL knob can do, by the radio's own code: Icom 1A 05 00 Auto, 01 SQL, 02 RF+SQL; Yaesu
// EX RF/SQL VR 0 RF, 1 SQL. rfSqlKnobAt and rfSqlKnobCode are false for what the radio does not have.
uint8_t rfSqlKnobCount(bool icom);
bool rfSqlKnobAt(bool icom, uint8_t code, RfSqlKnob& out);
bool rfSqlKnobCode(bool icom, RfSqlKnob knob, uint8_t& codeOut);

// Kenwood TN and CN: the tone number of tenths in table (radio_setting_types.h), and back. TN's
// 1750 Hz burst (TS-2000 39, TS-480 42) is not a CTCSS tone and is left out. False for a tone the
// radio does not have, or table None.
bool kenwoodCtcssToneNumber(KenwoodToneTable table, uint16_t tenths, uint8_t& numberOut);
bool kenwoodCtcssToneAt(KenwoodToneTable table, uint8_t number, uint16_t& tenthsOut);
// The next tone of table from tenths, up (dir > 0) or down, kept at the ends; tenths itself need
// not be one of them. tenths for table None.
uint16_t kenwoodCtcssToneStep(KenwoodToneTable table, uint16_t tenths, int8_t dir);

#pragma once

// What a radio is: the types of the built-in profile table (radio_profile_table.cpp).
// No Arduino.h, so the host tests can build the table.

#include <stddef.h>
#include <stdint.h>

#include "radio_setting_types.h"
#include "meter_scale.h"

enum ProtocolType : uint8_t {
  PROTO_CIV = 0,
  PROTO_KENWOOD_ASCII = 1,
  PROTO_ELECRAFT_ASCII = 2,
  PROTO_YAESU_FT8X7 = 3,
  PROTO_YAESU_FTDX_ASCII = 4,
  PROTO_YAESU_FT847 = 5  // 5-byte CAT like the FT-8x7, but its own opcodes (protocol_ft847.*)
};

// The ASCII CAT protocols (protocol_ops_ascii.h): Kenwood, Elecraft and the Yaesu FTDX family.
constexpr bool isAsciiProtocol(ProtocolType protocol) {
  return protocol == PROTO_KENWOOD_ASCII || protocol == PROTO_ELECRAFT_ASCII || protocol == PROTO_YAESU_FTDX_ASCII;
}

// Only bool members, all off unless a profile sets them: EXPERIMENTAL ON sets
// them all through a bool array (radio_catalog.cpp).
struct RadioCapabilities {
  bool getFreq = false;
  bool setFreq = false;
  bool getMode = false;
  bool setMode = false;
  bool getSmeter = false;
  bool getPower = false;
  bool getRfPower = false;
  bool setRfPower = false;
  bool getSwr = false;
  bool getAlc = false;  // the ALC meter while transmitting (Icom 15 13, Yaesu RM4)
  bool getComp = false;  // the speech compression meter while transmitting (Icom 15 14)
  // The width SSB is transmitted with (Icom 16 58).
  bool getTxBandwidth = false;
  bool setTxBandwidth = false;
  bool getRxTx = false;
  bool getTxFreq = false;
  bool getNr = false;
  bool setNr = false;
  bool getNrLevel = false;
  bool setNrLevel = false;
  bool getNb = false;
  bool setNb = false;
  bool getNbLevel = false;
  bool setNbLevel = false;
  bool getNotch = false;
  bool setNotch = false;
  bool getNotchWidth = false;
  bool setNotchWidth = false;
  // Icom 16 41, the ASCII radios' commands->autoNotchGet (not the manual notch above).
  bool getAutoNotch = false;
  bool setAutoNotch = false;
  // The TS-2000's auto beat cancel (BC1), apart from its auto notch (NT). Its manual one (BC2) is
  // getNotch.
  bool getAutoBeatCancel = false;
  bool setAutoBeatCancel = false;
  // CAT tone squelch (CTCSS encode, or encode and decode), its tone, and the repeater shift. The
  // FT-8x7 has its own (radio_features_tone.cpp, Bank 6) and leaves these off.
  bool getTone = false;
  bool setTone = false;
  bool getCtcss = false;
  bool setCtcss = false;
  // The DCS code, and with set also DCS on (encode and decode): the TS-2000. The FT-891 reads a DCS
  // that is on with getTone alone.
  bool getDcs = false;
  bool setDcs = false;
  bool getRptShift = false;
  bool setRptShift = false;
  // Tone decode only (RX only: the squelch waits for the tone, none is sent), on the FT-8x7 and
  // the CAT radios alike. Off where CAT can set it but the radio does not squelch on it (FT-897,
  // tested 2026-10-29); no profile sets it yet.
  bool setToneDecodeOnly = false;
  bool getPbtInner = false;
  bool setPbtInner = false;
  bool getPbtOuter = false;
  bool setPbtOuter = false;
  bool getFilterShape = false;
  bool setFilterShape = false;
  bool getFilterWidth = false;
  bool setFilterWidth = false;
  bool getDialLock = false;
  bool setDialLock = false;
  // The panel lock: the keys and controls too, not only the dial.
  bool getPanelLock = false;
  bool setPanelLock = false;
  // The TS-480's tuning control lock, apart from its frequency lock (LOCK has both).
  bool getTuningLock = false;
  // The Kenwood fine tuning (FS).
  bool getFineTuning = false;
  bool setFineTuning = false;
  // The TS-2000's satellite mode, and which of its two receivers transmits and has the controls.
  bool getSatellite = false;
  // The KX2's display, the text it decodes, and the center frequency of its passband.
  bool getDisplay = false;
  bool getDecodedText = false;
  bool getIfCenter = false;
  bool setIfCenter = false;
  bool getMonitor = false;
  bool setMonitor = false;
  bool getMonitorLevel = false;
  bool setMonitorLevel = false;
  // The CW sidetone level over CAT. The FT-8x7 has its own, in its EEPROM.
  bool getSidetone = false;
  bool setSidetone = false;
  bool getTransceive = false;
  bool setTransceive = false;
  bool getTuner = false;
  bool setTuner = false;
  bool startTune = false;
  bool getVfo = false;
  bool setVfo = false;
  bool getVfoMode = false;
  bool setVfoMode = false;
  bool getSplit = false;
  bool setSplit = false;
  bool getRit = false;
  bool setRit = false;
  // The transmit offset; it shares its Hz with RIT.
  bool getXit = false;
  bool setXit = false;
  bool getBandStack = false;
  // VFO A = B, and the two swapped, as the radio's own keys do them.
  bool copyVfo = false;
  bool swapVfo = false;
  // AGC. The FT-8x7 reads it from its EEPROM and writes it there under setRadioMenu.
  bool getAgc = false;
  bool setAgc = false;
  // The RX attenuator. The FT-857/897 reads it from its EEPROM, read only.
  bool getAtt = false;
  bool setAtt = false;
  bool getPreamp = false;
  bool setPreamp = false;
  // The RF gain over CAT, sent as settings.rfGain says.
  bool getRfGain = false;
  bool setRfGain = false;
  // What the RF/SQL knob does, over CAT (RfSqlKnob). The FT-8x7 has its own, in its EEPROM.
  bool getRfSqlKnob = false;
  bool setRfSqlKnob = false;
  // CW break-in and the electronic keyer. The FT-8x7 reads them from its EEPROM and writes them
  // there under setRadioMenu.
  bool getBreakIn = false;
  bool setBreakIn = false;
  bool getKeyer = false;
  bool setKeyer = false;
  // The CW keyer speed, pitch and break-in delay. The FT-8x7 reads them from its EEPROM and
  // writes them there under setRadioMenu.
  bool getCwSpeed = false;
  bool setCwSpeed = false;
  bool getCwPitch = false;
  bool setCwPitch = false;
  bool getCwDelay = false;
  bool setCwDelay = false;
  // Speech processor and its level, mic gain, VOX with its gain and delay. The FT-8x7 writes
  // them to the EEPROM under setRadioMenu instead.
  bool getProc = false;
  bool setProc = false;
  bool getMicGain = false;
  bool setMicGain = false;
  bool getVox = false;
  bool setVox = false;
  // The receive filter settings over CAT, sent as settings.rxFilter says (rx_filter_codec.h):
  // the IF shift, the width in Hz, narrow, the manual notch frequency, contour on/off and its
  // frequency, APF on/off and its frequency, and the low and high cut with their slopes. The
  // FT-857/897 keeps its own cuts and narrow (Ft8x7Setting) and leaves these off.
  bool getIfShift = false;
  bool setIfShift = false;
  bool getRxWidth = false;
  bool setRxWidth = false;
  bool getNarrow = false;
  bool setNarrow = false;
  bool getNotchFreq = false;
  bool setNotchFreq = false;
  bool getContour = false;
  bool setContour = false;
  bool getApf = false;
  bool setApf = false;
  // The IC-7760's APF, off or one of three widths in one setting (ApfWidth), not getApf's on/off.
  bool getApfWidth = false;
  bool setApfWidth = false;
  bool getRxCut = false;
  bool setRxCut = false;
  // FT-8x7: the settings written to the EEPROM: the menu item and soft key row, AGC, the mic
  // gain, VOX with its gain and delay, BK and KYR, on the FT-817/818 the antenna jack, and on the
  // FT-857/897 DBF, low cut and high cut, PROC and its level and the mic EQ. No profile sets it:
  // only EXPERIMENTAL ON.
  bool setRadioMenu = false;
};

// The cap that reads (set false) or sets (set true) a receive filter level or switch.
constexpr bool rxFilterLevelCap(const RadioCapabilities& caps, RxFilterLevel level, bool set) {
  switch (level) {
    case RxFilterLevel::IfShift: return set ? caps.setIfShift : caps.getIfShift;
    case RxFilterLevel::Width: return set ? caps.setRxWidth : caps.getRxWidth;
    case RxFilterLevel::NotchFreq: return set ? caps.setNotchFreq : caps.getNotchFreq;
    case RxFilterLevel::ContourFreq: return set ? caps.setContour : caps.getContour;
    case RxFilterLevel::ApfFreq: return set ? caps.setApf : caps.getApf;
    case RxFilterLevel::LowCut:
    case RxFilterLevel::HighCut:
    case RxFilterLevel::LowCutSlope:
    case RxFilterLevel::HighCutSlope: return set ? caps.setRxCut : caps.getRxCut;
  }
  return false;
}

constexpr bool rxFilterSwitchCap(const RadioCapabilities& caps, RxFilterSwitch sw, bool set) {
  switch (sw) {
    case RxFilterSwitch::Narrow: return set ? caps.setNarrow : caps.getNarrow;
    case RxFilterSwitch::Contour: return set ? caps.setContour : caps.getContour;
    case RxFilterSwitch::Apf: return set ? caps.setApf : caps.getApf;
  }
  return false;
}

// The controller's serial connector the radio is wired to. Its UART, pins and
// line inversion are in transport_serial.cpp.
enum class RadioPort : uint8_t {
  CivJack,  // Icom CI-V jack
  Rs232,    // RS-232 level shifter
  CatTtl,   // TTL CAT header
};

// The baud rates the radio's CAT or CI-V port can be set to.
struct BaudRates {
  const uint32_t* rates = nullptr;
  uint8_t count = 0;

  constexpr BaudRates() = default;
  template <size_t N>
  constexpr BaudRates(const uint32_t (&list)[N]) : rates(list), count((uint8_t)N) {}

  constexpr bool contains(uint32_t baud) const {
    for (uint8_t i = 0; i < count; ++i) {
      if (rates[i] == baud) return true;
    }
    return false;
  }
};

// How the radio is connected out of the box. The user can pick another baud
// from bauds and, on CI-V, another address; radio_prefs saves them per slot.
struct LinkDefaults {
  RadioPort port = RadioPort::Rs232;
  uint32_t baud = 0;
  BaudRates bauds{};
  uint8_t civAddr = 0;  // CI-V radios only
};

// Spoken before the profile's voice digits.
enum class VoiceVendor : uint8_t { Icom, Yaesu, Kenwood, Elecraft, Xiegu };

// The radio, where code has a path for that model alone. Every other radio is
// Generic, and its profile says all there is to know about it.
enum class RadioModel : uint8_t {
  Generic,
  Ic7300,  // CI-V menu addresses (VOX delay)
  Ic705,
  Ic7760,  // CI-V main/sub receiver selection
  Ic7100,  // CI-V menu addresses (VOX delay, transceive)
  Ic7110,  // CI-V menu addresses (VOX delay, transceive)
  Ts480,   // two-level NR
  Ts2000,  // two-level NR, as the TS-480
  Ft817,   // FT-8x7 EEPROM map, VFO tracking and keypad layout
  Ft818,
  Ft857,   // FT-857 and FT-897
  Ftdx10,  // FTDX10 keypad layout and hidden commands
};

// The commands of an ASCII CAT radio (Kenwood, Elecraft, Yaesu FTDX), and the
// prefixes of their replies. An empty string is a command the radio lacks.
struct AsciiCommandSet {
  const char* freqGet = "";
  const char* freqSetFormat = "";
  const char* modeGet = "";
  const char* modeSetFormat = "";
  const char* vfoAGet = "";
  const char* vfoASetFormat = "";
  const char* vfoBGet = "";
  const char* vfoBSetFormat = "";
  const char* ifGet = "";
  const char* idGet = "";
  const char* omGet = "";
  const char* smeterGet = "";
  const char* powerGet = "";
  const char* swrGet = "";
  const char* nrGet = "";
  const char* nrOnCmd = "";
  const char* nrOffCmd = "";
  const char* nbGet = "";
  const char* nbOnCmd = "";
  const char* nbOffCmd = "";
  const char* powerStateGet = "";
  const char* powerStateOnCmd = "";
  const char* powerStateOffCmd = "";
  const char* tunerGet = "";
  const char* tunerOnCmd = "";
  const char* tunerOffCmd = "";
  const char* tuneStartCmd = "";
  const char* splitGet = "";
  const char* splitOnCmd = "";
  const char* splitOffCmd = "";
  const char* vfoGet = "";
  const char* vfoACmd = "";
  const char* vfoBCmd = "";
  const char* vfoSwapCmd = "";
  const char* vfoCopyCmd = "";
  // A Yaesu's clarifier (RIT) on and off.
  const char* ritOnCmd = "";
  const char* ritOffCmd = "";
  const char* notchGet = "";
  const char* notchOnCmd = "";
  const char* notchOffCmd = "";
  const char* autoNotchGet = "";
  const char* autoNotchOnCmd = "";
  // The second auto notch, where the radio has two: autoNotchOnCmd is then the first.
  const char* autoNotchOn2Cmd = "";
  const char* autoNotchOffCmd = "";
  const char* lockGet = "";
  const char* lockOnCmd = "";
  const char* lockOffCmd = "";
  // The first reply digits that mean unlocked. The FTDX101 locks main and sub apart: LK7 locks
  // both, LK4 unlocks both, and a read of 0 or 4 is unlocked (Hamlib newcat).
  const char* lockOffDigits = "0";
  // The EX menu item of the RF/SQL knob, as its read command without the ';' and as the start of its
  // reply: 0 RF gain, 1 squelch.
  const char* rfSqlKnobMenu = "";
  const char* freqReplyPrefix = "";
  const char* modeReplyPrefix = "";
  const char* ifReplyPrefix = "";
  const char* idReplyPrefix = "";
  const char* omReplyPrefix = "";
  const char* smeterReplyPrefix = "";
  const char* powerReplyPrefix = "";
  const char* swrReplyPrefix = "";
  const char* nrReplyPrefix = "";
  const char* nbReplyPrefix = "";
  const char* powerStateReplyPrefix = "";
  const char* tunerReplyPrefix = "";
  const char* splitReplyPrefix = "";
  const char* vfoReplyPrefix = "";
  const char* notchReplyPrefix = "";
  const char* autoNotchReplyPrefix = "";
  const char* lockReplyPrefix = "";
};

// The radio's code for each mode (ASCII and FT-8x7 radios). An empty string is
// a mode the radio lacks: it is left out of mode select and MODE LIST.
struct ModeCodes {
  const char* lsb = "";
  const char* usb = "";
  const char* am = "";
  const char* cw = "";
  const char* rtty = "";
  const char* fm = "";
  const char* cwr = "";
  const char* rttyR = "";
  const char* digi = "";
  const char* pkt = "";
  // Read only: a radio in WFM is reported, but HamTRC never sets it (on the FT-817
  // WFM outside FM broadcast stopped CAT until a power cycle).
  const char* wfm = "";
};

// FT-8x7 Bank 6 presets: repeater offsets, and the tone and DCS code offered
// before one has been set.
struct Ft8x7Bank6Profile {
  uint32_t repeaterOffsetsHz[2] = {600000UL, 7600000UL};
  uint16_t ctcssDefaultTenths = 885;
  uint16_t dcsDefaultCode = 23;
};

// How an ASCII radio's VD sets the VOX delay.
enum class VoxDelayEncoding : uint8_t {
  None,        // no VD that two sources agree on: VOXDELAY is not available
  YaesuSteps,  // VD00..33, the step table in cat_setting_codec.h (FTDX10)
  Ms4,         // VDnnnn in ms, in voxDelayStepMs steps (FT-891, TS-480)
};

// How an ASCII radio sets the CW pitch.
enum class CwPitchEncoding : uint8_t {
  None,        // no pitch command that two sources agree on
  YaesuKp,     // KP00..75 = 300..1050 Hz (FTDX10, FTDX101, FT-891)
  Ts480Menu34, // EX0340000, 00..12 = 400..1000 Hz (TS-480)
};

// The setting values that differ between models. CI-V keeps the rest in code (civVoxDelayAddr),
// the FT-8x7 in its EEPROM map.
struct SettingEncodings {
  VoxDelayEncoding voxDelay = VoxDelayEncoding::None;
  uint16_t voxDelayMinMs = 0;
  uint16_t voxDelayMaxMs = 0;
  uint16_t voxDelayStepMs = 0;  // Ms4: the radio's resolution
  uint8_t voxGainMax = 100;     // VG 0..voxGainMax; 0 none
  uint8_t micGainMax = 100;     // the highest mic gain HamTRC sets
  uint8_t procLevelMax = 100;   // the highest speech processor level
  bool procSwitch = true;       // the processor can be switched, not only its level (caps.getProc)
  AgcEncoding agc = AgcEncoding::None;
  // The preamp's levels (0 none, 1 on, 2 P.AMP1/AMP1 and P.AMP2/AMP2) and the attenuator's
  // steps, attDb[n - 1] dB for step n (0 where only one source gives the dB). frontEnd says how
  // an ASCII radio sends them; CI-V uses 16 02 and 11 (the attenuator in dB).
  FrontEndEncoding frontEnd = FrontEndEncoding::None;
  uint8_t preampLevels = 0;
  uint8_t attLevels = 0;
  uint8_t attDb[3] = {};
  // An Icom's data modes (1A 06): 1 on or off, 3 DATA1..DATA3; 0 none.
  uint8_t dataModes = 0;
  // A Yaesu's roofing filters in Hz, by the RF0 number to set them, 1..5; 0 where it has none.
  uint16_t roofingHz[5] = {};
  // A Yaesu's antenna jacks to choose from (AN0); 0 where it has no choice.
  uint8_t antennas = 0;
  // The RF gain command and its raw range (caps.getRfGain).
  RfGainEncoding rfGain = RfGainEncoding::None;
  // An ASCII radio's RF power, rfPowerMinWatts..the profile's rfPowerMaxWatts. CI-V uses 14 0A.
  RfPowerEncoding rfPower = RfPowerEncoding::None;
  uint8_t rfPowerMinWatts = 0;
  // An ASCII radio's CW: KS in WPM, cwSpeedMinWpm..cwSpeedMaxWpm (0 where none); the pitch as
  // cwPitch says; SD as cwDelay says, cwDelayMinMs..cwDelayMaxMs (YaesuSteps the VD table, Ms4 in
  // cwDelayStepMs steps). CI-V uses 14 0C for the speed and 14 09 for the pitch.
  uint8_t cwSpeedMinWpm = 0;
  uint8_t cwSpeedMaxWpm = 0;
  CwPitchEncoding cwPitch = CwPitchEncoding::None;
  VoxDelayEncoding cwDelay = VoxDelayEncoding::None;
  uint16_t cwDelayMinMs = 0;
  uint16_t cwDelayMaxMs = 0;
  uint16_t cwDelayStepMs = 0;
  // The receive filter commands (caps.getIfShift ... getRxCut).
  RxFilterEncoding rxFilter = RxFilterEncoding::None;
  // The Yaesu speech processor's PR0: 1 off and 2 on, rather than 0 off and 1 on.
  bool procOneIsOff = false;
  // The band change; none on the FT-8x7, whose band only its keys change.
  RadioBandEncoding band = RadioBandEncoding::None;
  // A Kenwood's tone numbers in TN and CN (caps.getCtcss).
  KenwoodToneTable kenwoodTone = KenwoodToneTable::None;
  // A Yaesu CAT radio's menu items (EX).
  YaesuMenu menu = YaesuMenu::None;
};

inline constexpr AsciiCommandSet kNoAsciiCommands{};
inline constexpr ModeCodes kNoModeCodes{};

// One radio in one slot.
struct RadioProfile {
  uint8_t slot = 0;          // the number the user picks it by
  const char* name = "";     // shown and logged
  VoiceVendor vendor = VoiceVendor::Icom;
  const char* voiceDigits = "";  // spoken digit by digit after the vendor
  RadioModel model = RadioModel::Generic;
  ProtocolType protocol = PROTO_CIV;
  LinkDefaults link{};
  RadioCapabilities caps{};
  const AsciiCommandSet* commands = &kNoAsciiCommands;
  const ModeCodes* modes = &kNoModeCodes;
  SettingEncodings settings{};
  uint16_t rfPowerMaxWatts = 100;
  Ft8x7Bank6Profile ft8x7Bank6{};
  // How the raw S-meter answer maps to S units and dB over S9 (meter_scale.h). Empty on
  // radios that use the protocol's own decoder or the generic linear scale.
  MeterScale smeterScale{};
  // How the raw SWR answer maps to the SWR, values SWR x 100 (meter_scale.h). Every radio with
  // caps.getSwr has one (checked at build time).
  MeterScale swrScale{};
  // How the raw COMP answer maps to dB (meter_scale.h). Every radio with caps.getComp has one
  // (checked at build time).
  MeterScale compScale{};
};

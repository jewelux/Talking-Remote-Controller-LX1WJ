// The built-in radio profiles. Each family first defines what its radios share
// (baud rates, capabilities, commands, mode codes), then kProfiles at the end
// lists every radio in slot order.
//
// To add a radio: copy the entry of the closest radio in kProfiles, give it a
// free slot, and change what differs. The checks at the end of this file stop
// the build on a duplicate slot, a default baud the radio does not offer or a
// reserved CI-V address.

#include "radio_profile_table.h"

#include "civ_frame.h"

namespace {

// --- Icom CI-V (and the Xiegu G106, which speaks CI-V) ----------------------

// The rates the CI-V setup offers. The Icom CI-V jack itself goes up to 19200.
constexpr uint32_t kCivBauds[] = {4800, 9600, 19200, 38400, 57600, 115200};

constexpr RadioCapabilities kCivFreqModeCaps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
};

// The IC-706: frequency, mode and the S-meter. Hamlib gives no IC-706 variant the PO or SWR
// meter (15 11, 15 12), and the original and MKII have no levels at all.
constexpr RadioCapabilities kIc706Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true,
};

// The IC-706's S-meter (15 02): Hamlib's IC706IIG_STR_CAL, read off an IC-706MkIIG's own meter by
// W8WWV. The original and the MKII are assumed to have the same; not yet checked on a radio.
constexpr MeterCalPoint kIc706SMeter[] = {
    {45, -60},  {46, -54},  {54, -48}, {64, -42},  {76, -36},  {84, -30},  {94, -24},  {104, -18}, {113, -12},
    {123, -6},  {133, 0},   {144, 10}, {156, 20},  {170, 30},  {181, 40},  {192, 50},  {204, 60},
};

// The IC-7300: everything HamTRC can do over CI-V, checked against its CI-V command table.
constexpr RadioCapabilities kIc7300Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .setRfPower = true,
    .getSwr = true, .getAlc = true, .getRxTx = true, .getTxFreq = true,
    .getNr = true, .setNr = true, .getNrLevel = true, .setNrLevel = true,
    .getNb = true, .setNb = true, .getNbLevel = true, .setNbLevel = true,
    .getNotch = true, .setNotch = true, .getNotchWidth = true, .setNotchWidth = true,
    .getAutoNotch = true, .setAutoNotch = true, .getTone = true, .setTone = true, .getCtcss = true, .setCtcss = true,
    .getPbtInner = true, .setPbtInner = true, .getPbtOuter = true, .setPbtOuter = true,
    .getFilterShape = true, .setFilterShape = true, .getFilterWidth = true, .setFilterWidth = true,
    .getDialLock = true, .setDialLock = true, .getPanelLock = true, .setPanelLock = true,
    .getMonitor = true, .setMonitor = true, .getMonitorLevel = true, .setMonitorLevel = true,
    .getSidetone = true, .setSidetone = true,
    .getTransceive = true, .setTransceive = true,
    .getTuner = true, .setTuner = true, .startTune = true,
    .getVfo = true, .setVfo = true, .getVfoMode = true, .setVfoMode = true,
    .getSplit = true, .setSplit = true, .getRit = true, .setRit = true,
    .getBandStack = true, .getAgc = true, .setAgc = true,
    .getAtt = true, .setAtt = true, .getPreamp = true, .setPreamp = true, .getRfGain = true, .setRfGain = true,
    .getRfSqlKnob = true, .setRfSqlKnob = true,
    .getBreakIn = true, .setBreakIn = true,
    .getCwSpeed = true, .setCwSpeed = true, .getCwPitch = true, .setCwPitch = true,
    .getCwDelay = true, .setCwDelay = true,
    .getProc = true, .setProc = true, .getMicGain = true, .setMicGain = true,
    .getVox = true, .setVox = true, .getRxWidth = true, .setRxWidth = true,
    .getRxCut = true, .setRxCut = true,
};

// 16 02 00..02 and 11 00/20 (the IC-7300 and IC-705 CI-V guides; Hamlib: P.AMP1, P.AMP2 and
// 20 dB). On 144 and 430 MHz the IC-705 has only one preamp, and its attenuator works on HF and
// 50 MHz only: a set the radio refuses reads back as an error. 1A 03 the filter width (the CI-V
// guides; Hamlib gives all three radios x1ax03_supported). 14 02 the RF gain, 0000..0255 (the
// IC-7300, IC-705 and IC-7760 CI-V guides; Hamlib and flrig scale it so). 1A 05 the audio low and
// high cut of each mode (the CI-V guides and manuals; Hamlib has none), protocol_ops_civ.cpp.
constexpr SettingEncodings kIc7300Settings = {.preampLevels = 2, .attLevels = 1, .attDb = {20},
                                              .rfGain = RfGainEncoding::Civ,
                                              .rxFilter = RxFilterEncoding::Icom};

// The IC-705: every IC-7300 command is in the IC-705 CI-V reference guide too, and Hamlib has
// it, but the RF/SQL Control menu, which its guide does not have. 1C 01 drives an external tuner
// (AH-705). It also has the repeater shift (0F 10..12).
constexpr RadioCapabilities kIc705Caps = [] {
  RadioCapabilities caps = kIc7300Caps;
  caps.getRptShift = true;
  caps.setRptShift = true;
  caps.getRfSqlKnob = false;
  caps.setRfSqlKnob = false;
  return caps;
}();

// The IC-7760: as the IC-7300 (its CI-V reference guide), but no transceive: Hamlib has no
// address for it. Main and sub go through 29. It has the APF, 16 32 00 off, 01 wide, 02 mid,
// 03 narrow (its CI-V reference guide).
constexpr RadioCapabilities kIc7760Caps = [] {
  RadioCapabilities caps = kIc7300Caps;
  caps.getTransceive = false;
  caps.setTransceive = false;
  caps.getApfWidth = true;
  caps.setApfWidth = true;
  return caps;
}();

// The IC-7100: as the IC-7300, checked against the CI-V command table of its Advanced
// Instructions (chapter 20). Its table has no 21 (RIT), no 25 and 26 (VFO frequency and mode
// without selecting), and no 1C 03 (TX frequency), so RIT, the VFO reads and TXFREQ are off. The
// band stacking register (1A 01) is in the table, but in the IC-7100's own band codes (2 m and
// 70 cm too): off until checked on a radio. 1C 01 drives an external tuner (AH-4). It has the
// repeater shift (0F 10..12) on 144 and 430 MHz, as the IC-705.
constexpr RadioCapabilities kIc7100Caps = [] {
  RadioCapabilities caps = kIc7300Caps;
  caps.getTxFreq = false;
  caps.getRit = false;
  caps.setRit = false;
  caps.getVfo = false;
  caps.setVfo = false;
  caps.getVfoMode = false;
  caps.setVfoMode = false;
  caps.getBandStack = false;
  caps.getRptShift = true;
  caps.setRptShift = true;
  return caps;
}();

// 16 02 00..02 (P.AMP1, P.AMP2 on HF and 50 MHz; 144 and 430 MHz have one preamp, 01) and
// 11 00/12: the IC-7100's attenuator is 12 dB (its CI-V table; Hamlib has 20, which the radio's
// table does not list). 1A 03 00..49 and 14 02 0000..0255 as on the IC-7300.
constexpr SettingEncodings kIc7100Settings = {.preampLevels = 2, .attLevels = 1, .attDb = {12},
                                              .rfGain = RfGainEncoding::Civ,
                                              .rxFilter = RxFilterEncoding::Icom};

// The IC-7110: its CI-V reference guide (Dec. 2026) has every IC-7300 command, with 21 (RIT),
// 25 and 26 for the main band, and 1C 03. 1C 01 drives its tuner. It has the repeater shift
// (0F 10..12), as the IC-705. The band stacking register (1A 01) uses its own band codes (WFM, Air,
// 144 and 430 too): off until checked on a radio. Its guide has the RF/SQL Control menu, which the
// IC-705's has not.
constexpr RadioCapabilities kIc7110Caps = [] {
  RadioCapabilities caps = kIc705Caps;
  caps.getBandStack = false;
  caps.getRfSqlKnob = true;
  caps.setRfSqlKnob = true;
  return caps;
}();

// 16 02 00..02 (on 144 and 430 MHz only 01), and 11 00/20: 20 dB on HF, 50 and 70 MHz. Its guide
// has 11 10 for 10 dB on 144 and 430 MHz, which HamTRC does not step to yet: there ATT says
// "error". 1A 03 and 14 02 as on the IC-7300.
constexpr SettingEncodings kIc7110Settings = {.preampLevels = 2, .attLevels = 1, .attDb = {20},
                                              .rfGain = RfGainEncoding::Civ,
                                              .rxFilter = RxFilterEncoding::Icom};

// 16 02 00..02, and 11 in dB: Icom's guide has 3..45 in 3 dB steps, Hamlib 6, 12 and 18, so those
// three are set; a read of any other step is reported as it is. 14 02 the RF gain as on the IC-7300;
// its guide lets 29 pick main or sub, but HamTRC sends it as its other 14 levels, for the band
// selected (so does Hamlib).
constexpr SettingEncodings kIc7760Settings = {.preampLevels = 2, .attLevels = 3, .attDb = {6, 12, 18},
                                              .rfGain = RfGainEncoding::Civ,
                                              .rxFilter = RxFilterEncoding::Icom};

// SWR (15 12, 0000..0255): 0 = 1.0, 48 = 1.5, 80 = 2.0, 120 = 3.0 (the IC-7300, IC-705 and
// IC-7760 CI-V guides); 240 = 6.0 is Hamlib's (IC7300_SWR_CAL, IC705_SWR_CAL, IC7760_SWR_CAL).
constexpr MeterCalPoint kIcomSwr[] = {{0, 100}, {48, 150}, {80, 200}, {120, 300}, {240, 600}};

// --- Xiegu X6100 (CI-V over its DEV USB port) ---------------------------------
//
// Sources: the Radioddity Extended Manual for the X6100 v1.1.8 (2024): ch. 14.5 the DEV port, ch. 15
// the CI-V table (table 1 parts 1-5, tables 2-1..2-7), ch. 12 the release notes; and Hamlib
// rigs/icom/xiegu.c (x6100_caps, x6100_priv_caps). The DEV port is a hub with a CM108 sound card
// and a CH342 (1A86:55D2) with two CDC-ACM ports: A (interfaces 0/1) and B (2/3), the CAT port
// ("SERIAL-B"). The CH342 is a real UART bridge, so the line coding must carry 19200, the rate the
// manual gives for CAT. RTS keys CW (release notes 2022-01-25) and DTR may key too: both stay off.
// The CI-V address is A4 (Hamlib; the manual gives none).
//
// Only what the manual's table has, Hamlib agrees with and HamTRC encodes the same way: the X6100
// answers a 14 subcommand it lacks with 0000 instead of an NG, which would read as a real value.
constexpr uint32_t kX6100Bauds[] = {19200};

// Left out:
// - the attenuator: 11 toggles it whatever byte follows, where HamTRC sends 11 00 for off;
// - split: the table has 0F 00/01 but no read, and Hamlib saw the X6100 refuse 0F 01;
// - the TX frequency: no 1C 03;
// - notch and auto notch: 16 41 is the X6100's DNF, a manual notch (its frequency in 14 0D), not
//   Icom's auto notch, and there is no 16 48 or 16 57;
// - PBT (14 07/08), filter width (1A 03 sets nothing) and shape, monitor (16 45), break-in
//   (16 47), the CW pitch (14 09: scale unknown), transceive and VOX delay (1A 05 menus);
// - the PO and ALC meters (15 11/13): 0..255, but the manual gives no scale for them;
// - the band stack (1A 01 in another format), tone squelch, CTCSS and repeater shift.
constexpr RadioCapabilities kX6100Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,  // 03, 05, 04, 06
    .getSmeter = true,                         // 15 02: Icom scale from firmware 1.1.8 (S9 = 120)
    .getRfPower = true, .setRfPower = true,    // 14 0A: 0..255 = 0..100 %
    .getSwr = true,                            // 15 12: Icom scale from firmware 1.1.8
    .getRxTx = true,                           // 1C 00 (two bytes: reads the T/RX state)
    .getNr = true, .setNr = true, .getNrLevel = true, .setNrLevel = true,  // 16 40, 14 06
    .getNb = true, .setNb = true, .getNbLevel = true, .setNbLevel = true,  // 16 22, 14 12
    .getDialLock = true, .setDialLock = true,  // 16 50
    .getTuner = true, .setTuner = true, .startTune = true,  // 1C 01 00/01/02
    .getVfo = true, .setVfo = true,            // 07 00/01, 25 (firmware 1.1.6)
    .getVfoMode = true, .setVfoMode = true,    // 26 (firmware 1.1.6)
    .getRit = true, .setRit = true,            // 21 00, 21 01
    .getAgc = true, .setAgc = true,            // 16 12: 00 off, 01 fast, 02 mid, 03 slow
    .getPreamp = true, .setPreamp = true,      // 16 02: 00 off, 01 on
    .getProc = true, .setProc = true,          // 16 44 (COMP), its level 14 0E
    .getMicGain = true, .setMicGain = true,    // 14 0B
    .getVox = true, .setVox = true,            // 16 46, its gain 14 16
};

constexpr SettingEncodings kX6100Settings = {.agc = AgcEncoding::CivWithOff, .preampLevels = 1};

// Table 2-2: 00 LSB, 01 USB, 02 AM, 03 CW, 05 FM (NFM), 07 CWR. No RTTY or WFM.
constexpr uint16_t kX6100Modes = civModeBit(0x00) | civModeBit(0x01) | civModeBit(0x02) | civModeBit(0x03) |
                                 civModeBit(0x05) | civModeBit(0x07);

// --- Elecraft ---------------------------------------------------------------

// MENU:RS232 offers 4800 to 38400; 4800 is the factory default.
constexpr uint32_t kKx2Bauds[] = {4800, 9600, 19200, 38400};

constexpr RadioCapabilities kKx2Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .setRfPower = true, .getSwr = true,
    .getNb = true, .setNb = true,
    .getSidetone = true, .setSidetone = true,
    .getAgc = true, .setAgc = true,
    .getAtt = true, .setAtt = true, .getPreamp = true, .setPreamp = true, .getRfGain = true, .setRfGain = true,
    .getCwSpeed = true, .setCwSpeed = true,
};

// GT002 fast and GT004 slow (the Elecraft programmer's reference and Hamlib). No off: Hamlib
// sends GT000, the reference has off only in the K2's extended format. PA0/PA1 and RA00/RA01, the
// attenuator 10 dB (both). PCnnn in watts, 0..15 (12 on 80-20 m: a set the radio refuses reads
// back as an error). KS 8..50 WPM (both); no pitch: the reference reads it with CW, Hamlib
// with PT. RGnnn the RF gain, 190..250 = -60..0 dB on the KX2 and KX3 (the reference, G5; Hamlib
// kx3_set_level and flrig KX3 agree); the K3's 000..250 is not the KX2's.
constexpr SettingEncodings kKx2Settings = {
    .agc = AgcEncoding::ElecraftGt, .frontEnd = FrontEndEncoding::Kenwood, .preampLevels = 1,
    .attLevels = 1, .attDb = {10}, .rfGain = RfGainEncoding::ElecraftRg, .rfPower = RfPowerEncoding::PcWatts,
    .cwSpeedMinWpm = 8, .cwSpeedMaxWpm = 50,
};

constexpr AsciiCommandSet kKx2Commands = {
    .freqGet = "FA;", .freqSetFormat = "FA%011llu;",
    .modeGet = "MD;", .modeSetFormat = "MD%s;",
    .ifGet = "IF;", .idGet = "ID;", .omGet = "OM;",
    .smeterGet = "SM;", .powerGet = "PO;", .swrGet = "SW;",
    .nbGet = "NB;", .nbOnCmd = "NB1;", .nbOffCmd = "NB0;",
    .powerStateGet = "PS;", .powerStateOnCmd = "PS1;", .powerStateOffCmd = "PS0;",
    .freqReplyPrefix = "FA", .modeReplyPrefix = "MD", .ifReplyPrefix = "IF",
    .idReplyPrefix = "ID", .omReplyPrefix = "OM", .smeterReplyPrefix = "SM",
    .powerReplyPrefix = "PO", .swrReplyPrefix = "SW", .nbReplyPrefix = "NB",
    .powerStateReplyPrefix = "PS",
};

constexpr ModeCodes kKx2Modes = {
    .lsb = "1", .usb = "2", .am = "5", .cw = "3", .fm = "4", .cwr = "7", .rttyR = "9", .digi = "6",
};

// SM 0..15: S9 = 6, S9+20 = 9, S9+40 = 12, S9+60 = 15 (the programmer's reference, basic format;
// connecting sends K30, so not the extended 0..21). The reference gives no points below S9; those
// and the steps between are Hamlib's K3_SM_CAL (elecraft.h).
constexpr MeterCalPoint kKx2SMeter[] = {
    {0, -54}, {1, -42}, {2, -36}, {3, -24}, {4, -12}, {5, -6}, {6, 0}, {7, 10},
    {8, 15}, {9, 20}, {10, 30}, {11, 35}, {12, 40}, {13, 50}, {14, 55}, {15, 60},
};

// SWnnn: the SWR in tenths, 010..999 (the programmer's reference; Hamlib divides by 10). Kept
// from the last transmit; KX2 firmware 2.92 and later.
constexpr MeterCalPoint kKx2Swr[] = {{10, 100}, {999, 9990}};

// --- Kenwood ----------------------------------------------------------------

// Menu 56 offers 4800 to 115200; 9600 is the factory default.
constexpr uint32_t kTs480Bauds[] = {4800, 9600, 19200, 38400, 57600, 115200};

// PR, PL, MG, VX, VG and VD as in the TS-480 PC command reference and Hamlib kenwood.c. TO, TN,
// CT and CN, the tone and CTCSS, in its PC command reference, FM only (instruction manual); Hamlib
// has none for the TS-480. No OS: the reference has no repeater shift. Untested: no tester with a
// TS-480 yet.
constexpr RadioCapabilities kTs480Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getRfPower = true, .setRfPower = true, .getSwr = true,
    .getRxTx = true, .getTxFreq = true,
    .getNr = true, .setNr = true, .getNrLevel = true, .setNrLevel = true,
    .getNb = true, .setNb = true, .getNbLevel = true, .setNbLevel = true,
    .getAutoNotch = true, .setAutoNotch = true,
    .getTone = true, .setTone = true, .getCtcss = true, .setCtcss = true,
    .getDialLock = true, .setDialLock = true,
    .getMonitor = true, .setMonitor = true, .getMonitorLevel = true, .setMonitorLevel = true,
    .getSidetone = true, .setSidetone = true,
    .getTuner = true, .setTuner = true, .startTune = true,
    .getVfo = true, .setVfo = true, .getSplit = true, .setSplit = true, .getRit = true, .setRit = true,
    .getAgc = true, .setAgc = true,
    .getAtt = true, .setAtt = true, .getPreamp = true, .setPreamp = true, .getRfGain = true, .setRfGain = true,
    .getCwSpeed = true, .setCwSpeed = true, .getCwPitch = true, .setCwPitch = true,
    .getCwDelay = true, .setCwDelay = true,
    .getProc = true, .setProc = true, .getMicGain = true, .setMicGain = true,
    .getVox = true, .setVox = true, .getRxWidth = true, .setRxWidth = true, .getRxCut = true, .setRxCut = true,
};

// VD 0..3000 ms in 150 ms steps, VG 0..9, GT 000 off, 001 fast, 002 slow, PA0/PA1 and
// RA00/RA01 (TS-480 PC command reference; Hamlib agrees, and has 12 dB for both, which the
// reference does not give). PC in watts, 5..100 on the TS-480SAT (25 in AM; the HX goes to 200,
// which is not offered); Hamlib and flrig agree. KS 10..60 WPM, SD 0..1000 ms in 50 ms steps, 0
// full break-in (the reference; Hamlib agrees). The CW pitch is menu 34, 400..1000 Hz in 50 Hz
// steps (the reference's menu table, Hamlib ts480.c; cat_setting_codec.h for its digits). SL and
// SH the slope tune cuts in SSB, FM and AM (the reference and Hamlib; Hamlib has RTTY too, the
// reference not), as they are with menu 45 (the data filter) off. FW the width in CW and FSK (the
// reference, Hamlib and flrig). No IS: the reference gives no
// unit, Hamlib has none. RGnnn the RF gain, 000..100 (the reference, Hamlib ts480.c and flrig; Hamlib's
// generic kenwood.c 0..255 is not used for the TS-480).
constexpr SettingEncodings kTs480Settings = {
    .voxDelay = VoxDelayEncoding::Ms4, .voxDelayMinMs = 0, .voxDelayMaxMs = 3000, .voxDelayStepMs = 150,
    .voxGainMax = 9, .agc = AgcEncoding::KenwoodGt, .frontEnd = FrontEndEncoding::Kenwood,
    .preampLevels = 1, .attLevels = 1, .rfGain = RfGainEncoding::KenwoodRg, .rfPower = RfPowerEncoding::PcWatts,
    .rfPowerMinWatts = 5,
    .cwSpeedMinWpm = 10, .cwSpeedMaxWpm = 60, .cwPitch = CwPitchEncoding::Ts480Menu34,
    .cwDelay = VoxDelayEncoding::Ms4, .cwDelayMinMs = 0,
    .cwDelayMaxMs = 1000, .cwDelayStepMs = 50, .rxFilter = RxFilterEncoding::KenwoodTs480,
    .kenwoodTone = KenwoodToneTable::Ts480,
};

// The VFO choice, split, RIT and the monitor are in protocol_ops_kenwood.cpp. AC is the tuner in the
// receive path, in the transmit path and the start of a tune; LK the frequency and the tuning control
// lock. Both as Hamlib sends them. BC is the beat canceller, its auto notch: 0 off, 1 BC1, 2 BC2 (the
// reference and Hamlib).
constexpr AsciiCommandSet kTs480Commands = {
    .freqGet = "FA;", .freqSetFormat = "FA%011llu;",
    .modeGet = "MD;", .modeSetFormat = "MD%s;",
    .vfoAGet = "FA;", .vfoASetFormat = "FA%011llu;",
    .vfoBGet = "FB;", .vfoBSetFormat = "FB%011llu;",
    .ifGet = "IF;", .idGet = "ID;",
    .smeterGet = "SM0;", .swrGet = "RM;",
    .nrGet = "NR;", .nrOnCmd = "NR1;", .nrOffCmd = "NR0;",
    .nbGet = "NB;", .nbOnCmd = "NB1;", .nbOffCmd = "NB0;",
    .tunerGet = "AC;", .tunerOnCmd = "AC110;", .tunerOffCmd = "AC100;", .tuneStartCmd = "AC111;",
    .autoNotchGet = "BC;", .autoNotchOnCmd = "BC1;", .autoNotchOn2Cmd = "BC2;", .autoNotchOffCmd = "BC0;",
    .lockGet = "LK;", .lockOnCmd = "LK11;", .lockOffCmd = "LK00;",
    .freqReplyPrefix = "FA", .modeReplyPrefix = "MD", .ifReplyPrefix = "IF",
    .idReplyPrefix = "ID", .omReplyPrefix = "OM", .smeterReplyPrefix = "SM0",
    .swrReplyPrefix = "RM1", .nrReplyPrefix = "NR",
    .nbReplyPrefix = "NB", .tunerReplyPrefix = "AC", .autoNotchReplyPrefix = "BC", .lockReplyPrefix = "LK",
};

// 9 is FSK-R and 8 is no mode (Hamlib kenwood_mode_table, flrig TS480SAT). There is no DIGI.
constexpr ModeCodes kTs480Modes = {
    .lsb = "1", .usb = "2", .am = "5", .cw = "3", .rtty = "6", .fm = "4", .cwr = "7", .rttyR = "9",
};

// SM0 0..20, as the radio's own voice guide speaks it (instruction manual, VOICE2): 0 = S0,
// 1-3 = S1, 4..11 = S2..S9, 12 = +10, 13-14 = +20, 15 = +30, 16-17 = +40, 18 = +50, 19-20 = +60 dB.
// Hamlib's TS480_STR_CAL agrees at each of its points.
constexpr MeterCalPoint kTs480SMeter[] = {
    {0, -54}, {1, -48}, {3, -48}, {11, 0}, {12, 10}, {13, 20}, {14, 20}, {15, 30},
    {16, 40}, {17, 40}, {18, 50}, {19, 60},
};

// RM1 0..20 (RM; answers RM1, RM2 and RM3 at once): Hamlib's TS480_SWR_CAL, "approximately on
// LCD display bars". Kenwood's command reference was not at hand.
constexpr MeterCalPoint kTs480Swr[] = {{0, 100}, {4, 150}, {8, 200}, {12, 300}, {20, 1000}};

// --- QRP Labs QMX (Kenwood TS-480 style CAT over USB) --------------------------

// A USB virtual COM port ignores the baud; the list only satisfies the link checks.
constexpr uint32_t kQmxBauds[] = {9600};

// Frequency, mode and meters for now. Its SM, PC and SW replies are not the TS-480 ones: SM is
// in dB, PC in tenths of a watt and SW in hundredths, and PC and SW answer only while
// transmitting (RadioModel::Qmx, qmx_codec.*). It has no NR or NB command.
constexpr RadioCapabilities kQmxCaps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getSwr = true,
};

constexpr AsciiCommandSet kQmxCommands = {
    .freqGet = "FA;", .freqSetFormat = "FA%011llu;",
    .modeGet = "MD;", .modeSetFormat = "MD%s;",
    .ifGet = "IF;", .idGet = "ID;", .omGet = "OM;",
    .smeterGet = "SM;", .powerGet = "PC;", .swrGet = "SW;",
    .freqReplyPrefix = "FA", .modeReplyPrefix = "MD", .ifReplyPrefix = "IF",
    .idReplyPrefix = "ID", .omReplyPrefix = "OM", .smeterReplyPrefix = "SM",
    .powerReplyPrefix = "PC", .swrReplyPrefix = "SW",
};

// SW: the SWR in hundredths, already the scale's unit (qmx_codec.*).
constexpr MeterCalPoint kQmxSwr[] = {{100, 100}, {9999, 9999}};

// The QMX Digi mode is 9 (FSR) on USB, its default, and 6 (FSK) on LSB; Hamlib and so WSJT-X set
// USB data as 9. 8 is left out: on the QMX it is SWR tune mode, not RTTY-R.
constexpr ModeCodes kQmxModes = {
    .lsb = "1", .usb = "2", .am = "5", .cw = "3", .cwr = "7", .digi = "9", .digiAlso = "6",
};

// --- NanoVNA (text shell over USB) ---------------------------------------------

// Not a radio: no caps, so nothing polls its shell or sends it CAT. The keypad and the console
// reach it through nanovna_client.*. Its virtual COM port ignores the baud.
constexpr uint32_t kNanoVnaBauds[] = {115200};
// The TS-2000 speaks the TS-480's commands, with these differences (its PC control command
// table and Hamlib ts2000.c): menu 56 offers 4800 to 57600, 9600 is the factory default. SM0
// answers 0..30 on the main band (SM1 0..15 on the sub band is not read). RM selects one meter
// and answers only the selected one. RG is 000..255. GT is the AGC time constant, 000 off and
// 001..020, not the TS-480's fast and slow. NT is the auto notch, BC the auto (1) and the manual beat
// cancel (2), the second its manual notch with its frequency in BP (protocol_ops_kenwood.cpp). SH has
// its own high cuts (rx_filter_codec.h). NR0, NR1 and NR2 as the TS-480 (RadioModel::Ts2000). Tone
// (TO, TN), CTCSS (CT, CN), DCS (DQ) and the repeater shift (OS) are in protocol_ops_ascii.cpp, the
// DCS code (QC) in protocol_ops_kenwood.cpp.
constexpr uint32_t kTs2000Bauds[] = {4800, 9600, 19200, 38400, 57600};

constexpr RadioCapabilities kTs2000Caps = [] {
  RadioCapabilities caps = kTs480Caps;
  caps.getDcs = true;
  caps.setDcs = true;
  caps.getRptShift = true;
  caps.setRptShift = true;
  caps.getNotch = true;
  caps.setNotch = true;
  caps.getNotchFreq = true;
  caps.setNotchFreq = true;
  caps.getAutoBeatCancel = true;
  caps.setAutoBeatCancel = true;
  // LK2, Lock All; LOCK is LK1, its frequency lock (the command table).
  caps.getPanelLock = true;
  caps.setPanelLock = true;
  // No pitch: Hamlib has menu 31, which no second source confirms.
  caps.getCwPitch = false;
  caps.setCwPitch = false;
  return caps;
}();

// As the TS-480: VD, VG, PA0/PA1, RA00/RA01, PC 5..100 W (AM 25), KS 10..60, SD 0..1000 ms.
// RG 000..255 (the command table; Hamlib ts2000_set_level scales by 255).
constexpr SettingEncodings kTs2000Settings = [] {
  SettingEncodings settings = kTs480Settings;
  settings.agc = AgcEncoding::KenwoodGtTime;
  settings.rfGain = RfGainEncoding::KenwoodRg255;
  settings.rxFilter = RxFilterEncoding::KenwoodTs2000;
  settings.kenwoodTone = KenwoodToneTable::Ts2000;
  settings.cwPitch = CwPitchEncoding::None;
  return settings;
}();

// RM1; selects the SWR meter, then RM; reads it: the TS-2000 answers RM with the selected meter
// only (Hamlib ts2000_read_meter). Selecting it also switches the radio's own meter to SWR.
constexpr AsciiCommandSet kTs2000Commands = [] {
  AsciiCommandSet cmds = kTs480Commands;
  cmds.swrGet = "RM1;RM;";
  cmds.autoNotchGet = "NT;";
  cmds.autoNotchOnCmd = "NT1;";
  cmds.autoNotchOn2Cmd = "";
  cmds.autoNotchOffCmd = "NT0;";
  cmds.autoNotchReplyPrefix = "NT";
  return cmds;
}();

// SM0 0..30: Hamlib's TS2000_STR_CAL, S9 at 15 and S9+60 dB at 30.
constexpr MeterCalPoint kTs2000SMeter[] = {
    {0, -54}, {3, -48}, {6, -36}, {9, -24}, {12, -12}, {15, 0}, {20, 20}, {25, 40}, {30, 60},
};

// RM1 0..20: Hamlib's TS2000_SWR_CAL, the same points as the TS-480.
constexpr MeterCalPoint kTs2000Swr[] = {{0, 100}, {4, 150}, {8, 200}, {12, 300}, {20, 1000}};

// --- Yaesu FT-817, FT-818, FT-857, FT-897 (5-byte CAT) -----------------------

constexpr uint32_t kFt8x7Bauds[] = {4800, 9600, 38400};

constexpr RadioCapabilities kFt817Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .getSwr = true, .getRxTx = true,
    .getNb = true,
    .getVfo = true, .setVfo = true, .getVfoMode = true, .setVfoMode = true,
    .getSplit = true, .setSplit = true, .getAgc = true, .getBreakIn = true, .getKeyer = true,
    .getCwSpeed = true, .getCwPitch = true, .getCwDelay = true, .getMicGain = true, .getVox = true,
};

// The FT-857/897 has no CAT command to pick VFO A or B.
constexpr RadioCapabilities kFt857Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .getSwr = true, .getRxTx = true,
    .getNr = true, .getNb = true, .getNotch = true,
    .getVfo = true,
    .getSplit = true, .setSplit = true, .getAgc = true, .getAtt = true,
    .getBreakIn = true, .getKeyer = true, .getCwSpeed = true, .getCwPitch = true, .getCwDelay = true,
    .getProc = true, .getMicGain = true, .getVox = true,
};

// SWR per 0xBD meter bar, 0..15, measured on an FT-817 by WA4YA/DL4YA (Hamlib's FT817_SWR_CAL);
// 10 and up read 10. Hamlib has no FT-857 or FT-897 table, so they share it.
constexpr MeterCalPoint kFt8x7Swr[] = {
    {0, 100}, {1, 140}, {2, 180}, {3, 213}, {4, 225}, {5, 370}, {6, 600}, {7, 700},
    {8, 800}, {9, 900}, {10, 1000},
};

constexpr ModeCodes kFt8x7Modes = {
    .lsb = "00", .usb = "01", .am = "04", .cw = "02", .fm = "08", .cwr = "03", .digi = "0A",
    .pkt = "0C", .wfm = "06",
};

// --- Yaesu FT-847 (5-byte CAT, its own opcodes) ------------------------------

// Menu 37 offers 4800, 9600 and 57600.
constexpr uint32_t kFt847Bauds[] = {4800, 9600, 57600};

// Frequency, mode, S-meter, RX/TX and the PO meter while transmitting (protocol_ft847.*).
constexpr RadioCapabilities kFt847Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRxTx = true,
};

// The mode bytes; the narrow variants (0x82 CW-N ...) read as their mode. No RTTY or DIGI, and
// no FM: a frequency/mode read keys the FT-847 in FM (see ft847FmGuardActive in protocol_ft847.h).
constexpr ModeCodes kFt847Modes = {
    .lsb = "00", .usb = "01", .am = "04", .cw = "02", .cwr = "03",
};

// --- Yaesu FTDX10, FTDX101, FT-891 (ASCII CAT) -------------------------------

// 232C RATE and CAT RATE offer 4800 to 38400; 4800 is the factory default.
constexpr uint32_t kYaesuAsciiBauds[] = {4800, 9600, 19200, 38400};

constexpr RadioCapabilities kFtdx10Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .setRfPower = true, .getSwr = true,
    .getAlc = true, .getRxTx = true, .getTxFreq = true,
    .getNr = true, .setNr = true, .getNrLevel = true, .setNrLevel = true,
    .getNb = true, .setNb = true, .getNbLevel = true, .setNbLevel = true,
    .getNotch = true, .setNotch = true, .getAutoNotch = true, .setAutoNotch = true,
    .getTone = true, .setTone = true, .getCtcss = true, .setCtcss = true, .getRptShift = true, .setRptShift = true,
    .getDialLock = true, .setDialLock = true,
    .getMonitor = true, .setMonitor = true, .getMonitorLevel = true, .setMonitorLevel = true,
    .getSidetone = true, .setSidetone = true,
    .getTuner = true, .setTuner = true, .startTune = true,
    .getVfo = true, .setVfo = true, .getVfoMode = true, .setVfoMode = true,
    .getSplit = true, .setSplit = true, .getAgc = true, .setAgc = true,
    .getAtt = true, .setAtt = true, .getPreamp = true, .setPreamp = true, .getRfGain = true, .setRfGain = true,
    .getRfSqlKnob = true, .setRfSqlKnob = true,
    .getBreakIn = true, .setBreakIn = true, .getKeyer = true, .setKeyer = true,
    .getCwSpeed = true, .setCwSpeed = true, .getCwPitch = true, .setCwPitch = true,
    .getCwDelay = true, .setCwDelay = true,
    .getProc = true, .setProc = true, .getMicGain = true, .setMicGain = true,
    .getVox = true, .setVox = true,
    .getIfShift = true, .setIfShift = true, .getRxWidth = true, .setRxWidth = true,
    .getNarrow = true, .setNarrow = true, .getNotchFreq = true, .setNotchFreq = true,
    .getContour = true, .setContour = true, .getApf = true, .setApf = true,
    .getRxCut = true, .setRxCut = true,
};

constexpr RadioCapabilities kFtdx101Caps = [] {
  RadioCapabilities caps = kFtdx10Caps;
  caps.getTxFreq = false;
  caps.getVfoMode = false;
  caps.setVfoMode = false;
  // MG, VX, VG, and VD as on the FTDX10 (the CAT manual and Hamlib; flrig sends ms). No PR or
  // PL: the manual says PR01 is off, Hamlib that it is on.
  caps.getProc = false;
  caps.setProc = false;
  // KS and KP as on the FTDX10; no SD: the manual gives it in ms, Hamlib as the FTDX10's steps.
  caps.getCwDelay = false;
  caps.setCwDelay = false;
  return caps;
}();

// The FTDX101MP: as the FTDX101D, but no RF power: its CAT manual gives PC 005..100, Hamlib
// scales PC to its 200 W.
constexpr RadioCapabilities kFtdx101MpCaps = [] {
  RadioCapabilities caps = kFtdx101Caps;
  caps.getRfPower = false;
  caps.setRfPower = false;
  return caps;
}();

// VD, GT0, PA0 and RA0 as the FTDX10 and FTDX101 CAT manuals and Hamlib have them: VD a step,
// 30..3000 ms; PA0 0 IPO, 1 AMP1, 2 AMP2; RA0 0 off, 1..3 6, 12 and 18 dB. The FTDX101 sends
// them for the main band. PC in watts, 5..100 (the manuals, Hamlib and flrig). KS 4..60 WPM,
// KP 300..1050 Hz, SD a step of the VD table, 30..3000 ms (the FTDX10 manual and Hamlib). The
// receive filter (rx_filter_codec.h): SH, IS, NA0, BP0, CO0 and the EX cut menus of the FTDX10
// manual; the FTDX101 the same for its main band, with its own SSB widths and menu numbers. RG0nnn
// the RF gain, 000..255 (both manuals and Hamlib; flrig sends only up to 250), on the FTDX101 for
// the main band (RG1 is the sub band).
constexpr SettingEncodings kFtdx10Settings = {
    .voxDelay = VoxDelayEncoding::YaesuSteps, .voxDelayMinMs = 30, .voxDelayMaxMs = 3000,
    .agc = AgcEncoding::YaesuGt0, .frontEnd = FrontEndEncoding::Yaesu, .preampLevels = 2,
    .attLevels = 3, .attDb = {6, 12, 18}, .rfGain = RfGainEncoding::YaesuRg0, .rfPower = RfPowerEncoding::PcWatts,
    .rfPowerMinWatts = 5,
    .cwSpeedMinWpm = 4, .cwSpeedMaxWpm = 60, .cwPitch = CwPitchEncoding::YaesuKp, .cwDelay = VoxDelayEncoding::YaesuSteps,
    .cwDelayMinMs = 30, .cwDelayMaxMs = 3000, .rxFilter = RxFilterEncoding::YaesuFtdx10,
};

constexpr SettingEncodings kFtdx101Settings = [] {
  SettingEncodings settings = kFtdx10Settings;
  settings.rxFilter = RxFilterEncoding::YaesuFtdx101;
  return settings;
}();

constexpr RadioCapabilities kFt891Caps = {
    .getFreq = true, .setFreq = true, .getMode = true, .setMode = true,
    .getSmeter = true, .getPower = true, .getRfPower = true, .setRfPower = true, .getSwr = true,
    .getAlc = true, .getRxTx = true,
    .getNr = true, .setNr = true, .getNrLevel = true, .setNrLevel = true,
    .getNb = true, .setNb = true, .getNbLevel = true, .setNbLevel = true,
    .getNotch = true, .setNotch = true, .getAutoNotch = true, .setAutoNotch = true, .getTone = true, .setTone = true, .getCtcss = true, .setCtcss = true,
    .getRptShift = true, .setRptShift = true, .getDialLock = true, .setDialLock = true,
    .getMonitor = true, .setMonitor = true, .getMonitorLevel = true, .setMonitorLevel = true,
    .getSidetone = true, .setSidetone = true,
    .getTuner = true, .setTuner = true, .startTune = true,
    .getVfo = true, .setVfo = true,
    .getSplit = true, .setSplit = true, .getAgc = true, .setAgc = true,
    .getAtt = true, .setAtt = true, .getPreamp = true, .setPreamp = true, .getRfGain = true, .setRfGain = true,
    .getRfSqlKnob = true, .setRfSqlKnob = true,
    .getBreakIn = true, .setBreakIn = true, .getKeyer = true, .setKeyer = true,
    .getCwSpeed = true, .setCwSpeed = true, .getCwPitch = true, .setCwPitch = true,
    .getCwDelay = true, .setCwDelay = true,
    .getProc = true, .setProc = true, .getMicGain = true, .setMicGain = true,
    .getVox = true, .setVox = true,
    .getIfShift = true, .setIfShift = true, .getNarrow = true, .setNarrow = true,
    .getNotchFreq = true, .setNotchFreq = true, .getContour = true, .setContour = true,
    .getApf = true, .setApf = true, .getRxCut = true, .setRxCut = true,
};

// PR0, PL, MG, VX, VG, VD, GT0, PA0 and RA0 as the FT-891 CAT manual and Hamlib newcat have
// them (flrig agrees but for GT, which it lacks); VD in ms, 30..3000 in 10 ms steps; PA0 0 IPO,
// 1 AMP; RA0 0 off, 1 on (Hamlib's 12 dB is not in the manual); PC in watts, 5..100; KS 4..60
// WPM, KP 300..1050 Hz, SD 30..3000 ms (Hamlib sends ms too). The receive filter as the FTDX10's
// but IS (an on digit) and the EX menu numbers; no SH: its widths depend on NA, and its two manual
// editions differ. RG0nnn the RF gain, 000..030 (the manual, Hamlib ft891.c and flrig agree).
constexpr SettingEncodings kFt891Settings = {
    .voxDelay = VoxDelayEncoding::Ms4, .voxDelayMinMs = 30, .voxDelayMaxMs = 3000, .voxDelayStepMs = 10,
    .agc = AgcEncoding::YaesuGt0, .frontEnd = FrontEndEncoding::Yaesu, .preampLevels = 1, .attLevels = 1,
    .rfGain = RfGainEncoding::YaesuRg0Ft891, .rfPower = RfPowerEncoding::PcWatts, .rfPowerMinWatts = 5,
    .cwSpeedMinWpm = 4, .cwSpeedMaxWpm = 60,
    .cwPitch = CwPitchEncoding::YaesuKp, .cwDelay = VoxDelayEncoding::Ms4, .cwDelayMinMs = 30, .cwDelayMaxMs = 3000,
    .cwDelayStepMs = 10, .rxFilter = RxFilterEncoding::YaesuFt891,
};

constexpr AsciiCommandSet kFtdx10Commands = {
    .freqGet = "FA;", .freqSetFormat = "FA%09llu;",
    .modeGet = "MD0;", .modeSetFormat = "MD0%s;",
    .vfoAGet = "FA;", .vfoASetFormat = "FA%09llu;",
    .vfoBGet = "FB;", .vfoBSetFormat = "FB%09llu;",
    .ifGet = "IF;", .idGet = "ID;",
    .smeterGet = "SM0;", .powerGet = "RM5;", .swrGet = "RM6;",
    .nrGet = "NR0;", .nrOnCmd = "NR01;", .nrOffCmd = "NR00;",
    .nbGet = "NB0;", .nbOnCmd = "NB01;", .nbOffCmd = "NB00;",
    .powerStateGet = "PS;", .powerStateOnCmd = "PS1;", .powerStateOffCmd = "PS0;",
    .tunerGet = "AC;", .tunerOnCmd = "AC001;", .tunerOffCmd = "AC000;", .tuneStartCmd = "AC002;",
    .splitGet = "ST;", .splitOnCmd = "ST1;", .splitOffCmd = "ST0;",
    .vfoGet = "VS;", .vfoACmd = "VS0;", .vfoBCmd = "VS1;", .vfoSwapCmd = "SV;",
    // BP P1 P2 P3P3P3, three digits (the CAT manuals, Hamlib "BP00%03d", flrig).
    .notchGet = "BP00;", .notchOnCmd = "BP00001;", .notchOffCmd = "BP00000;",
    // BC0 is the main band on the FTDX101 (the CAT manuals, Hamlib newcat).
    .autoNotchGet = "BC0;", .autoNotchOnCmd = "BC01;", .autoNotchOffCmd = "BC00;",
    .lockGet = "LK;", .lockOnCmd = "LK1;", .lockOffCmd = "LK0;",
    // RF/SQL VR in OPERATION SETTING, GENERAL: 0 RF, 1 SQL (the CAT manuals alone; Hamlib numbers the
    // repeater shift items of the same menus as they do).
    .rfSqlKnobMenu = "EX030104",
    .freqReplyPrefix = "FA", .modeReplyPrefix = "MD0", .ifReplyPrefix = "IF",
    .idReplyPrefix = "ID", .omReplyPrefix = "OM", .smeterReplyPrefix = "SM0",
    .powerReplyPrefix = "RM5", .swrReplyPrefix = "RM6", .nrReplyPrefix = "NR0",
    .nbReplyPrefix = "NB0",
    .powerStateReplyPrefix = "PS", .tunerReplyPrefix = "AC", .splitReplyPrefix = "ST",
    .vfoReplyPrefix = "VS", .notchReplyPrefix = "BP00", .autoNotchReplyPrefix = "BC0", .lockReplyPrefix = "LK",
};

constexpr AsciiCommandSet kFtdx101Commands = [] {
  AsciiCommandSet cmds = kFtdx10Commands;
  cmds.lockOnCmd = "LK7;";
  cmds.lockOffCmd = "LK4;";
  cmds.lockOffDigits = "04";
  cmds.rfSqlKnobMenu = "EX030107";
  cmds.ifGet = "";
  cmds.idGet = "";
  return cmds;
}();

constexpr AsciiCommandSet kFt891Commands = {
    .freqGet = "FA;", .freqSetFormat = "FA%09llu;",
    .modeGet = "MD0;", .modeSetFormat = "MD0%s;",
    .vfoAGet = "FA;", .vfoASetFormat = "FA%09llu;",
    .vfoBGet = "FB;", .vfoBSetFormat = "FB%09llu;",
    .smeterGet = "SM0;", .powerGet = "RM5;", .swrGet = "RM6;",
    .nrGet = "NR0;", .nrOnCmd = "NR01;", .nrOffCmd = "NR00;",
    .nbGet = "NB0;", .nbOnCmd = "NB01;", .nbOffCmd = "NB00;",
    .tunerGet = "AC;", .tunerOnCmd = "AC001;", .tunerOffCmd = "AC000;", .tuneStartCmd = "AC002;",
    .splitGet = "ST;", .splitOnCmd = "ST1;", .splitOffCmd = "ST0;",
    .vfoGet = "VS;", .vfoACmd = "VS0;", .vfoBCmd = "VS1;", .vfoSwapCmd = "SV;",
    .notchGet = "BP00;", .notchOnCmd = "BP00001;", .notchOffCmd = "BP00000;",
    .autoNotchGet = "BC0;", .autoNotchOnCmd = "BC01;", .autoNotchOffCmd = "BC00;",
    .lockGet = "LK;", .lockOnCmd = "LK1;", .lockOffCmd = "LK0;", .rfSqlKnobMenu = "EX0505",
    .freqReplyPrefix = "FA", .modeReplyPrefix = "MD0", .ifReplyPrefix = "IF",
    .idReplyPrefix = "ID", .omReplyPrefix = "OM", .smeterReplyPrefix = "SM0",
    .powerReplyPrefix = "RM5", .swrReplyPrefix = "RM6", .nrReplyPrefix = "NR0",
    .nbReplyPrefix = "NB0", .tunerReplyPrefix = "AC",
    .splitReplyPrefix = "ST", .vfoReplyPrefix = "VS", .notchReplyPrefix = "BP00",
    .autoNotchReplyPrefix = "BC0", .lockReplyPrefix = "LK",
};

constexpr ModeCodes kYaesuAsciiModes = {
    .lsb = "1", .usb = "2", .am = "5", .cw = "3", .rtty = "6", .fm = "4", .cwr = "7", .rttyR = "9",
    .digi = "8",
};

// S-meter (SM0, 000..255). The CAT manuals give only the raw range; these are Hamlib's str_cal
// tables. Not yet checked against a radio's own meter.
// FTDX10: Hamlib's newcat.c yaesu_default_str_cal (the FTDX10 has no table of its own).
constexpr MeterCalPoint kFtdx10SMeter[] = {
    {0, -54},  {26, -42}, {51, -30}, {81, -18}, {105, -9}, {130, 0},
    {157, 12}, {186, 25}, {203, 35}, {237, 50}, {255, 60},
};

// FTDX101D and FTDX101MP: Hamlib's ftdx101.h FTDX101D_STR_CAL.
constexpr MeterCalPoint kFtdx101SMeter[] = {
    {0, -60},  {17, -54},  {25, -48},  {34, -42},  {51, -36}, {68, -30},
    {85, -24}, {102, -18}, {119, -12}, {136, -6}, {160, 0},  {255, 60},
};

// FT-891: Hamlib's ft891.h FT891_STR_CAL ("TBC" in Hamlib).
constexpr MeterCalPoint kFt891SMeter[] = {
    {0, -54},  {12, -48}, {27, -42}, {40, -36},  {55, -30},  {65, -24},
    {80, -18}, {95, -12}, {112, -6}, {130, 0},   {150, 10},  {172, 20},
    {190, 30}, {220, 40}, {240, 50}, {255, 60},
};

// SWR (RM6, 000..255). As for the S-meter, the CAT manuals give only the raw range.
// FTDX10, FTDX101D and FTDX101MP: Hamlib's FTDX10_SWR_CAL and FTDX101D_SWR_CAL, which agree
// (the 101's from G3VPX's tests).
constexpr MeterCalPoint kFtdxSwr[] = {
    {0, 100}, {26, 120}, {52, 150}, {89, 200}, {126, 300}, {173, 400}, {236, 500}, {255, 2500},
};

// FT-891: Hamlib has no table of its own and uses newcat's yaesu_default_swr_cal, measured on
// an FT-991.
constexpr MeterCalPoint kFt891Swr[] = {{12, 100}, {39, 135}, {65, 150}, {89, 200}, {242, 500}};

// --- The profiles, in slot order ---------------------------------------------
//
// Free slots, and what they are kept for:
//   20      Kenwood and Elecraft (TS-590, K3/K3S; 19 is the TS-2000)
//   21-24   USB host: QMX (21), Xiegu X6100 (22), IC-705 USB (23), IC-7300 USB (24)
//   26, 28  Icom: IC-7100 USB, IC-7110 USB (25 IC-7100 CI-V, 27 IC-7110 CI-V)
//   29-39   Xiegu and other compact radios (G90, X6200), protocol test profiles, other test equipment
// (70 is the NanoVNA, a USB host device with no radio function.)

constexpr RadioProfile kProfiles[] = {
    {.slot = 1, .name = "Icom IC-7300", .vendor = VoiceVendor::Icom, .voiceDigits = "7300",
     .model = RadioModel::Ic7300, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 9600, .bauds = kCivBauds, .civAddr = 0x94},
     .caps = kIc7300Caps, .settings = kIc7300Settings, .swrScale = kIcomSwr},
    {.slot = 2, .name = "Icom 706", .vendor = VoiceVendor::Icom, .voiceDigits = "706",
     .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 9600, .bauds = kCivBauds, .civAddr = 0x58},
     .caps = kIc706Caps, .smeterScale = kIc706SMeter},
    {.slot = 3, .name = "Icom 7300 rs232", .vendor = VoiceVendor::Icom, .voiceDigits = "7300232",
     .model = RadioModel::Ic7300, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::Rs232, .baud = 9600, .bauds = kCivBauds, .civAddr = 0x94},
     .caps = kIc7300Caps, .settings = kIc7300Settings, .swrScale = kIcomSwr},
    {.slot = 4, .name = "Icom 706 rs232", .vendor = VoiceVendor::Icom, .voiceDigits = "706232",
     .protocol = PROTO_CIV,
     .link = {.port = RadioPort::Rs232, .baud = 9600, .bauds = kCivBauds, .civAddr = 0x58},
     .caps = kIc706Caps, .smeterScale = kIc706SMeter},
    {.slot = 5, .name = "Xiegu 106", .vendor = VoiceVendor::Xiegu, .voiceDigits = "106",
     .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CatTtl, .baud = 19200, .bauds = kCivBauds, .civAddr = 0x76},
     .caps = kCivFreqModeCaps},
    {.slot = 6, .name = "Elecraft KX2", .vendor = VoiceVendor::Elecraft, .voiceDigits = "2",
     .protocol = PROTO_ELECRAFT_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kKx2Bauds},
     .caps = kKx2Caps, .commands = &kKx2Commands, .modes = &kKx2Modes, .settings = kKx2Settings,
     .rfPowerMaxWatts = 15, .smeterScale = kKx2SMeter, .swrScale = kKx2Swr},
    {.slot = 7, .name = "Kenwood TS-480", .vendor = VoiceVendor::Kenwood, .voiceDigits = "480",
     .model = RadioModel::Ts480, .protocol = PROTO_KENWOOD_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 9600, .bauds = kTs480Bauds},
     .caps = kTs480Caps, .commands = &kTs480Commands, .modes = &kTs480Modes, .settings = kTs480Settings,
     .smeterScale = kTs480SMeter, .swrScale = kTs480Swr},
    {.slot = 8, .name = "Yaesu FT-817", .vendor = VoiceVendor::Yaesu, .voiceDigits = "817",
     .model = RadioModel::Ft817, .protocol = PROTO_YAESU_FT8X7,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kFt8x7Bauds},
     .caps = kFt817Caps, .modes = &kFt8x7Modes, .swrScale = kFt8x7Swr},
    {.slot = 9, .name = "Yaesu FT-857", .vendor = VoiceVendor::Yaesu, .voiceDigits = "857",
     .model = RadioModel::Ft857, .protocol = PROTO_YAESU_FT8X7,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kFt8x7Bauds},
     .caps = kFt857Caps, .modes = &kFt8x7Modes, .swrScale = kFt8x7Swr},
    {.slot = 10, .name = "Yaesu FT-897", .vendor = VoiceVendor::Yaesu, .voiceDigits = "897",
     .model = RadioModel::Ft857, .protocol = PROTO_YAESU_FT8X7,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kFt8x7Bauds},
     .caps = kFt857Caps, .modes = &kFt8x7Modes, .swrScale = kFt8x7Swr},
    {.slot = 11, .name = "Yaesu FTDX-10", .vendor = VoiceVendor::Yaesu, .voiceDigits = "10",
     .model = RadioModel::Ftdx10, .protocol = PROTO_YAESU_FTDX_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kYaesuAsciiBauds},
     .caps = kFtdx10Caps, .commands = &kFtdx10Commands, .modes = &kYaesuAsciiModes,
     .settings = kFtdx10Settings,
     .smeterScale = kFtdx10SMeter, .swrScale = kFtdxSwr},
    {.slot = 12, .name = "Yaesu FTDX-101D", .vendor = VoiceVendor::Yaesu, .voiceDigits = "101",
     .protocol = PROTO_YAESU_FTDX_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kYaesuAsciiBauds},
     .caps = kFtdx101Caps, .commands = &kFtdx101Commands, .modes = &kYaesuAsciiModes,
     .settings = kFtdx101Settings,
     .smeterScale = kFtdx101SMeter, .swrScale = kFtdxSwr},
    {.slot = 13, .name = "Yaesu FTDX-101MP", .vendor = VoiceVendor::Yaesu, .voiceDigits = "101",
     .protocol = PROTO_YAESU_FTDX_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kYaesuAsciiBauds},
     .caps = kFtdx101MpCaps, .commands = &kFtdx101Commands, .modes = &kYaesuAsciiModes,
     .settings = kFtdx101Settings,
     .smeterScale = kFtdx101SMeter, .swrScale = kFtdxSwr},
    {.slot = 14, .name = "Yaesu FT-818", .vendor = VoiceVendor::Yaesu, .voiceDigits = "818",
     .model = RadioModel::Ft818, .protocol = PROTO_YAESU_FT8X7,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kFt8x7Bauds},
     .caps = kFt817Caps, .modes = &kFt8x7Modes, .swrScale = kFt8x7Swr},
    {.slot = 15, .name = "Yaesu FT-891", .vendor = VoiceVendor::Yaesu, .voiceDigits = "891",
     .protocol = PROTO_YAESU_FTDX_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kYaesuAsciiBauds},
     .caps = kFt891Caps, .commands = &kFt891Commands, .modes = &kYaesuAsciiModes,
     .settings = kFt891Settings,
     .smeterScale = kFt891SMeter, .swrScale = kFt891Swr},
    {.slot = 16, .name = "Yaesu FT-847", .vendor = VoiceVendor::Yaesu, .voiceDigits = "847",
     .protocol = PROTO_YAESU_FT847,
     .link = {.port = RadioPort::Rs232, .baud = 4800, .bauds = kFt847Bauds},
     .caps = kFt847Caps, .modes = &kFt847Modes},
    {.slot = 17, .name = "Icom IC-705", .vendor = VoiceVendor::Icom, .voiceDigits = "705",
     .model = RadioModel::Ic705, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 9600, .bauds = kCivBauds, .civAddr = 0xA4},
     .caps = kIc705Caps, .settings = kIc7300Settings, .rfPowerMaxWatts = 10,
     .swrScale = kIcomSwr},
    {.slot = 18, .name = "Icom IC-7760", .vendor = VoiceVendor::Icom, .voiceDigits = "7760",
     .model = RadioModel::Ic7760, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 19200, .bauds = kCivBauds, .civAddr = 0xB2},
     .caps = kIc7760Caps, .settings = kIc7760Settings, .rfPowerMaxWatts = 200,
     .swrScale = kIcomSwr},
    {.slot = 19, .name = "Kenwood TS-2000", .vendor = VoiceVendor::Kenwood, .voiceDigits = "2000",
     .model = RadioModel::Ts2000, .protocol = PROTO_KENWOOD_ASCII,
     .link = {.port = RadioPort::Rs232, .baud = 9600, .bauds = kTs2000Bauds},
     .caps = kTs2000Caps, .commands = &kTs2000Commands, .modes = &kTs480Modes, .settings = kTs2000Settings,
     .smeterScale = kTs2000SMeter, .swrScale = kTs2000Swr},
    {.slot = 21, .name = "QRP Labs QMX", .vendor = VoiceVendor::QrpLabs, .voiceDigits = "qmx",
     .model = RadioModel::Qmx, .protocol = PROTO_KENWOOD_ASCII,
     .link = {.port = RadioPort::UsbHost, .baud = 9600, .bauds = kQmxBauds},
     .caps = kQmxCaps, .commands = &kQmxCommands, .modes = &kQmxModes, .swrScale = kQmxSwr},
    {.slot = 22, .name = "Xiegu X6100", .vendor = VoiceVendor::Xiegu, .voiceDigits = "x6100",
     .protocol = PROTO_CIV,
     .link = {.port = RadioPort::UsbHost, .baud = 19200, .bauds = kX6100Bauds, .civAddr = 0xA4,
              .usbSerialIndex = 1, .usbDtr = false, .usbRts = false},
     .caps = kX6100Caps, .settings = kX6100Settings, .rfPowerMaxWatts = 10, .civModes = kX6100Modes,
     .swrScale = kIcomSwr},
    // The IC-705's own USB port: Icom's CDC-ACM driver has CI-V on port A (the first; B is GPS or
    // RTTY decode). Its USB SEND and USB Keying menus can key on DTR or RTS, so both stay off. The
    // baud matters only when its "CI-V USB Baud Rate" is not Auto, so it can be set to match.
    {.slot = 23, .name = "Icom IC-705 USB", .vendor = VoiceVendor::Icom, .voiceDigits = "705",
     .voiceSuffix = "usb", .model = RadioModel::Ic705, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::UsbHost, .baud = 115200, .bauds = kCivBauds, .civAddr = 0xA4,
              .usbSerialIndex = 0, .usbDtr = false, .usbRts = false},
     .caps = kIc705Caps, .settings = kIc7300Settings, .rfPowerMaxWatts = 10,
     .swrScale = kIcomSwr},
    // The IC-7300's USB port is a Silicon Labs CP210x UART (10C4:EA60), not CDC-ACM. 19200 works
    // whether its CI-V USB Port is linked to [REMOTE] (then the CI-V Baud Rate, Auto by default,
    // up to 19200) or unlinked (CI-V USB Baud Rate, Auto by default). DTR and RTS off: its USB SEND
    // and USB Keying menus can key on either. Experimental, not tested on a radio.
    {.slot = 24, .name = "Icom IC-7300 USB", .vendor = VoiceVendor::Icom, .voiceDigits = "7300",
     .voiceSuffix = "usb", .model = RadioModel::Ic7300, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::UsbHost, .baud = 19200, .bauds = kCivBauds, .civAddr = 0x94,
              .usbSerialIndex = 0, .usbDtr = false, .usbRts = false},
     .caps = kIc7300Caps, .settings = kIc7300Settings, .swrScale = kIcomSwr},
    // The CI-V jack ([REMOTE], 3.5 mm). Address 88h, the radio's default; its CI-V baud rate is
    // Auto by default, so it follows HamTRC.
    {.slot = 25, .name = "Icom IC-7100", .vendor = VoiceVendor::Icom, .voiceDigits = "7100",
     .model = RadioModel::Ic7100, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 9600, .bauds = kCivBauds, .civAddr = 0x88},
     .caps = kIc7100Caps, .settings = kIc7100Settings, .swrScale = kIcomSwr},
    // The [REMOTE] jack on the RF unit (3.5 mm mono). Address BAh, the radio's default; its CI-V
    // baud rate is Auto by default.
    {.slot = 27, .name = "Icom IC-7110", .vendor = VoiceVendor::Icom, .voiceDigits = "7110",
     .model = RadioModel::Ic7110, .protocol = PROTO_CIV,
     .link = {.port = RadioPort::CivJack, .baud = 9600, .bauds = kCivBauds, .civAddr = 0xBA},
     .caps = kIc7110Caps, .settings = kIc7110Settings, .swrScale = kIcomSwr},
    {.slot = 70, .name = "NanoVNA", .vendor = VoiceVendor::NanoVna, .protocol = PROTO_NANOVNA,
     .link = {.port = RadioPort::UsbHost, .baud = 115200, .bauds = kNanoVnaBauds}},
};

constexpr size_t kProfileCount = sizeof(kProfiles) / sizeof(kProfiles[0]);

// --- Build-time checks ----------------------------------------------------------

constexpr bool slotsAscendAndAreUnique() {
  for (size_t i = 0; i < kProfileCount; ++i) {
    if (kProfiles[i].slot == 0) return false;
    if (i > 0 && kProfiles[i].slot <= kProfiles[i - 1].slot) return false;
  }
  return true;
}

constexpr bool defaultBaudsAreOffered() {
  for (const RadioProfile& p : kProfiles) {
    if (!p.link.bauds.contains(p.link.baud)) return false;
  }
  return true;
}

constexpr bool civRadiosHaveARadioAddress() {
  for (const RadioProfile& p : kProfiles) {
    if (p.protocol == PROTO_CIV && !civIsRadioAddress(p.link.civAddr)) return false;
  }
  return true;
}

constexpr bool asciiRadiosHaveFreqAndModeCommands() {
  for (const RadioProfile& p : kProfiles) {
    if (!isAsciiProtocol(p.protocol)) continue;
    const AsciiCommandSet& c = *p.commands;
    if (!c.freqGet[0] || !c.freqSetFormat[0] || !c.modeGet[0] || !c.modeSetFormat[0]) return false;
  }
  return true;
}

// ASCII and FT-8x7 radios send the mode as the radio's own code. A NanoVNA has no mode.
constexpr bool codedRadiosHaveModeCodes() {
  for (const RadioProfile& p : kProfiles) {
    if (p.protocol == PROTO_CIV || p.protocol == PROTO_NANOVNA) continue;
    if (!p.modes->lsb[0] || !p.modes->usb[0]) return false;
  }
  return true;
}

// Interpolation on a meter scale needs ascending raw values.
constexpr bool meterScalesAscend() {
  for (const RadioProfile& p : kProfiles) {
    if (!p.smeterScale.ascends() || !p.swrScale.ascends()) return false;
  }
  return true;
}

// Each radio's SWR answer is on its own scale; there is no generic one.
constexpr bool swrRadiosHaveAScale() {
  for (const RadioProfile& p : kProfiles) {
    if (p.caps.getSwr && p.swrScale.empty()) return false;
  }
  return true;
}

// An RF gain cap needs settings.rfGain, and that for the radio's protocol: 14 02 on CI-V, RG on ASCII.
constexpr bool rfGainCapsHaveAnEncoding() {
  for (const RadioProfile& p : kProfiles) {
    const RfGainEncoding enc = p.settings.rfGain;
    if (!p.caps.getRfGain && !p.caps.setRfGain && enc == RfGainEncoding::None) continue;
    if (!p.caps.getRfGain || enc == RfGainEncoding::None) return false;
    if ((enc == RfGainEncoding::Civ) != (p.protocol == PROTO_CIV)) return false;
    if (enc != RfGainEncoding::Civ && !isAsciiProtocol(p.protocol)) return false;
  }
  return true;
}

// A Kenwood's CTCSS tone is sent as its number in TN and CN, which only its table knows.
constexpr bool kenwoodCtcssCapsHaveATable() {
  for (const RadioProfile& p : kProfiles) {
    const bool ctcss = p.caps.getCtcss || p.caps.setCtcss;
    if (p.protocol == PROTO_KENWOOD_ASCII && ctcss && p.settings.kenwoodTone == KenwoodToneTable::None) return false;
  }
  return true;
}

static_assert(kProfileCount > 0, "no profiles");
static_assert(slotsAscendAndAreUnique(), "kProfiles: slots must be unique, above 0 and in ascending order");
static_assert(defaultBaudsAreOffered(), "kProfiles: a default baud is missing from that radio's bauds");
static_assert(civRadiosHaveARadioAddress(), "kProfiles: a CI-V radio's address is missing or reserved");
static_assert(asciiRadiosHaveFreqAndModeCommands(), "kProfiles: an ASCII radio lacks freq or mode commands");
// civModes is read on CI-V only; a mask without LSB and USB would leave mode select empty.
constexpr bool civModesOnCivOnly() {
  for (const RadioProfile& p : kProfiles) {
    if (!p.civModes) continue;
    if (p.protocol != PROTO_CIV) return false;
    if (!civModeOffered(p.civModes, 0x00) || !civModeOffered(p.civModes, 0x01)) return false;
  }
  return true;
}

// usbSerialIndex picks a USB host radio's CDC port; on a serial port it would mean nothing.
constexpr bool usbSettingsOnUsbOnly() {
  for (const RadioProfile& p : kProfiles) {
    if (p.link.port == RadioPort::UsbHost) continue;
    if (p.link.usbSerialIndex != 0) return false;
  }
  return true;
}

static_assert(codedRadiosHaveModeCodes(), "kProfiles: an ASCII or FT-8x7 radio lacks mode codes");
static_assert(civModesOnCivOnly(), "kProfiles: civModes is for CI-V radios, and must keep LSB and USB");
static_assert(usbSettingsOnUsbOnly(), "kProfiles: usbSerialIndex is for USB host radios");
static_assert(meterScalesAscend(), "kProfiles: a meter scale is not in ascending order");
static_assert(swrRadiosHaveAScale(), "kProfiles: a radio with getSwr has no swrScale");
static_assert(kenwoodCtcssCapsHaveATable(), "kProfiles: a Kenwood with CTCSS caps has no kenwoodTone table");
static_assert(rfGainCapsHaveAnEncoding(), "kProfiles: an RF gain cap without an encoding for its protocol");

}  // namespace

const RadioProfile* profileForSlot(uint8_t slot) {
  for (const RadioProfile& p : kProfiles) {
    if (p.slot == slot) return &p;
  }
  return nullptr;
}

size_t profileCount() { return kProfileCount; }

const RadioProfile& profileAt(size_t index) {
  return kProfiles[index < kProfileCount ? index : 0];
}

uint8_t adjacentProfileSlot(uint8_t slot, int direction) {
  if (direction > 0) {
    for (const RadioProfile& p : kProfiles) {
      if (p.slot > slot) return p.slot;
    }
    return kProfiles[0].slot;
  }
  if (direction < 0) {
    for (size_t i = kProfileCount; i-- > 0;) {
      if (kProfiles[i].slot < slot) return kProfiles[i].slot;
    }
    return kProfiles[kProfileCount - 1].slot;
  }
  return slot;
}

const char* radioModelName(RadioModel model) {
  switch (model) {
    case RadioModel::Generic: return "generic";
    case RadioModel::Ic7300: return "IC-7300";
    case RadioModel::Ic705: return "IC-705";
    case RadioModel::Ic7760: return "IC-7760";
    case RadioModel::Ic7100: return "IC-7100";
    case RadioModel::Ic7110: return "IC-7110";
    case RadioModel::Ts480: return "TS-480";
    case RadioModel::Ts2000: return "TS-2000";
    case RadioModel::Ft817: return "FT-817";
    case RadioModel::Ft818: return "FT-818";
    case RadioModel::Ft857: return "FT-857/897";
    case RadioModel::Ftdx10: return "FTDX10";
    case RadioModel::Qmx: return "QMX";
  }
  return "generic";
}

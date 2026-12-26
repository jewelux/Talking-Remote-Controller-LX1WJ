#pragma once

// Radio settings as HamTRC names them, whatever the protocol. No Arduino.h, so the host tests
// can build what uses them.

#include <stdint.h>

// AGC speeds. Not every radio has each: the Icoms have FAST, MID and SLOW, the FT-8x7 OFF, FAST,
// SLOW and AUTO.
enum class AgcMode : uint8_t { Off, Fast, Mid, Slow, Auto };

// CW break-in. On is break-in where CAT has no semi or full (Yaesu BI, the FT-8x7 menu).
enum class BreakInMode : uint8_t { Off, On, Semi, Full };

// The CW levels HamTRC reads and sets: the keyer speed in WPM, the pitch in Hz, the break-in delay
// in ms (0 is full break-in where the radio has it).
enum class CwLevel : uint8_t { Speed, Pitch, Delay };

// The receive DSP levels, noise reduction and noise blanker, the TX monitor's and the CW sidetone's,
// which the ASCII radios set the same way.
enum class RxLevel : uint8_t { Nr, Nb, Monitor, Sidetone };

// The receive filter values (rx_filter_codec.h, radio_features.h rxFilterLevel*): the IF shift,
// the width, the manual notch, contour and APF frequencies and the low and high cut in Hz, the
// cut slopes in dB/oct. A width of 0 is the radio's default (NORMAL), a cut of 0 is off.
enum class RxFilterLevel : uint8_t {
  IfShift, Width, NotchFreq, ContourFreq, ApfFreq, LowCut, HighCut, LowCutSlope, HighCutSlope,
};

// What the radio's RF/SQL knob does: RF gain, squelch, both, or (Icom) Auto: RF gain in SSB, CW and
// RTTY, squelch in AM and FM.
enum class RfSqlKnob : uint8_t { RfGain, Squelch, Auto, Both };

// The receive filter switches: narrow, contour and APF (audio peak filter).
enum class RxFilterSwitch : uint8_t { Narrow, Contour, Apf };

// The IC-7760's APF, off or on with its width, in the order of its 16 32 codes 00..03.
enum class ApfWidth : uint8_t { Off, Wide, Mid, Narrow };

// The width an Icom transmits SSB with, in the order of its 16 58 codes 00..02.
enum class TxBandwidth : uint8_t { Wide, Mid, Narrow };

// Whose EX menu items a Yaesu CAT radio has (yaesu_menu_codec.h).
enum class YaesuMenu : uint8_t { None, Ftdx10, Ftdx101, Ft891 };

// How a radio sends the receive filter settings its caps name (rx_filter_codec.h).
enum class RxFilterEncoding : uint8_t {
  None,
  Icom,          // 1A 03, the width as an index of the current filter (IC-7300, IC-705, IC-7760)
  YaesuFtdx10,   // SH00nn, IS00+nnnn, NA0, BP0, CO0, the EX cut menus of the FTDX10
  YaesuFtdx101,  // the same but the SSB width table and the EX menu numbers (main band)
  YaesuFt891,    // IS0 with an on digit, its 4-digit EX cut menus; no width (it depends on NA)
  KenwoodTs480,  // SL and SH, the slope tune cuts in SSB, FM and AM; FW, the width in CW and FSK
  KenwoodTs2000, // the same commands, but the TS-2000's high cuts (1400..5000 Hz in SSB and FM), and BP
  ElecraftBw,    // BWnnnn, the width in 10 Hz units (KX2)
};

// How a radio changes band (radio_band_codec.h).
enum class RadioBandEncoding : uint8_t {
  None,
  YaesuFtdx10,   // BSnn, 160 to 6 m
  YaesuFtdx101,  // the same and 4 m
  YaesuFt891,    // the same as the FTDX10 but no 60 m
  ElecraftKx2,   // BNnn, 80 to 10 m
  CivStackHf,    // the newest band stacking register, 1A 01 01..10 and 11 general (IC-7300, IC-7760)
  CivStackVhf,   // the same with 11 WFM, 12 air, 13 144, 14 430 and 15 general (IC-705, IC-7110)
  KenwoodHf,     // BU and BD, one band up or down (TS-480)
  KenwoodVhf,    // the same with 2 m and 70 cm (TS-2000)
};

// How a Kenwood numbers the CTCSS tones in TN and CN (cat_setting_codec.h kenwoodCtcssTone*).
enum class KenwoodToneTable : uint8_t {
  None,
  Ts2000,  // 01..38, the 38 EIA tones 67.0..250.3 Hz (no 69.3); it has DCS too (DQ, QC)
  Ts480,   // 00..41, 42 tones 67.0..254.1 Hz (with 69.3, 206.5, 229.1, 254.1); no DCS
};

// The repeater shift: simplex, or the TX frequency above or below.
enum class RptShift : uint8_t { Simplex, Plus, Minus };

// How an ASCII radio's GT sets AGC (cat_setting_codec.h). The Icoms all use 16 12.
enum class AgcEncoding : uint8_t {
  None,
  YaesuGt0,    // GT0n: 0 off, 1 fast, 2 mid, 3 slow, 4 auto; read 4..6 is auto (FTDX10/101, FT-891)
  KenwoodGt,   // GTnnn: 000 off, 001 fast, 002 slow (TS-480)
  // GTnnn: 000 off, 001..020 the time constant (TS-2000)
  KenwoodGtTime,
  ElecraftGt,  // GTnnn: 002 fast, 004 slow (KX2)
};

// How an ASCII radio's PA and RA read and set the preamp and the attenuator. The Icoms all use
// 16 02 and 11.
enum class FrontEndEncoding : uint8_t {
  None,
  Yaesu,    // PA0n, RA0n (FTDX10/101, FT-891)
  Kenwood,  // PAn, RAnn (TS-480, KX2); the TS-480 answers PAn0 and RAnn00,
            // the TS-2000 the sub receiver's setting in place of the zeros
};

// How an ASCII radio's PC reads and sets the RF power. The Icoms all use 14 0A.
enum class RfPowerEncoding : uint8_t {
  None,
  PcWatts,  // PCnnn in watts (FTDX10, FTDX101D, FT-891, TS-480, KX2); the KX2 may answer PCnnnx
};

// How a radio reads and sets the RF gain (cat_setting_codec.h rfGainScaleFor). HamTRC shows it in
// percent of the radio's range on every radio.
enum class RfGainEncoding : uint8_t {
  None,
  Civ,           // 14 02, 0000..0255 in BCD (IC-7300, IC-705, IC-7760)
  YaesuRg0,      // RG0nnn, 000..255 (FTDX10; FTDX101 main band)
  YaesuRg0Ft891, // RG0nnn, 000..030 (FT-891)
  KenwoodRg,     // RGnnn, 000..100 (TS-480)
  KenwoodRg255,  // RGnnn, 000..255 (TS-2000)
  ElecraftRg,    // RGnnn, 190..250 = -60..0 dB (KX2)
};

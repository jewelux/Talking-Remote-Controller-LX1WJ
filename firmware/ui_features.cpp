#include "ui_features.h"
#include "radio_catalog.h"
#include "radio_utils.h"
#include "rx_filter_codec.h"
#include "ui_speech.h"

const char* featureStatusText(FeatureStatus status) {
  switch (status) {
    case FeatureStatus::Unsupported: return "unsupported";
    case FeatureStatus::Experimental: return "experimental";
    case FeatureStatus::Timeout: return "timeout";
    case FeatureStatus::NoReply: return "no reply";
    case FeatureStatus::Failed: return "failed";
    case FeatureStatus::Invalid: return "invalid";
    case FeatureStatus::Unexpected: return "unexpected value";
    default: return "";
  }
}

String nrStateText(const NrState& state) {
  if (!state.on) return "NR OFF";
  if (state.level > 0) return String("NR ") + String((int)state.level);
  return "NR ON";
}

void speakNrState(const NrState& state) {
  if (!g_speechEnabled) return;
  if (state.level == 0) {
    speakTokenState("noisereduction", state.on);
    return;
  }
  speakLabel("noisereduction");
  playDigit(state.level);
}

String nbStateText(bool on) {
  return on ? "NB ON" : "NB OFF";
}

void speakNbState(bool on) {
  speakTokenState("noiseblanker", on);
}

String notchStateText(const NotchState& state) {
  if (!state.on) return "NOTCH OFF";
  switch (state.width) {
    case NOTCH_WIDTH_NAR: return "NOTCH NAR";
    case NOTCH_WIDTH_MID: return "NOTCH MID";
    case NOTCH_WIDTH_WIDE: return "NOTCH WIDE";
    default: return "NOTCH ON";
  }
}

// The width as its number: 1 NAR, 2 MID, 3 WIDE.
void speakNotchState(const NotchState& state) {
  if (!g_speechEnabled) return;
  speakLabel("notch filter");
  if (!state.on) {
    speakToken("off");
    return;
  }
  switch (state.width) {
    case NOTCH_WIDTH_NAR: playDigit(1); break;
    case NOTCH_WIDTH_MID: playDigit(2); break;
    case NOTCH_WIDTH_WIDE: playDigit(3); break;
    default: speakToken("on"); break;
  }
}

const char* agcModeName(AgcMode mode) {
  switch (mode) {
    case AgcMode::Fast: return "FAST";
    case AgcMode::Mid: return "MID";
    case AgcMode::Slow: return "SLOW";
    case AgcMode::Auto: return "AUTO";
    case AgcMode::Off: break;
  }
  return "OFF";
}

String agcText(AgcMode mode) {
  return String("AGC ") + agcModeName(mode);
}

void speakAgc(AgcMode mode) {
  if (!g_speechEnabled) return;
  speakLabel("agc");
  speakToken(agcModeName(mode));
}

const char* rxLevelName(RxLevel level) {
  switch (level) {
    case RxLevel::Nr: return "NRLEVEL";
    case RxLevel::Nb: return "NBLEVEL";
    case RxLevel::Monitor: return "MONLEVEL";
    case RxLevel::Sidetone: return "SIDETONE";
  }
  return "";
}

static const char* rxLevelLabel(RxLevel level) {
  switch (level) {
    case RxLevel::Nr: return "noisereduction";
    case RxLevel::Nb: return "noiseblanker";
    case RxLevel::Monitor: return "monitor";
    case RxLevel::Sidetone: return "sidetone";
  }
  return "";
}

String rxLevelText(RxLevel level, uint16_t value) {
  return String(rxLevelName(level)) + " " + String((int)value);
}

void speakRxLevel(RxLevel level, uint16_t value) {
  if (!g_speechEnabled) return;
  speakLabel(rxLevelLabel(level));
  speakDigitsAndPoint(String((int)value));
}

const char* rxFilterLevelName(RxFilterLevel level) {
  switch (level) {
    case RxFilterLevel::IfShift: return "IFSHIFT";
    case RxFilterLevel::Width: return "WIDTH";
    case RxFilterLevel::NotchFreq: return "NOTCHFREQ";
    case RxFilterLevel::ContourFreq: return "CONTOURFREQ";
    case RxFilterLevel::ApfFreq: return "APFFREQ";
    case RxFilterLevel::LowCut: return "HPF";
    case RxFilterLevel::HighCut: return "LPF";
    case RxFilterLevel::LowCutSlope: return "HPFSLOPE";
    case RxFilterLevel::HighCutSlope: return "LPFSLOPE";
  }
  return "";
}

// The IF shift and the APF are offsets, said and shown with their sign.
static bool rxFilterLevelSigned(RxFilterLevel level) {
  return level == RxFilterLevel::IfShift || level == RxFilterLevel::ApfFreq;
}

const char* rxFilterZeroWord(RxFilterLevel level) {
  if (level == RxFilterLevel::Width) return "NORMAL";
  if (level == RxFilterLevel::LowCut || level == RxFilterLevel::HighCut) return "OFF";
  return nullptr;
}

String rxFilterLevelText(RxFilterLevel level, int16_t value) {
  String text = String(rxFilterLevelName(level)) + " ";
  const char* zeroWord = rxFilterZeroWord(level);
  if (value == 0 && zeroWord) return text + zeroWord;
  if (rxFilterLevelIsSlope(level)) return text + String((int)value) + " dB/oct";
  if (rxFilterLevelSigned(level) && value > 0) text += "+";
  return text + String((int)value) + " Hz";
}

void speakRxFilterLevel(RxFilterLevel level, int16_t value) {
  if (!g_speechEnabled) return;
  switch (level) {
    case RxFilterLevel::IfShift: speakLabel("ifshift"); break;
    case RxFilterLevel::Width: speakLabel("filterwidth"); break;
    case RxFilterLevel::NotchFreq: speakLabel("notch frequency"); break;
    case RxFilterLevel::ContourFreq: speakLabel("contour frequency"); break;
    case RxFilterLevel::ApfFreq: speakLabel("apf"); break;
    case RxFilterLevel::LowCut: speakLabel("lowcut"); break;
    case RxFilterLevel::HighCut: speakLabel("highcut"); break;
    case RxFilterLevel::LowCutSlope: speakLabel("lowcut slope"); break;
    case RxFilterLevel::HighCutSlope: speakLabel("highcut slope"); break;
  }
  const char* zeroWord = rxFilterZeroWord(level);
  if (value == 0 && zeroWord) {
    speakToken(zeroWord);
    return;
  }
  if (value < 0) {
    speakToken("minus");
    playSilenceMs(60);
  }
  speakNumber(String(value < 0 ? -(int)value : (int)value));
  playSilenceMs(60);
  speakToken(rxFilterLevelIsSlope(level) ? "db" : "hertz");
}

const char* rxFilterSwitchName(RxFilterSwitch sw) {
  switch (sw) {
    case RxFilterSwitch::Narrow: return "NAR";
    case RxFilterSwitch::Contour: return "CONTOUR";
    case RxFilterSwitch::Apf: return "APF";
  }
  return "";
}

String rxFilterSwitchText(RxFilterSwitch sw, bool on) {
  return String(rxFilterSwitchName(sw)) + (on ? " ON" : " OFF");
}

void speakRxFilterSwitch(RxFilterSwitch sw, bool on) {
  switch (sw) {
    case RxFilterSwitch::Narrow: speakTokenState("narrow", on); break;
    case RxFilterSwitch::Contour: speakTokenState("contour", on); break;
    case RxFilterSwitch::Apf: speakTokenState("apf", on); break;
  }
}

const char* apfWidthName(ApfWidth width) {
  switch (width) {
    case ApfWidth::Wide: return "WIDE";
    case ApfWidth::Mid: return "MID";
    case ApfWidth::Narrow: return "NARROW";
    case ApfWidth::Off: break;
  }
  return "OFF";
}

String apfWidthText(ApfWidth width) {
  return String("APF ") + apfWidthName(width);
}

// The widths as digits, as the Icom notch says them: 1 narrow, 2 mid, 3 wide.
void speakApfWidth(ApfWidth width) {
  if (!g_speechEnabled) return;
  speakLabel("apf");
  switch (width) {
    case ApfWidth::Narrow: playDigit(1); break;
    case ApfWidth::Mid: playDigit(2); break;
    case ApfWidth::Wide: playDigit(3); break;
    case ApfWidth::Off: speakToken("off"); break;
  }
}

String tenthsText(uint16_t tenths) {
  return String((int)(tenths / 10)) + "." + String((int)(tenths % 10));
}

String ctcssText(uint16_t tenths) {
  return String("CTCSS ") + tenthsText(tenths) + " Hz";
}

void speakCtcss(uint16_t tenths) {
  if (!g_speechEnabled) return;
  speakLabel("ctcss");
  speakDigitsAndPoint(tenthsText(tenths));
}

// 23 -> "023".
static String dcsDigits(uint16_t code) {
  char digits[8] = "";
  snprintf(digits, sizeof(digits), "%03u", (unsigned)code);
  return digits;
}

String dcsText(uint16_t code) {
  return "DCS " + dcsDigits(code);
}

void speakDcs(uint16_t code) {
  if (!g_speechEnabled) return;
  speakLabel("dcs");
  speakCode(dcsDigits(code));
}

const char* rptShiftName(RptShift shift) {
  switch (shift) {
    case RptShift::Plus: return "PLUS";
    case RptShift::Minus: return "MINUS";
    case RptShift::Simplex: break;
  }
  return "SIMPLEX";
}

String rptShiftText(RptShift shift) {
  return String("RPT ") + rptShiftName(shift);
}

void speakRptShift(RptShift shift) {
  if (!g_speechEnabled) return;
  speakLabel("repeater");
  speakToken(shift == RptShift::Plus ? "plus" : shift == RptShift::Minus ? "minus" : "off");
}

String autoNotchText(const AutoNotchState& state) {
  if (!state.on) return "ANOTCH OFF";
  if (state.level > 0) return String("ANOTCH ") + String((int)state.level);
  return "ANOTCH ON";
}

void speakAutoNotch(const AutoNotchState& state) {
  if (!g_speechEnabled) return;
  if (state.level == 0) {
    speakTokenState("auto notch", state.on);
    return;
  }
  speakLabel("auto notch");
  playDigit(state.level);
}

String autoBeatCancelText(bool on) {
  return on ? "BEATCANCEL ON" : "BEATCANCEL OFF";
}

void speakAutoBeatCancel(bool on) {
  speakTokenState("beatcancel", on);
}

String panelLockText(bool on) {
  return on ? "PANELLOCK ON" : "PANELLOCK OFF";
}

String dataModeText(uint8_t mode) {
  if (mode && currentProfile().settings.dataModes > 1) return "DATAMODE " + String(mode);
  return mode ? "DATAMODE ON" : "DATAMODE OFF";
}

void speakDataMode(uint8_t mode) {
  if (!g_speechEnabled) return;
  if (!mode || currentProfile().settings.dataModes == 1) {
    speakTokenState("digi", mode != 0);
    return;
  }
  speakLabel("digi");
  playDigit(mode);
}

String roofingText(uint16_t hz) {
  return "ROOFING " + String(hz) + " Hz";
}

void speakRoofing(uint16_t hz) {
  if (!g_speechEnabled) return;
  speakLabel("filter");
  speakNumber(String(hz));
  playSilenceMs(60);
  speakToken("hertz");
}

String antennaText(uint8_t number) {
  return "ANTENNA " + String(number);
}

void speakAntenna(uint8_t number) {
  if (!g_speechEnabled) return;
  speakLabel("antenna");
  playDigit(number);
}

String bandText(const BandState& state) {
  if (!state.band) return "BAND --";
  return "BAND " + String(state.band) + (state.band == 70 ? " cm" : " m");
}

void speakBand(const BandState& state) {
  if (!g_speechEnabled) return;
  if (!state.band) {
    speakDigitsAndPoint(hzToMHzString3(state.hz));
    return;
  }
  speakLabel("band");
  speakNumber(String(state.band));
}

void speakPanelLock(bool on) {
  speakTokenState("front lock", on);
}

const char* rfSqlKnobName(RfSqlKnob knob) {
  switch (knob) {
    case RfSqlKnob::RfGain: return "RFGAIN";
    case RfSqlKnob::Squelch: return "SQL";
    case RfSqlKnob::Auto: return "AUTO";
    case RfSqlKnob::Both: return "RFSQL";
  }
  return "--";
}

String rfSqlKnobText(RfSqlKnob knob) {
  return String("KNOB ") + rfSqlKnobName(knob);
}

void speakRfSqlKnob(RfSqlKnob knob) {
  if (!g_speechEnabled) return;
  // "r f gain" and "squelch" say what they are, as on the FT-8x7.
  if (knob == RfSqlKnob::RfGain || knob == RfSqlKnob::Squelch) {
    speakToken(knob == RfSqlKnob::Squelch ? "squelch" : "r f gain");
    return;
  }
  speakLabel("r f squelch");
  speakToken(knob == RfSqlKnob::Auto ? "auto" : "both");
}

String attText(const AttState& state) {
  if (!state.on) return "ATT OFF";
  if (!state.db) return "ATT ON";
  return String("ATT ") + String((int)state.db) + " DB";
}

void speakAtt(const AttState& state) {
  if (!g_speechEnabled) return;
  if (!state.on || !state.db) {
    speakTokenState("attenuator", state.on);
    return;
  }
  speakLabel("attenuator");
  speakNumber(String((int)state.db));
}

String preampText(uint8_t level) {
  if (!level) return "PREAMP OFF";
  if (preampLevels() <= 1) return "PREAMP ON";
  return String("PREAMP ") + String((int)level);
}

void speakPreamp(uint8_t level) {
  if (!g_speechEnabled) return;
  if (!level || preampLevels() <= 1) {
    speakTokenState("preamplifier", level != 0);
    return;
  }
  speakLabel("preamplifier");
  playDigit(level);
}

String rfGainText(uint8_t percent) {
  return String("RFGAIN ") + String((int)percent);
}

void speakRfGain(uint8_t percent) {
  if (!g_speechEnabled) return;
  speakTokenPercent("r f gain", percent);
}

// 25 -> "2.5", 50 -> "5".
static String wattsText(uint16_t tenths) {
  String text = String((int)(tenths / 10));
  if (tenths % 10) text += "." + String((int)(tenths % 10));
  return text;
}

String rfPowerText(uint16_t tenths) {
  return String("RFPOWER ") + wattsText(tenths) + " W";
}

void speakRfPower(uint16_t tenths) {
  if (!g_speechEnabled) return;
  speakLabel("power");
  speakNumber(wattsText(tenths));
  playSilenceMs(60);
  speakToken("watts");
}

const char* breakInModeName(BreakInMode mode) {
  switch (mode) {
    case BreakInMode::On: return "ON";
    case BreakInMode::Semi: return "SEMI";
    case BreakInMode::Full: return "FULL";
    case BreakInMode::Off: break;
  }
  return "OFF";
}

String breakInText(BreakInMode mode) {
  return String("BK ") + breakInModeName(mode);
}

void speakBreakIn(BreakInMode mode) {
  if (!g_speechEnabled) return;
  speakLabel("breakin");
  speakToken(breakInModeName(mode));
}

String keyerText(bool on) {
  return on ? "KYR ON" : "KYR OFF";
}

void speakKeyer(bool on) {
  speakTokenState("keyer", on);
}

const char* cwLevelName(CwLevel level) {
  switch (level) {
    case CwLevel::Pitch: return "CWPITCH";
    case CwLevel::Delay: return "CWDELAY";
    case CwLevel::Speed: break;
  }
  return "CWSPEED";
}

String cwLevelText(CwLevel level, uint16_t value) {
  String text = String(cwLevelName(level)) + " ";
  if (level == CwLevel::Speed) return text + String(value) + " WPM";
  if (level == CwLevel::Pitch) return text + String(value) + " Hz";
  if (cwDelayInDots()) return text + tenthsText(value) + " dots";
  return text + (value == 0 ? String("FULL") : String(value) + " ms");
}

void speakCwLevel(CwLevel level, uint16_t value) {
  if (!g_speechEnabled) return;
  if (level == CwLevel::Speed) {
    speakLabel("cw speed");
    speakDigitsAndPoint(String(value));
    return;
  }
  speakLabel(level == CwLevel::Pitch ? "cw pitch" : "cw delay");
  // The Icom delay in dots, said without a unit.
  if (level == CwLevel::Delay && cwDelayInDots()) {
    speakDigitsAndPoint(tenthsText(value));
    return;
  }
  if (level == CwLevel::Delay && value == 0) {
    speakToken("full");
    return;
  }
  speakNumber(String(value));
  playSilenceMs(60);
  speakToken(level == CwLevel::Pitch ? "hertz" : "ms");
}

String alcText(uint8_t percent) {
  return String("ALC ") + String((int)percent) + "%";
}

void speakAlc(uint8_t percent) {
  speakTokenPercent("alc", percent);
}

String procStateText(bool on) {
  return on ? "PROC ON" : "PROC OFF";
}

void speakProcState(bool on) {
  speakTokenState("processor", on);
}

String procLevelText(uint8_t level) {
  return String("PROCLEVEL ") + String((int)level);
}

void speakProcLevel(uint8_t level) {
  if (!g_speechEnabled) return;
  speakLabel("processor level");
  speakDigitsAndPoint(String((int)level));
}

String micGainText(uint8_t level) {
  return String("MICGAIN ") + String((int)level);
}

void speakMicGain(uint8_t level) {
  if (!g_speechEnabled) return;
  speakLabel("micgain");
  speakDigitsAndPoint(String((int)level));
}

String voxStateText(bool on) {
  return on ? "VOX ON" : "VOX OFF";
}

void speakVoxState(bool on) {
  speakTokenState("vox", on);
}

String voxGainText(uint8_t level) {
  return String("VOXGAIN ") + String((int)level);
}

void speakVoxGain(uint8_t level) {
  if (!g_speechEnabled) return;
  speakLabel("voxgain");
  speakDigitsAndPoint(String((int)level));
}

String voxDelayText(uint16_t ms) {
  return String("VOXDELAY ") + String((int)ms) + " ms";
}

void speakVoxDelay(uint16_t ms) {
  if (!g_speechEnabled) return;
  speakLabel("voxdelay");
  speakNumber(String((int)ms));
  playSilenceMs(60);
  speakToken("ms");
}

static const char* toneTypeWord(YaesuToneType type) {
  return type == YaesuToneType::Ctcss ? "ctcss" : "dcs";
}

// "off", "ctcss", "dcs", or for a mixed mode the awaited type then the sent one
// ("ctcss rx dcs tx").
static String toneTypeWords(const YaesuToneMode& mode) {
  if (mode.isOff()) return "off";
  if (mode.mixed()) {
    return String(toneTypeWord(mode.rx)) + " rx " + toneTypeWord(mode.tx) + " tx";
  }
  return toneTypeWord(mode.type());
}

static const char* toneDirWord(const YaesuToneMode& mode) {
  if (mode.txOnly()) return "tx";
  if (mode.rxOnly()) return "rx";
  return mode.mixed() ? "split" : "both";
}

static String toneModeWords(const YaesuToneMode& mode) {
  if (mode.isOff() || mode.mixed()) return toneTypeWords(mode);
  return toneTypeWords(mode) + " " + toneDirWord(mode);
}

static String upper(String s) {
  s.toUpperCase();
  return s;
}

static void speakTone(const String& words) {
  if (!g_speechEnabled) return;
  speakLabel("tone");
  speakToken(words);
}

String toneTypeText(const YaesuToneMode& mode) {
  return upper(String("TONE ") + toneTypeWords(mode));
}

void speakToneType(const YaesuToneMode& mode) {
  speakTone(toneTypeWords(mode));
}

String toneDirText(const YaesuToneMode& mode) {
  if (mode.isOff()) return "TONE OFF";
  return upper(String("TONEDIR ") + toneDirWord(mode));
}

void speakToneDir(const YaesuToneMode& mode) {
  speakTone(mode.isOff() ? "off" : toneDirWord(mode));
}

String toneModeText(const YaesuToneMode& mode) {
  return upper(String("TONE ") + toneModeWords(mode));
}

void speakToneMode(const YaesuToneMode& mode) {
  speakTone(toneModeWords(mode));
}

String splitToneText(bool on) {
  return on ? "SPLITTONE ON" : "SPLITTONE OFF";
}

void speakSplitTone(bool on) {
  speakTokenState("split tone", on);
}

const char* ft8x7AgcName(YaesuAgc agc) {
  switch (agc) {
    case YaesuAgc::Fast: return "FAST";
    case YaesuAgc::Slow: return "SLOW";
    case YaesuAgc::Auto: return "AUTO";
    default: return "OFF";
  }
}

// The soft key label on the radio's display.
static const char* ft8x7SettingName(Ft8x7Setting setting) {
  switch (setting) {
    case Ft8x7Setting::Agc: return "AGC";
    case Ft8x7Setting::Ipo: return "IPO";
    case Ft8x7Setting::Att: return "ATT";
    case Ft8x7Setting::Nar: return "NAR";
    case Ft8x7Setting::Dbf: return "DBF";
    case Ft8x7Setting::BreakIn: return "BK";
    case Ft8x7Setting::Keyer: return "KYR";
    case Ft8x7Setting::RfPower: return "RFPOWER";
    case Ft8x7Setting::Menu: return "MENU";
    case Ft8x7Setting::Row: return "ROW";
    case Ft8x7Setting::IfShift: return "IFSHIFT";
    case Ft8x7Setting::NrLevel: return "NRLEVEL";
    case Ft8x7Setting::NbLevel: return "NBLEVEL";
    case Ft8x7Setting::BpfWidth: return "BPF";
    case Ft8x7Setting::LowCut: return "HPF";
    case Ft8x7Setting::HighCut: return "LPF";
    case Ft8x7Setting::MicEq: return "MICEQ";
    case Ft8x7Setting::Antenna: return "ANT";
    case Ft8x7Setting::CwSpeed: return "CWSPEED";
    case Ft8x7Setting::CwPitch: return "CWPITCH";
    case Ft8x7Setting::CwDelay: return "CWDELAY";
    case Ft8x7Setting::CwWeight: return "CWWEIGHT";
    case Ft8x7Setting::Sidetone: return "SIDETONE";
    case Ft8x7Setting::Qsk: return "QSK";
    case Ft8x7Setting::KeyReverse: return "KEYREV";
    case Ft8x7Setting::CwAutoMode: return "CWAUTO";
    case Ft8x7Setting::Paddle: return "PADDLE";
    case Ft8x7Setting::CwBfo: return "CWBFO";
    case Ft8x7Setting::Knob: return "KNOB";
    case Ft8x7Setting::AmFmDial: return "AMFMDIAL";
  }
  return "";
}

const char* ft857CwBfoName(Ft857CwBfo bfo) {
  switch (bfo) {
    case Ft857CwBfo::Usb: return "USB";
    case Ft857CwBfo::Lsb: return "LSB";
    default: return "AUTO";
  }
}

const char* ft8x7MicEqName(YaesuFt857MicEq eq) {
  switch (eq) {
    case YaesuFt857MicEq::Lpf: return "LPF";
    case YaesuFt857MicEq::Hpf: return "HPF";
    case YaesuFt857MicEq::Both: return "BOTH";
    default: return "OFF";
  }
}

// "LPF" -> "l p f"
static String spelledLetters(const char* name) {
  String spelled;
  for (const char* c = name; *c; ++c) {
    if (spelled.length()) spelled += ' ';
    spelled += *c;
  }
  return spelled;
}


const char* ft817PowerLevelName(Ft817PowerLevel level) {
  switch (level) {
    case Ft817PowerLevel::L3: return "L3";
    case Ft817PowerLevel::L2: return "L2";
    case Ft817PowerLevel::L1: return "L1";
    default: return "HIGH";
  }
}

void speakFt817PowerLevel(Ft817PowerLevel level) {
  if (!g_speechEnabled) return;
  if (level == Ft817PowerLevel::High) {
    speakToken("high");
    return;
  }
  speakToken("l");
  playDigit(level == Ft817PowerLevel::L1 ? 1 : level == Ft817PowerLevel::L2 ? 2 : 3);
}

String ft8x7SettingText(const Ft8x7SettingState& state) {
  String text = String(ft8x7SettingName(state.setting)) + " ";
  // The watts hold on an external supply only, so they are not said.
  if (state.setting == Ft8x7Setting::RfPower && state.hasPowerLevel) {
    return text + ft817PowerLevelName(state.powerLevel) + " (" + wattsText(state.wattsTenths) + " W)";
  }
  if (state.setting == Ft8x7Setting::RfPower) return text + wattsText(state.wattsTenths) + " W";
  if (state.setting == Ft8x7Setting::Agc) return text + ft8x7AgcName(state.agc);
  if (state.setting == Ft8x7Setting::Menu || state.setting == Ft8x7Setting::Row) return text + String((int)state.number);
  if (state.setting == Ft8x7Setting::NrLevel || state.setting == Ft8x7Setting::NbLevel) return text + String(state.value);
  if (state.setting == Ft8x7Setting::BpfWidth || state.setting == Ft8x7Setting::LowCut ||
      state.setting == Ft8x7Setting::HighCut) {
    return text + String(state.value) + " Hz";
  }
  if (state.setting == Ft8x7Setting::MicEq) return text + ft8x7MicEqName(state.micEq);
  if (state.setting == Ft8x7Setting::Antenna) return text + (state.on ? "REAR" : "FRONT");
  if (state.setting == Ft8x7Setting::Knob) return text + (state.on ? "SQL" : "RFGAIN");
  switch (state.setting) {
    case Ft8x7Setting::CwSpeed: return text + String(state.value) + " WPM";
    case Ft8x7Setting::CwPitch: return text + String(state.value) + " Hz";
    case Ft8x7Setting::CwDelay: return text + (state.value == 0 ? String("FULL") : String(state.value) + " ms");
    case Ft8x7Setting::CwWeight: return text + "1:" + tenthsText(state.value);
    case Ft8x7Setting::Sidetone: return text + String(state.value);
    case Ft8x7Setting::Qsk: return text + String(state.value) + " ms";
    case Ft8x7Setting::Paddle: return text + (state.on ? "MICKEY" : "ELEKEY");
    case Ft8x7Setting::CwBfo: return text + ft857CwBfoName(state.cwBfo);
    default: break;
  }
  return text + (state.on ? "ON" : "OFF");
}

// "c w speed 23", "c w pitch 700 hertz", "c w delay full", "c w delay 250 milliseconds",
// "c w weight 3 point 0", "side tone 50", "break in delay 10 milliseconds", "key reverse", "c w auto on",
// "paddle microphone keys", "c w beat oscillator u s b". True when state is one of them.
static bool speakFt8x7CwSetting(const Ft8x7SettingState& state) {
  switch (state.setting) {
    case Ft8x7Setting::CwSpeed:
      speakLabel("cw speed");
      speakDigitsAndPoint(String(state.value));
      return true;
    case Ft8x7Setting::CwPitch:
      speakLabel("cw pitch");
      speakNumber(String(state.value));
      playSilenceMs(60);
      speakToken("hertz");
      return true;
    case Ft8x7Setting::CwDelay:
      speakLabel("cw delay");
      if (state.value == 0) {
        speakToken("full");
        return true;
      }
      speakNumber(String(state.value));
      playSilenceMs(60);
      speakToken("ms");
      return true;
    case Ft8x7Setting::CwWeight:
      speakLabel("cw weight");
      speakDigitsAndPoint(tenthsText(state.value));
      return true;
    case Ft8x7Setting::Sidetone:
      speakLabel("sidetone");
      speakDigitsAndPoint(String(state.value));
      return true;
    case Ft8x7Setting::Qsk:
      speakLabel("breakin delay");
      speakNumber(String(state.value));
      playSilenceMs(60);
      speakToken("ms");
      return true;
    case Ft8x7Setting::KeyReverse:
      speakLabel("key");
      speakToken(state.on ? "reverse" : "normal");
      return true;
    case Ft8x7Setting::CwAutoMode:
      speakTokenState("cw auto", state.on);
      return true;
    case Ft8x7Setting::Paddle:
      speakLabel("paddle");
      speakToken(state.on ? "microphonekeys" : "electronickeyer");
      return true;
    case Ft8x7Setting::CwBfo:
      speakLabel("cw bfo");
      speakToken(state.cwBfo == Ft857CwBfo::Usb ? "usb" : state.cwBfo == Ft857CwBfo::Lsb ? "lsb" : "auto");
      return true;
    default: return false;
  }
}

void speakFt8x7Setting(const Ft8x7SettingState& state) {
  if (!g_speechEnabled) return;
  if (state.setting == Ft8x7Setting::RfPower && state.hasPowerLevel) {
    speakLabel("power");
    speakFt817PowerLevel(state.powerLevel);
    return;
  }
  if (state.setting == Ft8x7Setting::RfPower) {
    speakLabel("power");
    speakNumber(wattsText(state.wattsTenths));
    playSilenceMs(60);
    speakToken("watts");
    return;
  }
  if (state.setting == Ft8x7Setting::Menu || state.setting == Ft8x7Setting::Row) {
    speakLabel(state.setting == Ft8x7Setting::Menu ? "menu" : "row");
    speakDigitsAndPoint(String((int)state.number));
    return;
  }
  // "noise reduction level 8", "noise blanker level 50"
  if (state.setting == Ft8x7Setting::NrLevel || state.setting == Ft8x7Setting::NbLevel) {
    speakLabel(state.setting == Ft8x7Setting::NrLevel ? "noisereduction level" : "noiseblanker level");
    speakDigitsAndPoint(String(state.value));
    return;
  }
  // "low cut 300 hertz": the radio's HPF cutoff; high cut is its LPF. "cw filterwidth 240 hertz":
  // the DSP bandpass width.
  if (state.setting == Ft8x7Setting::BpfWidth || state.setting == Ft8x7Setting::LowCut ||
      state.setting == Ft8x7Setting::HighCut) {
    speakLabel(state.setting == Ft8x7Setting::BpfWidth ? "cw filterwidth"
               : state.setting == Ft8x7Setting::LowCut ? "lowcut"
                                                       : "highcut");
    speakNumber(String(state.value));
    playSilenceMs(60);
    speakToken("hertz");
    return;
  }
  // "tx equalizer high cut": the radio's LPF cuts the highs, its HPF the lows.
  if (state.setting == Ft8x7Setting::MicEq) {
    speakLabel("tx equalizer");
    switch (state.micEq) {
      case YaesuFt857MicEq::Lpf: speakToken("highcut"); break;
      case YaesuFt857MicEq::Hpf: speakToken("lowcut"); break;
      case YaesuFt857MicEq::Both: speakToken("both"); break;
      default: speakToken("off"); break;
    }
    return;
  }
  if (state.setting == Ft8x7Setting::Dbf) {
    speakTokenState("bandpassfilter", state.on);
    return;
  }
  if (state.setting == Ft8x7Setting::Nar) {
    speakTokenState("narrow", state.on);
    return;
  }
  // "antenna front", "antenna rear"
  if (state.setting == Ft8x7Setting::Antenna) {
    speakLabel("antenna");
    speakToken(state.on ? "rear" : "front");
    return;
  }
  // What the RF/SQL knob does: "squelch", "r f gain".
  if (state.setting == Ft8x7Setting::Knob) {
    speakToken(state.on ? "squelch" : "r f gain");
    return;
  }
  if (state.setting == Ft8x7Setting::AmFmDial) {
    speakTokenState("am fm dial", state.on);
    return;
  }
  // No "shift" word yet: printed only.
  if (state.setting == Ft8x7Setting::IfShift) return;
  if (speakFt8x7CwSetting(state)) return;
  if (state.setting == Ft8x7Setting::Agc) {
    speakLabel("agc");
    speakToken(ft8x7AgcName(state.agc));
    return;
  }
  // IPO bypasses the preamp: "IPO on" is "preamplifier off".
  if (state.setting == Ft8x7Setting::Ipo) {
    speakTokenState("preamplifier", !state.on);
    return;
  }
  if (state.setting == Ft8x7Setting::Att) {
    speakTokenState("attenuator", state.on);
    return;
  }
  if (state.setting == Ft8x7Setting::BreakIn || state.setting == Ft8x7Setting::Keyer) {
    speakTokenState(state.setting == Ft8x7Setting::Keyer ? "keyer" : "breakin", state.on);
    return;
  }
  speakTokenState(spelledLetters(ft8x7SettingName(state.setting)), state.on);
}

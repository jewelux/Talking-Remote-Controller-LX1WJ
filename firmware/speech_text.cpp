#include "speech_text.h"

#include <stdio.h>
#include <string.h>

// Letters are spelled with spaces. "a" is always the letter, never the article,
// which espeak-ng reads for a lone "a" in a phrase.
#define LETTER_A "eh"

static const SpeechText kSpeechTexts[] = {
  // Digits
  {"zero", "zero"}, {"one", "one"}, {"two", "two"}, {"three", "three"}, {"four", "four"},
  {"five", "five"}, {"six", "six"}, {"seven", "seven"}, {"eight", "eight"}, {"nine", "nine"},
  {"point", "point"},

  // Tens (S-meter dB over S9)
  {"ten", "ten"}, {"twenty", "twenty"}, {"thirty", "thirty"}, {"forty", "forty"}, {"fifty", "fifty"},
  {"sixty", "sixty"},

  // Letters
  {"a", LETTER_A}, {"b", "b"}, {"c", "c"}, {"d", "d"}, {"e", "e"}, {"f", "f"}, {"g", "g"}, {"h", "h"},
  {"i", "i"}, {"j", "j"}, {"k", "k"}, {"l", "l"}, {"m", "m"}, {"n", "n"}, {"o", "o"}, {"p", "p"},
  {"q", "q"}, {"r", "r"}, {"s", "s"}, {"t", "t"}, {"u", "u"}, {"v", "v"}, {"w", "w"}, {"x", "x"},
  {"y", "y"}, {"z", "z"},

  // Letter abbreviations
  {"agc", LETTER_A " g c"}, {"alc", LETTER_A " l c"}, {"am", LETTER_A " m"}, {"cw", "c w"}, {"cwr", "c w r"},
  {"dcs", "d c s"}, {"ctcss", "c t c s s"}, {"fm", "f m"}, {"wfm", "w f m"}, {"gt", "g t"},
  {"id", "i d"}, {"if", "i f"}, {"lsb", "l s b"}, {"usb", "u s b"}, {"pa", "p " LETTER_A},
  {"ps", "p s"}, {"ptt", "p t t"},
  {"rtty", "r t t y"}, {"rttyr", "r t t y r"}, {"rtty_r", "r t t y r"}, {"rx", "r x"}, {"swr", "s w r"},
  {"tx", "t x"}, {"vfo", "v f o"}, {"vfoa", "v f o " LETTER_A}, {"vfob", "v f o b"},

  // Abbreviations said in full
  {"apf", "audio peak filter"}, {"bfo", "beat oscillator"}, {"civaddress", "c i five address"},
  {"db", "decibels"}, {"ifshift", "i f shift"}, {"ms", "milliseconds"}, {"pbt", "passband tuning"},
  {"pbt1", "passband tuning one"}, {"pbt2", "passband tuning two"}, {"xit", "zit"},

  // Core control words
  {"auto", "auto"}, {"band", "band"}, {"bank", "bank"}, {"baud", "baud"}, {"both", "both"},
  {"cancel", "cancel"}, {"choose", "choose"}, {"down", "down"}, {"equals", "equals"}, {"error", "error"},
  {"experimental", "experimental"}, {"fast", "fast"}, {"focus", "focus"}, {"frequency", "frequency"},
  {"help", "help"}, {"hertz", "hertz"}, {"high", "high"}, {"kilohertz", "kilohertz"}, {"level", "level"},
  {"lock", "lock"}, {"maximum", "maximum"}, {"megahertz", "megahertz"}, {"menu", "menu"}, {"mid", "mid"},
  {"minimum", "minimum"}, {"minus", "minus"}, {"mode", "mode"}, {"next", "next"}, {"normal", "normal"},
  {"notavailable", "not available"}, {"off", "off"}, {"ok", "okay"}, {"on", "on"}, {"only", "only"},
  {"percent", "percent"}, {"please", "please"}, {"plus", "plus"}, {"power", "power"}, {"profile", "profile"},
  {"reset", "reset"}, {"round", "round"}, {"row", "row"}, {"semi", "semi"}, {"slow", "slow"},
  {"speed", "speed"}, {"stack", "stack"}, {"step", "step"}, {"sync", "sink"}, {"thankyou", "thank you"},
  {"timeout", "time out"}, {"up", "up"}, {"verbose", "verbose"}, {"voice", "voice"}, {"volume", "volume"}, {"watts", "watts"},

  // Synthesizer voices
  {"espeak", "espeak"}, {"male", "male"}, {"female", "female"},

  // Radio operating words
  {"antenna", "antenna"}, {"attenuator", "attenuator"}, {"bandwidth", "bandwidth"},
  {"beatcancel", "beat cancel"}, {"compression", "compression"}, {"control", "control"}, {"dial", "dial"},
  {"digi", "didgy"}, {"fine", "fine"}, {"front", "front"}, {"gain", "gain"},
  {"main", "main"}, {"micgain", "mike gain"}, {"monitor", "monitor"},
  {"packet", "packet"}, {"preamplifier", "preamplifier"}, {"processor", "processor"}, {"rear", "rear"},
  {"repeater", "repeater"}, {"rit", "rit"}, {"satellite", "satellite"}, {"s_meter", "s meter"}, {"split", "split"},
  {"squelch", "squelch"}, {"sub", "sub"}, {"text", "text"}, {"tone", "tone"},
  {"transceive", "transceive"}, {"transceiver", "transceiver"},
  {"tune", "tune"}, {"tuner", "tuner"}, {"vox", "vox"}, {"voxdelay", "vox delay"}, {"voxgain", "vox gain"},

  // CW menus
  {"breakin", "break in"}, {"delay", "delay"}, {"electronickeyer", "electronic keyer"},
  {"full", "full"}, {"key", "key"}, {"keyer", "keyer"},
  {"microphonekeys", "microphone keys"}, {"paddle", "paddle"}, {"pitch", "pitch"}, {"reverse", "reverse"}, {"sidetone", "side tone"},
  {"weight", "weight"},

  // Filter and DSP
  {"bandpassfilter", "band pass filter"}, {"contour", "contour"}, {"equalizer", "equalizer"},
  {"filter", "filter"}, {"filtershape", "filter shape"}, {"filshape", "filter shape"},
  {"filterwidth", "filter width"}, {"filwidth", "filter width"}, {"highcut", "high cut"},
  {"lowcut", "low cut"}, {"narrow", "narrow"}, {"noiseblanker", "noise blanker"},
  {"noisereduction", "noise reduction"}, {"notch", "notch"}, {"notchfilter", "notch filter"},
  {"sharp", "sharp"}, {"slope", "slope"}, {"soft", "soft"},

  // Vendors
  {"elecraft", "ellacraft"}, {"icom", "eye com"}, {"kenwood", "kenwood"}, {"xiegu", "shi egu"},
  {"yaesu", "yaysoo"},
};

static constexpr size_t kSpeechTextCount = sizeof(kSpeechTexts) / sizeof(kSpeechTexts[0]);

bool speechTextAt(size_t i, SpeechText* out) {
  if (i >= kSpeechTextCount) return false;
  *out = kSpeechTexts[i];
  return true;
}

const char* speechTextFind(const char* token) {
  for (const SpeechText& t : kSpeechTexts) {
    if (strcmp(t.token, token) == 0) return t.text;
  }
  return nullptr;
}

static bool appendWord(char* out, size_t outSize, const char* word) {
  const size_t used = strlen(out);
  const int n = snprintf(out + used, outSize - used, "%s%s", used ? " " : "", word);
  return n >= 0 && (size_t)n < outSize - used;
}

// 1..999
static bool appendHundreds(char* out, size_t outSize, unsigned value) {
  static const char* const kSmall[] = {
    "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
    "ten", "eleven", "twelve", "thirteen", "fourteen", "fifteen", "sixteen", "seventeen", "eighteen", "nineteen"};
  static const char* const kTens[] = {"", "", "twenty", "thirty", "forty", "fifty", "sixty", "seventy", "eighty", "ninety"};
  bool ok = true;
  if (value >= 100) {
    ok = appendWord(out, outSize, kSmall[value / 100]) && appendWord(out, outSize, "hundred");
    value %= 100;
  }
  if (value >= 20) {
    ok = ok && appendWord(out, outSize, kTens[value / 10]);
    value %= 10;
  }
  if (value) ok = ok && appendWord(out, outSize, kSmall[value]);
  return ok;
}

bool speechNumberText(uint32_t value, char* out, size_t outSize) {
  if (!outSize) return false;
  out[0] = '\0';
  if (value >= 1000000000u) return false;
  if (value == 0) return appendWord(out, outSize, "zero");
  bool ok = true;
  if (value >= 1000000u) ok = appendHundreds(out, outSize, value / 1000000u) && appendWord(out, outSize, "million");
  value %= 1000000u;
  if (value >= 1000u) {
    ok = ok && appendHundreds(out, outSize, value / 1000u) && appendWord(out, outSize, "thousand");
  }
  value %= 1000u;
  if (value) ok = ok && appendHundreds(out, outSize, value);
  return ok;
}

bool speechTextClean(const char* in, char* out, size_t outSize) {
  size_t n = 0;
  bool any = false;
  for (; *in && n + 1 < outSize; ++in) {
    char c = *in;
    if (c == '_') c = ' ';
    if (c < ' ' || c > '~' || c == '[' || c == ']') continue;
    if (c != ' ') any = true;
    out[n++] = c;
  }
  out[n] = '\0';
  return any;
}

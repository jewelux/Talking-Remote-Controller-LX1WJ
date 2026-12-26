#include "elecraft_codec.h"

#include <stdio.h>
#include <string.h>

namespace {

// Text in a fixed buffer; ok() is false once something did not fit.
class TextBuilder {
 public:
  TextBuilder(char* out, size_t size) : out_(out), size_(size), ok_(out && size) {
    if (ok_) out_[0] = '\0';
  }

  void add(char c) {
    const char text[] = {c, '\0'};
    add(text);
  }

  void add(const char* text) {
    const size_t n = strlen(text);
    if (!ok_ || length_ + n >= size_) {
      ok_ = false;
      return;
    }
    memcpy(out_ + length_, text, n + 1);
    length_ += n;
  }

  // Drops the spaces at both ends; whether everything fitted.
  bool finishTrimmed() {
    if (!ok_) return false;
    size_t first = 0;
    while (out_[first] == ' ') ++first;
    while (length_ > first && out_[length_ - 1] == ' ') --length_;
    memmove(out_, out_ + first, length_ - first);
    out_[length_ - first] = '\0';
    return true;
  }

 private:
  char* out_;
  size_t size_;
  size_t length_ = 0;
  bool ok_;
};

struct Substitute {
  char from;
  const char* to;
};

template <size_t N>
void addSubstituted(TextBuilder& text, const Substitute (&table)[N], char c) {
  for (const Substitute& s : table) {
    if (s.from == c) {
      text.add(s.to);
      return;
    }
  }
  text.add(c);
}

// Table 3, bit 7 cleared: what the 7-segment VFO A line shows for a character.
constexpr Substitute kVfoASubstitutes[] = {
    {'<', "l"}, {'>', "-"}, {'@', " "}, {'K', "H"}, {'M', "N"}, {'Q', "O"},      {'V', "U"},
    {'W', "I"}, {'X', "c"}, {'Z', "c"}, {'[', "r"}, {'\\', "lambda"},
};

constexpr Substitute kVfoBSubstitutes[] = {
    {'a', "ant"},  {'b', "u"},     {'c', "0"}, {'e', "sigma"}, {'f', "<-"}, {'g', "->"}, {'h', "II"},
    {'i', "1"},    {'j', "delta"}, {'k', "delta"}, {'l', "1"}, {'m', "m"},  {'n', "w"},
};

// The bars of an EQ band, lowest first.
constexpr char kEqBars[] = "_=>]^";

}  // namespace

bool elecraftMenuIsEq(uint16_t menu) {
  return menu == 8 || menu == 9;
}

bool elecraftVfoADisplayDecode(const uint8_t* chars, bool eqMenu, char* out, size_t size) {
  TextBuilder text(out, size);
  for (size_t i = 0; i < kElecraftDisplayChars; ++i) {
    const char c = (char)(chars[i] & 0x7F);
    if (c < ' ') return false;
    if (chars[i] & 0x80) text.add('.');
    const char* bar = eqMenu ? strchr(kEqBars, c) : nullptr;
    if (!bar) {
      addSubstituted(text, kVfoASubstitutes, c);
      continue;
    }
    const int level = (int)(bar - kEqBars) - 2;
    char number[8];
    snprintf(number, sizeof(number), level ? "%+d " : "%d ", level);
    text.add(number);
  }
  return text.finishTrimmed();
}

bool elecraftVfoBDisplayDecode(const char* reply, char* out, size_t size) {
  TextBuilder text(out, size);
  for (; *reply && *reply != ';'; ++reply) addSubstituted(text, kVfoBSubstitutes, *reply);
  return text.finishTrimmed();
}

bool elecraftTextCountDecode(const uint8_t* header, size_t& receivedOut) {
  for (size_t i = 0; i < kElecraftTextHeaderBytes; ++i) {
    if (header[i] < '0' || header[i] > '9') return false;
  }
  const size_t received = (size_t)(header[1] - '0') * 10 + (header[2] - '0');
  if (received > kElecraftTextMaxChars) return false;
  receivedOut = received;
  return true;
}

bool elecraftIfCenterDecode(const char* text, uint16_t& hzOut) {
  if (text[0] != ' ') return false;
  uint16_t hz = 0;
  for (size_t i = 1; i <= 4; ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    hz = (uint16_t)(hz * 10 + (text[i] - '0'));
  }
  if (text[5] != '\0' && text[5] != ';') return false;
  hzOut = hz;
  return true;
}

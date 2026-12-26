#include "radio_band_codec.h"

#include <stdio.h>

namespace {

struct Band {
  uint8_t name;
  uint32_t lowHz;
  uint32_t highHz;
  int8_t yaesu;     // BS; -1 none
  int8_t elecraft;  // BN; -1 none
};

// Ascending in frequency.
constexpr Band kBands[] = {
    {160, 1800000, 1999999, 0, 0},      {80, 3400000, 4099999, 1, 1},      {60, 5200000, 5499999, 2, 2},
    {40, 6900000, 7499999, 3, 3},       {30, 9900000, 10499999, 4, 4},     {20, 13900000, 14499999, 5, 5},
    {17, 17900000, 18499999, 6, 6},     {15, 20900000, 21499999, 7, 7},    {12, 24400000, 25099999, 8, 8},
    {10, 28000000, 29999999, 9, 9},     {6, 50000000, 54000000, 10, 10},   {4, 70000000, 70999999, 17, -1},
    {2, 144000000, 148000000, -1, -1},  {70, 420000000, 450000000, -1, -1},
};

const Band* bandNamed(uint8_t name) {
  for (const Band& band : kBands) {
    if (band.name == name) return &band;
  }
  return nullptr;
}

// The bands with a register of their own; the last row of each table takes every other frequency.
struct StackBand {
  uint8_t code;
  const char* label;
  uint32_t lowHz;
  uint32_t highHz;
};

constexpr StackBand kStackHf[] = {
    {0x01, "1.8", 1800000, 1999999}, {0x02, "3.5", 3400000, 4099999},   {0x03, "7", 6900000, 7499999},
    {0x04, "10", 9900000, 10499999}, {0x05, "14", 13900000, 14499999},  {0x06, "18", 17900000, 18499999},
    {0x07, "21", 20900000, 21499999}, {0x08, "24", 24400000, 25099999}, {0x09, "28", 28000000, 29999999},
    {0x10, "50", 50000000, 54000000},
};

constexpr StackBand kStackVhf[] = {
    {0x11, "WFM", 74800000, 107999999},
    {0x12, "AIR", 108000000, 136999999},
    {0x13, "144", 144000000, 148000000},
    {0x14, "430", 420000000, 450000000},
};

bool isCivStack(RadioBandEncoding encoding) {
  return encoding == RadioBandEncoding::CivStackHf || encoding == RadioBandEncoding::CivStackVhf;
}

uint8_t generalCode(RadioBandEncoding encoding) { return encoding == RadioBandEncoding::CivStackVhf ? 0x15 : 0x11; }

template <typename Match>
const StackBand* findStackBand(RadioBandEncoding encoding, Match match) {
  for (const StackBand& band : kStackHf) {
    if (match(band)) return &band;
  }
  if (encoding != RadioBandEncoding::CivStackVhf) return nullptr;
  for (const StackBand& band : kStackVhf) {
    if (match(band)) return &band;
  }
  return nullptr;
}

}  // namespace

uint8_t bandAt(uint64_t hz) {
  for (const Band& band : kBands) {
    if (hz >= band.lowHz && hz <= band.highHz) return band.name;
  }
  return 0;
}

uint32_t bandLowHz(uint8_t name) {
  const Band* band = bandNamed(name);
  return band ? band->lowHz : 0;
}

bool bandSelectable(RadioBandEncoding encoding, uint8_t name) {
  const Band* band = bandNamed(name);
  if (!band) return false;
  switch (encoding) {
    case RadioBandEncoding::None: return false;
    case RadioBandEncoding::YaesuFtdx10: return band->yaesu >= 0 && name != 4;
    case RadioBandEncoding::YaesuFtdx101: return band->yaesu >= 0;
    case RadioBandEncoding::YaesuFt891: return band->yaesu >= 0 && name != 4 && name != 60;
    // The KX2 has 80 to 10 m.
    case RadioBandEncoding::ElecraftKx2: return band->elecraft >= 0 && name != 160 && name != 6;
    // 60 and 4 m have no register of their own.
    case RadioBandEncoding::CivStackHf: return name >= 6 && name != 60 && name != 70;
    case RadioBandEncoding::CivStackVhf: return name != 60 && name != 4;
    case RadioBandEncoding::KenwoodHf: return name >= 6 && name != 60 && name != 70;
    case RadioBandEncoding::KenwoodVhf: return name != 60 && name != 4;
  }
  return false;
}

uint8_t bandNext(RadioBandEncoding encoding, uint64_t hz, int8_t dir) {
  uint8_t below = 0;
  for (const Band& band : kBands) {
    if (!bandSelectable(encoding, band.name)) continue;
    if (dir > 0 && band.lowHz > hz) return band.name;
    if (band.highHz < hz) below = band.name;
  }
  return dir > 0 ? 0 : below;
}

bool bandSelectCommand(RadioBandEncoding encoding, uint8_t name, char* out, size_t size) {
  if (!bandSelectable(encoding, name)) return false;
  const Band* band = bandNamed(name);
  int written = 0;
  switch (encoding) {
    case RadioBandEncoding::YaesuFtdx10:
    case RadioBandEncoding::YaesuFtdx101:
    case RadioBandEncoding::YaesuFt891: written = snprintf(out, size, "BS%02d;", (int)band->yaesu); break;
    case RadioBandEncoding::ElecraftKx2: written = snprintf(out, size, "BN%02d;", (int)band->elecraft); break;
    default: return false;
  }
  return written > 0 && (size_t)written < size;
}

bool civBandStackCode(RadioBandEncoding encoding, uint64_t hz, uint8_t& codeOut) {
  if (!isCivStack(encoding)) return false;
  const StackBand* band =
      findStackBand(encoding, [hz](const StackBand& b) { return hz >= b.lowHz && hz <= b.highHz; });
  codeOut = band ? band->code : generalCode(encoding);
  return true;
}

const char* civBandStackLabel(RadioBandEncoding encoding, uint8_t code) {
  if (!isCivStack(encoding)) return "?";
  if (code == generalCode(encoding)) return "GENE";
  const StackBand* band = findStackBand(encoding, [code](const StackBand& b) { return b.code == code; });
  return band ? band->label : "?";
}

uint8_t civBandStackDataMode(RadioBandEncoding encoding, uint8_t value) {
  return encoding == RadioBandEncoding::CivStackHf ? value >> 4 : value;
}

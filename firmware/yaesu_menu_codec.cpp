#include "yaesu_menu_codec.h"

#include <stdio.h>
#include <string.h>

namespace {

// Items by the start of their number, the first match deciding.
struct ItemRule {
  const char* prefix;
  YaesuMenuAccess access;
};

struct MenuTable {
  size_t itemDigits;
  const ItemRule* rules;
  size_t ruleCount;
};

using enum YaesuMenuAccess;

// Group 05, EXTENSION SETTING, is actions without a value: SD card save, load and format, firmware
// update, calibration, resets. The rest: 232C RATE, CAT RATE and CAT RTS (the FTDX101 also TUNER/232C
// SELECT).
constexpr ItemRule kFtdx10Rules[] = {
    {"030106", ReadOnly}, {"030108", ReadOnly}, {"030110", ReadOnly},
    {"01", ReadWrite}, {"02", ReadWrite}, {"03", ReadWrite}, {"04", ReadWrite}, {"05", Blocked},
};
constexpr ItemRule kFtdx101Rules[] = {
    {"030108", ReadOnly}, {"030109", ReadOnly}, {"030111", ReadOnly}, {"030113", ReadOnly},
    {"01", ReadWrite}, {"02", ReadWrite}, {"03", ReadWrite}, {"04", ReadWrite}, {"05", Blocked},
};
// 0506 CAT RATE, 0508 CAT RTS, 17 RESET, 18 the versions.
constexpr ItemRule kFt891Rules[] = {
    {"0506", ReadOnly}, {"0508", ReadOnly}, {"17", Blocked}, {"18", ReadOnly},
    {"00", Invalid}, {"19", Invalid}, {"0", ReadWrite}, {"1", ReadWrite},
};

template <size_t N>
constexpr MenuTable tableOf(size_t itemDigits, const ItemRule (&rules)[N]) {
  return {itemDigits, rules, N};
}

MenuTable menuTable(YaesuMenu menu) {
  switch (menu) {
    case YaesuMenu::Ftdx10: return tableOf(6, kFtdx10Rules);
    case YaesuMenu::Ftdx101: return tableOf(6, kFtdx101Rules);
    case YaesuMenu::Ft891: return tableOf(4, kFt891Rules);
    case YaesuMenu::None: break;
  }
  return {0, nullptr, 0};
}

bool allDigits(const char* text) {
  if (!*text) return false;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') return false;
  }
  return true;
}

}  // namespace

YaesuMenuAccess yaesuMenuAccess(YaesuMenu menu, const char* item) {
  const MenuTable table = menuTable(menu);
  if (!table.itemDigits || strlen(item) != table.itemDigits || !allDigits(item)) return Invalid;
  for (size_t i = 0; i < table.ruleCount; ++i) {
    const ItemRule& rule = table.rules[i];
    if (strncmp(item, rule.prefix, strlen(rule.prefix)) == 0) return rule.access;
  }
  return Invalid;
}

bool yaesuMenuValueEncode(const char* current, int32_t value, char* out, size_t size) {
  const bool isSigned = current[0] == '+' || current[0] == '-';
  if (!allDigits(current + (isSigned ? 1 : 0)) || (value < 0 && !isSigned)) return false;
  const size_t width = strlen(current);
  if (width > kYaesuMenuValueMaxChars) return false;
  const int written = snprintf(out, size, isSigned ? "%+0*ld" : "%0*ld", (int)width, (long)value);
  return written > 0 && (size_t)written == width && (size_t)written < size;
}

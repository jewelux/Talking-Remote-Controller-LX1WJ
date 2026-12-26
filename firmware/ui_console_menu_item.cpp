#include "ui_console_menu_item.h"

#include "radio_catalog.h"
#include "radio_features.h"
#include "ui_console.h"
#include "ui_console_internal.h"
#include "ui_speech.h"

namespace {

bool hasMenuItems() { return currentProfile().settings.menu != YaesuMenu::None; }

const char* exampleItem() { return currentProfile().settings.menu == YaesuMenu::Ft891 ? "0501" : "030107"; }

void printUsage() {
  Serial.print("MENUITEM -> use the item number of the CAT manual, e.g. MENUITEM? ");
  Serial.print(exampleItem());
  Serial.print(" or MENUITEM ");
  Serial.print(exampleItem());
  Serial.println(" <value>");
}

// Why item is not read or, with set, not set; false when it can be.
bool reportNoAccess(const String& item, bool set) {
  const char* why = nullptr;
  switch (yaesuMenuAccess(currentProfile().settings.menu, item.c_str())) {
    case YaesuMenuAccess::Invalid:
      printUsage();
      return true;
    case YaesuMenuAccess::Blocked: why = "a reset, SD card or service item, which HamTRC never sends"; break;
    case YaesuMenuAccess::ReadOnly: why = set ? "read only here: a version, or the CAT link itself" : nullptr; break;
    case YaesuMenuAccess::ReadWrite: break;
  }
  if (!why) return false;
  reportNotAvailable(("MENUITEM " + item + " -> not available (" + why + ")").c_str());
  return true;
}

bool reply(FeatureStatus status, const String& item, const MenuItemValue& value) {
  const String label = "MENUITEM " + item;
  return replyFeature(status, label.c_str(), value,
                      [&label](const MenuItemValue& now) { return label + " = " + now.text; },
                      [](const MenuItemValue& now) {
                        speakLabel("menu");
                        speakCharacters(now.text);
                      });
}

// A whole number with an optional sign.
bool parseValue(const String& text, int32_t& out) {
  const char* start = text.c_str();
  char* end = nullptr;
  const long value = strtol(start, &end, 10);
  if (end == start || *end) return false;
  out = (int32_t)value;
  return true;
}

}  // namespace

bool handleConsoleMenuItem(const String&, const String& upper) {
  const bool query = upper.startsWith("MENUITEM?");
  if (!query && !upper.startsWith("MENUITEM ")) return false;
  if (!hasMenuItems()) return reportFeatureFailure(FeatureStatus::Unsupported, "MENUITEM");
  String rest = upper.substring(9);
  rest.trim();
  const int space = rest.indexOf(' ');
  // The FT-891 writes its item numbers with a dash, 05-01.
  String item = space < 0 ? rest : rest.substring(0, space);
  item.replace("-", "");
  MenuItemValue value;
  if (query) {
    if (space >= 0) {
      printUsage();
      return true;
    }
    if (reportNoAccess(item, false)) return true;
    return reply(menuItemQuery(item.c_str(), value), item, value);
  }
  String argument = space < 0 ? String() : rest.substring(space + 1);
  argument.trim();
  int32_t wanted = 0;
  if (!parseValue(argument, wanted)) {
    printUsage();
    return true;
  }
  if (reportNoAccess(item, true)) return true;
  return reply(menuItemSet(item.c_str(), wanted, value), item, value);
}

void printMenuItemHelp() {
  if (!hasMenuItems()) return;
  helpLine("MENUITEM? <item> | MENUITEM <item> <value>  (any menu item, by its EX number in the CAT manual)");
}

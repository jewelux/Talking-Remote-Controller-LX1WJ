#pragma once

#include <Arduino.h>

// MENUITEM? <item> and MENUITEM <item> <value>: a menu item of a Yaesu CAT radio, by its number in the CAT
// manual's EX table (radio_features.h menuItemQuery).
bool handleConsoleMenuItem(const String& line, const String& upper);
// The help lines, on a radio that has it.
void printMenuItemHelp();

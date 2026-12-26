#pragma once

#include <Arduino.h>

// What only the Kenwoods have: FINE, TUNINGLOCK?, SAT? and CTRL?.
bool handleConsoleKenwoodStatus(const String& line, const String& upper);
// The help lines for what the radio has.
void printKenwoodStatusHelp();

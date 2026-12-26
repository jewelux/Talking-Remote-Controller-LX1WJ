#pragma once

#include <Arduino.h>

// What only the Elecraft KX2 has: DISPLAY?, TEXT and IFCENTER.
bool handleConsoleKx2(const String& line, const String& upper);
// The help lines, on the KX2.
void printKx2Help();

#pragma once

#include <Arduino.h>

// What the radio does while it transmits: XIT, COMP?, TXBW and SWRWATCH.
bool handleConsoleTxState(const String& line, const String& upper);
// The help lines for what the radio has, but SWRWATCH, which is with SWR?.
void printTxStateHelp();

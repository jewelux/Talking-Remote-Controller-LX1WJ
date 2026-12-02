#pragma once

#include <Arduino.h>

// Extra debug output on the console (UART socket). Off: standalone operation matters more.
static const bool ENABLE_DEBUG_LOG = false;

inline bool debugLogEnabled() {
  return ENABLE_DEBUG_LOG;
}

#define DBG_PRINT(x) do { if (debugLogEnabled()) Serial.print(x); } while (0)
#define DBG_PRINTLN(x) do { if (debugLogEnabled()) Serial.println(x); } while (0)

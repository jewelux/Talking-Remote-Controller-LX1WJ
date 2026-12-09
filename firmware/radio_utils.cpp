#include "radio_utils.h"

#include "radio_frequency.h"
#include "radio_types.h"

String hzToMHzString3(uint64_t hz) {
  // Delegates to RadioFrequency so display and speech share one formatter.
  // Now renders full 10 Hz resolution with trailing zeros stripped
  // (e.g. 14123450 -> "14.12345", 14250000 -> "14.25").
  return RadioFrequency::fromHz(hz).toString();
}

uint8_t smRawToS(int32_t raw) {
  if (SMETER_RAW_AT_S9 <= SMETER_RAW_AT_S0) return 0;
  if (raw <= SMETER_RAW_AT_S0) return 0;
  if (raw >= SMETER_RAW_AT_S9) return 9;
  float t = float(raw - SMETER_RAW_AT_S0) / float(SMETER_RAW_AT_S9 - SMETER_RAW_AT_S0);
  int s = (int)(t * 9.0f + 0.5f);
  if (s < 0) s = 0;
  if (s > 9) s = 9;
  return (uint8_t)s;
}

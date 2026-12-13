#pragma once

// The Kenwood replies that carry more than one setting: IF (the status) and AC (the antenna
// tuner). No Arduino.h, so the host tests (tests/cat) can build it.

#include <stdint.h>

// What HamTRC uses of an IF reply.
struct KenwoodStatus {
  int32_t ritHz = 0;  // the offset that RIT and XIT share
  bool ritOn = false;
  bool xitOn = false;
  bool tx = false;
  bool split = false;
};

// A whole IF reply, "IF" to ';', 38 characters (the TS-480 PC command reference, the TS-2000
// command table, Hamlib kenwood.c). False on anything else; out is then unchanged.
bool kenwoodStatusDecode(const char* reply, KenwoodStatus& out);

// What follows "AC": the tuner in the receive path, in the transmit path, and the state of a
// tune, one digit each. On is the transmit path (Hamlib kenwood.c). False on anything else.
bool kenwoodTunerDecode(const char* digits, bool& onOut);

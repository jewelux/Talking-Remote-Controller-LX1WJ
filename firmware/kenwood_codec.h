#pragma once

// The Kenwood replies that carry more than one setting: IF (the status), AC (the antenna tuner),
// SA (the satellite mode) and DC (the bands). No Arduino.h, so the host tests (tests/cat) can build it.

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

// The TS-2000's satellite mode. The rest counts with it on.
struct KenwoodSatellite {
  bool on = false;
  bool uplinkOnSub = false;  // else on the main transceiver, with the downlink on the sub-receiver
  bool controlOnSub = false;
  bool trace = false;
  bool traceReverse = false;
};
// What follows "SA": on, the satellite memory channel, uplink, control, trace, trace reverse, the MULTI/CH
// control, one character each, then the channel name (the TS-2000 PC control command table and the
// HamPod Kenwood firmware; Hamlib has the first). False on anything else.
bool kenwoodSatelliteDecode(const char* fields, KenwoodSatellite& out);

// Which of the TS-2000's two receivers transmits and has the controls.
struct KenwoodBands {
  bool txOnSub = false;
  bool controlOnSub = false;
};
// What follows "DC": the two, one digit each, 0 main and 1 sub (the same table; HamPod reads the first).
bool kenwoodBandsDecode(const char* digits, KenwoodBands& out);

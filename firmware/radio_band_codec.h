#pragma once

// The ham bands and how each radio's band commands name them. No Arduino.h, so the host tests
// (tests/cat) can build it.
//
// Sources: the FTDX10, FTDX101 and FT-891 CAT manuals (BS), the Elecraft programmer's reference
// (BN), the IC-7300, IC-705, IC-7110 and IC-7760 CI-V guides (1A 01), Hamlib newcat.c; the data mode
// in a register also CHIRP icomciv.py.

#include <stddef.h>
#include <stdint.h>

#include "radio_setting_types.h"

// The band hz is in, by its name: 160..2 in metres and 70 for 70 cm; 0 outside the bands. The
// ranges are those of the Icom band stacking registers, a little wider than the bands.
uint8_t bandAt(uint64_t hz);
// The lowest frequency of band in those ranges; 0 for no band.
uint32_t bandLowHz(uint8_t band);

// Whether a radio of encoding can be sent to band (bandSelectCommand, civBandStackCode or, on a
// Kenwood, stepping to it).
bool bandSelectable(RadioBandEncoding encoding, uint8_t band);

// The next band above (dir 1) or below (dir -1) the frequency hz that a radio of encoding can be
// sent to; 0 at the end. From inside a band its neighbour, from outside the nearest one.
uint8_t bandNext(RadioBandEncoding encoding, uint64_t hz, int8_t dir);

// Yaesu BSnn; and Elecraft BNnn;. False where the radio has no such command or band.
bool bandSelectCommand(RadioBandEncoding encoding, uint8_t band, char* out, size_t size);

// An Icom band stacking register (1A 01): its band code, two BCD digits as the byte sent, and
// label, the MHz as the radio shows them ("50", "GENE"). False where encoding is not an Icom's.
bool civBandStackCode(RadioBandEncoding encoding, uint64_t hz, uint8_t& codeOut);
const char* civBandStackLabel(RadioBandEncoding encoding, uint8_t code);
// The data mode, 0 off, in the byte after the filter: all of it on the IC-705 and IC-7110, the upper
// digit on the IC-7300 and IC-7760, whose lower one is the tone type.
uint8_t civBandStackDataMode(RadioBandEncoding encoding, uint8_t value);

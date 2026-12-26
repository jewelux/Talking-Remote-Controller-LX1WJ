#pragma once

// The Elecraft KX2 commands that no other radio has (the K3S/K3/KX3/KX2 programmer's reference): its
// display, the text it decodes, and the passband's center frequency.

#include "radio_globals.h"

// What the display shows (DS and DB, caps.getDisplay), as text. Each buffer kElecraftDisplayTextSize
// (elecraft_codec.h). In a menu the VFO B line is the entry and the VFO A line its value; the HamPod
// Elecraft firmware reads DS too.
bool elecraftQueryVfoADisplay(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs);
bool elecraftQueryVfoBDisplay(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs);

// The CW or data characters decoded since the last read (TB, caps.getDecodedText; the HamPod Elecraft
// firmware reads it too), which the read takes out of the radio. Text decode has to be on at the radio.
// out holds kElecraftTextMaxChars and the end.
bool elecraftQueryDecodedText(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs);

// The audio center frequency of the passband in Hz (IS, caps.getIfCenter; flrig and the HamPod Elecraft
// firmware have it too). A set is changed by the radio to what the mode allows: hzOut is what it took.
bool elecraftQueryIfCenter(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs);
bool elecraftSetIfCenter(const RadioProfile& sp, uint16_t hz, uint16_t& hzOut);
// To the mode's own center, no shift.
bool elecraftResetIfCenter(const RadioProfile& sp, uint16_t& hzOut);

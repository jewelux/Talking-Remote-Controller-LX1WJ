#pragma once

#include "radio_globals.h"

#include "ascii_reply.h"

// Reads one reply line, up to and with its ';' (or up to a line end). False on a timeout, and on
// a line longer than AsciiReply holds.
bool asciiPacketReadLine(AsciiReply& out, uint32_t timeoutMs);
bool asciiPacketSendCommand(const char* cmd);

// For the replies that are not a line of plain text (the Elecraft DS and TB). Skips up to and with
// prefix; then the next n bytes, whatever they are. False on a timeout.
bool asciiPacketSkipTo(const char* prefix, uint32_t timeoutMs);
bool asciiPacketReadBytes(uint8_t* out, size_t n, uint32_t timeoutMs);

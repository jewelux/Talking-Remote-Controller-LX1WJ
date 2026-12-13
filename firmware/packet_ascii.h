#pragma once

#include "radio_globals.h"

#include "ascii_reply.h"

// Reads one reply line, up to and with its ';' (or up to a line end). False on a timeout, and on
// a line longer than AsciiReply holds.
bool asciiPacketReadLine(AsciiReply& out, uint32_t timeoutMs);
bool asciiPacketSendCommand(const char* cmd);

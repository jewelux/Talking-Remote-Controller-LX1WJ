#include "packet_ascii.h"

#include "transport_serial.h"

bool asciiPacketReadLine(AsciiReply& out, uint32_t timeoutMs) {
  out.clear();
  clearRadioReplyTimeout();
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    while (serialTransportAvailable()) {
      char c = (char)serialTransportRead();
      if (c == ';') {
        out.append(c);
        return !out.overflowed();
      }
      if (c == '\r' || c == '\n') {
        if (out.length()) return !out.overflowed();
        continue;
      }
      if ((uint8_t)c < 32 || (uint8_t)c > 126) continue;
      out.append(c);
    }
    delay(1);
  }
  if (out.length()) return !out.overflowed();
  markRadioReplyTimeout();
  return false;
}

bool asciiPacketSendCommand(const char* cmd) {
  if (!cmd || !cmd[0]) return false;
  serialTransportFlushInput();
  serialTransportPrint(cmd);
  serialTransportFlushOutput();
  return true;
}

bool asciiPacketReadBytes(uint8_t* out, size_t n, uint32_t timeoutMs) {
  clearRadioReplyTimeout();
  const uint32_t start = millis();
  size_t got = 0;
  while (got < n) {
    if (serialTransportAvailable()) {
      out[got++] = (uint8_t)serialTransportRead();
    } else if (millis() - start >= timeoutMs) {
      markRadioReplyTimeout();
      return false;
    } else {
      delay(1);
    }
  }
  return true;
}

bool asciiPacketSkipTo(const char* prefix, uint32_t timeoutMs) {
  const uint32_t start = millis();
  const char* next = prefix;
  while (*next) {
    const uint32_t elapsed = millis() - start;
    uint8_t c = 0;
    if (!asciiPacketReadBytes(&c, 1, elapsed < timeoutMs ? timeoutMs - elapsed : 0)) return false;
    if (c == (uint8_t)*next) ++next;
    else next = c == (uint8_t)*prefix ? prefix + 1 : prefix;
  }
  return true;
}

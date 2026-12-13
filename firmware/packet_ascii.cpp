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

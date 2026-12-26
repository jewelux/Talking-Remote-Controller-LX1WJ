#include "protocol_ops_elecraft.h"

#include "elecraft_codec.h"
#include "packet_ascii.h"
#include "protocol_ascii.h"
#include "protocol_ops_ascii_internal.h"

namespace {

bool hasCap(const RadioProfile& sp, bool cap) { return sp.protocol == PROTO_ELECRAFT_ASCII && cap; }

// MN: whether the radio is in an EQ menu, whose VFO A line is bar graphs.
bool queryInEqMenu(bool& inEqOut, uint32_t timeoutMs) {
  AsciiReply line;
  uint64_t menu = 0;
  if (!transactAsciiCommand("MN;", line, "MN", timeoutMs) || !parseAsciiUnsignedResponse(line, "MN", menu)) return false;
  inEqOut = elecraftMenuIsEq((uint16_t)menu);
  return true;
}

}  // namespace

bool elecraftQueryVfoADisplay(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs) {
  if (!hasCap(sp, sp.caps.getDisplay)) return false;
  bool inEq = false;
  uint8_t reply[kElecraftDisplayReplyBytes];
  return queryInEqMenu(inEq, timeoutMs) && asciiPacketSendCommand("DS;") && asciiPacketSkipTo("DS", timeoutMs) &&
         asciiPacketReadBytes(reply, sizeof(reply), timeoutMs) && elecraftVfoADisplayDecode(reply, inEq, out, size);
}

bool elecraftQueryVfoBDisplay(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs) {
  AsciiReply line;
  return hasCap(sp, sp.caps.getDisplay) && transactAsciiCommand("DB;", line, "DB", timeoutMs) &&
         elecraftVfoBDisplayDecode(line.c_str() + 2, out, size);
}

bool elecraftQueryDecodedText(const RadioProfile& sp, char* out, size_t size, uint32_t timeoutMs) {
  if (!hasCap(sp, sp.caps.getDecodedText)) return false;
  uint8_t header[kElecraftTextHeaderBytes];
  size_t count = 0;
  if (!asciiPacketSendCommand("TB;") || !asciiPacketSkipTo("TB", timeoutMs) ||
      !asciiPacketReadBytes(header, sizeof(header), timeoutMs) || !elecraftTextCountDecode(header, count) ||
      count >= size || !asciiPacketReadBytes((uint8_t*)out, count, timeoutMs)) {
    return false;
  }
  out[count] = '\0';
  for (char* c = out; *c; ++c) {
    if (*c < ' ' || *c > '~') *c = ' ';
  }
  return true;
}

bool elecraftQueryIfCenter(const RadioProfile& sp, uint16_t& hzOut, uint32_t timeoutMs) {
  AsciiReply line;
  return hasCap(sp, sp.caps.getIfCenter) && transactAsciiCommand("IS;", line, "IS", timeoutMs) &&
         elecraftIfCenterDecode(line.c_str() + 2, hzOut);
}

bool elecraftSetIfCenter(const RadioProfile& sp, uint16_t hz, uint16_t& hzOut) {
  if (!hasCap(sp, sp.caps.setIfCenter) || hz < kElecraftIfCenterMinHz || hz > kElecraftIfCenterMaxHz) return false;
  char cmd[10];
  snprintf(cmd, sizeof(cmd), "IS %04u;", (unsigned)hz);
  return asciiSendSimpleCommand(cmd) && elecraftQueryIfCenter(sp, hzOut, kCatReplyTimeoutMs);
}

bool elecraftResetIfCenter(const RadioProfile& sp, uint16_t& hzOut) {
  return hasCap(sp, sp.caps.setIfCenter) && asciiSendSimpleCommand("IS 9999;") &&
         elecraftQueryIfCenter(sp, hzOut, kCatReplyTimeoutMs);
}

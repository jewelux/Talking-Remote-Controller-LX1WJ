#include "protocol_ascii.h"

#include "cat_setting_codec.h"
#include "packet_ascii.h"
#include "debug_log.h"
#include "ft8x7_model.h"

#include <strings.h>

bool transactAsciiCommand(const char* cmd, AsciiReply& out, const char* expectPrefix, uint32_t timeoutMs) {
  if (!asciiPacketSendCommand(cmd)) return false;
  if (!asciiPacketReadLine(out, timeoutMs)) return false;
  out.trim();
  if (expectPrefix && expectPrefix[0] && !out.startsWith(expectPrefix)) {
    DBG_PRINT("[PROTO] unexpected ASCII reply: ");
    DBG_PRINTLN(out.c_str());
    return false;
  }
  return true;
}

// The field after prefix, up to ';'; false when the line does not start with prefix or the field
// is empty.
static bool asciiValueAfter(const AsciiReply& line, const char* prefix, char* out, size_t outSize) {
  if (!prefix || !prefix[0] || !line.startsWith(prefix)) return false;
  return line.field(strlen(prefix), out, outSize) && out[0];
}

bool parseAsciiUnsignedResponse(const AsciiReply& line, const char* prefix, uint64_t& valueOut) {
  char digits[24];
  if (!asciiValueAfter(line, prefix, digits, sizeof(digits))) return false;
  for (const char* c = digits; *c; ++c) {
    if (*c < '0' || *c > '9') return false;
  }
  valueOut = strtoull(digits, nullptr, 10);
  return true;
}

bool parseAsciiSignedResponse(const AsciiReply& line, const char* prefix, int32_t& valueOut) {
  char digits[24];
  if (!asciiValueAfter(line, prefix, digits, sizeof(digits))) return false;
  // An optional sign, then digits only.
  const char* first = digits + (digits[0] == '+' || digits[0] == '-');
  if (!*first) return false;
  for (const char* c = first; *c; ++c) {
    if (*c < '0' || *c > '9') return false;
  }
  valueOut = (int32_t)strtol(digits, nullptr, 10);
  return true;
}

const char* profileModeCodeForInternal(const RadioProfile& sp, uint8_t mode) {
  const char* code = nullptr;
  switch (mode) {
    case 0x00: code = sp.modes->lsb; break;
    case 0x01: code = sp.modes->usb; break;
    case 0x02: code = sp.modes->am; break;
    case 0x03: code = sp.modes->cw; break;
    case 0x04: code = sp.modes->rtty; break;
    case 0x05: code = sp.modes->fm; break;
    case 0x07: code = sp.modes->cwr; break;
    case 0x08: code = sp.modes->rttyR; break;
    case 0x11: code = sp.modes->digi; break;
    case 0x12: code = sp.modes->pkt; break;
    default: break;
  }
  return code && code[0] ? code : nullptr;
}

// True when the radio reported the profile's code; an empty profile code (a mode the radio
// lacks) matches nothing.
static bool isModeCode(const char* reported, const char* profileCode) {
  return profileCode && profileCode[0] && strcasecmp(reported, profileCode) == 0;
}

bool profileInternalModeForCode(const RadioProfile& sp, const char* code, uint8_t& modeOut) {
  if (!code || !code[0]) return false;
  if (isModeCode(code, sp.modes->lsb)) { modeOut = 0x00; return true; }
  if (isModeCode(code, sp.modes->usb)) { modeOut = 0x01; return true; }
  if (isModeCode(code, sp.modes->am)) { modeOut = 0x02; return true; }
  if (isModeCode(code, sp.modes->cw)) { modeOut = 0x03; return true; }
  if (isModeCode(code, sp.modes->rtty)) { modeOut = 0x04; return true; }
  if (isModeCode(code, sp.modes->fm)) { modeOut = 0x05; return true; }
  if (isModeCode(code, sp.modes->cwr)) { modeOut = 0x07; return true; }
  if (isModeCode(code, sp.modes->rttyR)) { modeOut = 0x08; return true; }
  if (isModeCode(code, sp.modes->digi)) { modeOut = 0x11; return true; }
  if (isModeCode(code, sp.modes->pkt)) { modeOut = 0x12; return true; }
  if (isModeCode(code, sp.modes->wfm)) { modeOut = 0x06; return true; }
  if (sp.protocol == PROTO_YAESU_FTDX_ASCII && yaesuNewcatReadOnlyMode(code, modeOut)) return true;
  if (ft8x7ModelFor(sp.model) == Ft8x7Model::Ft857) {
    // FT-857/897 may report additional undocumented bytes depending on
    // installed filters and packet handling (PKT as 0xFC, read here without the top bit).
    if (strcasecmp(code, "3F") == 0) { modeOut = 0x03; return true; }
    if (strcasecmp(code, "7C") == 0) { modeOut = 0x12; return true; }
  }
  return false;
}

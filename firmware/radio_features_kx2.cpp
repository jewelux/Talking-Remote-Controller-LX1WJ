#include "radio_features.h"

#include "protocol_ops_elecraft.h"
#include "radio_features_internal.h"

// With EXPERIMENTAL ON every radio has the cap.
static bool hasKx2Cap(bool RadioCapabilities::*cap) {
  return currentProtocolType() == PROTO_ELECRAFT_ASCII && currentProfile().caps.*cap;
}

FeatureStatus displayQuery(RadioDisplay& out) {
  if (!hasKx2Cap(&RadioCapabilities::getDisplay)) return FeatureStatus::Unsupported;
  const RadioProfile& sp = currentProfile();
  return readStatus(elecraftQueryVfoADisplay(sp, out.lineA, sizeof(out.lineA), kCatReplyTimeoutMs) &&
                    elecraftQueryVfoBDisplay(sp, out.lineB, sizeof(out.lineB), kCatReplyTimeoutMs));
}

FeatureStatus decodedTextQuery(DecodedText& out) {
  if (!hasKx2Cap(&RadioCapabilities::getDecodedText)) return FeatureStatus::Unsupported;
  return readStatus(elecraftQueryDecodedText(currentProfile(), out.text, sizeof(out.text), kCatReplyTimeoutMs));
}

FeatureStatus ifCenterQuery(uint16_t& hzOut) {
  if (!hasKx2Cap(&RadioCapabilities::getIfCenter)) return FeatureStatus::Unsupported;
  return readStatus(elecraftQueryIfCenter(currentProfile(), hzOut, kCatReplyTimeoutMs));
}

FeatureStatus ifCenterSet(uint16_t hz, uint16_t& hzOut) {
  if (!hasKx2Cap(&RadioCapabilities::setIfCenter)) return FeatureStatus::Unsupported;
  if (hz < kElecraftIfCenterMinHz || hz > kElecraftIfCenterMaxHz) return FeatureStatus::Invalid;
  return writeStatus(elecraftSetIfCenter(currentProfile(), hz, hzOut));
}

FeatureStatus ifCenterReset(uint16_t& hzOut) {
  if (!hasKx2Cap(&RadioCapabilities::setIfCenter)) return FeatureStatus::Unsupported;
  return writeStatus(elecraftResetIfCenter(currentProfile(), hzOut));
}

FeatureStatus ifCenterStep(int delta, uint16_t& hzOut) {
  uint16_t now = 0;
  const FeatureStatus status = ifCenterQuery(now);
  if (status != FeatureStatus::Ok) return status;
  const int next = constrain((int)now + delta, (int)kElecraftIfCenterMinHz, (int)kElecraftIfCenterMaxHz);
  return ifCenterSet((uint16_t)next, hzOut);
}

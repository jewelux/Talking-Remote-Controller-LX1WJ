#include "radio_watch.h"

#include "radio_catalog.h"
#include "radio_monitor.h"
#include "radio_protocol.h"
#include "radio_state.h"
#include "ui_features.h"
#include "ui_speech.h"

namespace {

// The loop waits for each reply, so the keys do too.
constexpr uint32_t kTimeoutMs = 250;
constexpr uint8_t kBackoffAfterFailures = 3;
constexpr uint32_t kBackoffMs = 3000;

// A watch: on or off, and when its next read is due, seldom while the radio does not answer.
class Watch {
 public:
  explicit constexpr Watch(uint32_t intervalMs) : intervalMs_(intervalMs) {}

  bool on() const { return on_; }
  void set(bool on) {
    on_ = on;
    failures_ = 0;
  }

  bool takeDue() {
    if (!on_ || pollingHeld()) return false;
    const uint32_t now = millis();
    if (now - lastMs_ < (failures_ >= kBackoffAfterFailures ? kBackoffMs : intervalMs_)) return false;
    lastMs_ = now;
    return true;
  }

  // Whether the radio answered; returns ok.
  bool note(bool ok) {
    if (ok) failures_ = 0;
    else if (failures_ < kBackoffAfterFailures) ++failures_;
    return ok;
  }

 private:
  uint32_t intervalMs_;
  uint32_t lastMs_ = 0;
  uint8_t failures_ = 0;
  bool on_ = false;
};

Watch s_swrWatch(400);
Watch s_textWatch(2000);  // the KX2 keeps 40 characters, more than any mode sends in that time

// The SWR said last in this transmission, in tenths; 0 before the first.
uint16_t s_saidSwrTenths = 0;

bool swrWatchSupported() {
  const RadioProfile& sp = currentProfile();
  return sp.caps.getSwr && sp.caps.getRxTx && !sp.swrScale.empty();
}

bool textWatchSupported() {
  return currentProtocolType() == PROTO_ELECRAFT_ASCII && currentProfile().caps.getDecodedText;
}

void announceSwr(uint16_t tenths) {
  const String swr = tenthsText(tenths);
  Serial.println("SWR " + swr);
  if (s_saidSwrTenths == 0) speakLabel("swr");
  speakDigitsAndPoint(swr);
  s_saidSwrTenths = tenths;
}

void pollSwrWatch() {
  if (!swrWatchSupported() || !s_swrWatch.takeDue()) return;
  bool tx = false;
  if (!s_swrWatch.note(queryRxTxStatus(tx, kTimeoutMs))) return;
  if (!tx) {
    s_saidSwrTenths = 0;
    return;
  }
  // One value at a time: the next is read once this one is said, so it is never an old one.
  if (!speechIdle()) return;
  int32_t raw = 0;
  if (!s_swrWatch.note(querySWRRaw(raw, kTimeoutMs))) return;
  const uint16_t tenths = swrTenthsFromRaw(currentProfile().swrScale, raw);
  if (tenths == s_saidSwrTenths) return;
  // The meter falls back to 1.0 when the transmission ends, which may have been before it was read.
  if (!queryRxTxStatus(tx, kTimeoutMs) || !tx) return;
  rememberLiveSwr(raw, millis());
  announceSwr(tenths);
}

void pollTextWatch() {
  if (!textWatchSupported() || !s_textWatch.takeDue()) return;
  DecodedText received;
  if (s_textWatch.note(decodedTextQuery(received) == FeatureStatus::Ok) && received.text[0]) {
    Serial.println(String("TEXT ") + received.text);
  }
}

FeatureStatus watchQuery(const Watch& watch, bool supported, bool& on) {
  if (!supported) return FeatureStatus::Unsupported;
  on = watch.on();
  return FeatureStatus::Ok;
}

FeatureStatus watchSet(Watch& watch, bool supported, bool on) {
  if (!supported) return FeatureStatus::Unsupported;
  watch.set(on);
  return FeatureStatus::Ok;
}

}  // namespace

FeatureStatus swrWatchQuery(bool& on) { return watchQuery(s_swrWatch, swrWatchSupported(), on); }

FeatureStatus swrWatchSet(bool on) {
  s_saidSwrTenths = 0;
  return watchSet(s_swrWatch, swrWatchSupported(), on);
}

FeatureStatus textWatchQuery(bool& on) { return watchQuery(s_textWatch, textWatchSupported(), on); }
FeatureStatus textWatchSet(bool on) { return watchSet(s_textWatch, textWatchSupported(), on); }

void pollWatchesIfDue() {
  pollSwrWatch();
  pollTextWatch();
}

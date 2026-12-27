#include "ui_console_tx_state.h"

#include "radio_catalog.h"
#include "radio_features.h"
#include "radio_protocol.h"
#include "radio_watch.h"
#include "ui_console.h"
#include "ui_console_internal.h"
#include "ui_speech.h"

namespace {

// XIT? gives the offset too; it is RIT's, set with RIT <Hz>.
bool handleXitQuery() {
  bool on = false;
  if (reportFeatureFailure(xitQuery(on), "XIT?")) return true;
  int32_t offset = 0;
  const bool known = queryRitOffsetHz(offset, kCatReplyTimeoutMs);
  Serial.println(String(on ? "XIT ON" : "XIT OFF") + (known ? " " + String(offset) + " Hz" : String()));
  speakOffsetState("xit", on, known ? offset : 0);
  return true;
}

bool handleXit(SwitchCommand command) {
  if (command == SwitchCommand::Query) return handleXitQuery();
  bool on = command == SwitchCommand::On;
  const FeatureStatus status = command == SwitchCommand::Toggle ? xitToggle(on) : xitSet(on);
  return replyFeature(status, "XIT", on, [](bool now) { return now ? "XIT ON" : "XIT OFF"; },
                      [](bool now) { speakTokenState("xit", now); });
}

bool handleComp() {
  bool tx = true;
  if (currentProfile().caps.getComp && queryRxTxStatus(tx) && !tx) {
    reportMeterInReceive("COMP", "compression");
    return true;
  }
  uint8_t db = 0;
  return replyFeature(compQuery(db), "COMP?", db, [](uint8_t value) { return "COMP " + String((int)value) + " dB"; },
                      [](uint8_t value) {
                        speakLabel("compression");
                        speakNumber(String((int)value));
                        playSilenceMs(60);
                        speakToken("db");
                      });
}

const char* txBandwidthText(TxBandwidth width) {
  switch (width) {
    case TxBandwidth::Wide: return "TXBW WIDE";
    case TxBandwidth::Mid: return "TXBW MID";
    case TxBandwidth::Narrow: return "TXBW NAR";
  }
  return "";
}

// 1 narrow, 2 mid, 3 wide, as the APF width.
void speakTxBandwidth(TxBandwidth width) {
  if (!g_speechEnabled) return;
  speakLabel("tx bandwidth");
  playDigit(3 - (int)width);
}

bool handleTxBandwidth(const String& upper) {
  TxBandwidth width = TxBandwidth::Wide;
  if (upper == "TXBW?") return replyFeature(txBandwidthQuery(width), "TXBW?", width, txBandwidthText, speakTxBandwidth);
  for (const TxBandwidth want : {TxBandwidth::Wide, TxBandwidth::Mid, TxBandwidth::Narrow}) {
    if (upper == txBandwidthText(want)) {
      return replyFeature(txBandwidthSet(want), "TXBW", want, txBandwidthText, speakTxBandwidth);
    }
  }
  return false;
}

bool handleSwrWatch(SwitchCommand command) {
  bool on = command == SwitchCommand::On;
  const FeatureStatus status = command == SwitchCommand::Query ? swrWatchQuery(on) : swrWatchSet(on);
  return replyFeature(status, "SWRWATCH", on, [](bool now) { return now ? "SWRWATCH ON" : "SWRWATCH OFF"; },
                      [](bool now) { speakTokenState("swr", now); });
}

}  // namespace

bool handleConsoleTxState(const String&, const String& upper) {
  if (const SwitchCommand xit = parseSwitchCommand(upper, "XIT"); xit != SwitchCommand::None) return handleXit(xit);
  if (upper == "COMP?") return handleComp();
  if (handleTxBandwidth(upper)) return true;
  const SwitchCommand watch = parseSwitchCommand(upper, "SWRWATCH");
  if (watch == SwitchCommand::None || watch == SwitchCommand::Toggle) return false;
  return handleSwrWatch(watch);
}

void printTxStateHelp() {
  const RadioCapabilities& caps = currentProfile().caps;
  if (caps.getComp) helpLine("COMP?  (speech compression in dB, while transmitting)");
  if (caps.getTxBandwidth) helpLine("TXBW? | TXBW WIDE | MID | NAR  (SSB transmit bandwidth)");
  if (protocolSupportsXit()) helpLine("XIT? | XIT OFF | ON | TOGGLE  (transmit offset, the same Hz as RIT <Hz>)");
}

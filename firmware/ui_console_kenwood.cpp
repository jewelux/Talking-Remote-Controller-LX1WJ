#include "ui_console_kenwood.h"

#include "radio_catalog.h"
#include "radio_features.h"
#include "ui_console.h"
#include "ui_console_internal.h"
#include "ui_speech.h"

namespace {

const char* receiverName(bool sub) { return sub ? "SUB" : "MAIN"; }

void speakReceiver(const char* label, bool sub) {
  playSilenceMs(120);
  speakToken(label);
  playSilenceMs(60);
  speakCharacters(receiverName(sub));
}

bool handleFineTuning(SwitchCommand command) {
  bool on = command == SwitchCommand::On;
  FeatureStatus status = FeatureStatus::Ok;
  if (command == SwitchCommand::Query) status = fineTuningQuery(on);
  else if (command == SwitchCommand::Toggle) status = fineTuningToggle(on);
  else status = fineTuningSet(on);
  return replyFeature(status, "FINE", on, [](bool now) { return now ? "FINE ON" : "FINE OFF"; },
                      [](bool now) { speakTokenState("f i n e", now); });
}

String satelliteText(const KenwoodSatellite& satellite) {
  if (!satellite.on) return "SAT OFF";
  return String("SAT ON, uplink ") + receiverName(satellite.uplinkOnSub) + ", control " +
         receiverName(satellite.controlOnSub) + ", trace " +
         (satellite.traceReverse ? "REVERSE" : satellite.trace ? "ON" : "OFF");
}

void speakSatellite(const KenwoodSatellite& satellite) {
  if (!g_speechEnabled) return;
  speakTokenState("s a t", satellite.on);
  if (!satellite.on) return;
  speakReceiver("tx", satellite.uplinkOnSub);
  speakReceiver("c t r l", satellite.controlOnSub);
}

String bandsText(const KenwoodBands& bands) {
  return String("CTRL ") + receiverName(bands.controlOnSub) + ", TX " + receiverName(bands.txOnSub);
}

void speakBands(const KenwoodBands& bands) {
  if (!g_speechEnabled) return;
  speakReceiver("c t r l", bands.controlOnSub);
  speakReceiver("tx", bands.txOnSub);
}

}  // namespace

bool handleConsoleKenwoodStatus(const String&, const String& upper) {
  const SwitchCommand fine = parseSwitchCommand(upper, "FINE");
  if (fine != SwitchCommand::None) return handleFineTuning(fine);
  if (upper == "TUNINGLOCK?") {
    bool on = false;
    return replyFeature(tuningLockQuery(on), "TUNINGLOCK?", on,
                        [](bool now) { return now ? "TUNINGLOCK ON" : "TUNINGLOCK OFF"; },
                        [](bool now) { speakTokenState("tune lock", now); });
  }
  if (upper == "SAT?") {
    KenwoodSatellite satellite;
    return replyFeature(satelliteQuery(satellite), "SAT?", satellite, satelliteText, speakSatellite);
  }
  if (upper == "CTRL?") {
    KenwoodBands bands;
    return replyFeature(bandsQuery(bands), "CTRL?", bands, bandsText, speakBands);
  }
  return false;
}

void printKenwoodStatusHelp() {
  if (currentProtocolType() != PROTO_KENWOOD_ASCII) return;
  const RadioCapabilities& caps = currentProfile().caps;
  if (caps.getFineTuning) helpLine("FINE? | FINE OFF | ON | TOGGLE  (fine tuning)");
  if (caps.getTuningLock) helpLine("TUNINGLOCK?  (the lock of the tuning control)");
  if (caps.getSatellite) helpLine("SAT? | CTRL?  (satellite mode; which receiver has the controls and which transmits)");
}

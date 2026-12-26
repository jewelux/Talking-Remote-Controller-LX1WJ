#include "ui_console_kx2.h"

#include "radio_catalog.h"
#include "radio_features.h"
#include "radio_watch.h"
#include "ui_console.h"
#include "ui_console_internal.h"
#include "ui_speech.h"

namespace {

String displayText(const RadioDisplay& display) {
  return String("DISPLAY ") + display.lineA + " | " + display.lineB;
}

void speakDisplay(const RadioDisplay& display) {
  speakCharacters(display.lineA);
  playSilenceMs(250);
  speakCharacters(display.lineB);
}

// Received text is printed only.
bool handleTextQuery() {
  DecodedText received;
  return replyFeature(decodedTextQuery(received), "TEXT?", received,
                      [](const DecodedText& now) { return String("TEXT ") + (now.text[0] ? now.text : "(none)"); },
                      [](const DecodedText&) {});
}

// TEXT ON prints the text as it comes.
bool handleTextWatch(bool on) {
  return replyFeature(textWatchSet(on), "TEXT", on, [](bool now) { return now ? "TEXT ON" : "TEXT OFF"; },
                      [](bool now) { speakTokenState("t e x t", now); });
}

String ifCenterText(uint16_t hz) { return "IFCENTER " + String((int)hz) + " Hz"; }

void speakIfCenter(uint16_t hz) {
  if (!g_speechEnabled) return;
  speakLabel("if");
  speakNumber(String((int)hz));
  playSilenceMs(60);
  speakToken("hertz");
}

bool handleIfCenter(const String& line, const String& upper) {
  if (upper != "IFCENTER?" && !upper.startsWith("IFCENTER ")) return false;
  uint16_t hz = 0;
  if (upper == "IFCENTER?") return replyFeature(ifCenterQuery(hz), "IFCENTER?", hz, ifCenterText, speakIfCenter);
  if (upper == "IFCENTER RESET") return replyFeature(ifCenterReset(hz), "IFCENTER", hz, ifCenterText, speakIfCenter);
  int32_t delta = 0;
  if (parseStepArg(line, upper, "IFCENTER STEP ", delta)) {
    delta = constrain(delta, -(int32_t)kElecraftIfCenterMaxHz, (int32_t)kElecraftIfCenterMaxHz);
    return replyFeature(ifCenterStep((int)delta, hz), "IFCENTER", hz, ifCenterText, speakIfCenter);
  }
  long want = 0;
  if (!parseRangedIntArg(upper, "IFCENTER ", kElecraftIfCenterMinHz, kElecraftIfCenterMaxHz, want)) {
    Serial.println("IFCENTER -> use Hz, e.g. IFCENTER 1400, or RESET, or STEP <+-Hz>");
    return true;
  }
  return replyFeature(ifCenterSet((uint16_t)want, hz), "IFCENTER", hz, ifCenterText, speakIfCenter);
}

}  // namespace

bool handleConsoleKx2(const String& line, const String& upper) {
  if (upper == "DISPLAY?") {
    RadioDisplay display;
    return replyFeature(displayQuery(display), "DISPLAY?", display, displayText, speakDisplay);
  }
  if (upper == "TEXT?") return handleTextQuery();
  if (upper == "TEXT ON" || upper == "TEXT OFF") return handleTextWatch(upper == "TEXT ON");
  return handleIfCenter(line, upper);
}

void printKx2Help() {
  if (currentProtocolType() != PROTO_ELECRAFT_ASCII) return;
  helpLine("DISPLAY?  (what the radio shows: line A | line B; in a menu the value and the entry)");
  helpLine("TEXT? | TEXT OFF | ON  (CW or data text the radio decodes, printed; ON prints it as it comes)");
  helpLine("IFCENTER? | IFCENTER <Hz> | RESET | STEP <+-Hz>  (shift: the audio center frequency of the filter)");
}

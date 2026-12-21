// Bank 9 keypad actions: profiles, tuning speech, volume, speech speed and experimental mode.
#include "ui_keypad_bank.h"
#include "radio_catalog.h"
#include "radio_prefs.h"
#include "radio_profile.h"
#include "ui_console_support.h"
#include "ui_keypad.h"

void speakTuningSpeechState() {
  if (!g_speechEnabled) return;
  speakTokenState("auto frequency", g_tuningSpeakEnabled);
}

void setTuningSpeechEnabled(bool enabled) {
  g_tuningSpeakEnabled = enabled;
  saveTuningSpeakToNvs(g_tuningSpeakEnabled);
}

// Always with its name: alone, "off" would not say what verbose off is.
void speakVerboseState() {
  if (!g_speechEnabled) return;
  speakToken("verbose");
  playNameGap();
  speakToken(g_verboseSpeech ? "on" : "off");
}

void setVerboseSpeech(bool verbose) {
  g_verboseSpeech = verbose;
  saveVerboseToNvs(g_verboseSpeech);
}

void speakExperimentalState() {
  if (!g_speechEnabled) return;
  speakTokenState("experimental", g_experimentalCaps);
}

void beginBank9ProfileSelect() {
  keypadBeginProfileSelect();
  printKeypadAction("PROFILE SELECT");
  printKeypadStatus("PROFILE PLEASE");
  speakPrompt("profile");
}

void selectNextProfile() {
  printKeypadAction("PROFILE NEXT");
  uint8_t next = adjacentProfileSlot(g_profileId, 1);
  applyProfile(next);
  printKeypadStatus("PROFILE {}", next);
  speakCurrentProfile();
}

void selectPrevProfile() {
  printKeypadAction("PROFILE PREV");
  uint8_t prev = adjacentProfileSlot(g_profileId, -1);
  applyProfile(prev);
  printKeypadStatus("PROFILE {}", prev);
  speakCurrentProfile();
}

void queryBank9TuningSpeech() {
  printKeypadAction("TUNINGSPEECH?");
  printKeypadStatus("TUNINGSPEECH {}", g_tuningSpeakEnabled ? "ON" : "OFF");
  speakTuningSpeechState();
}

void toggleBank9TuningSpeech() {
  printKeypadAction("TUNINGSPEECH");
  setTuningSpeechEnabled(!g_tuningSpeakEnabled);
  printKeypadStatus("TUNINGSPEECH {}", g_tuningSpeakEnabled ? "ON" : "OFF");
  speakTuningSpeechState();
}

void queryBank9Verbose() {
  printKeypadAction("VERBOSE?");
  printKeypadStatus("VERBOSE {}", g_verboseSpeech ? "ON" : "OFF");
  speakVerboseState();
}

void toggleBank9Verbose() {
  printKeypadAction("VERBOSE");
  setVerboseSpeech(!g_verboseSpeech);
  printKeypadStatus("VERBOSE {}", g_verboseSpeech ? "ON" : "OFF");
  speakVerboseState();
}

void queryBank9Experimental() {
  printKeypadAction("EXPERIMENTAL?");
  printKeypadStatus("EXPERIMENTAL {}", g_experimentalCaps ? "ON" : "OFF");
  speakExperimentalState();
}

void toggleBank9Experimental() {
  printKeypadAction("EXPERIMENTAL");
  setExperimentalCaps(!g_experimentalCaps);
  printKeypadStatus("EXPERIMENTAL {}", g_experimentalCaps ? "ON" : "OFF");
  speakExperimentalState();
}

// "volume" and the level.
static void speakVolumeWithLevel(uint8_t lvl) {
  speakLabel("volume");
  speakVolumeLevel(lvl);
}

void queryBank9Volume() {
  printKeypadAction("VOLUME?");
  printKeypadStatus("VOLUME {}", g_volumeLevel);
  if (g_speechEnabled) speakVolumeWithLevel(g_volumeLevel);
}

void queryBank9Speed() {
  printKeypadAction("SPEED?");
  printKeypadStatus("SPEED {}", speechSpeedName(g_speechSpeed));
  speakSpeechSpeed();
}

// Slow, normal, fast, slow again; said at the new speed.
void stepBank9Speed() {
  printKeypadAction("SPEED NEXT");
  const SpeechSpeed next = (SpeechSpeed)(((uint8_t)g_speechSpeed + 1) % SPEECH_SPEED_COUNT);
  applySpeechSpeed(next);
  saveSpeechSpeedToNvs((uint8_t)next);
  printKeypadStatus("SPEED {}", speechSpeedName(next));
  speakSpeechSpeed();
  speakValueOk();
}

void queryBank9Voice() {
  printKeypadAction("TTSVOICE?");
  printKeypadStatus("TTSVOICE {}", speechVoiceName(g_speechVoice));
  speakSpeechVoice();
}

// One voice on or back, round the list; said in the new voice.
static void stepVoice(int8_t dir) {
  const uint8_t n = SPEECH_VOICE_COUNT;
  const SpeechVoice next = (SpeechVoice)(((uint8_t)g_speechVoice + (dir > 0 ? 1 : n - 1)) % n);
  applySpeechVoice(next);
  saveSpeechVoiceToNvs((uint8_t)next);
  printKeypadStatus("TTSVOICE {}", speechVoiceName(next));
  speakSpeechVoice();
  speakValueOk();
}

// Default, gene, female, default again.
void stepBank9Voice() {
  printKeypadAction("TTSVOICE NEXT");
  stepVoice(1);
}

void stepBank9VoiceFocus(int8_t dir, bool) {
  printKeypadAction("TTSVOICE {}", dir > 0 ? "NEXT" : "PREV");
  stepVoice(dir);
}

void resetBank9Profile() {
  printKeypadAction("PROFILE RESET");
  resetCurrentConnection();
  const ConnectionProfile& link = currentConnectionProfile();
  if (currentProtocolType() == PROTO_CIV) {
    char hex[3] = "";
    formatHexByte(link.civAddr, hex, sizeof(hex));
    printKeypadStatus("BAUD {} CI {}", link.baud, hex);
  } else {
    printKeypadStatus("BAUD {}", link.baud);
  }
  speakProfileReset();
}

void queryBank9Profile() {
  printKeypadAction("PROFILE?");
  printKeypadStatus("PROFILE CURRENT");
  if (!g_speechEnabled) return;
  speakLabel("profile");
  speakProfileIdentityFromSlot(g_profileId, false);
}


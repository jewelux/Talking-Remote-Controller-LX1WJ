#pragma once

#include "radio_globals.h"

void initSpeech();
void playSilenceMs(int ms);
void playDigit(int d);
// Digits one by one, "point" for '.' or ',', a short pause for ' '. Followed by
// its unit or "ok" after the usual 60 ms (playSilenceMs(60)).
void speakNumber(const String& s);
// speakNumber and the 250 ms pause that ends a value: it keeps whatever is
// said next (a mode after a frequency, the next announcement) apart from it.
void speakDigitsAndPoint(const String& s);
// Text a radio sent, character by character: letters, digits, + - and the decimal point, a pause for a
// space. Others are left out.
void speakCharacters(const char* text);
void speakSValue(const SMeterReading& reading);
bool speakToken(const String& token);
bool speakTokens(const char* const* tokens, size_t count, uint16_t gapMs = 60);
// The name said before a value ("power" in "power 50 watts") and the gap after
// it. Verbose off says neither, unless a LabelModeScope says otherwise.
bool speakLabel(const String& token);
// Whether a label is said. Verbose follows the verbose setting; Always and Never
// are for the keypad, which names a value on its first step and not after. Never
// means the name was already said (by a KeypadAnswer or an entry's prompt).
enum class LabelMode : uint8_t { Verbose, Always, Never };
// The label mode now.
LabelMode labelMode();
// The label mode until the scope ends; scopes nest.
class LabelModeScope {
 public:
  explicit LabelModeScope(LabelMode mode);
  ~LabelModeScope();
  LabelModeScope(const LabelModeScope&) = delete;
  LabelModeScope& operator=(const LabelModeScope&) = delete;

 private:
  LabelMode previous_;
};
// True when speakLabel would say a label now. For names said without it.
bool labelSpoken();
bool speakTokenState(const String& token, bool on);
bool speakTokenPercent(const String& token, uint8_t percent);
// The "ok" after a changed value ("volume five ok"), with the gap before it.
// Verbose off says neither.
void speakValueOk();
// The answer of a command with no value to say ("tune", "vfo a"): its name, or
// "ok" where the name was already said (LabelMode::Never; verbose off says nothing).
void speakDone(const String& name);
void speakOk();
void speakError();
void speakTimeout();
void speakNotAvailable();
// "maximum" or "minimum": a step past the end of a range, which changes nothing.
void speakLimit(bool atMax);
void playBeep();
void voiceTest();
void speakProfileIdentityFromSlot(uint8_t id, bool withOk);
void speakBootProfile();
void audioAbortNow();
// Nothing is being said or waits to be.
bool speechIdle();
// Speech queued between beginTuningSpeech() and endTuningSpeech() is a tuning
// announcement: starting a new one or calling cancelTuningSpeech() drops it,
// even mid-word, while other speech keeps playing.
void beginTuningSpeech();
void endTuningSpeech();
void cancelTuningSpeech();
bool tuningSpeechActive();
uint32_t tuningSpeechEndedMs();
void audioAmpOn();
void audioAmpOff();
void applyVolumeLevel(uint8_t lvl);
void speakVolumeLevel(uint8_t lvl);

// How fast the words are spoken; the pauses between them scale along.
enum class SpeechSpeed : uint8_t { Slow = 0, Normal = 1, Fast = 2 };
static constexpr uint8_t SPEECH_SPEED_COUNT = 3;
extern SpeechSpeed g_speechSpeed;
void applySpeechSpeed(SpeechSpeed speed);
// "SLOW", "NORMAL", "FAST": the console word, and the clip name in lower case.
const char* speechSpeedName(SpeechSpeed speed);
bool parseSpeechSpeed(const String& word, SpeechSpeed& out);
// "speed fast"; verbose off says only "fast".
void speakSpeechSpeed();
void listVoices();
bool playNamedVoice(const String& token);

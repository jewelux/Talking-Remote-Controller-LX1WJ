#pragma once

#include "radio_globals.h"

void initSpeech();
void playSilenceMs(int ms);
// The gap between a name and its value. It ends the phrase, so that both are
// spoken on their own ("power", "seven zero watts").
void playNameGap();
void playDigit(int d);
// A value as it is read: 14.123 "fourteen point one two three", 2400 "two thousand four
// hundred". Digits after the point and numbers with a leading zero are said one by one.
// "point" for '.' or ',', a short pause for ' '. Followed by its unit or "ok" after the
// usual 60 ms (playSilenceMs(60)).
void speakNumber(const String& s);
// A code such as DCS 023: every digit by itself, and the pause that ends a value.
void speakCode(const String& digits);
// speakNumber and the 250 ms pause that ends a value: it keeps whatever is
// said next (a mode after a frequency, the next announcement) apart from it.
void speakDigitsAndPoint(const String& s);
// Text a radio sent, character by character: letters, digits, + - and the decimal point, a pause for a
// space. Others are left out.
void speakCharacters(const char* text);
void speakSValue(const SMeterReading& reading);
bool speakToken(const String& token);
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
// 1 is the slowest, 2 the voice's own pace.
static constexpr uint8_t SPEECH_SPEED_MIN = 1;
static constexpr uint8_t SPEECH_SPEED_MAX = 5;
static constexpr uint8_t SPEECH_SPEED_DEFAULT = 3;
extern uint8_t g_speechSpeed;
// Out of range is the default.
void applySpeechSpeed(uint8_t speed);
// "speed three"; verbose off says only "three".
void speakSpeechSpeed();

// The synthesizer's voice: espeak-ng's own, or a measured one from the voices partition.
enum class SpeechVoice : uint8_t { Espeak = 0, Male = 1, Female = 2 };
static constexpr uint8_t SPEECH_VOICE_COUNT = 3;
// Without the voices partition espeak-ng's own female voice speaks instead (tts_espeak.cpp).
static constexpr SpeechVoice SPEECH_VOICE_DEFAULT = SpeechVoice::Female;
extern SpeechVoice g_speechVoice;
void applySpeechVoice(SpeechVoice voice);
// "ESPEAK", "MALE", "FEMALE": the console word, and the spoken one in lower case.
const char* speechVoiceName(SpeechVoice voice);
bool parseSpeechVoice(const String& word, SpeechVoice& out);
// "voice male"; verbose off says only "male".
void speakSpeechVoice();
void listVoices();
bool playNamedVoice(const String& token);
// TTS?: how the last utterance went (time to the first sound, synthesis, memory).
void printTtsStatus();

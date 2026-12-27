// Speech synthesis at 22050 Hz with the WrenTTS library: its measured voices from the "voices"
// flash partition, or those of espeak-ng.
//
// A task of its own synthesizes while the caller plays: ttsStart hands over the text,
// ttsRead takes the samples as they come. One caller only.
#pragma once

#include <stddef.h>
#include <stdint.h>

static constexpr int TTS_SAMPLE_RATE = 22050;

// How the last finished utterance went (TTS? on the console).
struct TtsStats {
  uint32_t firstBlockUs;  // from ttsStart to the first samples, silent or not
  uint32_t silentBlocks;  // blocks of 256 samples before the first audible one
  uint32_t firstSoundUs;  // from ttsStart to the first audible sample
  uint32_t lateUs;        // the most a block came after its time to play (0: it never ran dry)
  uint32_t synthUs;       // from ttsStart to the end of the synthesis
  uint32_t waitUs;        // of that waiting for room, with enough made ahead
  uint32_t samples;       // samples given out
  uint32_t stackFree;     // bytes of the synthesis task's stack never used
};

// Starts the synthesis task, which loads the synthesizer. False when the memory is missing;
// speech then stays silent.
bool ttsInit();
// Starts speaking text (ASCII words). speed 1 is the normal pace, more is faster.
// False while the previous text still runs, or without ttsInit.
bool ttsStart(const char* text, float speed);
// The voice for the next text: 0 plain espeak-ng, 1 the male, 2 the female.
static constexpr uint8_t TTS_VOICE_COUNT = 3;
void ttsSetVoice(uint8_t voice);
// Copies up to max samples (PCM16 mono, TTS_SAMPLE_RATE), waiting up to waitMs for the
// first; 0 when none came. Silence before the first and after the last word is left out.
size_t ttsRead(int16_t* out, size_t max, uint32_t waitMs);
// True while the synthesis runs or samples wait to be read.
bool ttsActive();
// Drops the rest of the text. Returns once the task is idle and nothing is left to read.
void ttsStop();
TtsStats ttsLastStats();

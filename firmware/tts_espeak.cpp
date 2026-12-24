#include "tts_espeak.h"

#include <Arduino.h>
#include <WrenTTS.h>
#include <freertos/stream_buffer.h>

#include <atomic>

// Samples synthesized ahead of playing.
static constexpr size_t TTS_STREAM_SAMPLES = 4096;  // 186 ms
static constexpr uint32_t TTS_TASK_STACK = 20480;
static constexpr size_t TTS_BLOCK = 256;
// A block of samples that stays below this is silence.
static constexpr int TTS_SILENCE_PEAK = 32;
// By ttsSetVoice's number.
struct TtsVoice {
  const char* measured;  // its name in the voice partition; nullptr for espeak-ng's own sound
  const char* espeak;    // speaks when the partition has no such voice
};
static constexpr TtsVoice TTS_VOICES[] = {{nullptr, "Espeak"}, {"Male", "Espeak male"}, {"Female", "Espeak female"}};
static_assert(sizeof(TTS_VOICES) / sizeof(TTS_VOICES[0]) == TTS_VOICE_COUNT, "one entry per voice");

static WrenTTS s_wren;  // the task's
static StreamBufferHandle_t s_stream = nullptr;
static TaskHandle_t s_task = nullptr;

// The text and its pace, written by ttsStart while the task is idle.
static char s_text[256];
static float s_speed = 1.0f;
static std::atomic<uint8_t> s_voice{0};
static std::atomic<bool> s_busy{false};    // the task works on s_text
static std::atomic<bool> s_cancel{false};  // ttsStop asks the task to drop it

// Owned by the task while busy.
static bool s_sounded = false;           // audible samples went out
static size_t s_heldSilence = 0;         // silent samples that count only if sound follows
static uint32_t s_startUs = 0;
static uint32_t s_samplesSinceSound = 0; // from the first audible block on, silent ones too
static TtsStats s_stats = {};

// The finished utterance's, for ttsLastStats on the other core.
static portMUX_TYPE s_lastStatsLock = portMUX_INITIALIZER_UNLOCKED;
static TtsStats s_lastStats = {};

// Blocks while the stream is full; false when stopped.
static bool streamSend(const int16_t* samples, size_t count) {
  const uint8_t* p = (const uint8_t*)samples;
  size_t bytes = count * sizeof(int16_t);
  const uint32_t t0 = micros();
  while (bytes > 0) {
    if (s_cancel) return false;
    const size_t sent = xStreamBufferSend(s_stream, p, bytes, pdMS_TO_TICKS(10));
    p += sent;
    bytes -= sent;
  }
  s_stats.waitUs += micros() - t0;
  s_stats.samples += count;
  return true;
}

static bool sendHeldSilence() {
  static const int16_t zeros[TTS_BLOCK] = {};
  while (s_heldSilence > 0) {
    const size_t n = min(s_heldSilence, TTS_BLOCK);
    if (!streamSend(zeros, n)) return false;
    s_heldSilence -= n;
  }
  return true;
}

// One block of up to TTS_BLOCK samples; false when stopped.
static bool onBlock(const int16_t* block, size_t n) {
  int peak = 0;
  for (size_t i = 0; i < n; ++i) peak = max(peak, abs((int)block[i]));
  const uint32_t now = micros() - s_startUs;
  if (s_sounded) {
    // Played from the first sound on, a block is due when all before it have been.
    const uint32_t due = s_stats.firstSoundUs + (uint32_t)(s_samplesSinceSound * 1000000ull / TTS_SAMPLE_RATE);
    if (now > due) s_stats.lateUs = max(s_stats.lateUs, now - due);
  }
  const bool silent = peak < TTS_SILENCE_PEAK;
  if (!s_sounded) {
    if (silent) {
      s_stats.silentBlocks++;
      return true;
    }
    s_sounded = true;
    s_stats.firstSoundUs = now;
  }
  s_samplesSinceSound += n;
  if (silent) {
    s_heldSilence += n;
    return true;
  }
  return sendHeldSilence() && streamSend(block, n);
}

// WrenTTS hands over the samples here; false when stopped.
static bool onSamples(void*, const int16_t* samples, size_t count) {
  if (s_cancel) return false;
  if (count && !s_stats.firstBlockUs) s_stats.firstBlockUs = micros() - s_startUs;
  for (size_t i = 0; i < count; i += TTS_BLOCK) {
    if (!onBlock(samples + i, min(count - i, TTS_BLOCK))) return false;
  }
  return true;
}

// Speaks s_text; without the voice partition its voices are espeak-ng's own.
static void speakText(const TtsVoice& voice) {
  if (voice.measured && s_wren.setVoice(voice.measured) && s_wren.speak(s_text, s_speed, onSamples)) return;
  if (s_wren.setVoice(voice.espeak)) (void)s_wren.speak(s_text, s_speed, onSamples);
}

static void ttsTask(void*) {
  const uint32_t t0 = millis();
  const bool ready = s_wren.begin();
  if (ready) Serial.printf("TTS: started in %lu ms\n", (unsigned long)(millis() - t0));
  if (s_wren.problem()) Serial.printf("TTS: %s\n", s_wren.problem());
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (ready) speakText(TTS_VOICES[s_voice]);
    s_stats.synthUs = micros() - s_startUs;
    s_stats.stackFree = uxTaskGetStackHighWaterMark(nullptr);
    portENTER_CRITICAL(&s_lastStatsLock);
    s_lastStats = s_stats;
    portEXIT_CRITICAL(&s_lastStatsLock);
    s_busy = false;
  }
}

bool ttsInit() {
  s_stream = xStreamBufferCreate(TTS_STREAM_SAMPLES * sizeof(int16_t), sizeof(int16_t));
  // Core 0, below the audio task, which must preempt it to keep the I2S fed.
  if (!s_stream || xTaskCreatePinnedToCore(ttsTask, "tts", TTS_TASK_STACK, nullptr, 1, &s_task, 0) != pdPASS) {
    Serial.printf("TTS: not enough memory (heap %u B)\n", (unsigned)ESP.getFreeHeap());
    return false;
  }
  return true;
}

bool ttsStart(const char* text, float speed) {
  if (!s_task || s_busy) return false;
  strlcpy(s_text, text, sizeof(s_text));
  s_speed = speed;
  s_sounded = false;
  s_heldSilence = 0;
  s_samplesSinceSound = 0;
  s_stats = {};
  s_startUs = micros();
  s_busy = true;
  xTaskNotifyGive(s_task);
  return true;
}

void ttsSetVoice(uint8_t voice) { s_voice = voice < TTS_VOICE_COUNT ? voice : 0; }

size_t ttsRead(int16_t* out, size_t max, uint32_t waitMs) {
  if (!s_stream) return 0;
  return xStreamBufferReceive(s_stream, out, max * sizeof(int16_t), pdMS_TO_TICKS(waitMs)) / sizeof(int16_t);
}

bool ttsActive() { return s_busy || (s_stream && !xStreamBufferIsEmpty(s_stream)); }

void ttsStop() {
  if (!s_stream) return;
  s_cancel = true;
  while (s_busy) vTaskDelay(1);
  // Neither side waits on the stream now, which a reset needs.
  xStreamBufferReset(s_stream);
  s_cancel = false;
}

TtsStats ttsLastStats() {
  portENTER_CRITICAL(&s_lastStatsLock);
  const TtsStats stats = s_lastStats;
  portEXIT_CRITICAL(&s_lastStatsLock);
  return stats;
}

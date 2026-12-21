#include "tts_espeak.h"

#include <Arduino.h>
// espeak_data.h first: the build finds the EspeakTTS library by its top-level headers.
#include <espeak_data.h>
#include <espeak-ng/espeak_ng.h>
#include <espeak-ng/speak_lib.h>
#include <freertos/stream_buffer.h>

#include <atomic>

// espeak-ng's own rate in words per minute at speed 1.
static constexpr int TTS_NORMAL_WPM = 175;
// espeak-ng hands over its samples in buffers of this length. Its first buffer is the
// first sound, so a short one starts the speech early.
static constexpr int TTS_BUFFER_MS = 12;
// Samples synthesized ahead of playing.
static constexpr size_t TTS_STREAM_SAMPLES = 4096;  // 186 ms
static constexpr uint32_t TTS_TASK_STACK = 20480;
static constexpr size_t TTS_BLOCK = 256;
// A block of samples that stays below this is silence.
static constexpr int TTS_SILENCE_PEAK = 32;
static constexpr const char* TTS_DATA_PATH = "/espeak";
// By ttsSetVoice's number, with espeak-ng's volume (100 its own) that makes them about
// equally loud: measured on the PC, RMS within 7 % and no clipping.
struct TtsVoice {
  const char* name;
  int volume;
};
static constexpr TtsVoice TTS_VOICES[] = {
    {"gmw/en-US", 100}, {"gmw/en-US+Gene", 65}, {"gmw/en-US+f5", 100}};
static_assert(sizeof(TTS_VOICES) / sizeof(TTS_VOICES[0]) == TTS_VOICE_COUNT, "one entry per voice");

static StreamBufferHandle_t s_stream = nullptr;
static TaskHandle_t s_task = nullptr;

// The text and its pace, written by ttsStart while the task is idle.
static char s_text[256];
static int s_wpm = TTS_NORMAL_WPM;
static std::atomic<uint8_t> s_voiceWanted{0};
static uint8_t s_voiceSet = 0xFF;  // the task's current voice
static std::atomic<bool> s_busy{false};    // the task works on s_text
static std::atomic<bool> s_cancel{false};  // ttsStop asks the task to drop it

// Owned by the task while busy.
static bool s_sounded = false;           // audible samples went out
static size_t s_heldSilence = 0;         // silent samples that count only if sound follows
static uint32_t s_startUs = 0;
static uint32_t s_blocksSinceSound = 0;  // blocks after the first audible one, silent ones too
static TtsStats s_stats = {};

// Blocks while the stream is full; false when stopped.
static bool streamSend(const int16_t* samples, size_t count) {
  const uint8_t* p = (const uint8_t*)samples;
  size_t bytes = count * sizeof(int16_t);
  while (bytes > 0) {
    if (s_cancel) return false;
    const size_t sent = xStreamBufferSend(s_stream, p, bytes, pdMS_TO_TICKS(10));
    p += sent;
    bytes -= sent;
  }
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
    // Played from the first sound on, block k is due k blocks later.
    ++s_blocksSinceSound;
    const uint32_t due =
        s_stats.firstSoundUs + (uint32_t)(s_blocksSinceSound * 1000000ull * TTS_BLOCK / TTS_SAMPLE_RATE);
    if (now > due) s_stats.lateUs = max(s_stats.lateUs, now - due);
  }
  if (peak < TTS_SILENCE_PEAK) {
    if (s_sounded) s_heldSilence += n;
    else s_stats.silentBlocks++;
    return true;
  }
  if (!s_sounded) {
    s_sounded = true;
    s_stats.firstSoundUs = now;
  }
  return sendHeldSilence() && streamSend(block, n);
}

// espeak-ng calls this with every buffer, and with none at the end; non-zero stops it.
static int onSynth(short* wav, int n, espeak_EVENT*) {
  if (s_cancel) return 1;
  if (!wav || n <= 0) return 0;
  if (!s_stats.firstBlockUs) s_stats.firstBlockUs = micros() - s_startUs;
  for (int i = 0; i < n; i += TTS_BLOCK) {
    if (!onBlock(wav + i, min((size_t)(n - i), TTS_BLOCK))) return 1;
  }
  return 0;
}

static espeak_ng_STATUS startEspeak() {
  espk_vfs_set(TTS_DATA_PATH, espeak_data_files, ESPEAK_DATA_FILES);
  espeak_ng_InitializePath(TTS_DATA_PATH);
  espeak_ng_STATUS s = espeak_ng_Initialize(nullptr);
  if (s == ENS_OK) s = espeak_ng_InitializeOutput(ENOUTPUT_MODE_SYNCHRONOUS, TTS_BUFFER_MS, nullptr);
  if (s == ENS_OK) espeak_SetSynthCallback(onSynth);
  return s;
}

static void ttsTask(void*) {
  const uint32_t t0 = micros();
  const espeak_ng_STATUS rc = startEspeak();
  if (rc != ENS_OK) Serial.printf("TTS: espeak-ng did not start (0x%x)\n", (unsigned)rc);
  else Serial.printf("TTS: espeak-ng started in %lu ms\n", (unsigned long)((micros() - t0) / 1000));
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const uint8_t voice = s_voiceWanted;
    if (rc == ENS_OK && voice != s_voiceSet) {
      const espeak_ng_STATUS v = espeak_ng_SetVoiceByName(TTS_VOICES[voice].name);
      if (v == ENS_OK) s_voiceSet = voice;
      else Serial.printf("TTS: voice %s did not load (0x%x)\n", TTS_VOICES[voice].name, (unsigned)v);
    }
    if (rc == ENS_OK && s_voiceSet != 0xFF) {
      espeak_ng_SetParameter(espeakRATE, s_wpm, 0);
      espeak_ng_SetParameter(espeakVOLUME, TTS_VOICES[s_voiceSet].volume, 0);
      espeak_ng_Synthesize(s_text, strlen(s_text) + 1, 0, POS_CHARACTER, 0, espeakCHARS_AUTO, nullptr, nullptr);
    }
    s_stats.synthUs = micros() - s_startUs;
    s_stats.stackFree = uxTaskGetStackHighWaterMark(nullptr);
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
  s_wpm = constrain((int)lrintf(TTS_NORMAL_WPM * speed), 80, 450);
  s_sounded = false;
  s_heldSilence = 0;
  s_blocksSinceSound = 0;
  s_stats = {};
  s_startUs = micros();
  s_busy = true;
  xTaskNotifyGive(s_task);
  return true;
}

void ttsSetVoice(uint8_t voice) { s_voiceWanted = voice < TTS_VOICE_COUNT ? voice : 0; }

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

TtsStats ttsLastStats() { return s_stats; }

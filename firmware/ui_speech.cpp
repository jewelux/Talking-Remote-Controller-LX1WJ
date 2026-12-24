#include "ui_speech.h"

// The I2S driver below (driver/i2s_std.h) exists from ESP-IDF 5, i.e. core 3.x.
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "HamTRC needs the ESP32 Arduino core 3.x or newer (Boards Manager: esp32 by Espressif Systems)"
#endif

#include "driver/i2s_std.h"
#include "radio_catalog.h"
#include "speech_text.h"
#include "tts_espeak.h"

static float g_speechVolume = 0.45f;
uint8_t g_volumeLevel = 1;

// The factor on the speaking rate for each SpeechSpeed.
static constexpr float kSpeechSpeedFactors[SPEECH_SPEED_COUNT] = {0.8f, 1.0f, 1.3f};
SpeechSpeed g_speechSpeed = SpeechSpeed::Normal;
// Read by the audio task at the start of each item.
static volatile float g_speechSpeedFactor = 1.0f;
static const byte KP_ROWS = 4;
static const byte KP_COLS = 4;
#if USE_BUTTONS_KEYPAD
static char kpKeys[KP_ROWS][KP_COLS] = {
  {'1', '4', '7', '*'},
  {'2', '5', '8', '0'},
  {'3', '6', '9', '#'},
  {'A', 'B', 'C', 'D'}
};
#else
static char kpKeys[KP_ROWS][KP_COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
#endif
static byte kpRowPins[KP_ROWS] = {KP_ROW_PINS[0], KP_ROW_PINS[1], KP_ROW_PINS[2], KP_ROW_PINS[3]};
static byte kpColPins[KP_COLS] = {KP_COL_PINS[0], KP_COL_PINS[1], KP_COL_PINS[2], KP_COL_PINS[3]};
Keypad keypad = Keypad(makeKeymap(kpKeys), kpRowPins, kpColPins, KP_ROWS, KP_COLS);

// The DMA ring holds I2S_DMA_BUF_COUNT * I2S_DMA_BUF_LEN samples (70 ms at 22.05 kHz).
// A key press stops the output and refills the ring with silence, so its length
// is the delay before the answer to the key starts.
static_assert(I2S_SAMPLE_RATE == TTS_SAMPLE_RATE, "the I2S plays the synthesizer's samples as they are");
static constexpr int I2S_DMA_BUF_COUNT = 6;
static constexpr int I2S_DMA_BUF_LEN = 256;
static constexpr size_t I2S_DMA_BUF_BYTES = I2S_DMA_BUF_LEN * sizeof(int16_t);
static i2s_chan_handle_t s_i2sTx = nullptr;
// Bytes written into the DMA buffer being filled, 0 at a buffer boundary.
static size_t s_dmaBufFill = 0;

// Speech carries no silence around it; this gap follows each utterance.
static constexpr int SPEECH_GAP_MS = 60;
// Words no further apart than this are spoken as one utterance.
static constexpr uint16_t JOIN_MAX_SILENCE_MS = 120;
// The gap of playNameGap, on top of SPEECH_GAP_MS and the time to the value's first sound.
static constexpr uint16_t NAME_GAP_MS = 15;
// How long a phrase waits for its next word before it is spoken.
static constexpr uint32_t JOIN_WAIT_MS = 10;
// One utterance is one sentence for the synthesizer, which takes up to 160 phonemes.
static constexpr size_t UTTERANCE_MAX = 144;

// AUDIO_TEXT is spoken, followed by SPEECH_GAP_MS; AUDIO_TONE is the beep. AUDIO_NAME_GAP is
// a silence that words are never joined across.
enum AudioItemType : uint8_t { AUDIO_TEXT = 0, AUDIO_SILENCE = 1, AUDIO_TONE = 2, AUDIO_NAME_GAP = 3 };

struct AudioItem {
  AudioItemType type;
  uint16_t silenceMs;
  uint32_t tuningId;  // 0 for ordinary speech, otherwise the tuning announcement it belongs to
  char text[SPEECH_TEXT_MAX];
};

// The main loop adds items and aborts (clears the queue), the audio task takes them. Both touch
// the indices, the slots and the abort request only under s_audioQueueLock: a clear that the audio
// task interrupted halfway could otherwise leave old items in the queue, and they would play again.
static const int AUDIO_QUEUE_LEN = 32;
static portMUX_TYPE s_audioQueueLock = portMUX_INITIALIZER_UNLOCKED;
static int g_aqHead = 0;
static int g_aqTail = 0;
static AudioItem g_audioQ[AUDIO_QUEUE_LEN];
static volatile bool g_audioAbortReq = false;
static volatile bool g_audioAbortEnabled = true;
volatile bool g_audioPlaying = false;

// Tuning announcements are numbered so a stale one can be dropped without
// touching other speech. Ids are issued by the main loop and increase
// monotonically; the audio task skips any item whose id is cancelled.
static uint32_t g_tuningSeq = 0;
static uint32_t g_enqueueTuningId = 0;
static bool g_tuningItemQueued = false;
static volatile uint32_t g_tuningCancelUpTo = 0;
static volatile uint32_t g_tuningDoneId = 0;
static volatile uint32_t g_tuningEndMs = 0;
static volatile uint32_t g_playingTuningId = 0;

static inline bool tuningIdCancelled(uint32_t id) { return id != 0 && id <= g_tuningCancelUpTo; }
static inline bool audioStopRequested() { return g_audioAbortReq || tuningIdCancelled(g_playingTuningId); }

static bool audioQueueIsEmpty() {
  portENTER_CRITICAL(&s_audioQueueLock);
  const bool empty = g_aqHead == g_aqTail;
  portEXIT_CRITICAL(&s_audioQueueLock);
  return empty;
}
// True once after audioAbortNow: the audio task then drops what the I2S buffers still hold.
static bool audioTakeAbortRequest() {
  portENTER_CRITICAL(&s_audioQueueLock);
  const bool requested = g_audioAbortReq;
  g_audioAbortReq = false;
  portEXIT_CRITICAL(&s_audioQueueLock);
  return requested;
}
static bool audioQueuePush(const AudioItem& item) {
  portENTER_CRITICAL(&s_audioQueueLock);
  const int next = (g_aqTail + 1) % AUDIO_QUEUE_LEN;
  const bool room = next != g_aqHead;
  if (room) {
    g_audioQ[g_aqTail] = item;
    g_aqTail = next;
  }
  portEXIT_CRITICAL(&s_audioQueueLock);
  if (room && item.tuningId) g_tuningItemQueued = true;
  return room;
}
// Takes the oldest item; false when the queue is empty, or while an abort waits for the audio
// task: an item queued after the abort must not start while the request would still stop it.
static bool audioQueuePop(AudioItem& out) {
  portENTER_CRITICAL(&s_audioQueueLock);
  const bool any = !g_audioAbortReq && g_aqHead != g_aqTail;
  if (any) {
    out = g_audioQ[g_aqHead];
    g_aqHead = (g_aqHead + 1) % AUDIO_QUEUE_LEN;
  }
  portEXIT_CRITICAL(&s_audioQueueLock);
  return any;
}
// The tuning id of the oldest item; false when the queue is empty.
static bool audioQueueFrontTuningId(uint32_t& idOut) {
  portENTER_CRITICAL(&s_audioQueueLock);
  const bool any = g_aqHead != g_aqTail;
  if (any) idOut = g_audioQ[g_aqHead].tuningId;
  portEXIT_CRITICAL(&s_audioQueueLock);
  return any;
}
enum class JoinResult : uint8_t { Joined, QueueEnded, PhraseEnded };
// Takes the next word out of the queue when it belongs to the same phrase: the same tuning id,
// and at most a short silence before it. QueueEnded: nothing against it, but no word there yet.
static JoinResult audioQueueJoinNext(uint32_t tuningId, char* utterance, size_t size) {
  const size_t used = strlen(utterance);
  JoinResult result = JoinResult::QueueEnded;
  portENTER_CRITICAL(&s_audioQueueLock);
  uint32_t silenceMs = 0;
  // As in audioQueuePop: a word queued after an abort stays there until the abort is taken.
  if (g_audioAbortReq) result = JoinResult::PhraseEnded;
  for (int i = g_aqHead; result == JoinResult::QueueEnded && i != g_aqTail; i = (i + 1) % AUDIO_QUEUE_LEN) {
    const AudioItem& item = g_audioQ[i];
    if (item.type == AUDIO_SILENCE && item.tuningId == tuningId) {
      silenceMs += item.silenceMs;
      if (silenceMs <= JOIN_MAX_SILENCE_MS) continue;
    }
    const size_t len = strnlen(item.text, sizeof(item.text));
    if (item.type != AUDIO_TEXT || item.tuningId != tuningId || used + 1 + len >= size) {
      result = JoinResult::PhraseEnded;
      break;
    }
    utterance[used] = ' ';
    memcpy(utterance + used + 1, item.text, len);
    utterance[used + 1 + len] = '\0';
    g_aqHead = (i + 1) % AUDIO_QUEUE_LEN;
    result = JoinResult::Joined;
  }
  portEXIT_CRITICAL(&s_audioQueueLock);
  return result;
}
static bool audioEnqueueText(const char* text) {
  AudioItem item = {AUDIO_TEXT, 0, g_enqueueTuningId, {}};
  strlcpy(item.text, text, sizeof(item.text));
  return audioQueuePush(item);
}
static bool audioEnqueueSilence(uint16_t ms) {
  return audioQueuePush({AUDIO_SILENCE, ms, g_enqueueTuningId, {}});
}

static inline float volumeLevelToGain(uint8_t lvl) {
  switch (lvl) {
    case 1: return 0.08f;
    case 2: return 0.12f;
    case 3: return 0.18f;
    case 4: return 0.27f;
    case 5: return 0.40f;
    case 6: return 0.55f;
    case 7: return 0.70f;
    case 8: return 0.85f;
    case 9: return 1.00f;
    default: return volumeLevelToGain(DEFAULT_VOLUME_LEVEL);
  }
}

// token must already be normalized (trimmed, lowercase, '_') by speakToken(). One that
// is not in the table is spoken as it is written.
static bool speakTextToken(const char* token) {
  if (!g_speechEnabled) return false;
  if (const char* text = speechTextFind(token)) return audioEnqueueText(text);
  char text[SPEECH_TEXT_MAX];
  return speechTextClean(token, text, sizeof(text)) && audioEnqueueText(text);
}

void audioAmpOn() { if (AMP_SD_PIN >= 0) digitalWrite(AMP_SD_PIN, HIGH); }
void audioAmpOff() { if (AMP_SD_PIN >= 0) digitalWrite(AMP_SD_PIN, LOW); }

void audioAbortNow() {
  if (!g_audioAbortEnabled) return;
  // Together, so the audio task never sees the clear without the request, nor the reverse.
  portENTER_CRITICAL(&s_audioQueueLock);
  g_aqHead = g_aqTail;
  g_audioAbortReq = true;
  portEXIT_CRITICAL(&s_audioQueueLock);
  g_tuningCancelUpTo = g_tuningSeq;
}

void speakCharacters(const char* text) {
  if (!g_speechEnabled) return;
  for (; *text; ++text) {
    const char c = *text;
    if (c == ' ') playSilenceMs(120);
    else if (c == '.') speakToken("point");
    else if (c == '+') speakToken("plus");
    else if (c == '-') speakToken("minus");
    else if (isalnum((unsigned char)c)) speakToken(String(c));
  }
}

bool speechIdle() { return audioQueueIsEmpty() && !g_audioPlaying; }

void beginTuningSpeech() {
  cancelTuningSpeech();
  g_enqueueTuningId = ++g_tuningSeq;
  g_tuningItemQueued = false;
}

void endTuningSpeech() {
  // Nothing reached the queue (full, or speech off): the audio task will never finish it.
  if (!g_tuningItemQueued) g_tuningDoneId = g_enqueueTuningId;
  g_enqueueTuningId = 0;
}

void cancelTuningSpeech() { g_tuningCancelUpTo = g_tuningSeq; }

bool tuningSpeechActive() {
  const uint32_t id = g_tuningSeq;
  return id != 0 && id > g_tuningDoneId && !tuningIdCancelled(id);
}

uint32_t tuningSpeechEndedMs() { return g_tuningEndMs; }

// Short tone for key presses that do nothing. Generated once into RAM and played
// through the speech queue, so it gets the volume, speech gate and key-press abort.
static constexpr int BEEP_FREQ_HZ = 660;
static constexpr int BEEP_MS = 70;
static constexpr int BEEP_FADE_MS = 5;
static constexpr float BEEP_AMPLITUDE = 0.112f;
static constexpr int BEEP_SAMPLES = I2S_SAMPLE_RATE * BEEP_MS / 1000;
static int16_t s_beepPcm[BEEP_SAMPLES];

static void initBeep() {
  const int n = BEEP_SAMPLES;
  const int fade = I2S_SAMPLE_RATE * BEEP_FADE_MS / 1000;
  for (int i = 0; i < n; ++i) {
    float gain = BEEP_AMPLITUDE * 32767.0f;
    if (i < fade) gain *= (float)i / fade;
    else if (n - 1 - i < fade) gain *= (float)(n - 1 - i) / fade;
    s_beepPcm[i] = (int16_t)(gain * sinf(2.0f * (float)M_PI * BEEP_FREQ_HZ * i / I2S_SAMPLE_RATE));
  }
}

// Every write goes through here, so s_dmaBufFill follows the driver's position in
// its DMA buffer. A timeout only means no DMA buffer came free yet; *written says
// how much went in.
static esp_err_t i2sWrite(const void* data, size_t n, size_t* written) {
  *written = 0;
  esp_err_t err = i2s_channel_write(s_i2sTx, data, n, written, 20);
  s_dmaBufFill = (s_dmaBufFill + *written) % I2S_DMA_BUF_BYTES;
  return err;
}

// False when stopped or on a write error.
static bool writeAll(const void* data, size_t bytes) {
  const uint8_t* p = (const uint8_t*)data;
  while (bytes > 0) {
    if (audioStopRequested()) return false;
    size_t written = 0;
    esp_err_t err = i2sWrite(p, bytes, &written);
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) return false;
    p += written;
    bytes -= written;
  }
  return !audioStopRequested();
}

// Plays PCM16 samples with the volume applied; they are changed in place.
static bool playSamples(int16_t* samples, size_t count) {
  for (size_t i = 0; i < count; ++i) samples[i] = (int16_t)(samples[i] * g_speechVolume);
  return writeAll(samples, count * sizeof(int16_t));
}

static void playBeepBlocking() {
  int16_t block[I2S_DMA_BUF_LEN];
  for (size_t done = 0; done < BEEP_SAMPLES;) {
    const size_t n = min((size_t)BEEP_SAMPLES - done, (size_t)I2S_DMA_BUF_LEN);
    memcpy(block, s_beepPcm + done, n * sizeof(int16_t));
    if (!playSamples(block, n)) return;
    done += n;
  }
}

static void writeSilenceBytes(size_t bytes) {
  static const int16_t zeros[I2S_DMA_BUF_LEN] = {};
  while (bytes > 0 && !audioStopRequested()) {
    size_t written = 0;
    esp_err_t err = i2sWrite(zeros, min(bytes, sizeof(zeros)), &written);
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) break;
    bytes -= written;
  }
}

static void playSilenceMsBlocking(int ms) {
  writeSilenceBytes((size_t)ms * I2S_SAMPLE_RATE / 1000 * sizeof(int16_t));
}

// The driver keeps a half-filled DMA buffer between writes, and the next write
// continues in it while it is still queued for playing. A playback starting just
// as the DMA reaches that buffer would be written into a buffer being played.
// Ending every playback on a buffer boundary starts the next in a free buffer.
static void padToDmaBufferBoundary() {
  if (s_dmaBufFill) writeSilenceBytes(I2S_DMA_BUF_BYTES - s_dmaBufFill);
}

// Stopping the channel cuts the sound at once but leaves the unplayed buffers as
// they are, and enabling it plays the ring from the first buffer. Preloading
// silence overwrites all of it, so the cut-off speech cannot come back.
static void i2sDropBufferedAudio() {
  static const int16_t silence[I2S_DMA_BUF_COUNT * I2S_DMA_BUF_LEN] = {};
  size_t loaded = 0;
  i2s_channel_disable(s_i2sTx);
  i2s_channel_preload_data(s_i2sTx, silence, sizeof(silence), &loaded);
  i2s_channel_enable(s_i2sTx);
  // The preload filled every buffer, so the next write takes a fresh one.
  s_dmaBufFill = 0;
}

static TaskHandle_t s_audioTask = nullptr;
static constexpr uint32_t AUDIO_TASK_STACK = 8192;

// Speaks the word and the rest of its phrase, as far as it is queued. The tts task
// synthesizes while this plays what it has made so far.
static bool speakPhraseBlocking(const AudioItem& first, float speed) {
  static char utterance[UTTERANCE_MAX];
  strlcpy(utterance, first.text, sizeof(utterance));
  const uint32_t waitStart = millis();
  for (;;) {
    const JoinResult r = audioQueueJoinNext(first.tuningId, utterance, sizeof(utterance));
    if (r == JoinResult::PhraseEnded) break;
    if (r == JoinResult::QueueEnded) {
      if (millis() - waitStart >= JOIN_WAIT_MS) break;
      vTaskDelay(1);
    }
  }
  if (audioStopRequested() || !ttsStart(utterance, speed)) return false;
  int16_t block[I2S_DMA_BUF_LEN];
  while (ttsActive()) {
    const size_t n = ttsRead(block, I2S_DMA_BUF_LEN, 5);
    if (n > 0 ? !playSamples(block, n) : audioStopRequested()) {
      ttsStop();
      return false;
    }
  }
  return true;
}

static void audioTask(void* pv) {
  (void)pv;
  for (;;) {
    if (audioTakeAbortRequest()) i2sDropBufferedAudio();

    if (audioQueueIsEmpty()) {
      if (g_audioPlaying) {
        padToDmaBufferBoundary();
        g_audioPlaying = false;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    if (!g_audioPlaying) {
      audioAmpOn();
      vTaskDelay(pdMS_TO_TICKS(2));
      g_audioPlaying = true;
    }

    // A key press may have aborted while the amplifier came on: the loop takes the abort first.
    AudioItem it;
    if (!audioQueuePop(it)) continue;
    if (!tuningIdCancelled(it.tuningId)) {
      g_playingTuningId = it.tuningId;
      const float speed = g_speechSpeedFactor;
      if (it.type == AUDIO_SILENCE || it.type == AUDIO_NAME_GAP) {
        playSilenceMsBlocking((int)lrintf(it.silenceMs / speed));
      } else if (it.type == AUDIO_TONE) {
        playBeepBlocking();
      } else if (speakPhraseBlocking(it, speed)) {
        playSilenceMsBlocking((int)lrintf(SPEECH_GAP_MS / speed));
      }
      g_playingTuningId = 0;
    }
    // A tuning announcement ends with its last queued item.
    uint32_t nextTuningId = 0;
    if (it.tuningId != 0 && (!audioQueueFrontTuningId(nextTuningId) || nextTuningId != it.tuningId)) {
      g_tuningEndMs = millis();
      g_tuningDoneId = it.tuningId;
    }
  }
}

void initSpeech() {
  if (AMP_SD_PIN >= 0) pinMode(AMP_SD_PIN, OUTPUT);

  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = I2S_DMA_BUF_COUNT;
  chanCfg.dma_frame_num = I2S_DMA_BUF_LEN;
  chanCfg.auto_clear = true;
  i2s_new_channel(&chanCfg, &s_i2sTx, nullptr);

  // 16-bit MSB-aligned frames, sound on the left slot only.
  i2s_std_config_t stdCfg = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
    .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)I2S_BCLK_PIN,
      .ws = (gpio_num_t)I2S_LRCLK_PIN,
      .dout = (gpio_num_t)I2S_DOUT_PIN,
      .din = I2S_GPIO_UNUSED,
      .invert_flags = {},
    },
  };
  stdCfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  i2s_channel_init_std_mode(s_i2sTx, &stdCfg);
  i2s_channel_enable(s_i2sTx);

  applyVolumeLevel(DEFAULT_VOLUME_LEVEL);
  initBeep();
  if (!ttsInit()) Serial.println("SPEECH: the synthesizer did not start");
  // On core 0 with the synthesis task, away from the main loop on core 1.
  xTaskCreatePinnedToCore(audioTask, "audioTask", AUDIO_TASK_STACK, nullptr, 2, &s_audioTask, 0);
}

void playSilenceMs(int ms) {
  if (ms <= 0) return;
  (void)audioEnqueueSilence((uint16_t)ms);
}

void playNameGap() { (void)audioQueuePush({AUDIO_NAME_GAP, NAME_GAP_MS, g_enqueueTuningId, {}}); }

void playDigit(int d) {
  static const char* const kDigits[] = {"zero", "one", "two", "three", "four",
                                        "five", "six", "seven", "eight", "nine"};
  if (d >= 0 && d <= 9) speakTextToken(kDigits[d]);
}

static inline bool isDigitChar(char c) { return c >= '0' && c <= '9'; }

// Queues words that may be longer than one queue item, cut at spaces.
static void enqueueWords(const char* words) {
  while (*words) {
    size_t n = strlen(words);
    if (n >= SPEECH_TEXT_MAX) {
      n = SPEECH_TEXT_MAX - 1;
      while (n > 0 && words[n] != ' ') --n;
      if (n == 0) return;
    }
    char part[SPEECH_TEXT_MAX];
    memcpy(part, words, n);
    part[n] = '\0';
    (void)audioEnqueueText(part);
    words += n;
    while (*words == ' ') ++words;
  }
}

void speakNumber(const String& s) {
  if (!g_speechEnabled) return;
  bool decimals = false;
  for (size_t i = 0; i < s.length();) {
    const char c = s[i];
    if (!isDigitChar(c)) {
      if (c == '.' || c == ',') {
        speakTextToken("point");
        decimals = true;
      } else if (c == ' ') {
        playSilenceMs(60);
        decimals = false;
      }
      ++i;
      continue;
    }
    size_t end = i;
    while (end < s.length() && isDigitChar(s[end])) ++end;
    char words[SPEECH_NUMBER_MAX];
    const bool whole = !decimals && end - i <= 9 && (c != '0' || end - i == 1);
    if (whole && speechNumberText((uint32_t)s.substring(i, end).toInt(), words, sizeof(words))) {
      enqueueWords(words);
    } else {
      for (size_t d = i; d < end; ++d) playDigit(s[d] - '0');
    }
    i = end;
  }
}

void speakCode(const String& digits) {
  for (size_t i = 0; i < digits.length(); ++i) {
    if (isDigitChar(digits[i])) playDigit(digits[i] - '0');
  }
  playSilenceMs(250);
}

void speakDigitsAndPoint(const String& s) {
  speakNumber(s);
  playSilenceMs(250);
}

// Plays "ten".."sixty"; false if tens is out of range.
static bool playTens(int tens) {
  static const char* const kTens[] = {"ten", "twenty", "thirty", "forty", "fifty", "sixty"};
  if (tens < 1 || tens > 6) return false;
  return speakTextToken(kTens[tens - 1]);
}

void speakSValue(const SMeterReading& reading) {
  if (!g_speechEnabled) return;
  speakLabel("s_meter");
  playDigit((int)min<uint8_t>(reading.sUnits, 9));
  if (reading.dbOverS9) {
    playSilenceMs(60);
    speakToken("plus");
    playSilenceMs(60);
    if (reading.dbOverS9 % 10 == 0 && playTens(reading.dbOverS9 / 10)) {
      playSilenceMs(250);
    } else {
      speakDigitsAndPoint(String(reading.dbOverS9));  // ends with the trailing pause
    }
  } else {
    playSilenceMs(250);
  }
}

bool speakToken(const String& token) {
  if (!g_speechEnabled) return false;

  String normalized = token;
  normalized.trim();
  normalized.toLowerCase();
  normalized.replace("-", "_");
  if (!normalized.length()) return false;

  int spacePos = normalized.indexOf(' ');
  if (spacePos >= 0) {
    bool ok = true;
    int start = 0;
    while (start < normalized.length()) {
      while (start < normalized.length() && normalized[start] == ' ') start++;
      if (start >= normalized.length()) break;
      int end = normalized.indexOf(' ', start);
      if (end < 0) end = normalized.length();
      ok = speakToken(normalized.substring(start, end)) && ok;
      start = end;
      while (start < normalized.length() && normalized[start] == ' ') start++;
      if (start < normalized.length()) playSilenceMs(60);
    }
    return ok;
  }

  return speakTextToken(normalized.c_str());
}

static LabelMode s_labelMode = LabelMode::Verbose;

LabelModeScope::LabelModeScope(LabelMode mode) : previous_(s_labelMode) { s_labelMode = mode; }
LabelModeScope::~LabelModeScope() { s_labelMode = previous_; }

LabelMode labelMode() { return s_labelMode; }

bool labelSpoken() {
  switch (s_labelMode) {
    case LabelMode::Always: return true;
    case LabelMode::Never: return false;
    case LabelMode::Verbose: break;
  }
  return g_verboseSpeech;
}

bool speakLabel(const String& token) {
  if (!g_speechEnabled || !labelSpoken()) return true;
  bool ok = speakToken(token);
  playNameGap();
  return ok;
}

bool speakTokenState(const String& token, bool on) {
  if (!g_speechEnabled) return false;
  bool ok = speakLabel(token);
  return speakToken(on ? "on" : "off") && ok;
}

bool speakTokenPercent(const String& token, uint8_t percent) {
  if (!g_speechEnabled) return false;
  bool ok = speakLabel(token);
  speakNumber(String((int)percent));
  playSilenceMs(60);
  return speakToken("percent") && ok;
}

void speakValueOk() {
  if (!g_speechEnabled || !g_verboseSpeech) return;
  playSilenceMs(60);
  speakOk();
}

void speakDone(const String& name) {
  if (!g_speechEnabled) return;
  if (s_labelMode == LabelMode::Never) speakValueOk();
  else speakToken(name);
}

void speakOk() { speakToken("ok"); }
void speakError() { speakToken("error"); }
void speakTimeout() { speakToken("timeout"); }
void speakNotAvailable() { speakToken("notavailable"); }
void speakLimit(bool atMax) { speakToken(atMax ? "maximum" : "minimum"); }
void playBeep() { if (g_speechEnabled) (void)audioQueuePush({AUDIO_TONE, 0, g_enqueueTuningId, {}}); }

void applyVolumeLevel(uint8_t lvl) {
  if (lvl < 1) lvl = 1;
  if (lvl > 9) lvl = 9;
  g_volumeLevel = lvl;
  g_speechVolume = volumeLevelToGain(lvl);
}

void speakVolumeLevel(uint8_t lvl) {
  if (lvl < 1) lvl = 1;
  if (lvl > 9) lvl = 9;
  playDigit(lvl);
}

static const char* const kSpeechSpeedNames[SPEECH_SPEED_COUNT] = {"SLOW", "NORMAL", "FAST"};
static_assert(SPEECH_VOICE_COUNT == TTS_VOICE_COUNT, "a name for every synthesizer voice");
static const char* const kSpeechVoiceNames[SPEECH_VOICE_COUNT] = {"ESPEAK", "MALE", "FEMALE"};
SpeechVoice g_speechVoice = SpeechVoice::Espeak;

void applySpeechVoice(SpeechVoice voice) {
  if ((uint8_t)voice >= SPEECH_VOICE_COUNT) voice = SpeechVoice::Espeak;
  g_speechVoice = voice;
  ttsSetVoice((uint8_t)voice);
}

const char* speechVoiceName(SpeechVoice voice) {
  return (uint8_t)voice < SPEECH_VOICE_COUNT ? kSpeechVoiceNames[(uint8_t)voice] : "ESPEAK";
}

bool parseSpeechVoice(const String& word, SpeechVoice& out) {
  String w = word;
  w.trim();
  for (uint8_t i = 0; i < SPEECH_VOICE_COUNT; ++i) {
    if (w.equalsIgnoreCase(kSpeechVoiceNames[i])) {
      out = (SpeechVoice)i;
      return true;
    }
  }
  return false;
}

void speakSpeechVoice() {
  if (!g_speechEnabled) return;
  speakLabel("voice");
  speakToken(speechVoiceName(g_speechVoice));
}

void applySpeechSpeed(SpeechSpeed speed) {
  if ((uint8_t)speed >= SPEECH_SPEED_COUNT) speed = SpeechSpeed::Normal;
  g_speechSpeed = speed;
  g_speechSpeedFactor = kSpeechSpeedFactors[(uint8_t)speed];
}

const char* speechSpeedName(SpeechSpeed speed) {
  return (uint8_t)speed < SPEECH_SPEED_COUNT ? kSpeechSpeedNames[(uint8_t)speed] : "NORMAL";
}

bool parseSpeechSpeed(const String& word, SpeechSpeed& out) {
  String w = word;
  w.trim();
  for (uint8_t i = 0; i < SPEECH_SPEED_COUNT; ++i) {
    if (w.equalsIgnoreCase(kSpeechSpeedNames[i])) {
      out = (SpeechSpeed)i;
      return true;
    }
  }
  return false;
}

void speakSpeechSpeed() {
  if (!g_speechEnabled) return;
  speakLabel("speed");
  speakToken(speechSpeedName(g_speechSpeed));
}

static void playDigitsFromCString(const char* s) {
  if (!s) return;
  for (const char* p = s; *p; ++p) {
    if (*p >= '0' && *p <= '9') playDigit((int)(*p - '0'));
  }
}

void speakProfileIdentityFromSlot(uint8_t id, bool withOk) {
  const RadioProfile* sp = profileForSlot(id);
  if (!sp || !g_speechEnabled) return;

  switch (sp->vendor) {
    case VoiceVendor::Icom: speakTextToken("icom"); break;
    case VoiceVendor::Yaesu: speakTextToken("yaesu"); break;
    case VoiceVendor::Kenwood: speakTextToken("kenwood"); break;
    case VoiceVendor::Elecraft: speakTextToken("elecraft"); break;
    case VoiceVendor::Xiegu: speakTextToken("xiegu"); break;
  }

  playSilenceMs(80);
  playDigitsFromCString(sp->voiceDigits);
  if (withOk) {
    playSilenceMs(60);
    speakTextToken("ok");
  }
}

void speakBootProfile() {
  speakProfileIdentityFromSlot(g_profileId, true);
}

void listVoices() {
  SpeechText t;
  for (size_t i = 0; speechTextAt(i, &t); ++i) Serial.println(t.token);
}

bool playNamedVoice(const String& token) {
  return speakToken(token);
}

// Waits for each word, so that the console shows what is spoken now.
void voiceTest() {
  Serial.println("Voice TEST...");
  SpeechText t;
  for (size_t i = 0; speechTextAt(i, &t); ++i) {
    while (!audioQueueIsEmpty() || g_audioPlaying) delay(5);
    Serial.print("  ");
    Serial.println(t.token);
    (void)audioEnqueueText(t.text);
  }
  Serial.println("Voice TEST done.");
}

void printTtsStatus() {
  const TtsStats t = ttsLastStats();
  Serial.printf("TTS: first block %lu ms, %lu silent, first sound %lu ms, late %lu ms, "
                "synthesis %lu ms (%lu waiting), speech %lu ms, stack free %lu B, heap free %u B\n",
                (unsigned long)(t.firstBlockUs / 1000),
                (unsigned long)t.silentBlocks, (unsigned long)(t.firstSoundUs / 1000),
                (unsigned long)(t.lateUs / 1000), (unsigned long)(t.synthUs / 1000),
                (unsigned long)(t.waitUs / 1000),
                (unsigned long)(t.samples * 1000ull / TTS_SAMPLE_RATE), (unsigned long)t.stackFree,
                (unsigned)ESP.getFreeHeap());
}

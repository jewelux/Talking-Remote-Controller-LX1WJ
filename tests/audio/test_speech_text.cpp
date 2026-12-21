// Tests for the spoken words (firmware/speech_text.*).
#include "speech_text.h"
#include "test_runner.h"

#include <string.h>

#include <filesystem>
#include <set>
#include <string>

TEST(speech_text_covers_every_recorded_clip) {
  size_t clips = 0;
  for (const auto &f : std::filesystem::directory_iterator("../../firmware/voice_assets/voice_clips")) {
    const std::string name = f.path().stem().string();
    if (name.rfind("voice_", 0) != 0) continue;
    ++clips;
    if (!speechTextFind(name.substr(6).c_str())) printf("no text for %s\n", name.c_str());
    CHECK(speechTextFind(name.substr(6).c_str()) != nullptr);
  }
  CHECK(clips > 150);
}

TEST(speech_text_tokens_are_unique_and_fit) {
  std::set<std::string> seen;
  SpeechText t;
  for (size_t i = 0; speechTextAt(i, &t); ++i) {
    CHECK(seen.insert(t.token).second);
    CHECK(strlen(t.text) > 0 && strlen(t.text) < SPEECH_TEXT_MAX);
  }
}

TEST(speech_text_clean_removes_commands) {
  char out[16];
  CHECK(speechTextClean("[:nh]hi_there\n", out, sizeof(out)));
  CHECK(strcmp(out, ":nhhi there") == 0);
  CHECK(!speechTextClean("[] _", out, sizeof(out)));
  CHECK(speechTextClean("a text that is too long", out, sizeof(out)));
  CHECK(strlen(out) == sizeof(out) - 1);
}

TEST(speech_number_text) {
  const struct { uint32_t value; const char *text; } cases[] = {
      {0, "zero"}, {7, "seven"}, {10, "ten"}, {14, "fourteen"}, {20, "twenty"}, {28, "twenty eight"},
      {100, "one hundred"}, {144, "one hundred forty four"}, {1000, "one thousand"},
      {2400, "two thousand four hundred"}, {38400, "thirty eight thousand four hundred"},
      {1000005, "one million five"}};
  char out[SPEECH_NUMBER_MAX];
  for (const auto &c : cases) {
    CHECK(speechNumberText(c.value, out, sizeof(out)));
    CHECK(strcmp(out, c.text) == 0);
  }
  CHECK(speechNumberText(777777777, out, sizeof(out)));  // the longest
  CHECK(!speechNumberText(1000000000, out, sizeof(out)));
  CHECK(!speechNumberText(777, out, 10));
}

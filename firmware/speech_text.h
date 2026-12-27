// The words the firmware speaks, as text for the speech synthesizer. Arduino-free
// so the host tests can check it.
#pragma once

#include <stddef.h>
#include <stdint.h>

// The longest text of one spoken item, with the terminator.
static constexpr size_t SPEECH_TEXT_MAX = 48;

struct SpeechText {
  const char* token;  // the name used in the code and on the console
  const char* text;   // what the synthesizer reads, spelled for espeak-ng's English
};

// Ordered by topic. False past the end.
bool speechTextAt(size_t i, SpeechText* out);
// The text of a token (lower case, '_' for '-'); nullptr when it is not in the table.
const char* speechTextFind(const char* token);
// Room for any number speechNumberText writes.
static constexpr size_t SPEECH_NUMBER_MAX = 112;
// A whole number below a thousand million in words: 14 "fourteen", 2400 "two thousand
// four hundred". False, and no text, for a larger one.
bool speechNumberText(uint32_t value, char* out, size_t outSize);
// Copies text that is not from the table, without what the synthesizer could take as
// markup ('[', ']', control characters, anything but ASCII); '_' becomes a space.
// False when nothing to speak is left.
bool speechTextClean(const char* in, char* out, size_t outSize);

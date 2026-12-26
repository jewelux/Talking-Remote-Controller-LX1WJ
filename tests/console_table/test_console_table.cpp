// Tests for the console command table (firmware/ui_console_commands.inc): the order of its word
// commands matters only where a command for fewer radios takes over a pattern on those radios.
#include <cstdio>
#include <string>

#include "console_command_scope.h"
#include "radio_profile_table.h"
#include "test_runner.h"

namespace {

struct Entry {
  const char* pattern;  // nullptr for a family
  ConsoleMatch match;
  ConsoleScope scope;
};

constexpr Entry kEntries[] = {
#define CONSOLE_WORD(handler, pattern, match, scope) {pattern, ConsoleMatch::match, ConsoleScope::scope},
#define CONSOLE_FAMILY(handler, scope) {nullptr, ConsoleMatch::Family, ConsoleScope::scope},
#include "ui_console_commands.inc"
#undef CONSOLE_WORD
#undef CONSOLE_FAMILY
};
constexpr size_t kEntryCount = sizeof(kEntries) / sizeof(kEntries[0]);

bool isWord(const Entry& e) { return e.match != ConsoleMatch::Family; }

// Whether every line that b takes is taken by a first.
bool hides(const Entry& a, const Entry& b) {
  if (a.match == ConsoleMatch::Exact) return b.match == ConsoleMatch::Exact && std::string(a.pattern) == b.pattern;
  return std::string(b.pattern).rfind(a.pattern, 0) == 0;
}

const RadioProfile& profileOf(RadioModel model) {
  for (size_t i = 0; i < profileCount(); ++i) {
    if (profileAt(i).model == model) return profileAt(i);
  }
  CHECK(false);
  return profileAt(0);
}

// The word command that takes upper on profile, as the console tries them (the families left
// out), or nullptr when none does.
const Entry* wordEntryFor(const char* upper, const RadioProfile& profile) {
  for (const Entry& e : kEntries) {
    if (isWord(e) && consoleScopeIncludes(e.scope, profile) && consolePatternMatches(e.pattern, e.match, upper)) {
      return &e;
    }
  }
  return nullptr;
}

// Its pattern, or "" when none takes upper.
std::string wordFor(const char* upper, const RadioProfile& profile) {
  const Entry* e = wordEntryFor(upper, profile);
  return e ? e->pattern : "";
}

// Its scope; Any when none takes upper.
ConsoleScope scopeFor(const char* upper, const RadioProfile& profile) {
  const Entry* e = wordEntryFor(upper, profile);
  return e ? e->scope : ConsoleScope::Any;
}

}  // namespace

TEST(word_patterns_are_upper_case_and_not_empty) {
  for (const Entry& e : kEntries) {
    if (!isWord(e)) continue;
    CHECK(e.pattern[0] != '\0');
    for (const char* c = e.pattern; *c; ++c) CHECK(!(*c >= 'a' && *c <= 'z'));
  }
}

// A command that comes first and takes all of a later command's lines is allowed only when it is
// for fewer radios: it takes the pattern over there. Otherwise the later one could never run.
TEST(no_word_command_is_hidden) {
  for (size_t p = 0; p < profileCount(); ++p) {
    const RadioProfile& profile = profileAt(p);
    for (size_t i = 0; i < kEntryCount; ++i) {
      const Entry& a = kEntries[i];
      if (!isWord(a) || !consoleScopeIncludes(a.scope, profile)) continue;
      for (size_t j = i + 1; j < kEntryCount; ++j) {
        const Entry& b = kEntries[j];
        if (!isWord(b) || !consoleScopeIncludes(b.scope, profile) || !hides(a, b)) continue;
        if (consoleScopeRank(a.scope) <= consoleScopeRank(b.scope)) {
          std::printf("  slot %u: \"%s\" (entry %u) hides \"%s\" (entry %u)\n", (unsigned)profile.slot, a.pattern,
                      (unsigned)i, b.pattern, (unsigned)j);
          CHECK(false);
        }
      }
    }
  }
}

TEST(longer_patterns_win_within_a_scope) {
  const RadioProfile& ic7300 = profileOf(RadioModel::Ic7300);
  CHECK(wordFor("RIT STEP 10", ic7300) == "RIT STEP");
  CHECK(wordFor("RIT ON", ic7300) == "RIT ON");
  CHECK(wordFor("RIT 100", ic7300) == "RIT ");
  CHECK(wordFor("FREQMHZ 14.074", ic7300) == "FREQMHZ ");
  CHECK(wordFor("FREQ 14074", ic7300) == "FREQ ");
  CHECK(wordFor("PROFILE RESET", ic7300) == "PROFILE RESET");
  CHECK(wordFor("PROFILE 3", ic7300) == "PROFILE ");
}

TEST(a_radio_takes_over_its_own_patterns) {
  const RadioProfile& ftdx10 = profileOf(RadioModel::Ftdx10);
  CHECK(scopeFor("PBT1 STEP 10", ftdx10) == ConsoleScope::Ftdx10);
  CHECK(wordFor("RIT STEP 10", ftdx10) == "RIT STEP");
  CHECK(wordFor("BAND 40", ftdx10) == "BAND ");
  CHECK(scopeFor("TRANSCEIVE?", ftdx10) == ConsoleScope::Ftdx10);
  CHECK(scopeFor("MONITOR?", ftdx10) == ConsoleScope::Any);
  const RadioProfile& ft857 = profileOf(RadioModel::Ft857);
  CHECK(scopeFor("VFO A", ft857) == ConsoleScope::Ft8x7);
  CHECK(scopeFor("RXTX?", ft857) == ConsoleScope::Ft857);
  const RadioProfile& ft817 = profileOf(RadioModel::Ft817);
  CHECK(scopeFor("RXTX?", ft817) == ConsoleScope::Any);
  CHECK(scopeFor("VFO A", profileOf(RadioModel::Ic7300)) == ConsoleScope::Any);
  CHECK(scopeFor("VFO A=B", ft817) == ConsoleScope::Ft8x7);
  CHECK(scopeFor("VFO A=B", ftdx10) == ConsoleScope::Any);
}

TEST(raw_ascii_commands_are_for_ascii_radios_only) {
  CHECK(wordFor("FB?", profileOf(RadioModel::Ic7300)) == "");
  CHECK(wordFor("FB?", profileOf(RadioModel::Ft857)) == "");
  CHECK(wordFor("FB?", profileOf(RadioModel::Ftdx10)) == "FB?");
}

TEST(filter_width_is_blocked_on_yaesu_ascii_only) {
  CHECK(scopeFor("FILWIDTH?", profileOf(RadioModel::Ftdx10)) == ConsoleScope::YaesuAscii);
  CHECK(scopeFor("FILWIDTH NEXT", profileOf(RadioModel::Ftdx10)) == ConsoleScope::YaesuAscii);
  CHECK(scopeFor("FILWIDTH?", profileOf(RadioModel::Ic7300)) == ConsoleScope::Any);
}

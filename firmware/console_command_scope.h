#pragma once

// How the console command table (ui_console_commands.inc) matches a command and which radios a
// command is for. Arduino-free, so tests/console_table checks the table on the host.

#include <stdint.h>
#include <string.h>

#include "ft8x7_model.h"
#include "radio_profile_types.h"

// Exact: the whole line. Prefix: the line starts with the pattern (arguments follow). Family: a
// handler that recognises its own commands and returns false for the others.
enum class ConsoleMatch : uint8_t { Exact, Prefix, Family };

// The radios a command is for. A command of a narrower scope may come before a broader one with
// the same pattern and take it over on its radios (tests/console_table checks that no other
// command is hidden).
enum class ConsoleScope : uint8_t {
  Any,
  NotFt8x7,    // every radio but the FT-817/818/857/897
  Ascii,       // Kenwood, Elecraft and Yaesu ASCII CAT
  YaesuAscii,  // the Yaesu FTDX family
  Ft8x7,       // FT-817/818/857/897
  Ft847,
  Ft857,       // FT-857/897
  Ftdx10,
};

constexpr bool consoleScopeIncludes(ConsoleScope scope, const RadioProfile& profile) {
  switch (scope) {
    case ConsoleScope::Any: return true;
    case ConsoleScope::NotFt8x7: return profile.protocol != PROTO_YAESU_FT8X7;
    case ConsoleScope::Ascii: return isAsciiProtocol(profile.protocol);
    case ConsoleScope::YaesuAscii: return profile.protocol == PROTO_YAESU_FTDX_ASCII;
    case ConsoleScope::Ft8x7: return profile.protocol == PROTO_YAESU_FT8X7;
    case ConsoleScope::Ft847: return profile.protocol == PROTO_YAESU_FT847;
    case ConsoleScope::Ft857:
      return profile.protocol == PROTO_YAESU_FT8X7 && ft8x7ModelFor(profile.model) == Ft8x7Model::Ft857;
    case ConsoleScope::Ftdx10: return profile.model == RadioModel::Ftdx10;
  }
  return false;
}

// How narrow a scope is: one model 2, one protocol 1, all or nearly all radios 0.
constexpr uint8_t consoleScopeRank(ConsoleScope scope) {
  switch (scope) {
    case ConsoleScope::Any:
    case ConsoleScope::NotFt8x7: return 0;
    case ConsoleScope::Ascii:
    case ConsoleScope::YaesuAscii:
    case ConsoleScope::Ft8x7:
    case ConsoleScope::Ft847: return 1;
    case ConsoleScope::Ft857:
    case ConsoleScope::Ftdx10: return 2;
  }
  return 0;
}

// The radios of a scope, for "<command> -> <radios> only".
constexpr const char* consoleScopeRadios(ConsoleScope scope) {
  switch (scope) {
    case ConsoleScope::Any: return "all radios";
    case ConsoleScope::NotFt8x7: return "non FT-8x7 radios";
    case ConsoleScope::Ascii: return "ASCII CAT radios";
    case ConsoleScope::YaesuAscii: return "Yaesu FTDX radios";
    case ConsoleScope::Ft8x7: return "FT-817/818/857/897";
    case ConsoleScope::Ft847: return "FT-847";
    case ConsoleScope::Ft857: return "FT-857/897";
    case ConsoleScope::Ftdx10: return "FTDX10";
  }
  return "";
}

// Whether a word command's pattern takes the upper-case line.
inline bool consolePatternMatches(const char* pattern, ConsoleMatch match, const char* upper) {
  if (match == ConsoleMatch::Exact) return strcmp(pattern, upper) == 0;
  if (match == ConsoleMatch::Prefix) return strncmp(pattern, upper, strlen(pattern)) == 0;
  return false;
}

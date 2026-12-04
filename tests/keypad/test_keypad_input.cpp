// Tests for the keypad input state machine (firmware/keypad_input.*) and
// DigitBuffer. A recording fake stands in for the listener and the keymap.
#include "keypad_input.h"
#include "test_runner.h"

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace {

std::string keyId(uint8_t bank, char key) { return std::to_string(bank) + " " + key; }

const char *modeName(InputMode m) {
  switch (m) {
    case InputMode::Normal: return "Normal";
    case InputMode::BankSelect: return "BankSelect";
    case InputMode::ProfileSelect: return "ProfileSelect";
    case InputMode::ChoiceSelect: return "ChoiceSelect";
    case InputMode::ValueEntry: return "ValueEntry";
    case InputMode::FreqEntry: return "FreqEntry";
    case InputMode::CivAddrEntry: return "CivAddrEntry";
    case InputMode::RptOffsetEntry: return "RptOffsetEntry";
    case InputMode::MenuEntry: return "MenuEntry";
    case InputMode::RowEntry: return "RowEntry";
    case InputMode::SweepStartEntry: return "SweepStartEntry";
    case InputMode::SweepStopEntry: return "SweepStopEntry";
    case InputMode::PaVoltEntry: return "PaVoltEntry";
    case InputMode::BandEntry: return "BandEntry";
  }
  return "?";
}

struct Fake;
Fake *g_fake = nullptr;  // the Fake whose keymap is running an action
void runFakeAction();

// Records every listener call as one line. The keymap is a set of
// "bank key" ids per gesture; an action may also run a hook, e.g. to begin
// an entry. Actions log the key keypadActiveKey() names.
struct Fake : KeypadInputListener {
  std::vector<std::string> log;
  int activity = 0;
  int pressedActivity = 0;

  std::set<std::string> holds, shorts, doubles, doubleHolds, waits;
  std::map<std::string, std::function<void()>> hooks;  // "hold 1 0" -> hook
  std::map<std::string, Setting> focuses;  // "bank key" -> the focus the key sets
  std::map<std::string, Setting> doubleFocuses;  // "bank key" -> the focus its double gestures set
  std::map<uint8_t, Setting> homes;        // bank -> its home focus
  // The focus A, B and C were last bound for, and what the last action saw.
  Setting boundFocus = Setting::None;
  Setting activeFocus = Setting::None;
  bool activeFocusNew = false;
  std::string validModeDigits = "123456789";

  Fake() { g_fake = this; }

  // activeKey is "BANK<digit> <key> <SHORT|LONG|DOUBLE>"; logs "<gesture> <bank> <key>".
  void ran(const char *activeKey) {
    const std::string k = activeKey ? activeKey : "(null)";
    const std::string gesture = k.size() > 8 ? k.substr(8) : "";
    const char *name = gesture == "LONG" ? "hold" : gesture == "SHORT" ? "short"
                       : gesture == "DOUBLE" ? "double"
                       : gesture == "DOUBLE LONG" ? "doublehold" : nullptr;
    if (k.size() < 9 || k.compare(0, 4, "BANK") != 0 || k[5] != ' ' || k[7] != ' ' || !name) {
      log.push_back("action without key: " + k);
      return;
    }
    const std::string entry = std::string(name) + " " + keyId((uint8_t)(k[4] - '0'), k[6]);
    log.push_back(entry);
    activeFocus = keypadActiveFocus();
    activeFocusNew = keypadActiveFocusIsNew();
    auto hook = hooks.find(entry);
    if (hook != hooks.end()) hook->second();
  }

  void onActivity(bool pressed) override {
    ++activity;
    if (pressed) ++pressedActivity;
  }
  KeyBinding keyBinding(uint8_t bank, char key, Setting focus) override {
    const std::string id = keyId(bank, key);
    if (key >= 'A' && key <= 'C') boundFocus = focus;
    KeyBinding b;
    auto f = focuses.find(id);
    if (f != focuses.end()) b.focus = f->second;
    auto d = doubleFocuses.find(id);
    if (d != doubleFocuses.end()) b.doubleFocus = d->second;
    if (shorts.count(id)) b.shortAction = runFakeAction;
    if (holds.count(id)) b.holdAction = runFakeAction;
    if (doubles.count(id)) b.doubleAction = runFakeAction;
    if (doubleHolds.count(id)) b.doubleHoldAction = runFakeAction;
    b.waitsForDouble = waits.count(id) > 0;
    // Help names the gesture and, for A, B and C, the focus they are bound for.
    b.shortHelp = {"short", HelpVerb::Say};
    b.holdHelp = {"hold", HelpVerb::Say};
    b.doubleHelp = {"double", HelpVerb::Say};
    b.doubleHoldHelp = {"doublehold", HelpVerb::Say};
    return b;
  }
  Setting homeFocus(uint8_t bank) override {
    auto h = homes.find(bank);
    return h == homes.end() ? Setting::None : h->second;
  }
  void onHelpMode(bool on) override { log.push_back(on ? "help on" : "help off"); }
  void onHelp(const char *key, const GestureHelp &help) override {
    log.push_back(std::string("help ") + key + " " + help.label);
    activeFocus = keypadActiveFocus();
  }
  void onBankQuery(uint8_t bank) override { log.push_back("bank? " + std::to_string(bank)); }
  void onBankSelectStart() override { log.push_back("bank please"); }
  void onOneShotBank(uint8_t bank) override { log.push_back("once " + std::to_string(bank)); }
  void onDigitAccepted(const EntrySpec &entry, char key, const char *digits) override {
    log.push_back(std::string("digit ") + modeName(entry.mode) + " " + key + " " + digits);
  }
  void onValueDigit(const ValueSpec &spec, char key, const char *digits) override {
    log.push_back(std::string("value digit ") + spec.name + " " + key + " " + digits);
  }
  void onValueSay(const ValueSpec &spec, int32_t value) override {
    log.push_back(std::string("value say ") + spec.name + " " + std::to_string(value));
  }
  void onValueStepped(const ValueSpec &spec, int32_t value) override {
    log.push_back(std::string("value step ") + spec.name + " " + std::to_string(value));
  }
  void onValueStaged(const ValueSpec &spec, int32_t value) override {
    log.push_back(std::string("value staged ") + spec.name + " " + std::to_string(value));
  }
  void onLimit(const char *name, bool atMax) override {
    log.push_back(std::string("limit ") + name + (atMax ? " max" : " min"));
  }
  void onValueCommit(const ValueSpec &spec, int32_t value, TargetVfo targetVfo) override {
    log.push_back(std::string("value commit ") + spec.name + " " + std::to_string(value) + " vfo" +
                  std::to_string((int)targetVfo));
  }
  void onRejected(const char *label) override {
    log.push_back(std::string("rejected ") + label);
  }
  void onCommit(InputMode mode, const char *digits, TargetVfo targetVfo) override {
    log.push_back(std::string("commit ") + modeName(mode) + " [" + digits + "] vfo" +
                  std::to_string((int)targetVfo));
  }
  void onClear() override { log.push_back("clear"); }
  void onEntryTimeout(InputMode mode, const char *name) override {
    log.push_back(std::string("timeout ") + modeName(mode) + " " + name);
  }

  // The log since the last call, then cleared.
  std::vector<std::string> take() {
    std::vector<std::string> out;
    out.swap(log);
    return out;
  }
};

void runFakeAction() { g_fake->ran(keypadActiveKey()); }

// Mode select as the firmware has it: pick() decides, here by Fake::validModeDigits.
bool pickFakeMode(char key, uint8_t &mode) {
  if (key == '\0' || g_fake->validModeDigits.find(key) == std::string::npos) return false;
  mode = (uint8_t)(key - '0');
  return true;
}
void pickedFakeMode(char key, uint8_t) { g_fake->log.push_back(std::string("mode digit ") + key); }
void commitFakeMode(uint8_t mode, TargetVfo targetVfo) {
  g_fake->log.push_back("mode commit " + std::to_string(mode) + " vfo" + std::to_string((int)targetVfo));
}
constexpr ChoiceSpec kModeChoice = {"MODE SELECT", nullptr, 0, pickFakeMode, pickedFakeMode, commitFakeMode};
// The same, going round as the firmware's mode select does.
constexpr ChoiceSpec kCyclingModeChoice = {"MODE SELECT", nullptr, 0, pickFakeMode, pickedFakeMode,
                                           commitFakeMode, true};

// A choice from a table of keys and values.
constexpr ChoiceOption kLevelKeys[] = {{'1', 30}, {'4', 0}};
void pickedFakeLevel(char key, uint8_t value) {
  g_fake->log.push_back(std::string("level ") + key + " " + std::to_string(value));
}
void commitFakeLevel(uint8_t value, TargetVfo) { g_fake->log.push_back("level commit " + std::to_string(value)); }
constexpr ChoiceSpec kLevelChoice = {"LEVEL", kLevelKeys, 2, nullptr, pickedFakeLevel, commitFakeLevel};

using Log = std::vector<std::string>;

void printLog(const char *title, const Log &log) {
  fprintf(stderr, "    %s:\n", title);
  for (const std::string &line : log) fprintf(stderr, "      %s\n", line.c_str());
}

void checkLog(const char *file, int line, const Log &actual, const Log &expected) {
  if (actual == expected) return;
  fprintf(stderr, "  %s:%d: listener calls differ\n", file, line);
  printLog("actual", actual);
  printLog("expected", expected);
  ++test::g_checkFailures;
}

// The listener calls since the last check are exactly the given lines.
#define CHECK_LOG(fake, ...) checkLog(__FILE__, __LINE__, (fake).take(), Log{__VA_ARGS__})

// A key tapped and released at nowMs.
void tap(KeypadInput &in, char key, uint32_t nowMs = 0) {
  in.onKey(key, KeyGesture::Pressed, nowMs);
  in.onKey(key, KeyGesture::Released, nowMs);
}

// A key held until the HOLD event, then released.
void hold(KeypadInput &in, char key, uint32_t nowMs = 0) {
  in.onKey(key, KeyGesture::Pressed, nowMs);
  in.onKey(key, KeyGesture::Held, nowMs);
  in.onKey(key, KeyGesture::Released, nowMs);
}

void typeKeys(KeypadInput &in, const char *keys) {
  for (const char *k = keys; *k; ++k) tap(in, *k);
}

}  // namespace

// --- DigitBuffer ---------------------------------------------------------

TEST(digit_buffer_appends_until_full) {
  DigitBuffer<3> b;
  CHECK(b.empty());
  CHECK_EQ(b.c_str(), "");
  CHECK(b.push('1'));
  CHECK(b.push('*'));
  CHECK(b.push('5'));
  CHECK(!b.push('6'));
  CHECK_EQ(b.c_str(), "1*5");
  CHECK_EQ(b.length(), 3u);
  CHECK_EQ(b.indexOf('*'), 1);
  CHECK_EQ(b.indexOf('9'), -1);
  b.clear();
  CHECK(b.empty());
  CHECK_EQ(b.c_str(), "");
  CHECK_EQ(b.indexOf('1'), -1);
}

// --- Short, long and events that do nothing ---------------------------------

TEST(input_short_press_runs_short_action) {
  Fake f;
  f.shorts = {"1 7"};
  KeypadInput in(f);
  tap(in, '7');
  CHECK_LOG(f, "short 1 7");
}

TEST(input_short_press_without_action_is_unassigned) {
  Fake f;
  KeypadInput in(f);
  in.setBank(4);
  tap(in, 'B');
  CHECK_LOG(f, "rejected BANK4 B");
}

TEST(input_names_the_key_only_while_an_action_runs) {
  Fake f;
  f.holds = {"3 2"};
  std::string named;
  f.hooks["hold 3 2"] = [&] { named = keypadActiveKey() ? keypadActiveKey() : "(null)"; };
  KeypadInput in(f);
  in.setBank(3);
  CHECK(keypadActiveKey() == nullptr);
  hold(in, '2');
  CHECK_LOG(f, "hold 3 2");
  CHECK_EQ(named.c_str(), "BANK3 2 LONG");
  CHECK(keypadActiveKey() == nullptr);
  // The state machine's own keys run no bank action.
  tap(in, '*');
  CHECK_LOG(f, "bank? 3");
  CHECK(keypadActiveKey() == nullptr);
}

TEST(input_press_and_idle_only_report_activity) {
  Fake f;
  f.shorts = {"1 7"};
  KeypadInput in(f);
  in.onKey('7', KeyGesture::Pressed, 0);
  in.onKey('7', KeyGesture::Idle, 0);
  CHECK_LOG(f);
  CHECK_EQ(f.activity, 2);
  CHECK_EQ(f.pressedActivity, 1);
  in.onKey('7', KeyGesture::Released, 0);
  CHECK_EQ(f.activity, 3);
  CHECK_EQ(f.pressedActivity, 1);
}

// --- Hold swallowing ---------------------------------------------------------

TEST(input_hold_runs_long_action_and_swallows_release) {
  Fake f;
  f.holds = {"2 1"};
  f.shorts = {"2 1"};
  KeypadInput in(f);
  in.setBank(2);
  hold(in, '1');
  CHECK_LOG(f, "hold 2 1");
  // Only that one release is swallowed.
  tap(in, '1');
  CHECK_LOG(f, "short 2 1");
}

TEST(input_hold_without_long_action_is_unassigned_and_swallows_release) {
  Fake f;
  f.shorts = {"1 7"};
  KeypadInput in(f);
  in.onKey('7', KeyGesture::Pressed, 0);
  in.onKey('7', KeyGesture::Held, 0);
  CHECK_LOG(f, "rejected BANK1 7 LONG");
  in.onKey('7', KeyGesture::Released, 0);
  CHECK_LOG(f);
  // Only that one release is swallowed.
  tap(in, '7');
  CHECK_LOG(f, "short 1 7");
}

TEST(input_hold_without_any_action_is_unassigned_at_hold) {
  Fake f;
  KeypadInput in(f);
  hold(in, 'C');
  CHECK_LOG(f, "rejected BANK1 C LONG");
}

// Fixed by construction: FT-817 Bank 3 '1' long used to type its own release
// into the frequency entry it began.
TEST(input_release_of_hold_that_began_entry_is_not_typed) {
  Fake f;
  KeypadInput in(f);
  in.setBank(3);
  f.holds = {"3 1"};
  f.hooks["hold 3 1"] = [&] { in.beginEntry(InputMode::FreqEntry, TargetVfo::Current); };
  hold(in, '1');
  CHECK_LOG(f, "hold 3 1");
  CHECK_EQ(in.mode(), InputMode::FreqEntry);
  CHECK_EQ(in.digits(), "");
  tap(in, '1');
  CHECK_LOG(f, "digit FreqEntry 1 1");
}

// A key held through '#' is a co-press: '#' beeps instead of clearing, and
// the release of the held key does not run its short action.
TEST(input_clear_while_another_key_is_down_is_a_co_press) {
  Fake f;
  f.holds = {"1 3"};
  f.shorts = {"1 3"};
  KeypadInput in(f);
  f.hooks["hold 1 3"] = [&] { in.beginEntry(InputMode::FreqEntry); };
  in.onKey('3', KeyGesture::Pressed, 0);
  in.onKey('3', KeyGesture::Held, 0);
  tap(in, '#');
  in.onKey('3', KeyGesture::Released, 0);
  CHECK_LOG(f, "hold 1 3", "rejected TWO KEYS");
  // Nothing was cancelled.
  CHECK_EQ(in.mode(), InputMode::FreqEntry);
}

TEST(input_hold_of_hash_is_unassigned_and_swallows_release) {
  Fake f;
  KeypadInput in(f);
  hold(in, '#');
  CHECK_LOG(f, "rejected CLEAR LONG");
}

TEST(input_hold_of_d_and_hash_in_entry_acts_on_release) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  typeKeys(in, "5");
  hold(in, 'D');
  in.beginEntry(InputMode::CivAddrEntry);
  hold(in, '#');
  CHECK_LOG(f, "digit CivAddrEntry 5 5", "commit CivAddrEntry [5] vfo0", "clear");
}

// --- Double click ------------------------------------------------------------

TEST(input_waiting_key_runs_short_after_double_click_time) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  CHECK_LOG(f);
  CHECK(in.doubleClickPending());
  in.poll(1000 + KeypadInput::kDoubleClickMs);
  CHECK_LOG(f);
  const int before = f.activity;
  in.poll(1000 + KeypadInput::kDoubleClickMs + 1);
  CHECK_LOG(f, "short 1 0");
  CHECK_EQ(f.activity, before + 1);
  CHECK(!in.doubleClickPending());
  in.poll(5000);
  CHECK_LOG(f);
}

TEST(input_second_press_within_double_click_time_is_double) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  f.doubles = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  tap(in, '0', 1000 + KeypadInput::kDoubleClickMs);
  CHECK_LOG(f, "double 1 0");
  CHECK(!in.doubleClickPending());
  in.poll(5000);
  CHECK_LOG(f);
}

TEST(input_second_press_after_double_click_time_is_two_shorts) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  f.doubles = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  in.poll(1221);
  tap(in, '0', 1300);
  in.poll(1600);
  CHECK_LOG(f, "short 1 0", "short 1 0");
}

TEST(input_double_without_action_restarts_wait_and_runs_short_once) {
  Fake f;
  f.waits = {"8 2"};
  f.shorts = {"8 2"};
  KeypadInput in(f);
  in.setBank(8);
  tap(in, '2', 1000);
  tap(in, '2', 1100);
  in.poll(1300);
  CHECK_LOG(f);
  in.poll(1321);
  CHECK_LOG(f, "short 8 2");
}

// A tap then a hold is a double hold, never the key's long action: with none
// assigned it beeps, and the short it follows does not run.
TEST(input_hold_after_short_of_key_without_double_hold_beeps_and_drops_the_short) {
  Fake f;
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  f.holds = {"4 0"};
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  in.onKey('0', KeyGesture::Held, 1600);
  in.onKey('0', KeyGesture::Released, 1900);
  in.poll(5000);
  CHECK_LOG(f, "rejected BANK4 0 DOUBLE LONG");
  CHECK(!in.doubleClickPending());
  // Only that release is swallowed.
  tap(in, '0', 6000);
  in.poll(6300);
  CHECK_LOG(f, "short 4 0");
}

// --- Double hold: a short press, then a hold within the double-click time ----

// A key with a double hold, a short and a long action, bank 4 key '0'.
void giveDoubleHold(Fake &f) {
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  f.holds = {"4 0"};
  f.doubleHolds = {"4 0"};
}

TEST(input_hold_right_after_short_is_double_hold) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  hold(in, '0', 1100);
  CHECK_LOG(f, "doublehold 4 0");
  CHECK(!in.doubleClickPending());
  in.poll(5000);
  CHECK_LOG(f);
}

TEST(input_double_hold_action_is_named_double_long) {
  Fake f;
  giveDoubleHold(f);
  std::string named;
  f.hooks["doublehold 4 0"] = [&] { named = keypadActiveKey() ? keypadActiveKey() : "(null)"; };
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  hold(in, '0', 1100);
  CHECK_EQ(named.c_str(), "BANK4 0 DOUBLE LONG");
  CHECK(keypadActiveKey() == nullptr);
}

// The hold event comes long after the second press went down; the short must
// not run meanwhile, however often the main loop polls.
TEST(input_second_press_waits_for_the_double_hold) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  in.poll(1230);
  in.poll(1500);
  CHECK_LOG(f);
  CHECK(in.doubleClickPending());
  in.onKey('0', KeyGesture::Held, 1600);
  in.onKey('0', KeyGesture::Released, 1900);
  CHECK_LOG(f, "doublehold 4 0");
  in.poll(5000);
  CHECK_LOG(f);
}

TEST(input_double_hold_swallows_its_release) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  hold(in, '0', 1100);
  CHECK_LOG(f, "doublehold 4 0");
  // Only that release is swallowed.
  tap(in, '0', 3000);
  in.poll(3300);
  CHECK_LOG(f, "short 4 0");
}

TEST(input_hold_without_short_before_is_plain_long) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  hold(in, '0', 1000);
  CHECK_LOG(f, "hold 4 0");
}

TEST(input_hold_after_double_click_time_is_short_then_long) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.poll(1300);
  CHECK_LOG(f, "short 4 0");
  hold(in, '0', 1400);
  CHECK_LOG(f, "hold 4 0");
}

// The second press went down after the time, and the main loop had not polled:
// its own event runs the expired short first, so the hold is a plain long press.
TEST(input_second_press_after_double_click_time_is_not_double_hold) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1000 + KeypadInput::kDoubleClickMs + 1);
  in.onKey('0', KeyGesture::Held, 2000);
  in.onKey('0', KeyGesture::Released, 2100);
  CHECK_LOG(f, "short 4 0", "hold 4 0");
}

TEST(input_double_hold_key_still_takes_double_click) {
  Fake f;
  giveDoubleHold(f);
  f.doubles = {"4 0"};
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  tap(in, '0', 1100);
  CHECK_LOG(f, "double 4 0");
}

// A second press released after the time, with no hold, is two shorts like
// for any waiting key.
TEST(input_slow_second_press_of_double_hold_key_is_two_shorts) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  in.onKey('0', KeyGesture::Released, 1500);
  CHECK_LOG(f, "short 4 0");
  in.poll(2000);
  CHECK_LOG(f, "short 4 0");
}

// The short keeps waiting while the second press is down, however long that is.
TEST(input_second_press_holds_back_the_short_of_any_waiting_key) {
  Fake f;
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  in.poll(1500);
  CHECK_LOG(f);
  // Released after the time, with no hold: two shorts.
  in.onKey('0', KeyGesture::Released, 1600);
  CHECK_LOG(f, "short 4 0");
  in.poll(2000);
  CHECK_LOG(f, "short 4 0");
}

TEST(input_plain_hold_of_double_hold_key_without_long_beeps_as_long) {
  Fake f;
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  f.doubleHolds = {"4 0"};
  KeypadInput in(f);
  in.setBank(4);
  hold(in, '0', 1000);
  CHECK_LOG(f, "rejected BANK4 0 LONG");
}

// Two keys down at once beep and drop the waiting short; the second press of
// the double hold is part of it, so the hold does nothing either.
TEST(input_other_key_during_second_press_is_a_co_press) {
  Fake f;
  giveDoubleHold(f);
  f.shorts.insert("4 7");
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  tap(in, '7', 1150);
  in.onKey('0', KeyGesture::Held, 1600);
  in.onKey('0', KeyGesture::Released, 1900);
  in.poll(5000);
  CHECK_LOG(f, "rejected TWO KEYS");
  CHECK(!in.doubleClickPending());
}

TEST(input_clear_during_second_press_is_a_co_press) {
  Fake f;
  giveDoubleHold(f);
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('0', KeyGesture::Pressed, 1100);
  tap(in, '#', 1150);
  in.onKey('0', KeyGesture::Held, 1600);
  in.onKey('0', KeyGesture::Released, 1900);
  CHECK_LOG(f, "rejected TWO KEYS");
  CHECK(!in.doubleClickPending());
}

TEST(input_double_hold_needs_same_bank) {
  Fake f;
  giveDoubleHold(f);
  f.waits.insert("3 0");
  f.shorts.insert("3 0");
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.setBank(3);
  hold(in, '0', 1100);
  CHECK_LOG(f, "short 4 0", "rejected BANK3 0 LONG");
}

// A waiting short answers before any later key, never after it.
TEST(input_waiting_short_runs_before_other_key) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0", "1 7"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  in.onKey('7', KeyGesture::Pressed, 1100);
  CHECK_LOG(f, "short 1 0");
  CHECK(!in.doubleClickPending());
  in.onKey('7', KeyGesture::Released, 1150);
  in.poll(1300);
  CHECK_LOG(f, "short 1 7");
}

TEST(input_waiting_short_runs_before_other_key_hold) {
  Fake f;
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  f.holds = {"4 2"};
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  hold(in, '2', 1100);
  in.poll(2000);
  CHECK_LOG(f, "short 4 0", "hold 4 2");
}

TEST(input_waiting_short_runs_before_unassigned_hold) {
  Fake f;
  f.waits = {"4 0"};
  f.shorts = {"4 0"};
  KeypadInput in(f);
  in.setBank(4);
  tap(in, '0', 1000);
  in.onKey('7', KeyGesture::Pressed, 1100);
  in.onKey('7', KeyGesture::Held, 1100);
  in.poll(2000);
  CHECK_LOG(f, "short 4 0", "rejected BANK4 7 LONG");
}

TEST(input_waiting_short_runs_before_other_waiting_key) {
  Fake f;
  f.waits = {"1 0", "1 1"};
  f.shorts = {"1 0", "1 1"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  tap(in, '1', 1100);
  CHECK_LOG(f, "short 1 0");
  CHECK(in.doubleClickPending());
  in.poll(1400);
  CHECK_LOG(f, "short 1 1");
}

TEST(input_waiting_short_runs_before_star_and_enter) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  tap(in, '*', 1100);
  tap(in, '0', 1400);
  tap(in, 'D', 1500);
  in.poll(2000);
  CHECK_LOG(f, "short 1 0", "bank? 1", "short 1 0", "rejected ENTER");
}

TEST(input_waiting_short_runs_before_bank_select) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  hold(in, '*', 1100);
  CHECK_LOG(f, "short 1 0", "bank please");
}

// The main loop may not have polled since the wait ran out: the next key runs
// the waiting short first, even the same key.
TEST(input_expired_wait_runs_before_same_key_without_poll) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  f.doubles = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  tap(in, '0', 1000 + KeypadInput::kDoubleClickMs + 1);
  CHECK_LOG(f, "short 1 0");
  in.poll(2000);
  CHECK_LOG(f, "short 1 0");
}

TEST(input_double_click_needs_same_bank) {
  Fake f;
  f.waits = {"1 0", "3 0"};
  f.shorts = {"1 0", "3 0"};
  f.doubles = {"1 0", "3 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  in.setBank(3);
  tap(in, '0', 1100);
  in.poll(1400);
  CHECK_LOG(f, "short 1 0", "short 3 0");
}

TEST(input_deferred_short_without_action_is_unassigned) {
  Fake f;
  f.waits = {"2 9"};
  KeypadInput in(f);
  in.setBank(2);
  tap(in, '9', 1000);
  in.poll(1300);
  CHECK_LOG(f, "rejected BANK2 9");
}

// --- Bank ('*') ----------------------------------------------------------------

TEST(input_star_short_says_bank) {
  Fake f;
  KeypadInput in(f);
  in.setBank(6);
  tap(in, '*');
  CHECK_LOG(f, "bank? 6");
}

TEST(input_bank_select_commits_on_the_digit) {
  Fake f;
  KeypadInput in(f);
  hold(in, '*');
  CHECK_EQ(in.mode(), InputMode::BankSelect);
  tap(in, '5');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 5);
  CHECK_LOG(f, "bank please", "commit BankSelect [5] vfo0");
  // The next short '*' is not mistaken for the release of the hold.
  tap(in, '*');
  CHECK_LOG(f, "bank? 5");
  // The next digit is a bank key again.
  tap(in, '3');
  CHECK_LOG(f, "rejected BANK5 3");
}

// --- One-shot bank: a digit pressed while '*' is still held ------------------

// '*' held to bank select and kept down while a digit is pressed.
void chordBank(KeypadInput &in, char digit) {
  in.onKey('*', KeyGesture::Pressed, 0);
  in.onKey('*', KeyGesture::Held, 0);
  tap(in, digit);
  in.onKey('*', KeyGesture::Released, 0);
}

TEST(input_one_shot_bank_runs_the_next_key_only) {
  Fake f;
  f.shorts = {"1 5", "4 5"};
  KeypadInput in(f);
  chordBank(in, '4');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 1);
  CHECK_LOG(f, "bank please", "once 4");
  tap(in, '5');
  tap(in, '5');
  CHECK_LOG(f, "short 4 5", "short 1 5");
}

TEST(input_one_shot_bank_takes_a_hold) {
  Fake f;
  f.holds = {"4 5"};
  f.shorts = {"1 5"};
  KeypadInput in(f);
  chordBank(in, '4');
  f.take();
  hold(in, '5');
  tap(in, '5');
  CHECK_LOG(f, "hold 4 5", "short 1 5");
}

// The one-shot bank ends with the key's beep too.
TEST(input_one_shot_bank_ends_with_an_unassigned_key) {
  Fake f;
  f.shorts = {"1 5"};
  KeypadInput in(f);
  chordBank(in, '4');
  f.take();
  tap(in, '5');
  tap(in, '5');
  CHECK_LOG(f, "rejected BANK4 5", "short 1 5");
}

// A key waiting for a double click keeps the one-shot bank until it answers.
TEST(input_one_shot_bank_waits_with_a_double_click_key) {
  Fake f;
  f.waits = {"4 0", "1 0"};
  f.shorts = {"4 0", "1 0"};
  f.doubles = {"4 0"};
  KeypadInput in(f);
  chordBank(in, '4');
  f.take();
  tap(in, '0', 1000);
  tap(in, '0', 1100);
  CHECK_LOG(f, "double 4 0");
  tap(in, '0', 2000);
  in.poll(2500);
  CHECK_LOG(f, "short 1 0");

  chordBank(in, '4');
  f.take();
  tap(in, '0', 3000);
  in.poll(3500);
  CHECK_LOG(f, "short 4 0");
  tap(in, '0', 4000);
  in.poll(4500);
  CHECK_LOG(f, "short 1 0");
}

TEST(input_clear_cancels_a_one_shot_bank) {
  Fake f;
  f.shorts = {"1 5", "4 5"};
  KeypadInput in(f);
  chordBank(in, '4');
  f.take();
  tap(in, '#');
  tap(in, '5');
  CHECK_LOG(f, "clear", "short 1 5");
}

// After the digit, any key pressed while '*' is still held is a co-press: it
// also drops the one-shot bank.
TEST(input_key_while_star_still_held_after_one_shot_is_a_co_press) {
  Fake f;
  f.shorts = {"1 5", "4 5"};
  KeypadInput in(f);
  in.onKey('*', KeyGesture::Pressed, 0);
  in.onKey('*', KeyGesture::Held, 0);
  tap(in, '4');
  tap(in, '5');
  in.onKey('*', KeyGesture::Released, 0);
  CHECK_LOG(f, "bank please", "once 4", "rejected TWO KEYS");
  tap(in, '5');
  CHECK_LOG(f, "short 1 5");
}

// Only a digit makes the chord; any other key is a co-press as always.
TEST(input_non_digit_while_star_held_in_bank_select_is_a_co_press) {
  Fake f;
  KeypadInput in(f);
  in.onKey('*', KeyGesture::Pressed, 0);
  in.onKey('*', KeyGesture::Held, 0);
  tap(in, 'A');
  in.onKey('*', KeyGesture::Released, 0);
  CHECK_EQ(in.mode(), InputMode::BankSelect);
  CHECK_LOG(f, "bank please", "rejected TWO KEYS");
}

// A digit pressed before the '*' hold opened bank select is a co-press.
TEST(input_digit_during_star_before_its_hold_is_a_co_press) {
  Fake f;
  KeypadInput in(f);
  in.onKey('*', KeyGesture::Pressed, 0);
  tap(in, '4');
  in.onKey('*', KeyGesture::Held, 0);
  in.onKey('*', KeyGesture::Released, 0);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 1);
  CHECK_LOG(f, "rejected TWO KEYS");
}

// A digit bank select takes not: beeps, and bank select stays.
TEST(input_one_shot_chord_with_zero_beeps) {
  Fake f;
  KeypadInput in(f);
  chordBank(in, '0');
  CHECK_EQ(in.mode(), InputMode::BankSelect);
  CHECK_LOG(f, "bank please", "rejected BANK SELECT 0");
}

TEST(input_bank_select_enter_is_unassigned_and_stays) {
  Fake f;
  KeypadInput in(f);
  in.setBank(2);
  hold(in, '*');
  tap(in, 'D');
  CHECK_EQ(in.bank(), 2);
  CHECK_EQ(in.mode(), InputMode::BankSelect);
  tap(in, '4');
  CHECK_EQ(in.bank(), 4);
  CHECK_LOG(f, "bank please", "rejected BANK SELECT D", "commit BankSelect [4] vfo0");
}

TEST(input_bank_select_rejects_other_keys) {
  Fake f;
  f.holds = {"1 3"};
  KeypadInput in(f);
  hold(in, '*');
  typeKeys(in, "0A");
  tap(in, '*');  // silent in bank select
  hold(in, '3');  // holds are ignored, the press is a digit
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 3);
  CHECK_LOG(f, "bank please", "rejected BANK SELECT 0", "rejected BANK SELECT A",
                        "commit BankSelect [3] vfo0");
}

TEST(input_bank_select_clear) {
  Fake f;
  KeypadInput in(f);
  hold(in, '*');
  tap(in, '#');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 1);
  CHECK_LOG(f, "bank please", "clear");
}

// --- Profile select --------------------------------------------------------------

TEST(input_profile_select_digit_rules) {
  Fake f;
  KeypadInput in(f);
  in.setBank(9);
  f.holds = {"9 A"};
  f.hooks["hold 9 A"] = [&] { in.beginProfileSelect(); };
  hold(in, 'A');  // its release is swallowed
  CHECK_EQ(in.mode(), InputMode::ProfileSelect);
  typeKeys(in, "0123B*");
  tap(in, 'A');
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "hold 9 A", "rejected PROFILE 0", "digit ProfileSelect 1 1",
                        "digit ProfileSelect 2 12", "rejected PROFILE 3",
                        "rejected PROFILE B", "rejected PROFILE *", "rejected PROFILE A",
                        "commit ProfileSelect [12] vfo0");
}

TEST(input_profile_select_zero_after_first_digit) {
  Fake f;
  KeypadInput in(f);
  in.beginProfileSelect();
  typeKeys(in, "10D");
  CHECK_LOG(f, "digit ProfileSelect 1 1", "digit ProfileSelect 0 10",
                        "commit ProfileSelect [10] vfo0");
}

// --- Entries -----------------------------------------------------------------------

TEST(input_frequency_entry_point_rules) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::FreqEntry, TargetVfo::B);
  typeKeys(in, "*14**");
  CHECK_LOG(f, "rejected FREQ POINT", "digit FreqEntry 1 1", "digit FreqEntry 4 14",
                        "digit FreqEntry * 14*", "rejected FREQ POINT");
  typeKeys(in, "123456");
  CHECK_LOG(f, "digit FreqEntry 1 14*1", "digit FreqEntry 2 14*12",
                        "digit FreqEntry 3 14*123", "digit FreqEntry 4 14*1234",
                        "digit FreqEntry 5 14*12345", "rejected FREQ 6");
  typeKeys(in, "AD");
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "rejected FREQ A", "commit FreqEntry [14*12345] vfo2");
}

TEST(input_frequency_entry_length_limit) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::FreqEntry);
  typeKeys(in, "123456789012");
  f.take();
  tap(in, '3');
  CHECK_LOG(f, "rejected FREQ 3");
  // The old code took a point after 12 digits.
  tap(in, '*');
  CHECK_LOG(f, "digit FreqEntry * 123456789012*");
  tap(in, 'D');
  CHECK_LOG(f, "commit FreqEntry [123456789012*] vfo0");
}

TEST(input_frequency_entry_point_counts_toward_length) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::FreqEntry);
  typeKeys(in, "1234567*123");
  f.take();
  typeKeys(in, "45");
  CHECK_LOG(f, "digit FreqEntry 4 1234567*1234", "rejected FREQ 5");
}

TEST(input_civ_address_entry_limits) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  typeKeys(in, "1488*D");
  CHECK_LOG(f, "digit CivAddrEntry 1 1", "digit CivAddrEntry 4 14",
                        "digit CivAddrEntry 8 148", "rejected CIVADDR 8",
                        "rejected CIVADDR *", "commit CivAddrEntry [148] vfo0");
}

TEST(input_bank6_entry_limits) {
  struct Case {
    InputMode mode;
    const char *accepted;
    const char *name;
  };
  const Case cases[] = {
      {InputMode::RptOffsetEntry, "5000", "RPTSHIFT"},
  };
  for (const Case &c : cases) {
    Fake f;
    KeypadInput in(f);
    in.beginEntry(c.mode);
    typeKeys(in, c.accepted);
    f.take();
    typeKeys(in, "9*");
    CHECK_LOG(f, std::string("rejected ") + c.name + " 9", std::string("rejected ") + c.name + " *");
    tap(in, 'D');
    CHECK_LOG(f, std::string("commit ") + modeName(c.mode) + " [" + c.accepted + "] vfo0");
  }
}

TEST(input_entry_ignores_holds) {
  Fake f;
  f.holds = {"1 5"};
  KeypadInput in(f);
  in.beginEntry(InputMode::FreqEntry);
  hold(in, '5');
  hold(in, '*');
  CHECK_EQ(in.mode(), InputMode::FreqEntry);
  CHECK_LOG(f, "digit FreqEntry 5 5", "digit FreqEntry * 5*");
}

// Entries and selections take a key as it goes down, not when it comes up.
TEST(input_entry_takes_the_key_on_press) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::FreqEntry);
  in.onKey('1', KeyGesture::Pressed, 0);
  CHECK_LOG(f, "digit FreqEntry 1 1");
  in.onKey('1', KeyGesture::Released, 0);
  CHECK_LOG(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current);
  in.onKey('2', KeyGesture::Pressed, 0);
  CHECK(in.choiceStaged());
  CHECK_LOG(f, "mode digit 2");
}

// A key that ends the mode on its press does nothing more in Normal mode: its
// hold runs no long action and beeps no "LONG", its release no short.
TEST(input_key_that_ends_the_mode_is_silent_until_released) {
  Fake f;
  f.shorts = {"5 5", "1 7"};
  f.holds = {"5 5"};
  KeypadInput in(f);
  hold(in, '*');
  f.take();
  in.onKey('5', KeyGesture::Pressed, 0);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 5);
  CHECK_LOG(f, "commit BankSelect [5] vfo0");
  in.onKey('5', KeyGesture::Held, 0);
  in.onKey('5', KeyGesture::Released, 0);
  CHECK_LOG(f);

  in.beginEntry(InputMode::FreqEntry);
  tap(in, '7');
  f.take();
  hold(in, 'D');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "commit FreqEntry [7] vfo0");

  in.beginEntry(InputMode::FreqEntry);
  hold(in, '#');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "clear");

  // The next press of the same key is a Normal-mode key again.
  tap(in, '5');
  CHECK_LOG(f, "short 5 5");
}

// A press while another key is down never reaches the keymap, so it cannot open
// an entry the first key's release would then type into.
TEST(input_press_while_another_key_is_down_is_a_co_press) {
  Fake f;
  f.shorts = {"1 1"};
  KeypadInput in(f);
  in.onKey('4', KeyGesture::Pressed, 0);
  tap(in, '1');
  in.onKey('4', KeyGesture::Released, 0);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "rejected TWO KEYS");
}

// --- Co-press: two keys down at once -----------------------------------------

// One beep, then silence until every key is up, whatever the order of events.
TEST(input_co_press_ignores_everything_until_all_keys_are_up) {
  Fake f;
  f.shorts = {"1 4", "1 5", "1 6"};
  f.holds = {"1 4", "1 5", "1 6"};
  KeypadInput in(f);
  in.onKey('4', KeyGesture::Pressed, 0);
  in.onKey('5', KeyGesture::Pressed, 10);
  in.onKey('6', KeyGesture::Pressed, 20);
  in.onKey('4', KeyGesture::Held, 500);
  in.onKey('5', KeyGesture::Held, 510);
  in.onKey('4', KeyGesture::Released, 600);
  in.onKey('5', KeyGesture::Released, 610);
  in.onKey('6', KeyGesture::Held, 620);
  in.onKey('6', KeyGesture::Released, 700);
  CHECK_LOG(f, "rejected TWO KEYS");
  // The next press is a plain one again.
  tap(in, '4');
  CHECK_LOG(f, "short 1 4");
}

TEST(input_co_press_beeps_again_in_the_next_one) {
  Fake f;
  KeypadInput in(f);
  for (int i = 0; i < 2; ++i) {
    in.onKey('4', KeyGesture::Pressed, 0);
    in.onKey('5', KeyGesture::Pressed, 0);
    in.onKey('4', KeyGesture::Released, 0);
    in.onKey('5', KeyGesture::Released, 0);
  }
  CHECK_LOG(f, "rejected TWO KEYS", "rejected TWO KEYS");
}

// What an entry took before the co-press stays, and a release the entry had
// swallowed does not stay swallowed for the next press of that key.
TEST(input_co_press_keeps_the_entry_and_forgets_swallowed_releases) {
  Fake f;
  f.shorts = {"1 5"};
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  in.onKey('5', KeyGesture::Pressed, 0);
  in.onKey('6', KeyGesture::Pressed, 0);
  in.onKey('5', KeyGesture::Released, 0);
  in.onKey('6', KeyGesture::Released, 0);
  CHECK_EQ(in.mode(), InputMode::CivAddrEntry);
  CHECK_EQ(std::string(in.digits()), std::string("5"));
  CHECK_LOG(f, "digit CivAddrEntry 5 5", "rejected TWO KEYS");
  tap(in, 'D');
  in.beginEntry(InputMode::CivAddrEntry);
  CHECK_LOG(f, "commit CivAddrEntry [5] vfo0");
  tap(in, '5');
  CHECK_LOG(f, "digit CivAddrEntry 5 5");
}

// A key tapped and released before the next goes down is no co-press.
TEST(input_keys_one_after_the_other_are_no_co_press) {
  Fake f;
  f.shorts = {"1 4", "1 5"};
  KeypadInput in(f);
  tap(in, '4');
  tap(in, '5');
  CHECK_LOG(f, "short 1 4", "short 1 5");
}

TEST(input_entry_starts_empty_each_time) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  typeKeys(in, "5#");
  in.beginEntry(InputMode::CivAddrEntry);
  typeKeys(in, "7D");
  CHECK_LOG(f, "digit CivAddrEntry 5 5", "clear", "digit CivAddrEntry 7 7",
                        "commit CivAddrEntry [7] vfo0");
}

// Like bank and mode select: Enter with nothing typed beeps and the entry
// stays; only '#' cancels.
TEST(input_enter_with_nothing_typed_is_unassigned_and_stays) {
  struct Case {
    InputMode mode;
    const char *label;
  };
  const Case cases[] = {
      {InputMode::FreqEntry, "FREQ D"},
      {InputMode::CivAddrEntry, "CIVADDR D"},
      {InputMode::RptOffsetEntry, "RPTSHIFT D"},
      {InputMode::MenuEntry, "MENU D"},
      {InputMode::RowEntry, "ROW D"},
      {InputMode::ProfileSelect, "PROFILE D"},
  };
  for (const Case &c : cases) {
    Fake f;
    KeypadInput in(f);
    in.beginEntry(c.mode, TargetVfo::B);
    tap(in, 'D');
    CHECK_LOG(f, std::string("rejected ") + c.label);
    CHECK_EQ(in.mode(), c.mode);
    CHECK_EQ(in.entryTargetVfo(), TargetVfo::B);
    tap(in, '2');
    tap(in, 'D');
    CHECK_LOG(f, std::string("digit ") + modeName(c.mode) + " 2 2",
              std::string("commit ") + modeName(c.mode) + " [2] vfo2");
    CHECK_EQ(in.mode(), InputMode::Normal);
  }
}

TEST(input_clear_with_nothing_to_cancel_is_unassigned) {
  Fake f;
  KeypadInput in(f);
  tap(in, '#');
  CHECK_LOG(f, "rejected CLEAR");
}

TEST(input_clear_cancels_a_waiting_short) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  KeypadInput in(f);
  tap(in, '0', 1000);
  tap(in, '#', 1100);
  in.poll(2000);
  CHECK_LOG(f, "clear");
}

// --- Clear and Enter routing ----------------------------------------------------------

TEST(input_clear_leaves_every_mode) {
  const InputMode modes[] = {InputMode::ProfileSelect,  InputMode::FreqEntry,
                             InputMode::CivAddrEntry,   InputMode::RptOffsetEntry,
                             InputMode::MenuEntry,      InputMode::RowEntry};
  for (InputMode m : modes) {
    Fake f;
    KeypadInput in(f);
    in.beginEntry(m, TargetVfo::A);
    typeKeys(in, "1#");
    CHECK_EQ(in.mode(), InputMode::Normal);
    CHECK_EQ(in.digits(), "");
    CHECK_EQ(in.entryTargetVfo(), TargetVfo::Current);
    const Log log = f.take();
    CHECK(!log.empty() && log.back() == "clear");
  }
}

TEST(input_clear_cancels_staged_mode_and_waiting_short) {
  Fake f;
  f.waits = {"1 0"};
  f.shorts = {"1 0"};
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  tap(in, '3');
  CHECK(in.choiceStaged());
  tap(in, '#');
  CHECK_EQ(in.mode(), InputMode::Normal);
  tap(in, '0', 1000);
  tap(in, '#', 1100);
  in.poll(2000);
  tap(in, 'D');
  CHECK_LOG(f, "mode digit 3", "clear", "clear", "rejected ENTER");
}

TEST(input_enter_in_normal_mode_after_a_mode_commit_beeps) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::B);
  tap(in, '4');
  tap(in, 'D');
  tap(in, 'D');
  CHECK_LOG(f, "mode digit 4", "mode commit 4 vfo2", "rejected ENTER");
}

// F3: a staged mode is modal until Enter applies it or '#' cancels it. Keys
// run no short or long action; a mode digit replaces the staged mode, and any
// other key beeps.
TEST(input_staged_mode_is_modal) {
  Fake f;
  f.validModeDigits = "12";
  f.shorts = {"1 7"};
  f.holds = {"1 0"};
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::B);
  tap(in, '2');
  tap(in, '7');
  hold(in, '0');
  hold(in, '*');
  CHECK_EQ(in.mode(), InputMode::ChoiceSelect);
  CHECK(in.choiceStaged());
  tap(in, '1');
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "mode digit 2", "rejected MODE SELECT 7", "rejected MODE SELECT 0",
            "rejected MODE SELECT *", "mode digit 1", "mode commit 1 vfo2");
}

// --- Mode select -----------------------------------------------------------------------

TEST(input_mode_select_stages_mode_for_target_vfo) {
  Fake f;
  f.waits = {"3 1"};
  KeypadInput in(f);
  in.setBank(3);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  tap(in, '1', 1000);  // no double-click wait during mode select
  CHECK(in.choiceStaged());
  CHECK(!in.doubleClickPending());
  tap(in, 'D');
  CHECK(!in.choiceStaged());
  CHECK_LOG(f, "mode digit 1", "mode commit 1 vfo1");
}

// F2: mode select is modal. A key that picks no mode beeps (the listener gives
// the feedback) and mode select stays active; only '#' cancels it.
TEST(input_mode_select_invalid_key_keeps_it_active) {
  Fake f;
  f.validModeDigits = "12";
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::B);
  typeKeys(in, "7A*");
  CHECK_EQ(in.mode(), InputMode::ChoiceSelect);
  tap(in, '2');
  tap(in, 'D');
  CHECK_LOG(f, "rejected MODE SELECT 7", "rejected MODE SELECT A", "rejected MODE SELECT *",
            "mode digit 2", "mode commit 2 vfo2");
}

TEST(input_mode_select_enter_beeps_and_keeps_it_active) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current);
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::ChoiceSelect);
  CHECK(!in.choiceStaged());
  CHECK_LOG(f, "rejected MODE SELECT D");
}

TEST(input_mode_select_clear_cancels_it) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  tap(in, '#');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK(!in.choiceStaged());
  CHECK_LOG(f, "clear");
}

// Fixed by construction: a mode select started without a VFO used to reuse the
// VFO of an earlier mode select that ended on an invalid digit.
TEST(input_mode_select_target_vfo_is_not_reused) {
  Fake f;
  f.validModeDigits = "5";
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  typeKeys(in, "0#");
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current);
  tap(in, '5');
  tap(in, 'D');
  CHECK_LOG(f, "rejected MODE SELECT 0", "clear", "mode digit 5", "mode commit 5 vfo0");
}

// F1: every key is the mode digit, even one with a short action on the bank
// (Bank 3 '7' is a band-stack query).
TEST(input_mode_select_key_is_mode_digit_not_short_action) {
  Fake f;
  f.shorts = {"3 7"};
  KeypadInput in(f);
  in.setBank(3);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  tap(in, '7');
  CHECK(in.choiceStaged());
  CHECK_LOG(f, "mode digit 7");
}

// F2: holds during mode select run no long action and do not open bank select;
// the press is the mode digit.
TEST(input_mode_select_ignores_holds) {
  Fake f;
  f.holds = {"1 0", "1 2"};
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current);
  hold(in, '0');
  hold(in, '*');
  CHECK_EQ(in.mode(), InputMode::ChoiceSelect);
  hold(in, '2');
  CHECK(in.choiceStaged());
  CHECK_EQ(in.bank(), 1);
  CHECK_LOG(f, "rejected MODE SELECT 0", "rejected MODE SELECT *", "mode digit 2");
}

// Fixed by construction: the picked mode is part of mode select, so a new mode
// select starts with none.
TEST(input_mode_select_does_not_keep_an_earlier_pick) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  typeKeys(in, "3#");
  in.beginChoiceSelect(kModeChoice, TargetVfo::A);
  CHECK(!in.choiceStaged());
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::ChoiceSelect);
  CHECK_LOG(f, "mode digit 3", "clear", "rejected MODE SELECT D");
}

// A choice from a table: its keys pick their values, the last one counts, other keys beep
// under its name.
TEST(input_choice_select_takes_the_keys_of_its_table) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kLevelChoice);
  tap(in, 'D');
  typeKeys(in, "2");
  tap(in, '1');
  tap(in, '4');
  CHECK(in.choiceStaged());
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "rejected LEVEL D", "rejected LEVEL 2", "level 1 30", "level 4 0", "level commit 0");
}

TEST(input_choice_select_times_out_under_its_name) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kLevelChoice);
  in.poll(KeypadInput::kEntryTimeoutMs + 1);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "timeout ChoiceSelect LEVEL");
}

// --- Entry table -----------------------------------------------------------------------

TEST(input_every_entry_mode_has_its_rules) {
  const InputMode entries[] = {InputMode::BankSelect,     InputMode::ProfileSelect,
                               InputMode::FreqEntry,      InputMode::CivAddrEntry,
                               InputMode::RptOffsetEntry, InputMode::MenuEntry,
                               InputMode::RowEntry,       InputMode::SweepStartEntry,
                               InputMode::SweepStopEntry, InputMode::PaVoltEntry,
                               InputMode::BandEntry};
  for (InputMode m : entries) {
    const EntrySpec *e = keypadEntrySpec(m);
    CHECK(e != nullptr);
    if (!e) continue;
    CHECK_EQ(e->mode, m);
    // The digit buffer holds the longest entry plus the frequency point.
    CHECK(e->maxLen >= 1 && e->maxLen <= 12);
  }
  CHECK(keypadEntrySpec(InputMode::Normal) == nullptr);
  CHECK(keypadEntrySpec(InputMode::ChoiceSelect) == nullptr);
  CHECK(keypadEntrySpec(InputMode::ValueEntry) == nullptr);
}

// The NanoVNA sweep start and stop take a frequency in MHz, as FREQ does.
TEST(input_sweep_entries_take_mhz_like_freq) {
  const EntrySpec *freq = keypadEntrySpec(InputMode::FreqEntry);
  const InputMode sweeps[] = {InputMode::SweepStartEntry, InputMode::SweepStopEntry};
  for (InputMode m : sweeps) {
    const EntrySpec *e = keypadEntrySpec(m);
    CHECK(e != nullptr && freq != nullptr);
    if (!e || !freq) continue;
    CHECK_EQ(e->maxLen, freq->maxLen);
    CHECK_EQ(e->commitsWhenFull, freq->commitsWhenFull);
    CHECK_EQ(e->leadingZero, freq->leadingZero);
    CHECK_EQ(e->maxFraction, freq->maxFraction);
  }
  CHECK_EQ(keypadEntrySpec(InputMode::SweepStartEntry)->name, "START");
  CHECK_EQ(keypadEntrySpec(InputMode::SweepStopEntry)->name, "STOP");

  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::SweepStartEntry);
  tap(in, '3', 1000);
  tap(in, '*', 1100);
  tap(in, '5', 1200);
  tap(in, 'D', 1300);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "digit SweepStartEntry 3 3", "digit SweepStartEntry * 3*", "digit SweepStartEntry 5 3*5",
            "commit SweepStartEntry [3*5] vfo0");
}

// The NanoVNA band is typed as its wavelength: 80, 70 (cm), 1.25 with two decimals.
TEST(input_band_entry_takes_a_wavelength) {
  const EntrySpec *e = keypadEntrySpec(InputMode::BandEntry);
  CHECK(e != nullptr);
  if (!e) return;
  CHECK_EQ(e->name, "BAND");
  CHECK_EQ(e->maxFraction, 2);

  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::BandEntry);
  tap(in, '1', 1000);
  tap(in, '*', 1100);
  tap(in, '2', 1200);
  tap(in, '5', 1300);
  tap(in, 'D', 1400);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "digit BandEntry 1 1", "digit BandEntry * 1*", "digit BandEntry 2 1*2", "digit BandEntry 5 1*25",
            "commit BandEntry [1*25] vfo0");
}

// --- Entry timeout ---------------------------------------------------------------------

TEST(input_entry_times_out_after_no_key) {
  Fake f;
  f.holds = {"1 0"};
  f.shorts = {"1 5"};
  KeypadInput in(f);
  f.hooks["hold 1 0"] = [&] { in.beginEntry(InputMode::FreqEntry, TargetVfo::A); };
  hold(in, '0', 1000);
  in.poll(1000 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::FreqEntry);
  in.poll(1001 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.entryTargetVfo(), TargetVfo::Current);
  // Once is enough, and the next key is a Normal key again.
  in.poll(2000 + KeypadInput::kEntryTimeoutMs);
  tap(in, '5', 3000 + KeypadInput::kEntryTimeoutMs);
  CHECK_LOG(f, "hold 1 0", "timeout FreqEntry FREQ", "short 1 5");
}

TEST(input_entry_timeout_restarts_with_every_key) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  in.onKey('5', KeyGesture::Pressed, 20000);
  in.poll(20000 + KeypadInput::kEntryTimeoutMs);
  // The release counts as a key event too.
  in.onKey('5', KeyGesture::Released, 25000);
  in.poll(25000 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::CivAddrEntry);
  CHECK_EQ(in.digits(), "5");
  in.poll(25001 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.digits(), "");
  CHECK_LOG(f, "digit CivAddrEntry 5 5", "timeout CivAddrEntry CIVADDR");
}

TEST(input_bank_select_times_out) {
  Fake f;
  KeypadInput in(f);
  hold(in, '*', 1000);
  in.poll(1001 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_EQ(in.bank(), 1);
  CHECK_LOG(f, "bank please", "timeout BankSelect BANK SELECT");
}

// A timed-out mode select leaves no picked mode for a later Enter.
TEST(input_mode_select_times_out_with_its_pick) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::B);
  tap(in, '3', 1000);
  in.poll(1001 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK(!in.choiceStaged());
  tap(in, 'D', 2000 + KeypadInput::kEntryTimeoutMs);
  CHECK_LOG(f, "mode digit 3", "timeout ChoiceSelect MODE SELECT", "rejected ENTER");
}

TEST(input_normal_mode_does_not_time_out) {
  Fake f;
  KeypadInput in(f);
  in.poll(2 * KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f);
}

// The QMX PA voltage: volts with one decimal, "11*5" at most; it does not start with 0.
TEST(input_pa_volt_entry_takes_one_decimal) {
  CHECK_EQ(keypadEntrySpec(InputMode::PaVoltEntry)->name, "PAVOLT");
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::PaVoltEntry);
  typeKeys(in, "*0");
  CHECK_LOG(f, "rejected PAVOLT POINT", "rejected PAVOLT 0");
  typeKeys(in, "7*55*D");
  CHECK_LOG(f, "digit PaVoltEntry 7 7", "digit PaVoltEntry * 7*", "digit PaVoltEntry 5 7*5",
            "rejected PAVOLT 5", "rejected PAVOLT POINT", "commit PaVoltEntry [7*5] vfo0");

  in.beginEntry(InputMode::PaVoltEntry);
  typeKeys(in, "1155D");
  CHECK_LOG(f, "digit PaVoltEntry 1 1", "digit PaVoltEntry 1 11", "digit PaVoltEntry 5 115",
            "digit PaVoltEntry 5 1155", "commit PaVoltEntry [1155] vfo0");

  in.beginEntry(InputMode::PaVoltEntry);
  typeKeys(in, "11*50D");
  CHECK_LOG(f, "digit PaVoltEntry 1 1", "digit PaVoltEntry 1 11", "digit PaVoltEntry * 11*",
            "digit PaVoltEntry 5 11*5", "rejected PAVOLT 0", "commit PaVoltEntry [11*5] vfo0");
}

// Every mode that takes digits needs its row in kEntries: the keys use it.
TEST(input_every_entry_mode_has_an_entry_spec) {
  for (uint8_t m = 0; m <= (uint8_t)InputMode::PaVoltEntry; ++m) {
    const InputMode mode = (InputMode)m;
    const EntrySpec *entry = keypadEntrySpec(mode);
    if (mode == InputMode::Normal || mode == InputMode::ChoiceSelect || mode == InputMode::ValueEntry) {
      CHECK(entry == nullptr);
      continue;
    }
    CHECK(entry != nullptr);
    if (entry) CHECK_EQ(entry->mode, mode);
  }
}

// A mode without a row times out under a plain name instead of crashing.
TEST(input_entry_timeout_without_an_entry_spec) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry((InputMode)0xFF);
  in.poll(1 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "timeout ? ENTRY");
}

// --- Value entry -----------------------------------------------------------------------

namespace {

// RF power as the firmware has it: tenths of a watt, whole watts typed, 5..100 W.
ValueSpec powerSpec() {
  ValueSpec spec;
  spec.name = "RFPOWER";
  spec.setting = Setting::RfPower;
  spec.min = 50;
  spec.max = 1000;
  spec.scale = 1;
  spec.maxDigits = 3;
  spec.step = 10;
  return spec;
}

ValueSpec toneSpec() {
  ValueSpec spec;
  spec.name = "CTCSS";
  spec.setting = Setting::Ctcss;
  spec.min = 670;
  spec.max = 2541;
  spec.scale = 1;
  spec.pointDigits = 1;
  spec.bareInUnits = true;
  spec.maxDigits = 4;
  return spec;
}

EntrySeed seedOf(int32_t value, bool staged = false) {
  EntrySeed seed;
  seed.known = true;
  seed.value = value;
  seed.staged = staged;
  return seed;
}

}  // namespace

TEST(input_value_entry_steps_says_and_sets) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec(), seedOf(450));
  CHECK_EQ(in.mode(), InputMode::ValueEntry);
  typeKeys(in, "ABBCA");
  CHECK_LOG(f, "value say RFPOWER 450", "value step RFPOWER 460", "value step RFPOWER 470",
            "value step RFPOWER 460", "value say RFPOWER 460");
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "value commit RFPOWER 460 vfo0");
}

TEST(input_value_entry_typed_digits_are_set) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(toneSpec(), seedOf(885));
  typeKeys(in, "88*5D");
  CHECK_LOG(f, "value digit CTCSS 8 8", "value digit CTCSS 8 88", "value digit CTCSS * 88.",
            "value digit CTCSS 5 88.5", "value commit CTCSS 885 vfo0");
  in.beginValueEntry(toneSpec());
  typeKeys(in, "885D");
  CHECK_LOG(f, "value digit CTCSS 8 8", "value digit CTCSS 8 88", "value digit CTCSS 5 885",
            "value commit CTCSS 885 vfo0");
}

TEST(input_value_entry_rejects_what_it_does_not_take) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec());
  typeKeys(in, "*1004ABC");
  CHECK_LOG(f, "rejected RFPOWER *", "value digit RFPOWER 1 1", "value digit RFPOWER 0 10",
            "value digit RFPOWER 0 100", "rejected RFPOWER 4", "value say RFPOWER 1000",
            "limit RFPOWER max", "value step RFPOWER 990");
}

// With nothing typed and no value read, A, B, C and Enter have nothing to work on.
TEST(input_value_entry_without_a_value_beeps) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec());
  typeKeys(in, "ABCD");
  CHECK_EQ(in.mode(), InputMode::ValueEntry);
  CHECK_LOG(f, "rejected RFPOWER A", "rejected RFPOWER B", "rejected RFPOWER C", "rejected RFPOWER D");
}

// The value read is not set by Enter alone; a staged one is.
TEST(input_value_entry_enter_sets_only_a_staged_seed) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec(), seedOf(450));
  tap(in, 'D');
  CHECK_EQ(in.mode(), InputMode::ValueEntry);
  in.beginValueEntry(powerSpec(), seedOf(450, true), TargetVfo::B);
  tap(in, 'D');
  CHECK_LOG(f, "rejected RFPOWER D", "value commit RFPOWER 450 vfo2");
}

// Past the range, Enter says which end and stages it; the entry stays, and a
// second Enter sets that end. A says the end too.
TEST(input_value_entry_out_of_range_stays) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec());
  typeKeys(in, "2D");
  CHECK_EQ(in.mode(), InputMode::ValueEntry);
  typeKeys(in, "0D");
  CHECK_LOG(f, "value digit RFPOWER 2 2", "limit RFPOWER min", "value staged RFPOWER 50",
            "value digit RFPOWER 0 0", "limit RFPOWER min", "value staged RFPOWER 50");
  in.beginValueEntry(powerSpec());
  typeKeys(in, "200A");
  CHECK_LOG(f, "value digit RFPOWER 2 2", "value digit RFPOWER 0 20", "value digit RFPOWER 0 200",
            "value say RFPOWER 1000");
  typeKeys(in, "DD");
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "limit RFPOWER max", "value staged RFPOWER 1000", "value commit RFPOWER 1000 vfo0");
}

// B and C held take the big step, up to the end of the range; other holds act as a press.
TEST(input_value_entry_holds_take_a_big_step) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec(), seedOf(450));
  hold(in, 'B');
  hold(in, 'C');
  hold(in, 'C');
  CHECK_LOG(f, "value step RFPOWER 500", "value step RFPOWER 450", "value step RFPOWER 400");
  in.beginValueEntry(powerSpec(), seedOf(980));
  hold(in, 'B');
  hold(in, 'B');
  hold(in, 'A');
  CHECK_LOG(f, "value step RFPOWER 1000", "limit RFPOWER max", "value say RFPOWER 1000");
  in.beginValueEntry(powerSpec());
  hold(in, 'C');
  CHECK_LOG(f, "rejected RFPOWER C");
}

// B and C step on their release: one that went down before the entry ended does nothing.
TEST(input_value_entry_steps_on_release) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec(), seedOf(450));
  in.onKey('B', KeyGesture::Pressed, 0);
  CHECK_LOG(f);
  in.onKey('B', KeyGesture::Released, 0);
  CHECK_LOG(f, "value step RFPOWER 460");
  in.onKey('C', KeyGesture::Pressed, 0);
  in.poll(1 + KeypadInput::kEntryTimeoutMs);
  in.onKey('C', KeyGesture::Released, 1 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "timeout ValueEntry RFPOWER");
}

TEST(input_value_entry_clears_and_times_out) {
  Fake f;
  KeypadInput in(f);
  in.beginValueEntry(powerSpec(), seedOf(450));
  tap(in, '#');
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "clear");
  in.beginValueEntry(powerSpec(), seedOf(450));
  in.poll(1 + KeypadInput::kEntryTimeoutMs);
  CHECK_EQ(in.mode(), InputMode::Normal);
  CHECK_LOG(f, "timeout ValueEntry RFPOWER");
}

// --- Choice walk -----------------------------------------------------------------------

TEST(input_choice_walks_its_options_from_the_seed) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kLevelChoice, TargetVfo::Current, seedOf(30));
  CHECK(!in.choiceStaged());
  typeKeys(in, "ABBCC");
  CHECK(in.choiceStaged());
  tap(in, 'D');
  CHECK_LOG(f, "level A 30", "level B 0", "limit LEVEL max", "level C 30", "limit LEVEL min",
            "level commit 30");
}

TEST(input_choice_without_a_seed_beeps_for_a_b_c) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kLevelChoice);
  typeKeys(in, "ABC");
  CHECK_LOG(f, "rejected LEVEL A", "rejected LEVEL B", "rejected LEVEL C");
  // A picked value is walked from too.
  typeKeys(in, "1B");
  CHECK_LOG(f, "level 1 30", "level B 0");
}

// pick() choices walk the keys 0-9 in order, skipping those it rejects.
TEST(input_choice_walks_the_keys_pick_takes) {
  Fake f;
  f.validModeDigits = "1235";
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current, seedOf(3));
  typeKeys(in, "BD");
  CHECK_LOG(f, "mode digit B", "mode commit 5 vfo0");
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current, seedOf(1));
  tap(in, 'C');
  CHECK_LOG(f, "limit MODE SELECT min");
  // A value no key picks walks from before the first or after the last.
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current, seedOf(7));
  typeKeys(in, "BD");
  in.beginChoiceSelect(kModeChoice, TargetVfo::Current, seedOf(7));
  typeKeys(in, "CD");
  CHECK_LOG(f, "mode digit B", "mode commit 1 vfo0", "mode digit C", "mode commit 5 vfo0");
}

TEST(input_cycling_choice_goes_round) {
  Fake f;
  f.validModeDigits = "1235";
  KeypadInput in(f);
  in.beginChoiceSelect(kCyclingModeChoice, TargetVfo::Current, seedOf(1));
  typeKeys(in, "CD");
  in.beginChoiceSelect(kCyclingModeChoice, TargetVfo::Current, seedOf(5));
  typeKeys(in, "BD");
  CHECK_LOG(f, "mode digit C", "mode commit 5 vfo0", "mode digit B", "mode commit 1 vfo0");
  // A nudge from Normal goes round too.
  CHECK(in.nudgeChoice(kCyclingModeChoice, seedOf(5), 1));
  tap(in, 'D');
  CHECK_LOG(f, "mode digit B", "mode commit 1 vfo0");
  // With one candidate there is nowhere to go.
  f.validModeDigits = "2";
  in.beginChoiceSelect(kCyclingModeChoice, TargetVfo::Current, seedOf(2));
  tap(in, 'B');
  CHECK_LOG(f, "limit MODE SELECT max");
}

TEST(input_choice_staged_seed_is_applied_by_enter) {
  Fake f;
  KeypadInput in(f);
  in.beginChoiceSelect(kModeChoice, TargetVfo::A, seedOf(2, true));
  CHECK(in.choiceStaged());
  tap(in, 'D');
  CHECK_LOG(f, "mode commit 2 vfo1");
}

// --- Focus ------------------------------------------------------------------

TEST(input_focus_starts_at_home_and_follows_the_keys) {
  Fake f;
  f.homes[9] = Setting::Profile;
  f.shorts = {"9 A", "9 B", "9 6", "9 4"};
  f.focuses["9 6"] = Setting::SpeechSpeed;
  KeypadInput in(f);
  in.setBank(9);
  CHECK(in.focus(9) == Setting::Profile);
  tap(in, 'A');
  CHECK(f.boundFocus == Setting::Profile);
  CHECK(f.activeFocus == Setting::Profile);
  tap(in, '6');
  CHECK(in.focus(9) == Setting::SpeechSpeed);
  // A key with nothing to move leaves the focus.
  tap(in, '4');
  tap(in, 'B');
  CHECK_LOG(f, "short 9 A", "short 9 6", "short 9 4", "short 9 B");
  CHECK(f.boundFocus == Setting::SpeechSpeed);
  CHECK(f.activeFocus == Setting::SpeechSpeed);
  // A bank with no home focus has none.
  CHECK(in.focus(1) == Setting::None);
}

TEST(input_focus_is_named_once_after_a_digit_key) {
  Fake f;
  f.shorts = {"1 6", "1 7", "1 B"};
  f.holds = {"1 B"};
  f.focuses["1 6"] = Setting::RfPower;
  KeypadInput in(f);
  tap(in, '6');
  tap(in, 'B');
  CHECK(f.activeFocus == Setting::RfPower);
  CHECK(f.activeFocusNew);
  hold(in, 'B');
  CHECK(!f.activeFocusNew);
  tap(in, '7');
  tap(in, 'B');
  CHECK(f.activeFocusNew);
  CHECK(f.activeFocus == Setting::RfPower);
  CHECK_LOG(f, "short 1 6", "short 1 B", "hold 1 B", "short 1 7", "short 1 B");
  CHECK(keypadActiveFocus() == Setting::None);
}

TEST(input_focus_is_per_bank_and_named_again_after_a_bank_change) {
  Fake f;
  f.shorts = {"1 6", "1 B", "2 3", "2 B"};
  f.focuses["1 6"] = Setting::RfPower;
  f.focuses["2 3"] = Setting::Notch;
  KeypadInput in(f);
  tap(in, '6');
  tap(in, 'B');
  in.setBank(2);
  tap(in, 'B');
  CHECK(f.activeFocus == Setting::None);
  CHECK(f.activeFocusNew);
  tap(in, '3');
  in.setBank(1);
  tap(in, 'B');
  CHECK(f.activeFocus == Setting::RfPower);
  CHECK(f.activeFocusNew);
  // Bank select by key names it again too.
  hold(in, '*');
  tap(in, '1');
  tap(in, 'B');
  CHECK(f.activeFocusNew);
  f.take();
}

// Bank 2 '7': AGC on a short and a hold, the RF gain on a double and a double hold. The focus is
// the one the last gesture named, and the action already sees it.
TEST(input_double_gestures_set_their_own_focus) {
  Fake f;
  f.shorts = {"2 7", "2 B"};
  f.holds = {"2 7"};
  f.doubles = {"2 7"};
  f.doubleHolds = {"2 7"};
  f.waits = {"2 7"};
  f.focuses["2 7"] = Setting::Agc;
  f.doubleFocuses["2 7"] = Setting::RfGain;
  KeypadInput in(f);
  in.setBank(2);
  tap(in, '7', 1000);
  tap(in, '7', 1100);
  CHECK(in.focus(2) == Setting::RfGain);
  CHECK(f.activeFocus == Setting::RfGain);
  tap(in, 'B', 2000);
  CHECK(f.boundFocus == Setting::RfGain);
  hold(in, '7', 3000);
  CHECK(in.focus(2) == Setting::Agc);
  CHECK(f.activeFocus == Setting::Agc);
  tap(in, '7', 4000);
  in.onKey('7', KeyGesture::Pressed, 4100);
  in.onKey('7', KeyGesture::Held, 4100);
  in.onKey('7', KeyGesture::Released, 4100);
  CHECK(in.focus(2) == Setting::RfGain);
  tap(in, '7', 5000);
  in.poll(6000);
  CHECK(in.focus(2) == Setting::Agc);
  CHECK(f.activeFocus == Setting::Agc);
  CHECK_LOG(f, "double 2 7", "short 2 B", "hold 2 7", "doublehold 2 7", "short 2 7");
}

TEST(input_one_shot_bank_sets_its_own_focus) {
  Fake f;
  f.shorts = {"9 6", "9 A"};
  f.focuses["9 6"] = Setting::SpeechSpeed;
  KeypadInput in(f);
  in.onKey('*', KeyGesture::Pressed, 0);
  in.onKey('*', KeyGesture::Held, 0);
  tap(in, '9');
  in.onKey('*', KeyGesture::Released, 0);
  tap(in, '6');
  CHECK(in.focus(9) == Setting::SpeechSpeed);
  CHECK(in.focus(1) == Setting::None);
  CHECK_EQ(in.bank(), 1);
  f.take();
}

TEST(input_focus_resets_to_home) {
  Fake f;
  f.homes[9] = Setting::Profile;
  f.shorts = {"9 9"};
  f.focuses["9 9"] = Setting::Volume;
  KeypadInput in(f);
  in.setBank(9);
  tap(in, '9');
  CHECK(in.focus(9) == Setting::Volume);
  in.resetFocus();
  CHECK(in.focus(9) == Setting::Profile);
  f.take();
}

TEST(input_choice_nudge_opens_one_value_away) {
  Fake f;
  KeypadInput in(f);
  EntrySeed seed;
  seed.known = true;
  seed.value = 30;
  CHECK(in.nudgeChoice(kLevelChoice, seed, 1));
  CHECK_LOG(f, "level B 0");
  CHECK(in.choiceStaged());
  tap(in, 'D');
  CHECK_LOG(f, "level commit 0");
  // At the end: nothing opened, nothing said.
  CHECK(!in.nudgeChoice(kLevelChoice, seed, -1));
  CHECK_LOG(f);
  CHECK(in.mode() == InputMode::Normal);
  // No value to walk from.
  CHECK(!in.nudgeChoice(kLevelChoice, EntrySeed(), 1));
  CHECK(in.mode() == InputMode::Normal);
}

// --- Help mode ---------------------------------------------------------------

TEST(input_d_hold_toggles_help_mode) {
  Fake f;
  KeypadInput in(f);
  hold(in, 'D');
  CHECK(in.helpMode());
  CHECK_LOG(f, "help on");
  hold(in, 'D');
  CHECK(!in.helpMode());
  CHECK_LOG(f, "help off");
  // D short is still no key in Normal mode, help or not.
  hold(in, 'D');
  tap(in, 'D');
  CHECK_LOG(f, "help on", "rejected ENTER");
}

TEST(input_help_says_each_gesture_instead_of_running_it) {
  Fake f;
  f.shorts = {"2 1", "2 4"};
  f.holds = {"2 1"};
  f.doubles = {"2 1"};
  f.doubleHolds = {"2 1"};
  f.waits = {"2 1"};
  KeypadInput in(f);
  in.setBank(2);
  hold(in, 'D');
  f.take();
  tap(in, '1', 0);
  in.poll(1000);
  hold(in, '1', 2000);
  tap(in, '1', 3000);
  tap(in, '1', 3100);
  tap(in, '1', 4000);
  in.onKey('1', KeyGesture::Pressed, 4100);
  in.onKey('1', KeyGesture::Held, 4100);
  in.onKey('1', KeyGesture::Released, 4100);
  CHECK_LOG(f, "help BANK2 1 SHORT short", "help BANK2 1 LONG hold", "help BANK2 1 DOUBLE double",
            "help BANK2 1 DOUBLE LONG doublehold");
  // A gesture with no action beeps as always.
  hold(in, '4', 5000);
  tap(in, '7', 5000);
  CHECK_LOG(f, "rejected BANK2 4 LONG", "rejected BANK2 7");
  CHECK(in.helpMode());
}

TEST(input_help_moves_the_focus_for_a_b_and_c) {
  Fake f;
  f.shorts = {"1 6", "1 B"};
  f.focuses["1 6"] = Setting::RfPower;
  KeypadInput in(f);
  hold(in, 'D');
  tap(in, '6');
  CHECK(in.focus(1) == Setting::RfPower);
  tap(in, 'B');
  CHECK(f.boundFocus == Setting::RfPower);
  CHECK(f.activeFocus == Setting::RfPower);
  CHECK_LOG(f, "help on", "help BANK1 6 SHORT short", "help BANK1 B SHORT short");
}

TEST(input_help_keeps_bank_select_and_ends_with_hash) {
  Fake f;
  f.shorts = {"3 1"};
  KeypadInput in(f);
  hold(in, 'D');
  hold(in, '*');
  tap(in, '3');
  tap(in, '1');
  CHECK_EQ(in.bank(), 3);
  tap(in, '#');
  CHECK(!in.helpMode());
  CHECK_LOG(f, "help on", "bank please", "commit BankSelect [3] vfo0", "help BANK3 1 SHORT short", "help off");
  // Out of help, '#' with nothing to cancel beeps again, and keys act.
  tap(in, '#');
  tap(in, '1');
  CHECK_LOG(f, "rejected CLEAR", "short 3 1");
}

TEST(input_help_hash_drops_a_waiting_short) {
  Fake f;
  f.shorts = {"1 1"};
  f.doubles = {"1 1"};
  f.waits = {"1 1"};
  KeypadInput in(f);
  hold(in, 'D');
  tap(in, '1', 0);
  tap(in, '#', 10);
  in.poll(1000);
  CHECK(!in.helpMode());
  CHECK_LOG(f, "help on", "help off");
}

TEST(input_help_hold_does_not_toggle_in_an_entry) {
  Fake f;
  KeypadInput in(f);
  in.beginEntry(InputMode::CivAddrEntry);
  typeKeys(in, "5");
  hold(in, 'D');
  CHECK(!in.helpMode());
  CHECK_LOG(f, "digit CivAddrEntry 5 5", "commit CivAddrEntry [5] vfo0");
}

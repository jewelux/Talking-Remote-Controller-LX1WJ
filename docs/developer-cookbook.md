# HamTRC Developer Cookbook

A guide for anyone who wants to change the firmware: how the pieces fit
together, plus step-by-step recipes for the most common jobs (a new key, a new
radio feature, a new radio, a new spoken word).

The other docs, which this one does not repeat:

- [README](../README.md): project goals and the branch model (`main`, `development`, feature branches)
- [QUICKSTART](../QUICKSTART.md): flashing and using the device
- [builder-guide](../builder-guide.md): hardware, online updates, and the documentation rule
- [hardware_wiring](hardware/v1-hamtrc/hardware_wiring.md): pins and cables
- [voice_assets/piper/README](../firmware/voice_assets/piper/README.md): setting up voice generation

Contents:

1. [The map](#1-the-map)
2. [Build, run, test](#2-build-run-test)
3. [The keypad state machine](#3-the-keypad-state-machine)
4. [Recipes](#4-recipes)
5. [Best practices](#5-best-practices)
6. [Reference cards](#6-reference-cards)

---

## 1. The map

HamTRC is a single cooperative Arduino `loop()` on an ESP32-S3. Audio runs in a
background task, and a radio on the native USB socket adds two USB host tasks
(`transport_usb_host.*`); everything else runs in `loop()`. A key press runs its action
to completion, and that action talks to the radio synchronously.

```
 loop()                                    TalkingRemoteControllerLX1WJ_*.ino
  ├─ pollKeypadUi() ──► KeypadInput        keypad_input.*      pure C++: what the key means
  │                       │ keymapLookup   keypad_keymap.*     pure C++: which action, per radio
  │                       ▼
  │                    bank actions        ui_keypad_bankN.cpp, ui_keypad_entry.cpp
  │                    settings engine     ui_keypad_settings.cpp, keypad_setting_ops*.cpp
  ├─ processCommand() ─ console            ui_console.cpp
  │                       │
  │                       ▼
  │                    shared features     radio_features.* (+ ui_features.* for text/speech)
  │                       ▼
  │                    runtime             radio_runtime.*     applyXAndTrack / refreshLiveX
  │                       ▼
  │                    protocol façade     radio_protocol.*    setNb() → civSetNb / asciiSetNb / …
  │                       ▼
  │                    protocol ops        protocol_ops_{civ,ascii,yaesu}.*
  │                       ▼
  │                    framing / packets   protocol_*.*, packet_*.*
  │                       ▼
  │                    serial              transport_serial.*
  │
  ├─ pumpIncoming()      CI-V transceive frames ─┐  engine_civ.cpp
  └─ pollFrequencyIfDue() ────────────────────────┴► live (radio_state.*)  radio_monitor.cpp
```

| Area | Files | Owns |
|---|---|---|
| Keypad logic | `keypad_input.*`, `keypad_keymap.*`, `keypad_actions.h`, `keypad_digit_buffer.h`, `keypad_value_entry.*`, `keypad_settings.*`, `keypad_labels.*`, `keypad_help.h` | Gestures, modes, entries, focus and help mode; the key → action table; the list of settings and their spoken names. No `Arduino.h`. |
| Keypad glue and actions | `ui_keypad.cpp`, `ui_keypad_common.*`, `ui_keypad_bankN.cpp`, `ui_keypad_entry.cpp` | Carrying out the decision: radio calls, serial trace, speech |
| Keypad settings | `keypad_setting_ops*.cpp`, `ui_keypad_settings.cpp` | How each setting is read, stepped, typed and set on the current radio (`SettingOps`), and the actions of A, B and C on the focus |
| Console | `ui_console*.cpp` | Serial commands (`HELP` lists them) |
| Shared features | `radio_features*.cpp`, `radio_features.h`, `ui_features.*` | Settings used by both keypad and console: NR, NB and notch in `radio_features.cpp`, PROC, mic gain and VOX in `_tx`, the FT-8x7 EEPROM settings in `_ft8x7`, tone squelch in `_tone` |
| Radio API | `radio_protocol.*`, `radio_runtime.*`, `radio_state.*` | Protocol-independent calls, and the tracked `live` state |
| Protocols | `protocol_ops_*`, `protocol_*`, `packet_*`, `transport_serial.*`, `transport_usb_host.*` | CI-V, Kenwood/Elecraft/FTDX ASCII, Yaesu FT-8x7 5-byte CAT; the UARTs, or a USB radio's serial port |
| CAT setting values | `cat_setting_codec.*` | How CAT radios encode setting values: CI-V levels, level scales in percent (`LevelScale`), RF gain and RF power, the Yaesu ASCII VOX delay steps, lock reply digits. No `Arduino.h` |
| FT-8x7 fields | `ft8x7_codec.*`, `ft8x7_eeprom_map.*`, `ft8x7_model.h` | CAT frame fields, the EEPROM map per model, the FT-8x7 model from the `RadioModel`. No `Arduino.h`; `protocol_ft8x7_eeprom.*` reads the EEPROM with them |
| Profiles | `radio_profile_types.h`, `radio_profile_table.*`, `radio_catalog.*`, `radio_profile.*` | What a radio is (connection, protocol, capabilities, command strings), the built-in radios, the active one, and switching between them. The types and the table have no `Arduino.h` |
| Speech | `ui_speech.*`, `voice_pack*`, `audio_stretch.*` | Tokens, the audio queue, the clips in the voice pack partition, and the speech speed (time-stretch). `voice_pack_format.*` and `audio_stretch.*` have no `Arduino.h` |
| Settings | `radio_prefs.*` | NVS: profile, volume, tuning speech, CI-V address and baud per slot, the NanoVNA setup |
| NanoVNA | `nanovna_codec.*`, `nanovna_client.*`, `ui_keypad_nanovna.cpp` | Not a radio: its text shell (the codec has no `Arduino.h`), the jobs `pollNanoVna()` runs without blocking, and its Bank 1 keys |

**Five concepts to learn first:**

- **Profile** (`RadioProfile`): one radio in one slot. Every profile is
  built in (`kProfiles` in `radio_profile_table.cpp`); `currentProfile()` is
  the active one.
- **Protocol** (`ProtocolType`): `PROTO_CIV`, `PROTO_KENWOOD_ASCII`,
  `PROTO_ELECRAFT_ASCII`, `PROTO_YAESU_FTDX_ASCII`, `PROTO_YAESU_FT8X7`, and
  `PROTO_NANOVNA` for the NanoVNA, which has no radio function.
- **Capabilities** (`RadioCapabilities`, `sp.caps.getX` / `setX`): what this
  profile may do. Set in the profile table.
- **`live`** (`LiveState`): what we last knew about the radio, with a
  `xValid` flag for each value. The background poll keeps `live.freqHz`
  current only while tuning speech is on; code that needs the radio's
  frequency queries it.
- **Bank**: one page of keypad functions, from 1 to 9. The same key does
  different things in different banks.

---

## 2. Build, run, test

### Firmware

The CI settings in `.github/workflows/firmware.yml` are the reference:

```sh
arduino-cli config init --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.12
arduino-cli lib install Keypad

# arduino-cli needs the sketch folder to be named like the .ino, so stage a copy:
INO=TalkingRemoteControllerLX1WJ_V3_5_8
mkdir -p build/$INO && cp firmware/*.ino firmware/*.cpp firmware/*.h firmware/*.inc firmware/partitions.csv build/$INO/
arduino-cli compile \
  --fqbn esp32:esp32:esp32s3:FlashSize=16M,FlashMode=dio,CDCOnBoot=default,USBMode=hwcdc,PartitionScheme=custom \
  --warnings all build/$INO
```

- **All sources are flat in `firmware/`.** Arduino does not compile
  subfolders, so a new `.cpp` goes next to the others and is picked up
  automatically.
- **Use the full FQBN.** The console runs on the UART socket (USB-serial chip on UART0,
  115200 baud), so `CDCOnBoot=default`; with `CDCOnBoot=cdc` the build stops with a message.
  The native USB socket is left to the radio's USB host. Without `FlashSize=16M` the 8 MB app partition does not boot.
- **In the Arduino IDE**, use the settings in
  `docs/Arduino IDE Tools Settings.txt`.

**The voice clips are not in the firmware.** They are a separate image, the
voice pack, in the `voices` partition. Build and flash it once, and again
whenever the clips change. Uploading the firmware leaves it alone, unless the
Arduino IDE's "Erase all flash" is on:

```sh
python firmware/voice_assets/build_voice_pack.py
esptool --chip esp32s3 -p COM6 write-flash 0x810000 firmware/voice_assets/voices.bin
```

`esptool` comes with the ESP32 core (`packages/esp32/tools/esptool_py/`).
Without the pack the device says "voice pack missing" at boot (the one clip
built into the firmware, `voice_fallback.h`) and prints `VOICE PACK MISSING`;
`STATUS?` shows the pack's state.

### Host tests (no hardware)

The keypad logic, the FT-8x7 frame and EEPROM decoding and the CAT setting
values are plain C++ and are tested with g++:

```sh
make -C tests/keypad               # build and run everything
make -C tests/keypad FILTER=hold   # only tests whose name contains "hold"
make -C tests/ft8x7                # FT-817/857/897 CAT fields and EEPROM map
make -C tests/cat                  # CAT setting values (CI-V levels, Yaesu ASCII steps)
make -C tests/audio                # voice pack layout, speech speed
make -C tests/audio SANITIZE=address  # with AddressSanitizer, as CI runs them
```

A source under test must not include `Arduino.h`; its suite's `Makefile`
lists it in `FIRMWARE_SRCS`. The runner is shared in `tests/common`.

CI runs these on every push. On Windows, use any g++ with `make`, such as
MSYS2 or WSL.

### The serial console is your debugger

Open the USB port at 115200 baud. Every key prints a trace, so a key press
can be read without listening to it:

```
CMD BANK2 3 LONG -> NOTCH
NOTCH ON
```

Useful commands:

| Command | What it shows |
|---|---|
| `HELP` | The help topics; `HELP GENERAL`, `RADIO`, `DIAG` or `ALL` lists commands for the active profile, `HELP <word>` the lines containing it |
| `PROFILE?`, `SLOTS?` | Active profile details (protocol, model, link, capabilities), all slots |
| `MODE LIST` | Modes the keypad mode select accepts on this profile |
| `STATUS?` | A status summary of the radio and device |
| `VOICE <name>`, `LISTVOICES`, `TEST` | Play one clip, list all clips, play every clip |
| `BANK <n>` | Switch the keypad bank from the console |

Any console command can be typed exactly as a key sends it, so keypad
behaviour can be reproduced without touching the keypad. `DBG_PRINT` /
`DBG_PRINTLN` (`debug_log.h`) are compiled out by default; set
`ENABLE_DEBUG_LOG` to true for extra monitor logging.

### Radio simulator

`firmware/tools/ftdx10_simulator.py` is an FTDX-10 CAT simulator (Tkinter plus
`pyserial`).

1. Connect a USB-UART adapter (TTL level) to the radio port. The FTDX-10
   profile uses UART2, pins 9/10.
2. Start it: `pip install pyserial`, then `python firmware/tools/ftdx10_simulator.py`.
3. Pick the COM port at 4800 baud and select the FTDX-10 slot on HamTRC.

You can edit the simulated radio state (VFOs, mode, split, NR/NB/notch,
meters) in the GUI. Custom exact or prefix replies let you fake errors or
commands that are not implemented yet. For another ASCII radio, copy it and
change the handler table.

---

## 3. The keypad state machine

### What the user does

| Key | Short | Long (700 ms) |
|---|---|---|
| `*` | Say the bank | Bank select: "bank please", then one digit; a digit while `*` is still held picks the bank of the next key only |
| `0`–`9` | Bank function | Bank function (hold) |
| `A`–`C` | Say (A) or step (B up, C down) the bank's focus | Entry (A) or big step (B, C) |
| `D` | Enter: commit an entry or selection | Help mode on or off (Normal mode only) |
| `#` | Clear: cancel whatever is pending, end help mode | – |

Gestures:

- A **short** press acts on release.
- A **long** press acts at the hold. The release that follows is swallowed.
- A **double** press is two presses of the same key within 220 ms. Only keys
  that wait for a double press notice it; the rest act on the first release
  straight away.
- A **double hold** is a short press followed, within the same 220 ms, by a
  hold of the same key. It is a gesture of its own: it runs the double-hold
  action, and with none assigned it beeps. It never falls back to the long
  action, and the short it follows does not run. Only keys that wait for a
  double press can have it; the rest act on the first release, so their next
  hold is a plain long press. While the second press is down on a waiting key,
  its short is held back until the key is released or the hold fires.

Focus:

- **The focus is the setting A, B and C act on**: the `focus` of the last
  digit key that ran in the bank. Each bank keeps its own; a key with no
  focus leaves it as it is. Bank 5 starts on the RIT offset and Bank 9 on
  the profile (`keymapHomeFocus`); the other banks start with none, and A, B
  and C then say "not available".
- **Live or Confirm.** A CAT setting is set at once by B and C, read back and
  said. RF power, the mode and the FT-8x7 EEPROM settings are read once and
  open their entry or pick one step away, staged; `D` writes ("power 45 watts
  please", then `D`).
- **Help mode** (`D` long) routes every bank key gesture to the listener's
  `onHelp` with the key's `GestureHelp`, instead of running it. The focus
  still moves, so A, B and C tell what they would act on.

### The three pieces

```
 Keypad library ──► keypadEvent() ──► KeypadInput::onKey(key, gesture, ms)
                   (ui_keypad.cpp)           │
                                             │ "which action?"
                                             ├──────────► listener.keyBinding(bank, key, focus)
                                             │                 └► keymapLookup(traits, bank, key, focus)
                                             │
                                             │ "run it" / "help" / "entry got a digit" / "commit" / "reject"
                                             └──────────► KeypadUiListener (ui_keypad.cpp)
                                                               └► bank action / help / entry commit / beep
```

1. **`KeypadInput`** (`keypad_input.*`) *decides*. It tracks the mode, the
   digits typed, the pending double click, the swallowed releases, each
   bank's focus and help mode. It never talks to the radio or the speaker;
   everything goes out through `KeypadInputListener`.
2. **The keymap** (`keypad_keymap.cpp`) answers "what does this key do on this
   radio?" by returning a `KeyBinding`: the short, hold, double and double-hold
   actions, whether it waits for a double, its `focus`, and the help of each
   gesture.
3. **`KeypadUiListener`** (`ui_keypad.cpp`) *carries it out*. It interrupts
   speech on a press, builds `KeypadTraits` from the active profile, and routes
   entries to `ui_keypad_entry.cpp` and value entries to
   `ui_keypad_settings.cpp`.

Pieces 1 and 2 include no `Arduino.h`, which is why they can be host-tested.
Keep it that way.

### Modes

```
                ┌─────────── '#' (Clear) from any mode ─────────────┐
                ▼                                                    │
            ┌────────┐  '*' hold                ┌─────────────┐      │
            │ Normal │ ───────────────────────► │ BankSelect  │ ─ digit commits at once
            └────────┘                          └─────────────┘
                 │  action calls keypadBeginEntry / BeginChoiceSelect / BeginValueEntry / …
                 ├──────────────────────────► ProfileSelect   (1–2 digits, D)
                 ├──────────────────────────► ChoiceSelect    (a key of its ChoiceSpec, or A/B/C; D)
                 ├──────────────────────────► ValueEntry      (digits, '*', A/B/C by its ValueSpec; D)
                 └──────────────────────────► FreqEntry, CivAddrEntry, RptOffsetEntry,
                                              MenuEntry, RowEntry  (digits, D)
```

- **Normal** mode waits for the release so it can tell short, long and double
  apart.
- **Every other mode** acts on the *press*, ignores holds, and swallows the
  release.
- **A key the mode does not take** beeps and the mode stays; only `#` leaves.
- **Enter with nothing typed** beeps and stays.
- **30 s with no key event** (`kEntryTimeoutMs`) ends any mode other than
  Normal: `poll()` calls the listener's `onEntryTimeout`.

A setting's value (RF power, a level, a CTCSS tone) is typed in
**ValueEntry**, ruled by the `ValueSpec` its `SettingOps` fills in: range,
step, point or sign on `*`, digits. A says the value so far, B and C step it,
`D` sets it; a value typed past the range is snapped to the end and staged
("maximum", then `D` again). The entries that are not a setting take digits
by one table row each in `keypad_input.cpp`:

```cpp
constexpr EntrySpec kEntries[] = {
    // mode                     name           len  commits zero  fraction unit
    {InputMode::BankSelect,     "BANK SELECT", 1,   true,   false, 0,      ""},
    {InputMode::FreqEntry,      "FREQ",        12,  false,  true,  5,      ""},
    {InputMode::CivAddrEntry,   "CIVADDR",     3,   false,  true,  0,      ""},
    ...
};
```

### The keymap

```cpp
KeyBinding bank2(const KeypadTraits& t, char key) {      // A, B and C: focusKey, in keymapLookup
  const bool ft8x7 = isFt8x7(t);
  switch (key) {
    case '1': return switchWithLevel<Setting::NrLevel>(t, queryBank2Nr, toggleBank2Nr, "NR");
    case '3':
      return withFocusIfHas(t, bind(queryBank2Notch, toggleBank2Notch).help("NOTCH", V::Say, V::Toggle),
                            Setting::Notch);
    case '4': return ft8x7 ? settingKey<Setting::RxLowCut>(t) : settingKey<Setting::PbtInner>(t);
    case '8':
      if (ft8x7) return bind(queryBank2Ft8x7Ipo).help("IPO", V::Say);
      ...
```

- `bind(short, hold, double, doubleHold)`: pass `nullptr` for no action. A key
  with a double or double-hold action waits 220 ms before running its short
  action. A key with only a double-hold action passes `waitOnly` as its double.
- `waitOnly` as the double action means "wait anyway, but do nothing on a
  double press". Use it when a key next to a double-click key should feel the
  same.
- `.help(label, shortVerb, holdVerb, …)` is what help mode says for each
  gesture: the label's spoken name with a `HelpVerb` (`Say`, `Toggle`,
  `Next`, `Entry`, `Pick`, `Up`, …). `helpShort`, `helpHold`, `helpDouble`
  and `helpDoubleHold` give one gesture a label of its own. Every gesture
  with an action needs help, and every label a row in `kSpokenLabels`; the
  tests check both.
- `.withFocus(setting)` makes the key set its bank's focus when it runs;
  `withFocusIfHas(t, key, setting)` only where the radio has the setting.
- The builders for a `Setting` derive all of it from the setting:
  `settingKey<S>(t)` (short says, long opens its entry or pick, focus S) and
  `switchWithLevel<Level>(t, say, toggle, label)` (short says, long toggles,
  double says the level, short then hold opens the level's entry; just the
  switch where the radio has no level). The actions they bind are the
  generic `settingSay`, `settingEntry` and `settingNext` (a short list steps
  on a hold).
- `focusKey(key, focus)` binds A, B and C to `focusSay`, `focusEntry`,
  `focusCentre` and `focusStep`/`focusBigStep`. A waits for a double only
  when the focus has a centre.
- `SEND("CMD")` makes the key run the console command `CMD`. Many FTDX10 keys
  work this way.
- A captureless lambda carries an argument: `[] { adjustBank5Rit(-10); }`.
- `KeypadTraits` is everything the keymap may look at: `layout` (`Generic`,
  `Civ`, `Ftdx10`, `Ft8x7`, `Ft817`, `Ft857`), a few flags
  (`canGetRfPower`, `supportsTransceive`), and `settings`, the `SettingSet`
  of what this radio has.

> **The golden rule** (`keypad_actions.h`): the keymap picks the action for
> the radio's layout, and the action does not check the layout again. An
> action still checks what the radio *can do* (capabilities, protocol
> support), and may work around protocol limits.

### Walkthrough: Bank 2, long press on `3` (notch)

1. The key is held for 700 ms. `KeypadInput::held()` looks up the binding
   `bind(queryBank2Notch, toggleBank2Notch)`, sets Bank 2's focus to `Notch`
   where the radio has it, and runs the hold action with the active key named
   `"BANK2 3 LONG"`.
2. The action, in `ui_keypad_bank2.cpp`:

   ```cpp
   void toggleBank2Notch() {
     printKeypadAction("NOTCH");                 // "CMD BANK2 3 LONG -> NOTCH"
     KeypadAnswer answer("NOTCH");               // holds polling, says "notch filter" now
     NotchState state;
     if (answer.failed(notchToggle(state))) return;  // "timeout", "error", ...
     printKeypadStatus("{}", notchStateText(state).c_str());  // "NOTCH ON"
     speakNotchState(state);                     // "on": the name was said
   }
   ```

3. The shared operation `notchToggle()` (`radio_features.cpp`) checks
   `caps.setNotch`, refreshes `live` if it is stale, and calls
   `applyNotchAndTrack()`. That calls `setNotch()` (`radio_protocol.cpp`),
   which dispatches to `civSetNotch()` or `asciiSetNotch()`.
4. The console command `NOTCH TOGGLE` calls the same `notchToggle()`, so the
   key and the command behave the same.

### Walkthrough: Bank 2, `1` double, then `B` (NR level)

1. `1` is bound by `switchWithLevel<Setting::NrLevel>`. The double press runs
   `settingSay(NrLevel)` (`ui_keypad_settings.cpp`) and sets Bank 2's focus to
   `NrLevel`. `settingSay` finds the setting's `SettingOps`, reads the value
   with `read` and says it with `speak`.
2. `B` is bound by `focusKey` to `focusStep(1)`. That calls
   `keypadSettingNudge(NrLevel, 1, false)`:
   - `limits` fills the `ValueSpec`: 0 to 100 in steps of 5 on an Icom, the
     radio's own steps on a Yaesu.
   - `read` gets the value now.
   - `ValueEntry::step` moves it one step, or reports the end of the range
     ("maximum").
   - The setting is live (`confirm` is null or false), so `write` sets it and
     the read-back value is said, with the name on the first step after
     another key.
3. On the FT-857/897 the NR level is in the EEPROM, so `confirm` is true:
   the entry opens staged at the new value ("noise reduction level 5
   please"), further B and C step it with no radio traffic, and `D` writes
   once through `keypadValueCommit`.

### Walkthrough: Bank 1, long press on `0` (frequency entry)

1. `beginBank1FrequencySet()` calls
   `keypadBeginEntry(InputMode::FreqEntry, TargetVfo::Current)` and says
   "frequency please".
2. The user types `1 4 * 2 5`. `KeypadInput` checks each key against the
   `FREQ` row (up to 12 characters, 5 digits after the `*` point). For each
   accepted key the listener calls `keypadEntryDigit()`, which prints
   `FREQ STAGE: 14*25` and speaks the digit.
3. `D` commits. `KeypadInput` returns to Normal and calls
   `onCommit(FreqEntry, "14*25", Current)`. `keypadEntryCommit()` then calls
   `commitFrequency()`, which parses the digits with
   `RadioFrequency::parseEntry`, writes with `keypadApplyFrequencyHz`, and
   speaks the result.

---

## 4. Recipes

The recipes share one running example: the **preamp**, as a plain on/off
setting with a key, which exercises every layer. HamTRC has the real one
(`PREAMP?`, Bank 2 `8`): it adds levels and per-model encodings, so read
`preampQuery` in `radio_features.cpp` next to the recipes.

### 4.1 Add a key action

Suppose Bank 8 key `9`, free on every radio, should be "preamp?" on a short
press and "toggle preamp" on a long press, on CI-V radios. A value that B and
C should step, or that is typed, is a setting instead: see 4.3.

**1. Declare** the actions in `keypad_actions.h`, under the bank. Use plain
types only.

```cpp
// ---- Bank 8 ----
void queryBank8Preamp();
void toggleBank8Preamp();
```

**2. Implement** them in `ui_keypad_bank8.cpp`. Every action has the same
shape:

```cpp
void toggleBank8Preamp() {
  printKeypadAction("PREAMP");                  // trace first, always
  KeypadAnswer answer("PREAMP");                // the name at once, while the radio is asked
  bool on = false;
  if (answer.failed(preampToggle(on))) return;  // "not available" / "timeout" / "error"
  printKeypadStatus("PREAMP {}", on ? "ON" : "OFF");
  speakTokenState("preamp", on);                // needs a "preamp" clip, see 4.7
}
```

**3. Bind** the actions in `keypad_keymap.cpp`, with what help mode says for
each gesture:

```cpp
    case '9':
      if (t.layout == L::Civ) return bind(queryBank8Preamp, toggleBank8Preamp).help("PREAMP", V::Say, V::Toggle);
      return {};
```

The label (`"PREAMP"`) needs a row in `kSpokenLabels` (`keypad_labels.cpp`)
with the words that say it.

**4. Update the tests.** The keymap is checked against a table of what every
key does for every radio family.

- `tests/keypad/test_keymap.cpp`: add a recording stub for each new action.

  ```cpp
  void queryBank8Preamp() { record("queryBank8Preamp"); }
  void toggleBank8Preamp() { record("toggleBank8Preamp"); }
  ```

- `tests/keypad/keymap_expectations.inc`: add rows that together cover all
  families. This is enforced: a key assigned for one family needs an explicit
  row for every family.

  ```
  KEYMAP_ROW(CIV,      8, '9', "queryBank8Preamp", "toggleBank8Preamp", "-", "none", "-")
  KEYMAP_ROW(NOT(CIV), 8, '9', "unassigned",       "none",              "-", "none", "-")
  ```

  The columns are short, long, double, double hold and focus. The sentinels
  are `unassigned` (short press beeps), `none` (no hold or double-hold
  action), `-` in the double column (does not wait for a double press),
  `none` in the double column (waits, but has no double action), and `-` in
  the focus column (the key sets no focus). The file's header explains each.

**5. Run** `make -C tests/keypad`, then build the firmware. The tests also
fail on a gesture with no help, or a help label with no spoken name.

**6. Document** the key in `docs/keypad-map.md` and the radio's page under
`docs/radios/`, and add a user-facing line to `CHANGELOG.md`.

### 4.2 Make a key behave differently on one radio

Branch in the keymap, never in the action:

```cpp
case '2':
  if (t.layout == L::Ft857) return bind(queryBank1Ft857TxFrequency, nullptr, waitOnly);
  return bind(queryBank1TxFrequency, nullptr, waitOnly);
```

- **Whole radio family behaves differently:** add a `KeypadLayout` value.
- **One capability differs:** add a `bool` to `KeypadTraits` (see
  `canGetRfPower`).
- **Either way, fill it in two places.** `currentKeypadTraits()` in
  `ui_keypad.cpp` sets it on the device. `traitsFor()` in
  `tests/keypad/test_keymap.cpp` sets it in the tests; add a new family to
  `keymap_expectations.h` if one is needed.
- **Naming:** a radio-specific action carries the radio in its name, e.g.
  `queryBank1Ft857TxFrequency`.

### 4.3 Add a setting (focus, B/C steps, typed entry)

A value the user reads, steps with B and C and types is a `Setting` with a
`SettingOps`. The keymap, the focus, help mode and the value entry then come
from that one description, on every radio. Example: the CW pitch (Bank 7 `5`).

1. **Name it.** Add `CwPitch` to `enum class Setting` (`keypad_settings.h`),
   and its row to `kSettings` (`keypad_settings.cpp`), in the same order:

   ```cpp
   {S::CwPitch,       K::Number, false, "CWPITCH"},
   ```

   The kind (`Switch`, `List`, `Number`) picks the help wording, the bool says
   whether A double brings it back to a centre, and the label is the trace
   label. Add the label's words to `kSpokenLabels` (`keypad_labels.cpp`);
   its entry prompt says them too ("cw pitch please").

2. **Describe it on the radio.** Add a `SettingOps` row in the ops file of its
   bank (`keypad_setting_ops_rx.cpp`, `_tx`, `_cw`, or
   `keypad_setting_ops.cpp` for the rest):

   ```cpp
   {Setting::CwPitch, cwAvailable<CwLevel::Pitch>, cwLimits<CwLevel::Pitch>, cwRead<CwLevel::Pitch>,
    cwWrite<CwLevel::Pitch>, cwText<CwLevel::Pitch>, speakCw<CwLevel::Pitch>, isFt8x7},
   ```

   | Field | Does |
   |---|---|
   | `available` | The radio has it, by its caps; no radio traffic |
   | `limits` | Fills the `ValueSpec` (its name and setting already set): range, `step` or `stepFn`, `bigSteps`, `scale` and `pointDigits` for a fraction, `sign` for a minus, digits and unit. `Unsupported` where it cannot be set |
   | `read`, `write` | The shared feature functions (recipe 4.4), in the spec's units; `write` returns the value read back |
   | `text`, `speak` | Trace text and speech of one value, from `ui_features.*` |
   | `confirm` | True where B and C stage the entry for `D` instead of writing at once: RF power, the FT-8x7 EEPROM settings |
   | `centre` | What A double sets, where the setting has a centre |

   The per-radio differences (Icom percent, Yaesu steps, FT-857 menu) stay
   inside these functions. Steps that need radio traffic do not belong in
   `stepFn`: a Confirm entry steps with no radio traffic at all.

3. **Bind it.** `currentKeypadTraits()` adds every setting whose
   `available()` is true to `t.settings`, so the keymap only has to pick the
   builder:

   ```cpp
   case '5': return settingKey<Setting::CwPitch>(t);
   ```

   Use `switchWithLevel<Level>` for a switch with a level on a double, and
   `.withFocus(setting)` on a key of its own (recipe 4.1) that should hand
   its value to A, B and C.

4. **Test it.** Add the setting to `traitsFor()` in
   `tests/keypad/test_keymap.cpp` for the families that have it, and the key's
   rows to `keymap_expectations.inc`, with the setting's label in the focus
   column. Any pure step function goes into its suite (`tests/cat`,
   `tests/ft8x7`).

An entry that is not a setting's value (the frequency, the CI-V address)
is an `InputMode` with a row in `kEntries` (`keypad_input.cpp`), whose fields
are explained next to `EntrySpec` in `keypad_input.h`, and a `case` in
`keypadEntryCommit()` (`ui_keypad_entry.cpp`).

For a setting with a few named values, such as AGC, use a choice select: a
key picks a value and says it, `D` applies it. It needs only a `ChoiceSpec`:
the keys and values, what to say and the commit. Example: the FT-817 power
level in `ui_keypad_bank1.cpp`. Mode select passes a `pick` function instead
of the table, since its modes depend on the profile.

```cpp
static constexpr ChoiceOption kFt817PowerKeys[] = {
    {'1', (uint8_t)Ft817PowerLevel::L1}, ..., {'4', (uint8_t)Ft817PowerLevel::High}};
static constexpr ChoiceSpec kFt817PowerChoice = {
    "RFPOWER LEVEL", kFt817PowerKeys, 4, nullptr, sayPickedFt817Power, commitFt817Power};
...
keypadBeginChoiceSelect(kFt817PowerChoice);
```

In a choice select A says the value, B and C walk to the next one in key
order (`cycles = true` goes round, as the mode and AGC do; a level stops at
the end). `keypadNudgeChoice` opens it from the radio's value one step away,
staged, for a B or C on the focus.

### 4.4 Add a radio feature, layer by layer

Work bottom-up. NB (noise blanker) is the smallest complete example to copy;
every step below names its NB counterpart.

**1. Capability.** The NB counterpart is `getNb` / `setNb`.

- `radio_profile_types.h`: add `getPreamp` and `setPreamp` to
  `RadioCapabilities`. Left out of a profile, they are false.
- `radio_profile_table.cpp`: set them in the capability sets of the radios
  that have a preamp.

  ```cpp
  .getPreamp = true, .setPreamp = true,
  ```

- `radio_profile.cpp`: add the new caps to the capability print, so
  `PROFILE?` shows them.

**2. Command strings (ASCII protocols only).** The NB counterparts are
`nbGet`, `nbOnCmd` and `nb_get`. For a new command, add the fields to
`AsciiCommandSet` and set them in the command tables of
`radio_profile_table.cpp`. Where the models encode the value differently,
put an encoding in the profile's `SettingEncodings` instead and the
encoding itself in `cat_setting_codec.*`, with a test in `tests/cat`; the
real preamp does so with `frontEnd` and `preampLevels`. A level shown in
percent whose raw range differs by radio takes a `LevelScale` (`rfGain`
does): it converts both ways and steps by at least one raw value.

**3. Protocol ops.** Each op takes the profile and checks the capability
first. The CI-V ops are hard-coded bytes; the ASCII ops are driven by the
profile's strings.

```cpp
// protocol_ops_civ.cpp — 0x16 0x02 is the CI-V preamp
bool civQueryPreamp(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getPreamp) return false;
  return civQueryToggleSub(0x02, onOut, timeoutMs);
}

// protocol_ops_ascii.cpp — the caps check first, like asciiQueryNb
bool asciiQueryPreamp(const RadioProfile& sp, bool& onOut, uint32_t timeoutMs) {
  if (!sp.caps.getPreamp || !sp.commands->preampGet[0] || !sp.commands->preampReplyPrefix[0]) return false;
  ...
```

Write ops that verify: CI-V set functions read the value back
(`civSetNb`). FT-8x7 CAT writes are write-only, so never read back there.

The FT-8x7 CAT cannot read most settings, but the radio's EEPROM has them.
An on/off setting is an `Ft8x7Flag` with one row per model in
`ft8x7_eeprom_map.cpp`, read with `yaesuFt8x7QueryFlag`; a model without
the row reports it unsupported. Add a test row in `tests/ft8x7` with the
address and bit you measured on the radio.

**4. Façade.** In `radio_protocol.cpp`, add a `setPreamp` entry to
`ProtocolOps`, fill it in the tables of the protocols that have it
(`kCivOps`, `kAsciiOps`), and add the public call, declared in the header:

```cpp
bool setPreamp(bool on) { return callOp<&ProtocolOps::setPreamp>(on); }
```

A protocol whose table leaves the entry null fails the call without talking
to the radio. If only some protocols can ever do it, also add
`protocolSupportsPreamp()` next to `protocolSupportsTuner()`; it reads the
table, so it cannot drift from the dispatch.

**5. Tracked state (optional).** The NB counterparts are `nbOn`, `nbValid`,
`rememberLiveNb`, `refreshLiveNb` and `applyNbAndTrack`. Do this when a toggle
should start from what we know rather than reading the radio every time.

- `LiveState`: add `preampOn` and `preampValid`.
- `radio_state.cpp`: `rememberLivePreamp()`, and a reset in
  `resetLiveRadioState()`.
- `radio_runtime.cpp`: `refreshLivePreamp()` and `applyPreampAndTrack()`.

**6. Shared operation.** Put it in `radio_features.*` so the key and the
console cannot drift apart:

```cpp
FeatureStatus preampToggle(bool& on) {
  if (!currentProfile().caps.setPreamp) return FeatureStatus::Unsupported;
  if (!live.preampValid && !refreshLivePreamp()) return failure(FeatureStatus::NoReply);
  const bool next = !live.preampOn;
  if (!applyPreampAndTrack(next)) return failure(FeatureStatus::Failed);
  on = next;
  return FeatureStatus::Ok;
}
```

`failure()` turns a result into `Timeout` when the radio said nothing
(`radioReplyTimedOut()`). Put the text and speech (`preampStateText`,
`speakPreampState`) in `ui_features.*`.

**7. Console.** In `ui_console.cpp`, add a handler for `PREAMP?` and one for
`PREAMP ON`, `PREAMP OFF` and `PREAMP TOGGLE`, calling the same functions. Give each
pattern a line in `ui_console_commands.inc`, next to `NR?`:
`CONSOLE_WORD(cmdPreampQuery, "PREAMP?", Exact, Any)`. The scope says which radios the
command is for; on the others it answers "not available" by itself, so the handler needs
no protocol check. `make -C tests/console_table` checks that no command hides another.
List the commands in `printHelp()` as one line,
`helpLine("PREAMP? | PREAMP ON | OFF | TOGGLE")`, under the radio's
`HELP_RADIO` heading (raw protocol tools go under `HELP_DIAG`). Existing console commands for
the same setting (as the raw FTDX `PA?` was) should move onto the shared operation rather than
keep a second implementation.

**8. Key.** Follow recipe 4.1, or 4.3 for a value that B and C step.

**9. Profiles and docs.**

- Set `getPreamp` / `setPreamp` for each radio with a preamp (step 1).
- Update `docs/radio-support-matrix.md` and the radio pages.
- Add a user-facing entry to the `CHANGELOG.md`.

### 4.5 Add a radio that speaks an existing protocol

This needs only a profile entry, no other code.

**1. Copy the closest entry** in `kProfiles` (`firmware/radio_profile_table.cpp`):

| Family | Template |
|---|---|
| Icom CI-V | IC-7300 (slot 1) |
| Kenwood | TS-480 (slot 7) |
| Elecraft | KX2 (slot 6) |
| Yaesu new ASCII | FTDX-10 (slot 11) |
| Yaesu FT-817/857/897 | FT-817 (slot 8) / FT-857 (slot 9) |

**2. Edit it.** Give it a free slot and keep `kProfiles` in slot order. The
comment above `kProfiles` lists the free slots and which family each is kept
for.

```cpp
{.slot = 29, .name = "Icom IC-9700", .vendor = VoiceVendor::Icom, .voiceDigits = "9700",
 .protocol = PROTO_CIV,
 .link = {.port = RadioPort::CivJack, .baud = 19200, .bauds = kCivBauds, .civAddr = 0xA2},
 .caps = kCivBasicCaps},
```

- `name` is shown and logged; `vendor` and `voiceDigits` are spoken when the
  profile is picked. `voiceSuffix` adds a word spoken whole after the digits,
  from an existing clip (`"usb"` on the IC-705 USB profile);
  `check_voice_tokens.py` checks that the clip exists.
- `link` is the port (`CivJack`, `Rs232`, `CatTtl`, or `UsbHost` for a radio
  on the native USB socket), the default baud, the
  rates the radio itself offers, and the CI-V address on CI-V radios. The user
  can pick another rate from the list (`BAUD`, Bank 8 key `2`). For a radio
  with other rates, add a `constexpr uint32_t k…Bauds[]` to its family.
- `caps` lists only what the radio really does. Reuse a family set when it
  fits; otherwise add a `constexpr RadioCapabilities` to the family section.
- ASCII radios need `commands` and `modes`; FT-8x7 radios need `modes`. A mode
  left empty is gone from the keypad mode select and from `MODE LIST`. A CI-V
  radio takes every Icom mode unless `civModes` lists its own
  (`civModeBit(0x00) | …`, as the X6100).
- A `UsbHost` radio also says, in `link`, which of its CDC-ACM ports is the
  CAT port (`usbSerialIndex`, 0 the first) and whether DTR and RTS go on
  (`usbDtr`, `usbRts`). Keep both off on a radio that can key on them. The
  baud goes out as the port's line coding: a USB-to-serial chip in the radio
  (the X6100's CH342) needs the right one.
- Leave `model` out unless an existing quirk path applies (see below).

Two traps:

- **Fields go in declaration order.** Designated initializers must follow the
  order in `radio_profile_types.h`, or the build fails.
- **A field you leave out is off or empty.** A forgotten capability is "not
  available" on the radio. Check the result with `PROFILE?`.

The checks at the end of `radio_profile_table.cpp` stop the build on a
duplicate slot, a default baud missing from the radio's list, a CI-V radio
without an address, or an ASCII radio without frequency and mode commands.

**3. Test it.** Run `make -C tests/profiles`. If the radio has something easy
to lose, add a spot check to `tests/profiles/test_profiles.cpp`.

**4. Verify it on the console.** Run `SLOTS?`, then `PROFILE n` and
`PROFILE?` (it shows protocol, model, link and capabilities), then
`MODE LIST`, `FREQ?`, `MODE?`, and one feature such as `NR?`. Then try every
bank on the keypad.

**5. Document it.**

- Add a row to `docs/radio-support-matrix.md`.
- Add a page under `docs/radios/`, following `icom-ic-7300.md`.
- Say honestly what was tested on hardware.

**About `model`.** It opts into code paths for one radio:

- `Ft817`, `Ft818` and `Ft857` select the FT-8x7 model (`ft8x7_model.h`):
  its EEPROM map, VFO tracking and keypad layout. Code asks
  `currentFt8x7Model()`, `currentIsFt817Family()` or `currentIsFt857Family()`.
- `Ic7760` selects the CI-V main/sub handling.
- `Ts480` selects the two-level NR.
- `Ftdx10` selects the FTDX10 keypad layout and the console commands it hides.

A new model does nothing until code checks it. Prefer a capability to a
model, and never match the radio's `name`.

### 4.6 Add a new protocol

This is needed only when no existing protocol can talk to the radio. Work
through this checklist:

1. **Protocol type.** In `radio_profile_types.h`, add `PROTO_X` to `ProtocolType`. In
   `radio_profile.cpp`, add it to `protocolTypeToString`.
2. **Profiles.** Add the radios to `radio_profile_table.cpp`, and extend
   the checks at its end with what every radio of the protocol needs.
3. **Framing.** Add `packet_x.*` and `protocol_x.*` on top of
   `transport_serial.h`.
   - Call `clearRadioReplyTimeout()` when a wait for a reply starts and
     `markRadioReplyTimeout()` when the radio stays silent; the UI's
     "timeout" depends on it.
   - Flush stale input before each request.
4. **Ops.** Add `protocol_ops_x.*`. Each function has the form
   `xQueryFoo(const RadioProfile& sp, …)` and checks `sp.caps` first.
5. **Dispatch.** In `radio_protocol.cpp`, add a `ProtocolOps` table for
   the protocol and return it from `currentOps()`; put behaviour that is more
   than one call in an adapter next to the tables. The table also holds the
   checks (`canSetMode`, `canSetVfoFrequency`, `canSetVfoMode`) and the
   S-meter decoder (`sMeterFromRaw`).
6. **Serial.** In `selectActiveProfile` (`radio_catalog.cpp`), pick the
   protocol's `SerialFraming`; `serialTransportApplyProfile`
   (`transport_serial.cpp`) applies it.
   Put any line-open handshake in `applyProfile` (`radio_profile.cpp`); the
   Elecraft `AI0;` is an example.
7. **Polling.** In `radio_monitor.cpp`, add a `freqPollPolicyFor()` case if
   the default interval or timeout does not suit the radio. If the radio sends
   updates on its own, add a pump like `engine_civ.cpp`.
8. **Keypad.** The radio gets the `Generic` layout. Add a `KeypadLayout` only
   if it needs its own keys (recipe 4.2).
9. **Simulator.** Before touching real hardware, write one, starting from
    `ftdx10_simulator.py`.

### 4.7 Add a spoken word

Clips are looked up by **name** at run time. There is no enum.

1. Add the phrase to `firmware/voice_assets/piper/voice_phrases.txt`:

   ```
   preamp | | pre amp
   ```

   The format is `phrase | symbol | say`. The symbol defaults to the phrase
   without spaces, and `say` fixes pronunciation.

2. Generate the clip and rebuild the voice pack. The Piper setup is in its
   README.

   ```powershell
   cd firmware\voice_assets\piper
   .\.venv\Scripts\python generate_voices.py --only preamp --pack
   ```

   This writes `voice_clips/voice_preamp.wav` and builds
   `voice_assets/voices.bin` from all clips. Flash the pack (section 2), not
   the firmware: the clip name is the file name without `voice_`.

3. Words spoken as a sequence of existing clips, such as `"pa"` (p, a), go in
   `kVoiceAliases[]` in `ui_speech.cpp` instead; they need no new clip.

4. Speak it: `speakToken("preamp")` or `speakTokenState("preamp", on)`.
   Check it by ear with `VOICE preamp`. An unknown token plays the error
   sound, so a typo is audible. CI runs
   `python firmware/voice_assets/check_voice_tokens.py`, which fails on a
   token written out in the code that has no clip or alias, and lists the
   clips and aliases nothing speaks by name.

5. Commit the phrase, the `.wav` and the code that speaks it together.
   `voices.bin` is built, not committed; CI builds it for each release.

Keep to the speech style in
`firmware/voice_assets_required_current_software.txt`: digits one by one,
abbreviations spelled out, a function word then on/off.

---

## 5. Best practices

**The user cannot see the device.** Every key must give audible feedback,
and the same situation must always sound the same:

| Situation | Feedback | Helper |
|---|---|---|
| Key has no action here, or the entry does not take the key | beep | `keypadReportUnassigned` (the state machine calls it) |
| The radio or profile has no command for it, or it cannot run here | "not available" | `answer.unavailable`, `FeatureStatus::Unsupported`, `keypadReportNotAvailable` (no radio) |
| The radio did not answer | "timeout" | `answer.timedOut` |
| Invalid value, or the radio refused or answered wrongly | "error" | `speakError` |
| A radio call returned false | one of the three above | `answer.radioFailed` |
| A command with no value to say worked | "ok" after its name | `answer.done` |
| B or C at the end of the range | "maximum" or "minimum", nothing set | `speakLimit` |
| A value staged, waiting for `D` | the value, then "please" | `speakPlease` |
| `#` cancelled something | "cancel" | the listener's `onClear` |
| An entry or selection waited 30 s for a key | "timeout" | the listener's `onEntryTimeout` |
| Asking for input | "<thing> please" | e.g. "frequency please" |

**Every key that talks to the radio answers through a `KeypadAnswer`**
(`ui_keypad_common.h`), made right after the trace line. It says the key's name
at once, so the name plays while the radio is asked, and holds polling. For the
rest of the action `speakLabel` is silent, so the value speaker says just the
value: "noisereduction" … "on", never the name twice. A failure says just
"timeout" after the name; when the name was not said (verbose off, a repeated
B or C step), verbose on puts it before the failure. The name comes from
`kSpokenLabels` (`keypad_labels.cpp`), looked up by the trace label; a new
label needs a row there, or it is spelled letter by letter.

- `AnswerNaming::Always` for an entry that ends in "please" (the name is the
  prompt), `keypadStepNaming()` for B and C, `AnswerNaming::OnFailure` for
  Enter (the prompt already named the value).
- A key that runs another action, or a console command (`keypadSendNow`, named
  by `keypadCommandLabel`), keeps one name: an answer made inside another one
  says none.
- A key that asks nothing of the radio reports with `keypadReportNotAvailable`
  or `speakKeypadFailure`.

- **Build the answer by appending speech.** Only a new key press interrupts
  speech (`silenceSpeechForKeyPress`), so never call `audioAbortNow()` from an
  action.
- **Guard speech with `g_speechEnabled`.** Speech can be turned off; the
  serial trace must still say everything.
- **Say a value's name with `speakLabel`** (it adds the gap) and the "ok"
  after a changed value with `speakValueOk`. Verbose off (Bank 9 `5`) drops
  both, so the user hears only the value. `speakTokenState` and
  `speakTokenPercent` already do this.
- **Trace first.** Start every action with `printKeypadAction("WHAT")`.
  Testers and blind users debug from that line.
- **Format traces with `{}`, not `String`.** The `printKeypad*` helpers take a
  literal with `{}` placeholders and its arguments, e.g.
  `printKeypadStatus("VFO{}: {} MHz", which, RadioFrequency::fromHz(hz))`.
  They format on the stack, so a trace never touches the heap. Arguments are
  integers, `char`, `const char*` and `RadioFrequency`; anything else, or a
  wrong `{}` count, does not compile. Text that is not a literal goes through
  `"{}"`, and a `String` passes `.c_str()`.

**Blocking and the radio bus.**

- An action blocks `loop()` while it waits for the radio. Pass explicit
  timeouts (`kCatReplyTimeoutMs`, 800 ms) and never loop without a bound. A
  radio that does not answer must cost one wait: retry only a garbled reply,
  never a timeout (`retryBadReply` in `radio_runtime.h`).
- The `KeypadAnswer` holds background polling so it does not talk over your
  exchange; call `prepareKeypadRadioWrite()` too when the key writes to the
  radio.
- Read before you toggle: use the tracked `live` value when it is valid,
  otherwise query. After a write, read back where the protocol allows it.

**Capabilities, not names.**

- Check `sp.caps` in the ops and in `radio_features`.
- The keymap alone decides the layout.
- New radio-specific behaviour needs a capability, a `RadioModel`, or a
  `KeypadTraits` flag, never `name.indexOf(...)`.

**Keep the pure core pure.** `keypad_input.*` and `keypad_keymap.*` must not
include `Arduino.h` or `String`. Every change to the state machine or keymap
comes with tests; CI fails the build otherwise.

**Share, don't duplicate.** If a key and a console command do the same
thing, both call one function in `radio_features`, which returns a
`FeatureStatus`. See NR, NB and notch.

**Code style.** Match the file you are in.

- **Headers:** `#pragma once`. New code uses `enum class X : uint8_t`.
- **Case:** types in `PascalCase`, functions in `camelCase`.
- **Prefixes and suffixes:** globals `g_`, file statics `s_`, constants and
  tables `k` (pins and macros are `UPPER_SNAKE`), private members end in
  `_`.
- **File-local code:** an anonymous `namespace {}` in new files, `static` in
  older ones.
- **Formatting:** 2-space indent, braces on the same line.
- **Action names:** `<verb>Bank<N><Feature>`, where the verb is `query`,
  `toggle`, `set`, `adjust`, `cycle`, `begin…Entry`, `select` or `report…`.
- **Comments:** plain present-tense sentences about what something does or
  means, often quoting the serial trace (`// "RIT OFF", RIT off or "RIT ->
  unsupported"`). No Doxygen, and no comments that only repeat the code.

**Commits and changelog.**

- Branch from `development`, and keep one topic per branch.
- Commit subjects are imperative, in sentence case, with no prefix or
  trailing period, and describe behaviour: *"Keep only the modes a profile
  lists"*. The body is short prose explaining why.
- `CHANGELOG.md` is for people using the radio. Group entries by topic
  (Keypad, Speech, Radios, …) and describe what they will notice, quoting keys
  in backticks and spoken words in quotes. Internals go under "For
  developers", if anywhere.
- Label experimental features as experimental (see the documentation rule in
  `builder-guide.md`).

**Known rough edges** (improve them when you're nearby, but don't copy the
pattern):

- Most console commands still have their own implementation beside the keypad
  one. Only NR, NB and notch are shared so far.
- `radio_api.*` is an empty umbrella header; include the specific `radio_*.h`
  instead.
- The header of `keymap_expectations.inc` refers to function names from
  before the keypad refactor. It explains where the matrix came from.

---

## 6. Reference cards

### Where does it go?

| I want to… | Touch |
|---|---|
| Change what a key does | `keypad_keymap.cpp`, then the tests |
| Change how an action behaves | `ui_keypad_bankN.cpp` |
| Change how a setting is read, stepped or typed | its `SettingOps` in `keypad_setting_ops*.cpp` |
| Change what A, B and C do on the focus | `ui_keypad_settings.cpp` |
| Change what Enter does for an entry | `ui_keypad_entry.cpp` |
| Change gestures, timing, Enter/Clear rules | `keypad_input.cpp`, then `test_keypad_input.cpp` |
| Add a console command | `ui_console.cpp`, `ui_console_commands.inc` (plus `printHelp`) |
| Share an operation between key and console | `radio_features.*` + `ui_features.*` |
| Talk to the radio in a new way | `protocol_ops_*` + `radio_protocol.*` |
| Add a capability flag | `radio_profile_types.h`, `radio_profile_table.cpp`, `radio_profile.cpp` |
| Support a new radio | `kProfiles` in `radio_profile_table.cpp` |
| Add a spoken word | `voice_phrases.txt` → `generate_voices.py --pack` → flash `voices.bin` |
| Change pins or timing constants | `config_pins.h`, `radio_types.h` |

### `FeatureStatus` → feedback

| Status | Keypad (`answer.failed`) | Console |
|---|---|---|
| `Ok` | caller prints and speaks the state | same |
| `Unsupported` | "not available", `"X -> not available"` | "not available" |
| `Timeout` | "timeout" | "timeout" |
| `NoReply`, `Failed`, `Unexpected` | "error", `"X -> no reply"` / `"X -> failed"` / `"X -> unexpected value"` | printed only; "error" when a key ran it |

### Profile fields

| Field | Holds | Notes |
|---|---|---|
| `slot`, `name` | The number the user picks it by, the name shown | Unique slots, table in slot order |
| `vendor`, `voiceDigits`, `voiceSuffix` | What is spoken for the profile | Digits and lowercase letters one by one, then the suffix as one clip (`"usb"`), if any |
| `model` | `RadioModel` quirk path | `Generic` unless code checks the model |
| `protocol` | `ProtocolType` | |
| `link` | `port`, default `baud`, `bauds` offered, `civAddr` | The user's baud and CI-V address are saved per slot |
| `caps` | `RadioCapabilities` | Left out means false |
| `commands` | `AsciiCommandSet`: commands and reply prefixes; set formats use `%llu` / `%s` | ASCII protocols only |
| `modes` | `ModeCodes`: `lsb usb am cw rtty fm cwr rttyR digi` → the radio's code | ASCII and FT-8x7; FT-8x7 codes are hex |
| `rfPowerMaxWatts` | Full scale of the RF power setting | 100 unless set |
| `ft8x7Bank6` | Repeater offsets, default CTCSS tone and DCS code | FT-8x7 Bank 6 |

The types are in `radio_profile_types.h`.

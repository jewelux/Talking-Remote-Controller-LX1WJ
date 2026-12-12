# Talking Remote Controller LX1WJ User Guide

This guide is for operators and helpers.
It explains practical use in simple terms and keeps technical details out of the way.

## What The Controller Does

You operate the radio with a `4x4` keypad.
The controller speaks the result, so you do not need to read the radio display.

## Keypad Basics

Key layout:

```text
1 2 3 A
4 5 6 B
7 8 9 C
* 0 # D
```

Global rules:

- Short press: ask or read something
- Long press: change something
- `D`: confirm
- `#`: cancel and leave the current entry
- An entry or selection left for 30 seconds without a key ends and says "timeout"
- `*` short: speak the current bank
- `*` long, let go, then a digit `1`–`9`: change to that bank at once ("bank 3")
- `*` long and, still holding `*`, a digit `1`–`9`: the next key only acts on that bank, then you
  are back on your bank. Only the digit is spoken ("3"). Let go of `*` before that next key; `#`
  cancels
- Press one key at a time. If a second key goes down while another is still held, the radio beeps
  and ignores both keys until you let go of all of them; nothing is run or cancelled
- `*` while entering a frequency: the decimal point (see Bank 1 `0` long below)
- `D` long: help mode on or off. In help mode each key press (short, long or double) says what it
  would do, for example "up power" or "choose mode", and changes nothing. `*` still changes banks.
  `D` long or `#` ends help mode

`A`, `B` and `C` act on the bank's focus, the setting of the last key you used on that bank that
has one: Bank 1 `6` RF power or `9` mode, Bank 5 the RIT offset, Bank 9 `7` volume or
`8` speech speed, or `1` the profile, Bank 8 `2` baud rate, `7` row or `8` menu item. A key with nothing to move, such as a meter, leaves the focus as it was. Each bank
keeps its own focus. Bank 5 starts on the RIT offset, Bank 8 on the baud rate and Bank 9 on the profile.

- `A` short: the focus with its name
- `A` long: its entry or selection
- `A` double: back to the centre where there is one (RIT offset 0, normal speech speed, profile reset)
- `B` / `C` short: one step up / down. The first step names the setting, the next ones give only
  the value. Past the end you hear "maximum" or "minimum" and nothing changes
- `B` / `C` long: a bigger step; the mode, the profile and the baud rate have none and say "not available"
- RF power and the mode wait for `D`. `B` or `C` reads the value and opens its entry one step
  away, ending in "please"; more `B` and `C` presses step, `D` sets, `#` cancels
- With no focus on the bank, `A`, `B` and `C` say "not available"

Frequencies are spoken in full: the megahertz digits, "point", then the remaining digits with
trailing zeros dropped (always at least one decimal) — for example 7.12345 MHz is spoken "seven
point one two three four five", 14.1 MHz is spoken "one four point one", and a whole 7 MHz is
spoken "seven point zero".

## Two Things To Remember

- A new key press stops the current speech immediately.
- The spoken result depends on the selected radio profile.

## Shorter Answers

Every answer first says what it is, then the value: "power 50 watts", "noise blanker 40 percent",
"volume five ok". Once you know the keys, you can turn the names off and hear only the values:
"50 watts", "40 percent", "five". Units stay, and the "ok" after a change is dropped.

A key that asks the radio says its name at once, while the radio answers, so you hear "power"
first and "50 watts" a moment later. If the radio does not answer, you hear "power timeout" after
less than a second.

- Bank 9, `5` short: says "verbose on" or "verbose off"
- Bank 9, `5` long: switches between the two

The setting is kept after power off. Prompts such as "frequency please" and messages such as
"not available" stay the same. Console: `VERBOSE?` and `VERBOSE ON | OFF | TOGGLE`.

## Volume

- Bank 9, `7` short: says the volume, e.g. "volume five"
- Bank 9, `7` long: volume entry, `1` to `9`, then `D`
- after `7`, `B` / `C` turn the volume up / down

The setting is kept after power off.

## Speech Speed

The words can be spoken slow, normal or fast. The pauses between them follow, and the voice keeps
its pitch.

- Bank 9, `8` short: says the speed, e.g. "speed normal"
- Bank 9, `8` long: the next speed (slow, normal, fast, then slow again), said at the new speed

The setting is kept after power off. Console: `SPEED?` and `SPEED SLOW | NORMAL | FAST`.

## Experimental Mode

For testing: every feature counts as supported by the radio profile, also those the profile turns
off, so you can try keys that would otherwise say "not available".

- Bank 9, `0` short: says "experimental on" or "experimental off"
- Bank 9, `0` long: switches between the two

The setting is not saved; after power off the profile applies again. Console: `EXPERIMENTAL?` and
`EXPERIMENTAL ON | OFF | TOGGLE`.

On the FT-817/818 and FT-857/897, experimental mode also lets HamTRC change settings that CAT can
only read, by writing them to the radio's memory: the menu item and soft key row (Bank 8), AGC and
the noise blanker, and on the FT-857/897 noise reduction, auto notch, the noise reduction and blanker
levels, and the DSP bandpass filter with its low and high cut (Bank 2), whether the RF/SQL knob is
squelch or RF gain (`KNOB`, Bank 2 `7` short then hold), whether the main dial tunes in AM and
FM (`AMFMDIAL`, Bank 1 `3` short then hold), and the RF power (Bank 1
`6`), the mic gain and VOX with its gain and delay (`MICGAIN`, `VOX`, `VOXGAIN`, `VOXDELAY`, Bank
4), and on the FT-857/897 the speech processor (`PROC`, `PROCLEVEL`) and the TX equalizer (`MICEQ`,
Bank 4), the keyer with its speed, break-in, the sidetone, CW pitch, weight, key reverse and the
break-in delay, and on the FT-857/897 the QSK time and the keyer type (Bank 7). From the console it
can also set the FT-817/818 antenna jack (`ANT`). With experimental mode off, these say "experimental". On the IC-7300, IC-705, IC-7760, FTDX10, FTDX101, FT-891, TS-480 and TS-2000 the
console and Bank 4 set the speech processor, mic gain and VOX without experimental mode (the FTDX101 and
IC-7760 not all of them), and on these and the KX2 the AGC (not on the TS-2000), also from Bank 2 `7`, and the preamp
and attenuator (`PREAMP`, `ATT`, Bank 2 `8` and `9`), the RF gain in percent of the radio's range
(`RFGAIN`, Bank 2 `7` double press) and, but on the FTDX101MP, the RF power
(`RFPOWER`, Bank 1 `6`). The Icoms and these Yaesus also set break-in (`BK`) and the Yaesus the
keyer (`KYR`), from Bank 7 `2` and `1` too, and the CW speed, pitch and delay (`CWSPEED`,
`CWPITCH`, `CWDELAY`, Bank 7 `1` double, `5` and `9`) where the radio has them. In FM the console also sets the
tone squelch (`TONE`, `TONEDIR`, `CTCSS`) and the repeater shift (`RPT`). See the [keypad map](docs/keypad-map.md).

## Practical Everyday Use

These actions are the normal starting point on many profiles:

- Bank 1, `0` short: speak current frequency
- Bank 1, `0` long, digits, `D`: set frequency. The number is MHz and `*` is the decimal point,
  with up to 5 digits after it (10 Hz steps): `14` `D` = 14 MHz, `14*1` `D` = 14.1 MHz,
  `14*12345` `D` = 14.12345 MHz.
- Bank 1, `0` double: round the current frequency to the nearest 500 Hz
  (e.g. 7.1437 → 7.1435, 7.1438 → 7.144); the controller then speaks the new frequency
- Bank 1, `9` short: speak mode
- Bank 1, `9` long, mode digit, `D`: change mode
- Bank 1, `7` short: speak S-meter if supported
- Bank 1, `8` short: speak SWR if supported

Mode digits:

- `1` LSB
- `2` USB
- `3` CW
- `4` AM
- `5` FM
- `6` DATA/DIGI
- `7` RTTY
- `8` CW-R
- `9` RTTY-R

## Connection Setup

Bank 8 adjusts the connection settings stored for the selected profile.

- Bank 8, `2` short: speak the current baud rate
- Bank 8, `2` long, a digit, `D`: pick a baud rate; `1` is the slowest the radio offers, `2` the
  next, and so on
- CI-V radios only: Bank 8, `1` short: speak the current CI-V address
- CI-V radios only: Bank 8, `1` long, digits, `D`: set CI-V address as a decimal value from `0`
  to `255`
- Bank 8, `B` / `C`: move to the next / previous baud rate the radio offers

Set the same baud rate on the radio. The FT-817, FT-818, FT-857 and FT-897 offer 4800, 9600 and
38400 baud.

Bank 9, `1` double press resets the selected profile: its baud rate and CI-V address go back to
the profile's defaults, and HamTRC says "profile reset". The console command is
`PROFILE RESET`; `PROFILE RESET ALL` resets every profile.

## Computer Connection

For the online update and for the console, connect the computer to the ESP32-S3 board's UART
socket (the one with the USB-serial chip, marked "PC" on the Mini). The console runs at 115200
baud. The native USB socket ("TRX") is reserved for USB radios in a later firmware version; do not
connect the computer there.

## FTDX10 Family First Test

For `FTDX10`, `FTDX101D`, and `FTDX101MP`, the current practical test path is intentionally small and clear.

Use these keypad functions first:

- Bank 1, `0` short or long: read or set frequency
- Bank 1, `3` short or long: read or toggle lock
- Bank 1, `4` short: power meter
- Bank 4, `0` short, long, or double: tuner query, tuner toggle, tune
- Bank 1, `5` short: ALC while transmitting
- Bank 1, `7` short: S-meter
- Bank 1, `8` short: SWR
- Bank 1, `9` short or long: read or set mode
- Bank 2, `1`, `2` short or long: NR, NB query or toggle
- Bank 2, `1` and `2` double: NR and NB level
- Bank 2, `3` short or long: auto notch query or toggle; double: the manual notch, its frequency on `A`, `B`, `C`
- Bank 2, `0` short or long: contour query or toggle, its frequency on `A`, `B`, `C`
- Bank 2, `4` and `6`: low and high cut; `5`: filter width, narrow on a double press
- Bank 7, `6` short or long: APF query or toggle, its offset on `A`, `B`, `C`
- Bank 2, `7` short or long: AGC query or select
- Bank 2, `8` and `9` short or long: preamp and attenuator query, or the next level
- Bank 8, `4` short, long, or double: power-state query, off, on
- Bank 8, `5` short: radio ID
- Bank 8, `6` short: IF info
- Bank 3, `0` short or long: split query or toggle
- Bank 3, `1` short or long: VFO-A frequency or select VFO-A
- Bank 3, `2` short or long: VFO-B frequency or select VFO-B
- Bank 3, `4` short or long: VFO-A mode read or set
- Bank 3, `5` short or long: VFO-B mode read or set
- Bank 3, `6` short: RX or TX state

Keep the first field test simple:

1. Select the FTDX10 family profile.
2. Check frequency.
3. Check mode.
4. Check S-meter.
5. Try lock on and off.
6. Try VFO-A, VFO-B, and split.
7. Try NR, NB, and notch.
8. Try tuner query, toggle, and tune.

## When Something Feels Wrong

- Press `#` to cancel the current action.
- Ask the current frequency again with Bank 1, `0` short.
- Ask the current bank again with `*` short.
- A key with no action on the current bank gives a short beep. A key whose feature the radio or
  profile lacks says "not available", for example the tuner keys on an FT-817 or keys hidden on
  FTDX10. With verbose on, the function's name comes first: "tuner not available", "split
  timeout", "frequency error".
- "voice pack missing" at power on: the spoken words are a separate part of the firmware and are
  not installed. Run the online update again; it installs both.

## More Help

- Short setup path: [QUICKSTART.md](QUICKSTART.md)
- Every key on every radio: [docs/keypad-map.md](docs/keypad-map.md)
- Current per-radio support: [docs/radio-support-matrix.md](docs/radio-support-matrix.md)
- FTDX10 family helper list: [docs/radios/yaesu-ftdx10-blind-test-list.txt](docs/radios/yaesu-ftdx10-blind-test-list.txt)

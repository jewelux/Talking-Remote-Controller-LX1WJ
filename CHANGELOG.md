# Changelog

## Unreleased

### S-meter

- FTDX10, FTDX101D/MP and FT-891: the S-meter no longer reads too low and now goes above S9; not
  yet compared with a radio's own meter
- TS-480 and KX2: the S-meter no longer always reads S0
- the S-meter on Icom CI-V radios uses Icom's scale (0 = S0, 120 = S9, 241 = S9+60 dB, as in
  the IC-7300 CI-V reference and Hamlib). Before, it used S0 = 21 and S9 = 297, so a signal at
  S9 was spoken "3", S9+10 dB "4", and nothing above S8 was ever spoken. Above S9 it now says
  "9 plus 10" up to "9 plus 60", in 10 dB steps like the radio's scale. Host tests in
  `tests/civmeter`
- the IC-706 has its own S-meter scale, measured on an IC-706MkIIG (Hamlib): no signal says S0
  instead of S3, and S9 no longer says S9 plus 10. Not yet checked on a radio

### SWR

- KX2, TS-480, FTDX10, FTDX101D/MP and FT-891: SWR reads on the radio's own scale; it read far
  too low before (an SWR of 3 on a KX2 or TS-480 was said as 1.3 or 1.1)
- SWR is said with one decimal on every radio. Icom radios and the FTDX10 say "SWR TX only" in
  receive instead of 1.0
- the console prints the radio's raw answer next to the SWR on every radio, e.g.
  `SWR: 1.5  (raw 48)`

### Hardware documentation

- Mini-HamTRC V2: GPIO 9 gets a voltage divider, R5 3.3 kΩ from the MAX3232's RXD and R6 6.8 kΩ to GND
  (3.28 V high, 0.14 V low, measured); oscilloscope pictures in `MiniHamTRC-V2-KiCad/README.md`
- the original board of the large enclosure (with SD module: schematic, PCB layout, photos) and the
  SD-card firmware are archived in the release `v3.5.8-sd-final`; `v1-hamtrc/` keeps the pin wiring
- **new folder `docs/hardware/`**: all hardware files moved here (same layout on `main` and `development`).
  Old links to `docs/hardware_wiring.md` now point to `docs/hardware/v1-hamtrc/hardware_wiring.md`
  - `v1-hamtrc/`: wiring, schematic `circuit-diagram-V1.pdf` (was `circuit-diagram-under-construction.pdf`),
    PCB `pcb-layout-V1.pdf` (was `pcb-under-construction.pdf`)
  - `proto-pcbs/`: prototype photos (was `docs/Proto-PCBs/`)
  - `README.md`: overview of the hardware versions
- **new: V2 board "Mini-HamTRC"** (in development) in `docs/hardware/v2-mini-hamtrc/`: schematic, PCB layout,
  wiring description and bill of materials. 5 V input only, no DC-DC module, no SD module, CI-V and CAT on
  3.5 mm jacks. GPIO mapping unchanged, so the current firmware runs on V2 as is
- V2 schematic updated: D1 removed (board powered via the ESP32 USB-C port, modules included), SD-module
  leftovers removed. The PCB keeps the D1 footprint: wire link for USB supply, or a diode (1N400x / Schottky)
  for a separate 5 V supply on J5. The two large pads at the top of the PCB hold the RS-232 module
- **new: optional line out for demo units** in `docs/hardware/line-out/`: 3.5 mm jack for a mixer or
  active speaker, with low-pass, isolation transformer and level divider, because the MAX98357A bridged
  output must not be tied to ground. Proposed circuit, not yet built and measured

### Keypad

- with verbose on, a key that asks the radio says its name at once and the value when the radio
  answers; a failure always names what failed
- a radio that does not answer says "timeout" after the same short wait on every key (mode,
  frequency and lock used to take about 2.5 seconds)
- a key with no value to report (VFO A, tune, A=B) says "ok" once done; Enter in an entry says
  just the value set
- the PO meter is now "tx power", the FTDX10 power switch "power"
- in an entry (frequency, RF power, repeater shift, CTCSS, DCS, CI-V address) and in bank,
  profile and mode select, a key acts as soon as it is pressed; holding or releasing it does
  nothing more
- bank select (`*` long): pressing `1`–`9` switches to that bank at once and says its number;
  `D` is no longer needed
- mode select ("mode please") takes every key as a mode digit, also keys that do something else on
  the current bank (e.g. Bank 3 `6`–`9`), and holding a key does not run its long action. A key
  that picks no mode, or a mode the radio profile cannot set, beeps and mode select stays. The
  picked mode waits for `D` to apply it; another mode digit replaces it, `#` cancels it and any
  other key beeps. Before, an invalid digit ended mode select, keys ran their bank actions, a
  mode the profile cannot set was spoken as picked and then failed silently, and a picked mode left
  behind could be applied by a later `D`, e.g. at the end of a frequency entry
- fixed mode select: `1`/`2` were ignored after a Bank 3 VFO A/B mode select (`3`/`4`/`5` long), and
  Bank 1 `9` long could set VFO A or B instead of the current VFO
- `D` with nothing typed or chosen beeps and the entry or selection stays. Before, some entries said
  "error" and ended, some failed silently, and bank and profile select ended with a beep
- `#` cancels any entry, selection, picked mode or key waiting for a double press, and says
  "cancel" (it said "ok"; cancelling bank or profile select was silent). With nothing to cancel it
  beeps
- holding a key that has no long action beeps once the hold time is reached, and releasing it does
  nothing. Before, the release ran the key's short action. This includes `#`
- a key that waits for a possible double press (e.g. Bank 1 `0`, `1`, `2`) answers as soon as
  another key is pressed, before that key. Before, the two answers came in the wrong order, or the
  first press was lost
- on such a key, a press quickly followed by a hold beeps. Before, it ran the long action
- pressing a key while another is held beeps, and both are ignored until all keys are let go;
  digits already typed stay. This includes `#`
- bank select with `*` still held: the digit picks the bank of the next key only, then your bank is
  back. Only the digit is spoken
- an entry or bank, profile or mode select left for 30 seconds without a key ends and says
  "timeout". Before, it waited forever, and tuning on the radio was not announced meanwhile
- a key that does nothing gives a short beep instead of silence: keys with no action on the current
  bank, and keys an entry or selection does not take
- choosing a profile number with no stored profile says "not available"
- final keypad layout (see `docs/keypad-map.md`): Bank 2 (receive), Bank 4 (phone transmit) and
  Bank 7 (CW) are laid out alike, with the switches on the top row and their level on a double
  press; Bank 6 (repeater and tone) also works on the CAT radios; many keys moved. The new keys are
  not yet tested on the CAT radios
- Bank 1 `5` says the ALC meter while transmitting, in percent of full scale, on the Icoms and the
  FTDX10, FTDX101 and FT-891 (console `ALC?`). The FT-817/818/857/897 say the radio's own meter,
  0 to 15 ("a.l.c. 8"), and "a.l.c. tx only" in receive
- Bank 1 `6` says the RF power setting and long press enters it in watts on the FTDX10, FTDX101D,
  FT-891, TS-480 and KX2 too, as on the Icoms
- `A`, `B` and `C` act on the bank's focus, the setting of the last key used on that bank: `A`
  says it, `A` long opens its entry, `B` and `C` step it up and down (held: a bigger step)
- Bank 8: `A`, `B` and `C` act on the baud rate, and after `7` or `8` on the FT-8x7 row or menu
  item (experimental)
- entries (RF power, levels, CTCSS, DCS) and picks (mode, AGC) start from the radio's value; `B`
  and `C` step it, `D` sets it. RF power, the mode and the FT-8x7 settings always wait for `D`
- help mode: `D` long, then each key says what it would do and changes nothing; `D` long or `#`
  ends it
- receive filter keys, not yet tested on a radio:
  - Bank 2 `3`: auto notch, double press the manual notch
  - FTDX10, FTDX101D/MP, FT-891: Bank 2 `0` contour, `4`/`6` low and high cut, `5` width with
    narrow on a double press (FT-891: narrow only), Bank 7 `6` APF
  - TS-480: Bank 2 `4`/`6` low and high cut
- RF gain in percent on Bank 2 `7` (double press), next to AGC. Not yet tested on a radio

### Frequency

- frequencies are announced and shown to 10 Hz (e.g. `7.12345`, `14.1`, `7.0`) instead of being cut
  to kHz
- frequency entry is in MHz with `*` as the decimal point: `14*1` is 14.1 MHz, `14*12345` is
  14.12345 MHz
- Bank 1 `0` double press rounds the current frequency to the nearest 500 Hz
- tuning is announced only when the dial stops, and only once it is at least 100 Hz away from the
  last frequency you heard or entered. Moving the dial cuts off a readout that is out of date
  instead of queueing another one, and the next stop is always announced
- with tuning speech off (Bank 9 `4` long), HamTRC no longer reads the frequency from the radio in
  the background: while no key or command is used, it sends nothing to the radio. Turning tuning
  speech on again does not announce the frequency the radio is on; the next tuning is announced
- Bank 9 `4` calls tuning speech "auto frequency" ("auto frequency on")

### Speech and sounds

- speech speed slow, normal or fast: Bank 9 `6`, console `SPEED`
- no long pause between a number and its unit or "ok" ("power 50 watts")
- verbose off says only the value: "50 watts" instead of "power 50 watts", "five" instead of
  "volume five ok". Units stay; the name and the "ok" after a change are left out. Bank 9 `5`
  short says "verbose on" or "verbose off", `5` long switches it; console `VERBOSE?` and
  `VERBOSE ON | OFF | TOGGLE`. Verbose is on by default and kept after power off
- any key press stops what is being spoken, so answers no longer queue up behind earlier ones
- new voice (Piper `en_US-lessac-medium`) for all clips
- "timeout" when the radio does not answer, and "not available" for features the radio or profile
  cannot provide (e.g. keys hidden on FTDX10, an empty profile slot); both used to say "error" or
  nothing
- a frequency or mode the radio did not take says "error" on Icom, Kenwood, Elecraft and FTDX
  radios too. Before, only the FT-8x7 said it; the others stayed silent
- KX2: the Bank 3 VFO A/B frequency and mode set keys, and TS-480: the mode set keys, say "not
  available" at once instead of asking for the entry and then staying silent
- FT-8x7: a CTCSS tone or DCS code that is not a standard one says "error". Before, it was silent.
- a key whose radio command fails always answers: "timeout" when the radio does not reply, "error"
  when it refuses or answers wrongly, and "not available" when the radio or profile has no such
  command. Before, many keys (VFO, split, RIT, tuner, PBT and others) stayed silent unless it was a
  timeout, and keys for a feature the radio lacks (tuner, monitor, RIT, band stack) beeped
- with verbose on, "not available", "timeout" and "error" from a key start with the function's
  name, e.g. "tuner not available", "split timeout", "c t c s s error"
- a CI-V address with the hex digit E (e.g. E0) says "e" instead of "error"
- the S-meter says dB over S9 as a word ("S meter nine plus twenty")
- WFM is said as "wfm" instead of being spelled out
- break-in and the keyer are said as words ("break in semi", "keyer on") instead of being spelled
  "b k" and "k y r". This needs the new voice pack
- the RX/TX query (Bank 1 `1`, and Bank 3 `6` on radios other than the FT-8x7 and FTDX10) says
  "transceiver rx" or "transceiver tx" instead of "transceiver off" or "on"
- Bank 9 says what a value is: the volume keys say "volume five" (plus "ok" after a change), the
  profile query says "profile" before the radio and no longer ends with "ok", and profile select asks "profile please" instead of
  "choose please"

### Console commands

- startup prints one line instead of about 8 KB; `HELP` is split into topics and can search for a word
- new commands for what only the keypad could do: `ROUND [<Hz>]`, `NRLEVEL`, `NBLEVEL`,
  `MONLEVEL`, `PBT1`, `PBT2`, `RIT` and `VOLUME STEP <+-n>`; `FILWIDTH NEXT | PREV`; `TOGGLE` for
  `MONITOR`, `TRANSCEIVE`, `RIT`, `FILSHAPE` and `TUNINGSPEECH`; `CIVADDR? | <hex>` (CI-V) and
  `BAUD? | <rate>`; on FT-8x7 `CTCSS? | <Hz>`, `DCS? | <code>` and `VFO SYNC A | B`; on
  FT-817 `VFO A=B`
- `FREQHZ`, `VFOAHZ` and `VFOBHZ` set a frequency in Hz
- `BANK <n>`, `BANK NEXT` and `BANK PREV` cover banks 1–9 like the keypad (they stopped at 3)
- Icom: `BSTACK <n>` says the band stack frequency once; with tuning speech on it was announced
  again after it had been spoken
- `NR`, `NB` and `NOTCH` behave like the Bank 2 keys: `TOGGLE` starts from the radio's known state,
  on the TS-480 `NR TOGGLE` steps off → 1 → 2 → off, and on CI-V `NOTCH TOGGLE` steps off → NAR →
  MID → WIDE → off
- `EXPERIMENTAL ON | OFF | TOGGLE` and `EXPERIMENTAL?`, for testing: every feature counts as
  supported by the radio profile, also those the profile turns off. It is not saved, so after a
  restart the profile applies again. On the keypad, Bank 9 `0` short says "experimental on" or
  "off", `0` long switches it
- FT-817/818/857/897: `YEEPROM! <addr> <byte> <byte>` writes two bytes of the radio's EEPROM, at
  the address and the one after it, the counterpart of `YEEPROM?`. **Use with caution:** a wrong address or value
  can wipe the radio's memories and calibration. It is refused while transmitting
- FT-817/818/857/897: every Bank 2 and Bank 8 key, Bank 1 `6` and Bank 3 `5` has a console command
  (`NB?`, `AGC?`, `MENU?`, `ROW?`, `RFPOWER?`, `RIT?` …; on the FT-817/818 also `ANT?`; on the FT-857/897 also `NR?`, `NOTCH?`,
  `NRLEVEL?`, `NBLEVEL?`, `BPF?`, `HPF?`, `LPF?`, `MICEQ?`, `IPO?`, `ATT?` and `DBF?`). `BK?`, `KYR?` and,
  on the FT-857/897, `NAR?` read break-in, keyer and FM narrow. `IFSHIFT?` prints whether IF shift is on,
  and `YSETTINGS?` lists more settings read from the radio, e.g. VOX, lock, fast tuning, NB,
  break-in, keyer and IF shift, on the FT-857/897 also PROC, CW speed, the gains and the DSP filter
  widths. `CLAR ON | OFF` is gone, use `RIT ON | OFF`; `CLAR OFFSET` is now `RIT OFFSET`
- `PROC?` says whether the speech processor is on ("processor on") and `PROCLEVEL?` says its level
  ("processor level 50"), on the FT-857/897 (menu 74), the IC-7300, IC-705 and IC-7760 (COMP),
  the FTDX10, the FT-891 and the TS-480 (its processor input level). On the FT-857/897,
  experimental mode can also change them (see below)
- `MICGAIN?` says the mic gain ("mic gain 50") on the IC-7300, IC-705 and IC-7760, the FTDX10,
  FTDX101D/MP and FT-891, the TS-480, the FT-817/818 and the FT-857/897. The FT-817 and
  FT-857/897 have one for each mode, so it says the one of the current mode: SSB, AM, FM, DIG,
  and on the FT-817 also packet. In CW, and in packet on the FT-857/897, it says "not
  available". On the FT-817/818 and FT-857/897, experimental mode can also change it (see below)
- `VOX?` says whether VOX is on ("vox on"), `VOXGAIN?` says its gain ("vox gain 50") and
  `VOXDELAY?` its delay ("vox delay 500 m s"), on the IC-7300, IC-705 and IC-7760, the FTDX10,
  FTDX101D/MP and FT-891, the TS-480, the FT-817/818 (menus 51 and 50) and the FT-857/897 (menus
  88 and 87). On the other radios these commands say "not available"
- FT-817/818/857/897: the console reads the CW menu settings: speed, pitch, delay, weight, side
  tone and key reverse, on the FT-857/897 also QSK, auto mode, paddle and BFO (`CWSPEED?`,
  `CWPITCH?` …, see `HELP CW`). Not yet tested on the FT-817/818
- on the IC-7300, IC-705, IC-7760, FTDX10, FT-891 and TS-480 the console can also change these:
  `PROC ON | OFF | TOGGLE`, `VOX ON | OFF | TOGGLE`, `PROCLEVEL`, `MICGAIN` and
  `VOXGAIN <0..100>` (TS-480 `VOXGAIN <0..9>`), and `VOXDELAY <ms>`, set to the radio's nearest
  step (IC-7300 and IC-705 0–2000 ms, FTDX10, FTDX101D/MP and FT-891 30–3000 ms, TS-480
  0–3000 ms in 150 ms steps). The FTDX101D/MP change all but PROC. Each also takes
  `STEP <+-n>`: a level in percent, the delay in the radio's steps (100 ms on the FT-891).
  `PROCLEVEL` on the TS-480 sets the processor input level and keeps its output level. `HELP`
  lists only the ones the radio has, with its ranges. Not yet tested on these radios
- `AGC?` says the AGC ("agc fast") and `AGC OFF | FAST | MID | SLOW | AUTO` sets it, each set read
  back: on the IC-7300, IC-705 and IC-7760 fast, mid and slow; on the FTDX10, FTDX101D/MP and
  FT-891 all five, and a Yaesu set to auto reads back as auto; on the TS-480 off, fast and slow
  (not in FM); on the KX2 fast and slow. `HELP` lists the radio's own. `GT?`, `GT FAST`,
  `GT SLOW` and `GT OFF` are gone. Not yet tested on these radios
- `PREAMP?` says the preamp and `PREAMP OFF | ON | 1 | 2` sets it; `ATT?` says the attenuator
  ("attenuator 12") and `ATT OFF | ON | <dB>` sets it. Each set is read back. Preamp levels 1 and 2
  on the IC-7300, IC-705, IC-7760, FTDX10 and FTDX101D/MP (AMP1 and AMP2), on and off on the
  FT-891, TS-480 and KX2. Attenuator 20 dB on the IC-7300 and IC-705; 6, 12 and 18 dB on the
  IC-7760, FTDX10 and FTDX101D/MP; 10 dB on the KX2; on and off on the FT-891 and TS-480. The
  raw `PA?`, `PA ON`, `PA OFF` and `PA TOGGLE` are gone. Not yet tested on these radios
- `RFPOWER?` and `RFPOWER <W>` also work on the FTDX10, FTDX101D, FT-891 and TS-480 (5–100 W) and
  the KX2 (0–15 W), each set read back; `HELP` gives the radio's range. Not on the FTDX101MP, whose
  manual and Hamlib disagree on the scale. Not yet tested on these radios
- `BK?` and `BK OFF | ON | TOGGLE` also work on the IC-7300, IC-705, IC-7760 (with `SEMI` and
  `FULL`; `ON` is semi), FTDX10, FTDX101D/MP and FT-891, and `KYR?` and `KYR OFF | ON | TOGGLE` on
  these Yaesus, each set read back. Not yet tested on these radios
- `TONE? | TONE OFF | CTCSS`, `TONEDIR? | TONEDIR NEXT` and `CTCSS? | CTCSS <Hz>` also work on the
  IC-7300, IC-705, IC-7760, FTDX10, FTDX101D/MP and FT-891: CTCSS only, both ways or encode only
  (TX), and the tone read from the radio. `RPT? | RPT SIMPLEX | PLUS | MINUS` sets the repeater
  shift on the IC-705 and these Yaesus (FM). Each set is read back. Not yet tested on these radios
- `NRLEVEL` (1–15) and `NBLEVEL` (0–10), each `?`, a level or `STEP <+-n>`, also work on the
  FTDX10, FTDX101D/MP and FT-891, in the radio's own steps, read back. On the FTDX10 they said
  "not available" before. Not yet tested on these radios
- `CWSPEED`, `CWPITCH` and `CWDELAY` (`?`, a value, or `STEP <+-n>`) also work on the CAT radios
  where the sources agree: the speed on the FTDX10, FTDX101D/MP, FT-891 (4–60 WPM), TS-480 (10–60)
  and KX2 (8–50); the pitch on the IC-7300, IC-705, IC-7760 (300–900 Hz), these Yaesus
  (300–1050 Hz) and the TS-480 (400–1000 Hz in 50 Hz steps); the delay on the FTDX10 and FT-891
  (30–3000 ms) and TS-480 (0–1000 ms, `CWDELAY FULL` or 0 for full break-in). Each set is read
  back. Not yet tested on these radios
- IC-7760: the APF (audio peak filter), `APF` with `?`, `OFF`, `WIDE`, `MID`, `NARROW` or `TOGGLE`
  (the next); on the keypad Bank 7 `6`, a hold goes to the next. Said as digits, as the notch: 1
  narrow, 2 mid, 3 wide. Not yet tested on a radio
- IC-7300, IC-705, IC-7760, IC-7100 and IC-7110: the CW break-in delay in dots, as the radio's
  menu has it, 2.0–13.0: `CWDELAY 4.5`, on the keypad Bank 7 `9` (`4*5`), `B` and `C` step it by
  0.1. Not yet tested on a radio
- new receive filter commands, each with `?`, a value and `STEP <+-n>`, each set read back.
  `WIDTH` sets the filter width in Hz of the current mode, to the radio's nearest width: on the
  IC-7300, IC-705 and IC-7760 the width of the current filter, on the FTDX10 and FTDX101D/MP the
  DSP width (`WIDTH NORMAL` for the radio's default). On the FTDX10, FTDX101D/MP and FT-891 also:
  `NAR` (narrow), `IFSHIFT` (±1200 Hz), `NOTCHFREQ` (the manual notch, 10–3200 Hz), `CONTOUR` and
  `CONTOURFREQ`, `APF` and `APFFREQ` (±250 Hz), and the low and high cut of the current mode, `HPF`
  and `LPF` with `OFF`, and their slopes `HPFSLOPE` and `LPFSLOPE` (6 or 18 dB/oct), which are
  radio menu settings. On the TS-480 `HPF` and `LPF` set its slope tune in SSB, FM and AM. On the
  FT-857/897 `HPF`, `LPF` and `NAR?` work as before. `HELP` lists what the radio has. Not yet
  tested on these radios
- FTDX10 and FTDX101D/MP: `NOTCH ON | OFF` now sends the notch command as the CAT manual has it
  and reads it back; the FT-891 has `NOTCH` too (and Bank 2 `3`)
- `CWSPEED` also works on the IC-7300, IC-705, IC-7760, IC-7100 and IC-7110 (6–48 WPM), on the keypad
  Bank 7 `1`. Not yet tested on a radio
- FTDX10, FTDX101D/MP and FT-891: the TX monitor, `MONITOR` and `MONLEVEL` (0–100), on the keypad
  Bank 4 `3`. Not yet tested on a radio
- FT-891: noise reduction and noise blanker on and off (`NR`, `NB`, Bank 2 `1` and `2`); before, only
  their levels. FT-891 and FTDX101D/MP: RX or TX (`RXTX?`, Bank 1 `1`). Not yet tested on a radio
- TS-480: auto notch (`ANOTCH`, Bank 2 `3`), the radio's beat canceller: off, BC1 or BC2 (`ANOTCH 1`,
  `ANOTCH 2`). Not yet tested on a radio
- new `PANELLOCK` (`?`, `OFF`, `ON`, `TOGGLE`): locks the radio's keys and controls too, not only the
  dial, on the IC-7300, IC-705, IC-7760, IC-7100, IC-7110 and TS-2000. On the keypad Bank 1 `3`: a
  double press says it, a short press then hold switches it. Not yet tested on a radio
- `KNOB`, what the radio's RF/SQL knob does, also works on the IC-7300, IC-7760, IC-7100 and IC-7110
  (`AUTO`, `SQL`, `RFSQL`) and on the FTDX10, FTDX101D/MP and FT-891 (`RFGAIN`, `SQL`). On the keypad
  Bank 2 `9`: a double press says it, a short press then hold goes to the next choice. Not yet tested
  on these radios. On the FT-817/818 and FT-857/897 it moved from Bank 2 `7` to `9` too
- `SIDETONE`, the CW sidetone volume, now also works on the IC-7300, IC-705, IC-7100, IC-7110,
  IC-7760 (0–100 %), FTDX10, FTDX101D/MP and FT-891 (0–100, their monitor level), TS-480 and TS-2000
  (0 off, 1–9) and KX2 (0–60, in CW only). On the keypad Bank 7 `3`: a short press says it, a long
  press opens the entry, `B`/`C` step it. Not yet tested on these radios
- IC-7300, IC-705, IC-7760, IC-7100 and IC-7110: the receive audio low and high cut of the current
  mode, `HPF` (100–2000 Hz) and `LPF` (500–2400 Hz), in 100 Hz steps, `OFF` too; on the IC-7100 in
  SSB, AM and FM only. Console only: Bank 2 `4` and `6` stay PBT. Not yet tested on these radios
- TS-480 and TS-2000: the filter width in CW (50–2000 Hz) and FSK (250–1500 Hz), `WIDTH`, on the keypad
  Bank 2 `5`. Not yet tested on a radio
- TS-2000: the manual notch, on the radio the manual beat cancel: `NOTCH` and `NOTCHFREQ`
  (200–3350 Hz), on the keypad Bank 2 `3` double press, then `B`/`C` move it. New `BEATCANCEL`
  (`?`, `OFF`, `ON`, `TOGGLE`) is the radio's auto beat cancel; the radio runs one of the two at a
  time. Not yet tested on a radio
- new `RFGAIN` (`?`, `<0..100>`, `STEP <+-n>`): the RF gain in percent on the IC-7300, IC-705,
  IC-7760, FTDX10, FTDX101D/MP, FT-891, TS-480 and KX2. Not yet tested on these radios

### Radio profiles

- the radio profiles are built into the firmware: no SD card or SD card reader is needed, and a
  firmware update brings every profile up to date. The profile numbers are those of the SD card's
  `slots.ini`: 1 IC-7300, 2 IC-706, 3 IC-7300 RS-232, 4 IC-706 RS-232, 5 G106, 6 KX2, 7 TS-480,
  8 FT-817, 9 FT-857, 10 FT-897, 11 FTDX10, 12 FTDX101D, 13 FTDX101MP, 14 FT-818, 15 FT-891,
  17 IC-705, 18 IC-7760
- new profile 19: Kenwood TS-2000 on RS-232 (9600 baud; menu 56 offers 4800 to 57600). Built
  from the TS-2000's PC control command table and Hamlib `ts2000.c`: as the TS-480, with the
  S-meter on its 0..30 scale (S9 at 15), SWR read with `RM1;RM;` (the TS-2000 answers `RM` with
  the selected meter only, so the radio's meter switches to SWR), `RFGAIN` on `RG` 000..255, the
  low and high cut on its own steps (high cut 1400..5000 Hz), NR off, NR1, NR2, AGC off, fast, mid
  and slow, and auto notch.
  Not yet tested on a radio
- TS-480 and TS-2000: VFO A and B, split and TX frequency (Bank 3), RIT and its offset (Bank 5), the
  antenna tuner and the TX monitor with its level (Bank 4), the dial lock and RX or TX (Bank 1), and
  the NR and NB levels (Bank 2); the same from the console. Not yet tested on a radio
- TS-2000: tone squelch over CAT, the first Kenwood with it. `TONE` CTCSS both ways is `CT1`,
  encode only `TO1`; `CTCSS` writes the tone to `TN` and `CN` alike, from the TS-2000's 38 EIA
  tones (67.0 to 250.3 Hz, no 69.3; Bank 6 `B`/`C` skip the tones it lacks); `TONE DCS` switches
  DCS on (`DQ1`) and `DCS <code>` sets its code (`QC`; Bank 6 `4`, `2` short then hold).
  `RPT` sets the shift with `OS` (0 simplex, 1 plus, 2 minus). Bank 6 works as on the FTDX10. Not yet tested on a radio
- TS-480: tone squelch over CAT too, with the same commands. Its tone numbers start at 00 and it has
  42 tones (67.0 to 254.1 Hz, with 69.3, 206.5, 229.1 and 254.1), as its instruction manual's
  tables and Hamlib's `kenwood42_ctcss_list` give them; its PC command reference has `TN` 00..42
  (42 = 1750 Hz) and `CN` 00..41. FM only, on 29 and 51-54 MHz. No DCS and no `OS`, so `RPT` says
  "not available". Untested: no tester with a TS-480 yet, and no second implementation (Hamlib
  has none) to compare with
- new profile 25: Icom IC-7100 on the CI-V jack (address 88h, 9600 baud; the radio's CI-V baud
  rate is Auto by default). Built from the CI-V table in the IC-7100 Advanced Instructions,
  chapter 20, and Hamlib: as the IC-7300, with the attenuator at 12 dB (`11 12`), `TRANSCEIVE`
  at menu item 0095 and `VOXDELAY` at 0165, and the repeater shift on 144 and 430 MHz. The
  IC-7100 has no RIT (`21`), no `25`/`26` and no `1C 03`, so `RIT`, `VFOA?`/`VFOB?`, `VFO A | B`,
  `VFOA MODE` and `TXFREQ?` say "not available"; `BSTACK` too until its band codes are checked.
  Not yet tested on a radio. A USB profile follows
- new profile 27: Icom IC-7110 on the CI-V jack ([REMOTE] on the RF unit; address BAh, 9600 baud,
  the radio's CI-V baud rate Auto by default). Built from the IC-7110 CI-V Reference Guide
  (Icom, December 2026): as the IC-705, with `TRANSCEIVE` at menu item 0136 and `VOXDELAY` at
  0425. The attenuator is 20 dB on HF, 50 and 70 MHz; the 10 dB step on 144 and 430 MHz is not
  offered yet. `BSTACK` says "not available" until its band codes are checked. Not yet tested on
  a radio. A USB profile follows
- the baud rate can be set on every radio, not only on CI-V radios. Bank 8 `2` short says it
  ("baud 4 8 0 0"), `2` long picks one, Bank 8 `B` and `C` step up and down through the rates
  the radio offers (FT-817/818/857/897: 4800, 9600, 38400; FTDX10, FTDX101 and FT-891: 4800 to
  38400; TS-480: 4800 to 115200; KX2: 4800 to 38400). Before, `2` short and long stepped up and
  down. Console `BAUD <rate>` refuses other rates and lists them. The choice is kept for each
  profile, and `PROFILE?` lists the rates
- KX2, FTDX10 and FTDX101D/MP start at 4800 baud, the radio's factory setting (was 38400)
- Bank 9 `A` double press resets the profile: its baud rate and CI-V address go back to the
  defaults, and HamTRC says "profile reset". Console `PROFILE RESET`, and `PROFILE RESET ALL`
  for every profile
- the six Icom profiles HamTRC offered when the SD card did not load are gone, and with them
  Bank 9 `1`–`9` picking a profile directly; on Bank 9, `2` and `3` beep

### Radios

- Icom: `LOCK`, `FILSHAPE`, the notch width (`NOTCH NAR | MID | WIDE`) and `MONITOR` now use the
  commands in Icom's CI-V table. Before, on the IC-7300 they changed the beep level limit, the
  confirmation beep, the band edge beep and the transmit frequency monitor instead, and read those
  back as if they worked. If you used them, check these four settings in the radio's menu
- IC-705 and IC-7760: `TRANSCEIVE` sent the IC-7300's menu address, which is a different item on
  these radios. The IC-705 now uses its own (0131); on the IC-7760 it says "not available"
- IC-7760: `VOXDELAY` wrote menu item 0182, which the IC-7760 CI-V guide lists as the Internet
  access line setting. It now uses the guide's VOX delay item (0365). If you used `VOXDELAY` on an
  IC-7760, check the Internet access line in the radio's menu. Not yet tested on a radio
- each Icom gets only the commands its CI-V guide and Hamlib agree on, and a command the radio
  lacks says "not available" at once instead of waiting for a timeout. The IC-705 now has
  everything the IC-7300 has: RF power (up to 10 W), NR and NB levels, the manual notch and its
  width, twin PBT, filter type, lock, monitor, the external tuner (AH-705), band stack, VFO A/B,
  split and RIT. The IC-706 reads frequency, mode and the S-meter, no longer power and SWR
- console commands the radio profile cannot do say "not available" (they printed "no reply")
- FTDX101D/MP: `LOCK ON | OFF` sends LK7 and LK4 as these radios expect (main and sub dial
  together), and a read of 4 counts as unlocked. Before, LK1 and LK0 locked or unlocked the main
  dial only and a read of 4 counted as locked
- FTDX101D/MP and FT-891: the mode is read and set with `MD0`, as on the FTDX10
- FTDX101D/MP and FT-891: RX/TX, TX frequency and VFO mode say "not available"; their commands are
  confirmed only on the FTDX10
- TS-480: SWR is read with `RM;` (it sent `RM1;`, which selects a meter and gets no answer). RTTY-R
  is mode 9 (it sent 8, which is no mode on the TS-480), and DIGI, which the TS-480 does not have,
  is gone
- the raw ASCII commands (`FB`, `FR`, `FT`, `RX`, `TX`, `AK?`, `SWT`, `SWH`, `IF?`, `ID?`, `OM?`)
  work only on Kenwood, Elecraft and Yaesu ASCII radios; elsewhere they say "not available"
  instead of sending bytes the radio reads as other commands. `FB <kHz>` sends 9 digits on Yaesu
  ASCII radios (it sent 11)
- FT-817/818/857/897: the frequency is polled in the background again. When the radio is off or
  disconnected, polling slows down so the keypad stays responsive
- FT-817/818/857/897: fixed the S-meter always reading S0
- FT-857/897: fixed the dial lock turning on when HamTRC starts with the radio already on
- FT-817/818/857/897: `LOCK?` (Bank 1 `3`) reads the lock from the radio, also a lock set on its front
  panel, and `3` long toggles from that state. Before, HamTRC said the lock it last set itself, or
  "error" if it had not set one yet. VFO A/B switching and reading the other VFO say "lock on"
  when the radio is locked
- FT-817/818/857/897: RTTY and RTTY-R beep in mode select and are not listed by `MODE LIST`, since
  these radios have no such mode. Before, RTTY-R switched the radio to FM and RTTY sent WFM
- FT-817/818/857/897: packet and FM broadcast modes are said as "packet" and "wfm". Before,
  packet was said as "digi" or not read, and WFM said "no reply". `MODE PKT` sets packet (it
  set DIG); HamTRC does not set WFM
- FT-817: Bank 3 `1` long toggles VFO A/B and `2` long copies the active VFO to the other (A=B)
- FT-817/818/857/897, experimental: Bank 8 `8` long and `7` long set the menu item and the soft
  key (function) row the radio's menu opens at: type the number, then `D`. The console commands
  are `MENU <n>` and `ROW <n>`. They work only with experimental mode on, otherwise they say
  "experimental". A number the radio does not offer says "error": on the FT-857/897 menu 1–88 (1–91
  with menu 1 EXT MENU on) and rows 1–17, on the FT-817/818 menu 1–52 (1–57 with menu 52 EXTEND
  on) and rows 1–12. Keep the radio's menu closed meanwhile, since the radio saves its own values
  when the menu is exited
- FT-817/818/857/897, experimental: AGC, the Bank 2 DSP keys, the RF power, the mic gain, the
  speech processor, the TX equalizer, VOX, break-in, the keyer and the FT-817/818 antenna jack can
  be changed, not just read
  - AGC: Bank 2 `A` long asks for it: `0` picks off, `1` auto, `2` fast, `3` slow, each saying
    its value, then `D` (console: `AGC AUTO | FAST | SLOW | OFF`)
  - `1`, `2`, `3` and `6` long switch noise reduction, the noise blanker, the notch and the DSP
    bandpass filter on and off (console: `NR`, `NB`, `NOTCH`, `DBF ON | OFF | TOGGLE`)
  - `4` long and double step the noise reduction level (menu 49) up and down by 1, `5` the noise
    blanker level (menu 63) by 10, `7` the low cut (menu 46) by 60 Hz and `8` the high cut
    (menu 47) by one of its steps (about 160 Hz)
  - the console sets them with `NRLEVEL <1..16>`, `NBLEVEL <0..100>`, `HPF <100..1000>` and
    `LPF <1000..6000>` (in Hz, set to the radio's nearest step, e.g. `HPF 300` gives 280 Hz), or
    steps them with `NRLEVEL`, `NBLEVEL`, `HPF` or `LPF STEP <+-n>`. A value outside these
    ranges is refused and nothing is sent
  - console only: `BPF 60 | 120 | 240` sets the DSP bandpass width (menu 45, in Hz), `BPF STEP
    <+-n>` moves it by whole widths (`BPF STEP 1` = one wider); `BPF?` says it ("b p f 240 hertz")
  - on the FT-817/818, Bank 2 `2` long switches the noise blanker
  - RF power: on the FT-857/897, Bank 1 `6` long asks for the watts of the current band (menu 75:
    HF and 6 m 5–100, VHF 5–50, UHF 2–20); type them, then `D` (console: `RFPOWER <W>`). A value
    the band does not offer says "error" and nothing is sent
  - on the FT-817/818, Bank 1 `6` long asks for the power level: `1`, `2` and `3` pick L1, L2 and
    L3, `4` picks High, each saying its level, then `D` (console: `RFPOWER HIGH | L3 | L2 | L1`)
  - console only: `MICGAIN <0..100>` sets the mic gain of the current mode, the same one
    `MICGAIN?` says; `MICGAIN STEP <+-n>` steps it. On the FT-857/897 also `PROC ON | OFF |
    TOGGLE`, `PROCLEVEL <0..100>` and `PROCLEVEL STEP <+-n>` for the speech processor (menu 74),
    and `MICEQ OFF | LPF | HPF | BOTH` for the TX equalizer (menu 48)
  - console only: `VOX`, `BK` (break-in) and `KYR` (keyer) `ON | OFF | TOGGLE`, `VOXGAIN <1..100>`
    and `VOXDELAY <ms>` (FT-857/897 menus 88 and 87, 100–3000 ms; FT-817/818 menus 51 and 50,
    100–2500 ms; set to the nearest 100 ms), each also with `STEP <+-n>`. On the FT-817/818,
    `ANT FRONT | REAR | TOGGLE` sets the antenna jack (menu 07) of the current band
  - console only: the CW menu settings, e.g. `CWSPEED 20`, `CWDELAY FULL`, `KEYREV ON`
  - HamTRC writes these settings to the radio's memory and the radio follows at once. They say
    "error" while transmitting, and work only with experimental mode on, otherwise they say
    "experimental"
- FT-817/818/857/897: the SWR reading no longer sends the radio a command that writes to its
  internal memory, and `ALC?` no longer answers with a fixed memory value
- FT-817/818/857/897: `PO?` and `SWR?` (Bank 1 `4` and `8`) work while transmitting. Power is said in
  meter bars from 0 to 15, SWR as a value from 1.0 to 10, with "high" when the radio flags a high
  SWR ("swr high 3.7"). In receive they say "power tx only" and "swr tx only". `ALC?` and `MOD?` (modulation)
  print 0–15
- FT-817/818/857/897: split status is read from the radio, also after split was changed on the
  radio's front panel. Before, it was remembered from HamTRC's own split commands, or read with the
  on/off meaning reversed, and the FT-857/897 often said it could not tell
- FT-857/897: Bank 3 `0` works like on the other radios: short says the split state, long toggles
  it and a double press says the TX frequency. It used to set split off, on, or on and then off,
  and the `SPLIT CAL` console command is gone
- FT-817/818/857/897: Bank 2 reads the radio's settings, also those changed on the radio: noise
  blanker (`2`) and AGC (`A`, "a g c auto"). The FT-857/897 also reads DSP noise
  reduction (`1`), auto notch (`3`), the NR level (`4`, "noise reduction level 8"), the NB level
  (`5`), the DSP bandpass filter (`6`), the low cut and high cut (`7` and `8`), the TX equalizer
  (`9`) and the preamplifier and attenuator (`B`, double press for the attenuator; the
  preamplifier is on when IPO is off); the FT-817 has no DSP, so these say "not available".
  With experimental mode off, HamTRC only reads these settings
- FT-817/818/857/897: CTCSS and DCS can be set to encode only: the tone is sent, but the squelch
  does not wait for it. Bank 6 `5` short says "tone tx" for encode only or "tone both"; `5` long
  switches between them. The FT-817/818 has no DCS encode only. Decode only is not offered: the
  FT-897 accepts it over CAT but its squelch stays open
- FT-817/818/857/897: Bank 6 `2` short says the tone type ("tone ctcss", "tone dcs", "tone off").
  The FT-857/897 reads it from the radio, except on a memory channel, where it says "not
  available". The FT-817/818 says what HamTRC last set on the current band. Tone off has
  moved to `2` double press, DCS to `2` short press then hold; `2` long is still CTCSS. Switching
  between CTCSS and DCS keeps encode only, and so does switching the tone off and
  on again, also after HamTRC restarts and on the CAT radios. Console: `TONE? | OFF | CTCSS | DCS`,
  `TONEDIR? | NEXT`
- FT-857/897: with split tone (menu 79) the radio can send one tone type and wait for the other.
  Bank 6 `2` short then says the received type first ("tone ctcss rx dcs tx") and `5` short says
  "tone split". `6` says whether split tone is on for the current band ("split tone on"); the
  radio keeps it per band. HamTRC only reads it. Console: `SPLITTONE?`
- FT-817/818: Bank 2 `0` says which antenna jack the current band uses (menu 07), "antenna front"
  or "antenna rear". The console command is `ANT?`
- FT-817/818/857/897: Bank 8 `8` says the menu item the radio's menu was last left on ("menu 7 6"),
  `7` the soft key or function row
- FT-817/818/857/897: Bank 1 `6` says the TX power: on the FT-857/897 the menu 75 power of the
  current band ("power 10 watts"), on the FT-817/818 the power level ("power l two", "power
  high"); the console `RFPOWER?` also shows its watts on an external supply
- FT-817/818/857/897: Bank 3 `5` short says whether RIT is on ("rit on"), long toggles it, also
  after RIT was switched with the radio's CLAR key. Before, the key switched RIT on or off
  without knowing the state. If RIT is on, asking switches it off and straight back on; on the
  FT-857/897 the knob then tunes RIT even if it was tuning IF shift.
  On the FT-817/818 this replaces VFO B mode: for VFO B's mode, switch with Bank 3 `1`
  long and use Bank 1 `9`
- FT-857/897: the Bank 3 VFO keys read which VFO is active from the radio, also after A/B was
  pressed on its front panel, so "vfo a" and "vfo b" are always right. Before, HamTRC assumed VFO
  A at start and needed Bank 3 `4` (sync) after a front panel change; that key is now unassigned
- FT-817/818/857/897: `RXTX?` reads the radio's PTT state. Before, it read part of the power meter
  and could report receive while transmitting. On the FT-817 Bank 1 `1` says it too, instead of
  "transceiver not available"
- FT-817/818: VFO A mode (Bank 3 `3`) and the console commands `VFOA?`, `VFOB?`, `VFOA MODE` and
  `VFOB MODE` switch back to the VFO you were on. Before, they left the radio on the VFO they
  read or set, and `VFOA?` and `VFOB?` could time out
- TS-480: `NR 0`, `NR 1` and `NR 2` set the NR level, and the Bank 2 `1` key and `NR?` say it
  ("noise reduction two") instead of only on or off
- NR, NB and notch keys say so when the radio rejects the change or does not answer; this was silent
- the NR, NB and notch toggles (Bank 2 `1`–`3` long, `NR TOGGLE`, `NB TOGGLE`, `NOTCH TOGGLE`) start from the
  radio's state, also after it was changed on the radio. Before, they started from the state
  HamTRC last read or set, so after a change on the radio a toggle could leave it as it was
- FTDX10: frequency entry and 500 Hz rounding announce the new frequency once and report a write
  the radio rejects. Bank 2 `8` and `9` say "not available" like the other hidden keys
- FTDX10: setting the current VFO's mode says it once (it was said twice), and a failed VFO A/B
  mode set says "error" or "timeout" instead of the mode name
- Bank 6 on radios other than the FT-8x7 family is empty: its keys beep like any unassigned key
  (they said "BANK6 reserved")

### Yaesu FT-847 (new, tested on one radio)

- new built-in profile 16 with its own protocol `YAESU_FT847` (baud 4800, 9600 or 57600, like
  the radio's menu 37). The FT-847 shares the
  5-byte CAT frame of the FT-817/857/897 but not all of its commands (`0x80` is CAT OFF, not
  lock off), so no FT-8x7 code runs for it
- frequency and mode read and set, S-meter (5-bit, 0..31 dots), RX/TX status. HamTRC sends CAT ON
  before the first command and again after the radio did not answer, e.g. after it was switched
  off and on
- while an FT-847 profile is active, only FT-847 CAT frames reach the radio; any other write (e.g.
  a console command for another radio) is dropped and reported, because its bytes could be read
  as an FT-847 command such as PTT ON
- console commands for testing: `F847?`, `F847CAT ON | OFF`, `F847GAP`, `F847RX?`, `F847TX?`,
  `F847MODE?`, `F847TRACE`, `F847RAW`, `F847RAW1?`, `F847RAW5?`; see
  `docs/radios/yaesu-ft-847.md`. Host tests in `tests/ft847`
- tested on Richard's FT-847 (serial 8H09.., June 1998), every console command: frequency and
  mode read and set, RX/TX status, S-meter, PO meter, narrow (AM-N, CW-N), CAT OFF/ON, CAT ON
  after a power cycle, FM guard. Not yet: keypad, S-meter against a real signal
- FM is not supported: in FM this FT-847 goes into transmit on every frequency/mode read. HamTRC
  never selects FM; if the radio is switched to FM on its front panel, HamTRC sends PTT OFF at
  once, says "FM not available" and stops polling until a query finds another mode. Details and
  the tests in `docs/radios/yaesu-ft-847.md`. Console `F847POLL OFF | ON` pauses the poll
- `PO?` and Bank 1 `4` say the PO/ALC meter (0..31) while transmitting, "power tx only" in receive
- `NAR? | ON | OFF | TOGGLE` switch the narrow filter in CW, CW-R and AM, like the radio's NAR
  key ("cw n"); no key yet
- not yet: PTT, satellite mode, repeater shift, CTCSS and DCS

### QRP Labs QMX over USB (new, experimental)

- new built-in profile 21 for the QRP Labs QMX on the controller's native USB socket. Not yet
  tested on a radio. Details in `docs/radios/qrp-labs-qmx.md`

### Icom IC-705 and Xiegu X6100 over USB (new, experimental)

- new built-in profile 22 for the Xiegu X6100 on its DEV USB port, and profile 23 for the
  IC-705 on its own USB port, both on the controller's native USB socket. Not yet tested on a
  radio. Details in `docs/radios/xiegu-x6100.md` and `docs/radios/icom-ic-705-usb.md`
- the IC-705 on USB does everything the IC-705 on the CI-V jack (profile 17) does
- the X6100 gets frequency, mode, S-meter, SWR, RF power, NR, NB, AGC (with off), preamp,
  lock, tuner, VFO A and B, RIT, processor, mic gain and VOX. The rest says "not available":
  the X6100 lacks it, or its CI-V table gives no scale or another format
- mode select offers the X6100 only its own modes: LSB, USB, AM, CW, FM and CW-R
- HamTRC keeps DTR and RTS off on both, so neither radio can be keyed by them
- `CIVRAW` also answers on the second USB socket while a CI-V radio is on USB, and now shows a
  radio that answers from another CI-V address
- choosing another USB profile restarts the controller also when both speak CI-V, and a new
  baud on a USB profile restarts it too

### NanoVNA over USB (new, experimental)

- new built-in profile 70 for a NanoVNA on the controller's native USB socket: it measures the SWR
  of an antenna over a band and says the best and worst match. Tested with a NanoVNA-F V2. Details
  in `docs/radios/nanovna.md`

### Firmware updates

- **from this version on, connect the computer to the ESP32-S3 board's UART socket** (the one with
  the USB-serial chip, marked "PC" on the Mini), for the online update and for the console
  (115200 baud). The native USB socket ("TRX") no longer answers the updater or the console; it
  is reserved for USB radios in a later version. This also ends the console freeze with a computer
  on the native socket and no terminal open
- every push builds the firmware as a factory image with a manifest for the online updater;
  version tags attach them to a GitHub release
- the spoken words are a separate voice pack, installed by the online update; without it the
  controller says "voice pack missing"

### For testers: serial trace

- a keypad `CMD` line names the key and gesture, e.g. `CMD BANK3 2 LONG -> A=B`, also where it used
  a placeholder (`BANK3 FT857 -> SPLIT ON` is now `BANK3 0 LONG -> SPLIT ON`)
- a rejected key names the mode it was pressed in: `FREQ A -> unassigned`,
  `MODE SELECT 0 -> unassigned`, `BANK3 5 LONG -> unassigned`

### For developers

- the console is `Serial` on UART0 only; build with `CDCOnBoot=default` (Arduino IDE: USB CDC On
  Boot Disabled). `CDCOnBoot=cdc` stops the build with a message
- building needs the ESP32 Arduino core 3.x or newer; an older core stops with a message saying so
- keypad handling is one state machine (`firmware/keypad_input.{h,cpp}`) with a keymap per bank
  and radio (`firmware/keypad_keymap.cpp`); host unit tests in `tests/keypad` run in CI
- the radio profiles are one table, `kProfiles` in `firmware/radio_profile_table.cpp`, checked
  at build time and by host unit tests in `tests/profiles`; a new radio is one entry. The SD
  card loader and its ini files are gone. The host unit tests build as C++20
- the FT-8x7 CAT fields and EEPROM map (`firmware/ft8x7_*`) are plain C++ with host unit tests in
  `tests/ft8x7`; the on/off settings each model keeps in its EEPROM are one table per model
- `generate_voices.py`, `say.py` and `setup_venv.ps1` default to `en_US-lessac-medium` with both
  noise scales at 0, so regenerating the clips gives identical files
- `voice_data.h` is replaced by `voices.bin` (`build_voice_pack.py`), flashed to the `voices`
  partition at `0x810000`

## V3.5.8 FTDX10 and Keypad Refinement

The repository is now aligned to the local `V3.5.8` firmware state.

Main points:

- synced the current local V3.5.8 firmware sources into `firmware/`
- renamed the main sketch entry to `TalkingRemoteControllerLX1WJ_V3_5_8.ino`
- updated `firmware_version.h` with `HAMTRC_FIRMWARE_VERSION` set to `V3.5.8`
- refreshed the FTDX10 / FTDX101D / FTDX101MP CAT command notes and keypad target layout
- updated Yaesu CAT handling, radio preferences, monitoring, speech, console, and keypad code from the local build
- added Bank 8 keypad setup for CI-V profile connection overrides: CI-V address on `T1` and baud rate on `T2`
- added the current V3.5.8 German operation guide and Jan's FT-897D testing note under `docs/`

## V3.5.7 Firmware and Online Update Prep

The repository is now aligned to the local `V3.5.7` firmware state.

Main points:

- synced the current local firmware sources into `firmware/`
- renamed the main sketch entry to `TalkingRemoteControllerLX1WJ_V3_5_7.ino`
- added `firmware_version.h` with `HAMTRC_FIRMWARE_VERSION` set to `V3.5.7`
- added the HAMTRC service response for online updater port detection via `HAMTRC?`
- added the `HAMTRC_BOOTLOADER` service command for controlled updater handoff
- refreshed SD card profiles, including the IC-7760 profile
- added the current V3.5.7 German operation guide under `docs/`

## V3.5.5 Voice and FTDX10 Test Refresh

The repository is now aligned to the local `V3.5.5` firmware state.

Main points:

- synced the current local firmware sources into `firmware/`
- refreshed generated `voice_data.h` and the matching `voice_assets` clips
- added the current FTDX10 planning and regression notes from the local project folder
- renamed the main sketch entry to `TalkingRemoteControllerLX1WJ_V3_5_5.ino`

## V3.5.4 FTDX10 Family Test Update

The repository is now aligned to the local `V3.5.4` firmware state.

Main points:

- synced the newer FTDX10 family firmware files and profiles into the repository
- documented the first practical FTDX10 / FTDX101D / FTDX101MP keypad block for assisted testing
- added VFO mode, IF, ID, AGC, power-state, and preamp details to the published FTDX10 family notes
- tightened the user-facing documentation so it stays short and practical
- separated user help from specialist notes more clearly

## V3.5.1 FT8x7 Reliability Update

This repository now tracks the local `V3.5.1` firmware build and its matching radio documentation.

Main points:

- fixed FT8x7 VFO A/B selection so FT-817 family VFO operations no longer fail silently
- corrected FT8x7 split-status decoding to use the proper TX-status bit instead of the former ALC bit mix-up
- disabled the unsafe pseudo memory-write path that could unintentionally switch CTCSS/DCS settings on FT8x7 radios
- changed FT8x7 keypad write flows so frequency and mode writes are verified more carefully and rejected while the radio is in TX
- added clearer FT8x7 lock-state caching, poll suppression, and serial trace handling for more reliable keypad interaction
- updated `ft817.ini`, `ft818.ini`, `ft857.ini`, and `ft897.ini` with the current FT8x7 capability and Bank 6 defaults
- added SD profile boot-status reporting in the main firmware startup path
- refreshed FT8x7 radio pages and the support matrix so the published per-radio descriptions match the current code

## V3.5 Transition

- moved from the older single-sketch public state to the modular `V3.5` firmware structure
- introduced the parallel short name `HamTRC-LX1WJ`
- added SD card based profile handling and modular protocol code

# Kenwood TS-2000 (profile 19)

Status: **built from the documentation, not yet tested on a radio.** First tester: Łukasz, SQ2LSP
(TS-2000 with the VS-3 voice module).

## Sources

- TS-2000 instruction manual, appendix "PC control command tables" (Kenwood).
- Hamlib `rigs/kenwood/ts2000.c` (S-meter and SWR calibration, slope tune tables, levels).
- HamPod Kenwood Reader v1.04 / v2.04B16 manual (K6DQ): 9600 baud, which keys it offered.

## Connection

- RS-232 on the radio's COM connector, 9600 baud by default. Menu 56 sets the rate: 4800, 9600,
  19200, 38400 or 57600. Pick the same in HamTRC (Bank 8 `2`).
- 8 data bits, no parity, 1 stop bit, as on the TS-480.
- **Handshake:** Hamlib opens the TS-2000 with RTS/CTS hardware handshake (the TS-480 without).
  The Mini-HamTRC's MAX3232 module has only RXD, TXD and GND. If the radio does not answer,
  bridge RTS and CTS (pins 7 and 8) in the plug at the radio end, so that the radio sees its own
  RTS as CTS. Test point 1 below.
- Cable: to be confirmed on the radio. The HamPod used a straight cable with two female ends.

## Keys on the TS-2000

Every key that does something on the TS-2000, bank by bank, as a plain list for a screen reader;
the other radios are left out. It follows [the keypad map](../keypad-map.md), which has all
radios side by side. Keys not listed beep or say "not available".

Press: short asks, long changes, double press (two quick presses) for a third function, "short,
then hold" is a short press followed at once by a long one. `D` confirms, `#` cancels. `*` short
says the bank; `*` long, then a digit, goes to that bank. `D` long: help mode, each key says what it
would do. After a key with a setting, `A` says it, `B` and `C` step it up and down.

### Bank 1 – Status

- `0` short: frequency. Long: frequency entry (MHz, `*` the decimal point, then `D`). Double:
  round to 500 Hz.
- `1` short: receive or transmit.
- `2` short: transmit frequency.
- `3` short: lock. Long: lock on/off. Double: panel lock (Lock All). Short, then hold: panel lock
  on/off.
- `4` short: output power.
- `6` short: RF power setting. Long: RF power entry in watts, 5 to 100 (AM 25).
- `7` short: S-meter.
- `8` short: SWR, while transmitting.
- `9` short: mode. Long: mode select: `1` LSB, `2` USB, `3` CW, `4` AM, `5` FM, `7` FSK, `8` CW-R,
  `9` FSK-R, then `D`.

### Bank 2 – Receiver

- `1` short: noise reduction. Long: off, NR1, NR2, off. Double: NR level. Short, then hold: NR
  level entry.
- `2` short: noise blanker. Long: on/off. Double: NB level. Short, then hold: NB level entry.
- `3` short: auto notch. Long: auto notch on/off. Double: manual notch, its frequency on `A`, `B`,
  `C`. Short, then hold: manual notch on/off.
- `4` short: low cut. Long: low cut entry.
- `5` short: filter width in CW and FSK. Long: filter width entry.
- `6` short: high cut. Long: high cut entry.
- `7` short: AGC. Long: AGC select: `0` off, `2` fast, `3` slow, `4` mid, then `D`. Double: RF gain.
  Short, then hold: RF gain entry, in percent.
- `8` short: preamp. Long: preamp on/off.
- `9` short: attenuator. Long: attenuator on/off.

### Bank 3 – VFO and split

- `0` short: split. Long: split on/off. Double: transmit frequency.
- `1` short: VFO A frequency. Long: select VFO A. Double: VFO A frequency entry.
- `2` short: VFO B frequency. Long: select VFO B. Double: VFO B frequency entry.
- `6` short: receive or transmit.

### Bank 4 – Phone transmit

- `0` short: tuner. Long: tuner on/off. Double: tune (the radio transmits briefly).
- `1` short: speech processor. Long: on/off. Double: processor level. Short, then hold: level entry.
- `2` short: VOX. Long: on/off. Double: VOX gain. Short, then hold: VOX gain entry.
- `3` short: monitor. Long: on/off. Double: monitor level. Short, then hold: level entry.
- `7` short: mic gain. Long: mic gain entry.
- `8` short: RF power setting. Long: RF power entry.
- `9` short: VOX delay. Long: VOX delay entry.

### Bank 5 – RIT

- `0` short: RIT on/off and offset. Long: RIT on/off. Double: offset to 0.
- `1` short / long: offset down 10 Hz / 100 Hz.
- `2` short / long: offset up 10 Hz / 100 Hz.
- `3` short: offset to 0. Long: RIT off.
- `4` short / long: offset down 1 Hz / 500 Hz (the TS-2000 moves in 10 Hz steps).
- `5` short / long: offset up 1 Hz / 500 Hz.
- `A` long: offset entry, `*` first for minus.

### Bank 6 – Repeater and tone (FM)

- `0` short: repeater shift off. Long: minus. Double: plus.
- `2` short: tone type: off, CTCSS or DCS. Long: CTCSS on. Double: tone off. Short, then hold: DCS
  on.
- `3` short: CTCSS tone. Long: CTCSS tone entry (for example `1` `2` `3` `*` `0` `D` for 123.0 Hz).
  `B` / `C`: next / previous tone of the TS-2000's 38.
- `4` short: DCS code. Long: DCS code entry.
- `5` short: tone for transmit only, or transmit and receive. Long: switch between the two (CTCSS).

### Bank 7 – CW

- `0` short: tuner. Long: tuner on/off. Double: tune.
- `1` short: keyer speed. Long: keyer speed entry, 10 to 60 WPM.
- `3` short: sidetone level. Long: sidetone entry.
- `8` short: RF power setting. Long: RF power entry.
- `9` short: break-in delay. Long: break-in delay entry, 0 to 1000 ms in 50 ms steps.

### Bank 8 – Connection

- `2` short: baud rate. Long: baud rate pick: `1` 4800, `2` 9600, `3` 19200, `4` 38400, `5` 57600,
  then `D`. Set the same on the radio, menu 56.

### Bank 9 – Profile and speech

- `0` short: experimental mode. Long: on/off.
- `1` short: profile ("Kenwood 2000"). Long: profile select (`1` `9` `D` for the TS-2000). Double:
  reset the baud rate to 9600.
- `4` short: tuning speech. Long: on/off.
- `5` short: verbose. Long: on/off (with it off, only the values are spoken).
- `7` short: volume. Long: volume entry, `1` to `9`, then `D`.
- `8` short: speech speed. Long: next speed (slow, normal, fast).

## What the profile does

The TS-2000 speaks the TS-480's commands. The profile is the TS-480 entry with these differences:

| | TS-480 (slot 7) | TS-2000 (slot 19) |
|---|---|---|
| Baud rates | 4800–115200 | 4800–57600 |
| S-meter `SM0` | 0–20, S9 = 11 | 0–30, S9 = 15, S9+60 dB = 30 (Hamlib `TS2000_STR_CAL`) |
| SWR | `RM;` answers all three meters | `RM1;RM;`: selects the SWR meter, then reads it (the TS-2000 answers only the selected meter); the radio's own meter switches to SWR |
| RF gain `RG` | 000–100 | 000–255 |
| AGC `GT` | 000 off, 001 fast, 002 slow | a time constant, 000 off, 001–020: fast 5, mid 10, slow 20 (as Hamlib) |
| Auto notch | the beat canceller, `BC`: off, BC1, BC2 | `NT`, on/off |
| Manual notch | – | the manual beat cancel: `BC2`, frequency `BP` 000–063 |
| Auto beat cancel (`BEATCANCEL`, console only) | – (its auto notch, above) | `BC1` |
| Lock (`LOCK`, Bank 1 `3`) | `LK11`: frequency and tuning control lock | `LK11`: the frequency lock, and the lock of an RC-2000 |
| Panel lock (`PANELLOCK`, Bank 1 `3` double press) | – | `LK21`: Lock All, every key and control |
| High cut `SH` (SSB, FM) | 1000–5000 Hz, 14 steps | 1400–5000 Hz, 12 steps |
| Low cut `SL`, AM cuts | | as the TS-480 |
| Width `FW` in CW and FSK (`WIDTH`, Bank 2 `5`) | CW 50, 80, 100, 150, 200, 300, 400, 500, 600, 1000, 2000 Hz; FSK 250, 500, 1000, 1500 Hz | as the TS-480 |
| NR | off, NR1, NR2 | as the TS-480 (`RadioModel::Ts2000`) |
| Preamp `PA`, attenuator `RA` answers | the setting, then zeros | the main receiver's setting, then the sub receiver's, which HamTRC ignores |

Tone squelch (Bank 6, `TONE`, `TONEDIR`, `CTCSS`, `DCS`, `RPT`), new for Kenwood:

| HamTRC | TS-2000 |
|---|---|
| CTCSS both ways (encode and decode) | `TO0;DQ0;CT1;` |
| encode only (TX) | `CT0;DQ0;TO1;` |
| DCS (encode and decode) | `TO0;CT0;DQ1;` |
| tone off | `TO0;CT0;DQ0;` |
| read the mode | `TO;`, `CT;`, and `DQ;` when both are off (DCS on reads as DCS) |
| CTCSS tone | `TNnn;CNnn;` alike, nn = 01..38 of the 38 EIA tones (01 = 67.0, 08 = 88.5, 38 = 250.3 Hz; no 69.3). The TS-480 uses the same commands with its own 42 tones from 00 (`KenwoodToneTable`) |
| read the tone | `TN` while the tone (TO) is on, else `CN` |
| DCS code | `QCnnn;`, nnn = 000..103, the 104 standard codes in order (000 = 023, 103 = 754) |
| repeater shift | `OS0` simplex, `OS1` plus, `OS2` minus; `OS3` (the radio's "=" shift) is not read. The manual wants split off for `OS` |

The manual notch (`NOTCH`, `NOTCHFREQ`, Bank 2 `3` double press) and the auto beat cancel are one
setting on the radio: switching one on switches the other off. HamTRC leaves the auto beat cancel
alone when it is asked to switch off a manual notch that is off already, and the other way round.
Kenwood gives `BP` no Hz: HamTRC counts 200 Hz and 50 Hz a step as flrig does (200–3350 Hz), the
instruction manual says approx. 300–3000 Hz.

Also as the TS-480: frequency (`FA`), mode (`MD`, 1 LSB … 9 FSK-R, no DIGI), RF power `PC`
5–100 W, NB, preamp `PA` and attenuator `RA` on/off, CW speed `KS` 10–60 WPM, break-in delay
`SD`, `PR`/`PL` processor, mic gain `MG`, VOX `VX`/`VG`/`VD`, and:

- VFO A and B (`FA`, `FB`), VFO select, split and TX frequency (`FR`, `FT`). Selecting a VFO keeps
  split on or off.
- RIT on/off and its offset (`RT`, `RC`, `RU`, `RD`). `RC` clears the offset only with RIT or XIT on,
  so HamTRC switches RIT on for a moment to set it while RIT is off.
- Antenna tuner on/off and tune (`AC`), TX monitor and its level (`ML`,
  0 off, 1–9), NR level (`RL` 0–9, with NR1 0 is automatic) and NB level (`NL` 1–10).
- RX or TX, split and RIT are read from the status answer (`IF`).

## Not yet

- The offset itself (`OF`) and the 1750 Hz burst (`TN39`).
- **Sub receiver** (VFO C, `FC`, `SM1` 0–15) and the satellite mode.
- **The frequency key and `FREQ` with VFO B selected**: they read and set VFO A. Use the VFO B keys
  on Bank 3.
- **Mode of VFO A or B** on its own (`MD` is the mode in use) and **XIT**.
- **ALC meter** (`RM3`): the manual's scale goes to 30, Hamlib's to 20.
- **Menus** (`EX`): see the discussion of templates instead of a menu browser.

## Test list (on the radio)

1. Connect at 9600 baud. Does the radio answer (frequency key)? If not: RTS/CTS bridge, then a
   null-modem adapter.
2. Frequency read and entry on HF, 2 m and 70 cm.
3. Mode read and set: LSB, USB, CW, CW-R, FM, AM, FSK.
4. S-meter at S0, about S5, S9 and above, compared with the radio's own meter or its VS-3.
5. SWR while transmitting into a dummy load; is the radio's meter on SWR afterwards (expected)?
6. RF power read and set (5, 50, 100 W; AM stops at 25 W).
7. NR: off → NR1 → NR2 → off. NB on/off.
8. Preamp and attenuator on/off, also with the sub receiver's own switched on.
9. RF gain 0, 50 and 100 % (`RG000`, `RG128`, `RG255`).
10. Low cut and high cut in SSB, FM and AM; compare with the radio's display or VS-3.
11. CW speed and break-in delay; processor, mic gain, VOX, VOX gain, VOX delay (check `VD`
    0–3000 ms in 150 ms steps, taken over from the TS-480).
12. Tone: in FM on 2 m, Bank 6 `2` long (CTCSS), `5` (encode only), `2` double (off); the radio's
    display or VS-3 shows TONE / CTCSS each time. Set 88.5 and 67.0 Hz, read them back, step
    with `B`/`C` past 69.3 Hz. DCS: `2` short then hold, `4` long to enter a code (023, 754, 131),
    and read it back; compare the code with the radio. Is the code accepted while DCS is off?
    Does the tone apply to the main band or the TX band (CTRL)?
13. Repeater shift: off, minus, plus; is `OS3` ever answered on 70 cm?
14. VFO A and B: select each, read and enter both frequencies. Does split stay as it was?
15. Split on and off with VFO A and with VFO B selected; TX frequency; the same on a memory channel
    (expected: error).
16. RIT on/off, offset up and down, entry, clear; also with RIT off: is RIT still off afterwards?
17. Tuner on/off and tune (HF, 6 m); lock on/off: the dial and the keys that change the frequency.
18. TX monitor on/off and level; NR level with NR off, NR1 and NR2; NB level.
19. AGC off, fast, mid and slow; compare with the radio's own setting. In FM it should say error.
20. Auto notch on/off in SSB.
21. Does HamTRC disturb the VS-3 (both speak at once)?
22. Manual notch: on a steady tone in CW and SSB, `NOTCH ON`, then move it with `B` and `C` until the
    tone is gone. Does `NOTCHFREQ?` give about the tone's pitch? Is `NOTCHFREQ` accepted with the
    notch off? Does the radio's MANUAL BC knob take it over?
23. `BEATCANCEL ON` in SSB: is the manual notch off then? What does it answer in CW?
24. Filter width in CW and FSK: step it with `B` and `C` from the narrowest to the widest, by ear and
    against the radio's own filter setting. With the Packet filter (menu 50A) on the radio takes no
    width (expected: error). In SSB: "not available".
25. Panel lock on: are all keys and controls locked? Does HamTRC still work, and does off unlock
    everything? Do it also with the frequency lock on before.

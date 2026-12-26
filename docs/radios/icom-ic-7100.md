# ICOM IC-7100

## Overview

The **ICOM IC-7100** (HF/50/144/430 MHz) has one built-in profile:

- slot 25: the CI-V jack ([REMOTE], 3.5 mm mono plug: tip data, sleeve ground)

A profile for the radio's USB port follows. Status: **not yet tested on a radio**.

The profile is built from the CI-V command table in the IC-7100 Advanced
Instructions (chapter 20, "Control command") and checked against Hamlib
(`rigs/icom/ic7100.c`). Where the two disagree, the radio's own table wins.

## Link

| Setting | Profile default | Radio menu (Set > Connectors > CI-V) |
|---|---|---|
| CI-V address | 88h | CI-V Address, default 88h |
| Baud rate | 9600 | CI-V Baud Rate: 300 to 19200 or Auto (default Auto) |
| Transceive | – | CI-V Transceive, default ON |

With the radio on Auto, it follows HamTRC's rate. Another rate (up to 19200)
can be picked with Bank 8 `2` or `BAUD`; another address with Bank 8.

## What the profile offers

As the IC-7300 (see `icom-ic-7300.md`), with these differences:

| Function | IC-7100 | Source |
|---|---|---|
| Attenuator | 12 dB (`11 12`) | CI-V table; Hamlib has 20 dB |
| Preamp | off, P.AMP1, P.AMP2 on HF and 50 MHz; one preamp on 144 and 430 MHz (`16 02`) | CI-V table |
| Repeater shift | `0F 10`, `11`, `12` (simplex, DUP-, DUP+) | CI-V table, Hamlib |
| `TRANSCEIVE` | menu item `1A 05 0095` | CI-V table |
| `VOXDELAY` | menu item `1A 05 0165`, 0.0 to 2.0 s | CI-V table, Hamlib |
| `PANELLOCK` | the lock (`16 50`) with menu item `1A 05 0025` on PANEL | CI-V table |
| `KNOB` | menu item `1A 05 0007`: auto, squelch, RF gain and squelch | CI-V table |
| `HPF`, `LPF` | the receive audio cuts, menu items `1A 05 0056` SSB, `0059` AM, `0062` FM; not in CW and RTTY, whose items 0070 and 0071 the table gives the data of a tone level | CI-V table |
| Tuner | `1C 01` drives an external tuner (AH-4) | CI-V table |
| `RIT` | not available: the table has no `21` | CI-V table |
| `VFOA?`, `VFOB?`, `VFO A`, `VFO B`, `VFOA MODE` | not available: HamTRC reads the VFOs with `25` and `26`, which the IC-7100 lacks | CI-V table |
| `TXFREQ?` | not available: no `1C 03` | CI-V table |
| `BSTACK`, `BAND <metres>` | not available yet: `1A 01` exists, but with the IC-7100's own band codes (2 m, 70 cm too) | CI-V table |

S-meter (0 = S0, 120 = S9, 241 = S9+60 dB), PO, SWR (48 = 1.5, 80 = 2.0,
120 = 3.0) and ALC use the Icom scales, as on the IC-7300; the IC-7100 table
gives the same points.

`SPLIT` (`0F 00`/`01`) works; reading the other VFO's frequency does not.
Selecting VFO A or B without `25` is possible with `07 00`/`01` and may come
later.

## To test on the radio

With `PROFILE 25`, then `PROFILE?`:

1. `FREQ?`, `FREQ <kHz>`, `MODE?`, mode set on the keypad, on HF, 2 m and 70 cm
2. `SM?` in receive, `PO?`, `SWR?` and `RXTX?` while transmitting into a dummy load
3. with CI-V Transceive ON: turn the dial, HamTRC should follow without errors
4. `ATT`, `PREAMP` on HF and on 2 m, `AGC`, `NR`, `NB`, `NOTCH`, `FILWIDTH`, `WIDTH`
5. `TRANSCEIVE?`, `VOXDELAY?` (menu items 0095 and 0165)
6. `SPLIT ON`/`OFF`, `LOCK`, `PANELLOCK`, `KNOB`, `MONITOR`, `PROC`, `MICGAIN`, `VOX`
7. in USB: `HPF 500` and `LPF 1500`, the receive audio should get narrower, `HPF?` and `LPF?` say
   the same; `HPF OFF`, `LPF OFF`; then `HPF?` in AM and FM, and "not available" in CW

# ICOM IC-7110

## Overview

The **ICOM IC-7110** (HF/50/70/144/430 MHz, RF unit and separate controller)
has one built-in profile:

- slot 27: the CI-V jack ([REMOTE] on the RF unit, 3.5 mm mono plug: tip data,
  sleeve ground)

A profile for USB follows (RF unit and controller each have a USB-C port with
two virtual COM ports; port A is CI-V). Status: **not yet tested on a radio**.

The profile is built from the **IC-7110 CI-V Reference Guide** (Icom, December
2026), downloadable from Icom's support site:
https://www.icomjapan.com/support/manual/4823/ (Icom's terms allow personal use
only, so the guide is not in this repository). Hamlib has no IC-7110 yet.

## Link

| Setting | Profile default | Radio menu (MENU > SET > Connectors > CI-V) |
|---|---|---|
| CI-V address | BAh | CI-V Address, default BAh |
| Baud rate | 9600 | CI-V REMOTE Baud Rate, default Auto |
| Transceive | – | CI-V Transceive, default ON |

With the radio on Auto, it follows HamTRC's rate. Another rate or address can
be set with Bank 8.

## What the profile offers

As the IC-705 profile: every IC-7300 command (see `icom-ic-7300.md`), with RIT (`21`),
the VFO reads (`25`, `26`, for the main band), `TXFREQ` (`1C 03`) and the
repeater shift (`0F 10..12`). The differences:

| Function | IC-7110 |
|---|---|
| Attenuator | 20 dB (`11 20`) on HF, 50 and 70 MHz. On 144 and 430 MHz the radio has 10 dB (`11 10`), which HamTRC does not offer yet: the ATT key (Bank 2 `9` long) says "error" there, also when the radio's 10 dB is on; `ATT OFF` on the console switches it off |
| Preamp | off, P.AMP1, P.AMP2 (`16 02`); on 144 and 430 MHz only on/off |
| `TRANSCEIVE` | menu item `1A 05 0136` |
| `VOXDELAY` | menu item `1A 05 0425`, 0.0 to 2.0 s |
| `PANELLOCK` | `16 50` with the Lock Function `1A 05 0064` on PANEL |
| `KNOB` | the RF/SQL Control, `1A 05 0036`: `AUTO`, `SQL`, `RFSQL` |
| `HPF`, `LPF` | the receive audio cuts of the mode, as the IC-705: `1A 05 0001` SSB, `0004` AM, `0007` FM, `0015` CW, `0016` RTTY |
| `BSTACK`, `BAND` | `1A 01` with the IC-705's band codes: 50 MHz is `10`, `11` WFM, `12` air, `13` 144, `14` 430, `15` general |
| `VFO A=B`, `VFO SWAP` | `07 A0`; no swap, as `07 B0` exchanges main and sub |
| Power | HamTRC says watts assuming 100 W at 100 % |

S-meter (0 = S0, 120 = S9, 241 = S9+60 dB), PO (213 = 100 %), SWR (48 = 1.5,
80 = 2.0, 120 = 3.0) and ALC use the Icom scales; the guide gives the same
points as the IC-7300's.

The IC-7110 has a main and a sub band (Dualwatch, `07 D0`/`D1`, `16 59`).
`25` and `26` act on the main band; HamTRC does not select main or sub.
`07 B0` on the IC-7110 exchanges main and sub, not VFO A and B.

## To test on the radio

With `PROFILE 27`, then `PROFILE?`:

1. `FREQ?`, `FREQ <kHz>`, `MODE?`, mode set on the keypad, on HF, 2 m and 70 cm
2. `SM?` in receive, `PO?`, `SWR?` and `RXTX?` while transmitting into a dummy load
3. with CI-V Transceive ON: turn the dial, HamTRC should follow without errors
4. `VFOA?`, `VFOB?`, `VFO A`, `VFO B`, `SPLIT ON`/`OFF`, `TXFREQ?`, `RIT`
5. `ATT` on HF (20 dB), `PREAMP` on HF and 2 m, `AGC`, `NR`, `NB`, `NOTCH`, `FILWIDTH`, `WIDTH`
6. `TRANSCEIVE?`, `VOXDELAY?` (menu items 0136 and 0425)
7. `LOCK`, `MONITOR`, `PROC`, `MICGAIN`, `VOX`, `TUNER?`, `PANELLOCK` (menu item 0064), `KNOB`
   (menu item 0036, `AUTO`, `SQL`, `RFSQL`), `HPF` and `LPF` in USB and CW
8. `BAND 40`, `BAND 2`, `BAND 70`, `BSTACK? 1`, `VFO A=B`
9. with Dualwatch on: does `FREQ?` stay on the main band?

# Radio Support Matrix

This table tracks the current documented support state.
It is meant as a short engineering overview, not as a promise list.

| Radio / Profile | Protocol | Frequency | Mode | Power | S-Meter | SWR | Profile Load | Hardware Status | Notes |
|---|---|---|---|---|---|---|---|---|---|
| ICOM IC-7300 | CI-V | implemented | implemented | implemented | implemented | implemented | implemented | tested on hardware | See `docs/radios/icom-ic-7300.md` for the extended command map. |
| ICOM IC-7300 RS-232 | RS-232 | implemented | implemented | implemented | implemented | implemented | implemented | not recently verified | Intended to mirror the CI-V path. |
| ICOM IC-705 | CI-V | implemented | implemented | implemented | implemented | implemented | implemented | not tested | Everything the IC-7300 has, checked against the IC-705 CI-V reference guide; the tuner command drives an AH-705. |
| ICOM IC-7760 | CI-V | implemented | implemented | implemented | implemented | implemented | implemented | not tested | As the IC-7300 (its CI-V reference guide) but no transceive; main and sub through command 29. |
| ICOM IC-7100 | CI-V | implemented | implemented | implemented | implemented | implemented | implemented | not tested | Slot 25. As the IC-7300 (CI-V table of its Advanced Instructions), but no RIT, no VFO reads (no `25`/`26`), no `TXFREQ`, no band change or band stack yet; ATT 12 dB. See `docs/radios/icom-ic-7100.md`. |
| ICOM IC-7110 | CI-V | implemented | implemented | implemented | implemented | implemented | implemented | not tested | Slot 27. As the IC-705 (IC-7110 CI-V Reference Guide, Dec. 2026), no VFO swap; ATT 20 dB on HF/50/70 MHz. See `docs/radios/icom-ic-7110.md`. |
| ICOM IC-706 CI-V | CI-V | implemented | implemented | n/a | implemented | n/a | implemented | not recently verified | Frequency, mode and S-meter, on the scale Hamlib has for the IC-706MkIIG (S9 = 133, S9+60 dB = 204). No IC-706 variant has the PO or SWR meter command. |
| ICOM IC-706 RS-232 | RS-232 | implemented | implemented | n/a | implemented | n/a | implemented | not recently verified | As the CI-V slot. |
| Xiegu G106 | CI-V (TTL) | implemented | implemented | n/a | n/a | n/a | implemented | tested on hardware | Frequency and mode only. Read and set tested on the Mini-HamTRC TTL CAT port (J3), November 2026. |
| Kenwood TS-2000 | ASCII / CAT | implemented | implemented | n/a | implemented | implemented | implemented | not tested | Slot 19. As the TS-480 (its PC control command table, Hamlib `ts2000.c`), but `RM1;RM;` for SWR, `RG` 0–255, its own high cuts, AGC speeds and auto notch; tone and CTCSS with `TO`/`TN`, `CT`/`CN`, shift `OS`, DCS with `DQ`/`QC`. See `docs/radios/kenwood-ts-2000.md`. |
| Kenwood TS-480 | ASCII / CAT | implemented | implemented | n/a | implemented | implemented | implemented | not tested | SWR from `RM;` (SWR, COMP and ALC in one reply). VFO A/B, split, RIT, lock, tuner, TX monitor; NR and NB; PROC, mic gain and VOX (see below); tone and CTCSS (`TO`/`TN`, `CT`/`CN`), no shift. **Untested:** no tester with a TS-480 yet; the tone commands rest on Kenwood's reference and manual alone (Hamlib has none for the TS-480). |
| Elecraft KX2 | ASCII / CAT | implemented | implemented | implemented | implemented | implemented | implemented | not tested | VFO A/B frequency, split, RIT, lock, RX/TX, filter width, band, mic gain, VOX state (read only); NB, preamp, attenuator, AGC fast and slow, power switch. |
| Yaesu FT-817 | CAT | implemented | implemented | implemented | implemented | implemented | implemented | tested on hardware | FT8x7 family notes are documented separately. |
| Yaesu FT-818 | CAT | implemented | implemented | partial | implemented | partial | implemented | not recently verified | Mirrors the FT-817 family path. |
| Yaesu FT-857 | CAT | implemented | implemented | partial | implemented | partial | implemented | tested on hardware | Split and VFO handling are already documented and tested. |
| Yaesu FT-897 | CAT | partial | partial | partial | partial | partial | implemented | not recently verified | Shares the FT-857/897 family handling. |
| Yaesu FT-847 | CAT (own protocol) | implemented | implemented (no FM) | meter 0..31 | implemented | n/a | implemented | tested on hardware | Frequency, mode, S-meter, RX/TX. FM is not supported: a frequency read keys the radio in FM. See `docs/radios/yaesu-ft-847.md`. |
| Yaesu FTDX10 | ASCII CAT | implemented | implemented | implemented | implemented | implemented | implemented | assisted field test pending | Current `V3.5.8` block includes VFO, VFO mode, split, lock, tuner, preamp, attenuator, AGC, IF, ID, and power-state paths. See `docs/radios/yaesu-ftdx10-family.md`. |
| Yaesu FTDX101D | ASCII CAT | implemented | implemented | implemented | implemented | implemented | implemented | assisted field test pending | Uses the same first-block documentation as FTDX10. |
| Yaesu FTDX101MP | ASCII CAT | implemented | implemented | implemented | implemented | implemented | implemented | assisted field test pending | Uses the same first-block documentation as FTDX10. |
| Yaesu FT-891 | ASCII CAT | implemented | implemented | implemented | implemented | implemented | implemented | not tested | Frequency, VFO A/B, mode, meters, lock, tuner (external), split; PROC, mic gain and VOX (see below). |

## Radio settings over CAT

Console commands that read and set the radio's settings. Each set is read back. A setting is
offered only where Hamlib and a second source (the maker's CAT manual, flrig or OmniRig) agree on
its command; the others say "not available". The FT-8x7 has no CAT command for these and keeps
them in its EEPROM: see the FT-8x7 pages.

| Radio | `AGC` | `PREAMP` | `ATT` | `RFGAIN` | `RFPOWER` | `PROC`, `PROCLEVEL` | `MICGAIN` | `VOX`, `VOXGAIN` | `VOXDELAY` | Sources |
|---|---|---|---|---|---|---|---|---|---|---|
| IC-7300, IC-705 | fast, mid, slow | off, 1, 2 | 20 dB | `14 02` 0–255 | 0–100 W, IC-705 0–10 W | COMP, 0–100 | 0–100 | 0–100 | 0–2000 ms | CI-V guide, Hamlib |
| IC-7100 | fast, mid, slow | off, 1, 2 | 12 dB | `14 02` 0–255 | 0–100 W | COMP, 0–100 | 0–100 | 0–100 | 0–2000 ms | CI-V table (Advanced Instructions), Hamlib |
| IC-7110 | fast, mid, slow | off, 1, 2 | 20 dB | `14 02` 0–255 | 0–100 W (100 W assumed) | COMP, 0–100 | 0–100 | 0–100 | 0–2000 ms | CI-V Reference Guide (Dec. 2026) |
| IC-7760 | fast, mid, slow | off, 1, 2 | 6, 12, 18 dB | `14 02` 0–255 | 0–200 W | COMP, 0–100 | 0–100 | 0–100 | 0–2000 ms (`1A 05 0365`) | CI-V guide, Hamlib; delay CI-V guide |
| FTDX10 | off, fast, mid, slow, auto | IPO, AMP1, AMP2 | 6, 12, 18 dB | `RG0` 0–255 | 5–100 W | `PR0`, `PL` 0–100 | 0–100 | 0–100 | 30–3000 ms (VD step) | CAT manual, Hamlib |
| FTDX101D/MP | off, fast, mid, slow, auto | IPO, AMP1, AMP2 | 6, 12, 18 dB | `RG0` 0–255 | D: 5–100 W, MP: – | – | 0–100 | 0–100 | 30–3000 ms (VD step) | CAT manual, Hamlib, flrig |
| FT-891 | off, fast, mid, slow, auto | IPO, AMP | on | `RG0` 0–30 | 5–100 W | `PR0`, `PL` 0–100 | 0–100 | 0–100 | 30–3000 ms | CAT manual, Hamlib, flrig |
| TS-2000 | off, fast, mid, slow | on | on | `RG` 0–255 | 5–100 W | `PR`, `PL` input 0–100 | 0–100 | `VG` 0–9 | 0–3000 ms, 150 ms steps | PC control command table, Hamlib |
| TS-480 | off, fast, slow | on | on | `RG` 0–100 | 5–100 W | `PR`, `PL` input 0–100 | 0–100 | `VG` 0–9 | 0–3000 ms, 150 ms steps | PC command reference, Hamlib |
| KX2 | fast, slow | on | 10 dB | `RG` 190–250 | 0–15 W | `PROCLEVEL` only, `CP` 0–40 | 0–60 | `VOX?` only | – | programmer's reference, Hamlib; mic gain range reference, flrig |

A Yaesu set to auto reads back as auto, whichever speed the radio picked. The TS-480 has no AGC
setting in FM. The TS-2000 AGC is a time constant, 0–20: HamTRC sets 0, 5, 10 and 20, as Hamlib, and
reads a value between two as the slower one. The IC-7760 attenuator reads every 3 dB step Icom
lists, but HamTRC sets only the 6, 12 and 18 dB that Hamlib has too. On the IC-705 the 144 and 430 MHz bands have one preamp level
and no attenuator. The IC-7100 attenuator is 12 dB in its CI-V table (Hamlib has 20); its 144 and
430 MHz bands have one preamp level too. The IC-7110 has 20 dB on HF, 50 and 70 MHz and 10 dB
(`11 10`) on 144 and 430 MHz, where HamTRC's ATT says "error" for now; one preamp level there. "on" means the sources do not agree on the dB. The FTDX101MP CAT manual gives
`PC` 5–100 where Hamlib scales it to 200 W, so its RF power says "not available". The TS-480HX
goes to 200 W, but HamTRC sets up to 100 W, as the TS-480SAT; in AM both stop at 25 or 50 W, and
the KX2 at 12 W on 80–20 m, so a higher set reads back as an error. Hamlib sets the KX2 mic gain up
to 80; HamTRC sets up to the reference's 60. The KX2 has no CAT command to switch VOX or set its gain and delay
(they are in its menu); `VOX?` is that of the current mode, in SSB for the external microphone.

`RFGAIN` is in percent of the radio's range on every radio, so the same value means the same
part of the range: on the KX2 0 % is its lowest setting, -60 dB, and 100 % is 0 dB. The FT-891 has
only 31 steps and the KX2 61, so a set there reads back as the nearest step (`RFGAIN 51` on the
FT-891 gives 50), and `RFGAIN STEP` always moves at least one step. The FTDX101 is set for its main band
and the IC-7760 for the band selected. flrig sends the FTDX10 and FTDX101 only up to 250; HamTRC
uses the manuals' 255. The IC-706 (no `14` command), the G106, the FT-8x7 and the FT-847 have no
RF gain over CAT.

None of these sets is tested on a radio yet.

`NRLEVEL` and `NBLEVEL` are in percent on the Icoms (`14 06`, `14 12`), in the radio's own steps on
the FTDX10, FTDX101 and FT-891 (`RL0` 1–15, `NL0` 0–10, their CAT manuals and Hamlib) and on the
TS-480 and TS-2000 (`RL` 0–9, `NL` 1–10), and the menu values on the FT-857/897. The KX2 has the noise
blanker level alone, `NL` 0–21 (the programmer's reference, Hamlib). With NR1, `RL` 0 is
the Kenwoods' automatic level.

On the TS-480 and TS-2000 (the PC command reference, the PC control command table, Hamlib):

- `VFO A | B`, `SPLIT`, `TXFREQ?`: `FR` and `FT` pick the VFO that receives and the one that
  transmits. Choosing a VFO keeps split on or off. On a memory channel, `SPLIT ON | OFF` and
  `TXFREQ?` answer an error. `FREQ` reads and sets VFO A, also while VFO B is selected
- `RIT`: `RT`, `RC`, `RU`, `RD`, offset ±9999 Hz. Setting the offset with RIT off switches RIT on
  for a moment, as the radio clears the offset only with RIT or XIT on
- `TUNER`, `TUNE`: `AC`; `LOCK`: `LK11`, on the TS-480 both of its locks, on the TS-2000 its frequency
  lock. `PANELLOCK` (below) is the TS-2000's Lock All
- `MONITOR`, `MONLEVEL`: `ML`, 0 off, 1–9. `MONITOR ON` takes the level it had when HamTRC switched
  it off, otherwise 1
- `RXTX?`, `SPLIT?` and RIT are read from the status answer `IF`

`NR` and `NB` on the FTDX10, FTDX101 and FT-891 are `NR0` and `NB0`, 0 off and 1 on, and `RXTX?` is
`TX`, 1 and 2 transmitting (their CAT manuals, Hamlib). `MONITOR` is `ML0`, 000 off and 001 on, and
`MONLEVEL` `ML1`, 0–100 (the same sources). On the KX2 `MONLEVEL` is `ML` 0–60, in every mode but CW,
where `ML` is the sidetone.

`ANOTCH?` and `ANOTCH OFF | ON | TOGGLE` (Bank 2 `3`) read and set the auto notch, not the
manual notch of `NOTCH`: Icom `16 41` and Yaesu `BC0`, 0 off and 1 on (the CI-V guides and CAT
manuals, Hamlib), and the TS-2000 `NT` (its command table, Hamlib, flrig). On the TS-480 it is the
beat canceller, `BC` 0 off, 1 BC1, 2 BC2 (its PC command reference, Hamlib; flrig uses BC1 only):
`ANOTCH 1 | 2` picks one, `ON` is BC1. On the TS-2000 `BC` is one setting for two others: BC2, the
manual beat cancel, is `NOTCH`, and BC1, the auto beat cancel, is `BEATCANCEL` (console only); on
switches the other off. `NOTCH OFF | ON` on the FTDX10,
FTDX101D/MP and FT-891 sends `BP00000;` and `BP00001;` (three digits, as the CAT manuals, Hamlib
and flrig have it) and is read back.

### Panel lock and RF/SQL knob

`PANELLOCK? | OFF | ON | TOGGLE` locks the radio's keys and controls too. `KNOB?`, `KNOB TOGGLE` and
the choices below set what its RF/SQL knob does. Each set is read back. Keys: Bank 1 `3` and Bank 2
`9`, double press and short then hold. Not yet tested on a radio.

| Radio | `PANELLOCK` | `KNOB` | Sources |
|---|---|---|---|
| IC-7300 | `16 50` with the Lock Function `1A 05 0045` on PANEL | `1A 05 0025`: `AUTO`, `SQL`, `RFSQL` | full manual, CI-V table |
| IC-705 | the same, `1A 05 0063` | not in its guide | CI-V guide |
| IC-7100 | the same, `1A 05 0025` | `1A 05 0007`, as the IC-7300 | manual, CI-V table |
| IC-7760 | the same, `1A 05 0077` | `1A 05 0030`, as the IC-7300 | reference manual |
| IC-7110 | the same, `1A 05 0064` | `1A 05 0036`, as the IC-7300 | CI-V guide |
| FTDX10 | – (`LK` is the dial) | `EX030104`: `RFGAIN`, `SQL` | CAT manual |
| FTDX101D/MP | – (`LK` is the dials) | `EX030107`, as the FTDX10 | CAT manuals |
| FT-891 | – (`LK` is the dial) | `EX0505`, as the FTDX10 | CAT manual |
| TS-2000 | `LK21`, Lock All | – | PC control command table |

These menu addresses are only in the makers' manuals, not in Hamlib or flrig. `PANELLOCK OFF` on an
Icom puts the Lock Function back to MAIN DIAL; a lock of the dial alone stays on, as on the TS-2000.
The FT-817/818 and FT-857/897 have `KNOB` in their EEPROM (`docs/radios/yaesu-ft8x7-status.md`).

### CW sidetone level

`SIDETONE? | SIDETONE <n> | SIDETONE STEP <+-n>`, the CW sidetone volume; each set is read back. Key:
Bank 7 `3`, short says it, long opens the entry. Not yet tested on these radios.

| Radio | Command | Values | Sources |
|---|---|---|---|
| IC-7300 | `1A 05 0158` | 0–100 % (0000–0255) | full manual, CI-V table ("CW side tone gain") |
| IC-705 | `1A 05 0249` | as the IC-7300 | CI-V guide |
| IC-7100 | `1A 05 0132` | as the IC-7300 | full manual, CI-V table |
| IC-7110 | `1A 05 0291` | as the IC-7300 | CI-V guide |
| IC-7760 | `1A 05 0286` | as the IC-7300 | CI-V guide |
| FTDX10, FTDX101D/MP, FT-891 | `ML1`, the monitor level (`MONLEVEL`) | 0–100 | CAT manuals; the operating manuals set the CW sidetone with the monitor level |
| TS-480, TS-2000 | `EX0130000`, menu 13 TX sidetone volume | 0 off, 1–9 | TS-480 PC command reference; Hamlib ts2000.c |
| KX2 | `ML` | 0–60, in CW and CW-R only | K3S/K3/KX3/KX2 programmer's reference |

The KX2 keeps `ML` for each mode, so in another mode `SIDETONE` says "not available" and leaves its
voice monitor alone; that is `MONLEVEL`. The IC-706, G106 and FT-847 have no sidetone level over CAT; the FT-817/818 and
FT-857/897 have it in their EEPROM (`docs/radios/yaesu-ft8x7-status.md`). The IC-7300 MK2, not a
profile yet, keeps it at `1A 05 0218`.

### Band, VFO copy and swap, clarifier

`BAND?` says the band of the frequency on every radio. `BAND <metres>` (70 for 70 cm), `BAND UP` and
`BAND DOWN` change it (Bank 3 `3`), `VFO A=B` copies a VFO (Bank 3 `6` long) and `VFO SWAP` exchanges them
(`6` double). Each is read back. None of this is tested on a radio yet.

| Radio | `BAND` | `VFO A=B` | `VFO SWAP` | Sources |
|---|---|---|---|---|
| IC-7300, IC-705 | band stack 1 of the band, `1A 01` | `07 A0` | `07 B0` | CI-V guides, Hamlib, HamPod firmware |
| IC-7110 | as the IC-705 | `07 A0` | – (`07 B0` exchanges main and sub) | CI-V guide |
| IC-7760 | as the IC-7300 | `07 B1`, main to sub | `07 B0`, main and sub | CI-V guide |
| FTDX10, FTDX101 | `BS` | `AB` | `SV` | CAT manuals, Hamlib, HamPod firmware |
| FT-891 | `BS`, not 60 m | `AB` | `SV` | CAT manual, Hamlib |
| TS-480, TS-2000 | `BU`, `BD` until it is there | `VV` | – | Hamlib; `BU`, `BD` HamPod firmware; `VV` Kenwood's TS-590 command reference |
| KX2 | `BN` | – | – | programmer's reference, HamPod firmware |

The Icom band codes are BCD, 50 MHz is `10`. After 28 MHz they differ: the IC-7300 and IC-7760 have
`11` for general coverage, the IC-705 and IC-7110 `11` WFM, `12` air, `13` 144 MHz, `14` 430 MHz and `15`
general. The IC-7100's codes are not confirmed, so its band only reads.

A band stack also brings back the data mode, on `BAND` and on `BSTACK`: the byte after the filter, on the
IC-7300 and IC-7760 its upper digit, the lower one being the tone type (CI-V guides, CHIRP). On the FTDX10
and FTDX101 the band is that of the VFO in use (`VS`), which `BS` changes (Hamlib); on the FT-891 that VFO
is always the one in `FA` (flrig), and VFO A or B cannot be selected, only swapped: its CAT manual has no
`VS`.

`RIT` on the FTDX10, FTDX101 and FT-891 is the RX clarifier: read from `IF`, the offset set with `RC` and
`RU` or `RD`, on and off with `RT`, ±9990 Hz (the CAT manuals, Hamlib). The FT-891 has `CF` for on and
off, from its CAT manual alone. On the KX2 it
is `RT` and `RO`, split `FT` and `FR`, the lock `LK` and `RXTX?` `TQ` (the programmer's reference, Hamlib).

### Data mode, roofing filter, antenna

Console only, each read back, none tested on a radio yet:

- `DATAMODE? | OFF | ON | TOGGLE`: the data mode of SSB, FM and AM (USB-D) on the IC-7300, IC-705 and
  IC-7110, on the IC-7760 `1 | 2 | 3` for DATA1 to DATA3: `1A 06`, with the filter kept (CI-V guides,
  Hamlib)
- `ROOFING? | <Hz>`: FTDX10 12000, 3000, 500 and 300, FTDX101 12000, 3000, 1200, 600 and 300: `RF0` (CAT
  manuals, Hamlib). A filter that is not fitted says "error"
- `ANTENNA? | 1 | 2 | 3` on the FTDX101: `AN0`, its main band (CAT manual, Hamlib)

### Receive filter

Console commands; most are on Bank 2 and Bank 7 `6` too (see `docs/keypad-map.md`), but not
the IF shift, the slopes and the Icom width and cuts. Each takes `?`, a value, and `STEP <+-n>`; a value goes to the
radio's nearest step, and each set is read back. The width and the cuts depend on the mode: they
are read and set for the current mode, and say "not available" in a mode without them. `STEP`
moves a low cut up from `OFF` to its lowest value and a Yaesu or Icom high cut down from `OFF` to its
highest; back to `OFF` only by setting it. `WIDTH NORMAL` has no place among the widths, so
`WIDTH STEP` needs a width set first. The slopes take only 6 or 18.

| Radio | `WIDTH` | `NAR` | `IFSHIFT` | `NOTCHFREQ` | `CONTOUR`, `CONTOURFREQ` | `APF`, `APFFREQ` | `HPF`, `LPF`, slopes | Sources |
|---|---|---|---|---|---|---|---|---|
| IC-7300, IC-705, IC-7760, IC-7100, IC-7110 | `1A 03`: SSB, CW 50–3600 Hz, RTTY to 2700, AM 200–10000; not FM | – | – | – | – | IC-7760 `16 32`: `APF OFF`, `WIDE`, `MID`, `NARROW`; no `APFFREQ` | `1A 05` RX HPF/LPF of the mode: 100–2000 and 500–2400 Hz, 100 Hz steps, `OFF`; IC-7100 SSB, AM and FM only | CI-V guides, Hamlib; cuts CI-V guides and manuals |
| FTDX10 | `SH0`: SSB 300–4000 Hz, CW, RTTY, DATA 50–3000, `NORMAL`; not AM, FM | `NA0` | `IS0` ±1200 Hz, 20 Hz steps | `BP01` 10–3200 Hz | `CO00`, `CO01` 10–3200 Hz | `CO02`, `CO03` ±250 Hz | EX menu of the mode: 100–1000 and 700–4000 Hz, `OFF`, 6 or 18 dB/oct | CAT manual, Hamlib, flrig; cuts CAT manual |
| FTDX101D/MP | as FTDX10, SSB 300–3200 Hz | `NA0` | as FTDX10 | as FTDX10 | as FTDX10 | as FTDX10 | as FTDX10, its own menu numbers | CAT manuals, Hamlib, flrig; cuts CAT manuals |
| FT-891 | – | `NA0` | `IS0`, on digit | `BP01` | as FTDX10 | as FTDX10 | its EX menus, no FM | CAT manual, Hamlib, flrig; cuts CAT manual |
| TS-480 | `FW`: CW 50–2000 Hz, FSK 250–1500 Hz | – | – | – | – | – | `SL`, `SH` in SSB, FM and AM: low 0–1000 Hz, high 1000–5000 Hz | PC command reference, Hamlib; width also flrig |
| KX2 | `BW`: 50–4000 Hz, 50 Hz steps; not FM | – | – | – | – | – | – | programmer's reference, Hamlib |
| TS-2000 | as TS-480 | – | – | `BP` 200–3350 Hz, 50 Hz steps (about) | – | – | `SL`, `SH` in SSB, FM and AM: low 0–1000 Hz, high 1400–5000 Hz (AM 2500–5000) | PC control command table, Hamlib |
| FT-857/897 | – | `NAR?` (read) | – | – | – | – | `HPF`, `LPF`, menus 46 and 47 (experimental) | EEPROM map |

The FTDX10 SSB widths 12–14 are 2250, 2400 and 2450 Hz in its CAT manual and flrig; Hamlib uses
the FTDX101's 2200, 2300 and 2400. HamTRC follows the manual. The low and high cut are menu
settings: their EX item numbers are only in the CAT manuals, not in Hamlib or flrig, but Hamlib's
repeater offset items sit where those manuals put them. The FTDX101 is set for its main band. The
TS-480 cuts are as with menu 45 (the data filter) off, which HamTRC cannot read.

Left out: the FT-891 width (which widths it takes depends on `NA`, and its two manual editions
differ); the TS-480 IF shift (no unit in the reference,
not in Hamlib); the Icom manual notch position `14 0D` (no Hz scale from Icom); the IC-706 and
G106 (no such commands); contour level and width and the Yaesu APF width (menu settings). None of
this is tested on a radio yet.

The KX2 shift (`IS`) is not an offset but the audio center frequency of the filter, so it is
`IFCENTER? | <Hz> | RESET | STEP <+-Hz>` (console only; the programmer's reference, HamPod firmware).
The radio rounds it, and the width, to its own steps: HamTRC says what it read back.

The IC-7760 APF is one setting, off or on with its width (its CI-V guide): `APF TOGGLE` goes to
the next of off, wide, mid and narrow, and so does Bank 7 `6` held.

The Icom cuts are the receive audio high-pass and low-pass filter of each mode (Tone Control in the
radio's menu), one menu item holding both: a set reads the other cut and sends it back as it was,
and a low cut at or above the high cut says "error". On the IC-7300, setting them puts the RX Bass
and Treble of that mode to 0, as its manual says. The IC-7100's command table gives its CW and
RTTY items the data of a tone level, so HamTRC leaves those two out there.

`TONE`, `TONEDIR` and `CTCSS` read and set the tone squelch over CAT, CTCSS only, on the
TS-2000 also DCS: both ways (Icom TSQL, `16 43`; Yaesu `CT0` 1) or encode only (Icom TONE, `16 42`; Yaesu `CT0` 2), and the tone
(Icom `1B 00`, which a set also writes to the TSQL tone `1B 01`; Yaesu `CN00`, the 50-tone table of
the CAT manuals). The FT-891 reads DCS too, but HamTRC sets CTCSS only. The TS-2000: both ways is
`CT1` (CTCSS, tone `CN`), encode only `TO1` (tone, tone `TN`); HamTRC writes `TN` and `CN` alike, from
its 38 EIA tones (no 69.3 Hz); `TONE DCS` is `DQ1`, both ways only, and `DCS` sets its code with `QC`
000–103, the 104 standard codes in order (023 to 754; the command table, Hamlib). The TS-480 the
same with its 42 tones numbered from 00 (its PC command reference and instruction manual, FM only), no DCS and no
repeater shift. Untested: no TS-480 tester yet, and Hamlib has no TS-480 tone functions to
compare with. `RPT` sets the repeater
shift on the IC-705, IC-7100 and IC-7110 (`0F 10`–`12`), the FTDX10, FTDX101 and FT-891 (`OS0`, FM only) and the TS-2000 (`OS`); the
IC-7300 and IC-7760 have no CI-V command for it. Sources: the CI-V guides and CAT manuals, Hamlib.
The offset itself is not set over CAT.

`ALC?` (Bank 1 `5`) reads the ALC meter while transmitting, in percent of full scale: on the
Icoms `15 13`, 0–120 (their CI-V guides and Hamlib), on the FTDX10, FTDX101 and FT-891 `RM4`,
0–255 (their CAT manuals; flrig scales it so, Hamlib reads the same command). The FT-8x7 says its
own 0–15 meter, from the undocumented `BD`. The TS-480 and TS-2000 have an ALC meter (`RM3`), but
their manuals and Hamlib give it different full scales, so it is left out.

`SWRWATCH ON` says and prints the SWR while the radio transmits, at the start and whenever it changes,
until `SWRWATCH OFF` or a restart: for tuning an antenna by ear. It only reads, about twice a second, and
never makes the radio transmit. On every radio with `SWR?`; on the TS-2000 the radio's meter switches
to SWR, as for `SWR?`.

### Console-only settings and status

None of this is tested on a radio yet. Each set is read back.

| Command | Radios | CAT | Sources |
|---|---|---|---|
| `COMP?`, speech compression in dB while transmitting | IC-7300, IC-705, IC-7110, IC-7760 | `15 14` | CI-V guides, Hamlib |
| `TXBW? \| WIDE \| MID \| NAR`, the SSB transmit bandwidth | the same | `16 58` | CI-V guides, Hamlib, HamPod firmware |
| `XIT? \| OFF \| ON \| TOGGLE`; its offset is that of `RIT` | KX2, TS-480, TS-2000 | `XT` | programmer's reference, Hamlib; TS-2000 command table |
| `TUNINGLOCK?` | TS-480 | `LK`, second digit | PC command reference, HamPod firmware |
| `FINE? \| OFF \| ON \| TOGGLE`, fine tuning | TS-480, TS-2000 | `FS` | HamPod firmware; TS-2000 command table |
| `SAT?`, satellite mode; `CTRL?`, which receiver has the controls and which transmits | TS-2000 | `SA`, `DC` | command table, HamPod firmware |
| `DISPLAY?`, what the radio shows | KX2 | `DS`, `DB` | programmer's reference, HamPod firmware |
| `TEXT? \| OFF \| ON`, decoded CW or data text, printed; `ON` prints it as it comes | KX2 | `TB` | programmer's reference, HamPod firmware |
| `MENUITEM? <item>`, `MENUITEM <item> <value>` | FTDX10, FTDX101, FT-891 | `EX` | CAT manuals, HamPod firmware |

`COMP?` and `TXBW` are not in the IC-7100's command table.

`MENUITEM` takes the item number of the radio's CAT manual, six digits on the FTDX10 and FTDX101
(`030107`), four on the FT-891 (`0501` or `05-01`), and the value the manual lists. The value is written
with the digits and sign the radio answers with; an item with text, such as the call sign, is only read.
Never sent: the FTDX group 05 and the FT-891 group 17, which are resets, SD card and service actions.
Only read: the baud rate and RTS items, which would cut the CAT link, and the FT-891 versions.

### CW

| Radio | `BK` | `KYR` | `CWSPEED` | `CWPITCH` | `CWDELAY` | Sources |
|---|---|---|---|---|---|---|
| IC-7300, IC-705, IC-7760, IC-7100, IC-7110 | off, semi, full | – | 6–48 WPM | 300–900 Hz | 2.0–13.0 dots | CI-V guide, Hamlib |
| FTDX10 | on/off | on/off | 4–60 WPM | 300–1050 Hz | 30–3000 ms (SD step) | CAT manual, Hamlib |
| FTDX101D/MP | on/off | on/off | 4–60 WPM | 300–1050 Hz | 30–3000 ms | CAT manual, Hamlib, flrig; delay CAT manual, HamPod firmware |
| FT-891 | on/off | on/off | 4–60 WPM | 300–1050 Hz | 30–3000 ms | CAT manual, Hamlib |
| TS-480 | – | – | 10–60 WPM | 400–1000 Hz, 50 Hz steps (menu 34) | 0–1000 ms, 50 ms steps, 0 full break-in | PC command reference, Hamlib |
| TS-2000 | – | – | 10–60 WPM | – | 0–1000 ms, 50 ms steps | Hamlib |
| KX2 | – | – | 8–50 WPM | – | – | programmer's reference, Hamlib |

The FTDX101 delay is sent in ms, as its manual and the HamPod firmware have it; Hamlib sends steps.
Left out where the sources disagree or only one gives it: the TS-2000 pitch (Hamlib's menu 31 alone), the KX2 pitch (`CW`,
read only). The TS-480 pitch is menu 34; its reference says the menu answers one digit, Hamlib
sends two, so HamTRC reads either and sends back as many as the radio answered with. The Icom
pitch is set to its nearest 5 Hz step. The Icom delay is `14 0F`, 0–255 for 2.0–13.0 dots in
every guide (Hamlib sends the raw value), taken as linear between them, in tenths of a dot; it is
said as the number alone, with no unit. The Icom speed
is `14 0C`, 0–255 for 6–48 WPM, linear as Icom's manuals and flrig have it; the value sent for each
speed lies in that speed's range in Hamlib's table too. These are not tested on a radio yet either.

## Profiles and baud rates

Every profile is built into the firmware. Bank 8 `2` says the baud rate, `2` long picks one, and
Bank 8 `B` and `C` (console `BAUD`) step up and down through the rates the radio offers; the choice is kept for
the profile, so set the same rate on the radio. On CI-V radios, Bank 8 `1` (console `CIVADDR`)
speaks or sets the CI-V address. Bank 9 `1` double press (console `PROFILE RESET`, or
`PROFILE RESET ALL` for every profile) puts both back to the defaults below.

| Slot | Radio | Port | Default baud | Selectable baud |
|---|---|---|---|---|
| 1 | Icom IC-7300 | CI-V jack | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 2 | Icom IC-706 | CI-V jack | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 3 | Icom IC-7300 | RS-232 | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 4 | Icom IC-706 | RS-232 | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 5 | Xiegu G106 | TTL CAT | 19200 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 6 | Elecraft KX2 | RS-232 | 4800 | 4800, 9600, 19200, 38400 |
| 7 | Kenwood TS-480 | RS-232 | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 8 | Yaesu FT-817 | RS-232 | 4800 | 4800, 9600, 38400 |
| 9 | Yaesu FT-857 | RS-232 | 4800 | 4800, 9600, 38400 |
| 10 | Yaesu FT-897 | RS-232 | 4800 | 4800, 9600, 38400 |
| 11 | Yaesu FTDX10 | RS-232 | 4800 | 4800, 9600, 19200, 38400 |
| 12 | Yaesu FTDX101D | RS-232 | 4800 | 4800, 9600, 19200, 38400 |
| 13 | Yaesu FTDX101MP | RS-232 | 4800 | 4800, 9600, 19200, 38400 |
| 14 | Yaesu FT-818 | RS-232 | 4800 | 4800, 9600, 38400 |
| 15 | Yaesu FT-891 | RS-232 | 4800 | 4800, 9600, 19200, 38400 |
| 16 | Yaesu FT-847 | RS-232 | 4800 | 4800, 9600, 57600 |
| 17 | Icom IC-705 | CI-V jack | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 18 | Icom IC-7760 | CI-V jack | 19200 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 19 | Kenwood TS-2000 | RS-232 | 9600 | 4800, 9600, 19200, 38400, 57600 |
| 25 | Icom IC-7100 | CI-V jack | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |
| 27 | Icom IC-7110 | CI-V jack | 9600 | 4800, 9600, 19200, 38400, 57600, 115200 |

The Icom CI-V jack itself goes up to 19200 baud on the IC-7300, IC-705, IC-706 and IC-7100; HamTRC
still offers the faster rates on every CI-V profile.

Frequency handling is common to all profiles: entry, announcement and display now work to 10 Hz
resolution via the shared `RadioFrequency` class (number = MHz, `*` = decimal point), and Bank 1
`0` double-press rounds the current frequency to the nearest 500 Hz.

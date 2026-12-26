# Yaesu FTDX10 Family Status

This page is the short technical summary for the current **V3.5.8** FTDX10 family state.

Profiles (built in):

- slot 11: FTDX-10
- slot 12: FTDX-101D
- slot 13: FTDX-101MP
- slot 15: FT-891

## Current First Block

Implemented and documented for the current field-test phase:

- frequency read and set
- mode read and set
- VFO-A and VFO-B frequency read and set
- VFO-A and VFO-B select
- VFO-A and VFO-B mode read and set
- split read and set
- band read and change (`BAND? | BAND <metres> | UP | DOWN`, Bank 3 `3`): `BS`, checked by the
  frequency; `VFO A=B` and `VFO SWAP` (Bank 3 `6` long and double press): `AB` and `SV`, on the FTDX101
  main and sub. Not yet tested on a radio.
- RX clarifier (`RIT? | RIT <Hz> | RIT STEP <+-Hz> | RIT OFF | ON | TOGGLE`, Bank 5): read from `IF`,
  set with `RC`, `RU` and `RD`, on and off with `RT0` and `RT1`, on the FT-891 `CF000` and `CF010`, from its manual alone. Not yet
  tested on a radio.
- S-meter, power meter, SWR. The S-meter (`SM0`, 000..255) follows Hamlib's scale: FTDX10 and
  FT-891 S9 = 130, FTDX101 S9 = 160, S9+60 dB = 255 (`firmware/radio_profile_table.cpp`); not yet
  compared with a radio's own meter
- lock read and set
- tuner read, set, and tune start
- NR, NB, notch read and set
- preamp and attenuator read and set (`PREAMP? | PREAMP OFF | 1 | 2`, `ATT? | ATT OFF | 6 | 12 | 18`,
  on the FT-891 `PREAMP OFF | ON` and `ATT OFF | ON`, Bank 2 `8` and `9`): `PA0` 0 IPO, 1 AMP1,
  2 AMP2 and `RA0` 0 off, 1..3 for 6, 12 and 18 dB, as the CAT manuals and Hamlib have them, each
  set read back. The raw `PA` console commands are gone.
- RF gain (`RFGAIN? | RFGAIN <0..100> | RFGAIN STEP <+-n>`, in percent of the radio's range):
  `RG0` 000..255 on the FTDX10 and FTDX101 (its main band), 000..030 on the FT-891, as the CAT
  manuals, Hamlib and flrig have them, read back. Bank 2 `7` double press says it, `7` short then
  hold opens its entry, and `B`/`C` then step it 5 %.
- RF/SQL knob (`KNOB? | KNOB RFGAIN | SQL | TOGGLE`, Bank 2 `9` double press, short then hold
  switches it): the RF/SQL VR menu, `EX030104` on the FTDX10, `EX030107` on the FTDX101, `EX0505` on
  the FT-891 (the CAT manuals), read back. Not yet tested on a radio.
- break-in and keyer (`BK? | BK OFF | ON | TOGGLE`, `KYR? | KYR OFF | ON | TOGGLE`, Bank 7 `2` and
  `1`): `BI` and `KR`, 0 off and 1 on, as the CAT manuals and Hamlib have them, read back.
- TX monitor (`MONITOR? | MONITOR OFF | ON | TOGGLE`, `MONLEVEL <0..100>`, also `?` and
  `STEP <+-n>`; Bank 4 `3`): `ML0` 000 off and 001 on, `ML1` the level, as the CAT manuals and
  Hamlib have them, read back.
- NR and NB levels (`NRLEVEL <1..15>`, `NBLEVEL <0..10>`, each also `?` and `STEP <+-n>`;
  Bank 2 `1` and `2` double press): `RL0` and `NL0`, read back.
- tone squelch (`TONE? | TONE OFF | CTCSS`, `TONEDIR? | TONEDIR NEXT`, `CTCSS? | CTCSS <Hz>`):
  `CT0` 1 encode and decode, 2 encode only, and `CN00` with the manual's 50-tone table; repeater
  shift (`RPT? | RPT SIMPLEX | PLUS | MINUS`): `OS0`, FM only. Each set is read back. Bank 6: `0`
  the shift, `2` the tone, `3` the CTCSS tone (`B`/`C` walk the tones), `5` encode or decode.
- auto notch (`ANOTCH? | ANOTCH OFF | ON | TOGGLE`, Bank 2 `3`): `BC0`, 0 off and 1 on, read back.
- manual notch (`NOTCH? | NOTCH OFF | ON | TOGGLE`, Bank 2 `3` double press): `BP00000;` and `BP00001;`, three
  digits as the CAT manuals, Hamlib and flrig have it (it sent two before), read back; now on the
  FT-891 too. Its frequency: `NOTCHFREQ? | <10..3200> | STEP <+-n>`, `BP01` in 10 Hz steps.
- receive filter (see `docs/radio-support-matrix.md`, "Receive filter"):
  `WIDTH? | <Hz> | NORMAL | STEP <+-n>` (`SH0`, Table 3 of the CAT manual for SSB and for CW,
  RTTY and DATA; not AM or FM; not on the FT-891), `NAR? | OFF | ON | TOGGLE` (`NA0`),
  `IFSHIFT? | <-1200..1200> | CENTER | STEP <+-n>` (`IS0`, 20 Hz steps; on the FT-891 with its on
  digit), `CONTOUR` and `CONTOURFREQ <10..3200>` (`CO00`, `CO01`), `APF` and
  `APFFREQ <-250..250>` (`CO02`, `CO03`), and the low and high cut of the current mode
  `HPF? | <100..1000> | OFF`, `LPF? | <700..4000> | OFF`, `HPFSLOPE`, `LPFSLOPE 6 | 18` (EX menus).
  Each set is read back; not yet tested on a radio. Keys: Bank 2 `0` contour (`A`/`B`/`C` its
  frequency), `3` the notch frequency on `A`/`B`/`C`, `4` and `6` the low and high cut, `5` the
  width (FT-891: narrow) with narrow on a double press, Bank 7 `6` the APF with its offset. IF
  shift and the slopes are console only.
- ALC meter (`ALC?`, Bank 1 `5`): `RM4`, said in percent of 0..255, as the CAT manuals give the
  meter.
- CW speed, pitch and delay (`CWSPEED <4..60>`, `CWPITCH <300..1050>`, `CWDELAY <30..3000>`,
  each also `?` and `STEP <+-n>`; Bank 7 `1` double, `5`, `9`): `KS` in WPM, `KP` 00..75 for 300..1050
  Hz, `SD` a step of the VOX delay table (the FTDX10 manual and Hamlib), read back. The FTDX101
  and FT-891 send `SD` in ms (the FTDX101 by its manual and the HamPod firmware; Hamlib sends steps).
- CW sidetone level (`SIDETONE <0..100>`, also `?` and `STEP <+-n>`; Bank 7 `3`): the monitor level,
  `ML1`, which these radios use for the sidetone volume (their operating manuals). It is the same
  value as `MONLEVEL`.
- RF power (`RFPOWER? | RFPOWER <5..100 W>`, Bank 1 `6`): `PC` in watts, as the CAT manuals,
  Hamlib and flrig have it, read back. Not on the FTDX101MP: its manual says 005-100 and Hamlib
  scales `PC` to 200 W.
- AGC read and set (`AGC?`, `AGC OFF | FAST | MID | SLOW | AUTO`, Bank 2 `7`): `GT0`, as the CAT
  manual and Hamlib have it; auto reads back as auto, whichever speed the radio picked
- speech processor and its level (`PR0`, `PL`), mic gain (`MG`), VOX with its gain and delay
  (`VX`, `VG`, `VD`) read and set (`PROC`, `PROCLEVEL`, `MICGAIN`, `VOX`, `VOXGAIN`, `VOXDELAY`;
  Bank 4 `1`, `2`, `7` and `9`). Each set is read back. The sets are not yet tested on a radio: on the
  FTDX10 and FTDX101 `PR01` is off and `PR02` on, as their manuals and the HamPod firmware have it; Hamlib
  has `PR00` and `PR01`
- on the FT-891 the same, but `PROC ON` sends `PR01`, and `PR02` when that does not read back as on, and
  `VD` is in ms (`VD0030`–`VD3000`, Hamlib and flrig agree). flrig
  notes that the FT-891 takes `PR` only in SSB; in other modes `PROC` says "error"
- on the FTDX101D/MP the same as on the FTDX10. `VD` is a step as on the FTDX10 (the CAT manual and Hamlib; flrig
  sends ms). Hamlib notes that the FTDX101 takes no `MG` in CW and RTTY
- any menu item by its number in the CAT manual (`MENUITEM? <item>`, `MENUITEM <item> <value>`, console
  only): `EX`, read back, not yet tested on a radio. The reset, SD card and service items are never sent
- `SWRWATCH ON | OFF`: says the SWR as it changes while transmitting
- power-state query, off, and on path
- IF query
- ID query
- RX/TX query path

## Keypad Scope

The keypad now exposes the practical first block needed for Damian's assisted test.
Functions without a clear speech-friendly workflow are intentionally still left out or hidden.

## Not In Normal Keypad Use Yet

Examples that should still be treated as later work:

- memory and QMB handling
- menu and service commands
- the IF shift and the cut slopes on keys
- detailed TX-audio controls
- broad meter-source and scope handling

## Companion Notes

- Blind helper list: [yaesu-ftdx10-blind-test-list.txt](./yaesu-ftdx10-blind-test-list.txt)
- Technical serial checks: [yaesu-ftdx10-test-plan.md](./yaesu-ftdx10-test-plan.md)
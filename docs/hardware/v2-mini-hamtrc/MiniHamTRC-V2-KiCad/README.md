# MiniHamTRC-V2-KiCad – KiCad project of the Mini-HamTRC V2

The KiCad source files of the Mini-HamTRC V2: schematic, PCB and the project's own symbol and footprint
libraries. Made with **KiCad 10.0**.

| File | Content |
|---|---|
| `MiniHamTRC-V2-KiCad.kicad_pro` | project – open this one in KiCad |
| `MiniHamTRC-V2-KiCad.kicad_sch` | schematic, the source of [`../circuit-diagram-V2.pdf`](../circuit-diagram-V2.pdf) |
| `MiniHamTRC-V2-KiCad.kicad_pcb` | PCB, printed in [`../pcb-layout-two-layer-V2.pdf`](../pcb-layout-two-layer-V2.pdf), see *Status* below |
| `sym-lib-table`, `fp-lib-table` | point KiCad to the libraries in `libraries/` |
| `libraries/_MyLibraryLX1WJ.kicad_sym` | symbols used by the schematic |
| `libraries/footprints/` | footprints used by the PCB (suffix `_CNC`: pads sized for a milled board) |

The folder is self-contained: the library tables use `${KIPRJMOD}/libraries/...`, so the project opens on any
computer without installing extra libraries. From KiCad's standard libraries come only the connector symbols of
J4, J5 and J8 (also stored in the schematic), the TO-92 footprint of Q1 and the 3D models.

## Status

- **Schematic:** current V2. GPIO 9 gets the voltage divider R5 3.3 kΩ (RXD → GPIO 9) and R6 6.8 kΩ (GPIO 9 → GND).
  [`../hardware_wiring_v2.md`](../hardware_wiring_v2.md) describes every connection in words, and
  [`../bom_v2.md`](../bom_v2.md) lists the parts. [`../circuit-diagram-V2.pdf`](../circuit-diagram-V2.pdf) is
  exported from this schematic.
- **R6 on the board:** R6 is in the PCB file but not placed yet (it hangs on a ratsnest line). On the boards built so
  far, R6 is soldered on top of the board: one lead to the GPIO 9 end of R5, the other to the **GND end (anode, the
  end without the ring) of ZD1**. Never to the ZD1 cathode (the ring): it is GPIO 18, CI-V. With the power off,
  GPIO 9 to GND then reads about 6.8 kΩ. A board with R6 placed will follow.
- **Power:** J5 "VCC In 5V" is the external 5 V input, pin 1 +5 V, pin 2 GND. Which socket or cable goes to J5 on
  the box is up to the builder. C6, 470 µF electrolytic, and C5, 100 nF ceramic, are in parallel on the 5 V rail.
  C6 uses the plain capacitor symbol and the 5 mm disc footprint, which has no polarity mark: minus goes to pad 2, GND.
- **PCB:** a two-layer layout routed with Freerouting, printed in [`../pcb-layout-two-layer-V2.pdf`](../pcb-layout-two-layer-V2.pdf).
  It has not been made or tested yet. The boards built so far are the single-sided layout in
  [`../pcb-layout-one-layer-V2.pdf`](../pcb-layout-one-layer-V2.pdf).
- **ERC:** three "power pin not driven" errors at U1 (3V3, 5V0, GND), because the schematic has no `PWR_FLAG`
  symbols. The supply comes from J5 and the ESP32 board, so they are harmless.
- **DRC:** no unconnected items, schematic and PCB in parity; warnings only (mostly silkscreen over copper).

## Measurements: GPIO 9 divider

Measured on a built Mini-HamTRC with RS-232 traffic from a radio (Rigol oscilloscope, 1 ms/div, 1 V/div): the
MAX3232 output, and GPIO 9 behind R5 3.3 kΩ and R6 6.8 kΩ. Both traces show the same bit pattern with clean edges and about 1.5 % overshoot; the
narrowest pulse is 100 µs (9600 baud).

### MAX3232 RXD (TTL side, 5 V supply)

High 4.76 V (Vtop), low ≈ 0 V.

![MAX3232 RXD output on the oscilloscope: high 4.76 V, low about 0 V](measurements/scope-max3232-rxd-5v.jpg)

### GPIO 9 (behind the divider, ESP32-S3 at 3.3 V)

High 3.28 V (Vtop), peak 3.44 V, low 0.14 V. The ESP32 input needs at least 0.75 × VDD = 2.475 V for high and
at most 0.25 × VDD = 0.825 V for low, and tolerates up to VDD + 0.3 V.

![GPIO 9 behind the 3.3 kΩ / 6.8 kΩ divider on the oscilloscope: high 3.28 V, low 0.14 V](measurements/scope-gpio9-divider-3k3-6k8.jpg)

The GPIO mapping is the same as in [`firmware/config_pins.h`](../../../../firmware/config_pins.h).
Questions are welcome: [open a build enquiry](https://github.com/jewelux/Talking-Remote-Controller-LX1WJ/issues/new?template=build-enquiry.yml).

# Hardware

> [!IMPORTANT]
> **The current reference build is the Mini-HamTRC V2, documented on the `development` branch.**
> The old SD-card firmware and the original board of the large enclosure (with SD module) are archived in the release [v3.5.8-sd-final](https://github.com/jewelux/Talking-Remote-Controller-LX1WJ/releases/tag/v3.5.8-sd-final).
> A step-by-step build page written for screen readers is at [lx1wj.eu – Build a Mini-HamTRC](https://lx1wj.eu/hamtrc/mini-review/index-en.html).
> Questions are welcome: [open a build enquiry](https://github.com/jewelux/Talking-Remote-Controller-LX1WJ/issues/new?template=build-enquiry.yml).

| Folder | Board | Status |
|---|---|---|
| [`v1-hamtrc/`](v1-hamtrc/) | HamTRC – large enclosure (12 V input, internal DC-DC module): pin wiring. Schematic, PCB and photos of the original board with SD module are in the archive release [v3.5.8-sd-final](https://github.com/jewelux/Talking-Remote-Controller-LX1WJ/releases/tag/v3.5.8-sd-final); a board without SD will be documented here | current (wiring) |
| [`v2-mini-hamtrc/`](v2-mini-hamtrc/) | HamTRC V2 – Mini-HamTRC, compact board, external 5 V on J5; KiCad project in [`MiniHamTRC-V2-KiCad/`](v2-mini-hamtrc/MiniHamTRC-V2-KiCad/) | current reference build (`development` branch) |
| [`line-out/`](line-out/) | Optional 3.5 mm line out for demo units (MAX98357A bridged output) | proposed, not yet built |
| [`proto-pcbs/`](proto-pcbs/) | Photos of early prototype boards without SD card (proto0, proto1) | reference |

The hardware is evolving. Each board folder contains a wiring description; the Mini-HamTRC also has
the schematic and PCB layout, a bill of materials and its KiCad source files.
The GPIO mapping is defined in [`firmware/config_pins.h`](../../firmware/config_pins.h).

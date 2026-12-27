# Talking Remote Controller LX1WJ QuickStart

This is the shortest technical path for the current firmware line **V3.5.8**.

## Basic Setup

**Computer connection:** flashing and the console use the ESP32-S3 board's UART socket (USB-serial
chip; on the Mini marked "PC"), 115200 baud. The native USB socket ("TRX") is reserved
for USB radios in a later firmware version; do not connect the computer there.

1. Install the speech synthesizer library [WrenTTS](https://github.com/HegrJan/WrenTTS) v0.1.0:
   download the source code ZIP of that release and add it in the Arduino IDE with Sketch,
   Include Library, Add .ZIP Library.
2. Open `firmware/TalkingRemoteControllerLX1WJ_V3_5_8.ino` in Arduino IDE.
3. Build for the intended ESP32-S3 target with the ESP32 Arduino core 3.x or newer
   (Boards Manager: esp32 by Espressif Systems).
4. After the upload, write the male and female voice: download `WrenTTS.bin` from the same WrenTTS
   release and write it with esptool, with your own port:
   `esptool --chip esp32s3 --port COM5 --baud 921600 write-flash 0x810000 WrenTTS.bin`.
   It stays there until the whole flash is erased, which the Arduino IDE does on every upload
   with "Erase All Flash" enabled. Without it the controller speaks with espeak's own voices.

The radio profiles are built into the firmware; no SD card is needed.

## Browser Update

The matching online update package is published as HAMTRC V3.5.8 on `lx1wj.eu`.
Current V3.5.8 firmware answers the updater probe `HAMTRC?` with an `LX1WJ-HAMTRC`
signature and the firmware version, so the checked update path can reject a wrong
COM port before flashing starts.

## Operating Model

- The keypad works in banks.
- A short press usually asks or reads.
- A long press usually changes something.
- `D` confirms.
- `#` cancels.
- New key presses interrupt speech immediately.

## If You Need More

- Practical user help: [user-guide.md](user-guide.md)
- Technical build and test notes: [builder-guide.md](builder-guide.md)
- Current radio support state: [docs/radio-support-matrix.md](docs/radio-support-matrix.md)

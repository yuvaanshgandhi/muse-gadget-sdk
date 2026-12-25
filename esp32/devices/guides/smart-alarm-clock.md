# Smart Alarm Clock ESP32

Classic ESP32 (`ESP32-D0WD-V3`, 4 MB flash, no PSRAM) wired to a WeAct / Good Display 4.2" 400×300 black-and-white e-paper panel (`GDEY042T81`, `SSD1683` controller).

## Wiring
- E-paper SPI3: `SCK=18`, `MOSI=23`, `CS=5`, `DC=17`, `RST=16`, `BUSY=4` (active HIGH)
- Pairing / reset button (on-board `BOOT`): `GPIO 0` (active LOW, internal pull-up)
- USB-UART console: `115200` baud (`CP2102`)

## Usage
- Appears in the Muse app as `MuseGadget-Disp-XXXXXX`.
- When prompted, press the on-board `BOOT` button (`GPIO 0`) to confirm pairing.
- Hold `BOOT` for 5 seconds to reset pairing.
- Supports `display.draw_file` / `display.draw_url` (400×300, 1-bit B/W dithered) and `display.show_animation` to restore the status screen.
- No PSRAM: home-network tunnel and audio/voice are disabled. Single-app 4 MB flash layout: USB flashing only (no OTA).

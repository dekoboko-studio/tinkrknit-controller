 # TinkrkniT Controller

Firmware for a USB controller that lets [TinkrkniT](https://tinkrknit.com)
knit patterns on a Silver Reed or Knitmaster electronic flatbed knitting
machine. It plugs into the machine's DIN socket and selects needles row by
row as the carriage passes. Only the Silver Reed SK840 has been tested so far.

**The user guide is at <https://tinkrknit.com/guide/>.** It covers which
machines are compatible, building and wiring the controller, uploading this
firmware, and knitting with it. Read the compatibility section before
connecting anything to your machine.

## Supported hardware

The same sketch builds for two controllers. The board you pick in the
Arduino IDE decides which pin map is compiled, so there's nothing to edit.

| Controller | Chip | Arduino board |
|---|---|---|
| TinkrkniT controller PCB v2 (USB-C, BOOT and RESET buttons, JST connectors) | ESP32-S3-WROOM-1 | **ESP32S3 Dev Module** |
| Hand-wired build on an ESP32 DevKit | Classic ESP32 | **ESP32 Dev Module** |

## What's here

| File | What it is |
|---|---|
| [silver_reed_controller_esp32.ino](silver_reed_controller_esp32/silver_reed_controller_esp32.ino) | The firmware sketch. Both pin maps are near the top. |
| [component_list.md](silver_reed_controller_esp32/component_list.md) | Every part on the hand-wired (classic ESP32) circuit, with values. |
| `firmware/` | Compiled images for both boards, which TinkrkniT downloads to update a controller. |

## Updating the firmware

A controller on version 1 or later updates from TinkrkniT: connect it on the
Knit screen in Chrome or Edge, and an **Update firmware** button appears when a
newer release is out. For a new or older board, upload it as below.

## Uploading the firmware

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and the
   ESP32 board package (*Boards Manager*, search "esp32" by Espressif).
2. Install the **Adafruit SSD1306** and **Adafruit GFX** libraries
   (*Library Manager*).
3. Open `silver_reed_controller_esp32/silver_reed_controller_esp32.ino`.
4. Choose the board and settings for your controller, then the
   controller's port, and upload.

**PCB v2 (ESP32-S3).** Board **ESP32S3 Dev Module**, with these *Tools*
settings:

| Setting | Value |
|---|---|
| USB CDC On Boot | **Enabled** (the USB-C socket is the board's only serial port; the sketch won't compile without it) |
| USB Mode | Hardware CDC and JTAG (the default) |
| Flash Size | 8MB (64Mb) |
| PSRAM | Disabled |

Plug the board in with USB-C. It normally uploads without touching the
buttons. If the port doesn't appear or the upload can't connect, hold
**BOOT**, press and release **RESET**, then release **BOOT** and upload again.
USB alone powers the board for flashing. The solenoids only work with the
16 V supply connected.

**Hand-wired build (classic ESP32).** Board **ESP32 Dev Module**, default
settings.

Then open TinkrkniT in Chrome or Edge and connect from the Knit screen. The
guide has the details.

> **ESP32 pins are not 5V tolerant.** On a hand-wired build, pull the
> carriage signal lines up to 3.3V, never 5V, as the component list shows.
> PCB v2 already has 3.3V pull-ups and series resistors on those lines.

## License

MIT, see [LICENSE](LICENSE). The TinkrkniT name and logo are not covered by
it: a modified version should have its own. Credits are in [NOTICE](NOTICE).
This firmware is based on
[silver-reed-write](https://github.com/knitscape/silver-reed-write) by
knitscape.

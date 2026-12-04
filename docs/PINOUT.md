# Pinout — ESP32-2432S028R ("CYD")

Pin assignments used by SquachWatch-CYD. Verified against the most
common Sunton "USB-C" revision of the board. Other CYD revisions
may differ — check your board's silkscreen and the
[witnessmenow/ESP32-Cheap-Yellow-Display](https://github.com/witnessmenow/ESP32-Cheap-Yellow-Display)
repo for variants.

## TFT (ILI9341 / ILI9342C) — VSPI bus

| Signal | GPIO |
|---|---|
| MOSI   | 27   |
| SCLK   | 14   |
| CS     | 15   |
| DC     |  2   |
| RST    |  4   |
| BL (backlight, PWM) | 21 |

## Touch (XPT2046) — HSPI bus

| Signal | GPIO |
|---|---|
| CS     | 33   |
| IRQ    | 36   |
| MOSI   | 32   |
| MISO   | 39   |
| SCLK   | 25   |

## SD card — VSPI bus (shared with TFT)

| Signal | GPIO |
|---|---|
| CS     |  5   |
| MOSI   | 23   |
| MISO   | 19   |
| SCLK   | 18   |

The SD card shares `MOSI` and `SCLK` with the TFT. The firmware
selects between them via their respective `CS` lines. The SD card
is optional — if no card is inserted at boot, the firmware just
skips SD logging and everything else works.

## DIYmalls 2.8" — JC2432W328C

The JC2432W328C uses the shared `cyd` / `cyd-fast` firmware, but its
touchscreen and backlight wiring differ from the original resistive CYD.
The display pins are the ST7789 CYD pins above; the touchscreen and
backlight below are the JC2432W328C assignments used by the firmware. See
[the board guide](DIYMALLS-28.md) for support and battery limitations.

### Capacitive touch — CST816/CST820 family, I²C

| Signal | GPIO / value |
|---|---:|
| SDA | 33 |
| SCL | 32 |
| Reset | 25 |
| I²C address | `0x15` |
| Interrupt | Not used by firmware |

At startup, `cyd` and `cyd-fast` probe this I²C address. An answering
controller selects capacitive touch; otherwise the firmware initializes the
original CYD's XPT2046 resistive touchscreen on its separate SPI bus.

### Backlight

| Signal | GPIO |
|---|---:|
| Backlight, active-high PWM | 27 |

This replaces GPIO21 for the JC2432W328C only. The original CYD continues to
use GPIO21.

### microSD

The shared CYD firmware configures its SD card on the classic CYD's separate
SPI bus: SCK 18, MISO 19, MOSI 23, CS 5. The board has a microSD slot, but
mounting/logging on all JC2432W328C revisions still needs physical
verification.

### Battery, USB and other connectors

The board has a two-pin 1.25 mm BAT connector and a dedicated battery power
switch. The connector polarity and any battery-sense connection have not
been established from a JC2432W328C schematic or measurement. GPIO6–11 are reserved for flash on this classic ESP32. There is no JC2432W328C battery monitor in the current
firmware, and USB charging is not verified. A protected 1S LiPo only adds
cell protection; that is not evidence that the board provides compatible
charge management. Details are in [DIYMALLS-28.md](DIYMALLS-28.md).

The USB-C connector provides the board's USB/data connection and 5 V input.
The board also has a two-pin speaker connector, but its mapping and electrical
requirements have not been verified for this model; the shared CYD firmware
does not drive it.

## Spare GPIOs

The spare pins on the connectors are GPIO 22 and 35. GPIO 27 on CN1 is
also free, but the firmware drives it high at boot. GPIO 35 is input only.

The pins an older version of this list called unused are in use:

| GPIO | Used for |
|---|---|
| 0 | BOOT button |
| 1, 3 | USB serial console |
| 4, 16, 17 | status light (RGB LED) |
| 12, 13 | display bus |
| 21 | backlight |
| 26 | speaker |
| 34 | light sensor |
| 37, 38 | not on the connectors |

## GPS module (cyd-gps builds)

The `cyd-gps` and `cyd-ili9341-gps` builds read an ATGM336H GPS module at
9600 baud. Wire it like this:

| Module | CYD |
|---|---|
| TX  | GPIO 35 on P3 |
| VCC | 3.3V on CN1 |
| GND | GND on CN1 |
| RX  | not connected |

The module's RX is not connected, so the firmware cannot configure the
module. It runs on the module's defaults.

To check the build with no module, open the serial console at 2,000,000 baud:

- `GPS FAKE lat lon` sets a bench fix, for example `GPS FAKE -33.857 151.215`.
  The screens and the SD rows mark it FAKE, and it never sets the clock.
- `GPS STATUS` prints the sentence counts, the satellites and the position.
- `GPS OFF` clears the bench fix.

Wardriving: switch on WARDRIVE in Settings, or type `WARDRIVE ON` on the
console. With a real fix, the board writes every network and Bluetooth device
it hears to `/wigle-YYYYMMDD-HHMM.csv` on the SD card, named for the start of
the session in UTC. Upload that file to wigle.net as it is. A bench fix writes
nothing. Wardriving pauses when memory runs low, and detection keeps running.

## Sources

- [witnessmenow/ESP32-Cheap-Yellow-Display](https://github.com/witnessmenow/ESP32-Cheap-Yellow-Display) (MIT)
- [Fr4nkFletcher/ESP32-Marauder-Cheap-Yellow-Display](https://github.com/Fr4nkFletcher/ESP32-Marauder-Cheap-Yellow-Display)
- Sunton schematic for the ESP32-2432S028R (publicly available in
  the witnessmenow wiki).

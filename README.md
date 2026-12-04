# SquachWatch-CYD

> BLE / WiFi surveillance-device detector for the ESP32-2432S028R "Cheap Yellow Display".

SquachWatch-CYD listens on 2.4 GHz WiFi and Bluetooth for the wireless
signatures of Flock Safety cameras, Axon body cameras, recording glasses,
card skimmers, AirTags and other trackers, Remote ID drones, proximity
beacons and pentest hardware. It runs standalone on the bare CYD board:
no PC, no extra modules, just USB power.

The interface is a plain black-and-green terminal: list menus, a status
bar, and full-screen alert cards. There are no animations, mascots or games.

<p align="center">
  <img src="docs/screens.png" width="880"
       alt="Six screens: the home menu, a detection alert card, the detection log, settings, the LOCKED ON watch-list radar, and the human sensing view">
</p>

## What it detects

| Type | What | How |
|---|---|---|
| `FLOCK` | Flock Safety ALPR cameras | 49 WiFi OUI prefixes + `flock-` and bare `Flock` SSIDs + BLE names (Flock, Penguin, Pigvision, a bare ten-digit battery serial) + company ID `0x09C8` + Flock's own BLE service UUID |
| `AXON` | Axon body cameras, TASERs, LE equipment | 3 WiFi OUI + SSID prefixes `AB2-`/`AB3-`/`AB4-`/`AXON-` |
| `META` | Camera glasses: Ray-Ban Meta, Snap Spectacles | BLE service UUID `0xFD5F` + Meta / Luxottica / Snap company IDs |
| `SKIMMER` | Bluetooth card skimmers (HC-05/06/03, RN42, BT04-A) | BLE advertised-name match + SPP UUID `0x1101` + 3 OUI |
| `RAVEN` | Raven gunshot detector | Any service UUID from `0x3100` to `0x3500` |
| `AIRTAG` | Apple AirTag / Find My trackers | Company ID `0x004C` + Find My payload check |
| `DRONE` | Remote ID drones | Remote ID in BLE service data (`0xFFFA`) or a WiFi beacon vendor element, decoded per ASTM F3411: aircraft position, altitude, serial and operator location |
| `ALPR` | Motorola Solutions / Genetec plate readers | 7 WiFi OUI |
| `CAMERA` | Generic / covert IP cameras | 17 WiFi OUI (Wyze, Amazon, Tuya, Verkada, Avigilon, Axis, …) |
| `SAMSUNG_TAG` | Samsung Galaxy SmartTag / SmartTag+ | BLE service UUID `0xFD5A` |
| `GOOGLE_TAG` | Google Find My Device trackers | BLE service UUID `0xFEAA` |
| `TILE` | Tile BLE trackers | BLE service UUID `0xFEED` / `0xFEEC` |
| `RING` | Ring doorbells / cameras | 15 WiFi OUI |
| `DEAUTH` | WiFi deauthentication floods | Rate-detected: 12 deauth/disassoc frames in 3 s from one transmitter, 6 to broadcast, or 24 broadcast from any mix of senders |
| `EVILTWIN` | Rogue / spoofed access points | One SSID beaconing from two BSSIDs that disagree about encryption |
| `IBEACON` | Retail proximity beacons | Apple header `4C 00 02 15`. **Off by default** |
| `MY ALERT` | WiFi networks matching your own patterns | Settings → MY ALERTS |
| `HACKER` | Flipper Zero, Pwnagotchi, WiFi Pineapple, ESP deauthers | Flipper service UUIDs `0x3081`–`0x3083` and name; Pwnagotchi beacon payload; `Pineapple_` and `pwned` SSIDs |
| `LISTENER` | Smart speakers with microphones | Sonos OUI / company ID / UUID, HomePod "Hey Siri" block, `GoogleHome` setup hotspot. **Off by default** |

Every hardware prefix was checked against the IEEE registry. Confidence is
graded per signature (High / Medium / Low), and **ALERT FILTER** in Settings
sets the lowest confidence allowed to take over the screen. Provenance for
each signature is in [docs/DETECTIONS.md](docs/DETECTIONS.md).

## Hardware

| Board | Build | Notes |
|---|---|---|
| 2.8" CYD, ESP32-2432S028R, ST7789 panel | `cyd` / `cyd-fast` | The usual screen. `-fast` runs the display SPI at 80 MHz |
| 2.8" CYD, ESP32-2432S028R, ILI9341 panel | `cyd-ili9341` / `cyd-ili9341-fast` | Older batches. A solid white screen on `cyd` means you have this one |
| DIYmalls 2.8" JC2432W328C (capacitive) | `cyd` / `cyd-fast` | Touch controller detected at runtime. [docs/DIYMALLS-28.md](docs/DIYMALLS-28.md) |
| Either 2.8" CYD with a GPS module wired on | `cyd-gps` / `cyd-ili9341-gps` | Adds positions to the log and wardriving. Wiring in [docs/PINOUT.md](docs/PINOUT.md) |

## Install

**Web flasher:** open the project's flasher page in Chrome or Edge on a
desktop, pick the panel type, plug in and press INSTALL. Settings survive
updates.

**From source:**

```sh
git clone https://github.com/vector1one/SquachWatch-CYD
cd SquachWatch-CYD
pio run -e cyd -t upload
```

Use `-e cyd-ili9341` for the older panel. The first build fetches
TFT_eSPI, XPT2046 and NimBLE-Arduino. A step-by-step walkthrough is in
[docs/BUILD.md](docs/BUILD.md).

## Using it

1. Plug the board into USB. A text boot screen shows the version for about
   a second.
2. The home menu lists **DETECTIONS**, **BLE SCAN**, **WIFI SCAN**,
   **SQUAD** and **SETTINGS**. The top line counts devices live now, logged,
   and total. The bottom line shows the most recent catch.
3. **BLE SCAN / WIFI SCAN** list nearby devices or networks with signal
   strength. Hold a result to open its alert card. The WiFi sweep is passive
   and transmits nothing.
4. **DETECTIONS** is the log, one row per device, kept across restarts
   (about 1,800 sightings in flash). **CLR** wipes it.
5. When something is detected, an **alert card** takes the screen: the type,
   the device name and MAC, first and last seen, how many times, channel,
   confidence and signal. Its buttons are **HUNT**, **WATCH**, **SNOOZE**,
   **IGNORE** and **INFO**.

With a microSD card inserted, every detection is also appended to
`squachwatch-YYYYMMDD.log` as CSV: `time,type,rssi,mac,channel,vendor,name`
(plus `lat,lon,accuracy` on GPS builds).

### Alert controls

None of these stop scanning or logging; they only decide what takes over
the screen. TYPE FILTER is the exception: a type switched off is dropped.

| Control | Where | What it does |
|---|---|---|
| **IGNORE** | Alert card or a log row | That device never alerts again. Settings → IGNORED lists them |
| **SNOOZE** | Alert card | Ignore for 10 min, 30 min, 1 h or 4 h |
| **AUTO SNOOZE** | Settings | After 5 or 10 alerts, a device must come 7 dB closer than before to alert again |
| **ALERT FILTER** | Settings | ALL, MED+ or HIGH ONLY |
| **TYPE FILTER** | Settings | Whole detection types on or off |
| **MY ALERTS** | Settings | Up to eight WiFi name patterns (`*` and `?` wildcards) |
| **WATCH** | Alert card | The device gets **LOCKED ON** when it returns: a radar view with signal and trend, held until you tap it |
| **HUNT** | Alert card, log row or scan result | A signal gauge to walk the device down |
| **Spam floods** | Automatic | A storm of fake tags is reported once, then logged quietly |

### Human sensing

**Settings → HUMAN SENSING** turns the WiFi radio into a motion sensor. It
joins a saved network, pings the router fifty times a second and watches
how the signal changes. It takes about 15 seconds to learn an empty room.
The screen shows a spectrum waterfall, NOW / FLOOR / PEAK / MARGIN, a
30-second motion graph and a status line (CLEAR or PRESENCE). **RECAL**
re-learns the room and **SLEEP** turns the screen off. Detection pauses
while this screen is open. The motion model is ported from
[ESP32Marauder](https://github.com/justcallmekoko/ESP32Marauder)'s
CsiMotionModel (MIT).

### Wardriving (GPS builds)

**Settings → WARDRIVE** switches the GPS and the log on together. Networks
and Bluetooth devices seen with a fresh fix are written to a WiGLE CSV on
the SD card (`/wigle-YYYYMMDD-HHMM.csv`).

### Security and privacy

- **SECURITY**: a 4, 6 or 8-digit PIN with lock at boot, auto-lock, what
  alerts show while locked, and wipe after 10 wrong guesses.
- **DURESS PIN**: a second PIN that erases the log, squad data, ignore list
  and saved WiFi passwords, then restarts looking like a normal unlock.
- **PRIVACY MODE** (Settings → SYSTEM): masks MAC addresses and truncates
  names on screen, for screenshots and filming.

### Power

- **POWER SAVER**: screen timeout, dimming, idle frame rate, CPU clock and
  wake on alert.
- **BOOT button**: a short press turns the screen off (POCKET MODE); only
  another press turns it on. Alerts still light it. Hold for CHARGE MODE.

### Status light

The RGB LED on the back mirrors the screen: a slow breathe when idle, the
detection's colour while an alert is up, a double-blink for an unread
message. Configure it under **Settings → APPEARANCE → STATUS LIGHT**.

## Updating

| How | Where |
|---|---|
| **Over WiFi** | Settings → SYSTEM → UPDATE FIRMWARE. Joins a saved network and downloads the signed release for this build |
| **USB** | The web flasher, or `pio run -t upload` |
| **UPDATE SQUAD** | The same screen: tells squad boards in range to update themselves |

Over-the-air images are signed and checked against the board's build name.
A new version runs on trial: if it crashes in its first 30 seconds the board
rolls back. **WIFI NETWORKS** on the SYSTEM page stores up to six networks.

## SquachMesh

An optional, off-by-default BLE side channel between SquachWatch boards.

- **DETECT** is receive-only. **TRANSMIT** makes the board visible, and is
  gated behind a warning that a fixed broadcast identifier can be used to
  track you.
- **Messages**: boards that share a five-word phrase can send one of the
  ready-made lines or up to 48 typed characters. Messages are AES-128-CCM,
  keyed from the phrase with 20,000 rounds of PBKDF2.
- **ADD TO SQUAD**: join without typing. Both boards show the same four
  digits to compare, and the phrase is sent sealed under a one-time X25519
  key.
- **SQUAD**: the roster of up to sixteen boards that have shown your phrase.
- **HEADS-UP**: serious catches (Flock, Axon, skimmer, Raven, ALPR, deauth,
  evil twin, hacking gear) appear on squad boards as a short banner.
- **Fox hunt**: HUNT on the SQUAD screen points the signal gauge at a squad
  board.
- **UPDATE SQUAD**: one board tells the rest to install its version. Turn
  **REMOTE UPDATE** off under SECURITY to refuse.

A SquachMesh peer is recognised before the signature tables run, so two
boards never alert on each other.

## Project layout

```
SquachWatch-CYD/
├── platformio.ini          CYD build environments
├── docs/
│   ├── BUILD.md            build walkthrough
│   ├── DESIGN.md           interfaces and file layout
│   ├── DETECTIONS.md       per-signature provenance
│   ├── DIYMALLS-28.md      the capacitive 2.8" variant
│   ├── FAQ.md
│   └── PINOUT.md           CYD pin map, GPS wiring
├── include/                headers (state.h, signatures.h, theme.h, ui_*.h, ...)
├── src/                    firmware (main.cpp, detection.cpp, signatures.cpp, ui_*.cpp, ...)
├── test/                   host tests: make -C test
├── sim/                    PC emulator that compiles src/ against shims: make -C sim
└── web-flasher/            browser flasher, Bluetooth update page and emulator page
```

Render any screen on a PC:

```sh
make -C sim
cd sim && ./squachsim alert alert.png --frames 20
```

## License

GNU General Public License v3.0. See [LICENSE](LICENSE).

## Credits

- Flock Safety OUI research and the Flock and Raven signatures:
  [@NitekryDPaul](https://x.com/NitekryDPaul), DeFlockJoplin,
  [`colonelpanichacks/flock-you`](https://github.com/colonelpanichacks/flock-you) (MIT).
- AirTag payload check ported from [nyanBOX](https://github.com/jbohack/nyanBOX)
  by **jbohack** (MIT).
- GPS and wardriving on the CYD, and the SD log's dates: **jotra7**.
- HUMAN SENSING's motion model: [ESP32Marauder](https://github.com/justcallmekoko/ESP32Marauder)
  by **justcallmekoko** (MIT).
- Bug reports and testing: **rrahmani**, **bradshapiro59**, **philchamp51**,
  **Houdini**.

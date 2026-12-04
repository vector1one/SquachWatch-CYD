# Building SquachWatch-CYD

The friendliest possible walkthrough. If you have a CYD board and
a computer, you can flash this in about ten minutes.

Just want it on a board? The web flasher at
[squachwatch.com](https://squachwatch.com/) does it from a browser, no
toolchain needed. This page is for building it yourself. It walks
through the classic 2.8" CYD; other board builds use the environment
names in [Which build?](#which-build). The DIYmalls JC2432W328C shares
the CYD environments.

## What you need

- **ESP32-2432S028R** (the "Cheap Yellow Display" / CYD) — about $15
  on Amazon.
- A **USB-C cable** that supports data (some cables are charge-only —
  those won't work).
- A computer running **Windows, macOS, or Linux**.
- About **250 MB of free disk space** for the toolchain.

That's it. No soldering, no extra components.

## Install PlatformIO

**Option A — VS Code (recommended for beginners):**
1. Install [VS Code](https://code.visualstudio.com/).
2. Open VS Code → Extensions panel (`Ctrl+Shift+X` / `Cmd+Shift+X`).
3. Search for `PlatformIO IDE` and install it.
4. Restart VS Code when prompted.

**Option B — Command line:**
```sh
# macOS
brew install platformio

# Linux / WSL
pipx install platformio
# (or: python3 -m pip install --user platformio)

# Windows
pipx install platformio
```

## Get the code

```sh
git clone https://github.com/skizzophrenic/SquachWatch-CYD
cd SquachWatch-CYD
```

If you don't have `git`, you can also download a ZIP from GitHub
and unzip it.

## Install the USB driver (Windows only)

Most operating systems already know the CYD's CH340 / CP2102 USB
bridge. On Windows 7 or older, install the CH340 driver manually:
- [CH340 driver download](http://www.wch-ic.com/downloads/CH341SER_EXE.html)

## Which build?

Each panel variant has its own environment in `platformio.ini`:

| Environment | Board |
|---|---|
| `cyd-fast` | Original 2.8" CYD, ST7789 screen (ESP32-2432S028R), or DIYmalls 2.8" JC2432W328C; display at 80 MHz. The flasher's default for these options. |
| `cyd` | The same ST7789 boards at the stock display clock. Use it if `cyd-fast` gives you speckles or a white screen. Runtime touch detection selects capacitive touch on the JC2432W328C or resistive touch on the original CYD. |
| `cyd-ili9341` | Original 2.8" CYD with the older ILI9341 screen. The JC2432W328C uses ST7789 and should use `cyd` or `cyd-fast`. (`cyd-ili9341-fast` exists, but this panel usually can't keep up at 80 MHz.) |
| `cyd-gps` / `cyd-ili9341-gps` | Either 2.8" panel with a serial GPS module wired on (not on the flasher; see [PINOUT](PINOUT.md#gps-module-cyd-gps-builds)) |

The DIYmalls JC2432W328C does not need its own environment: `cyd` and
`cyd-fast` probe for its capacitive I²C touch controller at startup and fall
back to the original CYD's resistive touch when that controller is absent.
The named flasher option shares the existing ST7789 manifests.

**Don't know which 2.8" screen you have?** Nobody can tell from the
outside. Start with `cyd-fast`; a solid white screen means try `cyd`,
then `cyd-ili9341`.

## Build and flash

**From VS Code:**
1. Open the `SquachWatch-CYD` folder (File → Open Folder).
2. Click the PlatformIO sidebar icon (the alien-head).
3. Under "Project Tasks" → "cyd-fast" (or your board's environment) →
   "General" → click **Upload**.

**From the command line:**
```sh
pio run -e cyd-fast -t upload
```

Always name the environment with `-e`. A bare `pio run` builds the
default set (`cyd`, `cyd-ili9341`), and a bare `pio run -t upload`
would try to flash both to your one board.

The first build downloads the toolchain + libraries (~200 MB, takes
a few minutes). Subsequent builds are quick.

If asked to select a serial port, pick the one labeled
`USB-SERIAL CH340` (Windows), `/dev/cu.usbserial-*` (macOS), or
`/dev/ttyUSB0` (Linux).

The serial console on the CYD builds runs at **2,000,000 baud**
(`pio device monitor -e cyd-fast` picks that up from `platformio.ini`).
At 115200 it reads as garbage.

## First boot

The CYD will reboot and:
1. Ask for a **touch calibration**: five targets, tap and hold each
   for a second, then one more dot to check it landed. Boards updating
   from older firmware get a **SKIP** button that keeps the touch they
   had. Walk away and it carries on booting and asks again next time.
2. Show a plain text **boot screen** with the version for about a second.
3. On the very first boot, show the **colour check**: the words RED,
   GREEN and BLUE. If they don't match their colours, tap **INVERT**
   and **ORDER** until they do, then **DONE**.
4. Drop into the **home menu**: DETECTIONS, BLE SCAN, WIFI SCAN, SQUAD
   and SETTINGS, with live counts along the top.

That's it. You're running. Both checks can be redone later from
SETTINGS: **CALIBRATE TOUCH** and **CHECK COLORS**.

## Test it

To verify the detector works:
- Hold the CYD near **any BLE device** with the name `HC-05` or
  `HC-06` (an old BT speaker or a friend's Arduino). The `SKIMMER`
  alert should fire.
- Walk past a **Wyze, Hikvision or Axis** camera (`CAMERA`) or a
  **Ring** doorbell (`RING`). It should show up in the LOG.
- For Flock: walk past a Flock Safety ALPR (if you live in a city
  with them). Or use the [flock-spoof](https://github.com/0xD34D/flock-spoof)
  tool to broadcast a Flock probe request on a second ESP32.

If a microSD card is inserted (and FAT32-formatted), every detection
is also written to `squachwatch-<day>.log` on the card.

## Troubleshooting

### "A fatal error occurred: Failed to connect to ESP32"

The CYD isn't entering flash mode. Try:
1. **Hold the BOOT button on the back** of the CYD while plugging
   in the USB cable. Some boards need this to enter download mode.
2. **Try a different USB cable** — charge-only cables are the most
   common cause.
3. **Check the USB driver** (Windows): Device Manager → Ports (COM
   & LPT) → should show `USB-SERIAL CH340`. If it's missing, install
   the CH340 driver.
4. **Reduce upload speed** in `platformio.ini`: change
   `upload_speed = 921600` to `upload_speed = 115200`.

### Screen stays white / blank

Usually the wrong screen driver for your batch: flash `cyd` instead of
`cyd-fast`, and if it's still white, `cyd-ili9341` (see
[Which build?](#which-build)). Each environment pulls in its display
setup with `-include` in its `build_flags` in
[`platformio.ini`](../platformio.ini).

### "WiFi: Unknown" / detections not firing

The detection engine needs ~5–10 seconds to warm up after boot
(WiFi promiscuous mode + BLE scan initialization). If you walk past
a target immediately on boot, you may miss it.

### Out of memory / reboot loop

The **DIAGNOSTICS** screen shows free heap, the largest free block and
the last crash. After a crash the splash also holds for a few seconds
with the crash on it. Those are the things to put in a bug report.

## For developers

- **Host tests:** `make -C test` builds and runs the decoder and logic
  tests on your computer (just `g++` and `make`). CI runs them on every
  push to master and on pull requests.
- **Emulator:** `sim/` runs the firmware's real UI code on a PC and
  writes PNGs, so a screen change doesn't need a flash. See
  [sim/README.md](../sim/README.md); on Windows it runs inside WSL.
- **One `pio run` at a time.** Two builds running at once can wipe
  each other's `.pio/build` folders.

## Next steps

- **Change the accent colour**: the palette is in `src/theme.cpp`
  (`applyPalette`); every screen draws from it.
- **How long a sighting stays live**: `STALE_MS` (60 seconds) in
  `include/detection.h`. Some Flock cameras only probe every 30+
  seconds, so don't drop it much lower.
- **Add a new signature**: append to `kOuiTable` in
  `src/signatures.cpp`, with the matching `DetectionType` from
  `include/state.h` and a confidence grade (see
  [DETECTIONS.md](DETECTIONS.md)). Run `make -C test` — it checks for
  duplicate prefixes and labels too long for the screen — then
  re-flash.

# FAQ

## What is it?

Firmware that turns a 2.8" ESP32 "Cheap Yellow Display" (ESP32-2432S028R)
into a pocket detector for surveillance hardware: Flock and other plate
readers, body cameras, camera glasses, card skimmers, trackers, Remote ID
drones and pentest tools. It listens on 2.4 GHz WiFi and Bluetooth and
shows what it finds. The full list is in the [README](../README.md#what-it-detects).

## Which board do I need?

The ESP32-2432S028R. It ships with either an ST7789 or an ILI9341 panel
depending on the batch, and there is a build for each. The DIYmalls
JC2432W328C (capacitive touch) uses the ST7789 build. Optional extras: a
microSD card for CSV logs, and a serial GPS module for the `-gps` builds
(wiring in [PINOUT.md](PINOUT.md#gps-module-cyd-gps-builds)).

## How do I install and update it?

Use the web flasher in Chrome or Edge on a desktop, or build it yourself
with PlatformIO ([BUILD.md](BUILD.md)). Once installed, **Settings → SYSTEM
→ UPDATE FIRMWARE** updates over a saved WiFi network. Settings are kept
across updates.

## Does it transmit anything?

A little. Everything that goes out:

| What | When | How to stop it |
|---|---|---|
| Bluetooth scan requests (active scanning, to get device names) | While detecting, only when the room is quiet | No switch |
| A short WiFi connection at boot to check for updates and set the clock | Every boot, only with a saved network | **UPDATE CHECK** off (Settings → SYSTEM), or remove saved networks |
| WiFi for an update | Only when you start one or accept a squad update | Don't start one; **REMOTE UPDATE** off |
| SquachMesh adverts (fixed address and board name, every 1.5 s) | Only with **TRANSMIT** on | Off by default |
| HUMAN SENSING pings to your router | Only while that screen is open | Leave the screen |

The WiFi detector and the manual WiFi scan are passive: they send no probe
requests. `tools/check_emissions.sh` fails the build if a scan becomes
active without a documented reason.

## What does it store?

- **The log**: about 1,800 sightings in flash, kept across restarts. CLR on
  the log screen clears it.
- **microSD**: a daily CSV file of detections, if a card is inserted. GPS
  builds with WARDRIVE on also write a WiGLE CSV.
- **Settings**: the ignore list, up to six saved WiFi networks, and the
  SquachMesh phrase and key if you use it.

Nothing leaves the board unless you plug it in and ask for it.

**Settings → SECURITY** adds a PIN (4, 6 or 8 digits), auto-lock, lock at
boot, a **DURESS PIN** that wipes the log, squad data, ignore list and WiFi
passwords while appearing to unlock normally, and **WIPE AFTER 10** wrong
guesses. A PIN stops someone picking the board up. It does not stop someone
reading the flash over USB.

## An alert came up. What does it mean?

One device matched one signature. The card shows the type and verdict
(NEW, MET BEFORE, FOLLOWING), the places and times it has been heard, its
name and MAC, first and last seen, channel, confidence and a signal meter.
Tap to dismiss, or use **HUNT**, **WATCH**, **SNOOZE**, **IGNORE** or
**INFO**.

## False positives

Confidence is graded per signature. Several Flock WiFi prefixes belong to
chip makers whose parts are in many other devices, so those matches are
Low. Set **ALERT FILTER** to MED+ or HIGH ONLY to stop Low matches taking
over the screen; they are still logged. Your own AirTag or doorbell is a
true positive every time: IGNORE it. AirPods can occasionally match as
AIRTAG; see [DETECTIONS.md](DETECTIONS.md).

## Touch or display problems

- **Taps land in the wrong place:** Settings → SYSTEM → CALIBRATE TOUCH.
  To reset a bad calibration, hold a finger on the screen during boot when
  prompted.
- **Solid white screen:** flash again without 80 MHz. Still white? Flash the
  other panel build (ILI9341 instead of ST7789, or the reverse).
- **Wrong colours:** Settings → SYSTEM → CHECK COLORS, then toggle INVERT and
  ORDER until red, green and blue are right.

## Is this legal?

It receives radio that devices already broadcast in public. It does not
join other people's networks or decrypt traffic. Laws vary: check yours.

## Bugs and contributing

Open an issue with the detection type, confidence, the first half of the
MAC, the device name if any, and what the device actually was. Turn on
**PRIVACY MODE** before photographing the screen. The project is GPL-3.0.

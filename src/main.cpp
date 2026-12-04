// SquachWatch-CYD — main firmware
// Wires the state machine (DESIGN.md §9) across the UI modules
// and the DetectionEngine.

#include <Arduino.h>
#include "serial_flush.h"
#include <SPI.h>
#if defined(ESP32)
#include <SD.h>          // the Cardputer's card; the emulator has none
#endif
#include <Wire.h>
#include <TFT_eSPI.h>
#include "sound.h"          // the Freenove S3 speaker; no-ops everywhere else
// The software "hold BOOT to power off" feature (cbdPowerOff) deep-sleeps the
// chip with an ext0 BOOT wake. It is built for the battery boards with no
// hardware power switch -- the Freenove S3 pair and the T-Deck -- and rides on
// SQW_BOOT_POWEROFF (defined in sound.h, which gates it to those boards). The
// Waveshare C5 3.5" is a speaker board too, but it has a PWR button + AXP2101
// PMU (so it needs no software off) and is a RISC-V C5 with NO ext0 wakeup
// (esp_sleep_enable_ext0_wakeup does not even exist there), so sound.h leaves
// it SQW_BOOT_POWEROFF 0: audio stays on SQW_SPEAKER, but the power-off path,
// the power diary and the wake-restart all ride on SQW_BOOT_POWEROFF and so
// compile out on the C5. detection.cpp's BOOT_STAGE follows the same flag.
#define SQW_PUSH_ROWS() FramePush::lastRows()
#if defined(SENSE_CYD_APP)
// HUMAN SENSING: WiFi motion sensing on the CYD's own radio (include/sense_cyd.h).
#include "sense_store.h"
#include "ui_sensing_cyd.h"
#include "sense_cyd.h"
// A board with no PSRAM (the 2.8" CYD) cannot run HUMAN SENSING with the
// Bluetooth stack up: about 9 KB is left in one piece, the spectrum buffer
// fails and the join is refused (issue #175, 2026-11-30). There, HUMAN
// SENSING runs on a boot without Bluetooth: opening the screen restarts into
// it (Settings::sensing() brings the screen back), and leaving restarts with
// Bluetooth on again. Never torn down live: a NimBLE re-init that fails for
// want of heap aborts. After PR #154's Ragnar link, which does the same.
// Not on the Tab5 (its Bluetooth is the C6's), and not in the web emulator,
// which compiles this file and has no board to restart.
//
// Where the frame buffer is the plain 8-bit full-screen one, no restart: the
// sensing screen draws in two half-height bands through the top half of it,
// and the bottom half is lent to the sensing buffers for the visit
// (include/sense_arena.h). That leaves the heap to the WiFi join with
// Bluetooth still up (measured 2026-12-02 on the soak board: Bluetooth takes
// 18 KB, sensing's own buffers 15 KB of what the join needs). Leaving may
// still restart, only when the join left the heap in pieces (the stop branch
// in loop()). Not the 3.5", whose frame buffer is already half a screen.
#if defined(ARDUINO_ARCH_ESP32) && !defined(TAB5)
#define SENSE_NO_BLE 1
#include "sense_arena.h"
#define SENSE_ARENA 1
static bool s_senseArenaOn = false;      // the frame buffer's bottom half is sensing's
static bool s_senseArenaVisit = false;   // this visit used it (checked on the way out)
static uint32_t s_senseHeapCheckAt = 0;  // when to look at the heap after such a visit
static bool senseArenaUsable();          // after `frame`, below
static bool senseNeedsNoBle() { return !psramFound() && !senseArenaUsable(); }
static bool s_senseNoBleBoot = false;   // this boot skipped Bluetooth for it
[[noreturn]] static void senseRestart(const char* why) {
    Serial.printf("[sense] restarting %s\n", why);
    Serial.flush();
    delay(200);
    ESP.restart();
    for (;;) {}
}
#else
#define SENSE_NO_BLE 0
#define SENSE_ARENA 0
#endif
#endif
#ifndef SENSE_ARENA
#define SENSE_ARENA 0
#endif
// The frame buffer forced into INTERNAL RAM on the boards whose blit reads it
// scattered (the CrowPanel's twitch, the Tab5's column-wise walk): plain
// calloc() of anything over CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL is served
// from PSRAM on a PSRAM core, so the threshold is raised around the one
// allocation. See the createSprite() calls below.
#define SQW_FRAME_FORCE_INTERNAL 0
// The 3.5" comes resistive (ESP32-3248S035R: touch on the display's own bus)
// and capacitive (ESP32-3248S035C: a GT911, the 3.2" capacitive's chip on the
// same pins). CYD35 is both, for the panel and its two-band drawing; CYD35R
// is the resistive one's touch, and CYD35C's touch is the 3.2" capacitive's.
#include <XPT2046_Touchscreen.h>
#include <Preferences.h>  // AWOK's own per-rotation touch-cal storage; see the AWOK block below pollTouch()'s globals
#include <esp_heap_caps.h>   // heap_caps_get_largest_free_block() -- diagnostics screen
#include <esp_system.h>      // esp_reset_reason() -- diagnostics screen
#if defined(ESP32)
#include <esp_sleep.h>       // deep sleep: the watch's heal cycle, the Freenove boards' POWER OFF
#include <driver/rtc_io.h>   // the pull-up that keeps BOOT high through that sleep
#include <esp_wifi.h>        // and WiFi stopped before it
#endif
// The core dump's own summary -- which task, and where. The emulator has
// neither header, and nothing to summarise.
#if __has_include(<esp_core_dump.h>)
#include <esp_core_dump.h>
#include <esp_ota_ops.h>
#define HAVE_COREDUMP_SUMMARY (CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH && CONFIG_ESP_COREDUMP_DATA_FORMAT_ELF)
#else
#define HAVE_COREDUMP_SUMMARY 0
#endif
// The whole NVS store, for a wipe that really erases -- see physicalNvsWipe().
// The emulator has no flash and gets the logical wipe instead.
#if __has_include(<nvs_flash.h>)
#include <nvs_flash.h>
#include <nvs.h>
#include <string>
#include <vector>
#define HAVE_NVS_ERASE 1
#else
#define HAVE_NVS_ERASE 0
#endif
#include <esp_heap_caps.h>
#include "ui_diagnostics.h"   // CrashReport, used by the breadcrumb below
#include "blackbox.h"
#include "gnss.h"
#if defined(CYD_GPS)
#include "sd_row.h"
static void cydGpsStart();
static void cydGpsTick(uint32_t now);
#endif
#include "privacy.h"
#include "wardrive.h"
#include "encounters.h"
#include "ui_bingo.h"
#include "bingo.h"
#include "dex.h"
#include "ui_dex.h"
#include "ui_cryptid_guide.h"
#include "regulars.h"
#include "places.h"
#include "notices.h"
#include "theme.h"            // the crash card on the splash
#include "clock.h"            // ...and the ten-minute IGNORE on it

// Written every second, read once on the next boot. RTC_NOINIT_ATTR is the
// point: it survives a software reset WITHOUT being zeroed on the way back
// up, which is exactly what a post-mortem needs and what a normal static
// cannot do. The magic is how we tell a real breadcrumb from whatever was in
// RTC RAM after a cold boot.
static const uint32_t CRUMB_MAGIC = 0x5175A0FEu;
RTC_NOINIT_ATTR static struct {
    uint32_t magic;
    uint32_t uptimeMs;
    uint32_t heapFree;
    uint32_t heapBlock;
    uint32_t lifetime;
    uint8_t  screen;
} g_crumb;
// Why this boot happened, for the black box's boot record.
static esp_reset_reason_t g_resetReason = ESP_RST_UNKNOWN;

// Snapshotted at boot, before the live breadcrumb starts overwriting it.
static CrashReport g_lastCrash = {};

// A wipe restarts the board -- see performWipe() -- and this says how it is to
// come back: unlocked and straight to the main screen after a duress PIN or a
// forgotten-PIN wipe, so the unlock looks like an unlock; locked after the
// tenth wrong guess. RTC RAM survives the restart and nothing else, and it is
// only believed after a software reset, never after a power-on.
static const uint32_t WIPEBOOT_MAGIC = 0x57A1E000u;
enum class WipeBoot : uint8_t { NONE, UNLOCKED, LOCKED };
RTC_NOINIT_ATTR static uint32_t g_wipeBoot;
// The boot update check ran and the frame buffer then failed to allocate:
// restart once without the check rather than run on with no frame buffer.
// Same RTC-memory shape as the wipe flag, and believed only after a software
// reset.
static const uint32_t CHKSKIP_MAGIC = 0x5C1BB00Cu;
RTC_NOINIT_ATTR static uint32_t g_bootCheckSkip;
static bool takeBootCheckSkip() {
    const uint32_t v = g_bootCheckSkip;
    g_bootCheckSkip = 0;
    return esp_reset_reason() == ESP_RST_SW && v == CHKSKIP_MAGIC;
}
#if SQW_BOOT_POWEROFF
// The Freenove boards' wake from POWER OFF restarts once, at the very top of
// setup(), before anything runs. A deep-sleep wake brings the native USB port
// up as a new device while the boot carries on, and with nothing on the other
// end reading it -- a charger, or a computer with no serial monitor open --
// the boot hung starting WiFi, every time: 10 wakes out of 10 on the 3.5"
// (NAPTEST, 2026-10-12), and none at all with a monitor reading the port.
// Stopping the radios before sleep, a timer-only sleep and wiping the radio
// calibration all changed nothing. A software restart leaves the USB port as
// it is, and the boot after one has never hung. The word carries what woke
// it, so the boot still knows it was a wake.
static const uint32_t WAKERESTART_MAGIC = 0x3A4E0000u;
RTC_NOINIT_ATTR static uint32_t g_wakeRestart;
static bool s_wokeFromOff  = false;   // this boot is POWER OFF's wake, by way of that restart
static uint8_t s_offWakeCause = 0;
static void takeWakeRestart() {
    const uint32_t v = g_wakeRestart;
    g_wakeRestart = 0;
    s_wokeFromOff  = esp_reset_reason() == ESP_RST_SW && (v & 0xFFFFFF00u) == WAKERESTART_MAGIC;
    s_offWakeCause = (uint8_t)(v & 0xFF);
}
#endif
static WipeBoot takeWipeBoot() {
    const uint32_t v = g_wipeBoot;
    g_wipeBoot = 0;
    if (esp_reset_reason() != ESP_RST_SW) return WipeBoot::NONE;
    if ((v & 0xFFFFFF00u) != WIPEBOOT_MAGIC) return WipeBoot::NONE;
    const uint8_t m = (uint8_t)(v & 0xFF);
    if (m == (uint8_t)WipeBoot::UNLOCKED) return WipeBoot::UNLOCKED;
    if (m == (uint8_t)WipeBoot::LOCKED)   return WipeBoot::LOCKED;
    return WipeBoot::NONE;
}

static void crashReportInit() {
    const esp_reset_reason_t r = esp_reset_reason();
    g_resetReason = r;
#if SQW_BOOT_POWEROFF
    takeWakeRestart();
    if (s_wokeFromOff) g_resetReason = ESP_RST_DEEPSLEEP;   // what it really was
#endif
    const bool panicked = (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT ||
                           r == ESP_RST_TASK_WDT || r == ESP_RST_WDT);
    // A magic that survived with garbage behind it -- 31 days up and 20 MB
    // free, on a photo -- is RTC RAM that half-survived a power dip.
    if (g_crumb.magic == CRUMB_MAGIC &&
        (g_crumb.uptimeMs > 30UL * 24 * 3600 * 1000 || g_crumb.heapFree > 400000)) g_crumb.magic = 0;
    if (panicked && g_crumb.magic == CRUMB_MAGIC) {
        g_lastCrash.valid     = true;
        g_lastCrash.uptimeMs  = g_crumb.uptimeMs;
        g_lastCrash.heapFree  = g_crumb.heapFree;
        g_lastCrash.heapBlock = g_crumb.heapBlock;
        g_lastCrash.lifetime  = g_crumb.lifetime;
        g_lastCrash.screen    = g_crumb.screen;
    }
#if HAVE_COREDUMP_SUMMARY
    // The resets that write a core dump are the panics and the two watchdogs
    // that panic -- not the RTC watchdog, after which the dump in flash is an
    // earlier crash's. The summary is what the esp-coredump tool leads with.
    if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT) {
        // On the stack: it is read once, here, and ~200 bytes of BSS for
        // the life of the board would be paying for it forever.
        esp_core_dump_summary_t s;
        if (esp_core_dump_get_summary(&s) == ESP_OK) {
            g_lastCrash.haveDump = true;
            strncpy(g_lastCrash.task, s.exc_task, sizeof g_lastCrash.task - 1);
            g_lastCrash.task[sizeof g_lastCrash.task - 1] = '\0';
            g_lastCrash.pc    = s.exc_pc;
#if CONFIG_IDF_TARGET_ARCH_RISCV
            // Both of these structs are architecture-specific, and the RISC-V
            // ones share no field names with the Xtensa ones -- see
            // espcoredump/include/port/riscv/esp_core_dump_summary_port.h.
            // The Xtensa exc_cause/exc_vaddr pair is mcause/mtval here.
            g_lastCrash.cause = s.ex_info.mcause;
            g_lastCrash.vaddr = s.ex_info.mtval;
            // No backtrace, and not because this is unfinished. RISC-V has no
            // windowed register ABI, so a backtrace cannot be walked on the
            // device at all: the IDF stores a raw stack dump instead and
            // expects GDB or the ELF to turn it into frames on a host. The
            // crash screen therefore shows task, PC, cause and address on this
            // board and no frames, which is the truth rather than a gap.
            g_lastCrash.btN = 0;
#else
            g_lastCrash.cause = s.ex_info.exc_cause;
            g_lastCrash.vaddr = s.ex_info.exc_vaddr;
            // The backtrace usually starts at the faulting PC itself; the
            // frames above it are the ones worth the screen space.
            uint32_t i = (s.exc_bt_info.depth && s.exc_bt_info.bt[0] == s.exc_pc) ? 1 : 0;
            uint8_t  n = 0;
            for (; i < s.exc_bt_info.depth && i < 16 && n < 4; i++) g_lastCrash.bt[n++] = s.exc_bt_info.bt[i];
            g_lastCrash.btN = n;
#endif
            char running[APP_ELF_SHA256_SZ] = { 0 };
            esp_ota_get_app_elf_sha256(running, sizeof running);
            g_lastCrash.dumpOlder =
                strncmp((const char*)s.app_elf_sha256, running, sizeof running - 1) != 0;
        }
    }
#endif
    g_crumb.magic = CRUMB_MAGIC;
}

// Once a second is plenty: this is for telling a slow heap death from a
// sudden one, and a second's resolution answers that.
static void crashCrumbTick(uint32_t now, uint32_t lifetime, uint8_t screen) {
    static uint32_t last = 0;
    if (now - last < 1000) return;
    last = now;
    g_crumb.uptimeMs  = now;
    g_crumb.heapFree  = ESP.getFreeHeap();
    // INTERNAL SRAM, and it has to be asked for: MALLOC_CAP_8BIT alone also
    // matches PSRAM on the boards that build with -DBOARD_HAS_PSRAM, and the
    // call hands back the larger of the two pools' blocks -- which there is
    // always PSRAM's megabytes. This is the one number read AFTER a panic, on
    // the splash card, on DIAGNOSTICS and in the black box, and the whole
    // point of it is to say whether the board died of a fragmented heap. A
    // PSRAM board was recording a figure that could not fall however little
    // internal SRAM was left, so it answered "not heap" to every crash,
    // including the heap ones.
    //
    // It also has to match the line above it. ESP.getFreeHeap() on this core
    // is heap_caps_get_free_size(MALLOC_CAP_INTERNAL), so heapFree was already
    // internal -- the pair was an internal free size printed beside an
    // external largest block, two different pools read as one reading.
    //
    // See the long note at the top of src/detection.cpp for why the mask is
    // MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT and not MALLOC_CAP_INTERNAL alone.
    g_crumb.heapBlock = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    g_crumb.lifetime  = lifetime;
    g_crumb.screen    = screen;
}

// The crash, on the splash. DIAGNOSTICS has shown the last crash since
// v1.7.x, and a user in a boot loop cannot reach DIAGNOSTICS: the board
// dies before the menu. So on a boot after a panic the splash holds for
// nine seconds with the same lines in a box at the bottom, and a photo of
// the splash is the bug report.
static bool crashCardWanted() { return g_lastCrash.valid || g_lastCrash.haveDump; }
static const char* resetReasonName();
static void drawCrashCard(TFT_eSPI& t) {
    const int w = t.width(), h = t.height();
    const int lines = 1 + (g_lastCrash.haveDump ? 2 : (g_lastCrash.valid ? 1 : 0));
    const int bh = 8 + lines * 11;
    const int y0 = h - bh - 4;
    t.fillRoundRect(4, y0, w - 8, bh, 4, Theme::BG);
    t.drawRoundRect(4, y0, w - 8, bh, 4, Theme::RED);
    t.setTextSize(1);
    t.setTextWrap(false);
    t.setTextColor(Theme::RED, Theme::BG);
    int y = y0 + 4;
    char line[64];
    if (g_lastCrash.valid)
        snprintf(line, sizeof line, "LAST CRASH: %lum%02lus up, %lu free, %lu block",
                 (unsigned long)(g_lastCrash.uptimeMs / 60000), (unsigned long)((g_lastCrash.uptimeMs / 1000) % 60),
                 (unsigned long)g_lastCrash.heapFree, (unsigned long)g_lastCrash.heapBlock);
    else
        snprintf(line, sizeof line, "LAST RESET: %s", resetReasonName());
    t.setCursor(10, y); t.print(line); y += 11;
    if (g_lastCrash.haveDump) {
        snprintf(line, sizeof line, "IN: %s @ %08lX%s", g_lastCrash.task, (unsigned long)g_lastCrash.pc,
                 g_lastCrash.dumpOlder ? " (old fw)" : "");
        t.setCursor(10, y); t.print(line); y += 11;
        size_t o = snprintf(line, sizeof line, "BT:");
        for (uint8_t i = 0; i < g_lastCrash.btN && i < 4; i++)
            o += snprintf(line + o, sizeof line - o, " %08lX", (unsigned long)g_lastCrash.bt[i]);
        t.setCursor(10, y); t.print(line); y += 11;
    } else if (g_lastCrash.valid) {
        snprintf(line, sizeof line, "ON: screen %u, %lu detections", (unsigned)g_lastCrash.screen,
                 (unsigned long)g_lastCrash.lifetime);
        t.setCursor(10, y); t.print(line); y += 11;
    }
}
#include "state.h"
#include "theme.h"
#include "detection.h"
#include "clock.h"
#include "ui_desk.h"
#include "ui_zone.h"
#include "december.h"
#include "ui_wifinets.h"
#include "ui_myalerts.h"
#include "my_alerts.h"
#include "ui_boot.h"
#include "ui_clear.h"
#include "ui_alert.h"
#include "ui_log.h"
#include "ui_rawscan.h"
#include "ui_watchalert.h"
#include "ui_settings.h"
#include "ui_diagnostics.h"
#include "ui_hunt.h"
#include "ui_colorcheck.h"
#include "detection_info.h"
#include "info_card.h"
#include "trail.h"
#include "ui_diary.h"
#include "ui_outfit.h"
#include "pet.h"
#include "ui_outfit_unlock.h"
#include "ui_ignorelist.h"
#include "frame_push.h"
#include "draw_band.h"
#include "frame_prof.h"
#include "fast_sprite.h"
#if SQUACH_MESH
#include "ui_phone.h"
#include "ui_meshmenu.h"
#include "ui_meshwarn.h"
#include "meshtalk.h"
#include "ui_meshphrase.h"
#include "ui_meshcompose.h"
#include "meshtutor.h"
#include "ui_squad.h"
#include "ui_nudge.h"
#include "ui_squadupdate.h"
#include "ui_invite.h"
#include "meshmsg.h"
#endif
#include "ignore_list.h"
#include "ignore_list.h"
#include "ui_detfilter.h"
#include "ui_beaconwarn.h"
#include "ui_power.h"
#include "security.h"
#include "ui_security.h"
#include "squachy.h"
#include "cap_touch.h"
#include "touch_cal.h"
#include "settings.h"
#include "signatures.h"
#include "ota_core.h"
#include "ota_ble.h"
#include "ota_wifi.h"
#include "ui_update.h"
#include "ui_wifipass.h"
#include "ui_sysprops.h"
#if SQUACH_MESH
#endif
#include "status_light.h"
#include "ui_light.h"

// Two CYD board variants are supported from this one firmware:
//   - jczn_2432s028r (original): resistive XPT2046 touch on its own
//     dedicated SPI bus, backlight on GPIO21. Confirmed against
//     Espressif's official board-variant file for this exact board
//     (arduino-esp32 variants/jczn_2432s028r/pins_arduino.h):
//       display: DC=2 MISO=12 MOSI=13 SCK=14 CS=15 BL=21  (VSPI, via TFT_eSPI)
//       touch:   CS=33 IRQ=36 SCK=25  MOSI=32 MISO=39      (independent bus)
//   - JC2432W328C: capacitive CST816/CST820 touch over I2C, backlight
//     on GPIO27. Confirmed empirically against a physical unit: same
//     display driver/pins as above, touch chip answers at I2C 0x15 on
//     SDA=33/SCL=32 with a reset pulse on GPIO25.
// Both variants route their touch controller through the same
// GPIO25/32/33 trio (SPI vs I2C), so probing for the I2C chip at boot
// tells us which board this is — see setup().
//   - ESP32-3248S035R (3.5", built separately as env:cyd35): resistive
//     XPT2046 again, CS=33 sharing the *display's* SPI bus (SCK/MOSI/
//     MISO = 14/13/12) instead of getting a dedicated peripheral —
//     this board has no capacitive-touch chip at all, so the I2C probe
//     below is skipped entirely rather than just failing. Raw reads go
//     through TFT_eSPI's own touch accessors, same as AWOK below, not
//     the standalone XPT2046_Touchscreen library — a separate SPIClass
//     on the same physical bus as TFT_eSPI produced constant garbage
//     reads and a free-running IRQ when that was tried.
//   - AWOK 2.4" (Marauder V6.1, built separately as env:awok): resistive
//     XPT2046 sharing the display's VSPI bus like cyd35, read the same
//     way. The constructor still gets
//     built below regardless of board (it costs nothing unused), but
//     neither AWOK nor cyd35 ever calls touch.begin() or
//     touchSPI.begin() on it.
// Boards whose resistive touch chip shares the DISPLAY's SPI bus rather than
// getting a dedicated one. Two peripherals driving one set of pins is the
// thing this avoids: the XPT2046_Touchscreen library is never begin()'d on
// any of them, and raw reads go through TFT_eSPI's own accessors.
//
// Every board's raw values then go through the same TouchFit mapping (see
// pollTouch()). The two names below survive for what still differs:
//
//   TOUCH_ON_DISPLAY_BUS  -- AWOK. Reads through the same filter TFT_eSPI's
//     getTouch() applied (rawReadFiltered()), as the 3.5" does, and may have
//     an old TFT_eSPI calibration blob to convert for SKIP.
//
//   TOUCH_RAW_SHARED_BUS  -- the RL Phantom's resistive variant. A plain
//     pressure-gated raw read, and the 2.8"-style old calibration.
// Everything that is true of BOTH: no dedicated touch peripheral, so nothing
// ever calls touch.begin()/touchSPI.begin().
#if defined(TOUCH_ON_DISPLAY_BUS) || defined(TOUCH_RAW_SHARED_BUS)
    #define TOUCH_SHARES_DISPLAY_BUS 1
#endif

#if defined(CYD35R)
    #define TOUCH_SCK  TFT_SCLK
    #define TOUCH_MOSI TFT_MOSI
    #define TOUCH_MISO TFT_MISO
#elif defined(TOUCH_SHARES_DISPLAY_BUS)
    // No dedicated touch bus on AWOK — TFT_eSPI drives touch on the
    // display's own VSPI. Values below are placeholders so the compile
    // still works; the AWOK branches skip touchSPI.begin() entirely.
    #define TOUCH_SCK  TFT_SCLK
    #define TOUCH_MOSI TFT_MOSI
    #define TOUCH_MISO TFT_MISO
#else
    #define TOUCH_SCK  25
    #define TOUCH_MOSI 32
    #define TOUCH_MISO 39
#endif
// AWOK's user setup already #defines TOUCH_CS=21 (pulled in via the
// -include in platformio.ini) — awok_user_setup.h's TFT_eSPI touch
// path needs that value armed, so this can't unconditionally redefine
// it to 33 the way the other two boards share.
#ifndef TOUCH_CS
#define TOUCH_CS   33
#endif
#define TOUCH_IRQ  36
#define CAP_SDA    33
#define CAP_SCL    32
#define CAP_RST    25
// Backlight brightness (Settings menu): all three boards' backlight
// pins are driven at boot regardless of which one is actually wired
// (see the digitalWrite(HIGH) comment in setup() — same reasoning
// applies here), each on its own LEDC channel so ledcWrite can dim
// whichever one is real without needing to know which board this is.
// AWOK's BL sits on GPIO32; the other boards' pins (21, 27) are simply
// unused GPIOs on AWOK, so driving all three is harmless.
#define BL_PIN_ORIG 21
#define BL_PIN_CAP  27
#define BL_PIN_AWOK 32
#define BL_PIN_S3   45   // the T-Watch S3's and the Freenove S3's, both
#define BL_CH_ORIG  0
#define BL_CH_CAP   1
#define BL_CH_AWOK  2

// invertDisplay() sets an ABSOLUTE panel state -- it doesn't toggle
// relative to whatever TFT_INVERSION_ON/OFF a board's user-setup header
// set at compile time, it just overwrites it. That header define is
// therefore dead code for actually choosing a board's polarity -- a
// real bug found on real hardware (AWOK), several rounds of flipping
// the header setting with zero visible effect, before finding this is
// the actual control point. Settings::inverted() is a cosmetic
// per-user theme toggle, unrelated to a given panel's actual required
// polarity, so every invertDisplay() call XORs the two: this constant
// is the panel's own baseline, and the user's cosmetic toggle flips
// relative to it. File-scope (not local to setup()) so the Settings >
// INVERT row handler in loop() can use the same XOR instead of
// clobbering this baseline with an absolute call.
constexpr bool PANEL_NEEDS_INVERSION = false;

// TFT_eSprite::createSprite() no-ops (returns the existing buffer
// untouched) if the sprite is already created, so the only way to
// reuse an already-allocated buffer at a new width/height is to poke
// its own bookkeeping fields directly -- createSprite() itself does
// nothing more than this plus the calloc. Both are protected in
// TFT_eSPI/TFT_eSprite, reachable from a subclass. This only produces
// a *valid* buffer when the new w*h matches what was actually
// allocated -- true here because every rotation of a rectangular
// panel needs the same total pixel count (320x240 and 240x320 are
// both 76800 pixels), so one boot-time allocation covers every
// orientation forever and rotate never needs to free/realloc again.
// ...and it sits on FastSprite, which takes over the sprite's slow
// primitives; see fast_sprite.h.
class ResizableSprite : public FastSprite {
public:
    explicit ResizableSprite(TFT_eSPI* tft) : FastSprite(tft) {}
    void resizeInPlace(int16_t w, int16_t h) {
        if (!_created) return;
        _iwidth = _dwidth = _bitwidth = w;
        _iheight = _dheight = h;
        cursor_x = 0;
        cursor_y = 0;
        _sx = 0;
        _sy = 0;
        _sw = w;
        _sh = h;
        rotation = 0;
        setViewport(0, 0, _dwidth, _dheight);
        setPivot(_iwidth / 2, _iheight / 2);
    }
};

// ---- Globals ----
TFT_eSPI            tft = TFT_eSPI();
// All screens draw into this off-screen buffer, pushed to the physical
// display in one shot at the end of each loop(). Without it, every
// screen's erase-then-redraw sequence is briefly visible on real
// hardware — most noticeable as flickering text.
//
// cyd35 exception: at 320x480 this sprite needs ~150KB contiguous heap
// (8-bit), and that board's largest free block measured ~110KB on real
// hardware (no PSRAM, and WiFi/BLE fragment the heap before setup()
// even runs) -- createSprite() reliably fails there. Rather than a
// banded/partial-height rewrite of every draw call, cyd35 skips the
// double buffer entirely and draws straight to the panel via `canvas`
// below, accepting the erase/redraw flicker the buffer normally hides.
ResizableSprite     frame = ResizableSprite(&tft);
// A pointer, not a reference: confirmed on real hardware that
// re-createSprite()'ing `frame` after a rotation can fail even with
// generous total free heap (NimBLE/WiFi churn fragments it -- see the
// rotate handler in loop()). When that happens we permanently fail
// over to drawing straight into `tft` for the rest of the session,
// same tradeoff cyd35 already accepts by default -- which needs
// `canvas` to be reseatable at runtime, not bound once at startup.
    TFT_eSPI*        canvas = &frame;
XPT2046_Touchscreen touch(TOUCH_CS, TOUCH_IRQ);
// cyd35's touch bus IS the display's bus, shared via CS rather than a
// separate peripheral — see the CYD35 touch-init branch in setup(),
// which uses tft.getSPIinstance() instead of this object. A second,
// independent SPIClass(VSPI) pointed at the same pins TFT_eSPI already
// owns fights it at the GPIO-matrix level rather than sharing cleanly;
// touchSPI here is only ever used on the original (HSPI) board.
SPIClass         touchSPI(HSPI);
// Set once in setup() by probing for the capacitive controller —
// decides which branch pollTouch() takes for the rest of the run.
bool                usingCapTouch = false;
// Set false if a post-boot frame.createSprite() ever fails (rotate —
// see loop()). cyd35's CLEAR screen checks this to fall back from its
// banded render to direct-to-tft; the other board's `canvas` pointer
// gets reseated to &tft directly at the point of failure instead.
bool                frameBufferOk = true;
#if SENSE_ARENA
// The frame buffer HUMAN SENSING can borrow half of: the plain 8-bit sprite
// the size of the screen, pushed by FramePush (which takes a buffer and a
// row count, so the top half can go to either half of the panel).
static bool senseArenaUsable() {
    return frameBufferOk && canvas == &frame && frame.created() && frame.buf() &&
           frame.getColorDepth() == 8 && frame.bufW() == tft.width() && frame.bufH() == tft.height() &&
           (frame.bufH() & 1) == 0 && FramePush::available() && FramePush::enabled();
}
// Lent at the start of a visit, taken back once senseCydStop() and
// SenseStore::end() are done with it.
static void senseArenaTake() {
    const size_t half = (size_t)frame.bufW() * (size_t)(frame.bufH() / 2);
    SenseArena::set(frame.buf() + half, half);
    s_senseArenaOn = true;
    s_senseArenaVisit = true;
    // Anything drawn outside drawTwoBand (the screen-change glitch, a stray
    // overlay) is clipped to the top half from here on, so nothing paints
    // over what sensing keeps below it.
    frame.setRowCap(frame.bufH() / 2);
    frame.setViewportCapped(0, 0, frame.bufW(), frame.bufH());
    Serial.printf("[sense] buffers in the frame's lower half (%u bytes); Bluetooth stays on\n", (unsigned)half);
}
static void senseArenaGive() {
    if (!s_senseArenaOn) return;
    SenseArena::set(nullptr, 0);
    s_senseArenaOn = false;
    frame.setRowCap(0);
    frame.resetViewport();
    // What sensing kept there is not a picture. A screen entered through
    // senseArenaLeave() draws over it in its Init; one entered any other way
    // at least gets a blank lower half rather than noise.
    frame.fillRect(0, frame.bufH() / 2, frame.bufW(), frame.bufH() - frame.bufH() / 2, Theme::BG);
    FramePush::invalidate();
}
// Leaving the screen with the buffer lent out. Called first thing by the
// screens sensing exits to (the main screen, SETTINGS, WIFI ADD, the lock),
// so sensing lets go of the bottom half BEFORE the next screen's Init draws:
// that Init would otherwise be clipped to the top half. The loop's sensing
// block puts the detector back on its next pass, as it always has.
static bool s_senseLeftEarly = false;
static void senseArenaLeave() {
    if (!s_senseArenaOn) return;
    senseCydStop();
    SenseStore::end();
    senseArenaGive();
    s_senseLeftEarly = true;
}
#endif
#if SQW_PUSH_ASYNC
// The frame the push task is reading while the loop draws into `frame`'s
// own; the two trade places every pushFrame(). See FramePush::asyncSubmit().
static uint8_t*     s_frameB = nullptr;
// The screen the last pushed frame belonged to. A new one is carried across
// into the other buffer once (see pushFrame()).
static int          s_pushedState = -1;
#endif
DetectionEngine     engine;
AppState            state     = AppState::BOOT;
uint32_t            bootStart = 0;
uint32_t            alertStart= 0;
uint32_t            watchAlertStart = 0;
uint32_t            lastTouch = 0;
bool                prevTouchValid = false; // last frame's tp.valid, for true press/release edge detection (see loop())
DetectionType       lastAlertType = DetectionType::UNKNOWN;
Confidence          lastAlertConf = Confidence::HIGH_CONF;
uint32_t            lastAlertHits = 1; // times this exact MAC+type has ever matched — see Squachy's "seen before" reaction
int8_t              lastAlertRssi = 0; // signal strength of that hit — scales how hard Squachy reacts to it
const uint16_t      TOUCH_DEBOUNCE_MS = 200;
// The longest a touch can last and still be a tap on a list. A thumb that
// rests on a row for longer was reaching in to scroll, not choosing -- people
// kept opening rows they were only scrolling past -- so a long touch that
// never moved is spent, not acted on. Long presses that mean something (a
// LOG row's WATCH/HUNT) are timed separately and unaffected.
static const uint32_t TAP_MAX_MS = 500;

#if SQUACH_MESH
// Why there is no free roll to make, for the key and the journal's row.
__attribute__((unused)) static void freeRollToast() {
    static char b[40];
    if (Encounters::level() == 0) { Theme::showToast("FREE ROLL", "Random encounters are off", Theme::AMBER); return; }
    const unsigned m = Encounters::freeInMin();
    snprintf(b, sizeof b, "Next one in %uh %02um of running", m / 60, m % 60);
    Theme::showToast("NO ROLL YET", b, Theme::AMBER, 2200);
}
// The P key on the boards with a keyboard. For everybody it throws the free
// roll's die when one is waiting. For anybody who has done the
// unlock-everything hold it is the next dice scene instead, now: a roll that
// misses, a 1, each of the nine the dice pick in turn, a 20, and the mimic.
// Those are only played: the FIELD JOURNAL does not count them. Not in TERMINAL MODE, where
// nothing could play one and it would sit waiting, holding up the real dice.
__attribute__((unused)) static void diceSceneKey() {
    if (Settings::boringMode()) return;
    if (!Squachy::superUnlocked()) {
        if (!uiClearFreeRoll()) freeRollToast();
        return;
    }
    static uint8_t n = 0;
    if (n == 0)       Encounters::forceMiss(3);
    else if (n == 1)  Encounters::forceMiss(1);
    else if (n == 11) Encounters::force(Encounters::Kind::DRIFTER, true, false);
    else if (n == 12) Encounters::force(Encounters::Kind::MIMIC, false, false);
    else              Encounters::force((Encounters::Kind)(n - 2), false, false);
    Serial.printf("[keys] P: dice scene %u of 13\n", (unsigned)n + 1);
    n = (uint8_t)((n + 1) % 13);
}
#endif

// Hidden "unlock every Squachy outfit" gesture: hold the third button (DESK)
// for CLR_UNLOCK_HOLD_MS on the CLEAR screen (see the CLEAR case's touch
// handling in loop()) -- replaces a fragile 11-tap sequence that broke once
// SCAN stopped being a no-op there. The name is from when that button was CLR.
// The ALERT screen carries real information (type, confidence, MAC,
// RSSI) — tapping it away is the expected dismiss, but the automatic
// fallback still needs to actually clear itself in a reasonable time
// if nobody's there to tap it.
const uint32_t      ALERT_AUTO_DISMISS_MS = 10000;
// A card that waited in the pile gets a shorter turn: five cards in a row at
// ten seconds each was most of a minute of alerts in a busy street. The
// first card keeps its ten; everything behind it is in the LOG anyway.
const uint32_t      ALERT_QUEUED_DISMISS_MS = 4000;
// Longer than an alert's: this one is a reward, not a warning, and the
// reveal animation alone eats the first second of it.
const uint32_t      OUTFIT_UNLOCK_AUTO_MS = 12000;
// TFT_eSPI rotation: all four orientations are supported (0/2 portrait,
// 1/3 landscape), cycled in order by the rotate button in the title
// bar -- except AWOK, which has no rotate button (see loop()) and
// stays fixed at its case's one physical orientation, confirmed on
// real hardware to be portrait/rotation 0.
uint8_t             screenRotation = 1;
// The Tab5 and the 7in CrowPanel draw landscape only: their display shims
// ignore setRotation(). A rotate there turned the touch map but not the
// picture, so every tap landed somewhere else, and the saved rotation kept
// it that way across power cycles. Those boards stay at rotation 0 (their
// DEFAULT_ROTATION: landscape as wired, and the frame TouchFit's built-in
// map expects) and show no rotate button. v1.51.0 left them at this file's
// default of 1 instead, which turned every tap a quarter turn -- reported on
// a Tab5 2026-11-30.
// Timestamp of the last screen/rotation change — drives a brief CRT
// tear/glitch overlay on the new frame so transitions have some punch
// instead of just snapping straight to the next screen.
uint32_t            transitionStart = 0;
static const uint32_t TRANSITION_MS = 220;

// RGB/BGR color order (Settings menu): setRotation() bakes the
// compile-time TFT_RGB_ORDER into the MADCTL byte it writes, same as
// every rotation -- there's no library API to change just that one bit
// afterward, so this reissues MADCTL by hand. The 0x36/0x80/0x40/0x20/
// 0x08 values are the standard MIPI DCS MADCTL command and MY/MX/MV/BGR
// bits, confirmed identical across this project's own vendored
// TFT_eSPI driver headers for ST7789, ILI9341, and ST7796 -- not
// reachable as named macros from here (they live in each driver's own
// TFT_Drivers/<X>_Defines.h, which main.cpp has no normal include path
// to), so hardcoded directly rather than re-derived by guesswork.
static const uint8_t MADCTL_CMD = 0x36;
static const uint8_t MADCTL_MY  = 0x80;
static const uint8_t MADCTL_MX  = 0x40;
static const uint8_t MADCTL_MV  = 0x20;
static const uint8_t MADCTL_BGR = 0x08;

// Per-rotation MX/MY/MV bits (color-order bit excluded, ORed in
// separately below) -- copied verbatim from this project's vendored
// TFT_Drivers/<X>_Rotation.h for whichever driver this board actually
// uses, not re-derived, so a transcription slip can't quietly rotate
// or mirror the image on some rotation instead of just its color.
// ILI9341 and ST7796's tables happen to be identical; ST7789's is its
// own.
static uint8_t madctlRotationBits(uint8_t rotation) {
#if defined(ST7789_DRIVER)
    static const uint8_t BITS[4] = {
        0, MADCTL_MX | MADCTL_MV, MADCTL_MX | MADCTL_MY, MADCTL_MV | MADCTL_MY
    };
#else  // ILI9341_DRIVER or ST7796_DRIVER -- identical rotation table
    static const uint8_t BITS[4] = {
        MADCTL_MX, MADCTL_MV, MADCTL_MY, MADCTL_MX | MADCTL_MY | MADCTL_MV
    };
#endif
    return BITS[rotation % 4];
}

// Same XOR-against-a-compile-time-baseline convention
// PANEL_NEEDS_INVERSION/Settings::inverted() already uses, for the same
// reason: the header's TFT_RGB_ORDER is this panel's own correct
// default, and Settings::rgbSwapped() is a "no, actually swap it" user
// override on top for boards whose panel batch disagrees with the
// header's guess -- not a replacement for it. Call after every
// setRotation(), since the rotation-dependent bits above have to be
// reissued alongside it either way.
static void applyColorOrder() {
#ifdef TFT_RGB_ORDER
    bool baselineBgr = (TFT_RGB_ORDER != TFT_RGB);
#else
    bool baselineBgr = true;
#endif
    bool wantBgr = baselineBgr != Settings::rgbSwapped();
    uint8_t bits = madctlRotationBits(screenRotation) | (wantBgr ? MADCTL_BGR : 0);
    tft.writecommand(MADCTL_CMD);
    tft.writedata(bits);
}

// ---- Touch helpers ----
struct TouchPoint { bool valid; int x; int y; };

// Defined further down with the other raw readers, but pollTouch() needs it
// above them on the boards whose touch shares the display bus: there is no
// dedicated peripheral to read from, so the raw values come through here.
static bool rawReadResistive(int16_t& a, int16_t& b);

// CST816/CST820 native coordinate range — factory defaults measured
// against one specific JC2432W328C unit's 4 corners in landscape
// (rotation 1). Not const: overwritten at boot if a saved calibration
// exists (see loadOrDefaultCal()/TouchCal), and by the long-press
// calibration flow (see checkCalibrationTrigger()).
static uint16_t CAP_NX_MIN = 32,  CAP_NX_MAX = 166;
static uint16_t CAP_NY_MIN = 10,  CAP_NY_MAX = 308;
// Resistive XPT2046 raw ADC range — same idea, factory default was a
// flat 200-3800 for both axes; not const for the same reason.
static uint16_t RAW_X_MIN = 200, RAW_X_MAX = 3800;
static uint16_t RAW_Y_MIN = 200, RAW_Y_MAX = 3800;

// Minimum acceptable raw-unit spread for a calibration axis to count
// as valid -- see TouchCal::load()/runInteractive()'s header comment
// for the full reasoning. Capacitive touch's whole legitimate range is
// naturally small (factory default X span is just 134 units,
// CAP_NX_MIN/MAX above), so it needs a much looser floor than
// resistive, whose real range should span most of a 12-bit ADC (up to
// 4095). Confirmed on real hardware: a resistive calibration with a
// spread of ~180-190 -- comfortably clearing a capacitive-safe
// threshold -- was still nowhere near a real full-range calibration
// and left touch unusable.
static const int16_t CAP_TOUCH_MIN_SPREAD = 50;
static const int16_t RESISTIVE_MIN_SPREAD = 800;

#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
// TFT_eSPI::setTouch()'s own calibration format, as older firmware saved it
// on AWOK and the 3.5": [0] and [2] are the raw readings at the low edge of
// each axis, [1] and [3] the SPANS from there (calibrateTouch() subtracts
// before it exports), and [4] a bitflag byte where only bits 0-2
// (swap/invert_x/invert_y) mean anything -- see Touch.cpp. Checked before it
// is trusted, since an interrupted NVS write is a confirmed real-world way
// to get garbage here. Both boards are resistive, so the resistive floor.
static bool touchCalPlausible(const uint16_t* p) {
    if (p[4] > 7) return false;
    auto ok = [](uint16_t lo, uint16_t span) {
        return lo >= 1 && lo <= 4095 && span >= RESISTIVE_MIN_SPREAD && lo + span <= 4200;
    };
    return ok(p[0], p[1]) && ok(p[2], p[3]);
}
#endif

// ---- The mapping in force: raw touch -> screen, every board ----
// A TouchFit::Fit (touch_fit.h) from the five-target calibration, or, until
// a board has one, whatever it used before -- see initTouchFit() below.
// Rotation is applied after the Fit, so one calibration serves all four.
static TouchFit::Fit s_touchFit = TouchFit::fromRanges(RAW_X_MIN, RAW_X_MAX, RAW_Y_MIN, RAW_Y_MAX, 240, 320);

// The phone app's emulator changes its panel while it runs (sim/main_wasm.cpp,
// sw_resize): the band above the lists is the board's own upright screen, full
// screen is phone-shaped. The sim's sprite re-buffers itself on a resizeInPlace()
// to a new size, which a board's never could. The touch fit is rebuilt for the new
// panel too: kept from boot, it stretched a tap near the bottom of the 240x320 band
// past the button bar, so LOG and DESK never answered. Only the emulator calls
// this; on a board it is a few bytes nobody reaches.
void simResizeFrame(int w, int h) {
    if (frame.created()) frame.resizeInPlace((int16_t)w, (int16_t)h);
    const int n0 = w < h ? w : h, n1 = w < h ? h : w;      // the panel's own upright frame
    // With the ranges of whichever digitiser this build reads: the browser's
    // T-Deck build answers in the capacitive chip's numbers (sim/gt911_sim.cpp).
    s_touchFit = usingCapTouch
        ? TouchFit::fromRanges(CAP_NX_MIN, CAP_NX_MAX, CAP_NY_MIN, CAP_NY_MAX, n0, n1)
        : TouchFit::fromRanges(RAW_X_MIN, RAW_X_MAX, RAW_Y_MIN, RAW_Y_MAX, n0, n1);
}

// Where s_touchFit came from, for the diagnostics screen and for deciding
// whether boot has to ask for a calibration.
enum class CalSource : uint8_t { BUILT_IN, OLD_SAVED, SAVED };
static CalSource s_calSource = CalSource::BUILT_IN;

#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
// ---- Calibrations older firmware saved through TFT_eSPI ----
// AWOK and the 3.5" used to hand touch to TFT_eSPI's calibrateTouch() /
// getTouch(). Its blob is only read now, once, so an owner who SKIPs the
// new calibration keeps the touch they had: fromTftEspi() turns it into a
// Fit. The 3.5" kept one per rotation, because the blob bakes in the
// rotation it was taken at; any one of them is enough for a Fit, which
// does not.
#if defined(CYD35R)
static const char* TFT_ESPI_TOUCH_NS = "cyd35touch";
#else
static const char* TFT_ESPI_TOUCH_NS = "awoktouch";
#endif

static bool loadTftEspiBlob(const char* key, uint16_t* out) {
    Preferences p;
    p.begin(TFT_ESPI_TOUCH_NS, true);
    bool has = p.isKey(key) && p.getBytes(key, out, 5 * sizeof(uint16_t)) == 5 * sizeof(uint16_t);
    p.end();
    return has && touchCalPlausible(out);
}

// The hold-at-boot reset clears these too, or SKIP would bring back the
// very calibration the owner was trying to get rid of.
static void clearTftEspiBlobs() {
    Preferences p;
    p.begin(TFT_ESPI_TOUCH_NS, false);
    p.clear();
    p.end();
}

// Blob -> Fit. True if a usable blob was found.
static bool fitFromTftEspiBlobs(TouchFit::Fit& out) {
    // The screen size rotation `r` has, from the one we are in now.
    const int w = tft.width(), h = tft.height();
    auto dims = [&](uint8_t r, int& rw, int& rh) {
        const bool same = (r & 1) == (screenRotation & 1);
        rw = same ? w : h;
        rh = same ? h : w;
    };
    uint16_t blob[5];
#if defined(CYD35R)
    for (uint8_t i = 0; i < 4; i++) {
        const uint8_t r = (uint8_t)((screenRotation + i) & 3);   // this rotation's first
        char key[8];
        snprintf(key, sizeof(key), "cal5_%u", r);
        if (!loadTftEspiBlob(key, blob)) continue;
        int rw, rh;
        dims(r, rw, rh);
        if (TouchFit::fromTftEspi(blob, r, rw, rh, out)) return true;
    }
    return false;
#else
    // AWOK has no rotate button, so its one blob was taken in the rotation
    // it is in now.
    if (!loadTftEspiBlob("cal5", blob)) return false;
    int rw, rh;
    dims(screenRotation, rw, rh);
    return TouchFit::fromTftEspi(blob, screenRotation, rw, rh, out);
#endif
}
#endif  // TOUCH_ON_DISPLAY_BUS || CYD35

static bool readTouchRaw(int16_t& a, int16_t& b);

// The raw touch reading for anything in the loop: pollTouch() and the
// DIAGNOSTICS screen's raw line. On the C5 touch shares the SPI bus with the
// panel and the push runs in a task of its own, so a read from the loop
// either waited for the frame in flight (the push went serial again, pre
// 15 ms, measured) or -- unlocked, as DIAGNOSTICS had it -- talked over it.
// So the sample is taken in pushFrame(), in the moment between one push
// finishing and the next starting, when the bus is free, and this only
// consumes it. Everywhere else it is the plain read.
static bool sampleTouchRaw(int16_t& a, int16_t& b);

// The power saver's pause between frames, in slices: a finger landing ends it
// early. As one delay() it held a tap off for up to a whole idle frame (200
// ms at IDLE FPS 5) -- and on the capacitive panels a quick tap that began
// and ended inside it was never seen at all. The small boards' buttons keep
// the plain delay (their poll reads button edges, not a level).
static void idleWait(uint32_t ms) {
    const uint32_t until = millis() + ms;
    for (;;) {
        const int32_t left = (int32_t)(until - millis());
        if (left <= 0) return;
        delay(left > 10 ? 10 : (uint32_t)left);
        int16_t a, b;
        if (sampleTouchRaw(a, b)) return;
    }
}

static bool sampleTouchRaw(int16_t& a, int16_t& b) {
    return readTouchRaw(a, b);
}

// Read by the small boards' cursor stops below; defined here, ahead of them. See their use in
// the LOG and ALERT screens for what they mean.
static bool s_confirmPending = false;   // the WATCH/HUNT panel is up
static bool s_infoPending    = false;   // MORE INFO is up
static bool s_scanPickerOpen = false;  // CLEAR's SCAN picker [BLE][WIFI][BACK] is up
static bool s_rawScanIsBle = true;     // RAWSCAN is showing BLE (else WiFi)
static bool s_fob = false;             // StickS3 FOB MODE: CLEAR with no chrome, no stops

// The key cursor below: the boards with no touch panel, and the ones with a
// trackball (SQW_TRACKBALL, set in platformio.ini: the T-Deck Plus), whose
// ball drives the same cursor beside the touch panel (see pollTouch).
#define SQW_KEYCURSOR 0
#if SQW_KEYCURSOR
// ---- the StickS3's two buttons, standing in for a finger -------------------
// No touch panel, so the buttons drive the same tap handling every screen
// already has: KEY2 (the side) steps a cursor through the screen's stops,
// KEY1 (the front) presses where the cursor is, for as long as it is held, so
// a long press is still a long press. KEY2 held is the way home from anywhere.
// A screen with no stops of its own gets BACK and a grid, which reaches
// everything, slowly.
static bool           s_stickKey2Was = false, s_stickKey2Long = false, s_stickKey1Was = false;
static uint32_t       s_stickKey2At = 0;
static const uint32_t STICK_HOLD_MS = 600, STICK_SHOW_MS = 8000;
static const uint32_t TDECK_CURSOR_MS = 15000;   // the T-Deck's highlight, after the ball last moved
// kind 0 presses; 1 scrolls the list down, 2 up; 3 presses and holds
// for a long press (a LOG row's WATCH/HUNT panel opens on a hold).
struct StickPt { int16_t x, y; uint8_t kind; };
static uint32_t      s_stickHoldUntil = 0;   // a kind-3 press, held for the screen
static StickPt       s_stickHoldPt;

static const int      STICK_KEY1 = 11, STICK_KEY2 = 12;
// What a board's keys ask of the cursor this frame. `press` is a level --
// held is held -- and the rest happen once.
// `select` and `back` are one-shot: each becomes a scripted tap (see
// stickPoll), at the cursor or at the screen's own way back.
// `ch` is a character typed on the Cardputer's keyboard while a text screen
// is up; `hot` a letter pressed anywhere else, for the hotkeys.
// `dir` is set beside next/prev by the keys that have a way to them (the
// T-Deck's ball, the MeowKit's stick): 1 up, 2 down, 3 left, 4 right. The
// cursor then goes to the stop that way on the screen (stickDirStop), not
// the next one in reading order: up from MODE is the box above it, not LOG.
struct SmallKeys { bool press, next, prev, home, back, select; char ch, hot; uint8_t dir; };
[[maybe_unused]] static const char* const STICK_DIR_NAME[5] = { "-", "up", "down", "left", "right" };
#if SQW_DEVTOOLS
// Dev builds only: keys typed on the serial console (KEY NEXT / PREV / HOME /
// PRESS [ms]), so a screen can be reached without a hand on the device. Set by
// clock.cpp's console, merged into the real keys by stickPoll().
volatile uint8_t  g_devKey = 0;          // 1 next, 2 prev, 3 home, 4 press, 5 back, 6 select
volatile uint16_t g_devKeyMs = 0;        // how long PRESS holds
char              g_devSdPath[48] = "";  // SD CAT: the file to print
volatile bool     g_devGpsLogRearm = false;  // FORGET CLOCK: fill in placeholders again
volatile bool     g_devShot = false;     // SHOT: dump the next frame
volatile bool     g_devShotExt = false;  // SHOT EXT: the Cardputer's EXT panel instead
volatile bool     g_devQuiet = false;    // QUIET: alerts never take the screen (bench only)
volatile uint8_t  g_devImu = 0;          // POKE 1, TOSS 2: a knock or a shake from the console
char              g_devType[48] = "";    // TYPE text: keys from the console, one a poll
volatile uint8_t  g_devTypeAt = 0, g_devTypeN = 0;
static uint32_t   s_devPressUntil = 0;
static bool s_devHots = false;   // HOTS: list each stop's hotkey
static bool s_devGpsProbe = false;
static bool s_devExtId = false;
static bool s_devSdCat = false;   // SD CAT: print a file
static bool s_devSdLs = false;    // SD LS: list the card
static bool s_devSdTry = false;   // SDTRY: mount the card at a few speeds   // EXTID: read the EXT panel's ID registers   // GPSPROBE: which pin and baud the GPS talks on
static void devKeysMerge(SmallKeys& k) {
    const uint8_t key = g_devKey;
    if (key) {
        g_devKey = 0;
        if (key == 1) k.next = true;
        else if (key == 2) k.prev = true;
        else if (key == 3) k.home = true;
        else if (key == 4) s_devPressUntil = millis() + (g_devKeyMs ? g_devKeyMs : 120);
        else if (key == 5) k.back = true;
        else if (key == 6) k.select = true;
        else if (key == 7) s_devHots = true;
        else if (key == 8) s_devGpsProbe = true;
        else if (key == 9) s_devExtId = true;
        else if (key == 10) s_devSdTry = true;
        else if (key == 11) s_devSdLs = true;
        else if (key == 12) s_devSdCat = true;
    }
    if (s_devPressUntil) {
        if ((int32_t)(millis() - s_devPressUntil) < 0) k.press = true;
        else s_devPressUntil = 0;
    }
}
#endif
// The StickS3, the same scheme as FUD: FRONT (KEY1) click steps to the next
// stop, FRONT held selects. SIDE (KEY2) click is BACK, SIDE held is HOME.
// A click acts on release, so a hold never also counts as a click.
static bool     s_stickFrontWas = false, s_stickFrontLong = false;
static uint32_t s_stickFrontAt = 0;
static const uint32_t STICK_SELECT_MS = 500;
static SmallKeys smallKeysRead() {
    SmallKeys k = {};
    const uint32_t now = millis();
    const bool k1 = digitalRead(STICK_KEY1) == LOW;
    if (k1 && !s_stickFrontWas) { s_stickFrontAt = now; s_stickFrontLong = false; }
    if (k1 && !s_stickFrontLong && now - s_stickFrontAt >= STICK_SELECT_MS) { s_stickFrontLong = true; k.select = true; }
    if (!k1 && s_stickFrontWas && !s_stickFrontLong && now - s_stickFrontAt > 25) k.next = true;
    s_stickFrontWas = k1;
    const bool k2 = digitalRead(STICK_KEY2) == LOW;
    if (k2 && !s_stickKey2Was) { s_stickKey2At = now; s_stickKey2Long = false; }
    if (k2 && !s_stickKey2Long && now - s_stickKey2At >= STICK_HOLD_MS) { s_stickKey2Long = true; k.home = true; }
    if (!k2 && s_stickKey2Was && !s_stickKey2Long && now - s_stickKey2At > 25) k.back = true;
    s_stickKey2Was = k2;
    return k;
}
static uint8_t        s_stickStop = 0;
static AppState       s_stickStopState = AppState::BOOT;
static uint32_t       s_stickShownAt = 0;       // the cursor shows for a while after a press
static bool           s_stickHome = false;      // KEY2 held: loop() goes home
static int8_t         s_stickDrag = 0;          // a scripted drag under way: +1 down the list, -1 up
static uint8_t        s_stickDragStep = 0;
static const uint8_t  STICK_STOPS_MAX = 24;

// What is under a point on a list screen, as that screen's own hit test
// sees it, or -1. The stops are found by sweeping this over the screen, so
// they are wherever the rows really are -- headers, tall rows, scrolled or
// not -- and a screen that changes its layout takes its stops with it.
static int stickListId(int x, int y) {
    const int w = tft.width(), h = tft.height();
    switch (state) {
        case AppState::SETTINGS: {
            if (uiSettingsConfirmRow() != SettingsRow::NONE) {
                // The drawn buttons only: the hit test also cancels on a tap
                // outside the panel, and a stop out there lands nowhere visible.
                const SettingsConfirmTap c = uiSettingsConfirmButtonAt(x, y, w, h);
                return c == SettingsConfirmTap::NONE ? -1 : 1000 + (int)c;
            }
            const SettingsRow r = uiSettingsHitTest(*canvas, x, y, w, h);
            if (r == SettingsRow::NONE) return -1;
            // A stepper row (BRIGHT) answers only on its two buttons, each
            // its own stop, so the cursor lands on - or + and never on the
            // label, where a press does nothing.
            if (uiSettingsIsStepper(r)) {
                const int d = uiSettingsStepHit(*canvas, x, y, w, h);
                return d ? 3000 + (int)r * 2 + (d > 0 ? 1 : 0) : -1;
            }
            return (int)r;
        }
        case AppState::POWER_SAVER: {
            const PowerRow r = uiPowerHitTest(*canvas, x, y, w, h);
            return r == PowerRow::NONE ? -1 : (int)r;
        }
        case AppState::SECURITY: {
            const SecurityRow r = uiSecurityHitTest(*canvas, x, y, w, h);
            return r == SecurityRow::NONE ? -1 : (int)r;
        }
        case AppState::LOG: {
            if (s_confirmPending) {
                const LogConfirmTap c = uiLogHitConfirm(x, y, w, h);
                return c == LogConfirmTap::NONE ? -1 : 2000 + (int)c;
            }
            const int r = uiLogRowAt(*canvas, x, y, w, h);
            return (r >= 0 && r < (int)uiLogRowCount(engine)) ? r : -1;
        }
        case AppState::DETECTION_FILTER: {
            const DetectionType r = uiDetFilterHitTest(*canvas, x, y, w, h);
            return r == DetectionType::COUNT ? -1 : (int)r;
        }
        case AppState::IGNORE_LIST: {
            const uint8_t r = uiIgnoreListHitRemove(*canvas, x, y, w, h);
            return r == 0xFF ? -1 : (int)r;
        }
        case AppState::RAWSCAN: {
            const int r = uiRawScanRowAt(*canvas, x, y, w, h);
            const int count = s_rawScanIsBle ? engine.rawBleCount() : engine.rawWifiCount();
            return (r >= 0 && r < count) ? r : -1;
        }
#if SQUACH_MESH
        case AppState::MESH_MENU: {
            const MeshMenuRow r = uiMeshMenuHitTest(*canvas, x, y, w, h);
            return r == MeshMenuRow::NONE ? -1 : (int)r;
        }
#endif
        default: return -1;
    }
}
static bool stickIsList() {
    return state == AppState::SETTINGS || state == AppState::POWER_SAVER ||
           state == AppState::SECURITY || state == AppState::DETECTION_FILTER ||
           state == AppState::MESH_MENU || state == AppState::LOG ||
           state == AppState::RAWSCAN || state == AppState::IGNORE_LIST;
}

// Screens whose every target is found by sweeping one id over the screen:
// each button, and each row with its index, its own id. The stops come out
// in reading order and the highlight grows from the same ids. Only hit tests
// that answer without acting.
static bool stickIsSweep() {
    return state == AppState::COLOR_CHECK || state == AppState::UPDATE ||
           state == AppState::WIFI_NETS || state == AppState::WIFI_ADD || state == AppState::MY_ALERTS
#if SQUACH_MESH
           || state == AppState::INVITE || state == AppState::NUDGE ||
           state == AppState::SQUAD_UPDATE
#endif
           || state == AppState::BEACON_WARN;
}
static int stickSweepId(int x, int y) {
    const int w = tft.width(), h = tft.height();
    switch (state) {
        case AppState::COLOR_CHECK: {
            const ColorCheckTap c = uiColorCheckHitTest(x, y, w, h);
            return c == ColorCheckTap::NONE ? -1 : (int)c;
        }
        case AppState::UPDATE: {
            int net = 0;
            const UpdateHit u = uiUpdateHitTest(*canvas, x, y, &net);
            return u == UpdateHit::NONE ? -1 : (int)u * 100 + (u == UpdateHit::NETWORK ? net : 0);
        }
        case AppState::WIFI_NETS: {
            int row = 0;
            const WifiNetsHit r = uiWifiNetsHit(*canvas, x, y, &row);
            return r == WifiNetsHit::NONE ? -1 : (int)r * 100 + (r == WifiNetsHit::ROW ? row : 0);
        }
        case AppState::WIFI_ADD: {
            int row = 0;
            const WifiAddHit r = uiWifiAddHit(*canvas, x, y, engine, &row);
            return r == WifiAddHit::NONE ? -1 : (int)r * 100 + (r == WifiAddHit::ROW ? row : 0);
        }
        case AppState::MY_ALERTS: {
            int slot = 0;
            const MyAlertsHit r = uiMyAlertsHit(*canvas, x, y, &slot);
            return r == MyAlertsHit::NONE ? -1 : (int)r * 100 + (r == MyAlertsHit::ROW ? slot : 0);
        }
#if SQUACH_MESH
        case AppState::INVITE: {
            const InviteHit r = uiInviteHit(*canvas, x, y);
            return r == InviteHit::NONE ? -1 : (int)r;
        }
        case AppState::NUDGE: {
            const NudgeHit r = uiNudgeHit(*canvas, x, y);
            return r == NudgeHit::NONE ? -1 : (int)r;
        }
        case AppState::SQUAD_UPDATE: {
            const SquadUpdateHit r = uiSquadUpdateHit(*canvas, x, y);
            return r == SquadUpdateHit::NONE ? -1 : (int)r;
        }
#endif
        case AppState::BEACON_WARN: {
            const BeaconWarnHit r = uiBeaconWarnHitTest(*canvas, x, y);
            return r == BeaconWarnHit::NONE ? -1 : (int)r;
        }
        default: return -1;
    }
}

// The middle of everywhere `hit` answers, as a stop; false if nowhere does.
template <typename F>
static bool stickSweep(F hit, StickPt& at) {
    const int w = tft.width(), h = tft.height();
    int32_t sx = 0, sy = 0, c = 0;
    for (int y = 1; y < h; y += 3)
        for (int x = 2; x < w; x += 4)
            if (hit(x, y)) { sx += x; sy += y; c++; }
    if (!c) return false;
    int cx = sx / c, cy = sy / c;
    // The middle of a region that is not one rectangle can fall outside it,
    // on something else. Never aim there: take the nearest point that does
    // answer.
    if (!hit(cx, cy)) {
        int32_t best = INT32_MAX; int bx = cx, by = cy;
        for (int y = 1; y < h; y += 3)
            for (int x = 2; x < w; x += 4)
                if (hit(x, y)) {
                    const int32_t d = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                    if (d < best) { best = d; bx = x; by = y; }
                }
        cx = bx; cy = by;
    }
    at = { (int16_t)cx, (int16_t)cy, 0 };
    return true;
}
static bool clearBubbleAt(int x, int y)   { return uiClearBubbleHit(x, y); }
static bool clearSquadAt(int x, int y)    { return uiClearSquadHit(x, y); }
static bool clearWatchAt(int x, int y)    { return uiClearWatchPillHit(x, y); }
static bool rawBackAt(int x, int y)   { return uiRawScanHitTest(x, y, tft.width(), tft.height()) == RawScanTap::BACK; }
static bool rawSwitchAt(int x, int y) { return uiRawScanHitTest(x, y, tft.width(), tft.height()) == RawScanTap::SWITCH; }

// How many of a list screen's stops are its rows (they come first). The
// stops after them are BACK, or LOG's button bar.
static uint8_t s_stickRowsN = 0;
// Whether the screen has anything worth pointing at yet: a scan's results.
static bool    s_stickHasRows = false;
// Screens that hand over their own targets as rectangles (their hit tests
// act, so they cannot be swept): the stops are the centres, the highlight
// fills the rectangle itself.
struct StickRect { int16_t x, y, w, h; };
static StickRect s_stickRect[STICK_STOPS_MAX];
static bool      s_stickRectOn = false;
static bool stickIsRectScreen() {
    return state == AppState::BINGO
#if SQUACH_MESH
        || state == AppState::MESH_COMPOSE || state == AppState::SQUAD || state == AppState::MESH_PHRASE
#endif
        ;
}
static uint8_t stickScreenRects(int16_t* rx, int16_t* ry, int16_t* rw, int16_t* rh, uint8_t cap) {
    switch (state) {
        case AppState::BINGO:        return uiBingoStopRects(*canvas, rx, ry, rw, rh, cap);
#if SQUACH_MESH
        case AppState::MESH_COMPOSE: return uiMeshComposeStopRects(rx, ry, rw, rh, cap);
        case AppState::SQUAD:        return uiSquadStopRects(rx, ry, rw, rh, cap);
        case AppState::MESH_PHRASE:  return uiMeshPhraseStopRects(rx, ry, rw, rh, cap);
#endif
        default: return 0;
    }
}

// How tall `id` is where it is, measured down a column through (cx, cy).
template <typename F>
static int stickIdHeight(F idAt, int id, int cx, int cy) {
    const int h = tft.height();
    int y0 = cy, y1 = cy;
    while (y0 > 0 && idAt(cx, y0 - 1) == id) y0--;
    while (y1 < h - 1 && idAt(cx, y1 + 1) == id) y1++;
    return y1 - y0 + 1;
}
// Rows cut off by the buttons or the top edge are shorter than whole ones.
// They are not stops: the next step scrolls them into view instead of
// lighting a sliver half under BACK. `group` puts ids that are rows of one
// list together (the rest, single buttons, are never dropped).
struct StickCand { int id; int16_t x, y; int16_t ht; int group; };
static uint8_t stickDropPartial(StickCand* c, uint8_t n) {
    uint8_t k = 0;
    for (uint8_t i = 0; i < n; i++) {
        int maxH = 0, members = 0;
        for (uint8_t j = 0; j < n; j++)
            if (c[j].group == c[i].group && c[i].group >= 0) { members++; if (c[j].ht > maxH) maxH = c[j].ht; }
        const bool partial = c[i].group >= 0 && members >= 2 && c[i].ht * 4 < maxH * 3;
        if (!partial) c[k++] = c[i];
    }
    return k;
}

static uint8_t stickStopsBuild(StickPt* out, uint8_t cap) {
    const int16_t w = (int16_t)tft.width(), h = (int16_t)tft.height();
    uint8_t n = 0;
    s_stickRowsN = 0;
    s_stickHasRows = false;
    s_stickRectOn = false;
    auto add = [&](int x, int y, uint8_t kind = 0) { if (n < cap) out[n++] = { (int16_t)x, (int16_t)y, kind }; };
    if (s_infoPending && (state == AppState::LOG || state == AppState::ALERT)) {
        // The info card's own buttons when it is the one up; the old
        // panel's single MORE / GOT IT otherwise (the primer).
        int bx, by;
        if (InfoCard::fresh(millis())) {
            for (uint8_t i = 0; i < 3; i++) if (InfoCard::buttonCenter(i, bx, by)) add(bx, by);
            if (n) return n;
        }
        add(w / 2, h - 17);             // MORE / GOT IT
        return n;
    }
    if (state == AppState::CLEAR && s_fob) return 0;   // FOB MODE: nothing to point at
    if (state == AppState::CLEAR && uiZoneCardWanted()) {
        // The time zone card is up over everything: its buttons are the stops.
        int16_t xs[3], ys[3];
        uiZoneCardStops(w, h, xs, ys);
        for (int i = 0; i < 3; i++) add(xs[i], ys[i]);
        return n;
    }
    if (state == AppState::CLEAR && December::cardWanted(millis())) {
        // The HOLIDAY MODE card: TURN OFF and KEEP IT are the stops.
        int16_t xs[2], ys[2];
        December::cardStops(w, h, xs, ys);
        for (int i = 0; i < 2; i++) add(xs[i], ys[i]);
        return n;
    }
    if (state == AppState::CLEAR && Settings::boringMode()) {
        // TERMINAL MODE: the bar and the menu as on the scene, then the
        // terminal's headings, rows, arrows and LATEST, each lit whole.
        auto addR = [&](int x, int y, int rw, int rh) {
            if (n < cap) { s_stickRect[n] = { (int16_t)x, (int16_t)y, (int16_t)rw, (int16_t)rh }; add(x + rw / 2, y + rh / 2); }
        };
        const Theme::ButtonBarGeom bar = Theme::computeButtonBar(w, h);
        for (int b = 0; b < 3; b++) addR(bar.x[b], bar.y, bar.w[b], bar.h);   // SCAN, LOG, DESK
        if (n < cap) s_stickRect[n] = { 0, 0, 0, 0 };   // the menu: a frame round it, not lit
        add(13, 11);
        int16_t rx[STICK_STOPS_MAX], ry[STICK_STOPS_MAX], rw[STICK_STOPS_MAX], rh[STICK_STOPS_MAX];
        const uint8_t k = uiTerminalStops(rx, ry, rw, rh, STICK_STOPS_MAX);
        for (uint8_t i = 0; i < k; i++) addR(rx[i], ry[i], rw[i], rh[i]);
        s_stickRectOn = true;
        return n;
    }
    if (state == AppState::CLEAR) {
        // The bar first, left to right, then the menu, the tiles, and any
        // card that is up. Squachy and his pet are not stops on these boards:
        // a cursor parked on him is clutter, and he gets poked by a shake.
        add(w / 6 + 2, h - 16);         // SCAN
        add(w / 2, h - 16);             // LOG
        add(w * 5 / 6 - 4, h - 16);     // DESK
        add(13, 11);                    // the menu
        {
            int16_t xs[8], ys[8];        // the counter tiles
            const uint8_t k = uiClearCounterStops(xs, ys, 8);
            for (uint8_t i = 0; i < k; i++) add(xs[i], ys[i]);
        }
        StickPt c;
        if (stickSweep(clearBubbleAt, c)) add(c.x, c.y);   // a visitor's speech bubble
        if (stickSweep(clearSquadAt, c))  add(c.x, c.y);   // the squad badge
        if (stickSweep(clearWatchAt, c))  add(c.x, c.y);   // the watch / hunt pill
        return n;
    }
    if (state == AppState::SYS_PROPS) {
        int16_t xs[6], ys[6];
        const uint8_t k = uiSysPropsStops(*canvas, xs, ys, 6);
        for (uint8_t i = 0; i < k; i++) add(xs[i], ys[i]);
        return n;
    }
    if (state == AppState::ALERT) {
        // The five buttons, then the +N MORE chip when catches are waiting.
        // No stop on the card itself: BACK dismisses it already.
        int16_t xs[6], ys[6];
        const uint8_t k = uiAlertStops(w, h, xs, ys, 6);
        for (uint8_t i = 0; i < k; i++) add(xs[i], ys[i]);
        return n;
    }
    if (state == AppState::OUTFIT_UNLOCK) return 0;   // a card: SELECT or BACK closes it
    if (stickIsRectScreen()) {
        int16_t rx[STICK_STOPS_MAX], ry[STICK_STOPS_MAX], rw[STICK_STOPS_MAX], rh[STICK_STOPS_MAX];
        uint8_t k = stickScreenRects(rx, ry, rw, rh, cap);
        // Reading order: by row, then left to right (a row is anything whose
        // tops are within 6 px of each other).
        uint8_t idx[STICK_STOPS_MAX];
        for (uint8_t i = 0; i < k; i++) idx[i] = i;
        for (uint8_t i = 1; i < k; i++)
            for (uint8_t j = i; j > 0; j--) {
                const uint8_t a = idx[j - 1], b = idx[j];
                const bool after = (ry[a] > ry[b] + 6) || (abs(ry[a] - ry[b]) <= 6 && rx[a] > rx[b]);
                if (!after) break;
                idx[j - 1] = b; idx[j] = a;
            }
        for (uint8_t i = 0; i < k; i++) {
            const uint8_t s = idx[i];
            // A screen laid out for a taller panel keeps rectangles for buttons
            // it placed below the bottom edge: never a stop nobody can see.
            const int cx = rx[s] + rw[s] / 2, cy = ry[s] + rh[s] / 2;
            if (cx < 0 || cx >= w || cy < 0 || cy >= h) continue;
            // At least three quarters of it on the screen, both ways.
            const int visH = std::min<int>(ry[s] + rh[s], h) - std::max<int>(ry[s], 0);
            const int visW = std::min<int>(rx[s] + rw[s], w) - std::max<int>(rx[s], 0);
            if (visH * 4 < rh[s] * 3 || visW * 4 < rw[s] * 3) continue;
            // ...or one with a smaller button drawn over its middle (compose's
            // third row of lines sits under BACK / TYPE at 135 rows).
            bool covered = false;
            for (uint8_t j = 0; j < k && !covered; j++) {
                if (j == s) continue;
                const bool in = cx >= rx[j] && cx < rx[j] + rw[j] && cy >= ry[j] && cy < ry[j] + rh[j];
                if (in && (int32_t)rw[j] * rh[j] < (int32_t)rw[s] * rh[s]) covered = true;
            }
            if (covered) continue;
            s_stickRect[n] = { rx[s], ry[s], rw[s], rh[s] };
            add(cx, cy);
        }
        s_stickRectOn = true;
        return n;
    }
    if (stickIsSweep()) {
        // Every id the sweep finds is a stop, at the middle of where it
        // answered (checked, as below), in the order first met: reading order.
        struct Acc { int id; int32_t sx, sy; uint16_t c; } acc[STICK_STOPS_MAX];
        uint8_t an = 0;
        for (int y = 2; y < h; y += 4)
            for (int x = 4; x < w; x += 8) {
                const int id = stickSweepId(x, y);
                if (id < 0) continue;
                uint8_t a = 0;
                while (a < an && acc[a].id != id) a++;
                if (a == an) { if (an == STICK_STOPS_MAX) continue; acc[an++] = { id, 0, 0, 0 }; }
                acc[a].sx += x; acc[a].sy += y; acc[a].c++;
            }
        StickCand cand[STICK_STOPS_MAX];
        uint8_t cn = 0;
        for (uint8_t a = 0; a < an; a++) {
            int cx = acc[a].sx / acc[a].c, cy = acc[a].sy / acc[a].c;
            if (stickSweepId(cx, cy) != acc[a].id) {
                int32_t best = INT32_MAX;
                for (int y = 2; y < h; y += 4)
                    for (int x = 4; x < w; x += 8)
                        if (stickSweepId(x, y) == acc[a].id) {
                            const int32_t d = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                            if (d < best) { best = d; cx = x; cy = y; }
                        }
            }
            cand[cn++] = { acc[a].id, (int16_t)cx, (int16_t)cy,
                           (int16_t)stickIdHeight(stickSweepId, acc[a].id, cx, cy), acc[a].id / 100 };
        }
        cn = stickDropPartial(cand, cn);
        // A row is an id whose kind holds more than one: a list.
        for (uint8_t i = 0; i < cn; i++) {
            uint8_t same = 0;
            for (uint8_t j = 0; j < cn; j++) if (cand[j].group == cand[i].group) same++;
            if (same >= 2 || (state == AppState::WIFI_ADD && cand[i].group == (int)WifiAddHit::ROW)) s_stickHasRows = true;
            add(cand[i].x, cand[i].y);
        }
        return n;
    }
    if (stickIsList()) {
        // Each thing the hit test names gets one stop, at the middle of
        // everywhere it answered. In reading order, which for rows is down.
        struct Acc { int id; int32_t sx, sy; uint16_t c; } acc[12];
        uint8_t an = 0;
        for (int y = 2; y < h; y += 4)
            for (int x = 6; x < w; x += 12) {
                const int id = stickListId(x, y);
                if (id < 0) continue;
                uint8_t a = 0;
                while (a < an && acc[a].id != id) a++;
                if (a == an) { if (an == 12) continue; acc[an++] = { id, 0, 0, 0 }; }
                acc[a].sx += x; acc[a].sy += y; acc[a].c++;
            }
        // LOG's and RAWSCAN's rows open their WATCH/HUNT panel on a long press.
        const bool logRows = (state == AppState::LOG || state == AppState::RAWSCAN) && !s_confirmPending;
        StickCand cand[12];
        uint8_t cn = 0;
        for (uint8_t a = 0; a < an; a++) {
            int cx = acc[a].sx / acc[a].c, cy = acc[a].sy / acc[a].c;
            if (stickListId(cx, cy) != acc[a].id) {
                // The middle missed (an L-shaped or split region): the nearest
                // point that is really this thing.
                int32_t best = INT32_MAX;
                for (int y = 2; y < h; y += 4)
                    for (int x = 6; x < w; x += 12)
                        if (stickListId(x, y) == acc[a].id) {
                            const int32_t d = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                            if (d < best) { best = d; cx = x; cy = y; }
                        }
            }
            // Ids from 1000 up are panels' buttons and steppers' halves, not
            // rows: never dropped.
            cand[cn++] = { acc[a].id, (int16_t)cx, (int16_t)cy,
                           (int16_t)stickIdHeight(stickListId, acc[a].id, cx, cy), acc[a].id < 1000 ? 0 : -1 };
        }
        cn = stickDropPartial(cand, cn);
        for (uint8_t i = 0; i < cn; i++) {
            if (cand[i].group == 0) s_stickHasRows = true;
            add(cand[i].x, cand[i].y, logRows ? 3 : 0);
        }
        const bool panel = (state == AppState::SETTINGS && uiSettingsConfirmRow() != SettingsRow::NONE) ||
                           ((state == AppState::LOG || state == AppState::RAWSCAN) && s_confirmPending);
        // No scroll arrows: stepping past the last row scrolls the list
        // (see stickListStep), so the rows are all the cursor needs.
        if (!panel) s_stickRowsN = n;
        if (state == AppState::RAWSCAN) {
            if (!panel) {
                StickPt c;
                if (stickSweep(rawBackAt, c))   add(c.x, c.y);    // BACK
                if (stickSweep(rawSwitchAt, c)) add(c.x, c.y);    // WIFI / BLE
            }
        } else if (logRows) {
            const Theme::ButtonBarGeom bar = Theme::computeButtonBar(w, h);
            for (int b = 0; b < 3; b++) add(bar.x[b] + bar.w[b] / 2, bar.y + bar.h / 2);   // SCAN, LOG, CLR
        } else if (!panel) {
            add(w / 2, h - Theme::pinnedBackH(w) / 2);                      // BACK
        }
        return n;
    }
    if (state == AppState::DESK || state == AppState::DEX) {
        int16_t xs[20], ys[20];
        const uint8_t k = state == AppState::DESK ? uiDeskStops(w, h, millis(), xs, ys, 20)
                                                  : uiDexStops(w, h, xs, ys, 20);
        for (uint8_t i = 0; i < k; i++) add(xs[i], ys[i]);
        return n;
    }
    if (state == AppState::CRYPTID_GUIDE) {
        const auto bar = Theme::computeButtonBar(w, h);
        add(bar.x[0] + bar.w[0] / 2, bar.y + bar.h / 2);
        if (Squachy::mothmanUnlocked() && !Squachy::jailed())
            add(bar.x[2] + bar.w[2] / 2, bar.y + bar.h / 2);
        return n;
    }
    if (state == AppState::DIARY) {
        add(w / 2, h / 2);              // anywhere goes back
        return n;
    }
    if (state == AppState::OUTFIT) {
        add(w - 17, h - 22);            // the next outfit
        add(17, h - 22);                // the one before
        add(w / 2, h / 2);              // anywhere else goes back
        return n;
    }
    if (state == AppState::DIAGNOSTICS) {
        const Theme::ButtonBarGeom bar = Theme::computeButtonBar(w, h);
        add(w / 2, h / 2 - 10);               // the next page
        add(w / 2, bar.y + bar.h / 2);        // BACK
        return n;
    }
    if (state == AppState::HUNT) {
        const Theme::ButtonBarGeom bar = Theme::computeButtonBar(w, h);
        add(w / 2 - 60, bar.y + bar.h / 2);   // BACK
        add(w / 2 + 60, bar.y + bar.h / 2);   // STOP
        return n;
    }
    if (state == AppState::WATCH_ALERT) {
        add(w / 2, h / 3);              // anywhere dismisses
        add(w / 2, h - 14);             // REMOVE FROM WATCH LIST
        return n;
    }
#if defined(SENSE_CYD_APP)
    if (state == AppState::SENSING) {
        // One stop, the banner: a press there re-calibrates (or, with no
        // network saved, opens WIFI NETWORKS). HOME leaves, as from anywhere,
        // and hands the radio back to the detector.
#if SENSE_RICH
        // The page dots and the three buttons (touch boards: the T-Deck).
        int16_t xs[4], ys[4];
        const uint8_t k = uiSensingStops(w, h, xs, ys, 4);
        for (uint8_t i = 0; i < k; i++) add(xs[i], ys[i]);
        return n;
#else
        int16_t bx, by;
        uiSensingBannerStop(w, h, bx, by);
        add(bx, by);
        return n;
#endif
    }
#endif
    add(w / 2, h - 12);                 // BACK, pinned to the bottom edge
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 4; c++) add(w * (2 * c + 1) / 8, h * (2 * r + 1) / 6);
    return n;
}
// The sweep is a few hundred hit tests, so it is not run twice a frame: the
// answer is kept for a moment, and thrown away when the screen or a key moves.
static StickPt  s_stickPts[STICK_STOPS_MAX];
static uint8_t  s_stickPtsN = 0;
static uint32_t s_stickPtsAt = 0;
static AppState s_stickPtsState = AppState::BOOT;
static uint8_t stickStops(StickPt* out, bool fresh = false) {
    const uint32_t now = millis();
    if (fresh || !s_stickPtsAt || state != s_stickPtsState || now - s_stickPtsAt > 200) {
        s_stickPtsN = stickStopsBuild(s_stickPts, STICK_STOPS_MAX);
        s_stickPtsAt = now ? now : 1;
        s_stickPtsState = state;
    }
    memcpy(out, s_stickPts, sizeof(StickPt) * s_stickPtsN);
    return s_stickPtsN;
}

// The stop a key with a way to it lands on (SmallKeys::dir: 1 up, 2 down,
// 3 left, 4 right): the nearest one that way, scored as the distance ahead
// plus twice the distance off to the side, so the box straight above beats a
// nearer one off to one side. Ones in a 60-degree-ish cone go first; only if
// there are none does anything at all that way count, so no stop is left
// out of reach. -1 when nothing is that way (the cursor stays put).
static int stickDirStop(const StickPt* pts, uint8_t n, uint8_t from, uint8_t dir) {
    if (from >= n || !dir) return -1;
    const StickPt& c = pts[from];
    int best = -1, bestWide = -1;
    int32_t score = INT32_MAX, scoreWide = INT32_MAX;
    for (uint8_t i = 0; i < n; i++) {
        if (i == from) continue;
        const int dx = pts[i].x - c.x, dy = pts[i].y - c.y;
        const int ahead = dir == 1 ? -dy : dir == 2 ? dy : dir == 3 ? -dx : dx;
        const int side  = abs(dir <= 2 ? dx : dy);
        if (ahead < 8) continue;   // a row a few px off is not "that way"
        const int32_t s = ahead + 2 * side;
        if (side <= ahead * 2) { if (s < score) { score = s; best = i; } }
        else if (s < scoreWide) { scoreWide = s; bestWide = i; }
    }
    return best >= 0 ? best : bestWide;
}

static bool stickBackPoint(StickPt& at);   // below, after the scan picker's flag
#if defined(ESP32) && !defined(TWATCH_S3)
static bool chargeModeOn();                 // below, with CHARGE MODE
#else
static bool chargeModeOn() { return false; }   // no CHARGE MODE (the watch, the emulator)
#endif

// ---- lists that scroll under the cursor -------------------------------------
// The rows on screen are the stops. A step off the last row scrolls the list
// one item and keeps the cursor on the bottom row; a step off the first row
// does the same upwards. At the true end the cursor goes on to BACK (or LOG's
// bar), and a step past that jumps to the other end of the list: the whole
// list loops. Whether the list moved is only known after it redraws, so a
// step is left pending and settled a few frames later.
static int8_t   s_listPend = 0;          // +1/-1 a step, +2 jump to the top, -2 to the bottom
static int      s_listPendId = -1;       // the edge row's id before the step
static int16_t  s_listPendY = 0;         // ...and where it was
static uint32_t s_listPendAt = 0;       // when the scroll was asked for
static uint8_t  s_listPendTries = 0;
static bool     s_listPendDir = false;   // asked for by a key with a way to it: see stickListSettle
static const uint32_t LIST_SETTLE_MS = 150;   // several redraws: the hit tests read the last draw

static bool stickListScroll(int delta) {
    switch (state) {
        case AppState::SETTINGS:         uiSettingsScroll(delta);  return true;
        case AppState::POWER_SAVER:      uiPowerScroll(delta);     return true;
        case AppState::SECURITY:         uiSecurityScroll(delta);  return true;
        case AppState::DETECTION_FILTER: uiDetFilterScroll(delta); return true;
        case AppState::LOG:              uiLogScroll(delta);       return true;
        case AppState::RAWSCAN:          uiRawScanScroll(delta);   return true;
        case AppState::IGNORE_LIST:      uiIgnoreListScroll(delta); return true;
#if SQUACH_MESH
        case AppState::MESH_MENU:        uiMeshMenuScroll(delta);  return true;
#endif
        default: return false;
    }
}

// Starts a list step if this press is one. False if it is an ordinary move.
// `dir`: a key with a way to it (up or down). It still scrolls off the top
// and bottom rows, but never jumps round the ends: from BACK, up is just the
// row above it.
static bool stickListStep(bool down, const StickPt* pts, uint8_t n, bool dir = false) {
    const uint8_t rows = s_stickRowsN;
    if (!stickIsList() || !rows || rows > n) return false;
    const uint8_t s = s_stickStop;
    int8_t pend = 0;
    if (down && s == rows - 1)      pend = 1;    // off the bottom row
    else if (!down && s == 0)       pend = -1;   // off the top row
    else if (dir)                   return false;
    else if (down && s == n - 1)    pend = 2;    // past the last stop: to the top
    else if (!down && s == rows)    pend = -2;   // back from BACK: to the bottom
    if (!pend) return false;
    s_listPendDir = dir;
    // The edge row as it is now: the hit tests follow the scroll at once,
    // so this has to be read before the list is moved.
    const StickPt& e = pts[pend > 0 ? rows - 1 : 0];
    s_listPendId = stickListId(e.x, e.y);
    s_listPendY = e.y;
    if (!stickListScroll(pend == 1 ? 1 : pend == -1 ? -1 : pend == 2 ? -10000 : 10000)) return false;
    s_listPend = pend;
    s_listPendAt = millis();
    s_listPendTries = 0;
    s_stickPtsAt = 0;
    return true;
}

// After the redraw: where the cursor lands. True once it has.
static bool stickListSettle(StickPt* pts, uint8_t& n) {
    if (!stickIsList()) { s_listPend = 0; return false; }
    if (millis() - s_listPendAt < LIST_SETTLE_MS) return false;
    n = stickStops(pts, true);
    const uint8_t rows = s_stickRowsN;
    if (!n) { s_listPend = 0; return false; }
    if (s_listPend == 2)  { s_stickStop = 0; s_listPend = 0; return true; }
    if (s_listPend == -2) { s_stickStop = rows ? rows - 1 : 0; s_listPend = 0; return true; }
    const bool down = s_listPend > 0;
    bool moved = true;
    for (uint8_t i = 0; i < rows; i++)
        if (stickListId(pts[i].x, pts[i].y) == s_listPendId) { moved = pts[i].y != s_listPendY; break; }
    if (moved && rows) {
        const uint8_t edge = down ? rows - 1 : 0;
        // Only a heading came into view: the same row is still at the edge.
        // One more item, up to a few times.
        if (stickListId(pts[edge].x, pts[edge].y) == s_listPendId && s_listPendTries < 4) {
            s_listPendY = pts[edge].y;
            stickListScroll(down ? 1 : -1);
            s_listPendAt = millis();
            s_listPendTries++;
            s_stickPtsAt = 0;
            return false;
        }
        s_stickStop = edge;
    } else if (s_listPendDir && rows) {
        // Already at its end, and the key has a way: whatever is that way
        // from the edge row (LOG's bar or BACK below; a button above), or
        // stay on the row.
        const uint8_t edge = down ? rows - 1 : 0;
        const int to = stickDirStop(pts, n, edge, down ? 2 : 1);
        s_stickStop = to >= 0 ? (uint8_t)to : edge;
    } else {
        // The list was already at its end: on to BACK, or round to it.
        s_stickStop = down ? (rows < n ? rows : 0) : (uint8_t)(n - 1);
    }
    s_listPend = 0;
    return true;
}
// The highlight is always up on every screen but the main one, which is
// Squachy's stage: there it shows after a key and fades after STICK_SHOW_MS.
static bool stickCursorShown(uint32_t now) {
    // A scan with nothing found yet has nothing worth lighting up: no
    // highlight until a row arrives, unless a key was just pressed.
    if ((state == AppState::RAWSCAN || state == AppState::WIFI_ADD) && !s_stickHasRows)
        return s_stickShownAt && now - s_stickShownAt < STICK_SHOW_MS;
    if (state != AppState::CLEAR) return true;
    return s_stickShownAt && now - s_stickShownAt < STICK_SHOW_MS;
}
static TouchPoint stickPoll() {
    TouchPoint tp = { false, 0, 0 };
    const uint32_t now = millis();
    const int w = tft.width(), h = tft.height();
    // A scripted drag: down in the middle, then a row's worth a frame, then
    // up. Three steps is three rows, which is a page less one on this screen.
    if (s_stickDrag) {
        if (s_stickDragStep > 3) { s_stickDrag = 0; s_stickPtsAt = 0; return tp; }
        tp.valid = true;
        tp.x = w / 2;
        tp.y = h / 2 - s_stickDrag * 12 * s_stickDragStep;
        s_stickDragStep++;
        return tp;
    }
    // A new screen starts with its first stop and no "key just pressed": the
    // key that opened it does not count, so a scan opening on nothing found
    // shows no highlight.
    if (state != s_stickStopState) {
        s_stickStopState = state; s_stickStop = 0; s_listPend = 0;
        s_stickShownAt = 0;
    }
    StickPt pts[STICK_STOPS_MAX];
    uint8_t n = stickStops(pts);
    if (s_stickStop >= n) s_stickStop = 0;
#if SQW_DEVTOOLS
    SmallKeys keys = smallKeysRead();
    devKeysMerge(keys);
#else
    const SmallKeys keys = smallKeysRead();
#endif
    const bool k1 = keys.press;
    if (keys.home) {
        s_stickHome = true;
        Serial.println("[keys] home");
    }
    // CHARGE MODE wakes on a tap: on these boards, any key is that tap.
    if (chargeModeOn() && (keys.next || keys.prev || keys.select || keys.back || keys.press)) {
        s_stickHoldPt = { (int16_t)(w / 2), (int16_t)(h / 2), 0 };
        s_stickHoldUntil = now + 120;
        tp.valid = true; tp.x = w / 2; tp.y = h / 2;
        return tp;
    }
    // A card that closes on a tap anywhere: SELECT is that tap. Before the
    // wake below, which sets lastTouch: the card debounces against it and
    // would throw its own tap away.
    if (!n && keys.select && state == AppState::OUTFIT_UNLOCK && !s_stickHoldUntil) {
        s_stickHoldPt = { (int16_t)(w / 2), (int16_t)(h / 2), 0 };
        s_stickHoldUntil = now + 120;
        tp.valid = true; tp.x = w / 2; tp.y = h / 2;
        return tp;
    }
    // A screen with nothing to point at (FOB MODE) still wakes on a key.
    if (!n && (keys.next || keys.prev || keys.select)) lastTouch = now;
    // A list step waiting on the redraw: see stickListStep().
    if (s_listPend && stickListSettle(pts, n)) {
        Serial.printf("[keys] stop %u of %u at %d,%d (screen %u)\n", (unsigned)s_stickStop + 1, (unsigned)n,
                      (int)pts[s_stickStop].x, (int)pts[s_stickStop].y, (unsigned)state);
    }
    if ((keys.next || keys.prev) && n && !s_listPend) {
        // A hidden cursor (only ever on the main screen) just reappears.
        // Everywhere else every press moves.
        if (!stickCursorShown(now)) {
        } else if (keys.dir) {
            // The way the ball or stick went: the stop that way on the screen.
            const bool vert = keys.dir <= 2;
            if (!(vert && stickListStep(keys.dir == 2, pts, n, true))) {
                const int to = stickDirStop(pts, n, s_stickStop, keys.dir);
                if (to >= 0) s_stickStop = (uint8_t)to;
            }
        } else if (!stickListStep(keys.next, pts, n)) {
            s_stickStop = (uint8_t)((s_stickStop + (keys.next ? 1 : n - 1)) % n);
        }
        s_stickShownAt = now ? now : 1;
        lastTouch = now;
        if (!s_listPend)
            Serial.printf("[keys] stop %u of %u at %d,%d (screen %u)\n", (unsigned)s_stickStop + 1, (unsigned)n,
                          (int)pts[s_stickStop].x, (int)pts[s_stickStop].y, (unsigned)state);
    }
    // BACK: a tap on the screen's own way back. A screen with none goes home.
    if (keys.back && !s_stickHoldUntil && !s_stickDrag) {
        // Not lastTouch: the screens debounce a tap against it, and this IS
        // the tap. It sets lastTouch itself when the screen takes it.
        StickPt at = { 0, 0, 0 };
        if (stickBackPoint(at)) {
            s_stickHoldPt = at;
            s_stickHoldUntil = now + 120;
            Serial.printf("[keys] back at %d,%d (screen %u)\n", (int)at.x, (int)at.y, (unsigned)state);
            tp.valid = true; tp.x = at.x; tp.y = at.y;
            return tp;
        }
        s_stickHome = true;
        Serial.println("[keys] back: no way back here, going home");
    }
    // SELECT: a tap at the cursor (a hold on a long-press stop, a scroll on an
    // arrow). With the cursor hidden it only shows where it is.
    if (keys.select && n && !s_stickHoldUntil && !s_stickDrag) {
        if (!stickCursorShown(now)) {
            s_stickShownAt = now ? now : 1;
        } else {
            const StickPt at = pts[s_stickStop];
            s_stickShownAt = now ? now : 1;
            Serial.printf("[keys] select %u at %d,%d (screen %u)\n", (unsigned)s_stickStop + 1, (int)at.x, (int)at.y, (unsigned)state);
            if (at.kind == 1 || at.kind == 2) {
#if SQUACH_MESH
                if (state == AppState::MESH_MENU) { uiMeshMenuScroll(at.kind == 1 ? 3 : -3); s_stickPtsAt = 0; return tp; }
#endif
                s_stickDrag = at.kind == 1 ? 1 : -1;
                s_stickDragStep = 0;
                return tp;
            }
            s_stickHoldPt = at;
            s_stickHoldUntil = now + (at.kind == 3 ? 650 : 120);
            tp.valid = true; tp.x = at.x; tp.y = at.y;
            return tp;
        }
    }
    if (s_stickHoldUntil) {
        if ((int32_t)(now - s_stickHoldUntil) < 0) {
            tp.valid = true; tp.x = s_stickHoldPt.x; tp.y = s_stickHoldPt.y;
            s_stickKey1Was = k1;
            return tp;
        }
        s_stickHoldUntil = 0;
        s_stickPtsAt = 0;
    }
    if (k1 && !s_stickKey1Was && pts[s_stickStop].kind == 3) {
        s_stickHoldPt = pts[s_stickStop];
        s_stickHoldUntil = now + 650;
        s_stickShownAt = now ? now : 1;
        s_stickKey1Was = k1;
        tp.valid = true; tp.x = s_stickHoldPt.x; tp.y = s_stickHoldPt.y;
        return tp;
    }
    if (k1 && (pts[s_stickStop].kind == 1 || pts[s_stickStop].kind == 2)) {
        if (!s_stickKey1Was) {
            lastTouch = now;
#if SQUACH_MESH
            // This one has no drag of its own to script: it never scrolled
            // before there was a screen too short for it.
            if (state == AppState::MESH_MENU) { uiMeshMenuScroll(pts[s_stickStop].kind == 1 ? 3 : -3); s_stickPtsAt = 0; }
            else
#endif
            {
                s_stickDrag = pts[s_stickStop].kind == 1 ? 1 : -1;
                s_stickDragStep = 0;
            }
        }
    } else if (k1) {
        tp.valid = true;
        tp.x = pts[s_stickStop].x;
        tp.y = pts[s_stickStop].y;
    }
    if (k1) s_stickShownAt = now ? now : 1;
    s_stickKey1Was = k1;
    return tp;
}

// The cursor: amber brackets round the stop, or an arrow on the two that
// scroll, drawn last, over the frame.
// ---- the focus highlight ---------------------------------------------------
// The whole button under the cursor lights up: a purple > cyan > pink
// gradient sliding through its background, its text and edges knocked to
// black on top, a border flashing white and pink, and a stutter every few
// frames. Squachware's own palette (docs/SQUACHWARE-AESTHETIC.md), turned up.
//
// What counts as "the button" is asked of the screen itself: whatever its own
// hit test names at the cursor, grown outwards until the answer changes.

// What is at (x,y) on this screen, as an id: the same id across one button,
// a different one on the next, -1 where nothing answers. Only hit tests that
// answer without acting.
static int stickRegionId(int x, int y) {
    const int w = tft.width(), h = tft.height();
    // HUNT is not one: its BACK and STOP are a centred pair of their own.
    const bool barScreen = state == AppState::CLEAR || state == AppState::LOG ||
                           state == AppState::DIAGNOSTICS;
    if (barScreen && !(state == AppState::LOG && s_confirmPending)) {
        const Theme::ButtonBarGeom bar = Theme::computeButtonBar(w, h);
        for (int b = 0; b < 3; b++)
            if (x >= bar.x[b] && x < bar.x[b] + bar.w[b] && y >= bar.y && y < bar.y + bar.h) return 9100 + b;
    }
    if (stickIsSweep()) return stickSweepId(x, y);
    if (stickIsList()) {
        const int id = stickListId(x, y);
        if (id >= 0) return id;
        if (state == AppState::RAWSCAN) {
            const RawScanTap r = uiRawScanHitTest(x, y, w, h);
            return r == RawScanTap::NONE ? -1 : 9200 + (int)r;
        }
        if (state != AppState::LOG && uiSettingsTapPinnedBack(*canvas, x, y, w, h)) return 9000;
        return -1;
    }
    switch (state) {
        case AppState::CLEAR: {
            if (s_scanPickerOpen) return -1;
            DetectionType col;
            if (uiClearCounterHit(x, y, col)) return 9500 + (int)col;
            if (uiClearBubbleHit(x, y))      return 9600;
            if (uiClearSquadHit(x, y))       return 9601;
            if (uiClearWatchPillHit(x, y))   return 9602;
            return -1;
        }
        case AppState::RAWSCAN: {
            const RawScanTap r = uiRawScanHitTest(x, y, w, h);
            return r == RawScanTap::NONE ? -1 : 9200 + (int)r;
        }
        case AppState::ALERT: {
            if (s_infoPending) return -1;
            const int chipHit = uiAlertHitSnoozeChip(x, y, w, h);
            if (chipHit >= 0)                   return 9407 + chipHit;
            if (uiAlertHitSnooze(x, y, w, h))   return 9400;
            if (uiAlertHitHunt(x, y, w, h))     return 9401;
            if (uiAlertHitMoreInfo(x, y, w, h)) return 9402;
            if (uiAlertHitRing(x, y, w, h))     return 9404;
            if (uiAlertHitIgnore(x, y, w, h))   return 9403;
            if (uiAlertHitWatch(x, y, w, h))    return 9405;
            if (uiAlertHitQueue(x, y, w, h))    return 9406;
            return -1;
        }
        case AppState::HUNT:
            if (uiHuntHitBack(x, y, w, h)) return 9700;
            if (uiHuntHitStop(x, y, w, h)) return 9701;
            return -1;
        case AppState::DESK:
            if (uiDeskHitBack(x, y, w, h))     return 9300;
            if (uiDeskHitTimer(x, y, w, h))    return 9301;
            if (uiDeskHitSettings(x, y, w, h)) return 9302;
            return -1;
        default: return -1;
    }
}

// RGB332 from 8-bit channels: the frame sprite's own pixel format.
static inline uint8_t rgb332(uint8_t r, uint8_t g, uint8_t b) {
    return (uint8_t)((r & 0xE0) | ((g & 0xE0) >> 3) | (b >> 6));
}

static void stickDrawCursor(TFT_eSPI& t, uint32_t now) {
    if (!stickCursorShown(now)) return;
    StickPt pts[STICK_STOPS_MAX];
    const uint8_t n = stickStops(pts);
    if (s_stickStop >= n) return;
    const StickPt p = pts[s_stickStop];
    const int w = tft.width(), h = tft.height();

    // The button's rectangle: grown from the cursor while the id holds.
    int x0, x1, y0, y1;
    bool region = false;
    const int id = (p.kind == 1 || p.kind == 2 || s_stickRectOn) ? -1 : stickRegionId(p.x, p.y);
    if (s_stickRectOn) {
        const StickRect& r = s_stickRect[s_stickStop];
        x0 = r.x; y0 = r.y; x1 = r.x + r.w - 1; y1 = r.y + r.h - 1;
        region = r.w >= 6 && r.h >= 6;
    } else if (id >= 0) {
        x0 = x1 = p.x; y0 = y1 = p.y;
        while (x0 > 0     && stickRegionId(x0 - 1, p.y) == id) x0--;
        while (x1 < w - 1 && stickRegionId(x1 + 1, p.y) == id) x1++;
        while (y0 > 0     && stickRegionId(p.x, y0 - 1) == id) y0--;
        while (y1 < h - 1 && stickRegionId(p.x, y1 + 1) == id) y1++;
        region = (x1 - x0) >= 6 && (y1 - y0) >= 6;
    }
    if (!region) {
        // No button to ask about (Squachy, a tile, an icon, a scroll arrow):
        // a box round the point, frame only, the thing inside left alone.
        const int rx = (p.kind == 1 || p.kind == 2) ? 9 : 14, ry = (p.kind == 1 || p.kind == 2) ? 8 : 11;
        x0 = p.x - rx; x1 = p.x + rx; y0 = p.y - ry; y1 = p.y + ry;
    }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w - 1) x1 = w - 1;
    if (y1 > h - 1) y1 = h - 1;

    // The gradient, built once: purple > cyan > pink > purple, 24 steps.
    static uint8_t grad[24];
    static bool gradOk = false;
    if (!gradOk) {
        static const uint8_t K[4][3] = { { 0xB4, 0x00, 0xFF }, { 0x00, 0xFF, 0xF5 }, { 0xFF, 0x2E, 0xC8 }, { 0xB4, 0x00, 0xFF } };
        for (int i = 0; i < 24; i++) {
            const int seg = i / 8, f = i % 8;
            uint8_t c[3];
            for (int k = 0; k < 3; k++) c[k] = (uint8_t)(K[seg][k] + (K[seg + 1][k] - K[seg][k]) * f / 8);
            grad[i] = rgb332(c[0], c[1], c[2]);
        }
        gradOk = true;
    }

    // The flicker: a new beat every 70 ms. Most beats slide the gradient,
    // about one in six flashes it white-hot, one in seven runs it backwards.
    const uint32_t beat = now / 70;
    const uint32_t mix = beat * 2654435761u;
    const bool flash = (mix >> 26) % 6 == 0;
    const bool back = (mix >> 24) % 7 == 0;
    const int slide = (int)((now / 35) % 24);

    uint8_t* buf = (frame.getColorDepth() == 8) ? frame.buf() : nullptr;
    const int bw = frame.bufW();
    if (region && buf && &t == (TFT_eSPI*)&frame) {
        const int rw = x1 - x0 + 1;
        // The button's own face is its most common colour, dark or light:
        // everything else in it is text or edge. Brightness alone took the
        // Win95 buttons' grey face for ink and blacked them out whole.
        uint8_t face = 0;
        {
            static uint16_t hist[256];
            memset(hist, 0, sizeof hist);
            for (int y = y0; y <= y1; y++) {
                const uint8_t* row = buf + y * bw;
                for (int x = x0; x <= x1; x++) hist[row[x]]++;
            }
            for (int c = 1; c < 256; c++) if (hist[c] > hist[face]) face = (uint8_t)c;
        }
        for (int y = y0; y <= y1; y++) {
            uint8_t* row = buf + y * bw;
            for (int x = x0; x <= x1; x++) {
                const uint8_t v = row[x];
                const bool ink = v != face;
                if (ink) { row[x] = 0x00; continue; }
                if (flash) { row[x] = 0xFF; continue; }
                int gi = (x - x0) * 24 / rw + (back ? -slide : slide) + (y - y0) / 3;
                gi %= 24; if (gi < 0) gi += 24;
                row[x] = grad[gi];
            }
        }
    }
    // The border: a cyan/purple ring, then 2 px white and pink by turns,
    // all INSIDE the button. A screen repaints its own buttons and often
    // nothing around them, so a ring drawn outside stayed behind as a ghost.
    const uint16_t edge = (beat & 1) ? TFT_WHITE : Theme::PINK;
    t.drawRect(x0, y0, x1 - x0 + 1, y1 - y0 + 1, (beat % 3 == 0) ? Theme::CYAN : Theme::PURPLE);
    if (x1 - x0 > 6 && y1 - y0 > 6) {
        t.drawRect(x0 + 1, y0 + 1, x1 - x0 - 1, y1 - y0 - 1, edge);
        t.drawRect(x0 + 2, y0 + 2, x1 - x0 - 3, y1 - y0 - 3, edge);
    }
    if (p.kind == 1 || p.kind == 2) {
        // The scroll arrow, drawn bold over its box.
        const bool down = p.kind == 1;
        t.fillRect(x0 + 2, y0 + 2, x1 - x0 - 3, y1 - y0 - 3, (beat & 2) ? Theme::CYAN : Theme::PINK);
        for (int i = 0; i < 7; i++) {
            const int half = down ? 6 - i : i;
            t.drawFastHLine(p.x - half, p.y - 3 + i, 2 * half + 1, TFT_BLACK);
        }
    }
}
#endif

// Raw touch -> screen, the same way on every board: the Fit gives a point
// in the panel's native (rotation 0) frame, and the rotation step turns it
// into this rotation's coordinates. No board has its own maths any more.
static TouchPoint pollTouch() {
    TouchPoint tp = { false, 0, 0 };
    int16_t a, b;
    const bool gotTouch = sampleTouchRaw(a, b);
#if   defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
    // A moving finger on these panels fails rawReadFiltered()'s "two reads
    // agree" test now and then, and each failure looked like a lift: the
    // drag ended, the next good read began a new press, and lifting off
    // that one was a tap on whatever lay under it -- scrolling picked rows
    // at random (#134). Gaps this short are now ridden over at the last
    // good point; only a longer silence is a release.
    static TouchPoint s_held = { false, 0, 0 };
    static uint32_t   s_heldMs = 0;
    constexpr uint32_t HOLD_OVER_MS = 120;
    if (!gotTouch) {
        if (s_held.valid && millis() - s_heldMs <= HOLD_OVER_MS) return s_held;
        s_held.valid = false;
        return tp;
    }
#else
    if (!gotTouch) return tp;
#endif
    const int w = tft.width(), h = tft.height();
    float sx, sy;
    TouchFit::toScreen(s_touchFit, a, b, screenRotation, sx, sy);
    // Truncated, as the map() calls this replaced were.
    tp.x = (int)sx;
    tp.y = (int)sy;
    // Clamp into bounds instead of invalidating -- the map extrapolates, it
    // doesn't clip, so a touch landing just past a calibrated edge
    // (completely normal: fingers don't land exactly on the pixel a
    // calibration sampled) used to read as "no touch at all" rather than
    // "slightly imprecise at the edge". Confirmed on real hardware that even
    // a technically-valid calibration could leave EVERY touch just outside
    // bounds and the whole screen unresponsive, since a rejected touch and
    // no touch look identical downstream. A hard sanity cap (2x the screen
    // dimension either direction) still rejects genuinely wild readings.
    bool sane = tp.x > -w && tp.x < 2 * w && tp.y > -h && tp.y < 2 * h;
    if (sane) {
        if (tp.x < 0) tp.x = 0; else if (tp.x >= w) tp.x = w - 1;
        if (tp.y < 0) tp.y = 0; else if (tp.y >= h) tp.y = h - 1;
    }
    tp.valid = sane;
#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
    if (sane) { s_held = tp; s_heldMs = millis(); }
#endif
    return tp;
}

// ---- Raw readers ----
static bool rawReadCap(int16_t& a, int16_t& b) {
    uint16_t nx, ny;
    if (!CapTouch::read(nx, ny)) return false;
    a = (int16_t)nx;
    b = (int16_t)ny;
    return true;
}

static bool rawReadResistive(int16_t& a, int16_t& b) {
#if defined(TOUCH_SHARES_DISPLAY_BUS) || defined(CYD35R)
    // None of these boards' `touch` (XPT2046_Touchscreen) object is ever
    // begin()'d -- a second SPI driver on the display's own bus produced
    // garbage -- so this goes through TFT_eSPI's raw-touch accessors.
    // getTouchRaw() alone always returns true in TFT_eSPI 2.5.43, so the
    // actual "is a finger down" gate is the pressure threshold.
    if (tft.getTouchRawZ() < 350) return false;
    uint16_t rx, ry;
    tft.getTouchRaw(&rx, &ry);
    a = (int16_t)rx;
    b = (int16_t)ry;
    return true;
#else
    if (!touch.tirqTouched() || !touch.touched()) return false;
    TS_Point p = touch.getPoint();
    a = (int16_t)p.x;
    b = (int16_t)p.y;
    return true;
#endif
}

#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
// AWOK and the 3.5" used TFT_eSPI's getTouch(), whose filtering is part of
// how their touch feels. It is private to the library (validTouch()), so it
// is repeated here step for step: wait for the pressure to stop rising,
// then two reads that must agree within _RAWERR (20).
//
// A cheap pressure read comes FIRST. The debounce loop pays a delay(1) per
// turn even when nobody is touching, and on the 3.5" that measured 12.9 ms
// of a 106 ms frame -- more than a tenth of the device's time asking a
// screen nobody was touching. Same 600 threshold the library uses, so a
// touch it would have seen is a touch this sees.
static bool rawReadFiltered(int16_t& a, int16_t& b) {
    const uint16_t THRESHOLD = 600, RAWERR = 20;
    if (tft.getTouchRawZ() <= THRESHOLD) return false;
    uint16_t z1 = 1, z2 = 0;
    while (z1 > z2) { z2 = z1; z1 = tft.getTouchRawZ(); delay(1); }
    if (z1 <= THRESHOLD) return false;
    uint16_t x1, y1, x2, y2;
    tft.getTouchRaw(&x1, &y1);
    delay(1);
    if (tft.getTouchRawZ() <= THRESHOLD) return false;
    delay(2);
    tft.getTouchRaw(&x2, &y2);
    if (abs((int)x1 - (int)x2) > RAWERR || abs((int)y1 - (int)y2) > RAWERR) return false;
    a = (int16_t)x1;
    b = (int16_t)y1;
    return true;
}
#endif

// The one reader pollTouch(), the calibration and the diagnostics screen all
// use, so what the calibration measures is exactly what touch then reads.
static bool readTouchRaw(int16_t& a, int16_t& b) {
    if (usingCapTouch) return rawReadCap(a, b);
#if   defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
    return rawReadFiltered(a, b);
#else
    return rawReadResistive(a, b);
#endif
}

#if defined(SENSE_CYD_APP)
// HUMAN SENSING's SLEEP: the backlight off while sensing runs on (VITALS by
// the bed all night); the next tap or key only wakes it.
static bool s_senseDark = false;
static void applyBrightness();
static void senseWake()  { if (!s_senseDark) return; s_senseDark = false; applyBrightness(); Serial.println("[sense] screen on"); }
static void senseSleep() { if (s_senseDark) return; s_senseDark = true; applyBrightness(); Serial.println("[sense] SLEEP: screen off, sensing runs on"); }
#endif

// Set by the power-saver timer in loop(). Kept out of Settings on purpose:
// it is a live state, not a preference, and it must never be persisted --
// coming back from a reboot into a dimmed screen with no memory of why would
// look exactly like a broken backlight.
static bool s_screenDimmed = false;
// The BOOT button (GPIO0) on the plain-ESP32 CYDs: a short press turns the
// screen off or on, a long one starts CHARGE MODE. The S3 boards and the
// CrowPanel are left out until somebody has pressed theirs -- except the
// Freenove 3.5", whose one button is GPIO0 like a CYD's.
// Not the Waveshare C5: its BOOT is GPIO28, and GPIO0 is the I2C bus's SDA --
// every byte of touch traffic would read as a press.
// SQUACHSIM_BOOT is the browser emulator's drawn BOOT button (simBootPress
// below); no board defines it.
#if (defined(ESP32) && (!defined(SQW_S3) || defined(FREENOVE_S3_35)) && !defined(CROWPANEL7) && !defined(TAB5) && !defined(WAVESHARE_C5)) || defined(SQUACHSIM_BOOT)
#define SQW_BOOT_BTN 1
#else
#define SQW_BOOT_BTN 0
#endif
#if SQW_BOOT_BTN
static constexpr uint8_t BOOT_BUTTON_PIN = 0;
#endif
// POCKET MODE: the boards with a button for it. The T-Deck uses its
// trackball, held 2 s (tdeckPocketBall).
#if defined(TWATCH_S3) || SQW_BOOT_BTN || defined(TDECK_PLUS) || defined(MEOWKIT)   // the MeowKit: its power button's short press
#define SQW_POCKET 1
#else
#define SQW_POCKET 0
#endif
#if SQW_POCKET
// POCKET MODE. A crown press (or the CYDs' BOOT button) with the screen on
// turns it off at once, cable or not, and only another press turns it back
// on: a touch does not, so a board in a pocket or a bag cannot be woken by
// whatever it is rubbing against. Alerts still borrow the screen while they
// are up (see the power saver in loop()), then it goes dark again.
static bool     s_crownDark   = false;
// When the button was pressed: an alert already on screen then is one the
// press was meant to put out, so only alerts after it light the screen.
static uint32_t s_crownPressAt = 0;
// The first time ever, the screen stays on a moment to say how to get out.
static uint32_t s_pocketNoteUntil = 0;
static const uint32_t POCKET_NOTE_MS = 4000;
static const char* const POCKET_HOW = "Press BOOT again to wake";

// Every short press of the button: in or out of pocket mode, or just a wake
// when it was the screen timeout that dimmed the screen.
static void pocketPress(uint32_t now) {
    if (s_crownDark) {
        s_crownDark = false;
        s_pocketNoteUntil = 0;
        lastTouch = now;
        Serial.println("[pocket] off");
    } else if (s_screenDimmed) {
        lastTouch = now;
    } else {
        s_crownDark = true;
        s_crownPressAt = now;
        if (!Settings::pocketNoteShown()) {
            Settings::markPocketNoteShown();
            s_pocketNoteUntil = now + POCKET_NOTE_MS;
            if (!s_pocketNoteUntil) s_pocketNoteUntil = 1;
            Theme::showToast("POCKET MODE", POCKET_HOW, Theme::CYAN, POCKET_NOTE_MS);
        }
        Serial.println("[pocket] on");
    }
}
#if defined(SQUACHSIM_BOOT)
// The browser emulator's BOOT button (sw_boot in sim/main_wasm.cpp): the
// short press bootButtonTick() hands over on a board. That code reads GPIO0,
// which the emulator has not got.
void simBootPress() { pocketPress(millis()); }
#endif
#endif

static void applyCpuClock();
static void applyBrightness() {
    uint8_t duty = s_screenDimmed ? Settings::dimLevel() : Settings::brightness();
#if defined(SENSE_CYD_APP)
    if (s_senseDark) duty = 0;
#endif
#if SQW_BOOT_BTN || defined(MEOWKIT)
    if (s_crownDark && s_screenDimmed) duty = 0;   // the button turns it OFF, whatever DIM LEVEL says
#endif
    ledcWrite(BL_CH_ORIG, duty);
    ledcWrite(BL_CH_CAP,  duty);
    ledcWrite(BL_CH_AWOK, duty);
}

// 240, 160 or 80 MHz. Never lower: the radio needs an 80 MHz APB clock, and
// the display's SPI divisor and the console's baud divisor are both derived
// from it, so going under would take out scanning, the panel and the serial
// console in one move. Only called when the value actually changes --
// setCpuFrequencyMhz() reconfigures peripherals, so calling it every frame
// would be both wasteful and a good way to find a driver's re-entrancy bug.
static uint16_t s_cpuMhzApplied = 240;
// TERMINAL MODE at rest (see terminalRestBudgetUs): 80 MHz. Not on the Tab5
// (a P4: other clocks) or the CrowPanel 7 (its RGB panel is fed by the CPU).
static bool s_termRest = false;
static void applyCpuClock() {
    uint16_t want = Settings::cpuMhz();
    if (s_termRest && want > 80) want = 80;
    if (want == s_cpuMhzApplied) return;
    setCpuFrequencyMhz(want);
    s_cpuMhzApplied = want;
}

static int16_t minSpread() {
    return usingCapTouch ? CAP_TOUCH_MIN_SPREAD : RESISTIVE_MIN_SPREAD;
}

// Loads the saved Fit, or builds the mapping this board used before the
// five-target calibration existed, so a board that has not calibrated yet
// (or skips it) behaves exactly as it did.
//   - 2.8" boards and the Phantom: their old min/max calibration if one is
//     saved, else the compiled-in ranges. The old pollTouch() maths was
//     exactly fromRanges() plus rotation; test/touchfit_test.cpp checks it.
//   - AWOK and 3.5": their old TFT_eSPI blob, converted.
static void initTouchFit() {
    const bool portrait = (screenRotation & 1) == 0;
    const int w0 = portrait ? tft.width() : tft.height();
    const int h0 = portrait ? tft.height() : tft.width();

    TouchFit::Fit saved;
    if (TouchCal::loadFit(saved) && saved.w0 == w0 && saved.h0 == h0) {
        s_touchFit = saved;
        s_calSource = CalSource::SAVED;
        Serial.println("Loaded saved touch calibration.");
        return;
    }

    s_calSource = CalSource::BUILT_IN;
#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
    TouchFit::Fit old;
    if (fitFromTftEspiBlobs(old)) {
        s_touchFit = old;
        s_calSource = CalSource::OLD_SAVED;
        Serial.println("Touch: using the calibration older firmware saved.");
        return;
    }
#endif
    TouchCal::Cal cal;
    if (TouchCal::load(cal, minSpread())) {
        // How older firmware's applyCal() read the four numbers.
        if (usingCapTouch) {
            CAP_NX_MAX = (uint16_t)cal.aTop;  CAP_NX_MIN = (uint16_t)cal.aBottom;
            CAP_NY_MIN = (uint16_t)cal.bLeft; CAP_NY_MAX = (uint16_t)cal.bRight;
        } else {
            RAW_X_MAX = (uint16_t)cal.aTop;   RAW_X_MIN = (uint16_t)cal.aBottom;
            RAW_Y_MIN = (uint16_t)cal.bLeft;  RAW_Y_MAX = (uint16_t)cal.bRight;
        }
        s_calSource = CalSource::OLD_SAVED;
        Serial.println("Touch: using the calibration older firmware saved.");
    }
    s_touchFit = usingCapTouch
        ? TouchFit::fromRanges(CAP_NX_MIN, CAP_NX_MAX, CAP_NY_MIN, CAP_NY_MAX, w0, h0)
        : TouchFit::fromRanges(RAW_X_MIN, RAW_X_MAX, RAW_Y_MIN, RAW_Y_MAX, w0, h0);
}

// esp_reset_reason() as a short, human-readable string -- the
// diagnostics screen's answer to "did it actually crash", the exact
// question a live serial monitor was needed for earlier today.
static const char* resetReasonName() {
    switch (g_resetReason) {
        case ESP_RST_POWERON:   return "power-on";
        case ESP_RST_SW:        return "software";
        case ESP_RST_PANIC:     return "PANIC/crash";
        case ESP_RST_INT_WDT:   return "interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "task watchdog";
        case ESP_RST_WDT:       return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "deep sleep wake";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "unknown";
    }
}

// ---- State transitions ----

// Long-press-to-watch/hunt confirmation -- see the LOG and RAWSCAN
// cases in loop(). Owned here rather than in ui_log.cpp/ui_rawscan.cpp
// so main.cpp can decide what WATCH/HUNT actually do (call
// DetectionEngine::watchBle/watchWifi/huntBle/huntWifi) without those
// modules needing to know about DetectionEngine's tracking API at all,
// just how to draw/hit-test the panel they're given. Shared by both
// screens since only one can ever be showing at a time.
static uint8_t s_confirmMac[6];
// Which DEVICE the MORE INFO page is about, not just which type: the label
// and name off the log entry, which is what device_info.cpp matches on. The
// alert keeps its own copy for when its MORE INFO is tapped.
static char s_confirmVendor[16] = "";
static char s_confirmName[sizeof(Detection::name)]     = "";
static char s_alertVendor[16]   = "";
static char s_alertName[sizeof(Detection::name)]       = "";
static char    s_confirmLabel[24];
// True when s_confirmLabel is a device/network self-name (mask in Privacy
// Mode). False when it is a type/vendor fallback - privacy.h leaves makers
// and types untouched (#92: RING was shown as RIN*** -> "RIN").
static bool    s_confirmLabelIsName = false;
// PRIVACY MODE's view of the two strings the confirm panel and MORE INFO
// draw. The real ones stay in s_confirmLabel / s_confirmName: they are what
// WATCH and HUNT hand the engine.
static const char* privLabel(const char* in) { static char b[40]; return Privacy::name(in, b, sizeof b); }
static const char* privName(const char* in)  { static char b[40]; return Privacy::name(in, b, sizeof b); }
static const char* confirmLabelOnScreen() {
    return s_confirmLabelIsName ? privLabel(s_confirmLabel) : s_confirmLabel;
}
// LOG's long-press sets this per-row (BLE vs WiFi isn't implied by a
// "current mode" the way it is for RAWSCAN, which already knows that
// from s_rawScanIsBle) -- RAWSCAN's own WATCH/HUNT branches don't
// touch this, only LOG's do.
static bool    s_confirmIsBle = true;
static bool s_alertLastFree = false;
static bool s_alertSpam     = false;   // this alert is a spam flood's one announcement

// The sighting a screen should announce now, or null: one the engine has
// pointed latest() at since a screen last asked (latestSeq() moved), and only
// while it is fresh. Asking consumes it, so each catch is announced once.
//
// This replaced "firstSeen within 200 ms of this pass", which dropped any
// catch the loop did not look at quickly enough: at 5 fps (POWER SAVER) a pass
// is 200 ms, and one slow pass (an SD append, a flash erase) was enough. The
// catch stayed in the LOG and the counters, with no card, no sound and no
// heads-up. A catch made while a screen that does not announce was up
// (SETTINGS, LOG) is still let go: by the time the main screen is back it is
// older than ALERT_FRESH_MS, as it was before.
static const uint32_t ALERT_FRESH_MS = 2000;
static uint32_t s_alertSeqSeen = 0;
static const Detection* freshCatch(uint32_t now) {
    const uint32_t seq = engine.latestSeq();
    if (seq == s_alertSeqSeen) return nullptr;
    const Detection* d = engine.latest();
    if (!d) { s_alertSeqSeen = seq; return nullptr; }
    // Stamped on a radio task a moment after `now` was read: the next pass.
    const int32_t age = (int32_t)(now - d->firstSeen);
    if (age < 0) return nullptr;
    s_alertSeqSeen = seq;
    return age <= (int32_t)ALERT_FRESH_MS ? d : nullptr;
}

// Whether a sighting may take the screen, and AUTO SNOOZE's bookkeeping
// with it. Call it once for each alert about to be raised and obey the
// answer -- it counts, so asking twice spends two of the device's allowance.
//
// The WATCH target is exempt outright. Asking to be told about one device is
// the clearest statement of intent this board takes, and a feature whose
// whole job is to interrupt less must never be the thing that overrides it.
// BUSY HERE: after a run of cards in a crowded place, the home screen gets a
// breather before the next automatic card. A new device every six seconds
// used to keep the card up for good: each catch joined the line behind the
// card on screen, so the line never emptied. Catches in the breather (and
// any the line had no room for) are in the LOG; a toast counts them when it
// ends. Set by leaveAlert() only when the run that ended was busy, so a
// quiet street never sees it.
static const uint32_t ALERT_BREATHER_MS = 15000;
static uint32_t s_breatherUntil = 0;   // 0 = none
static uint16_t s_alertHeld     = 0;   // caught, gated in, never shown as a card
static bool alertBreathing(uint32_t now) {
    return s_breatherUntil && (int32_t)(s_breatherUntil - now) > 0;
}
// A catch that passed every gate but gets no card of its own: counted for the
// toast, and the squad still hears about the serious ones -- held is not the
// same as not worth saying.
static void holdCatch(const Detection& d) {
    s_alertHeld++;
#if SQUACH_MESH
    if (&d == engine.latest() && engine.latestIsNew())
        MeshTalk::noteCatch((uint8_t)d.type, d.rssi, d.mac, millis());
#else
    (void)d;
#endif
}
static bool alertMayInterrupt(const Detection& d) {
#if SQW_DEVTOOLS
    if (g_devQuiet) return false;   // QUIET on the console: no alert takes the screen
#endif
    const bool exempt = engine.isWatched(d.mac, true) || engine.isWatched(d.mac, false);
    // The breather: held before AUTO SNOOZE counts it, so a device that was
    // never shown does not spend one of its cards -- and before a flood's one
    // announcement, which is then still there to be made when it ends.
    if (!exempt && alertBreathing(millis())) { holdCatch(d); return false; }
    // A flood of fake tags of this type: one alert says so, and the rest are
    // logged without interrupting until it has been quiet five minutes. See
    // spam_watch.h. A device you asked to WATCH still always gets through.
    s_alertSpam = false;
    if (!exempt && d.channel == 0 && engine.spam().active((uint8_t)d.type, millis())) {
        if (!engine.spam().takeAnnounce((uint8_t)d.type)) return false;
        s_alertSpam     = true;
        s_alertLastFree = false;
        Serial.printf("[spam] %s flood announced: %u fakes so far\n", detectionTypeName(d.type),
                      (unsigned)engine.spam().fakes((uint8_t)d.type));
        return true;
    }
    const bool still = false;
    const DetectionEngine::AlertGate g = engine.alertGate(d.mac, Settings::autoQuietAfter(), exempt, still);
    switch (g) {
        case DetectionEngine::AlertGate::HOLD:       return false;
        case DetectionEngine::AlertGate::ALLOW_LAST: s_alertLastFree = true;  break;
        default:                                     s_alertLastFree = false; break;
    }
#if SQW_SPEAKER
    // The speaker's version of the same chirp, under the same four rules.
    // The SOUND row, night and the dimmed screen are checked in play().
    if (&d == engine.latest() && engine.latestIsNew())
        Sound::play(Sound::Id::NEW_DEVICE);
#endif
#if SQUACH_MESH
    // And the squad, for the serious kinds: the same gate, so what this board
    // would not announce to its own owner it does not announce to theirs.
    if (&d == engine.latest() && engine.latestIsNew())
        MeshTalk::noteCatch((uint8_t)d.type, d.rssi, d.mac, millis());
#endif
    return true;
}

// The current alert's target, captured in enterAlert(). Kept separate
// from the s_confirm* trio above on purpose: those belong to LOG's
// long-press confirm panel, and an alert arriving while that panel is
// open would otherwise redirect a WATCH/HUNT the user was part-way
// through choosing at a completely different device.
static uint8_t s_alertMac[6];
static char    s_alertLabel[24];
static bool    s_alertIsBle = true;
// Captured alongside mac/label at row-hold time (LOG) or straight from
// the current alert (ALERT, see enterAlert()) so MORE INFO knows what
// to explain without needing the original Detection* to still be valid
// by the time it's tapped. RAWSCAN's own results aren't necessarily
// matched to any known type at all, so its panel has no INFO button
// and never touches this.
static DetectionType s_confirmType = DetectionType::UNKNOWN;

// The MORE INFO explanation panel -- opened by LOG's confirm panel or
// ALERT's own MORE INFO button (mutually exclusive with LOG's confirm
// panel and with everything else on whichever screen is showing it,
// since only one state is ever active). s_infoShowingPrimer tracks
// which of the (at most) two pages is up: the one-time RSSI/confidence
// primer first if it's never been shown (see Settings::infoPrimerShown()),
// then s_confirmType's own explanation either way.
static bool          s_infoShowingPrimer = false;
// Same "ignore the touch that opened this" gate s_confirmArmed uses,
// applied to the info panel's own GOT IT button.
static bool          s_infoArmed         = false;
// True once the touch that triggered the long-press has actually been
// released. The confirm panel appears mid-hold (finger still down at
// whatever row/result was long-pressed), and without this gate the
// panel's own tap handling -- which only checks "is a touch down past
// the debounce window", not "did a NEW touch just start" -- could fire
// immediately using that still-held position, landing on whichever
// button happens to sit under it. Reset to false every time a fresh
// long-press opens the panel; only tap handling that runs after this
// flips true is ever allowed to register a WATCH/HUNT/CANCEL tap.
static bool    s_confirmArmed = false;

// Every way into touch calibration goes through here: first boot, the
// title-bar long-press, and Settings > CALIBRATE TOUCH. Callers decide where
// to go afterwards, which is the only thing that ever differed between them.
//
// Drawn straight onto tft, not *canvas -- canvas is an offscreen sprite on
// most boards and nothing in the flow pushes it. The frame push remembers
// what it last sent, so it is told the panel changed under it.
//
// SKIP (offered whenever there is a mapping to fall back on) keeps the
// current one, and saves it as the calibration so first boot never asks
// again; from SETTINGS it is simply a cancel.
// The compiled-in ranges are a 2.8" board's. Anywhere else -- the digitisers
// on the display's own bus -- they put taps nowhere near the finger, so a
// board with nothing better has no SKIP to offer.
#if (defined(TOUCH_SHARES_DISPLAY_BUS) || defined(CYD35R) || defined(SQW_S3)) && !defined(MEOWKIT)   // the MeowKit's touch is the panel's pixels
static const bool DEFAULT_TOUCH_USABLE = false;
#else
static const bool DEFAULT_TOUCH_USABLE = true;
#endif

static bool s_calRanThisBoot = false;   // for the RADIO report on the watch
static void runTouchCalibration() {
    // The calibration draws straight at the panel. On the boards whose frames
    // go out from a task of their own, the last one may still be on the wire:
    // drawing over it scrambled the panel's commands and left it white (the
    // Marauder V8, from Settings, 2026-10-12). First boot never saw it -- the
    // task does not exist yet. A no-op everywhere else.
    FramePush::asyncWait();
    s_calRanThisBoot = true;
    TouchFit::Fit fit;
    const bool canSkip = s_calSource != CalSource::BUILT_IN || DEFAULT_TOUCH_USABLE;
    const TouchCal::Outcome r =
        TouchCal::runInteractive(tft, readTouchRaw, screenRotation,
                                 canSkip ? &s_touchFit : nullptr, minSpread(),
                                 Theme::BG, Theme::WHITE, Theme::CYAN, fit);
    if (r == TouchCal::Outcome::SAVED) {
        TouchCal::saveFit(fit);
        s_touchFit = fit;
        s_calSource = CalSource::SAVED;
    } else if (r == TouchCal::Outcome::SKIPPED && s_calSource != CalSource::SAVED) {
        TouchCal::saveFit(s_touchFit);
        s_calSource = CalSource::SAVED;
    }
    FramePush::invalidate();
    // The finger that just did all that counts as a touch: lastTouch was
    // still 0 from boot, so with the power saver on, a calibration longer
    // than the screen timeout came back to a screen already dimmed.
    lastTouch = millis();
}

static void enterBoot() {
    state = AppState::BOOT;
    bootStart = millis();
    transitionStart = bootStart;
    uiBootInit(*canvas);
}

// True while CLEAR's SCAN button has swapped the bottom bar to the
// [BLE][WIFI][BACK] picker (see the CLEAR case's touch handling in
// loop()). Reset on every enterClear() so returning here from
// anywhere else never leaves a stale picker showing.
// The column of the counter tile a tap just landed on.
static DetectionType s_tileColumn = DetectionType::UNKNOWN;

#if SQW_KEYCURSOR
// Where BACK taps on this screen: its own BACK / CANCEL / UP, found with the
// screen's own hit test where that test only answers and never acts, and at
// a fixed point where the screen closes on a tap anywhere. False when the
// screen has no way back of its own; the caller goes home instead.
static bool stickBackPoint(StickPt& at) {
    const int w = tft.width(), h = tft.height();
    auto put = [&](int x, int y) { at = { (int16_t)x, (int16_t)y, 0 }; return true; };
#define sweep(fn) stickSweep(fn, at)
    if (s_infoPending && (state == AppState::LOG || state == AppState::ALERT)) {
        int bx, by;
        if (InfoCard::fresh(millis()) && InfoCard::buttonCenter(0, bx, by)) return put(bx, by);   // the card's BACK
        return put(w / 2, h - 17);   // GOT IT
    }
    switch (state) {
        case AppState::CLEAR:
            if (s_scanPickerOpen) return put(w * 5 / 6 - 4, h - 16);   // the picker's BACK, in DESK's place
            return false;
        case AppState::LOG:
            if (s_confirmPending)
                return sweep([&](int x, int y) { return uiLogHitConfirm(x, y, w, h) == LogConfirmTap::CANCEL; });
            return false;
        case AppState::SETTINGS:
            if (uiSettingsConfirmRow() != SettingsRow::NONE)
                return sweep([&](int x, int y) { return uiSettingsConfirmButtonAt(x, y, w, h) == SettingsConfirmTap::CANCEL; });
            return sweep([&](int x, int y) { return uiSettingsTapPinnedBack(*canvas, x, y, w, h); });
        case AppState::POWER_SAVER:
        case AppState::SECURITY:
        case AppState::DETECTION_FILTER:
        case AppState::MESH_MENU:
        case AppState::IGNORE_LIST:
            return put(w / 2, h - Theme::pinnedBackH(w) / 2);
        case AppState::OUTFIT_UNLOCK:
            return put(w / 2, h / 2);                                  // the card closes on a tap anywhere
        case AppState::CRYPTID_GUIDE: {
            const auto bar = Theme::computeButtonBar(w, h);            // its [ BACK ], bottom left
            return put(bar.x[0] + bar.w[0] / 2, bar.y + bar.h / 2);
        }
        case AppState::DESK:        return sweep([&](int x, int y) { return uiDeskHitBack(x, y, w, h); });
        case AppState::HUNT:        return sweep([&](int x, int y) { return uiHuntHitBack(x, y, w, h); });
        case AppState::DIAGNOSTICS: return sweep([&](int x, int y) { return uiDiagnosticsHitBack(x, y, w, h); });
        case AppState::RAWSCAN:
            return sweep([&](int x, int y) { return uiRawScanHitTest(x, y, w, h) == RawScanTap::BACK; });
        case AppState::ALERT:       return put(w / 3, h / 2);   // the plate: a tap anywhere dismisses
        case AppState::WATCH_ALERT: return put(w / 2, h / 3);
        case AppState::DIARY:
        case AppState::OUTFIT:      return put(w / 2, h / 2);   // a tap away from the arrows goes back
        // Screens whose BACK is only found by a test that answers without
        // acting. The choice on a question screen is the safe one.
        case AppState::WIFI_NETS:
            return sweep([&](int x, int y) { return uiWifiNetsHit(*canvas, x, y, nullptr) == WifiNetsHit::BACK; });
        case AppState::WIFI_ADD:
            return sweep([&](int x, int y) { return uiWifiAddHit(*canvas, x, y, engine, nullptr) == WifiAddHit::BACK; });
        case AppState::MY_ALERTS:
            return sweep([&](int x, int y) { return uiMyAlertsHit(*canvas, x, y, nullptr) == MyAlertsHit::BACK; });
        case AppState::UPDATE:
            return sweep([&](int x, int y) { return uiUpdateHitTest(*canvas, x, y, nullptr) == UpdateHit::BACK; });
        case AppState::SQUAD_UPDATE:
            return sweep([&](int x, int y) { return uiSquadUpdateHit(*canvas, x, y) == SquadUpdateHit::BACK; });
        case AppState::INVITE:
            if (sweep([&](int x, int y) { return uiInviteHit(*canvas, x, y) == InviteHit::BACK; })) return true;
            return sweep([&](int x, int y) { return uiInviteHit(*canvas, x, y) == InviteHit::CANCEL; });
        case AppState::BEACON_WARN:
            return sweep([&](int x, int y) { return uiBeaconWarnHitTest(*canvas, x, y) == BeaconWarnHit::KEEP_OFF; });
        case AppState::NUDGE:
            return sweep([&](int x, int y) { return uiNudgeHit(*canvas, x, y) == NudgeHit::SKIP; });
        case AppState::COLOR_CHECK:
            return sweep([&](int x, int y) { return uiColorCheckHitTest(x, y, w, h) == ColorCheckTap::DONE; });
        case AppState::WIFI_PASS: {
            int16_t x, y, bw, bh;
            if (!uiWifiPassBackRect(x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
        case AppState::PIN_ENTRY:
#if SQUACH_MESH
        case AppState::PHONE:
#endif
        {
            int16_t x, y, bw, bh;
            if (!uiPhoneBackRect(x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
        case AppState::LOCKED: return false;   // no way back but the PIN; HOME will not leave it either
        case AppState::BINGO: {
            int16_t x, y, bw, bh;
            if (!uiBingoBackRect(*canvas, x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
#if SQUACH_MESH
        case AppState::MESH_COMPOSE: {
            int16_t x, y, bw, bh;
            if (!uiMeshComposeBackRect(x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
        case AppState::SQUAD: {
            int16_t x, y, bw, bh;
            if (!uiSquadBackRect(x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
        case AppState::MESH_PHRASE: {
            int16_t x, y, bw, bh;
            if (!uiMeshPhraseBackRect(x, y, bw, bh)) return false;
            return put(x + bw / 2, y + bh / 2);
        }
#endif
        // Everything else has no BACK that can be found without pressing
        // something. Never guess a spot to tap: a guessed point once landed on
        // a confirm button. HOME instead, which every screen already allows.
        default:                    return false;
    }
#undef sweep
}
#endif

static void enterLocked();
// The frame buffer lent to a WiFi download, and taken back; defined with the update code below.
static void lendFrameToDownload();
static void restoreFrameBuffer();
// Every way home goes through here, which makes it the one place the lock has
// to be honoured: while locked, "home" is the lock screen.
// An ALERT opened from the desk's small card goes back to the desk when it
// is dismissed, not to CLEAR. Set in enterAlert(), spent here.
static bool s_backToDesk = false;
static void enterDesk();

// The card on screen was opened by holding a SCAN result: closed, it goes
// back to that list, and the scan is still running underneath it.
static bool s_cardFromRawScan = false;

// The screens that run the raw scan, which switches detection off while it
// runs. Leaving one by anything but its own BACK -- the lock icon, the gear,
// an auto-lock -- has to stop it, or detection stays off until a restart.
// A card opened from SCAN's list counts: the scan is still on behind it.
static bool onRawScanScreen() {
    return state == AppState::RAWSCAN || state == AppState::WIFI_ADD
        || (state == AppState::ALERT && s_cardFromRawScan)
#if SQUACH_MESH
        || state == AppState::SQUAD_UPDATE
#endif
        ;
}
static void enterClear() {
#if SENSE_ARENA
    senseArenaLeave();
#endif
    s_fob = false;
    uiClearSetFob(false);
    if (Security::locked()) { enterLocked(); return; }
    restoreFrameBuffer();   // lent to a download that did not end in a restart
    if (s_backToDesk) { s_backToDesk = false; enterDesk(); return; }
    Settings::deskActive(false);
    Theme::releaseClockBackdrop();   // the clock fire's heat, if the desk had one
    state = AppState::CLEAR;
    transitionStart = millis();
    s_scanPickerOpen = false;
    uiClearInit(*canvas);
}

static uint32_t outfitUnlockStart = 0;

static void enterOutfitUnlock(uint8_t idx) {
    state = AppState::OUTFIT_UNLOCK;
    outfitUnlockStart = millis();
    transitionStart = outfitUnlockStart;
    uiOutfitUnlockInit(*canvas, idx);
}

// The companion's card. Same screen state and the same dismiss path -- it is
// the same card in a different mode, so there is nothing here for the rest
// of the loop to learn.
static void enterPetUnlock() {
    state = AppState::OUTFIT_UNLOCK;
    outfitUnlockStart = millis();
    transitionStart = outfitUnlockStart;
    uiPetUnlockInit(*canvas);
}

// Pops the celebration if Squachy has earned anything that has not been
// shown yet. Polled from CLEAR rather than pushed from the unlock sites:
// an outfit can be earned mid-ALERT (the detection that crossed the
// threshold is the one being alerted about) or from the werewolf summon
// on the FIRE background, and CLEAR is the one screen both of those
// paths land back on. Returns true if the screen changed.
static bool maybeEnterOutfitUnlock() {
    uint8_t idx;
    if (Squachy::consumeOutfitUnlock(idx)) { enterOutfitUnlock(idx); return true; }
    // The pet after the outfits, not before: catching the lil guy can only
    // earn the companion, but a detection that crosses a threshold at the
    // same moment would have its costume pushed behind a card it has nothing
    // to do with. Whichever is left is picked up on the next poll.
    if (Squachy::consumePetUnlockCard()) { enterPetUnlock(); return true; }
    return false;
}

// The alert card takes no touch until the finger that opened it has lifted.
// Opened by a press-and-hold on NEARBY, the card appeared under a finger that
// was still down, and the first frame read that as a tap and closed it.
static bool s_alertArmed = true;

// Squachy's line for a first-of-its-kind catch, said once he is back on the
// main screen: his bubble lives there, not on the card.
static char s_firstLine[64] = "";

// Every catch Squachy hears about goes through here, so the things the
// engine's numbers do not carry -- the device's neighbour-name, whether the
// type is his nemesis, whether it came closer than ever -- reach him too.
static void squachyCatch(DetectionType type, const uint8_t* mac, uint32_t hits, int8_t rssi, Confidence conf) {
    Squachy::catchContext(Regulars::nameFor(mac), Regulars::takeNewRegular(mac),
                          Dex::nemesis(engine) == type, Dex::takeNewClosest(type));
    Squachy::trigger(Squachy::Event::DETECTION, type, engine.lifetimeTotal(), hits, rssi, conf);
    Pet::noteCatch((uint8_t)type);
}

// SNOOZE on the alert card: each tap steps through these, and the pick
// locks in SNOOZE_PICK_MS after the last tap. 0 = not picking.
struct SnoozeStep { IgnoreList::SnoozeDuration dur; const char* label; const char* toast; };
static const SnoozeStep SNOOZE_STEP[] = {
    { IgnoreList::SnoozeDuration::MIN_10, "10 MIN",  "for 10 min"  },
    { IgnoreList::SnoozeDuration::MIN_30, "30 MIN",  "for 30 min"  },
    { IgnoreList::SnoozeDuration::HOUR_1, "1 HOUR",  "for an hour" },
    { IgnoreList::SnoozeDuration::HOUR_4, "4 HOURS", "for 4 hours" },
};
static const uint8_t  SNOOZE_STEPS   = sizeof SNOOZE_STEP / sizeof SNOOZE_STEP[0];
static const uint32_t SNOOZE_PICK_MS = 3000;
static uint8_t  s_snoozeStep  = 0;
static uint32_t s_snoozeTapAt = 0;

// Catches that arrive while a card is up wait their turn behind it (the +N
// MORE chip): the address and type, since the log row can be overwritten.
struct QueuedCatch { uint8_t mac[6]; DetectionType type; };
static QueuedCatch s_queue[4];
// The card on screen came out of the pile (nextQueued), so it gets the
// shorter ALERT_QUEUED_DISMISS_MS. Every enterAlert() clears it.
static bool s_alertFromQueue = false;
static uint8_t     s_queueN = 0;
// This run of cards met a crowd: something waited in the line, was held for
// want of room, or the run began hard on the heels of the last one (tapping a
// card away only to have the next device's card up a second later is the same
// crowd). Its end starts the breather (see ALERT_BREATHER_MS).
static bool        s_runBusy = false;
static uint32_t    s_runEndAt = 0;   // when the last automatic run closed; 0 = never
static const uint32_t ALERT_RUN_GAP_MS = 5000;
static bool nextQueued();

// The card on screen was opened by hand (holding a LOG row), not by a catch:
// no timeout, back to LOG when it closes, and Squachy does not hear about it
// as a catch. Every enterAlert() clears it; openCardFromLog() sets it after.
static bool s_alertByHand = false;
// That card was opened from a TERMINAL MODE row: closed, it goes back to the
// terminal, not to LOG. Every enterAlert() clears it too.
static bool s_cardFromTerminal = false;
// Where the black box last had it, for a card opened from LOG: the old LOG
// panel's SEEN AT line, now at the top of the card's INFO page. Empty when
// it was never logged with a position.
static char s_alertSeenAt[40] = "";

static void enterAlert(const Detection& d) {
    s_alertByHand = false;
    s_alertFromQueue = false;
    s_cardFromTerminal = false;
    s_cardFromRawScan = false;
    if (state != AppState::ALERT) {   // a fresh card starts with nothing behind it
        s_queueN = 0;
        s_runBusy = s_runEndAt && (millis() - s_runEndAt) < ALERT_RUN_GAP_MS;
    }
    s_snoozeStep = 0;
    s_backToDesk = (state == AppState::DESK) || (state == AppState::CLEAR && s_fob);
    state = AppState::ALERT;
    // FIRST. uiAlertInit() clears the card's banner flags, and it used to run
    // at the END of this function -- after the two uiAlertSet* calls below --
    // so it wiped them both every time. FIRST OF ITS KIND and AT NIGHT have
    // therefore never once appeared on an alert card. The spoken line still
    // worked, which is presumably why nobody noticed the banner was missing.
    s_infoPending = false;
    uiAlertInit(*canvas, d);
#if defined(CYD_GPS)
    // Only for a live catch with a fresh fix: a card opened later from
    // NEARBY shows no place, because the board may have moved since.
    {
        const uint32_t nowMs = millis();
        if (Gnss::fresh(nowMs) && !d.restored && nowMs - d.lastSeen <= Gnss::FRESH_MS)
            uiAlertSetPlace(true, Gnss::fix().lat7, Gnss::fix().lon7, Gnss::faked());
    }
#endif
    // The lifetime count for the type includes this one, so one means first.
    {
        const bool first = engine.lifetimeTypeCount(d.type) == 1;
        uiAlertSetFirst(first);
        // The hour, from the real clock: a tracker at two in the morning
        // is a different thing from one at lunch, and the card says so.
        const bool night = Clock::night();
        uiAlertSetNight(night);
        uiAlertSetLastFree(s_alertLastFree);
        // Spent here: a card opened by hand (NEARBY) must not inherit a
        // flood's banner from the last automatic one.
        uiAlertSetSpam(s_alertSpam, engine.spam().fakes((uint8_t)d.type));
        s_alertSpam = false;
        if (night && !first) {
            static const char* const NIGHT_LINES[] = {
                "A %s at this hour. That's not nothing.", "%s. At night. I don't love it.",
                "Who runs a %s past midnight? Noted.",   "A %s while the street's asleep. Hm.",
            };
            snprintf(s_firstLine, sizeof s_firstLine, NIGHT_LINES[random(0, 4)],
                     detectionTypeName(d.type));
        }
        if (first) {
            static const char* const FIRST_LINES[] = {
                "A %s! Never had one of those.", "First %s ever. Mark the date.",
                "New one for the book: %s.",     "A %s. So that's what they look like.",
            };
            snprintf(s_firstLine, sizeof s_firstLine, FIRST_LINES[random(0, 4)],
                     detectionTypeName(d.type));
        }
    }
    s_alertArmed = false;
    alertStart = millis();
    transitionStart = alertStart;
    lastAlertType = d.type;
    snprintf(s_alertVendor, sizeof s_alertVendor, "%s", vendorText(d));
    memcpy(s_alertName,   d.name,   sizeof s_alertName);
    lastAlertConf = d.conf;
    lastAlertHits = d.hits;
    lastAlertRssi = d.rssi;
    // Copied rather than kept as a Detection* -- the log is a ring
    // buffer that keeps being written while the alert is up, so the
    // entry this came from can be overwritten before HUNT is tapped.
    memcpy(s_alertMac, d.mac, 6);
    s_alertIsBle = (d.channel == 0);   // same discriminator LOG's long-press uses
    uiAlertSetWatching(engine.isWatched(d.mac, s_alertIsBle));
    uiAlertSetQueue(s_queueN);
    {
        const char* lbl = d.name[0] ? d.name : vendorText(d);
        strncpy(s_alertLabel, lbl, sizeof(s_alertLabel) - 1);
        s_alertLabel[sizeof(s_alertLabel) - 1] = 0;
    }
}

// A catch heard while a card was up: behind it, once, unless it is the card.
// False when the line is full (the caller holds it for the toast).
static bool queueCatch(const Detection& d) {
    if (memcmp(d.mac, s_alertMac, 6) == 0 && d.type == lastAlertType) return true;
    for (uint8_t i = 0; i < s_queueN; i++)
        if (memcmp(s_queue[i].mac, d.mac, 6) == 0 && s_queue[i].type == d.type) return true;
    if (s_queueN == sizeof s_queue / sizeof s_queue[0]) return false;
    memcpy(s_queue[s_queueN].mac, d.mac, 6);
    s_queue[s_queueN].type = d.type;
    s_queueN++;
    uiAlertSetQueue(s_queueN);
    return true;
}
// The next waiting catch's card, if its row is still in the log. False when
// nothing waits, so the caller goes home.
static bool nextQueued() {
    while (s_queueN) {
        const QueuedCatch q = s_queue[0];
        for (uint8_t i = 1; i < s_queueN; i++) s_queue[i - 1] = s_queue[i];
        s_queueN--;
        for (uint8_t i = 0; i < engine.logCount(); i++) {
            const Detection* d = engine.logAt(i);
            if (d && memcmp(d->mac, q.mac, 6) == 0 && d->type == q.type) {
                const Detection copy = *d;
                enterAlert(copy);
                s_alertFromQueue = true;
                return true;
            }
        }
    }
    return false;
}
// What the crowd kept off the screen: one toast, when a busy run of cards
// ends and again when the breather does, if anything was held meanwhile.
static void alertHeldToast() {
    if (!s_alertHeld) return;
    char sub[32];
    snprintf(sub, sizeof sub, "%u more in the LOG", (unsigned)s_alertHeld);
    Theme::showToast("BUSY HERE", sub, Theme::CYAN);
    s_alertHeld = 0;
}
// Leaving the card by any route that acknowledges it: Squachy hears about
// it, and the next waiting catch takes the screen, or the main screen does.
static void enterLog();   // further down; a card opened from LOG goes back to it
static void backToRawScan();   // ...and one opened from SCAN's list, to that
static void leaveAlert() {
    // A card opened from LOG goes back to LOG, and is not a catch to tell
    // Squachy about -- he heard about this device when it was caught.
    if (s_alertByHand) {
        s_alertByHand = false;
        if (s_cardFromRawScan) { s_cardFromRawScan = false; backToRawScan(); return; }
        const bool toTerminal = s_cardFromTerminal;
        s_cardFromTerminal = false;
        if (!nextQueued()) { if (toTerminal) enterClear(); else enterLog(); }
        return;
    }
    squachyCatch(lastAlertType, s_alertMac, lastAlertHits, lastAlertRssi, lastAlertConf);
    if (nextQueued()) return;
    // The run is over. A busy one buys the home screen its breather, and the
    // toast says what did not get a card.
    s_runEndAt = millis();
    if (!s_runEndAt) s_runEndAt = 1;
    if (s_runBusy) {
        s_runBusy = false;
        s_breatherUntil = millis() + ALERT_BREATHER_MS;
        if (!s_breatherUntil) s_breatherUntil = 1;
    }
    enterClear();
    alertHeldToast();
}

// Holding a LOG row: that device's full card -- the trail, its owner state,
// the ladder, the facts -- rather than the old WATCH / HUNT / INFO panel, in
// whichever skin is picked. A copy, because the log keeps being written.
static void openCardFromLog(const Detection& d) {
    const Detection copy = d;
    enterAlert(copy);
    s_firstLine[0] = '\0';     // FIRST EVER and AT NIGHT are for a catch, not a look
    s_alertByHand = true;
    uiAlertSetByHand(true);
    // "SEEN AT 41.43910,-123.69580": five decimals, as the LOG panel wrote it.
    s_alertSeenAt[0] = 0;
    int32_t la = 0, lo = 0;
    if (BlackBox::lastPosition(d.mac, (uint8_t)d.type, la, lo)) {
        const long a = (long)la, o = (long)lo;
        snprintf(s_alertSeenAt, sizeof s_alertSeenAt, "SEEN AT %s%ld.%05ld,%s%ld.%05ld.",
                 a < 0 ? "-" : "", labs(a) / 10000000L, (labs(a) % 10000000L) / 100L,
                 o < 0 ? "-" : "", labs(o) / 10000000L, (labs(o) % 10000000L) / 100L);
    }
}

// The MORE INFO card (info_card.h) for the device INFO is about: its lines,
// its colours, and what this board has seen of it. Fed every frame the page
// is up; the panel draws it while it is fresh.
static void feedInfoCard(const char* body, uint32_t now, bool fromAlert) {
    InfoCard::Card c{};
    const char* nm = privName(s_confirmName);
    const DetectionInfo::CardLines L = DetectionInfo::cardLines(s_confirmType, s_confirmVendor, nm);
    c.name  = DetectionInfo::titleFor(s_confirmType, s_confirmVendor, nm);
    c.head  = L.head; c.why = L.why; c.tip = L.tip;
    c.kindA = L.kindA; c.kindB = L.kindB;
    c.body  = body;
    c.type  = s_confirmType;
    // The alert's own confidence when INFO came from one (a SCAN device is
    // in no log row); the log row's below wins when there is one.
    const Confidence cf = fromAlert ? lastAlertConf : Confidence::MED_CONF;
    c.conf  = cf == Confidence::HIGH_CONF ? 2 : cf == Confidence::MED_CONF ? 1 : 0;
    for (uint8_t i = 0; i < engine.logCount(); i++) {
        const Detection* d = engine.logAt(i);
        if (!d || memcmp(d->mac, s_confirmMac, 6) || d->type != s_confirmType) continue;
        c.conf = d->conf == Confidence::HIGH_CONF ? 2 : d->conf == Confidence::MED_CONF ? 1 : 0;
        c.history = true;
        snprintf(c.seen, sizeof c.seen, "%uX", (unsigned)(d->hits ? d->hits : 1));
        uint8_t places = 0;
        for (uint8_t a = 0; a < d->stops; a++) {
            bool dup = false;
            for (uint8_t b = 0; b < a; b++) if (d->stopPlace[b] == d->stopPlace[a]) dup = true;
            if (!dup) places++;
        }
        snprintf(c.places, sizeof c.places, "%u", (unsigned)(places ? places : 1));
        char stamp[24];
        if (d->restored) Clock::formatEpochStamp(d->firstSeen, stamp, sizeof stamp);
        else             Clock::formatStamp(d->firstSeen, stamp, sizeof stamp);
        stamp[5] = 0;
        snprintf(c.first, sizeof c.first, "%s", stamp);
        c.following = Trail::following(*d);
        break;
    }
    InfoCard::feed(c, now);
}

static void enterWatchAlert() {
    state = AppState::WATCH_ALERT;
    Sound::play(Sound::Id::WATCH_HIT);   // the one sound that ignores the night
    watchAlertStart = millis();
    transitionStart = watchAlertStart;
    uiWatchAlertInit(*canvas);
}

static void enterLog() {
    state = AppState::LOG;
    transitionStart = millis();
    s_confirmPending = false;
    s_infoPending    = false;
    uiLogInit(*canvas);
}

// Back to SCAN's results from a card opened on one of them: the same scan,
// still running, the list where it was.
static void backToRawScan() {
    state = AppState::RAWSCAN;
    transitionStart = millis();
    s_confirmPending = false;
    uiRawScanResume(*canvas);
}

static void enterRawScan(bool isBle) {
    state = AppState::RAWSCAN;
    transitionStart = millis();
    s_rawScanIsBle = isBle;
    s_confirmPending = false;
    if (isBle) engine.startRawBleScan();
    else       engine.startRawWifiScan();
    uiRawScanInit(*canvas, isBle);
}

static void enterSettings() {
#if SENSE_ARENA
    senseArenaLeave();
#endif
    restoreFrameBuffer();   // lent to a download that did not end in a restart
    Settings::deskActive(false);
    Theme::releaseClockBackdrop();
    state = AppState::SETTINGS;
    transitionStart = millis();
    uiSettingsInit(*canvas);
}

static void enterDesk() {
    Settings::deskActive(true);
    state = AppState::DESK;
    transitionStart = millis();
    uiDeskInit(*canvas);
}

#if defined(SENSE_CYD_APP)
// HUMAN SENSING: the CYD's own radio, borrowed from the detector while this
// screen is up (the sensing tick in loop(), include/sense_cyd.h).
static void enterSensing() {
    Theme::releaseBackgroundBuffers();   // sensing takes ~8.5 KB of its own
    state = AppState::SENSING;
    transitionStart = millis();
    uiSensingInit(*canvas);
}
#endif

static void enterDiagnostics() {
    state = AppState::DIAGNOSTICS;
    transitionStart = millis();
    OtaCore::refreshOther();    // reads flash: once on the way in, not per frame
    uiDiagnosticsInit(*canvas);
}

static void enterUpdate() {
    Theme::releaseClockBackdrop();   // the download wants every byte
    Theme::releaseBackgroundBuffers();
    state = AppState::UPDATE;
    transitionStart = millis();
    uiUpdateInit(*canvas);
}

#if SQUACH_MESH
// ---- the squad update -----------------------------------------------------
// A nudge heard on the mesh waits here until the main screen is showing,
// then becomes the countdown. Three minutes and it is forgotten: a nudge
// from a while ago is not something to act on when a menu finally closes.
static MeshTalk::NudgeIn s_nudge = {};
static bool              s_nudgePending = false;
static const uint32_t    NUDGE_HOLD_MS  = 180000;
static const uint16_t    NUDGE_COUNT_S  = 30;

// The update a nudge started, driven from the UPDATE state's tick in place
// of the taps the manual flow takes. The shared network is used once and
// wiped the moment it has been handed to the radio.
static struct {
    bool     active = false, connected = false, installed = false, haveCreds = false;
    uint32_t failAt = 0;
    char     ssid[MeshMsg::WIFI_SSID_MAX + 1] = "";
    char     pass[MeshMsg::WIFI_PASS_MAX + 1] = "";
} s_auto;

static void enterNudge() {
    state = AppState::NUDGE;
    transitionStart = millis();
    lastTouch = transitionStart;     // undims a sleeping screen, like an alert
    if (s_screenDimmed) { s_screenDimmed = false; applyBrightness(); }
    uiNudgeInit(*canvas, s_nudge.from, s_nudge.ver, NUDGE_COUNT_S, transitionStart);
}

static void enterBingo() {
    state = AppState::BINGO;
    transitionStart = millis();
    uiBingoInit(*canvas);
}

static void enterDex() {
    state = AppState::DEX;
    transitionStart = millis();
    uiDexInit(*canvas);
}

static void enterSquadUpdate() {
    state = AppState::SQUAD_UPDATE;
    transitionStart = millis();
    // The scan behind SHARE WIFI: which saved network is in this room. Mesh
    // keeps its radio through a WiFi scan (only an update takes that), so
    // the nudge can still go out while this is running.
    engine.startRawWifiScan();
    uiSquadUpdateInit(*canvas);
}

static void enterInvite() {
    state = AppState::INVITE;
    transitionStart = millis();
    lastTouch = transitionStart;
    if (s_screenDimmed) { s_screenDimmed = false; applyBrightness(); }
    uiInviteInit(*canvas);
}

// INVERT and ROT on the console -- see clock.cpp. Consumed in loop().
volatile bool g_consoleInvert = false;
volatile bool g_consoleAdc = false;     // ADC: the spare analog inputs, for finding a battery sense line
volatile bool g_consoleXyzzy = false;   // XYZZY: the TERMINAL background types the magic word now
volatile bool g_consoleClippy = false;    // CLIPPY: unlock C1iPPY, for the bench
volatile bool g_consoleToaster = false;   // TOASTER: unlock T0@$TY, for the bench
volatile bool g_consoleRing    = false;   // RING: ring the tracker heard most recently, for the bench
volatile bool g_consoleBall    = false;   // BALL: unlock the ball and chain as a pet, for the bench
volatile bool g_consoleMeaty = false;   // MEATY: unlock him, for the bench
volatile bool g_consolePet     = false;   // PET: the next earned pet, as the Settings row would
volatile bool g_consoleJail = false;      // JAIL: the arrest, for the bench
volatile bool g_consoleFree = false;      // FREE: time served, now
volatile uint8_t g_consoleHeadsUp = 0;   // HEADSUP n: tell the squad about a made-up catch of type n, for the bench
volatile bool g_consoleLegend = false;  // LEGEND: wear the Legend look (and its aura) until the next boot, or take it off
volatile bool g_consoleOutfitSet = false;  // OUTFIT n: wear costume n until the next boot, for timing it; -1 takes it off
volatile int8_t g_consoleOutfit = -1;
volatile bool g_consoleAura = false;  // AURA: the APPEARANCE page's AURA row, LIT or OUT, from the console
volatile bool g_consolePins = false;    // PINS: digital levels, for finding a button
volatile bool g_consoleI2c = false;     // I2C: a scan of the touch bus
volatile bool g_consoleRotate = false;
volatile bool g_consoleWatchTest = false; // WATCHTEST: watch the newest Bluetooth device, fire its alert
volatile bool g_consoleRadioTest = false; // RADIO TEST: cycle even on the cable with the screen on (bench)
volatile int8_t g_consoleSound = -1;      // SOUND n: play sound n on the speaker; 20/21 flip the amp pin (Freenove S3)
volatile int8_t g_consoleLoraSet = -1;   // LORASET [DET|HOME]: LORA SETTINGS from the bench (the T-Deck)
volatile bool g_consoleScreen  = false;   // SCREEN: say why the screen is dark, and light it (the BOOT-button boards)
volatile bool g_consoleBatt    = false;   // BATT: one reading, now
volatile bool g_consoleBattLog = false;   // BATTLOG: every sample kept, newest first
volatile bool g_consoleHeal = false;  // RADIO HEAL: take the self-heal path now, as if deaf (watch)
volatile bool g_consoleXtal = false;   // XTAL: CLOCK CHECK from the console (watch)
volatile bool g_consoleMotion = false; // MOTION: the motion sensor's reading and verdict (watch)
volatile bool g_consoleBuzz = false;  // BUZZ: play the alert pattern now and report the driver (watch)
volatile bool g_consoleRtc = false;   // RTC: read the clock chip (watch)
volatile bool g_consolePmu = false;   // PMU: dump the power chip's registers (watch)
volatile uint8_t g_consoleGps = 0;    // GPS, WARDRIVE and WIGLE commands: the S3 Plus's GNSS (watch)
volatile int32_t g_consoleFakeLat7 = 0, g_consoleFakeLon7 = 0;   // GPS FAKE lat lon

#ifdef BENCH_TOOLS
// UPDATE NOW and UPDATE STOP on the console, for the bench: the unattended
// version of the update the squad nudge does, and of the CANCEL button.
// Bench builds only.
volatile bool g_benchUpdateNow  = false;
volatile bool g_benchUpdateStop = false;
#endif

// Why OtaWifi::begin() said no. It refuses while the board is locked, and
// also while a cancelled attempt's task is still unwinding the request it was
// waiting on -- a second or two, and nothing the owner did wrong.
static const char* updateRefusedWhy() {
    return Security::locked() ? "Unlock the board first" : "Try again in a moment";
}

static void startNudgedUpdate() {
    s_auto = {};
    if (!OtaWifi::hasSaved())
        s_auto.haveCreds = MeshTalk::takeNudgeWifi(s_nudge, s_auto.ssid, s_auto.pass);
    if (!OtaWifi::hasSaved() && !s_auto.haveCreds) {
        Theme::showToast("NO WIFI TO USE", "Do one WiFi update by hand first", Theme::AMBER);
        enterClear();
        return;
    }
    enterUpdate();
    engine.startUpdateRadio();
    if (!OtaWifi::begin()) {
        engine.stopUpdateRadio();
        memset(s_auto.pass, 0, sizeof s_auto.pass);
        Theme::showToast("CAN'T START UPDATE", nullptr, Theme::AMBER);
        enterClear();
        return;
    }
    s_auto.active = true;
    Serial.printf("[nudge] updating on %s's word, network %s\n", s_nudge.from,
                  OtaWifi::hasSaved() ? "saved" : "shared");
}

// The taps the manual flow would make, made by the tick instead.
static void autoUpdateTick(uint32_t now) {
    if (!s_auto.active) return;
    const OtaWifi::State ws = OtaWifi::state();
    if (ws == OtaWifi::State::PICK && !s_auto.connected) {
        s_auto.connected = true;
        if (OtaWifi::hasSaved()) OtaWifi::connectSaved();
        else                     OtaWifi::connect(s_auto.ssid, s_auto.pass, false);
        memset(s_auto.pass, 0, sizeof s_auto.pass);
    } else if (ws == OtaWifi::State::READY && !s_auto.installed) {
        s_auto.installed = true;
        if (OtaWifi::upToDate()) {
            // The nudge said newer; the site disagrees. Nothing to do, and
            // Bluetooth is already gone, so this restarts the board.
            s_auto.active = false;
            if (!OtaWifi::end()) { engine.stopUpdateRadio(); enterClear(); }
        } else {
            MeshTalk::markNudged();
            lendFrameToDownload();
            OtaWifi::install();
        }
    } else if (ws == OtaWifi::State::FAILED) {
        // On screen for a minute, then back to work on the old version.
        if (!s_auto.failAt) s_auto.failAt = now;
        else if (now - s_auto.failAt > 60000) {
            s_auto.active = false;
            if (!OtaWifi::end()) { engine.stopUpdateRadio(); enterClear(); }
            else uiUpdateInit(*canvas);
        }
    } else if (ws == OtaWifi::State::OFF && !OtaCore::restartPending()) {
        s_auto.active = false;      // somebody tapped CANCEL
    }
}
#endif

// The frame buffer, handed back: 77 KB at 320x240, the biggest single
// allocation on the heap. The duress wipe does it because the board is
// about to restart and the copying the wipe does ran the heap dry without
// it. Afterwards the screens draw straight to the panel, the fallback a
// failed rotate already uses.
static void releaseFrameBuffer(const char* who) {
    if (!frameBufferOk) return;
    FramePush::asyncWait();                   // the push task may still be reading it
    frame.deleteSprite();
    frameBufferOk = false;
    canvas = &tft;
    tft.fillScreen(Theme::BG);
    Serial.printf("[%s] frame buffer released: largest block %lu\n", who,
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

// A WiFi download lends it out too. The buffer went back to being kept
// through updates in v1.12.0, once plain HTTP had done away with the one
// 17 KB block TLS wanted -- but it is not one block the download needs, it
// is room: the WiFi driver and the TCP stack take every packet out of the
// heap, and by v1.19.0 the board had 18 KB free and a 6 KB largest block
// the moment the download began. The first 16-30 KB arrived, then nothing
// could be received, and the connection closed. So the buffer is lent from
// INSTALL until the board is back on an ordinary screen; the update screen
// already knows how to draw without it. A successful update restarts; a
// failed or cancelled one gets the buffer back on its way out, or, if the
// heap will not give a 77 KB block again, draws unbuffered until a restart
// (the same fallback a failed rotate takes).
static bool s_frameLent = false;
static void lendFrameToDownload() {
    if (!frameBufferOk) return;
#if defined(ESP32)
    // Not on a board with PSRAM. There the internal heap has 80-110 KB to
    // spare during a download, and the frame is often in PSRAM anyway, so
    // lending it frees nothing the download wants. Worse, the QSPI/RGB
    // panels (the Freenove 3.5in above all) cannot be drawn straight to
    // through TFT_eSPI: the update screen came out as noise (#136).
    if (psramFound()) return;
#endif
    releaseFrameBuffer("ota");
    s_frameLent = true;
}
static void restoreFrameBuffer() {
    if (!s_frameLent) return;
    s_frameLent = false;
    if (frameBufferOk) return;
    frame.setColorDepth(8);
#if SQW_FRAME_FORCE_INTERNAL
    heap_caps_malloc_extmem_enable(1u << 20);   // back into internal RAM, see setup()
#endif
    const bool back = frame.createSprite(tft.width(), tft.height());
#if SQW_FRAME_FORCE_INTERNAL
    heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
#endif
    if (back) {
        frame.setTextSize(1);
        frameBufferOk = true;
        canvas = &frame;
        Serial.println("[ota] frame buffer back");
    } else {
        Serial.printf("[ota] frame buffer could not come back (largest block %lu); unbuffered until restart\n",
                      (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
}

static void enterWifiPass(const char* ssid) {
    state = AppState::WIFI_PASS;
    transitionStart = millis();
    uiWifiPassInit(*canvas, ssid);
}

// WIFI NETWORKS, and the scan it adds from. The password keyboard is the
// update flow's; this flag says whose turn it is when it comes back.
static bool s_passForNets = false;
// The screen this board lives on: the desk for a board on a desk, the main
// screen for every other one. Where anything that took the screen over goes
// when it is done -- the update window, and BINGO's OK.
static void goHome() {
    if (Settings::deskWanted()) enterDesk();
    else                        enterClear();
}
static void enterSysProps() {
    state = AppState::SYS_PROPS;
    transitionStart = millis();
    // Squachy said this line out loud until now, and two boards talking to
    // each other painted over it. Taken here so he does not say it twice.
    (void)OtaCore::takeAvailableNotice();
    uiSysPropsInit(*canvas);
}

static void enterWifiNets() {
    state = AppState::WIFI_NETS;
    transitionStart = millis();
    uiWifiNetsInit(*canvas);
}
// MY ALERTS, and the two trips to the keyboard it makes: the pattern, then
// its label (or a new label for one already saved). The keyboard is the
// WiFi password one in its plain-text mode; this says what it is typing for.
enum class AlertTyping : uint8_t { NONE, PATTERN, LABEL_NEW, RELABEL };
static AlertTyping s_alertTyping = AlertTyping::NONE;
static char        s_alertPattern[MyAlerts::PAT_MAX + 1] = "";
static uint8_t     s_alertSlot = 0;
static void enterMyAlerts() {
    state = AppState::MY_ALERTS;
    transitionStart = millis();
    uiMyAlertsInit(*canvas);
}
static void enterAlertKeyboard(AlertTyping what, const char* prompt, const char* subject, const char* initial,
                               uint8_t maxLen, bool allowEmpty) {
    s_alertTyping = what;
    state = AppState::WIFI_PASS;
    transitionStart = millis();
    uiWifiPassInitText(*canvas, prompt, subject, initial, maxLen, allowEmpty);
}
// The keyboard came back from one of MY ALERTS' trips with OK or BACK.
static void myAlertsTyped(WifiPassResult r) {
    const AlertTyping what = s_alertTyping;
    s_alertTyping = AlertTyping::NONE;
    char text[MyAlerts::PAT_MAX + 1];
    snprintf(text, sizeof text, "%s", uiWifiPassText());
    uiWifiPassClear();
    if (r == WifiPassResult::BACK) {
        if (what == AlertTyping::LABEL_NEW) Theme::showToast("NOT ADDED", nullptr, Theme::AMBER);
        enterMyAlerts();
        return;
    }
    switch (what) {
        case AlertTyping::PATTERN:
            if (MyAlerts::check(text) == MyAlerts::Check::TOO_WIDE) {
                // A star alone, or one letter and a star, is every network in the street.
                Theme::showToast("TOO WIDE", "Needs 2+ letters besides * and ?", Theme::AMBER);
                enterMyAlerts();
                return;
            }
            snprintf(s_alertPattern, sizeof s_alertPattern, "%s", text);
            enterAlertKeyboard(AlertTyping::LABEL_NEW, "LABEL (OPTIONAL) FOR", s_alertPattern, "",
                               MyAlerts::LABEL_MAX, true);
            return;
        case AlertTyping::LABEL_NEW: {
            const int8_t slot = MyAlerts::add(s_alertPattern, text);
            if (slot < 0) {
                Theme::showToast("LIST FULL", "Remove one first", Theme::AMBER);
            } else {
                uiMyAlertsSelect(slot);
                if (MyAlerts::check(s_alertPattern) == MyAlerts::Check::WIDE)
                    Theme::showToast("SAVED, BUT WIDE", "Short patterns catch other networks", Theme::AMBER);
                else
                    Theme::showToast("WATCHING", s_alertPattern, Theme::CYAN);
            }
            break;
        }
        case AlertTyping::RELABEL:
            MyAlerts::setLabel(s_alertSlot, text);
            Theme::showToast(text[0] ? "LABEL SAVED" : "LABEL CLEARED", nullptr, Theme::CYAN);
            break;
        default: break;
    }
    enterMyAlerts();
}

static void enterWifiAdd() {
#if SENSE_ARENA
    senseArenaLeave();
#endif
    state = AppState::WIFI_ADD;
    transitionStart = millis();
    engine.startRawWifiScan();
    uiWifiAddInit(*canvas);
}

static void enterHunt() {
    state = AppState::HUNT;
    transitionStart = millis();
    uiHuntInit(*canvas);
}

// true when reached via the first-boot flow (DONE -> CLEAR, straight
// into the normal onboarding overlay if this is also a first boot),
// false when reached later via Settings' "CHECK COLORS" row
// (DONE -> back to SETTINGS, matching OUTFIT's same back-to-where-you-
// came-from feel).
static bool s_colorCheckFromSettings = false;

static void enterColorCheck(bool fromSettings) {
    state = AppState::COLOR_CHECK;
    transitionStart = millis();
    s_colorCheckFromSettings = fromSettings;
    uiColorCheckInit(*canvas);
}

static void enterDiary() {
    state = AppState::DIARY;
    transitionStart = millis();
    uiDiaryInit(*canvas);
}

static void enterOutfit() {
    state = AppState::OUTFIT;
    transitionStart = millis();
    uiOutfitInit(*canvas);
}

static void enterIgnoreList() {
    state = AppState::IGNORE_LIST;
    transitionStart = millis();
    uiIgnoreListInit(*canvas);
}

#if SQUACH_MESH
static void enterMeshPhrase() {
    state = AppState::MESH_PHRASE;
    transitionStart = millis();
    uiMeshPhraseInit(*canvas);
}

static void enterMeshCompose() {
    state = AppState::MESH_COMPOSE;
    transitionStart = millis();
    uiMeshComposeInit(*canvas);
}

static void enterSquad(bool roster = false) {
    state = AppState::SQUAD;
    transitionStart = millis();
    uiSquadInit(*canvas, roster);
}

static void enterMeshWarn() {
    state = AppState::MESH_WARN;
    transitionStart = millis();
    uiMeshWarnInit(*canvas);
}

static void enterMeshMenu() {
    state = AppState::MESH_MENU;
    transitionStart = millis();
    uiMeshMenuInit(*canvas);
}

static void enterPhone() {
    state = AppState::PHONE;
    transitionStart = millis();
    uiPhoneInit(*canvas);
}

// The same payphone, typing a SquachMesh message instead of a name.
static void enterPhoneMessage(const char* text) {
    state = AppState::PHONE;
    transitionStart = millis();
    uiPhoneInitMessage(*canvas, text);
}
#endif

static void enterDetFilter(bool keepScroll = false) {
    state = AppState::DETECTION_FILTER;
    transitionStart = millis();
    uiDetFilterInit(*canvas, keepScroll);
}

static void enterBeaconWarn() {
    state = AppState::BEACON_WARN;
    transitionStart = millis();
    uiBeaconWarnInit(*canvas);
}

// ---- the PIN lock ------------------------------------------------------------
// SECURITY is the menu; PIN_ENTRY is the payphone asking for a PIN on its
// behalf, with BACK; LOCKED is the payphone as the lock screen, without.
enum class PinFlow : uint8_t { SET_NEW, SET_AGAIN, OFF_VERIFY, CHANGE_CUR, CHANGE_NEW, CHANGE_AGAIN,
                               DURESS_CUR, DURESS_NEW, DURESS_AGAIN, DURESS_OFF };
static PinFlow s_pinFlow = PinFlow::SET_NEW;
static char    s_pinFirst[9]  = "";   // the first entry of a confirm-by-repeating pair
static char    s_pinPromptBuf[28] = "";

static void enterSecurity() {
    state = AppState::SECURITY;
    transitionStart = millis();
    uiSecurityInit(*canvas);
}

static const char* pinFlowPrompt(PinFlow f) {
    switch (f) {
        case PinFlow::SET_NEW:
            snprintf(s_pinPromptBuf, sizeof s_pinPromptBuf, "NEW %u-DIGIT PIN", (unsigned)Security::pinLength());
            return s_pinPromptBuf;
        case PinFlow::SET_AGAIN:
        case PinFlow::CHANGE_AGAIN:
        case PinFlow::DURESS_AGAIN: return "AGAIN TO CONFIRM";
        case PinFlow::CHANGE_NEW:   return "NEW PIN";
        case PinFlow::DURESS_NEW:   return "DURESS PIN";
        default:                    return "CURRENT PIN";
    }
}

static void startPinFlow(PinFlow f, const char* prompt = nullptr) {
    s_pinFlow = f;
    state = AppState::PIN_ENTRY;
    transitionStart = millis();
    uiPhoneInitPin(*canvas, Security::pinLength(), prompt ? prompt : pinFlowPrompt(f), true);
}

static void enterLocked() {
#if SENSE_ARENA
    senseArenaLeave();
#endif
    Settings::deskActive(false);
    state = AppState::LOCKED;
    transitionStart = millis();
    s_scanPickerOpen = false;
    uiPhoneInitPin(*canvas, Security::pinLength(), "LOCKED", false);
    uiPhonePinAllowForgot(true);
}

#if HAVE_NVS_ERASE
// The NVS erase that actually erases. Deleting a key only marks its entry
// erased -- the bytes sit in flash until that page is reused, and a USB cable
// can read them -- so the secrets are removed by erasing the WHOLE store and
// writing everything worth keeping back. Everything is kept except the two
// namespaces that hold secrets: the message phrase and key, and the ignore
// list. Settings, calibration, outfits, stats, the PIN itself: all restored.
struct KeptEntry {
    std::string ns, key;
    nvs_type_t  type;
    uint64_t    num;
    std::vector<uint8_t> bytes;
};

// NVS iteration, either side of the IDF 4 -> IDF 5 signature change.
//
// IDF 5 turned both calls inside out: nvs_entry_find now returns esp_err_t and
// hands the iterator back through an out-parameter, and nvs_entry_next takes
// the iterator BY POINTER, advances it in place, and -- this is the part worth
// knowing -- releases it and sets it to NULL itself once the walk is done.
// These two wrappers put the IDF 4 shape back so the loop in physicalNvsWipe()
// below reads the same on every board. That loop decides which entries survive
// a duress wipe, so it is deliberately not the thing being rewritten here.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static nvs_iterator_t sqwNvsEntryFind(const char* part, const char* ns, nvs_type_t type) {
    nvs_iterator_t it = nullptr;
    // Anything other than ESP_OK (including ESP_ERR_NVS_NOT_FOUND for an empty
    // store) leaves no iterator to release.
    if (nvs_entry_find(part, ns, type, &it) != ESP_OK) return nullptr;
    return it;
}
static nvs_iterator_t sqwNvsEntryNext(nvs_iterator_t it) {
    if (!it) return nullptr;
    esp_err_t e = nvs_entry_next(&it);
    if (e == ESP_OK) return it;
    // On ESP_ERR_NVS_NOT_FOUND the iterator is already freed and NULLed. On any
    // other error that is not promised, so release whatever is still held
    // rather than leak it -- this runs on the wipe path, which must not be the
    // thing that exhausts the heap.
    if (it) nvs_release_iterator(it);
    return nullptr;
}
#else
// Macros, not inline functions, deliberately. An inline wrapper is free in
// principle and was not quite free in practice: it moved [env:cyd]'s
// .flash.text by a few bytes, and a board port has no business changing the
// code generated for boards it cannot test. These expand to the original call
// exactly, so the IDF 4 builds compile the same instructions they always did.
#define sqwNvsEntryFind(part, ns, type) nvs_entry_find((part), (ns), (type))
#define sqwNvsEntryNext(it)             nvs_entry_next((it))
#endif

static bool secretNamespace(const char* ns) {
    // "otawifi" is the saved WiFi password for firmware updates. "loradm" is
    // the LoRa DM private keys and the keys and names of the nodes talked
    // to, "loranames" the names heard on LoRa, and "regulars" the addresses
    // seen on several days: who this board has been near, which is what a
    // duress wipe is for.
    // "myalerts" is the WiFi names the owner asked to be warned about, which
    // says what they are watching for.
    return !strcmp(ns, "meshtalk") || !strcmp(ns, "ignore") || !strcmp(ns, "otawifi") ||
           !strcmp(ns, "loradm") || !strcmp(ns, "loranames") || !strcmp(ns, "regulars") ||
           !strcmp(ns, "myalerts");
}

static void physicalNvsWipe() {
    std::vector<KeptEntry> kept;
    // Grown once, up front. Grown by doubling as entries arrived, the last
    // step asked for more than the heap had left and the board panicked
    // between the erase and the restart -- with the secrets already gone,
    // which is the one part that mattered, but as a crash, not a quiet reboot.
    kept.reserve(128);
    Serial.printf("[wipe] keeping settings: heap %lu\n", (unsigned long)ESP.getFreeHeap());
    nvs_iterator_t it = sqwNvsEntryFind(NVS_DEFAULT_PART_NAME, NULL, NVS_TYPE_ANY);
    while (it) {
        nvs_entry_info_t info;
        nvs_entry_info(it, &info);
        nvs_handle_t h;
        if (!secretNamespace(info.namespace_name) &&
            nvs_open(info.namespace_name, NVS_READONLY, &h) == ESP_OK) {
            KeptEntry e;
            e.ns = info.namespace_name; e.key = info.key; e.type = info.type; e.num = 0;
            bool ok = true;
            switch (info.type) {
                case NVS_TYPE_U8:  { uint8_t  v; ok = nvs_get_u8 (h, info.key, &v) == ESP_OK; e.num = v; break; }
                case NVS_TYPE_I8:  { int8_t   v; ok = nvs_get_i8 (h, info.key, &v) == ESP_OK; e.num = (uint64_t)(int64_t)v; break; }
                case NVS_TYPE_U16: { uint16_t v; ok = nvs_get_u16(h, info.key, &v) == ESP_OK; e.num = v; break; }
                case NVS_TYPE_I16: { int16_t  v; ok = nvs_get_i16(h, info.key, &v) == ESP_OK; e.num = (uint64_t)(int64_t)v; break; }
                case NVS_TYPE_U32: { uint32_t v; ok = nvs_get_u32(h, info.key, &v) == ESP_OK; e.num = v; break; }
                case NVS_TYPE_I32: { int32_t  v; ok = nvs_get_i32(h, info.key, &v) == ESP_OK; e.num = (uint64_t)(int64_t)v; break; }
                case NVS_TYPE_U64: { uint64_t v; ok = nvs_get_u64(h, info.key, &v) == ESP_OK; e.num = v; break; }
                case NVS_TYPE_I64: { int64_t  v; ok = nvs_get_i64(h, info.key, &v) == ESP_OK; e.num = (uint64_t)v; break; }
                case NVS_TYPE_STR: {
                    size_t n = 0;
                    ok = nvs_get_str(h, info.key, nullptr, &n) == ESP_OK;
                    if (ok) { e.bytes.resize(n); ok = nvs_get_str(h, info.key, (char*)e.bytes.data(), &n) == ESP_OK; }
                    break;
                }
                case NVS_TYPE_BLOB: {
                    size_t n = 0;
                    ok = nvs_get_blob(h, info.key, nullptr, &n) == ESP_OK;
                    if (ok) { e.bytes.resize(n); ok = nvs_get_blob(h, info.key, e.bytes.data(), &n) == ESP_OK; }
                    break;
                }
                default: ok = false; break;
            }
            nvs_close(h);
            if (ok) kept.push_back(std::move(e));
        }
        it = sqwNvsEntryNext(it);
    }
    nvs_release_iterator(it);
    Serial.printf("[wipe] %u entries kept, heap %lu; erasing\n", (unsigned)kept.size(), (unsigned long)ESP.getFreeHeap());
    serialFlush();

    nvs_flash_erase();       // de-initialises, then erases every page
    nvs_flash_init();

    for (const KeptEntry& e : kept) {
        nvs_handle_t h;
        if (nvs_open(e.ns.c_str(), NVS_READWRITE, &h) != ESP_OK) continue;
        const char* k = e.key.c_str();
        switch (e.type) {
            case NVS_TYPE_U8:   nvs_set_u8 (h, k, (uint8_t)e.num);  break;
            case NVS_TYPE_I8:   nvs_set_i8 (h, k, (int8_t)e.num);   break;
            case NVS_TYPE_U16:  nvs_set_u16(h, k, (uint16_t)e.num); break;
            case NVS_TYPE_I16:  nvs_set_i16(h, k, (int16_t)e.num);  break;
            case NVS_TYPE_U32:  nvs_set_u32(h, k, (uint32_t)e.num); break;
            case NVS_TYPE_I32:  nvs_set_i32(h, k, (int32_t)e.num);  break;
            case NVS_TYPE_U64:  nvs_set_u64(h, k, e.num);           break;
            case NVS_TYPE_I64:  nvs_set_i64(h, k, (int64_t)e.num);  break;
            case NVS_TYPE_STR:  nvs_set_str(h, k, (const char*)e.bytes.data()); break;
            case NVS_TYPE_BLOB: nvs_set_blob(h, k, e.bytes.data(), e.bytes.size()); break;
            default: break;
        }
        nvs_commit(h);
        nvs_close(h);
    }
}
#endif

// The wipe: the secrets in NVS, the SD log, and -- on the device -- a real
// erase of the store and a restart, which also takes the RAM log, the inbox
// and every open handle to the old store with it. `after` is how the board
// comes back; see takeWipeBoot().
static void performWipe(WipeBoot after) {
    // Dark first. A duress restart has to look like any other restart, and
    // the light is the one thing visible from the back of the board.
    StatusLight::off();
    Sound::quiet();
    Security::wipeSecrets();
    engine.sd().wipe();
    BlackBox::wipe();        // the log and the crash history kept in flash
#if   defined(CYD_GPS)
    Wardrive::sdWipe();      // the WiGLE file is a record of everywhere the board has been
#endif
    Encounters::wipe();      // the FIELD JOURNAL
#if HAVE_NVS_ERASE
    // The frame buffer is 77 KB the wipe can have: the board restarts in a
    // moment and the screen is meant to go quiet anyway. Without it the copy
    // of the kept settings ran the heap dry.
    releaseFrameBuffer("wipe");
    physicalNvsWipe();
    Serial.println("[wipe] done, restarting");
    serialFlush();
    g_wipeBoot = WIPEBOOT_MAGIC | (uint8_t)after;
    delay(20);
    esp_restart();
#else
#if SQUACH_MESH
    MeshTalk::forget();
#endif
    engine.clearLog();
    engine.clearWatch();
    engine.clearHunt();
    if (after == WipeBoot::LOCKED) Security::lock();
    enterClear();
#endif
}

static void enterPower() {
    state = AppState::POWER_SAVER;
    transitionStart = millis();
    uiPowerInit(*canvas);
}

static void enterLight() {
    state = AppState::STATUS_LIGHT;
    transitionStart = millis();
    uiLightInit(*canvas);
}

// Runtime UART speed -- set per-board in platformio.ini (-DSERIAL_BAUD=...)
// for hardware confirmed to hold a faster rate cleanly; boards without
// an explicit override fall back to this conservative default rather
// than inheriting cyd's verified-fast rate on unverified hardware.
#ifndef SERIAL_BAUD
#define SERIAL_BAUD 921600
#endif

// The serial boot banner. Box-drawing and block characters, so it wants a
// UTF-8 terminal -- every monitor used with this board is one, and the
// console runs at 2,000,000 baud where a few hundred extra bytes cost
// nothing. Written out as literal characters rather than \u escapes so the
// art is legible here, which is the only place anyone will edit it.
//
// The version is NOT typed in. The line this replaced said "v1.0" from the
// day it was written to the day it was deleted, which is what happens to a
// hand-written version string. FIRMWARE_VERSION is stamped from the git tag
// at build time by extra_script.py -- the same one the boot screen and the
// diary already show.
#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "unknown"
#endif
static void printBootBanner() {
    Serial.println("╔══════════════════════════════════════════════════╗");
    Serial.println("║   .-\"\"\"-.                                        ║");
    Serial.println("║  /  ^ ^  \\     ███ S Q U A C H W A T C H ███     ║");
    Serial.println("║  | [o|o] |     surveillance detector             ║");
    // %-13.13s holds the right border in place whatever the tag turns out
    // to be: the fixed text ahead of it is 37 columns and the box is 50.
    // The precision matters as much as the width -- a working tree builds as
    // "v1.5.16-dirty" and a commit past a tag as "v1.5.16-3-g554330d", both
    // of which walk the border off the end of the line. Truncated here only;
    // the boot screen and the diary still show the version in full.
    Serial.printf ("║  |   -   |     TALKING SASQUACH  .  %-13.13s║\n", FIRMWARE_VERSION);
    // Same %-34s trick as the version line above: the reason is variable
    // length ("interrupt watchdog" is the longest at eighteen characters)
    // and the right border has to stay put.
    char rst[40];
    snprintf(rst, sizeof(rst), "last reset: %s", resetReasonName());
    Serial.printf ("║  \\  \\_/  /     %-34s║\n", rst);
    Serial.println("║   )     (      2.4 GHz  .  ESP32  .  CYD         ║");
    Serial.println("║  /_/   \\_\\                                       ║");
    Serial.println("╚══════════════════════════════════════════════════╝");

    // A panic, a watchdog or a brownout is worth shouting about rather than
    // leaving as one word inside a box. The crash itself is already sitting
    // in the coredump partition (0x3F0000, 64K -- see the partition table in
    // platformio.ini), and nobody goes looking for it unless they are told
    // it is there. This is the difference between a bug report that says
    // "it keeps restarting" and one that says which task died.
    switch (esp_reset_reason()) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
        case ESP_RST_BROWNOUT:
            Serial.println("*** That was not a clean boot.");
            Serial.println("*** The crash is saved in flash. To read it out:");
            Serial.println("***   esptool read_flash 0x3F0000 0x10000 core.bin");
            Serial.println("***   espcoredump.py info_corefile -c core.bin firmware.elf");
            if (g_lastCrash.haveDump) {
                Serial.printf("*** In task %s at 0x%08lx (cause %lu, address 0x%08lx)%s\n",
                              g_lastCrash.task, (unsigned long)g_lastCrash.pc,
                              (unsigned long)g_lastCrash.cause, (unsigned long)g_lastCrash.vaddr,
                              g_lastCrash.dumpOlder ? " -- written by other firmware" : "");
                Serial.print("*** Backtrace:");
                for (uint8_t i = 0; i < g_lastCrash.btN; i++)
                    Serial.printf(" 0x%08lx", (unsigned long)g_lastCrash.bt[i]);
                Serial.println();
            }
            break;
        default:
            break;
    }
}

// ---- Arduino setup / loop ----
#if SQW_BOOT_POWEROFF
// ---- the power diary ----------------------------------------------------------
// The last sixteen power events, kept in NVS so they survive deep sleep and a
// flat battery: every boot (with what woke it and where BOOT was), the boot
// living to the main loop and to five and thirty seconds, a POWER OFF being
// asked for, and the moment the board actually slept. A board that "wakes by
// itself and dies a second later" (2026-10-11) leaves its story here.
// POWERLOG on the console prints it, oldest first.
//
// A boot that BOOT woke from POWER OFF also notes each step of setup() it
// gets past (bootStage()), because that is the boot that dies: on 2026-10-12
// one woke, got past the black box and was never heard from again -- the
// screen dimmed for the radios and stayed that way, and BOOT could not wake a
// chip that was not asleep. That boot also has a minder: 30 s without
// reaching the end of setup() and it notes where it stuck and restarts.
enum : uint8_t { PD_BOOT = 1, PD_LOOP, PD_ALIVE5, PD_ALIVE30, PD_OFF_ASKED, PD_SLEEPING, PD_STAGE, PD_STUCK };
struct __attribute__((packed)) PowerEvt { uint16_t seq; uint8_t ev; uint8_t boot0; uint32_t ms; uint16_t a, b; };
static const uint8_t PD_N = 24;
static PowerEvt s_pd[PD_N];
static uint8_t  s_pdAt = 0;
static uint16_t s_pdSeq = 0;
static bool     s_pdLoaded = false;
static void powerDiaryLoad() {
    if (s_pdLoaded) return;
    s_pdLoaded = true;
    Preferences p;
    if (!p.begin("pwrdiary", true)) return;
    if (p.getBytesLength("ev") == sizeof s_pd) p.getBytes("ev", s_pd, sizeof s_pd);
    s_pdAt  = p.getUChar("at", 0) % PD_N;
    s_pdSeq = p.getUShort("seq", 0);
    p.end();
}
static void powerDiaryNote(uint8_t ev, uint16_t a = 0, uint16_t b = 0) {
    powerDiaryLoad();
    s_pd[s_pdAt] = { s_pdSeq, ev, (uint8_t)digitalRead(0), millis(), a, b };
    s_pdAt = (uint8_t)((s_pdAt + 1) % PD_N);
    Preferences p;
    if (!p.begin("pwrdiary", false)) return;
    p.putBytes("ev", s_pd, sizeof s_pd);
    p.putUChar("at", s_pdAt);
    p.end();
}
// First thing in setup(): a new boot number, then the boot itself -- the
// reset reason in `a`, the wake cause in `b`.
static const char* const PD_STAGES[] = { "?", "screen", "touch + sound", "black box", "WiFi starting", "WiFi up",
                                          "Bluetooth init", "Bluetooth scan", "SD card", "mesh", "setup done",
                                          "WiFi mode set", "WiFi re-init", "WiFi started", "WiFi sniffer on" };
static const uint8_t PD_STAGE_N = sizeof PD_STAGES / sizeof PD_STAGES[0];
static volatile uint8_t  s_bootStage = 0;
static volatile uint32_t s_stageAt   = 0;
static volatile bool     s_setupDone = false;
static bool              s_wakeBoot  = false;
void bootStage(uint8_t s) {
    s_bootStage = s;
    s_stageAt   = millis();
    if (s == 10) s_setupDone = true;
    if (s_wakeBoot) powerDiaryNote(PD_STAGE, s);
}
// Watches for a step of setup() that never ends. Every step takes well under
// a second on a good boot; the one after "touch + sound" can hold the update
// check (9 s and a WiFi join), so it gets longer.
static void wakeMinderTask(void*) {
    while (!s_setupDone) {
        vTaskDelay(pdMS_TO_TICKS(250));
        const uint32_t limit = s_bootStage == 2 ? 25000 : 6000;
        if (!s_setupDone && millis() - s_stageAt > limit) {
            powerDiaryNote(PD_STUCK, s_bootStage);
            esp_restart();
        }
    }
    vTaskDelete(NULL);
}
static void powerDiaryBoot() {
    powerDiaryLoad();
    s_pdSeq++;
    Preferences p;
    if (p.begin("pwrdiary", false)) { p.putUShort("seq", s_pdSeq); p.end(); }
    powerDiaryNote(PD_BOOT, (uint16_t)g_resetReason,
                   (uint16_t)(s_wokeFromOff ? s_offWakeCause : esp_sleep_get_wakeup_cause()));
    s_wakeBoot = g_resetReason == ESP_RST_DEEPSLEEP;
    s_stageAt  = millis();
    // On core 0, away from setup(): whatever setup() is stuck in, this still runs.
    if (s_wakeBoot) xTaskCreatePinnedToCore(wakeMinderTask, "wakeminder", 4096, nullptr, 1, nullptr, 0);
}
static void powerDiaryTick(uint32_t now) {
    static uint8_t said = 0;
    if (said == 0) { said = 1; powerDiaryNote(PD_LOOP); }
    if (said == 1 && now > 5000)  { said = 2; powerDiaryNote(PD_ALIVE5); }
    if (said == 2 && now > 30000) { said = 3; powerDiaryNote(PD_ALIVE30); }
}
static void powerDiaryPrint() {
    powerDiaryLoad();
    static const char* const EV[] = { "?", "BOOT", "LOOP", "ALIVE 5s", "ALIVE 30s", "OFF ASKED", "SLEEPING", "PAST", "STUCK" };
    Serial.println("[powerlog] oldest first: boot#, event, ms since boot, BOOT pin (0 = pressed), detail");
    for (uint8_t i = 0; i < PD_N; i++) {
        const PowerEvt& e = s_pd[(s_pdAt + i) % PD_N];
        if (!e.ev) continue;
        char d[48] = "";
        if (e.ev == PD_BOOT) snprintf(d, sizeof d, "reset %u, wake cause %u%s", e.a, e.b, e.b == 2 ? " (BOOT pin)" : "");
        else if (e.ev == PD_OFF_ASKED) snprintf(d, sizeof d, "%s", e.a ? "console" : "button");
        else if (e.ev == PD_SLEEPING) snprintf(d, sizeof d, "waited %u ms for release", e.a);
        else if (e.ev == PD_STAGE || e.ev == PD_STUCK)
            snprintf(d, sizeof d, "%s%s", e.ev == PD_STUCK ? "after " : "", PD_STAGES[e.a < PD_STAGE_N ? e.a : 0]);
        Serial.printf("[powerlog] #%u %-9s %7lu ms  pin %u  %s\n", e.seq, EV[e.ev < 9 ? e.ev : 0], (unsigned long)e.ms, e.boot0, d);
    }
}
volatile bool g_consolePowerLog = false;
#endif

// ---- text straight at the panel ----------------------------------------------
// Three screens write at the panel rather than into the frame: the update
// check at boot, the calibration-reset prompt and the charge screen. On the
// Freenove 3.5" the panel is not TFT_eSPI's to write -- its text lands on the
// QSPI bus as a green hash (seen on the board 2026-10-11) -- so there they
// draw into the frame and push it, once the frame exists. Everywhere else
// PANEL is the panel and panelShow() is nothing, which is what they did.
static inline void pushFrame(int x, int y);
#define PANEL tft
static bool panelTextOk() { return true; }
static void panelShow()   {}

void setup() {
#if defined(ARDUINO_ARCH_ESP32) && !defined(CROWPANEL7) && !defined(TAB5)
    g_frameSprite = &frame;
#endif
#if SQW_BOOT_POWEROFF
    // POWER OFF's wake: straight into a restart (see WAKERESTART_MAGIC).
    // Before the breadcrumb is read, so it is still there for the boot after.
    if (esp_reset_reason() == ESP_RST_DEEPSLEEP) {
        g_wakeRestart = WAKERESTART_MAGIC | (uint8_t)esp_sleep_get_wakeup_cause();
        esp_restart();
    }
#endif
    // Before anything else can allocate: the breadcrumb has to be read out
    // while it is still the previous life's, not this one's.
    crashReportInit();
    Serial.begin(SERIAL_BAUD);
#if SQW_BOOT_POWEROFF
    // POWER OFF left BOOT's pad on the RTC side for its wake, and a pad on
    // the RTC side reads nothing on the ordinary GPIO path. Hand it back
    // before anything reads the button.
    rtc_gpio_deinit(GPIO_NUM_0);
#endif
#if SQW_BOOT_BTN
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);   // BOOT: see bootButtonTick()
#endif
#if SQW_BOOT_POWEROFF
    powerDiaryBoot();
#endif
    delay(200);
    Serial.println();
    printBootBanner();

    // Backlight: the original board uses GPIO21 for this, the
    // JC2432W328C uses GPIO27 (confirmed by sweeping candidate pins on
    // a physical unit). Driving both HIGH is harmless either way —
    // each is simply an unused GPIO on the "other" board — and means
    // the screen lights up before we've even figured out which board
    // this is.
    //
    // GPIO21 exception on AWOK: it's TOUCH_CS there, not a spare. A
    // brief digitalWrite HIGH pre-init just holds CS deasserted and
    // would be harmless on its own, but the LEDC attach further down
    // would fight TFT_eSPI's control of the pin, so pin 21 is skipped
    // off entirely on AWOK for consistency with that.
// Not on AWOK (TOUCH_CS there) and not on either RL Phantom, where GPIO21 is
// the capacitive controller's INTERRUPT line. Driving it high at boot is the
// same mistake as the LEDC attach further down, just earlier.
// ... and not on the CrowPanel 7, where GPIO21 is the panel's BLUE-0 data
// line. Driving it high before the panel driver claims it is a stripe down the
// picture at best.
    pinMode(21, OUTPUT); digitalWrite(21, HIGH);
    pinMode(27, OUTPUT); digitalWrite(27, HIGH);
    pinMode(32, OUTPUT); digitalWrite(32, HIGH);  // AWOK's real BL pin; unused GPIO on the other two boards

    tft.init();
#if SQW_BOOT_POWEROFF
    bootStage(1);
#endif

#if defined(CROWPANEL7_PANELTEST)
    // Bring-up only: prove the panel before anything else can be blamed for
    // it. Colour bars in a known order (so a red/blue swap in the pin map is
    // visible rather than merely wrong), a one-pixel grid (so a pixel clock
    // that is running away shows as a moving moire instead of "looks fine"),
    // and the measured frame period -- quiet, then with a flash write every
    // 20 ms in alternate three-second phases, which is what flash costs the
    // picture in numbers.
    crowPanelTest();
#endif

    // Load persisted settings before the first real pixel is drawn, so
    // boot itself already reflects the saved theme/invert choice
    // instead of flashing the defaults for a moment first. Moved ahead
    // of tft.setRotation() below so that call can already use the
    // saved rotation instead of always starting from the board default.
    Settings::load();
    Clock::begin();   // after Settings: the zone is applied there, the history here
#if defined(CYD_GPS)
    cydGpsStart();
#endif
    Security::begin();
    // Which version lives in this slot, and whether this boot is a fresh
    // update on probation or the aftermath of one that was rolled back.
    OtaCore::boot();
#if !defined(AWOK) && !defined(SQW_SMALL) && !defined(SQW_FIXED_LANDSCAPE)   // the StickS3 is landscape only, by its owner's choice
    // AWOK has no rotate button and stays fixed at its one physical
    // orientation (see screenRotation's own comment above) -- only
    // boards that can actually rotate restore a saved orientation.
    screenRotation = Settings::rotation();
#elif defined(SQW_FIXED_LANDSCAPE)
    // The Tab5 and the CrowPanel 7: always 0, whatever was saved (see
    // SQW_FIXED_LANDSCAPE). At 0 the touch fit is a plain divide by the
    // panel scale; at 1 it turned already-landscape readings again.
    screenRotation = 0;
#endif
    // Landscape (320 wide × 240 tall) — the CYD's natural orientation
    // with the ST7789 driver. The 0xC2 unlock that was here was for
    // ST7796U and will lock up an ST7789 panel; do not re-add it unless
    // we confirm the panel is actually ST7796.
    tft.setRotation(screenRotation);
    {
        // The short side decides it, so it holds in every rotation.
        const int sw = tft.width(), sh = tft.height();
        Theme::setLarge((sw < sh ? sw : sh) >= 320);
    }
#if defined(AWOK) || defined(SQW_FIXED_LANDSCAPE)
    // No rotate button on this board (see the rotate handler in
    // loop(), not even compiled in on AWOK) -- hide the icon too so
    // there's nothing dead-looking left in the title bar.
    Theme::setRotateIconVisible(false);
#endif
    // See PANEL_NEEDS_INVERSION's definition up top for why this XORs
    // against a per-board baseline instead of calling invertDisplay()
    // with Settings::inverted() directly.
    tft.invertDisplay(PANEL_NEEDS_INVERSION != Settings::inverted());
    applyColorOrder();
    tft.fillScreen(Theme::BG);

    // Hand the digitalWrite(HIGH) backlight pins above off to LEDC PWM
    // so the settings-menu brightness slider can dim them — same
    // "drive both boards' pin, only one is really wired" reasoning as
    // the digitalWrite call, just with a duty cycle instead of a flat
    // HIGH. BL_CH_ORIG/GPIO21 is skipped on AWOK because it's TOUCH_CS
    // there (same reasoning as the digitalWrite skip above) — attaching
    // LEDC to it would fight TFT_eSPI's control of the pin.
// GPIO21 is the backlight on the 2.8" boards and NOT on two others: it is
// TOUCH_CS on AWOK, and the capacitive controller's INTERRUPT line on the RL
// Phantom. Driving a 5 kHz PWM onto either is the kind of fault that looks
// like dead touch, which is exactly how it presented on the Phantom.
    ledcSetup(BL_CH_ORIG, 5000, 8);
    ledcAttachPin(BL_PIN_ORIG, BL_CH_ORIG);
    ledcSetup(BL_CH_CAP, 5000, 8);
    ledcAttachPin(BL_PIN_CAP, BL_CH_CAP);
    ledcSetup(BL_CH_AWOK, 5000, 8);
    ledcAttachPin(BL_PIN_AWOK, BL_CH_AWOK);
    applyBrightness();
    // A saved core clock has to be restored here too, or the setting silently
    // reverts to 240 MHz on every reboot and looks like it never took.
    applyCpuClock();
    // The light on the back, and its half-second sweep during the splash.
    StatusLight::begin();
    StatusLight::boot(millis());

    // The boot check: a few seconds on the saved WiFi asking the site whether
    // there is a newer release, and only ever HERE, before Bluetooth exists.
    // Joining WiFi on a running board means giving Bluetooth up until the
    // next restart, so on a running board the same question is a whole mode
    // (UPDATE OVER WIFI). And before the frame buffer, too: the TLS
    // handshake wants about 40 KB in one piece, and with the buffer in place
    // the largest block is 35 KB -- measured, the first try returned -1.
    // Tells, never installs. Skipped with no saved network, with the board
    // locked, or with UPDATE CHECK off.
    bool bootCheckRan = false;
    if (takeBootCheckSkip()) {
        Serial.println("[ota] boot check skipped: the frame buffer failed after the last one");
    } else if (Settings::updateCheck() && !Security::locked() && OtaCore::available() && OtaWifi::hasSaved()) {
        bootCheckRan = true;
        // The backlight down first, for the same reason it goes down at the
        // radio start below: WiFi's RF calibration plus a full backlight is
        // more than a weak USB port holds, and the first run of this check
        // browned the Phantom out into a second boot.
        ledcWrite(BL_CH_ORIG, 24);
        ledcWrite(BL_CH_CAP,  24);
        ledcWrite(BL_CH_AWOK, 24);
        // The frame does not exist yet on the 3.5", so that board checks
        // without the message rather than with a garbled one.
        if (panelTextOk()) {
            PANEL.fillRect(0, 0, tft.width(), tft.height(), Theme::BG);
            PANEL.setTextSize(1);
            PANEL.setTextWrap(false);
            PANEL.setTextColor(Theme::CYAN, Theme::BG);
            const char* m = "CHECKING FOR UPDATES...";
            PANEL.setCursor((tft.width() - PANEL.textWidth(m)) / 2, tft.height() / 2 - 4);
            PANEL.print(m);
            panelShow();
        }
        OtaWifi::bootCheck(9000);
        if (panelTextOk()) { PANEL.fillRect(0, 0, tft.width(), tft.height(), Theme::BG); panelShow(); }
    }


    // 8-bit (palette) mode: 320x240 needs ~75KB instead of ~150KB at
    // 16-bit — the full 16-bit buffer didn't fit in the available
    // contiguous heap on this board.
    frame.setColorDepth(8);
#if (defined(SQW_S3) && !defined(FREENOVE_S3_35) && !defined(FREENOVE_S3_40)) || SQW_FRAME_FORCE_INTERNAL
    // 57.6 KB fits in internal RAM with room to spare (75 KB at 320x240), and a sprite in
    // PSRAM pushes slower and cannot go by DMA. Keep it inside. (Not the
    // Freenove 3.5": its 154 KB frame goes to PSRAM on purpose, and the QSPI
    // push converts it through internal bounce buffers.)
    //
    // CrowPanel: not an economy but the fix for a twitching picture -- the
    // panel's DMA reads its framebuffer from PSRAM, and the UI's scattered
    // writes into a PSRAM sprite starve it (see crowpanel7_board.h).
    frame.setAttribute(PSRAM_ENABLE, false);
#endif
#if SQW_FRAME_FORCE_INTERNAL
    // PSRAM_ENABLE=false only makes TFT_eSPI call plain calloc() -- and on a
    // PSRAM-enabled Arduino core plain calloc() of anything over
    // CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL (4 KB here) is served from PSRAM
    // regardless. Measured: the frame landed at 0x3D8BC308, which is PSRAM.
    // Raise that threshold for this one allocation and put it straight back.
    //
    // NOT the C5, though its frame goes to PSRAM the same way and draws at
    // 8-20 fps for it (bg 15-77 ms, 2026-10-02). Kept internal there, the
    // 75 KB left 38 KB of heap after WiFi and Bluetooth's start-up fell over
    // a null pointer and rebooted the board every five seconds. The frame
    // stays external on the C5 until something else makes room.
    heap_caps_malloc_extmem_enable(1u << 20);
#endif
    const bool frameOk = frame.createSprite(tft.width(), tft.height());
#if SQW_FRAME_FORCE_INTERNAL
    heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
#endif
#if SQW_FRAME_FORCE_INTERNAL || SQW_PUSH_ASYNC
    // Say where it landed: a frame in the wrong memory is the CrowPanel's
    // twitch and the C5's eight frames a second.
    if (frameOk) {
        const void* a = frame.buf();
        // The S3's PSRAM window; internal SRAM sits at 0x3FC8xxxx.
        const bool ext = ((uintptr_t)a >= 0x3C000000u && (uintptr_t)a < 0x3E000000u);
        Serial.printf("[boot] frame %ux%u at %p (%s)\n", (unsigned)frame.bufW(), (unsigned)frame.bufH(), a,
                      ext ? "PSRAM" : "internal");
    }
#endif
#if SQW_PUSH_ASYNC
    // A second frame for the push task to read while the loop draws the
    // next (see pushFrame()). PSRAM, like the first; 75 KB of 8 MB.
    if (frameOk) {
        s_frameB = (uint8_t*)heap_caps_malloc((size_t)frame.bufW() * (size_t)frame.bufH(), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_frameB) memcpy(s_frameB, frame.buf(), (size_t)frame.bufW() * (size_t)frame.bufH());
        const bool async = s_frameB && FramePush::asyncBegin(tft);
        Serial.printf("[boot] second frame %s; push task %s\n", s_frameB ? "in PSRAM" : "NOT allocated", async ? "on" : "off");
    }
#endif
    if (!frameOk) {
        Serial.println("ERROR: frame buffer allocation failed (low memory)");
#if HAVE_NVS_ERASE
        if (bootCheckRan) {
            // The check's leftovers took the block. Once more, without it.
            g_bootCheckSkip = CHKSKIP_MAGIC;
            serialFlush();
            delay(20);
            esp_restart();
        }
#else
        (void)bootCheckRan;
#endif
    }
    frame.setTextSize(1);

    // Builds a 512-byte lookup table and nothing else; it touches no bus
    // and can go anywhere after the display is up.
    FramePush::begin();

#if defined(CYD35R)
    // The standalone XPT2046_Touchscreen library (own SPIClass, own
    // IRQ pin) produced constant garbage reads and a free-running IRQ
    // here -- not a wrong-pin problem, a second SPI master fighting
    // TFT_eSPI for the same physical bus. Same wiring shape as AWOK
    // (touch shares the display's own SPI bus, no dedicated
    // peripheral), so this uses the same fix: drive touch entirely
    // through TFT_eSPI's own calibrateTouch()/setTouch()/getTouch()
    // path instead, which shares the bus properly. No I2C cap-touch
    // chip on this board either, so no probe -- no touch.begin(), no
    // touchSPI. All subsequent touch reads go through pollTouch()'s
    // CYD35 branch (tft.getTouch()).
    usingCapTouch = false;
    Serial.println("cyd35 build -- XPT2046 on shared VSPI bus via TFT_eSPI.");
#elif defined(TOUCH_RAW_SHARED_BUS)
    // RL Phantom, resistive variant. The chip sits on the display's own bus
    // (TOUCH_CS=33, armed by TFT_eSPI once rlphantom_r_user_setup.h is in
    // scope), so there is no probe, no touch.begin() and no touchSPI -- but
    // unlike AWOK the raw values come back to us and pollTouch() does its own
    // rotation maths on them, so touch follows the screen round.
    usingCapTouch = false;
    Serial.println("RL Phantom (resistive) -- XPT2046 on shared bus, raw reads + rotation maths.");
#elif defined(TOUCH_ON_DISPLAY_BUS)
    // AWOK's XPT2046 sits on the display's own shared VSPI bus (TOUCH_CS=21,
    // already armed by TFT_eSPI itself once awok_user_setup.h's #define
    // is in scope) and is driven entirely through TFT_eSPI's own touch
    // path -- no I2C cap-touch probe (this board has no cap-touch chip
    // at all), no touch.begin(), no touchSPI. All subsequent touch
    // reads go through pollTouch()'s AWOK branch (tft.getTouch()).
    usingCapTouch = false;
    Serial.println("AWOK build -- XPT2046 on shared VSPI bus via TFT_eSPI.");
#else
    // Touch: probe for the capacitive controller first (I2C 0x15 on
    // SDA=33/SCL=32, reset on GPIO25 — the JC2432W328C). If it doesn't
    // answer, release the I2C bus and fall back to the resistive
    // XPT2046 on its own dedicated SPI bus (the original board) — a
    // genuinely separate HSPI peripheral on pins that don't overlap
    // the display's VSPI pins at all, so there's no GPIO-matrix
    // conflict either way.
    CapTouch::begin(CAP_SDA, CAP_SCL, CAP_RST);
    usingCapTouch = CapTouch::probe();
    if (usingCapTouch) {
        Serial.println("Capacitive touch (CST816/820) detected -- JC2432W328C-style board.");
    } else {
        Wire.end();
        Serial.println("No capacitive touch found -- assuming resistive XPT2046.");
        touchSPI.begin(TOUCH_SCK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
        touch.begin(touchSPI);
        touch.setRotation(0);
    }
#endif
#if SQW_BOOT_POWEROFF
    bootStage(2);
#endif

    // Recovery escape hatch: hold touch ANYWHERE for ~1s right here to
    // wipe a saved calibration back to defaults. A bad calibration can
    // make touch too inaccurate to reliably re-tap a "recalibrate"
    // button, so this needs no precision at all — just a hold anywhere
    // during the window right after boot.
    PANEL.fillRect(0, 0, tft.width(), tft.height(), Theme::BG);
    PANEL.setTextColor(Theme::AMBER, Theme::BG);
    PANEL.setTextSize(1);
    PANEL.setCursor(4, 4);
    PANEL.print("Hold anywhere now to reset touch calibration...");
    panelShow();
    {
        uint32_t holdStart = 0;
        uint32_t windowStart = millis();
        while (millis() - windowStart < 1200) {
            int16_t a, b;
            bool down = usingCapTouch ? rawReadCap(a, b) : rawReadResistive(a, b);
            if (down) {
                if (holdStart == 0) holdStart = millis();
                else if (millis() - holdStart > 800) {
                    TouchCal::reset();
#if defined(TOUCH_ON_DISPLAY_BUS) || defined(CYD35R)
                    // TouchCal::reset() clears the Fit and the 2.8"-style
                    // calibration; these boards' old TFT_eSPI blobs live in
                    // a namespace of their own, and SKIP would bring them
                    // straight back.
                    clearTftEspiBlobs();
#endif
                    PANEL.fillRect(0, 0, tft.width(), tft.height(), Theme::BG);
                    PANEL.setTextColor(Theme::AMBER, Theme::BG);
                    PANEL.setTextSize(2);
                    const char* msg = "CALIBRATION RESET";
                    PANEL.setCursor((tft.width() - PANEL.textWidth(msg)) / 2, tft.height() / 2 - 8);
                    PANEL.print(msg);
                    panelShow();
                    delay(1200);
                    break;
                }
            } else {
                holdStart = 0;
            }
            delay(10);
        }
    }
    PANEL.fillRect(0, 0, tft.width(), tft.height(), Theme::BG);
    panelShow();

    // Touch calibration. Every board gets the five-target calibration once:
    // at first boot, and once more after updating from a firmware that used
    // the old corner calibrations, which were wrong in portrait on the 2.8"
    // and sat under the lip of a case on AWOK. A board with a mapping worth
    // keeping is offered SKIP, which keeps it and stops asking.
    //
    // Nobody touching the screen (a board on a desk, powered from USB) is
    // not an answer: the flow times out, boot carries on with the old
    // mapping, and it asks again next boot.
    //
    // Hardware only. The emulators build this file too, and their taps are
    // injected against the compiled-in ranges -- a calibration screen would
    // just sit there waiting for a finger.
    initTouchFit();
#if defined(ESP32) && !defined(CROWPANEL7) && !defined(SQW_SMALL) && !defined(FREENOVE_S3_35) && !defined(TAB5) && !defined(MEOWKIT)   // nothing to calibrate on a stick with no touch
    if (s_calSource != CalSource::SAVED) {
        Serial.println("Touch: no five-target calibration yet -- running it now.");
        runTouchCalibration();
    }
#endif

    // Seed the PRNG so the digital rain starts in a fresh-looking state
    // on every boot.
    // Analog read on a floating pin is plenty.
    randomSeed(analogRead(34));

    // The backlight goes down while the radios come up, and back to your
    // setting once they are running.
    //
    // WiFi calibrates its RF front end when it starts and Bluetooth does the
    // same a moment later, and together they are the largest current the
    // board ever draws. On top of a full-brightness backlight that was more
    // than a weak USB port could hold: the JC2432W328C capacitive board
    // browned out at exactly this point on every boot -- three seconds a
    // cycle, forever -- off any supply short of a powered hub. The backlight
    // is the one large load that nobody misses for a second at boot.
    ledcWrite(BL_CH_ORIG, 24);
    ledcWrite(BL_CH_CAP,  24);
    ledcWrite(BL_CH_AWOK, 24);

    // The black box, before the radios: this boot's record -- with the crash
    // in it when there was one -- then the log as the last boot left it, so
    // nothing live has landed in the log yet. After the boot check, so the
    // record has the time when there is a network to ask.
    if (BlackBox::begin()) {
        BlackBox::BootRecord br;
        memset(&br, 0, sizeof br);
        br.reason = (uint8_t)g_resetReason;
        br.epoch  = Clock::trusted() ? Clock::nowEpoch() : 0;
        if (g_lastCrash.valid) {
            br.flags    |= BlackBox::BOOT_CRUMB;
            br.upSec     = g_lastCrash.uptimeMs / 1000u;
            br.heapFree  = g_lastCrash.heapFree;
            br.heapBlock = g_lastCrash.heapBlock;
            br.screen    = g_lastCrash.screen;
        }
        if (g_lastCrash.haveDump) {
            br.flags |= BlackBox::BOOT_DUMP;
            if (g_lastCrash.dumpOlder) br.flags |= BlackBox::BOOT_DUMP_OLDER;
            br.pc    = g_lastCrash.pc;
            br.cause = g_lastCrash.cause;
            strncpy(br.task, g_lastCrash.task, sizeof br.task - 1);
        }
        BlackBox::noteBoot(br);
    }
#if SQW_BOOT_POWEROFF
    bootStage(3);
#endif

    Encounters::begin();

#if defined(SENSE_CYD_APP) && SENSE_NO_BLE
    if (Settings::sensing() && senseNeedsNoBle()) {
        s_senseNoBleBoot = true;
        DetectionEngine::skipBleThisBoot();
    }
#endif
    engine.init();
#if defined(CROWPANEL7_PERIPH_PROBE)
    crowPeriphProbe();
#endif
    // After the engine: the card leans on the lifetime counts to pick which
    // type sits out, and those are read in init().
    Bingo::begin(engine);
    Dex::begin();
    Regulars::begin();
    // The trail: where the board has been, with the saved networks naming HOME.
    Places::begin();
    Places::setHomeCheck([](const char* ssid) { return OtaWifi::savedIndexOf(ssid) >= 0; });
    MyAlerts::begin();
    Squachy::setIdleProvider([]() { return Notices::idleLine(engine); });
#if SQUACH_MESH
    // After the radio is up and before anything can ask whether messages are
    // ready: this is where the crypto self-test runs, on the real cipher,
    // against a frame built by an independent implementation.
    MeshTalk::begin();
#endif
#if SQW_BOOT_POWEROFF
    bootStage(9);
#endif
    applyBrightness();
    // After a wipe the board comes back the way the wipe asked: straight to the
    // main screen, unlocked, with no splash and no boot quip, after a duress
    // PIN -- so it reads as an unlock and not a restart -- or locked after the
    // tenth wrong guess.
    const WipeBoot wb = takeWipeBoot();
    if (wb == WipeBoot::UNLOCKED) {
        Security::forceUnlock();
        enterClear();
    } else {
        if (wb == WipeBoot::LOCKED) Security::lock();
        Squachy::trigger(Squachy::Event::BOOTED, DetectionType::UNKNOWN, engine.lifetimeTotal());
        enterBoot();
    }
#if SQW_BOOT_POWEROFF
    bootStage(10);
#endif
}

// ---- PRIM: what each drawing primitive costs on the real sprite ----
// Every framerate conversation before this was a guess about whether a
// fillCircle is expensive or a gradient is, made without a single number.
// PRIM on the console draws each primitive N times into the frame buffer
// and prints the microseconds per call. The frame it scribbles on is
// repainted on the very next pass, so nothing is visible.
volatile bool g_benchPrimNow = false;
#if defined(ARDUINO_ARCH_ESP32)   // the board only: the emulator's sprite has none of this
template <typename F>
static void primTime(const char* name, uint32_t n, F body) {
    const uint32_t t0 = micros();
    for (uint32_t i = 0; i < n; i++) body(i);
    const uint32_t us = micros() - t0;
    Serial.printf("[prim] %-28s %6lu.%02lu us/call  (%lu x)\n", name,
                  (unsigned long)(us / n), (unsigned long)((us * 100UL / n) % 100), (unsigned long)n);
}
static void runPrimBench() {
    if (!frameBufferOk) { Serial.println("[prim] no frame buffer"); return; }
    ResizableSprite& f = frame;
    const int w = f.width(), h = f.height();
    volatile uint32_t sink = 0;
    Serial.printf("[prim] sprite %dx%d, 8-bit\n", w, h);
    primTime("drawFastHLine 320",   2000, [&](uint32_t i){ f.drawFastHLine(0, (int)(i & 127), w, (uint16_t)i); });
    primTime("drawFastVLine 200",   2000, [&](uint32_t i){ f.drawFastVLine((int)(i & 255), 0, 200, (uint16_t)i); });
    primTime("fillRect 20x20",      2000, [&](uint32_t i){ f.fillRect((int)(i & 255), (int)((i >> 2) & 127), 20, 20, (uint16_t)i); });
    primTime("fillRect full screen",  20, [&](uint32_t i){ f.fillRect(0, 0, w, h, (uint16_t)i); });
    primTime("drawPixel",          20000, [&](uint32_t i){ f.drawPixel((int)(i & 255), (int)((i >> 4) & 127), (uint16_t)i); });
    primTime("drawLine 100x60",     1000, [&](uint32_t i){ f.drawLine((int)(i & 127), 0, (int)(i & 127) + 100, 60, (uint16_t)i); });
    primTime("fillCircle r10",      1000, [&](uint32_t i){ f.fillCircle(20 + (int)(i & 255), 20 + (int)((i >> 2) & 127), 10, (uint16_t)i); });
    primTime("fillCircle r30",       300, [&](uint32_t i){ f.fillCircle(40 + (int)(i & 127), 40 + (int)((i >> 1) & 127), 30, (uint16_t)i); });
    primTime("fillRoundRect 30x20 r5",1000,[&](uint32_t i){ f.fillRoundRect((int)(i & 255), (int)((i >> 2) & 127), 30, 20, 5, (uint16_t)i); });
    primTime("fillEllipse 12x8",    1000, [&](uint32_t i){ f.fillEllipse(20 + (int)(i & 255), 20 + (int)((i >> 2) & 127), 12, 8, (uint16_t)i); });
    primTime("fillTriangle 30x20",  1000, [&](uint32_t i){ int x = (int)(i & 255), y = (int)((i >> 2) & 127); f.fillTriangle(x, y + 20, x + 15, y, x + 30, y + 20, (uint16_t)i); });
    f.setTextSize(1); f.setTextColor(Theme::CYAN, Theme::BG);
    primTime("print 11 chars size 1", 300, [&](uint32_t i){ f.setCursor((int)(i & 127), (int)((i >> 1) & 127)); f.print("HELLO WORLD"); });
    f.setTextSize(2);
    primTime("print 11 chars size 2", 300, [&](uint32_t i){ f.setCursor((int)(i & 63), (int)((i >> 1) & 127)); f.print("HELLO WORLD"); });
    f.setTextSize(1);
    f.setTextFont(2);
    primTime("print 11 chars font 2",  300, [&](uint32_t i){ f.setCursor((int)(i & 127), (int)((i >> 1) & 127)); f.print("HELLO WORLD"); });
    f.setTextFont(1);
    primTime("Bangers NEARBY LG",      50, [&](uint32_t i){ Theme::drawBangersText(f, 40, 60, "NEARBY", Theme::AMBER, Theme::BangersSize::LG); });
    primTime("Bangers NEARBY MD",      50, [&](uint32_t i){ Theme::drawBangersText(f, 40, 60, "NEARBY", Theme::AMBER, Theme::BangersSize::MD); });
    primTime("Theme::blend",        20000, [&](uint32_t i){ sink += Theme::blend((uint16_t)i, (uint16_t)(i * 3), (uint16_t)(i & 255)); });
    primTime("color565",            20000, [&](uint32_t i){ sink += f.color565((uint8_t)i, (uint8_t)(i >> 2), (uint8_t)(i >> 4)); });
    primTime("sinf",                20000, [&](uint32_t i){ sink += (uint32_t)(sinf((float)i * 0.01f) * 100.0f); });
    primTime("float mul+add",       20000, [&](uint32_t i){ sink += (uint32_t)((float)i * 1.7f + 3.2f); });
    primTime("int mul+add",         20000, [&](uint32_t i){ sink += i * 17u + 3u; });
    // The library's own versions of the four the sprite subclass takes over,
    // so the gain is on the record next to the cost. And then the proof.
    primTime("drawPixel (library)",  20000, [&](uint32_t i){ f.basePixel((int)(i & 255), (int)((i >> 4) & 127), (uint16_t)i); });
    primTime("drawFastVLine 200 (library)", 2000, [&](uint32_t i){ f.baseVLine((int)(i & 255), 0, 200, (uint16_t)i); });
    primTime("drawLine 100x60 (library)",   1000, [&](uint32_t i){ f.baseLine((int)(i & 127), 0, (int)(i & 127) + 100, 60, (uint16_t)i); });
    primTime("11 chars size 1 (library)",    300, [&](uint32_t i){ for (int k = 0; k < 11; k++) f.baseChar((int)(i & 127) + k * 6, (int)((i >> 1) & 127), (uint16_t)('A' + k), Theme::CYAN, Theme::BG, 1); });
    primTime("11 chars size 1 (fast)",       300, [&](uint32_t i){ for (int k = 0; k < 11; k++) f.drawChar((int)(i & 127) + k * 6, (int)((i >> 1) & 127), (uint16_t)('A' + k), Theme::CYAN, Theme::BG, 1); });
    primTime("11 chars size 2 (library)",    300, [&](uint32_t i){ for (int k = 0; k < 11; k++) f.baseChar((int)(i & 63) + k * 12, (int)((i >> 1) & 127), (uint16_t)('A' + k), Theme::CYAN, Theme::BG, 2); });
    primTime("11 chars size 2 (fast)",       300, [&](uint32_t i){ for (int k = 0; k < 11; k++) f.drawChar((int)(i & 63) + k * 12, (int)((i >> 1) & 127), (uint16_t)('A' + k), Theme::CYAN, Theme::BG, 2); });
    const int bad = f.selfCheck(Serial);
    Serial.printf("[check] %s\n", bad == 0 ? "every fast path is pixel-identical to the library" : "FAST PATHS DIFFER -- do not ship");
    primTime("index arithmetic only",20000, [&](uint32_t i){ sink += (uint32_t)((int)(i & 255) + (int)((i >> 4) & 127)); });
    Serial.printf("[prim] done (%lu)\n", (unsigned long)sink);
}
#endif

// ---- Frame timing ----
// Wall-clock cost of the two things that actually set the frame rate:
// pushing the sprite over SPI, and everything else put together. Both
// are exponentially smoothed (1/8 per frame) because the raw per-frame
// numbers jitter by several ms and are unreadable on a live screen.
//
// The push is the interesting one: it's a fixed 153,600 bytes at
// 16bpp, so it costs whatever SPI_FREQUENCY says it costs and nothing
// else in the firmware can move it. At 40MHz that's ~30.7ms, which is
// most of a frame -- reading the real number here is the only way to
// tell whether a change to that clock did what the arithmetic claims.
static uint32_t s_pushUsAvg  = 0;
static uint32_t s_frameUsAvg = 0;
static uint32_t s_loopsSinceSay = 0;
static uint32_t s_pushAccumUs = 0;   // summed within a frame: cyd35 pushes twice

#if SQW_DEVTOOLS
// SHOT: the frame as it is about to go out, cursor and all, as hex rows of
// the 8-bit (RGB332) sprite. tools/shot.py turns it into a PNG.
static void devShotDump(const uint8_t* p, int w, int h, uint8_t depth) {
    if (!p || depth != 8) { Serial.println("[shot] no 8-bit frame"); return; }
    static const char HEX_[] = "0123456789abcdef";
    // Each row is "R<y>:<hex>" so a log line from another task landing in the
    // middle costs nothing. The USB CDC drops what does not fit, so every
    // write is retried until it has all gone.
    char* row = (char*)malloc(2 * w + 12);
    if (!row) { Serial.println("[shot] no memory"); return; }
    Serial.printf("\n[shot] BEGIN %d %d %u\n", w, h, (unsigned)state);
    for (int y = 0; y < h; y++) {
        int n = snprintf(row, 12, "R%d:", y);
        for (int x = 0; x < w; x++) {
            const uint8_t v = p[y * w + x];
            row[n++] = HEX_[v >> 4]; row[n++] = HEX_[v & 15];
        }
        row[n++] = '\n';
        const uint8_t* q = (const uint8_t*)row;
        const uint32_t give = millis() + 500;
        while (n > 0 && (int32_t)(millis() - give) < 0) {
            const size_t sent = Serial.write(q, (size_t)n);
            q += sent; n -= (int)sent;
            if (!sent) delay(1);
        }
    }
    Serial.println("[shot] END");
    free(row);
}
static void devShotDump() { devShotDump(frame.buf(), frame.bufW(), frame.bufH(), frame.getColorDepth()); }
#endif
#if SENSE_ARENA
// Rows of the frame pushFrame sends: 0 is all of them. drawTwoBand sets it to
// half while sensing has the bottom half of the buffer.
static int32_t s_pushRows = 0;
#endif
static inline void pushFrame(int x, int y) {
#if SQW_DEVTOOLS
    if (g_devShot) { g_devShot = false; devShotDump(); }
#endif
    // A backlight at 0 (POCKET MODE on the BOOT-button boards, or DIM LEVEL
    // 0 once the screen timeout lands) shows nothing: the 15-30 ms push of a
    // frame nobody can see is battery and loop time the radios could have.
    // The panel keeps the last frame it was sent, so the first push after
    // the light comes back is a full one (the row record is stale by then).
    {
        static bool skipped = false;
        bool dark = s_screenDimmed && Settings::dimLevel() == 0;
#if SQW_POCKET
        if (s_crownDark && s_screenDimmed) dark = true;
#endif
        if (dark) { skipped = true; return; }
        if (skipped) { skipped = false; FramePush::invalidate(); }
    }
    uint32_t t0 = micros();
    // The overlapped push converts the next 64 bytes while the previous 64
    // are on the wire, instead of spinning -- see frame_push.h. It declines
    // rather than half-draws, and the ordinary push is what it declines to;
    // both leave the frame fully on the panel before the clock below stops,
    // so DIAGNOSTICS and the [frame] line measure the same thing either way.
    // The buffer and its REAL size: with a viewport set the sprite reports the
    // viewport's size, not the buffer's, and cyd35 pushes through one.
#if SQW_PUSH_ASYNC
    // The push task takes this frame and the loop draws the next into the
    // other buffer, which holds the frame before last. Nothing is copied
    // across: copying the 75 KB through PSRAM cost 13 ms a frame (measured),
    // more than the wait it was meant to save, and every screen draws its
    // whole picture every frame (checked by eye on every screen; FramePush
    // has a counter behind SQW_C5_FLIP_DIAG for the day one does not). The
    // wait inside asyncSubmit() is what "push" measures now.
    if (s_frameB && frame.getColorDepth() == 8 && FramePush::asyncOn()) {
        // Between the last push finishing and this one starting the bus is
        // free: the one place touch can be read without waiting on a frame.
        FramePush::asyncWait();
        if (FramePush::asyncSubmit(frame.buf(), frame.bufW(), frame.bufH(), x, y)) {
            s_frameB = frame.swapBuf(s_frameB);
            // The first frame of a new screen is copied into the buffer the
            // next one is drawn in. Most screens clear the whole panel once,
            // in their Init, and then repaint only their body each frame --
            // so the clear reached one buffer and the other still held the
            // screen before, and the strips the body never touches flipped
            // between the two every frame (DIAGNOSTICS' button bar, found on
            // the board 2026-10-03). Once per screen change: the copy is the
            // 13 ms that was too dear every frame.
            if ((int)state != s_pushedState) {
                s_pushedState = (int)state;
                memcpy(frame.buf(), s_frameB, (size_t)frame.bufW() * (size_t)frame.bufH());
            }
            s_pushAccumUs += micros() - t0;
            return;
        }
    }
    FramePush::asyncWait();                   // the ordinary push below needs the panel free
#endif
#if SENSE_ARENA
    if (s_pushRows) {
        if (!FramePush::push(tft, frame.buf(), frame.bufW(), s_pushRows, x, y)) {
            frame.pushSprite(x, y, 0, 0, frame.bufW(), s_pushRows);
            FramePush::invalidate();
        }
        s_pushAccumUs += micros() - t0;
        return;
    }
#endif
    if (frame.getColorDepth() != 8 ||
        !FramePush::push(tft, frame.buf(), frame.bufW(), frame.bufH(), x, y)) {
        frame.pushSprite(x, y);
        FramePush::invalidate();   // the panel now holds something push() did not record
    }
    s_pushAccumUs += micros() - t0;
}

// Draw a whole screen the way the 3.5" has to: into the half-height sprite
// twice, once for each band, and push each band as it is finished.
//
// Every screen except the main one, boot and the alerts has always drawn
// STRAIGHT AT THE PANEL on that board -- canvas points at tft there, because
// the sprite is only half a screen -- so you watch each rectangle and each
// line land, one at a time. That is the flicker. It also means a menu, which
// does not change from one frame to the next, is re-sent to the panel in full
// forever: on every other board it goes through the sprite, the row hashes
// all match and it sends nothing at all.
//
// `draw` is called once per band and handed the sprite and an `advance` flag,
// false on the second pass, for anything that steps on its own clock. A
// screen has to be safe to draw twice with the same `now` to come through
// here: no random(), no state that moves by the call rather than by the
// clock. The UI screens use no random() at all, and the two things that do
// move by the call -- the animated background and the mascot -- both already
// take the flag, because the main screen needed exactly this.
//
// Everywhere else this is one call on the full-screen sprite, which is what
// those boards already did, and loop()'s own push at the end still ships it.
template <typename F>
static inline void drawTwoBand(F&& draw) {
#if SENSE_ARENA
    // HUMAN SENSING has the bottom half of the buffer (sense_arena.h): the
    // screen is drawn the 3.5" way, twice through the top half, and each band
    // is pushed as it is finished. loop()'s own push is skipped meanwhile.
    if (s_senseArenaOn) {
        const int w = frame.bufW(), halfH = frame.bufH() / 2;
        // Laid out full size, clipped to the top half (fast_sprite.h).
        DrawBand::set(0, halfH);
        frame.setViewportCapped(0, 0, w, frame.bufH());
        frame.fillRect(0, 0, w, frame.bufH(), Theme::BG);
        draw((TFT_eSPI&)frame, true);
        s_pushRows = halfH;
        pushFrame(0, 0);
        DrawBand::set(halfH, frame.bufH());
        frame.setViewportCapped(0, -halfH, w, frame.bufH());
        frame.fillRect(0, 0, w, frame.bufH(), Theme::BG);
        draw((TFT_eSPI&)frame, false);
        pushFrame(0, halfH);
        s_pushRows = 0;
        DrawBand::all();
        frame.setViewportCapped(0, 0, w, frame.bufH());   // back to the top half only
        return;
    }
#endif
    draw(*canvas, true);
}

#if defined(SENSE_CYD_APP)
// SENSE SHOT on the console: the last frame as it sits in the 8-bit sprite
// (RGB332), one "#R<row>:" line of hex per row, so a bench script can turn
// it into a PNG and the screen can be checked without a camera.
void consoleFrameShot() {
    if (!frameBufferOk || frame.getColorDepth() != 8 || !frame.getPointer()) { Serial.println("[sense] shot: no 8-bit frame"); return; }
    const uint8_t* px = (const uint8_t*)frame.getPointer();
    const int w = frame.width(), h = frame.height();
    Serial.printf("#SHOT %d %d rgb332\n", w, h);
    static const char HX[] = "0123456789abcdef";
    // From the heap for the length of the shot: a bench command has no
    // business holding a kilobyte of fixed RAM on every board for good.
    const int cap = 8 + 2 * w + 2;
    char* line = (char*)malloc(cap);
    if (!line) { Serial.println("[sense] shot: no memory"); return; }
    for (int y = 0; y < h; y++) {
        int n = snprintf(line, cap, "#R%03d:", y);
        for (int x = 0; x < w && n < cap - 3; x++) { const uint8_t v = px[y * w + x]; line[n++] = HX[v >> 4]; line[n++] = HX[v & 15]; }
        line[n] = 0;
        Serial.println(line);
        Serial.flush();   // a row at a time: at 2 Mbaud whole rows went missing on the PC
    }
    free(line);
    Serial.println("#SHOT END");
}
#endif

static inline uint32_t emaUpdate(uint32_t avg, uint32_t sample) {
    return avg ? avg + ((int32_t)sample - (int32_t)avg) / 8 : sample;
}

// The frame time of the last screen worth timing, for DIAGNOSTICS: the whole
// frame (drawing, push and everything else in the loop), not the backdrop
// alone, and not the menu the reading is taken from. Its own average, begun
// afresh on each such screen once its entry glitch is over, so none of the
// screen before it is mixed in.
static const char* timedScreenName(AppState s) {
    switch (s) {
        case AppState::CLEAR:       return "MAIN";
        case AppState::LOG:         return "LOG";
        case AppState::DESK:        return "DESK";
        case AppState::RAWSCAN:     return "SCAN";
        case AppState::HUNT:        return "HUNT";
        case AppState::ALERT:       return "ALERT";
        case AppState::WATCH_ALERT: return "WATCH";
        case AppState::SENSING:     return "SENSING";
        default:                    return nullptr;
    }
}
static const char* s_lastScreenName = nullptr;
static uint32_t    s_lastScreenUs   = 0;
static uint32_t    s_lastScreenAt   = 0;     // transitionStart of the screen being timed

#if defined(CYD_GPS)
// ---- GPS on the CYD (cyd-gps builds) ------------------------------------------
// An ATGM336H with its TX on GPIO35 (P3), at 9600 baud. Its sentences go to
// Gnss (gnss.h); a fresh fix puts a position on each SD row and on the alert
// card, and its time sets a clock that has no network time this boot.
// No power control (the CYD has none) and no baud search.
//
// Not behind CYD: the emulator's squachsim-live compiles this file with no
// board macro, and its Serial2 replays the NMEA file named by SQUACHSIM_NMEA.
//
// Console: GPS STATUS; GPS FAKE lat lon (a bench fix, marked FAKE on the
// screens and the SD rows, and never used for the clock); GPS OFF ends it.
// Where the module is, per board: the CYD's ATGM336H on GPIO35 at 9600 on the
// third UART, by default. The Marauder V8's GPS talks on GPIO14 at 115200
// (found on the board, 2026-10-12), and the C5 has no third UART, so it says
// so in its own build flags.
#define CYD_GPS_RX 35
#ifndef CYD_GPS_BAUD
#define CYD_GPS_BAUD 9600
#endif
#ifndef CYD_GPS_SERIAL
#define CYD_GPS_SERIAL Serial2
#endif
static bool     s_cydGpsClockSet = false;   // set from GPS once this boot
// Raw bytes off the wire, before the parser: tells "nothing on the pin" apart
// from "something there the parser does not take" (GPS STATUS prints both).
static uint32_t s_cydGpsBytes = 0;
static char     s_cydGpsRaw[48] = {};
static uint32_t s_cydGpsRawAt = 0;
static uint32_t s_cydGpsFirstFixMs = 0;     // millis() of the first real fix, 0 until then

// The module's baud is a guess until a sentence arrives. The CYD's ATGM336H
// talks at 9600; the T-Deck Plus's u-blox MIA-M10Q at 38400 out of the box,
// which is why its GPS sat silent for a two-hour walk on 2026-10-15 (0
// sentences, not 0 fixes). So: the board's default first, and if nothing
// parses in twenty seconds, the other one, back and forth until one does.
static uint32_t s_cydGpsBaud = CYD_GPS_BAUD;
static uint32_t s_cydGpsBaudAt = 0;
static int8_t         s_cydGpsPin = CYD_GPS_RX;
static void cydGpsStart() {
    Gnss::reset();
    // TX -1: the module's RX is not wired. The core fills in its default
    // pins only when both are negative, so TX stays unassigned here; the
    // default TX2 is GPIO17, the status light.
    CYD_GPS_SERIAL.begin(s_cydGpsBaud, SERIAL_8N1, s_cydGpsPin, -1);
    s_cydGpsBaudAt = millis();
    Wardrive::sdBegin();
}
static void cydGpsBaudTick(uint32_t now) {
    if (Gnss::good() + Gnss::bad() || now - s_cydGpsBaudAt < 20000) return;
    s_cydGpsBaud = (s_cydGpsBaud == 9600) ? 38400 : 9600;
    s_cydGpsBaudAt = now;
    CYD_GPS_SERIAL.updateBaudRate(s_cydGpsBaud);
    Serial.printf("[gps] nothing heard: trying %lu baud\n", (unsigned long)s_cydGpsBaud);
}

static const char* cydWardriveStateName(Wardrive::SdState st) {
    switch (st) {
        case Wardrive::SdState::OFF:             return "off";
        case Wardrive::SdState::NO_CARD:         return "NO CARD";
        case Wardrive::SdState::LOW_MEMORY:      return "LOW MEMORY";
        case Wardrive::SdState::WAITING_FOR_FIX: return "WAITING FOR FIX";
        case Wardrive::SdState::LOGGING:         return "ON";
    }
    return "?";
}

static void cydGpsTick(uint32_t now) {
    const uint8_t cmd = g_consoleGps;
    if (cmd) g_consoleGps = 0;
    if (cmd == 2) { Gnss::reset(); Serial.println("[gps] reset: any bench fix is gone"); }
    else if (cmd == 3) {
        const Gnss::Sky k = Gnss::sky();
        const Gnss::Fix& f = Gnss::fix();
        Serial.printf("[gps] status: GPIO%d at %lu baud; sentences %lu good, %lu bad; in view %u, heard %u, used %u; ",
                      (int)s_cydGpsPin, (unsigned long)s_cydGpsBaud,
                      (unsigned long)Gnss::good(), (unsigned long)Gnss::bad(), k.view, k.heard, f.used);
        {
            char raw[sizeof s_cydGpsRaw + 1];
            const uint32_t n = s_cydGpsRawAt < sizeof s_cydGpsRaw ? s_cydGpsRawAt : sizeof s_cydGpsRaw;
            for (uint32_t i = 0; i < n; i++) {
                const char c = s_cydGpsRaw[(s_cydGpsRawAt - n + i) % sizeof s_cydGpsRaw];
                raw[i] = (c >= 32 && c < 127) ? c : '.';
            }
            raw[n] = '\0';
            Serial.printf("raw bytes %lu, last \"%s\"; ", (unsigned long)s_cydGpsBytes, raw);
        }
        if (s_cydGpsFirstFixMs) Serial.printf("first fix %lu s after boot; ", (unsigned long)(s_cydGpsFirstFixMs / 1000));
        else                    Serial.print(Gnss::faked() ? "no real fix yet; " : "no fix yet; ");
        if (f.valid) {
            char la[16], lo[16];
            SdRow::degreesText(la, sizeof la, f.lat7, 7);
            SdRow::degreesText(lo, sizeof lo, f.lon7, 7);
            Serial.printf("%s at %s,%s\n",
                          Gnss::faked() ? "bench fix" : Gnss::fresh(now) ? "fixed" : "lost", la, lo);
        } else {
            Serial.println("no position");
        }
        const char* fn = Wardrive::sdFileName();
        Serial.printf("[wardrive] %s; file %s; written %lu, skipped %lu as repeats, dropped %lu\n",
                      cydWardriveStateName(Wardrive::sdState(now)), *fn ? fn : "none yet",
                      (unsigned long)Wardrive::written(), (unsigned long)Wardrive::skipped(),
                      (unsigned long)Wardrive::dropped());
    }
    else if (cmd == 4) {
        Gnss::fake(g_consoleFakeLat7, g_consoleFakeLon7, Clock::isSet() ? Clock::nowEpoch() : 0, now);
        char la[16], lo[16];
        SdRow::degreesText(la, sizeof la, g_consoleFakeLat7, 7);
        SdRow::degreesText(lo, sizeof lo, g_consoleFakeLon7, 7);
        Serial.printf("[gps] BENCH FIX at %s,%s: SD rows written now carry FAKE, and the clock is left alone\n",
                      la, lo);
    }
    else if (cmd == 5) {
        Wardrive::setEnabled(true);
        Serial.println("[wardrive] ON: rows go to the SD card once the GPS has a real fix");
    }
    else if (cmd == 6) { Wardrive::setEnabled(false); Serial.println("[wardrive] off"); }
    else if (cmd >= 7 && cmd <= 9) {
        const char* fn = Wardrive::sdFileName();
        Serial.printf("[wardrive] the WiGLE file is on the SD card: %s\n", *fn ? fn : "none yet");
    }
    else if (cmd == 10) { Gnss::echo(now + 4000); Serial.println("[gps] raw lines for 4 s:"); }
    else if (cmd) Serial.println("[gps] not on this board");

    // A bench fix is held until a real one replaces it; refreshed here so it
    // does not go stale while the console test runs.
    if (Gnss::faked()) Gnss::fake(Gnss::fix().lat7, Gnss::fix().lon7, Clock::isSet() ? Clock::nowEpoch() : 0, now);

    while (CYD_GPS_SERIAL.available()) {
        const char c = (char)CYD_GPS_SERIAL.read();
        s_cydGpsBytes++;
        s_cydGpsRaw[s_cydGpsRawAt++ % sizeof s_cydGpsRaw] = c;
        Gnss::feed(c, now);
    }
    cydGpsBaudTick(now);
    Wardrive::sdTick(now, engine.sd().ready());

    const Gnss::Fix& f = Gnss::fix();
    if (f.valid && !Gnss::faked() && !s_cydGpsFirstFixMs) {
        s_cydGpsFirstFixMs = now ? now : 1;
        Serial.printf("[gps] FIRST FIX after %lu s, %u satellites\n", (unsigned long)(now / 1000), f.used);
    }
    // Network time stays the preferred source: a synced clock is never
    // overwritten, and a later NTP sync replaces this one. Once a boot, then
    // again only if something left the clock untrusted.
    if (Gnss::fresh(now) && !Gnss::faked() && Gnss::utcEpoch() && !Clock::synced() &&
        (!s_cydGpsClockSet || !Clock::trusted())) {
        if (Clock::setEpoch(Gnss::utcEpoch())) {
            s_cydGpsClockSet = true;
            Serial.println("[clock] set from GPS");
        }
    }
}
#endif

// The runtime log: this boot's minutes, noted every ten minutes. On a board
// that cannot read its battery, the last note before it died is how long
// the charge lasted. RUNTIME on the console lists the last eight boots.
extern volatile bool g_consoleRuntime;   // clock.cpp: RUNTIME
static void runtimeTick(uint32_t now) {
    static uint32_t lastAt = 0;
    static bool first = true;
    if (first || now - lastAt >= 600000UL) {
        first = false;
        lastAt = now;
        Settings::noteRunMinutes(BlackBox::bootNumber(), (uint16_t)(now / 60000UL));
    }
    if (g_consoleRuntime) {
        g_consoleRuntime = false;
        uint16_t b[8], m[8];
        const uint8_t n = Settings::runHistory(b, m, 8);
        Serial.printf("[runtime] this boot %u, up %lu min; newest first:\n", (unsigned)BlackBox::bootNumber(), (unsigned long)(now / 60000UL));
        for (uint8_t i = 0; i < n; i++)
            Serial.printf("[runtime] boot %u ran %uh %02um%s\n", (unsigned)b[i], (unsigned)(m[i] / 60), (unsigned)(m[i] % 60),
                          i == 0 ? " so far (this one)" : "");
    }
}

#if defined(ESP32) && !defined(TWATCH_S3)
// CHARGE MODE: the board keeps running while it charges -- there is no off
// switch that leaves the charger on -- and a running board takes most of
// what a small charger gives (about 200 mA of it). This stops the WiFi and
// Bluetooth radios, the status light and the backlight and drops the CPU to
// 80 MHz, so the charger's current goes into the cell. The screen shows how
// long it has been charging for fifteen seconds; a tap on the dark screen
// shows it again for five, and a tap while it shows wakes the board. The board cannot tell when the cell is
// full, so the time is all there is to go on.
static bool     s_chargeMode = false, s_chargeWasDown = false;
static bool chargeModeOn() { return s_chargeMode; }
// Asked for from the Settings row (or CHARGE on the console) and entered at
// the top of the NEXT loop: entered in the middle of a pass, the rest of
// that pass went on drawing the Settings screen over the charge screen.
volatile bool   g_consoleCharge = false;
static bool     s_chargeWanted = false;
static uint32_t s_chargeAt = 0, s_chargeLitAt = 0, s_chargeLitUntil = 0, s_chargeDrawnAt = 0;

static void chargeBacklight(uint8_t duty) {
    ledcWrite(BL_CH_ORIG, duty);
    ledcWrite(BL_CH_CAP,  duty);
    ledcWrite(BL_CH_AWOK, duty);
}

// The boards that read their cell through a divider (BOARD_BAT_ADC) show its
// voltage under the time, refreshed every second while the screen is lit, so
// the charge can be watched climbing and "full" seen rather than guessed.
// Only the voltage: it is the one thing measured, and on the cable the charge
// current lifts it, so a percentage read off it would run high.
#if defined(BOARD_BAT_ADC)
#define CHARGE_VOLTS 1
#else
#define CHARGE_VOLTS 0
#endif

#if CHARGE_VOLTS
// Just the battery row, so the lit screen can refresh it without clearing
// and redrawing the rest: TERMINAL MODE's four-segment cell at twice the size,
// then the voltage. The segments come from the voltage table, so on the cable
// they read a little high like everything else here; the voltage beside them
// is the measured number. Red under 20%. No charging animation: with no
// charger line, "charging" would be a guess.
static uint32_t s_chargeVoltsAt = 0;
static void chargeDrawVolts(uint32_t now, int w, int h) {
    s_chargeVoltsAt = now;
    const uint16_t mv = boardBatteryMv();
    PANEL.fillRect(0, h / 2 - 10, w, 20, TFT_BLACK);
    PANEL.setTextSize(2);
    if (mv < 2500) {
        PANEL.setTextDatum(MC_DATUM);
        PANEL.setTextColor(Theme::GREEN, TFT_BLACK);
        PANEL.drawString("Battery: none", w / 2, h / 2);
        PANEL.setTextDatum(TL_DATUM);
        return;
    }
    const uint8_t pct = boardBatteryPct(mv);
    const uint16_t c = pct < 20 ? Theme::RED : Theme::GREEN;
    char v[8];
    snprintf(v, sizeof v, "%u.%02uV", (unsigned)(mv / 1000), (unsigned)(mv % 1000 / 10));
    const int cw = 38, ch = 14, nub = 2, gap = 8;
    const int x = (w - (cw + nub + gap + (int)strlen(v) * 12)) / 2, y = h / 2 - ch / 2;
    PANEL.drawRect(x, y, cw, ch, c);                       // the cell, two pixels thick
    PANEL.drawRect(x + 1, y + 1, cw - 2, ch - 2, c);
    PANEL.fillRect(x + cw, y + 4, nub, 6, c);              // its nub
    const int lit = (pct + 24) / 25;                       // 1..4 for anything above 0
    for (int k = 0; k < 4; k++)
        PANEL.fillRect(x + 4 + k * 8, y + 4, 6, 6, k < lit ? c : Theme::blend(TFT_BLACK, TFT_WHITE, 60));
    PANEL.setTextDatum(ML_DATUM);
    PANEL.setTextColor(c, TFT_BLACK);
    PANEL.drawString(v, x + cw + nub + gap, h / 2);
    PANEL.setTextDatum(TL_DATUM);
}
#endif

static void chargeDraw(uint32_t now) {
    s_chargeDrawnAt = now;
    FramePush::busLock();                     // straight to the panel: not while a push is in flight
    const int w = tft.width(), h = tft.height();
    PANEL.fillRect(0, 0, tft.width(), tft.height(), TFT_BLACK);
    const uint32_t mins = (now - s_chargeAt) / 60000UL;
    char line[32];
    PANEL.setTextDatum(MC_DATUM);
#if CHARGE_VOLTS
    const int up = 14, down = 14;             // room for the battery row between
#else
    const int up = 0, down = 0;
#endif
    PANEL.setTextColor(Theme::CYAN, TFT_BLACK);
    PANEL.setTextSize(3);
    PANEL.drawString("CHARGE MODE", w / 2, h / 2 - 50 - up);
    PANEL.setTextColor(TFT_WHITE, TFT_BLACK);
    PANEL.setTextSize(2);
    snprintf(line, sizeof line, "Charging %luh %02lum", (unsigned long)(mins / 60), (unsigned long)(mins % 60));
    PANEL.drawString(line, w / 2, h / 2 - 10 - up);
    PANEL.setTextSize(1);
    PANEL.setTextColor(Theme::blend(TFT_BLACK, TFT_WHITE, 170), TFT_BLACK);
    // Two lines, not one: at size 1 the sentence was 324 px, wider than a
    // portrait 240 px screen (and a landscape 320), and lost "Radios" and
    // "faster." off its ends.
    PANEL.drawString("Radios and screen are off", w / 2, h / 2 + 20 + down);
    PANEL.drawString("so the battery fills faster.", w / 2, h / 2 + 32 + down);
#if CHARGE_VOLTS
    PANEL.drawString("Full is about 4.20V.", w / 2, h / 2 + 46 + down);
#else
    PANEL.drawString("About 4-6 hours from empty.", w / 2, h / 2 + 46 + down);
#endif
    PANEL.setTextColor(Theme::GREEN, TFT_BLACK);
    PANEL.setTextSize(2);
    PANEL.drawString("TAP TO WAKE UP", w / 2, h / 2 + 72 + down);
    PANEL.setTextDatum(TL_DATUM);
#if CHARGE_VOLTS
    chargeDrawVolts(now, w, h);
#endif
    FramePush::busUnlock();
    panelShow();
}

static void enterChargeMode() {
    const uint32_t now = millis();
    s_chargeMode = true;
    s_chargeAt = now;
    s_chargeLitAt = now;
    s_chargeLitUntil = now + 15000;
    s_chargeWasDown = true;   // the tap that chose the row is not the first tap here
    engine.restRadios(true);
    StatusLight::off();
    setCpuFrequencyMhz(80);
    s_cpuMhzApplied = 80;
    chargeBacklight(Settings::brightness() / 2);
    chargeDraw(now);
    Serial.println("[charge] CHARGE MODE on: radios, light and backlight off, CPU 80 MHz");
}

static void exitChargeMode() {
    const uint32_t mins = (millis() - s_chargeAt) / 60000UL;
    s_chargeMode = false;
#if SQW_BOOT_BTN
    s_crownDark = false;
#endif
    engine.wakeRadios();
    applyCpuClock();
    applyBrightness();
    lastTouch = millis();
    FramePush::invalidate();
    enterClear();
    Serial.printf("[charge] CHARGE MODE off after %lu min\n", (unsigned long)mins);
}

static void chargeModeTick(uint32_t now) {
    const TouchPoint tp = pollTouch();
    const bool down = tp.valid;
    const bool lit = (int32_t)(s_chargeLitUntil - now) > 0;
    // A touch panel can drop out for a poll or two in the middle of one tap;
    // a new tap only counts once the finger has been off for 150 ms, so one
    // tap never reads as two and wakes the board by accident.
    static uint32_t upAt = 0;
    if (down != s_chargeWasDown) Serial.printf("[charge] touch %s at %d,%d (lit %d)\n", down ? "down" : "up", tp.x, tp.y, (int)lit);
    if (!down && s_chargeWasDown) upAt = now;
    if (down && !s_chargeWasDown && now - upAt > 150) {
        if (lit && now - s_chargeLitAt > 800) { s_chargeWasDown = true; exitChargeMode(); return; }
        // A tap on the dark screen: the charging time, for five seconds.
        s_chargeLitAt = now;
        s_chargeLitUntil = now + 5000;
        chargeBacklight(Settings::brightness() / 2);
        chargeDraw(now);
    }
    s_chargeWasDown = down;
    // Asked again, not reused: a tap above has just lit the screen, and the
    // answer from the top of this tick put it straight back out.
    const bool litNow = s_chargeLitUntil && (int32_t)(s_chargeLitUntil - now) > 0;
    if (litNow && now - s_chargeDrawnAt > 30000) chargeDraw(now);
#if CHARGE_VOLTS
    else if (litNow && now - s_chargeVoltsAt >= 1000) {
        FramePush::busLock();
        chargeDrawVolts(now, tft.width(), tft.height());
        FramePush::busUnlock();
        panelShow();
    }
#endif
    if (!litNow && s_chargeLitUntil) { chargeBacklight(0); s_chargeLitUntil = 0; Serial.println("[charge] screen dark"); }
    // No light sleep here. It was tried (2026-09-29) and the chip sometimes
    // never woke from it -- the RTC watchdog reset the board after 5 h one
    // time and 20 min the next (black box: WDT, boots 50 and 51). Light
    // sleep with the Bluetooth controller still powered is not dependable
    // on this chip, and the saving was about 25 mA. An idle wait instead.
    delay(40);
}

#if SQW_BOOT_POWEROFF
// ---- POWER OFF, on the boards with a battery ---------------------------------
// The two Freenove S3 boards have a cell on a connector and no power switch,
// so BOOT held for three seconds is the switch: a note on the screen at 1.2 s
// ("keep holding"), then the panel asleep, the backlight, the light, the
// speaker and every radio off, and the chip in deep sleep with only BOOT able
// to wake it. Waking is a fresh boot. "Off" still draws what the charger, the
// LDO and the battery divider draw on their own; small, and not measured yet.
// CHARGE MODE, which the long press starts on the other CYDs, stays on the
// Settings row and the console here. POWER OFF on the console does this too.
volatile bool g_consolePowerOff = false;
// NAPTEST: the same POWER OFF, plus a timer that wakes it 3 s later -- the
// wake path, repeatable from the console without a finger on BOOT.
volatile bool g_consoleNapTest = false;
// The globals above stay on SQW_SPEAKER: clock.cpp's console "POWER OFF"/"NAPTEST"
// commands set them on every speaker board. The deep-sleep itself (ext0, absent
// on the C5) is SQW_BOOT_POWEROFF, so on WS_C5_35 the globals simply go unused.
#if SQW_BOOT_POWEROFF
static uint32_t s_offHeldAt = 0;      // when the long press began, 0 = not held
static void cbdPowerOff() {
    powerDiaryNote(PD_OFF_ASKED, (uint16_t)(g_consolePowerOff ? 1 : 0));
    // The screen first, so the board visibly goes off the instant the hold
    // lands. No serial flush: the native USB flush waits for a host that may
    // never read (the board sat frozen with the picture up, 2026-10-11).
    chargeBacklight(0);
    Sound::quiet();
    StatusLight::off();
    Serial.println("[power] OFF: deep sleep, BOOT wakes it");
    FramePush::asyncWait();
    FramePush::busLock();
    tft.writecommand(0x28);
    tft.writecommand(0x10);
    // The radios down properly, as the T-Watch does before its heal sleep.
    // Not the cure for the wake that hung starting WiFi (that is the restart
    // at the top of setup(), WAKERESTART_MAGIC), but nothing is gained by
    // sleeping with them mid-flight.
    if (!engine.restRadios(true)) { esp_wifi_set_promiscuous(false); esp_wifi_stop(); }
    delay(120);
    // The wake is BOOT going LOW, and BOOT is LOW right now: the hold that
    // asked for this. Sleeping with it still down woke the board at once,
    // a reboot straight into the calibration prompt (2026-10-11). Wait for
    // the release, with the screen already dark, then sleep; ten seconds at
    // the most, in case the button is stuck.
    const uint32_t waitAt = millis();
    for (uint32_t t0 = millis(); digitalRead(0) == LOW && millis() - t0 < 10000; ) delay(10);
    delay(50);
    powerDiaryNote(PD_SLEEPING, (uint16_t)min<uint32_t>(millis() - waitAt, 65535));
    // BOOT's pull-up is the chip's own, and the ordinary GPIO pull-ups are
    // off in deep sleep: the pin floated, drifted low, and woke the board by
    // itself two seconds after it slept (the console log, 2026-10-11). The
    // RTC side of the pad has a pull-up of its own that does stay on, as
    // long as the RTC peripherals are left powered.
    if (g_consoleNapTest) esp_sleep_enable_timer_wakeup(3000000ULL);
    rtc_gpio_pullup_en(GPIO_NUM_0);
    rtc_gpio_pulldown_dis(GPIO_NUM_0);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    Serial.printf("[power] BOOT released; sleeping (ext0 %s)\n",
                  esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0) == ESP_OK ? "armed" : "REFUSED");
    esp_deep_sleep_start();
}
#endif  // SQW_BOOT_POWEROFF
#endif  // SQW_SPEAKER

#if SQW_BOOT_BTN
// BOOT, polled every pass (and every 40 ms in charge mode). Released before
// 1.2 s it is a short press: the screen off, or back on. Held past 1.2 s it
// starts CHARGE MODE, without waiting for the release -- or, on a board with
// a battery, says to keep holding, and at 3 s powers off. In charge mode
// either wakes the board. 30 ms of contact before anything counts.
static void bootButtonTick(uint32_t now) {
    static bool was = false, longDone = false, armed = false;
    static uint32_t downAt = 0;
    const bool down = digitalRead(BOOT_BUTTON_PIN) == LOW;
    // A press that was already down when the firmware started -- the one
    // that woke the board from POWER OFF, still held through the boot -- is
    // not a press. Counted, it was a short press that put the screen into
    // POCKET MODE the moment it came on, or a hold that powered the board
    // straight back off (seen 2026-10-11). Nothing counts until the first
    // release.
    if (!down) armed = true;
    if (!armed) { was = down; return; }
    if (down && !was) { downAt = now; longDone = false; }
    if (down && !longDone && now - downAt >= 1200) {
        longDone = true;
        Serial.println("[button] long press");
#if SQW_BOOT_POWEROFF
        if (s_chargeMode) exitChargeMode();
        else { s_offHeldAt = now ? now : 1; Theme::showToast("POWER OFF", "KEEP HOLDING BOOT", Theme::AMBER, 2200); }
#else
        // WS_C5_35 lands here too: no software power-off, so a long press starts
        // CHARGE MODE like the other CYDs (it has a hardware PWR button).
        if (s_chargeMode) exitChargeMode(); else s_chargeWanted = true;
#endif
    }
#if SQW_BOOT_POWEROFF
    if (s_offHeldAt && down && now - downAt >= 3000) cbdPowerOff();
    if (!down) s_offHeldAt = 0;
#endif
    if (!down && was && !longDone && now - downAt >= 30) {
        Serial.println("[button] short press");
        if (s_chargeMode) exitChargeMode();
        else pocketPress(now);
    }
    was = down;
}
#endif
#endif

// ---- TERMINAL MODE at rest ---------------------------------------------------
// TERMINAL MODE is text and numbers: once nobody has touched it for a few
// seconds it redraws four times a second, and twice after half a minute, with
// the CPU at 80 MHz. The radios lose nothing: the loop's radio work runs every
// 20 ms through the wait (terminalRestWait), as it does at full speed. A
// touch, a key, the ball or a new catch ends the rest at once.
static const uint32_t TERM_REST_AFTER_MS = 3000;
static const uint32_t TERM_SLOWER_AFTER_MS = 30000;
static uint32_t       s_termWokeAt = 0;   // an input ended the last rest

static void terminalRestSet(bool on) {
    if (on == s_termRest) return;
    s_termRest = on;
    applyCpuClock();
    Serial.printf("[term] %s (CPU %u MHz)\n", on ? "resting" : "awake", (unsigned)s_cpuMhzApplied);
}

// The frame budget at rest, in microseconds; 0 while TERMINAL MODE is not
// resting (or not up).
static uint32_t terminalRestBudgetUs(uint32_t now, uint32_t idleMs) {
#if defined(SQUACHSIM)
    (void)now; (void)idleMs;
    return 0;   // the emulator draws in the browser's own frames
#else
    const bool rest = state == AppState::CLEAR && Settings::boringMode() &&
                      idleMs > TERM_REST_AFTER_MS &&
                      now - transitionStart > TERM_REST_AFTER_MS &&
                      now - s_termWokeAt > 1000 &&
                      !Theme::toastUp(now);
    terminalRestSet(rest);
    if (!rest) return 0;
    return idleMs > TERM_SLOWER_AFTER_MS ? 500000UL : 250000UL;
#endif
}

static void terminalRestWait(uint32_t ms) {
    const uint32_t until = millis() + ms;
    const uint32_t seq = engine.latestSeq();
    for (;;) {
        const int32_t left = (int32_t)(until - millis());
        if (left <= 0) return;
        delay(left > 20 ? 20 : (uint32_t)left);
        engine.loop();   // the WiFi queue holds 8 frames; the hop keeps its own clock
        // A catch: draw it now. The clock stays where it is -- in a busy room
        // catches come every second, and the clock is not switched that often.
        if (engine.latestSeq() != seq) return;
        bool input = false;
        int16_t a, b;
        if (sampleTouchRaw(a, b)) input = true;
        if (input) break;
    }
    // A finger, a key or the ball: full speed for it, and no rest again for a
    // second even if the loop never counts it as a touch (a light brush), so
    // the clock is not switched every frame.
    s_termWokeAt = millis();
    terminalRestSet(false);
}


void loop() {
    // Cheap and unconditional: available() is a register read, and this
    // is the only way in for the one serial command the firmware takes.
    Clock::pollSerial();
    runtimeTick(millis());
    Encounters::runTick(millis());      // running time towards the next free roll
#if defined(ESP32) && !defined(TWATCH_S3)
#if SQW_BOOT_BTN
    bootButtonTick(millis());
#endif
    if (g_consoleCharge) { g_consoleCharge = false; if (s_chargeMode) exitChargeMode(); else s_chargeWanted = true; }
#if SQW_BOOT_POWEROFF
    if (g_consolePowerOff) { cbdPowerOff(); }
    powerDiaryTick(millis());
    if (g_consolePowerLog) { g_consolePowerLog = false; powerDiaryPrint(); }
#endif
#if SQW_BOOT_BTN
    // SCREEN on the console: says whether the screen is dark or dimmed and
    // why, and lights it -- for a board on the bench that went dark and
    // nobody is sure which switch did it.
    if (g_consoleScreen) {
        g_consoleScreen = false;
        Serial.printf("[screen] pocket dark %d, dimmed %d, charge mode %d -> lit\n", (int)s_crownDark, (int)s_screenDimmed, (int)s_chargeMode);
        s_crownDark = false;
        if (s_screenDimmed) { s_screenDimmed = false; applyBrightness(); }
        lastTouch = millis();
    }
#endif
    if (s_chargeWanted && !s_chargeMode) { s_chargeWanted = false; enterChargeMode(); }
    if (s_chargeMode) { chargeModeTick(millis()); return; }
#endif
    uint32_t frameStartUs = micros();
    s_loopsSinceSay++;   // the real loop rate, pacing delays included; on the [frame] line
    FrameProf::begin();
    s_pushAccumUs = 0;
    FramePush::newFrame();
    uint32_t now = millis();
    // The breather's end: the toast for whatever it held, on the main screen
    // only (a card or a menu opened meanwhile leaves it for later).
    if (s_breatherUntil && !alertBreathing(now) && state == AppState::CLEAR) {
        s_breatherUntil = 0;
        alertHeldToast();
    }
    Clock::tick(now);   // the note to self, when it is due
#if SQUACH_MESH && defined(BENCH_TOOLS)
    if (g_benchUpdateNow && (state == AppState::CLEAR || state == AppState::DESK)) {
        // Waits for the main screen rather than barging in from wherever the
        // board happens to be -- the same place a person would start from.
        g_benchUpdateNow = false;
        memset(&s_nudge, 0, sizeof s_nudge);
        strncpy(s_nudge.from, "the bench", sizeof s_nudge.from - 1);
        startNudgedUpdate();
    }
    if (g_benchUpdateStop) {
        g_benchUpdateStop = false;
        s_auto.active = false;
        if (OtaWifi::state() != OtaWifi::State::OFF) {
            if (!OtaWifi::end()) { engine.stopUpdateRadio(); enterClear(); }
        }
    }
#endif
    // The bingo card: marks the radio task handed over, the week turning
    // over, and the one flash write that follows a batch of marks.
#if defined(ARDUINO_ARCH_ESP32)
    if (g_benchPrimNow) { g_benchPrimNow = false; runPrimBench(); }
#endif
    Bingo::tick(now);
    Dex::tick(now);
    Regulars::tick(now);
    {
        DetectionType bt = DetectionType::UNKNOWN;
        char sub[40];
        switch (Bingo::takeEvent(bt)) {
            case Bingo::Event::MARKED:
                snprintf(sub, sizeof sub, "%s  (%u of 16)", detectionTypeName(bt),
                         (unsigned)Bingo::markedCount());
                Theme::showToast("SQUARE MARKED", sub, Theme::GREEN, 2200);
                break;
            case Bingo::Event::LINE:
                snprintf(sub, sizeof sub, "%u line%s called", (unsigned)Bingo::linesCalled(),
                         Bingo::linesCalled() == 1 ? "" : "s");
                Theme::showToast("BINGO!", sub, Theme::AMBER, 3000);
                break;
            case Bingo::Event::FULL:
                Theme::showToast("FULL CARD", "Sixteen for sixteen", Theme::AMBER, 4000);
                break;
            case Bingo::Event::NEW_CARD:
                Theme::showToast("NEW BINGO CARD", "A fresh sixteen", Theme::CYAN, 2500);
                break;
            default: break;
        }
    }

    TouchPoint tp = pollTouch();
#if SQW_KEYCURSOR
    // HOME from the keys: the StickS3's SIDE held, the Cardputer's ESC held,
    // or BACK (the T-Deck's Backspace) on a screen with no way back.
    if (s_stickHome) {
        s_stickHome = false;
        // HOME is the main screen. With desk mode on, home is the desk, so
        // HOME from the desk itself goes on to the main screen. Never out of
        // the lock screen: that would walk past the PIN.
        if (state == AppState::LOCKED || state == AppState::BOOT) {}
        else if (state == AppState::DESK || (state == AppState::CLEAR && s_fob)) enterClear();
        else if (state != AppState::CLEAR) goHome();
    }
#endif
    // True only on the exact frame a touch begins/ends -- unlike
    // TOUCH_DEBOUNCE_MS below (a cooldown timer that still re-fires on a
    // long-held finger once the cooldown elapses), these compare this
    // frame's tp.valid against last frame's, so they each fire exactly
    // once per physical press no matter how long it's held.
    bool touchJustDown = tp.valid && !prevTouchValid;
    bool touchJustUp    = !tp.valid && prevTouchValid;

    // The tap that wakes a dimmed screen only wakes it. Without this, feeling
    // for the device in the dark cycles a background or opens a menu on the
    // way, because every screen's own handlers see that first touch as a real
    // press. Swallowed for the whole gesture, not just the frame it lands on,
    // so a wake tap that turns into a drag cannot scroll a list either.
    //
    // lastTouch is still updated here, because that is what actually undims
    // on the next frame -- the touch is being consumed, not ignored. In
    // POCKET MODE it undims nothing: only the button does.
    static bool s_swallowTouch = false;
    if (s_screenDimmed && touchJustDown) {
        s_swallowTouch = true;
        lastTouch = now;
    }
    if (!tp.valid) s_swallowTouch = false;
    if (s_swallowTouch) {
        tp.valid = false;
        touchJustDown = false;
        touchJustUp = false;
    }
    engine.loop();
    Settings::tick(millis());
    if (state != AppState::LOG) uiLogLeave();
#if defined(SENSE_CYD_APP)
    // SENSING on the CYD's own radio, and only while its screen is up: one
    // radio, so the detector lets go of it the way it does for a WiFi update
    // and gets it back the moment the screen goes (BACK, OFF, the gear).
    // The network is the saved one the updates use (SETTINGS > WIFI).
    {
        static bool s_senseNoWifi = false;   // SENSE OPEN NOWIFI: this session only
        if (g_senseConsole && !Security::locked()) {   // SENSE OPEN / CLOSE / OPEN NOWIFI (bench)
            const uint8_t c = g_senseConsole; g_senseConsole = 0;
            if ((c == 1 || c == 3) && state != AppState::SENSING) { s_senseNoWifi = c == 3; enterSensing(); }
            else if (c == 2 && state == AppState::SENSING) enterClear();
#if SENSE_RICH
            else if ((c == 4 || c == 5) && state == AppState::SENSING) uiSensingSwipe(c == 4 ? 1 : -1);
#endif
            else if (c == 6 && state == AppState::SENSING) senseSleep();
            else if (c == 7) senseWake();
            else if (c == 8) enterWifiAdd();   // WIFI ADD (bench)
        }
        // Booted straight into SENSING: give the detector's radio 8 s to settle
        // first. Started at once, the first join came up deaf (no CSI, every
        // ping lost) on the bench, 2026-11-09; opened later it never did.
        const bool want = state == AppState::SENSING && millis() > 8000;
#if SENSE_NO_BLE
        // A boot without Bluetooth that is not (or no longer) in HUMAN
        // SENSING -- one that came up locked, say: Bluetooth back after a minute.
        if (s_senseNoBleBoot && state != AppState::SENSING && !senseCydRunning() && millis() > 60000) {
            Settings::setSensing(false);
            senseRestart("with Bluetooth: not sensing");
        }
#endif
        if (want && !senseCydRunning()) {
#if SENSE_NO_BLE
            // Opening on a boot that has Bluetooth, on a board that needs it
            // gone (#175): remember the screen and restart without it.
            if (!s_senseNoBleBoot && senseNeedsNoBle() && DetectionEngine::bleUp()) {
                Settings::setSensing(true);
                senseRestart("without Bluetooth: HUMAN SENSING needs the heap");
            }
#endif
            // Remembered (NVS), so a board switched off in SENSING boots back
            // into it (the boot screen's exit). Cleared below
            // when the screen is left any way but a power cut.
            if (!Settings::sensing()) Settings::setSensing(true);
            engine.startUpdateRadio();
#if SENSE_ARENA
            if (!s_senseNoBleBoot && !psramFound() && senseArenaUsable()) {
                senseArenaTake();
                engine.sd().release();   // its ~14 KB back for the visit; mounted again after (below)
            }
#endif
            SenseStore::begin();
            char ssid[33] = "", pass[65] = "";
            // Which saved network: there is no scan here (the screen should
            // come up at once), so the one marked USE if it has joined before,
            // else the first that has, else USE. A board carried between two
            // places has both saved, and USE may be the one that is not here.
            const uint8_t nSaved = s_senseNoWifi ? 0 : OtaWifi::savedCount();
            s_senseNoWifi = false;
            if (nSaved) {
                const uint8_t use = OtaWifi::savedUse() < nSaved ? OtaWifi::savedUse() : 0;
                int k = OtaWifi::savedResult(use) == OtaWifi::SavedResult::JOINED ? use : -1;
                for (uint8_t i = 0; i < nSaved && k < 0; i++)
                    if (OtaWifi::savedResult(i) == OtaWifi::SavedResult::JOINED) k = i;
                if (k < 0) k = use;
                strncpy(ssid, OtaWifi::savedSsidAt((uint8_t)k), sizeof ssid - 1);
                OtaWifi::savedPassAt((uint8_t)k, pass, sizeof pass);
            }
            senseCydStart(ssid, pass);
            memset(pass, 0, sizeof pass);
#if SENSE_ARENA
        } else if (!want && (senseCydRunning() || s_senseLeftEarly)) {
            s_senseLeftEarly = false;
#else
        } else if (!want && senseCydRunning()) {
#endif
            if (s_senseDark) senseWake();   // left any other way (a lock, an alert): the screen comes back
            if (Settings::sensing()) Settings::setSensing(false);
            senseCydStop();
            SenseStore::end();
#if SENSE_ARENA
            senseArenaGive();
#endif
#if SENSE_NO_BLE
            // Bluetooth was never started this boot: the detector needs it back.
            if (s_senseNoBleBoot) senseRestart("with Bluetooth");
#endif
            engine.stopUpdateRadio();
#if SENSE_ARENA
            // Looked at once the detector has its buffers back (below).
            if (s_senseArenaVisit) { s_senseArenaVisit = false; s_senseHeapCheckAt = millis() + 5000; }
#endif
            Serial.println("[sense] detector back on");
        }
#if SENSE_ARENA
        // The WiFi join leaves ~1 KB of small lasting allocations (the
        // network library's, there until a restart) wherever the heap had
        // room, and on some visits that is the middle of the one big free
        // block. Measured on the soak board 2026-12-02: 17 KB before a visit,
        // 7-14 KB after, by luck of where they fell; under 8 KB the BLE scan
        // gives up its active mode. Only then is leaving a restart. Five
        // seconds on, so the sniffer and the BLE scan have their buffers back
        // and this is the heap the detector will run on.
        // The SD card, let go for the visit, mounts again first, as at boot:
        // radios, then the card. Measured with it, so a mount that chops the
        // heap counts toward the restart. Not while sensing is open again.
        if (s_senseHeapCheckAt && (int32_t)(millis() - s_senseHeapCheckAt) >= 0 &&
            state != AppState::SENSING && !senseCydRunning()) {
            s_senseHeapCheckAt = 0;
            engine.sd().resume();
            const size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
            Serial.printf("[sense] largest free block %u after the visit\n", (unsigned)big);
            if (big < 10240 && state != AppState::SENSING && !senseCydRunning())
                senseRestart("to put the heap back in one piece");
        }
#endif
        senseCydTick();
        SenseStore::tick(now);
    }
#endif
#if defined(CYD_GPS)
    cydGpsTick(millis());
#endif
    // The heap at the first pass of loop(), for DIAGNOSTICS' BOOT line.
    static uint32_t s_loopHeapFree = 0, s_loopHeapLargest = 0;
    if (!s_loopHeapFree) {
        s_loopHeapFree    = ESP.getFreeHeap();
        s_loopHeapLargest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
        Serial.printf("[boot] heap at the first loop: %lu free, %lu largest\n",
                      (unsigned long)s_loopHeapFree, (unsigned long)s_loopHeapLargest);
    }
    crashCrumbTick(now, engine.lifetimeTotal(), (uint8_t)state);
    // Confirms a probationary image once it has run long enough, and drives a
    // Bluetooth update's flash work -- the BLE callbacks only hand it jobs.
    OtaCore::tick(now);
    OtaBle::tick(now);
    OtaWifi::tick(now);
    if (state == AppState::CLEAR) {
        const char* sub = nullptr;
        bool good = false;
        if (const char* head = OtaCore::takeBootNote(&sub, &good))
            Theme::showToast(head, sub, good ? Theme::CYAN : Theme::AMBER);
    }
#if SQUACH_MESH
    MeshProbe::tick(now);
    Mesh::tick(now);
    MeshTalk::tick(now);
    {
        char who[13];
        if (MeshTalk::takeRead(who, sizeof who)) {
            static char sub[40];
            snprintf(sub, sizeof sub, "%s opened your message", who);
            Theme::showToast("READ", sub, Theme::GREEN, 3000);   // a solid three seconds: it is the whole reply
            // And from the messenger himself, when he is on screen to say it.
            static char line[32];
            snprintf(line, sizeof line, "%s read it.", who);
            if (state == AppState::CLEAR) Squachy::announce(line);
        }
    }
    {
        MeshTalk::HeadsUpIn hu;
        if (MeshTalk::takeHeadsUp(hu)) {
            // Said nothing about a device this board has on its own list:
            // its owner has had the card already.
            bool mine = false;
            for (uint8_t i = 0; !mine && i < engine.logCount(); i++) {
                const Detection* d = engine.logAt(i);
                mine = d && d->active && memcmp(d->mac + 3, hu.tail, 3) == 0;
            }
            const char* what = detectionTypeName((DetectionType)hu.type);
            if (mine) Serial.printf("[headsup] %s's %s is already on this board\n", hu.from, what);
            else {
                static char sub[40];
                snprintf(sub, sizeof sub, "%s near %s", what, hu.from);
                Theme::showToast("HEADS-UP", sub, Theme::AMBER, 8000);
                Serial.printf("[headsup] shown: %s\n", sub);
                static char line[40];
                snprintf(line, sizeof line, "%s says: %s!", hu.from, what);
                if (state == AppState::CLEAR) Squachy::announce(line);
                Sound::play(Sound::Id::HEADS_UP);
            }
        }
    }
    {
        MeshTalk::NudgeIn n;
        if (MeshTalk::takeNudge(n)) {
            uint8_t mine[3] = { 0, 0, 0 };
            MeshMsg::parseVersion(OtaCore::runningVersion(), mine);
            if (!Settings::remoteUpdate())            Serial.println("[nudge] ignored: REMOTE UPDATE is off");
            else if (Security::locked())              Serial.println("[nudge] ignored: locked");
            else if (!MeshMsg::versionNewer(n.ver, mine)) Serial.println("[nudge] ignored: not newer than this build");
            else { s_nudge = n; s_nudgePending = true; }
        }
        if (s_nudgePending && (int32_t)(now - s_nudge.at) > (int32_t)NUDGE_HOLD_MS) s_nudgePending = false;
        if (s_nudgePending && state == AppState::CLEAR && !Security::locked()) {
            s_nudgePending = false;
            enterNudge();
        }
        MeshTalk::UpdatedIn u;
        if (MeshTalk::takeUpdated(u) && state == AppState::SQUAD_UPDATE) uiSquadUpdateReported(u.from);
        // Somebody offered us their squad. Asked from the main screen only,
        // and never while locked; the offer stays on the air a minute.
        if (MeshTalk::inviteState() == MeshTalk::InviteState::ASKED && state == AppState::CLEAR &&
            !Security::locked()) enterInvite();
    }
    // Beside the radio, not inside the draw: an emote arriving while any other
    // screen is up -- or while boring mode has turned Squachy off -- still has
    // to be taken off the queue and acted on when CLEAR comes back.
    uiClearEmoteTick(now);
#endif

    // The padlock, left of the rotate icon while a PIN is set, on the screens
    // that draw the corner icons. Ahead of the rotate handler, whose oversized
    // target overlaps it, and it takes the whole gesture -- the same swallow a
    // wake tap gets -- so nothing underneath sees the finger.
    if (touchJustDown && Security::enabled() && !Security::locked() &&
        (state == AppState::CLEAR || state == AppState::LOG || state == AppState::SETTINGS ||
         state == AppState::OUTFIT || state == AppState::RAWSCAN || state == AppState::DETECTION_FILTER ||
         state == AppState::IGNORE_LIST || state == AppState::POWER_SAVER || state == AppState::SECURITY ||
         state == AppState::STATUS_LIGHT ||
         state == AppState::DIARY || state == AppState::HUNT || state == AppState::DIAGNOSTICS ||
         state == AppState::CRYPTID_GUIDE ||
         state == AppState::DESK) &&
        Theme::lockButtonHit(tp.x, tp.y, tft.width())) {
        lastTouch = now;
        if (onRawScanScreen()) engine.stopRawScan();
        Security::lock();
        enterLocked();
        s_swallowTouch = true;
        tp.valid = false;
        touchJustDown = false;
        touchJustUp = false;
    }

    // Rotate button lives in the title bar's top-right corner, shown on
    // the CLEAR, LOG, SETTINGS and OUTFIT screens (drawTitleBar always
    // draws it on the two boards that have one — gating the hit-test
    // to these keeps it inert wherever there's no title bar drawn at
    // all, i.e. BOOT/ALERT). Not built at all on AWOK: confirmed on
    // real hardware that board's case only holds the panel in one
    // orientation (portrait), so rotation was pure unused complexity
    // there — see Theme::setRotateIconVisible(false) in setup(), which
    // also hides the icon itself, not just this handler. When
    // Settings::rotationLocked() is on, the icon is not drawn either (see
    // drawTitleBar) and this handler is skipped — so there is no control
    // on screen that looks live and does nothing.
    // Neither corner button answers a finger that is carrying Squachy: dragged
    // into a corner, he used to open Settings or rotate the screen mid-carry,
    // and the release that would have dropped him never came.
#if defined(ESP32) && !defined(SQW_S3) && !defined(CROWPANEL7) && !defined(TAB5)   // hardware only: the emulators build this too
    // ADC: every input-only analog pin the CYDs leave free, in millivolts,
    // averaged over 16 reads. A battery divider shows up as about half the
    // cell's voltage, and moves when the cell is unplugged.
#if SQUACH_MESH
    if (g_consoleHeadsUp) {
        const uint8_t ty = g_consoleHeadsUp;
        g_consoleHeadsUp = 0;
        // A new made-up address each time, or the ten-minute rule eats the second.
        static uint8_t n = 0;
        const uint8_t mac[6] = { 0x02, 0x00, 0x00, 0xBE, 0xEF, n++ };
        MeshTalk::noteCatch(ty, -55, mac, millis());
        Serial.printf("[headsup] bench: type %u (%s) -- messages %s, transmit %s, heads-up %s\n", (unsigned)ty,
                      MeshTalk::headsUpType(ty) ? "travels" : "does not travel",
                      MeshTalk::ready() ? "ready" : "NOT READY", Settings::meshTransmit() ? "on" : "OFF",
                      Settings::meshHeadsUp() ? "on" : "OFF");
    }
#endif
    if (g_consoleClippy) {
        g_consoleClippy = false;
        Squachy::unlockClippy("It looks like you're having trouble typing.");
        Serial.println("[pet] C1iPPY unlocked and put on");
    }
    if (g_consoleJail) {
        g_consoleJail = false;
        Pet::arrest(millis());
        Serial.println("[jail] arrested: ten minutes");
    }
    if (g_consoleFree) {
        g_consoleFree = false;
        Squachy::jailFree();
        Serial.println("[jail] time served");
    }
    if (g_consoleBall) { g_consoleBall = false; Squachy::unlockBall(); Serial.println("[pet] ball and chain unlocked"); }
    if (g_consolePet)  { g_consolePet = false; Squachy::cyclePet(); Serial.printf("[pet] now %s\n", Squachy::petName()); }
    if (g_consoleMeaty) {
        g_consoleMeaty = false;
        const bool had = Squachy::meatyUnlocked();
        Squachy::unlockMeaty("Who's there? Oh. It's you. I'm comin' out.");
        Serial.println(had ? "[pet] M3@ty was already here (PET to choose him)" : "[pet] M3@ty unlocked");
    }
    if (g_consoleToaster) {
        g_consoleToaster = false;
        Squachy::unlockToaster("Reporting for duty. I'm not scared.");
        Serial.println("[pet] T0@$TY unlocked and put on");
    }
    if (g_consoleLegend) {
        g_consoleLegend = false;
        Squachy::previewLegend(!Squachy::legendPreview());
        Serial.printf("[legend] preview %s\n", Squachy::legendPreview() ? "ON" : "off");
    }
    if (g_consoleAura) {
        g_consoleAura = false;
        Settings::toggleAura();
        Serial.printf("[aura] %s\n", Settings::auraShown() ? "LIT" : "OUT");
    }
    if (g_consoleOutfitSet) {
        g_consoleOutfitSet = false;
        Squachy::wearForBench(g_consoleOutfit);
        Serial.printf("[outfit] bench %d until the next boot\n", (int)g_consoleOutfit);
    }
    if (g_consoleXyzzy) {
        g_consoleXyzzy = false;
        Theme::summonXyzzy();
        Serial.println("[xyzzy] the terminal types it now (TERMINAL background only)");
    }
    if (g_consoleAdc) {
        g_consoleAdc = false;
        const uint8_t pins[] = { 34, 35, 36, 39 };
        char line[96]; int n = snprintf(line, sizeof line, "[adc]");
        for (uint8_t p : pins) {
            uint32_t mv = 0;
            for (int k = 0; k < 16; k++) mv += analogReadMilliVolts(p);
            n += snprintf(line + n, sizeof line - n, "  GPIO%u %lu mV", p, (unsigned long)(mv / 16));
        }
        Serial.println(line);
    }
    // PINS: the digital level of every pin a button could be on, for finding
    // one by pressing it. GPIO22 is the only spare the CYDs never configure,
    // so it gets a pull-up here; the rest are read as they stand.
    if (g_consolePins) {
        g_consolePins = false;
        static bool once = false;
        if (!once) { once = true; pinMode(22, INPUT_PULLUP); }
        const uint8_t pins[] = { 0, 22, 5, 18, 19, 23, 26, 35, 36, 39 };
        char line[120]; int n = snprintf(line, sizeof line, "[pins]");
        for (uint8_t p : pins) n += snprintf(line + n, sizeof line - n, " %u=%d", p, digitalRead(p));
        Serial.println(line);
    }
    // I2C: what answers on the touch bus. A power chip with a button and a
    // fuel gauge (an IP5306 at 0x75, say) would show up beside the touch chip.
    if (g_consoleI2c) {
        g_consoleI2c = false;
        char line[160]; int n = snprintf(line, sizeof line, "[i2c]");
        for (uint8_t a = 8; a < 120; a++) {
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0 && n < (int)sizeof line - 8) n += snprintf(line + n, sizeof line - n, " 0x%02X", a);
        }
        Serial.println(line);
    }
#endif
    if (g_consoleInvert) {
        g_consoleInvert = false;
        Settings::toggleInvert();
        tft.invertDisplay(PANEL_NEEDS_INVERSION != Settings::inverted());
        Serial.printf("[console] invert setting %s (panel baseline %s)\n", Settings::inverted() ? "ON" : "OFF",
                      PANEL_NEEDS_INVERSION ? "inverted" : "normal");
    }
    // WATCHTEST: put the newest device in the log on the watch list and count
    // this as its first hit, so the LOCKED ON screen comes up at the next
    // home-screen tick and then fills in from its real signal. Live Bluetooth
    // first, then live WiFi, then anything the black box brought back. It is a
    // real watch: REMOVE FROM WATCH LIST ends it.
    if (g_consoleWatchTest) {
        g_consoleWatchTest = false;
        const Detection* pick = nullptr;
        for (uint8_t pass = 0; pass < 3 && !pick; pass++)
            for (uint8_t i = 0; i < engine.logCount() && !pick; i++) {
                const Detection* d = engine.logAt(i);
                if (!d) continue;
                const bool ble = d->channel == 0;
                if (pass == 2 || (!d->restored && (pass == 0) == ble)) pick = d;
            }
        if (!pick) {
            Serial.println("[watch] test: the log is empty; wait for a detection");
        } else {
            const bool ble = pick->channel == 0;
            const char* label = pick->name[0] ? pick->name : detectionTypeName(pick->type);
            if (ble) engine.watchBle(pick->mac, label);
            else     engine.watchWifi(pick->mac, label);
            engine.forceWatchHit(pick->rssi);
            Serial.printf("[watch] test: watching %s (%s over %s, %d dBm%s); the alert shows on the home screen\n",
                          engine.watchLabel(), detectionTypeName(pick->type), ble ? "Bluetooth" : "WiFi",
                          (int)pick->rssi, pick->restored ? ", from before this boot" : "");
        }
    }
#if defined(SQW_SMALL) || defined(SQW_FIXED_LANDSCAPE)
    g_consoleRotate = false;
    if (false && (tp.valid && !Settings::rotationLocked() && !Squachy::isHeld() &&
#else
    if (g_consoleRotate || (tp.valid && !Settings::rotationLocked() && !Squachy::isHeld() &&
#endif
        (state == AppState::CLEAR || state == AppState::LOG ||
                      state == AppState::SETTINGS || state == AppState::OUTFIT ||
                      state == AppState::RAWSCAN || state == AppState::DETECTION_FILTER ||
                      state == AppState::IGNORE_LIST || state == AppState::DESK ||
                      state == AppState::CRYPTID_GUIDE) &&
        Theme::rotateButtonHit(tp.x, tp.y, tft.width()) &&
        (now - lastTouch) > TOUCH_DEBOUNCE_MS)) {
        if (g_consoleRotate) { g_consoleRotate = false; Serial.printf("[console] rotation -> %u\n", (unsigned)((screenRotation + 1) % 4)); }
        lastTouch = now;
        Squachy::trigger(Squachy::Event::ROTATED);
        screenRotation = (screenRotation + 1) % 4;
        Settings::saveRotation(screenRotation);
        FramePush::asyncWait();
        FramePush::busLock();
        tft.setRotation(screenRotation);
        FramePush::busUnlock();
        FramePush::invalidate();   // the panel was re-initialised; send every row next
        // The MX/MY/MV bits applyColorOrder() writes are rotation-
        // dependent, so it has to be reissued alongside every
        // setRotation() call, not just at boot.
        applyColorOrder();
        // Landscape and portrait need differently-*shaped* buffers, but
        // not differently-*sized* ones -- a rectangular panel has the
        // same total pixel count either way (320x240 and 240x320 are
        // both 76800 px), so the buffer allocated once at boot already
        // fits every orientation. resizeInPlace() (see ResizableSprite
        // above) just re-points the sprite's own width/height/stride
        // bookkeeping at the new shape; it never frees or reallocates.
        //
        // This replaces an earlier delete+recreate-every-rotate
        // approach that looked safe (retried 3x with delays between
        // attempts) but confirmed-failed on real hardware despite 123KB
        // of TOTAL free heap -- the largest contiguous block was only
        // 73.7KB against a 76.8KB need, pure fragmentation from
        // WiFi/BLE churn, not a shortage retries could out-wait (delay()
        // doesn't make the ESP32 heap allocator compact anything). Since
        // resizeInPlace() never frees the buffer, that failure mode is
        // now structurally impossible after the first successful boot
        // allocation -- there's no more free/realloc cycle left to lose
        // the fragmentation gamble against.
        if (frame.created()) {
            frame.resizeInPlace(tft.width(), tft.height());
        } else if (frameBufferOk) {
            // Never got its one-time boot-time allocation in the first
            // place (see setup()) -- same permanent fallback a failed
            // rotate used to trigger, since there's no buffer to resize.
            Serial.println("[rotate] frame buffer was never allocated -- falling back to unbuffered rendering");
            frameBufferOk = false;
            canvas = &tft;
        }
        transitionStart = now;
    }

    // Settings button lives in the title bar's top-left corner, shown
    // on the same screens as the rotate button. Tapping it while
    // already on the SETTINGS screen backs out to CLEAR instead of
    // re-entering itself — same toggle-off feel as the LOG button. From
    // OUTFIT or DETECTION_FILTER (only reachable from SETTINGS' own
    // rows) it backs out to SETTINGS instead of CLEAR, matching where
    // it was entered from — this is the only way back out of either
    // screen, since OUTFIT's own taps are all claimed by the arrows and
    // DETECTION_FILTER's are all claimed by row toggles.
    if (tp.valid && !Squachy::isHeld() &&
        (state == AppState::CLEAR || state == AppState::LOG ||
                      state == AppState::SETTINGS || state == AppState::OUTFIT ||
                      state == AppState::RAWSCAN || state == AppState::DETECTION_FILTER ||
                      state == AppState::IGNORE_LIST || state == AppState::POWER_SAVER ||
                      state == AppState::SECURITY || state == AppState::STATUS_LIGHT ||
                      state == AppState::DESK || state == AppState::SENSING ||
                      state == AppState::CRYPTID_GUIDE) &&
        Theme::settingsButtonHit(tp.x, tp.y) &&
        // ...but not where the watch/hunt pill is sitting. The gear's tap box
        // is 55x50, much larger than its 28px glyph, so it reaches into the
        // title bar's middle where the pill lives. The pill is only ever drawn
        // while a target is set, so this gives up nothing the rest of the time.
        !(state == AppState::CLEAR && uiClearWatchPillHit(tp.x, tp.y)) &&
        // ...nor on TERMINAL MODE's windows, whose TIME heading sits inside
        // that box: off the glyph itself (and a few px round it), a touch on
        // a window is the window's.
        !(state == AppState::CLEAR && Settings::boringMode() && uiTerminalWindowAt(tp.x, tp.y) &&
          (tp.x >= Theme::TITLE_ICON_W + 4 || tp.y >= Theme::TITLE_ICON_BAND_H + 4)) &&
        (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
        lastTouch = now;
        if (state == AppState::STATUS_LIGHT) {
            // Back to the APPEARANCE page it was opened from, not the top.
            enterSettings();
            uiSettingsOpenAppearance(true);
        }
        else if (state == AppState::OUTFIT || state == AppState::DETECTION_FILTER ||
            state == AppState::IGNORE_LIST || state == AppState::POWER_SAVER ||
            state == AppState::SECURITY || state == AppState::SENSING ||
            state == AppState::CRYPTID_GUIDE) enterSettings();
        else if (state == AppState::SETTINGS) {
            // The gear on a sub-page goes back up a level, the way it does
            // from every other screen Settings opens.
            if (uiSettingsCurrentPage() != SettingsPage::MAIN) uiSettingsOpenPage(uiSettingsParentPage());
            else                                               enterClear();
        }
        else {
            // Leaving RAWSCAN via the settings icon, same as BACK does
            // -- otherwise the raw scan (and the continuous detection
            // scan it's pausing) would just sit there indefinitely
            // while the user is off in Settings.
            if (onRawScanScreen()) engine.stopRawScan();
            // From the desk, Settings' BACK comes back to the desk, the way
            // the alert card's does. The gear drew on the desk from the day
            // desk mode shipped and this is the first time it did anything.
            if (state == AppState::DESK) s_backToDesk = true;
            // The main list, as from every other screen. The desk's own page
            // is the gear at the bottom left of the desk.
            enterSettings();
        }
    }

    // Long-press the middle of the title bar (between the settings and
    // BOTTOM centre now, not the title bar -- the bar is gone. A 1.5 second
    // hold on the middle of the button bar on CLEAR/LOG recalibrates touch.
    //
    // It lands on the LOG button, which is deliberate rather than awkward:
    // the DESK button beside it already carries a four second hold for the
    // outfit unlock, so this follows a gesture the same bar already has
    // instead of inventing one. LOG had no hold of its own.
    //
    // Still no confirmation panel. This is the way back when touch is
    // already too far out to hit a button, which is exactly when a CONFIRM
    // button would be the thing standing between you and a working screen.
    //
    // Honest trade against what it replaces: the old target was a 220x20
    // strip and this is a 96x20 button, so the escape hatch is less than
    // half the size. It is also one somebody might actually find.
    static uint32_t calHoldStart = 0;
    const int calW = tft.width(), calH = tft.height();
    bool overBottomMid = tp.valid && tp.x >= calW / 3 && tp.x < (calW * 2) / 3
                         && tp.y >= calH - 34;
    if ((state == AppState::CLEAR || state == AppState::LOG) && overBottomMid) {
        if (calHoldStart == 0) calHoldStart = now;
        else if (now - calHoldStart > 1500) {
            calHoldStart = 0;
            lastTouch = now;
            // Swallow the rest of this gesture, or the finger coming off the
            // LOG button opens the log the moment calibration finishes. Same
            // whole-gesture swallow the dim-wake tap uses above.
            s_swallowTouch = true;
            runTouchCalibration();
            enterClear();
        }
    } else {
        calHoldStart = 0;
    }

    FrameProf::lap(FrameProf::PRE);
    switch (state) {
        case AppState::BOOT: {
            uiBootTick(*canvas, now);
            if (crashCardWanted()) drawCrashCard(*canvas);
            bool leave = uiBootDone(bootStart, crashCardWanted() ? 9000 : 3000);
            if (leave) {
                // First-ever boot only -- goes straight into the normal
                // onboarding overlay once this screen's own DONE button
                // reaches enterClear(), same as it always did before
                // this existed.
                if (!Settings::colorChecked())    enterColorCheck(false);
                // Something newer is out: the window says so before the
                // board gets on with its day. Not over the first-boot
                // walkthrough, which has a screen of its own to finish.
                else if (OtaCore::availableVersion()[0] && !Security::locked()) enterSysProps();
#if defined(SENSE_CYD_APP)
                // Switched off with HUMAN SENSING up: straight back to it.
                else if (Settings::sensing() && !Security::locked()) enterSensing();
#endif
                else if (Settings::deskWanted())  enterDesk();   // switched off on the desk: back to it
                else                              enterClear();
            }
            break;
        }
        case AppState::BINGO: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiBingoTick(t, now, engine, advance); });
            if (touchJustDown) {
                lastTouch = now;
                // OK leaves for the main screen or the desk, not back into
                // the settings menu: somebody who opened the card to look at
                // it wants the board back, not another list.
                if (uiBingoHitTest(*canvas, tp.x, tp.y, tft.width(), tft.height()) == BingoTap::BACK)
                    goHome();
            }
            break;
        }
        case AppState::CRYPTID_GUIDE: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiCryptidGuideDraw(t, now); });
            if (touchJustDown && now - lastTouch > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                switch (Theme::hitTestButtonBar(tp.x, tp.y, tft.width(), tft.height())) {
                    case ButtonId::SCAN:
                        enterSettings();
                        break;
                    case ButtonId::CLR:
                        if (Squachy::mothmanUnlocked() && !Squachy::jailed()) {
                            Squachy::equipMothman();
                            goHome();
                        }
                        break;
                    default: break;
                }
            }
            break;
        }
        case AppState::DEX: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiDexTick(t, now, engine, advance); });
            if (touchJustDown) {
                lastTouch = now;
                if (uiDexHitTest(*canvas, tp.x, tp.y, tft.width(), tft.height()) == DexTap::BACK)
                    goHome();
            }
            break;
        }
        case AppState::SYS_PROPS: {
            // A detection still takes the screen. The window can open on a
            // board nobody is watching -- a squad member's hello brings the
            // news -- and it has no timeout, so without this it held every
            // alert back until somebody happened to tap it.
            {
                const Detection* latest = freshCatch(now);
                if (latest &&
                    latest->conf >= Settings::minConfidence() && !IgnoreList::silenced(latest->mac) &&
                    alertMayInterrupt(*latest)) {
                    uiAlertSetRedacted(false);
                    enterAlert(*latest);
                    s_backToDesk = Settings::deskWanted();   // dismissed, back where the window was over
                    break;
                }
                if (engine.watchHitPending()) { enterWatchAlert(); break; }
            }
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiSysPropsTick(t, now, engine, advance); });
            if (touchJustDown) {
                switch (uiSysPropsTouch(*canvas, tp.x, tp.y)) {
                    case SysPropsHit::UPDATE_NOW:
                        // The same start the UPDATE screen's own WiFi button
                        // makes: the radio changes hands and the update screen
                        // carries it from there.
                        enterUpdate();
                        engine.startUpdateRadio();
                        if (!OtaWifi::begin()) {
                            engine.stopUpdateRadio();
                            Theme::showToast("CAN'T START UPDATE", updateRefusedWhy(), Theme::AMBER);
                        }
                        break;
                    case SysPropsHit::CLOSE: goHome(); break;
                    case SysPropsHit::NONE:  break;
                }
                lastTouch = now;
            }
            break;
        }
        case AppState::CLEAR: {
            // A newer release heard of AFTER the intro: the window, now. The
            // intro only opens it for news that is already known when the
            // intro ends, and on a board whose boot check could not reach the
            // site the news comes later, in a squad member's hello -- which on
            // the bench landed a few seconds either side of that moment, so
            // the window came up on one boot and not the next. Once per
            // version: takeAvailableNotice() answers once, and a newer version
            // arms it again. Not over a visit's banter any more either: being
            // painted over by it is why this is a window at all.
            if (now - transitionStart > 1500 && OtaCore::takeAvailableNotice()) {
                enterSysProps();
                break;
            }
            if (now - transitionStart > 7000 && !Squachy::visiting()) {
                // Once a day, a hello with the date in it; on the days that
                // count, how long it has been.
                const char* dl = Squachy::takeDayLine();
                if (dl) Squachy::announce(dl);
            }
            // And the first-of-its-kind line, straight after the card.
            if (s_firstLine[0] && now - transitionStart > 1200) {
                Squachy::announce(s_firstLine);
                s_firstLine[0] = '\0';
            }
            // Checked before drawing so the celebration takes over on the
            // same frame it becomes due, rather than after one frame of
            // CLEAR flashing up behind it.
            if (maybeEnterOutfitUnlock()) break;
            uiClearTick(*canvas, now, engine, true, s_scanPickerOpen);
            FrameProf::lap(FrameProf::CHROME);
            // Toasts on the main screen too. They were only drawn on LOG and
            // NEARBY, so SNOOZED and READ, both raised on the way here or while
            // here, went unseen.
            Theme::drawToast(*canvas, now);
            // The clock is set and no zone was ever picked: the card, over
            // everything, until THIS IS RIGHT. A tap on it is the card's; a
            // tap beside it is the main screen's, so he can still be poked.
            if (uiZoneCardWanted()) {
                uiZoneCardDraw(*canvas, now);
                if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    const ZoneHit zh = uiZoneCardHit(tp.x, tp.y, tft.width(), tft.height());
                    if (zh != ZoneHit::NONE) {
                        lastTouch = now;
                        if      (zh == ZoneHit::PREV) Settings::stepTimeZone(-1);
                        else if (zh == ZoneHit::NEXT) Settings::stepTimeZone(1);
                        else if (zh == ZoneHit::OK)   Settings::markTimeZoneChosen();
                        break;
                    }
                }
            } else if (December::cardWanted(now)) {
                // December's first day on: HOLIDAY MODE, KEEP IT or TURN OFF,
                // once a year (december.h). Taps beside it are the screen's.
                December::cardDraw(*canvas, now);
                if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    const December::CardHit dh = December::cardHit(tp.x, tp.y, tft.width(), tft.height());
                    if (dh != December::CardHit::NONE) {
                        lastTouch = now;
                        if (dh != December::CardHit::CARD) December::cardAnswer(dh == December::CardHit::KEEP);
                        break;
                    }
                }
            }
            // Check for new detection — gated by the settings-menu
            // confidence filter (LOW_CONF/default = no filtering, every
            // match still interrupts with the ALERT screen).
            // A watched target coming back takes priority over a
            // routine signature-match alert -- it's not filtered by
            // the confidence setting either, since it isn't a
            // signature guess at all, it's the exact thing the user
            // explicitly asked to be told about.
            //
            // Neither one interrupts the first-boot walkthrough: a real
            // detection popping the full-screen ALERT (or watch-alert)
            // mid-explanation would cut Squachy off before he's done
            // introducing everything. The detection itself still gets
            // logged/counted as normal either way (that already
            // happened before this check runs) -- this only decides
            // whether it pops up over the tutorial. watchHitPending()
            // is deliberately NOT called in that branch since it's
            // consumed on read; leaving it untouched means it stays
            // pending and still fires for real once onboarding ends.
            // Taken (and so consumed) before the chain: a catch that lands
            // during the walkthrough, or alongside a watch hit, is not held
            // back to pop up a moment later.
            const Detection* latest = freshCatch(now);
            if (Squachy::onboardingActive()
#if SQUACH_MESH
                || MeshTutor::active()     // same courtesy for the messages tutorial
#endif
               ) {
                // deliberately no-op
            } else if (engine.watchHitPending()) {
                enterWatchAlert();
            } else {
                if (latest &&
                    // This sighting's grade, not the type's -- which is what
                    // finally makes ALERT FILTER mean something. Set it to
                    // High and an ESP32 probe request matching a
                    // module-vendor OUI stays in the log without taking over
                    // the screen.
                    latest->conf >= Settings::minConfidence() &&
                    // Your own AirTag and your own doorbell are true
                    // positives every single time, and a detector that
                    // shouts about them constantly is one you stop reading.
                    // Only the ALERT is suppressed -- the detection is
                    // still counted and still written to the LOG above, so
                    // the device stays visible and un-ignorable.
                    !IgnoreList::silenced(latest->mac) &&
                    alertMayInterrupt(*latest)) {
                    uiAlertSetRedacted(false);
                    enterAlert(*latest);
                }
            }
            // First-boot walkthrough: tapping its bubble advances (or
            // ends) it. Checked before everything else below so it eats
            // the tap on a hit — but it only ever hits its own bubble,
            // never Squachy himself or the button bar, so pet-tap,
            // background-cycling and the buttons all keep working
            // normally throughout the walkthrough, same as any other
            // time on this screen. Both this and the pet-tap check are
            // skipped outright in "boring mode": uiClearTick() never
            // draws him there, so hitTest() would otherwise still be
            // checking against wherever he last stood before the mode
            // was turned on — a tap on empty background shouldn't pet
            // a mascot that isn't there.
            // Summoning the werewolf earns the WOLF PELT costume. Read
            // here rather than inside theme.cpp so the background
            // renderer stays unaware of the outfit system.
            if (Theme::consumeWerewolfSummon()) Squachy::unlockWolfPelt();
            if (Theme::consumeToasterCatch())   Squachy::unlockChromeWing();
            if (Theme::consumeToasterPetCatch()) Squachy::unlockToaster("You came for me? I knew you would. I wasn't scared.");
            if (Theme::consumeIglooKnock())     Squachy::unlockMeaty("Who's there? Oh. It's you. I'm comin' out.");
            if (Theme::consumeEyeCatch())       Squachy::unlockVoidEye();
            if (Theme::consumeLodgeKnock())     Squachy::unlockParka();
            if (Theme::consumeOwlReek())        Squachy::unlockShambler();
            if (Theme::consumeRedGlyph())       Squachy::unlockTh3();
            Theme::setOwlAsks(!Squachy::shamblerUnlocked());   // answered: he moves on
            Theme::setRedGlyph(!Squachy::th3Unlocked());       // and the rain stops sending it
            if (Theme::consumeSharkCatch())     Squachy::unlockShark();
            if (const uint8_t said = Theme::consumeXyzzy()) Squachy::magicWord(said);
    if (Theme::consumePetUnlock())      Squachy::unlockPet();

            bool boring = Settings::boringMode();
            ButtonId barBtn = tp.valid ? Theme::hitTestButtonBar(tp.x, tp.y, tft.width(), tft.height()) : ButtonId::NONE;

            // Left/right 10% slivers of the screen (excluding the button
            // bar row itself, so its own leftmost/rightmost buttons still
            // win there) cycle the background one step. Edge-triggered on
            // touchJustDown rather than the TOUCH_DEBOUNCE_MS cooldown
            // below, so a held finger fires exactly once no matter how
            // long it stays down. This frees up tapping Squachy himself
            // for the gesture classifier instead of also nudging the
            // background, so he can be poked without changing the scene.
            const int edgeZoneW = tft.width() / 10;
            bool inEdgeZone = tp.valid && barBtn == ButtonId::NONE &&
                               (tp.x < edgeZoneW || tp.x >= tft.width() - edgeZoneW);

            // Squachy gesture state, tracked across frames from the
            // moment a touch lands on him until it releases. A quick tap
            // (released before SQ_HOLD_MS with negligible movement) reads
            // as PETTED -- the only one of the three that counts toward
            // the persisted pet-count/milestones. A stationary press held
            // past SQ_HOLD_MS reads as HELD. Movement past SQ_MOVE_PX
            // reads as PETTING (a drag/stroke) and keeps firing, throttled
            // internally by squachy.cpp, for as long as the stroke
            // continues.
            static bool     sqActive = false;
            static bool     sqHeld = false;
            static bool     sqPetting = false;
            static uint32_t sqStartMs = 0;
            static int      sqStartX = 0, sqStartY = 0;
            static int32_t  sqLastDx = 0;   // the stroke's reach so far, for the flick
            constexpr uint32_t SQ_HOLD_MS = 600;
            constexpr int32_t  SQ_MOVE_PX = 12;
            constexpr int32_t  SQ_MOVE_PX_SQ = SQ_MOVE_PX * SQ_MOVE_PX;

            // Hidden outfit-unlock gesture: hold the third button -- DESK
            // now, CLR when this was written -- (not tap it) for
            // CLR_UNLOCK_HOLD_MS. Same tracked-across-frames shape as
            // Squachy's own HELD/PETTED just below -- a touch that
            // starts on CLR is armed for that touch's whole lifetime,
            // so it can't also fire the normal "clear log" tap action
            // once the hold succeeds; released early, it still clears
            // the log exactly like a normal tap always has (see
            // touchJustUp below).
            static bool     clrHoldActive = false;
            static bool     clrHoldFired  = false;
            static uint32_t clrHoldStart  = 0;
            constexpr uint32_t CLR_UNLOCK_HOLD_MS = 4000;

            // CLASSIC only: long-press NEARBY to open the closest live
            // device. The headline sits on top of Squachy, so the same touch
            // is also tracked as a possible pet -- a quick tap still pets
            // him, a stroke still strokes him, and only a still press held
            // past the threshold becomes this instead.
            static bool     nbActive = false;
            static uint32_t nbStart  = 0;
            constexpr uint32_t NEARBY_HOLD_MS = 600;


            // Decide up front whether a brand-new touch lands on Squachy
            // -- this only updates gesture-tracking state, it doesn't by
            // itself claim the touch, so a miss still falls through to
            // the button-bar branch below instead of being swallowed.
            // (A touch that DOES land on him, or continues an already-
            // active gesture, still takes priority over the button bar
            // in the branch below -- Squachy is drawn well clear of the
            // button row, so the two never really compete in practice.)
            // A touch on C1iPPY is his, not Squachy's or the background's:
            // the whole gesture, from the press to the let-go, which is a
            // poke, a drop or a throw depending on what the finger did.
            // TERMINAL MODE: a touch that starts on one of its windows is
            // theirs, from the press to the let-go -- a drag scrolls the log,
            // a tap picks a row. The title bar and the buttons are outside
            // every window, so they work as they always have.
            if (boring && !s_scanPickerOpen && uiTerminalTouch(tp.x, tp.y, tp.valid, touchJustDown, now)) {
                lastTouch = now;
                // Its picked row asked for the device: its alert card, the
                // same one holding a LOG row opens, and back here when it
                // closes (asked for 2026-11-22; it used to be LOG's old
                // WATCH / HUNT panel).
                uint8_t want[6];
                if (uiTerminalTakeOpen(want)) {
                    for (uint8_t i = 0; i < engine.logCount(); i++) {
                        const Detection* d = engine.logAt(i);
                        if (!d || memcmp(d->mac, want, 6)) continue;
                        openCardFromLog(*d);
                        s_cardFromTerminal = true;
                        break;
                    }
                }
                break;
            }
            // The red eyes in the FIREFLIES treeline, and Mothman himself once
            // he is out: a tap on either is theirs. The chirp is the GPS-fix
            // pair of notes -- the same two pitches, and no new recipe to carry.
            if (state == AppState::CLEAR && touchJustDown && !boring && !s_scanPickerOpen &&
                now - lastTouch > TOUCH_DEBOUNCE_MS) {
                if (Theme::mothmanEyesTap(tp.x, tp.y, now)) {
                    Squachy::unlockMothman();
                    Sound::play(Sound::Id::WD_FIX);
                    lastTouch = now;
                    break;
                }
                if (Pet::mothmanTap(tp.x, tp.y, now)) {
                    lastTouch = now;
                    break;
                }
            }
            static bool clipActive = false;
            // On the small boards neither he nor Squachy takes a tap: the
            // cursor never points at them (a knock on the case pokes them),
            // and their boxes reach down over the buttons on a 135-row
            // screen, where they took presses meant for DESK and SCAN.
            if (touchJustDown && !boring && Pet::clippyHit(tp.x, tp.y)) {
                clipActive = true;
                Pet::clippyGrab(tp.x, tp.y, now);
                lastTouch = now;
                break;
            }
            if (clipActive) {
                if (tp.valid) Pet::clippyDrag(tp.x, tp.y, now);
                else { Pet::clippyRelease(now); clipActive = false; }
                lastTouch = now;
                break;
            }
            if (touchJustDown) {
                sqActive = !boring && Squachy::hitTest(tp.x, tp.y);
                sqHeld = false;
                sqPetting = false;
                sqStartMs = now;
                sqStartX = tp.x;
                sqStartY = tp.y;
                sqLastDx = 0;
                clrHoldActive = !s_scanPickerOpen && barBtn == ButtonId::CLR;
                clrHoldFired  = false;
                clrHoldStart  = now;
                nbActive = !s_scanPickerOpen && uiClearNearbyHit(tp.x, tp.y);
                nbStart  = now;
            }

            // Any tap at all ends the parade, and is consumed doing it --
            // checked ahead of everything else so a tap cannot both stop
            // the show and cycle a background or pet him on the way out.
            if (Squachy::showOffActive() && tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                Squachy::stopShowOff();
                lastTouch = now;
                sqActive  = false;
#if SQUACH_MESH
            } else if (MeshTutor::active() && tp.valid) {
                // The messages tutorial owns the screen while it runs: every
                // touch goes to it, so nobody pets Squachy, cycles the scene
                // or clears the log halfway through a sentence. The whole
                // gesture is claimed, and the CLR long-press disarmed with it.
                sqActive      = false;
                clrHoldActive = false;
                if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    lastTouch = now;
                    if (MeshTutor::cardTap(tp.x, tp.y) == MeshTutor::Tap::SKIP) {
                        MeshTutor::stop();
                    } else if (MeshTutor::step() == MeshTutor::Step::TAP_ICON) {
                        // Only the bubble moves this step on: it is the one
                        // thing the step is teaching.
                        if (uiClearBubbleHit(tp.x, tp.y)) { MeshTutor::next(); enterMeshCompose(); }
                    } else if (MeshTutor::waitsForTap()) {
                        MeshTutor::next();
                    }
                }
#endif
            } else if (!boring && Squachy::onboardingActive() && tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                Squachy::onboardingTapAdvance(tp.x, tp.y)) {
                lastTouch = now;
#if SQUACH_MESH
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       uiClearBubbleHit(tp.x, tp.y)) {
                // The message bubble. Ahead of the background and the edge
                // zones: it can sit over the right-hand one, and a tap on it
                // must never cycle the scene on the way to the message.
                lastTouch = now;
                sqActive  = false;
                enterMeshCompose();
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       uiClearWatchPillHit(tp.x, tp.y)) {
                // The watch/hunt pill. With a watch set it opens the alert
                // screen, which names the target and carries REMOVE FROM WATCH
                // LIST -- the same screen a real sighting would have opened,
                // just asked for rather than waited for. With only a hunt it
                // opens HUNT MODE, whose STOP HUNT is the way out: the alert
                // screen knows nothing about hunts, and its REMOVE cleared the
                // watch and left the hunt running (2026-10-05).
                lastTouch = now;
                sqActive  = false;
                if (engine.watchKind() == DetectionEngine::WatchKind::NONE &&
                    engine.huntKind()  != DetectionEngine::WatchKind::NONE) enterHunt();
                else                                                         enterWatchAlert();
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       uiClearSquadHit(tp.x, tp.y)) {
                // The squad badge, ahead of the scene gestures for the same
                // reason as the bubble above.
                lastTouch = now;
                sqActive  = false;
                enterSquad();
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       uiClearCrowdTap(tp.x, tp.y, now)) {
                // Asking one of the crowd who he is. Below the bubble and the
                // badge, which sit over the crowd and mean something more
                // specific; above the edge zones, so asking a stranger his
                // name cannot also change the background out from under him.
                lastTouch = now;
                sqActive  = false;
#endif
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS && !s_scanPickerOpen &&
                       uiClearCounterHit(tp.x, tp.y, s_tileColumn)) {
                // A counter tile: the closest device of that kind, by signal.
                // One you have not silenced if there is one, since that is the
                // one the tile is lit for.
                lastTouch = now;
                sqActive  = false;
                const Detection* best = nullptr;
                bool bestQuiet = true;
                for (uint8_t i = 0; i < engine.logCount(); i++) {
                    const Detection* d = engine.logAt(i);
                    if (!d || !d->active || !uiClearColumnHolds(s_tileColumn, d->type)) continue;
                    const bool quiet = IgnoreList::silenced(d->mac);
                    if (!best || (bestQuiet && !quiet) || (quiet == bestQuiet && d->rssi > best->rssi)) {
                        best = d; bestQuiet = quiet;
                    }
                }
                if (best) {
                    uiAlertSetRedacted(false);
                    enterAlert(*best);
                } else {
                    Theme::showToast("GONE", "It just left", Theme::CYAN);
                }
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       uiClearEncounterTap(tp.x, tp.y, now)) {
                // A random encounter took it: the Lost Signal, the Elder's
                // photo, the free roll's die. Not also a pat for Squachy, who
                // may be standing over the die.
                lastTouch = now;
                sqActive  = false;
            } else if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                       Theme::backgroundTap(tp.x, tp.y, now)) {
                // Something tappable in the background itself claimed
                // this touch -- currently only the moon on the FIRE
                // scene. Checked BEFORE the edge zone below on purpose:
                // the moon sits high on the right, and while it has been
                // moved clear of the background-cycling sliver, ordering
                // it first means the egg cannot be broken by a later
                // change to either one.
                lastTouch = now;
            } else if (touchJustDown && inEdgeZone && !Settings::backgroundLocked() &&
                       (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                // The debounce check above matters more here than it
                // looks -- the title-bar SETTINGS icon lives in this
                // same left-edge zone, and tapping it to leave Settings
                // calls enterClear() earlier in this same loop()
                // iteration, before this switch runs. Without this
                // guard, the exact touch that just closed Settings fell
                // straight through into CLEAR's edge-zone gesture on
                // the very same frame and cycled the background right
                // as the screen appeared.
                lastTouch = now;
                if (tp.x < edgeZoneW) Settings::cyclePrevBackground();
                else                  Settings::cycleBackground();
            } else if (tp.valid && nbActive) {
                const int32_t dx = tp.x - sqStartX, dy = tp.y - sqStartY;
                // A much wider allowance than Squachy's pet stroke: a thumb
                // held still on a resistive panel wanders several pixels a
                // frame, and at the pet threshold every hold on a real board
                // was cancelled as a stroke and handed to him instead.
                constexpr int32_t NB_MOVE_PX_SQ = 24 * 24;
                if ((dx * dx + dy * dy) > NB_MOVE_PX_SQ) {
                    // A real stroke, not a press: Squachy gets it from here on.
                    nbActive = false;
                } else if ((now - nbStart) >= NEARBY_HOLD_MS) {
                    nbActive = false;
                    sqActive = false;
                    lastTouch = now;
                    // Closest means strongest signal, among devices that are
                    // live right now. RSSI is a guess at distance, not a
                    // measurement, which is why the card still shows the dBm.
                    const Detection* best = nullptr;
                    for (uint8_t i = 0; i < engine.logCount(); i++) {
                        const Detection* d = engine.logAt(i);
                        if (d && d->active && (!best || d->rssi > best->rssi)) best = d;
                    }
                    if (best) {
                        uiAlertSetRedacted(false);
                        enterAlert(*best);
                    } else {
                        Theme::showToast("NOTHING NEARBY", "It just left", Theme::CYAN);
                    }
                }
            } else if (!boring && tp.valid && sqActive) {
                int32_t dx = tp.x - sqStartX;
                int32_t dy = tp.y - sqStartY;
                // Moving BEFORE the hold threshold is a stroke; moving
                // after it is a carry. Latching sqPetting only while
                // !sqHeld is what keeps the two gestures apart -- without
                // that guard the first drag after a successful hold fell
                // straight back into petting, and he could never be
                // picked up at all.
                if (!sqHeld && (dx * dx + dy * dy) > SQ_MOVE_PX_SQ) sqPetting = true;
                sqLastDx = dx;
                if (sqHeld) {
                    Squachy::grabTo(tp.x, tp.y);
                } else if (sqPetting) {
                    Squachy::trigger(Squachy::Event::PETTING);
                } else if ((now - sqStartMs) >= SQ_HOLD_MS) {
                    sqHeld = true;
                    Squachy::trigger(Squachy::Event::HELD);
                }
            } else if (tp.valid && clrHoldActive) {
                if (!clrHoldFired && (now - clrHoldStart) >= CLR_UNLOCK_HOLD_MS) {
                    clrHoldFired = true;
                    Squachy::unlockAllOutfits();
                }
            } else if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                if (s_scanPickerOpen) {
                    // The bar's slots are relabeled [BLE][WIFI][BACK]
                    // right now (see the scanMenu arg on uiClearTick()
                    // above) -- same ButtonId::SCAN/LOG/CLR positions,
                    // different meaning while this is open.
                    if (barBtn == ButtonId::SCAN)      { s_scanPickerOpen = false; enterRawScan(true); }
                    else if (barBtn == ButtonId::LOG)  { s_scanPickerOpen = false; enterRawScan(false); }
                    else if (barBtn == ButtonId::CLR)  { s_scanPickerOpen = false; }
                } else if (barBtn == ButtonId::LOG)  { Squachy::trigger(Squachy::Event::LOG_OPENED); enterLog(); }
                else if (barBtn == ButtonId::SCAN) { s_scanPickerOpen = true; }
                else if (boring && tp.y >= 20 && !Settings::backgroundLocked()) {
                    // No Squachy to tap for this in boring mode — any tap
                    // on the main content area (below the title bar, not
                    // a real button, and not already claimed by an edge
                    // zone above) cycles the background instead, so it's
                    // still reachable without him.
                    Settings::cycleBackground();
                }
            }

            // Finalize the Squachy gesture on the exact frame the touch
            // releases, wherever the finger happens to end up (it can
            // slide off him mid-stroke and still release cleanly).
            if (touchJustUp && sqActive) {
                if (sqHeld) {
                    Squachy::release();     // drop him, or throw him if the finger was moving
                } else if (!sqPetting) {
                    Squachy::noteTapAt(sqStartX, sqStartY);
                    Squachy::trigger(Squachy::Event::PETTED);
                } else if ((now - sqStartMs) < 320 && (sqLastDx > 48 || sqLastDx < -48)) {
                    // A stroke that covered fifty pixels in under a third of a
                    // second is a flick, not a pet.
                    Squachy::flick(sqLastDx > 0 ? 1 : -1);
                }
                sqActive = false;
            }
            // Released before the hold threshold -- a normal tap on DESK.
            // Clearing the log moved to the LOG screen's own CLR, where the
            // thing being cleared is in front of you.
            if (touchJustUp && clrHoldActive) {
                clrHoldActive = false;
                // Only a press that started on THIS screen. One that began
                // before an alert or the update window took over, and lifts
                // after it handed back, is not a tap on DESK.
                if (!clrHoldFired && clrHoldStart >= transitionStart) {
                    // MODE: normal -> desk -> TERMINAL MODE -> normal. The desk's
                    // own MODE button takes the middle step.
                    if (Settings::boringMode()) {
                        Settings::toggleBoringMode();
                        Theme::showToast("NORMAL MODE", "Squachy's back", Theme::CYAN);
                    } else {
                        enterDesk();
                        if (state == AppState::DESK)
                            Theme::showToast("DESK MODE", "MODE again for terminal", Theme::AMBER);
                    }
                }
            }
            break;
        }
        case AppState::ALERT: {
            const char* alertInfoText = s_infoShowingPrimer ? DetectionInfo::rssiConfidencePrimer()
                                                              : DetectionInfo::explainFor(s_confirmType, s_confirmVendor, privName(s_confirmName), engine, s_confirmMac);
            // A card opened from LOG leads its INFO page with where it was seen.
            static char s_infoWhere[720];
            if (s_alertByHand && s_alertSeenAt[0] && !s_infoShowingPrimer) {
                snprintf(s_infoWhere, sizeof s_infoWhere, "%s %s", s_alertSeenAt, alertInfoText);
                alertInfoText = s_infoWhere;
            }
            // No heading during the primer page -- it's about RSSI/
            // confidence in general, not any one detection type.
            const char* alertInfoTypeName = s_infoShowingPrimer ? nullptr
                                          : DetectionInfo::titleFor(s_confirmType, s_confirmVendor, privName(s_confirmName));
            if (s_infoPending && !s_infoShowingPrimer) feedInfoCard(alertInfoText, now, true);
#if !defined(SQUACHSIM)
            // The skins' glass reads the 8-bit frame back; only when this frame
            // is the whole screen (the emulator reads pixels instead). buf(),
            // NOT getPointer(): the library's getPointer() returns the buffer
            // the sprite was first given, and the boards that push in the
            // background swap buffers every frame -- the glass, the dithered
            // desks and Aqua's shadow landed in the one already on its way to
            // the panel, every other frame, and flashed (T-Deck, 2026-11-21).
            uiAlertSetFrame((canvas == &frame && frame.created() && frame.getColorDepth() == 8 &&
                             frame.width() == tft.width() && frame.height() == tft.height())
                            ? frame.buf() : nullptr, frame.width(), frame.height());
#endif
            uiAlertTick(*canvas, now, engine, s_infoPending, alertInfoTypeName, alertInfoText);
            // The finger that opened the card has to lift before the card
            // listens: see s_alertArmed. The auto-dismiss timer below still
            // runs, so a hand left resting on the screen can't pin it open.
            if (!s_alertArmed) {
                if (!tp.valid) s_alertArmed = true;
                else           tp.valid = false;
            }

            // Same "ignore the touch that opened this until it releases"
            // gate LOG's info panel uses, applied here too -- MORE INFO
            // appears on the exact tap that opened it, so without this
            // the still-held finger could instantly dismiss it.
            if (s_infoPending) {
                if (!s_infoArmed) {
                    if (!tp.valid) s_infoArmed = true;
                } else if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                           Theme::infoPanelHitDismiss(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    if (s_infoShowingPrimer) {
                        // First page done -- move straight to this
                        // alert's own explanation rather than closing,
                        // and only mark the primer seen once its page
                        // has actually been read past.
                        Settings::markInfoPrimerShown();
                        s_infoShowingPrimer = false;
                        s_infoArmed = false;
                    } else {
                        // GOT IT on the actual explanation (not the
                        // primer) closes the whole alert, straight back
                        // to CLEAR -- same as tapping anywhere else on
                        // the alert screen. Previously this just closed
                        // the info panel back to the plain ALERT screen,
                        // which read as an extra, redundant tap-to-
                        // dismiss step once you'd already read the
                        // explanation.
                        s_infoPending = false;
                        leaveAlert();
                    }
                }
                break;
            }

            // Catches that arrive while a card is up are not dropped any more:
            // they wait behind it, through the same gates the main screen
            // applies, and the chip says how many. Only behind the FIRST card,
            // though: one caught while a card from the line is up goes to the
            // LOG, or a new device every six seconds kept the line from ever
            // emptying and the card never closed. A WATCH target still waits.
            if (const Detection* f = freshCatch(now)) {
                if (f->conf >= Settings::minConfidence() && !IgnoreList::silenced(f->mac)) {
                    const bool watched = engine.isWatched(f->mac, true) || engine.isWatched(f->mac, false);
                    if (s_alertFromQueue && !watched) {
                        holdCatch(*f);
                        s_runBusy = true;
                    } else if (alertMayInterrupt(*f)) {
                        if (!queueCatch(*f)) holdCatch(*f);
                        s_runBusy = true;
                    }
                }
            }

            // Locked: an alert is for looking at, not acting on. MORE INFO,
            // IGNORE and HUNT would all change the device without the PIN, so
            // any tap -- or the timeout -- goes back to the lock screen.
            if (Security::locked()) {
                if ((tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) ||
                    (now - alertStart) > ALERT_AUTO_DISMISS_MS) {
                    lastTouch = now;
                    enterClear();       // the lock screen, while locked
                }
                break;
            }
            // ALERT CARD's style browser: a made-up card, so no button does
            // anything to anyone. The arrows step through the styles (kept as
            // they go, the way OUTFIT keeps an outfit); a tap anywhere else
            // goes back to the page -- unless real catches queued meanwhile.
            // No timeout: it is a picker, not an alert.
            if (uiAlertPreviewing()) {
                if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    lastTouch = now;
                    if (uiAlertPreviewArrow(tp.x, tp.y, tft.width(), tft.height())) alertStart = now;
                    else if (!nextQueued()) { enterSettings(); uiSettingsOpenPage(SettingsPage::ALERT_CARD); }
                }
                break;
            }
            // SNOOZE: its four time chips are up over the facts. A chip
            // snoozes the device and closes the card; a tap anywhere else
            // puts the chips away and the card stays.
            if (uiAlertSnoozePicking()) {
                if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    lastTouch = now;
                    const int c = uiAlertHitSnoozeChip(tp.x, tp.y, tft.width(), tft.height());
                    uiAlertSetSnoozePicking(false);
                    if (c >= 0) {
                        const SnoozeStep& st = SNOOZE_STEP[c];
                        char sub[28];
                        if (IgnoreList::snooze(s_alertMac, st.dur))
                            snprintf(sub, sizeof sub, "This one, %s", st.toast);
                        else
                            snprintf(sub, sizeof sub, "Snooze list full");
                        Theme::showToast("SNOOZED", sub, Theme::AMBER);
                        leaveAlert();
                    } else {
                        alertStart = now;   // the card stays; its timer starts again
                    }
                }
                break;
            }
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                if (uiAlertHitMoreInfo(tp.x, tp.y, tft.width(), tft.height())) {
                    s_confirmType        = lastAlertType;
                    memcpy(s_confirmMac, s_alertMac, 6);   // the card's history comes from this row
                    memcpy(s_confirmVendor, s_alertVendor, sizeof s_confirmVendor);
                    memcpy(s_confirmName,   s_alertName,   sizeof s_confirmName);
                    s_infoShowingPrimer  = !Settings::infoPrimerShown();
                    s_infoPending        = true;
                    s_infoArmed          = false;
                } else if (uiAlertHitIgnore(tp.x, tp.y, tft.width(), tft.height())) {
                    // Toggle, not just add: the button reads MUTED once the
                    // device is on the list, so tapping it again has to be
                    // the way back off.
                    if (IgnoreList::contains(s_alertMac)) IgnoreList::remove(s_alertMac);
                    else                                  IgnoreList::add(s_alertMac, lastAlertType);
                    leaveAlert();
                } else if (uiAlertHitSnooze(tp.x, tp.y, tft.width(), tft.height())) {
                    // The chips come up; the pick is made on the next tap.
                    uiAlertSetSnoozePicking(true);
                    s_alertArmed = false;
                    alertStart = now;
                } else if (uiAlertHitWatch(tp.x, tp.y, tft.width(), tft.height())) {
                    // WATCH from the card, as LOG's panel does it, and a
                    // second tap takes it back. The card stays up.
                    if (engine.isWatched(s_alertMac, s_alertIsBle)) {
                        engine.clearWatch();
                        Theme::showToast("UNWATCHED", "Not following it now", Theme::CYAN);
                    } else {
                        if (s_alertIsBle) engine.watchBle(s_alertMac, s_alertLabel);
                        else              engine.watchWifi(s_alertMac, s_alertLabel);
                        Theme::showToast("WATCHING", "You hear when it is back", Theme::CYAN);
                    }
                    uiAlertSetWatching(engine.isWatched(s_alertMac, s_alertIsBle));
                    alertStart = now;
                } else if (uiAlertHitQueue(tp.x, tp.y, tft.width(), tft.height())) {
                    // +N MORE skips the whole pile, not just this card: a tap
                    // anywhere else on the card still steps to the next one.
                    // The skipped catches are all in the LOG; the pet still
                    // counts them.
                    for (uint8_t i = 0; i < s_queueN; i++) Pet::noteCatch((uint8_t)s_queue[i].type);
                    if (s_queueN) Theme::showToast("SKIPPED", "The rest are in the LOG", Theme::CYAN);
                    s_queueN = 0;
                    leaveAlert();
                } else if (uiAlertHitHunt(tp.x, tp.y, tft.width(), tft.height())) {
                    // Same call pair LOG's confirm panel makes. Leaving via
                    // HUNT is still the user acknowledging this alert.
                    // From SCAN's list: end the scan (detection is off while it
                    // runs), and give a phone its kind, which turns on the
                    // ID-change watch (DetectionEngine::checkHuntSwap).
                    uint8_t rawKind = 0;
                    if (s_cardFromRawScan) {
                        if (s_alertIsBle) rawKind = engine.rawBleKindFor(s_alertMac);
                        engine.stopRawScan();
                        s_cardFromRawScan = false;
                    }
                    if (s_alertIsBle) engine.huntBle(s_alertMac, s_alertLabel, rawKind);
                    else              engine.huntWifi(s_alertMac, s_alertLabel);
                    if (!s_alertByHand) squachyCatch(lastAlertType, s_alertMac, lastAlertHits, lastAlertRssi, lastAlertConf);
                    s_alertByHand = false;
                    s_queueN = 0;
                    enterHunt();
                } else {
                    leaveAlert();
                }
            } else if ((now - alertStart) > (s_alertFromQueue ? ALERT_QUEUED_DISMISS_MS : ALERT_AUTO_DISMISS_MS) &&
                       !s_alertByHand) {
                leaveAlert();   // a card opened from LOG stays until it is closed
            }
            break;
        }
        case AppState::OUTFIT_UNLOCK: {
            uiOutfitUnlockTick(*canvas, now, engine);
            const bool timedOut = (now - outfitUnlockStart) > OUTFIT_UNLOCK_AUTO_MS;
            const bool tapped   = tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                                  uiOutfitUnlockDismissable(now);
            if (tapped || timedOut) {
                if (tapped) lastTouch = now;
                // Straight into the next one if two were earned at once,
                // rather than bouncing through CLEAR between them.
                if (!maybeEnterOutfitUnlock()) enterClear();
            }
            break;
        }
        case AppState::WATCH_ALERT: {
            uiWatchAlertTick(*canvas, now, engine, true);
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                // The button ends the watch; anywhere else just dismisses the
                // alert and leaves it running. Both land back on CLEAR.
                const bool remove = uiWatchAlertHitRemove(*canvas, tp.x, tp.y);
                if (remove) {
                    engine.clearWatch();
                    Theme::showToast("UNWATCHED", nullptr, Theme::CYAN);
                }
                // Which of the two a tap was, and where it landed: a REMOVE
                // that reads as a plain close leaves the watch running, and
                // from the wrist the two look the same until it pops up again.
                Serial.printf("[watch] tap at %d,%d: %s\n", (int)tp.x, (int)tp.y,
                              remove ? "REMOVE, no longer watching" : "closed, still watching");
                enterClear();
            }
            // No timeout: the thing you asked to be told about is here, and
            // the alert stays until you have seen it and tapped.
            break;
        }
        case AppState::LOG: {
            const char* infoText = s_infoShowingPrimer
                                  ? DetectionInfo::rssiConfidencePrimer()
                                  : DetectionInfo::explainFor(s_confirmType, s_confirmVendor, privName(s_confirmName), engine, s_confirmMac);

            // No heading during the primer page -- it's about RSSI/
            // confidence in general, not any one detection type.
            const char* infoTypeName = s_infoShowingPrimer ? nullptr
                                     : DetectionInfo::titleFor(s_confirmType, s_confirmVendor, privName(s_confirmName));
            if (s_infoPending && !s_infoShowingPrimer) feedInfoCard(infoText, now, false);
            // Nothing on LOG moves by the call -- the note about
            // drawActiveBackground in ui_log.cpp is a comment, not a call.
            drawTwoBand([&](TFT_eSPI& t, bool) {
                uiLogTick(t, now, engine, 0, s_confirmPending, confirmLabelOnScreen(),
                          s_infoPending, infoTypeName, infoText,
                          engine.isWatched(s_confirmMac, s_confirmIsBle),
                          engine.isHunted(s_confirmMac, s_confirmIsBle),
                          IgnoreList::contains(s_confirmMac));
                Theme::drawToast(t, now);
            });

            // Same "ignore the touch that opened this until it releases"
            // gate s_confirmArmed uses on the confirm panel, applied to
            // the info panel's own GOT IT button -- it appears mid-hold
            // on the exact same MORE INFO tap that opened it, so without
            // this the still-held finger could instantly dismiss it.
            if (s_infoPending) {
                if (!s_infoArmed) {
                    if (!tp.valid) s_infoArmed = true;
                } else if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                           Theme::infoPanelHitDismiss(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    if (s_infoShowingPrimer) {
                        // First page done -- move straight to this
                        // target's own explanation rather than closing,
                        // and only mark the primer seen once its page
                        // has actually been read past.
                        Settings::markInfoPrimerShown();
                        s_infoShowingPrimer = false;
                        s_infoArmed = false;
                    } else {
                        s_infoPending = false;
                    }
                }
                break;
            }

            // The confirm panel is modal: while it's up, a tap only
            // ever means WATCH, HUNT, INFO, or CANCEL on it, nothing
            // else on this screen (the button bar, another long-press,
            // scrolling) is reachable underneath it -- same pattern
            // RAWSCAN's identical (minus INFO) panel uses.
            if (s_confirmPending) {
                if (!s_confirmArmed) {
                    // Still the same touch that opened the panel --
                    // ignore it until it's released (see s_confirmArmed's
                    // comment) so it can't register as an instant tap.
                    if (!tp.valid) s_confirmArmed = true;
                } else if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                    LogConfirmTap ctap = uiLogHitConfirm(tp.x, tp.y, tft.width(), tft.height());
                    if (ctap == LogConfirmTap::WATCH) {
                        lastTouch = now;
                        s_confirmPending = false;
                        // Toggling like IGNORE beside it -- the only way to
                        // end a watch that isn't a reboot or the wipe.
                        if (engine.isWatched(s_confirmMac, s_confirmIsBle)) {
                            engine.clearWatch();
                            Theme::showToast("UNWATCHED", nullptr, Theme::CYAN);
                        } else if (s_confirmIsBle) {
                            engine.watchBle(s_confirmMac, s_confirmLabel);
                        } else {
                            engine.watchWifi(s_confirmMac, s_confirmLabel);
                        }
                    } else if (ctap == LogConfirmTap::IGNORE) {
                        lastTouch = now;
                        s_confirmPending = false;
                        // Toggling, so the toast has to say which way it went --
                        // "IGNORED" after un-ignoring would be worse than no
                        // feedback at all.
                        const bool wasOn = IgnoreList::contains(s_confirmMac);
                        if (wasOn) IgnoreList::remove(s_confirmMac);
                        else       IgnoreList::add(s_confirmMac, s_confirmType);
                        Theme::showToast(wasOn ? "UN-IGNORED" : "IGNORED",
                                         detectionTypeName(s_confirmType),
                                         Theme::colorFor(s_confirmType));
                    } else if (ctap == LogConfirmTap::HUNT) {
                        lastTouch = now;
                        s_confirmPending = false;
                        // Toggles, same as WATCH above it. Stopping a hunt
                        // stays here: HUNT MODE is somewhere to GO, and there
                        // is nowhere to go once the target is gone.
                        if (engine.isHunted(s_confirmMac, s_confirmIsBle)) {
                            engine.clearHunt();
                            Theme::showToast("HUNT STOPPED", nullptr, Theme::CYAN);
                        } else {
                            if (s_confirmIsBle) engine.huntBle(s_confirmMac, s_confirmLabel);
                            else                engine.huntWifi(s_confirmMac, s_confirmLabel);
                            enterHunt();
                        }
                    } else if (ctap == LogConfirmTap::INFO) {
                        lastTouch = now;
                        s_confirmPending = false;
                        s_infoShowingPrimer = !Settings::infoPrimerShown();
                        s_infoPending = true;
                        s_infoArmed   = false;
                    } else if (ctap == LogConfirmTap::CANCEL) {
                        lastTouch = now;
                        s_confirmPending = false;
                    }
                }
                break;
            }

            // Tap commits on release, not on press, and only if the
            // touch never moved past the scroll threshold -- firing on
            // press meant a swipe that started on a button/row acted on
            // it instantly, before the drag had any chance to be
            // recognized as a scroll instead. Same tracked-across-
            // frames shape as Squachy's own PETTED/HELD gesture and the
            // CLR-hold costume unlock.
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            static int  lastY = -1;
            static uint32_t gestureDownMs = 0;
            if (touchJustDown) {
                gestureActive = true;
                gestureMoved  = false;
                gestureStartX = tp.x;
                gestureStartY = tp.y;
                lastY = tp.y;
                gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiLogScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS) {
                    lastTouch = now;
                    ButtonId b = Theme::hitTestButtonBar(gestureStartX, gestureStartY, tft.width(), tft.height());
                    if (b == ButtonId::SCAN) { enterClear(); }
                    if (b == ButtonId::CLR)  {
                        engine.clearLog();
                        BlackBox::markCleared();   // or a restart brings it all back
                        Squachy::trigger(Squachy::Event::LOG_CLEARED);
                        enterClear();
                    }
                    if (b == ButtonId::LOG)  { enterClear(); }   // toggle off
                }
                gestureActive = false;
            }

            // Long-press a log entry to bring up the same WATCH/HUNT/
            // CANCEL panel RAWSCAN's results use -- disambiguated from
            // the drag-to-scroll gesture above the same way RAWSCAN's
            // is, by requiring the touch to stay roughly still past a
            // hold threshold (same pattern CLEAR uses for petting
            // Squachy). BLE vs WiFi is inferred from channel: postBle()
            // always leaves it 0 (see detection.h), every WiFi-sourced
            // entry (including DEAUTH) carries the real 1..13 channel
            // it was captured on.
            static bool     rowHoldFired = false;
            static uint32_t rowHoldStart = 0;
            static int      rowHoldX = 0, rowHoldY = 0;
            constexpr uint32_t ROW_HOLD_MS    = 500;
            constexpr int32_t  ROW_MOVE_PX_SQ = 12 * 12;
            if (touchJustDown) {
                rowHoldFired = false;
                rowHoldStart = now;
                rowHoldX = tp.x;
                rowHoldY = tp.y;
            }
            if (tp.valid && !rowHoldFired) {
                int32_t hdx = tp.x - rowHoldX, hdy = tp.y - rowHoldY;
                if ((hdx * hdx + hdy * hdy) <= ROW_MOVE_PX_SQ && (now - rowHoldStart) >= ROW_HOLD_MS) {
                    int row = uiLogRowAt(*canvas, tp.x, tp.y, tft.width(), tft.height());
                    // Through the LOG screen's own accessor: past the rows
                    // held in RAM it is reading the black box, and a long
                    // press on one of those has to reach the same device.
                    const Detection* d = (row >= 0) ? uiLogRow(engine, row) : nullptr;
                    if (d) {
                        rowHoldFired = true;
                        openCardFromLog(*d);
                    }
                }
            }
            break;
        }
        case AppState::RAWSCAN: {
            bool done = s_rawScanIsBle ? engine.rawBleScanDone() : engine.rawWifiScanDone();
            drawTwoBand([&](TFT_eSPI& t, bool advance) {
                uiRawScanTick(t, now, engine, s_rawScanIsBle, done, advance);
                Theme::drawToast(t, now);
            });

            // BACK/SWITCH commit on release, not press, and only if the
            // touch never moved past the scroll threshold -- same
            // reasoning as LOG's identical fix: firing on press meant a
            // swipe starting on a button acted on it instantly, before
            // the drag could be recognized as a scroll. Independent of
            // (but coexists fine with) the row-hold gesture below --
            // whichever one actually has a target at the touch's start
            // position is the only one that ever fires anything.
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            if (touchJustDown) {
                gestureActive = true;
                gestureMoved  = false;
                gestureStartX = tp.x;
                gestureStartY = tp.y;
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved) {
                    RawScanTap tap = uiRawScanHitTest(gestureStartX, gestureStartY, tft.width(), tft.height());
                    if (tap == RawScanTap::BACK) {
                        lastTouch = now;
                        engine.stopRawScan();
                        enterClear();
                    } else if (tap == RawScanTap::SWITCH) {
                        lastTouch = now;
                        enterRawScan(!s_rawScanIsBle);
                    }
                }
                gestureActive = false;
            }
            // Long-press a result row (once the scan's actually done)
            // to bring up the watch-confirm panel above -- disambiguated
            // from the drag-to-scroll gesture below by requiring the
            // touch to stay roughly still past a hold threshold, same
            // pattern CLEAR uses for petting Squachy (HELD).
            static bool     rowHoldFired  = false;
            static uint32_t rowHoldStart  = 0;
            static int      rowHoldX = 0, rowHoldY = 0;
            constexpr uint32_t ROW_HOLD_MS      = 500;
            constexpr int32_t  ROW_MOVE_PX_SQ   = 12 * 12;
            if (touchJustDown) {
                rowHoldFired = false;
                rowHoldStart = now;
                rowHoldX = tp.x;
                rowHoldY = tp.y;
            }
            if (done && tp.valid && !rowHoldFired) {
                int32_t hdx = tp.x - rowHoldX, hdy = tp.y - rowHoldY;
                if ((hdx * hdx + hdy * hdy) <= ROW_MOVE_PX_SQ && (now - rowHoldStart) >= ROW_HOLD_MS) {
                    int row = uiRawScanRowAt(*canvas, tp.x, tp.y, tft.width(), tft.height());
                    uint8_t count = s_rawScanIsBle ? engine.rawBleCount() : engine.rawWifiCount();
                    if (row >= 0 && row < (int)count) {
                        rowHoldFired = true;
                        // Its alert card, the one LOG and the terminal open: WATCH,
                        // HUNT, IGNORE and the rest are all on it (asked for
                        // 2026-11-22; it used to be a TRACK THIS TARGET? panel).
                        // The log's own entry when it has one -- a tracker, a
                        // camera -- else a card made from what the scan heard.
                        Detection d{};
                        bool have = false;
                        if (s_rawScanIsBle) {
                            const RawBleResult* r = engine.rawBleAt((uint8_t)row);
                            if (r) {
                                memcpy(d.mac, r->mac, 6);
                                d.rssi = r->rssi;
                                d.channel = 0;
                                snprintf(d.name, sizeof d.name, "%s", r->name);
                                d.vendor = r->name[0] ? nullptr : rawBleKindLabel(r->kind);
                                have = true;
                            }
                        } else {
                            const uint8_t* bssid = engine.rawWifiBssid((uint8_t)row);
                            if (bssid) {
                                memcpy(d.mac, bssid, 6);
                                d.rssi = engine.rawWifiRssi((uint8_t)row);
                                d.channel = engine.rawWifiChannel((uint8_t)row);
                                const char* ssid = engine.rawWifiSsid((uint8_t)row);
                                snprintf(d.name, sizeof d.name, "%s", ssid[0] ? ssid : "(hidden)");
                                have = true;
                            }
                        }
                        if (have) {
                            d.type = DetectionType::UNKNOWN;
                            d.firstSeen = d.lastSeen = now;
                            d.hits = 1;
                            d.prevRssi = d.rssi;
                            for (uint8_t i = 0; i < engine.logCount(); i++) {
                                const Detection* l = engine.logAt(i);
                                if (l && !memcmp(l->mac, d.mac, 6) && (l->channel == 0) == (d.channel == 0)) { d = *l; break; }
                            }
                            lastTouch = now;
                            openCardFromLog(d);
                            s_cardFromRawScan = true;
                        }
                    }
                }
            }
            // Swipe to scroll, same as LOG -- also marks gestureMoved
            // so the deferred BACK/SWITCH tap above cancels correctly
            // when this touch turns out to be a scroll.
            static int lastY = -1;
            if (touchJustDown) lastY = tp.y;
            if (tp.valid && lastY >= 0) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiRawScanScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            } else if (!tp.valid) {
                lastY = -1;
            }
            break;
        }
        case AppState::SETTINGS: {
            // Nothing on this screen moves by the call -- no background, no
            // mascot -- so both passes are the same picture and the row
            // hashes find nothing to send once it has settled.
            drawTwoBand([&](TFT_eSPI& t, bool) { uiSettingsTick(t, now, engine); });
            // Row taps commit on release, not on press, and only if
            // the touch never moved past the scroll threshold -- same
            // fix as LOG/raw-scan: firing on press meant a swipe that
            // started on a row acted on it instantly, before the drag
            // could be recognized as a scroll instead.
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            static int  lastY = -1;
            // A tap is short. A thumb that rests on a row for half a second
            // was reaching for the list to scroll it, not choosing the row --
            // people kept opening things they were only scrolling past -- so
            // a long touch that never moved is spent, not acted on. Buttons
            // that need a hold (nothing on this screen) are unaffected.
            static uint32_t gestureDownMs = 0;
            // While a confirm panel is up it owns the screen: it answers the
            // tap, and the list underneath neither scrolls nor acts. Handled
            // before the gesture machinery rather than inside it so a drag
            // that starts on the panel cannot scroll the list out from under
            // the question being asked.
            static int confirmDownX = 0, confirmDownY = 0;
            if (uiSettingsConfirmRow() != SettingsRow::NONE) {
                // Where the finger went DOWN, not where it came up: tp is not
                // reliable on the release edge, which is why the row hit test
                // below keeps its own start coordinates too.
                if (touchJustDown) { confirmDownX = tp.x; confirmDownY = tp.y; }
                if (touchJustUp) {
                    lastTouch = now;
                    const SettingsRow pending = uiSettingsConfirmRow();
                    const SettingsConfirmTap ct =
                        uiSettingsHitConfirm(confirmDownX, confirmDownY, tft.width(), tft.height());
                    if (ct == SettingsConfirmTap::CONFIRM) {
                        uiSettingsSetConfirm(SettingsRow::NONE);
                        if (pending == SettingsRow::CALIBRATE) {
                            runTouchCalibration();
                            enterSettings();
                        } else if (pending == SettingsRow::RESET_STATS) {
                            engine.resetLifetime();
                            Dex::reset();
                            Regulars::reset();
                        } else if (pending == SettingsRow::REPLAY_INTRO) {
                            Squachy::replayIntro();
                            enterClear();
                        }
                    } else if (ct == SettingsConfirmTap::CANCEL) {
                        uiSettingsSetConfirm(SettingsRow::NONE);
                    }
                }
                gestureActive = false;
                break;
            }
            if (touchJustDown) {
                gestureActive = true;
                gestureMoved  = false;
                gestureStartX = tp.x;
                gestureStartY = tp.y;
                lastY = tp.y;
                gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiSettingsScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved && now - gestureDownMs > TAP_MAX_MS) {
                    gestureActive = false;
                    break;
                }
                if (!gestureMoved) {
                    lastTouch = now;
                    // The pinned strip along the bottom: up a level from a
                    // sub-page, out of Settings from the main list. Reachable
                    // from anywhere in the list, which is the point of it.
                    // OK on the DESK MODE page: out, to the desk if that is
                    // where Settings was opened from (enterClear() honours
                    // that), otherwise the main screen.
                    if (uiSettingsTapPinnedOk(gestureStartX, gestureStartY, tft.width(), tft.height())) {
                        enterClear();
                        gestureActive = false;
                        break;
                    }
                    if (uiSettingsTapPinnedBack(*canvas, gestureStartX, gestureStartY,
                                                 tft.width(), tft.height())) {
                        if (uiSettingsCurrentPage() != SettingsPage::MAIN)
                            uiSettingsOpenPage(uiSettingsParentPage());
                        else
                            enterClear();
                        gestureActive = false;
                        break;
                    }
                    // Headings are labels. They used to fold their group away,
                    // which nobody found on purpose and everybody found by
                    // accident; a tap on one lands on no row and does nothing.
                    SettingsRow row = uiSettingsHitTest(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height());
                    // Switched off by a mode: say so, rather than doing nothing
                    // and reading as a broken row.
                    if (uiSettingsRowIsOff(row)) {
                        Theme::showToast("TERMINAL MODE IS ON", nullptr, Theme::CYAN);
                        gestureActive = false;
                        break;
                    }
                    switch (row) {
                        case SettingsRow::SYSTEM:
                            uiSettingsOpenPage(SettingsPage::SYSTEM);
                            break;
                        // Tapping a tracking row stops it. This and the pill on
                        // CLEAR are the only two ways to end a watch short of a
                        // reboot; before either existed there were none.
                        case SettingsRow::WATCH_TARGET:
                            engine.clearWatch();
                            Theme::showToast("WATCH STOPPED", nullptr, Theme::CYAN);
                            break;
                        case SettingsRow::HUNT_TARGET:
                            engine.clearHunt();
                            Theme::showToast("HUNT STOPPED", nullptr, Theme::CYAN);
                            break;
                        case SettingsRow::THEME:      Settings::cyclePalette(); break;
                        case SettingsRow::BACKGROUND: Settings::cycleBackground(); break;
                        case SettingsRow::BACKGROUND_LOCK: Settings::toggleBackgroundLocked(); break;
                        case SettingsRow::UPDATE_CHECK:    Settings::toggleUpdateCheck();     break;
                        case SettingsRow::TIME_ZONE:
                            // Left half back, right half forward -- see the row's label.
                            Settings::stepTimeZone(gestureStartX < tft.width() / 2 ? -1 : 1);
                            Settings::markTimeZoneChosen();
                            break;
                        case SettingsRow::INVERT:
                            Settings::toggleInvert();
                            // XOR against the panel's own baseline, not an
                            // absolute call -- see PANEL_NEEDS_INVERSION.
                            tft.invertDisplay(PANEL_NEEDS_INVERSION != Settings::inverted());
                            break;
                        case SettingsRow::RGB_SWAP:
                            Settings::toggleRgbSwap();
                            applyColorOrder();
                            break;
                        case SettingsRow::ROTATION_LOCK: Settings::toggleRotationLock(); break;
                        case SettingsRow::BRIGHTNESS: {
                            // Only the row's - and + buttons move it; a tap on
                            // the label or the number does nothing.
                            const int d = uiSettingsStepHit(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height());
                            if (d) { Settings::adjustBrightness((int8_t)(d * 16)); applyBrightness(); }
                            break;
                        }
                        case SettingsRow::CONFIDENCE: Settings::cycleMinConfidence(); break;
                        case SettingsRow::AUTO_QUIET:  Settings::cycleAutoQuiet(); break;
#if SQW_SPEAKER
                        case SettingsRow::SOUND:
                            // Each level plays something it unlocks: ALERTS
                            // the new-device blips, ALL the squad chime. OFF
                            // is silent, so the tap never sounds like a test
                            // that passed while sound is actually off.
                            Settings::cycleSoundMode();
                            if (Settings::soundMode() == 1) Sound::play(Sound::Id::NEW_DEVICE, true);
                            else if (Settings::soundMode() == 2) Sound::play(Sound::Id::MESSAGE, true);
                            break;
                        case SettingsRow::SOUND_VOLUME: {
                            // Five percent a press, and the blips at the new
                            // level so the number means something.
                            const int d = uiSettingsStepHit(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height());
                            if (d) { Settings::adjustSoundVolume((int8_t)(d * 5)); Sound::play(Sound::Id::NEW_DEVICE, true); }
                            break;
                        }
#endif
                        case SettingsRow::DETECTION_FILTER: enterDetFilter(); break;
                        case SettingsRow::POWER_SAVER: enterPower(); break;
#if defined(SENSE_CYD_APP)
                        case SettingsRow::SENSING:
                            // Opens HUMAN SENSING; the detector pauses while it is up.
                            Theme::showToast("HUMAN SENSING", "Detector paused while this is open", Theme::CYAN);
                            enterSensing();
                            break;
#endif
                        case SettingsRow::EXT_SCREEN:
                            Settings::toggleExtScreen();
                            Theme::showToast(Settings::extScreen() ? "EXT SCREEN ON" : "EXT SCREEN OFF",
                                             Settings::extScreen() ? "Squachy is on the big one" : nullptr, Theme::CYAN);
                            break;
                        case SettingsRow::PRIVACY:
                            Settings::togglePrivacyMode();
                            Theme::showToast(Settings::privacyMode() ? "PRIVACY MODE ON" : "PRIVACY MODE OFF",
                                             Settings::privacyMode() ? "Addresses and names are hidden" : nullptr, Theme::CYAN);
                            break;
#if defined(ESP32) && !defined(TWATCH_S3)
                        case SettingsRow::CHARGE_MODE: s_chargeWanted = true; break;
                        case SettingsRow::LAST_RUN: break;   // a reading, not a switch
#endif
                        // The LoRa rows, the watch's and the T-Deck's: outside the
                        // watch-only block above, where the T-Deck's taps went nowhere (2026-10-13).
#if defined(CYD_GPS)
                        case SettingsRow::WATCH_WARDRIVE:
                            // Through the console's path, as on the watch.
                            g_consoleGps = Wardrive::enabled() ? 6 : 5;
                            Theme::showToast(Wardrive::enabled() ? "WARDRIVE OFF" : "WARDRIVE ON",
                                             Wardrive::enabled() ? nullptr
                                                 : !engine.sd().ready() ? "Needs an SD card"
                                                 : "Logging once the GPS has a fix",
                                             Theme::CYAN);
                            break;
#endif
#if SQUACH_MESH
                        case SettingsRow::JOURNAL: uiSettingsOpenPage(SettingsPage::JOURNAL); break;
                        case SettingsRow::ENCOUNTERS:
                            Encounters::cycleLevel();
                            Theme::showToast("ENCOUNTERS", Encounters::level() == 0 ? "No more visitors" :
                                             Encounters::level() == 1 ? "About one every 1 3/4 h on screen" :
                                             Encounters::level() == 2 ? "About one an hour and a quarter" : "About one every 50 min",
                                             Theme::AMBER);
                            break;
                        case SettingsRow::FREE_ROLL:
                            // Back to the main screen, where it is thrown.
                            if (Settings::boringMode()) Theme::showToast("FREE ROLL", "Not in TERMINAL MODE", Theme::AMBER);
                            else if (uiClearFreeRoll()) enterClear();
                            else                        freeRollToast();
                            break;
                        case SettingsRow::JOURNAL_0: case SettingsRow::JOURNAL_1: case SettingsRow::JOURNAL_2:
                        case SettingsRow::JOURNAL_3: case SettingsRow::JOURNAL_4: case SettingsRow::JOURNAL_5:
                        case SettingsRow::JOURNAL_6: case SettingsRow::JOURNAL_7: case SettingsRow::JOURNAL_8:
                        case SettingsRow::JOURNAL_9: break;
#endif
#if defined(CYD_GPS) || defined(TWATCH_S3)
                        // The WARDRIVE page.
                        case SettingsRow::WARDRIVE_PAGE: uiSettingsOpenPage(SettingsPage::WARDRIVE); break;
                        case SettingsRow::WD_GPS: case SettingsRow::WD_COUNT: case SettingsRow::WD_KEPT: break;   // readings
                        case SettingsRow::WD_WEB:
                            Theme::showToast("UPLOAD TO WIGLE", "Plug in at squachwatch.com", Theme::CYAN);
                            break;
#endif
                        case SettingsRow::STATUS_LIGHT: enterLight(); break;
                        case SettingsRow::SECURITY:    enterSecurity(); break;
                        case SettingsRow::IGNORED_DEVICES:  enterIgnoreList(); break;
                        case SettingsRow::MY_ALERTS:        enterMyAlerts(); break;
#if SQUACH_MESH
                        case SettingsRow::SQUACHMESH:
                            // Asked once. After that the row opens the menu
                            // directly -- re-consenting on every visit trains
                            // people to dismiss the thing without reading it,
                            // which is worse than not asking.
                            if (Settings::meshConsent()) enterMeshMenu();
                            else                        enterMeshWarn();
                            break;
#endif
                        // These ask first -- see the confirm panel over in
                        // ui_settings. A row earns one when tapping it a
                        // second time does not put things back: calibration
                        // overwrites the calibration you are using, reset
                        // zeroes a count that most of the outfits are gated
                        // on, and the intro takes the screen over.
                        case SettingsRow::CALIBRATE:
                        case SettingsRow::RESET_STATS:
                        case SettingsRow::REPLAY_INTRO:
                            uiSettingsSetConfirm(row);
                            break;
                        case SettingsRow::BORING_MODE:
                            // No panel either way. It had one on the way in
                            // when this was BORING MODE, a blank screen worth
                            // stopping for; TERMINAL MODE is a dashboard people
                            // pick on purpose, its row stays where it was, and
                            // the same tap puts Squachy back.
                            Settings::toggleBoringMode();
                            break;
                        case SettingsRow::CHECK_COLORS: enterColorCheck(true); break;
                        case SettingsRow::DIAGNOSTICS:  enterDiagnostics(); break;
                        case SettingsRow::WIFI_NETWORKS: enterWifiNets(); break;
                        case SettingsRow::DESK_MODE:    uiSettingsOpenPage(SettingsPage::DESK); break;
                        case SettingsRow::DESK_OPEN:
                            // Settings' BACK from the desk comes back to it;
                            // having just been sent there, that is not a
                            // detour anybody wants on the way out.
                            s_backToDesk = false;
                            enterDesk();
                            break;
                        case SettingsRow::DESK_BACKGROUND:
                            if (gestureStartX < tft.width() / 2) Settings::cyclePrevDeskBackground();
                            else                                 Settings::cycleDeskBackground();
                            break;
                        case SettingsRow::CLOCK_FONT:     Settings::cycleClockFont();     break;
                        case SettingsRow::CLOCK_SIZE:     Settings::cycleClockSize();     break;
                        case SettingsRow::CLOCK_BACKDROP: Settings::cycleClockBackdrop(); break;
                        case SettingsRow::CLOCK_FORMAT:  Settings::toggleClock24Hour();   break;
                        case SettingsRow::DESK_ALERT:    Settings::cycleDeskAlert();      break;
#if SQUACH_MESH
                        case SettingsRow::DESK_SQUAD:   Settings::toggleDeskSquad();     break;
                        case SettingsRow::DESK_CROWD:   Settings::cycleDeskCrowd();      break;
                        case SettingsRow::DESK_VISIT:   Settings::toggleDeskFullVisit(); break;
#endif
                        case SettingsRow::UPDATE_FIRMWARE: enterUpdate(); break;
                        case SettingsRow::SHOW_OFF:
                            Squachy::startShowOff();
                            enterClear();
                            break;
                        case SettingsRow::SHADES_COLOR: Squachy::cycleShadesColor(); break;
                        case SettingsRow::SQUACHY_SIZE: Settings::cycleSquachySize(); break;
                        case SettingsRow::OUTFIT:
                        case SettingsRow::PET:
                            if (Squachy::jailed()) {
                                const uint32_t left = (Squachy::jailLeftMs() + 999) / 1000;
                                char b[24];
                                snprintf(b, sizeof(b), "%u:%02u left. Behave.", (unsigned)(left / 60), (unsigned)(left % 60));
                                Theme::showToast("SERVING TIME", b, Theme::AMBER, 2500);
                            } else if (row == SettingsRow::OUTFIT) enterOutfit();
                            else Squachy::cyclePet();
                            break;
                        case SettingsRow::BANTER:       Settings::cycleBanter(); break;
                        case SettingsRow::VIEW_DIARY:   enterDiary(); break;
                        case SettingsRow::BINGO:        enterBingo(); break;
                        case SettingsRow::DEX:          enterDex(); break;
                        case SettingsRow::CRYPTID_GUIDE:
                            state = AppState::CRYPTID_GUIDE;
                            transitionStart = now;
                            lastTouch = now;
                            break;
                        case SettingsRow::APPEARANCE:  uiSettingsOpenAppearance(true); break;
                        case SettingsRow::AURA:        Settings::toggleAura(); break;
                        case SettingsRow::DET_STYLE:   Settings::toggleDetXp(); break;
                        case SettingsRow::LAVA_LAMP:   Settings::toggleLavaLamp(); break;
                        case SettingsRow::SEASONAL:    Settings::toggleSeasonal(); break;
                        // FONTS: the page, then a slider per kind of text. The
                        // rows and the preview box redraw at the new size
                        // straight away.
                        case SettingsRow::FONTS:        uiSettingsOpenPage(SettingsPage::FONTS); break;
                        // ALERT CARD: its page. STYLE opens a live card to step
                        // through the styles with the arrows, the way OUTFIT does.
                        case SettingsRow::ALERT_CARD:   uiSettingsOpenPage(SettingsPage::ALERT_CARD); break;
                        case SettingsRow::ALERT_STYLE: {
                            Detection sample;
                            uiAlertMakeSample(sample);
                            enterAlert(sample);
                            uiAlertSetPreview(true);
                            break;
                        }
                        case SettingsRow::ALERT_MOTION: Settings::toggleAlertAnimate(); break;
                        case SettingsRow::ALERT_DESK:   Settings::toggleAlertSunset(); break;
                        case SettingsRow::FONT_MENUS:
                        case SettingsRow::FONT_TEXT:
                        case SettingsRow::FONT_BUTTONS:
                        case SettingsRow::FONT_BUBBLES:
                        case SettingsRow::FONT_XP:
                        case SettingsRow::FONT_PETS:
                            uiSettingsFontTap(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height());
                            break;
                        // From a sub-page, up a level; from the main list, out.
                        case SettingsRow::BACK:
                            if (uiSettingsCurrentPage() != SettingsPage::MAIN) uiSettingsOpenPage(uiSettingsParentPage());
                            else                                               enterClear();
                            break;
                        default: break;
                    }
                }
                gestureActive = false;
            }
            break;
        }
#if SQUACH_MESH
        case AppState::MESH_PHRASE: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiMeshPhraseTick(t, now, engine, advance); });
            if (touchJustDown) uiMeshPhraseTouch(tp.x, tp.y);
            if (uiMeshPhraseDone()) enterMeshMenu();
            break;
        }
        case AppState::MESH_COMPOSE: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiMeshComposeTick(t, now, engine, advance); });
            // Sent or not, back to the main screen -- that is where the
            // bubble's dots show it going out.
            if (touchJustDown) {
                const ComposeHit hit = uiMeshComposeTouch(tp.x, tp.y, now);
                // TYPE -- or EDIT on a typed message -- opens the keyboard,
                // carrying whatever is typed so far.
                if (hit == ComposeHit::TYPE) { enterPhoneMessage(uiMeshComposeTyped()); break; }
                // "?" replays the tutorial, which runs on the main screen.
                if (hit == ComposeHit::HELP) MeshTutor::start();
                if (hit != ComposeHit::NONE) enterClear();
            }
            break;
        }
        case AppState::MESH_WARN: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiMeshWarnTick(t, now, engine, advance); });
            if (touchJustDown) {
                switch (uiMeshWarnHitTest(*canvas, tp.x, tp.y)) {
                    case MeshWarnHit::YES:
                        Settings::setMeshConsent(true);
                        enterMeshMenu();
                        break;
                    // Nothing is stored on NO. Declining is not a decision
                    // worth remembering -- it just means not now.
                    case MeshWarnHit::NO: enterSettings(); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::MESH_MENU: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiMeshMenuTick(t, now, engine, advance); });
            if (touchJustDown && Theme::pinnedBackHit(tp.x, tp.y, canvas->width(), canvas->height())) {
                lastTouch = now;
                enterSettings();
                break;
            }
            if (touchJustDown) {
                switch (uiMeshMenuHitTest(*canvas, tp.x, tp.y,
                                          canvas->width(), canvas->height())) {
                    case MeshMenuRow::DETECT:   Settings::cycleMeshDetect();   break;
                    case MeshMenuRow::TRANSMIT: Settings::cycleMeshTransmit(); break;
                    case MeshMenuRow::MESSAGES:
                        Settings::toggleMessages();
                        // The first time they go on, the tutorial runs. It is
                        // marked seen as it STARTS, so skipping it counts; the
                        // "?" on the message screen replays it. Not in boring
                        // mode, which has no Squachy to visit.
                        if (Settings::messagesOn() && !Settings::meshTutorSeen() &&
                            !Settings::boringMode()) {
                            Settings::setMeshTutorSeen();
                            MeshTutor::start();
                            enterClear();
                        }
                        break;
                    case MeshMenuRow::HEADSUP:  Settings::toggleMeshHeadsUp(); break;
                    case MeshMenuRow::CROWD:    Settings::cycleMeshCrowd();    break;
                    case MeshMenuRow::SQUAD:    enterSquad(true);              break;
                    case MeshMenuRow::PHRASE:   enterMeshPhrase();             break;
                    case MeshMenuRow::NAME:     enterPhone();                  break;
                    case MeshMenuRow::BACK:     enterSettings();               break;
                    default: break;
                }
            }
            break;
        }
        case AppState::UPDATE: {
            // An update in progress owns the screen. Dimming, auto-lock and
            // the idle frame cap all run off lastTouch, so holding it at now
            // keeps all three away until it is over.
            if (OtaBle::state() != OtaBle::State::OFF || OtaWifi::state() != OtaWifi::State::OFF ||
                OtaCore::restartPending()) lastTouch = now;
            {
                // Without the frame buffer every draw lands on the panel as it
                // happens, so a full redraw each frame would flicker. Redraw
                // only when something on the screen would actually change.
                // A full repaint only when the screen changes to something
                // else; while a download runs, just the bar and its numbers,
                // painted over what is already there, four times a second.
                //
                // frameBufferOk was standing in for "the drawing is buffered",
                // and on the 3.5" those are not the same thing: the buffer
                // exists but every screen except the main one drew straight at
                // the panel, so this screen took the full-repaint branch and
                // repainted the glass itself, whole, every frame. That is the
                // flicker and the diagonal tear -- the panel was scanning out
                // rows while they were still being drawn. Through the bands it
                // is buffered like everything else, and a screen that is not
                // changing sends no rows at all.
                if (frameBufferOk) {
                    drawTwoBand([&](TFT_eSPI& t, bool) { uiUpdateTick(t, now); });
                } else {
                    static uint32_t lastKey = 0xFFFFFFFFUL, lastLive = 0;
                    const uint32_t key = ((uint32_t)OtaWifi::state() << 24) | ((uint32_t)OtaBle::state() << 20) |
                                         ((uint32_t)OtaWifi::netCount() << 1) |
                                         (OtaWifi::canTryAgain() ? 2u : 0u) | (OtaCore::restartPending() ? 1u : 0u);
                    if (key != lastKey) {
                        uiUpdateTick(*canvas, now, true);
                        lastKey  = key;
                        lastLive = now;
                    } else if (now - lastLive >= 250) {
                        uiUpdateTick(*canvas, now, false);
                        lastLive = now;
                    }
                }
            }
#if SQUACH_MESH
            autoUpdateTick(now);
#endif
            // touchJustDown, not the debounce timer: lastTouch is pinned above.
            if (touchJustDown) {
                int netIndex = -1;
                switch (uiUpdateHitTest(*canvas, tp.x, tp.y, &netIndex)) {
                    case UpdateHit::WIFI_START:
                        engine.startUpdateRadio();
                        if (!OtaWifi::begin()) {
                            engine.stopUpdateRadio();
                            Theme::showToast("CAN'T START UPDATE", updateRefusedWhy(), Theme::AMBER);
                        }
                        break;
                    case UpdateHit::NETWORK: {
                        const OtaWifi::Net* n = OtaWifi::net((uint8_t)netIndex);
                        if (!n) break;
                        const int8_t k = OtaWifi::savedIndexOf(n->ssid);
                        if (k >= 0) {
                            OtaWifi::connectSavedAt((uint8_t)k);
                        } else if (n->open) {
                            OtaWifi::connect(n->ssid, "", true);
                        } else {
                            enterWifiPass(n->ssid);
                        }
                        break;
                    }
                    case UpdateHit::RESCAN:    OtaWifi::rescan();   break;
                    case UpdateHit::INSTALL:   lendFrameToDownload(); OtaWifi::install(); break;
                    case UpdateHit::TRY_AGAIN: OtaWifi::tryAgain(); break;
                    case UpdateHit::BT_START:
                        // The radio first: NimBLE will not register the update
                        // service while a scan is still running.
                        engine.startUpdateRadio();
                        if (!OtaBle::begin()) {
                            engine.stopUpdateRadio();
                            Theme::showToast("CAN'T START UPDATE", "Leave and try again", Theme::AMBER);
                        }
                        break;
                    case UpdateHit::SWITCH:        uiUpdateAskSwitch(true);  break;
                    case UpdateHit::SWITCH_CANCEL: uiUpdateAskSwitch(false); break;
                    case UpdateHit::SWITCH_CONFIRM:
                        uiUpdateAskSwitch(false);
                        if (OtaCore::switchToOther() != OtaCore::Fail::NONE)
                            Theme::showToast("CAN'T SWITCH", "That version won't start", Theme::AMBER);
                        break;
                    case UpdateHit::CANCEL:
                    case UpdateHit::OK:
                        if (OtaWifi::state() != OtaWifi::State::OFF) {
                            // end() answers false now: nothing was handed
                            // back, so detection just starts again. It kept
                            // the true-means-restart answer from when an
                            // update cost the board its Bluetooth.
                            if (!OtaWifi::end()) engine.stopUpdateRadio();
                        } else {
                            OtaBle::end();
                            engine.stopUpdateRadio();
                        }
                        uiUpdateInit(*canvas);
                        break;
                    case UpdateHit::BACK:
                        enterSettings();
                        uiSettingsOpenPage(SettingsPage::SYSTEM);
                        break;
#if SQUACH_MESH
                    case UpdateHit::SQUAD_START: enterSquadUpdate(); break;
#endif
                    default: break;
                }
            }
            break;
        }
        case AppState::WIFI_PASS: {
            // Still inside update mode, with detection paused: the same pin on
            // lastTouch keeps auto-lock from taking the screen mid-password.
            lastTouch = now;
            // The board redraws only what changed, so it is the same with the
            // frame buffer and without it (given up for a download).
            drawTwoBand([&](TFT_eSPI& t, bool) {
#if   SQW_PUSH_ASYNC
                // Two frames taking turns (see pushFrame()): a key redrawn in
                // one is still the old key in the other, and SHIFT flipped
                // the board between capitals and lower case every frame
                // (issue #52, the C5, adding a network from WIFI NETWORKS --
                // update mode has given the frames up, so it never showed
                // there). Everything, every frame, while the frames exist.
                if (frameBufferOk) uiWifiPassRedrawAll();
#endif
                uiWifiPassTick(t, now);
            });
            if (touchJustDown)    uiWifiPassTouch(tp.x, tp.y, now, WifiPassTouch::DOWN);
            else if (tp.valid)    uiWifiPassTouch(tp.x, tp.y, now, WifiPassTouch::MOVE);
            else if (touchJustUp) uiWifiPassTouch(tp.x, tp.y, now, WifiPassTouch::UP);
            const WifiPassResult r = uiWifiPassResult();
            if (s_alertTyping != AlertTyping::NONE) {
                if (r != WifiPassResult::NONE) myAlertsTyped(r);
            } else if (r == WifiPassResult::OK && s_passForNets) {
                s_passForNets = false;
                const bool ok = OtaWifi::saveNetwork(uiWifiPassSsid(), uiWifiPassText());
                uiWifiPassClear();
                Theme::showToast(ok ? "SAVED" : "LIST FULL", ok ? "Checked at the next boot" : "Remove one first",
                                 ok ? Theme::CYAN : Theme::AMBER);
                enterWifiNets();
            } else if (r == WifiPassResult::BACK && s_passForNets) {
                s_passForNets = false;
                uiWifiPassClear();
                enterWifiNets();
            } else if (r == WifiPassResult::OK) {
                OtaWifi::connect(uiWifiPassSsid(), uiWifiPassText(), true);
                uiWifiPassClear();
                enterUpdate();
            } else if (r == WifiPassResult::BACK) {
                uiWifiPassClear();
                enterUpdate();
            }
            break;
        }
        case AppState::WIFI_NETS: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiWifiNetsTick(t, now); });
            if (touchJustDown) {
                int row = -1;
                switch (uiWifiNetsHit(*canvas, tp.x, tp.y, &row)) {
                    case WifiNetsHit::ROW: uiWifiNetsSelect(row); break;
                    case WifiNetsHit::USE: {
                        const int s = uiWifiNetsSelected();
                        if (s >= 0 && s < OtaWifi::savedCount()) {
                            OtaWifi::useSaved((uint8_t)s);
                            Theme::showToast("TRIED FIRST", OtaWifi::savedSsidAt((uint8_t)s), Theme::CYAN);
                        }
                        break;
                    }
                    case WifiNetsHit::REMOVE: {
                        const int s = uiWifiNetsSelected();
                        if (s >= 0 && s < OtaWifi::savedCount()) {
                            OtaWifi::removeSaved((uint8_t)s);
                            uiWifiNetsSelect(OtaWifi::savedCount() ? (int)OtaWifi::savedUse() : -1);
                            Theme::showToast("REMOVED", nullptr, Theme::CYAN);
                        }
                        break;
                    }
                    case WifiNetsHit::ADD:
                        if (OtaWifi::savedCount() >= OtaWifi::SAVED_MAX)
                            Theme::showToast("LIST FULL", "Remove one first", Theme::AMBER);
                        else
                            enterWifiAdd();
                        break;
                    case WifiNetsHit::BACK: enterSettings(); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::MY_ALERTS: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiMyAlertsTick(t, now); });
            if (touchJustDown) {
                int slot = -1;
                const int sel = uiMyAlertsSelected();
                const bool haveSel = sel >= 0 && MyAlerts::used((uint8_t)sel);
                switch (uiMyAlertsHit(*canvas, tp.x, tp.y, &slot)) {
                    case MyAlertsHit::ROW: uiMyAlertsSelect(slot); break;
                    case MyAlertsHit::ADD:
                        if (MyAlerts::count() >= MyAlerts::MAX)
                            Theme::showToast("LIST FULL", "Remove one first", Theme::AMBER);
                        else
                            enterAlertKeyboard(AlertTyping::PATTERN, "WIFI NAME TO WATCH", "* = anything, ? = one",
                                               "", MyAlerts::PAT_MAX, false);
                        break;
                    case MyAlertsHit::LABEL:
                        if (haveSel) {
                            s_alertSlot = (uint8_t)sel;
                            enterAlertKeyboard(AlertTyping::RELABEL, "LABEL FOR", MyAlerts::pattern((uint8_t)sel),
                                               MyAlerts::label((uint8_t)sel), MyAlerts::LABEL_MAX, true);
                        }
                        break;
                    case MyAlertsHit::REMOVE:
                        if (haveSel) {
                            MyAlerts::remove((uint8_t)sel);
                            uiMyAlertsSelect(MyAlerts::nth(0));
                            Theme::showToast("REMOVED", nullptr, Theme::CYAN);
                        }
                        break;
                    case MyAlertsHit::BACK: enterSettings(); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::WIFI_ADD: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiWifiAddTick(t, now, engine); });
            if (touchJustDown) {
                int row = -1;
                switch (uiWifiAddHit(*canvas, tp.x, tp.y, engine, &row)) {
                    case WifiAddHit::ROW: {
                        char ssid[33];
                        snprintf(ssid, sizeof ssid, "%s", engine.rawWifiSsid((uint8_t)row));
                        const bool open = engine.rawWifiOpen((uint8_t)row);
                        engine.stopRawScan();
                        if (!ssid[0]) {
                            Theme::showToast("HIDDEN NETWORK", "No name to save", Theme::AMBER);
                            enterWifiNets();
                        } else if (open) {
                            const bool ok = OtaWifi::saveNetwork(ssid, "");
                            Theme::showToast(ok ? "SAVED" : "LIST FULL", ok ? "Open network" : "Remove one first",
                                             ok ? Theme::CYAN : Theme::AMBER);
                            enterWifiNets();
                        } else {
                            s_passForNets = true;
                            enterWifiPass(ssid);
                        }
                        break;
                    }
                    case WifiAddHit::RESCAN: engine.stopRawScan(); engine.startRawWifiScan(); break;
                    case WifiAddHit::BACK:   engine.stopRawScan(); enterWifiNets(); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::NUDGE: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiNudgeTick(t, now, engine); });
            lastTouch = now;     // no dimming, no auto-lock, mid-count
            NudgeHit hit = NudgeHit::NONE;
            if (touchJustDown) hit = uiNudgeHit(*canvas, tp.x, tp.y);
            if (hit == NudgeHit::SKIP) { Serial.println("[nudge] skipped"); enterClear(); break; }
            if (hit == NudgeHit::NOW || uiNudgeSecondsLeft(now) <= 0) startNudgedUpdate();
            break;
        }
        case AppState::SQUAD_UPDATE: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiSquadUpdateTick(t, now, engine); });
            if (touchJustDown) {
                switch (uiSquadUpdateHit(*canvas, tp.x, tp.y)) {
                    case SquadUpdateHit::SHARE: uiSquadUpdateToggleShare(); break;
                    case SquadUpdateHit::SEND: {
                        uint8_t ver[3] = { 0, 0, 0 };
                        MeshMsg::parseVersion(OtaCore::runningVersion(), ver);
                        char ssid[33] = "", pass[65] = "";
                        const int8_t share = uiSquadUpdateShareIndex();
                        if (uiSquadUpdateShareWifi() && share >= 0) {
                            snprintf(ssid, sizeof ssid, "%s", OtaWifi::savedSsidAt((uint8_t)share));
                            OtaWifi::savedPassAt((uint8_t)share, pass, sizeof pass);
                        }
                        const MeshTalk::Send r = MeshTalk::sendNudge(ver, ssid[0] ? ssid : nullptr, pass, now);
                        memset(pass, 0, sizeof pass);
                        uiSquadUpdateSent(r == MeshTalk::Send::OK, now);
                        if (r == MeshTalk::Send::NOT_READY)    Theme::showToast("CAN'T SEND", "Messages need a phrase first", Theme::AMBER);
                        else if (r == MeshTalk::Send::TRANSMIT_OFF) Theme::showToast("CAN'T SEND", "Turn TRANSMIT on in SquachMesh", Theme::AMBER);
                        else if (r != MeshTalk::Send::OK)      Theme::showToast("CAN'T SEND", "WiFi password too long to share", Theme::AMBER);
                        break;
                    }
                    case SquadUpdateHit::BACK: engine.stopRawScan(); enterUpdate(); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::INVITE: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiInviteTick(t, now, engine); });
            lastTouch = now;
            // A confirmed finish -- YOU'RE IN on one board, ADDED on the
            // other -- shows for a few seconds and then gets out of the
            // way, the same on both sides. Anything unconfirmed or failed
            // waits to be read.
            {
                const MeshTalk::InviteState st = MeshTalk::inviteState();
                const bool happy = st == MeshTalk::InviteState::JOINED ||
                                   (st == MeshTalk::InviteState::DONE && MeshTalk::inviteConfirmed());
                if (happy && now - MeshTalk::inviteSince() > 4000) {
                    MeshTalk::inviteCancel();
                    enterClear();
                    break;
                }
            }
            if (touchJustDown) {
                switch (uiInviteHit(*canvas, tp.x, tp.y)) {
                    case InviteHit::ACCEPT: {
                        const MeshTalk::Send r = MeshTalk::inviteAccept(now);
                        if (r == MeshTalk::Send::TRANSMIT_OFF) {
                            Theme::showToast("CAN'T ANSWER", "Turn TRANSMIT on in SquachMesh", Theme::AMBER);
                            MeshTalk::inviteCancel();
                            enterClear();
                        }
                        break;
                    }
                    case InviteHit::DECLINE: MeshTalk::inviteDecline(); enterClear(); break;
                    case InviteHit::MATCH:   MeshTalk::inviteConfirm(now); break;
                    case InviteHit::NOMATCH: MeshTalk::inviteCancel(); Theme::showToast("INVITE STOPPED", "The digits did not match", Theme::AMBER); enterClear(); break;
                    case InviteHit::CANCEL:  MeshTalk::inviteCancel(); enterClear(); break;
                    case InviteHit::SHOW:    break;     // the screen shows the phrase itself
                    case InviteHit::BACK:
                        // Leaving a finished or failed invite clears it; leaving
                        // SENDING lets the phrase finish its time on the air.
                        if (MeshTalk::inviteState() != MeshTalk::InviteState::SENDING) MeshTalk::inviteCancel();
                        enterClear();
                        break;
                    default: break;
                }
            }
            break;
        }
        case AppState::SQUAD: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiSquadTick(t, now, engine, advance); });
            if (touchJustDown && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                switch (uiSquadTouch(tp.x, tp.y, now)) {
                    case SquadHit::BACK:    if (uiSquadRosterMode()) enterMeshMenu(); else enterClear(); break;
                    // Back to the main screen to watch the swap happen.
                    case SquadHit::INVITED: enterClear(); break;
                    case SquadHit::REPLY:   enterMeshCompose(); break;
                    case SquadHit::SEND:    enterMeshCompose(); break;
                    // A fox hunt: their board is the target, the HUNT gauge the
                    // receiver. Already hunting them: just go to the gauge.
                    case SquadHit::HUNT: {
                        const uint8_t* mac = uiSquadSelectedMac();
                        if (!mac) break;
                        if (!engine.isHunted(mac, true)) engine.huntBle(mac, uiSquadSelectedName());
                        enterHunt();
                        break;
                    }
                    case SquadHit::ADD: {
                        const uint8_t* mac = uiSquadSelectedMac();
                        if (!mac) break;
                        const MeshTalk::Send r = MeshTalk::inviteStart(mac, uiSquadSelectedName(), now);
                        if (r == MeshTalk::Send::OK)            enterInvite();
                        else if (r == MeshTalk::Send::NOT_READY) Theme::showToast("NO PHRASE TO SHARE", "Set one under SQUACHMESH first", Theme::AMBER);
                        else if (r == MeshTalk::Send::TRANSMIT_OFF) Theme::showToast("CAN'T SEND", "Turn TRANSMIT on in SquachMesh", Theme::AMBER);
                        else                                     Theme::showToast("CAN'T START", "Try again in a moment", Theme::AMBER);
                        break;
                    }
                    default: break;
                }
            }
            break;
        }
        case AppState::PHONE: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiPhoneTick(t, now, engine, advance); });
            // All three edges of a touch, not just the press. The payphone
            // keypad still acts on the press and ignores the rest; the
            // QWERTY board previews on the press, follows the finger, and
            // types on the release -- see ui_phone.h. Both come through here
            // because the choice between them is a setting the screen reads,
            // not a different screen.
            //
            // The wake-tap swallow near the top of loop() clears tp.valid and
            // both edges for the whole gesture, so a touch that only woke the
            // display reaches none of these.
            if (touchJustDown)    uiPhoneTouch(tp.x, tp.y, now, PhoneTouch::DOWN);
            else if (tp.valid)    uiPhoneTouch(tp.x, tp.y, now, PhoneTouch::MOVE);
            else if (touchJustUp) uiPhoneTouch(tp.x, tp.y, now, PhoneTouch::UP);
            // Back to where it was opened from, not to Settings.
            if (uiPhoneDone()) {
                // A message goes back to the message screen to be read over
                // before it is sent; a name goes back to the menu it came from.
                if (uiPhoneMessageMode()) {
                    const char* m = uiPhoneMessage();
                    enterMeshCompose();
                    if (m && m[0]) uiMeshComposeSetTyped(m);
                } else {
                    enterMeshMenu();
                }
            }
            break;
        }
#endif
        case AppState::IGNORE_LIST: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiIgnoreListTick(t, now); });
            // Same drag-to-scroll / act-on-release gesture the detection
            // filter uses: committing on press would make a swipe that
            // starts on a REMOVE button fire it before the drag is
            // recognised as a scroll.
            static bool ilActive = false, ilMoved = false;
            static int  ilStartX = 0, ilStartY = 0, ilLastY = -1;
            if (touchJustDown) {
                ilActive = true; ilMoved = false;
                ilStartX = tp.x; ilStartY = tp.y; ilLastY = tp.y;
            }
            if (tp.valid && ilActive) {
                int dy = tp.y - ilLastY;
                if (abs(dy) > 10) {
                    ilMoved = true;
                    uiIgnoreListScroll(dy > 0 ? -1 : 1);
                    ilLastY = tp.y;
                }
            }
            if (touchJustUp && ilActive) {
                if (!ilMoved && Theme::pinnedBackHit(ilStartX, ilStartY, tft.width(), tft.height())) {
                    ilActive = false;
                    lastTouch = now;
                    enterSettings();
                    break;
                }
                if (!ilMoved) {
                    uint8_t hit = uiIgnoreListHitRemove(*canvas, ilStartX, ilStartY,
                                                        tft.width(), tft.height());
                    if (hit != 0xFF) {
                        lastTouch = now;
                        const uint8_t* mac = IgnoreList::macAt(hit);
                        if (mac) {
                            // Copy first: remove() backfills the hole with
                            // the last entry, so the pointer it was read
                            // from stops meaning what it meant.
                            uint8_t tmp[6];
                            memcpy(tmp, mac, 6);
                            IgnoreList::remove(tmp);
                            uiIgnoreListScroll(0);   // re-clamp after shrink
                        }
                    }
                }
                ilActive = false;
            }
            break;
        }
        case AppState::DETECTION_FILTER: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiDetFilterTick(t, now, engine); });
            // Same drag-to-scroll / tap-on-release-to-toggle gesture
            // the Settings screen above uses, and for the same reason:
            // committing on press would make a swipe that starts on a
            // row toggle it before the drag is recognized as a scroll.
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            static int  lastY = -1;
            static uint32_t gestureDownMs = 0;
            if (touchJustDown) {
                gestureActive = true;
                gestureMoved  = false;
                gestureStartX = tp.x;
                gestureStartY = tp.y;
                lastY = tp.y;
                gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiDetFilterScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS && Theme::pinnedBackHit(gestureStartX, gestureStartY, tft.width(), tft.height())) {
                    gestureActive = false;
                    lastTouch = now;
                    enterSettings();
                    break;
                }
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS) {
                    lastTouch = now;
                    DetectionType hit = uiDetFilterHitTest(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height());
                    // iBeacons ask first, on the way ON only: see
                    // ui_beaconwarn.h for why this one type does.
                    if (hit == DetectionType::IBEACON && !Settings::typeEnabled(hit)) enterBeaconWarn();
                    else if (hit != DetectionType::COUNT) Settings::toggleType(hit);
                }
                gestureActive = false;
            }
            break;
        }
        case AppState::BEACON_WARN: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiBeaconWarnTick(t, now, engine, advance); });
            if (touchJustDown) {
                switch (uiBeaconWarnHitTest(*canvas, tp.x, tp.y)) {
                    case BeaconWarnHit::ENABLE:
                        if (!Settings::typeEnabled(DetectionType::IBEACON))
                            Settings::toggleType(DetectionType::IBEACON);
                        enterDetFilter(true);
                        break;
                    case BeaconWarnHit::KEEP_OFF: enterDetFilter(true); break;
                    default: break;
                }
            }
            break;
        }
        case AppState::SECURITY: {
            drawTwoBand([&](TFT_eSPI& t, bool) {
                uiSecurityTick(t, now, engine);
                Theme::drawToast(t, now);
            });
            // The same drag-to-scroll, act-on-release gesture as POWER SAVER.
            static bool gestureActive = false, gestureMoved = false;
            static int  gestureStartX = 0, gestureStartY = 0, lastY = -1;
            static uint32_t gestureDownMs = 0;
            if (touchJustDown) {
                gestureActive = true; gestureMoved = false;
                gestureStartX = tp.x; gestureStartY = tp.y; lastY = tp.y; gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) { gestureMoved = true; uiSecurityScroll(dy > 0 ? -1 : 1); lastY = tp.y; }
            }
            if (touchJustUp && gestureActive) {
                gestureActive = false;
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS && Theme::pinnedBackHit(gestureStartX, gestureStartY, tft.width(), tft.height())) {
                    lastTouch = now;
                    enterSettings();
                    break;
                }
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS) {
                    lastTouch = now;
                    const bool on = Security::enabled();
                    // Everything below PIN LOCK is inert until a PIN exists,
                    // and PIN LENGTH is inert once one does -- the row draws
                    // dim to match.
                    switch (uiSecurityHitTest(*canvas, gestureStartX, gestureStartY, tft.width(), tft.height())) {
                        case SecurityRow::PIN_LOCK:
                            startPinFlow(on ? PinFlow::OFF_VERIFY : PinFlow::SET_NEW);
                            break;
                        case SecurityRow::PIN_LENGTH:
                            if (!on) {
                                const Security::PinLen n = Security::pinLen();
                                Security::setPinLength(n == Security::PinLen::FOUR ? Security::PinLen::SIX
                                                     : n == Security::PinLen::SIX  ? Security::PinLen::EIGHT
                                                                                   : Security::PinLen::FOUR);
                            }
                            break;
                        case SecurityRow::CHANGE_PIN:   if (on) startPinFlow(PinFlow::CHANGE_CUR); break;
                        case SecurityRow::DURESS_PIN:
                            if (on) startPinFlow(Security::hasDuress() ? PinFlow::DURESS_OFF : PinFlow::DURESS_CUR);
                            break;
                        case SecurityRow::AUTO_LOCK:    if (on) Security::cycleAutoLock(); break;
                        case SecurityRow::LOCK_AT_BOOT: if (on) Security::setLockAtBoot(!Security::lockAtBoot()); break;
                        case SecurityRow::WIPE_ON_FAIL: if (on) Security::setWipeOnFail(!Security::wipeOnFail()); break;
                        case SecurityRow::LOCK_ALERTS:  if (on) Security::cycleLockAlerts(); break;
                        case SecurityRow::REMOTE_UPDATE: Settings::toggleRemoteUpdate(); break;
                        default: break;
                    }
                }
            }
            break;
        }
        case AppState::PIN_ENTRY: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiPhoneTick(t, now, engine, advance); });
            if (touchJustDown) uiPhoneTouch(tp.x, tp.y, now, PhoneTouch::DOWN);
            if (!uiPhoneDone()) break;
            if (!uiPhonePinReady()) { memset(s_pinFirst, 0, sizeof s_pinFirst); enterSecurity(); break; }   // BACK
            char d[9];
            strncpy(d, uiPhonePinDigits(), sizeof d - 1);
            d[sizeof d - 1] = '\0';
            const bool same = strcmp(d, s_pinFirst) == 0;
            bool done = false;
            switch (s_pinFlow) {
                case PinFlow::SET_NEW:
                case PinFlow::CHANGE_NEW:
                    if (Security::isDuress(d)) { startPinFlow(s_pinFlow, "THAT IS THE DURESS PIN"); break; }
                    memcpy(s_pinFirst, d, sizeof s_pinFirst);
                    startPinFlow(s_pinFlow == PinFlow::SET_NEW ? PinFlow::SET_AGAIN : PinFlow::CHANGE_AGAIN);
                    break;
                case PinFlow::SET_AGAIN:
                case PinFlow::CHANGE_AGAIN: {
                    const bool first = (s_pinFlow == PinFlow::SET_AGAIN);
                    if (!same) { startPinFlow(first ? PinFlow::SET_NEW : PinFlow::CHANGE_NEW, "DIDN'T MATCH - AGAIN"); break; }
                    Security::setPin(s_pinFirst);
                    // Said once, where it is set: what the lock is for, and
                    // what it is not.
                    if (first) Theme::showToast("PIN LOCK ON", "Snoops, not USB cables", Theme::AMBER);
                    else       Theme::showToast("PIN CHANGED", nullptr, Theme::GREEN);
                    done = true;
                    break;
                }
                case PinFlow::OFF_VERIFY:
                    if (!Security::verify(d)) { startPinFlow(PinFlow::OFF_VERIFY, "WRONG - CURRENT PIN"); break; }
                    Security::disable();
                    Theme::showToast("PIN LOCK OFF", nullptr, Theme::AMBER);
                    done = true;
                    break;
                case PinFlow::CHANGE_CUR:
                case PinFlow::DURESS_CUR:
                    if (!Security::verify(d)) { startPinFlow(s_pinFlow, "WRONG - CURRENT PIN"); break; }
                    startPinFlow(s_pinFlow == PinFlow::CHANGE_CUR ? PinFlow::CHANGE_NEW : PinFlow::DURESS_NEW);
                    break;
                case PinFlow::DURESS_NEW:
                    if (Security::verify(d)) { startPinFlow(PinFlow::DURESS_NEW, "MUST DIFFER FROM PIN"); break; }
                    memcpy(s_pinFirst, d, sizeof s_pinFirst);
                    startPinFlow(PinFlow::DURESS_AGAIN);
                    break;
                case PinFlow::DURESS_AGAIN:
                    if (!same) { startPinFlow(PinFlow::DURESS_NEW, "DIDN'T MATCH - AGAIN"); break; }
                    Security::setDuress(s_pinFirst);
                    Theme::showToast("DURESS PIN SET", "Wipes, then unlocks", Theme::RED);
                    done = true;
                    break;
                case PinFlow::DURESS_OFF:
                    if (!Security::verify(d)) { startPinFlow(PinFlow::DURESS_OFF, "WRONG - CURRENT PIN"); break; }
                    Security::clearDuress();
                    Theme::showToast("DURESS PIN OFF", nullptr, Theme::AMBER);
                    done = true;
                    break;
            }
            memset(d, 0, sizeof d);
            if (done) { memset(s_pinFirst, 0, sizeof s_pinFirst); enterSecurity(); }
            break;
        }
        case AppState::LOCKED: {
            // Detection runs on underneath, and ALERTS WHEN LOCKED decides how
            // much of a new one reaches the glass. The same test CLEAR makes.
            {
                const Security::LockAlerts la = Security::lockAlerts();
                const Detection* latest = freshCatch(now);
                if (la != Security::LockAlerts::NONE && latest &&
                    latest->conf >= Settings::minConfidence() && !IgnoreList::silenced(latest->mac) &&
                    alertMayInterrupt(*latest)) {
                    uiAlertSetRedacted(la == Security::LockAlerts::TYPE_ONLY);
                    enterAlert(*latest);
                    break;
                }
                if (la == Security::LockAlerts::FULL && engine.watchHitPending()) { enterWatchAlert(); break; }
            }
            const uint32_t wait = Security::lockoutRemainingMs(now);
            static char waitMsg[24];
            if (wait) {
                snprintf(waitMsg, sizeof waitMsg, "WAIT %lu s", (unsigned long)((wait + 999) / 1000));
                uiPhonePinWait(waitMsg);
            } else {
                uiPhonePinWait(nullptr);
            }
#if SQUACH_MESH
            uiPhonePinPrompt(MeshTalk::inbox().unread ? "LOCKED - NEW MESSAGE" : "LOCKED");
#endif
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiPhoneTick(t, now, engine, advance); });
            if (touchJustDown) uiPhoneTouch(tp.x, tp.y, now, PhoneTouch::DOWN);
            if (uiPhonePinForgot()) {
                // A forgotten PIN: every secret goes, and the PIN with it, and
                // the board comes back unlocked. Settings and outfits stay.
                Security::disable();
                performWipe(WipeBoot::UNLOCKED);
                break;
            }
            if (uiPhoneDone() && uiPhonePinReady()) {
                switch (Security::check(uiPhonePinDigits(), now)) {
                    case Security::Check::OK:
                        uiAlertSetRedacted(false);
                        enterClear();
                        break;
                    case Security::Check::DURESS: performWipe(WipeBoot::UNLOCKED); break;
                    case Security::Check::WIPED:  performWipe(WipeBoot::LOCKED);   break;
                    default:                      uiPhonePinReject();              break;
                }
            }
            break;
        }
        case AppState::POWER_SAVER: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiPowerTick(t, now, engine); });
            // Same drag-to-scroll, commit-on-release gesture the Settings and
            // type-filter lists use, and for the same reason: committing on
            // press turns a swipe that happens to start on a row into a
            // toggle before the drag is ever recognised as a scroll.
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            static int  lastY = -1;
            static uint32_t gestureDownMs = 0;
            if (touchJustDown) {
                gestureActive = true; gestureMoved = false;
                gestureStartX = tp.x; gestureStartY = tp.y; lastY = tp.y; gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiPowerScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS && Theme::pinnedBackHit(gestureStartX, gestureStartY, tft.width(), tft.height())) {
                    gestureActive = false;
                    lastTouch = now;
                    enterSettings();
                    break;
                }
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS) {
                    lastTouch = now;
                    PowerRow hit = uiPowerHitTest(*canvas, gestureStartX, gestureStartY,
                                                  tft.width(), tft.height());
                    switch (hit) {
                        case PowerRow::ENABLED:
                            Settings::togglePowerSaver();
                            // Turning it off has to undo whatever it was
                            // doing, immediately and on this frame -- leaving
                            // a dimmed screen behind after switching the
                            // feature off would read as a bug.
                            applyCpuClock();
                            if (s_screenDimmed) { s_screenDimmed = false; applyBrightness(); }
                            break;
                        case PowerRow::SCREEN_TIMEOUT: Settings::cycleScreenTimeout(); break;
                        case PowerRow::DIM_LEVEL:
                            // Left half darker, right half brighter, the same
                            // split the BRIGHTNESS row uses.
                            Settings::adjustDimLevel(gestureStartX < tft.width() / 2 ? -8 : 8);
                            if (s_screenDimmed) applyBrightness();   // show it live
                            break;
                        case PowerRow::IDLE_FPS:      Settings::cycleIdleFps(); break;
                        case PowerRow::IDLE_AFTER:    Settings::cycleIdleAfter(); break;
                        case PowerRow::CPU_CLOCK:
                            Settings::cycleCpuMhz();
                            applyCpuClock();
                            break;
                        case PowerRow::WAKE_ON_ALERT: Settings::toggleWakeOnAlert(); break;
                        default: break;
                    }
                }
                gestureActive = false;
            }
            break;
        }
        case AppState::STATUS_LIGHT: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiLightTick(t, now, engine); });
            static bool gestureActive = false;
            static bool gestureMoved  = false;
            static int  gestureStartX = 0, gestureStartY = 0;
            static int  lastY = -1;
            static uint32_t gestureDownMs = 0;
            if (touchJustDown) {
                gestureActive = true; gestureMoved = false;
                gestureStartX = tp.x; gestureStartY = tp.y; lastY = tp.y; gestureDownMs = now;
            }
            if (tp.valid && gestureActive) {
                int dy = tp.y - lastY;
                if (abs(dy) > 10) {
                    gestureMoved = true;
                    uiLightScroll(dy > 0 ? -1 : 1);
                    lastY = tp.y;
                }
            }
            if (touchJustUp && gestureActive) {
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS && Theme::pinnedBackHit(gestureStartX, gestureStartY, tft.width(), tft.height())) {
                    gestureActive = false;
                    lastTouch = now;
                    enterSettings();
                    uiSettingsOpenAppearance(true);
                    break;
                }
                if (!gestureMoved && now - gestureDownMs <= TAP_MAX_MS) {
                    lastTouch = now;
                    LightRow hit = uiLightHitTest(*canvas, gestureStartX, gestureStartY,
                                                  tft.width(), tft.height());
                    switch (hit) {
                        case LightRow::ENABLED:    Settings::toggleLight(); break;
                        case LightRow::ALERTS:     Settings::toggleLightAlerts(); break;
                        case LightRow::MESSAGES:   Settings::toggleLightMessages(); break;
                        case LightRow::IDLE:       Settings::cycleLightIdle(); break;
                        case LightRow::IDLE_COLOR: Settings::cycleLightColor(); break;
                        case LightRow::BRIGHTNESS: Settings::cycleLightBrightness(); break;
                        case LightRow::TEST:       StatusLight::test(now); break;
                        default: break;
                    }
                }
                gestureActive = false;
            }
            break;
        }
        case AppState::DESK: {
            Settings::deskActive(true);
            // The same late news as on the main screen (see CLEAR). An alert
            // already takes the desk over a focus block, so this may too, and
            // LATER comes back here: deskActive stays set through the window.
            if (now - transitionStart > 1500 && OtaCore::takeAvailableNotice()) {
                enterSysProps();
                break;
            }
            // The same test CLEAR makes. The answer is DESK ALERT's: a small
            // card beside the clock (the default) or a big one, with Squachy's
            // reaction, or the full ALERT screen.
            {
                const Detection* latest = freshCatch(now);
                if (latest &&
                    latest->conf >= Settings::minConfidence() && !IgnoreList::silenced(latest->mac) &&
                    alertMayInterrupt(*latest)) {
                    lastAlertType = latest->type;
                    if (Settings::deskAlertFull()) {
                        // DESK ALERT = FULL SCREEN: straight to the ALERT screen, as CLEAR
                        // does. Squachy hears about the catch when that screen closes, as
                        // on CLEAR: telling him here too counted every catch twice.
                        uiAlertSetRedacted(false);
                        enterAlert(*latest);
                        break;
                    }
                    squachyCatch(latest->type, latest->mac, latest->hits, latest->rssi, latest->conf);
                    uiDeskAlert(*latest, now);
                }
            }
            // The toast goes inside: anything drawn after the bands are
            // pushed would land straight on the panel again, over the top of
            // what was just sent, and flicker on its own.
            drawTwoBand([&](TFT_eSPI& t, bool advance) {
                uiDeskTick(t, now, engine, advance);
                Theme::drawToast(t, now);
            });
            // A fresh press only. A finger still down from the screen before
            // -- LATER on the update window opens the desk under it -- used to
            // land on BACK or the timer the moment the debounce ran out.
            if (touchJustDown && tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                // The same edge slivers CLEAR uses, below the title bar and
                // above the buttons: left edge back, right edge forward.
                const int ez = tft.width() / 10;
                const bool edge = (tp.x < ez || tp.x >= tft.width() - ez) && tp.y >= 16 &&
                                  tp.y < Theme::computeButtonBar(tft.width(), tft.height()).y;
                // The alert card first: the BIG CARD covers the squad message
                // box, and a tap on it meant for the alert would otherwise only
                // mark the message read.
                if (uiDeskHitAlert(tp.x, tp.y, now)) {
                    lastTouch = now;
                    uiAlertSetRedacted(false);
                    enterAlert(*uiDeskAlertDetection());
                } else if (uiDeskHitMessage(tp.x, tp.y)) {
                    lastTouch = now;
                } else if (uiDeskHitBack(tp.x, tp.y, tft.width(), tft.height())) {
                    // MODE: the step after the desk is TERMINAL MODE, on the main
                    // screen (not the settings it may have come through).
                    lastTouch = now;
                    if (!Settings::boringMode()) Settings::toggleBoringMode();
                    enterClear();
                    Theme::showToast("TERMINAL MODE", "MODE again for Squachy", Theme::GREEN);
                } else if (uiDeskHitSettings(tp.x, tp.y, tft.width(), tft.height())) {
                    // The desk's own page in Settings, and back to the desk on
                    // the way out. (The title bar's icon opens the main list.)
                    lastTouch = now;
                    s_backToDesk = true;
                    enterSettings();
                    uiSettingsOpenPage(SettingsPage::DESK);
                } else if (uiDeskHitTimer(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    uiDeskTapTimer(now);
                } else if (touchJustDown && uiDeskHitClockEdge(tp.x, tp.y) != 0) {
                    // The clock's own background turns over the same way the
                    // scene's does: right fifth forward, left fifth back.
                    lastTouch = now;
                    if (uiDeskHitClockEdge(tp.x, tp.y) > 0) Settings::cycleClockBackdrop();
                    else                                    Settings::cyclePrevClockBackdrop();
                    Theme::showToast(Settings::clockBackdropName(), "CLOCK BG", Theme::CYAN);
                } else if (edge && touchJustDown && !Settings::backgroundLocked()) {
                    lastTouch = now;
                    if (tp.x < ez) Settings::cyclePrevDeskBackground();
                    else           Settings::cycleDeskBackground();
                    Theme::showToast(Settings::backgroundName(Settings::background()), "DESK BACKGROUND", Theme::CYAN);
                }
            }
            break;
        }
        case AppState::DIAGNOSTICS: {
            DiagnosticsInfo info;
            {
                int16_t a = 0, b = 0;
                info.hasRaw = true;
                info.rawTouching = sampleTouchRaw(a, b);
                info.rawA = a;
                info.rawB = b;
                info.usingSavedCal = s_calSource == CalSource::SAVED;
                info.calSource = s_calSource == CalSource::SAVED     ? "saved"
                               : s_calSource == CalSource::OLD_SAVED ? "older firmware's"
                                                                     : "compiled-in default";
                // What the panel's top-left and bottom-right corners read
                // as, raw -- the old min/max pairs, for a Fit.
                float a0 = 0, b0 = 0, a1 = 0, b1 = 0;
                TouchFit::toRaw(s_touchFit, 0, 0, a0, b0);
                TouchFit::toRaw(s_touchFit, s_touchFit.w0, s_touchFit.h0, a1, b1);
                info.calA0 = (int16_t)lroundf(a0); info.calA1 = (int16_t)lroundf(a1);
                info.calB0 = (int16_t)lroundf(b0); info.calB1 = (int16_t)lroundf(b1);
            }
            info.usingCapTouch = usingCapTouch;
#if   defined(TOUCH_ON_DISPLAY_BUS)
            info.boardName = "AWOK";
#else
            info.boardName = "cyd";
#endif
            info.touchValid = tp.valid;
            info.mappedX = tp.x;
            info.mappedY = tp.y;
            info.crash   = g_lastCrash;
            info.pushUs  = s_pushUsAvg;
            info.frameUs = s_frameUsAvg;
            info.bgUs    = Theme::backgroundUs();
            info.lastScreenName = s_lastScreenName;
            info.lastScreenUs   = s_lastScreenUs;
            info.freeHeap = ESP.getFreeHeap();
            info.largestBlock = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
#if defined(CYD_GPS)
            {
                const Gnss::Fix& f = Gnss::fix();
                const Gnss::Sky k = Gnss::sky();
                const uint32_t nowMs = millis();
                info.gpsShown = true;
                info.gpsGood = Gnss::good(); info.gpsBad = Gnss::bad();
                info.view = k.view; info.heard = k.heard; info.used = f.used;
                info.accM = f.accM; info.lat7 = f.lat7; info.lon7 = f.lon7;
                info.fixAgeMs = f.atMs ? nowMs - f.atMs : UINT32_MAX;
                info.fresh = Gnss::fresh(nowMs); info.faked = Gnss::faked();
                info.wdOn = Wardrive::enabled();
                info.wdState = (uint8_t)Wardrive::sdState(nowMs);
                info.wdWritten = Wardrive::written(); info.wdSkipped = Wardrive::skipped();
                info.wdDropped = Wardrive::dropped(); info.wdFile = Wardrive::sdFileName();
            }
#endif
            info.resetReason = resetReasonName();
            info.loopFree    = s_loopHeapFree;
            info.loopLargest = s_loopHeapLargest;
            info.otaSlot  = OtaCore::runningSlot();
            info.otaOther = OtaCore::otherVersion();
            info.bbReady   = BlackBox::ready();
            info.bbKept    = BlackBox::detectionsKept();
            info.bbCrashes = BlackBox::crashesKept();
            info.bbHaveLast = BlackBox::lastCrash(info.bbLast);

            drawTwoBand([&](TFT_eSPI& t, bool) { uiDiagnosticsTick(t, now, engine, info); });
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS &&
                uiDiagnosticsHitBack(tp.x, tp.y, tft.width(), tft.height())) {
                lastTouch = now;
                enterSettings();
            } else if (touchJustDown && Theme::compact()) {
                lastTouch = now;
                uiDiagnosticsNextPage();
            }
            break;
        }
        case AppState::HUNT: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiHuntTick(t, now, engine, advance); });
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS && engine.huntSwapOffered()) {
                // "It changed its ID?": the bar's buttons are the answer while
                // it asks. NO sits where BACK is, so BACK keys say no.
                if (uiHuntHitStop(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    engine.huntSwapAccept(now);
                    Theme::showToast("FOLLOWING ITS NEW ID", nullptr, Theme::GREEN);
                } else if (uiHuntHitBack(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    engine.huntSwapDecline();
                }
            } else if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                if (uiHuntHitStop(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    engine.clearHunt();
                    Theme::showToast("HUNT STOPPED", nullptr, Theme::CYAN);
                    enterClear();
                } else if (uiHuntHitBack(tp.x, tp.y, tft.width(), tft.height())) {
                    lastTouch = now;
                    enterClear();
                }
            }
            break;
        }
#if defined(SENSE_CYD_APP)
        case AppState::SENSING: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiSensingTick(t, now, advance); });
            // A tap acts on release, where the finger went down.
            static bool sGesture = false;
            static int  sDownX = 0, sDownY = 0, sLastX = 0, sLastY = 0;
            // Asleep (SLEEP): the touch that wakes it does nothing else.
            if (s_senseDark) { if (touchJustUp) { senseWake(); lastTouch = now; sGesture = false; } break; }
            if (touchJustDown) { sGesture = true; sDownX = sLastX = tp.x; sDownY = sLastY = tp.y; }
            if (tp.valid) { sLastX = tp.x; sLastY = tp.y; }
            if (touchJustUp && sGesture && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                sGesture = false;
#if SENSE_RICH
                // A sideways drag of 60 px or more is a swipe to the next or
                // previous screen; anything else is a tap where it went down.
                const int sdx = sLastX - sDownX, sdy = sLastY - sDownY;
                if (sdx * sdx > 60 * 60 && sdx * sdx > 2 * sdy * sdy) { uiSensingSwipe(sdx < 0 ? 1 : -1); lastTouch = now; break; }
#endif
                const SensingTap tap = uiSensingTap(sDownX, sDownY, tft.width(), tft.height(), now);
                if (tap != SensingTap::NONE) lastTouch = now;
                if (tap == SensingTap::BACK) {
                    enterSettings();
                } else if (tap == SensingTap::RECAL) {
                    senseCydCommand("cal");
                    Theme::showToast("RECALIBRATING", "Keep the room still for 15 s", Theme::AMBER);
                } else if (tap == SensingTap::ADD_WIFI) {
                    // No saved network: straight to the list to add one. Leaving
                    // SENSING hands the radio back, which the add screen's scan needs.
                    enterWifiNets();
                } else if (tap == SensingTap::SLEEP) {
                    // The screen off; sensing runs on. A tap wakes it.
                    senseSleep();
                }
            }
            break;
        }
#endif
        case AppState::COLOR_CHECK: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiColorCheckTick(t, now); });
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                ColorCheckTap ctap = uiColorCheckHitTest(tp.x, tp.y, tft.width(), tft.height());
                if (ctap == ColorCheckTap::INVERT) {
                    lastTouch = now;
                    Settings::toggleInvert();
                    // XOR against the panel's own baseline, not an
                    // absolute call -- see PANEL_NEEDS_INVERSION.
                    tft.invertDisplay(PANEL_NEEDS_INVERSION != Settings::inverted());
                } else if (ctap == ColorCheckTap::ORDER) {
                    lastTouch = now;
                    Settings::toggleRgbSwap();
                    applyColorOrder();
                } else if (ctap == ColorCheckTap::DONE) {
                    lastTouch = now;
                    Settings::markColorChecked();
                    if (s_colorCheckFromSettings) enterSettings();
                    else                           enterClear();
                }
            }
            break;
        }
        case AppState::DIARY: {
            drawTwoBand([&](TFT_eSPI& t, bool) { uiDiaryTick(t, now, engine); });
            // Simple read-only info panel — any tap takes you back,
            // no button bar or scroll needed.
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                enterClear();
            }
            break;
        }
        case AppState::OUTFIT: {
            drawTwoBand([&](TFT_eSPI& t, bool advance) { uiOutfitTick(t, now, engine, advance); });
            // Arrow taps cycle the equipped outfit (already persisted
            // live, no separate "confirm" step needed); a tap anywhere
            // else jumps straight back to the main screen, same "tap to
            // dismiss" feel as the Diary screen — the settings icon
            // (handled by the global back-navigation check above, which
            // runs before this switch and already changes `state`
            // itself when it fires) remains the way back to SETTINGS
            // specifically.
            if (tp.valid && (now - lastTouch) > TOUCH_DEBOUNCE_MS) {
                lastTouch = now;
                if (!uiOutfitTapArrow(tp.x, tp.y, tft.width(), tft.height())) {
                    enterClear();
                }
            }
            break;
        }
    }

    // Skipped on cyd35: this effect reads back already-drawn pixels to
    // shift them sideways, which is instant/reliable against the sprite
    // in RAM but would mean a live SPI readback from the panel itself
    // with no sprite buffer -- pixel readback (MISO) is a known-flaky
    // path on cheap SPI panels, not worth the risk for a 220ms cosmetic
    // transition effect.
    //
    // frameBufferOk guards both: if a rotate ever failed to reallocate
    // `frame` (see the rotate handler above), canvas already points
    // straight at tft and every draw this frame already landed on the
    // real screen -- pushing `frame` here would just paint stale data
    // from the sprite we stopped using back over the top of it.
#if SENSE_ARENA
    // Sensing pushes its own two bands (drawTwoBand); half the buffer is not
    // a picture.
    if (frameBufferOk && !s_senseArenaOn) {
#else
    if (frameBufferOk) {
#endif
        if (now - transitionStart < TRANSITION_MS) {
            Theme::drawTransitionGlitch(frame, now - transitionStart, TRANSITION_MS);
        }
#if SQW_KEYCURSOR
        stickDrawCursor(frame, now);
#endif
        FrameProf::lap(FrameProf::POST);
        pushFrame(0, 0);
        FrameProf::lap(FrameProf::PUSH);
    }

    s_pushUsAvg  = emaUpdate(s_pushUsAvg, s_pushAccumUs);
    const uint32_t frameUs = micros() - frameStartUs;
    s_frameUsAvg = emaUpdate(s_frameUsAvg, frameUs);
    FrameProf::endFrame();
    if (const char* nm = timedScreenName(state)) {
        if (now - transitionStart >= TRANSITION_MS) {
            if (s_lastScreenAt != transitionStart) {
                s_lastScreenAt   = transitionStart;
                s_lastScreenName = nm;
                s_lastScreenUs   = 0;
            }
            s_lastScreenUs = emaUpdate(s_lastScreenUs, frameUs);
        }
    }
    // The same two numbers DIAGNOSTICS shows, once every ten seconds on
    // serial, so a frame-rate change can be read off a capture rather than
    // off a screen somebody has to navigate to and photograph. Ten seconds
    // is the [scan] restart cadence; the log stays readable.
    {
        static uint32_t lastFrameSay = 0;
        if (s_frameUsAvg && now - lastFrameSay >= 10000) {
            lastFrameSay = now;
            const uint32_t loopsPerS = s_loopsSinceSay / 10;
            s_loopsSinceSay = 0;
            FrameProf::print();
            const volatile uint32_t* ak = advertKinds();
            Serial.printf("[frame] avg %lu.%lu ms (%lu fps, loop %lu/s)  push %lu.%lu ms (%ld rows)  screen %u  bg %u  heap %lu/%lu  wifi %lu  ble %lu/s  adv %lu  kinds %lu/%lu/%lu/%lu/%lu  det %lu\n",
                          (unsigned long)(s_frameUsAvg / 1000), (unsigned long)((s_frameUsAvg / 100) % 10),
                          (unsigned long)(1000000UL / s_frameUsAvg), (unsigned long)loopsPerS,
                          (unsigned long)(s_pushUsAvg / 1000), (unsigned long)((s_pushUsAvg / 100) % 10), (long)SQW_PUSH_ROWS(),
                          (unsigned)state, (unsigned)Settings::background(), (unsigned long)ESP.getFreeHeap(),
                          (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                          (unsigned long)wifiFramesSeen(), (unsigned long)advertRate(), (unsigned long)advertsSeen(),
                          (unsigned long)ak[0], (unsigned long)ak[1], (unsigned long)ak[2], (unsigned long)ak[3], (unsigned long)ak[4],
                          (unsigned long)engine.lifetimeTotal());
        }
    }

    // ---- power saver ------------------------------------------------------
    // Both timers hang off lastTouch, which every screen already maintains.
    // They are separate settings because they are very different impositions:
    // slowing the animation down is barely noticeable, and blanking the screen
    // is not, so most people will want them on different clocks.
    {
        const uint32_t idleMs = now - lastTouch;

        // An alert has to be visible. A detector that dims itself and then
        // hides the thing it just found is worse than one with no saver at all.
        const bool alerting = (state == AppState::ALERT || state == AppState::WATCH_ALERT);
        const uint16_t timeoutSec = Settings::screenTimeoutSec();
        // Desk mode is a clock; a clock that goes dark is not there.
        bool wantDim = timeoutSec && idleMs > (uint32_t)timeoutSec * 1000UL &&
                       !(Settings::wakeOnAlert() && alerting) && state != AppState::DESK;
#if SQW_POCKET
        // POCKET MODE, which beats the cable, the desk and a timeout of NEVER.
        // Only the button ends it (pocketPress); a touch never does.
        //
        // Things that need to be seen borrow the screen without ending it:
        // an alert card for as long as it is up on its own (ten seconds; a
        // WATCH card, which waits for a tap, goes dark with the card still
        // on it), a squad member's update offer or invite for its countdown,
        // and the first-time note. Then it is dark again, no Squachy after.
        {
            const uint32_t shownAt = state == AppState::WATCH_ALERT ? watchAlertStart : alertStart;
            const bool alertLit = alerting && Settings::wakeOnAlert() &&
                                  (int32_t)(now - shownAt) < (int32_t)ALERT_AUTO_DISMISS_MS &&
                                  (int32_t)(shownAt - s_crownPressAt) > 0;
            const bool askLit  = state == AppState::NUDGE || state == AppState::INVITE;
            const bool noteLit = s_pocketNoteUntil && (int32_t)(s_pocketNoteUntil - now) > 0;
            if (!noteLit) s_pocketNoteUntil = 0;
            if (s_crownDark) wantDim = !alertLit && !askLit && !noteLit;
        }
#endif
        if (wantDim != s_screenDimmed) {
            s_screenDimmed = wantDim;
            applyBrightness();
#if SQW_POCKET
            if (s_crownDark) Serial.println(wantDim ? "[pocket] screen dark" : "[pocket] screen lit for an alert");
#endif
        }

        // Auto-lock, on the saver's idle clock: after N idle minutes, or the
        // moment the saver dims the screen. Never out of the boot, a PIN being
        // typed, or an alert that is still up.
        if (Security::enabled() && !Security::locked() &&
            state != AppState::BOOT && state != AppState::COLOR_CHECK && state != AppState::PIN_ENTRY &&
            state != AppState::ALERT && state != AppState::WATCH_ALERT) {
            const uint32_t lockMs = Security::autoLockIdleMs();
            if ((lockMs && idleMs >= lockMs) || (Security::autoLockOnSleep() && s_screenDimmed)) {
                if (onRawScanScreen()) engine.stopRawScan();
                Security::lock();
                enterLocked();
            }
        }

        // Hold the loop to the chosen rate once idle. delay() hands the core
        // to the RTOS idle task, which parks it in WAITI -- a real saving
        // because the clock gates, though not the same order as a true light
        // sleep, which this firmware cannot take while the radio is scanning.
        //
        // Note which way this points: the slack being given back only exists
        // because the panel push is fast. On the 40 MHz build there is no idle
        // time left to hand over, so the faster SPI clock is what makes this
        // saving possible rather than something to trade against it.
        const uint8_t fps = Settings::idleFps();
        uint32_t budgetUs = 0;
        if (fps && idleMs > (uint32_t)Settings::idleAfterSec() * 1000UL) budgetUs = 1000000UL / fps;
        // TERMINAL MODE at rest: whichever is slower, its pace or the saver's.
        const uint32_t restUs = terminalRestBudgetUs(now, idleMs);
        if (restUs > budgetUs) budgetUs = restUs;
        if (budgetUs) {
            const uint32_t spentUs = micros() - frameStartUs;
            if (spentUs < budgetUs) {
                if (restUs) terminalRestWait((budgetUs - spentUs) / 1000UL);
                else        idleWait((budgetUs - spentUs) / 1000UL);
            }
        }
    }

    // The light on the back reads the state machine rather than being told
    // about transitions, so there is no exit path it can miss.
    {
        StatusLight::Context lc;
        lc.alert      = (state == AppState::ALERT);
        lc.alertColor = Theme::colorFor(lastAlertType);
        // A fox caught on the HUNT gauge flashes the light green, the same
        // three flashes a detection gets in its own colour.
        if (state == AppState::HUNT && uiHuntCaught()) { lc.alert = true; lc.alertColor = Theme::GREEN; }
        if (state == AppState::DESK && uiDeskChime(now)) { lc.alert = true; lc.alertColor = Theme::GREEN; }
        if (state == AppState::DESK && uiDeskAlertUp(now)) { lc.alert = true; lc.alertColor = Theme::colorFor(uiDeskAlertDetection()->type); }
#if SQUACH_MESH
        lc.unread     = MeshTalk::inbox().unread;
        lc.visiting   = Squachy::visiting();
#else
        lc.unread     = false;
        lc.visiting   = false;
#endif
        lc.update = 0;
        {
            const OtaBle::State  b = OtaBle::state();
            const OtaWifi::State w = OtaWifi::state();
            if (b == OtaBle::State::DONE || w == OtaWifi::State::DONE) lc.update = 2;
            else if (b == OtaBle::State::FAILED || w == OtaWifi::State::FAILED) lc.update = 3;
            else if (b == OtaBle::State::RECEIVING || b == OtaBle::State::VERIFYING ||
                     w == OtaWifi::State::CONNECTING || w == OtaWifi::State::CHECKING ||
                     w == OtaWifi::State::DOWNLOADING || w == OtaWifi::State::VERIFYING) lc.update = 1;
        }
        lc.quiet        = (state == AppState::LOCKED || state == AppState::PIN_ENTRY);
        lc.screenDimmed = s_screenDimmed;
        lc.screenDark   = s_screenDimmed && Settings::dimLevel() == 0;
        StatusLight::tick(now, lc);
    }
    prevTouchValid = tp.valid;
}

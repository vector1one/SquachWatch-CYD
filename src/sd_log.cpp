// SquachWatch-CYD — SD log implementation
#include <fcntl.h>
#include <unistd.h>
#include "sd_log.h"
#include "frame_push.h"   // busLock(): the card shares the panel's bus
#include "sd_row.h"
#include "clock.h"
#if defined(CYD_GPS)
#include "gnss.h"
#endif
#include <SD.h>
#define CARD SD
#include <stdio.h>
// The Phantoms define CYD (they ARE a CYD) but still need this reference,
// because their touch shares the display's bus and SdLog::begin() has to hand
// SD the display's own SPI instance -- see the comment on that branch below.
// NM_CYD_C5 (and so WS_C5_35) also needs the `tft` reference: its branch below
// hands SD the display's own SPI instance. The NM-CYD-C5 env gets here via its
// -DRLPHANTOM_R, but the Waveshare C5 build does not set that flag, so key the
// reference on NM_CYD_C5 directly rather than relying on RLPHANTOM_R.
#if !defined(CYD) || defined(RLPHANTOM) || defined(RLPHANTOM_R) || defined(NM_CYD_C5)
#include <TFT_eSPI.h>
#include <esp_heap_caps.h>
// The single TFT_eSPI instance main.cpp already owns and has already
// init()'d by the time SdLog::begin() runs (see the comment below for
// why AWOK/cyd35 specifically need this reference).
extern TFT_eSPI tft;
#endif

// CYD SD card CS — see docs/PINOUT.md. AWOK: CS=14 on the on-board
// slot, sharing the DISPLAY'S VSPI bus (18/23/19). GPIO5 on this board
// is TFT_RST — reusing the CYD's CS=5 would fight the display. cyd35
// shares its display's VSPI bus too (14/13/12, not 18/19/23) but its
// real SD-slot CS is unconfirmed -- 5 is a placeholder guess (SD has
// failed to mount on every real unit tested so far regardless).
//
// NM-CYD-C5: CS=10, on the DISPLAY's bus (SCK 6, MISO 2, MOSI 7), from
// RockBase's connections.md. Not 5 -- GPIO5 on this board is the GPS header's
// UART, and the card simply never answers.
// Waveshare ESP32-C5-Touch-LCD-2.8: CS=23, on the display's bus (SCK 6,
// MISO 8, MOSI 7), per Waveshare's pin table. It takes the NM-CYD-C5's
// shared-bus branch below.
    #define SD_CS_PIN 5

// Room for two open files, not the library's default five. The FAT driver
// reserves a 4 KB sector buffer per file slot up front, so five slots want a
// 25 KB block -- more than is left once both radios are up (largest block
// measured at 18 KB on the RL Phantom). This log has one file open at a time,
// plus a directory handle while it prunes old days.
static const uint8_t SD_MAX_FILES = 2;

bool SdLog::begin() {
    if (_ready) return true;
    // INTERNAL SRAM, not whatever pool happens to have the biggest block in
    // it: what a failed mount runs out of is the driver's own buffers, and
    // those are internal. MALLOC_CAP_8BIT alone also matches PSRAM on the
    // boards that build with -DBOARD_HAS_PSRAM, so on those this line used to
    // print a megabyte-scale number and say nothing at all about the pool the
    // mount was actually short of. See the note at the top of detection.cpp.
    Serial.printf("[sd] mounting: heap %lu, largest block %lu\n", (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    // Original board only: a genuinely separate, dedicated SD bus (not
    // shared with the display), so it does need its own explicit begin()
    // -- SD.begin()'s internal default-pin fallback happens to match
    // this board's real wiring too, but stay explicit for clarity.
    SPI.begin(18, 19, 23, SD_CS_PIN);  // SCK, MISO, MOSI, CS
    if (!SD.begin(SD_CS_PIN, SPI, 4000000, "/sd", SD_MAX_FILES)) {
        // Said out loud either way: a board with no card, or a card on the
        // wrong pins, ran exactly like one that was logging, and the only
        // way to tell was to pull the card and look.
        Serial.println("[sd] no card, or it did not answer: nothing will be logged");
        _ready = false;
        return false;
    }
    Serial.printf("[sd] card mounted: %llu MB\n", (unsigned long long)(CARD.cardSize() >> 20));
    _ready = true;
    openDaily();
    return true;
}

void SdLog::openDaily() {
    if (!_ready) return;
    // Named for the local date once the clock is trusted. A guessed clock
    // gets the nodate file, because its date can be days behind.
    _day = Clock::trusted() ? Clock::localDay() : 0;
    SdRow::fileName(_filename, sizeof(_filename), _day);
}

void SdLog::logEvent(const Detection& d) {
    if (!_ready) return;
    char line[SdRow::ROW_MAX];
#if defined(CYD_GPS)
    // Where the board is now. The queue drains on the loop task within a
    // frame or two of the detection, so this is where it was seen.
    SdRow::line(line, sizeof(line), d,
                Clock::trusted() ? Clock::nowEpoch() : 0, millis(),
                &Gnss::fix(), Gnss::faked(), millis());
#else
    SdRow::line(line, sizeof(line), d,
                Clock::trusted() ? Clock::nowEpoch() : 0, millis(),
                nullptr, false, 0);
#endif
    // Straight to the file through the VFS (every board mounts the card at
    // "/sd"), not through CARD.open(): the Arduino File puts a 4 KB stdio
    // buffer on the heap at the first write and frees it at close, so every
    // logged detection needed 4 KB in one piece on a board with ~25 KB of
    // largest block, while WiFi's receive buffers came and went around it.
    // The FAT file slot this uses was set aside at mount (SD_MAX_FILES).
    char path[48];
    snprintf(path, sizeof path, "/sd%s", _filename);
    // The card shares the panel's SPI bus on the boards that have it there;
    // on the C5 the push runs in a task, so the write waits for a frame in
    // flight (a no-op everywhere else).
    FramePush::busLock();
    const int fd = ::open(path, O_WRONLY | O_APPEND | O_CREAT, 0644);
    if (fd < 0) {
        FramePush::busUnlock();
        return;
    }
    const size_t n = strlen(line);
    const ssize_t w = ::write(fd, line, n);
    ::close(fd);
    FramePush::busUnlock();
    (void)w;
}

void SdLog::release() {
    if (!_ready) return;
    FramePush::busLock();
    CARD.end();
    FramePush::busUnlock();
    _ready = false;
    _released = true;
    _filename[0] = '\0';
    Serial.printf("[sd] card let go for HUMAN SENSING: largest block now %lu\n",
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

bool SdLog::resume() {
    if (!_released) return _ready;
    _released = false;
    FramePush::busLock();
    const bool ok = begin();
    FramePush::busUnlock();
    return ok;
}

void SdLog::wipe() {
    // A wipe while the card is let go (the duress PIN during HUMAN SENSING)
    // mounts it first: the history it must erase is still on the card.
    if (!_ready && _released && !resume())
        Serial.println("[sd] WIPE: the card would not mount again; its log files are NOT erased");
    if (!_ready) return;
    FramePush::busLock();
    // Walk the root and remove every file this firmware writes. Names are
    // /cyberspy-YYYYMMDD.log and /cyberspy-nodate.log (squachwatch- before the rename); matching on the
    // prefix takes every day's file, which is the whole point of a wipe.
    File dir = CARD.open("/");
    if (!dir) { FramePush::busUnlock(); return; }
    // Collect first, then remove: deleting while iterating openNextFile() is
    // not something the FAT driver promises to survive.
    char victims[16][32];
    int  n = 0;
    for (File f = dir.openNextFile(); f && n < 16; f = dir.openNextFile()) {
        const char* nm = f.name();
        // name() is with or without a leading slash depending on core version;
        // match the basename either way.
        const char* base = nm;
        for (const char* p = nm; *p; p++) if (*p == '/') base = p + 1;
        // cyberspy- is the current prefix; squachwatch- is from before the rename.
        if (strncmp(base, "cyberspy-", 9) == 0 || strncmp(base, "squachwatch-", 12) == 0) {
            snprintf(victims[n], sizeof victims[n], "/%s", base);
            n++;
        }
        f.close();
    }
    dir.close();
    for (int i = 0; i < n; i++) CARD.remove(victims[i]);
    FramePush::busUnlock();
    _filename[0] = '\0';       // force a fresh openDaily() on the next event
}

void SdLog::tick() {
    if (!_ready) return;
    uint32_t now = millis();
    if (now - _lastFlush > 5000) {
        _lastFlush = now;
        // A new file at local midnight, and the moment the clock is first
        // trusted (nodate to the real date).
        uint32_t day = Clock::trusted() ? Clock::localDay() : 0;
        if (day != _day || _filename[0] == '\0') openDaily();
    }
}

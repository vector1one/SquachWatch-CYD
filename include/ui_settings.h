// SquachWatch-CYD — settings screen (theme, background, invert,
// brightness, alert confidence filter, calibration entry, reset stats)
#pragma once
#include <TFT_eSPI.h>
#include "detection.h"

// The speaker's two rows: on the boards with one, and in the emulator, where
// they are listed only with SQUACHSIM_SPEAKER set (for the release clip) so
// the web emulator never offers a sound it cannot make.
#if defined(FREENOVE_S3) || defined(FREENOVE_S3_35) || defined(TDECK_PLUS) || defined(STICKS3) || defined(CARDPUTER_ADV) || defined(WS_C5_35) || defined(MEOWKIT) || !defined(ESP32)
#define SQW_SOUND_ROWS 1
#else
#define SQW_SOUND_ROWS 0
#endif

enum class SettingsRow : uint8_t {
    BRIGHTNESS = 0,
    INVERT,
    RGB_SWAP,
    ROTATION_LOCK,
    CONFIDENCE,
    AUTO_QUIET,     // "AUTO SNOOZE": how often one device may interrupt
    DETECTION_FILTER,
    IGNORED_DEVICES,
    POWER_SAVER,
    SECURITY,
    CALIBRATE,
    CHECK_COLORS,
    DIAGNOSTICS,
    RESET_STATS,
    SQUACHY_NAME,   // opens the payphone; SquachMesh builds only
    SQUACHMESH,     // announce ourselves to other SquachWatches
    APPEARANCE,     // opens the APPEARANCE page: the display rows, and the aura
    SYSTEM,         // opens the SYSTEM page: calibrate, colours, diagnostics, reset
    WATCH_TARGET,   // "WATCHING: <name>", only while a watch is set. Taps clear it.
    HUNT_TARGET,    // "HUNTING: <name>", same deal
    UPDATE_FIRMWARE, // on the SYSTEM page: Bluetooth update, or switch slots
    UPDATE_CHECK,    // on the SYSTEM page: ask the site at boot, over saved WiFi
    WIFI_NETWORKS,   // on the SYSTEM page: the saved networks, up to six
    STATUS_LIGHT,    // on the APPEARANCE page: opens the RGB LED's screen
    TIME_ZONE,       // on the DESK MODE page: which zone the real clock shows
    WATCH_WARDRIVE,  // the T-Watch only: WARDRIVE, every network and device with where, for WiGLE
#if SQW_SOUND_ROWS
    SOUND,           // the Freenove S3 boards, which have a speaker: OFF, ALERTS or ALL
    SOUND_VOLUME,    // and how loud: 0-100% on its - and + buttons
#endif
    CHARGE_MODE,     // the CYD boards: radios and screen off so a battery charges faster
    LAST_RUN,        // the CYD boards: how long the previous boot ran, on the SYSTEM page
    PRIVACY,         // PRIVACY MODE: addresses and names masked on screen, on the SYSTEM page
    FONTS,           // on the APPEARANCE page: opens the FONTS page
    FONT_MENUS,      // on the FONTS page: list and settings rows
    FONT_TEXT,       // on the FONTS page: running text, headings, info panels
    FONT_BUTTONS,    // on the FONTS page: button labels
    FONT_PREVIEW,    // on the FONTS page: a sample of the last kind moved, at its size
#if defined(SENSE_CYD_APP)
    SENSING,         // HUMAN SENSING: WiFi motion sensing on the CYD's own radio (opens the screen)
#endif
    MY_ALERTS,       // MY ALERTS: the owner's own WiFi names to alert on (opens the screen)
    // The WARDRIVE page, on the boards that wardrive. WARDRIVE_PAGE is the
    // row that opens it, showing what WARDRIVE is doing; the page itself has
    // the switch (WATCH_WARDRIVE) and these:
    WARDRIVE_PAGE,
    WD_GPS,          // the fix: satellites, or why there is none
    WD_COUNT,        // this drive: networks and Bluetooth devices written
    WD_KEPT,         // the file being written (SD), or how full the watch's log is
    WD_WEB,          // the boards without the upload: it is on squachwatch.com
    // Random encounters: the FIELD JOURNAL row opens its page, which has the
    // ENCOUNTERS setting and one row per kind (JOURNAL_0 + Encounters::Kind).
    BACK,
    COUNT,
    NONE = 255
};

void uiSettingsInit(TFT_eSPI& t);
void uiSettingsTick(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng);
void uiSettingsScroll(int delta);     // positive = scroll down

// Sub-pages are this same screen with a different list on it, so their rows
// draw and hit-test exactly as they always did. uiSettingsInit() always comes
// back to the main page.
//
// Each page keeps its OWN scroll position, so leaving a page and coming back
// puts you where you were instead of at the top -- the list is long enough
// that losing your place was the most-felt annoyance on this screen.
enum class SettingsPage : uint8_t { MAIN = 0, APPEARANCE = 1, SYSTEM = 2, FONTS = 5, WARDRIVE = 7 };
// Where UP goes from a page: FONTS sits inside APPEARANCE, the rest inside MAIN.
SettingsPage uiSettingsParentPage();
void         uiSettingsOpenPage(SettingsPage p);
SettingsPage uiSettingsCurrentPage();

// Kept so existing callers read the same. APPEARANCE only.
void uiSettingsOpenAppearance(bool open);


// True when a mode has switched this row off (boring mode, today). A tap on
// one says why rather than silently doing nothing.
bool        uiSettingsRowIsOff(SettingsRow r);

// BACK is pinned to the bottom edge rather than living at the end of the list,
// so leaving never means scrolling to find the way out. True when (x,y) is on
// it -- checked before the row hit test, which cannot see it.
bool uiSettingsTapPinnedBack(TFT_eSPI& t, int x, int y, int screenW, int screenH);
// The DESK MODE page's strip has OK on its left half: out of Settings to the
// desk or the main screen, whichever it was opened from. Check before BACK.
bool uiSettingsTapPinnedOk(int x, int y, int screenW, int screenH);

// Row layout matches whatever uiSettingsTick just drew (same geometry
// function underneath), so call this only against a screen that's
// already showing the settings screen. Needs a live TFT_eSPI& (not
// just the screen dimensions) since row height now depends on actual
// font metrics -- same reasoning as ui_rawscan.cpp's uiRawScanRowAt().
SettingsRow uiSettingsHitTest(TFT_eSPI& t, int x, int y, int screenW, int screenH);
// The stepper rows (BRIGHT, VOLUME) carry a real - and + button each. For a
// tap that uiSettingsHitTest put on one of those rows: -1 on the minus, +1
// on the plus, 0 anywhere else on the row -- which does nothing, so a thumb
// resting on the label never nudges the value.
int uiSettingsStepHit(TFT_eSPI& t, int x, int y, int screenW, int screenH);
bool uiSettingsIsStepper(SettingsRow r);
// The FONTS page's sliders: a tap on a FONT_ row's - or + steps it, a tap on
// its track jumps to the nearest stop. Call for a tap uiSettingsHitTest put
// on one of those rows.
void uiSettingsFontTap(TFT_eSPI& t, int x, int y, int screenW, int screenH);
// Which kind the preview box shows (Settings::FontKind as a number); a slider
// tap sets it. For the emulator's shots of each.
void uiSettingsSetFontPreview(uint8_t kind);

// ---- confirmation panel ---------------------------------------------------
// Two rows here cannot be taken back by tapping them again: CALIBRATE TOUCH
// throws away a working calibration before it knows the new one is any good,
// and RESET STATS wipes a lifetime count that also gates most of the outfits.
// Both now put a panel up first. It is drawn over the list by uiSettingsTick()
// and hit-tested the same way the log screen's confirm panel is, except that
// the pending row lives in this module rather than in main.cpp -- there is
// nothing main.cpp needs it for between the tap that sets it and the tap that
// answers it.
enum class SettingsConfirmTap { NONE, CONFIRM, CANCEL };

// SettingsRow::NONE clears it. Anything without its own panel text is ignored.
void               uiSettingsSetConfirm(SettingsRow r);
SettingsRow        uiSettingsConfirmRow();
SettingsConfirmTap uiSettingsHitConfirm(int x, int y, int screenW, int screenH);
// The same, but only on the two drawn buttons (NONE everywhere else).
SettingsConfirmTap uiSettingsConfirmButtonAt(int x, int y, int screenW, int screenH);

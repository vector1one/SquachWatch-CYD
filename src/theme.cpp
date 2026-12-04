// SquachWatch-CYD — theme implementation
#include "theme.h"
#include "draw_band.h"
#include "info_card.h"
#include "frame_prof.h"
#include "detection.h"
#include "settings.h"
#include "security.h"
#include <new>
#include <type_traits>

namespace Theme {

// Usable bottom of the background band, published by whichever screen
// owns the layout. -1 means nobody said, so backgrounds fall back to
// their own yEnd. Declared up here because drawFlyingToasters() reads
// it and sits well above the setters.
static int s_bgFloor   = -1;

// How much of a "frame" has elapsed since the last one, for the backgrounds
// that animate by stepping once per call. Computed once per frame at the top
// of drawActiveBackground() and read by every stepper below.
//
// Those steppers were written as `x += 0.06f` per call and nothing tied them
// to the clock, so they ran at whatever the board's frame rate was: ~54 ms a
// frame on cyd-fast, ~65 on the 40 MHz boards, 33 in the emulator -- three
// different speeds for the same animation, and nobody could tell because no
// two were ever side by side. Then the wide-line fix took cyd-fast from 18 to
// 25 fps (2026-09-11) and every one of them visibly sped up, which is how
// it was noticed at all.
//
// ANIM_REF_MS is the cadence they were tuned at -- the cyd-fast frame before
// that fix, which is the speed the owner was used to. A stepper multiplies
// its increment by s_animK, so it moves the same distance per second on any
// board, at any frame rate. Capped so a stall (a message screen, a scan)
// does not deliver ten frames' worth of motion in one jump when CLEAR
// comes back; a frame skipped is a frame skipped.
//
// The ski hill and the fireflies already did this their own way, with a
// `ds = dt / 16` per function; this is the same idea for the rest, at the
// cadence the rest were tuned at rather than retuning every constant.
static const uint32_t ANIM_REF_MS = 50;
static float          s_animK     = 1.0f;
// Where the text starts, as opposed to where the ground is. See
// setBackgroundFloor's comment in theme.h for why these are two values.
static int s_bgTextTop = -1;

// Default-initialized to the original SquachWare vaporwave values —
// applyPalette(0) (VAPRW4VE) reproduces these exactly.
uint16_t BG           = 0x0000;
uint16_t TASKBAR      = 0x0000;
uint16_t PURPLE       = 0x0320;
uint16_t CYAN         = 0x07E0;
uint16_t PINK         = 0x07E0;
uint16_t VAPOR_PINK   = 0x07E0;
uint16_t VAPOR_PURPLE = 0x0320;
uint16_t VAPOR_BLUE   = 0x07E0;
uint16_t VAPOR_YELLOW = 0xFFE0;
uint16_t GREEN        = 0x07E0;
uint16_t AMBER        = 0xFD20;
uint16_t RED          = 0xF800;

// Six presets in the spirit of skizzophrenic/M5PORKCHOP_DualScreen's
// theme table (same leetspeak naming style). BG/TASKBAR stay dark
// across all of them (everything in the UI assumes a dark backdrop
// with light/colored text on top of it) — only the accent hues shift
// per theme. RED is kept literal "red" in most presets since it also
// reads as an alert-severity color, not just decoration.
const Palette kPalettes[PALETTE_COUNT] = {
    // The one palette in use: black, one green accent, amber and red for
    // warnings. applyPalette() always applies this entry.
    { "TERMINAL",   0x0000, 0x0000, 0x0320, 0x07E0, 0x07E0, 0x07E0, 0x0320, 0x07E0, 0xFFE0, 0x07E0, 0xFD20, 0xF800 },
    { "CYB3RGR33N", 0x0000, 0x0120, 0x07E0, 0x2FE6, 0x8FE8, 0xAFEA, 0x5FE9, 0x07E8, 0xCFEA, 0x07E0, 0xFFE0, 0xF800 },
    { "AMB3RTERM",  0x0800, 0x1000, 0xFD20, 0xFEA0, 0xFCC0, 0xFDE0, 0xFB80, 0xFC40, 0xFFE0, 0xFEA0, 0xFD20, 0xF800 },
    { "BUBBL3GUM",  0x1002, 0x2004, 0xF81F, 0xFB9D, 0xF96F, 0xFB99, 0xE01F, 0xFA1F, 0xFFF0, 0xFB56, 0xFD20, 0xF800 },
    { "GH0ST",      0x0000, 0x2104, 0xFFFF, 0xF79E, 0xC638, 0xEF7D, 0xB5B6, 0xDEFB, 0xFFFF, 0xFFFF, 0xFFFF, 0xF800 },
    { "BL00D",      0x1000, 0x2000, 0xF800, 0xFB2C, 0xFAEB, 0xF9AB, 0xC0C4, 0xF9CB, 0xFC60, 0xF800, 0xFD20, 0xF800 },
    // The opener's dusk, every value one an 8-bit frame holds exactly: an
    // indigo night, plum, aqua, dusty pink, peach, lavender, teal, the sun's
    // yellow, mint, gold, and a rose for RED. Softer than the rest on purpose.
    { "DU5K",       0x200A, 0x000A, 0x4935, 0x6EDF, 0xDB75, 0xFDB5, 0xB5BF, 0x05B5, 0xFECA, 0x6ED5, 0xFDAA, 0xDA4A },
};

void applyPalette(uint8_t idx) {
    (void)idx;
    idx = 0;
    const Palette& p = kPalettes[idx];
    BG = p.bg; TASKBAR = p.taskbar; PURPLE = p.purple; CYAN = p.cyan;
    PINK = p.pink; VAPOR_PINK = p.vaporPink; VAPOR_PURPLE = p.vaporPurple;
    VAPOR_BLUE = p.vaporBlue; VAPOR_YELLOW = p.vaporYellow; GREEN = p.green;
    AMBER = p.amber; RED = p.red;
}

Palette dimPaletteForOverlay(uint16_t t) {
    Palette saved = { "", BG, TASKBAR, PURPLE, CYAN, PINK, VAPOR_PINK,
                      VAPOR_PURPLE, VAPOR_BLUE, VAPOR_YELLOW, GREEN, AMBER, RED };
    PURPLE       = blend(PURPLE, BG, t);
    CYAN         = blend(CYAN, BG, t);
    PINK         = blend(PINK, BG, t);
    VAPOR_PINK   = blend(VAPOR_PINK, BG, t);
    VAPOR_PURPLE = blend(VAPOR_PURPLE, BG, t);
    VAPOR_BLUE   = blend(VAPOR_BLUE, BG, t);
    VAPOR_YELLOW = blend(VAPOR_YELLOW, BG, t);
    GREEN        = blend(GREEN, BG, t);
    AMBER        = blend(AMBER, BG, t);
    RED          = blend(RED, BG, t);
    return saved;
}

void restorePalette(const Palette& saved) {
    BG = saved.bg; TASKBAR = saved.taskbar; PURPLE = saved.purple; CYAN = saved.cyan;
    PINK = saved.pink; VAPOR_PINK = saved.vaporPink; VAPOR_PURPLE = saved.vaporPurple;
    VAPOR_BLUE = saved.vaporBlue; VAPOR_YELLOW = saved.vaporYellow; GREEN = saved.green;
    AMBER = saved.amber; RED = saved.red;
}

uint16_t colorFor(DetectionType t) {
    switch (t) {
        case DetectionType::FLOCK:
        case DetectionType::AXON:
        case DetectionType::META:
            return PINK;
        case DetectionType::SKIMMER:
            return VAPOR_YELLOW;
        case DetectionType::RAVEN:
        case DetectionType::ALPR:
        // MY ALERTS: amber, with the police kit. It was asked for to spot
        // patrol cars by their routers, and whatever else it ends up
        // watching for, it is something the owner wanted to be warned about.
        case DetectionType::MINE:
            return AMBER;
        case DetectionType::AIRTAG:
        case DetectionType::DRONE:
        case DetectionType::SAMSUNG_TAG:
        case DetectionType::GOOGLE_TAG:
        case DetectionType::TILE:
        // Filed with the trackers rather than left on the default. It is not
        // following YOU the way a tag in your coat is, but it exists to know
        // when you walk past, which is the same colour of problem.
        case DetectionType::IBEACON:
            return VAPOR_PURPLE;
        case DetectionType::CAMERA:
        case DetectionType::RING:
        // A microphone in the room, filed with the cameras in the room.
        case DetectionType::LISTENER:
            return CYAN;
        case DetectionType::DEAUTH:
        case DetectionType::EVILTWIN:
        // Filed with the two attack detections rather than with the
        // cameras. Everything else on this screen is equipment that
        // watches; this is equipment that reaches out and does something
        // to a radio, which is the same colour of problem as a deauth
        // flood or a rogue AP -- and often literally the box producing one.
        case DetectionType::HACKER:
            return RED;
        // Infrastructure, and said so: a utility's meter network is not
        // watching anybody and is not attacking anything. It gets the colour
        // nothing else on this screen uses for a warning.
        case DetectionType::LORAWAN:
            return GREEN;
        default:
            return GREEN;
    }
}

uint16_t labelOn(uint16_t fill) {
    const int r = (fill >> 11) & 0x1F, g = (fill >> 5) & 0x3F, b = fill & 0x1F;
    // Perceived brightness, 0..~255, with the 5/6/5 channels scaled to 8 bits.
    const int luma = (r * 8 * 54 + g * 4 * 183 + b * 8 * 19) >> 8;
    return luma > 120 ? BLACK : WHITE;
}

uint16_t blend(uint16_t a, uint16_t b, uint16_t t) {
    // 8.8 fixed-point t, 0..256
    uint8_t ar = (a >> 8) & 0xF8;
    uint8_t ag = (a >> 3) & 0xFC;
    uint8_t ab = (a << 3) & 0xF8;
    uint8_t br = (b >> 8) & 0xF8;
    uint8_t bg = (b >> 3) & 0xFC;
    uint8_t bb = (b << 3) & 0xF8;
    uint8_t rr = (uint8_t)(((uint16_t)ar * (256 - t) + (uint16_t)br * t) >> 8) & 0xF8;
    uint8_t rg = (uint8_t)(((uint16_t)ag * (256 - t) + (uint16_t)bg * t) >> 8) & 0xFC;
    uint8_t rb = (uint8_t)(((uint16_t)ab * (256 - t) + (uint16_t)bb * t) >> 8) & 0xF8;
    return (uint16_t)((rr << 8) | (rg << 3) | (rb >> 3));
}

uint16_t titlebarColor(int x, int w) {
    if (w <= 1) return CYAN;
    // Clean two-stop cyan -> magenta fade across the full bar.
    return blend(CYAN, VAPOR_PINK, (uint16_t)(((uint32_t)x * 256) / w));
}

// Rotate button drawn in the top-right corner of the title bar: a
// circular arrow (a ~300 degree ring, cyan into magenta, with an
// arrowhead at the open end) instead of the previous "flip" glyph
// (vertical divider + two triangles) — reads as an actual rotate/
// refresh icon at a glance instead of an abstract shape. The tap
// target (ROTATE_HIT_*) is bigger than the visual icon and extends
// below the title bar into the content area — a finger needs a much
// bigger target than a stylus would.
static const int ROTATE_ICON_W = Theme::TITLE_ICON_W;
// A quarter bigger than they were, and the ICON grew as well as the target.
// The targets were already 44x40, far larger than the 22px glyph inside them,
// so what made these awkward to hit was never the hit box -- it was that they
// looked tiny and people aimed at the drawing rather than at the button.
static const int ROTATE_HIT_W  = 55;
static const int ROTATE_HIT_H  = 50;

static void drawRotateIcon(TFT_eSPI& t, int w, int barH) {
    int x0 = w - ROTATE_ICON_W;
    t.fillRect(x0, 0, ROTATE_ICON_W, barH, BG);
    int cx = x0 + ROTATE_ICON_W / 2;
    int cy = barH / 2;
    int r  = 6;
    // Ring sweeps clockwise from 30 to 330 degrees (drawArc's 0 is 12
    // o'clock), leaving a 60 degree gap centered at the top for the
    // arrowhead to sit in.
    t.drawArc(cx, cy, r, r - 2, 30, 180, CYAN, BG, true);
    t.drawArc(cx, cy, r, r - 2, 180, 330, VAPOR_PINK, BG, true);
    // Arrowhead at the ring's clockwise end (330 degrees), pointing
    // further clockwise (i.e. back up towards the gap) to read as
    // motion, not just a stray triangle.
    t.fillTriangle(cx + 1, cy - r,
                    cx - 4, cy - 3,
                    cx - 2, cy - 1,
                    VAPOR_PINK);
}

bool rotateButtonHit(int x, int y, int w) {
    return x >= w - ROTATE_HIT_W && x < w && y >= 0 && y < ROTATE_HIT_H;
}

// Settings button, mirrored into the top-left corner of the title bar:
// a 3-bar "hamburger" glyph, same oversized tap target treatment as the
// rotate icon on the other side.
static const int SETTINGS_ICON_W = Theme::TITLE_ICON_W;
static const int SETTINGS_HIT_W  = 55;
static const int SETTINGS_HIT_H  = 50;
// The two icons float over live background now that the bar behind them is
// gone, so each keeps a small opaque box of its own -- without it a thin
// cyan glyph disappears against the synthwave sun.
static const int ICON_BOX_H      = Theme::TITLE_ICON_BAND_H;

static void drawSettingsIcon(TFT_eSPI& t, int barH) {
    t.fillRect(0, 0, SETTINGS_ICON_W, barH, BG);
    int cx = SETTINGS_ICON_W / 2;
    int y0 = barH / 2 - 5;
    t.drawFastHLine(cx - 9, y0,      18, CYAN);
    t.drawFastHLine(cx - 9, y0 + 5,  18, VAPOR_PINK);
    t.drawFastHLine(cx - 9, y0 + 10, 18, CYAN);
}

void drawBevel(TFT_eSPI& t, int x, int y, int w, int h, uint16_t face,
               uint16_t lit, uint16_t litSoft, uint16_t shd, uint16_t shdSoft,
               bool sunk) {
    // Flat: the face and a single outline.
    (void)lit; (void)litSoft; (void)shd; (void)shdSoft;
    t.fillRect(x, y, w, h, face);
    t.drawRect(x, y, w, h, sunk ? GREEN : PURPLE);
}

void drawSteelPanel(TFT_eSPI& t, int x, int y, int w, int h, bool sunk) {
    drawBevel(t, x, y, w, h, BG, 0, 0, 0, 0, sunk);
}

// The key is the same raised edge over a coloured face, so it is drawn by
// the same code -- it used to be a second copy of those eight lines, and
// the two had already drifted by one shade.
void drawSteelKey(TFT_eSPI& t, int x, int y, int w, int h, bool lit) {
    drawBevel(t, x, y, w, h, lit ? PURPLE : BG, 0, 0, 0, 0, lit);
}

bool settingsButtonHit(int x, int y) {
    return x >= 0 && x < SETTINGS_HIT_W && y >= 0 && y < SETTINGS_HIT_H;
}

static bool s_rotateIconVisible = true;
// Whether the icon is currently ON the glass, so hiding it can erase what
// it left behind once rather than every frame. See drawTitleBar().
static bool s_rotateIconDrawn = false;

void setRotateIconVisible(bool visible) {
    s_rotateIconVisible = visible;
}

// The padlock. Shown only while a PIN is set (Security::enabled()), so its hit
// box does not exist otherwise. It shares the rotate icon's box when rotation
// is hidden, else sits one icon-width to its left.
static const int LOCK_ICON_W = 26;
static const int LOCK_HIT_W   = 44;

// Same condition drawTitleBar uses to decide whether the rotate icon is up.
static bool rotateShown() {
    return s_rotateIconVisible && !Settings::rotationLocked();
}
// Left edge of the padlock's own icon box.
static int lockIconX(int w) {
    return rotateShown() ? (w - ROTATE_ICON_W - LOCK_ICON_W) : (w - LOCK_ICON_W);
}

int titleBarRightIconsX(int w) {
    if (Security::enabled()) return lockIconX(w);
    if (rotateShown()) return w - ROTATE_ICON_W;
    return w;
}

static void drawLockIcon(TFT_eSPI& t, int w, int barH) {
    const int x0 = lockIconX(w);
    t.fillRect(x0, 0, LOCK_ICON_W, barH, BG);
    const int cx = x0 + LOCK_ICON_W / 2;
    const int cy = barH / 2;
    // A little shackle over a body.
    t.drawFastHLine(cx - 3, cy - 4, 6, AMBER);
    t.drawFastVLine(cx - 3, cy - 4, 3, AMBER);
    t.drawFastVLine(cx + 2, cy - 4, 3, AMBER);
    t.fillRect(cx - 5, cy - 1, 10, 7, AMBER);
    t.drawPixel(cx, cy + 2, BG);            // keyhole
}

bool lockButtonHit(int x, int y, int w) {
    if (!Security::enabled()) return false;
    const int x0 = lockIconX(w);
    return x >= x0 - (LOCK_HIT_W - LOCK_ICON_W) && x < x0 + LOCK_ICON_W &&
           y >= 0 && y < ROTATE_HIT_H;
}


// The bar is gone; the two buttons that lived on it are not.
//
// It used to paint a full-width gradient, a rule, and a centred title across
// the top sixteen rows of every screen. What it actually CARRIED was the only
// route into Settings, the only route back out of four screens, and the
// rotation control -- so those stay, as floating corner buttons, and the
// decoration goes.
//
// The `title` argument is deliberately kept and deliberately ignored. Twelve
// screens call this, each passing its own name; keeping the signature means
// none of them changed, and putting a title back later is a one-line edit
// here rather than twelve.
//
// Note what did NOT change: every screen still starts its body at y=16 and
// still tells Squachy his band begins there. He sizes himself from the space
// he is given -- scale = charAvail / BASE_HEIGHT -- so handing him the
// sixteen freed rows would have made him a tenth bigger and moved everything
// hanging off him. The rows are freed on screen without being offered to the
// layout, which is the whole trick.
// TFT_eSPI's font 2: the built-in 16-row proportional face. A dozen fonts
// with more personality were tried in its place (tools/ttf2gfx.py converts
// any TrueType face; the emulator's shim renders the result) and every one
// of them looked converted rather than native at this size. The plain one
// reads best. A build can still try another with -DBUBBLE_FONT=3
// -DBUBBLE_GFX_FONT=<name> and that face's header on the include path.
#ifndef BUBBLE_FONT
#define BUBBLE_FONT 2
#endif
#if BUBBLE_FONT == 2
void bubbleFontOn(TFT_eSPI& t)  { t.setTextFont(2); }
void bubbleFontOff(TFT_eSPI& t) { t.setTextFont(1); }
int  bubbleTextH()  { return 16; }
int  bubbleAscent() { return 0; }
#else
static int s_bubAb = -1, s_bubBb = 0;
static void bubbleMeasure() {
    if (s_bubAb >= 0) return;
    s_bubAb = 0; s_bubBb = 0;
    const GFXfont& f = BUBBLE_GFX_FONT;
    for (int c = 0; c <= (int)(f.last - f.first); c++) {
        const int ab = -f.glyph[c].yOffset;
        const int bb = f.glyph[c].height - ab;
        if (ab > s_bubAb) s_bubAb = ab;
        if (bb > s_bubBb) s_bubBb = bb;
    }
}
void bubbleFontOn(TFT_eSPI& t)  { t.setFreeFont(&BUBBLE_GFX_FONT); }
void bubbleFontOff(TFT_eSPI& t) { t.setTextFont(1); }
int  bubbleTextH()  { bubbleMeasure(); return s_bubAb + s_bubBb; }
int  bubbleAscent() { bubbleMeasure(); return s_bubAb; }
#endif

// On the large panels the size-2 heading sits low in a taller band, clear of
// the corner icons above it (TITLE_ICON_BAND_H), which a centred one touched.
int listHeadingH() { return large() ? 20 : 14; }

int listHeadingY(TFT_eSPI& t) {
    return large() ? TITLE_ICON_BAND_H + (16 - t.fontHeight()) / 2
                   : LIST_TOP + (listHeadingH() - t.fontHeight()) / 2;
}

void drawListHeading(TFT_eSPI& t, const char* text, uint16_t color) {
    t.setTextSize(large() && fontDelta(Settings::FontKind::TEXT) >= 0 ? 2 : 1);
    t.setTextColor(color, BG);
    t.setCursor(8, listHeadingY(t));
    t.print(text);
    t.setTextSize(1);
}

void bodyFontOn(TFT_eSPI& t) {
    t.setTextFont(large() && fontDelta(Settings::FontKind::TEXT) >= 0 ? 2 : 1);
    t.setTextSize(1);
}
void bodyFontOff(TFT_eSPI& t) { t.setTextFont(1); }
int bodyY(int px)              { return large() ? px * 19 / 12 : px; }
int dialogBtnH(int base)       { return large() ? base + 8 : base; }
uint8_t upSize(uint8_t base)   { return large() && fontDelta(Settings::FontKind::TEXT) >= 0 ? base + 1 : base; }

void drawListRowPanel(TFT_eSPI& t, int w, int y, int hgt) {
    // Four rows of backdrop between tiles, not two, so they read as tiles
    // on the scene rather than as a ruled list. Inset a row from the top
    // as well so the text, centred on the row, stays centred on the tile.
    const int x0 = 3, ww = w - 10, hh = hgt - 4;
    if (ww <= 0 || hh <= 0) return;
    t.fillRect(x0, y + 1, ww, hh, BG);
    t.drawRect(x0, y + 1, ww, hh, PURPLE);
}

static bool s_compact = false;
void setCompact(bool on) { s_compact = on; }
bool compact()           { return s_compact; }
static bool s_large = false;
void setLarge(bool on)   { s_large = on; }
bool large()             { return s_large; }
int  listRowPad()        { return s_compact ? 5 : 10; }
int pinnedBackH(int panelW) { return s_compact ? 18 : (panelW >= 400 ? 36 : PINNED_BACK_H); }

void drawPinnedBack(TFT_eSPI& t, const char* label) {
    const int w = t.width(), h = pinnedBackH(w), y = t.height() - h;
    t.fillRect(0, y, w, h, BG);
    t.drawFastHLine(0, y, w, PURPLE);
    // The font, not just the size. textfont is sticky state on the sprite and
    // this helper inherits whatever drew last -- and FONT2 renders through
    // setWindow(), which does not apply the viewport datum, so on the 3.5"'s
    // second band it lands outside the buffer and draws nothing at all. A
    // strip with no label on it. Shared helpers say what they want.
    t.setTextFont(1);
    t.setTextSize(s_compact ? 1 : uiMenuTextSize(t));
    t.setTextColor(CYAN, BG);
    t.setCursor((w - t.textWidth(label)) / 2, y + (h - t.fontHeight()) / 2);
    t.print(label);
}

bool pinnedBackHit(int x, int y, int screenW, int screenH) {
    return x >= 0 && x < screenW && y >= screenH - pinnedBackH(screenW) && y < screenH;
}

void drawTitleBar(TFT_eSPI& t, const char* title) {
    (void)title;
    int w = t.width();
    drawSettingsIcon(t, ICON_BOX_H);
    // Gone when rotation is locked, not just on AWOK. It used to keep
    // drawing while locked, on the reasoning that leaving the control
    // visible shows the switch exists -- but the tap handler has always
    // been gated on the same flag, so what it actually showed was a button
    // that does nothing. A visible inert control reads as a bug, not as a
    // setting; the switch is in SETTINGS > ROTATION LOCK, which is where it
    // was turned on in the first place.
    const bool show = s_rotateIconVisible && !Settings::rotationLocked();
    if (show) {
        drawRotateIcon(t, w, ICON_BOX_H);
        s_rotateIconDrawn = true;
    } else if (s_rotateIconDrawn) {
        // Clear exactly once, on the transition. Doing it unconditionally
        // would stamp a BG rectangle into the top-right corner on AWOK,
        // where the icon has never been drawn and the background currently
        // shows through -- a regression on the one board that already had
        // this right.
        t.fillRect(w - ROTATE_ICON_W, 0, ROTATE_ICON_W, ICON_BOX_H, BG);
        s_rotateIconDrawn = false;
    }
    // The padlock, only while a PIN is set. Every screen that draws this bar
    // repaints its whole top band from the background first, so a lock that
    // was there last frame and is not now leaves nothing behind -- no erase
    // needed, unlike the rotate icon above, which predates that repaint.
    if (Security::enabled()) drawLockIcon(t, w, ICON_BOX_H);
}

uint8_t uiTextSize(TFT_eSPI& t, uint8_t base) {
    // The large panels in portrait too: 320 wide, but on 3.5" glass.
    return (base == 1 && (t.width() >= 400 || large())) ? 2 : base;
}

uint8_t uiMenuTextSize(TFT_eSPI& t) {
    if (t.height() < 200) s_compact = true;
    const int s = (t.width() >= 400 ? 3 : 2) + fontDelta(Settings::FontKind::MENUS);
    return (uint8_t)(s < 1 ? 1 : s > 4 ? 4 : s);
}

// ---- FONTS ------------------------------------------------------------------
#ifdef LOAD_FONT4
static const int PET_FACES_N = 4;   // the pets' ladder, below
#else
static const int PET_FACES_N = 3;
#endif
// See theme.h. A stored step is -2..+2 around the size each board was built
// with; every consumer clamps it to the sizes it actually has. A stored face
// is 0 (as built), 1 PIXEL (the 6x8 system font) or 2 SMOOTH (font 2).
int8_t fontDelta(Settings::FontKind k) {
    int s = (int)Settings::fontStep(k) - 2;
    return (int8_t)(s < -2 ? -2 : s > 2 ? 2 : s);
}
void fontRange(TFT_eSPI& t, Settings::FontKind k, int8_t& lo, int8_t& hi) {
    using Settings::FontKind;
    switch (k) {
        case FontKind::MENUS: {
            // The system font at sizes 1 to 4, around the 2 or 3 rows are.
            const int base = t.width() >= 400 ? 3 : 2;
            lo = (int8_t)(1 - base);
            hi = (int8_t)(s_compact ? 0 : 4 - base);
            break;
        }
        // Down to the 2.8in's sizes on the large panels, and never up: the
        // screens place their lines for the size they were built with.
        case FontKind::TEXT:     lo = s_large ? -1 : 0; hi = 0; break;
        // Labels are measured against their boxes, so up is always safe to
        // ask for; down only where they were stepped up to begin with.
        case FontKind::BUTTONS:  lo = s_large ? -1 : 0; hi = 2; break;
        // His bubble: four rungs (see speechApply()).
        case FontKind::BUBBLES:  lo = (int8_t)(s_large ? -2 : -1); hi = (int8_t)(s_compact ? 0 : s_large ? 1 : 2); break;
        // The XP tiles come in two sizes, 1x and 2x; a compact screen draws
        // its own mini tiles and has neither.
        case FontKind::XP_TILES: lo = (int8_t)(s_large && !s_compact ? -1 : 0); hi = (int8_t)(s_large || s_compact ? 0 : 1); break;
        // The pets' balloons: the 6x8 font, font 2, (font 4,) font 2 doubled.
        case FontKind::PETS:     lo = (int8_t)(s_large ? -1 : 0); hi = (int8_t)(s_compact ? 0 : PET_FACES_N - 1 - (s_large ? 1 : 0)); break;
        default:                 lo = hi = 0; break;
    }
}
const char* fontStepName(int8_t step) {
    static const char* const N[5] = { "TINY", "SMALLER", "NORMAL", "BIGGER", "HUGE" };
    return N[(step < -2 ? -2 : step > 2 ? 2 : step) + 2];
}
void setFontDelta(TFT_eSPI& t, Settings::FontKind k, int step) {
    int8_t lo, hi;
    fontRange(t, k, lo, hi);
    if (step < lo) step = lo;
    if (step > hi) step = hi;
    Settings::setFontStep(k, (uint8_t)(step + 2));
}
bool fontHasFace(Settings::FontKind k) {
    return k == Settings::FontKind::MENUS || k == Settings::FontKind::BUTTONS ||
           k == Settings::FontKind::BUBBLES || k == Settings::FontKind::PETS;
}
bool fontSmooth(Settings::FontKind k) {
    const uint8_t f = fontHasFace(k) ? Settings::fontFace(k) : 0;
    if (f == 1) return false;
    if (f == 2) return true;
    // As built: menus in the system font, buttons in font 2 on the large
    // panels; his bubble and the pets' balloons in font 2 from the rung that
    // has it (the 6x8 font below that).
    if (k == Settings::FontKind::BUBBLES) return (s_large ? 2 : 1) + fontDelta(k) >= 1;
    if (k == Settings::FontKind::PETS)    return (s_large ? 1 : 0) + fontDelta(k) >= 1;
    return k == Settings::FontKind::BUTTONS && s_large;
}
void toggleFontFace(Settings::FontKind k) {
    if (fontHasFace(k)) Settings::setFontFace(k, fontSmooth(k) ? 1 : 2);
}
int xpTileScale() {
    const int k = (s_large ? 2 : 1) + fontDelta(Settings::FontKind::XP_TILES);
    return k < 1 ? 1 : k > 2 ? 2 : k;
}

// How tall a face is: the system font 8 rows a size, font 2 16, font 4 26.
static int faceH(uint8_t font, uint8_t size) { return (font == 4 ? 26 : font == 2 ? 16 : 8) * size; }

// The face menuFontOn() last set, for menuFontSmaller() to step down from.
// Asked for as the system font at a size; a menu set to SMOOTH gets the
// smooth face nearest below it -- font 2 (16 rows), font 4 (26) on the boards
// that carry it, font 2 doubled (32) -- and one set to PIXEL gets the system
// font where it would have had font 2.
static uint8_t s_menuFont = 1, s_menuSize = 1;
static void menuFace(TFT_eSPI& t, uint8_t font, uint8_t size) {
    const uint8_t face = Settings::fontFace(Settings::FontKind::MENUS);
    if (face == 2 && font == 1) {
#ifdef LOAD_FONT4
        if (size == 3) { font = 4; size = 1; }
        else
#endif
        { font = 2; size = size >= 4 ? 2 : 1; }
    }
    else if (face == 1 && font == 2) { font = 1; size = (uint8_t)(size * 2); }
    s_menuFont = font; s_menuSize = size;
    t.setTextFont(font);
    t.setTextSize(size);
}
void menuFontSized(TFT_eSPI& t, int size) { menuFace(t, 1, (uint8_t)(size < 1 ? 1 : size > 4 ? 4 : size)); }
void menuFontOn(TFT_eSPI& t, bool narrow) {
    if (!narrow) {
        menuFontSized(t, uiMenuTextSize(t));
        return;
    }
    // A narrow row's face was the body font -- font 2 on the large panels,
    // the system font elsewhere -- and that, not TEXT, is what MENUS moves:
    // down to the system font, up through its sizes 2 and 3.
    const int8_t s = fontDelta(Settings::FontKind::MENUS);
    if (s < 0)        menuFace(t, 1, 1);
    else if (s > 0)   menuFace(t, 1, (uint8_t)(1 + s));
    else              menuFace(t, s_large ? 2 : 1, 1);
}
void subListTextSize(TFT_eSPI& t, bool compact, const char* label, const char* value, int w) {
    const int base = compact ? 1 : 2;
    int ts = base + fontDelta(Settings::FontKind::MENUS);
    if (ts < 1) ts = 1;
    if (ts > 4) ts = 4;
    menuFontSized(t, ts);
    while (ts > base && t.textWidth(label) + (value ? t.textWidth(value) + 8 : 0) > w - 26) menuFontSized(t, --ts);
}
bool menuFontSmaller(TFT_eSPI& t) {
    if (s_menuFont == 4) { s_menuFont = 2; t.setTextFont(2); return true; }
    if (s_menuSize > 1)  { s_menuSize--; t.setTextSize(s_menuSize); return true; }
    if (s_menuFont == 2) { s_menuFont = 1; t.setTextFont(1); return true; }
    return false;
}

// His bubble, a rung at a time. In font 2 (SMOOTH, as built): the 6x8 font,
// font 2, font 2 doubled, font 2 tripled -- the 2.8in boards speak on the
// second rung and the large panels on the third. In PIXEL: the system font
// at 1, 2, 3, 4. BUBBLES moves the rung. speechFontOn() picks it and the
// rest answer for the rung it picked, so a caller that steps down with
// speechFontSmaller() gets measurements that match.
static int  s_speechLvl = 1, s_speechBase = 1;
static bool s_speechPixel = false;
static void speechApply(TFT_eSPI& t) {
    if (s_speechPixel)    { t.setTextFont(1); t.setTextSize((uint8_t)(s_speechLvl + 1)); return; }
    if (s_speechLvl == 0) { t.setTextFont(1); t.setTextSize(1); return; }
    bubbleFontOn(t);
    t.setTextSize(s_speechLvl);
}
void speechFontOn(TFT_eSPI& t, bool small) {
    s_speechBase  = small ? 1 : (s_large ? 2 : 1);
    s_speechPixel = !small && Settings::fontFace(Settings::FontKind::BUBBLES) == 1;
    int lvl = small ? 1 : s_speechBase + fontDelta(Settings::FontKind::BUBBLES);
    s_speechLvl = lvl < 0 ? 0 : lvl > 3 ? 3 : lvl;
    speechApply(t);
}
bool speechAboveNormal()        { return s_speechLvl > s_speechBase; }
void speechFontSmaller(TFT_eSPI& t) { if (s_speechLvl > 0) { s_speechLvl--; speechApply(t); } }
int speechScale()  { return s_speechPixel ? s_speechLvl + 1 : (s_speechLvl == 0 ? 1 : s_speechLvl); }
int speechTextH()  { return (s_speechPixel || s_speechLvl == 0) ? 8 : bubbleTextH(); }
int speechAscent() { return (s_speechPixel || s_speechLvl == 0) ? 0 : bubbleAscent(); }

// A button label's faces, smallest first: the system font, font 2 (as tall
// as size 2, about as narrow as size 1), then the system font at 2, 3, 4.
// BUTTONS moves a label along this from the face it would have had, and the
// label takes the biggest face at or below that which its box can hold. Set
// to PIXEL or SMOOTH, it moves along that face's own sizes instead.
struct LabelFace { uint8_t font, size; };
static const LabelFace LABEL_FACES[]  = { {1, 1}, {2, 1}, {1, 2}, {1, 3}, {1, 4} };
static const LabelFace PIXEL_FACES[]  = { {1, 1}, {1, 2}, {1, 3}, {1, 4} };
#ifdef LOAD_FONT4
static const LabelFace SMOOTH_FACES[] = { {2, 1}, {4, 1}, {2, 2}, {2, 3} };
#else
static const LabelFace SMOOTH_FACES[] = { {2, 1}, {2, 2}, {2, 3} };
#endif
static const int SMOOTH_N = sizeof(SMOOTH_FACES) / sizeof(SMOOTH_FACES[0]);
// The pets' balloons, smallest first. As built: the 6x8 font on the small
// panels, font 2 (bold) on the large ones; PETS moves along this, and a
// PIXEL or SMOOTH pick along that face's own sizes.
#ifdef LOAD_FONT4
static const LabelFace PET_FACES[] = { {1, 1}, {2, 1}, {4, 1}, {2, 2} };
#else
static const LabelFace PET_FACES[] = { {1, 1}, {2, 1}, {2, 2} };
#endif
static const LabelFace PET_PIXEL[] = { {1, 1}, {1, 2}, {1, 3} };
static uint8_t s_petFont = 1, s_petSize = 1;
static void petFace(TFT_eSPI& t, uint8_t font, uint8_t size) {
    s_petFont = font; s_petSize = size;
    t.setTextFont(font);
    t.setTextSize(size);
}
void petFontOn(TFT_eSPI& t) {
    const uint8_t face = Settings::fontFace(Settings::FontKind::PETS);
    const LabelFace* L = face == 1 ? PET_PIXEL : face == 2 ? PET_FACES + 1 : PET_FACES;
    const int n = face == 1 ? 3 : face == 2 ? PET_FACES_N - 1 : PET_FACES_N;
    // The rung the board was built with, on this ladder.
    const int native = face == 2 ? 0 : (s_large ? 1 : 0);
    int lvl = native + fontDelta(Settings::FontKind::PETS);
    if (lvl < 0) lvl = 0;
    if (lvl >= n) lvl = n - 1;
    petFace(t, L[lvl].font, L[lvl].size);
}
bool petFontSmaller(TFT_eSPI& t) {
    if (s_petFont == 4) { petFace(t, 2, 1); return true; }
    if (s_petSize > 1)  { petFace(t, s_petFont, s_petSize - 1); return true; }
    if (s_petFont == 2) { petFace(t, 1, 1); return true; }
    return false;
}

// Moves from (font, size) by the BUTTONS step to the biggest face that fits
// maxW x maxH, and leaves it set. Nothing smaller than the ladder's first.
static void labelFaceStep(TFT_eSPI& t, const char* label, uint8_t& font, uint8_t& size, int maxW, int maxH) {
    const int8_t step = fontDelta(Settings::FontKind::BUTTONS);
    const uint8_t face = Settings::fontFace(Settings::FontKind::BUTTONS);
    if (step == 0 && face == 0) return;
    const LabelFace* L = face == 1 ? PIXEL_FACES : face == 2 ? SMOOTH_FACES : LABEL_FACES;
    const int n = face == 1 ? 4 : face == 2 ? SMOOTH_N : 5;
    // Where the face it would have had sits on this ladder: the tallest
    // rung no taller than it (the first, if all are).
    const int h0 = faceH(font, size);
    int at = 0;
    for (int i = 0; i < n; i++) {
        const int hi = faceH(L[i].font, L[i].size);
        if (hi < h0 || (hi == h0 && (face != 0 || (L[i].font == font && L[i].size == size)))) at = i;
    }
    int target = at + step;
    if (target < 0) target = 0;
    if (target >= n) target = n - 1;
    // The biggest that fits; when not even the ladder's first does (a box
    // sized for the 6x8 font, set to SMOOTH), the face it would have had.
    for (int i = target; i >= 0; i--) {
        t.setTextFont(L[i].font);
        t.setTextSize(L[i].size);
        if (t.textWidth(label) <= maxW && t.fontHeight() <= maxH) {
            font = L[i].font; size = L[i].size;
            break;
        }
    }
    t.setTextFont(font);
    t.setTextSize(size);
}

void hotButton(int, int, int, int, const char*) {}

void drawButton(TFT_eSPI& t, int x, int y, int w, int h,
                const char* label, bool pressed, uint8_t textSize) {
    uint16_t fill = pressed ? PURPLE : BG;
    uint16_t fg   = pressed ? labelOn(PURPLE) : CYAN;
    t.fillRect(x, y, w, h, fill);
    t.drawRect(x, y, w, h, PURPLE);
    // Button labels are short and their boxes grew with the panel, so this is
    // the safest place for the step-up. But not every button is a third of the
    // screen: the phone screen's QWERTY and BACK sit in boxes sized for size-1
    // text, and the bigger label ran straight out of them with its brackets
    // cut off. So the step-up has to earn its place -- measure it, and keep
    // the smaller size if it does not fit. That makes this self-limiting for
    // every button on every screen instead of a list of exceptions.
    uint8_t ts = uiTextSize(t, textSize);
    if (ts != textSize) {
        t.setTextSize(ts);
        if (t.textWidth(label) > w - 6 || t.fontHeight() > h - 2) ts = textSize;
    }
    // A large panel's label that cannot take size 2 gets font 2 rather than
    // the 8-row system font: about as wide, half again as tall.
    bool body = false;
    if (ts == 1 && textSize == 1 && large() && h >= 20) {
        t.setTextFont(2);
        t.setTextSize(1);
        body = t.textWidth(label) <= w - 6;
        if (!body) t.setTextFont(1);
    }
    // FONTS > BUTTONS moves that along the label faces, measured against
    // the box like the step-up above.
    uint8_t font = body ? 2 : 1;
    t.setTextSize(ts);
    labelFaceStep(t, label, font, ts, w - 6, h - 2);
    t.setTextColor(fg, fill);
    int tw = t.textWidth(label);
    int th = t.fontHeight();
    t.setCursor(x + (w - tw) / 2, y + (h - th) / 2);
    t.print(label);
    if (font != 1) t.setTextFont(1);
}

void drawWin95Button(TFT_eSPI& t, int x, int y, int w, int h,
                     const char* label, bool sunken, bool bold) {
    // Flat: an outline, filled green while pressed.
    (void)bold;
    const uint16_t fill = sunken ? GREEN : BG;
    t.fillRect(x, y, w, h, fill);
    t.drawRect(x, y, w, h, GREEN);
    if (!label || !*label) return;
    const uint8_t callerFont = t.textfont;
    t.setTextSize(1);
    t.setTextWrap(false);
    t.setTextColor(sunken ? BG : WHITE, fill);
    uint8_t font = 1, size = 1;
    if (large() && h >= 20) {
        t.setTextFont(2);
        if (t.textWidth(label) > w - 8) t.setTextFont(1);
        else font = 2;
    }
    labelFaceStep(t, label, font, size, w - 8, h - 4);
    t.setCursor(x + (w - t.textWidth(label)) / 2, y + (h - t.fontHeight()) / 2);
    t.print(label);
    t.setTextSize(1);
    t.setTextFont(callerFont);
}

int drawWin95Window(TFT_eSPI& t, int x, int y, int w, int h, const char* title) {
    // Flat: a black box, a green outline, the title on a green strip.
    const int TB = 18;
    t.fillRect(x, y, w, h, BG);
    t.drawRect(x, y, w, h, GREEN);
    t.fillRect(x + 1, y + 1, w - 2, TB, GREEN);
    const uint8_t callerFont = t.textfont;
    t.setTextFont(1);
    t.setTextSize(1);
    t.setTextWrap(false);
    t.setTextColor(BG, GREEN);
    t.setCursor(x + 6, y + 1 + (TB - 8) / 2);
    t.print(title);
    t.setTextFont(callerFont);
    return y + 1 + TB + 6;
}

ButtonBarGeom computeButtonBar(int screenW, int screenH) {
    ButtonBarGeom g;
    // Half of the original 40px (which was sized to comfortably clear
    // ~9mm finger-touch-target guidance) — explicitly requested smaller
    // to free up more room above for content. Still tappable, just a
    // tighter target than the original guidance-driven size.
    g.h = 20;
    const int margin = 8, gap = 8;
    g.y = screenH - g.h - 6;
    int bw = (screenW - 2 * margin - 2 * gap) / 3;
    g.w[0] = g.w[1] = g.w[2] = bw;
    g.x[0] = margin;
    g.x[1] = g.x[0] + bw + gap;
    g.x[2] = g.x[1] + bw + gap;
    return g;
}

void drawButtonBar(TFT_eSPI& t, ButtonId highlighted, ButtonBarMode mode) {
    ButtonBarGeom g = computeButtonBar(t.width(), t.height());
    if (mode == ButtonBarMode::SCAN_PICKER) {
        drawButton(t, g.x[0], g.y, g.w[0], g.h, "[ BLE ]",  highlighted == ButtonId::SCAN);
        drawButton(t, g.x[1], g.y, g.w[1], g.h, "[ WIFI ]", highlighted == ButtonId::LOG);
        drawButton(t, g.x[2], g.y, g.w[2], g.h, "[ BACK ]", highlighted == ButtonId::CLR);
        return;
    }
    drawButton(t, g.x[0], g.y, g.w[0], g.h, "[ SCAN ]", highlighted == ButtonId::SCAN);
    drawButton(t, g.x[1], g.y, g.w[1], g.h, "[ LOG ]",  highlighted == ButtonId::LOG);
    // MODE: the main screen, the desk and TERMINAL MODE in turn (main.cpp).
    drawButton(t, g.x[2], g.y, g.w[2], g.h, mode == ButtonBarMode::LOG ? "[ CLR ]" : "[ MODE ]",
               highlighted == ButtonId::CLR);
}

ButtonId hitTestButtonBar(int x, int y, int screenW, int screenH) {
    ButtonBarGeom g = computeButtonBar(screenW, screenH);
    if (y < g.y || y > g.y + g.h) return ButtonId::NONE;
    if (x >= g.x[0] && x <= g.x[0] + g.w[0]) return ButtonId::SCAN;
    if (x >= g.x[1] && x <= g.x[1] + g.w[1]) return ButtonId::LOG;
    if (x >= g.x[2] && x <= g.x[2] + g.w[2]) return ButtonId::CLR;
    return ButtonId::NONE;
}

void drawScanline(TFT_eSPI& t, int y, uint16_t color) {
    t.drawFastHLine(0, y, t.width(), color);
}

void drawScrollbar(TFT_eSPI& t, int x, int y, int h,
                   int totalItems, int visibleItems, int scrollOffset) {
    if (totalItems <= visibleItems || visibleItems <= 0) return;
    const uint16_t lineCol = PURPLE, thumbCol = CYAN;
    t.drawFastVLine(x, y, h, lineCol);
    int thumbH = h * visibleItems / totalItems;
    if (thumbH < 6) thumbH = 6;
    int maxScroll = totalItems - visibleItems;
    if (scrollOffset > maxScroll) scrollOffset = maxScroll;
    if (scrollOffset < 0) scrollOffset = 0;
    int travel = h - thumbH;
    int thumbY = y + (maxScroll > 0 ? (travel * scrollOffset / maxScroll) : 0);
    t.fillRect(x - 1, thumbY, 3, thumbH, thumbCol);
}

// The per-type artwork, picked from the Icon Lab (2026-11-28). It lives in its
// own file because it is long and generated from the lab's designs; see the
// notes at the top of it.
#include "type_icons_art.h"

void drawPulsingBorder(TFT_eSPI& t, uint32_t now, uint16_t a, uint16_t b,
                       uint8_t thick) {
    // 1.5 s sine pulse, fade between a and b
    float phase = (float)((now / 10) % 1500) / 1500.0f * 6.2831853f;
    float s = 0.5f + 0.5f * sinf(phase);
    uint16_t col = blend(a, b, (uint16_t)(s * 256.0f));
    int w = t.width();
    int h = t.height();
    for (int i = 0; i < thick; i++) {
        t.drawFastHLine(0, i, w, col);
        t.drawFastHLine(0, h - 1 - i, w, col);
        t.drawFastVLine(i, 0, h, col);
        t.drawFastVLine(w - 1 - i, 0, h, col);
    }
}

// fish -- and the ESP32-C5 has no floating-point unit. On it, every one of
// those was a few hundred instructions of software arithmetic, and the
// tank drew at eight frames a second (bg 77 ms, 2026-10-02). The Xtensa
// boards have the unit and never noticed; this costs them nothing either.
int isin256(uint16_t a) {   // in theme.h too: the pets use it
    static const uint16_t Q[65] = {
          0,   6,  13,  19,  25,  31,  38,  44,  50,  56,  62,  68,  74,  80,  86,  92,
         98, 104, 109, 115, 121, 126, 132, 137, 142, 147, 152, 157, 162, 167, 172, 177,
        181, 185, 190, 194, 198, 202, 206, 209, 213, 216, 220, 223, 226, 229, 231, 234,
        237, 239, 241, 243, 245, 247, 248, 250, 251, 252, 253, 254, 255, 255, 256, 256, 256 };
    const uint16_t q = a & 0x3FFF;                        // position within the quarter
    const uint16_t i = (a & 0x4000) ? (0x3FFF - q) : q;  // second and fourth quarters run back
    const int lo = Q[i >> 8], hi = Q[(i >> 8) + 1];
    const int v  = lo + (((hi - lo) * (i & 0xFF)) >> 8);
    return (a & 0x8000) ? -v : v;
}
static inline int icos256(uint16_t a) { return isin256((uint16_t)(a + 0x4000)); }

void dimRegion(TFT_eSPI& t, int x, int y, int w, int h, uint8_t amount) {
    if (amount == 0) return;
    if (amount >= 250) { t.fillRect(x, y, w, h, BG); return; }
    // amount -> row spacing: 128 blanks every other row, 85 every third,
    // 64 every fourth, and so on. Below ~50 the effect stops being worth
    // the pass at all.
    const int step = 255 / (int)amount + 1;
    if (step < 2) { t.fillRect(x, y, w, h, BG); return; }
    for (int yy = y + (step - 1); yy < y + h; yy += step)
        t.drawFastHLine(x, yy, w, BG);
}

// 18 and 22 used to cut lines short ("Press the trackball to wake" showed
// as "Press the trackball t"); drawToast() keeps the box on the screen.
static char     s_toastHead[24] = {0};
static char     s_toastSub[40]  = {0};
static uint16_t s_toastAccent   = 0;
static uint32_t s_toastUntil    = 0;

void showToast(const char* head, const char* sub, uint16_t accent, uint32_t ms) {
    strncpy(s_toastHead, head ? head : "", sizeof(s_toastHead) - 1);
    s_toastHead[sizeof(s_toastHead) - 1] = 0;
    strncpy(s_toastSub, sub ? sub : "", sizeof(s_toastSub) - 1);
    s_toastSub[sizeof(s_toastSub) - 1] = 0;
    s_toastAccent = accent;
    s_toastUntil  = millis() + ms;
}

bool toastUp(uint32_t now) { return s_toastUntil && (int32_t)(now - s_toastUntil) < 0; }

void drawToast(TFT_eSPI& t, uint32_t now) {
    if (!s_toastUntil) return;
    if ((int32_t)(now - s_toastUntil) >= 0) { s_toastUntil = 0; return; }

    const int w = t.width(), h = t.height();
    t.setTextSize(2);
    int bw = t.textWidth(s_toastHead) + 30;
    if (s_toastSub[0]) {
        bodyFontOn(t);
        const int sw = t.textWidth(s_toastSub) + 30;
        if (sw > bw) bw = sw;
        bodyFontOff(t);
    }
    if (bw > w - 20) bw = w - 20;
    const int bh = s_toastSub[0] ? (s_large ? 56 : 48) : 34;
    const int bx = (w - bw) / 2, by = (h - bh) / 2;

    t.fillRect(bx, by, bw, bh, BG);
    t.drawRect(bx, by, bw, bh, s_toastAccent);
    t.drawRect(bx + 1, by + 1, bw - 2, bh - 2, blend(s_toastAccent, BG, 160));

    t.setTextSize(2);
    t.setTextColor(s_toastAccent, BG);
    t.setCursor(bx + (bw - t.textWidth(s_toastHead)) / 2, by + 8);
    t.print(s_toastHead);
    if (s_toastSub[0]) {
        bodyFontOn(t);
        t.setTextColor(WHITE, BG);
        // A narrow panel (the StickS3, the watch) can't fit the longest
        // lines: drop letters off the end rather than spill past the box.
        char sub[sizeof(s_toastSub)];
        strcpy(sub, s_toastSub);
        for (size_t n = strlen(sub); n > 1 && t.textWidth(sub) > bw - 8; ) sub[--n] = 0;
        t.setCursor(bx + (bw - t.textWidth(sub)) / 2, by + 31);
        t.print(sub);
        bodyFontOff(t);
    }
}

void drawSignalRadar(TFT_eSPI& t, int cx, int cy, int r, uint32_t now,
                     int8_t rssi, float bearingRad) {
    t.drawCircle(cx, cy, r,           blend(BG, CYAN, 90));
    t.drawCircle(cx, cy, r * 2 / 3,   blend(BG, CYAN, 60));
    t.drawCircle(cx, cy, r / 3,       blend(BG, CYAN, 40));
    t.drawFastHLine(cx - r, cy, 2 * r, blend(BG, CYAN, 30));
    t.drawFastVLine(cx, cy - r, 2 * r, blend(BG, CYAN, 30));

    // Continuously rotating sweep line.
    float sweep = (float)(now % 2000) / 2000.0f * 6.2831853f;
    int sx = cx + (int)(sinf(sweep) * r);
    int sy = cy - (int)(cosf(sweep) * r);
    t.drawLine(cx, cy, sx, sy, blend(BG, GREEN, 200));

    // Blip: stronger signal (less negative rssi) sits closer to center.
    float sigT = (float)(rssi + 90) / 60.0f;   // -90dBm..-30dBm -> 0..1
    if (sigT < 0.0f) sigT = 0.0f;
    if (sigT > 1.0f) sigT = 1.0f;
    float blipR = r * (1.0f - sigT * 0.85f);
    int bx = cx + (int)(sinf(bearingRad) * blipR);
    int by = cy - (int)(cosf(bearingRad) * blipR);
    uint16_t blipCol = (sigT > 0.66f) ? RED : (sigT > 0.33f ? AMBER : GREEN);
    t.fillCircle(bx, by, 3, blipCol);
    t.drawCircle(bx, by, 5, blend(BG, blipCol, 120));

    t.drawCircle(cx, cy, r, VAPOR_PINK);
}

// Ported from squachy.cpp verbatim (was a private static there,
// duplicated for LOG's MORE INFO panel until this promotion) -- see
// its declaration in theme.h for the full behavior notes.
//
// lines[][48], not [40]: confirmed on real hardware that a wide-enough
// maxW (a caller with real screen width to spare) let a line accumulate
// several words -- each individually well under maxW in pixels -- past
// the buffer's own char capacity before the width check ever tripped,
// silently truncating mid-word ("...Amazon's vid" instead of "video").
// The strlen() check added below is the actual fix (forces a break the
// moment the buffer itself would fill, independent of maxW); the wider
// buffer just means that happens less often in the first place.
// One body for both row widths: 48 for everything that has always used it,
// 80 for running text on the large panels, where font 2 fits 70 letters to a
// landscape line and a 48-letter row stopped every line two thirds across.
template <size_t N>
static uint8_t wrapInto(TFT_eSPI& t, const char* text, int maxW,
                        char lines[][N], uint8_t maxLines) {
    // 320, not the original 160 -- fine for every short quip/bubble
    // this ran on originally, but LOG's MORE INFO panel passes real
    // paragraph-length explanations (the RSSI/confidence primer alone
    // is ~290 chars), which strncpy was silently truncating before a
    // single word ever got wrapped. The 80-letter form (the large panels)
    // takes 640: the longest MORE INFO explanations run past 320, and with
    // paging there is room to show every word of them.
    char buf[N == 80 ? 640 : 320];
    strncpy(buf, text, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;

    uint8_t n = 0;
    // Cleared by its first byte, not with = "": in the web emulator (em++ -Os)
    // that initializer also zeroed buf[0] right beside it, so every wrapped
    // paragraph came out empty -- the INFO primer and the colour check's hint.
    char lineBuf[N];
    lineBuf[0] = 0;
    char* word = strtok(buf, " ");
    while (word) {
        char trial[N];
        if (lineBuf[0]) snprintf(trial, sizeof(trial), "%s %s", lineBuf, word);
        else            snprintf(trial, sizeof(trial), "%s", word);
        bool tooWide = lineBuf[0] &&
                       (t.textWidth(trial) > maxW || strlen(trial) >= sizeof(lineBuf) - 1);
        if (tooWide) {
            if (n >= maxLines - 1) break; // out of lines -- let the rest go rather than drop it silently
            strncpy(lines[n], lineBuf, sizeof(lines[n]) - 1); lines[n][sizeof(lines[n]) - 1] = 0; n++;
            strncpy(lineBuf, word, sizeof(lineBuf) - 1); lineBuf[sizeof(lineBuf) - 1] = 0;
        } else {
            strncpy(lineBuf, trial, sizeof(lineBuf) - 1); lineBuf[sizeof(lineBuf) - 1] = 0;
        }
        word = strtok(nullptr, " ");
    }
    if (lineBuf[0] && n < maxLines) {
        strncpy(lines[n], lineBuf, sizeof(lines[n]) - 1); lines[n][sizeof(lines[n]) - 1] = 0; n++;
    }
    return n;
}

uint8_t wrapText(TFT_eSPI& t, const char* text, int maxW,
                 char lines[][48], uint8_t maxLines) {
    return wrapInto<48>(t, text, maxW, lines, maxLines);
}
uint8_t wrapText(TFT_eSPI& t, const char* text, int maxW,
                 char lines[][80], uint8_t maxLines) {
    return wrapInto<80>(t, text, maxW, lines, maxLines);
}

// Info panel geometry -- see theme.h's comment on drawInfoPanel() for
// what this is/who uses it.
// The compact panels' rows (and the small panels' narrow ones) and the large
// panels' rows. A board is one or the
// other (or neither), never both, so they share one block: 2.5 KB, not 3.6.
// The same block is the draw scratch other screens borrow (theme.h,
// scratchClaim): the panel claims it back before each use.
static const uint8_t INFO_COMPACT_MAX = 24, INFO_WIDE_MAX = 32;
alignas(4) static union {
    char    compact[INFO_COMPACT_MAX][48];
    char    wide[INFO_WIDE_MAX][80];
    uint8_t raw[SCRATCH_BYTES];
} s_infoRows;
static_assert(sizeof s_infoRows == SCRATCH_BYTES, "the scratch is the info rows");
static const void* s_scratchWho = nullptr;
uint8_t* scratchClaim(const void* who) {
    s_scratchWho = who;
    return s_infoRows.raw;
}
const void* scratchHolder() { return s_scratchWho; }

static void infoRects(int screenW, int screenH,
                       int& px, int& py, int& pw, int& ph,
                       int& headingY,
                       int& squachyCx, int& squachyBaseY, float& squachyScale, int& squachyWander,
                       int& textTop, int& textMaxW,
                       int& btnX, int& btnY, int& btnW, int& btnH) {
    // As much of the screen as the panel can reasonably use -- the
    // description text (size 1, see drawInfoPanel()) still needs real
    // room, and a small-margin modal reads fine here since it's the
    // only thing on screen while it's up.
    // Wider and taller on the large panels, where the text is the body font.
    // In portrait there it takes most of the height too: the text is
    // size 2, 25 letters to a line, and the longest explanation needs 13.
    const bool big = s_large;
    pw = screenW - 16;
    if (pw > (big ? 440 : 300)) pw = big ? 440 : 300;
    ph = screenH - 8;
    const int phMax = big ? (screenH > screenW ? 440 : 304) : 260;
    if (ph > phMax) ph = phMax;
    px = (screenW - pw) / 2;
    py = (screenH - ph) / 2;

    headingY = py + 6;
    squachyCx = px + pw / 2;
    squachyScale = 0.78f;
    squachyBaseY = py + 88;
    squachyWander = pw / 2 - 40;
    if (squachyWander < 0) squachyWander = 0;
    textTop = py + (big ? 92 : 104);
    textMaxW = pw - 16;

    btnH = big ? 32 : 26;
    btnW = pw - 20;
    btnX = px + 10;
    btnY = py + ph - btnH - 8;
}

// On a compact screen the text is shown a page at a time, and GOT IT reads
// MORE until the last one. The page goes back to the first whenever the
// panel has not been drawn for a moment, which is how a new one opens.
static uint8_t  s_infoPage = 0, s_infoPages = 1;
static uint32_t s_infoDrawnAt = 0;
bool infoPanelHitDismiss(int x, int y, int screenW, int screenH) {
    // The new card (info_card.h) takes the tap while it is the one up.
    if (!s_compact && InfoCard::fresh(millis())) return InfoCard::tapCloses(x, y, screenW, screenH);
    if (s_compact) {
        const int bw = screenW - 28, bh = 18, bx = 14, by = screenH - 4 - 4 - bh;
        if (!(x >= bx && x <= bx + bw && y >= by && y <= by + bh)) return false;
        static uint32_t last = 0;
        const uint32_t now = millis();
        if (now - last < 250) return false;     // one press, one page
        last = now;
        if (s_infoPage + 1 < s_infoPages) { s_infoPage++; return false; }
        s_infoPage = 0;
        return true;
    }
    int px, py, pw, ph, headingY, squachyCx, squachyBaseY, squachyWander, textTop, textMaxW, btnX, btnY, btnW, btnH;
    float squachyScale;
    infoRects(screenW, screenH, px, py, pw, ph, headingY, squachyCx, squachyBaseY, squachyScale, squachyWander,
              textTop, textMaxW, btnX, btnY, btnW, btnH);
    if (!(x >= btnX && x <= btnX + btnW && y >= btnY && y <= btnY + btnH)) return false;
    // Every panel pages its text the way the compact ones do: the button
    // reads MORE until the last page. Only the large panels used to, so on
    // the 2.8" and the watch a long paragraph ran on behind the button.
    {
        static uint32_t last = 0;
        const uint32_t now = millis();
        if (now - last < 250) return false;     // one press, one page
        last = now;
        if (s_infoPage + 1 < s_infoPages) { s_infoPage++; return false; }
        s_infoPage = 0;
    }
    return true;
}

void drawInfoPanel(TFT_eSPI& t, int w, int h, uint32_t now,
                   const char* typeName, const char* text) {
    // A detection's MORE INFO: the card main.cpp fed this frame. The primer
    // (no typeName), Bingo and the small boards keep the panel below.
    if (!s_compact && typeName && InfoCard::fresh(now)) { InfoCard::draw(t, w, h, now); return; }
    if (s_compact) {
        if (now - s_infoDrawnAt > 400) s_infoPage = 0;
        s_infoDrawnAt = now;
        const int px = 4, py = 4, pw = w - 8, ph = h - 8;
        t.fillRoundRect(px, py, pw, ph, 5, BG);
        t.drawRoundRect(px, py, pw, ph, 5, PURPLE);
        t.setTextWrap(false);
        int ly = py + 5;
        if (typeName) {
            t.setTextSize(1);
            t.setTextColor(VAPOR_PINK, BG);
            t.setCursor(px + (pw - t.textWidth(typeName)) / 2, ly);
            t.print(typeName);
            ly += 12;
        }
        const int btnH = 18, btnY = py + ph - btnH - 4;
        const int per = (btnY - 3 - ly) / 10;
        scratchClaim(&s_infoRows);
        char (*lines)[48] = s_infoRows.compact;
        t.setTextSize(1);
        const uint8_t n = wrapText(t, text, pw - 10, lines, INFO_COMPACT_MAX);
        s_infoPages = (uint8_t)(per > 0 ? (n + per - 1) / per : 1);
        if (!s_infoPages) s_infoPages = 1;
        if (s_infoPage >= s_infoPages) s_infoPage = 0;
        t.setTextColor(WHITE, BG);
        for (int i = s_infoPage * per; i < n && i < (s_infoPage + 1) * per; i++) {
            t.setCursor(px + 5, ly);
            t.print(lines[i]);
            ly += 10;
        }
        char lbl[24];
        if (s_infoPage + 1 < s_infoPages) snprintf(lbl, sizeof lbl, "[ MORE %u/%u ]", s_infoPage + 1, s_infoPages);
        else                              snprintf(lbl, sizeof lbl, "[ GOT IT ]");
        drawButton(t, px + 10, btnY, pw - 20, btnH, lbl, false, 1);
        return;
    }
    int px, py, pw, ph, headingY, squachyCx, squachyBaseY, squachyWander, textTop, textMaxW, btnX, btnY, btnW, btnH;
    float squachyScale;
    infoRects(w, h, px, py, pw, ph, headingY, squachyCx, squachyBaseY, squachyScale, squachyWander,
              textTop, textMaxW, btnX, btnY, btnW, btnH);

    t.fillRoundRect(px, py, pw, ph, 6, BG);
    t.drawRoundRect(px, py, pw, ph, 6, PURPLE);

    // No heading during the one-time RSSI/confidence primer page --
    // typeName is null then since that page isn't about any one type.
    if (typeName) {
        int tw = bangersTextWidth(typeName, BangersSize::MD);
        int maxTw = pw - 16;
        if (tw > maxTw) tw = maxTw; // clipped, not shrunk -- every real type name fits comfortably as-is
        drawBangersText(t, px + (pw - tw) / 2, headingY, typeName, VAPOR_PINK, BangersSize::MD);
    }

    (void)squachyCx; (void)squachyBaseY; (void)squachyScale; (void)squachyWander; (void)now;

    // The large panels set it at size 2, a page of as many lines as fit
    // above the button; everywhere else the size-1 seven it always had.
    // TEXT smaller sets it at size 1 there too, still paged.
    t.setTextSize(s_large && fontDelta(Settings::FontKind::TEXT) >= 0 ? 2 : 1);
    t.setTextWrap(false);
    t.setTextColor(WHITE, BG);
    const int step = s_large ? t.fontHeight() + 3 : 12;
    scratchClaim(&s_infoRows);
    char (*wide)[80] = s_infoRows.wide;
    // The narrow rows share the compact panel's buffer: room for a long
    // paragraph, paged above. (Seven lines on the stack cut the rest off.)
    char (*narrow)[48] = s_infoRows.compact;
    int per = (btnY - 4 - textTop) / step;
    if (per < 1) per = 1;
    const uint8_t n = s_large ? wrapText(t, text, textMaxW, wide, INFO_WIDE_MAX)
                              : wrapText(t, text, textMaxW, narrow, INFO_COMPACT_MAX);
    int first = 0, last = n;
    {
        if (now - s_infoDrawnAt > 400) s_infoPage = 0;   // a new panel opens on page one
        s_infoDrawnAt = now;
        s_infoPages = (uint8_t)((n + per - 1) / per);
        if (!s_infoPages) s_infoPages = 1;
        if (s_infoPage >= s_infoPages) s_infoPage = 0;
        first = s_infoPage * per;
        last  = first + per < n ? first + per : n;
    }
    int ly = textTop;
    for (int i = first; i < last; i++) {
        const char* line = s_large ? wide[i] : narrow[i];
        int lw = t.textWidth(line);
        t.setCursor(px + (pw - lw) / 2, ly);
        t.print(line);
        ly += step;
    }
    t.setTextSize(1);

    char lbl[24];
    if (s_infoPage + 1 < s_infoPages) snprintf(lbl, sizeof lbl, "[ MORE %u/%u ]", s_infoPage + 1, s_infoPages);
    else                                         snprintf(lbl, sizeof lbl, "[ GOT IT ]");
    drawButton(t, btnX, btnY, btnW, btnH, lbl, false, 2);
}

// ---- plain stand-ins for what used to be animated -------------------------
// The backgrounds, the glitch and the decorative headline face are gone: every
// screen gets a flat fill and the built-in font. These keep the calls the
// screens already make.

void drawSynthwave(TFT_eSPI& t, uint32_t, int yTop, int yBottom, float) { t.fillRect(0, yTop, t.width(), yBottom - yTop, BG); }
void drawDigitalRain(TFT_eSPI& t, uint32_t, int a, int b, bool) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawStarfield(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawFlyingToasters(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawAquarium(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawTerminalLog(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawFireflies(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawGibson(TFT_eSPI& t, uint32_t, int a, int b, const DetectionEngine&) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawFire(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }
void drawSnowfall(TFT_eSPI& t, uint32_t, int a, int b) { t.fillRect(0, a, t.width(), b - a, BG); }

void setStillBackdrop(bool) {}
bool stillBackdrop(TFT_eSPI&) { return true; }
uint32_t backgroundUs() { return 0; }
void drawActiveBackground(TFT_eSPI& t, uint32_t, int yStart, int yEnd, const DetectionEngine&, bool) {
    if (yEnd > yStart) t.fillRect(0, yStart, t.width(), yEnd - yStart, BG);
}
void releaseBackgroundBuffers() {}
void releaseClockBackdrop() {}
void drawTransitionGlitch(TFT_eSPI&, uint32_t, uint32_t) {}
bool glitchActive() { return false; }
void triggerGlitchBurst(uint8_t) {}
void drawGlitchStatic(TFT_eSPI&, int, int, int, int) {}
void drawGlitchText(TFT_eSPI& t, int y, const char* text, uint16_t color, uint32_t) {
    t.setTextFont(1);
    t.setTextSize(2);
    t.setTextColor(color, BG);
    t.setCursor((t.width() - t.textWidth(text)) / 2, y);
    t.print(text);
    t.setTextSize(1);
}

// Headlines: the built-in font, scaled. LG and MD at three times, SM at two.
static uint8_t headScale(BangersSize size) {
    return size == BangersSize::SM ? 2 : 3;
}
int bangersTextWidth(const char* s, BangersSize size) {
    return (int)strlen(s) * 6 * headScale(size);
}
void bangersInkBox(const char* s, BangersSize size, int& x0, int& y0, int& x1, int& y1) {
    const int k = headScale(size);
    x0 = 0; y0 = 0;
    x1 = (int)strlen(s) * 6 * k - k;
    y1 = 7 * k;
}
void drawBangersText(TFT_eSPI& t, int x, int y, const char* s, uint16_t color, BangersSize size) {
    t.setTextFont(1);
    t.setTextSize(headScale(size));
    t.setTextColor(color);
    t.setCursor(x, y);
    t.print(s);
    t.setTextSize(1);
}
void drawBangersOutline(TFT_eSPI&, int, int, const char*, uint16_t, BangersSize, uint8_t) {}

}  // namespace Theme

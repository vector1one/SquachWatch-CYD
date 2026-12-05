// SquachWatch-CYD — watched-target alert screen implementation
#include "ui_watchalert.h"
#include "theme.h"
#include "privacy.h"
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

// Shared by the drawing and the hit test so the two cannot drift -- the rule
// every other panel here follows. Full width minus a margin: it is the only
// control on the screen, so there is nothing for it to crowd.
static const int REMOVE_H = 26;
static void removeRect(TFT_eSPI& t, int& x, int& y, int& w, int& h) {
    const int margin = 10;
    w = t.width() - 2 * margin;
    if (w > 240) w = 240;
    h = REMOVE_H;
    x = (t.width() - w) / 2;
    y = t.height() - h - margin;
    if (Theme::compact()) { h = 20; y = t.height() - h - 4; }
}

// The full label needs ~22 characters and the narrowest portrait rotation
// cannot hold it. Shortened rather than shrunk: size-1 is already the
// smallest the built-in font offers.
static const char* removeLabel(TFT_eSPI& t, int w) {
    const char* full = "REMOVE FROM WATCH LIST";
    // At the size this button will actually be drawn. On a wide panel that is
    // size 2, where the full label wants 270 px in a 240 px box -- so it takes
    // the short word and keeps the bigger letters, rather than keeping all
    // twenty-two characters and being the one small button on the screen.
    t.setTextSize(Theme::uiTextSize(t, 1));
    const bool fits = t.textWidth(full) <= w - 8;
    t.setTextSize(1);
    return fits ? full : "UNWATCH";
}

// ---- LOCKED ON (2026-09-27) ---------------------------------------------------
// Picked from five design studies on a review page (SCOPE, SONAR, HUD,
// BULLSEYE, OPERATOR) after a first round of three (RED ALERT, WANTED, RADAR):
// a radar scope that has found the thing you told it to look for. The radar's distance is the signal,
// not a direction: the blip's angle is fixed per target, its radius is how
// strong it is, and its last few positions draw the approach.

namespace {

struct WatchView {
    const char*   label;
    DetectionType type;       // UNKNOWN when the log has no row for it
    bool          haveRssi;
    int8_t        rssi;
    float         f;          // signal as 0..1, -100 dBm to -30 dBm
    int8_t        trend;      // +1 closer, -1 further, 0 holding
};

WatchView gather(const DetectionEngine& eng) {
    WatchView v{};
    v.label = eng.watchLabel();
    v.type  = DetectionType::UNKNOWN;
    for (uint8_t i = 0; i < eng.logCount(); i++) {
        const Detection* d = eng.logAt(i);
        if (d && (eng.isWatched(d->mac, true) || eng.isWatched(d->mac, false))) {
            v.type = d->type;
            if (!v.label || !v.label[0]) v.label = d->name;
            break;
        }
    }
    if (!v.label || !v.label[0]) v.label = "UNKNOWN DEVICE";
    // Every line this screen draws goes through v.label.
    static char pv[40];
    v.label = Privacy::name(v.label, pv, sizeof pv);
    const uint8_t n = eng.watchRssiCount();
    if (n > 0) {
        v.haveRssi = true;
        v.rssi = eng.watchRssiAt(n - 1);
        int r = v.rssi; if (r < -100) r = -100; if (r > -30) r = -30;
        v.f = (float)(r + 100) / 70.0f;
        if (n >= 4) {
            const int before = (eng.watchRssiAt(n - 2) + eng.watchRssiAt(n - 3) + eng.watchRssiAt(n - 4)) / 3;
            if (v.rssi - before >= 3) v.trend = 1;
            else if (before - v.rssi >= 3) v.trend = -1;
        }
    }
    return v;
}

// The label, cut to fit w at the given size with a trailing "..".
void fitPrint(TFT_eSPI& t, int x, int y, const char* s, int w, uint8_t size, uint16_t col, bool centre) {
    char buf[28];
    snprintf(buf, sizeof buf, "%s", s);
    t.setTextSize(size);
    while (strlen(buf) > 3 && t.textWidth(buf) > w) {
        const size_t n = strlen(buf);
        buf[n - 3] = '.'; buf[n - 2] = '.'; buf[n - 1] = 0;
    }
    t.setTextColor(col);
    const int tw = t.textWidth(buf);
    t.setCursor(centre ? x + (w - tw) / 2 : x, y);
    t.print(buf);
}

// Ten blocks, cold on the left and hot on the right: how close, at a glance.
void trendLine(TFT_eSPI& t, int x, int y, const WatchView& v, uint16_t col, bool centreIn, int w) {
    char buf[32];
    const char* word = v.trend > 0 ? "CLOSER" : v.trend < 0 ? "FURTHER" : "HOLDING";
    snprintf(buf, sizeof buf, "%d dBm  %s", (int)v.rssi, word);
    t.setTextSize(1);
    t.setTextColor(col);
    const int tw = t.textWidth(buf) + 10;
    const int x0 = centreIn ? x + (w - tw) / 2 : x;
    t.setCursor(x0 + 10, y);
    t.print(buf);
    const uint16_t ac = v.trend > 0 ? (uint16_t)0xF920 : v.trend < 0 ? (uint16_t)0x06C0 : col;
    if (v.trend > 0)      t.fillTriangle(x0, y + 7, x0 + 6, y + 7, x0 + 3, y, ac);
    else if (v.trend < 0) t.fillTriangle(x0, y, x0 + 6, y, x0 + 3, y + 7, ac);
    else                  t.fillRect(x0, y + 3, 7, 2, ac);
}


int historyF(const DetectionEngine& eng, float* out, int maxN) {
    const uint8_t n = eng.watchRssiCount();
    const int from = n > maxN ? n - maxN : 0;
    int k = 0;
    for (int i = from; i < n; i++) {
        int r = eng.watchRssiAt((uint8_t)i); if (r < -100) r = -100; if (r > -30) r = -30;
        out[k++] = (float)(r + 100) / 70.0f;
    }
    return k;
}

float labelAngle(const char* label) {
    uint32_t hs = 2166136261u;
    for (const char* p = label; *p; p++) { hs ^= (uint8_t)*p; hs *= 16777619u; }
    return (float)(hs % 628) / 100.0f;
}

// The text column every variant shares: headline, name, type, trend, line.
void scope(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng, const WatchView& v,
           int rcx, int rcy, int R, bool tag) {
    const uint16_t g1 = (uint16_t)0x0240, g2 = (uint16_t)0x0480, g3 = (uint16_t)0x07E0;
    const float TAU = 6.2831853f;
    t.fillCircle(rcx, rcy, R, Theme::BLACK);
    const float a = (float)(now % 2400) / 2400.0f * TAU;
    for (int k = 5; k >= 1; k--) {
        const float a0 = a - (float)k * 0.09f, a1 = a - (float)(k - 1) * 0.09f;
        t.fillTriangle(rcx, rcy, rcx + (int)(cosf(a0) * R), rcy + (int)(sinf(a0) * R),
                       rcx + (int)(cosf(a1) * R), rcy + (int)(sinf(a1) * R), k <= 1 ? g2 : g1);
    }
    for (int k = 1; k <= 3; k++) t.drawCircle(rcx, rcy, R * k / 3, g2);
    t.drawCircle(rcx, rcy, R + 1, g3);
    t.drawFastHLine(rcx - R, rcy, 2 * R, g1);
    t.drawFastVLine(rcx, rcy - R, 2 * R, g1);
    t.drawLine(rcx, rcy, rcx + (int)(cosf(a) * R), rcy + (int)(sinf(a) * R), g3);

    const float b = labelAngle(v.label);
    auto radius = [&](float f) { return (float)R * (0.12f + 0.78f * (1.0f - f)); };
    // The approach: where it was on each of the last few readings.
    float hf[8];
    const int hn = historyF(eng, hf, 8);
    for (int i = 0; i + 1 < hn; i++) {
        const float rr = radius(hf[i]);
        t.fillCircle(rcx + (int)(cosf(b) * rr), rcy + (int)(sinf(b) * rr), i >= hn - 3 ? 2 : 1, g2);
    }
    const float rr = radius(v.haveRssi ? v.f : 0.3f);
    const int bx = rcx + (int)(cosf(b) * rr), by = rcy + (int)(sinf(b) * rr);
    float since = a - b; while (since < 0) since += TAU;
    const float fl = since < 1.2f ? 1.0f - since / 1.2f : 0.0f;
    t.fillCircle(bx, by, 3 + (int)(fl * 3.0f), Theme::blend(g2, Theme::WHITE, (uint16_t)(fl * 255.0f)));
    const int s = 10 + (int)(3.0f * sinf((float)(now % 800) / 800.0f * TAU));
    const uint16_t lc = ((now / 250) & 1u) ? (uint16_t)0xF920 : (uint16_t)0xFEC0;
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sy = -1; sy <= 1; sy += 2) {
            const int cx = bx + sx * s, cy = by + sy * s;
            t.drawFastHLine(sx < 0 ? cx : cx - 4, cy, 5, lc);
            t.drawFastVLine(cx, sy < 0 ? cy : cy - 4, 5, lc);
        }
    // A tag on a leader line: what it is, pinned to where it is.
    if (tag && v.type != DetectionType::UNKNOWN) {
        const char* nm = detectionTypeName(v.type);
        t.setTextSize(1);
        const int lw = t.textWidth(nm) + 6;
        const int dir = (cosf(b) > 0) ? -1 : 1;              // point the tag back toward the middle
        const int lx = bx + dir * (s + 10), ly = by - s - 10;
        t.drawLine(bx + dir * s, by - s, lx, ly + 5, lc);
        const int rx = dir > 0 ? lx : lx - lw;
        t.fillRect(rx, ly, lw, 11, Theme::BLACK);
        t.drawRect(rx, ly, lw, 11, g3);
        t.setTextColor(g3);
        t.setCursor(rx + 3, ly + 2);
        t.print(nm);
    }
}

// The scope on the left; LOCKED ON, the name and the trend on the right.
void drawOperator(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng, int hintY, bool advance) {
    const int w = t.width(), h = t.height();
    const WatchView v = gather(eng);
    const uint16_t g0 = (uint16_t)0x0120, g1 = (uint16_t)0x0240, g3 = (uint16_t)0x07E0;
    (void)g0; (void)g1;
    t.fillRect(0, 0, w, h, Theme::BG);
    if (Theme::compact()) {
        // 240x135: the scope on the left, the words in a column beside it,
        // nothing else.
        const int bandBot = h - 30;
        const int R = (bandBot - 6) / 2;
        const int rcx = 6 + R, rcy = 4 + R;
        scope(t, now, eng, v, rcx, rcy, R, false);
        const int x0 = rcx + R + 8, cw = w - x0 - 4;
        t.setTextSize(2);
        t.setTextColor(g3);
        t.setCursor(x0, 6);
        t.print("LOCKED ON");
        fitPrint(t, x0, 28, v.label, cw, 1, (uint16_t)0xB7F5, false);
        if (v.haveRssi) trendLine(t, x0, 40, v, g3, false, cw);
        (void)advance; (void)hintY;
        return;
    }
    const bool wide = w >= 300;
    (void)advance;

    // The scope on the left; beside it, LOCKED ON, the name and the trend.
    const int bandTop = 24, bandBot = hintY - 8;
    const int bandH = bandBot - bandTop;
    int R = bandH / 2 - 2;
    const int maxR = w * 25 / 100;
    if (R > maxR) R = maxR;
    const int rcx = 8 + R, rcy = bandTop + bandH / 2;
    scope(t, now, eng, v, rcx, rcy, R, wide);

    const int tx = rcx + R + 14, tw = w - tx - 6;
    int y = rcy - 30;
    t.setTextFont(1);
    t.setTextSize(2);
    t.setTextColor(g3, Theme::BG);
    t.setCursor(tx, y);
    t.print("LOCKED ON");
    y += 22;
    Theme::bodyFontOn(t);
    fitPrint(t, tx, y, v.label, tw, 1, Theme::WHITE, false);
    y += t.fontHeight() + 4;
    if (v.haveRssi) {
        char db[16];
        snprintf(db, sizeof db, "%d dBm", (int)v.rssi);
        t.setTextColor(Theme::WHITE, Theme::BG);
        t.setCursor(tx, y);
        t.print(db);
        y += t.fontHeight() + 4;
        trendLine(t, tx, y, v, g3, false, tw);
    }
    Theme::bodyFontOff(t);
}

}  // namespace

void uiWatchAlertInit(TFT_eSPI& t) {
    t.fillRect(0, 0, t.width(), t.height(), Theme::BLACK);
}

void uiWatchAlertTick(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng, bool advance) {
    const int w = t.width(), h = t.height();
    // Two ways out doing different things: anywhere on the screen dismisses
    // the alert and leaves the watch running, the button ends the watch.
    // The hint sits clear of the button by the font height plus a gap: the
    // body font's, 16 rows on the large panels.
    const int hintY = h - REMOVE_H - 10 - (Theme::large() ? 16 : 8) - 6;
    drawOperator(t, now, eng, hintY, advance);
    if (Theme::compact()) {
        int bx, by, bw, bh;
        removeRect(t, bx, by, bw, bh);
        Theme::drawButton(t, bx, by, bw, bh, removeLabel(t, bw), false, 1);
        return;
    }
    const char* tapMsg = "tap anywhere to dismiss";
    Theme::bodyFontOn(t);
    t.setTextColor(Theme::WHITE);
    t.setCursor((w - t.textWidth(tapMsg)) / 2, hintY);
    t.print(tapMsg);
    Theme::bodyFontOff(t);
    int bx, by, bw, bh;
    removeRect(t, bx, by, bw, bh);
    Theme::drawButton(t, bx, by, bw, bh, removeLabel(t, bw), false);
}

bool uiWatchAlertHitRemove(TFT_eSPI& t, int x, int y) {
    int bx, by, bw, bh;
    removeRect(t, bx, by, bw, bh);
    return x >= bx && x <= bx + bw && y >= by && y <= by + bh;
}

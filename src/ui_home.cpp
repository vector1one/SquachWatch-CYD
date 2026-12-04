// The main screen. See ui_home.h.
#include "ui_home.h"
#include <string.h>
#include "theme.h"
#include "clock.h"
#include "gnss.h"
#include "settings.h"
#include "ignore_list.h"
#include "privacy.h"

namespace {

struct Row { HomeItem item; int16_t y, h; };
constexpr uint8_t ROW_MAX = 8;
Row      s_rows[ROW_MAX];
uint8_t  s_rowN = 0;
int16_t  s_rowX = 0, s_rowW = 0;

// The press in progress: the row it landed on, lit until the finger lifts.
HomeItem s_pressed  = HomeItem::NONE;
bool     s_wasDown  = false;
int16_t  s_lastX = 0, s_lastY = 0;

// The latest catch along the bottom, as a target.
int16_t s_latY = -1, s_latH = 0;

constexpr int BAR_H = Theme::TITLE_ICON_BAND_H;

uint16_t liveCount(const DetectionEngine& eng) {
    uint16_t n = 0;
    for (uint8_t i = 0; i < eng.logCount(); i++) {
        const Detection* d = eng.logAt(i);
        if (d && d->active) n++;
    }
    return n;
}

void statusBar(TFT_eSPI& t, uint32_t now, const HomeStatus& st) {
    const int w = t.width();
    Theme::drawTitleBar(t, "SQUACHWATCH");
    t.setTextFont(1);
    t.setTextSize(1);
    t.setTextColor(Theme::GREEN, Theme::BG);
    t.setCursor(Theme::TITLE_ICON_W + 2, (BAR_H - 8) / 2);
    t.print("SQUACHWATCH");

    // Right to left from the corner icons: clock, GPS, SD.
    int x = Theme::titleBarRightIconsX(w) - 4;
    auto tag = [&](const char* s, uint16_t col) {
        const int tw = t.textWidth(s);
        x -= tw;
        t.setTextColor(col, Theme::BG);
        t.setCursor(x, (BAR_H - 8) / 2);
        t.print(s);
        x -= 6;
    };
    if (Clock::isSet() && !Clock::guessed()) {
        char hm[8];
        snprintf(hm, sizeof hm, "%02u:%02u", (unsigned)Clock::hour(), (unsigned)Clock::minute());
        tag(hm, Theme::WHITE);
    }
#if defined(CYD_GPS)
    tag("GPS", Gnss::fresh(now) || Gnss::faked() ? Theme::GREEN : Theme::W95_SHADOW);
#else
    (void)now;
#endif
    tag("SD", st.sdReady ? Theme::GREEN : Theme::W95_SHADOW);
    t.drawFastHLine(0, BAR_H, w, Theme::GREEN);
}

void addRow(HomeItem item, int y, int h) {
    if (s_rowN < ROW_MAX) s_rows[s_rowN++] = { item, (int16_t)y, (int16_t)h };
}

void drawRow(TFT_eSPI& t, const Row& r, const char* label, const char* value, uint16_t valueCol) {
    const bool lit = r.item == s_pressed;
    const uint16_t bg = lit ? Theme::GREEN : Theme::BG;
    const uint16_t fg = lit ? Theme::BG : Theme::WHITE;
    t.fillRect(s_rowX, r.y, s_rowW, r.h - 2, bg);
    if (!lit) t.drawRect(s_rowX, r.y, s_rowW, r.h - 2, Theme::W95_SHADOW);
    t.setTextFont(1);
    t.setTextSize(2);
    const int ty = r.y + (r.h - 2 - 16) / 2;
    t.setTextColor(fg, bg);
    t.setCursor(s_rowX + 8, ty);
    t.print(label);
    char cut[24];
    snprintf(cut, sizeof cut, "%s", (value && *value) ? value : ">");
    const int room = s_rowW - 24 - t.textWidth(label);
    for (size_t k = strlen(cut); k > 1 && t.textWidth(cut) > room; ) cut[--k] = '\0';
    const char* right = cut;
    t.setTextColor(lit ? Theme::BG : ((value && *value) ? valueCol : Theme::GREEN), bg);
    t.setCursor(s_rowX + s_rowW - 8 - t.textWidth(right), ty);
    t.print(right);
    t.setTextSize(1);
}

}  // namespace

void uiHomeInit(TFT_eSPI& t) {
    (void)t;
    s_pressed = HomeItem::NONE;
    s_wasDown = false;
}

void uiHomeTick(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng, const HomeStatus& st) {
    const int w = t.width(), h = t.height();
    t.fillScreen(Theme::BG);
    statusBar(t, now, st);

    // One line of counts under the bar.
    const uint16_t live = liveCount(eng);
    char line[64];
    snprintf(line, sizeof line, "LIVE %u   LOGGED %u   TOTAL %lu",
             (unsigned)live, (unsigned)eng.logCount(), (unsigned long)eng.lifetimeTotal());
    t.setTextFont(1);
    t.setTextSize(1);
    t.setTextColor(Theme::W95_FACE, Theme::BG);
    t.setCursor(6, BAR_H + 5);
    t.print(line);

    // The latest catch, along the bottom.
    const int latH = 22;
    const int listTop = BAR_H + 16;
    const int listBottom = h - latH - 2;

    // The menu.
    const bool tracking = eng.watchKind() != DetectionEngine::WatchKind::NONE ||
                          eng.huntKind()  != DetectionEngine::WatchKind::NONE;
    HomeItem items[ROW_MAX];
    uint8_t n = 0;
    items[n++] = HomeItem::LOG;
    items[n++] = HomeItem::SCAN_BLE;
    items[n++] = HomeItem::SCAN_WIFI;
    if (tracking) items[n++] = HomeItem::TRACK;
#if SQUACH_MESH
    items[n++] = HomeItem::SQUAD;
#endif
#if defined(SENSE_CYD_APP)
    items[n++] = HomeItem::SENSING;
#endif
    items[n++] = HomeItem::SETTINGS;

    s_rowN = 0;
    s_rowX = 4;
    s_rowW = (int16_t)(w - 8);
    int rowH = (listBottom - listTop) / n;
    if (rowH > 30) rowH = 30;
    int y = listTop;
    for (uint8_t i = 0; i < n; i++, y += rowH) {
        addRow(items[i], y, rowH);
        const Row& r = s_rows[s_rowN - 1];
        char v[20] = "";
        uint16_t vc = Theme::GREEN;
        switch (items[i]) {
            case HomeItem::LOG:
                snprintf(v, sizeof v, "%u", (unsigned)eng.logCount());
                drawRow(t, r, "DETECTIONS", v, live ? Theme::AMBER : Theme::GREEN);
                break;
            case HomeItem::SCAN_BLE:  drawRow(t, r, "BLE SCAN", nullptr, vc); break;
            case HomeItem::SCAN_WIFI: drawRow(t, r, "WIFI SCAN", nullptr, vc); break;
            case HomeItem::TRACK: {
                const bool hunting = eng.huntKind() != DetectionEngine::WatchKind::NONE;
                drawRow(t, r, hunting ? "HUNT" : "WATCH", hunting ? eng.huntLabel() : eng.watchLabel(), Theme::AMBER);
                break;
            }
            case HomeItem::SQUAD:
                snprintf(v, sizeof v, "%s%u", st.unread ? "MSG " : "", (unsigned)st.squad);
                drawRow(t, r, "SQUAD", v, st.unread ? Theme::AMBER : Theme::GREEN);
                break;
            case HomeItem::SENSING:  drawRow(t, r, "HUMAN SENSING", nullptr, vc); break;
            case HomeItem::SETTINGS: drawRow(t, r, "SETTINGS", nullptr, vc); break;
            default: break;
        }
    }

    // The latest catch: type, signal, name or address.
    s_latY = (int16_t)(h - latH);
    s_latH = (int16_t)latH;
    t.drawFastHLine(0, s_latY - 1, w, Theme::GREEN);
    t.setTextFont(1);
    t.setTextSize(1);
    const Detection* d = eng.logCount() ? eng.logAt(0) : nullptr;
    t.setCursor(6, s_latY + (latH - 8) / 2);
    if (!d) {
        t.setTextColor(Theme::W95_SHADOW, Theme::BG);
        t.print("SCANNING... NOTHING YET");
        s_latY = -1;
    } else {
        t.setTextColor(Theme::colorFor(d->type), Theme::BG);
        t.print(detectionTypeName(d->type));
        t.setTextColor(Theme::WHITE, Theme::BG);
        char rest[48];
        char pv[40];
        const char* who = d->name[0] ? Privacy::name(d->name, pv, sizeof pv) : nullptr;
        if (who && *who) snprintf(rest, sizeof rest, "  %d dBm  %s", d->rssi, who);
        else             snprintf(rest, sizeof rest, "  %d dBm  %02X:%02X:%02X:%02X:%02X:%02X", d->rssi,
                                  d->mac[0], d->mac[1], d->mac[2], d->mac[3], d->mac[4], d->mac[5]);
        t.print(rest);
        if (!d->active) { t.setTextColor(Theme::W95_SHADOW, Theme::BG); t.print("  GONE"); }
    }
}

HomeItem uiHomeTouch(int x, int y, bool valid) {
    if (valid) {
        s_lastX = (int16_t)x; s_lastY = (int16_t)y;
        if (!s_wasDown) {
            s_wasDown = true;
            s_pressed = HomeItem::NONE;
            for (uint8_t i = 0; i < s_rowN; i++)
                if (x >= s_rowX && x < s_rowX + s_rowW && y >= s_rows[i].y && y < s_rows[i].y + s_rows[i].h)
                    s_pressed = s_rows[i].item;
        }
        return HomeItem::NONE;
    }
    if (!s_wasDown) return HomeItem::NONE;
    s_wasDown = false;
    const HomeItem p = s_pressed;
    s_pressed = HomeItem::NONE;
    for (uint8_t i = 0; i < s_rowN; i++)
        if (s_rows[i].item == p && s_lastY >= s_rows[i].y - 6 && s_lastY < s_rows[i].y + s_rows[i].h + 6)
            return p;
    return HomeItem::NONE;
}

bool uiHomeLatestHit(int x, int y) {
    (void)x;
    return s_latY >= 0 && y >= s_latY - 2 && y < s_latY + s_latH;
}

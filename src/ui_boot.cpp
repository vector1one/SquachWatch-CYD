// SquachWatch-CYD — boot screen: plain text, no animation.
#include "ui_boot.h"
#include <Arduino.h>
#include "theme.h"

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "dev"
#endif

namespace {
bool s_drawn = false;
}

void uiBootInit(TFT_eSPI& t) {
    t.fillScreen(Theme::BG);
    s_drawn = false;
}

void uiBootTick(TFT_eSPI& t, uint32_t now) {
    (void)now;
    if (s_drawn) return;
    s_drawn = true;
    const int w = t.width(), h = t.height();
    t.fillScreen(Theme::BG);
    t.setTextFont(1);
    t.setTextSize(2);
    t.setTextColor(Theme::GREEN, Theme::BG);
    const char* title = "SQUACHWATCH";
    t.setCursor((w - t.textWidth(title)) / 2, h / 2 - 28);
    t.print(title);
    t.setTextSize(1);
    t.setTextColor(Theme::WHITE, Theme::BG);
    char ver[32];
    snprintf(ver, sizeof ver, "v%s", FIRMWARE_VERSION);
    t.setCursor((w - t.textWidth(ver)) / 2, h / 2 - 4);
    t.print(ver);
    t.setTextColor(Theme::W95_SHADOW, Theme::BG);
    const char* sub = "BLE / WIFI SURVEILLANCE DETECTOR";
    t.setCursor((w - t.textWidth(sub)) / 2, h / 2 + 10);
    t.print(sub);
    t.drawFastHLine(20, h / 2 + 26, w - 40, Theme::GREEN);
    t.setTextColor(Theme::GREEN, Theme::BG);
    const char* st = "STARTING...";
    t.setCursor((w - t.textWidth(st)) / 2, h / 2 + 34);
    t.print(st);
}

bool uiBootDone(uint32_t startMs, uint32_t holdMs) {
    return (millis() - startMs) >= holdMs;
}

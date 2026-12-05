// The main screen: a plain list menu in the style of the Marauder and Bruce
// firmwares. A status bar along the top (name, clock, GPS, SD), one line of
// counts, the menu, and the latest catch along the bottom. A press lights a
// row; lifting the finger on the same row opens it.
#pragma once
#include <TFT_eSPI.h>
#include <stdint.h>
#include "detection.h"

enum class HomeItem : uint8_t {
    NONE,
    LOG,        // the detection log
    SCAN_BLE,   // list the Bluetooth devices in range
    SCAN_WIFI,  // list the WiFi networks in range
    TRACK,      // the watched or hunted device; only shown while one is set
    SQUAD,      // SquachMesh: other boards in range and their messages
    SENSING,    // HUMAN SENSING, on builds that have it
    SETTINGS,
};

// What the status bar shows that the screen cannot work out for itself.
struct HomeStatus {
    bool    sdReady;     // a card is mounted and logging
    uint8_t squad;       // SquachWatch boards in range
    bool    unread;      // a squad message is waiting
};

void     uiHomeInit(TFT_eSPI& t);
void     uiHomeTick(TFT_eSPI& t, uint32_t now, const DetectionEngine& eng, const HomeStatus& st);
// Feed every frame's touch: the row under a fresh press lights, and the item
// is returned on the frame the finger lifts if it is still over that row.
HomeItem uiHomeTouch(int x, int y, bool valid);
// The bottom line (the latest catch) was tapped: open its card.
bool     uiHomeLatestHit(int x, int y);

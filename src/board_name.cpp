// See board_name.h.
#include "board_name.h"
#include <Preferences.h>
#include <stdio.h>

namespace {
Preferences s_prefs;
bool        s_loaded = false;
char        s_name[BoardName::MAX + 1] = {0};

void load() {
    if (s_loaded) return;
    s_loaded = true;
    s_prefs.begin("squachy", false);
    if (s_prefs.isKey("cname")) s_prefs.getString("cname", s_name, sizeof s_name);
}
}  // namespace

namespace BoardName {

const char* custom() {
    load();
    return s_name[0] ? s_name : nullptr;
}

void setCustom(const char* n) {
    load();
    uint8_t len = 0;
    if (n) while (len < MAX && n[len]) { s_name[len] = n[len]; len++; }
    s_name[len] = '\0';
    // An empty putString does not write, so the old name would come back:
    // remove the key instead.
    if (len == 0) s_prefs.remove("cname");
    else          s_prefs.putString("cname", s_name);
}

const char* fallback(uint8_t idx) {
    static char b[12];
    snprintf(b, sizeof b, "BOARD %02X", idx);
    return b;
}

}  // namespace BoardName

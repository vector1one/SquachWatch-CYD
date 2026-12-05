// The name this board goes by on the squad (SquachMesh), typed on the
// keypad from SQUAD. Kept under the same NVS key the old mascot name used,
// so a board that already had a name keeps it.
#pragma once
#include <stdint.h>

namespace BoardName {
    static const uint8_t MAX = 12;
    // The typed name, or nullptr if none was ever set.
    const char* custom();
    void        setCustom(const char* n);   // "" or nullptr clears it
    // What to call a squad member that sent no name of its own.
    const char* fallback(uint8_t idx);
}

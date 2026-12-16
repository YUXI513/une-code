#pragma once
#include <stdint.h>

enum { KEY_RUN = 1U, KEY_PLUS = 2U, KEY_MINUS = 4U };
typedef struct {
    uint32_t since;
    unsigned previous, armed, start_held;
} ChargeKeys;

/* Called once per fresh control slot. Require release after boot, a chord,
 * a stop or one action. Holding START across WAIT -> READY cannot start. */
static inline unsigned ChargeKeyEvent(ChargeKeys *keys, unsigned down, uint32_t now,
                                      int ready, int running)
{
    if (down != keys->previous) {
        keys->previous = down;
        keys->since = now;
    }
    uint32_t held = now - keys->since;
    if (!down) {
        if (held >= 30U) {
            keys->armed = 1U;
            keys->start_held = 0U;
        }
        return 0U;
    }
    if (running && (down & KEY_RUN)) {
        if (keys->start_held) return 0U;
        keys->armed = 0U;
        return KEY_RUN;
    }
    if ((down & (down - 1U)) || (down == KEY_RUN && !ready))
        keys->armed = 0U;
    if (!keys->armed || held < (down == KEY_RUN ? 1000U : 30U)) return 0U;
    keys->armed = 0U;
    if (down == KEY_RUN) keys->start_held = 1U;
    return down;
}

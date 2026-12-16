#include "charge_loop.h"
#include "charge_keys.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    ChargeKeys keys = {0};
    /* Boot held, release, press too early, then hold across READY. */
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 0, 0, 0));
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 1200, 1, 0));
    assert(!ChargeKeyEvent(&keys, 0, 1300, 0, 0));
    assert(!ChargeKeyEvent(&keys, 0, 1330, 0, 0));
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 1400, 0, 0));
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 2500, 1, 0));
    assert(!ChargeKeyEvent(&keys, 0, 2600, 1, 0));
    assert(!ChargeKeyEvent(&keys, 0, 2630, 1, 0));
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 2700, 1, 0));
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 3699, 1, 0));
    assert(ChargeKeyEvent(&keys, KEY_RUN, 3700, 1, 0) == KEY_RUN);
    assert(!ChargeKeyEvent(&keys, KEY_RUN, 3710, 0, 1));
    assert(!ChargeKeyEvent(&keys, 0, 3800, 0, 1));
    assert(!ChargeKeyEvent(&keys, 0, 3830, 0, 1));
    assert(!ChargeKeyEvent(&keys, KEY_PLUS, 3900, 0, 1));
    assert(ChargeKeyEvent(&keys, KEY_PLUS, 3930, 0, 1) == KEY_PLUS);
    assert(!ChargeKeyEvent(&keys, KEY_PLUS, 4000, 0, 1));
    assert(ChargeKeyEvent(&keys, KEY_RUN | KEY_PLUS, 4010, 0, 1) == KEY_RUN);
    assert(ChargeCheck(30, 23.99f, 2, 20) == CC_RUN);
    assert(ChargeCheck(30, 24, 2, 20) == CC_OV);
    assert(ChargeCheck(30, 24.1f, 2, 20) == CC_OV);
    assert(ChargeCheck(30, 18, 2.2f, 20) == CC_OC);
    assert(ChargeCheck(30, 18, -0.2f, 20) == CC_REVERSE);
    assert(ChargeCheck(30, 18, NAN, 20) == CC_ADC);
    assert(ChargeCheck(0, 18, 0, 20) == CC_BUS);
    assert(ChargeCheck(30, 18, 1, 9) == CC_RANGE);
    assert(ChargeCheck(30, 18, 1, 21) == CC_RANGE);
    /* Synthetic resistive load for sign, convergence and duty-limit checks.
     * This is not a switched converter or battery model. */
    for (int set = 10; set <= 20; ++set) {
        ChargeLoop p = {.volts = 1.32f};
        float i = 0;
        for (int bus = 24; bus <= 36; bus += 6) {
            for (int t = 0; t < 800; ++t) {
                assert(ChargeCheck(bus, i*9, i, set) == CC_RUN);
                assert(ChargeStep(&p, bus, i, set, 10) == CC_RUN);
                assert(p.duty > 0.05f && p.duty < 0.95f);
                i = bus * (p.duty - 0.0381f) / 9.0f;
            }
            assert(fabsf(i - set*0.1f) < 0.002f);
        }
    }
    ChargeLoop p = {0};
    ChargeState s = CC_RUN;
    for (int n = 0; n < 100 && s == CC_RUN; ++n) s = ChargeStep(&p, 30, 0, 10, 10);
    assert(s == CC_NO_CURRENT);
    puts("2015_A controller checks passed");
}

/* test_charger.c — charger recognition and fast voltage (app/charger.c). */
#include "charger.h"
#include <stdio.h>

static int fails;
#define CHECK(c, ...) do { int ok_ = (c); printf("%s ", ok_ ? "OK  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); fails += !ok_; } while (0)

static uint32_t t;
static void run(charger_t *c, float mv, int secs, bool host)
{
    for (int i = 0; i < secs * 4; ++i) { t += 250; charger_update(c, (uint32_t)mv, host, t); }
}
static void ramp(charger_t *c, float from, float to, int secs, bool host)
{
    int n = secs * 4;
    for (int i = 0; i < n; ++i) { t += 250; charger_update(c, (uint32_t)(from + (to - from) * (i + 1) / n), host, t); }
}

int main(void)
{
    charger_t c = {0}; t = 1000;
    /* on battery, 3900 mV, a bit of audio load noise: not charging */
    run(&c, 3900, 20, false);
    CHECK(!c.charging, "steady 3.90 V on battery: not charging");
    run(&c, 3860, 10, false); run(&c, 3900, 10, false);
    CHECK(!c.charging, "audio load dip of 40 mV and back: not charging");
    /* slow CPU: audio load swings the cell 120 mV every 4 s, no USB: not charging, and the shown value is calm */
    charger_t w = {0}; t = 0; float lo = 1e9f, hi = 0;
    for (int i = 0; i < 4 * 120; ++i) {
        const float mv = 3850.0f + ((i / 16) % 2 ? 120.0f : 0.0f);
        charger_update(&w, (uint32_t)mv, false, t += 250);
        if (i > 80) { if (w.v < lo) lo = w.v; if (w.v > hi) hi = w.v; }
        if (w.charging) break;
    }
    CHECK(!w.charging, "load swing of 120 mV on battery: not charging");
    CHECK(hi - lo < 90.0f, "the shown voltage swings %.0f mV instead of 120", (double)(hi - lo));
    /* a fast response: a 100 mV step shows within a second */
    charger_t f = {0}; t = 0;
    charger_update(&f, 3900, false, t += 250);
    for (int i = 0; i < 16; ++i) charger_update(&f, 4000, false, t += 250);
    CHECK(f.v > 3980.0f, "voltage follows a 100 mV step within 4 s: %.0f mV", (double)f.v);
    /* charger plugged in: +150 mV over 3 s */
    ramp(&c, 3900, 4050, 3, false);
    run(&c, 4050, 8, false);
    CHECK(c.charging, "charger plugged in (+150 mV): charging");
    CHECK(charger_gauge_mv(&c) < c.v - 50.0f, "percentage uses the voltage minus the charge drop: %lu mV", (unsigned long)charger_gauge_mv(&c));
    /* taper to full, then flat */
    ramp(&c, 4050, 4195, 120, false);
    run(&c, 4196, 40, false);
    CHECK(c.charging && c.full, "voltage flat at 4.2 V: charged");
    CHECK(charger_gauge_mv(&c) == 4200u, "full reads 100 %%");
    /* pulled: it falls by 100 mV */
    ramp(&c, 4196, 4090, 2, false);
    run(&c, 4090, 4, false);
    CHECK(!c.charging && !c.full, "charger pulled: not charging");
    /* a USB host that is awake counts at once */
    charger_t u = {0}; t = 0;
    for (int i = 0; i < 8; ++i) charger_update(&u, 3800, true, t += 250);
    CHECK(u.charging, "USB host awake: charging");
    for (int i = 0; i < 8; ++i) charger_update(&u, 3800, false, t += 250);
    CHECK(u.charging, "host gone, no voltage change yet: still charging until the voltage falls");
    ramp(&u, 3800, 3700, 2, false); run(&u, 3700, 4, false);
    CHECK(!u.charging, "host gone and voltage fell: not charging");
    printf(fails ? "charger: %d FAILED\n" : "charger: OK\n", fails);
    return fails != 0;
}

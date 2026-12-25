/* charger.c — see charger.h. */
#include "charger.h"

#define RISE_MV      90.0f            /* rise within the window that means "charger plugged in" (voltage only: audio load
                                       * at a slow CPU moves the cell by 100 mV in bursts, a charger by 150 or more) */
#define RISE_N       24               /* ... and it has to stay that way for 24 readings (6 s) */
#define FALL_MV      70.0f            /* fall from the charging peak that means "pulled" */
#define RIPPLE_MV    12.0f            /* mean reading-to-average distance above which the display is slowed */
#define ALPHA_SLOW   0.08f
#define FULL_MV      4170.0f
#define FLAT_MV      12.0f            /* full: it moved less than this in the window */
#define IR_MV        60.0f
#define ALPHA        0.4f             /* per 250 ms: time constant about 0.5 s */

static float hmin(const charger_t *c)
{
    float m = c->hist[0];
    for (int i = 1; i < c->hn; ++i) if (c->hist[i] < m) m = c->hist[i];
    return m;
}
static float hold(const charger_t *c)
{
    return c->hn < CHG_HIST ? c->hist[0] : c->hist[c->hi];     /* oldest */
}
static void hfill(charger_t *c, float v)
{
    for (int i = 0; i < CHG_HIST; ++i) c->hist[i] = v;
    c->hn = CHG_HIST; c->hi = 0;
}

uint32_t charger_update(charger_t *c, uint32_t mv, bool usb_host, uint32_t now_ms)
{
    if (c->n++ == 0) { c->v = (float)mv; hfill(c, c->v); c->hist_at = now_ms; c->peak = c->v; }
    else {
        const float d = (float)mv - c->v;
        c->ripple += 0.1f * ((d < 0 ? -d : d) - c->ripple);
        c->v += (c->ripple > RIPPLE_MV ? ALPHA_SLOW : ALPHA) * d;     /* a swinging cell (audio load) is shown calmer */
    }

    if (now_ms - c->hist_at >= 2000u) {
        c->hist_at = now_ms;
        c->hist[c->hi] = c->v;
        c->hi = (c->hi + 1) % CHG_HIST;
        if (c->hn < CHG_HIST) c->hn++;
    }

    if (usb_host) {                                        /* a host that is awake supplies 5 V */
        if (!c->charging) { c->charging = true; c->peak = c->v; }
    } else if (!c->charging) {
        c->rise_n = c->v - hmin(c) >= RISE_MV ? c->rise_n + 1 : 0;
        if (c->rise_n >= RISE_N) { c->charging = true; c->peak = c->v; c->rise_n = 0; }
    } else {
        if (c->v > c->peak) c->peak = c->v;
        if (c->v <= c->peak - FALL_MV) { c->charging = false; c->rise_n = 0; hfill(c, c->v); }
    }
    if (usb_host && c->charging && c->v < c->peak - FALL_MV) c->peak = c->v;   /* heavy load, host still there */

    c->full = c->charging && c->v >= FULL_MV && (c->v - hold(c)) < FLAT_MV;
    if (!c->charging) c->full = false;
    return (uint32_t)(c->v + 0.5f);
}

uint32_t charger_gauge_mv(const charger_t *c)
{
    if (!c->charging) return (uint32_t)(c->v + 0.5f);
    if (c->full) return 4200u;
    float g = c->v - IR_MV;
    return g > 0.0f ? (uint32_t)(g + 0.5f) : 0u;
}

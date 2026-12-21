/* scan.h — memory / band scanner engine (header-only, portable, host-tested by host/test_scan.c).
 *
 * scan_tick() is called every main-loop pass with the clock and the latest signal level
 * (dBm, refreshed every 250 ms by the S-meter). It returns true when the radio must be
 * retuned: *hz / *mode / *lo / *hi hold the new settings (lo = hi = 0: keep the filter).
 *
 *   MEM  : the used BAND memories, in order (50 cells)
 *   BAND : the amateur band the dial is in (or the nearest one), one tuning step at a time
 *
 * Cycle: tune -> SETTLE (wait for the level to be measured at the new frequency, 400 ms) ->
 * above the threshold: HOLD (stay while the signal lasts; leave `hold_s` s after it drops) ->
 * below: next channel. If the user moves the dial the scan stops by itself. */
#ifndef SCAN_H
#define SCAN_H
#include <stdbool.h>
#include <stdint.h>
#include "settings.h"
#include "band_plan.h"

#define SCAN_SETTLE_MS 600u

typedef struct {
    bool     on;
    uint8_t  state;          /* 0 settle, 1 hold */
    int      cell;           /* MEM: current cell */
    uint32_t cur_hz;         /* frequency the scanner last set (a different dial = the user took over) */
    uint32_t t0;             /* ms: when the current state began */
    uint32_t t_sig;          /* ms: last time the level was above the threshold (HOLD) */
    bool     found;          /* set when a signal stops the scan: the caller logs it and clears the flag */
} scan_t;

static inline void scan_stop(scan_t *c) { c->on = false; }

static inline void scan_start(scan_t *c, const settings_t *s, uint32_t now_ms)
{
    c->on = true; c->found = false; c->state = 0; c->cell = -1; c->cur_hz = s->freq_hz; c->t0 = now_ms; c->t_sig = now_ms;
}

/* next channel; returns false when there is none (no memories) */
static inline bool scan_next(scan_t *c, const settings_t *s, uint32_t step_hz,
                             uint32_t *hz, uint8_t *mode, int16_t *lo, int16_t *hi)
{
    *lo = *hi = 0; *mode = s->mode;
    if (s->scan_src == 0) {
        for (int k = 1; k <= (int)SET_NMEM; ++k) {
            int i = (c->cell + k + (int)SET_NMEM) % (int)SET_NMEM;
            if (c->cell < 0) i = k - 1;
            if (s->mem[i].used && s->mem[i].freq_hz) {
                c->cell = i; *hz = s->mem[i].freq_hz; *mode = s->mem[i].mode;
                *lo = s->mem[i].bw_lo; *hi = s->mem[i].bw_hi;
                return true;
            }
        }
        return false;
    }
    const band_t *b = band_of(s->freq_hz);
    if (!b) b = band_nearest(s->freq_hz);
    if (!b) return false;
    if (step_hz == 0) step_hz = 1000;
    uint32_t f = s->freq_hz + step_hz;
    if (f > b->hi_hz || f < b->lo_hz) f = b->lo_hz;
    *hz = f;
    return true;
}

static inline bool scan_tick(scan_t *c, const settings_t *s, uint32_t step_hz, uint32_t now_ms, float dbm,
                             uint32_t *hz, uint8_t *mode, int16_t *lo, int16_t *hi)
{
    if (!c->on) return false;
    if (s->freq_hz != c->cur_hz) { c->on = false; return false; }     /* the user tuned: stop */
    const bool sig = dbm >= (float)s->scan_thr;
    if (c->state == 1) {                                               /* HOLD */
        if (sig) { c->t_sig = now_ms; return false; }
        if (now_ms - c->t_sig < (uint32_t)s->scan_hold * 1000u) return false;
    } else {                                                           /* SETTLE */
        if (now_ms - c->t0 < SCAN_SETTLE_MS) return false;
        if (sig) { c->state = 1; c->t_sig = now_ms; c->found = true; return false; }
    }
    if (!scan_next(c, s, step_hz, hz, mode, lo, hi)) { c->on = false; return false; }
    c->state = 0; c->t0 = now_ms; c->cur_hz = *hz;
    return true;
}
#endif

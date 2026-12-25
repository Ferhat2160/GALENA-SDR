/* charger.h — is the cell charging, and how fast does its voltage show on screen.
 *
 * The board has no charger status line that the firmware can read. Charging is
 * recognised from two things: a USB host that is awake (the caller says so), and the
 * cell voltage itself: when a charger is plugged in the voltage jumps up by over 100 mV
 * and stays there, and when it is pulled it falls back by about as much. The voltage
 * shown is a short average (about 0.5 s, 4 readings a second), so it follows the cell
 * quickly; the percentage uses it too but is updated more slowly by the caller. */
#ifndef CHARGER_H
#define CHARGER_H
#include <stdint.h>
#include <stdbool.h>

#define CHG_HIST 8                    /* one entry per 2 s: a 16 s window */

typedef struct {
    float    v;                       /* fast average of the cell voltage, mV */
    float    hist[CHG_HIST];          /* v every 2 s, oldest overwritten */
    int      hn, hi;                  /* entries stored, next slot */
    uint32_t hist_at;                /* ms of the last entry */
    float    peak;                    /* highest v since charging was recognised */
    bool     charging, full;
    float    ripple;                  /* mean distance of a reading from the average, mV */
    int      rise_n;                  /* readings in a row with the voltage well above the window minimum */
    int      n;
} charger_t;

/* call every ~250 ms with the raw cell voltage (mV), whether a USB host is awake, and
 * the time in ms. Returns the fast-averaged voltage in mV. */
uint32_t charger_update(charger_t *c, uint32_t mv, bool usb_host, uint32_t now_ms);

/* the voltage to turn into a percentage: while charging the terminal voltage is above the
 * cell's open-circuit value (charge current through its resistance), so take ~60 mV off;
 * full: 4200 */
uint32_t charger_gauge_mv(const charger_t *c);
#endif

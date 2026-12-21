/* screen_bench.h — bench screen (not yet the final stock-look UI).
 *   y   0..41   frequency (big) | mode, tuning step | clock
 *                                | S-meter bar + level        (tap: clear decoder text — stock grammar)
 *   y  42..141  spectrum (LO centre, red marker = dial)          (tap: zoom 1x/2x/4x — stock grammar)
 *   y 142..221  waterfall                                        (tap: zoom)
 *   y 222..299  decoder text (4 lines)
 *   y 300..319  status line (zoom, volume, touch, notes)
 *   tap the clock: set to the top of the current minute (bench time bootstrap) */
#ifndef SCREEN_BENCH_H
#define SCREEN_BENCH_H
#include <stdint.h>
#include <stdbool.h>
#include "spectrum.h"

#define SCR_SPEC_Y   42
#define SCR_SPEC_H   100
#define SCR_WF_H     80
#define SCR_TEXT_Y   222

typedef enum { HIT_NONE = 0, HIT_CLOCK, HIT_SMETER, HIT_SPECTRUM, HIT_TEXT } screen_hit_t;

void screen_init(void);
void screen_freq(uint32_t hz);
void screen_mode_step(const char *mode, uint32_t step_hz);
void screen_clock(int64_t utc_ms, int sync_state);        /* 0 unsynced,1 acquiring,2 locked */
void screen_smeter(float dbfs);
void screen_status(const char *s);
void screen_decode(const char *line);
void screen_clear_decodes(void);
void screen_spectrum(spec_t *s);
screen_hit_t screen_hit(int x, int y);
#endif

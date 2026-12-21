/* utc_clock.h — software UTC (ms) driven by a 1 kHz tick, with bounded slew.
 * Corrections are applied by stretching/shrinking ticks (never backwards, never
 * a jump), at most 1 ms per SLEW_PERIOD ticks (default 10 => 10 % rate change,
 * a 300 ms correction completes in 3 s). */
#ifndef UTC_CLOCK_H
#define UTC_CLOCK_H
#include <stdint.h>

#ifndef UTC_SLEW_PERIOD
#define UTC_SLEW_PERIOD 10
#endif

void    utc_init(int64_t utc_ms);
void    utc_tick_1khz(void);              /* ISR context */
int64_t utc_now_ms(void);                 /* any context; tear-free */
void    utc_set_ms(int64_t utc_ms);       /* hard set (manual/RTC); clears pending slew */
void    utc_slew_ms(int32_t delta_ms);    /* queue a correction: + = advance the clock */
int32_t utc_slew_pending(void);
#endif

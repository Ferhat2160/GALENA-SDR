/* Closed-loop test: true UTC vs our clock with an initial error; FT8 decodes
 * report DT = our_clock_error (+ jitter). The loop must converge without the
 * clock ever stepping backwards. */
#include "utc_clock.h"
#include "ft8_timesync.h"
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const int64_t err0 = 1350;                 /* our clock 1.35 s ahead */
    int64_t truth = 1000000;
    utc_init(truth + err0);
    ts_init();
    int64_t prev = utc_now_ms();
    int fails = 0;
    for (int slot = 0; slot < 12; ++slot) {
        for (int ms = 0; ms < 15000; ++ms) {
            utc_tick_1khz(); truth++;
            int64_t now = utc_now_ms();
            if (now < prev) { printf("clock went backwards!\n"); return 1; }
            prev = now;
        }
        int64_t err = utc_now_ms() - truth;
        /* decoder can only see DT within about +-2 s; 8 stations with +-60 ms jitter */
        if (err < 2000 && err > -2000)
            for (int k = 0; k < 8; ++k) ts_add_dt((err + (rand() % 121 - 60)) / 1000.0f);
        int32_t c = ts_end_slot();
        printf("slot %2d: clock error %+5lld ms, correction %+4d ms, state %d\n", slot, (long long)err, c, ts_state());
    }
    int64_t final = utc_now_ms() - truth;
    if (final > 60 || final < -60) { printf("FAIL: did not converge (%lld ms)\n", (long long)final); fails++; }
    if (ts_state() != TS_LOCKED) { printf("FAIL: not locked\n"); fails++; }

    /* a quiet band: one or two decodes per slot (used to be ignored for ever) */
    ts_init();
    truth = 5000000; utc_init(truth - 1100);                    /* clock 1.1 s behind */
    for (int slot = 0; slot < 16; ++slot) {
        for (int ms = 0; ms < 15000; ++ms) { utc_tick_1khz(); truth++; }
        int64_t err = utc_now_ms() - truth;
        if (err < 2000 && err > -2000)
            for (int k = 0; k < 1 + slot % 2; ++k) ts_add_dt((err + (rand() % 101 - 50)) / 1000.0f);
        int32_t c = ts_end_slot();
        printf("thin slot %2d: clock error %+5lld ms, correction %+4d ms, state %d\n", slot, (long long)err, c, ts_state());
    }
    final = utc_now_ms() - truth;
    if (final > 100 || final < -100) { printf("FAIL: thin slots did not converge (%lld ms)\n", (long long)final); fails++; }
    if (ts_state() != TS_LOCKED) { printf("FAIL: thin slots not locked\n"); fails++; }
    printf(fails ? "FAILED\n" : "PASSED\n");
    return fails;
}

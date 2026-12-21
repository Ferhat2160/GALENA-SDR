/* test_scan: build  gcc -O2 -std=gnu11 -Wall -Wextra -I../app test_scan.c ../app/band_plan.c ../app/settings.c -o test_scan */
#include <stdio.h>
#include <string.h>
#include "scan.h"
#include "listenlog.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
int main(void)
{
    settings_t s; settings_defaults(&s);
    uint32_t hz; uint8_t m; int16_t lo, hi; scan_t c;
    /* memories */
    memset(s.mem, 0, sizeof s.mem);                    /* the defaults hold NAVTEX / WEFAX memories */
    s.scan_src = 0; s.scan_thr = -90; s.scan_hold = 2;
    s.mem[3].used = 1; s.mem[3].freq_hz = 7100000; s.mem[3].mode = DM_LSB; s.mem[3].bw_lo = 100; s.mem[3].bw_hi = 2800;
    s.mem[7].used = 1; s.mem[7].freq_hz = 14200000; s.mem[7].mode = DM_USB;
    s.freq_hz = 1000000;
    scan_start(&c, &s, 0);
    CHECK(!scan_tick(&c, &s, 1000, 100, -120, &hz, &m, &lo, &hi), "settling: nothing yet");
    CHECK(scan_tick(&c, &s, 1000, 700, -120, &hz, &m, &lo, &hi) && hz == 7100000 && m == DM_LSB && hi == 2800, "first memory");
    s.freq_hz = hz;
    CHECK(scan_tick(&c, &s, 1000, 1400, -120, &hz, &m, &lo, &hi) && hz == 14200000, "second memory");
    s.freq_hz = hz;
    CHECK(scan_tick(&c, &s, 1000, 2100, -120, &hz, &m, &lo, &hi) && hz == 7100000, "wraps to the first (%lu)", (unsigned long)hz);
    s.freq_hz = hz;
    /* signal: holds, leaves hold_s after it drops */
    CHECK(!scan_tick(&c, &s, 1000, 2800, -60, &hz, &m, &lo, &hi) && c.state == 1, "signal -> hold");
    CHECK(!scan_tick(&c, &s, 1000, 7000, -60, &hz, &m, &lo, &hi), "still holding while strong");
    CHECK(!scan_tick(&c, &s, 1000, 8000, -120, &hz, &m, &lo, &hi), "dropped 1 s ago: hold");
    CHECK(scan_tick(&c, &s, 1000, 9100, -120, &hz, &m, &lo, &hi) && hz == 14200000, "after hold: moves on");
    /* user tunes: stops */
    s.freq_hz = 123456;
    CHECK(!scan_tick(&c, &s, 1000, 9500, -120, &hz, &m, &lo, &hi) && !c.on, "user tuning stops the scan");
    /* no memories */
    memset(s.mem, 0, sizeof s.mem); s.freq_hz = 1; scan_start(&c, &s, 0);
    CHECK(!scan_tick(&c, &s, 1000, 1000, -120, &hz, &m, &lo, &hi) && !c.on, "no memories: stops");
    /* band */
    s.scan_src = 1; s.freq_hz = 7000000; scan_start(&c, &s, 0);
    const band_t *b = band_of(7000000);
    CHECK(b != NULL, "7.000 MHz in a band");
    if (b) {
        CHECK(scan_tick(&c, &s, 5000, 700, -120, &hz, &m, &lo, &hi) && hz == 7005000, "band step +5 kHz (%lu)", (unsigned long)hz);
        s.freq_hz = b->hi_hz; c.cur_hz = b->hi_hz;
        CHECK(scan_tick(&c, &s, 5000, 1500, -120, &hz, &m, &lo, &hi) && hz == b->lo_hz, "band wraps to its lower edge");
    }
    {   /* listening log ring */
        static llog_t L; llog_clear(&L);
        for (int i = 0; i < 40; ++i) llog_add(&L, 100 + i, 1000000u + i * 1000u, DM_AM, -50 - i);
        CHECK(L.n == LLOG_N, "log keeps %d entries (%d)", LLOG_N, L.n);
        CHECK(llog_get(&L, 0)->hz == 1039000u, "newest first");
        CHECK(llog_get(&L, LLOG_N - 1)->hz == 1008000u, "oldest kept");
        CHECK(llog_get(&L, LLOG_N) == 0, "past the end");
        CHECK(llog_get(&L, 0)->dbm == -89, "level stored");
        llog_add(&L, 999, 1039000u, DM_AM, -10);
        CHECK(L.n == LLOG_N && llog_get(&L, 0)->utc_s == 999 && llog_get(&L, 1)->hz == 1038000u, "repeat refreshes the newest");
        llog_clear(&L); CHECK(L.n == 0 && !llog_get(&L, 0), "clear");
    }
    printf(fails ? "scan: %d FAIL\n" : "scan: OK\n", fails);
    return fails != 0;
}

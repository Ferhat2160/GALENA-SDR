/* RTTY scope: two tones must show up as two peaks at the right columns */
#include "rtty_scope.h"
#include "../app/rtty_view.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static rtty_scope_t sc;
int main(void)
{
    rtty_scope_init(&sc);
    const float fs = 16000, shift = 170, span = rtty_view_span(shift), m = RTTY_CENTRE_HZ - shift / 2, p = RTTY_CENTRE_HZ + shift / 2;
    float x[1024], cols[RSC_COLS]; int got = 0; double ph1 = 0, ph2 = 0;
    for (int blk = 0; blk < 8; ++blk) {
        for (int i = 0; i < 1024; ++i) { ph1 += 6.283185307 * m / fs; ph2 += 6.283185307 * p / fs; x[i] = 0.25f * sinf((float)ph1) + 0.25f * sinf((float)ph2) + 0.01f * ((float)rand() / RAND_MAX - 0.5f); }
        if (rtty_scope_push(&sc, x, 1024, fs, RTTY_CENTRE_HZ, span, cols)) got++;
    }
    int best1 = 0, best2 = -1;
    for (int c = 1; c < RSC_COLS; ++c) if (cols[c] > cols[best1]) best1 = c;
    for (int c = 0; c < RSC_COLS; ++c) if (abs(c - best1) > 20 && (best2 < 0 || cols[c] > cols[best2])) best2 = c;
    const float hpc = span / RSC_COLS;
    const int cm = (int)((m - (RTTY_CENTRE_HZ - span / 2)) / hpc), cp = (int)((p - (RTTY_CENTRE_HZ - span / 2)) / hpc);
    const int lo = best1 < best2 ? best1 : best2, hi = best1 < best2 ? best2 : best1;
    printf("lines %d span %.0f Hz; peaks at columns %d %d (expected %d %d), level %.1f dB (noise at -65)\n", got, span, lo, hi, cm, cp, cols[best1]);
    int ok = got >= 6 && abs(lo - cm) <= 3 && abs(hi - cp) <= 3 && cols[best1] > -40 && cols[best1] < 10 && cols[10] < -55 && cols[10] > -75 && cols[RSC_COLS - 10] < -55;
    puts(ok ? "rtty_scope: OK" : "rtty_scope: FAILED");
    return !ok;
}

/* test_prop.c — the propagation estimate behind the BAND menu's band tiles.
 *   gcc -O2 -std=gnu11 -Wall -Wextra -I../app test_prop.c -lm && ./a.out */
#include "propagation.h"
#include <stdio.h>
#include <stdlib.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* 2026-03-20 (equinox), hour h UTC */
static int64_t at(int h) { return 1773964800LL + h * 3600LL; }       /* 2026-03-20 00:00:00 UTC */

int main(void)
{
    /* equator, longitude 0: local solar time = UTC */
    const float z_noon = prop_cos_zenith(0, 0, at(12)), z_mid = prop_cos_zenith(0, 0, at(0)), z_dawn = prop_cos_zenith(0, 0, at(6));
    CHECK(z_noon > 0.98f, "noon cosz %.3f", (double)z_noon);
    CHECK(z_mid < -0.98f, "midnight cosz %.3f", (double)z_mid);
    CHECK(fabsf(z_dawn) < 0.05f, "dawn cosz %.3f", (double)z_dawn);
    CHECK(prop_cos_zenith(0, -75, at(17)) > 0.98f, "longitude shifts the sun: 75W at 17 UTC is noon");

    float muf, luf;
    prop_muf_luf(z_noon, 100, &muf, &luf);
    CHECK(muf > 18 && muf < 35, "noon MUF at SFI 100: %.1f", (double)muf);
    CHECK(luf > 4 && luf < 8, "noon LUF: %.1f", (double)luf);
    prop_muf_luf(z_mid, 100, &muf, &luf);
    CHECK(muf > 6 && muf < 14, "night MUF: %.1f", (double)muf);
    CHECK(luf < 1.5f, "night LUF: %.1f", (double)luf);

    /* day: low bands absorbed, high bands open; night: the other way round */
    CHECK(prop_grade(1.85f, z_noon, 100) == PQ_POOR, "160 m by day is poor");
    CHECK(prop_grade(3.7f, z_noon, 100) == PQ_POOR, "80 m by day is poor");
    CHECK(prop_grade(14.2f, z_noon, 100) == PQ_GOOD, "20 m at noon is good");
    CHECK(prop_grade(28.4f, z_noon, 100) <= PQ_POOR, "10 m at SFI 100 is not good");
    CHECK(prop_grade(28.4f, z_noon, 160) == PQ_GOOD, "10 m at SFI 160 noon is good");
    CHECK(prop_grade(3.7f, z_mid, 100) == PQ_GOOD, "80 m at night is good");
    CHECK(prop_grade(1.85f, z_mid, 100) == PQ_GOOD, "160 m at night is good");
    CHECK(prop_grade(7.1f, z_mid, 100) == PQ_GOOD, "40 m at night is good");
    CHECK(prop_grade(14.2f, z_mid, 100) == PQ_CLOSED, "20 m at midnight, SFI 100: closed");
    CHECK(prop_grade(1.0f, z_mid, 100) == PQ_GOOD, "MW at night");
    CHECK(prop_grade(1.0f, z_noon, 100) == PQ_POOR, "MW by day");
    CHECK(prop_grade(50.15f, z_noon, 100) == PQ_CLOSED, "6 m at SFI 100: closed");
    CHECK(prop_grade(7.1f, z_noon, 100) >= PQ_FAIR, "40 m by day is at least fair");

    /* a higher flux opens higher bands, never closes any */
    for (int h = 0; h < 24; ++h) {
        const float z = prop_cos_zenith(5, -75, at(h));
        for (int b = 0; b < 2; ++b) {
            int n; const pband_t *B = prop_bands(b, &n);
            for (int i = 0; i < n; ++i) {
                if (B[i].local || B[i].f_mhz < 10.0f) continue;
                CHECK(prop_grade(B[i].f_mhz, z, 200) >= prop_grade(B[i].f_mhz, z, 70), "%s h%d: more flux never worse", B[i].name, h);
            }
        }
    }
    /* tables */
    for (int b = 0; b < PROP_PAGES; ++b) {
        int n; const pband_t *B = prop_bands(b, &n);
        CHECK(n == 15, "page %d has 15 tiles", b);
        for (int i = 0; i < n; ++i) {
            CHECK(B[i].lo_hz <= B[i].dial_hz && B[i].dial_hz <= B[i].hi_hz, "%s: dial inside its band", B[i].name);
            CHECK(B[i].mode < DM_COUNT, "%s: mode", B[i].name);
        }
    }
    /* a day of 5N 75W: print the 20 m / 40 m / 80 m / 10 m picture */
    static const char Q[] = "xpfgL";
    printf("hour(UTC-5): 80m 40m 20m 15m 10m @SFI120\n");
    for (int h = 0; h < 24; h += 3) {
        const float z = prop_cos_zenith(5, -75, at((h + 5) % 24));
        printf("  %02d: %c %c %c %c %c\n", h, Q[prop_grade(3.7f, z, 120)], Q[prop_grade(7.1f, z, 120)], Q[prop_grade(14.2f, z, 120)],
               Q[prop_grade(21.2f, z, 120)], Q[prop_grade(28.4f, z, 120)]);
    }
    if (fails) { printf("test_prop: %d FAILED\n", fails); return 1; }
    printf("test_prop: OK\n");
    return 0;
}

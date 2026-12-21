/* test_sat: gcc -O2 -std=gnu11 -Wall -Wextra -I../app test_sat.c -lm -o test_sat */
#include <stdio.h>
#include "sat.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
int main(void)
{
    sat_t s; memset(&s, 0, sizeof s);
    const char *l1 = "1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927";
    const char *l2 = "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537";
    CHECK(sat_tle1(&s, l1) && sat_tle2(&s, l2) && s.valid, "ISS TLE parses (checksums ok)");
    char bad[80]; strcpy(bad, l1); bad[68] = '0';
    sat_t t2; memset(&t2, 0, sizeof t2);
    CHECK(!sat_tle1(&t2, bad), "bad checksum rejected");
    CHECK(fabs(s.epoch_s - 1221900000.0) < 90000.0, "epoch 2008-09-20 (%.0f)", s.epoch_s);   /* 2008-09-20 12:25 UTC */
    CHECK(fabs(s.inc - 51.6416) < 1e-6 && fabs(s.mm - 15.72125391) < 1e-6 && fabs(s.ecc - 0.0006703) < 1e-9, "elements");
    /* radius, speed */
    double r[3], r1[3];
    sat_ecef(&s, s.epoch_s, r);
    const double rad = sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    CHECK(rad > 6700 && rad < 6800, "ISS radius at epoch %.1f km", rad);
    /* sub-satellite point -> observer there sees it overhead */
    const double lat = asin(r[2] / rad) / SAT_D2R, lon = atan2(r[1], r[0]) / SAT_D2R;
    sat_look_t l; sat_look_at(&s, lat, lon, s.epoch_s, &l);
    CHECK(l.el > 85.0, "overhead: el %.1f", l.el);
    CHECK(l.range_km > 330 && l.range_km < 420, "overhead range %.0f km", l.range_km);
    (void)r1;
    /* Doppler: at 145.8 MHz the maximum shift is about 3.4 kHz */
    double maxrr = 0;
    for (double q = 0; q < 86400; q += 30) { sat_look_at(&s, -37.8, 145.0, s.epoch_s + q, &l); if (fabs(l.rr_kms) > maxrr) maxrr = fabs(l.rr_kms); }
    CHECK(maxrr > 5.0 && maxrr < 7.8, "max range rate %.2f km/s", maxrr);
    CHECK(sat_doppler_hz(145800000u, -7.0) > 145800000u + 3000 && sat_doppler_hz(145800000u, 7.0) < 145800000u - 3000, "Doppler sign: approaching = higher");
    /* passes for a mid-latitude observer: 3..7 per day, 2..15 min, el 0..90 */
    int np = 0; double t = s.epoch_s + 3600.0, tend = t + 86400.0;
    while (t < tend) {
        sat_pass_t p; sat_next_pass(&s, -37.8, 145.0, t, 86400.0, &p);
        if (!p.found || p.aos_s > tend) break;
        const double dur = p.los_s - p.aos_s;
        CHECK(dur > 60 && dur < 1000 && p.max_el > 0 && p.max_el <= 90, "pass %d: dur %.0f s max el %.1f", np, dur, p.max_el);
        np++; t = p.los_s + 60.0;
    }
    CHECK(np >= 3 && np <= 8, "passes in 24 h: %d", np);
    /* drift is continuous: 10 days later the model still gives a sane orbit */
    sat_ecef(&s, s.epoch_s + 10 * 86400.0, r);
    const double r10 = sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    CHECK(fabs(r10 - rad) < 60.0, "radius after 10 days %.1f", r10);
    printf(fails ? "sat: %d FAIL\n" : "sat: OK\n", fails);
    return fails != 0;
}

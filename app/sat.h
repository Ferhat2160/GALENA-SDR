/* sat.h — satellite passes and Doppler (header-only, portable, host-tested by host/test_sat.c).
 *
 * Orbit model: the TLE's mean elements propagated as a Kepler ellipse with the J2 secular drift of the
 * node, the perigee and the mean anomaly (no drag, no periodic terms). Good to a few km a few days either
 * side of the epoch for a low orbit, which is plenty for pass times (+/- a few seconds) and for Doppler
 * (error well under 100 Hz at 145 MHz). Refresh the TLE every week or two.
 *
 * Satellites are stored in FRAM (see main.c) and loaded from a PC with tools/sat_load.py through the USB
 * console (`sat N NAME HZ MODE`, `tle N 1|2 <line>`). All times are Unix seconds (UTC). */
#ifndef SAT_H
#define SAT_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define SAT_N 8
#define SAT_MU   398600.4418            /* km^3/s^2 */
#define SAT_RE   6378.137               /* km */
#define SAT_J2   1.08262668e-3
#define SAT_C    299792.458             /* km/s */
#define SAT_D2R  0.017453292519943295

typedef struct {
    char     name[9];
    uint8_t  valid;                     /* both TLE lines loaded and good */
    uint8_t  mode;                      /* DM_* to tune with */
    uint8_t  has1, has2;
    uint32_t freq_hz;                   /* downlink to track */
    double   epoch_s;                   /* Unix seconds */
    double   inc, raan, ecc, argp, ma;  /* degrees (ecc: plain) */
    double   mm;                        /* revolutions per day */
} sat_t;

typedef struct { double az, el, range_km, rr_kms; } sat_look_t;     /* rr > 0: moving away */
typedef struct { bool found; bool up_now; double aos_s, los_s, max_el; } sat_pass_t;

/* ---- TLE ---- */
static inline bool sat_tle_ck(const char *l)
{
    if (strlen(l) < 69) return false;
    int s = 0;
    for (int i = 0; i < 68; ++i) s += l[i] >= '0' && l[i] <= '9' ? l[i] - '0' : l[i] == '-' ? 1 : 0;
    return l[68] >= '0' && l[68] <= '9' && s % 10 == l[68] - '0';
}
static inline double sat_num(const char *l, int a, int b)           /* columns a..b (1-based, inclusive) */
{
    char t[24]; int n = 0;
    for (int i = a - 1; i < b && l[i] && n < 22; ++i) t[n++] = l[i];
    t[n] = 0;
    return strtod(t, NULL);
}
static inline int64_t sat_days_civil(int y, unsigned m, unsigned d)  /* days since 1970-01-01 */
{
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}
static inline bool sat_tle1(sat_t *s, const char *l)
{
    if (l[0] != '1' || !sat_tle_ck(l)) return false;
    int yy = (int)sat_num(l, 19, 20);
    const double day = sat_num(l, 21, 32);
    if (day < 1.0 || day >= 367.0) return false;
    s->epoch_s = ((double)sat_days_civil(yy < 57 ? 2000 + yy : 1900 + yy, 1, 1) + (day - 1.0)) * 86400.0;
    s->has1 = 1; s->valid = (uint8_t)(s->has1 && s->has2);
    return true;
}
static inline bool sat_tle2(sat_t *s, const char *l)
{
    if (l[0] != '2' || !sat_tle_ck(l)) return false;
    s->inc = sat_num(l, 9, 16); s->raan = sat_num(l, 18, 25);
    s->ecc = sat_num(l, 27, 33) * 1e-7;
    s->argp = sat_num(l, 35, 42); s->ma = sat_num(l, 44, 51); s->mm = sat_num(l, 53, 63);
    if (s->mm < 0.5 || s->mm > 20.0 || s->ecc >= 0.5) return false;
    s->has2 = 1; s->valid = (uint8_t)(s->has1 && s->has2);
    return true;
}

/* ---- geometry ---- */
static inline double sat_gmst(double unix_s)                         /* rad */
{
    const double d = unix_s / 86400.0 + 2440587.5 - 2451545.0;
    double g = 280.46061837 + 360.98564736629 * d;
    g = fmod(g, 360.0); if (g < 0) g += 360.0;
    return g * SAT_D2R;
}

/* position in the Earth-fixed frame, km */
static inline void sat_ecef(const sat_t *s, double t, double r[3])
{
    const double dt = t - s->epoch_s;
    const double n = s->mm * 2.0 * M_PI / 86400.0;                   /* rad/s */
    const double a = cbrt(SAT_MU / (n * n));
    const double e = s->ecc, i = s->inc * SAT_D2R;
    const double p = a * (1.0 - e * e), k = 1.5 * SAT_J2 * (SAT_RE / p) * (SAT_RE / p) * n;
    const double ci = cos(i), si = sin(i);
    const double raan = s->raan * SAT_D2R - k * ci * dt;
    const double argp = s->argp * SAT_D2R + 0.5 * k * (5.0 * ci * ci - 1.0) * dt;
    const double M = s->ma * SAT_D2R + (n + 0.5 * k * sqrt(1.0 - e * e) * (3.0 * ci * ci - 1.0)) * dt;
    double E = fmod(M, 2.0 * M_PI);
    for (int it = 0; it < 8; ++it) E -= (E - e * sin(E) - fmod(M, 2.0 * M_PI)) / (1.0 - e * cos(E));
    const double xo = a * (cos(E) - e), yo = a * sqrt(1.0 - e * e) * sin(E);          /* orbital plane */
    const double cw = cos(argp), sw = sin(argp), cO = cos(raan), sO = sin(raan);
    const double x1 = xo * cw - yo * sw, y1 = xo * sw + yo * cw;
    const double xe = x1 * cO - y1 * ci * sO, ye = x1 * sO + y1 * ci * cO, ze = y1 * si;   /* inertial */
    const double g = sat_gmst(t), cg = cos(g), sg = sin(g);
    r[0] = xe * cg + ye * sg; r[1] = -xe * sg + ye * cg; r[2] = ze;
}

static inline void sat_obs_ecef(double lat_deg, double lon_deg, double o[3])
{
    const double f = 1.0 / 298.257223563, e2 = f * (2.0 - f), la = lat_deg * SAT_D2R, lo = lon_deg * SAT_D2R;
    const double N = SAT_RE / sqrt(1.0 - e2 * sin(la) * sin(la));
    o[0] = N * cos(la) * cos(lo); o[1] = N * cos(la) * sin(lo); o[2] = N * (1.0 - e2) * sin(la);
}

static inline void sat_look_at(const sat_t *s, double lat, double lon, double t, sat_look_t *o)
{
    double r[3], r2[3], ob[3];
    sat_obs_ecef(lat, lon, ob);
    sat_ecef(s, t, r); sat_ecef(s, t + 1.0, r2);
    const double la = lat * SAT_D2R, lo = lon * SAT_D2R;
    double d[3] = { r[0] - ob[0], r[1] - ob[1], r[2] - ob[2] };
    const double E = -sin(lo) * d[0] + cos(lo) * d[1];
    const double N = -sin(la) * cos(lo) * d[0] - sin(la) * sin(lo) * d[1] + cos(la) * d[2];
    const double U = cos(la) * cos(lo) * d[0] + cos(la) * sin(lo) * d[1] + sin(la) * d[2];
    const double rg = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    const double d2 = sqrt((r2[0] - ob[0]) * (r2[0] - ob[0]) + (r2[1] - ob[1]) * (r2[1] - ob[1]) + (r2[2] - ob[2]) * (r2[2] - ob[2]));
    o->range_km = rg; o->rr_kms = d2 - rg;
    o->el = asin(U / rg) / SAT_D2R;
    double az = atan2(E, N) / SAT_D2R; if (az < 0) az += 360.0;
    o->az = az;
}

/* Doppler-corrected receive frequency: the signal is shifted by -f * rr / c */
static inline uint32_t sat_doppler_hz(uint32_t f0, double rr_kms)
{
    return (uint32_t)((double)f0 * (1.0 - rr_kms / SAT_C) + 0.5);
}

/* next pass above the horizon from t0 within `horizon_s` (up_now: already above, aos_s = t0) */
static inline void sat_next_pass(const sat_t *s, double lat, double lon, double t0, double horizon_s, sat_pass_t *p)
{
    memset(p, 0, sizeof *p);
    sat_look_t l;
    const double step = 20.0;
    double t = t0, prev_t = t0;
    sat_look_at(s, lat, lon, t, &l);
    bool up = l.el > 0.0;
    if (up) { p->found = p->up_now = true; p->aos_s = t0; p->max_el = l.el; }
    for (; t < t0 + horizon_s; t += step) {
        sat_look_at(s, lat, lon, t, &l);
        const bool u = l.el > 0.0;
        if (u && !up) {                                              /* rise between prev_t and t */
            double a = prev_t, b = t;
            for (int k = 0; k < 6; ++k) { double m = 0.5 * (a + b); sat_look_t q; sat_look_at(s, lat, lon, m, &q); if (q.el > 0.0) b = m; else a = m; }
            p->found = true; p->aos_s = b; p->max_el = l.el;
        }
        if (u && p->found && l.el > p->max_el) p->max_el = l.el;
        if (!u && up) {                                              /* set */
            double a = prev_t, b = t;
            for (int k = 0; k < 6; ++k) { double m = 0.5 * (a + b); sat_look_t q; sat_look_at(s, lat, lon, m, &q); if (q.el > 0.0) a = m; else b = m; }
            p->los_s = a;
            return;
        }
        up = u; prev_t = t;
    }
    if (p->found) p->los_s = t;                                      /* still up at the horizon limit */
}
#endif

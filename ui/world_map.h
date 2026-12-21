/* world_map.h — maths and renderer of the WORLD MAP window (ours).
 * Header-only (included once, by ui.c) so the host test build needs no extra source file.
 *
 *   - equirectangular map from ui/world_data.h (tools/gen_world.py), one colour per country,
 *     coast and border lines, zoom 1..6 and any centre;
 *   - the day/night shade: the Sun's position from the UTC date (about 0.1 degree), the
 *     brightness follows the Sun's elevation with a soft twilight band;
 *   - Maidenhead locator -> lat/lon, distance and bearing, civil date <-> days.
 * The window is WM_W x WM_H pixels; ui.c adds the buttons, the stations and the info line. */
#ifndef WORLD_MAP_H
#define WORLD_MAP_H
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "gfx.h"
#include "world_data.h"

#define WM_W 480
#define WM_H 176
#define WM_RAD 0.017453292519943295f
#define WM_NZOOM 6
static const float WM_ZOOMS[WM_NZOOM] = { 1.0f, 1.5f, 2.0f, 3.0f, 4.0f, 6.0f };

typedef struct { float clat, clon; int zi; } wm_view_t;    /* centre of the window and zoom step */

static inline float wm_scale(const wm_view_t *v) { return (WM_W / 360.0f) * WM_ZOOMS[v->zi]; }   /* px per degree */
static inline float wm_wrap180(float d) { while (d > 180.0f) d -= 360.0f; while (d < -180.0f) d += 360.0f; return d; }

/* keep the window inside the globe (latitude) and the longitude in -180..180 */
static void wm_clamp(wm_view_t *v)
{
    if (v->zi < 0) v->zi = 0;
    if (v->zi >= WM_NZOOM) v->zi = WM_NZOOM - 1;
    const float half = (WM_H / 2.0f) / wm_scale(v);
    if (half < 90.0f) {
        if (v->clat > 90.0f - half) v->clat = 90.0f - half;
        if (v->clat < -90.0f + half) v->clat = -90.0f + half;
    } else v->clat = 0.0f;
    v->clon = wm_wrap180(v->clon);
}

/* lat/lon -> window pixel; false when it falls outside the window */
static bool wm_to_xy(const wm_view_t *v, float lat, float lon, int *x, int *y)
{
    const float s = wm_scale(v);
    *x = WM_W / 2 + (int)lroundf(wm_wrap180(lon - v->clon) * s);
    *y = WM_H / 2 - (int)lroundf((lat - v->clat) * s);
    return *x >= 0 && *x < WM_W && *y >= 0 && *y < WM_H;
}

static void wm_from_xy(const wm_view_t *v, int x, int y, float *lat, float *lon)
{
    const float s = wm_scale(v);
    *lon = wm_wrap180(v->clon + (x + 0.5f - WM_W / 2) / s);
    *lat = v->clat + (WM_H / 2 - y - 0.5f) / s;
}

/* ---------------------------------------------------------------- locators and geometry */
static int wm_up(int c) { return (c >= 'a' && c <= 'z') ? c - 32 : c; }

/* 4, 6 or 8 character Maidenhead locator -> centre of the square, degrees */
static bool wm_loc(const char *l, float *lat, float *lon)
{
    const size_t n = strlen(l);
    if (n != 4 && n != 6 && n != 8) return false;
    const int a = wm_up(l[0]) - 'A', b = wm_up(l[1]) - 'A';
    if (a < 0 || a > 17 || b < 0 || b > 17) return false;
    if (l[2] < '0' || l[2] > '9' || l[3] < '0' || l[3] > '9') return false;
    float la = -90.0f + b * 10.0f + (l[3] - '0'), lo = -180.0f + a * 20.0f + (l[2] - '0') * 2.0f;
    if (n == 4) { la += 0.5f; lo += 1.0f; }
    else {
        const int c = wm_up(l[4]) - 'A', d = wm_up(l[5]) - 'A';
        if (c < 0 || c > 23 || d < 0 || d > 23) return false;
        lo += c * (5.0f / 60.0f); la += d * (2.5f / 60.0f);
        if (n == 6) { lo += 2.5f / 60.0f; la += 1.25f / 60.0f; }
        else {
            if (l[6] < '0' || l[6] > '9' || l[7] < '0' || l[7] > '9') return false;
            lo += (l[6] - '0') * (5.0f / 600.0f); la += (l[7] - '0') * (2.5f / 600.0f);
            lo += 5.0f / 1200.0f; la += 2.5f / 1200.0f;
        }
    }
    *lat = la; *lon = lo;
    return true;
}

/* does the text look like a locator an FT8 message may carry? (RR73 is not one) */
static bool wm_is_grid(const char *t)
{
    const size_t n = strlen(t);
    if (n != 4 && n != 6) return false;
    if (!strcmp(t, "RR73")) return false;
    if (t[0] < 'A' || t[0] > 'R' || t[1] < 'A' || t[1] > 'R') return false;
    if (t[2] < '0' || t[2] > '9' || t[3] < '0' || t[3] > '9') return false;
    if (n == 6) { for (int i = 4; i < 6; ++i) if (wm_up(t[i]) < 'A' || wm_up(t[i]) > 'X') return false; }
    return true;
}

/* great-circle distance (km) and initial bearing (degrees) from point 1 to point 2 */
static void wm_look(float la1, float lo1, float la2, float lo2, float *km, float *brg)
{
    const double p1 = la1 * WM_RAD, p2 = la2 * WM_RAD, dl = (lo2 - lo1) * WM_RAD;
    const double h = sin((p2 - p1) / 2) * sin((p2 - p1) / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
    *km = (float)(2.0 * 6371.0 * asin(sqrt(h > 1.0 ? 1.0 : h)));
    double b = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / WM_RAD;
    if (b < 0) b += 360.0;
    *brg = (float)b;
}

/* point at fraction f (0..1) of the great circle between two points */
static void wm_gc_point(float la1, float lo1, float la2, float lo2, float f, float *la, float *lo)
{
    const double p1 = la1 * WM_RAD, l1 = lo1 * WM_RAD, p2 = la2 * WM_RAD, l2 = lo2 * WM_RAD;
    const double x1 = cos(p1) * cos(l1), y1 = cos(p1) * sin(l1), z1 = sin(p1);
    const double x2 = cos(p2) * cos(l2), y2 = cos(p2) * sin(l2), z2 = sin(p2);
    double d = x1 * x2 + y1 * y2 + z1 * z2;
    if (d > 1.0) d = 1.0;
    if (d < -1.0) d = -1.0;
    const double w = acos(d), sw = sin(w);
    double a = 1.0 - f, b = f;
    if (sw > 1e-6) { a = sin((1.0 - f) * w) / sw; b = sin(f * w) / sw; }
    const double x = a * x1 + b * x2, y = a * y1 + b * y2, z = a * z1 + b * z2;
    *la = (float)(atan2(z, sqrt(x * x + y * y)) / WM_RAD);
    *lo = (float)(atan2(y, x) / WM_RAD);
}

/* ---------------------------------------------------------------- civil date */
static int64_t wm_days_from_civil(int y, unsigned m, unsigned d)       /* days since 1970-01-01 */
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}
static void wm_civil_from_days(int64_t z, int *y, unsigned *m, unsigned *d)
{
    z += 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const int64_t yy = (int64_t)yoe + era * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = (int)(yy + (*m <= 2));
}
static int wm_days_in_month(int y, int m)
{
    static const uint8_t D[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    return (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) ? 29 : D[(m - 1) % 12];
}

/* ---------------------------------------------------------------- the Sun */
/* declination and the longitude where the Sun is at the zenith, degrees (accurate to ~0.1) */
static void wm_sun(int64_t utc_ms, float *dec, float *lon)
{
    const double d = (double)utc_ms / 86400000.0 - 10957.5;              /* days since J2000.0 */
    const double L = fmod(280.460 + 0.9856474 * d, 360.0);
    const double g = fmod(357.528 + 0.9856003 * d, 360.0) * WM_RAD;
    const double lam = (L + 1.915 * sin(g) + 0.020 * sin(2.0 * g)) * WM_RAD;
    const double eps = (23.439 - 0.0000004 * d) * WM_RAD;
    *dec = (float)(asin(sin(eps) * sin(lam)) / WM_RAD);
    const double ra = atan2(cos(eps) * sin(lam), cos(lam)) / WM_RAD;
    const double gmst = fmod(280.46061837 + 360.98564736629 * d, 360.0);
    *lon = wm_wrap180((float)(ra - gmst));
}

/* ---------------------------------------------------------------- renderer */
#define WM_PCELL 8
#define WM_PR ((WM_H + WM_PCELL - 1) / WM_PCELL)
#define WM_PC (WM_W / WM_PCELL)
typedef struct {
    wm_view_t v;
    float sdec, slon;                         /* the Sun */
    bool  night;                              /* shade the night side */
    bool  prop_on;                            /* tint the map with the band conditions */
    uint8_t prop[WM_PR][WM_PC];               /* 0 closed, 1 poor, 2 fair, 3 good: one value per WM_PCELL x WM_PCELL block */
    float sin_d, cos_d;
    float ccol[WM_W];                         /* cos(lon - Sun lon) of each column */
    uint16_t dxc[WM_W];                       /* data column of each screen column */
    uint8_t row[2][WD_W];                     /* two decoded data rows (this and the one above) */
    int     rowy[2];
} wm_ctx_t;

static const uint32_t WM_LAND[9] = {
    0x58A058, 0xB2A45A, 0xC88C50, 0x7CAE78, 0x9C7CB0, 0xB47272, 0x8CAA58, 0xBEAA82, 0xE4EDF5 };
#define WM_SEA        0x0A2656
#define WM_SEA_SHORE  0x14468A

static const uint8_t *wm_row(wm_ctx_t *c, int dy, int keep)
{
    if (c->rowy[0] == dy) return c->row[0];
    if (c->rowy[1] == dy) return c->row[1];
    const int s = (c->rowy[0] == keep) ? 1 : 0;
    uint8_t *o = c->row[s];
    int x = 0;
    for (unsigned t = WD_ROW[dy]; t < WD_ROW[dy + 1]; ++t) { memset(o + x, WD_ID[t], WD_RUN[t]); x += WD_RUN[t]; }
    c->rowy[s] = dy;
    return o;
}

static inline int wm_data_row(float lat)
{
    int dy = (int)((90.0f - lat) * (WD_H / 180.0f));
    return dy < 0 ? 0 : dy >= WD_H ? WD_H - 1 : dy;
}

static inline uint32_t wm_dim(uint32_t c, float f, float blue)
{
    int r = (int)(((c >> 16) & 255) * f), g = (int)(((c >> 8) & 255) * f), b = (int)((c & 255) * f + blue);
    return RGB(r > 255 ? 255 : r, g > 255 ? 255 : g, b > 255 ? 255 : b);
}

static inline uint32_t wm_add(uint32_t c, int n)
{
    int r = (int)((c >> 16) & 255) + n, g = (int)((c >> 8) & 255) + n, b = (int)(c & 255) + n;
    return RGB(r > 255 ? 255 : r, g > 255 ? 255 : g, b > 255 ? 255 : b);
}

/* mix colour c with 0xRRGGBB tint t, pct percent of the tint */
static inline uint32_t wm_tint(uint32_t c, uint32_t t, int pct)
{
    const int r = (int)(((c >> 16) & 255) * (100 - pct) + ((t >> 16) & 255) * pct) / 100;
    const int g = (int)(((c >> 8) & 255) * (100 - pct) + ((t >> 8) & 255) * pct) / 100;
    const int b = (int)((c & 255) * (100 - pct) + (t & 255) * pct) / 100;
    return RGB(r, g, b);
}
static const uint32_t WM_PQCOL[4] = { 0x5A6070, 0xDC3C32, 0xE6BE28, 0x28C85A };

static void wm_row_fn(int row, uint8_t *p, int w, void *vctx)
{
    wm_ctx_t *c = vctx;
    const float s = wm_scale(&c->v);
    const float lat = c->v.clat + (WM_H / 2 - row - 0.5f) / s;
    const float latu = lat + 1.0f / s;                         /* the row above */
    if (lat > 90.0f || lat < -90.0f) {
        for (int x = 0; x < w; ++x) gfx_put(p + 3 * x, 0);
        return;
    }
    const int dyu = wm_data_row(latu > 90.0f ? 90.0f : latu), dy = wm_data_row(lat);
    const uint8_t *up = wm_row(c, dyu, -1);
    const uint8_t *cur = wm_row(c, dy, dyu);
    float a = 0, b = 0;
    if (c->night) {
        a = sinf(lat * WM_RAD) * c->sin_d;
        b = cosf(lat * WM_RAD) * c->cos_d;
    }
    for (int x = 0; x < w; ++x) {
        const int dx = c->dxc[x];
        const int id = cur[dx], idl = x ? cur[c->dxc[x - 1]] : id, idu = up[dx];
        uint32_t col;
        if (id) {
            col = WM_LAND[WD_COL[id]];
            if (idl == 0 || idu == 0) col = wm_add(col, 40);       /* coast: lighter */
            else if (idl != id || idu != id) col = wm_dim(col, 0.55f, 0);        /* border: darker */
        } else col = (idl || idu) ? WM_SEA_SHORE : WM_SEA;
        if (c->night) {
            float t = (a + b * c->ccol[x] + 0.12f) * (1.0f / 0.17f);
            t = t < 0 ? 0 : t > 1 ? 1 : t;
            const float f = 0.30f + 0.70f * t;
            if (f < 0.999f) col = wm_dim(col, f, (1.0f - f) * 16.0f);
        }
        if (c->prop_on) col = wm_tint(col, WM_PQCOL[c->prop[row / WM_PCELL][x / WM_PCELL] & 3], 42);
        gfx_put(p + 3 * x, col);
    }
}

/* prepare the per-column tables and draw the window at (x, y) */
static void wm_render(wm_ctx_t *c, int x0, int y0)
{
    const float s = wm_scale(&c->v);
    c->sin_d = sinf(c->sdec * WM_RAD); c->cos_d = cosf(c->sdec * WM_RAD);
    for (int x = 0; x < WM_W; ++x) {
        const float lon = wm_wrap180(c->v.clon + (x + 0.5f - WM_W / 2) / s);
        int dx = (int)((lon + 180.0f) * (WD_W / 360.0f));
        c->dxc[x] = (uint16_t)(dx < 0 ? 0 : dx >= WD_W ? WD_W - 1 : dx);
        c->ccol[x] = cosf((lon - c->slon) * WM_RAD);
    }
    c->rowy[0] = c->rowy[1] = -1;
    gfx_rows(x0, y0, WM_W, WM_H, wm_row_fn, c);
}
#endif

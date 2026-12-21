/* geo.c — see geo.h */
#include "geo.h"
#include <math.h>
#include <ctype.h>

#define D2R (3.14159265358979323846 / 180.0)
#define R_EARTH_M 6371008.8

bool geo_locator_to_latlon(const char *loc, double *lat, double *lon)
{
    int n = 0;
    while (loc[n] && n < 9) ++n;
    if (n != 4 && n != 6 && n != 8) return false;
    int c0 = toupper((unsigned char)loc[0]) - 'A', c1 = toupper((unsigned char)loc[1]) - 'A';
    int d0 = loc[2] - '0', d1 = loc[3] - '0';
    if (c0 < 0 || c0 > 17 || c1 < 0 || c1 > 17 || d0 < 0 || d0 > 9 || d1 < 0 || d1 > 9) return false;
    double lo = -180.0 + c0 * 20.0 + d0 * 2.0, la = -90.0 + c1 * 10.0 + d1 * 1.0;
    double wlo = 2.0, wla = 1.0;
    if (n >= 6) {
        int s0 = toupper((unsigned char)loc[4]) - 'A', s1 = toupper((unsigned char)loc[5]) - 'A';
        if (s0 < 0 || s0 > 23 || s1 < 0 || s1 > 23) return false;
        wlo = 2.0 / 24.0; wla = 1.0 / 24.0;
        lo += s0 * wlo; la += s1 * wla;
    }
    if (n == 8) {
        int e0 = loc[6] - '0', e1 = loc[7] - '0';
        if (e0 < 0 || e0 > 9 || e1 < 0 || e1 > 9) return false;
        wlo /= 10.0; wla /= 10.0;
        lo += e0 * wlo; la += e1 * wla;
    }
    *lat = la + wla / 2.0; *lon = lo + wlo / 2.0;
    return true;
}

void geo_latlon_to_locator(double lat, double lon, char *out)
{
    double lo = lon + 180.0, la = lat + 90.0;
    if (lo < 0) lo = 0;
    if (lo >= 360.0) lo = 359.999999;
    if (la < 0) la = 0;
    if (la >= 180.0) la = 179.999999;
    int a = (int)(lo / 20.0), b = (int)(la / 10.0);
    lo -= a * 20.0; la -= b * 10.0;
    int c = (int)(lo / 2.0), d = (int)la;
    lo -= c * 2.0; la -= d;
    int e = (int)(lo * 12.0), f = (int)(la * 24.0);
    out[0] = (char)('A' + a); out[1] = (char)('A' + b);
    out[2] = (char)('0' + c); out[3] = (char)('0' + d);
    out[4] = (char)('a' + e); out[5] = (char)('a' + f); out[6] = 0;
}

geo_look_t geo_look(double lat1, double lon1, double alt1_m, double lat2, double lon2, double alt2_m)
{
    geo_look_t r;
    double p1 = lat1 * D2R, p2 = lat2 * D2R, dl = (lon2 - lon1) * D2R;
    double h = sin((p2 - p1) / 2) * sin((p2 - p1) / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
    double c = 2.0 * atan2(sqrt(h), sqrt(1.0 - h));          /* central angle */
    r.dist_km = R_EARTH_M * c / 1000.0;
    double brg = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / D2R;
    r.bearing_deg = fmod(brg + 360.0, 360.0);
    /* elevation: target at radius R+h2, seen from R+h1, separated by angle c */
    double r1 = R_EARTH_M + alt1_m, r2 = R_EARTH_M + alt2_m;
    double x = r2 * cos(c) - r1, y = r2 * sin(c);              /* x along local up */
    r.elev_deg = atan2(x, y) / D2R;
    return r;
}

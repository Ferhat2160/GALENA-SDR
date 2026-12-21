/* geo.h — balloon tracking geometry (ours): Maidenhead locator <-> lat/lon, and the
 * look angles from a home position to a balloon (great-circle distance, true
 * bearing, elevation above the horizon with Earth curvature). Portable, no libc
 * beyond libm. */
#ifndef GEO_H
#define GEO_H
#include <stdbool.h>

/* 4, 6 or 8 character locator -> centre of the square, degrees. false if invalid. */
bool geo_locator_to_latlon(const char *loc, double *lat, double *lon);
/* lat/lon -> 6-character locator + NUL (out needs 7 bytes) */
void geo_latlon_to_locator(double lat, double lon, char *out);

typedef struct { double dist_km, bearing_deg, elev_deg; } geo_look_t;
/* look angles from home (lat, lon, alt m) to target (lat, lon, alt m); spherical Earth */
geo_look_t geo_look(double lat1, double lon1, double alt1_m, double lat2, double lon2, double alt2_m);
#endif

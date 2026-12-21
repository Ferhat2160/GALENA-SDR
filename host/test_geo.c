/* test_geo.c — locator conversion and look angles */
#include "../decoders/geo.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); ++fails; } } while (0)

int main(void)
{
    double la, lo;
    CHECK(geo_locator_to_latlon("PF95ga", &la, &lo), "PF95ga valid");
    CHECK(fabs(la - -34.979) < 0.03 && fabs(lo - 138.54) < 0.05, "PF95ga centre %.3f %.3f", la, lo);
    char loc[7];
    geo_latlon_to_locator(-34.93, 138.60, loc);
    CHECK(strcmp(loc, "PF95hb") == 0, "Adelaide -> %s", loc);
    geo_latlon_to_locator(51.5, -0.12, loc);
    CHECK(strncmp(loc, "IO91", 4) == 0, "London -> %s", loc);
    CHECK(!geo_locator_to_latlon("ZZ99", &la, &lo), "ZZ99 invalid");
    CHECK(geo_locator_to_latlon("QF22", &la, &lo), "4-char");
    CHECK(geo_locator_to_latlon("PF95ga12", &la, &lo), "8-char");

    /* 1 degree of latitude due north ~111.2 km, bearing 0 */
    geo_look_t g = geo_look(-35.0, 138.0, 0, -34.0, 138.0, 0);
    CHECK(fabs(g.dist_km - 111.2) < 0.3 && fabs(g.bearing_deg) < 0.01, "north %.2f km %.2f deg", g.dist_km, g.bearing_deg);
    g = geo_look(-35.0, 138.0, 0, -35.0, 139.0, 0);
    CHECK(fabs(g.bearing_deg - 90) < 0.5, "east bearing %.2f", g.bearing_deg);
    /* straight up: 90 deg; 30 km up at 100 km: atan(30/100) minus curvature ~ 16.0 deg */
    g = geo_look(-35.0, 138.0, 0, -35.0, 138.0, 30000);
    CHECK(fabs(g.elev_deg - 90) < 0.01, "zenith %.2f", g.elev_deg);
    g = geo_look(-35.0, 138.0, 0, -35.0 + 100.0 / 111.195, 138.0, 30000);
    CHECK(g.elev_deg > 15.5 && g.elev_deg < 16.8, "elev at 100 km/30 km %.2f", g.elev_deg);
    /* a balloon at 30 km is on the horizon at ~ sqrt(2 R h) = 618 km */
    g = geo_look(-35.0, 138.0, 0, -35.0 + 618.0 / 111.195, 138.0, 30000);
    CHECK(fabs(g.elev_deg) < 0.3, "horizon %.2f", g.elev_deg);
    printf(fails ? "test_geo: %d FAILED\n" : "test_geo: OK\n", fails);
    return fails != 0;
}

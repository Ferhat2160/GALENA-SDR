/* propagation.h — a simple offline HF propagation estimate for the BAND menu's band tiles.
 *
 * No internet, no ionosonde: it only knows the UTC time, where the radio is (QTH or time zone), the
 * date and one number of the user's choice, the solar flux (SFI, setting `sfi`). From those it
 * estimates, for a path of about 3000 km:
 *   MUF  the highest frequency the ionosphere sends back  (3.3 x foF2)
 *   LUF  the lowest one that is not eaten by the D layer by day
 * and grades a band GOOD / FAIR / POOR / CLOSED. It says which bands tend to be open at this hour,
 * not what is on the air: sporadic E, storms (K index) and flares are not modelled.
 * Header only and portable: host-tested in host/test_prop.c. */
#ifndef PROPAGATION_H
#define PROPAGATION_H
#include <math.h>
#include <stdint.h>
#include "settings.h"

typedef enum { PQ_CLOSED = 0, PQ_POOR, PQ_FAIR, PQ_GOOD, PQ_LOCAL } prop_q_t;

typedef struct {
    const char *name;            /* tile label */
    float       f_mhz;           /* representative frequency for the grade */
    uint32_t    lo_hz, hi_hz;    /* the band: the tile is "current" while the dial is inside */
    uint32_t    dial_hz;         /* where a tap tunes */
    uint8_t     mode;            /* DM_* to select on a tap */
    uint8_t     local;           /* 1: VHF/UHF line of sight: the hour does not matter */
} pband_t;

#define PROP_PAGES 2

/* cos of the solar zenith angle at (lat, lon degrees east) at utc_s seconds since 1970 */
static inline float prop_cos_zenith(float lat_deg, float lon_deg, int64_t utc_s)
{
    const double rad = 3.14159265358979 / 180.0;
    const double days = (double)utc_s / 86400.0;
    const double n = fmod(days, 365.2425) + 1.0;                      /* day of year, 1970-01-01 = 1 */
    const double decl = -23.44 * rad * cos(2.0 * 3.14159265358979 * (n + 10.0) / 365.2425);
    const double hours = fmod((double)utc_s / 3600.0, 24.0);
    const double ha = (hours + (double)lon_deg / 15.0 - 12.0) * 15.0 * rad;
    const double phi = (double)lat_deg * rad;
    return (float)(sin(phi) * sin(decl) + cos(phi) * cos(decl) * cos(ha));
}

static inline float prop_clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

/* MUF and LUF (MHz) for a 3000 km path at this solar zenith (cosz) and solar flux */
static inline void prop_muf_luf(float cosz, int sfi, float *muf, float *luf)
{
    float ssn = ((float)sfi - 67.0f) / 0.728f;                         /* sunspot number from the flux */
    if (ssn < 0.0f) ssn = 0.0f;
    const float fo_noon = 5.0f + 0.045f * ssn, fo_night = 2.2f + 0.02f * ssn;
    const float w = sqrtf(prop_clampf((cosz + 0.15f) / 1.15f, 0.0f, 1.0f));      /* 0 at night, 1 at noon */
    *muf = 3.3f * (fo_night + (fo_noon - fo_night) * w);
    *luf = 0.7f + 5.3f * powf(prop_clampf(cosz, 0.0f, 1.0f), 0.75f);
}

static inline prop_q_t prop_grade(float f_mhz, float cosz, int sfi)
{
    float muf, luf;
    prop_muf_luf(cosz, sfi, &muf, &luf);
    if (f_mhz > 1.15f * muf) return PQ_CLOSED;
    if (f_mhz > muf) return PQ_POOR;                                   /* just above: fading, short skips */
    if (f_mhz < luf) return PQ_POOR;                                   /* absorbed */
    const int twilight = cosz > -0.12f && cosz < 0.12f;                /* the grey line favours the low bands */
    if (f_mhz > 0.95f * muf) return PQ_FAIR;
    if (f_mhz < 1.25f * luf) return twilight ? PQ_GOOD : PQ_FAIR;
    return PQ_GOOD;
}

/* the tile tables: page 0 = broadcasting, page 1 = amateur and other services; *n = 15 */
#define K(x) ((uint32_t)((x) * 1000.0f + 0.5f))

/* page 0: broadcasting (AM), page 1: amateur and other services */
static const pband_t P_BC[15] = {
    { "MW",  1.0f,   K(530),   K(1700),  K(1000),  DM_AM, 0 },
    { "120m", 2.4f,  K(2300),  K(2495),  K(2400),  DM_AM, 0 },
    { "90m", 3.3f,   K(3200),  K(3400),  K(3300),  DM_AM, 0 },
    { "75m", 3.95f,  K(3900),  K(4000),  K(3950),  DM_AM, 0 },
    { "60m", 4.9f,   K(4750),  K(5060),  K(4900),  DM_AM, 0 },
    { "49m", 6.0f,   K(5900),  K(6200),  K(6000),  DM_AM, 0 },
    { "41m", 7.3f,   K(7200),  K(7450),  K(7300),  DM_AM, 0 },
    { "31m", 9.7f,   K(9400),  K(9900),  K(9700),  DM_AM, 0 },
    { "25m", 11.8f,  K(11600), K(12100), K(11800), DM_AM, 0 },
    { "22m", 13.7f,  K(13570), K(13870), K(13700), DM_AM, 0 },
    { "19m", 15.4f,  K(15100), K(15800), K(15400), DM_AM, 0 },
    { "16m", 17.7f,  K(17480), K(17900), K(17700), DM_AM, 0 },
    { "13m", 21.6f,  K(21450), K(21850), K(21600), DM_AM, 0 },
    { "11m", 25.9f,  K(25670), K(26100), K(25900), DM_AM, 0 },
    { "FM",  98.0f,  K(87500), K(108000), K(98000), DM_WFM, 1 },
};
static const pband_t P_HAM[15] = {
    { "160m", 1.85f,  K(1800),  K(2000),  K(1900),  DM_LSB, 0 },
    { "80m",  3.7f,   K(3500),  K(3900),  K(3750),  DM_LSB, 0 },
    { "60m",  5.35f,  K(5330),  K(5410),  K(5357),  DM_USB, 0 },
    { "40m",  7.1f,   K(7000),  K(7300),  K(7100),  DM_LSB, 0 },
    { "30m",  10.12f, K(10100), K(10150), K(10120), DM_USB, 0 },
    { "20m",  14.2f,  K(14000), K(14350), K(14200), DM_USB, 0 },
    { "17m",  18.12f, K(18068), K(18168), K(18120), DM_USB, 0 },
    { "15m",  21.2f,  K(21000), K(21450), K(21200), DM_USB, 0 },
    { "12m",  24.95f, K(24890), K(24990), K(24950), DM_USB, 0 },
    { "10m",  28.4f,  K(28000), K(29700), K(28400), DM_USB, 0 },
    { "6m",   50.15f, K(50000), K(54000), K(50150), DM_USB, 0 },
    { "CB",   27.185f, K(26965), K(27405), K(27185), DM_AM, 0 },
    { "2m",   145.5f, K(144000), K(148000), K(145500), DM_NFM, 1 },
    { "70cm", 433.5f, K(430000), K(440000), K(433500), DM_NFM, 1 },
    { "PMR",  446.1f, K(446000), K(446200), K(446100), DM_NFM, 1 },
};

static inline const pband_t *prop_bands(int page, int *n)
{
    *n = 15;
    return page == 0 ? P_BC : P_HAM;
}

#endif

/* band_plan.c — see band_plan.h */
#include "band_plan.h"
#include "settings.h"
#include <math.h>
#include <stddef.h>

/* Australian amateur bands (WIA band plan / LCD) */
static const band_t BANDS[] = {
    { "160m",    1800000u,    1875000u },
    { "80m",     3500000u,    3800000u },
    { "60m",     5351500u,    5366500u },
    { "40m",     7000000u,    7300000u },
    { "30m",    10100000u,   10150000u },
    { "20m",    14000000u,   14350000u },
    { "17m",    18068000u,   18168000u },
    { "15m",    21000000u,   21450000u },
    { "12m",    24890000u,   24990000u },
    { "10m",    28000000u,   29700000u },
    { "6m",     50000000u,   54000000u },
    { "2m",    144000000u,  148000000u },
    { "70cm",  420000000u,  450000000u },
    { "23cm", 1240000000u, 1300000000u },
};
#define NBANDS (sizeof BANDS / sizeof BANDS[0])

const band_t *band_of(uint32_t hz)
{
    for (size_t i = 0; i < NBANDS; ++i) if (hz >= BANDS[i].lo_hz && hz <= BANDS[i].hi_hz) return &BANDS[i];
    return NULL;
}

const band_t *band_nearest(uint32_t hz)
{
    const band_t *best = NULL;
    double bd = 1e9;
    if (hz == 0) hz = 1;
    for (size_t i = 0; i < NBANDS; ++i) {
        double d = 0.0;
        if (hz < BANDS[i].lo_hz) d = log((double)BANDS[i].lo_hz / hz);
        else if (hz > BANDS[i].hi_hz) d = log((double)hz / BANDS[i].hi_hz);
        if (d < bd) { bd = d; best = &BANDS[i]; }
    }
    return best;
}

/* Dial frequencies. FT8/FT4/WSPR: the published WSJT-X defaults (WSPR: dial for the
 * 1400-1600 Hz audio window). CW: the QRP calling frequencies. RTTY: the usual
 * activity centres (LSB, as the RTTY decoder's default). SSTV: the calling
 * frequencies (USB), ISS 145.800 NFM. */
typedef struct { uint32_t hz; uint8_t mode; } fq_t;
#define U DM_USB
#define L DM_LSB
#define C DM_CW
#define N DM_NFM
static const fq_t FT8[]  = { {1840000,U}, {3573000,U}, {5357000,U}, {7074000,U}, {10136000,U}, {14074000,U},
                             {18100000,U}, {21074000,U}, {24915000,U}, {28074000,U}, {50313000,U}, {144174000,U} };
static const fq_t FT4[]  = { {3575000,U}, {7047500,U}, {10140000,U}, {14080000,U}, {18104000,U}, {21140000,U},
                             {24919000,U}, {28180000,U}, {50318000,U}, {144170000,U} };
static const fq_t WSPR[] = { {1836600,U}, {3568600,U}, {7038600,U}, {10138700,U}, {14095600,U},
                             {18104600,U}, {21094600,U}, {24924600,U}, {28124600,U}, {50293000,U}, {144489000,U} };
static const fq_t CW[]   = { {1836000,C}, {3560000,C}, {7030000,C}, {10116000,C}, {14060000,C}, {18086000,C},
                             {21060000,C}, {24906000,C}, {28060000,C}, {50090000,C} };
static const fq_t RTTY[] = { {3590000,L}, {7040000,L}, {10142000,L}, {14085000,L}, {18105000,L}, {21085000,L},
                             {24925000,L}, {28085000,L} };
static const fq_t SSTV[] = { {3730000,U}, {7165000,U}, {14230000,U}, {21340000,U}, {28680000,U}, {145800000,N} };
/* single-channel services */
static const fq_t APRS[]  = { {145175000,N} };          /* AU APRS */
static const fq_t AIS[]   = { {162000000,N} };          /* between AIS 1 (161.975) and 2 (162.025) */
static const fq_t MESH[]  = { {919875000,N} };          /* Meshtastic AU_915 LongFast */
static const fq_t HORUS[] = { {434198500,U} };          /* Project Horus 434.200 MHz, dial 1.5 kHz below */
static const fq_t SONDE[] = { {401500000,N} };          /* radiosondes: 400-406 MHz, default 401.5 */
static const fq_t LRPT[]  = { {137900000,N} };          /* Meteor-M N2-3/N2-4: 137.900 (137.100 alternates), raw I/Q */
static const fq_t POCSAG[] = { {450375000,N} };         /* pagers: owner's default */
/* NAVTEX and the HF MSI (SITOR-B) broadcasts: the assigned frequency is the centre of
 * the two tones; USB dial 1 kHz below (decoder centre 1000 Hz). 490, 518, 4209.5 NAVTEX;
 * 4210 .. 22376 HF MSI (26100.5 left out: one page of 10). */
static const uint32_t NAVTEX_HZ[] = { 489000, 517000, 4208500, 4209000, 6313000, 8415500, 12578000,
                                      16805500, 19679500, 22375000 };
/* Bureau of Meteorology HF radiofax (NOAA worldwide radiofax schedule, Charleville & Wiluna,
 * assigned frequencies): VMC Charleville 2628, 5100, 11030, 13920, 20469 kHz; VMW Wiluna
 * 5755, 7535, 10555, 15615, 18060 kHz. Carrier (USB dial) 1.9 kHz below. */
static const uint32_t WEFAX_HZ[] = { 2626100, 5098100, 11028100, 13918100, 20467100,
                                     5753100, 7533100, 10553100, 15613100, 18058100 };
#undef U
#undef L
#undef C
#undef N

/* single: one channel; stay_lo..stay_hi (if set): already inside that service band = stay */
typedef struct { const fq_t *t; int n; bool single; int8_t mode; uint32_t stay_lo, stay_hi; } plan_t;
#define P(a, s, m) { a, (int)(sizeof a / sizeof a[0]), s, m, 0, 0 }
#define PS(a, m, lo, hi) { a, (int)(sizeof a / sizeof a[0]), true, m, lo, hi }

const uint32_t *band_plan_list(int dec, int *n)
{
    switch (dec) {
    case DEC_NAVTEX: *n = (int)(sizeof NAVTEX_HZ / sizeof NAVTEX_HZ[0]); return NAVTEX_HZ;
    case DEC_WEFAX:  *n = (int)(sizeof WEFAX_HZ / sizeof WEFAX_HZ[0]); return WEFAX_HZ;
    default: *n = 0; return NULL;
    }
}

/* NAVTEX / WEFAX: the listed frequency nearest hz (by ratio) */
static uint32_t list_nearest(const uint32_t *t, int n, uint32_t hz)
{
    uint32_t best = t[0];
    double bd = 1e9;
    if (hz == 0) hz = 1;
    for (int i = 0; i < n; ++i) {
        double d = fabs(log((double)t[i] / hz));
        if (d < bd) { bd = d; best = t[i]; }
    }
    return best;
}

static bool plan_for(int dec, plan_t *p)
{
    static const plan_t none = { NULL, 0, false, -1, 0, 0 };
    *p = none;
    switch (dec) {
    case DEC_FT8:    *p = (plan_t)P(FT8, false, DM_USB); break;
    case DEC_FT4:    *p = (plan_t)P(FT4, false, DM_USB); break;
    case DEC_WSPR:   *p = (plan_t)P(WSPR, false, DM_USB); break;
    case DEC_CW:     *p = (plan_t)P(CW, false, DM_CW); break;
    case DEC_RTTY:   *p = (plan_t)P(RTTY, false, DM_LSB); break;
    case DEC_SSTV:   *p = (plan_t)P(SSTV, false, DM_USB); break;
    case DEC_APRS:   *p = (plan_t)P(APRS, true, DM_NFM); break;
    case DEC_AIS:    *p = (plan_t)P(AIS, true, DM_NFM); break;
    case DEC_MESH:   *p = (plan_t)P(MESH, true, DM_NFM); break;
    case DEC_HORUS:  *p = (plan_t)P(HORUS, true, DM_USB); break;
    case DEC_SONDE:  *p = (plan_t)PS(SONDE, DM_NFM, 400000000u, 406000000u); break;
    case DEC_LRPT:   *p = (plan_t)P(LRPT, true, DM_NFM); break;
    case DEC_POCSAG: *p = (plan_t)P(POCSAG, true, DM_NFM); break;
    default: return false;
    }
    return true;
}

static const fq_t *in_band(const plan_t *p, const band_t *b)
{
    if (!b) return NULL;
    for (int i = 0; i < p->n; ++i) if (p->t[i].hz >= b->lo_hz && p->t[i].hz <= b->hi_hz) return &p->t[i];
    return NULL;
}

bool band_plan_snap(int dec, uint32_t new_hz, uint32_t *hz, uint8_t *mode)
{
    *hz = new_hz;
    int nl;
    const uint32_t *l = band_plan_list(dec, &nl);
    if (l) {
        uint32_t f = list_nearest(l, nl, new_hz);
        uint32_t d = f > new_hz ? f - new_hz : new_hz - f;
        if (d > 5000u) return false;
        *hz = f; *mode = DM_USB;
        return true;
    }
    plan_t p;
    const band_t *b = band_of(new_hz);
    if (!b || !plan_for(dec, &p)) return false;
    const fq_t *best = NULL;
    uint32_t bd = 0;
    for (int i = 0; i < p.n; ++i) {
        if (p.t[i].hz < b->lo_hz || p.t[i].hz > b->hi_hz) continue;
        uint32_t d = p.t[i].hz > new_hz ? p.t[i].hz - new_hz : new_hz - p.t[i].hz;
        if (!best || d < bd) { best = &p.t[i]; bd = d; }
    }
    if (!best) return false;
    *hz = best->hz; *mode = best->mode;
    return true;
}

bool band_plan_preset(int dec, uint32_t cur_hz, uint32_t *hz, uint8_t *mode)
{
    *hz = cur_hz;
    int nl;
    const uint32_t *l = band_plan_list(dec, &nl);
    if (l) { *hz = list_nearest(l, nl, cur_hz); *mode = DM_USB; return *hz != cur_hz; }
    plan_t p;
    if (!plan_for(dec, &p)) return false;
    const fq_t *e = NULL;
    if (p.single) {
        if (p.stay_hi && cur_hz >= p.stay_lo && cur_hz <= p.stay_hi) { *mode = (uint8_t)p.mode; return false; }
        e = &p.t[0];
    }
    else if (p.n) {
        e = in_band(&p, band_of(cur_hz));                       /* 1. this band */
        if (!e) e = in_band(&p, band_nearest(cur_hz));          /* 2. nearest band */
        if (!e) e = in_band(&p, band_of(14100000u));            /* 3. 20 m */
    }
    if (e) { *hz = e->hz; *mode = e->mode; }                    /* 4. else stay */
    else if (p.mode >= 0) *mode = (uint8_t)p.mode;
    return *hz != cur_hz;
}

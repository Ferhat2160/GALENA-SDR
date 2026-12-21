/* ais_rx.c — marine AIS receiver. See ais_rx.h for the chain and sources.
 * GPLv3 (part of the Malahit-DSP open firmware). */
#include "ais_rx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef AIS_LANES
#define AIS_LANES   6                 /* sampling phases per symbol */
#endif
#ifndef AIS_CH_FC
#define AIS_CH_FC   6500.0            /* channel filter -6 dB point, Hz */
#endif
#ifndef AIS_WEAK
#define AIS_WEAK    4                 /* least reliable symbols tried flipped (0 = off) */
#endif
#define CH_TAPS     19                /* channel filter length (odd; fixed so the loop unrolls) */
#define PH_LEN      256               /* phase ring (power of two) */
#define PH_SCALE    2097152.0f        /* 2^21 per radian: 256 samples * pi fits int32 */
#define TRAIN_SYM   24                /* DC window (training sequence length) */
#define DC_DELAY_SYM 8                /* the window ends this far back (one flag) */
#define FRAME_BITS  (AIS_MAX_BITS + 16)       /* payload + FCS */
#define BUF_BYTES   (FRAME_BITS / 8)
#define RAW_MAX     (FRAME_BITS + FRAME_BITS / 5 + 8)   /* + stuffing + end flag */
#define RAW_BYTES   ((RAW_MAX + 7) / 8)
#define MIN_FRAME   (40 + 16)
#define NWEAK       (AIS_WEAK > 0 ? AIS_WEAK : 1)
#ifndef AIS_PAIRS
#define AIS_PAIRS   0                 /* also try pairs (2.5x the gain, but false decodes on weak packets) */
#endif
#ifndef AIS_LOW_RAD
#define AIS_LOW_RAD 0.1f              /* coin-flip symbol: |phase step - dc| below this */
#endif
#ifndef AIS_MAX_LOW
#define AIS_MAX_LOW AIS_WEAK          /* retry only frames with at most this many */
#endif

/* one frame being received (frame slicer) */
typedef struct {
    float    dc;                      /* slicer offset latched at the start flag (rad/symbol) */
    uint16_t nsym;                    /* symbols stored since the start flag */
    uint8_t  sr, prev, sym0;          /* last 8 bits, previous sign, the flag's last sign */
    uint8_t  ones, active, wmax;
    uint16_t nlow;                    /* symbols with |s| < AIS_LOW_RAD */
    uint16_t wpos[NWEAK];             /* the least reliable symbols of the frame */
    float    wmag[NWEAK];
    uint8_t  raw[RAW_BYTES];          /* symbol signs */
} frm_t;

/* one sampling phase: hunt slicer + two frame contexts (a false start inside a
 * frame, or a real start while a noise frame runs, opens the other one) */
typedef struct {
    uint8_t  hsr;                     /* hunt slicer: last 8 NRZI-decoded bits */
    uint8_t  hprev;                   /* hunt slicer: previous symbol sign */
    uint8_t  ypos;
    float    yh[32];                  /* recent symbol values (preamble re-slice) */
    frm_t    f[2];
} lane_t;

struct ais_rx {
    ais_cb_t cb; void *user;
    char  channel;
    float fs, sps, step;              /* samples per symbol, per lane strobe */

    /* channel low-pass (real symmetric taps), complex history duplicated */
    float h[CH_TAPS];
    float cr[2 * CH_TAPS], ci[2 * CH_TAPS]; int cpos;
    float pre, pim;

    /* discriminator phase, wrapping fixed point */
    uint32_t ph[PH_LEN]; int ppos;
    int   dc_dly, dc_win; float dc_k;  /* window in samples, rad/sample -> rad/symbol */
    float dc_now;

    /* strobes */
    float tc; int lane_i;
    lane_t lane[AIS_LANES];

    /* level: input power (64-sample average), channel-filter output power and
     * its noise floor (minimum of 256-sample means, rising 1 dB/s) */
    float pwr, cpwr, floor, facc, frise; int fcnt;

    uint8_t buf[BUF_BYTES];           /* de-stuffed frame, octets LSB first */

    /* duplicate suppression */
    uint16_t last_crc, last_nbits; uint32_t last_t; int have_last;

    int seq;                          /* NMEA multi-sentence id 0..9 */
    uint32_t nsamp;
    ais_stats_t st;
    ais_msg_t msg;                    /* built here, not on the caller's stack */
};

size_t ais_rx_state_size(void) { return sizeof(struct ais_rx); }

/* ------------------------------------------------------------------ CRC, NMEA */

uint16_t ais_crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
    }
    return (uint16_t)~c;
}

uint8_t ais_nmea_checksum(const char *s)
{
    if (*s == '!' || *s == '$') s++;
    uint8_t x = 0;
    while (*s && *s != '*') x ^= (uint8_t)*s++;
    return x;
}

static inline unsigned getbit(const uint8_t *b, int nbits, int i)
{
    return i < nbits ? (b[i >> 3] >> (7 - (i & 7))) & 1u : 0u;
}

static uint32_t getu(const uint8_t *b, int nbits, int start, int len)
{
    uint32_t v = 0;
    for (int i = 0; i < len; ++i) v = (v << 1) | getbit(b, nbits, start + i);
    return v;
}

static int32_t get_s(const uint8_t *b, int nbits, int start, int len)
{
    uint32_t v = getu(b, nbits, start, len);
    if (v & (1u << (len - 1))) v |= ~0u << len;      /* sign-extend */
    return (int32_t)v;
}

static const char HEX[] = "0123456789ABCDEF";

int ais_nmea_build(const uint8_t *bits, int nbits, char channel, int seq_id,
                   char out[AIS_NMEA_MAX][AIS_NMEA_LEN])
{
    if (nbits <= 0 || nbits > AIS_MAX_BITS) return 0;
    const int nch = (nbits + 5) / 6, fill = nch * 6 - nbits;
    const int nfrag = (nch + 59) / 60;
    if (nfrag > AIS_NMEA_MAX) return 0;
    for (int f = 0; f < nfrag; ++f) {
        char *s = out[f];
        int p = 0;
        memcpy(s, "!AIVDM,", 7); p = 7;
        s[p++] = (char)('0' + nfrag); s[p++] = ',';
        s[p++] = (char)('1' + f); s[p++] = ',';
        if (nfrag > 1) s[p++] = (char)('0' + (seq_id % 10 + 10) % 10);
        s[p++] = ',';
        if (channel) s[p++] = channel;
        s[p++] = ',';
        int c0 = f * 60, c1 = c0 + 60 < nch ? c0 + 60 : nch;
        for (int c = c0; c < c1; ++c) {
            unsigned v = getu(bits, nbits, 6 * c, 6);  /* fill bits read as 0 */
            s[p++] = (char)(v < 40 ? v + 48 : v + 56);
        }
        s[p++] = ',';
        s[p++] = (char)('0' + (f == nfrag - 1 ? fill : 0));
        s[p] = 0;
        uint8_t ck = ais_nmea_checksum(s);
        s[p++] = '*'; s[p++] = HEX[ck >> 4]; s[p++] = HEX[ck & 15]; s[p] = 0;
    }
    return nfrag;
}

int ais_nmea_dearmour(const char *payload, int len, int fill, uint8_t *bits, int maxbytes)
{
    if (fill < 0 || fill > 5 || len < 0 || len * 6 > maxbytes * 8) return -1;   /* all len*6 bits are written */
    memset(bits, 0, (size_t)maxbytes);
    int nb = 0;
    for (int i = 0; i < len; ++i) {
        int v = (unsigned char)payload[i] - 48;
        if (v < 0 || v > 71 || (v > 39 && v < 48)) return -1;
        if (v > 40) v -= 8;
        for (int k = 5; k >= 0; --k, ++nb)
            if ((v >> k) & 1) bits[nb >> 3] |= (uint8_t)(0x80u >> (nb & 7));
    }
    nb -= fill;
    if (nb < 0) return -1;
    for (int i = nb; i < len * 6; ++i) bits[i >> 3] &= (uint8_t)~(0x80u >> (i & 7));
    return nb;
}

/* ------------------------------------------------------------------ message parser */

/* six-bit text: 0..31 -> '@'..'_', 32..63 -> ' '..'?'; trailing '@' and spaces and
 * leading spaces trimmed */
static void text(const uint8_t *b, int nbits, int start, int nch, char *out)
{
    int n = 0;
    for (int i = 0; i < nch && start + 6 * i + 6 <= nbits; ++i) {
        unsigned v = getu(b, nbits, start + 6 * i, 6);
        out[n++] = (char)(v < 32 ? v + 64 : v);
    }
    while (n > 0 && (out[n - 1] == '@' || out[n - 1] == ' ')) n--;
    out[n] = 0;
    int k = 0;
    while (out[k] == ' ') k++;                       /* leading spaces too */
    if (k) memmove(out, out + k, (size_t)(n - k + 1));
}

/* lon / lat in 1/10000 minute (28 / 27 bits) or 1/10 minute (type 27: 18 / 17) */
static void position(ais_msg_t *m, int32_t lon, int32_t lat, double per_deg)
{
    double lo = lon / per_deg, la = lat / per_deg;
    m->have_pos = fabs(lo) <= 180.0 && fabs(la) <= 90.0;
    if (m->have_pos) { m->lon = lo; m->lat = la; }
}

static void sog_cog_hdg(ais_msg_t *m, const uint8_t *b, int nb, int s_sog, int s_cog, int s_hdg)
{
    uint32_t sog = getu(b, nb, s_sog, 10), cog = getu(b, nb, s_cog, 12), hdg = getu(b, nb, s_hdg, 9);
    m->sog_kn = sog == 1023 ? -1.0f : sog / 10.0f;
    m->cog = cog >= 3600 ? -1.0f : cog / 10.0f;
    m->heading = hdg > 359 ? -1 : (int16_t)hdg;
}

static void dims(ais_msg_t *m, const uint8_t *b, int nb, int s)
{
    m->to_bow = (uint16_t)getu(b, nb, s, 9);
    m->to_stern = (uint16_t)getu(b, nb, s + 9, 9);
    m->to_port = (uint8_t)getu(b, nb, s + 18, 6);
    m->to_starboard = (uint8_t)getu(b, nb, s + 24, 6);
}

int ais_parse(const uint8_t *b, int nb, char channel, int seq_id, ais_msg_t *m)
{
    memset(m, 0, sizeof *m);
    m->channel = channel;
    m->nav_status = -1; m->sog_kn = -1.0f; m->cog = -1.0f; m->heading = -1;
    m->rot_raw = -128; m->second = 60;
    if (nb < 38 || nb > AIS_MAX_BITS) return 0;
    m->nbits = (uint16_t)nb;
    memcpy(m->bits, b, (size_t)(nb + 7) / 8);
    if (nb & 7) m->bits[nb >> 3] &= (uint8_t)(0xFF00u >> (nb & 7));
    m->n_nmea = (uint8_t)ais_nmea_build(m->bits, nb, channel, seq_id, m->nmea);
    b = m->bits;
    m->type = (uint8_t)getu(b, nb, 0, 6);
    m->repeat = (uint8_t)getu(b, nb, 6, 2);
    m->mmsi = getu(b, nb, 8, 30);

    switch (m->type) {
    case 1: case 2: case 3:
        if (nb < 143) return 0;
        m->nav_status = (int8_t)getu(b, nb, 38, 4);
        m->rot_raw = (int8_t)get_s(b, nb, 42, 8);
        if (m->rot_raw != -128) {
            float r = m->rot_raw / 4.733f;
            m->have_rot = 1;
            m->rot_dpm = m->rot_raw >= 127 ? 720.0f : m->rot_raw <= -127 ? -720.0f : (r < 0 ? -r * r : r * r);
        }
        m->pos_accuracy = (uint8_t)getu(b, nb, 60, 1);
        position(m, get_s(b, nb, 61, 28), get_s(b, nb, 89, 27), 600000.0);
        sog_cog_hdg(m, b, nb, 50, 116, 128);
        m->second = (uint8_t)getu(b, nb, 137, 6);
        return 1;
    case 4: case 11:
        if (nb < 138) return 0;
        m->year = (uint16_t)getu(b, nb, 38, 14);
        m->month = (uint8_t)getu(b, nb, 52, 4);
        m->day = (uint8_t)getu(b, nb, 56, 5);
        m->hour = (uint8_t)getu(b, nb, 61, 5);
        m->minute = (uint8_t)getu(b, nb, 66, 6);
        m->second = (uint8_t)getu(b, nb, 72, 6);
        m->pos_accuracy = (uint8_t)getu(b, nb, 78, 1);
        position(m, get_s(b, nb, 79, 28), get_s(b, nb, 107, 27), 600000.0);
        m->epfd = (uint8_t)getu(b, nb, 134, 4);
        return 1;
    case 5:
        if (nb < 302) return 0;
        m->imo = getu(b, nb, 40, 30);
        text(b, nb, 70, 7, m->callsign);
        text(b, nb, 112, 20, m->name);
        m->ship_type = (uint8_t)getu(b, nb, 232, 8);
        dims(m, b, nb, 240);
        m->epfd = (uint8_t)getu(b, nb, 270, 4);
        m->eta_month = (uint8_t)getu(b, nb, 274, 4);
        m->eta_day = (uint8_t)getu(b, nb, 278, 5);
        m->eta_hour = (uint8_t)getu(b, nb, 283, 5);
        m->eta_minute = (uint8_t)getu(b, nb, 288, 6);
        m->draught_m = getu(b, nb, 294, 8) / 10.0f;
        text(b, nb, 302, 20, m->destination);         /* 420/422-bit senders: shorter */
        return 1;
    case 18: case 19:
        if (nb < 139) return 0;
        m->pos_accuracy = (uint8_t)getu(b, nb, 56, 1);
        position(m, get_s(b, nb, 57, 28), get_s(b, nb, 85, 27), 600000.0);
        sog_cog_hdg(m, b, nb, 46, 112, 124);
        m->second = (uint8_t)getu(b, nb, 133, 6);
        if (m->type == 18) return 1;
        if (nb < 305) return 0;
        text(b, nb, 143, 20, m->name);
        m->ship_type = (uint8_t)getu(b, nb, 263, 8);
        dims(m, b, nb, 271);
        m->epfd = (uint8_t)getu(b, nb, 301, 4);
        return 1;
    case 21:
        if (nb < 259) return 0;
        m->aid_type = (uint8_t)getu(b, nb, 38, 5);
        text(b, nb, 43, 20, m->name);
        m->pos_accuracy = (uint8_t)getu(b, nb, 163, 1);
        position(m, get_s(b, nb, 164, 28), get_s(b, nb, 192, 27), 600000.0);
        dims(m, b, nb, 219);
        m->epfd = (uint8_t)getu(b, nb, 249, 4);
        m->second = (uint8_t)getu(b, nb, 253, 6);
        m->off_position = (uint8_t)getu(b, nb, 259, 1);
        m->virtual_aid = (uint8_t)getu(b, nb, 269, 1);
        if (nb > 272 && strlen(m->name) == 20) {      /* name extension, <= 14 chars */
            int n = (nb - 272) / 6;
            if (n > 14) n = 14;
            text(b, nb, 272, n, m->name + 20);
        }
        return 1;
    case 24:
        if (nb < 40) return 0;
        m->part = (uint8_t)getu(b, nb, 38, 2);
        if (m->part == 0) {
            if (nb < 160) return 0;
            text(b, nb, 40, 20, m->name);
            return 1;
        }
        if (m->part != 1 || nb < 162) return 0;
        m->ship_type = (uint8_t)getu(b, nb, 40, 8);
        text(b, nb, 48, 3, m->vendor);
        text(b, nb, 90, 7, m->callsign);
        if (m->mmsi / 10000000u == 98u) m->mothership_mmsi = getu(b, nb, 132, 30);
        else dims(m, b, nb, 132);
        return 1;
    case 27:
        if (nb < 95) return 0;
        m->pos_accuracy = (uint8_t)getu(b, nb, 38, 1);
        m->nav_status = (int8_t)getu(b, nb, 40, 4);
        position(m, get_s(b, nb, 44, 18), get_s(b, nb, 62, 17), 600.0);
        {
            uint32_t sog = getu(b, nb, 79, 6), cog = getu(b, nb, 85, 9);
            m->sog_kn = sog == 63 ? -1.0f : (float)sog;
            m->cog = cog >= 360 ? -1.0f : (float)cog;
        }
        return 1;
    default:
        return 0;
    }
}

/* Payload lengths ITU-R M.1371 allows on air, per type (octet-aligned). */
static int plausible(int type, int nb)
{
    static const struct { uint16_t lo, hi; } R[28] = {
        {0, 0},
        {168, 168}, {168, 168}, {168, 168}, {168, 168}, {424, 424},   /* 1..5 */
        {88, 1008}, {72, 168}, {56, 1008}, {168, 168}, {72, 72},      /* 6..10 */
        {168, 168}, {72, 1008}, {72, 168}, {40, 1008}, {88, 160},     /* 11..15 */
        {72, 144}, {80, 816}, {168, 168}, {312, 312}, {72, 160},      /* 16..20 */
        {272, 360}, {168, 168}, {160, 160}, {160, 168}, {40, 168},    /* 21..25 */
        {56, 1008}, {96, 168},                                        /* 26, 27 */
    };
    return type >= 1 && type <= 27 && nb >= R[type].lo && nb <= R[type].hi;
}

/* ------------------------------------------------------------------ receiver */

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 40; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* Kaiser low-pass, -6 dB at fc_hz, CH_TAPS long (at 32 kHz: ~40 dB from
 * fc + 2 kHz). */
static void design_channel(ais_rx_t *rx, double fc_hz)
{
    const double atten = 40.0, beta = 0.5842 * pow(atten - 21.0, 0.4) + 0.07886 * (atten - 21.0);
    const int n = CH_TAPS, mid = (n - 1) / 2;
    const double fc = fc_hz / rx->fs, i0b = bessel_i0(beta);
    double g = 0.0, h[CH_TAPS];
    for (int k = 0; k < n; ++k) {
        int t = k - mid;
        double r = (double)t / mid;
        h[k] = (t == 0 ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t)) * bessel_i0(beta * sqrt(1.0 - r * r)) / i0b;
        g += h[k];
    }
    for (int k = 0; k < n; ++k) rx->h[k] = (float)(h[k] / g);
}

void ais_rx_reset(ais_rx_t *rx)
{
    memset(rx->cr, 0, sizeof rx->cr); memset(rx->ci, 0, sizeof rx->ci); rx->cpos = 0;
    rx->pre = 1.0f; rx->pim = 0.0f;
    memset(rx->ph, 0, sizeof rx->ph); rx->ppos = 0;
    rx->dc_now = 0.0f;
    rx->tc = rx->step; rx->lane_i = 0;
    memset(rx->lane, 0, sizeof rx->lane);
    rx->pwr = rx->cpwr = rx->floor = rx->facc = 0.0f; rx->fcnt = 0;
    rx->have_last = 0;
}

ais_rx_t *ais_rx_create(float fs_hz, char channel, ais_cb_t cb, void *user)
{
    if (!(fs_hz >= 2.5f * AIS_BAUD && fs_hz <= 5.0f * AIS_BAUD)) return NULL;
    ais_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->cb = cb; rx->user = user; rx->channel = channel;
    rx->fs = fs_hz;
    rx->sps = fs_hz / AIS_BAUD;
    rx->step = rx->sps / AIS_LANES;
    /* GMSK BT 0.4 at 9600 Bd: 99 % within ~+-5 kHz; +-1.5 kHz offset on top */
    design_channel(rx, AIS_CH_FC);
    rx->dc_dly = (int)(DC_DELAY_SYM * rx->sps + 0.5f);
    rx->dc_win = (int)(TRAIN_SYM * rx->sps + 0.5f);
    rx->dc_k = rx->sps / (rx->dc_win * PH_SCALE);
    rx->frise = powf(10.0f, 0.1f * 256.0f / fs_hz);     /* +1 dB per second */
    ais_rx_reset(rx);
    return rx;
}

void ais_rx_destroy(ais_rx_t *rx) { free(rx); }

void ais_rx_get_stats(const ais_rx_t *rx, ais_stats_t *st) { *st = rx->st; st->samples = rx->nsamp; }

/* CRC, plausibility, duplicate check and report of the de-stuffed frame in
 * rx->buf (nb bits incl. FCS). Returns 1 if the CRC is good. */
static int try_frame(ais_rx_t *rx, const frm_t *L, int li, int nb, int fixed)
{
    if (nb < MIN_FRAME || (nb & 7) || nb > FRAME_BITS) return 0;
    const int nbytes = nb / 8;
    const uint8_t *buf = rx->buf;
    uint16_t fcs = (uint16_t)(buf[nbytes - 2] | buf[nbytes - 1] << 8);
    uint16_t crc = ais_crc16(buf, (size_t)(nbytes - 2));
    if (crc != fcs) return 0;
    if (rx->have_last && crc == rx->last_crc && nb == rx->last_nbits &&
        rx->nsamp - rx->last_t < (uint32_t)(4.0f * rx->sps)) { rx->st.duplicates++; return 1; }

    uint8_t bits[AIS_MAX_BYTES];
    const int pb = nb - 16;
    for (int i = 0; i < nbytes - 2; ++i) {           /* octets went out LSB first */
        uint8_t v = buf[i], r = 0;
        for (int k = 0; k < 8; ++k) r = (uint8_t)((r << 1) | ((v >> k) & 1));
        bits[i] = r;
    }
    int type = bits[0] >> 2;
    if (!plausible(type, pb)) { rx->st.rejected++; return 1; }
    rx->have_last = 1; rx->last_crc = crc; rx->last_nbits = (uint16_t)nb; rx->last_t = rx->nsamp;

    ais_msg_t *m = &rx->msg;
    ais_parse(bits, pb, rx->channel, rx->seq, m);
    if (m->n_nmea > 1) rx->seq = (rx->seq + 1) % 10;
    m->lane = (uint8_t)li;
    m->corrected = (uint8_t)fixed;
    m->freq_offset_hz = L->dc * (float)(AIS_BAUD / (2.0 * M_PI));
    m->level_dbfs = 10.0f * log10f(rx->pwr + 1e-20f);
    float r = rx->floor > 0.0f ? rx->cpwr / rx->floor - 1.0f : 0.0f;
    m->snr_db = 10.0f * log10f(r > 0.01f ? r : 0.01f);
    rx->st.frames_ok++;
    if (fixed) rx->st.corrected++;
    if (rx->cb) rx->cb(m, rx->user);
    return 1;
}

/* NRZI decode + de-stuff the first nd stored symbols (symbols f0, f1 inverted;
 * -1 = none) into rx->buf. Returns the bit count, or -1 (six ones = not data). */
static int destuff(ais_rx_t *rx, const frm_t *L, int nd, int f0, int f1)
{
    uint8_t prev = L->sym0, ones = 0;
    int nb = 0;
    for (int i = 0; i < nd; ++i) {
        uint8_t s = (uint8_t)((L->raw[i >> 3] >> (i & 7)) & 1u);
        if (i == f0 || i == f1) s ^= 1u;
        uint8_t bit = s == prev;
        prev = s;
        if (bit) {
            if (++ones > 5) return -1;
        } else {
            if (ones == 5) { ones = 0; continue; }    /* stuffed zero */
            ones = 0;
        }
        if (nb >= FRAME_BITS) return -1;
        if ((nb & 7) == 0) rx->buf[nb >> 3] = 0;
        rx->buf[nb >> 3] |= (uint8_t)(bit << (nb & 7));
        nb++;
    }
    return nb;
}

/* End flag seen after L->nsym symbols: decode; if the CRC fails and at most
 * AIS_MAX_LOW symbols were coin flips (|s| < AIS_LOW_RAD), try the frame again
 * with each of the AIS_WEAK least reliable symbols inverted (a symbol error in
 * NRZI corrupts two bits, possibly the stuffing). Host test: ~+1 dB (decodes at
 * 8..11 dB Eb/N0 +65 %), 0 wrong messages in 38400 weak packets. Pairs too
 * (AIS_PAIRS) gained 2.5x that, but let 4-7 wrong messages through. */
static void frame_done(ais_rx_t *rx, frm_t *L, int li)
{
    const int nd = (int)L->nsym - 8;                  /* data + FCS symbols */
    if (nd < MIN_FRAME) return;
    if (try_frame(rx, L, li, destuff(rx, L, nd, -1, -1), 0)) return;
#if AIS_WEAK > 0
    if (L->nlow > AIS_MAX_LOW) { rx->st.crc_fail++; return; }   /* beyond repair */
    int w[NWEAK], nw = 0;
    for (int k = 0; k < NWEAK; ++k)                   /* flipping nd-1 would change the flag */
        if (L->wpos[k] < nd - 1) w[nw++] = L->wpos[k];
    for (int a = 0; a < nw; ++a)
        if (try_frame(rx, L, li, destuff(rx, L, nd, w[a], -1), 1)) return;
#if AIS_PAIRS
    for (int a = 0; a < nw; ++a)
        for (int b = a + 1; b < nw; ++b)
            if (try_frame(rx, L, li, destuff(rx, L, nd, w[a], w[b]), 2)) return;
#endif
#endif
    rx->st.crc_fail++;
}

static inline int bits8(unsigned v)
{
    v = (v & 0x55u) + ((v >> 1) & 0x55u);
    v = (v & 0x33u) + ((v >> 2) & 0x33u);
    return (int)((v & 0x0Fu) + (v >> 4));
}

static inline float wrap_pi(float s)
{
    /* a noise click adds 2 pi to the integrated phase: the phase difference over
     * the symbol (differential detection) is the wrapped value */
    if (s > (float)M_PI) s -= (float)(2.0 * M_PI);
    else if (s < -(float)M_PI) s += (float)(2.0 * M_PI);
    return s;
}

/* Two slicers per lane: the hunt slicer (offset = running training-window mean)
 * looks for training + start flag at all times; the frame slicer (offset
 * latched at the start flag) de-stuffs the frame and finds the end flag. */
static void frame_symbol(ais_rx_t *rx, frm_t *F, int li, float y)
{
    float s = wrap_pi(y - F->dc);
    uint8_t sym = s > 0.0f;
    uint8_t bit = sym == F->prev;                     /* NRZI: no change = 1 */
    F->prev = sym;
    F->sr = (uint8_t)((F->sr << 1) | bit);
    int n = F->nsym;
    if (n >= RAW_MAX) { F->active = 0; return; }       /* full: a zero-bit run never ends the frame */
    if ((n & 7) == 0) F->raw[n >> 3] = 0;
    F->raw[n >> 3] |= (uint8_t)(sym << (n & 7));
    F->nsym = (uint16_t)(n + 1);
    float a = fabsf(s);
    F->nlow += a < AIS_LOW_RAD;
    if (a < F->wmag[F->wmax]) {                       /* keep the weakest symbols */
        F->wmag[F->wmax] = a; F->wpos[F->wmax] = (uint16_t)n;
        for (int k = 0; k < NWEAK; ++k) if (F->wmag[k] > F->wmag[F->wmax]) F->wmax = (uint8_t)k;
    }
    if (F->sr == 0x7E) {                              /* end flag */
        frame_done(rx, F, li);
        F->active = 0;
    } else if (!bit) {
        F->ones = 0;
    } else if (++F->ones > 15 || F->nsym >= RAW_MAX) {
        /* HDLC aborts at 7 ones, but one wrong symbol can make 7 ones that the
         * weak-symbol retry would repair: give up only on a long run (carrier
         * without data) or at the maximum length */
        F->active = 0;
    }
}

static void lane_symbol(ais_rx_t *rx, int li, float y)
{
    lane_t *L = &rx->lane[li];
    if (L->f[0].active) frame_symbol(rx, &L->f[0], li, y);
    if (L->f[1].active) frame_symbol(rx, &L->f[1], li, y);

    L->ypos = (uint8_t)((L->ypos + 1) & 31);
    L->yh[L->ypos] = y;
    const float dc = rx->dc_now;
    uint8_t sym = wrap_pi(y - dc) > 0.0f;
    uint8_t bit = sym == L->hprev;
    L->hprev = sym;
    L->hsr = (uint8_t)((L->hsr << 1) | bit);
    if (L->hsr != 0x7E) return;
    /* A start flag follows the 24-bit training sequence (0101...). The offset
     * the hunt slicer used for those bits came from windows reaching back before
     * the packet, so re-slice the last 16 with the current one (the training
     * mean); at most 2 of them may be wrong. Noise then opens a frame only every
     * ~60000 bits per lane. */
    unsigned pre = 0;
    uint8_t ps = wrap_pi(L->yh[(L->ypos - 24) & 31] - dc) > 0.0f;
    for (int k = 23; k >= 8; --k) {
        uint8_t cs = wrap_pi(L->yh[(L->ypos - k) & 31] - dc) > 0.0f;
        pre = (pre << 1) | (cs == ps);
        ps = cs;
    }
    if (bits8((pre ^ 0x5555u) & 0xFF) + bits8((pre ^ 0x5555u) >> 8) > 2 &&
        bits8((pre ^ 0xAAAAu) & 0xFF) + bits8((pre ^ 0xAAAAu) >> 8) > 2) return;
    rx->st.flags++;
    /* a free context, else replace the newer one (the older is more likely a
     * real frame that a false start inside it would otherwise cut) */
    frm_t *F = !L->f[0].active ? &L->f[0] : !L->f[1].active ? &L->f[1]
             : (L->f[0].nsym < L->f[1].nsym ? &L->f[0] : &L->f[1]);
    F->active = 1; F->nsym = 0; F->ones = 0; F->nlow = 0;
    F->sr = 0x7E; F->prev = F->sym0 = sym;
    F->dc = dc;                                       /* mean over the training */
    for (int k = 0; k < NWEAK; ++k) { F->wmag[k] = 1e9f; F->wpos[k] = 0xFFFF; }
    F->wmax = 0;
}

static inline float fast_atan2f(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0.0f) return 0.0f;
    float a = mn / mx, s = a * a;
    float r = ((((((-0.01172120f * s + 0.05265332f) * s - 0.11643287f) * s + 0.19354346f) * s
                 - 0.33262347f) * s + 0.99997726f) * a);
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return y < 0.0f ? -r : r;
}

/* accumulated phase `d` samples (fractional) before the newest, relative to it */
static inline float phase_at(const ais_rx_t *rx, float d)
{
    int k = (int)d;
    float f = d - (float)k;
    uint32_t p0 = rx->ph[rx->ppos];
    uint32_t a = rx->ph[(rx->ppos - k) & (PH_LEN - 1)];
    uint32_t b = rx->ph[(rx->ppos - k - 1) & (PH_LEN - 1)];
    return (float)(int32_t)(a - p0) - f * (float)(int32_t)(a - b);
}

void ais_rx_process(ais_rx_t *rx, const int16_t *iq, size_t n)
{
    const float sc = 1.0f / 32768.0f;
    enum { nt = CH_TAPS, mid = CH_TAPS / 2 };
    const float *h = rx->h;
    const float inv_scale = 1.0f / PH_SCALE;
    for (size_t i = 0; i < n; ++i) {
        float xr = iq[2 * i] * sc, xi = iq[2 * i + 1] * sc;
        rx->nsamp++;
        rx->pwr += (1.0f / 64.0f) * (xr * xr + xi * xi - rx->pwr);

        /* channel filter */
        rx->cpos = rx->cpos == 0 ? nt - 1 : rx->cpos - 1;
        rx->cr[rx->cpos] = rx->cr[rx->cpos + nt] = xr;
        rx->ci[rx->cpos] = rx->ci[rx->cpos + nt] = xi;
        const float *wr = &rx->cr[rx->cpos], *wi = &rx->ci[rx->cpos];
        float zr = h[mid] * wr[mid], zi = h[mid] * wi[mid];
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 16
#endif
        for (int k = 0; k < mid; ++k) {
            zr += h[k] * (wr[k] + wr[nt - 1 - k]);
            zi += h[k] * (wi[k] + wi[nt - 1 - k]);
        }

        /* SNR: channel power against its floor */
        float cp = zr * zr + zi * zi;
        rx->cpwr += (1.0f / 64.0f) * (cp - rx->cpwr);
        rx->facc += cp;
        if (++rx->fcnt == 256) {
            float b = rx->facc * (1.0f / 256.0f);
            rx->floor = (rx->floor == 0.0f || b < rx->floor) ? b : rx->floor * rx->frise;
            rx->facc = 0.0f; rx->fcnt = 0;
        }

        /* discriminator into the phase ring */
        float pr = zr * rx->pre + zi * rx->pim;
        float pi = zi * rx->pre - zr * rx->pim;
        rx->pre = zr; rx->pim = zi;
        int32_t d = (int32_t)(fast_atan2f(pi, pr) * PH_SCALE);
        uint32_t prev = rx->ph[rx->ppos];
        rx->ppos = (rx->ppos + 1) & (PH_LEN - 1);
        rx->ph[rx->ppos] = prev + (uint32_t)d;

        /* slicer offset while hunting: mean frequency over the training window */
        rx->dc_now = (float)(int32_t)(rx->ph[(rx->ppos - rx->dc_dly) & (PH_LEN - 1)]
                                    - rx->ph[(rx->ppos - rx->dc_dly - rx->dc_win) & (PH_LEN - 1)]) * rx->dc_k;

        /* lane strobes every T / AIS_LANES */
        rx->tc -= 1.0f;
        while (rx->tc <= 0.0f) {
            float fr = -rx->tc;                       /* strobe fr samples ago */
            float y = (phase_at(rx, fr) - phase_at(rx, fr + rx->sps)) * inv_scale;
            lane_symbol(rx, rx->lane_i, y);
            if (++rx->lane_i == AIS_LANES) rx->lane_i = 0;
            rx->tc += rx->step;
        }
    }
}

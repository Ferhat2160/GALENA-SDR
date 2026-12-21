/* rs41_rx.c — Vaisala RS41 radiosonde decoder. See rs41_rx.h for the chain and
 * the sources of the format description. GPLv3 (Malahit-DSP open firmware). */
#include "rs41_rx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ format */

/* Whitening: every frame byte (the header included) is XORed with
 * mask[pos % 64] (an LFSR sequence; rs41mod.c "mask"). */
const uint8_t rs41_whitening[64] = {
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
};
/* The 8 header bytes as sent (bits LSB first); de-whitened: 86 35 F4 40 93 DF 1A 60. */
static const uint8_t HDR_TX[8] = { 0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8 };

#define POS_PARITY   8      /* 2 x 24 RS parity bytes */
#define POS_FTYPE    56     /* 0x0F standard (320), 0xF0 extended (518) */
#define POS_BLOCKS   57     /* first sub-block (0x79) */
#define RS_N  255
#define RS_R  24
#define RS_K  (RS_N - RS_R)
#define HDR_MAXERR   6      /* header bits that may be wrong */
#define CAL_FRAGS    51     /* calibration fragments 0x00..0x32 */

/* ------------------------------------------------------------------ CRC, GF(256), RS */

uint16_t rs41_crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF;                       /* CRC-16/CCITT-FALSE, poly 0x1021 */
    for (size_t i = 0; i < n; ++i) {
        c ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; ++b) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

static uint8_t gf_exp[512], gf_log[256];
static int gf_ready;

static void gf_init(void)
{
    if (gf_ready) return;
    unsigned x = 1;
    for (int i = 0; i < 255; ++i) {
        gf_exp[i] = (uint8_t)x; gf_log[x] = (uint8_t)i;
        x <<= 1; if (x & 0x100) x ^= 0x11D;
    }
    for (int i = 255; i < 512; ++i) gf_exp[i] = gf_exp[i - 255];
    gf_log[0] = 0;
    gf_ready = 1;
}

static inline uint8_t gf_mul(uint8_t a, uint8_t b)
{
    return (a && b) ? gf_exp[gf_log[a] + gf_log[b]] : 0;
}
static inline uint8_t gf_div(uint8_t a, uint8_t b)    /* b != 0 */
{
    return a ? gf_exp[gf_log[a] + 255 - gf_log[b]] : 0;
}

void rs41_rs_encode(uint8_t cw[RS_N])
{
    gf_init();
    /* generator g(x) = prod_{i=0}^{23} (x - alpha^i), g[i] = coefficient of x^i */
    uint8_t g[RS_R + 1] = { 1 };
    for (int i = 0; i < RS_R; ++i) {
        uint8_t a = gf_exp[i];
        for (int j = i + 1; j > 0; --j) g[j] = g[j - 1] ^ gf_mul(g[j], a);
        g[0] = gf_mul(g[0], a);
    }
    /* parity = x^24 m(x) mod g(x): LFSR division from the highest coefficient */
    uint8_t r[RS_R] = { 0 };
    for (int i = RS_N - 1; i >= RS_R; --i) {
        uint8_t fb = cw[i] ^ r[RS_R - 1];
        for (int j = RS_R - 1; j > 0; --j) r[j] = r[j - 1] ^ gf_mul(fb, g[j]);
        r[0] = gf_mul(fb, g[0]);
    }
    memcpy(cw, r, RS_R);
}

int rs41_rs_decode(uint8_t cw[RS_N], const uint8_t *valid)
{
    gf_init();
    uint8_t S[RS_R];
    int any = 0;
    for (int j = 0; j < RS_R; ++j) {           /* S_j = c(alpha^j), Horner */
        uint8_t s = 0;
        for (int i = RS_N - 1; i >= 0; --i) s = gf_mul(s, gf_exp[j]) ^ cw[i];
        S[j] = s; any |= s;
    }
    if (!any) return 0;

    /* Berlekamp-Massey: error locator L(x) */
    uint8_t L[RS_R + 1] = { 1 }, B[RS_R + 1] = { 1 }, T[RS_R + 1];
    int l = 0, m = 1;
    uint8_t b = 1;
    for (int n = 0; n < RS_R; ++n) {
        uint8_t d = S[n];
        for (int i = 1; i <= l; ++i) d ^= gf_mul(L[i], S[n - i]);
        if (!d) { m++; continue; }
        uint8_t coef = gf_div(d, b);
        memcpy(T, L, sizeof T);
        for (int i = 0; i + m <= RS_R; ++i) L[i + m] ^= gf_mul(coef, B[i]);
        if (2 * l <= n) { l = n + 1 - l; memcpy(B, T, sizeof B); b = d; m = 1; }
        else m++;
    }
    if (l > RS_R / 2) return -1;

    /* error evaluator W(x) = S(x) L(x) mod x^24 */
    uint8_t W[RS_R] = { 0 };
    for (int i = 0; i < RS_R; ++i)
        for (int j = 0; j <= l && j <= i; ++j) W[i] ^= gf_mul(L[j], S[i - j]);

    /* Chien search + Forney (first consecutive root alpha^0: e = X W(1/X) / L'(1/X)) */
    int pos[RS_R / 2], nf = 0;
    uint8_t val[RS_R / 2];
    for (int i = 0; i < RS_N; ++i) {
        uint8_t xinv = gf_exp[(255 - i) % 255];      /* X^-1, X = alpha^i */
        uint8_t q = 0;
        for (int j = l; j >= 0; --j) q = gf_mul(q, xinv) ^ L[j];
        if (q) continue;
        if (nf >= l) return -1;
        uint8_t w = 0, dl = 0;
        for (int j = RS_R - 1; j >= 0; --j) w = gf_mul(w, xinv) ^ W[j];
        for (int j = l - (l % 2 == 0); j >= 1; j -= 2) {   /* L'(x): odd terms only (char 2) */
            /* term L[j] x^(j-1) */
            uint8_t t = L[j];
            for (int k = 0; k < j - 1; ++k) t = gf_mul(t, xinv);
            dl ^= t;
        }
        if (!dl) return -1;
        pos[nf] = i;
        val[nf] = gf_mul(gf_exp[i], gf_div(w, dl));
        nf++;
    }
    if (nf != l) return -1;
    for (int k = 0; k < nf; ++k) if (valid && !valid[pos[k]]) return -1;
    for (int k = 0; k < nf; ++k) cw[pos[k]] ^= val[k];
    return nf;
}

/* ------------------------------------------------------------------ state */

#define CH_MAXTAPS 63
#define MF_MAX     16
#define YH_LEN     32           /* matched-filter history for the interpolator */
#define AFC_BLOCK  64

struct rs41_rx {
    rs41_cb_t cb; void *user;
    float fs, sps;

    /* AFC: NCO at -w_off, lag-1 autocorrelation of the channel output */
    float w_off, w_max;
    float nre, nim, sre, sim; int ncnt;
    float rre, rim; int rcnt;

    /* channel low-pass (real taps), complex history duplicated */
    int   ntaps;
    float h[CH_MAXTAPS];
    float cr[2 * CH_MAXTAPS], ci[2 * CH_MAXTAPS]; int cpos;
    float pre, pim;

    /* matched filter (boxcar) on the discriminator */
    int   mfl, mfpos; float mfbuf[MF_MAX]; float mfsum;

    /* symbol timing */
    float yh[YH_LEN]; int yhpos;
    float tc, yprev, amp, dc;

    /* level */
    float lvl_acc; uint32_t lvl_n; float level_db;

    /* framing */
    uint64_t sr, hdr;
    int   collecting, pol, nbytes, nbit;
    uint8_t cur;
    float s_sum, s_sq; int s_n;
    uint8_t frame[RS41_FRAME_EXT];
    uint8_t valid1[RS_N], valid2[RS_N];

    /* per-sonde calibration cache */
    char     cal_serial[9];
    uint8_t  cal_seen[(CAL_FRAGS + 7) / 8];
    uint32_t tx_freq_khz;
    int8_t   burstkill;
    uint16_t killtimer_s, bursttimer_s, countdown_s;

    uint32_t nsamp, last_good;
    int      ever_good;
    rs41_stats_t st;
};

size_t rs41_rx_state_size(void) { return sizeof(struct rs41_rx); }

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 40; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* Kaiser low-pass, -6 dB at fc_hz, ~50 dB stopband from fc + trans/2. */
static void design_channel(rs41_rx_t *rx, double fc_hz, double trans_hz)
{
    const double atten = 50.0, beta = 0.5842 * pow(atten - 21.0, 0.4) + 0.07886 * (atten - 21.0);
    int n = (int)ceil((atten - 8.0) / (2.285 * 2.0 * M_PI * trans_hz / rx->fs)) | 1;
    if (n > CH_MAXTAPS) n = CH_MAXTAPS;
    const int mid = (n - 1) / 2;
    const double fc = fc_hz / rx->fs, i0b = bessel_i0(beta);
    double g = 0.0, h[CH_MAXTAPS];
    for (int k = 0; k < n; ++k) {
        int t = k - mid;
        double r = (double)t / mid;
        h[k] = (t == 0 ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t)) * bessel_i0(beta * sqrt(1.0 - r * r)) / i0b;
        g += h[k];
    }
    for (int k = 0; k < n; ++k) rx->h[k] = (float)(h[k] / g);
    rx->ntaps = n;
}

static void set_nco(rs41_rx_t *rx)
{
    rx->sre = cosf(-rx->w_off);
    rx->sim = sinf(-rx->w_off);
}

void rs41_rx_reset(rs41_rx_t *rx)
{
    rx->w_off = 0.0f; set_nco(rx);
    rx->nre = 1.0f; rx->nim = 0.0f; rx->ncnt = 0;
    rx->rre = rx->rim = 0.0f; rx->rcnt = 0;
    memset(rx->cr, 0, sizeof rx->cr); memset(rx->ci, 0, sizeof rx->ci); rx->cpos = 0;
    rx->pre = rx->pim = 0.0f;
    memset(rx->mfbuf, 0, sizeof rx->mfbuf); rx->mfpos = 0; rx->mfsum = 0.0f;
    memset(rx->yh, 0, sizeof rx->yh); rx->yhpos = 0;
    rx->tc = rx->sps; rx->yprev = 0.0f; rx->amp = 0.0f; rx->dc = 0.0f;
    rx->lvl_acc = 0.0f; rx->lvl_n = 0;
    rx->sr = 0; rx->collecting = 0;
    rx->ever_good = 0;
}

rs41_rx_t *rs41_rx_create(float fs_hz, rs41_cb_t cb, void *user)
{
    if (fs_hz < 4.0f * RS41_BAUD || fs_hz > 13.0f * RS41_BAUD) return NULL;
    rs41_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    gf_init();
    rx->cb = cb; rx->user = user;
    rx->fs = fs_hz;
    rx->sps = fs_hz / RS41_BAUD;
    rx->w_max = (float)(2.0 * M_PI * 8000.0 / fs_hz);
    /* +-2.4 kHz deviation + 4.8 kBd: Carson +-4.8 kHz; -6 dB at 6 kHz leaves room
     * for the residual AFC error. */
    design_channel(rx, 6000.0, 3000.0);
    rx->mfl = (int)(rx->sps + 0.5f);
    if (rx->mfl > MF_MAX) rx->mfl = MF_MAX;
    for (int i = 0; i < 8; ++i)
        for (int b = 0; b < 8; ++b) rx->hdr = (rx->hdr << 1) | ((HDR_TX[i] >> b) & 1u);
    rx->burstkill = -1; rx->killtimer_s = 0xFFFF; rx->countdown_s = 0xFFFF;
    rs41_rx_reset(rx);
    return rx;
}

void rs41_rx_destroy(rs41_rx_t *rx) { free(rx); }

float rs41_rx_freq_offset_hz(const rs41_rx_t *rx)
{
    return rx->w_off * rx->fs * (float)(1.0 / (2.0 * M_PI));
}

int rs41_rx_locked(const rs41_rx_t *rx)
{
    return rx->ever_good && (rx->nsamp - rx->last_good) < (uint32_t)(3.0f * rx->fs);
}

void rs41_rx_get_stats(const rs41_rx_t *rx, rs41_stats_t *st) { *st = rx->st; st->samples = rx->nsamp; }

/* ------------------------------------------------------------------ frame decode */

static inline uint16_t u16le(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static inline int32_t  i32le(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24); }

static int popcount8(uint8_t b) { int n = 0; while (b) { n += b & 1; b >>= 1; } return n; }

/* 0x0F -> 320 bytes, 0xF0 -> 518 (majority of the nibbles, as rs41mod frametype) */
static int frame_len(uint8_t ft)
{
    return popcount8(ft & 0x0F) - popcount8(ft >> 4) >= 0 ? RS41_FRAME_STD : RS41_FRAME_EXT;
}

/* WGS84 ECEF -> geodetic (Bowring, one step; mm-level at balloon heights) */
static void ecef_to_llh(double x, double y, double z, double *lat, double *lon, double *alt)
{
    const double a = 6378137.0, b = 6356752.31424518;
    const double e2 = (a * a - b * b) / (a * a), ep2 = (a * a - b * b) / (b * b);
    double p = sqrt(x * x + y * y);
    double th = atan2(z * a, p * b);
    double st = sin(th), ct = cos(th);
    double phi = atan2(z + ep2 * b * st * st * st, p - e2 * a * ct * ct * ct);
    double sp = sin(phi);
    double N = a / sqrt(1.0 - e2 * sp * sp);
    *alt = p / cos(phi) - N;
    *lat = phi * (180.0 / M_PI);
    *lon = atan2(y, x) * (180.0 / M_PI);
}

static void parse_status(rs41_rx_t *rx, rs41_frame_t *f, const uint8_t *d, int len)
{
    if (len < 40) return;
    f->frame = u16le(d);
    for (int i = 0; i < 8; ++i) {
        uint8_t c = d[2 + i];
        f->serial[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
    f->serial[8] = 0;
    f->have_status = 1;
    f->batt_v = d[10] / 10.0f;

    if (memcmp(rx->cal_serial, f->serial, 9) != 0) {        /* new sonde: forget */
        memcpy(rx->cal_serial, f->serial, 9);
        memset(rx->cal_seen, 0, sizeof rx->cal_seen);
        rx->tx_freq_khz = 0; rx->burstkill = -1;
        rx->killtimer_s = 0xFFFF; rx->bursttimer_s = 0; rx->countdown_s = 0xFFFF;
    }
    uint8_t fr = d[23];
    const uint8_t *c = d + 24;                               /* 16-byte fragment */
    f->calib_frag = fr;
    if (fr < CAL_FRAGS) rx->cal_seen[fr >> 3] |= (uint8_t)(1u << (fr & 7));
    switch (fr) {
    case 0x00:   /* TX frequency: 400 MHz + 40 kHz * c[3] + 10 kHz * (c[2] >> 6) */
        rx->tx_freq_khz = 400000u + 40u * c[3] + (10u * (c[2] & 0xC0u)) / 64u;
        break;
    case 0x02:   /* burst kill flag; kill timer (s) */
        rx->burstkill = (int8_t)(c[11] != 0);   /* frame 0x05E */
        rx->killtimer_s = u16le(c + 7);
        break;
    case 0x31:   /* burst timer (s) */
        rx->bursttimer_s = u16le(c + 6);
        break;
    case 0x32:   /* countdown (s), 0xFFFF inactive */
        rx->countdown_s = u16le(c + 0);
        break;
    default: break;
    }
}

static void parse_gpspos(rs41_frame_t *f, const uint8_t *d, int len)
{
    if (len < 21) return;
    double X = i32le(d) / 100.0, Y = i32le(d + 4) / 100.0, Z = i32le(d + 8) / 100.0;
    double vx = (int16_t)u16le(d + 12) / 100.0, vy = (int16_t)u16le(d + 14) / 100.0, vz = (int16_t)u16le(d + 16) / 100.0;
    double lat, lon, alt;
    ecef_to_llh(X, Y, Z, &lat, &lon, &alt);
    f->sats = d[18];
    if (alt < -1000.0 || alt > 80000.0) return;              /* no fix (ECEF 0,0,0) */
    double ph = lat * (M_PI / 180.0), la = lon * (M_PI / 180.0);
    double sp = sin(ph), cp = cos(ph), sl = sin(la), cl = cos(la);
    double vn = -vx * sp * cl - vy * sp * sl + vz * cp;
    double ve = -vx * sl + vy * cl;
    double vu =  vx * cp * cl + vy * cp * sl + vz * sp;
    double hd = atan2(ve, vn) * (180.0 / M_PI);
    if (hd < 0.0) hd += 360.0;
    f->lat = lat; f->lon = lon; f->alt_m = (float)alt;
    f->vel_h = (float)sqrt(vn * vn + ve * ve);
    f->heading = (float)hd;
    f->climb = (float)vu;
    f->have_pos = 1;
}

static void parse_gpsinfo(rs41_frame_t *f, const uint8_t *d, int len)
{
    if (len < 6) return;
    f->gps_week = u16le(d);
    f->gps_tow_ms = (uint32_t)i32le(d + 2);
    if (f->gps_tow_ms >= 604800000u) return;
    int32_t s = (int32_t)(f->gps_tow_ms / 1000u) - 18;      /* GPS - UTC leap seconds (2017-) */
    s %= 86400; if (s < 0) s += 86400;
    f->utc_h = (uint8_t)(s / 3600); f->utc_m = (uint8_t)(s / 60 % 60); f->utc_s = (uint8_t)(s % 60);
    f->have_time = 1;
}

/* RS-decode both codewords for a frame length; on success write the corrections
 * back. cw[0..23] parity, cw[24+i] = frame[56 + 2i (+1)], 0 past len. */
static int try_rs(rs41_rx_t *rx, int len, int8_t err[2])
{
    uint8_t *fr = rx->frame;
    uint8_t cw[2][RS_N];
    for (int c = 0; c < 2; ++c) {
        uint8_t *valid = c ? rx->valid2 : rx->valid1;
        for (int i = 0; i < RS_R; ++i) { cw[c][i] = fr[POS_PARITY + c * RS_R + i]; valid[i] = 1; }
        for (int i = 0; i < RS_K; ++i) {
            int p = POS_FTYPE + 2 * i + c;
            cw[c][RS_R + i] = p < len ? fr[p] : 0;
            valid[RS_R + i] = p < len;
        }
        err[c] = (int8_t)rs41_rs_decode(cw[c], valid);
    }
    if (err[0] < 0 || err[1] < 0) return 0;
    if (frame_len(cw[0][RS_R]) != len) return 0;              /* corrected type byte disagrees */
    for (int c = 0; c < 2; ++c) {
        for (int i = 0; i < RS_R; ++i) fr[POS_PARITY + c * RS_R + i] = cw[c][i];
        for (int i = 0; i < RS_K; ++i) { int p = POS_FTYPE + 2 * i + c; if (p < len) fr[p] = cw[c][RS_R + i]; }
    }
    return 1;
}

static void decode_frame(rs41_rx_t *rx)
{
    uint8_t *fr = rx->frame;
    rs41_frame_t f;
    memset(&f, 0, sizeof f);
    f.inverted = (uint8_t)rx->pol;
    f.freq_offset_hz = rs41_rx_freq_offset_hz(rx);
    f.level_dbfs = rx->level_db;
    if (rx->s_n > 1) {
        float m = rx->s_sum / rx->s_n, v = rx->s_sq / rx->s_n - m * m;
        f.snr_db = 10.0f * log10f((m * m + 1e-20f) / (v > 1e-20f ? v : 1e-20f));
    }

    /* the type byte says 320 or 518; if RS fails that way, try the other (a
     * corrupted type byte is then corrected by RS) */
    int len = frame_len(fr[POS_FTYPE]);
    int8_t e2[2];
    if (try_rs(rx, len, f.rs_errors)) f.rs_ok = 1;
    else if (try_rs(rx, len == RS41_FRAME_STD ? RS41_FRAME_EXT : RS41_FRAME_STD, e2)) {
        f.rs_ok = 1; f.rs_errors[0] = e2[0]; f.rs_errors[1] = e2[1];
        len = len == RS41_FRAME_STD ? RS41_FRAME_EXT : RS41_FRAME_STD;
    }
    if (f.rs_ok) rx->st.rs_corrected += (uint32_t)(f.rs_errors[0] + f.rs_errors[1]);
    f.len = (uint16_t)len;

    /* sub-blocks */
    int pos = POS_BLOCKS;
    while (pos + 4 <= len) {
        uint8_t id = fr[pos], bl = fr[pos + 1];
        if (pos + 2 + bl + 2 > len) break;
        const uint8_t *d = fr + pos + 2;
        int ok = rs41_crc16(d, bl) == u16le(d + bl);
        uint16_t bit;
        switch (id) {
        case 0x79: bit = RS41_BLK_STATUS; break;
        case 0x7A: bit = RS41_BLK_PTU; break;
        case 0x7C: bit = RS41_BLK_GPSINFO; break;
        case 0x7D: bit = RS41_BLK_GPSRAW; break;
        case 0x7B: bit = RS41_BLK_GPSPOS; break;
        case 0x76: bit = RS41_BLK_ZERO; break;
        case 0x7E: bit = RS41_BLK_AUX; break;
        case 0x80: bit = RS41_BLK_CRYPT; break;
        default:   bit = RS41_BLK_OTHER; break;
        }
        if (!ok) { f.crc_bad |= bit; pos += 2 + bl + 2; continue; }
        f.crc_ok |= bit;
        if (id == 0x79) parse_status(rx, &f, d, bl);
        else if (id == 0x7B) parse_gpspos(&f, d, bl);
        else if (id == 0x7C) parse_gpsinfo(&f, d, bl);
        pos += 2 + bl + 2;
    }

    if (f.have_status && !strcmp(rx->cal_serial, f.serial)) {
        f.tx_freq_khz = rx->tx_freq_khz;
        f.burstkill = rx->burstkill;
        f.killtimer_s = rx->killtimer_s;
        f.bursttimer_s = rx->bursttimer_s;
        f.countdown_s = rx->countdown_s;
        int n = 0;
        for (int i = 0; i < CAL_FRAGS; ++i) n += (rx->cal_seen[i >> 3] >> (i & 7)) & 1;
        f.calib_have = (uint8_t)n;
    } else {
        f.burstkill = -1; f.killtimer_s = 0xFFFF; f.countdown_s = 0xFFFF;
    }

    int good = f.rs_ok || (f.crc_ok && !f.crc_bad);
    if (good) { rx->st.frames_ok++; rx->last_good = rx->nsamp; rx->ever_good = 1; }
    else rx->st.frames_bad++;
    if ((good || f.crc_ok) && rx->cb) rx->cb(&f, rx->user);
}

/* ------------------------------------------------------------------ bits */

static inline int popcount64(uint64_t v)
{
    int n = 0;
    while (v) { v &= v - 1; n++; }
    return n;
}

static void on_symbol(rs41_rx_t *rx, float y)
{
    int raw = y > 0.0f;
    if (!rx->collecting) {
        rx->sr = (rx->sr << 1) | (uint64_t)raw;
        int d = popcount64(rx->sr ^ rx->hdr);
        if (d > HDR_MAXERR && d < 64 - HDR_MAXERR) return;
        rx->pol = d >= 64 - HDR_MAXERR;
        rx->collecting = 1;
        for (int i = 0; i < 8; ++i) rx->frame[i] = HDR_TX[i] ^ rs41_whitening[i];
        rx->nbytes = 8; rx->nbit = 0; rx->cur = 0;
        rx->s_sum = rx->s_sq = 0.0f; rx->s_n = 0;
        rx->st.syncs++;
        return;
    }
    float a = fabsf(y);
    rx->s_sum += a; rx->s_sq += a * a; rx->s_n++;
    rx->cur |= (uint8_t)((raw ^ rx->pol) << rx->nbit);
    if (++rx->nbit < 8) return;
    rx->frame[rx->nbytes] = rx->cur ^ rs41_whitening[rx->nbytes & 63];
    rx->nbit = 0; rx->cur = 0;
    /* always collect 518 bytes (0.86 s < the 1 s frame period): the length is
     * settled by RS in decode_frame() */
    if (++rx->nbytes < RS41_FRAME_EXT) return;
    decode_frame(rx);
    rx->collecting = 0;
    rx->sr = 0;
}

/* ------------------------------------------------------------------ samples */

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

/* value of the matched-filter output `d` samples before the newest */
static inline float yh_at(const rs41_rx_t *rx, float d)
{
    int k = (int)d;
    float fr = d - (float)k;
    float a = rx->yh[(rx->yhpos - k) & (YH_LEN - 1)];
    float b = rx->yh[(rx->yhpos - k - 1) & (YH_LEN - 1)];
    return a + fr * (b - a);
}

void rs41_rx_process(rs41_rx_t *rx, const int16_t *iq, size_t n)
{
    const float sc = 1.0f / 32768.0f;
    const int nt = rx->ntaps;
    for (size_t i = 0; i < n; ++i) {
        float xr = iq[2 * i] * sc, xi = iq[2 * i + 1] * sc;
        rx->nsamp++;
        rx->lvl_acc += xr * xr + xi * xi;
        if (++rx->lvl_n == 4096) {
            rx->level_db = 10.0f * log10f(rx->lvl_acc / 4096.0f + 1e-20f);
            rx->lvl_acc = 0.0f; rx->lvl_n = 0;
        }

        /* AFC mix */
        float mr = xr * rx->nre - xi * rx->nim;
        float mi = xr * rx->nim + xi * rx->nre;
        float t = rx->nre * rx->sre - rx->nim * rx->sim;
        rx->nim = rx->nre * rx->sim + rx->nim * rx->sre;
        rx->nre = t;

        /* channel filter */
        rx->cpos = rx->cpos == 0 ? nt - 1 : rx->cpos - 1;
        rx->cr[rx->cpos] = rx->cr[rx->cpos + nt] = mr;
        rx->ci[rx->cpos] = rx->ci[rx->cpos + nt] = mi;
        const float *wr = &rx->cr[rx->cpos], *wi = &rx->ci[rx->cpos];
        const int mid = nt >> 1;                              /* odd, symmetric taps */
        float zr = rx->h[mid] * wr[mid], zi = rx->h[mid] * wi[mid];
        for (int k = 0; k < mid; ++k) {
            zr += rx->h[k] * (wr[k] + wr[nt - 1 - k]);
            zi += rx->h[k] * (wi[k] + wi[nt - 1 - k]);
        }

        /* discriminator: z[n] conj(z[n-1]) */
        float pr = zr * rx->pre + zi * rx->pim;
        float pi = zi * rx->pre - zr * rx->pim;
        rx->pre = zr; rx->pim = zi;
        float d = fast_atan2f(pi, pr);

        /* AFC: angle of the summed lag-1 products = power-weighted mean frequency.
         * Fast while searching, slow once a header is found / frames decode. */
        rx->rre += pr; rx->rim += pi;
        if (++rx->rcnt == AFC_BLOCK) {
            float g = (rx->collecting || rs41_rx_locked(rx)) ? 0.02f : 0.25f;
            float e = fast_atan2f(rx->rim, rx->rre);
            rx->w_off += g * e;
            if (rx->w_off > rx->w_max) rx->w_off = rx->w_max;
            if (rx->w_off < -rx->w_max) rx->w_off = -rx->w_max;
            set_nco(rx);
            float gn = 1.5f - 0.5f * (rx->nre * rx->nre + rx->nim * rx->nim);   /* renormalise */
            rx->nre *= gn; rx->nim *= gn;
            rx->rre = rx->rim = 0.0f; rx->rcnt = 0;
        }

        /* matched filter: boxcar over one symbol */
        rx->mfsum += d - rx->mfbuf[rx->mfpos];
        rx->mfbuf[rx->mfpos] = d;
        if (++rx->mfpos == rx->mfl) {
            rx->mfpos = 0;
            float s = 0.0f;                                   /* drop rounding drift */
            for (int k = 0; k < rx->mfl; ++k) s += rx->mfbuf[k];
            rx->mfsum = s;
        }
        rx->yhpos = (rx->yhpos + 1) & (YH_LEN - 1);
        rx->yh[rx->yhpos] = rx->mfsum;

        /* Gardner timing: strobe when the countdown passes 0 */
        rx->tc -= 1.0f;
        if (rx->tc > 0.0f) continue;
        float fr = -rx->tc;                                   /* strobe fr samples ago */
        float yc = yh_at(rx, fr) - rx->dc;
        float ym = yh_at(rx, fr + 0.5f * rx->sps) - rx->dc;
        rx->amp += 0.02f * (fabsf(yc) - rx->amp);
        float e = ym * (rx->yprev - yc) / (rx->amp * rx->amp + 1e-9f);
        if (e > 1.0f) e = 1.0f;
        if (e < -1.0f) e = -1.0f;
        rx->tc += rx->sps + 0.04f * rx->sps * e;
        rx->dc += 0.002f * yc;                                /* residual DC (data are whitened) */
        rx->yprev = yc;
        on_symbol(rx, yc);
    }
}

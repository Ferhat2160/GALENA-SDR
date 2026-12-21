/* wspr_dec.c — see wspr_dec.h. Port of wsprd.c (WSJT-X), K1JT/K9AN, GPLv3. */
#include "wspr_dec.h"
#include "wspr_fano.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Big scratch goes to AXI SRAM on the target (NOLOAD: always written before use). */
#ifndef WSPR_RAM_SECTION
#if defined(__arm__)
#define WSPR_RAM_SECTION __attribute__((section(".axisram")))
#else
#define WSPR_RAM_SECTION
#endif
#endif

#define PI_F      3.14159265358979323846f
#define PI_D      3.14159265358979323846
#define DT        (1.0f / WSPR_FS)
#define DF        (WSPR_FS / 256.0f)        /* tone spacing 1.4648 Hz */
#define DF2       (DF / 2.0f)               /* spectrogram bin 0.732 Hz */
#define NFFT      512
#define NFFTS     (4 * (WSPR_NP / 512) - 1) /* 331 half-symbol steps */
#define SYMFAC    50
#define DELTA     60                        /* Fano threshold step */
#define DEC       8                         /* per-candidate baseband decimation */
#define NBB       (WSPR_NP / DEC)           /* 5344 samples at 46.875 Hz */
#define BB_SPS    (WSPR_NSPS / DEC)         /* 32 samples per symbol */
#define BB_TAPS   41                        /* baseband lowpass (odd, zero phase) */
#define LOGK      23.16f                    /* strip code steps: 0.375 dB of amplitude */
#define LOGU0     96                        /* strip code of the noise amplitude */
#define DC_CH     32                        /* downconvert chunk (outputs) */
#define DC_NIN    (DC_CH * DEC + BB_TAPS - DEC)

/* ---- static working memory ------------------------------------------------ */
/* The coarse-sync spectrogram strip and the per-candidate baseband are never
 * needed at the same time; neither are the FFT buffer and the downconverter's. */
WSPR_RAM_SECTION static union {
    uint8_t strip[NFFTS][WSPR_STRIP_BINS];  /* 21.2 KB */
    int16_t bb[NBB][2];                     /* 21.4 KB, sample = bb * s_bbscale */
} s_w;
WSPR_RAM_SECTION static union {
    float fft[NFFT][2];                     /* 4 KB, in place */
    float dc[2][DC_NIN];                    /* 2.8 KB */
} s_b;
static float s_fft_tw[NFFT / 2][2];     /* e^{-j 2 pi k / 512} */
static float s_win[NFFT / 2];           /* sin(pi i / 511), symmetric */
static float s_psavg[NFFT];
static float s_tw[BB_SPS][2];           /* e^{-j 2 pi m / 32} */
static float s_amp[256];                /* strip code -> amplitude */
static float s_bbh[BB_TAPS];
static float s_bbf0, s_bbscale;         /* centre frequency and scale of s_w.bb */
static float s_lpw_sum;                 /* subtraction LPF normalisation */
static float s_lpsum[360];              /* its partial sums (edge correction) */
static bool  s_init;
static wspr_dec_stats_t s_stats;

typedef struct { float freq, snr, drift, sync; int shift, if0; } cand_t;
static cand_t s_cand[WSPR_MAX_CAND];
static wspr_dec_result_t s_res[WSPR_MAX_RESULTS];

void wspr_dec_default_cfg(wspr_dec_cfg_t *c)
{
    c->npasses = 3;
    c->fmin = -110.0f;
    c->fmax = 110.0f;
    c->maxcycles = 500;
    c->max_cand = WSPR_MAX_CAND;
    c->subtract = true;
    c->quick = false;
    c->fano_budget = 4000000;
}

const wspr_dec_stats_t *wspr_dec_last_stats(void) { return &s_stats; }

static void dec_init(void)
{
    if (s_init) return;
    for (int k = 0; k < NFFT / 2; ++k) {
        s_fft_tw[k][0] = cosf(2.0f * PI_F * (float)k / NFFT);
        s_fft_tw[k][1] = -sinf(2.0f * PI_F * (float)k / NFFT);
        s_win[k] = sinf(0.006147931f * (float)k);
    }
    for (int m = 0; m < BB_SPS; ++m) {
        s_tw[m][0] = cosf(2.0f * PI_F * (float)m / BB_SPS);
        s_tw[m][1] = -sinf(2.0f * PI_F * (float)m / BB_SPS);
    }
    for (int u = 0; u < 256; ++u) s_amp[u] = u ? expf((float)(u - LOGU0) / LOGK) : 0.0f;
    /* Kaiser (beta 4.5) sinc, cutoff 23.5 Hz at 375 Hz: flat to ~10 Hz (tones
     * +-2.2 Hz, drift and search offsets +-3 Hz), >= 50 dB from 37 Hz, so
     * nothing aliases into +-10 Hz after decimation to 46.875 Hz. */
    double hs = 0, beta = 4.5, i0b = 0, t = 1;
    for (int k = 1; k < 30; ++k) { i0b += t; t *= (beta / 2 / k) * (beta / 2 / k); }
    for (int i = 0; i < BB_TAPS; ++i) {
        double m = i - (BB_TAPS - 1) / 2.0, fc = 23.5 / 375.0, r = 2.0 * i / (BB_TAPS - 1) - 1.0;
        double s = m == 0 ? 2 * fc : sin(2 * PI_D * fc * m) / (PI_D * m);
        double x = beta * sqrt(1.0 - r * r), i0x = 0, tt = 1;
        for (int k = 1; k < 30; ++k) { i0x += tt; tt *= (x / 2 / k) * (x / 2 / k); }
        s_bbh[i] = (float)(s * i0x / i0b);
        hs += s * i0x / i0b;
    }
    for (int i = 0; i < BB_TAPS; ++i) s_bbh[i] = (float)((double)s_bbh[i] / hs);
    s_lpw_sum = 0;
    for (int i = 0; i < 360; ++i) s_lpw_sum += sinf(PI_F * (float)i / 359.0f);
    s_lpsum[0] = 0;
    for (int i = 1; i < 360; ++i) s_lpsum[i] = s_lpsum[i - 1] + sinf(PI_F * (float)i / 359.0f) / s_lpw_sum;
    wspr_fano_init(0.45f);
    s_init = true;
}

/* round to nearest (lrintf is a library call on the target) */
static inline int rnd(float x) { return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

/* ---- 512-point in-place complex FFT (radix 2, forward, e^{-j}) ------------- */
static void fft512(float (*x)[2])
{
    for (unsigned i = 1, j = 0; i < NFFT; ++i) {          /* bit reversal */
        unsigned bit = NFFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j |= bit;
        if (i < j) {
            float t0 = x[i][0], t1 = x[i][1];
            x[i][0] = x[j][0]; x[i][1] = x[j][1];
            x[j][0] = t0; x[j][1] = t1;
        }
    }
    for (unsigned i = 0; i < NFFT; i += 4) {                /* stages 1-2: twiddles 1, -j */
        float *a = x[i], *b = x[i + 1], *c = x[i + 2], *e = x[i + 3];
        float s0r = a[0] + b[0], s0i = a[1] + b[1], d0r = a[0] - b[0], d0i = a[1] - b[1];
        float s1r = c[0] + e[0], s1i = c[1] + e[1], d1r = c[0] - e[0], d1i = c[1] - e[1];
        a[0] = s0r + s1r; a[1] = s0i + s1i;
        c[0] = s0r - s1r; c[1] = s0i - s1i;
        b[0] = d0r + d1i; b[1] = d0i - d1r;                 /* d0 + (-j) d1 */
        e[0] = d0r - d1i; e[1] = d0i + d1r;
    }
    for (unsigned len = 8, tstep = NFFT / 8; len <= NFFT; len <<= 1, tstep >>= 1) {
        unsigned half = len >> 1;
        for (unsigned i = 0; i < NFFT; i += len) {
            for (unsigned k = 0; k < half; ++k) {
                const float *w = s_fft_tw[k * tstep];
                float *a = x[i + k], *b = x[i + k + half];
                float br = b[0] * w[0] - b[1] * w[1], bi = b[0] * w[1] + b[1] * w[0];
                b[0] = a[0] - br; b[1] = a[1] - bi;
                a[0] += br; a[1] += bi;
            }
        }
    }
}

/* ---- sample access ---------------------------------------------------------- */
/* n floats from sample k0 (zero outside the capture) */
static void load(const wspr_iq_t *d, int k0, int n, float *xr, float *xi)
{
    for (int j = 0; j < n;) {
        int k = k0 + j;
        if (k < 0) { int z = -k < n - j ? -k : n - j; memset(xr + j, 0, sizeof(float) * (size_t)z); memset(xi + j, 0, sizeof(float) * (size_t)z); j += z; continue; }
        if (k >= WSPR_NP) { int z = n - j; memset(xr + j, 0, sizeof(float) * (size_t)z); memset(xi + j, 0, sizeof(float) * (size_t)z); break; }
        int b = k >> 8, e = ((b + 1) << 8) - k0;        /* end of this block, in j units */
        if (e > n) e = n;
        float s = d->scale[b];
        const int8_t *p = d->iq[k];
        for (; j < e; ++j, p += 2) { xr[j] = (float)p[0] * s; xi[j] = (float)p[1] * s; }
    }
}

/* Per-candidate baseband: bb[m] = lowpass(x * exp(-j 2 pi f0 t))[8 m], zero
 * phase, so bb[m] is at full-rate sample 8 m. A symbol then is 32 samples
 * instead of 256. Stored as int16 with a scale from the input block scales. */
static void downconvert(const wspr_iq_t *d, float f0)
{
    enum { H = (BB_TAPS - 1) / 2 };
    float *xr = s_b.dc[0], *xi = s_b.dc[1];
    float mx = 0, hsum = 0;
    for (int b = 0; b < WSPR_NBLK; ++b) if (d->scale[b] > mx) mx = d->scale[b];
    for (int t = 0; t < BB_TAPS; ++t) hsum += fabsf(s_bbh[t]);
    s_bbscale = mx * 128.0f * 1.4143f * hsum / 32767.0f;   /* |bb| bound -> int16 full scale */
    float inv = s_bbscale > 0 ? 1.0f / s_bbscale : 0.0f;
    const float w = -2.0f * PI_F * f0 * DT, cw = cosf(w), sw = sinf(w);
    const double dch = -2.0 * PI_D * (double)f0 * (DC_CH * DEC) / (double)WSPR_FS;  /* phase step per chunk */
    double ph = remainder(-2.0 * PI_D * (double)f0 * (-H) / (double)WSPR_FS, 2.0 * PI_D);  /* at sample k0 */
    for (int m0 = 0; m0 < NBB; m0 += DC_CH) {
        int k0 = m0 * DEC - H;
        load(d, k0, DC_NIN, xr, xi);
        float rr = cosf((float)ph), ri = sinf((float)ph);     /* |ph| <= pi */
        ph = remainder(ph + dch, 2.0 * PI_D);
        for (int j = 0; j < DC_NIN; ++j) {
            float a = xr[j] * rr - xi[j] * ri, b = xr[j] * ri + xi[j] * rr;
            xr[j] = a; xi[j] = b;
            float nr = rr * cw - ri * sw;
            ri = rr * sw + ri * cw;
            rr = nr;
        }
        for (int m = 0; m < DC_CH && m0 + m < NBB; ++m) {
            const float *pr = xr + m * DEC, *pi = xi + m * DEC;
            float ar = 0, ai = 0;
            for (int t = 0; t < BB_TAPS; ++t) { ar += s_bbh[t] * pr[t]; ai += s_bbh[t] * pi[t]; }
            s_w.bb[m0 + m][0] = (int16_t)rnd(ar * inv);
            s_w.bb[m0 + m][1] = (int16_t)rnd(ai * inv);
        }
    }
    s_bbf0 = f0;
}

static inline int floor_div8(int a) { return a >= 0 ? a / DEC : -((-a + DEC - 1) / DEC); }

/* Correlation of one symbol (starting at full-rate sample `lag`, a multiple of
 * 8) with the 4 tones fb + t*DF: sum over the symbol of x exp(-j 2 pi f t),
 * on the baseband, phase referenced to the first sample (scale: s_bbscale). */
static void tone_corr(int lag, float fb, float re[4], float im[4])
{
    int m0 = floor_div8(lag);
    float w = -2.0f * PI_F * (fb - s_bbf0) * DT * DEC;
    float cw = cosf(w), sw = sinf(w);
    float rr = 1.0f, ri = 0.0f;
    float a0r = 0, a0i = 0, a1r = 0, a1i = 0, a2r = 0, a2i = 0, a3r = 0, a3i = 0;
    for (int j = 0; j < BB_SPS; ++j) {
        int m = m0 + j;
        if (m >= 0 && m < NBB) {
            float xr = s_w.bb[m][0], xi = s_w.bb[m][1];
            float yr = xr * rr - xi * ri;
            float yi = xr * ri + xi * rr;
            const float *t1 = s_tw[j], *t2 = s_tw[(2 * j) & (BB_SPS - 1)], *t3 = s_tw[(3 * j) & (BB_SPS - 1)];
            a0r += yr;                      a0i += yi;
            a1r += yr * t1[0] - yi * t1[1]; a1i += yr * t1[1] + yi * t1[0];
            a2r += yr * t2[0] - yi * t2[1]; a2i += yr * t2[1] + yi * t2[0];
            a3r += yr * t3[0] - yi * t3[1]; a3i += yr * t3[1] + yi * t3[0];
        }
        float nr = rr * cw - ri * sw;
        ri = rr * sw + ri * cw;
        rr = nr;
    }
    re[0] = a0r; im[0] = a0i; re[1] = a1r; im[1] = a1i;
    re[2] = a2r; im[2] = a2i; re[3] = a3r; im[3] = a3i;
}

static inline float sym_freq(float f0, float drift, int i) { return f0 + (drift / 2.0f) * ((float)i - 81.0f) / 81.0f; }

/* ---- sync_and_demodulate() modes 0/1 (on the candidate baseband) ----------- */
static float sync_at(float f0, int lag, float drift)
{
    float ss = 0, totp = 0, re[4], im[4];
    for (int i = 0; i < WSPR_NSYM; ++i) {
        tone_corr(lag + i * 256, sym_freq(f0, drift, i) - 1.5f * DF, re, im);
        float p0 = sqrtf(re[0] * re[0] + im[0] * im[0]);
        float p1 = sqrtf(re[1] * re[1] + im[1] * im[1]);
        float p2 = sqrtf(re[2] * re[2] + im[2] * im[2]);
        float p3 = sqrtf(re[3] * re[3] + im[3] * im[3]);
        totp += p0 + p1 + p2 + p3;
        float cmet = (p1 + p3) - (p0 + p2);
        ss = wspr_sync_vec[i] ? ss + cmet : ss - cmet;
    }
    return totp > 0 ? ss / totp : 0.0f;
}

static void sync_search(float *f1, int ifmin, int ifmax, float fstep,
                        int *shift1, int lagmin, int lagmax, int lagstep, float drift, float *sync)
{
    float syncmax = -1e30f, fbest = *f1;
    int best_shift = *shift1;
    for (int ifreq = ifmin; ifreq <= ifmax; ++ifreq) {
        float f0 = *f1 + (float)ifreq * fstep;
        for (int lag = lagmin; lag <= lagmax; lag += lagstep) {
            float ss = sync_at(f0, lag, drift);
            if (ss > syncmax) { syncmax = ss; best_shift = lag; fbest = f0; }
        }
    }
    *sync = syncmax;
    *shift1 = best_shift;
    *f1 = fbest;
}

/* ---- noncoherent_sequence_detection() (on the candidate baseband) ----------
 * Symbols are correlated block by block (nblock <= 3), nothing stored. */
static void nc_detect(uint8_t *symbols, float f0, int lag, float drift, int nblock, int bitbybit)
{
    static float fsymb[WSPR_NSYM];
    int nseq = 1 << nblock;

    for (int i = 0; i < WSPR_NSYM; i += nblock) {
        float is[3][4], qs[3][4], cf[3], sf[3];
        int nb = i + nblock <= WSPR_NSYM ? nblock : WSPR_NSYM - i;
        for (int ib = 0; ib < nb; ++ib) {
            float fb = sym_freq(f0, drift, i + ib) - 1.5f * DF;
            tone_corr(lag + (i + ib) * 256, fb, is[ib], qs[ib]);
            /* phase advance over a symbol: the same for all 4 tones; the part
             * from s_bbf0 is already in the baseband samples */
            float ph = 2.0f * PI_F * (fb - s_bbf0) * DT * 256.0f;
            cf[ib] = cosf(ph); sf[ib] = sinf(ph);
        }
        float p[8];
        for (int j = 0; j < nseq; ++j) {
            float xi = 0, xq = 0, cm = 1, sm = 0;
            for (int ib = 0; ib < nb; ++ib) {
                int b = (j >> (nblock - 1 - ib)) & 1;
                int it = wspr_sync_vec[i + ib] + 2 * b;
                xi += is[ib][it] * cm + qs[ib][it] * sm;
                xq += qs[ib][it] * cm - is[ib][it] * sm;
                float cmp = cf[ib] * cm - sf[ib] * sm;
                float smp = sf[ib] * cm + cf[ib] * sm;
                cm = cmp; sm = smp;
            }
            p[j] = sqrtf(xi * xi + xq * xq);
        }
        for (int ib = 0; ib < nb; ++ib) {
            int imask = 1 << (nblock - 1 - ib);
            float xm1 = 0, xm0 = 0;
            for (int j = 0; j < nseq; ++j) {
                if (j & imask) { if (p[j] > xm1) xm1 = p[j]; }
                else           { if (p[j] > xm0) xm0 = p[j]; }
            }
            fsymb[i + ib] = xm1 - xm0;
            if (bitbybit) { float mx = xm1 > xm0 ? xm1 : xm0; fsymb[i + ib] = mx > 0 ? fsymb[i + ib] / mx : 0; }
        }
    }
    float fsum = 0, f2sum = 0;
    for (int i = 0; i < WSPR_NSYM; ++i) { fsum += fsymb[i] / 162.0f; f2sum += fsymb[i] * fsymb[i] / 162.0f; }
    float var = f2sum - fsum * fsum;
    float fac = var > 0 ? sqrtf(var) : 1.0f;
    for (int i = 0; i < WSPR_NSYM; ++i) {
        float v = (float)SYMFAC * fsymb[i] / fac;
        if (v > 127) v = 127;
        if (v < -128) v = -128;
        symbols[i] = (uint8_t)(int)(v + 128.0f);
    }
}

/* ---- subtract_signal2(): streaming coherent subtraction --------------------
 * s'(t) = s(t) - c(t) r(t), c = LPF[s conj(r)], r = reference WSPR signal,
 * LPF = 360-tap sine window as wsprd, computed with two recursive sliding
 * sums (sin(th j) = (e^{j th j} - e^{-j th j}) / 2j) instead of a direct FIR.
 * r is generated twice, by identical rotators 179 samples apart. */
static void requant(wspr_iq_t *d, int blk, float (*wb)[2])
{
    float mx = 0;
    for (int j = 0; j < 256; ++j) { float a = fabsf(wb[j][0]), q = fabsf(wb[j][1]); if (a > mx) mx = a; if (q > mx) mx = q; }
    float inv = mx > 0 ? 127.0f / mx : 0;
    for (int j = 0; j < 256; ++j) {
        d->iq[blk * 256 + j][0] = (int8_t)rnd(wb[j][0] * inv);
        d->iq[blk * 256 + j][1] = (int8_t)rnd(wb[j][1] * inv);
    }
    d->scale[blk] = mx / 127.0f;
}

typedef struct { float rr, ri, sr, si; } refgen_t;     /* reference rotator */

static inline void ref_next(refgen_t *g, int n, float f0, float drift0, const uint8_t *chan, float *r, float *i)
{
    if ((n & 255) == 0) {                                 /* new symbol: new step, renormalise */
        int s = n >> 8;
        float dphi = 2.0f * PI_F * DT * (sym_freq(f0, drift0, s) + ((float)chan[s] - 1.5f) * DF);
        g->sr = cosf(dphi); g->si = sinf(dphi);
        float k = 1.0f / sqrtf(g->rr * g->rr + g->ri * g->ri);
        g->rr *= k; g->ri *= k;
    }
    *r = g->rr; *i = g->ri;
    float nr = g->rr * g->sr - g->ri * g->si;
    g->ri = g->rr * g->si + g->ri * g->sr;
    g->rr = nr;
}

static void subtract_signal2(wspr_iq_t *d, float f0, int shift0, float drift0, const uint8_t *chan)
{
    enum { NFILT = 360, H = NFILT / 2, NSIG = WSPR_NSYM * 256, RING = NFILT + 1 };
    static float cre[RING], cim[RING];
    static float wb[256][2];
    const float th = PI_F / (NFILT - 1);
    const float ur = cosf(th), ui = sinf(th);                         /* e^{j th} */
    const float vr = cosf(th * NFILT), vi = sinf(th * NFILT);         /* e^{j th 360} */
    const float gain = 1.0f / (2.0f * s_lpw_sum);
    float Ar = 0, Ai = 0, Br = 0, Bi = 0;    /* sum_j e^{+-j th j} c[i - 180 + j] */
    refgen_t lead = { 1, 0, 1, 0 }, lag = { 1, 0, 1, 0 };
    int wblk = -1;

    /* n runs ahead of the output i = n - (H - 1): output i needs c[i-180 .. i+179] */
    for (int n = 0; n < NSIG + H; ++n) {
        float cr = 0, ci = 0;
        if (n < NSIG) {
            float rr, ri;
            ref_next(&lead, n, f0, drift0, chan, &rr, &ri);
            int k = shift0 + n;
            if (k >= 0 && k < WSPR_NP) {
                float s = d->scale[k >> 8], xr = d->iq[k][0] * s, xi = d->iq[k][1] * s;
                cr = xr * rr + xi * ri;
                ci = xi * rr - xr * ri;
            }
        }
        if (n < H) {   /* initial sums for output 0: c[n] has j = 180 + n */
            float a = th * (float)(H + n), ca = cosf(a), sa = sinf(a);
            Ar += ca * cr - sa * ci; Ai += ca * ci + sa * cr;
            Br += ca * cr + sa * ci; Bi += ca * ci - sa * cr;
        } else {
            /* from output i-1 to i = n - H + 1:
             * S(i) = e^{-+j th} (S(i-1) - c[i-181] + e^{+-j th 360} c[i+179]) */
            int old = n - NFILT;                                      /* i - 181 */
            float orr = old >= 0 ? cre[old % RING] : 0, oi = old >= 0 ? cim[old % RING] : 0;
            float tr = Ar - orr + (vr * cr - vi * ci), ti = Ai - oi + (vr * ci + vi * cr);
            Ar = tr * ur + ti * ui; Ai = ti * ur - tr * ui;
            tr = Br - orr + (vr * cr + vi * ci); ti = Bi - oi + (vr * ci - vi * cr);
            Br = tr * ur - ti * ui; Bi = ti * ur + tr * ui;
        }
        cre[n % RING] = cr; cim[n % RING] = ci;
        if (n < H - 1) continue;
        int i = n - (H - 1);
        if (i >= NSIG) break;
        float qr, qi;
        ref_next(&lag, i, f0, drift0, chan, &qr, &qi);
        float fr = (Ai - Bi) * gain, fi = (Br - Ar) * gain;          /* (A - B) / 2j / sum(w) */
        float norm = 1.0f;
        if (i < H) norm = s_lpsum[H + i];
        else if (i > NSIG - 1 - H) norm = s_lpsum[H + NSIG - 1 - i];
        int k = shift0 + i;
        if (k < 0 || k >= WSPR_NP) continue;
        int b = k >> 8;
        if (b != wblk) {                                 /* requantise the finished block */
            if (wblk >= 0) requant(d, wblk, wb);
            wblk = b;
            for (int j = 0; j < 256; ++j) { wb[j][0] = d->iq[b * 256 + j][0] * d->scale[b]; wb[j][1] = d->iq[b * 256 + j][1] * d->scale[b]; }
        }
        wb[k & 255][0] -= (fr * qr - fi * qi) / norm;
        wb[k & 255][1] -= (fr * qi + fi * qr) / norm;
    }
    if (wblk >= 0) requant(d, wblk, wb);
}

/* ---- spectrogram ----------------------------------------------------------- */
/* One sweep of 512-point FFTs over 2 symbols, stepped by half a symbol.
 * If strip_lo < 0: accumulate the average power spectrum (bin 256 = 0 Hz).
 * Else: store WSPR_STRIP_BINS bins from strip_lo as 8-bit log amplitude
 * (0.375 dB steps, noise amplitude namp -> LOGU0; s_amp[] decodes). */
static void fft_sweep(const wspr_iq_t *d, int strip_lo, float namp)
{
    float (*x)[2] = s_b.fft;
    float inv = namp > 0 ? 1.0f / namp : 0.0f;
    if (strip_lo < 0) memset(s_psavg, 0, sizeof s_psavg);
    /* the average spectrum uses every 2nd frame (50 % overlap is enough there) */
    for (int i = 0; i < NFFTS; i += strip_lo < 0 ? 2 : 1) {
        int k0 = i * 128;                                   /* always inside the capture */
        for (int j = 0; j < NFFT; ++j) {
            int k = k0 + j;
            float s = d->scale[k >> 8] * s_win[j < NFFT / 2 ? j : NFFT - 1 - j];
            x[j][0] = d->iq[k][0] * s;
            x[j][1] = d->iq[k][1] * s;
        }
        fft512(x);
        if (strip_lo < 0) {
            for (int j = 0; j < NFFT; ++j) {
                const float *o = x[(j + 256) & (NFFT - 1)];
                s_psavg[j] += o[0] * o[0] + o[1] * o[1];
            }
        } else {
            for (int j = 0; j < WSPR_STRIP_BINS; ++j) {
                const float *o = x[(strip_lo + j + 256) & (NFFT - 1)];
                float p = (o[0] * o[0] + o[1] * o[1]) * inv * inv;
                /* code = LOGU0 + LOGK * ln(amplitude) = LOGU0 + LOGK/2 * ln(p) */
                int u = p > 0 ? rnd((float)LOGU0 + 0.5f * LOGK * logf(p)) : 0;
                s_w.strip[i][j] = (uint8_t)(u < 1 ? 1 : u > 255 ? 255 : u);
            }
        }
    }
}

static float kth_smallest(float *a, int n, int k)      /* quickselect, reorders a */
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        float piv = a[(lo + hi) / 2];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) ++i;
            while (a[j] > piv) --j;
            if (i <= j) { float t = a[i]; a[i] = a[j]; a[j] = t; ++i; --j; }
        }
        if (k <= j) hi = j; else if (k >= i) lo = i; else break;
    }
    return a[k];
}

/* ---- main decode ----------------------------------------------------------- */
int wspr_decode_iq(wspr_iq_t *d, const wspr_dec_cfg_t *cfg, wspr_dec_cb cb, void *user)
{
    dec_init();
    memset(&s_stats, 0, sizeof s_stats);
    const float minsync1 = 0.10f;
    const int iifac = 8;
    const float minrms = 52.0f * (SYMFAC / 64.0f);
    int nres = 0, ndecodes_pass = 0;
    int npasses = cfg->npasses < 1 ? 1 : cfg->npasses > 3 ? 3 : cfg->npasses;
    int max_cand = cfg->max_cand < 1 ? 1 : cfg->max_cand > WSPR_MAX_CAND ? WSPR_MAX_CAND : cfg->max_cand;
    uint8_t symbols[WSPR_NSYM], chan[WSPR_NSYM], decdata[11];

    for (int ipass = 0; ipass < npasses; ++ipass) {
        if (ipass == 1 && ndecodes_pass == 0 && npasses > 2) ipass = 2;
        int nblocksize = 1, maxdrift = 4;
        float minsync2 = 0.12f;
        if (ipass == 2) { nblocksize = 4; maxdrift = 0; minsync2 = 0.10f; }
        ndecodes_pass = 0;

        /* average spectrum, smoothed over 7 bins, +-150 Hz */
        fft_sweep(d, -1, 0);
        float smspec[411], tmp[411];
        for (int i = 0; i < 411; ++i) {
            float s = 0;
            for (int j = -3; j <= 3; ++j) s += s_psavg[256 - 205 + i + j];
            smspec[i] = tmp[i] = s;
        }
        float noise_level = kth_smallest(tmp, 411, 122);  /* 30th percentile */
        if (noise_level <= 0) break;                       /* no data */
        const float min_snr = powf(10.0f, -8.0f / 10.0f), snr_scaling = 26.3f;
        for (int j = 0; j < 411; ++j) {
            smspec[j] = smspec[j] / noise_level - 1.0f;
            if (smspec[j] < min_snr) smspec[j] = 0.1f * min_snr;
        }

        /* local maxima within [fmin, fmax], strongest max_cand first */
        int npk = 0;
        for (int j = 1; j < 410; ++j) {
            if (!(smspec[j] > smspec[j - 1] && smspec[j] > smspec[j + 1])) continue;
            float f = (float)(j - 205) * DF2;
            if (f < cfg->fmin || f > cfg->fmax) continue;
            cand_t c = { .freq = f, .snr = 10.0f * log10f(smspec[j]) - snr_scaling };
            int pos = npk < max_cand ? npk : max_cand;     /* insertion sort, descending snr */
            while (pos > 0 && s_cand[pos - 1].snr < c.snr) { if (pos < max_cand) s_cand[pos] = s_cand[pos - 1]; --pos; }
            if (pos < max_cand) { s_cand[pos] = c; if (npk < max_cand) ++npk; }
        }
        s_stats.cand[ipass] = npk;

        /* coarse estimates of shift, freq, drift on spectrogram strips */
        float namp = sqrtf(noise_level / (7.0f * (float)((NFFTS + 1) / 2)));   /* per-bin noise amplitude */
        for (int j = 0; j < npk; ++j) s_cand[j].if0 = (int)(s_cand[j].freq / DF2 + 256.0f);
        bool done[WSPR_MAX_CAND] = { 0 };
        static int8_t doff[9][WSPR_NSYM];               /* drift offset in bins, floor as wsprd */
        for (int idrift = -maxdrift; idrift <= maxdrift; ++idrift)
            for (int k = 0; k < WSPR_NSYM; ++k)
                doff[idrift + 4][k] = (int8_t)floorf(((float)k - 81.0f) / 81.0f * (float)idrift / (2.0f * DF2));
        for (;;) {
            int lo_if0 = 1 << 30;
            for (int j = 0; j < npk; ++j) if (!done[j] && s_cand[j].if0 < lo_if0) lo_if0 = s_cand[j].if0;
            if (lo_if0 == 1 << 30) break;
            int lo = lo_if0 - 9;
            fft_sweep(d, lo, namp);
            for (int j = 0; j < npk; ++j) {
                cand_t *c = &s_cand[j];
                if (done[j] || c->if0 >= lo + WSPR_STRIP_BINS - 9) continue;
                done[j] = true;
                float smax = -1e30f;
                for (int ifr = c->if0 - 2; ifr <= c->if0 + 2; ++ifr)
                    for (int k0 = -10; k0 < 22; ++k0)
                        for (int idrift = -maxdrift; idrift <= maxdrift; ++idrift) {
                            float ss = 0, pw = 0;
                            for (int k = 0; k < WSPR_NSYM; ++k) {
                                int kindex = k0 + 2 * k;
                                if (kindex < 0 || kindex >= NFFTS) continue;
                                int ifd = ifr + doff[idrift + 4][k] - lo;
                                const uint8_t *row = s_w.strip[kindex];
                                float p0 = s_amp[row[ifd - 3]], p1 = s_amp[row[ifd - 1]];
                                float p2 = s_amp[row[ifd + 1]], p3 = s_amp[row[ifd + 3]];
                                ss += (2 * wspr_sync_vec[k] - 1) * ((p1 + p3) - (p0 + p2));
                                pw += p0 + p1 + p2 + p3;
                            }
                            float sync1 = pw > 0 ? ss / pw : 0;
                            if (sync1 > smax) {
                                smax = sync1;
                                c->shift = 128 * (k0 + 1);
                                c->drift = (float)idrift;
                                c->freq = (float)(ifr - 256) * DF2;
                                c->sync = sync1;
                            }
                        }
            }
        }

        /* refine freq, shift (and drift) using sync as the metric */
        for (int j = 0; j < npk; ++j) {
            float f1 = s_cand[j].freq, drift1 = s_cand[j].drift, sync1 = s_cand[j].sync;
            int shift1 = s_cand[j].shift;
            downconvert(d, f1);
            sync_search(&f1, 0, 0, 0.0f, &shift1, shift1 - 128, shift1 + 128, 64, drift1, &sync1);
            sync_search(&f1, -2, 2, 0.25f, &shift1, shift1, shift1, 1, drift1, &sync1);
            if (ipass < 2) {
                float fp = f1, fm = f1, syncp, syncm;
                int sp = shift1, sm = shift1;
                sync_search(&fp, 0, 0, 0.0f, &sp, shift1, shift1, 1, drift1 + 0.5f, &syncp);
                sync_search(&fm, 0, 0, 0.0f, &sm, shift1, shift1, 1, drift1 - 0.5f, &syncm);
                if (syncp > sync1) { drift1 += 0.5f; sync1 = syncp; }
                else if (syncm > sync1) { drift1 -= 0.5f; sync1 = syncm; }
            }
            if (sync1 > minsync1) {
                sync_search(&f1, 0, 0, 0.0f, &shift1, shift1 - 32, shift1 + 32, 16, drift1, &sync1);
                sync_search(&f1, -2, 2, 0.05f, &shift1, shift1, shift1, 1, drift1, &sync1);
                s_cand[j].freq = f1;
                s_cand[j].shift = shift1;
                s_cand[j].drift = drift1;
                s_cand[j].sync = sync1;
            }
        }

        /* de-duplicate, keep those above minsync2 */
        int nwat = 0;
        for (int j = 0; j < npk; ++j) {
            int k, idupe = 0;
            for (k = 0; k < nwat; ++k)
                if (fabsf(s_cand[j].freq - s_cand[k].freq) < 0.05f && abs(s_cand[j].shift - s_cand[k].shift) < 16) { idupe = 1; break; }
            if (idupe) { if (s_cand[j].sync > s_cand[k].sync) s_cand[k] = s_cand[j]; }
            else if (s_cand[j].sync > minsync2) s_cand[nwat++] = s_cand[j];
        }
        s_stats.fine[ipass] = nwat;

        /* demodulate and decode */
        for (int j = 0; j < nwat; ++j) {
            float f1 = s_cand[j].freq, drift1 = s_cand[j].drift;
            int shift1 = s_cand[j].shift, not_decoded = 1, blocksize = 1, ii = 0;
            unsigned metric = 0, cycles = 0, maxnp = 0;
            if (cfg->fano_budget && s_stats.fano_cycles >= cfg->fano_budget) { s_stats.budget_hit = true; break; }
            downconvert(d, f1);
            for (int ib = 1; ib <= nblocksize && not_decoded; ++ib) {
                int bitmetric = 0;
                if (ib < 4) { blocksize = ib; bitmetric = 0; }
                if (ib == 4) { blocksize = 1; bitmetric = 1; }
                for (int idt = 0; not_decoded && idt <= 128 / iifac; ++idt) {
                    unsigned maxcyc = cfg->maxcycles;
                    if (cfg->fano_budget) {
                        if (s_stats.fano_cycles >= cfg->fano_budget) { s_stats.budget_hit = true; break; }
                        uint64_t left = (cfg->fano_budget - s_stats.fano_cycles) / WSPR_NBITS;
                        if (left < maxcyc) maxcyc = left < 100 ? 100 : (unsigned)left;
                    }
                    ii = (idt + 1) / 2;
                    if (idt % 2 == 1) ii = -ii;
                    ii = iifac * ii;
                    nc_detect(symbols, f1, shift1 + ii, drift1, blocksize, bitmetric);
                    float sq = 0;
                    for (int i = 0; i < WSPR_NSYM; ++i) { float y = (float)symbols[i] - 128.0f; sq += y * y; }
                    if (sqrtf(sq / 162.0f) > minrms) {
                        wspr_deinterleave(symbols);
                        memset(decdata, 0, sizeof decdata);
                        not_decoded = wspr_fano(&metric, &cycles, &maxnp, decdata, symbols, WSPR_NBITS,
                                                DELTA, maxcyc) ? 1 : 0;
                        s_stats.fano_calls++;
                        s_stats.fano_cycles += cycles;
                    }
                    if (cfg->quick) break;
                }
            }
            if (not_decoded) continue;
            ndecodes_pass++;

            wspr_dec_result_t r;
            memset(&r, 0, sizeof r);
            memset(decdata + 7, 0, 4);
            r.type = wspr_unpack(decdata, r.text, r.call);
            if (!r.type) continue;                               /* wsprd "noprint" */
            wspr_data_to_symbols(decdata, chan);
            {   /* hard errors of the received symbols vs the re-encoded message */
                uint8_t cw[WSPR_NSYM];
                for (int i = 0; i < WSPR_NSYM; ++i) cw[i] = chan[i] >= 2;
                wspr_deinterleave(cw);
                r.nhard = 0;
                for (int i = 0; i < WSPR_NSYM; ++i) r.nhard += (symbols[i] > 127) != cw[i];
            }
            if (cfg->subtract) subtract_signal2(d, f1, shift1, drift1, chan);

            int dupe = 0;
            for (int i = 0; i < nres; ++i)
                if (!strcmp(r.call, s_res[i].call) && fabsf(f1 - s_res[i].freq_hz) < 4.0f) dupe = 1;
            if (dupe || nres >= WSPR_MAX_RESULTS) continue;
            r.freq_hz = f1;
            r.snr_db = s_cand[j].snr;
            r.dt_s = (float)shift1 * DT - 1.0f;
            r.drift_hz = drift1;
            r.sync = s_cand[j].sync;
            r.cycles = cycles;
            r.pass = ipass;
            s_res[nres++] = r;
        }
    }

    /* report in order of frequency */
    for (int a = 1; a < nres; ++a)
        for (int b = a; b > 0 && s_res[b].freq_hz < s_res[b - 1].freq_hz; --b) {
            wspr_dec_result_t t = s_res[b]; s_res[b] = s_res[b - 1]; s_res[b - 1] = t;
        }
    s_stats.decodes = nres;
    if (cb) for (int i = 0; i < nres; ++i) cb(&s_res[i], user);
    return nres;
}

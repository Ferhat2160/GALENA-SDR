/* ftx_bb.c — see ftx_bb.h. */
#include "ftx_bb.h"

#include <ft8/constants.h>
#include <fft/kiss_fft.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS_BB   4000            /* baseband sample rate */
#define QBLK    32              /* samples per quantisation block (one float scale) */
#define TOSR    2
#define FOSR    2
#define DSPS    32              /* samples per symbol in the parameter search */

typedef struct { float r, i; } cpx_t;

struct ftxbb {
    ftx_protocol_t proto;
    int   fs_in, D, sps, nfft, hop, nn, ntones;
    int   min_bin, max_bin, nv, K0;
    float T, fc, bt;
    /* mixer + FIR decimator */
    int    L, d;
    float *h;
    cpx_t *ring;                /* 2L, written twice for linear access */
    int    rpos;
    uint32_t nco, nco_inc;
    long   cnt;                 /* captured input samples */
    /* slot storage */
    int    nmax, nst;           /* capacity / stored samples */
    int8_t *iq;                 /* 2*nmax */
    float  *scale;              /* nmax/QBLK */
    cpx_t  pend[QBLK];
    /* STFT */
    kiss_fft_cfg fft;
    float *win;
    kiss_fft_cpx *fin, *fout;   /* views into scratch */
    int    rows_max, rows;
    ftx_waterfall_t wf;
    /* subtraction */
    cpx_t *scratch;             /* max(2*nfft, (nn+2)*DSPS + nn*ntones): FFT buffers / decimated signal +
                                   tone amplitudes / subtraction ring (4 half symbols) */
    uint32_t *pulse_inc;        /* 3*sps: GFSK phase increment per tone (2^32 = 1 cycle) */
    int    R;                   /* decimation for the parameter search: sps/DSPS */
    int    flat_lo, flat_hi;    /* within a symbol, samples where the GFSK frequency is flat (< 1e-4 tone) */
};

/* ---- fast sin/cos: 1024-entry table, linear interpolation, uint32 phase ---- */
#define LUT_BITS 10
static float s_sin[(1 << LUT_BITS) + 1];
static void lut_init(void)
{
    if (s_sin[1 << (LUT_BITS - 2)] != 0.0f) return;
    for (int i = 0; i <= (1 << LUT_BITS); ++i) s_sin[i] = (float)sin(2 * M_PI * i / (1 << LUT_BITS));
}
static inline float lut_sin(uint32_t ph)
{
    uint32_t i = ph >> (32 - LUT_BITS);
    float f = (float)(ph & ((1u << (32 - LUT_BITS)) - 1)) * (1.0f / (1u << (32 - LUT_BITS)));
    return s_sin[i] + f * (s_sin[i + 1] - s_sin[i]);
}
static inline float lut_cos(uint32_t ph) { return lut_sin(ph + 0x40000000u); }
static inline uint32_t cyc_u32(double cycles) { double f = cycles - floor(cycles); return (uint32_t)(int64_t)(f * 4294967296.0); }
/* single precision version for the per-candidate tables (phase error < 2^-24 cycle) */
static inline uint32_t cyc_u32f(float cycles) { float f = cycles - floorf(cycles); return (uint32_t)(f * 4294967296.0f); }

/* fast 10*log10(x) (x > 0), ~0.01 dB */
static inline float fast_db(float x)
{
    union { float f; uint32_t u; } v = { x };
    float e = (float)((int)((v.u >> 23) & 0xFF) - 127);
    v.u = (v.u & 0x007FFFFF) | 0x3F800000;               /* mantissa in [1,2) */
    float m = v.f;
    /* log2(m) on [1,2): minimax-ish cubic */
    float l2 = -1.7417939f + (2.8212026f + (-1.4699568f + (0.44717955f - 0.056570851f * m) * m) * m) * m;
    return 3.0102999566f * (e + l2);
}

/* ---- creation -------------------------------------------------------------- */
static float bessel_i0(float x)
{
    float s = 1, t = 1;
    for (int k = 1; k < 30; ++k) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; }
    return s;
}

ftxbb_t *ftxbb_create(ftx_protocol_t proto, int fs_in, float f_min, float f_max, float capture_s)
{
    if (fs_in % FS_BB || fs_in <= 0 || f_max - f_min > 2900.0f || f_min <= 0) return NULL;
    lut_init();
    ftxbb_t *b = calloc(1, sizeof *b);
    if (!b) return NULL;
    const bool ft4 = proto == FTX_PROTOCOL_FT4;
    b->proto = proto;
    b->fs_in = fs_in;
    b->D = fs_in / FS_BB;
    b->T = ft4 ? FT4_SYMBOL_PERIOD : FT8_SYMBOL_PERIOD;
    b->sps = (int)lroundf(b->T * FS_BB);             /* 640 / 192 */
    b->nfft = b->sps * FOSR;
    b->hop = b->sps / TOSR;
    b->nn = ft4 ? FT4_NN : FT8_NN;
    b->ntones = ft4 ? 4 : 8;
    b->bt = ft4 ? 1.0f : 2.0f;
    b->min_bin = (int)(f_min * b->T);                 /* as ft8_lib monitor */
    b->max_bin = (int)(f_max * b->T) + 1;
    b->nv = (b->max_bin - b->min_bin) * FOSR;
    b->K0 = b->min_bin * FOSR + b->nv / 2;            /* centre, in sub-bins */
    b->fc = b->K0 / (FOSR * b->T);

    /* decimating FIR: Kaiser-windowed sinc, cut-off 2 kHz (pass +-1.45 kHz, stop >= 2.55 kHz) */
    b->L = 12 * b->D + 1;
    b->d = (b->L - 1) / 2;
    b->h = malloc(sizeof(float) * b->L);
    b->ring = calloc(2 * b->L, sizeof(cpx_t));
    b->nco_inc = cyc_u32(-(double)b->fc / fs_in);

    b->nmax = ((int)(capture_s * FS_BB) / QBLK) * QBLK;
    b->iq = malloc(2 * (size_t)b->nmax);
    b->scale = malloc(sizeof(float) * (b->nmax / QBLK));

    b->fft = kiss_fft_alloc(b->nfft, 0, NULL, NULL);
    b->win = malloc(sizeof(float) * b->nfft);
    b->R = b->sps / DSPS;
    int nscr = 2 * b->nfft > (b->nn + 2) * DSPS + b->nn * b->ntones ? 2 * b->nfft : (b->nn + 2) * DSPS + b->nn * b->ntones;
    b->scratch = malloc(sizeof(cpx_t) * nscr);
    b->fin = (kiss_fft_cpx *)b->scratch;
    b->fout = b->fin + b->nfft;
    b->rows_max = b->nmax / b->hop;
    b->wf.max_blocks = (b->rows_max + TOSR - 1) / TOSR;
    b->wf.num_bins = b->max_bin - b->min_bin;
    b->wf.time_osr = TOSR;
    b->wf.freq_osr = FOSR;
    b->wf.block_stride = TOSR * FOSR * b->wf.num_bins;
    b->wf.protocol = proto;
    b->wf.mag = malloc((size_t)b->wf.max_blocks * b->wf.block_stride);
    b->pulse_inc = malloc(sizeof(uint32_t) * 3 * b->sps);
    if (!b->h || !b->ring || !b->iq || !b->scale || !b->fft || !b->win || !b->scratch || !b->wf.mag ||
        !b->pulse_inc || b->sps % DSPS) { ftxbb_destroy(b); return NULL; }

    const float beta = 6.0f, fcut = 2000.0f / fs_in;
    float hs = 0;
    for (int i = 0; i < b->L; ++i) {
        float t = (float)(i - b->d);
        float sinc = t == 0 ? 2 * fcut : sinf(2 * (float)M_PI * fcut * t) / ((float)M_PI * t);
        float r = t / b->d;
        b->h[i] = sinc * bessel_i0(beta * sqrtf(fmaxf(0.0f, 1 - r * r))) / bessel_i0(beta);
        hs += b->h[i];
    }
    for (int i = 0; i < b->L; ++i) b->h[i] /= hs;
    /* Hann over 2 symbols, 2/nfft scaling: same levels as ft8_lib's monitor */
    for (int m = 0; m < b->nfft; ++m) { float x = sinf((float)M_PI * m / b->nfft); b->win[m] = x * x * 2.0f / b->nfft; }
    /* GFSK frequency pulse (WSJT-X gfsk_pulse) */
    const float c = (float)M_PI * sqrtf(2.0f / logf(2.0f));
    for (int i = 0; i < 3 * b->sps; ++i) {
        float t = (float)i / b->sps - 1.5f;
        float p = 0.5f * (erff(c * b->bt * (t + 0.5f)) - erff(c * b->bt * (t - 0.5f)));
        b->pulse_inc[i] = (uint32_t)(int64_t)llround((double)p / b->sps * 4294967296.0);
    }
    /* flat part of a symbol: own pulse ~1, neighbours' pulses ~0 */
    b->flat_lo = b->sps; b->flat_hi = 0;
    for (int j = 0; j < b->sps; ++j) {
        float t = (float)j / b->sps - 0.5f;          /* relative to the symbol centre */
        float own = 0.5f * (erff(c * b->bt * (t + 0.5f)) - erff(c * b->bt * (t - 0.5f)));
        float nb1 = 0.5f * (erff(c * b->bt * (t + 1.5f)) - erff(c * b->bt * (t + 0.5f)));
        float nb2 = 0.5f * (erff(c * b->bt * (t - 0.5f)) - erff(c * b->bt * (t - 1.5f)));
        if (fabsf(own - 1.0f) < 1e-4f && fabsf(nb1) < 1e-4f / 7 && fabsf(nb2) < 1e-4f / 7) {
            if (j < b->flat_lo) b->flat_lo = j;
            b->flat_hi = j + 1;
        }
    }
    ftxbb_slot_start(b);
    return b;
}

void ftxbb_destroy(ftxbb_t *b)
{
    if (!b) return;
    free(b->h); free(b->ring); free(b->iq); free(b->scale); free(b->fft); free(b->win); free(b->scratch);
    free(b->wf.mag); free(b->pulse_inc); free(b);
}

size_t ftxbb_mem_bytes(const ftxbb_t *b)
{
    size_t fftmem = 0;
    kiss_fft_alloc(b->nfft, 0, NULL, &fftmem);
    return sizeof *b + sizeof(float) * b->L + sizeof(cpx_t) * 2 * b->L + 2 * (size_t)b->nmax + sizeof(float) * (b->nmax / QBLK)
         + fftmem + sizeof(float) * b->nfft
         + sizeof(cpx_t) * (2 * b->nfft > (b->nn + 2) * DSPS + b->nn * b->ntones ? 2 * b->nfft : (b->nn + 2) * DSPS + b->nn * b->ntones)
         + (size_t)b->wf.max_blocks * b->wf.block_stride + sizeof(uint32_t) * 3 * b->sps;
}

ftx_waterfall_t *ftxbb_waterfall(ftxbb_t *b) { return &b->wf; }

float ftxbb_cand_freq(const ftxbb_t *b, const ftx_candidate_t *c)
{
    return (b->min_bin + c->freq_offset + (float)c->freq_sub / FOSR) / b->T;
}
/* STFT row u ends at baseband sample (u+1)*hop; a symbol centred in row u0
 * starts at (u0+1)*hop - nfft/2 - sps/2 */
static int cand_s0(const ftxbb_t *b, const ftx_candidate_t *c)
{
    int u0 = c->time_offset * TOSR + c->time_sub;
    return (u0 + 1) * b->hop - b->nfft / 2 - b->sps / 2;
}
float ftxbb_cand_time(const ftxbb_t *b, const ftx_candidate_t *c) { return (float)cand_s0(b, c) / FS_BB; }

void ftxbb_slot_start(ftxbb_t *b)
{
    b->cnt = 0;
    b->nst = 0;
    b->rows = 0;
    b->wf.num_blocks = 0;
}

/* ---- storage --------------------------------------------------------------- */
static inline void load(const ftxbb_t *b, int n, float *re, float *im)
{
    float s = b->scale[(unsigned)n / QBLK];
    *re = b->iq[2 * n] * s;
    *im = b->iq[2 * n + 1] * s;
}

static void store_block(ftxbb_t *b, int n0, const cpx_t *z)
{
    float mx = 0;
    for (int i = 0; i < QBLK; ++i) { mx = fmaxf(mx, fabsf(z[i].r)); mx = fmaxf(mx, fabsf(z[i].i)); }
    float s = mx > 0 ? mx / 127.0f : 1.0f, inv = 1.0f / s;
    b->scale[n0 / QBLK] = s;
    int8_t *q = b->iq + 2 * n0;
    for (int i = 0; i < QBLK; ++i) {             /* round half up: |x| <= 127 */
        q[2 * i]     = (int8_t)((int)(z[i].r * inv + 128.5f) - 128);
        q[2 * i + 1] = (int8_t)((int)(z[i].i * inv + 128.5f) - 128);
    }
}

static void stft_row(ftxbb_t *b, int u)
{
    const int s = (u + 1) * b->hop - b->nfft;
    for (int m = 0; m < b->nfft; ++m) {
        int n = s + m;
        float re = 0, im = 0;
        if (n >= 0 && n < b->nst) load(b, n, &re, &im);
        b->fin[m].r = re * b->win[m];
        b->fin[m].i = im * b->win[m];
    }
    kiss_fft(b->fft, b->fin, b->fout);
    const int nb = b->wf.num_bins;
    uint8_t *row = b->wf.mag + (size_t)u * FOSR * nb;
    for (int v = 0; v < b->nv; ++v) {
        int k = FOSR * b->min_bin + v - b->K0;
        if (k < 0) k += b->nfft;
        float p = b->fout[k].r * b->fout[k].r + b->fout[k].i * b->fout[k].i;
        int x = (int)(2.0f * fast_db(1e-12f + p) + 240.0f);
        row[(v % FOSR) * nb + v / FOSR] = (uint8_t)(x < 0 ? 0 : (x > 255 ? 255 : x));
    }
}

void ftxbb_put(ftxbb_t *b, float x, bool capture)
{
    cpx_t m = { x * lut_cos(b->nco), x * lut_sin(b->nco) };
    b->nco += b->nco_inc;
    b->ring[b->rpos] = m;
    b->ring[b->rpos + b->L] = m;
    b->rpos = (b->rpos + 1) % b->L;
    if (!capture) return;
    long c = b->cnt++;
    if (c < b->d || (c - b->d) % b->D || b->nst >= b->nmax) return;
    /* output centred on input sample c - d; ring[rpos .. rpos+L-1] = oldest..newest */
    const cpx_t *r = b->ring + b->rpos;
    float yr = 0, yi = 0;
    for (int i = 0; i < b->L; ++i) { yr += b->h[i] * r[i].r; yi += b->h[i] * r[i].i; }
    b->pend[b->nst % QBLK] = (cpx_t){ yr, yi };
    b->nst++;
    if (b->nst % QBLK == 0) store_block(b, b->nst - QBLK, b->pend);
    /* hop is a multiple of QBLK: a finished row only needs stored blocks */
    if (b->nst % b->hop == 0 && b->rows < b->rows_max) {
        stft_row(b, b->rows++);
        b->wf.num_blocks = b->rows / TOSR;
    }
}

void ftxbb_rebuild_waterfall(ftxbb_t *b)
{
    for (int u = 0; u < b->rows; ++u) stft_row(b, u);
}

/* ---- subtraction --------------------------------------------------------------- */
/* Parameter search on a decimated copy: the signal region (one symbol margin
 * each side) mixed down by fm and boxcar-averaged over R samples -> DSPS
 * samples per symbol in b->scratch. Symbol k of a start offset `o` (decimated
 * samples from the buffer start) covers y[o + k*DSPS .. +DSPS). */
typedef struct { float ck_r[FT4_NN], ck_i[FT4_NN]; } corr_t;

static int decimate(ftxbb_t *b, int s_lo, double fm)
{
    const int R = b->R, nd = (b->nn + 2) * DSPS;
    /* mixer phasor exp(-j 2 pi fm n / FS), renormalised once per output */
    uint32_t ph0 = cyc_u32(-fm * s_lo / FS_BB), dph = cyc_u32(-fm / FS_BB);
    const float wr = lut_cos(dph), wi = lut_sin(dph);
    float pr = lut_cos(ph0), pi = lut_sin(ph0);
    cpx_t *y = b->scratch;
    int n = s_lo;
    for (int m = 0; m < nd; ++m) {
        float ar = 0, ai = 0;
        if (n >= 0 && n + R <= b->nst) {
            const int8_t *q = b->iq + 2 * n;
            const int end = n + R;
            while (n < end) {                        /* runs within one scale block */
                int run = QBLK - n % QBLK;
                if (run > end - n) run = end - n;
                const float s = b->scale[n / QBLK];
                float br = 0, bi = 0;
                for (int i = 0; i < run; ++i, q += 2) {
                    float zr = q[0], zi = q[1];
                    br += zr * pr - zi * pi;
                    bi += zr * pi + zi * pr;
                    float t = pr * wr - pi * wi; pi = pr * wi + pi * wr; pr = t;
                }
                ar += br * s; ai += bi * s;
                n += run;
            }
        } else {
            for (int i = 0; i < R; ++i, ++n) {
                if (n >= 0 && n < b->nst) {
                    float zr, zi;
                    load(b, n, &zr, &zi);
                    ar += zr * pr - zi * pi;
                    ai += zr * pi + zi * pr;
                }
                float t = pr * wr - pi * wi; pi = pr * wi + pi * wr; pr = t;
            }
        }
        float g = 1.5f - 0.5f * (pr * pr + pi * pi);     /* keep |p| = 1 */
        pr *= g; pi *= g;
        y[m].r = ar; y[m].i = ai;
    }
    return nd;
}

/* sum_k |c_k|^2 for start offset o; reference tones at (fr + tone*df) relative
 * to fm, continuous phase at fr across symbols */
static float dmetric(const ftxbb_t *b, int o, float fr, const uint8_t *tones, corr_t *cc)
{
    const float fsd = (float)DSPS / b->T, df = 1.0f / b->T;
    static float tab_r[8][DSPS], tab_i[8][DSPS];
    static float tab_fr = 1e30f; static const ftxbb_t *tab_b;
    if (fr != tab_fr || b != tab_b) {
        for (int t = 0; t < b->ntones; ++t)
            for (int j = 0; j < DSPS; ++j) {
                float a = 2.0f * (float)M_PI * (fr + t * df) * (j + 0.5f) / fsd;
                tab_r[t][j] = cosf(a); tab_i[t][j] = -sinf(a);
            }
        tab_fr = fr; tab_b = b;
    }
    const uint32_t adv_ph = cyc_u32f(fr * b->T);          /* reference phase advance per symbol */
    const cpx_t *y = b->scratch;
    const int nd = (b->nn + 2) * DSPS;
    float m = 0;
    for (int k = 0; k < b->nn; ++k) {
        int base = o + k * DSPS;
        float cr = 0, ci = 0;
        if (base >= 0 && base + DSPS <= nd) {
            const float *tr = tab_r[tones[k]], *ti = tab_i[tones[k]];
            for (int j = 0; j < DSPS; ++j) {
                cr += y[base + j].r * tr[j] - y[base + j].i * ti[j];
                ci += y[base + j].r * ti[j] + y[base + j].i * tr[j];
            }
        }
        if (cc) {                                    /* remove the reference's own phase advance */
            uint32_t ph = adv_ph * (uint32_t)k;
            float c = lut_cos(ph), sn = lut_sin(ph);
            cc->ck_r[k] = cr * c + ci * sn;
            cc->ck_i[k] = ci * c - cr * sn;
        }
        m += cr * cr + ci * ci;
    }
    return m;
}

/* frequency correction (Hz) from the phase progression of consecutive c_k */
static float freq_corr(const ftxbb_t *b, const corr_t *cc)
{
    float sr = 0, si = 0;
    for (int k = 0; k + 1 < b->nn; ++k) {
        sr += cc->ck_r[k + 1] * cc->ck_r[k] + cc->ck_i[k + 1] * cc->ck_i[k];
        si += cc->ck_i[k + 1] * cc->ck_r[k] - cc->ck_r[k + 1] * cc->ck_i[k];
    }
    return atan2f(si, sr) / (2.0f * (float)M_PI * b->T);
}

/* reference waveform generator (unit amplitude GFSK as WSJT-X gen_ft8wave /
 * gen_ft4wave), starting at phase 0 at the first symbol's start */
typedef struct {
    const ftxbb_t *b; const uint8_t *tones;
    uint32_t ph, inc0;
    int n, sym, j, r, ntot;
    uint32_t tp, tc, tn;        /* tones of symbols sym-1, sym, sym+1 */
} gen_t;

static void gen_init(gen_t *g, const ftxbb_t *b, const uint8_t *tones, double f)
{
    *g = (gen_t){ .b = b, .tones = tones, .ph = 0, .inc0 = cyc_u32(f / FS_BB), .n = 0, .sym = 0, .j = 0,
                  .r = (b->proto == FTX_PROTOCOL_FT4) ? b->sps : b->sps / 8, .ntot = b->nn * b->sps,
                  .tp = tones[0], .tc = tones[0], .tn = tones[b->nn > 1 ? 1 : 0] };
}

/* next n samples of the reference into out[] */
static void gen_block(gen_t *g, cpx_t *out, int n)
{
    const ftxbb_t *b = g->b;
    const int sps = b->sps;
    for (int i = 0; i < n;) {
        const int j = g->j, t = g->n;
        const uint32_t inc_flat = g->inc0 + g->tc * b->pulse_inc[sps + sps / 2];
        if (j >= b->flat_lo && j < b->flat_hi && t >= g->r && t < g->ntot - g->r) {
            /* flat frequency: rotate a phasor instead of table lookups */
            int len = b->flat_hi - j;
            if (len > n - i) len = n - i;
            if (t + len > g->ntot - g->r) len = g->ntot - g->r - t;
            float pr = lut_cos(g->ph), pi = lut_sin(g->ph);
            const float wr = lut_cos(inc_flat), wi = lut_sin(inc_flat);
            for (int q = 0; q < len; ++q) {
                out[i + q].r = pr; out[i + q].i = pi;
                float x = pr * wr - pi * wi; pi = pr * wi + pi * wr; pr = x;
            }
            g->ph += inc_flat * (uint32_t)len;
            g->n += len; g->j += len; i += len;
        } else {
            /* pulses of symbols sym-1, sym, sym+1 (dummy symbols repeat the end tones) */
            uint32_t inc = g->inc0 + g->tp * b->pulse_inc[j + 2 * sps] + g->tc * b->pulse_inc[j + sps] + g->tn * b->pulse_inc[j];
            float a = 1.0f;
            if (t < g->r) a = 0.5f * (1.0f - cosf((float)M_PI * t / g->r));
            else if (t >= g->ntot - g->r) a = 0.5f * (1.0f + cosf((float)M_PI * (t - g->ntot + g->r) / g->r));
            out[i].r = a * lut_cos(g->ph);
            out[i].i = a * lut_sin(g->ph);
            g->ph += inc;
            g->n++; g->j++; i++;
        }
        if (g->j == sps) {
            g->j = 0;
            g->sym++;
            g->tp = g->tc; g->tc = g->tn;
            g->tn = g->tones[g->sym + 1 < b->nn ? g->sym + 1 : b->nn - 1];
        }
    }
}

static void subtract_at(ftxbb_t *b, const uint8_t *tones, double f, int s0);

void ftxbb_subtract(ftxbb_t *b, const ftx_candidate_t *c, const uint8_t *tones, float *f_hz, float *t_s)
{
    const int sps = b->sps, R = b->R;
    const int s_init = cand_s0(b, c);
    const float df = 1.0f / b->T;
    const double f0 = ftxbb_cand_freq(b, c) - b->fc;          /* tone 0, baseband Hz */
    const double fm = f0 + 0.5 * (b->ntones - 1) * df;        /* mix the tone span to 0 Hz */
    const int s_lo = s_init - sps;
    decimate(b, s_lo, fm);

    /* --- time (decimated steps of R samples), then frequency, then refine */
    float fr = (float)(f0 - fm);
    const int o0 = DSPS, span = DSPS / 4;                      /* +- a quarter symbol */
    float best = -1; int ob = o0;
    for (int o = o0 - span; o <= o0 + span; ++o) {
        float m = dmetric(b, o, fr, tones, NULL);
        if (m > best) { best = m; ob = o; }
    }
    corr_t cc;
    dmetric(b, ob, fr, tones, &cc);
    fr += freq_corr(b, &cc);
    float mm[3];
    for (int q = -1; q <= 1; ++q) mm[q + 1] = dmetric(b, ob + q, fr, tones, NULL);
    if (mm[0] > mm[1] && mm[0] >= mm[2]) { ob -= 1; mm[2] = mm[1]; mm[1] = mm[0]; mm[0] = dmetric(b, ob - 1, fr, tones, NULL); }
    else if (mm[2] > mm[1]) { ob += 1; mm[0] = mm[1]; mm[1] = mm[2]; mm[2] = dmetric(b, ob + 1, fr, tones, NULL); }
    float den = mm[0] - 2 * mm[1] + mm[2], frac = den < 0 ? 0.5f * (mm[0] - mm[2]) / den : 0.0f;
    if (frac > 0.5f) frac = 0.5f;
    if (frac < -0.5f) frac = -0.5f;
    dmetric(b, ob, fr, tones, &cc);
    fr += freq_corr(b, &cc);
    /* decimated sample m averages [s_lo + m R, s_lo + (m+1) R): its centre is
     * s_lo + (m + 1/2) R, and the reference tables are centred the same way */
    const int s_best = s_lo + (int)lroundf((ob + frac) * R);
    const double f = fm + fr;
    if (f_hz) *f_hz = (float)(f + b->fc);
    if (t_s) *t_s = (float)s_best / FS_BB;

    subtract_at(b, tones, f, s_best);
}

/* Subtract the GFSK signal (tones, baseband frequency f of tone 0, symbol 0 at
 * sample s0): complex amplitude per half symbol (least squares), smoothed over
 * [1 2 3 2 1] half symbols and interpolated linearly between half-symbol
 * centres. One pass over the reference: half-symbol chunks are generated into
 * a 4-chunk ring (scratch) and subtracted 3 chunks later, once the smoothed
 * amplitudes around them are known. */
static void subtract_at(ftxbb_t *b, const uint8_t *tones, double f, int s0)
{
    const int C = b->sps / 2, nch = 2 * b->nn;
    const float invC = 1.0f / C;
    float ar[2 * FT4_NN], ai[2 * FT4_NN], wr[2 * FT4_NN];
    float amr[2 * FT4_NN], ami[2 * FT4_NN];
    cpx_t *ring = b->scratch;                    /* 4*C <= scratch size */
    static const float kern[5] = { 1, 2, 3, 2, 1 };
    gen_t g;
    gen_init(&g, b, tones, f);
    for (int j = 0; j < nch + 3; ++j) {
        if (j < nch) {                           /* generate chunk j, accumulate z * conj(ref) */
            cpx_t *rf = ring + (j % 4) * C;
            gen_block(&g, rf, C);
            float sr = 0, si = 0, sw = 0;
            for (int i = 0; i < C; ++i) {
                int n = s0 + j * C + i;
                if (n < 0 || n >= b->nst) continue;
                float zr, zi, rr = rf[i].r, ri = rf[i].i;
                load(b, n, &zr, &zi);
                sr += zr * rr + zi * ri;
                si += zi * rr - zr * ri;
                sw += rr * rr + ri * ri;
            }
            ar[j] = sr; ai[j] = si; wr[j] = sw;
        }
        /* smoothed amplitude of chunk j-2 (needs raw sums up to j) */
        int q = j - 2;
        if (q >= 0 && q < nch) {
            float nr = 0, ni = 0, dw = 0;
            for (int d = -2; d <= 2; ++d) {
                int jj = q + d;
                if (jj < 0 || jj >= nch) continue;
                nr += kern[d + 2] * ar[jj]; ni += kern[d + 2] * ai[jj]; dw += kern[d + 2] * wr[jj];
            }
            amr[q] = dw > 0 ? nr / dw : 0;
            ami[q] = dw > 0 ? ni / dw : 0;
        }
        /* subtract chunk j-3: amplitudes of j-4..j-2 are known */
        int cq = j - 3;
        if (cq < 0) continue;
        cpx_t *rf = ring + (cq % 4) * C;
        /* model a(i) * ref(i): a linear between half-symbol centres cq-1, cq, cq+1 */
        for (int h = 0; h < 2; ++h) {
            int ka = cq - 1 + h, kb = cq + h;
            if (ka < 0) ka = 0;
            if (kb > nch - 1) kb = nch - 1;
            float a_r = amr[ka], a_i = ami[ka];
            const float d_r = (amr[kb] - a_r) * invC, d_i = (ami[kb] - a_i) * invC;
            a_r += d_r * (h ? 0 : C / 2); a_i += d_i * (h ? 0 : C / 2);   /* w at i = h*C/2 */
            cpx_t *r = rf + h * (C / 2);
            for (int i = 0; i < C / 2; ++i, a_r += d_r, a_i += d_i) {
                float rr = r[i].r, ri = r[i].i;
                r[i].r = a_r * rr - a_i * ri;
                r[i].i = a_r * ri + a_i * rr;
            }
        }
        int n_a = s0 + cq * C, n_b = n_a + C;
        if (n_a < 0) n_a = 0;
        if (n_b > b->nst) n_b = b->nst;
        for (int blk = n_a / QBLK; n_a < n_b && blk <= (n_b - 1) / QBLK; ++blk) {
            cpx_t z[QBLK];
            const int8_t *q8 = b->iq + 2 * blk * QBLK;
            const float sc = b->scale[blk];
            for (int i = 0; i < QBLK; ++i) { z[i].r = q8[2 * i] * sc; z[i].i = q8[2 * i + 1] * sc; }
            int i0 = blk * QBLK < n_a ? n_a - blk * QBLK : 0, i1 = (blk + 1) * QBLK > n_b ? n_b - blk * QBLK : QBLK;
            const cpx_t *m = rf + (blk * QBLK - s0 - cq * C);
            for (int i = i0; i < i1; ++i) { z[i].r -= m[i].r; z[i].i -= m[i].i; }
            store_block(b, blk * QBLK, z);
        }
    }
}

/* ---- fine demodulation ------------------------------------------------------ */
static bool is_sync(const ftxbb_t *b, int k, int *tone)
{
    if (b->proto == FTX_PROTOCOL_FT4) {
        for (int m = 0; m < FT4_NUM_SYNC; ++m) {
            int k0 = 1 + m * FT4_SYNC_OFFSET;
            if (k >= k0 && k < k0 + FT4_LENGTH_SYNC) { *tone = kFT4_Costas_pattern[m][k - k0]; return true; }
        }
        return false;
    }
    for (int m = 0; m < FT8_NUM_SYNC; ++m) {
        int k0 = m * FT8_SYNC_OFFSET;
        if (k >= k0 && k < k0 + FT8_LENGTH_SYNC) { *tone = kFT8_Costas_pattern[k - k0]; return true; }
    }
    return false;
}

/* tab[t][j] = exp(-j 2 pi (fr + t df) (j + 1/2) / fsd) */
static void make_tab(const ftxbb_t *b, float fr, cpx_t tab[8][DSPS])
{
    const float fsd = (float)DSPS / b->T, df = 1.0f / b->T;
    for (int t = 0; t < b->ntones; ++t) {
        const uint32_t inc = cyc_u32f((fr + t * df) / fsd);
        uint32_t ph = (uint32_t)((int32_t)inc / 2);       /* half a sample (signed) */
        for (int j = 0; j < DSPS; ++j, ph += inc) { tab[t][j].r = lut_cos(ph); tab[t][j].i = -lut_sin(ph); }
    }
}

static inline cpx_t sym_corr(const cpx_t *y, const cpx_t *tab)
{
    float cr = 0, ci = 0;
    for (int j = 0; j < DSPS; ++j) {
        cr += y[j].r * tab[j].r - y[j].i * tab[j].i;
        ci += y[j].r * tab[j].i + y[j].i * tab[j].r;
    }
    return (cpx_t){ cr, ci };
}

/* non-coherent Costas power at start offset o (decimated samples) */
static float sync_power(const ftxbb_t *b, const cpx_t *y, int o, cpx_t tab[8][DSPS])
{
    const int nd = (b->nn + 2) * DSPS;
    float p = 0;
    for (int k = 0; k < b->nn; ++k) {
        int t;
        if (!is_sync(b, k, &t)) continue;
        int base = o + k * DSPS;
        if (base < 0 || base + DSPS > nd) continue;
        cpx_t c = sym_corr(y + base, tab[t]);
        p += c.r * c.r + c.i * c.i;
    }
    return p;
}

/* complex amplitudes of all tones of symbol k, reference phase advance removed */
static void tone_amps(const ftxbb_t *b, const cpx_t *y, int o, int k, uint32_t adv, cpx_t tab[8][DSPS], cpx_t *out)
{
    const int base = o + k * DSPS, nd = (b->nn + 2) * DSPS;
    const uint32_t ph = adv * (uint32_t)k;
    const float cr = lut_cos(ph), ci = -lut_sin(ph);
    for (int t = 0; t < b->ntones; ++t) {
        cpx_t v = { 0, 0 };
        if (base >= 0 && base + DSPS <= nd) v = sym_corr(y + base, tab[t]);
        out[t] = (cpx_t){ v.r * cr - v.i * ci, v.r * ci + v.i * cr };
    }
}

int ftxbb_demod(ftxbb_t *b, const ftx_candidate_t *c, int sets, float llr[3][174], float *f_hz, float *t_s, float *sync)
{
    const int sps = b->sps, R = b->R, nn = b->nn, nt = b->ntones;
    const float df = 1.0f / b->T;
    const int s_init = cand_s0(b, c);
    const double f0 = ftxbb_cand_freq(b, c) - b->fc;
    const double fm = f0 + 0.5 * (nt - 1) * df;
    const int s_lo = s_init - sps;
    if (s_init + nn * sps <= 0 || s_init >= b->nst) return 0;
    decimate(b, s_lo, fm);
    const cpx_t *y = b->scratch;
    cpx_t *cs = b->scratch + (nn + 2) * DSPS;                 /* [nn][nt] */
    static cpx_t tab[8][DSPS];

    /* --- sync on the Costas symbols: time +-1/2 symbol (step 2), then
     * frequency +-1/2 tone (step 1/8), then time +-1 */
    const float fr0 = (float)(f0 - fm);
    float best = -1, frb = fr0;
    int ob = DSPS;
    make_tab(b, fr0, tab);
    for (int o = DSPS - DSPS / 2; o <= DSPS + DSPS / 2; o += 2) {
        float p = sync_power(b, y, o, tab);
        if (p > best) { best = p; ob = o; }
    }
    for (int q = -4; q <= 4; ++q) {
        if (!q) continue;
        float fr = fr0 + q * df / 8;
        make_tab(b, fr, tab);
        float p = sync_power(b, y, ob, tab);
        if (p > best) { best = p; frb = fr; }
    }
    make_tab(b, frb, tab);
    for (int o = ob - 1, ob0 = ob; o <= ob0 + 1; o += 2) {
        float p = sync_power(b, y, o, tab);
        if (p > best) { best = p; ob = o; }
    }

    /* --- frequency fit from the phase slope across consecutive Costas symbols */
    {
        const uint32_t adv = cyc_u32f(frb * b->T);
        float sr = 0, si = 0;
        cpx_t prev = { 0, 0 };
        int kprev = -2;
        for (int k = 0; k < nn; ++k) {
            int t;
            if (!is_sync(b, k, &t)) continue;
            cpx_t a[8];
            tone_amps(b, y, ob, k, adv, tab, a);
            if (kprev == k - 1) { sr += a[t].r * prev.r + a[t].i * prev.i; si += a[t].i * prev.r - a[t].r * prev.i; }
            prev = a[t]; kprev = k;
        }
        float dfr = atan2f(si, sr) / (2.0f * (float)M_PI * b->T);
        if (fabsf(dfr) < df / 4) { frb += dfr; make_tab(b, frb, tab); }
    }
    const uint32_t adv = cyc_u32f(frb * b->T);
    for (int k = 0; k < nn; ++k) tone_amps(b, y, ob, k, adv, tab, cs + k * nt);

    if (f_hz) *f_hz = (float)(fm + frb + b->fc);
    if (t_s) *t_s = (float)(s_lo + ob * R) / FS_BB;
    if (sync) {
        int good = 0, tot = 0;
        for (int k = 0; k < nn; ++k) {
            int t;
            if (!is_sync(b, k, &t)) continue;
            int bt = 0; float bp = -1;
            for (int q = 0; q < nt; ++q) { float p = cs[k * nt + q].r * cs[k * nt + q].r + cs[k * nt + q].i * cs[k * nt + q].i; if (p > bp) { bp = p; bt = q; } }
            good += bt == t; ++tot;
        }
        *sync = tot ? (float)good / tot : 0;
    }

    /* --- bit metrics (WSJT-X ft8b): groups of nsym data symbols, all tone
     * combinations, |sum of complex amplitudes|, max-log per bit */
    const bool ft4 = b->proto == FTX_PROTOCOL_FT4;
    const int bps = ft4 ? 2 : 3, nblk = ft4 ? 3 : 2, blen = 29;
    const uint8_t *gray = ft4 ? kFT4_Gray_map : kFT8_Gray_map;
    for (int nsym = 1; nsym <= 3; ++nsym) {
        if (!(sets & (1 << (nsym - 1)))) continue;
        float *L = llr[nsym - 1];
        for (int blk = 0; blk < nblk; ++blk) {
            const int first = ft4 ? 5 + blk * 33 : 7 + blk * 36;     /* first data symbol of the block */
            for (int k = 0; k < blen; k += nsym) {
                const int ns = (k + nsym <= blen) ? nsym : blen - k;
                const int nb = bps * ns, ncomb = 1 << nb;
                /* tone amplitudes in Gray order for the ns symbols */
                cpx_t g[3][8];
                for (int q = 0; q < ns; ++q)
                    for (int v = 0; v < nt; ++v) g[q][v] = cs[(first + k + q) * nt + gray[v]];
                float p2[512];                       /* |sum|^2 per combination, first symbol = MSBs */
                for (int i = 0; i < ncomb; ++i) {
                    float ar = 0, ai = 0;
                    for (int q = 0; q < ns; ++q) {
                        const cpx_t *v = &g[q][(i >> (bps * (ns - 1 - q))) & (nt - 1)];
                        ar += v->r; ai += v->i;
                    }
                    p2[i] = ar * ar + ai * ai;
                }
                for (int ib = 0; ib < nb; ++ib) {
                    float m1 = 0, m0 = 0;
                    const int mask = 1 << (nb - 1 - ib);
                    for (int i = 0; i < ncomb; ++i) {
                        if (i & mask) { if (p2[i] > m1) m1 = p2[i]; }
                        else          { if (p2[i] > m0) m0 = p2[i]; }
                    }
                    L[(blk * blen + k) * bps + ib] = sqrtf(m1) - sqrtf(m0);
                }
            }
        }
    }
    return 3;
}

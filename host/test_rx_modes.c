/* test_rx_modes.c — host tests for the receive modes of dsp/rx_chain + dsp/rds.
 *
 * Synthetic, deterministic 160 kHz IQ exactly as the SAI delivers it (int16,
 * L slot = Q, R slot = I), run through the firmware DSP unmodified:
 *   - passband edges (-6 dB within 50 Hz of the request) for SSB/CW/AM/SAM/NFM
 *   - glitch-free bandwidth swap (rx_copy_mode, same mode)
 *   - NFM tone: level, SINAD
 *   - WFM mono, WFM stereo separation (L only / R only), pilot flag, RDS PS + RT
 *   - RDS bit layer on its own (sync, CRC, groups 0A/2A/2B)
 *   - SAM: lock at +-100 Hz, carrier offset estimate, selective fading vs AM
 *   - manual and automatic notch: > 30 dB on a steady tone, noise passes
 *   - S-meter in every mode
 */
#include "rx_chain.h"
#include "rds.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS     RX_FS_IN
#define FSO    RX_FS_OUT
#define BLOCK  2048

static int failures;
#define CHECK(cond, ...) do { int ok_ = (cond); printf("  %s ", ok_ ? "ok  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) failures++; } while (0)

/* ------------------------------------------------------------- utilities */

static uint64_t rng_s = 0x9E3779B97F4A7C15ull;
static void rng_seed(uint64_t s) { rng_s = s ? s : 1; }
static double urand(void)
{
    rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17;
    return ((rng_s >> 11) + 0.5) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

typedef struct { double re, im; } cd;
typedef cd (*gen_fn)(void *ctx, long n);      /* complex baseband relative to the dial */

/* Build SAI frames: baseband moved to +shift_hz in the IQ window, plus noise. */
static int16_t *make_iq(gen_fn g, void *ctx, long n, double shift_hz, double noise)
{
    int16_t *lr = malloc(sizeof(int16_t) * 2 * (size_t)n);
    double w = 2.0 * M_PI * shift_hz / FS;
    for (long k = 0; k < n; ++k) {
        cd b = g(ctx, k);
        double c = cos(w * k), s = sin(w * k);
        double I = b.re * c - b.im * s, Q = b.re * s + b.im * c;
        if (noise > 0) { I += noise * gauss(); Q += noise * gauss(); }
        double vi = I * 32767.0, vq = Q * 32767.0;
        if (vi > 32767) vi = 32767;
        if (vi < -32768) vi = -32768;
        if (vq > 32767) vq = 32767;
        if (vq < -32768) vq = -32768;
        lr[2 * k + 0] = (int16_t)lrint(vq);    /* L slot = Q */
        lr[2 * k + 1] = (int16_t)lrint(vi);    /* R slot = I */
    }
    return lr;
}

/* Run in DMA-sized blocks; R may be NULL (mono API). Returns output samples. */
static size_t run(rx_t *rx, const int16_t *lr, long n, float *L, float *R)
{
    size_t out = 0;
    for (long k = 0; k < n; k += BLOCK) {
        long m = n - k < BLOCK ? n - k : BLOCK;
        size_t got = R ? rx_process_stereo(rx, lr + 2 * k, (size_t)m, L + out, R + out, BLOCK)
                       : rx_process(rx, lr + 2 * k, (size_t)m, L + out, BLOCK);
        out += got;
    }
    return out;
}

/* Least-squares fit of a tone at f (plus DC) over x[0..n); amplitude and SINAD. */
static double tone_fit(const float *x, size_t n, double f, double *sinad_db)
{
    double sc = 0, ss = 0, s1 = 0, cc = 0, cs = 0, s2 = 0, c1 = 0, sn1 = 0;
    for (size_t k = 0; k < n; ++k) {
        double c = cos(2 * M_PI * f * k / FSO), s = sin(2 * M_PI * f * k / FSO);
        sc += x[k] * c; ss += x[k] * s; s1 += x[k];
        cc += c * c; cs += c * s; s2 += s * s; c1 += c; sn1 += s;
    }
    /* solve [cc cs c1; cs s2 sn1; c1 sn1 n] [a b d] = [sc ss s1] */
    double A[3][4] = { { cc, cs, c1, sc }, { cs, s2, sn1, ss }, { c1, sn1, (double)n, s1 } };
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j) {
            double r = A[j][i] / A[i][i];
            for (int k = i; k < 4; ++k) A[j][k] -= r * A[i][k];
        }
    double v[3];
    for (int i = 2; i >= 0; --i) {
        double t = A[i][3];
        for (int k = i + 1; k < 3; ++k) t -= A[i][k] * v[k];
        v[i] = t / A[i][i];
    }
    double res = 0;
    for (size_t k = 0; k < n; ++k) {
        double e = x[k] - (v[0] * cos(2 * M_PI * f * k / FSO) + v[1] * sin(2 * M_PI * f * k / FSO) + v[2]);
        res += e * e;
    }
    double amp = sqrt(v[0] * v[0] + v[1] * v[1]);
    if (sinad_db) *sinad_db = 10 * log10((amp * amp / 2) / (res / n + 1e-30));
    return amp;
}

static double rms(const float *x, size_t n)
{
    double p = 0;
    for (size_t k = 0; k < n; ++k) p += (double)x[k] * x[k];
    return sqrt(p / n);
}

/* ------------------------------------------------------------- generators */

typedef struct { int ntone; double f[4], a[4]; } tones_t;     /* complex tones at f[i] (Hz, +-) */
static cd gen_tones(void *c, long n)
{
    tones_t *t = c; cd y = { 0, 0 };
    for (int i = 0; i < t->ntone; ++i) {
        double ph = 2 * M_PI * t->f[i] * n / FS;
        y.re += t->a[i] * cos(ph); y.im += t->a[i] * sin(ph);
    }
    return y;
}

typedef struct { double amp, off_hz, fm, dev_hz, phi; } nfm_t;
static cd gen_nfm(void *c, long n)
{
    nfm_t *g = c;
    double t = (double)n / FS;
    double ph = 2 * M_PI * g->off_hz * t + g->dev_hz / g->fm * sin(2 * M_PI * g->fm * t);   /* exact FM */
    cd y = { g->amp * cos(ph), g->amp * sin(ph) };
    return y;
}

typedef struct {
    double amp, off_hz;           /* carrier amplitude / offset */
    double m, fm;                 /* tone modulation */
    int fading;                   /* selective fading: carrier dips, LSB rotates */
} am_t;
static cd gen_am(void *c, long n)
{
    am_t *g = c;
    double t = (double)n / FS;
    double wc = 2 * M_PI * g->off_hz * t, wm = 2 * M_PI * g->fm * t;
    double car = 1.0, lsb_rot = 0.0;
    if (g->fading) {
        car = 0.03 + 0.97 * (0.5 + 0.5 * cos(2 * M_PI * 0.7 * t));    /* carrier down to -30 dB */
        lsb_rot = 2 * M_PI * 0.3 * t;
    }
    double re = car + g->m / 2 * cos(wm) + g->m / 2 * cos(-wm + lsb_rot);
    double im = g->m / 2 * sin(wm) + g->m / 2 * sin(-wm + lsb_rot);
    cd y = { g->amp * (re * cos(wc) - im * sin(wc)), g->amp * (re * sin(wc) + im * cos(wc)) };
    return y;
}

/* WFM broadcast multiplex, phase integrated over 4 sub-samples (as a continuous
 * FM signal sampled by the ADC: the discriminator then sees the sinc droop). */
typedef struct {
    double amp, phi;
    double la, lf, ra, rf;        /* left / right tones */
    double pilot;                 /* 0.1 = 10 % */
    double rds_amp;
    const int8_t *sym; long nsym; /* differentially encoded RDS symbols (+-1) */
} wfm_t;
static double wfm_mpx(const wfm_t *g, double t)
{
    double th = 2 * M_PI * 19000.0 * t;
    double L = g->la * sin(2 * M_PI * g->lf * t), R = g->ra * sin(2 * M_PI * g->rf * t);
    double m = 0.9 * ((L + R) / 2 + (L - R) / 2 * sin(2 * th)) + g->pilot * sin(th);
    if (g->rds_amp > 0 && g->nsym) {
        double b = t * 1187.5;
        long k = (long)floor(b);
        double u = b - k;
        m += g->rds_amp * g->sym[k % g->nsym] * sin(2 * M_PI * u) * sin(3 * th + 0.6);
    }
    return m;
}
static cd gen_wfm(void *c, long n)
{
    wfm_t *g = c;
    for (int j = 0; j < 4; ++j) {
        double t = (n - 1 + (j + 0.5) / 4.0) / FS;
        g->phi += 2 * M_PI * 75000.0 * wfm_mpx(g, t) / (4.0 * FS);
    }
    g->phi = fmod(g->phi, 2 * M_PI);
    cd y = { g->amp * cos(g->phi), g->amp * sin(g->phi) };
    return y;
}

/* ------------------------------------------------------------- RDS encoder */

#define PS_TEXT "MALAHIT "
#define RT_TEXT "Malahit open firmware: RDS RadioText test"
#define RT_TEXT_B "Malahit 2B RadioText"
#define TEST_PI 0x3A5C
#define TEST_PTY 10

static int rds_cycle_bits(uint8_t *bits, int ab, int version_b_rt)
{
    int nb = 0;
    char rt[64]; memset(rt, ' ', sizeof rt);
    const char *txt = version_b_rt ? RT_TEXT_B : RT_TEXT;
    size_t rl = strlen(txt);
    memcpy(rt, txt, rl); rt[rl] = 0x0D;
    int cps = version_b_rt ? 2 : 4;
    int rt_groups = (int)(rl / cps) + 1;
    uint16_t g[4]; int off[4];
    for (int i = 0; i < 4 + rt_groups; ++i) {
        g[0] = TEST_PI; off[0] = 0;
        if (i < 4) {                                         /* 0A: PS segment i */
            g[1] = (uint16_t)((0u << 12) | (1u << 10) | (TEST_PTY << 5) | (1u << 3) | (unsigned)i);
            g[2] = 0xE0CD; off[2] = 2;
            g[3] = (uint16_t)(((uint8_t)PS_TEXT[2 * i] << 8) | (uint8_t)PS_TEXT[2 * i + 1]);
        } else if (!version_b_rt) {                          /* 2A: 4 chars */
            int s = i - 4;
            g[1] = (uint16_t)((2u << 12) | (1u << 10) | (TEST_PTY << 5) | ((unsigned)ab << 4) | (unsigned)s);
            g[2] = (uint16_t)(((uint8_t)rt[4 * s] << 8) | (uint8_t)rt[4 * s + 1]); off[2] = 2;
            g[3] = (uint16_t)(((uint8_t)rt[4 * s + 2] << 8) | (uint8_t)rt[4 * s + 3]);
        } else {                                             /* 2B: 2 chars, C' = PI */
            int s = i - 4;
            g[1] = (uint16_t)((2u << 12) | (1u << 11) | (1u << 10) | (TEST_PTY << 5) | ((unsigned)ab << 4) | (unsigned)s);
            g[2] = TEST_PI; off[2] = 3;
            g[3] = (uint16_t)(((uint8_t)rt[2 * s] << 8) | (uint8_t)rt[2 * s + 1]);
        }
        off[1] = 1; off[3] = 4;
        for (int b = 0; b < 4; ++b) {
            uint32_t w = rds_encode_block(g[b], off[b]);
            for (int k = 25; k >= 0; --k) bits[nb++] = (uint8_t)((w >> k) & 1u);
        }
    }
    return nb;
}

/* ------------------------------------------------------------- tests */

static void test_rds_bits(void)
{
    printf("RDS bit layer\n");
    static uint8_t bits[8192];
    static rds_t s;
    rds_init(&s);
    int nb = rds_cycle_bits(bits, 0, 0);
    for (int k = 0; k < 37; ++k) rds_push_bit(&s, (k * 7 + 3) % 5 == 0);  /* junk before */
    for (int rep = 0; rep < 2; ++rep)
        for (int k = 0; k < nb; ++k) {
            int b = bits[k];
            if (rep == 0 && k == 26 * 9 + 5) b ^= 1;                        /* one bit error */
            rds_push_bit(&s, b);
        }
    CHECK(rds_synced(&s), "block sync");
    CHECK(rds_pi(&s) == TEST_PI, "PI %04X", rds_pi(&s));
    CHECK(s.pty == TEST_PTY, "PTY %u", s.pty);
    CHECK(strcmp(rds_ps(&s), PS_TEXT) == 0, "PS '%s'", rds_ps(&s));
    CHECK(strcmp(rds_rt(&s), RT_TEXT) == 0, "RT 2A '%s'", rds_rt(&s));
    CHECK(s.blocks_bad == 1, "corrupted block detected (bad=%u ok=%u)", s.blocks_bad, s.blocks_ok);

    nb = rds_cycle_bits(bits, 1, 1);                                        /* 2B, A/B toggled */
    for (int rep = 0; rep < 2; ++rep) for (int k = 0; k < nb; ++k) rds_push_bit(&s, bits[k]);
    CHECK(strcmp(rds_rt(&s), RT_TEXT_B) == 0 && s.rt_ab == 1, "RT 2B after A/B toggle '%s'", rds_rt(&s));
}

/* gain (dB) at audio frequency f for a mode, via the S-meter or the audio */
static double response_db(rx_mode_t mode, float lo, float hi, double f)
{
    static rx_t rx;
    const double shift = 15000.0;
    const long n = FS / 5;                       /* 200 ms */
    rx_init(&rx);
    rx_set_shift(&rx, (float)shift);
    rx_set_mode(&rx, mode, lo, hi);
    tones_t t = { 0 };
    int lower = (mode == RX_MODE_LSB || mode == RX_MODE_SAML);
    int sam = (mode == RX_MODE_SAM || mode == RX_MODE_SAMU || mode == RX_MODE_SAML);
    int am_lo = (mode == RX_MODE_AM && f < 1000);   /* AM low edge = audio high-pass */
    if (sam || am_lo) {                            /* carrier + small sideband tone, audio */
        t.ntone = 2; t.f[0] = 0; t.a[0] = 0.4; t.f[1] = lower ? -f : f; t.a[1] = 0.04;
    } else {
        t.ntone = 1; t.f[0] = lower ? -f : f; t.a[0] = 0.1;
    }
    int16_t *lr = make_iq(gen_tones, &t, n, shift, 0);
    static float L[FS / 5 / 10 + 64];
    size_t got = run(&rx, lr, n / 2, L, NULL);
    (void)rx_take_level_db(&rx);
    size_t got2 = run(&rx, lr + n, n / 2, L + got, NULL);
    double lvl = rx_take_level_db(&rx);
    free(lr);
    if (sam || am_lo) {
        double a = tone_fit(L + got, got2, f, NULL);
        double ref = (mode == RX_MODE_SAMU || mode == RX_MODE_SAML) ? 0.08 : 0.04;
        return 20 * log10(a / ref + 1e-12);
    }
    return lvl + 20.0;
}

static void edge(const char *name, rx_mode_t mode, float lo, float hi, double e, int rising)
{
    double a = response_db(mode, lo, hi, e - 50), b = response_db(mode, lo, hi, e + 50);
    double at = response_db(mode, lo, hi, e);
    double inner = rising ? b : a, outer = rising ? a : b;
    CHECK(inner > -6.0 && outer < -6.0, "%-5s %4.0f..%4.0f %s edge %4.0f Hz: %6.2f dB at -50 Hz, %6.2f dB at the edge, %6.2f dB at +50 Hz",
          name, lo, hi, rising ? "low " : "high", e, a, at, b);
}

static void test_edges(void)
{
    printf("Passband edges (-6 dB within 50 Hz of the request)\n");
    edge("USB", RX_MODE_USB, 300, 2700, 300, 1);  edge("USB", RX_MODE_USB, 300, 2700, 2700, 0);
    edge("USB", RX_MODE_USB, 100, 3200, 3200, 0);
    edge("LSB", RX_MODE_LSB, 300, 2700, 300, 1);  edge("LSB", RX_MODE_LSB, 300, 2700, 2700, 0);
    edge("CW", RX_MODE_CW, 500, 900, 500, 1);     edge("CW", RX_MODE_CW, 500, 900, 900, 0);
    edge("AM", RX_MODE_AM, 200, 4000, 4000, 0);   edge("AM", RX_MODE_AM, 200, 4000, 200, 1);
    edge("AM", RX_MODE_AM, 100, 2500, 2500, 0);
    edge("AM", RX_MODE_AM, 0, 6000, 6000, 0);     /* broadcast preset: the widest AM filter */
    edge("SAM", RX_MODE_SAM, 0, 3000, 3000, 0);
    edge("SAMU", RX_MODE_SAMU, 300, 2800, 300, 1); edge("SAMU", RX_MODE_SAMU, 300, 2800, 2800, 0);
    edge("SAML", RX_MODE_SAML, 300, 2800, 2800, 0);
    edge("NFM", RX_MODE_NFM, 300, 6000, 6000, 0); edge("NFM", RX_MODE_NFM, 300, 4000, 4000, 0);
}

static void test_swap(void)
{
    printf("Bandwidth change without a gap (rx_design_mode + rx_apply_mode, same mode)\n");
    static rx_t rx;
    rx_init(&rx);
    rx_set_shift(&rx, 10000);
    rx_set_mode(&rx, RX_MODE_USB, 300, 2700);
    tones_t t = { 1, { 1000 }, { 0.1 } };
    const long n = FS / 2;
    int16_t *lr = make_iq(gen_tones, &t, n, 10000, 0);
    static float L[FS / 20 + 64];
    size_t a = run(&rx, lr, n / 2, L, NULL);
    rx_modecfg_t cfg;
    rx_design_mode(&cfg, RX_MODE_USB, 200, 1800);
    rx_apply_mode(&rx, &cfg);
    size_t b = run(&rx, lr + n, n / 2, L + a, NULL);
    double worst = 1;
    for (size_t k = a - 400; k + 16 <= a + 400; k += 16) {                 /* 1 ms windows */
        double pk = 0;
        for (int j = 0; j < 16; ++j) pk = fmax(pk, fabs(L[k + j]));
        worst = fmin(worst, pk / 0.1);
    }
    CHECK(worst > 0.9, "smallest 1 ms peak around the swap: %.3f of the tone", worst);
    (void)b;
    free(lr);
}

static void test_nfm(void)
{
    printf("NFM\n");
    static rx_t rx;
    rx_init(&rx);
    rx_set_shift(&rx, 20000);
    rx_set_mode(&rx, RX_MODE_NFM, 300, 6000);
    nfm_t g = { 0.1, 0, 1000, 3000, 0 };
    const long n = FS;
    rng_seed(11);
    int16_t *lr = make_iq(gen_nfm, &g, n, 20000, 0.002);
    static float L[FS / 10 + 64];
    size_t got = run(&rx, lr, n, L, NULL);
    double sinad, a = tone_fit(L + 4000, got - 4000, 1000, &sinad);
    double lvl = rx_take_level_db(&rx);
    CHECK(fabs(a - 0.3) < 0.03, "1 kHz at 3 kHz deviation -> %.3f (expect ~0.30)", a);
    CHECK(sinad > 30, "SINAD %.1f dB", sinad);
    CHECK(fabs(lvl + 20) < 1.0, "S-meter %.2f dBFS (carrier -20 dBFS)", lvl);
    free(lr);
}

static int8_t rds_syms[40000];
static long make_rds_syms(void)
{
    static uint8_t bits[8192];
    int nb = rds_cycle_bits(bits, 0, 0);
    long n = 0; int e = 0;
    for (int rep = 0; rep < 4 && n + nb < (long)sizeof rds_syms; ++rep)
        for (int k = 0; k < nb; ++k) { e ^= bits[k]; rds_syms[n++] = e ? 1 : -1; }
    return n;
}

static void test_wfm(void)
{
    printf("WFM\n");
    static rx_t rx;
    static float L[FS * 5 / 10 + 64], R[FS * 5 / 10 + 64];

    /* mono: no pilot */
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    rx_set_deemphasis(&rx, 0);
    wfm_t g = { .amp = 0.3, .la = 0.8, .lf = 1000, .ra = 0.8, .rf = 1000 };
    long n = FS;
    rng_seed(21);
    int16_t *lr = make_iq(gen_wfm, &g, n, 0, 0.003);
    size_t got = run(&rx, lr, n, L, NULL);
    double sinad, a = tone_fit(L + 4000, got - 4000, 1000, &sinad);
    double lvl = rx_take_level_db(&rx);
    CHECK(fabs(a - 0.72) < 0.02, "mono 1 kHz: %.3f (expect 0.72)", a);
    CHECK(sinad > 40, "mono SINAD %.1f dB", sinad);
    CHECK(!rx_stereo_pilot(&rx), "no pilot -> mono indicator");
    CHECK(fabs(lvl - 20 * log10(0.3)) < 0.5, "S-meter %.2f dBFS (carrier %.2f)", lvl, 20 * log10(0.3));
    free(lr);

    /* de-emphasis: 50 us at 3 kHz vs 1 kHz */
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    wfm_t g3 = { .amp = 0.3, .la = 0.4, .lf = 3000, .ra = 0.4, .rf = 3000 };
    lr = make_iq(gen_wfm, &g3, FS / 2, 0, 0.0);
    got = run(&rx, lr, FS / 2, L, NULL);
    double a3 = tone_fit(L + 2000, got - 2000, 3000, NULL) / 0.36;
    CHECK(fabs(20 * log10(a3) + 2.6) < 0.8, "50 us de-emphasis at 3 kHz: %.2f dB (analogue -2.7)", 20 * log10(a3));
    free(lr);

    /* stereo, left only, with RDS */
    long nsym = make_rds_syms();
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    rx_set_deemphasis(&rx, 0);
    wfm_t gs = { .amp = 0.3, .la = 0.8, .lf = 1000, .ra = 0.0, .rf = 1000, .pilot = 0.09,
                 .rds_amp = 0.04, .sym = rds_syms, .nsym = nsym };
    n = FS * 9 / 2;
    rng_seed(31);
    lr = make_iq(gen_wfm, &gs, n, 0, 0.003);
    got = run(&rx, lr, n, L, R);
    double al = tone_fit(L + 8000, got - 8000, 1000, &sinad);
    double ar = tone_fit(R + 8000, got - 8000, 1000, NULL);
    CHECK(rx_stereo_pilot(&rx), "pilot locked (WFM-ST) i=%.4f q=%.4f f=%.2f Hz", rx.pl_i, rx.pl_q, rx.pl_int * FS / (2 * M_PI));
    CHECK(fabs(al - 0.72) < 0.03, "left 1 kHz: %.3f (expect 0.72), SINAD %.1f dB", al, sinad);
    CHECK(20 * log10(al / ar) > 20, "separation L->R %.1f dB", 20 * log10(al / ar));
    const rds_t *rd = rx_rds(&rx);
    CHECK(rds_synced(rd), "RDS sync (blocks ok %u bad %u, groups %u, quality %.2f)",
          rd->blocks_ok, rd->blocks_bad, rd->groups, rd->quality);
    CHECK(rds_pi(rd) == TEST_PI, "RDS PI %04X", rds_pi(rd));
    CHECK(strcmp(rds_ps(rd), PS_TEXT) == 0, "RDS PS '%s'", rds_ps(rd));
    CHECK(strcmp(rds_rt(rd), RT_TEXT) == 0, "RDS RT '%s'", rds_rt(rd));
    /* mono API on the same stereo signal: (L+R)/2 */
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    rx_set_deemphasis(&rx, 0);
    got = run(&rx, lr, FS, L, NULL);
    a = tone_fit(L + 8000, got - 8000, 1000, NULL);
    CHECK(fabs(a - 0.36) < 0.02, "mono output of a left-only signal: %.3f (expect 0.36)", a);
    /* stereo disabled: L = R, indicator still on */
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    rx_set_stereo(&rx, 0);
    got = run(&rx, lr, FS / 2, L, R);
    double md = 0;
    for (size_t k = 0; k < got; ++k) md = fmax(md, fabs(L[k] - R[k]));
    CHECK(md == 0 && rx_stereo_pilot(&rx), "stereo off: L == R, WFM-ST indicator still on");
    free(lr);

    /* right only, 5 kHz */
    rx_init(&rx);
    rx_set_mode(&rx, RX_MODE_WFM, 0, 0);
    rx_set_deemphasis(&rx, 0);
    wfm_t gr = { .amp = 0.3, .la = 0.0, .lf = 5000, .ra = 0.8, .rf = 5000, .pilot = 0.09 };
    n = FS;
    lr = make_iq(gen_wfm, &gr, n, 0, 0.003);
    got = run(&rx, lr, n, L, R);
    al = tone_fit(L + 8000, got - 8000, 5000, NULL);
    ar = tone_fit(R + 8000, got - 8000, 5000, NULL);
    CHECK(20 * log10(ar / al) > 20, "separation R->L at 5 kHz %.1f dB (R %.3f)", 20 * log10(ar / al), ar);
    free(lr);
}

static double sam_run(rx_mode_t mode, double off, int fading, double *sinad, double *amp, int *locked, double *est)
{
    static rx_t rx;
    static float L[FS * 4 / 10 + 64];
    rx_init(&rx);
    rx_set_shift(&rx, 12000);
    rx_set_mode(&rx, mode, mode == RX_MODE_SAMU || mode == RX_MODE_SAML ? 200 : 0, 4000);
    am_t g = { 0.2, off, 0.8, 1000, fading };
    long n = fading ? FS * 4 : FS * 3 / 2;
    rng_seed(41);
    int16_t *lr = make_iq(gen_am, &g, n, 12000, 0.001);
    size_t got = run(&rx, lr, n, L, NULL);
    size_t skip = FSO / 2;
    *amp = tone_fit(L + skip, got - skip, 1000, sinad);
    if (locked) *locked = rx_sam_locked(&rx);
    if (est) *est = rx_sam_offset_hz(&rx);
    free(lr);
    return 0;
}

static void test_sam(void)
{
    printf("SAM\n");
    double s, a, est; int lk;
    const double offs[] = { -100, 0, 100 };
    for (int i = 0; i < 3; ++i) {
        sam_run(RX_MODE_SAM, offs[i], 0, &s, &a, &lk, &est);
        CHECK(lk && fabs(est - offs[i]) < 2 && s > 30 && fabs(a - 0.16) < 0.01,
              "SAM carrier %+4.0f Hz: locked %d, offset est %+7.2f Hz, 1 kHz %.3f (0.16), SINAD %.1f dB",
              offs[i], lk, est, a, s);
    }
    sam_run(RX_MODE_SAMU, 100, 0, &s, &a, &lk, &est);
    CHECK(lk && s > 30 && fabs(a - 0.16) < 0.01, "SAM-U carrier +100 Hz: 1 kHz %.3f, SINAD %.1f dB", a, s);
    sam_run(RX_MODE_SAML, -100, 0, &s, &a, &lk, &est);
    CHECK(lk && s > 30 && fabs(a - 0.16) < 0.01, "SAM-L carrier -100 Hz: 1 kHz %.3f, SINAD %.1f dB", a, s);

    double s_am, s_u;
    sam_run(RX_MODE_AM, 40, 1, &s_am, &a, NULL, NULL);
    sam_run(RX_MODE_SAMU, 40, 1, &s_u, &a, &lk, &est);
    CHECK(s_u > 25 && s_u > s_am + 10,
          "selective fading (carrier dips to -30 dB, LSB rotating): AM SINAD %.1f dB, SAM-U %.1f dB (offset est %+.1f)",
          s_am, s_u, est);
}

static void notch_run(int manual, int automatic, double tone_amp, double *tone_out, double *pow_out)
{
    static rx_t rx;
    static float L[FS * 3 / 10 + 64];
    rx_init(&rx);
    rx_set_shift(&rx, 10000);
    rx_set_mode(&rx, RX_MODE_USB, 200, 3000);
    rx_set_notch(&rx, manual, 1000, 100);
    rx_set_autonotch(&rx, automatic);
    const long n = FS * 3;
    tones_t t = { 1, { 1000 }, { tone_amp } };
    int16_t *lr = make_iq(gen_tones, &t, n, 10000, 0);
    /* speech-like noise: white IQ noise with a syllabic (2.5 Hz) envelope */
    rng_seed(51);
    for (long k = 0; k < n; ++k) {
        double env = 0.3 + 0.7 * fabs(sin(2 * M_PI * 2.5 * k / FS));
        lr[2 * k + 0] = (int16_t)lrint(lr[2 * k + 0] + 32767.0 * 0.1 * env * gauss());
        lr[2 * k + 1] = (int16_t)lrint(lr[2 * k + 1] + 32767.0 * 0.1 * env * gauss());
    }
    size_t got = run(&rx, lr, n, L, NULL);
    size_t skip = FSO;
    *tone_out = tone_fit(L + skip, got - skip, 1000, NULL);
    *pow_out = rms(L + skip, got - skip);
    free(lr);
}

static void test_notch(void)
{
    printf("Notch\n");
    double t0, p0, t1, p1, n0, q0, n1, q1;
    notch_run(0, 0, 0.05, &t0, &p0);
    notch_run(0, 0, 0.0, &n0, &q0);
    notch_run(1, 0, 0.05, &t1, &p1);
    notch_run(1, 0, 0.0, &n1, &q1);
    CHECK(20 * log10(t1 / t0) < -30, "manual notch 1000 Hz / 100 Hz wide: tone %.1f dB", 20 * log10(t1 / t0));
    CHECK(20 * log10(q1 / q0) > -1, "manual notch: noise %.2f dB", 20 * log10(q1 / q0));
    notch_run(0, 1, 0.05, &t1, &p1);
    notch_run(0, 1, 0.0, &n1, &q1);
    CHECK(20 * log10(t1 / t0) < -30, "auto notch: tone %.1f dB (tone %.1f dB over the noise)",
          20 * log10(t1 / t0), 20 * log10(t0 / sqrt(2) / q0));
    CHECK(20 * log10(q1 / q0) > -3, "auto notch: speech-like noise %.2f dB", 20 * log10(q1 / q0));
}

static void test_smeter(void)
{
    printf("S-meter (tone / carrier at -20 dBFS)\n");
    const rx_mode_t modes[] = { RX_MODE_USB, RX_MODE_LSB, RX_MODE_CW, RX_MODE_AM, RX_MODE_SAM,
                                RX_MODE_SAMU, RX_MODE_SAML, RX_MODE_NFM, RX_MODE_WFM };
    const char *names[] = { "USB", "LSB", "CW", "AM", "SAM", "SAMU", "SAML", "NFM", "WFM" };
    const double fa[] = { 1000, -1000, 700, 0, 0, 0, 0, 0, 0 };
    static rx_t rx;
    static float L[FS / 2 / 10 + 64];
    for (int i = 0; i < 9; ++i) {
        rx_init(&rx);
        rx_set_shift(&rx, modes[i] == RX_MODE_WFM ? 0 : 20000);
        rx_set_mode(&rx, modes[i], modes[i] == RX_MODE_CW ? 500 : 200, modes[i] == RX_MODE_CW ? 900 : 3000);
        tones_t t = { 1, { fa[i] }, { 0.1 } };
        int16_t *lr = make_iq(gen_tones, &t, FS / 2, modes[i] == RX_MODE_WFM ? 0 : 20000, 0);
        run(&rx, lr, FS / 4, L, NULL);
        (void)rx_take_level_db(&rx);
        size_t got = run(&rx, lr + FS / 2, FS / 4, L, NULL);
        double lvl = rx_take_level_db(&rx);
        int finite = 1;
        for (size_t k = 0; k < got; ++k) finite &= isfinite(L[k]);
        CHECK(fabs(lvl + 20) < 0.5 && finite, "%-4s %6.2f dBFS", names[i], lvl);
        free(lr);
    }
}

static void test_mode_switch(void)
{
    printf("Mode switching (all pairs, noise input)\n");
    static rx_t rx, staging;
    static float L[BLOCK], R[BLOCK];
    rx_init(&rx);
    rng_seed(61);
    tones_t t = { 1, { 700 }, { 0.05 } };
    int16_t *lr = make_iq(gen_tones, &t, BLOCK * 4, 0, 0.05);
    int bad = 0; size_t total = 0;
    for (int a = 0; a < RX_MODE_COUNT; ++a)
        for (int b = 0; b < RX_MODE_COUNT; ++b) {
            rx_set_mode(&staging, (rx_mode_t)a, 300, 2700);
            rx_copy_mode(&rx, &staging);
            total += rx_process_stereo(&rx, lr, BLOCK, L, R, BLOCK);
            rx_set_mode(&staging, (rx_mode_t)b, 100, 3500);
            rx_copy_mode(&rx, &staging);
            size_t got = rx_process_stereo(&rx, lr + 2 * BLOCK, BLOCK, L, R, BLOCK);
            total += got;
            for (size_t k = 0; k < got; ++k) bad += !isfinite(L[k]) || !isfinite(R[k]) || fabsf(L[k]) > 10;
        }
    CHECK(bad == 0, "%zu samples, all finite and bounded", total);
    free(lr);
}

static void bench(void)
{
    printf("Host timing (ns per 160 kHz input sample, -O2; relative cost only)\n");
    static rx_t rx;
    static float L[BLOCK], R[BLOCK];
    rng_seed(71);
    tones_t t = { 1, { 700 }, { 0.05 } };
    const long n = FS / 2;
    int16_t *lr = make_iq(gen_tones, &t, n, 0, 0.05);
    const char *names[] = { "USB", "LSB", "CW", "AM", "SAM", "SAMU", "SAML", "NFM", "WFM" };
    for (int m = 0; m < RX_MODE_COUNT; ++m) {
        for (int an = 0; an < 2; ++an) {
            if (an && m == RX_MODE_WFM) continue;
            rx_init(&rx);
            rx_set_mode(&rx, (rx_mode_t)m, 200, 3000);
            rx_set_autonotch(&rx, an);
            rx_set_notch(&rx, an, 1000, 100);
            clock_t c0 = clock();
            for (int rep = 0; rep < 4; ++rep)
                for (long k = 0; k + BLOCK <= n; k += BLOCK)
                    rx_process_stereo(&rx, lr + 2 * k, BLOCK, L, R, BLOCK);
            double ns = (double)(clock() - c0) / CLOCKS_PER_SEC * 1e9 / (4.0 * n);
            printf("  %-5s%s %6.1f ns\n", names[m], an ? " +notches" : "         ", ns);
        }
    }
    printf("  sizeof(rx_t) = %zu bytes, of which rds_t = %zu\n", sizeof(rx_t), sizeof(rds_t));
    free(lr);
}

int main(void)
{
    clock_t c0 = clock();
    test_rds_bits();
    test_edges();
    test_swap();
    test_nfm();
    test_wfm();
    test_sam();
    test_notch();
    test_smeter();
    test_mode_switch();
    bench();
    printf("test_rx_modes: %s (%d failures, %.1f s)\n", failures ? "FAIL" : "PASS", failures,
           (double)(clock() - c0) / CLOCKS_PER_SEC);
    return failures ? 1 : 0;
}

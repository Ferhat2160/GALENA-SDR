/* test_audio_proc.c — host tests for dsp/audio_proc + dsp/noise_blanker.
 * Deterministic synthetic signals (fixed-seed LCG). */
#include "audio_proc.h"
#include "noise_blanker.h"
#include "fft/kiss_fftr.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* The speech NR is compiled in here with a gain hook: the per-frame gains it
 * computes on (speech + noise) are logged and then applied to speech and noise
 * separately ("shadow filtering"), the usual way to measure an NR's SNR gain. */
#define GLOG_F 1024
static float g_glog[GLOG_F][AP_NR_BINS];
#define AP_NR_GAIN_HOOK(nr, k, g) ((nr)->frames < GLOG_F ? (void)(g_glog[(nr)->frames][k] = (g)) : (void)0)
#include "../dsp/ap_nr.c"

static int g_fail;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- deterministic noise ---- */
static uint64_t g_rng = 0x1234567887654321ull;
static double urand(void)
{
    g_rng = g_rng * 6364136223846793005ull + 1442695040888963407ull;
    return ((g_rng >> 11) + 0.5) / 9007199254740992.0;
}
static double gauss(void)
{
    return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand());
}

static double db(double p) { return 10.0 * log10(p + 1e-300); }

/* least-squares fit of a sinusoid at f (Hz, fs 16k) to y[0..n); returns signal and residual power */
static void fit_tone(const float *y, int n, double f, double *ps, double *pr)
{
    double cc = 0, ss = 0, cs = 0, yc = 0, ys = 0;
    for (int i = 0; i < n; ++i) {
        double c = cos(2 * M_PI * f * i / AP_FS), s = sin(2 * M_PI * f * i / AP_FS);
        cc += c * c; ss += s * s; cs += c * s; yc += y[i] * c; ys += y[i] * s;
    }
    double det = cc * ss - cs * cs;
    double a = (yc * ss - ys * cs) / det, b = (ys * cc - yc * cs) / det;
    double es = 0, er = 0;
    for (int i = 0; i < n; ++i) {
        double t = a * cos(2 * M_PI * f * i / AP_FS) + b * sin(2 * M_PI * f * i / AP_FS);
        es += t * t; er += (y[i] - t) * (y[i] - t);
    }
    *ps = es / n; *pr = er / n;
}

/* SNR of y against a known clean reference s (best scale), dB */
static double snr_vs_ref(const float *y, const float *s, int n)
{
    double ys = 0, ss = 0;
    for (int i = 0; i < n; ++i) { ys += (double)y[i] * s[i]; ss += (double)s[i] * s[i]; }
    double a = ys / ss, e = 0;
    for (int i = 0; i < n; ++i) { double d = y[i] - a * s[i]; e += d * d; }
    return db(a * a * ss / e);
}

/* simple test-side biquad low-pass (RBJ, Q 0.707) to band-limit noise */
typedef struct { double b0, b1, b2, a1, a2, z1, z2; } tbq;
static void tbq_lp(tbq *f, double fc)
{
    double w = 2 * M_PI * fc / AP_FS, al = sin(w) / (2 * 0.7071), c = cos(w), a0 = 1 + al;
    f->b0 = (1 - c) / 2 / a0; f->b1 = (1 - c) / a0; f->b2 = f->b0;
    f->a1 = -2 * c / a0; f->a2 = (1 - al) / a0; f->z1 = f->z2 = 0;
}
static double tbq_run(tbq *f, double x)
{
    double y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2; f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

/* speech-like: harmonic voice (f0 ~140 Hz with vibrato, formant-shaped), 4 Hz syllables */
static void make_speech(float *s, int n, double amp)
{
    double ph = 0;
    for (int i = 0; i < n; ++i) {
        double t = (double)i / AP_FS;
        double f0 = 140.0 + 12.0 * sin(2 * M_PI * 3.0 * t);
        ph += 2 * M_PI * f0 / AP_FS;
        double v = 0;
        for (int h = 1; h <= 18; ++h) {
            double fh = h * f0;
            double fm = 1.0 / (1.0 + pow((fh - 500.0) / 250.0, 2)) + 0.6 / (1.0 + pow((fh - 1500.0) / 300.0, 2));
            v += fm * cos(h * ph);
        }
        double syl = sin(2 * M_PI * 4.0 * t);
        double env = syl > 0 ? syl : 0;            /* half of the time silent */
        s[i] = (float)(amp * env * v / 3.0);
    }
}

/* ======================================================================= AGC */
static void test_agc(void)
{
    printf("AGC\n");
    const float lim_db = -6.0f, lim = powf(10.0f, lim_db / 20.0f);
    const double a_lo = 0.01, a_hi = 0.3;
    const int blk = 16;
    for (int mode = AP_AGC_FAST; mode <= AP_AGC_LONG; ++mode) {
        static ap_agc_t a;
        ap_agc_init(&a);
        ap_agc_set(&a, (ap_agc_mode_t)mode, lim_db, 60.0f, 0.0f);
        float at, hg, dc;
        ap_agc_mode_times((ap_agc_mode_t)mode, &at, &hg, &dc);
        const int t_up = 4 * AP_FS, t_dn = 6 * AP_FS;
        const int total = t_dn + (int)((hg + dc * 5.0f) * AP_FS / 1000.0f) + AP_FS;
        float buf[16];
        double ph = 0;
        float pk_settle = 0; int t_attack = -1; double t_recover = -1;
        const double g_lo_db = 20 * log10(lim / a_lo);
        float peak_after_up = 0;
        for (int i0 = 0; i0 < total; i0 += blk) {
            for (int j = 0; j < blk; ++j) {
                int i = i0 + j;
                double amp = (i >= t_up && i < t_dn) ? a_hi : a_lo;
                ph += 2 * M_PI * 1000.0 / AP_FS;
                buf[j] = (float)(amp * sin(ph));
            }
            ap_agc_process(&a, buf, blk);
            /* output time i corresponds to input i - LOOKAHEAD */
            for (int j = 0; j < blk; ++j) {
                int ti = i0 + j - AP_AGC_LOOKAHEAD;
                if (ti >= t_up && ti < t_up + AP_FS / 10) {
                    float m = fabsf(buf[j]);
                    if (m > peak_after_up) peak_after_up = m;
                    if (ti >= t_up + AP_FS / 50 && m > pk_settle) pk_settle = m;   /* 20..100 ms */
                }
            }
            if (t_attack < 0 && i0 >= t_up && ap_agc_gain_db(&a) < 20 * log10(lim / a_hi) + 3.0)
                t_attack = i0 + blk - t_up;
            if (t_recover < 0 && i0 >= t_dn && ap_agc_gain_db(&a) > g_lo_db - 3.0)
                t_recover = (double)(i0 + blk - t_dn) * 1000.0 / AP_FS;
        }
        double expect = fmax(hg, AP_AGC_LOOKAHEAD * 1000.0 / AP_FS) + dc * log(a_hi / (a_lo * pow(10.0, 3.0 / 20.0)));
        printf("  %-6s attack(gain -27 dB) %.1f ms, settled peak %.2f dB re LIM, overshoot %.2f dB (%u clamped), "
               "recovery %.0f ms (expect %.0f)\n",
               mode == AP_AGC_FAST ? "FAST" : mode == AP_AGC_MEDIUM ? "MEDIUM" : mode == AP_AGC_SLOW ? "SLOW" : "LONG",
               t_attack * 1000.0 / AP_FS, 20 * log10(pk_settle / lim), 20 * log10(a.over_max), (unsigned)a.clipped, t_recover, expect);
        CHECK(t_attack >= 0 && t_attack * 1000.0 / AP_FS <= 6.0, "attack too slow");
        CHECK(peak_after_up <= lim * 1.0001f, "output above LIM");
        CHECK(a.clipped < 10, "limiter cut %u samples by > 1 %%", (unsigned)a.clipped);
        CHECK(a.over_max < 1.06f, "pre-limiter overshoot %.2f dB (look-ahead too short)", 20 * log10(a.over_max));
        CHECK(fabs(20 * log10(pk_settle / lim)) < 0.5, "settled level not at LIM");
        CHECK(t_recover > 0 && fabs(t_recover - expect) < 0.1 * expect + 5.0, "recovery time off");
    }
    /* OFF = manual gain, exact */
    {
        static ap_agc_t a; ap_agc_init(&a);
        ap_agc_set(&a, AP_AGC_OFF, 0.0f, 60.0f, 20.0f);
        float x[512], ref[512];
        for (int i = 0; i < 512; ++i) x[i] = ref[i] = (float)(0.02 * sin(i * 0.1));
        ap_agc_process(&a, x, 512);
        double err = 0;
        for (int i = AP_AGC_LOOKAHEAD; i < 512; ++i) err = fmax(err, fabs(x[i] - 10.0f * ref[i - AP_AGC_LOOKAHEAD]));
        printf("  OFF    manual +20 dB: max err %.2g, indicator %.2f dB\n", err, ap_agc_gain_db(&a));
        CHECK(err < 1e-5, "manual gain wrong");
        CHECK(fabs(ap_agc_gain_db(&a) - 20.0) < 0.01, "manual gain indicator");
    }
    /* GAIN caps the gain on weak input */
    {
        static ap_agc_t a; ap_agc_init(&a);
        ap_agc_set(&a, AP_AGC_FAST, -6.0f, 40.0f, 0.0f);
        float x[1024];
        for (int r = 0; r < 16; ++r) {
            for (int i = 0; i < 1024; ++i) x[i] = (float)(1e-5 * sin(i * 0.3));
            ap_agc_process(&a, x, 1024);
        }
        printf("  GAIN   cap 40 dB on -100 dBFS input: indicator %.2f dB\n", ap_agc_gain_db(&a));
        CHECK(fabs(ap_agc_gain_db(&a) - 40.0) < 0.01, "max gain not respected");
    }
}

/* ======================================================================= NB */
static void test_nb(void)
{
    printf("Noise blanker (160 kHz IQ, in place)\n");
    enum { N = 160000 };
    static int16_t lr[2 * N], clean[2 * N], orig[2 * N];
    static float imp_r[N], imp_i[N];
    for (int pass = 0; pass < 2; ++pass) {     /* 0: sharp 3-sample pulses, 1: ringing pulses */
        g_rng = 42;
        memset(imp_r, 0, sizeof imp_r); memset(imp_i, 0, sizeof imp_i);
        for (int p = 500; p < N - 64; p += 1601) {      /* ~100 pulses/s */
            double ph = urand() * 2 * M_PI;
            if (pass == 0) {
                for (int k = 0; k < 3; ++k) { imp_r[p + k] += (float)(20000 * cos(ph)); imp_i[p + k] += (float)(20000 * sin(ph)); }
            } else {
                for (int k = -4; k < 24; ++k) {         /* decimation-filter-like ringing */
                    double t = k + 0.3;
                    double v = 20000 * sin(M_PI * t / 2.5) / (M_PI * t / 2.5) * exp(-fabs(t) / 8.0);
                    imp_r[p + k] += (float)(v * cos(ph)); imp_i[p + k] += (float)(v * sin(ph));
                }
            }
        }
        for (int i = 0; i < N; ++i) {
            double w = 2 * M_PI * 7000.0 * i / 160000.0;
            double I = 300 * cos(w) + 30 * gauss(), Q = 300 * sin(w) + 30 * gauss();   /* -40 dBFS signal */
            clean[2 * i] = (int16_t)lrint(Q); clean[2 * i + 1] = (int16_t)lrint(I);
            double vi = I + imp_r[i], vq = Q + imp_i[i];
            vi = fmin(fmax(vi, -32768), 32767);
            vq = fmin(fmax(vq, -32768), 32767);
            orig[2 * i] = (int16_t)lrint(vq); orig[2 * i + 1] = (int16_t)lrint(vi);
        }
        double e_before = 0;
        for (int i = 20000; i < N; ++i) {
            double dq = orig[2 * i] - clean[2 * i], di = orig[2 * i + 1] - clean[2 * i + 1];
            e_before += dq * dq + di * di;
        }
        for (int cfg = 1; cfg <= NB_NCONFIG; ++cfg) {
            static nb_t nb;
            nb_init(&nb);
            nb_set(&nb, 1, 5.0f, cfg);
            memcpy(lr, orig, sizeof lr);
            for (int i = 0; i < N; i += 2048) nb_process_iq16(&nb, lr + 2 * i, (size_t)(N - i < 2048 ? N - i : 2048));
            double e_after = 0;
            for (int i = 20000; i < N; ++i) {
                double dq = lr[2 * i] - clean[2 * (i - NB_DELAY)], di = lr[2 * i + 1] - clean[2 * (i - NB_DELAY) + 1];
                e_after += dq * dq + di * di;
            }
            double sup = db(e_before / e_after);
            printf("  %s pulses, Config %d: impulse error suppressed %.1f dB (%u pulses, %u samples blanked)\n",
                   pass ? "ringing" : "sharp  ", cfg, sup, (unsigned)nb.pulses, (unsigned)nb.blanked);
            /* config 1/3 (short window) are not meant for ringing pulses */
            if (pass == 0 || cfg == 2 || cfg == 4 || cfg == 6) CHECK(sup > 20.0, "NB suppression %.1f dB < 20", sup);
        }
    }
    /* no pulses: few false triggers; NB off: exact delay line */
    {
        static nb_t nb; nb_init(&nb); nb_set(&nb, 1, 5.0f, 2);
        g_rng = 7;
        for (int i = 0; i < N; ++i) {
            lr[2 * i] = (int16_t)lrint(1000 * gauss()); lr[2 * i + 1] = (int16_t)lrint(1000 * gauss());
        }
        memcpy(orig, lr, sizeof lr);
        nb_process_iq16(&nb, lr, N);
        printf("  gaussian noise only, Threshold 5: %u samples blanked of %d\n", (unsigned)nb.blanked, N);
        CHECK(nb.blanked < N / 1000, "too many false triggers");
        nb_set(&nb, 0, 5.0f, 2);
        memcpy(lr, orig, sizeof lr);
        nb_process_iq16(&nb, lr, N);
        int bad = 0;
        for (int i = NB_DELAY; i < N; ++i)
            bad += lr[2 * i] != orig[2 * (i - NB_DELAY)] || lr[2 * i + 1] != orig[2 * (i - NB_DELAY) + 1];
        CHECK(bad == 0, "NB off must pass samples unchanged (delayed)");
    }
}

/* ======================================================================= NR */
/* apply the logged gains to `in` with the NR's own framing; output is not delayed */
static void nr_shadow(const ap_nr_t *nr, const float *in, float *out, int n)
{
    static kiss_fftr_cfg f, iv;
    if (!f) { f = kiss_fftr_alloc(AP_NR_FFT, 0, NULL, NULL); iv = kiss_fftr_alloc(AP_NR_FFT, 1, NULL, NULL); }
    float t[AP_NR_FFT]; kiss_fft_cpx sp[AP_NR_BINS];
    memset(out, 0, (size_t)n * sizeof *out);
    for (int m = 0; (m + 1) * AP_NR_HOP <= n && m < GLOG_F; ++m) {
        int base = (m - 1) * AP_NR_HOP;
        for (int j = 0; j < AP_NR_FFT; ++j) t[j] = base + j >= 0 ? in[base + j] * nr->win[j] : 0.0f;
        kiss_fftr(f, t, sp);
        for (int k = 0; k < AP_NR_BINS; ++k) {
            float g = g_glog[m][k] / AP_NR_FFT;
            sp[k].r *= g; sp[k].i *= g;
        }
        kiss_fftri(iv, sp, t);
        for (int j = 0; j < AP_NR_FFT; ++j) if (base + j >= 0 && base + j < n) out[base + j] += t[j] * nr->win[j];
    }
}

static void test_nr(void)
{
    printf("Noise reduction\n");
    enum { N = 6 * AP_FS, M0 = 3 * AP_FS };      /* measure on the last 3 s */
    static float x[N], y[N], s[N];
    static ap_nr_t nr;
    CHECK(ap_nr_init(&nr) == 0, "NR init (FFT memory)");

    /* speech NR: 1 kHz tone + white noise, 0 dB SNR over 0..8 kHz */
    g_rng = 1;
    for (int i = 0; i < N; ++i) {
        s[i] = (float)(0.1 * sin(2 * M_PI * 1000.0 * i / AP_FS));
        x[i] = s[i] + (float)(0.0707 * gauss());
    }
    for (int t = 1; t <= 10; t += 4) {
        ap_nr_reset(&nr); ap_nr_set_thresh(&nr, t);
        memcpy(y, x, sizeof y);
        for (int i = 0; i < N; i += 205) ap_nr_speech(&nr, y + i, (size_t)(N - i < 205 ? N - i : 205));
        double ps_in, pr_in, ps_out, pr_out;
        fit_tone(x + M0, N - M0, 1000.0, &ps_in, &pr_in);
        fit_tone(y + M0, N - M0, 1000.0, &ps_out, &pr_out);
        double gain = db(ps_out / pr_out) - db(ps_in / pr_in);
        printf("  speech NR, tone + white noise, Threshold %2d: SNR %.1f -> %.1f dB (+%.1f), tone level %.2f dB\n",
               t, db(ps_in / pr_in), db(ps_out / pr_out), gain, db(ps_out / ps_in));
        CHECK(gain > 6.0, "speech NR SNR gain %.1f dB < 6", gain);
        CHECK(fabs(db(ps_out / ps_in)) < 3.0, "speech NR changes the tone level");
    }
    /* latency: high-SNR tone comes out delayed by AP_NR_DELAY */
    {
        ap_nr_reset(&nr); ap_nr_set_thresh(&nr, 5);
        for (int i = 0; i < AP_FS; ++i) y[i] = x[i] = (float)(0.3 * sin(2 * M_PI * 1234.0 * i / AP_FS) + 1e-4 * gauss());
        ap_nr_speech(&nr, y, AP_FS);
        double best = -1; int lag = -1;
        for (int L = 200; L < 300; ++L) {
            double c = 0;
            for (int i = 8000; i < 12000; ++i) c += (double)y[i] * x[i - L];
            if (c > best) { best = c; lag = L; }
        }
        printf("  speech NR latency %d samples (AP_NR_DELAY %d)\n", lag, AP_NR_DELAY);
        CHECK(lag == AP_NR_DELAY, "NR latency");
    }
    /* speech NR on speech-like signal + noise band-limited to 3 kHz (SSB filter) */
    {
        make_speech(s, N, 0.2);
        tbq f1, f2; tbq_lp(&f1, 3000.0); tbq_lp(&f2, 3000.0);
        g_rng = 2;
        static float nz[N];
        double ps = 0, pn = 0;
        for (int i = 0; i < N; ++i) { nz[i] = (float)tbq_run(&f2, tbq_run(&f1, gauss())); }
        for (int i = 0; i < N; ++i) { ps += s[i] * s[i]; pn += nz[i] * nz[i]; }
        for (double snr_db = 0; snr_db <= 10; snr_db += 5) {
            double k = sqrt(ps / pn / pow(10, snr_db / 10));
            for (int i = 0; i < N; ++i) x[i] = s[i] + (float)(k * nz[i]);
            ap_nr_reset(&nr); ap_nr_set_thresh(&nr, 5);
            memcpy(y, x, sizeof y);
            for (int i = 0; i < N; i += 205) ap_nr_speech(&nr, y + i, (size_t)(N - i < 205 ? N - i : 205));
            static float s_sh[N], n_sh[N], n_in[N];
            for (int i = 0; i < N; ++i) n_in[i] = (float)(k * nz[i]);
            nr_shadow(&nr, s, s_sh, N);
            nr_shadow(&nr, n_in, n_sh, N);
            double pss = 0, pso = 0, pno = 0, pni = 0, lin = 0;
            for (int i = M0; i < N - AP_NR_DELAY; ++i) {
                pss += s[i] * s[i]; pni += n_in[i] * n_in[i];
                pso += s_sh[i] * s_sh[i]; pno += n_sh[i] * n_sh[i];
                double d = y[i + AP_NR_DELAY] - s_sh[i] - n_sh[i]; lin += d * d;
            }
            double in = db(pss / pni), out = db(pso / pno);
            printf("  speech NR, speech-like + 3 kHz noise, Threshold 5: SNR %.1f -> %.1f dB (+%.1f): "
                   "noise -%.1f dB, speech -%.1f dB, waveform SNR %.1f dB\n",
                   in, out, out - in, db(pni / pno), db(pss / pso), snr_vs_ref(y + M0 + AP_NR_DELAY, s + M0, N - M0 - AP_NR_DELAY));
            CHECK(db(lin / (pso + pno)) < -60, "shadow filtering does not reproduce the NR output (%.1f dB)", db(lin / (pso + pno)));
            CHECK(out - in > 4.0, "speech NR SNR gain on speech-like signal %.1f dB < 4", out - in);
            CHECK(db(pni / pno) > 6.0, "speech NR noise attenuation < 6 dB");
        }
    }
    /* CW NR (LMS): 700 Hz tone + white noise, 0 dB, and with noise band-limited to 1 kHz */
    for (int bl = 0; bl < 2; ++bl) {
        g_rng = 3;
        tbq f1, f2; tbq_lp(&f1, 1000.0); tbq_lp(&f2, 1000.0);
        double nscale = bl ? 0.0707 / 0.33 : 0.0707;   /* keep in-band noise power similar */
        for (int i = 0; i < N; ++i) {
            double n = gauss();
            if (bl) n = tbq_run(&f2, tbq_run(&f1, n));
            x[i] = (float)(0.1 * sin(2 * M_PI * 700.0 * i / AP_FS) + nscale * n);
        }
        ap_nr_reset(&nr);
        memcpy(y, x, sizeof y);
        for (int i = 0; i < N; i += 205) ap_nr_cw(&nr, y + i, (size_t)(N - i < 205 ? N - i : 205));
        double ps_in, pr_in, ps_out, pr_out;
        fit_tone(x + M0, N - M0, 700.0, &ps_in, &pr_in);
        fit_tone(y + M0, N - M0, 700.0, &ps_out, &pr_out);
        double gain = db(ps_out / pr_out) - db(ps_in / pr_in);
        printf("  CW NR (LMS), tone + %s noise: SNR %.1f -> %.1f dB (+%.1f), tone level %.2f dB\n",
               bl ? "1 kHz band-limited" : "white", db(ps_in / pr_in), db(ps_out / pr_out), gain, db(ps_out / ps_in));
        if (!bl) CHECK(gain > 6.0, "CW NR SNR gain %.1f dB < 6", gain);
        else     CHECK(gain > 3.0, "CW NR SNR gain (band-limited) %.1f dB < 3", gain);
    }
}

/* =================================================================== Squelch */
static void test_squelch(void)
{
    printf("Squelch\n");
    /* threshold squelch with hysteresis */
    {
        static ap_sq_t s; ap_sq_init(&s);
        s.sql_open = 0;
        const float lv[] = { -110, -95, -101, -102.9f, -104, -101, -99.5f, -99 };
        const int   ex[] = {    0,   1,    1,      1,    0,    0,      1,   1 };
        int ok = 1;
        for (unsigned k = 0; k < sizeof lv / sizeof lv[0]; ++k) {
            ap_sq_threshold(&s, lv[k], -100.0f, 3.0f);
            if (s.sql_open != ex[k]) { ok = 0; printf("  level %.1f: open %d, expected %d\n", lv[k], s.sql_open, ex[k]); }
        }
        printf("  threshold -100 dB, hysteresis 3 dB: sequence %s\n", ok ? "ok" : "WRONG");
        CHECK(ok, "threshold squelch hysteresis");
        /* fade: closing takes AP_SQ_FADE samples, then silence */
        float x[256];
        for (int i = 0; i < 256; ++i) x[i] = 1.0f;
        ap_sq_gate(&s, 0, x, 256);
        CHECK(x[0] > 0.95f && x[AP_SQ_FADE / 2] > 0.4f && x[AP_SQ_FADE / 2] < 0.6f && x[AP_SQ_FADE] == 0.0f && x[255] == 0.0f,
              "fade-out shape");
        for (int i = 0; i < 256; ++i) x[i] = 1.0f;
        ap_sq_gate(&s, 1, x, 256);
        CHECK(x[0] < 0.05f && x[AP_SQ_FADE] == 1.0f, "fade-in shape");
    }
    /* adaptive, SNR kind: noise / speech-like 15 dB up / noise */
    {
        static ap_sq_t s; ap_sq_init(&s);
        enum { T1 = 2 * AP_FS, T2 = 4 * AP_FS, T3 = 6 * AP_FS };
        static float sp[T3], x[256];
        make_speech(sp, T3, 1.0);
        double ps = 0; for (int i = 0; i < T3; ++i) ps += sp[i] * sp[i];
        double ks = 0.01 * sqrt(pow(10, 1.5) / (ps / T3));   /* 15 dB above noise rms 0.01 */
        tbq f1; tbq_lp(&f1, 3000.0);
        g_rng = 5;
        int open_at = -1, closed_at = -1, false_open = 0;
        for (int i0 = 0; i0 < T3; i0 += 160) {
            for (int j = 0; j < 160; ++j) {
                int i = i0 + j;
                x[j] = (float)(0.01 * 1.6 * tbq_run(&f1, gauss()) + ((i >= T1 && i < T2) ? ks * sp[i - T1 + AP_FS / 16] : 0.0));
            }
            ap_sq_adaptive(&s, AP_ASQ_SNR, x, 160);
            if (i0 < T1 && s.asq_open) false_open++;
            if (open_at < 0 && i0 >= T1 && s.asq_open) open_at = i0 + 160 - T1;
            if (i0 >= T1 && i0 < T2 && !s.asq_open && open_at >= 0) { /* speech gaps must not close it */
                if (closed_at < 0) closed_at = -2;
            }
            if (i0 >= T2 && closed_at < 0 && !s.asq_open) closed_at = i0 + 160 - T2;
        }
        printf("  adaptive (SNR): opens %.0f ms after speech starts, closes %.0f ms after it stops, "
               "false opens on noise %d blocks\n", open_at * 1000.0 / AP_FS, closed_at * 1000.0 / AP_FS, false_open);
        CHECK(false_open == 0, "adaptive squelch opened on noise");
        CHECK(open_at >= 0 && open_at <= AP_FS / 10, "adaptive squelch slow to open");
        CHECK(closed_at >= AP_FS * 3 / 10 && closed_at <= AP_FS * 6 / 10, "adaptive squelch close time / speech gaps");
    }
    /* adaptive, FM noise kind: discriminator output of noise only vs carrier at 20 dB CNR */
    {
        static ap_sq_t s; ap_sq_init(&s);
        g_rng = 6;
        double pr = 1, pi = 0, ph = 0, mph = 0;
        float x[160];
        int open_noise = 0, open_sig = 0, nb_sig = 0;
        double m_noise = 0, m_sig = 0;
        for (int b = 0; b < 400; ++b) {           /* 4 s: 2 s noise, 2 s carrier */
            int sig = b >= 200;
            for (int j = 0; j < 160; ++j) {
                mph += 2 * M_PI * 1000.0 / AP_FS;
                ph += 2 * M_PI * 2500.0 * sin(mph) / AP_FS;   /* 2.5 kHz deviation */
                double cr = sig ? cos(ph) : 0, ci = sig ? sin(ph) : 0;
                double r = cr + 0.0707 * gauss(), i = ci + 0.0707 * gauss();
                double dr = r * pr + i * pi, di = i * pr - r * pi;          /* x * conj(prev) */
                x[j] = (float)(atan2(di, dr) / M_PI);
                pr = r; pi = i;
            }
            ap_sq_adaptive(&s, AP_ASQ_FM_NOISE, x, 160);
            if (b >= 100 && b < 200) { open_noise += s.asq_open; m_noise += s.last_metric_db / 100; }
            if (b >= 220) { open_sig += s.asq_open; nb_sig++; m_sig += s.last_metric_db / 180; }
        }
        printf("  adaptive (FM noise): HF share noise %.1f dB, carrier 20 dB CNR %.1f dB; open blocks %d/100 noise, %d/%d carrier\n",
               m_noise, m_sig, open_noise, open_sig, nb_sig);
        CHECK(open_noise == 0, "FM squelch open on noise");
        CHECK(open_sig == nb_sig, "FM squelch closed on carrier");
    }
}

/* ======================================================================= EQ */
static void test_eq(void)
{
    printf("Equalizer (16 kHz)\n");
    const float fr[] = { 40, 100, 300, 1000, 3000, 6000, 7500 };
    enum { NF = sizeof fr / sizeof fr[0] };
    for (int p = 0; p < AP_EQ_NPRESETS; ++p) {
        static ap_eq_t eq;
        ap_eq_design(&eq, (ap_eq_preset_t)p, AP_FS);
        const float *g = ap_eq_preset_gains((ap_eq_preset_t)p);
        double pre_db = 20 * log10(eq.pre);
        printf("  %-5s", ap_eq_name((ap_eq_preset_t)p));
        double worst = 0;
        for (int k = 0; k < NF; ++k) {
            /* measure with a sine: 0.5 s, amplitude over the last 0.25 s */
            static float x[AP_FS / 2];
            for (int i = 0; i < AP_FS / 2; ++i) x[i] = (float)(0.1 * sin(2 * M_PI * fr[k] * i / AP_FS));
            ap_eq_design(&eq, (ap_eq_preset_t)p, AP_FS);
            ap_eq_process(&eq, x, AP_FS / 2);
            double ps = 0, pr;
            fit_tone(x + AP_FS / 4, AP_FS / 4, fr[k], &ps, &pr);
            double meas = db(ps / (0.01 / 2));
            double ana = ap_eq_response_db(&eq, fr[k]);
            if (fabs(meas - ana) > worst) worst = fabs(meas - ana);
            printf(" %5.0fHz %+5.1f", fr[k], meas);
        }
        printf("  (pre %.1f dB)\n", pre_db);
        CHECK(worst < 0.1, "%s: measured vs analytic %.2f dB", ap_eq_name((ap_eq_preset_t)p), worst);
        /* the curve follows the table: peaking bands at their centre, shelves at the band edges */
        double tol = 2.0;
        CHECK(fabs(ap_eq_response_db(&eq, 40.0f) - (g[0] + pre_db)) < tol + 0.5, "%s low shelf", ap_eq_name((ap_eq_preset_t)p));
        for (int b = 1; b <= 3; ++b) {
            const float fc[] = { 0, 300, 1000, 3000 };
            CHECK(fabs(ap_eq_response_db(&eq, fc[b]) - (g[b] + pre_db)) < tol, "%s band %d", ap_eq_name((ap_eq_preset_t)p), b);
        }
        CHECK(fabs(ap_eq_response_db(&eq, 7900.0f) - (g[4] + pre_db)) < tol + 0.5, "%s high shelf", ap_eq_name((ap_eq_preset_t)p));
    }
    /* OFF is an exact bypass */
    static ap_eq_t eq; ap_eq_design(&eq, AP_EQ_OFF, AP_FS);
    float x[64], r[64];
    for (int i = 0; i < 64; ++i) x[i] = r[i] = (float)sin(i);
    ap_eq_process(&eq, x, 64);
    CHECK(memcmp(x, r, sizeof x) == 0, "EQ OFF not a bypass");
}

/* ============================================================== Whole chain */
static void test_chain(void)
{
    printf("Whole chain (audio_proc_run)\n");
    static audio_proc_t ap;
    CHECK(audio_proc_init(&ap) == 0, "audio_proc_init");
    ap_config_t c; ap_config_default(&c);
    c.nr_on = 1; c.nr_thresh = 5; c.bw_hz = 2800; c.agc_mode = AP_AGC_MEDIUM;
    c.agc_lim_db = -6; c.agc_gain_db = 60; c.eq = AP_EQ_VOICE;
    c.sql_on = 1; c.sql_thresh_db = -80; c.asq_on = 1;
    audio_proc_config(&ap, &c);
    enum { N = 4 * AP_FS };
    static float x[N];
    make_speech(x, N, 0.003);
    g_rng = 9;
    for (int i = 0; i < N; ++i) x[i] += (float)(0.0003 * gauss());
    float mx = 0; int bad = 0, opens = 0, blocks = 0;
    for (int i = 0; i < N; i += 205) {
        size_t n = (size_t)(N - i < 205 ? N - i : 205);
        float lvl = i < N / 2 ? -90.0f : -70.0f;                /* SQL opens halfway */
        audio_proc_run(&ap, x + i, n, lvl);
        for (size_t j = 0; j < n; ++j) { if (!isfinite(x[i + j])) bad++; if (fabsf(x[i + j]) > mx) mx = fabsf(x[i + j]); }
        if (i >= N / 2 + AP_FS / 2) { opens += audio_proc_open(&ap); blocks++; }
        if (i < N / 2 && audio_proc_open(&ap)) bad++;
    }
    double rms = 0;
    for (int i = N - AP_FS; i < N; ++i) rms += x[i] * x[i];
    rms = sqrt(rms / AP_FS);
    printf("  NR+AGC+EQ(VOICE)+SQL+ASQ: peak %.3f, rms %.3f, gate open %d/%d blocks, AGC %.1f dB\n",
           mx, rms, opens, blocks, audio_proc_agc_db(&ap));
    CHECK(bad == 0, "non-finite output or gate open below the SQL threshold");
    CHECK(mx <= 1.0f && mx > 0.3f && rms > 0.05, "output level");   /* EQ may lift peaks above LIM */
    CHECK(opens == blocks, "gate should be open");
    /* CW bandwidth selects the LMS NR */
    c.bw_hz = 500; audio_proc_config(&ap, &c);
    CHECK(ap.nr_kind == AP_NR_CW, "BW 500 Hz must select CW NR");
    c.bw_hz = 1001; audio_proc_config(&ap, &c);
    CHECK(ap.nr_kind == AP_NR_SPEECH, "BW 1001 Hz must select speech NR");
}

/* ======================================================= cost (host timing) */
static double ns_per_sample(void (*fn)(void *, float *, size_t), void *st, int n)
{
    static float x[AP_FS];
    g_rng = 11;
    for (int i = 0; i < AP_FS; ++i) x[i] = (float)(0.1 * gauss());
    clock_t t0 = clock();
    for (int r = 0; r < n; ++r) fn(st, x, AP_FS);
    return (double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / ((double)n * AP_FS);
}
static void f_nr(void *s, float *x, size_t n)  { ap_nr_speech(s, x, n); }
static void f_lms(void *s, float *x, size_t n) { ap_nr_cw(s, x, n); }
static void f_agc(void *s, float *x, size_t n) { ap_agc_process(s, x, n); for (size_t i = 0; i < n; ++i) x[i] *= 0.001f; }
static void f_eq(void *s, float *x, size_t n)  { ap_eq_process(s, x, n); }

static void report_cost(void)
{
    static ap_nr_t nr; ap_nr_init(&nr);
    static ap_agc_t agc; ap_agc_init(&agc);
    static ap_eq_t eq; ap_eq_design(&eq, AP_EQ_ROCK, AP_FS);
    static nb_t nb; nb_init(&nb); nb_set(&nb, 1, 5.0f, 4);
    static int16_t lr[2 * 16000];
    for (int i = 0; i < 32000; ++i) lr[i] = (int16_t)(1000 * gauss());
    clock_t t0 = clock();
    for (int r = 0; r < 50; ++r) nb_process_iq16(&nb, lr, 16000);
    double nb_ns = (double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / (50.0 * 16000);
    printf("Host cost (ns/sample, informative only): NR speech %.1f, NR CW %.1f, AGC %.1f, EQ(5 sect) %.1f, NB %.1f per IQ frame\n",
           ns_per_sample(f_nr, &nr, 20), ns_per_sample(f_lms, &nr, 20), ns_per_sample(f_agc, &agc, 20),
           ns_per_sample(f_eq, &eq, 20), nb_ns);
    printf("RAM: audio_proc_t %u bytes, nb_t %u bytes\n", (unsigned)sizeof(audio_proc_t), (unsigned)sizeof(nb_t));
}

/* WFM stereo: mid follows the mono chain exactly, a left-only tone stays left, the
 * squelch mutes both channels */
static void test_stereo(void)
{
    printf("Stereo (audio_proc_run_stereo)\n");
    static audio_proc_t a, b;
    ap_config_t c; ap_config_default(&c);
    c.eq = AP_EQ_ROCK;
    audio_proc_init(&a); audio_proc_init(&b);
    audio_proc_config(&a, &c); audio_proc_config(&b, &c);
    enum { N = 16000, B = 160 };
    static float m[N], l[N], r[N], l2[N], r2[N];
    /* 1. L = R: both outputs equal the mono chain's output */
    for (int i = 0; i < N; ++i) m[i] = l[i] = r[i] = 0.05f * sinf(6.2831853f * 700.0f * i / AP_FS) + 0.01f * (float)gauss();
    double err = 0;
    for (int i = 0; i < N; i += B) { audio_proc_run(&b, m + i, B, -60.0f); audio_proc_run_stereo(&a, l + i, r + i, B, -60.0f); }
    for (int i = 0; i < N; ++i) { double e = fabs(l[i] - m[i]) + fabs(r[i] - m[i]); if (e > err) err = e; }
    CHECK(err < 1e-5, "L=R input: stereo output differs from mono by %.2g", err);
    /* 2. left-only 1 kHz tone, right silent: separation after the AGC has settled */
    for (int i = 0; i < N; ++i) { l2[i] = 0.2f * sinf(6.2831853f * 1000.0f * i / AP_FS); r2[i] = 0.0f; }
    for (int i = 0; i < N; i += B) audio_proc_run_stereo(&a, l2 + i, r2 + i, B, -60.0f);
    double pl = 0, pr = 0;
    for (int i = N / 2; i < N; ++i) { pl += (double)l2[i] * l2[i]; pr += (double)r2[i] * r2[i]; }
    double sep = db(pl / (pr + 1e-30));
    printf("  left-only tone: separation %.1f dB, left level %.1f dBFS rms\n", sep, db(pl / (N / 2)));
    CHECK(sep > 60.0, "stereo separation %.1f dB < 60", sep);
    CHECK(db(pl / (N / 2)) > -20.0, "left channel lost (%.1f dBFS)", db(pl / (N / 2)));
    /* 3. squelch closed: both channels fade to silence */
    c.sql_on = 1; c.sql_thresh_db = -20.0f;
    audio_proc_config(&a, &c);
    for (int i = 0; i < N; ++i) { l2[i] = 0.2f * sinf(6.2831853f * 1000.0f * i / AP_FS); r2[i] = -l2[i]; }
    for (int i = 0; i < N; i += B) audio_proc_run_stereo(&a, l2 + i, r2 + i, B, -60.0f);
    double mx = 0;
    for (int i = N / 2; i < N; ++i) { if (fabs(l2[i]) > mx) mx = fabs(l2[i]); if (fabs(r2[i]) > mx) mx = fabs(r2[i]); }
    CHECK(mx < 1e-6, "squelch closed but stereo output %.3g", mx);
    /* 4. long blocks are split internally */
    c.sql_on = 0; audio_proc_config(&a, &c);
    for (int i = 0; i < 1000; ++i) l2[i] = r2[i] = 0.1f;
    audio_proc_run_stereo(&a, l2, r2, 1000, -60.0f);
    CHECK(l2[999] == r2[999], "1000-sample block: L != R for mono input");
}

int main(void)
{
    test_agc();
    test_nb();
    test_nr();
    test_squelch();
    test_eq();
    test_chain();
    test_stereo();
    report_cost();
    printf(g_fail ? "test_audio_proc: %d FAILED\n" : "test_audio_proc: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}

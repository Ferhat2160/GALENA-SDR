/* test_nr_models.c — the spectral NR models of dsp/ap_nr.c on synthetic speech + noise.
 *
 * Not a listening test: it checks that every model is finite and stable, that it removes
 * noise (SNR gain, residual in pauses), keeps the speech, and that the two models built for
 * a particular problem do better than CLASSIC on it:
 *   IMPULSE vs CLASSIC on speech + static crashes,
 *   MINSTAT vs CLASSIC when the noise level jumps by 10 dB.
 * Build: make test_nr_models (needs the Makefile rule, see README of the change) */
#include "audio_proc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS 16000
#define SECS 14
#define N (FS * SECS)

static uint32_t rng = 12345;
static float urand(void) { rng = rng * 1664525u + 1013904223u; return (float)(rng >> 8) / 16777216.0f; }
static float grand(void) { float u = urand() + 1e-7f, v = urand(); return sqrtf(-2.0f * logf(u)) * cosf(6.2831853f * v); }

static float clean[N], noisy[N], out[N];
static unsigned char active[N];

/* speech-like: glottal harmonics shaped by three formants, syllable bursts with pauses */
static void make_speech(void)
{
    double ph = 0;
    for (int i = 0; i < N; ++i) {
        double t = (double)i / FS;
        double syl = fmod(t, 0.9);                         /* 0.9 s period: 0.55 s voiced + pause */
        double on = syl < 0.55 ? sin(M_PI * syl / 0.55) : 0.0;
        active[i] = on > 0.3;
        double f0 = 110.0 + 40.0 * sin(2.0 * M_PI * 0.7 * t);
        ph += 2.0 * M_PI * f0 / FS;
        double s = 0;
        for (int h = 1; h * f0 < 3800; ++h) {
            double f = h * f0;
            double env = 1.0 / (1.0 + pow((f - 600.0) / 150.0, 2)) + 0.7 / (1.0 + pow((f - 1500.0) / 250.0, 2)) +
                         0.4 / (1.0 + pow((f - 2600.0) / 300.0, 2));
            s += env / h * sin(h * ph);
        }
        clean[i] = (float)(s * on);
    }
    double e = 0; int c = 0;
    for (int i = 0; i < N; ++i) if (active[i]) { e += (double)clean[i] * clean[i]; ++c; }
    float g = 0.1f / sqrtf((float)(e / c));
    for (int i = 0; i < N; ++i) clean[i] *= g;
}

static void make_noisy(float snr_db, int step_at_s, float step_db, int crashes)
{
    float sg = powf(10.0f, -snr_db / 20.0f) * 0.1f;        /* noise rms for the active-speech rms of 0.1 */
    for (int i = 0; i < N; ++i) {
        float s = sg;
        if (step_at_s > 0 && i >= step_at_s * FS) s *= powf(10.0f, step_db / 20.0f);
        noisy[i] = clean[i] + s * grand();
    }
    if (crashes) {                                          /* ~8 static crashes per second */
        for (int i = 0; i < N; ++i)
            if (urand() < 8.0f / FS) {
                float a = 1.0f * (urand() < 0.5f ? -1.0f : 1.0f);
                for (int j = 0; j < 6 && i + j < N; ++j) noisy[i + j] += a * expf(-0.5f * j) * grand();
            }
    }
}

static void run(int model, int thresh, const float *in)
{
    static audio_proc_t ap;                                 /* only ap.nr is used */
    ap_nr_init(&ap.nr);
    ap_nr_set_model(&ap.nr, model);
    ap_nr_set_thresh(&ap.nr, thresh);
    ap_nr_reset(&ap.nr);
    memcpy(out, in, sizeof out);
    for (int i = 0; i < N; i += 256) ap_nr_speech(&ap.nr, out + i, 256);
}

typedef struct { double snr_in, snr_out, resid_db, speech_db; int finite; } res_t;

/* t0..t1 seconds. out is delayed by AP_NR_DELAY samples */
static res_t measure(const float *in, double t0, double t1)
{
    res_t r = { 0, 0, 0, 0, 1 };
    double sc = 0, ei = 0, eo = 0, ni = 0, no = 0, sa = 0, so = 0; long np = 0;
    for (int i = (int)(t0 * FS); i < (int)(t1 * FS) - AP_NR_DELAY; ++i) {
        float y = out[i + AP_NR_DELAY];
        if (!isfinite(y) || fabsf(y) > 20.0f) r.finite = 0;
        float c = clean[i], x = in[i];
        if (active[i]) { sc += (double)c * c; ei += (double)(x - c) * (x - c); eo += (double)(y - c) * (y - c); sa += (double)x * x; so += (double)y * y; }
        else if (clean[i] == 0.0f && fabsf(clean[i + 1]) == 0.0f) { ni += (double)x * x; no += (double)y * y; ++np; }
    }
    r.snr_in = 10 * log10(sc / ei);
    r.snr_out = 10 * log10(sc / eo);
    r.resid_db = 10 * log10((no + 1e-30) / (ni + 1e-30));  /* pause power out / in */
    r.speech_db = 10 * log10(so / sa);
    return r;
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); ++fails; } } while (0)

int main(void)
{
    make_speech();

    /* 1. white noise at 0 and 6 dB SNR, every model, thresholds 3 / 5 / 8 */
    printf("model      thr  SNR_in -> SNR_out (gain)   pause_noise   speech_level\n");
    for (int snr = 0; snr <= 6; snr += 6) {
        make_noisy((float)snr, 0, 0, 0);
        for (int m = 0; m < AP_NRM_COUNT; ++m)
            for (int ti = 0; ti < 3; ++ti) {
                const int t = (int[]){ 3, 5, 8 }[ti];
                run(m, t, noisy);
                res_t r = measure(noisy, 3.0, SECS - 0.3);
                printf("%-9s %3d  %5.1f -> %5.1f (%+5.1f)   %6.1f dB    %+5.1f dB   [%d dB in]\n", ap_nr_model_name(m), t,
                       r.snr_in, r.snr_out, r.snr_out - r.snr_in, r.resid_db, r.speech_db, snr);
                CHECK(r.finite, "%s not finite", ap_nr_model_name(m));
                if (t <= 5) CHECK(r.snr_out - r.snr_in > 0.5, "%s thr %d: SNR gain only %.1f dB", ap_nr_model_name(m), t, r.snr_out - r.snr_in);
                CHECK(r.resid_db < -4.0, "%s thr %d: pause noise only %.1f dB down", ap_nr_model_name(m), t, r.resid_db);
                CHECK(r.speech_db > -12.0, "%s thr %d: speech level %.1f dB", ap_nr_model_name(m), t, r.speech_db);
            }
    }

    /* 2. static crashes on top of 10 dB SNR noise: IMPULSE must beat CLASSIC */
    make_noisy(10.0f, 0, 0, 1);
    run(AP_NRM_CLASSIC, 5, noisy); res_t rc = measure(noisy, 3.0, SECS - 0.3);
    run(AP_NRM_IMPULSE, 5, noisy); res_t ri = measure(noisy, 3.0, SECS - 0.3);
    printf("crashes: SNR in %.1f dB, CLASSIC -> %.1f dB, IMPULSE -> %.1f dB\n", rc.snr_in, rc.snr_out, ri.snr_out);
    CHECK(ri.finite && ri.snr_out > rc.snr_out + 1.0, "IMPULSE (%.1f dB) not better than CLASSIC (%.1f dB) on crashes", ri.snr_out, rc.snr_out);

    /* 3. noise level jumps +10 dB at 6 s: MINSTAT must re-learn it faster than CLASSIC */
    make_noisy(6.0f, 6, 10.0f, 0);
    run(AP_NRM_CLASSIC, 5, noisy); res_t sc = measure(noisy, 7.2, 8.6);
    run(AP_NRM_MINSTAT, 5, noisy); res_t sm = measure(noisy, 7.2, 8.6);
    printf("noise +10 dB step (1.2-2.6 s later): pause noise CLASSIC %.1f dB, MINSTAT %.1f dB\n", sc.resid_db, sm.resid_db);
    CHECK(sm.resid_db < sc.resid_db - 2.0, "MINSTAT (%.1f dB) does not adapt faster than CLASSIC (%.1f dB)", sm.resid_db, sc.resid_db);

    /* 4. silence and full-scale input stay finite and bounded for every model */
    for (int m = 0; m < AP_NRM_COUNT; ++m) {
        static float z[N];
        memset(z, 0, sizeof z);
        static audio_proc_t ap;
        ap_nr_init(&ap.nr); ap_nr_set_model(&ap.nr, m); ap_nr_set_thresh(&ap.nr, 10); ap_nr_reset(&ap.nr);
        for (int i = 0; i < N; i += 256) ap_nr_speech(&ap.nr, z + i, 256);
        int ok = 1; for (int i = 0; i < N; ++i) if (!isfinite(z[i]) || fabsf(z[i]) > 1e-3f) ok = 0;
        CHECK(ok, "%s: silence in -> not silence out", ap_nr_model_name(m));
        for (int i = 0; i < N; ++i) z[i] = (i & 1) ? 1.0f : -1.0f;          /* full-scale Nyquist */
        for (int i = 0; i < N; i += 256) ap_nr_speech(&ap.nr, z + i, 256);
        ok = 1; for (int i = 0; i < N; ++i) if (!isfinite(z[i]) || fabsf(z[i]) > 4.0f) ok = 0;
        CHECK(ok, "%s: full-scale input -> unbounded output", ap_nr_model_name(m));
    }

    /* 5. model switching clamps and resets */
    ap_nr_t *nr = malloc(sizeof *nr);
    ap_nr_init(nr);
    CHECK(ap_nr_set_model(nr, 99) == 1 && nr->model == AP_NRM_COUNT - 1, "model clamps high");
    CHECK(ap_nr_set_model(nr, -3) == 1 && nr->model == 0, "model clamps low");
    CHECK(ap_nr_set_model(nr, 0) == 0, "same model reports no change");
    free(nr);

    if (fails) { printf("test_nr_models: %d FAILED\n", fails); return 1; }
    printf("nr models: OK\n");
    return 0;
}

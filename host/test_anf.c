/* test_anf: auto notch + NR residual mix.
 * gcc -O2 -std=gnu11 -Wall -Wextra -I../dsp -I../third_party/ft8_lib test_anf.c ../dsp/ap_nr.c ../dsp/audio_proc.c ../dsp/noise_blanker.c ../third_party/ft8_lib/fft/kiss_fft.c ../third_party/ft8_lib/fft/kiss_fftr.c -lm -o test_anf */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "audio_proc.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
static unsigned rs = 12345;
static float rnd(void) { rs = rs * 1664525u + 1013904223u; return ((rs >> 8) & 0xffff) / 32768.0f - 1.0f; }
static float gauss(void) { return (rnd() + rnd() + rnd() + rnd()) * 0.5f; }
static double gz(const float *x, int n, double f)           /* Goertzel power (per sample^2) */
{
    const double w = 2 * M_PI * f / 16000.0, c = 2 * cos(w); double s1 = 0, s2 = 0;
    for (int i = 0; i < n; ++i) { double s0 = x[i] + c * s1 - s2; s2 = s1; s1 = s0; }
    return (s1 * s1 + s2 * s2 - c * s1 * s2) / ((double)n * n) * 4.0;
}
static double pw(const float *x, int n) { double s = 0; for (int i = 0; i < n; ++i) s += (double)x[i] * x[i]; return s / n; }
#define N 64000
static float in[N], out[N];

int main(void)
{
    static ap_anf_t a;
    const double tf[3] = { 700, 1300, 2100 };
    for (int mode = 1; mode <= 2; ++mode) {
        ap_anf_init(&a); ap_anf_set(&a, mode);
        for (int i = 0; i < N; ++i) {
            float v = 0.03f * gauss();
            for (int t = 0; t < 3; ++t) v += 0.1f * sinf((float)(2 * M_PI * tf[t] * i / 16000.0));
            in[i] = v;
        }
        memcpy(out, in, sizeof in);
        for (int i = 0; i < N; i += 160) ap_anf_process(&a, out + i, 160);
        for (int t = 0; t < 3; ++t) {
            const double d = 10 * log10(gz(in + N - 8000, 8000, tf[t]) / gz(out + N - 8000, 8000, tf[t]));
            printf("mode %d tone %.0f Hz: suppressed %.1f dB\n", mode, tf[t], d);
            CHECK(d > (mode == 1 && t == 2 ? 12.0 : 20.0), "mode %d: tone %.0f Hz only %.1f dB", mode, tf[t], d);
        }
        /* noise only: the filter must leave it alone */
        for (int i = 0; i < N; ++i) in[i] = 0.1f * gauss();
        ap_anf_init(&a); ap_anf_set(&a, mode);
        memcpy(out, in, sizeof in);
        for (int i = 0; i < N; i += 160) ap_anf_process(&a, out + i, 160);
        const double dn = 10 * log10(pw(out + 16000, N - 16000) / pw(in + 16000, N - 16000));
        printf("mode %d noise: %+.2f dB\n", mode, dn);
        CHECK(fabs(dn) < 0.6, "mode %d changes white noise by %.2f dB", mode, dn);
        /* a glide (speech-like pitch change) is mostly kept */
        double ph = 0;
        for (int i = 0; i < N; ++i) {
            const double f0 = 120.0 + 60.0 * sin(2 * M_PI * 3.0 * i / 16000.0 / 4);
            ph += 2 * M_PI * f0 / 16000.0;
            float v = 0;
            for (int h = 1; h <= 12; ++h) v += (float)(sin(h * ph) / h);
            in[i] = 0.1f * v * (0.5f + 0.5f * sinf((float)(2 * M_PI * 4.0 * i / 16000.0))) + 0.01f * gauss();
        }
        ap_anf_init(&a); ap_anf_set(&a, mode);
        memcpy(out, in, sizeof in);
        for (int i = 0; i < N; i += 160) ap_anf_process(&a, out + i, 160);
        const double ds = 10 * log10(pw(out + 16000, N - 16000) / pw(in + 16000, N - 16000));
        printf("mode %d voiced glide (harmonic, gliding pitch): %+.1f dB\n", mode, ds);
        CHECK(ds > (mode == 1 ? -6.0 : -9.0), "mode %d eats the gliding voice: %.1f dB", mode, ds);
    }
    /* NR residual mix: pause noise level comes back by about the mix, speech unchanged */
    {
        static audio_proc_t ap; ap_config_t c;
        audio_proc_init(&ap); ap_config_default(&c);
        c.nr_on = 1; c.nr_thresh = 8; c.nr_model = AP_NRM_STOCK; c.bw_hz = 2800; c.agc_mode = AP_AGC_OFF; c.manual_gain_db = 0;
        double lv[2];
        for (int mix = 0; mix <= 10; mix += 10) {
            c.nr_mix = mix; audio_proc_config(&ap, &c); ap_nr_reset(&ap.nr); memset(ap.mixdl, 0, sizeof ap.mixdl);
            for (int i = 0; i < N; ++i) out[i] = 0.05f * gauss();
            for (int i = 0; i < N; i += 128) audio_proc_run(&ap, out + i, 128, -50.0f);
            lv[mix ? 1 : 0] = pw(out + 32000, 30000);
        }
        const double r = 10 * log10(lv[1] / lv[0]);
        printf("NR mix 30 %%: noise floor %+.1f dB vs 0 %%\n", r);
        CHECK(r > 3.0, "mix has no effect (%.1f dB)", r);
    }
    printf(fails ? "anf: %d FAIL\n" : "anf: OK\n", fails);
    return fails != 0;
}

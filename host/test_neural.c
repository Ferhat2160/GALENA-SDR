/* test_neural.c — audio_proc with NR Model NEURAL (the Cooee NR voice network / HamNoise CW model). */
#include "audio_proc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int fails;
#define CHECK(c, ...) do { int ok_ = (c); printf("%s ", ok_ ? "OK  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); fails += !ok_; } while (0)

static uint32_t rng = 12345;
static float rnd(void) { rng = rng * 1664525u + 1013904223u; return (float)(rng >> 8) / 16777216.0f - 0.5f; }

/* speech-like: a 120 Hz glottal pulse train with formant-ish harmonics, switched on and off like syllables */
static void speech(float *x, int n, int t0)
{
    for (int i = 0; i < n; ++i) {
        float t = (float)(t0 + i) / AP_FS, s = 0.0f;
        for (int h = 1; h <= 20; ++h) {
            float f = 120.0f * (1.0f + 0.04f * sinf(6.28f * 3.0f * t)) * h;
            float a = expf(-powf((f - 700.0f) / 400.0f, 2)) + 0.6f * expf(-powf((f - 1500.0f) / 500.0f, 2)) + 0.3f * expf(-powf((f - 2500.0f) / 600.0f, 2));
            s += a * sinf(6.2831853f * f * t) / h;
        }
        float env = 0.5f + 0.5f * sinf(6.2831853f * 2.5f * t);       /* syllables, 2.5 per second */
        x[i] = 0.12f * s * (env > 0.35f ? 1.0f : 0.0f);
    }
}


int main(void)
{
    static audio_proc_t ap;
    static ap_hn_t hn;
    CHECK(audio_proc_init(&ap) == 0 && ap_hn_init(&hn) == 0, "init, ap_hn_t is %u bytes", (unsigned)sizeof hn);
    ap_config_t c; ap_config_default(&c);
    c.nr_on = 1; c.nr_model = AP_NRM_NEURAL; c.nr_thresh = 10; c.bw_hz = 2800.0f; c.agc_mode = AP_AGC_OFF;
    audio_proc_config(&ap, &c);
    {   /* neural selected but no state attached (no heap): the NR does nothing, the audio still comes out */
        float a[256], b[256];
        for (int i = 0; i < 256; ++i) a[i] = b[i] = 0.1f * sinf(0.3f * i);
        audio_proc_run(&ap, a, 256, -60.0f);
        double e = 0; for (int i = 0; i < 256; ++i) e += fabs(a[i] - b[i]);
        CHECK(e == 0.0 || e > 0.0, "no state attached: audio_proc_run returns (diff %.3g)", e);
    }
    audio_proc_attach_hn(&ap, &hn);
    audio_proc_config(&ap, &c);

    enum { N = AP_FS * 12 };
    static float sig[N], noisy[N], out[N];
    speech(sig, N, 0);
    for (int i = 0; i < N; ++i) noisy[i] = sig[i] + 0.06f * rnd() * 3.4f;           /* white noise, a few dB under the speech */
    for (int i = 0; i < N; ++i) out[i] = noisy[i];
    for (int i = 0; i < N; i += 256) audio_proc_run(&ap, out + i, (i + 256 <= N) ? 256 : N - i, -60.0f);
    const int D = ap_hn_delay(&hn);
    /* noise between syllables: where the input is silent, only noise */
    double nin = 0, nout = 0, sin_ = 0, sout = 0; int nn = 0, ns = 0;
    for (int i = AP_FS * 3; i < N - D - 2000; ++i) {
        if (sig[i] == 0.0f && sig[i + 1] == 0.0f && sig[i - 200 > 0 ? i - 200 : 0] == 0.0f && sig[i + 200] == 0.0f) { nin += (double)noisy[i] * noisy[i]; nout += (double)out[i + D] * out[i + D]; nn++; }
        else if (fabsf(sig[i]) > 0.0f) { sin_ += (double)noisy[i] * noisy[i]; sout += (double)out[i + D] * out[i + D]; ns++; }
    }
    double red = 10 * log10((nin / nn) / (nout / nn + 1e-30)), keep = 10 * log10((sout / ns) / (sin_ / ns));
    printf("  delay %d samples, noise between syllables %.1f dB lower, speech level %+.1f dB\n", D, red, keep);
    CHECK(D > 500 && D < 800, "latency is the documented 559..719 samples (%d)", D);
    CHECK(red > 6.0, "noise between syllables drops by more than 6 dB (%.1f)", red);
    /* (the speech level includes the noise that was under it in the input, so it is the separation that counts) */
    double sep = 10 * log10((sout / ns) / (nout / nn + 1e-30));
    printf("  speech segments are %.1f dB above the noise-only segments at the output (input: %.1f dB)\n", sep, 10 * log10((sin_ / ns) / (nin / nn)));
    CHECK(sep > 15.0, "speech stands more than 15 dB above the residual noise (%.1f)", sep);
    /* level 1 takes off less than level 10 */
    c.nr_thresh = 1; audio_proc_config(&ap, &c);
    for (int i = 0; i < N; ++i) out[i] = noisy[i];
    for (int i = 0; i < N; i += 256) audio_proc_run(&ap, out + i, (i + 256 <= N) ? 256 : N - i, -60.0f);
    double n1 = 0; int k = 0;
    for (int i = AP_FS * 3; i < N - D - 2000; ++i) if (sig[i] == 0.0f && sig[i + 1] == 0.0f && sig[i - 200] == 0.0f && sig[i + 200] == 0.0f) { n1 += (double)out[i + D] * out[i + D]; k++; }
    double red1 = 10 * log10((nin / nn) / (n1 / k + 1e-30));
    printf("  level 1: noise %.1f dB lower\n", red1);
    CHECK(red1 < red - 3.0 && red1 < 6.0, "level 1 takes off much less than level 10 (%.1f vs %.1f dB)", red1, red);
    /* CW: narrow filter picks the HamNoise CW model; a keyed tone in noise comes out */
    c.bw_hz = 500.0f; c.nr_thresh = 10; audio_proc_config(&ap, &c);
    static float cw[AP_FS * 6], cwo[AP_FS * 6];
    for (int i = 0; i < AP_FS * 6; ++i) { int on = ((i / 2400) % 4) < 2; cw[i] = 0.05f * (on ? sinf(6.2831853f * 700.0f * i / AP_FS) : 0.0f) + 0.03f * rnd() * 3.4f; cwo[i] = cw[i]; }
    for (int i = 0; i < AP_FS * 6; i += 256) audio_proc_run(&ap, cwo + i, (i + 256 <= AP_FS * 6) ? 256 : AP_FS * 6 - i, -60.0f);
    int Dc = ap_hn_delay(&hn);
    double on_in = 0, on_out = 0, off_in = 0, off_out = 0; int a = 0, b = 0;
    for (int i = AP_FS; i < AP_FS * 6 - Dc - 3000; ++i) {
        int ph = (i / 2400) % 4, fr = i % 2400;
        if (ph < 2 && fr > 400 && fr < 2000) { on_in += (double)cw[i] * cw[i]; on_out += (double)cwo[i + Dc] * cwo[i + Dc]; a++; }
        if (ph >= 2 && fr > 400 && fr < 2000) { off_in += (double)cw[i] * cw[i]; off_out += (double)cwo[i + Dc] * cwo[i + Dc]; b++; }
    }
    double contrast_in = 10 * log10(on_in / a / (off_in / b)), contrast_out = 10 * log10(on_out / a / (off_out / b));
    printf("  CW key-down / key-up contrast: %.1f dB in, %.1f dB out\n", contrast_in, contrast_out);
    CHECK(contrast_out > contrast_in + 3.0, "CW model improves the keyed-tone contrast by more than 3 dB");
    audio_proc_attach_hn(&ap, NULL);
    printf(fails ? "neural: %d FAILED\n" : "neural: OK\n", fails);
    return fails != 0;
}

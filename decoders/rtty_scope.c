#include "rtty_scope.h"
#include <math.h>

void rtty_scope_init(rtty_scope_t *s)
{
    for (int i = 0; i < RSC_N; ++i) { s->ring[i] = 0; s->win[i] = 0.5f - 0.5f * cosf(6.2831853f * (float)i / (float)RSC_N); }
    for (int k = 0; k < RSC_N / 2; ++k) { s->tw_c[k] = cosf(6.2831853f * (float)k / (float)RSC_N); s->tw_s[k] = -sinf(6.2831853f * (float)k / (float)RSC_N); }
    s->pos = s->count = 0; s->since = 0; s->ready = true;
}

static void fft(rtty_scope_t *s)                         /* in place, radix 2, decimation in time */
{
    float *re = s->re, *im = s->im;
    for (unsigned i = 1, j = 0; i < RSC_N; ++i) {
        unsigned bit = RSC_N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (unsigned len = 2; len <= RSC_N; len <<= 1) {
        const unsigned half = len >> 1, step = RSC_N / len;
        for (unsigned i = 0; i < RSC_N; i += len)
            for (unsigned k = 0; k < half; ++k) {
                const float wr = s->tw_c[k * step], wi = s->tw_s[k * step];
                const unsigned a = i + k, b = a + half;
                const float xr = re[b] * wr - im[b] * wi, xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr; im[b] = im[a] - xi; re[a] += xr; im[a] += xi;
            }
    }
}

bool rtty_scope_push(rtty_scope_t *s, const float *x, int n, float fs, float centre_hz, float span_hz, float *cols)
{
    bool out = false;
    for (int i = 0; i < n; ++i) {
        s->ring[s->pos] = x[i]; s->pos = (s->pos + 1) % RSC_N;
        if (s->count < RSC_N) s->count++;
        if (++s->since < RSC_HOP || s->count < RSC_N) continue;
        s->since = 0;
        for (int k = 0; k < RSC_N; ++k) { s->re[k] = s->ring[(s->pos + (uint32_t)k) % RSC_N] * s->win[k]; s->im[k] = 0; }
        fft(s);
        const float norm = 1.0f / (RSC_N * 0.25f);       /* Hann coherent gain 0.5, and N/2 for a real sine */
        const float bin_hz = fs / RSC_N, lo = centre_hz - span_hz * 0.5f, hpc = span_hz / RSC_COLS;
        for (int c = 0; c < RSC_COLS; ++c) {
            const float p = (lo + ((float)c + 0.5f) * hpc) / bin_hz;
            int b = (int)p; float fr = p - (float)b;
            if (b < 1) { b = 1; fr = 0; }
            if (b > RSC_N / 2 - 2) { b = RSC_N / 2 - 2; fr = 1; }
            const float m0 = sqrtf(s->re[b] * s->re[b] + s->im[b] * s->im[b]), m1 = sqrtf(s->re[b + 1] * s->re[b + 1] + s->im[b + 1] * s->im[b + 1]);
            const float m = (m0 + (m1 - m0) * fr) * norm;
            cols[c] = 20.0f * log10f(m + 1e-7f);
        }
        /* level relative to the noise: the median of the window sits at RSC_FLOOR_DB, so the picture does not depend on the audio level */
        int h[160] = { 0 };
        for (int c = 0; c < RSC_COLS; ++c) { int k = (int)(cols[c] + 150.0f); h[k < 0 ? 0 : k > 159 ? 159 : k]++; }
        int acc = 0, mk = 0;
        for (; mk < 160; ++mk) { acc += h[mk]; if (acc >= RSC_COLS / 2) break; }
        const float shift_db = RSC_FLOOR_DB - ((float)mk - 150.0f + 0.5f);
        for (int c = 0; c < RSC_COLS; ++c) cols[c] += shift_db;
        out = true;
    }
    return out;
}

/* sonde_iq.c — see sonde_iq.h. GPLv3 (part of the Malahit-DSP open firmware). */
#include "sonde_iq.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

_Static_assert(SONDE_IQ_TAPS % 8 == 0, "FIR unrolled by 4 over half the taps");

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 40; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* Kaiser low-pass, -6 dB at 16 kHz (half way between the 10 kHz passband edge and
 * the 22 kHz stopband edge that aliases onto -10 kHz at 32 kHz), beta for 60 dB.
 * Unity DC gain. Linear phase: the 23.5-sample (147 us) group delay is harmless. */
static void design(sonde_iq_t *s)
{
    const int n = SONDE_IQ_TAPS;
    const double fc = 16000.0 / SONDE_IQ_FS_IN, beta = 0.1102 * (60.0 - 8.7);
    const double mid = (n - 1) / 2.0, i0b = bessel_i0(beta);
    double g = 0.0, h[SONDE_IQ_TAPS];
    for (int k = 0; k < n; ++k) {
        double t = k - mid, r = t / (mid + 0.5);
        double sinc = sin(2.0 * M_PI * fc * t) / (M_PI * t);   /* t never 0 (n even) */
        h[k] = sinc * bessel_i0(beta * sqrt(1.0 - r * r)) / i0b;
        g += h[k];
    }
    for (int k = 0; k < n; ++k) s->h[k] = (float)(h[k] / g);
}

void sonde_iq_init(sonde_iq_t *s, sonde_iq_sample_t *ring, uint32_t ring_len)
{
    memset(s, 0, sizeof *s);
    s->nco_re = 1.0f;
    design(s);
    sonde_iq_set_shift(s, 0.0f);
    sonde_iq_set_gain(s, 4.0f);
    atomic_init(&s->head, 0u);
    atomic_init(&s->tail, 0u);
    atomic_init(&s->overruns, 0u);
    atomic_init(&s->clipped, 0u);
    sonde_iq_attach(s, ring, ring_len);
}

void sonde_iq_attach(sonde_iq_t *s, sonde_iq_sample_t *ring, uint32_t ring_len)
{
    if (ring_len & (ring_len - 1)) ring = NULL;           /* not a power of two */
    s->ring = ring;
    s->ring_mask = ring ? ring_len - 1 : 0;
    atomic_store_explicit(&s->head, 0u, memory_order_relaxed);
    atomic_store_explicit(&s->tail, 0u, memory_order_relaxed);
}

void sonde_iq_enable(sonde_iq_t *s, int on) { s->enabled = on != 0; }

void sonde_iq_set_shift(sonde_iq_t *s, float shift_hz)
{
    s->shift_hz = shift_hz;
    double w = -2.0 * M_PI * shift_hz / SONDE_IQ_FS_IN;
    s->step_re = (float)cos(w);
    s->step_im = (float)sin(w);
}

void sonde_iq_set_iq(sonde_iq_t *s, int iq_swap, int q_invert)
{
    s->iq_swap = iq_swap != 0;
    s->q_invert = q_invert != 0;
}

void sonde_iq_set_gain(sonde_iq_t *s, float gain) { s->out_scale = 32768.0f * gain; }

static inline int16_t sat16(float v, uint32_t *clip)
{
    /* clamp in float first (no UB on the conversion), round half away from 0;
     * no libm call (lrintf is not inlined on every toolchain) */
    if (v >= 32767.0f)  { (*clip)++; return 32767; }
    if (v <= -32767.0f) { (*clip)++; return -32767; }
    return (int16_t)(int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
}

void sonde_iq_process(sonde_iq_t *s, const int16_t *lr, size_t frames)
{
    if (!s->enabled || !s->ring) return;
    /* slot selection and Q sign folded into an index and a scale (no branches) */
    const int ii = s->iq_swap ? 0 : 1, qi = ii ^ 1;          /* I = R slot unless swapped */
    const float is = 1.0f / 32768.0f, qs = s->q_invert ? -is : is;
    const float sr = s->step_re, si = s->step_im, osc = s->out_scale;
    float nre = s->nco_re, nim = s->nco_im;
    int pos = s->pos, phase = s->phase, renorm = s->nco_renorm;
    uint32_t head = atomic_load_explicit(&s->head, memory_order_relaxed);
    const uint32_t tail = atomic_load_explicit(&s->tail, memory_order_acquire);
    const uint32_t mask = s->ring_mask;
    uint32_t drop = 0, clip = 0;
    const float *h = s->h;

    for (size_t i = 0; i < frames; ++i) {
        float in = lr[2 * i + ii] * is;
        float q  = lr[2 * i + qi] * qs;

        /* x * e^{-j w n} */
        float xr = in * nre - q * nim;
        float xi = in * nim + q * nre;
        float t = nre * sr - nim * si;
        nim = nre * si + nim * sr;
        nre = t;
        if (++renorm >= 1024) {
            float g = 1.0f / sqrtf(nre * nre + nim * nim);
            nre *= g; nim *= g; renorm = 0;
        }

        pos = (pos == 0) ? SONDE_IQ_TAPS - 1 : pos - 1;
        s->hr[pos] = s->hr[pos + SONDE_IQ_TAPS] = xr;
        s->hi[pos] = s->hi[pos + SONDE_IQ_TAPS] = xi;
        if (++phase < SONDE_IQ_DECIM) continue;
        phase = 0;

        /* symmetric taps: h[k] = h[47-k], 24 multiplies per rail, unrolled by 4 */
        const float *ar = &s->hr[pos], *ai = &s->hi[pos];
        const float *br = ar + SONDE_IQ_TAPS - 1, *bi = ai + SONDE_IQ_TAPS - 1;
        float yr0 = 0.0f, yr1 = 0.0f, yi0 = 0.0f, yi1 = 0.0f;
        for (int k = 0; k < SONDE_IQ_TAPS / 2; k += 4) {
            yr0 += h[k]     * (ar[k]     + br[-k]);
            yi0 += h[k]     * (ai[k]     + bi[-k]);
            yr1 += h[k + 1] * (ar[k + 1] + br[-k - 1]);
            yi1 += h[k + 1] * (ai[k + 1] + bi[-k - 1]);
            yr0 += h[k + 2] * (ar[k + 2] + br[-k - 2]);
            yi0 += h[k + 2] * (ai[k + 2] + bi[-k - 2]);
            yr1 += h[k + 3] * (ar[k + 3] + br[-k - 3]);
            yi1 += h[k + 3] * (ai[k + 3] + bi[-k - 3]);
        }
        float yr = yr0 + yr1, yi = yi0 + yi1;

        if (head - tail > mask) { drop++; continue; }    /* full: drop the newest */
        sonde_iq_sample_t o = { sat16(yr * osc, &clip), sat16(yi * osc, &clip) };
        s->ring[head & mask] = o;
        head++;
    }
    s->nco_re = nre; s->nco_im = nim; s->nco_renorm = renorm;
    s->pos = pos; s->phase = phase;
    atomic_store_explicit(&s->head, head, memory_order_release);
    if (drop) atomic_fetch_add_explicit(&s->overruns, drop, memory_order_relaxed);
    if (clip) atomic_fetch_add_explicit(&s->clipped, clip, memory_order_relaxed);
}

uint32_t sonde_iq_available(sonde_iq_t *s)
{
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&s->tail, memory_order_relaxed);
    return h - t;
}

size_t sonde_iq_read(sonde_iq_t *s, sonde_iq_sample_t *dst, size_t max)
{
    if (!s->ring) return 0;
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&s->tail, memory_order_relaxed);
    size_t n = h - t;
    if (n > max) n = max;
    for (size_t i = 0; i < n; ++i) dst[i] = s->ring[(t + i) & s->ring_mask];
    atomic_store_explicit(&s->tail, t + (uint32_t)n, memory_order_release);
    return n;
}

void sonde_iq_flush(sonde_iq_t *s)
{
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    atomic_store_explicit(&s->tail, h, memory_order_release);
}

uint32_t sonde_iq_take_overruns(sonde_iq_t *s)
{
    return atomic_exchange_explicit(&s->overruns, 0u, memory_order_relaxed);
}

uint32_t sonde_iq_take_clipped(sonde_iq_t *s)
{
    return atomic_exchange_explicit(&s->clipped, 0u, memory_order_relaxed);
}

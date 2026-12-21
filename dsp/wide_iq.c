/* wide_iq.c — see wide_iq.h. GPLv3 (part of the Malahit-DSP open firmware). */
#include "wide_iq.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void wide_iq_init(wide_iq_t *s, wide_iq_sample_t *ring, uint32_t ring_len)
{
    memset(s, 0, sizeof *s);
    s->nco_re = 1.0f;
    wide_iq_set_shift(s, 0.0f);
    atomic_init(&s->head, 0u);
    atomic_init(&s->tail, 0u);
    atomic_init(&s->overruns, 0u);
    atomic_init(&s->clipped, 0u);
    wide_iq_attach(s, ring, ring_len);
}

void wide_iq_attach(wide_iq_t *s, wide_iq_sample_t *ring, uint32_t ring_len)
{
    if (ring_len == 0 || (ring_len & (ring_len - 1))) ring = NULL;   /* not a power of two */
    s->ring = ring;
    s->ring_mask = ring ? ring_len - 1 : 0;
    atomic_store_explicit(&s->head, 0u, memory_order_relaxed);
    atomic_store_explicit(&s->tail, 0u, memory_order_relaxed);
}

void wide_iq_enable(wide_iq_t *s, int on) { s->enabled = on != 0; }

void wide_iq_set_shift(wide_iq_t *s, float shift_hz)
{
    s->shift_hz = shift_hz;
    double w = -2.0 * M_PI * shift_hz / WIDE_IQ_FS;
    s->step_re = (float)cos(w);
    s->step_im = (float)sin(w);
    s->nco_on = shift_hz != 0.0f;
}

void wide_iq_set_iq(wide_iq_t *s, int iq_swap, int q_invert)
{
    s->iq_swap = iq_swap != 0;
    s->q_invert = q_invert != 0;
}

static inline int16_t sat16(float v, uint32_t *clip)
{
    if (v >= 32767.0f)  { (*clip)++; return 32767; }
    if (v <= -32767.0f) { (*clip)++; return -32767; }
    return (int16_t)(int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
}

void wide_iq_process(wide_iq_t *s, const int16_t *lr, size_t frames)
{
    if (!s->enabled || !s->ring) return;
    const int ii = s->iq_swap ? 0 : 1, qi = ii ^ 1;          /* I = R slot unless swapped */
    const int qneg = s->q_invert;
    uint32_t head = atomic_load_explicit(&s->head, memory_order_relaxed);
    const uint32_t tail = atomic_load_explicit(&s->tail, memory_order_acquire);
    const uint32_t mask = s->ring_mask;
    uint32_t room = mask + 1 - (head - tail);
    size_t n = frames, drop = 0;
    if (n > room) { drop = n - room; n = room; }             /* full: drop the newest */
    wide_iq_sample_t *ring = s->ring;

    if (!s->nco_on) {
        for (size_t i = 0; i < n; ++i) {
            int16_t q = lr[2 * i + qi];
            if (qneg) q = (int16_t)(q == -32768 ? 32767 : -q);
            wide_iq_sample_t o = { lr[2 * i + ii], q };
            ring[(head + (uint32_t)i) & mask] = o;
        }
    } else {
        const float sr = s->step_re, si = s->step_im, qs = qneg ? -1.0f : 1.0f;
        float nre = s->nco_re, nim = s->nco_im;
        int renorm = s->nco_renorm;
        uint32_t clip = 0;
        for (size_t i = 0; i < n; ++i) {
            float in = lr[2 * i + ii];
            float q  = lr[2 * i + qi] * qs;
            float xr = in * nre - q * nim;
            float xi = in * nim + q * nre;
            float t = nre * sr - nim * si;
            nim = nre * si + nim * sr;
            nre = t;
            if (++renorm >= 1024) {
                float g = 1.0f / sqrtf(nre * nre + nim * nim);
                nre *= g; nim *= g; renorm = 0;
            }
            wide_iq_sample_t o = { sat16(xr, &clip), sat16(xi, &clip) };
            ring[(head + (uint32_t)i) & mask] = o;
        }
        /* the NCO keeps running over dropped frames so the phase stays continuous */
        for (size_t i = 0; i < drop; ++i) {
            float t = nre * sr - nim * si;
            nim = nre * si + nim * sr;
            nre = t;
        }
        s->nco_re = nre; s->nco_im = nim; s->nco_renorm = renorm;
        if (clip) atomic_fetch_add_explicit(&s->clipped, clip, memory_order_relaxed);
    }
    atomic_store_explicit(&s->head, head + (uint32_t)n, memory_order_release);
    if (drop) atomic_fetch_add_explicit(&s->overruns, (unsigned)drop, memory_order_relaxed);
}

uint32_t wide_iq_available(wide_iq_t *s)
{
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&s->tail, memory_order_relaxed);
    return h - t;
}

size_t wide_iq_read(wide_iq_t *s, int16_t *iq, size_t max)
{
    if (!s->ring) return 0;
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&s->tail, memory_order_relaxed);
    size_t n = h - t;
    if (n > max) n = max;
    for (size_t i = 0; i < n; ++i) {
        wide_iq_sample_t v = s->ring[(t + (uint32_t)i) & s->ring_mask];
        iq[2 * i] = v.re;
        iq[2 * i + 1] = v.im;
    }
    atomic_store_explicit(&s->tail, t + (uint32_t)n, memory_order_release);
    return n;
}

void wide_iq_flush(wide_iq_t *s)
{
    uint32_t h = atomic_load_explicit(&s->head, memory_order_acquire);
    atomic_store_explicit(&s->tail, h, memory_order_release);
}

uint32_t wide_iq_take_overruns(wide_iq_t *s)
{
    return atomic_exchange_explicit(&s->overruns, 0u, memory_order_relaxed);
}

uint32_t wide_iq_take_clipped(wide_iq_t *s)
{
    return atomic_exchange_explicit(&s->clipped, 0u, memory_order_relaxed);
}

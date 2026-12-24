/* ap_hamnoise.c — neural noise reduction around HamNoise v2. See ap_hamnoise.h. */
#include "ap_hamnoise.h"
#include "ap_hamnoise_net.h"
#include "denoise_audio.h"               /* STFT analysis / synthesis of HamNoise v2 */
#include <math.h>
#include <string.h>

_Static_assert(AP_HN_HOP == DENOISE_HOP_LENGTH, "hop");
_Static_assert(AP_HN_MDLY == DENOISE_HOP_LENGTH, "model delay");
_Static_assert(AP_HN_BLK * 3 == AP_HN_HOP * 5, "16 kHz block = 9.6 kHz hop");
_Static_assert(AP_HN_HD * 3 >= AP_HN_TAPS && AP_HN_HU * 5 >= AP_HN_TAPS, "polyphase history");
_Static_assert(AP_HN_HD % 4 == 0 && AP_HN_HU % 4 == 0, "dot() takes multiples of 4");
_Static_assert((AP_HN_BLK * 3 + (AP_HN_TAPS - 1) + AP_HN_MDLY * 5) == AP_HN_DELAY * 3, "whole delay");
#if COOEE_CNR
_Static_assert(CNR_FS == 9600 && CNR_HOP * 5 == 160 * 3 && CNR_DELAY <= AP_HN_MDLY_MAX, "voice network sizes");
_Static_assert((160 * 3 + (AP_HN_TAPS - 1) + CNR_DELAY * 5) == AP_HN_DELAY * 3, "the voice network keeps the latency");
#endif

#define FS_LO        9600.0f
#define LP_FC        4200.0f        /* prototype cut-off at 48 kHz */
#define LP_BETA      6.0f           /* Kaiser window */
#ifndef AP_HN_TARGET
#define AP_HN_TARGET 0.005f         /* normalised RMS (-46 dBFS): host tests (test_audio_proc)
                                     * gain most at <= 0.01 and lose 2-6 dB at 0.1..0.4 */
#endif
#define PW_TAU_S     1.0f           /* power smoother */
#define G_TAU_S      0.05f          /* per-sample gain smoother */
#define G_MIN        0.001f
#define G_MAX        1000.0f

static denoise_stream_t *ST(ap_hn_t *h) { return (denoise_stream_t *)(void *)h->stream; }

static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 40; ++k) { t *= (x / (2.0 * k)) * (x / (2.0 * k)); s += t; if (t < 1e-12 * s) break; }
    return s;
}

int ap_hn_init(ap_hn_t *h)
{
    memset(h, 0, sizeof *h);
    if (sizeof(denoise_stream_t) > sizeof h->stream) return -1;
#if COOEE_CNR
    if (ap_cnr_init(&h->cnr)) return -1;
#endif
    const int L = AP_HN_TAPS;
    const double mid = (L - 1) / 2.0, fc = LP_FC / 48000.0, i0b = bessel_i0(LP_BETA);
    double hp[AP_HN_TAPS], sum = 0.0;
    for (int k = 0; k < L; ++k) {
        double t = k - mid, r = t / mid;
        double s = t == 0.0 ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t);
        double w = bessel_i0(LP_BETA * sqrt(fmax(0.0, 1.0 - r * r))) / i0b;
        hp[k] = s * w; sum += s * w;
    }
    /* polyphase banks: phase p, tap j multiplies the sample j - (len - 1) back from the
     * newest, so each output is a plain forward dot product */
    for (int p = 0; p < 3; ++p)
        for (int j = 0; j < AP_HN_HD; ++j) {
            int k = p + 3 * (AP_HN_HD - 1 - j);
            h->dn[p][j] = k < L ? (float)(3.0 * hp[k] / sum) : 0.0f;
        }
    for (int p = 0; p < 5; ++p)
        for (int j = 0; j < AP_HN_HU; ++j) {
            int k = p + 5 * (AP_HN_HU - 1 - j);
            h->up[p][j] = k < L ? (float)(5.0 * hp[k] / sum) : 0.0f;
        }
    h->wet = 1.0f;
    h->model = AP_HN_VOICE;
    ap_hn_reset(h);
    return 0;
}

#define CNR_IN_GAIN 1.0f

static int use_cnr(const ap_hn_t *h)
{
#if COOEE_CNR
    return h->model == AP_HN_VOICE;
#else
    (void)h; return 0;
#endif
}

void ap_hn_reset(ap_hn_t *h)
{
    denoise_stream_init(ST(h));
#if COOEE_CNR
    ap_cnr_reset(&h->cnr);
#endif
    if (use_cnr(h)) { h->blk = 160; h->hop = 96; h->mdly = AP_HN_MDLY_MAX; }
    else            { h->blk = AP_HN_BLK; h->hop = AP_HN_HOP; h->mdly = AP_HN_MDLY; }
    h->pending = 0;
    memset(h->inq, 0, sizeof h->inq); memset(h->outq, 0, sizeof h->outq); h->k = 0;
    memset(h->hd, 0, sizeof h->hd); memset(h->hu, 0, sizeof h->hu);
    memset(h->dry, 0, sizeof h->dry);
    for (int i = 0; i < AP_HN_MDLY_MAX + AP_HN_HOP_MAX; ++i) h->gd[i] = 1.0f;
    h->pw = AP_HN_TARGET * AP_HN_TARGET; h->g = 1.0f;
}

void ap_hn_set(ap_hn_t *h, ap_hn_model_t model, float wet)
{
    if (model != h->model) { h->model = model; ap_hn_reset(h); }
    h->wet = wet < 0.0f ? 0.0f : (wet > 1.0f ? 1.0f : wet);
}

static float dot(const float *a, const float *b, int n)   /* n a multiple of 4 */
{
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    for (int i = 0; i < n; i += 4) {
        s0 += a[i] * b[i]; s1 += a[i + 1] * b[i + 1]; s2 += a[i + 2] * b[i + 2]; s3 += a[i + 3] * b[i + 3];
    }
    return (s0 + s1) + (s2 + s3);
}

/* one hop at 9.6 kHz through the STFT and the network: the steps of HamNoise's
 * denoise_stream_process_hop (third_party/hamnoise/src/denoise_audio.c, MIT, e04) with
 * the int8 network (ap_hamnoise_net.c) in place of the float one. The frame is the
 * oldest 256 of the 288 samples buffered, so the output is one hop late. */
static void hn_hop(ap_hn_t *h, const float *in, float *out)
{
    denoise_stream_t *s = ST(h);
    memcpy(s->input_fifo + s->buffered, in, AP_HN_HOP * sizeof(float));
    s->buffered += AP_HN_HOP;
    if (s->buffered < DENOISE_FFT_LENGTH) { memset(out, 0, AP_HN_HOP * sizeof(float)); return; }
    denoise_analyze_frame(s, s->input_fifo, s->magnitude, s->features);
#if COOEE_HN
    if (h->model != AP_HN_BYPASS)
        ap_hn_net_step(ap_hn_q8_cw, &s->gru, s->features, s->gains);   /* only CW comes here: voice is ap_cnr */
    else
#endif
        for (int i = 0; i < DENOISE_INPUT_BINS; ++i) s->gains[i] = 1.0f;
    denoise_synthesize_frame(s, s->gains, h->fo);
    for (int i = 0; i < DENOISE_FFT_LENGTH; ++i) {
        s->ola[i] += h->fo[i];
        s->ola_norm[i] += s->window[i] * s->window[i];
    }
    for (int i = 0; i < AP_HN_HOP; ++i) out[i] = s->ola_norm[i] > 1e-8f ? s->ola[i] / s->ola_norm[i] : 0.0f;
    const int keep = DENOISE_FFT_LENGTH - AP_HN_HOP;
    memmove(s->ola, s->ola + AP_HN_HOP, keep * sizeof(float));
    memmove(s->ola_norm, s->ola_norm + AP_HN_HOP, keep * sizeof(float));
    memset(s->ola + keep, 0, AP_HN_HOP * sizeof(float));
    memset(s->ola_norm + keep, 0, AP_HN_HOP * sizeof(float));
    s->buffered -= AP_HN_HOP;
    memmove(s->input_fifo, s->input_fifo + AP_HN_HOP, s->buffered * sizeof(float));
}

/* first half of a block: h->inq (blk at 16 kHz) down to 9.6 kHz, normalised, into z (hop) */
static void hn_down(ap_hn_t *h, float *z)
{
    float *buf = h->buf;
    const int blk = h->blk, hop = h->hop, mdly = h->mdly;

    /* 16 -> 9.6 kHz: up 3 (zero stuffing), low-pass at 48 kHz, down 5 */
    memcpy(buf, h->hd, sizeof h->hd);
    memcpy(buf + AP_HN_HD, h->inq, blk * sizeof(float));
    memcpy(h->hd, buf + blk, sizeof h->hd);
    for (int m = 0; m < hop; ++m) {
        int t = 5 * m, p = t % 3;
        z[m] = dot(h->dn[p], buf + AP_HN_HD + (t - p) / 3 - (AP_HN_HD - 1), AP_HN_HD);
    }

    /* level normaliser, per-sample gain kept for the way back. The voice network has its
     * own (slow, per frame) and does better without this one: a fixed gain for it. */
    if (use_cnr(h)) {
        for (int m = 0; m < hop; ++m) { z[m] *= CNR_IN_GAIN; h->dry[mdly + m] = z[m]; h->gd[mdly + m] = CNR_IN_GAIN; }
        return;
    }
    float ms = 0.0f;
    for (int m = 0; m < hop; ++m) ms += z[m] * z[m];
    ms /= (float)hop;
    h->pw += (1.0f - expf(-(float)hop / (PW_TAU_S * FS_LO))) * (ms - h->pw);
    float gt = AP_HN_TARGET / sqrtf(h->pw + 1e-20f);
    gt = gt < G_MIN ? G_MIN : (gt > G_MAX ? G_MAX : gt);
    const float ga = 1.0f / (G_TAU_S * FS_LO);
    for (int m = 0; m < hop; ++m) {
        h->g += ga * (gt - h->g);
        z[m] *= h->g;
        h->dry[mdly + m] = z[m];
        h->gd[mdly + m] = h->g;
    }
}

/* second half: the model's output y (hop, mdly late) mixed with the dry signal at the
 * normalised level, the gain undone, up to 16 kHz into h->outq */
static void hn_up(ap_hn_t *h, const float *y)
{
    float *ub = h->ub;
    const int blk = h->blk, hop = h->hop, mdly = h->mdly;
    memcpy(ub, h->hu, sizeof h->hu);
    for (int m = 0; m < hop; ++m) {
        float d = h->dry[m];
        ub[AP_HN_HU + m] = (d + h->wet * (y[m] - d)) / h->gd[m];
    }
    memmove(h->dry, h->dry + hop, mdly * sizeof(float));
    memmove(h->gd, h->gd + hop, mdly * sizeof(float));
    memcpy(h->hu, ub + hop, AP_HN_HU * sizeof(float));

    /* 9.6 -> 16 kHz: up 5, low-pass at 48 kHz, down 3 */
    for (int n = 0; n < blk; ++n) {
        int t = 3 * n, p = t % 5;
        h->outq[n] = dot(h->up[p], ub + AP_HN_HU + (t - p) / 5 - (AP_HN_HU - 1), AP_HN_HU);
    }
}

/* a block boundary. HamNoise (CW, bypass): the whole hop now. The voice network: finish
 * the hop started at the last boundary and play it, then start this one; its slices run
 * during the next block (ap_hn_process), so the voice path is one block later. */
static void hn_block(ap_hn_t *h)
{
    float z[AP_HN_HOP_MAX], y[AP_HN_HOP_MAX];
#if COOEE_CNR
    if (use_cnr(h)) {
        if (h->pending) { ap_cnr_work(&h->cnr, CNR_STEPS); hn_up(h, h->cnr.out); }
        hn_down(h, z);
        ap_cnr_begin(&h->cnr, z);
        h->pending = 1;
        return;
    }
#endif
    hn_down(h, z);
    hn_hop(h, z, y);
    hn_up(h, y);
}

int ap_hn_delay(const ap_hn_t *h)
{
    return use_cnr(h) ? AP_HN_DELAY + h->blk : AP_HN_DELAY;
}

void ap_hn_process(ap_hn_t *h, float *x, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        float o = h->outq[h->k];
        h->inq[h->k] = x[i];
        x[i] = o;
        if (++h->k == h->blk) { hn_block(h); h->k = 0; }
    }
#if COOEE_CNR
    /* the voice hop's slices, spread so the hop is done by 3/4 of the block */
    if (h->pending) {
        int want = (CNR_STEPS * h->k * 4 + 3 * h->blk - 1) / (3 * h->blk);
        if (want > CNR_STEPS) want = CNR_STEPS;
        if (want > h->cnr.step) ap_cnr_work(&h->cnr, want - h->cnr.step);
    }
#endif
}

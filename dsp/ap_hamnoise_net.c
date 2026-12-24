/* ap_hamnoise_net.c — HamNoise v2 network with int8 weights. See ap_hamnoise_net.h.
 * Layers follow third_party/hamnoise/src/denoise_gru.c (MIT, (c) 2026 e04). */
#include "ap_hamnoise_net.h"
#include "ap_hamnoise_q8.h"
#include <math.h>
#include <string.h>
#if defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>
#endif

const ap_hn_q8_model_t *const ap_hn_q8_cw = &k_hn_cw;

static float sigm(float x)
{
    if (x >= 0.0f) { float z = expf(-x); return 1.0f / (1.0f + z); }
    float z = expf(x);
    return z / (1.0f + z);
}

static void layer_norm(const float *x, const float *w, const float *b, int n, float eps, float *y)
{
    float mean = 0.0f, var = 0.0f;
    for (int i = 0; i < n; ++i) mean += x[i];
    mean /= (float)n;
    for (int i = 0; i < n; ++i) { float c = x[i] - mean; var += c * c; }
    float k = 1.0f / sqrtf(var / (float)n + eps);
    for (int i = 0; i < n; ++i) y[i] = (x[i] - mean) * k * w[i] + b[i];
}

#define XMAX 132                         /* longest input (129) rounded up to 4 */

/* y[r] = scale[r] * sum q[r][c] x[c] + bias[r]. The input is quantised to int16 (one
 * scale for the vector) and the sums are exact int32: on the M7 two multiply-adds per
 * SMLAD, four weights per word; the plain C path gives the same integers. */
static void linear_q8(const int8_t *q, const float *s, const float *bias, const float *x, int rows, int cols, float *y)
{
    int16_t xq[XMAX];
    float mx = 0.0f;
    for (int c = 0; c < cols; ++c) { float a = fabsf(x[c]); if (a > mx) mx = a; }
    if (!(mx > 0.0f)) { for (int r = 0; r < rows; ++r) y[r] = bias[r]; return; }
    const float inv = 32767.0f / mx, sx = mx / 32767.0f;
    for (int c = 0; c < cols; ++c) { float v = x[c] * inv; xq[c] = (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f); }
    const int n4 = cols & ~3;
#if defined(__ARM_FEATURE_DSP)
    uint32_t P[XMAX / 2];                /* per 4 inputs: (x0, x2), (x1, x3) as int16 pairs */
    for (int g = 0; g < n4 / 4; ++g) {
        P[2 * g]     = (uint16_t)xq[4 * g]     | (uint32_t)(uint16_t)xq[4 * g + 2] << 16;
        P[2 * g + 1] = (uint16_t)xq[4 * g + 1] | (uint32_t)(uint16_t)xq[4 * g + 3] << 16;
    }
#endif
    for (int r = 0; r < rows; ++r) {
        const int8_t *w = q + r * cols;
        int32_t acc = 0;
#if defined(__ARM_FEATURE_DSP)
        for (int g = 0; g < n4 / 4; ++g) {
            uint32_t wv;
            memcpy(&wv, w + 4 * g, 4);   /* bytes w0 w1 w2 w3 */
            acc = __smlad(__sxtb16(wv), P[2 * g], acc);                 /* w0 x0 + w2 x2 */
            acc = __smlad(__sxtb16((wv >> 8) | (wv << 24)), P[2 * g + 1], acc);   /* w1 x1 + w3 x3 */
        }
#else
        for (int c = 0; c < n4; ++c) acc += w[c] * xq[c];
#endif
        for (int c = n4; c < cols; ++c) acc += w[c] * xq[c];
        y[r] = s[r] * sx * (float)acc + bias[r];
    }
}

void ap_hn_net_step(const ap_hn_q8_model_t *m, denoise_gru_state_t *st, const float *features, float *gains)
{
    const int H = DENOISE_HIDDEN_SIZE, B = DENOISE_INPUT_BINS;
    layer_norm(features, m->in_w, m->in_b, B, m->eps, st->input_norm);
    const float *gin = st->input_norm;
    int nin = B;
    if (m->num_bands) {
        const int8_t *q = m->band_q;
        int xo = 0, yo = 0;
        for (uint32_t b = 0; b < m->num_bands; ++b) {
            int wd = m->band_widths[b], em = m->band_embeds[b];
            linear_q8(q, m->band_s + yo, m->band_b + yo, st->input_norm + xo, em, wd, st->encoded + yo);
            for (int i = 0; i < em; ++i) { float v = st->encoded[yo + i]; st->encoded[yo + i] = v * sigm(v); }   /* SiLU */
            q += wd * em; xo += wd; yo += em;
        }
        gin = st->encoded; nin = (int)m->encoder_size;
    }
    linear_q8(m->ih_q, m->ih_s, m->ih_b, gin, 3 * H, nin, st->gates_ih);
    linear_q8(m->hh_q, m->hh_s, m->hh_b, st->hidden, 3 * H, H, st->gates_hh);
    for (int i = 0; i < H; ++i) {                /* PyTorch GRU: reset, update, new */
        float r = sigm(st->gates_ih[i] + st->gates_hh[i]);
        float z = sigm(st->gates_ih[H + i] + st->gates_hh[H + i]);
        float n = tanhf(st->gates_ih[2 * H + i] + r * st->gates_hh[2 * H + i]);
        st->next_hidden[i] = (1.0f - z) * n + z * st->hidden[i];
    }
    memcpy(st->hidden, st->next_hidden, sizeof st->hidden);
    layer_norm(st->hidden, m->out_w, m->out_b, H, m->eps, st->output_norm);
    linear_q8(m->fc1_q, m->fc1_s, m->fc1_b, st->output_norm, H, H, st->fc1);
    for (int i = 0; i < H; ++i) st->fc1[i] *= sigm(st->fc1[i]);                                     /* SiLU */
    linear_q8(m->fc2_q, m->fc2_s, m->fc2_b, st->fc1, B, H, st->logits);
    for (int i = 0; i < B; ++i) gains[i] = sigm(st->logits[i]) * m->max_gain;
}

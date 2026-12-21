/* noise_blanker.c — see noise_blanker.h. */
#include "noise_blanker.h"
#include <string.h>

#define NB_AVG_ALPHA (1.0f / 2048.0f)               /* 12.8 ms at 160 kHz */
#define NB_WARM      2048

static const struct { int pre, post, interp; } k_cfg[NB_NCONFIG] = {
    { 2, 6, 0 }, { 4, 24, 0 }, { 2, 6, 1 }, { 4, 24, 1 }, { 2, 6, 2 }, { 4, 24, 2 },
};

void nb_init(nb_t *nb)
{
    memset(nb, 0, sizeof *nb);
    nb_set(nb, 0, 6.0f, 1);
}

void nb_set(nb_t *nb, int on, float thresh, int config)
{
    if (thresh < NB_THRESH_MIN) thresh = NB_THRESH_MIN;
    if (thresh > NB_THRESH_MAX) thresh = NB_THRESH_MAX;
    if (config < 1) config = 1;
    if (config > NB_NCONFIG) config = NB_NCONFIG;
    nb->on = on; nb->thresh = thresh; nb->th2 = thresh * thresh; nb->config = config;
    nb->pre = k_cfg[config - 1].pre; nb->post = k_cfg[config - 1].post;
    nb->interp = k_cfg[config - 1].interp;
}

static inline int16_t sat16(float v)
{
    v += v >= 0.0f ? 0.5f : -0.5f;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

void nb_process_iq16(nb_t *nb, int16_t *lr, size_t frames)
{
    int pos = nb->pos;
    for (size_t i = 0; i < frames; ++i) {
        const float q = lr[2 * i], in = lr[2 * i + 1];
        /* oldest sample leaves the delay line */
        float outr = nb->dr[pos], outi = nb->di[pos];
        int m = nb->mark[pos];

        /* detect on the newest sample */
        int mk = 0;
        if (nb->on) {
            const float p = in * in + q * q;
            const float trig = nb->th2 * nb->avg;
            if (nb->warm >= NB_WARM && p > trig) {
                if (nb->post_cnt == 0) nb->pulses++;
                mk = 1; nb->post_cnt = nb->post;
                for (int j = 1; j <= nb->pre; ++j) nb->mark[(pos - j + NB_DELAY) % NB_DELAY] = 1;
            } else if (nb->post_cnt > 0) { mk = 1; nb->post_cnt--; }
            nb->avg += NB_AVG_ALPHA * ((nb->warm >= NB_WARM && p > trig ? trig : p) - nb->avg);
            if (nb->warm < NB_WARM) nb->warm++;
        }
        nb->dr[pos] = in; nb->di[pos] = q; nb->mark[pos] = (uint8_t)mk;
        /* buffer, oldest first after the slot just written: pos+1 .. pos+D-1, pos */

        if (m && nb->on) {
            nb->blanked++;
            if (!nb->interp) { outr = 0.0f; outi = 0.0f; }
            else {
                if (nb->gap_left == 0) {
                    int k;
                    for (k = 1; k <= NB_DELAY; ++k) if (!nb->mark[(pos + k) % NB_DELAY]) break;
                    if (k <= NB_DELAY) {
                        int t = (pos + k) % NB_DELAY;
                        nb->sr = (nb->dr[t] - nb->last_r) / (float)(k + 1);
                        nb->si = (nb->di[t] - nb->last_i) / (float)(k + 1);
                        nb->ir = nb->last_r; nb->ii = nb->last_i;
                        nb->gap_left = k;
                        nb->cub = 0;
                        if (nb->interp == 2) {                  /* Hermite: ends and slopes from the good samples around the gap */
                            const int t2 = (t + 1) % NB_DELAY;
                            const int ok2 = k < NB_DELAY && !nb->mark[t2];
                            const float tw = k + 1 <= 10 ? 1.0f : 10.0f / (float)(k + 1);   /* long gap: trust the (noisy) slopes less */
                            nb->cub = 1; nb->gap_n = k + 1; nb->gap_j = 0;
                            nb->c0r = nb->last_r; nb->c0i = nb->last_i; nb->c1r = nb->dr[t]; nb->c1i = nb->di[t];
                            nb->m0r = tw * (nb->last_r - nb->prev_r); nb->m0i = tw * (nb->last_i - nb->prev_i);
                            nb->m1r = ok2 ? tw * (nb->dr[t2] - nb->dr[t]) : nb->m0r; nb->m1i = ok2 ? tw * (nb->di[t2] - nb->di[t]) : nb->m0i;
                        }
                    } else {                    /* burst longer than the look-ahead */
                        nb->sr = -nb->last_r / 8.0f; nb->si = -nb->last_i / 8.0f;
                        nb->ir = nb->last_r; nb->ii = nb->last_i;
                        nb->gap_left = 8; nb->cub = 0;   /* ramp to zero, then re-scan */
                    }
                }
                if (nb->cub) {
                    const float N = (float)nb->gap_n, s = (float)(++nb->gap_j) / N, s2 = s * s, s3 = s2 * s;
                    const float h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
                    nb->ir = h00 * nb->c0r + h10 * N * nb->m0r + h01 * nb->c1r + h11 * N * nb->m1r;
                    nb->ii = h00 * nb->c0i + h10 * N * nb->m0i + h01 * nb->c1i + h11 * N * nb->m1i;
                    nb->gap_left--;
                } else { nb->ir += nb->sr; nb->ii += nb->si; nb->gap_left--; }
                outr = nb->ir; outi = nb->ii;
            }
        } else if (nb->gap_left > 0) {          /* planned gap but sample is good: stop */
            nb->gap_left = 0;
        }
        nb->prev_r = nb->last_r; nb->prev_i = nb->last_i;
        nb->last_r = outr; nb->last_i = outi;
        lr[2 * i] = sat16(outi);
        lr[2 * i + 1] = sat16(outr);
        if (++pos == NB_DELAY) pos = 0;
    }
    nb->pos = pos;
}

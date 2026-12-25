/* ap_hamnoise_net.h — the HamNoise v2 network (band encoder, GRU, two dense layers)
 * with int8 weights. Derived from third_party/hamnoise/src/denoise_gru.c (MIT, (c) 2026
 * e04): the same layers and order; matrices are int8 with a float scale per output row
 * (tools/hamnoise_q8.py), everything else float. */
#ifndef AP_HAMNOISE_NET_H
#define AP_HAMNOISE_NET_H

#include <stdint.h>
#include "denoise_gru.h"                 /* DENOISE_* sizes, denoise_gru_state_t (scratch) */

typedef struct {
    float max_gain, eps;
    uint32_t num_bands, encoder_size;    /* band-split front end (voice); 0: none (CW) */
    const int16_t *band_widths, *band_embeds;
    const float *band_s; const int8_t *band_q; const float *band_b;
    const float *in_w, *in_b;            /* input layer norm */
    const float *ih_s; const int8_t *ih_q; const float *ih_b;   /* GRU [3H, in], gates r z n */
    const float *hh_s; const int8_t *hh_q; const float *hh_b;   /* GRU [3H, H] */
    const float *out_w, *out_b;          /* output layer norm */
    const float *fc1_s; const int8_t *fc1_q; const float *fc1_b;
    const float *fc2_s; const int8_t *fc2_q; const float *fc2_b;
} ap_hn_q8_model_t;

extern const ap_hn_q8_model_t *const ap_hn_q8_cw;   /* voice: the Cooee NR network (ap_cnr.c) */

/* one frame: features (log1p |X|, DENOISE_INPUT_BINS) -> gains; state->hidden carries over */
void ap_hn_net_step(const ap_hn_q8_model_t *m, denoise_gru_state_t *state,
                    const float *features, float *gains);

#endif

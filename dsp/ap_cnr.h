/* ap_cnr.h — Cooee NR: the voice noise-reduction network (a small causal band-split RNN)
 * trained by tools/nr_train for SSB voice at 9.6 kHz.
 *
 * Streaming: ap_cnr_hop takes 96 new samples (10 ms) and returns 96 finished ones,
 * CNR_DELAY samples late. Inside: 288-sample sqrt-Hann frames every hop, a level
 * normaliser, the network (int8 matrices, float everything else) giving a gain per bin
 * for 0..4 kHz, and overlap-add. tools/nr_train/stream_ref.py is the float
 * specification; host/test_cnr checks this code against it. */
#ifndef AP_CNR_H
#define AP_CNR_H

#include <stdint.h>
#include "ap_cnr_cfg.h"                  /* sizes of the exported model */

#define CNR_FS     9600
#define CNR_NFFT   288
#define CNR_HOP    96
#define CNR_NBIN   121                   /* modelled bins, 0..4 kHz */
#define CNR_DELAY  (CNR_NFFT - CNR_HOP)  /* output latency, samples */

#define CNR_STEPS  (2 + 2 * CNR_BLOCKS) /* slices of one hop: analysis + encoders, per
                                          * block the time and the band pass, decoders +
                                          * synthesis */

typedef struct {
    float inbuf[CNR_NFFT];               /* last NFFT input samples */
    float ola[CNR_NFFT];                 /* overlap-add accumulator */
    float ht[CNR_BLOCKS][CNR_K][CNR_N];  /* time GRU states, per block and band */
    float num, den;                      /* level normaliser */
    float X[CNR_NFFT + 2];               /* spectrum of the hop in progress, re/im pairs */
    float z[CNR_K][CNR_N];               /* band embeddings in progress */
    float g[CNR_NFFT / 2 + 1];           /* gains */
    float out[CNR_HOP];                  /* finished samples of the last completed hop */
    int   step;                          /* next slice, CNR_STEPS = done */
    uint8_t fft_mem[2][4096];            /* kiss_fftr forward / inverse configs */
    void *fwd, *inv;
} ap_cnr_t;

int  ap_cnr_init(ap_cnr_t *c);           /* 0, or -1 if the FFT configs do not fit */
void ap_cnr_reset(ap_cnr_t *c);

/* One hop in slices, so the work can be spread over several audio interrupts:
 * ap_cnr_begin (CNR_HOP new samples), then ap_cnr_work until it returns 0, then the
 * hop's CNR_HOP finished samples are in c->out (CNR_DELAY late). begin finishes any
 * hop still in progress first. */
void ap_cnr_begin(ap_cnr_t *c, const float *in);
int  ap_cnr_work(ap_cnr_t *c, int steps);   /* runs up to steps slices; returns slices left */
void ap_cnr_hop(ap_cnr_t *c, const float *in, float *out);   /* begin + all work + copy */
void ap_cnr_bench_parts(ap_cnr_t *c, uint32_t (*cyc)(void), uint32_t out[6]);   /* nrbench */


#endif

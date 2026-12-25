/* ap_hamnoise.h — neural noise reduction ("NR type: Neural") for the 16 kHz audio.
 *
 * Wraps HamNoise v2 (third_party/hamnoise, MIT, e04): a 64-unit GRU that predicts a
 * gain per bin of a 256-point STFT at 9.6 kHz (144-sample hop). Two models: CW (BW <=
 * 1 kHz) and voice, with int8 weights (ap_hamnoise_net.c, tools/hamnoise_q8.py; 103 KB).
 * Around the model:
 *
 *   16 kHz --(3/5 polyphase, 238-tap 48 kHz low-pass, 4.2 kHz)--> 9.6 kHz
 *     -> level normaliser (slow RMS to AP_HN_TARGET; the model has no gain invariance)
 *     -> model -> wet/dry mix with the dry signal delayed the model's 144 samples
 *     -> undo the normaliser gain -> (5/3 polyphase, same low-pass) -> 16 kHz
 *
 * Works in blocks of 240 input samples (one model hop); latency AP_HN_DELAY samples
 * at 16 kHz (35 ms). No allocation, fixed state, plain C.
 */
#ifndef AP_HAMNOISE_H
#define AP_HAMNOISE_H

#include <stdint.h>
#include <stddef.h>

#ifndef COOEE_HN
#define COOEE_HN 1                  /* 0: no network linked (make HN=0, NN=1): Neural = bypass */
#endif

#ifndef COOEE_CNR
#define COOEE_CNR COOEE_HN          /* voice: the Cooee NR network (dsp/ap_cnr.c) in place of HamNoise's */
#endif
#if COOEE_HN && !COOEE_CNR
#error "HamNoise's voice model is no longer linked: voice needs the Cooee NR network (COOEE_CNR=1)"
#endif
#if COOEE_CNR
#include "ap_cnr.h"
#endif

#define AP_HN_BLK        240        /* 16 kHz samples per HamNoise hop (the CW model) */
#define AP_HN_HOP        144        /* 9.6 kHz samples per HamNoise hop */
#define AP_HN_BLK_MAX    240        /* largest block of any model (the voice network: 160 / 96) */
#define AP_HN_HOP_MAX    144
#define AP_HN_MDLY_MAX   192        /* largest model latency (the voice network: CNR_DELAY) */
#define AP_HN_TAPS       238        /* 48 kHz prototype low-pass (TAPS - 1 a multiple of 3: the
                                     * whole delay comes to a whole number of 16 kHz samples) */
#define AP_HN_HD         80         /* down-path history, 16 kHz samples (ceil(TAPS / 3)) */
#define AP_HN_HU         48         /* up-path history, 9.6 kHz samples (ceil(TAPS / 5)) */
#define AP_HN_MDLY       144        /* model latency, 9.6 kHz samples (the stream frames the
                                     * oldest 256 of 288 buffered: one hop) */
#define AP_HN_DELAY      559        /* whole latency of the CW model, 16 kHz samples: (720 + 237 + 720) / 3
                                     * at 48 kHz; the voice network comes to the same plus one block
                                     * (its hops are computed in slices during the next block):
                                     * ap_hn_delay() */
#define AP_HN_STREAM_MEM 16384      /* bytes for the HamNoise stream state (checked at init) */

typedef enum { AP_HN_CW = 0, AP_HN_VOICE, AP_HN_BYPASS } ap_hn_model_t;

typedef struct {
    _Alignas(8) uint8_t stream[AP_HN_STREAM_MEM];   /* denoise_stream_t */
#if COOEE_CNR
    ap_cnr_t cnr;                   /* the voice network */
#endif
    int   blk, hop, mdly;           /* this model's block (16 kHz), hop and latency (9.6 kHz) */
    int   pending;                  /* a voice hop is being computed in slices */
    float inq[AP_HN_BLK_MAX], outq[AP_HN_BLK_MAX];   /* 16 kHz block in / finished block out */
    int   k;                        /* position in the current block */
    float hd[AP_HN_HD];             /* down-path input history */
    float hu[AP_HN_HU];             /* up-path input history */
    float dry[AP_HN_MDLY_MAX + AP_HN_HOP_MAX];  /* normalised dry signal, delayed mdly */
    float gd[AP_HN_MDLY_MAX + AP_HN_HOP_MAX];   /* normaliser gain per sample, same delay */
    float dn[3][AP_HN_HD];          /* down polyphase banks, taps reversed, x3 */
    float up[5][AP_HN_HU];          /* up polyphase banks, taps reversed, x5 */
    float buf[AP_HN_HD + AP_HN_BLK_MAX];    /* scratch (kept off the interrupt stack) */
    float ub[AP_HN_HU + AP_HN_HOP_MAX];
    float fo[256];                  /* synthesised frame */
    float pw, g;                    /* normaliser: smoothed power, gain */
    float wet;                      /* 0..1: share of the model output */
    ap_hn_model_t model;
} ap_hn_t;

/* Returns 0, or -1 if the stream state does not fit AP_HN_STREAM_MEM. */
int  ap_hn_init(ap_hn_t *h);
void ap_hn_reset(ap_hn_t *h);                    /* clear the signal state */
void ap_hn_set(ap_hn_t *h, ap_hn_model_t model, float wet);  /* resets on a model change */
void ap_hn_process(ap_hn_t *h, float *x, size_t n);          /* in place, delay ap_hn_delay() */
int  ap_hn_delay(const ap_hn_t *h);                          /* latency of the current model, 16 kHz samples */

#endif

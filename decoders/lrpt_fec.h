/* lrpt_fec.h — Meteor-M LRPT channel decoder: soft symbols -> CCSDS VCDU frames.
 *
 *   int8 soft symbols (I, Q, I, Q ...; negative = bit 1)
 *     -> sync on the convolutionally encoded attached sync marker 0x1ACFFC1D
 *        (8 variants: 4 rotations x I/Q swap, undone before decoding)
 *     -> Viterbi, rate 1/2, K = 7 (G1 = 0x4F, G2 = 0x6D), one 1024-byte frame at a time
 *     -> derandomiser (CCSDS PN, 255 bytes)
 *     -> Reed-Solomon (255,223) x 4 interleaved
 *     -> 892-byte CVCDU (the 1020 bytes minus the 128 parity bytes)
 *
 * Frame = 4 sync bytes + 1020 bytes = 8192 bits = 16384 soft symbols.
 *
 * The decoding chain follows meteor_decoder ("medet") by Artyom Litvinovich
 * (GPL-3.0), whose tables and Reed-Solomon routines this file is derived from.
 * Portable C11, no allocation, no platform headers.
 */
#ifndef LRPT_FEC_H
#define LRPT_FEC_H

#include <stdint.h>
#include <stddef.h>

#define LRPT_FRAME_BYTES  1024
#define LRPT_FRAME_SYMS   (LRPT_FRAME_BYTES * 8 * 2)   /* 16384 soft symbols */
#define LRPT_VCDU_LEN     892
#define LRPT_VIT_WIN      256                          /* Viterbi traceback window (bits); decisions are emitted 128 at a time */

typedef void (*lrpt_frame_cb)(const uint8_t *vcdu, void *user);   /* LRPT_VCDU_LEN bytes */

typedef struct {
    /* hunting / collecting */
    uint64_t reg;                       /* last 64 hard symbols (1 = negative), newest in bit 0 */
    int8_t   hist[64];                  /* last 64 soft symbols (circular) */
    int      hist_pos;
    int      collecting;                /* 0 = hunting, 1 = collecting a frame */
    int      variant;                   /* 0..7, from the sync pattern that matched */
    int      locked;                    /* the previous frame decoded: expect the next one right away */
    int      fill;
    int8_t   frame[LRPT_FRAME_SYMS];
    int8_t   work[LRPT_FRAME_SYMS];    /* the frame with the sync variant undone (Viterbi input) */

    /* Viterbi workspace */
    uint64_t dec[LRPT_VIT_WIN];         /* survivor decisions of the last LRPT_VIT_WIN input bits (ring) */

    /* statistics */
    uint32_t frames_ok, frames_bad, syncs, false_syncs;
    uint32_t rs_fixed;                  /* bytes corrected by Reed-Solomon, total */
    int      ber_permille;              /* Viterbi re-encode mismatches of the last frame, per mille of symbols */
    int      last_variant;
} lrpt_fec_t;

void lrpt_fec_init(lrpt_fec_t *f);
/* Feed n soft symbols (I,Q alternating; the pairing is by position, but any parity works). */
void lrpt_fec_push(lrpt_fec_t *f, const int8_t *sym, int n, lrpt_frame_cb cb, void *user);
/* 1 while frames are decoding back to back */
static inline int lrpt_fec_locked(const lrpt_fec_t *f) { return f->locked; }

/* ---- pieces, exposed for tests and for the transmitter-side simulator ---- */
extern const uint8_t lrpt_prand[255];
void lrpt_rs_init(void);                                   /* builds the GF(256) tables (idempotent) */
int  lrpt_rs_decode(uint8_t *data255);                     /* fixes in place; bytes fixed, or -1 */
void lrpt_rs_encode(uint8_t *data255);                     /* data[0..222] -> parity in data[223..254] */
/* Decode one aligned frame of LRPT_FRAME_SYMS soft symbols (variant already undone).
 * out1024: decoded frame (4 sync bytes + 1020). Returns Viterbi mismatches (hard symbols). */
int  lrpt_viterbi_frame(lrpt_fec_t *f, const int8_t *soft, uint8_t *out1024);
/* Convolutional encoder for one frame: in1024 -> LRPT_FRAME_SYMS soft symbols (+-127). */
void lrpt_conv_encode_frame(const uint8_t *in1024, int8_t *soft_out);

#endif

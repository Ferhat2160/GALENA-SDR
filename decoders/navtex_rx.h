/* navtex_rx.h — NAVTEX / SITOR-B (CCIR 476 FEC, "mode B") text decoder.
 *
 * NAVTEX: marine safety information on 518 kHz (international, English),
 * 490 kHz (national) and 4209.5 kHz; the HF MSI broadcasts (4210, 6314,
 * 8416.5, 12579, 16806.5, 19680.5, 22376, 26100.5 kHz) use the same format.
 * 100 Bd FSK, 170 Hz shift, centred on the assigned frequency. Receive in USB
 * with the dial 1 kHz below it: the tones are then 915 and 1085 Hz audio.
 *
 * Input: demodulated real audio from dsp/rx_chain (16 kHz, nominal +-1).
 * Chain (decoders/navtex_rx.c), all float, no allocation:
 *   audio -> complex NCO at centre + AFC offset -> 64-tap low-pass (+-350 Hz)
 *   decimating to 2 kHz -> two tone detectors (+-shift/2), boxcar one bit long
 *   (20 samples) -> d = (|hi| - |lo|) / (|hi| + |lo|), amplitude independent
 *   -> bit clock: leaky eye opening |d| per sample phase, the sampling instant
 *      steers to the widest eye (at most 2 samples per bit)
 *   -> 14 character-framing hypotheses (7 bit offsets x 2 tone polarities),
 *      scored by the fraction of words with exactly four 1 bits (every CCIR 476
 *      codeword has four; inverted tones give three; noise ~27 %)
 *   -> DX/RX pairing: each character is sent twice, the repetition (RX) five
 *      character positions after the first (DX). Which positions are DX comes
 *      from DX == RX matches and from the phasing pattern (alpha in DX, RQ in
 *      RX positions). Of the two copies the valid one is used (both valid and
 *      different: the one with the clearer bits); neither valid prints '*'.
 *   -> bit order: from the phasing pattern (which of the two bit orders
 *      shows alpha / RQ); default: first bit = least significant bit of the
 *      table's hex code.
 *   -> LTRS / FIGS shift -> a 4-character hold-back -> text callback. The
 *      lock is dropped (and the held characters with it) after two
 *      characters in a row with both copies bad, or when the quick framing
 *      score falls below 0.3: no junk after the signal stops.
 * AFC: power spectrum of the 2 kHz stream (10 Hz bins, +-300 Hz, 0.1 s DFT
 * blocks, leaky over ~2 s); the centre moves to the best pair of peaks
 * shift_hz apart within +-afc_hz.
 *
 * Code table: CCIR 476 / ITU-R M.476 as given (hex, 1 = B = mark) by
 * Wikipedia's "CCIR 476" article. Techniques only from the literature; fresh code.
 */
#ifndef NAVTEX_RX_H
#define NAVTEX_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NAVTEX_FIR    64
#define NAVTEX_BIT    20                     /* samples per bit at 2 kHz (100 Bd) */
#define NAVTEX_NBINS  60                     /* AFC bins, -295..+295 Hz, 10 Hz apart */

typedef struct {
    int   sample_rate;                       /* Hz, 16000 (a multiple of 2000) */
    float center_hz;                         /* audio frequency between the tones, default 1000 */
    float shift_hz;                          /* 170 */
    float afc_hz;                            /* AFC pull-in range +-, default 150 (0 = off) */
} navtex_rx_cfg_t;

/* Decoded text: one or more characters, NUL-terminated ("\n" for LF). */
typedef void (*navtex_rx_cb)(const char *text, void *user);

typedef struct {
    float    afc_hz;                         /* tone centre offset from cfg.center_hz */
    float    sync_q;                         /* valid-character fraction of the best framing, 0..1 */
    bool     locked;                         /* framing good enough: text is emitted */
    bool     inverted;                       /* tones the other way round (e.g. LSB) */
    bool     bit_lsb_first;                  /* bit order in use */
    bool     phasing;                        /* phasing signals in the last characters */
    uint32_t chars, errors;                  /* characters printed, '*' among them */
} navtex_rx_status_t;

typedef struct {
    navtex_rx_cfg_t cfg;
    navtex_rx_cb    cb;
    void           *user;
    int   dec;                               /* input samples per 2 kHz sample */
    float h[NAVTEX_FIR];                     /* low-pass taps */
    float xr[2 * NAVTEX_FIR], xi[2 * NAVTEX_FIR];   /* mixed input, doubled ring */
    int   xpos, phase_in;
    float nco_re, nco_im, rot_re, rot_im;
    int   renorm;
    /* tone detectors at 2 kHz */
    float t_re[2], t_im[2], t_rr[2], t_ri[2];
    float bx_re[2][NAVTEX_BIT], bx_im[2][NAVTEX_BIT], s_re[2], s_im[2];
    int   bx_pos;
    uint32_t n2k;                            /* 2 kHz samples processed */
    /* bit clock */
    float eye[NAVTEX_BIT];
    int   next_bit;                          /* 2 kHz samples until the next bit decision */
    /* framing */
    uint32_t nbits;
    uint8_t  sr;                             /* last 7 hard bits, newest in bit 0 */
    float    soft[7];                        /* |d| of the last 7 bits (ring by nbits % 7) */
    float    score[2][7];
    bool     locked;
    int      fpol, foff;                     /* framing in use */
    /* characters */
    uint32_t nch;
    uint8_t  ch[8];                          /* raw words, first bit = bit 6 */
    float    conf[8];
    float    dxv[2];                         /* DX-position parity votes */
    int      order;                          /* + = first bit is the LSB (default) */
    bool     figs, phasing, text_since_phasing;
    uint32_t last_phasing;                   /* nch when phasing was last seen */
    char     q[4];                           /* last characters held back: dropped if the lock is lost */
    int      qn;
    int      err_run;                        /* consecutive characters with both copies bad */
    float    fast[2][7];                     /* quick framing score (loss of signal) */
    /* AFC */
    float afc;                               /* current offset, Hz */
    float b_rr[NAVTEX_NBINS], b_ri[NAVTEX_NBINS], b_pr[NAVTEX_NBINS], b_pi[NAVTEX_NBINS];
    float b_acc_re[NAVTEX_NBINS], b_acc_im[NAVTEX_NBINS], b_pow[NAVTEX_NBINS];
    int   b_n;
    uint32_t chars, errors;
} navtex_rx_t;

void navtex_rx_default_cfg(navtex_rx_cfg_t *cfg);
void navtex_rx_init(navtex_rx_t *rx, const navtex_rx_cfg_t *cfg, navtex_rx_cb cb, void *user);
void navtex_rx_reset(navtex_rx_t *rx);
/* Push n audio samples (any n). Calls cb from inside. */
void navtex_rx_push(navtex_rx_t *rx, const float *x, size_t n);
void navtex_rx_get_status(const navtex_rx_t *rx, navtex_rx_status_t *st);

#endif

/* lrpt_demod.h — OQPSK / QPSK demodulator for Meteor-M LRPT (72 ksym/s) from 160 kHz complex I/Q.
 *
 *   I/Q (int16, 160 kHz) -> root-raised-cosine matched filter (alpha 0.6, 33 taps) -> AGC
 *     -> cubic interpolator at half-symbol strobes, timing loop (Gardner)
 *     -> carrier loop (Costas, with the half-symbol offset of OQPSK) -> int8 soft symbols (I, Q, I, Q ...)
 *
 * Meteor-M N2-3 and N2-4 use OQPSK; the original Meteor-M N2 used plain QPSK (oqpsk = 0).
 * Which rail leads is not known a priori: `q_lead` selects the pairing, and the caller toggles it when
 * no frame sync appears (see lrpt_rx.c).
 *
 * Cost: ~2 x 33 MACs per input frame for the matched filter plus ~70 flops per strobe.
 * Portable C11 with float maths, no allocation, no platform headers.
 */
#ifndef LRPT_DEMOD_H
#define LRPT_DEMOD_H

#include <stdint.h>

#define LRPT_TAPS 33
#define LRPT_FFT_N 2048                 /* carrier estimator: 4th-power spectrum at 80 kHz, 39 Hz bins (9.8 Hz in the carrier) */
#define LRPT_FFT_AVG 8                  /* blocks accumulated per estimate (0.2 s) */

typedef struct {
    /* configuration */
    float fs, rs, beta;
    int   oqpsk;                 /* 1 = OQPSK (default), 0 = QPSK */
    int   q_lead;                /* pairing of the Q strobe with the I strobe (OQPSK only) */
    float soft_gain;             /* symbol amplitude -> int8 */

    /* loop gains: acquisition and tracking */
    float kp_t, ki_t, kp_c, ki_c;
    float kp_t_trk, ki_t_trk, kp_c_trk, ki_c_trk;
    int   tracking;              /* set by the caller once frames decode */

    /* filter */
    float taps[LRPT_TAPS];
    float xr[2 * LRPT_TAPS], xi[2 * LRPT_TAPS];   /* history written twice: the filter reads it without wrapping */
    int   xpos;
    float yr[4], yi[4];          /* filtered history, y[3] newest */
    int   ny;

    /* AGC */
    float pavg, gain;
    uint32_t nsamp;

    /* timing */
    float tau;                   /* time of the next strobe relative to y[1], in input samples */
    float th0, th, th_int;       /* nominal / current half-symbol interval, integrator */
    float z0r, z0i, z1r, z1i;    /* previous strobes (z0 oldest) */
    uint32_t m;                  /* strobe counter */
    float pend_i, pend_q;        /* OQPSK pairing: rail value waiting for its partner */
    int   have_pend;

    /* carrier */
    float pc, ps;                /* derotation phasor (cos, sin of the carrier phase) */
    float omega;            /* phase, increment per half-symbol (rad): omega = omega_base + omega_i */
    float omega_base, omega_i;   /* spectral estimate / Costas integrator */

    /* coarse carrier estimate (4th-power spectral line), used until frames decode */
    float fre[LRPT_FFT_N], fim[LRPT_FFT_N], facc[LRPT_FFT_N];
    float tw_c[LRPT_FFT_N / 2], tw_s[LRPT_FFT_N / 2];
    int   fpos, fblocks, fdec;
    float fdr, fdi;              /* 2-sample boxcar */
    int   coarse;                /* a frequency estimate has been applied */
    float max_offset_hz;         /* search range (default 6000) */
    float est_hz, est_snr;       /* last estimate and peak / mean ratio */

    /* diagnostics */
    float err_c_avg;             /* |costas error| average: small when locked */
    float evm;                   /* normalised power of the symbol decisions' error */
} lrpt_demod_t;

void lrpt_demod_init(lrpt_demod_t *d, float fs, float rs, int oqpsk);
void lrpt_demod_reset(lrpt_demod_t *d);
void lrpt_demod_set_tracking(lrpt_demod_t *d, int on);
/* Estimated carrier offset (Hz above the tuned frequency), as last applied; 0 until an estimate exists. */
float lrpt_demod_offset_hz(const lrpt_demod_t *d);
/* Process nframes complex samples (re, im interleaved). Writes soft symbols (2 per recovered pair) to out
 * (capacity out_max, >= nframes + 8 is always enough); returns the number written. */
int  lrpt_demod_push(lrpt_demod_t *d, const int16_t *iq, int nframes, int8_t *out, int out_max);

#endif

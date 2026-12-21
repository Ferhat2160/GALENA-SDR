/* lrpt_rx.h — Meteor-M LRPT receiver: 160 kHz I/Q -> demodulator -> frame sync / Viterbi / Reed-Solomon -> images.
 *
 * Feed it the wide_iq ring (dsp/wide_iq.h: int16 re/im at 160 kHz, the satellite centred at 0 Hz, up to +-6 kHz of
 * Doppler and tuning error is found by itself). Decoded 8x8 blocks come out through lrpt_img_cbs_t.
 * Allocate the struct on the heap (about 56 KB).
 */
#ifndef LRPT_RX_H
#define LRPT_RX_H

#include "lrpt_demod.h"
#include "lrpt_fec.h"
#include "lrpt_img.h"

#define LRPT_RX_FS 160000

typedef struct {
    lrpt_demod_t demod;
    lrpt_fec_t   fec;
    lrpt_img_t   img;
    int8_t       sym[2048 + 16];
    uint32_t     since_frame;       /* input frames since the last good Meteor frame */
    uint32_t     since_toggle;
    uint32_t     pass;              /* increments when a new pass starts (>= 20 s without frames, then frames again) */
    int          have_frames;
    int          auto_pair;         /* toggle q_lead while there is no lock (default 1) */
} lrpt_rx_t;

typedef struct {
    int      locked;                /* frames decoding back to back */
    uint32_t frames_ok, frames_bad, packets, mcus;
    uint32_t pass;
    int      row;                   /* last MCU row received */
    int      offset_hz;             /* carrier offset applied by the demodulator */
    int      ber_permille;          /* Viterbi re-encode mismatches of the last frame */
    int      sig_snr_x10;           /* spectral line / floor of the carrier estimator, in 0.1 dB steps (0 if unknown) */
    int      q_lead;
} lrpt_rx_status_t;

void lrpt_rx_init(lrpt_rx_t *r, const lrpt_img_cbs_t *cbs, void *user, int oqpsk);
void lrpt_rx_push_iq(lrpt_rx_t *r, const int16_t *iq, int nframes);
void lrpt_rx_status(const lrpt_rx_t *r, lrpt_rx_status_t *s);

#endif

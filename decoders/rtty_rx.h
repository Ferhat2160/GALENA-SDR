/* rtty_rx.h — portable RTTY (Baudot / ITA2, US-TTY figures) FSK decoder.
 *
 * Input: demodulated real mono audio from dsp/rx_chain (16 kHz, nominal +-1).
 * Pipeline, all float, no allocation:
 *
 *   audio -> two complex NCOs (mark, space) -> 0.5 ms pre-sum (decimate to 2 kHz)
 *         -> boxcar matched filters, one bit long (non-coherent detection)
 *         -> envelopes m, s -> ATC decision (W7AY-style: per-tone envelope and
 *            noise-floor tracking, clipped, so a faded tone does not bias it)
 *         -> framer on a short decision history: a mark->space crossing of
 *            the matched-filter output marks a candidate start; once the
 *            whole character is in the history, the bit timing is searched
 *            (-T/4..+T/2 around the crossing) for the best fit of 1 start,
 *            5 data (LSB first) and a mark stop bit (1, 1.5 or 2 stop bits
 *            all frame). A single noisy crossing is a poor clock at low SNR;
 *            the search uses all seven bits.
 *         -> LTRS/FIGS shift, optional unshift-on-space -> text callback
 *
 * A second framer runs on the inverted decision; when it frames clearly better
 * the signal is probably reversed (status.reverse_hint); with auto_reverse the
 * decoder flips itself.
 *
 * Tones: mark = center - shift/2, space = center + shift/2 ("normal"), i.e. the
 * default center 2210 / shift 170 gives mark 2125, space 2295 Hz (the classic
 * AFSK pair, which is what LSB reception of amateur RTTY produces). On USB
 * reception set reverse = true (or let auto_reverse find it). For "centred in
 * the passband", set center_hz to the middle of the audio passband.
 *
 * Min SNR: characters are emitted only while status.snr_db >= min_snr_db
 * (1 dB hysteresis). snr_db is the detector SNR in the matched-filter
 * bandwidth (~baud rate): on-tone vs off-tone power at the bit sample instants.
 * Noise alone reads 3..8 dB (max ~10 in 10 min); 5 dB SNR in 300 Hz at 45.45
 * or 50 Bd reads ~13 dB, 10 dB reads ~18 dB.
 * The stock Min SNR scale is not recovered (unverified).
 */
#ifndef RTTY_RX_H
#define RTTY_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RTTY_RX_RING 64          /* matched filter history, ticks of 0.5 ms (>= 1 bit) */
#define RTTY_RX_HIST 512         /* decision history, ticks (>= 7.5 bits + search) */

typedef struct {
    int   sample_rate;           /* Hz, default 16000 (multiple of 2000) */
    float baud;                  /* 45.45 (default), 50, 75 (34..100 accepted) */
    float shift_hz;              /* 170 default; 85 / 425 / 450 / 850 */
    float center_hz;             /* mid-point of the two tones, default 2210 */
    bool  reverse;               /* swap mark and space */
    bool  auto_reverse;          /* flip polarity when the inverted framer wins */
    bool  unshift_on_space;      /* FIGS -> LTRS after a space (USOS), default true */
    float stop_bits;             /* 1.5 or 2 (informational: both are accepted) */
    float min_snr_db;            /* Min SNR gate, detector dB; default RTTY_RX_DEFAULT_MIN_SNR */
} rtty_rx_cfg_t;

#define RTTY_RX_DEFAULT_MIN_SNR 10.0f

typedef struct {
    float    snr_db;             /* detector SNR (activity indicator / gate) */
    bool     mark;               /* current decision is mark: indicator */
    bool     gate_open;          /* snr_db >= min_snr_db: text is being emitted */
    bool     reverse_hint;       /* inverted polarity frames clearly better */
    bool     reversed;           /* effective polarity (cfg.reverse ^ auto flips) */
    bool     figs;               /* current shift state */
    uint32_t frames_ok, frames_bad;
} rtty_rx_status_t;

/* One decoded character per call, as a NUL-terminated string: printable
 * ASCII, "\n" for LF. CR, NUL, BELL, LTRS and FIGS are not passed on. */
typedef void (*rtty_rx_cb)(const char *text, void *user);

typedef struct {
    float    pol;                /* +1 normal, -1 inverted decision */
    uint32_t pos;                /* next tick to scan for a start crossing */
    float    score;              /* leaky count of good frames */
    float    tries;              /* leaky count of all frame attempts */
} rtty_framer_t;

typedef struct {
    rtty_rx_cfg_t cfg;
    rtty_rx_cb    cb;
    void         *user;

    int   dec;                   /* samples per tick (0.5 ms) */
    float bit_ticks;             /* ticks per bit (float) */
    int   Lb;                    /* matched filter length, ticks */
    /* NCOs (index 0 = mark, 1 = space) */
    float nco_re[2], nco_im[2], rot_re[2], rot_im[2];
    float acc_re[2], acc_im[2];
    int   acc_n, renorm;
    float ring_re[2][RTTY_RX_RING], ring_im[2][RTTY_RX_RING];
    float sum_re[2], sum_im[2];
    int   ring_pos;
    uint32_t tick;               /* ticks processed (absolute time) */
    /* history for the framers: decision and tone envelopes per tick */
    float vh[RTTY_RX_HIST];
    float eh[2][RTTY_RX_HIST];
    /* ATC */
    float env[2], floor_[2];
    float v;                     /* last decision value, + = mark */
    /* SNR */
    float p_on, p_off, snr_db;
    bool  gate;
    /* framing */
    rtty_framer_t fr[2];         /* [0] active polarity, [1] inverted */
    bool  figs;
    uint32_t frames_ok, frames_bad;
} rtty_rx_t;

void rtty_rx_default_cfg(rtty_rx_cfg_t *cfg);
void rtty_rx_init(rtty_rx_t *rx, const rtty_rx_cfg_t *cfg, rtty_rx_cb cb, void *user);
/* Apply a changed cfg (baud/shift/center/reverse/...); resets the demodulator. */
void rtty_rx_configure(rtty_rx_t *rx, const rtty_rx_cfg_t *cfg);
void rtty_rx_reset(rtty_rx_t *rx);
/* Push n audio samples; ~20 flops/sample + ~80 per 0.5 ms tick + a ~500-op
 * timing search per character. Calls cb from inside. */
void rtty_rx_push(rtty_rx_t *rx, const float *x, size_t n);
void rtty_rx_set_min_snr(rtty_rx_t *rx, float min_snr_db);
void rtty_rx_get_status(const rtty_rx_t *rx, rtty_rx_status_t *st);

#endif

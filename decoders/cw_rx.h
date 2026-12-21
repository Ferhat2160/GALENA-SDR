/* cw_rx.h — portable CW (Morse) text decoder.
 *
 * Input: the demodulated real mono audio from dsp/rx_chain (16 kHz, nominal
 * +-1). Pipeline, all in float, no allocation:
 *
 *   audio -> complex mix at the pitch (NCO) -> 1 ms pre-sum (decimate)
 *         -> boxcar matched filter, length ~ dot/2 (adapts with speed, 4..40 ms)
 *         -> envelope -> adaptive mark/space levels -> threshold + hysteresis
 *         -> debounce -> mark/space durations -> speed tracker (5..50 WPM)
 *         -> Morse table -> text callback
 *
 * Optional auto-pitch: a Goertzel bank (20 Hz spacing, 64 ms blocks) over
 * [search_lo_hz, search_hi_hz] retunes the pitch to the strongest steady tone.
 *
 * Min SNR (stock MODE menu "Min SNR", manual 6.26: "trigger threshold of the
 * decoder"): characters are only emitted while the detector SNR is >= min_snr_db.
 * The stock value range/scale is not recovered (unverified); here it is the
 * detector SNR in dB (mark vs space envelope power, in the matched-filter
 * bandwidth, ~25..85 Hz), see cw_rx_status_t.snr_db.
 *
 * The caller owns the cw_rx_t (static or stack, ~2 KB). Not thread-safe:
 * push audio and read status from the same context (or copy the status).
 */
#ifndef CW_RX_H
#define CW_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CW_RX_RING   64      /* matched-filter history (ticks of 1 ms) */
#define CW_RX_HIST   8       /* mark durations kept for speed estimation */
#define CW_RX_MAXEL  8       /* elements per character before it is junk */
#define CW_RX_NBINS  64      /* auto-pitch Goertzel bins (20 Hz apart) */

typedef struct {
    int   sample_rate;       /* Hz, default 16000 (multiple of 1000) */
    float pitch_hz;          /* tone frequency in the audio, default 700 */
    bool  auto_pitch;        /* search [search_lo, search_hi] for the tone */
    float search_lo_hz;      /* default 300 */
    float search_hi_hz;      /* default 1200 (max 63 bins * 20 Hz above lo) */
    float min_snr_db;        /* Min SNR gate, detector dB; default CW_RX_DEFAULT_MIN_SNR */
    float init_wpm;          /* starting speed estimate, default 20 */
} cw_rx_cfg_t;

/* Noise alone reads 4..10 dB (max ~13 in 10 min); a 10 dB-in-500 Hz signal
 * reads ~19 dB at 50 WPM and ~24 dB at 12 WPM (mean over the signal). */
#define CW_RX_DEFAULT_MIN_SNR 14.0f

typedef struct {
    float pitch_hz;          /* current tone frequency (moves with auto-pitch) */
    float wpm;               /* estimated speed */
    float snr_db;            /* detector SNR, dB (activity indicator / gate) */
    bool  key;               /* tone detected now: drives the flashing indicator */
    bool  gate_open;         /* snr_db >= min_snr_db (1 dB hysteresis): decoding active */
} cw_rx_status_t;

/* Called once per decoded symbol: one character ("E"), a prosign ("<AR>",
 * "<SK>", "<BT>", "<KN>", "<HH>" error), " " for a word gap, or "*" for an
 * element pattern not in the table. */
typedef void (*cw_rx_cb)(const char *text, void *user);

typedef struct {
    cw_rx_cfg_t cfg;
    cw_rx_cb    cb;
    void       *user;

    int   dec;               /* samples per 1 ms tick */
    /* NCO at the pitch, and pre-sum accumulator */
    float nco_re, nco_im, rot_re, rot_im;
    float acc_re, acc_im;
    int   acc_n, renorm;
    /* boxcar matched filter over the last L ticks */
    float ring_re[CW_RX_RING], ring_im[CW_RX_RING];
    int   ring_pos, L;
    float sum_re, sum_im;
    /* envelope levels / key state */
    float env, hi, lo;
    float env_ring[CW_RX_RING];   /* envelope history (delayed level updates) */
    bool  key;
    int   pend;              /* ticks the opposite state has persisted */
    int   dur;               /* ticks in the current (confirmed) state */
    float snr_db;
    bool  gate;
    /* speed tracking: dot length in ticks (ms) */
    float dot;
    float bias;              /* marks measure this much short (threshold/hysteresis) */
    float last_mark;         /* duration of the last mark, for the bias estimate */
    float hist[CW_RX_HIST];
    int   nhist, hpos;
    /* current character */
    uint16_t el_dur[CW_RX_MAXEL];
    int   nel;
    bool  overflow;
    bool  word_pending;      /* a char was emitted since the last word space */
    /* auto-pitch Goertzel bank */
    int   nbins, gn, gblock;
    float g_lo;
    float g_coef[CW_RX_NBINS], g_s1[CW_RX_NBINS], g_s2[CW_RX_NBINS], g_pow[CW_RX_NBINS];
    float g_cand;            /* candidate pitch waiting for confirmation */
    int   g_hits;
    uint32_t tick;
} cw_rx_t;

void cw_rx_default_cfg(cw_rx_cfg_t *cfg);
void cw_rx_init(cw_rx_t *rx, const cw_rx_cfg_t *cfg, cw_rx_cb cb, void *user);
/* Reset levels, speed and the current character (keeps cfg/callback). */
void cw_rx_reset(cw_rx_t *rx);
/* Push n audio samples. Cost ~10 flops/sample + ~100/ms (+~64x3 per sample
 * with auto_pitch). Calls cb from inside. */
void cw_rx_push(cw_rx_t *rx, const float *x, size_t n);

void cw_rx_set_pitch(cw_rx_t *rx, float pitch_hz);
void cw_rx_set_auto_pitch(cw_rx_t *rx, bool on);
void cw_rx_set_min_snr(cw_rx_t *rx, float min_snr_db);
void cw_rx_get_status(const cw_rx_t *rx, cw_rx_status_t *st);

/* Morse table lookup: pattern of '.' and '-' -> text, or NULL if unknown. */
const char *cw_morse_lookup(const char *pattern);

#endif

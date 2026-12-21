/* wspr_dec.h — WSPR-2 detector/demodulator/decoder on a captured slot of
 * 375 Hz complex baseband (centre = 0 Hz), stored as block-floating int8.
 *
 * Port of wsprd.c (WSJT-X lib/wsprd), Copyright 2001-2018 Joe Taylor K1JT and
 * 2014-2018 Steven Franke K9AN; GPLv3. The signal processing follows wsprd:
 * candidates from the averaged spectrum, coarse sync over freq/DT/drift on a
 * 2-symbol / half-symbol-step spectrogram, sync refinement over lag, frequency
 * and drift, noncoherent block demodulation (1, 2, 3 symbols + bit metric) with
 * DT jitter, Fano decoding, coherent signal subtraction, 3 passes; same
 * thresholds, metric table, SNR/DT/drift definitions. Changes, so that it runs
 * in a fixed ~140 KB with no malloc:
 *  - samples are int8 I/Q with one float scale per 256-sample block
 *    (85.5 KB for 114 s instead of 360 KB float); subtraction requantises;
 *  - the coarse-sync spectrogram is built in frequency strips of
 *    WSPR_STRIP_BINS bins as 8-bit log amplitude (21 KB instead of 735 KB),
 *    the average spectrum from every 2nd FFT frame;
 *  - sync refinement and demodulation run on a per-candidate baseband
 *    (mixed to the candidate, 41-tap lowpass, decimated by 8 to 46.9 Hz, int16,
 *    21 KB, sharing memory with the strip): 32 instead of 256 samples per
 *    symbol and tone, all DT lags used by wsprd are multiples of 8 samples;
 *  - subtract_signal2() is streaming, its 360-tap sine-window LPF done with
 *    two recursive sliding sums;
 *  - Fano: WSJT-X "normal" timeout (500 cycles/bit, wsprd -C 500) and a
 *    per-slot cycle budget; no OSD (WSJT-X adds -o 4), no stack decoder;
 *  - small callsign hash table (wspr_msg.c).
 *
 * RAM (arm-none-eabi-gcc 13 -O2): AXI SRAM 25.5 KB here + 86.2 KB capture in
 * wspr_rx.c; .bss 17.8 KB here, 4.2 KB wspr_fano.c, 1.3 KB wspr_msg.c, 7.6 KB
 * wspr_rx.c; total 142.6 KB, plus < 4 KB stack during the decode.
 * Time: Cortex-M7 instruction counts (host: make -C host wspr_m7): one signal
 * ~100 M, three signals ~210 M, a busy band (12 signals, 4 undecodable) ~1.1 G
 * => ~0.2-0.3 s, ~0.5 s, ~2.5-3.5 s at 480 MHz. Portable C.
 */
#ifndef WSPR_DEC_H
#define WSPR_DEC_H

#include <stdint.h>
#include <stdbool.h>
#include "wspr_msg.h"

#define WSPR_FS         375.0f          /* complex sample rate                */
#define WSPR_NSPS       256             /* samples per symbol at 375 Hz       */
#define WSPR_NBLK       167             /* 256-sample blocks stored           */
#define WSPR_NP         (WSPR_NBLK * WSPR_NSPS)  /* 42752 = 114.0 s from slot start */
#define WSPR_STRIP_BINS 64              /* coarse spectrogram strip width     */
#define WSPR_MAX_CAND   64              /* candidates per pass (wsprd: 200)   */
#define WSPR_MAX_RESULTS 32

typedef struct {
    int8_t iq[WSPR_NP][2];              /* sample k = iq[k] * scale[k / 256]   */
    float  scale[WSPR_NBLK];
} wspr_iq_t;

typedef struct {
    int      npasses;     /* 1..3; 3 = wsprd default (2nd pass after subtraction, 3rd block demod) */
    float    fmin, fmax;  /* search range, Hz relative to centre (wsprd: -110..110, -w: +-150) */
    unsigned maxcycles;   /* Fano timeout, cycles per bit (500 = WSJT-X normal; wsprd CLI 10000) */
    int      max_cand;    /* candidates per pass, <= WSPR_MAX_CAND */
    bool     subtract;    /* coherent subtraction of decoded signals */
    bool     quick;       /* no DT jitter in the final demod (wsprd -q) */
    uint32_t fano_budget; /* total Fano cycles per slot (0 = unlimited; default 4 M): bounds
                             the worst case (a Fano cycle is ~60 M7 instructions) */
} wspr_dec_cfg_t;

typedef struct {
    char     text[WSPR_MSG_LEN];
    char     call[16];
    int      type;        /* 1, 2, 3 */
    float    freq_hz;     /* centre of the 4 tones, relative to the capture centre */
    float    snr_db;      /* 2500 Hz reference, as wsprd/WSJT-X */
    float    dt_s;        /* start time - 1.0 s, as wsprd */
    float    drift_hz;    /* total drift over the transmission, as wsprd */
    float    sync;
    unsigned cycles;      /* Fano cycles */
    int      nhard;       /* hard-decision symbol errors vs re-encoded message */
    int      pass;
} wspr_dec_result_t;

typedef struct {
    int      cand[3];     /* candidates per pass */
    int      fine[3];     /* candidates that reached the demod/Fano stage */
    unsigned fano_calls;
    uint64_t fano_cycles;
    int      decodes;
    bool     budget_hit;  /* fano_budget exhausted: some candidates were not tried */
} wspr_dec_stats_t;

typedef void (*wspr_dec_cb)(const wspr_dec_result_t *r, void *user);

void wspr_dec_default_cfg(wspr_dec_cfg_t *cfg);

/* Decode one captured slot. The data is modified (signal subtraction).
 * Calls cb for each unique message, in order of frequency. Returns the count. */
int  wspr_decode_iq(wspr_iq_t *d, const wspr_dec_cfg_t *cfg, wspr_dec_cb cb, void *user);

const wspr_dec_stats_t *wspr_dec_last_stats(void);

#endif

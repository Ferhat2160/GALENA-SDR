/* horus_fsk.h — non-coherent M-FSK (M = 2 or 4) demodulator with tone
 * estimation and symbol timing recovery, for decoders/horus_rx.c.
 *
 * Port of codec2 fsk.c as shipped in horusdemodlib (Brady O'Brien, David Rowe;
 * LGPL-2.1, distributed here under GPLv3 — see horus_fsk.c for the changes).
 *
 * Works on a shared float ring of 8 kHz audio (written by horus_rx.c); each
 * demodulator reads it at its own rate Fs = Rs * P * k (k integer, P = 8) via a
 * cubic resampler (bypassed when Fs == 8000, e.g. 50/100/200 Bd).
 */
#ifndef HORUS_FSK_H
#define HORUS_FSK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HFSK_FS_IN   8000                /* ring sample rate */
#define HFSK_NDFT    1024                /* tone-estimator FFT (7.8 Hz bins at 8 kHz) */
#define HFSK_P       8                   /* timing oversampling (codec2 FSK_DEFAULT_P) */
#define HFSK_MAX_NIN 4400                /* max demod samples per frame (N + Ts/2) */
#define HFSK_HIST    64                  /* frames of tone / SNR history */
#define HFSK_LEARN_FRAMES 60             /* learned tone spacing kept ~30 s after a decode */

/* FFT work area shared by the demodulators (they run one after the other). */
typedef struct {
    void  *cfg;                          /* kiss_fftr_cfg */
    float *in;                           /* HFSK_NDFT */
    void  *out;                          /* kiss_fft_cpx[HFSK_NDFT/2+1], also peak-search scratch */
    float *hann;                         /* HFSK_NDFT */
} hfsk_fft_t;

typedef struct {
    int   M, Rs, P, k, Ts, Nsym, N, Nbits, nin, NB;
    int   Fs;                            /* demod sample rate, Rs*P*k */
    float r;                             /* ring samples per demod sample (8000/Fs) */
    bool  direct;                        /* Fs == 8000 */
    int   tone_spacing;                  /* > 0: mask estimator (known spacing), else peaks */
    int   est_min, est_max, est_space;   /* Hz */
    float *Sf;                           /* smoothed |FFT|, HFSK_NDFT/2+1 */
    float *blk;                          /* per tone: NB block sums (Ts/P samples), complex */
    float phi_re[4], phi_im[4];          /* local oscillators */
    float f_est[4];                      /* tone frequencies in use (ascending), Hz */
    float snr_est;                       /* smoothed Eb/No estimate, dB (codec2 stats->snr_est) */
    float norm_rx_timing;
    uint32_t ipos;                       /* ring index of the next frame's first sample */
    float frac;                          /* fractional part of the read position */
    uint32_t frames;
    float    learn_sp;                   /* spacing of the last decoded packet (0: none) */
    uint32_t learn_frame;                /* frames at that decode */
    /* per-frame history (newest at frames-1), for packet-time tone/SNR reports */
    float hist_f[HFSK_HIST][4];
    float hist_ebno[HFSK_HIST];
} hfsk_t;

/* Bytes hfsk_init will allocate (for the memory report). */
size_t hfsk_mem_bytes(int M, int Rs);
size_t hfsk_fft_mem_bytes(void);

int  hfsk_fft_init(hfsk_fft_t *f);       /* 0 on success */
void hfsk_fft_free(hfsk_fft_t *f);

/* M = 2 or 4, Rs = 50..600 Bd. tone_spacing 0 = unknown. Returns 0 on success. */
int  hfsk_init(hfsk_t *d, int M, int Rs, int tone_spacing, int fmin_hz, int fmax_hz);
void hfsk_free(hfsk_t *d);
void hfsk_reset(hfsk_t *d, uint32_t ipos);

/* Ring samples (from d->ipos) the next frame needs. */
uint32_t hfsk_need(const hfsk_t *d);

/* Demodulate one frame from ring[] (size mask+1, power of 2): writes Nbits
 * hard bits (0/1, MSB of each symbol first) and advances d->ipos. */
void hfsk_demod(hfsk_t *d, hfsk_fft_t *f, const float *ring, uint32_t mask, uint8_t *bits);

/* Mean tones (ascending) and SNR in 3 kHz over the frames lo..hi ago (0 =
 * the latest frame); clamped to the history. */
void hfsk_span_stats(const hfsk_t *d, int lo, int hi, float tones[4], float *snr3k);

/* Remember the tone spacing of a decoded packet (see horus_fsk.c). */
void hfsk_learn_spacing(hfsk_t *d, float spacing);

/* SNR in 3 kHz as horusdemodlib reports it: Eb/No est + 10log10(Rs*log2(M)/3000). */
float hfsk_snr3k(const hfsk_t *d);

#endif

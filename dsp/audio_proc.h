/* audio_proc.h — portable receiver audio processing for the Malahit (host + target).
 *
 * Works on the 16 kHz real demodulator audio from rx_chain (float, full scale +-1):
 *
 *   audio --+-> NR (spectral Wiener for BW > 1 kHz, LMS line enhancer for BW <= 1 kHz)
 *           |     -> AGC (look-ahead peak AGC, or manual gain when OFF) -> EQ -> squelch gate
 *           +-> squelch detectors (threshold on the caller's level, adaptive on the raw audio)
 *
 * The noise blanker works on the 160 kHz IQ before decimation: see noise_blanker.h.
 *
 * Stock parameter names follow the user manual (AUDIO menu): AGC LIM / GAIN / MANUAL
 * GAIN / MODE (OFF FAST MEDIUM SLOW LONG), NR Threshold, SQL Threshold + SQL on/off,
 * adaptive squelch button, EQ type (OFF SOFT LIVE CLUB ROCK BASS JAZZ POP VOICE, WFM
 * only). The manual gives no numeric ranges or time constants: the values chosen here
 * are documented in docs/audio-proc.md and are UNVERIFIED against the stock image.
 *
 * No allocation, fixed state, plain C (gnu11), no platform headers.
 */
#ifndef AUDIO_PROC_H
#define AUDIO_PROC_H

#include <stdint.h>
#include <stddef.h>
#include "ap_hamnoise.h"

#define AP_FS             16000     /* audio sample rate (Hz) */

/* ---- AGC ---------------------------------------------------------------- */
#define AP_AGC_LOOKAHEAD  64        /* samples (4 ms): the gain falls before a transient */

typedef enum { AP_AGC_OFF = 0, AP_AGC_FAST, AP_AGC_MEDIUM, AP_AGC_SLOW, AP_AGC_LONG, AP_AGC_NMODES } ap_agc_mode_t;

typedef struct {
    ap_agc_mode_t mode;
    float lim;                      /* output peak target (linear) */
    float gmax;                     /* AGC GAIN: maximum gain (linear) */
    float gman;                     /* MANUAL GAIN (linear), used when mode == OFF */
    float atk, dec;                 /* per-sample attack / decay coefficients */
    int   hang, hang_cnt;           /* hang time (samples) */
    float pk;                       /* peak-hold envelope of the input */
    float env;                      /* gain envelope (pk smoothed by the attack) */
    float gain;                     /* gain applied to the last sample (linear) */
    float dl[AP_AGC_LOOKAHEAD]; int dpos;
    uint32_t clipped;               /* samples the safety limiter cut by > 1 % */
    float over_max;                 /* largest pre-limiter |y| / LIM seen (>= 1) */
} ap_agc_t;

/* lim_db: output peak, dBFS (-40..0). gain_db: AGC max gain, dB (0..100).
 * manual_db: gain when mode == OFF, dB (-60..+80). */
void  ap_agc_init(ap_agc_t *a);
void  ap_agc_set(ap_agc_t *a, ap_agc_mode_t mode, float lim_db, float gain_db, float manual_db);
void  ap_agc_process(ap_agc_t *a, float *x, size_t n);
/* as ap_agc_process; gout (n floats, may be NULL) receives the gain applied to each
 * output sample (output i = input i - AP_AGC_LOOKAHEAD times gout[i]) */
void  ap_agc_process_g(ap_agc_t *a, float *x, size_t n, float *gout);
float ap_agc_gain_db(const ap_agc_t *a);         /* "AGC level" indicator */
/* Time constants per mode, for documentation/UI: attack tau, hang, decay tau (ms). */
void  ap_agc_mode_times(ap_agc_mode_t mode, float *attack_ms, float *hang_ms, float *decay_ms);

/* ---- Noise reduction ---------------------------------------------------- */
#define AP_NR_FFT         256       /* 16 ms frames, 62.5 Hz bins */
#define AP_NR_HOP         128       /* 50 % overlap, sqrt-Hann analysis + synthesis */
#define AP_NR_BINS        (AP_NR_FFT / 2 + 1)
#define AP_NR_DELAY       AP_NR_FFT /* latency of the spectral NR, samples */
#define AP_NR_FFT_MEM     3200      /* bytes per kiss_fftr state (checked at init) */
#define AP_LMS_TAPS       64
#define AP_LMS_DELAY      8         /* decorrelation delay of the line enhancer */
#define AP_NR_CW_MAX_BW   1000.0f   /* manual 6.14: BW <= 1 kHz -> tone (CW) algorithm */
#define AP_NR_THRESH_MIN  1
#define AP_NR_THRESH_MAX  10

typedef enum { AP_NR_SPEECH = 0, AP_NR_CW } ap_nr_kind_t;

/* Spectral NR models (speech kind, BW > 1 kHz). All share the 256-point STFT and the
 * Threshold 1..10 strength; they differ in the noise estimator and the gain rule.
 * CLASSIC is the original Wiener filter (model 0, unchanged). */
typedef enum { AP_NRM_CLASSIC = 0,  /* Wiener, decision-directed, gated noise tracker */
               AP_NRM_SUBTRACT,     /* power spectral subtraction, smoothed in freq and time */
               AP_NRM_LSA,          /* Ephraim-Malah MMSE log-spectral amplitude */
               AP_NRM_MINSTAT,      /* Wiener with a minimum-statistics noise tracker */
               AP_NRM_IMPULSE,      /* time-domain click/crash remover + light LSA */
               AP_NRM_VOICE,        /* Wiener + voice-band shaping, speech-aware gate */
               AP_NRM_STOCK,        /* the Malahit stock firmware's recipe: min-statistics + MMSE gain, deep floor, fast gain */
               AP_NRM_COUNT } ap_nr_model_t;
/* NEURAL (the Cooee NR voice network / HamNoise CW model, ap_hamnoise.h) is not one of ap_nr's
 * spectral models: it sits just past them, so ap_nr never sees it. The settings and the AUDIO menu
 * count AP_NRM_TOTAL models. */
#define AP_NRM_NEURAL  AP_NRM_COUNT
#define AP_NRM_TOTAL   (AP_NRM_COUNT + 1)
#define AP_MS_SUB    6              /* minimum statistics: sub-windows ... */
#define AP_MS_FRAMES 32             /* ... of 32 frames (256 ms) = 1.5 s window */

typedef struct { float r, i; } ap_cpx;

typedef struct {
    /* spectral (speech) */
    float in[AP_NR_FFT];            /* analysis window: last AP_NR_FFT input samples */
    float ola[AP_NR_FFT];           /* overlap-add accumulator */
    float outq[AP_NR_HOP];          /* finished output, drained one per input sample */
    int   k;                        /* position in the current hop */
    float noise[AP_NR_BINS];        /* noise power estimate per bin */
    float xprev[AP_NR_BINS];        /* |G X|^2 of the previous frame (decision-directed) */
    float pw[AP_NR_BINS], nuse[AP_NR_BINS];   /* frame scratch: power, noise used */
    uint32_t frames;
    float over, gfloor;             /* from the Threshold setting */
    int   model;                    /* ap_nr_model_t */
    int   thresh;                   /* Threshold 1..10 */
    float g[AP_NR_BINS];            /* frame gains (before smoothing / hook) */
    float gprev[AP_NR_BINS];        /* applied gains of the previous frame (smoothing) */
    float pms[AP_NR_BINS];          /* minimum statistics: smoothed power */
    float msmin[AP_NR_BINS];        /* ... minimum of the current sub-window */
    float mssub[AP_MS_SUB][AP_NR_BINS];   /* ... minima of the previous sub-windows */
    int   ms_k, ms_i;               /* frame in the sub-window, sub-window slot */
    float imp_env, imp_last;        /* impulse remover: mean |x|, last good sample */
    int   imp_run;                  /* samples currently held */
    uint32_t imp_n;                 /* samples seen (envelope warm-up) */
    float win[AP_NR_FFT];
    float tbuf[AP_NR_FFT];
    ap_cpx spec[AP_NR_BINS];
    void *fwd, *inv;                /* kiss_fftr_cfg placed in the buffers below */
    _Alignas(8) uint8_t fwd_mem[AP_NR_FFT_MEM];
    _Alignas(8) uint8_t inv_mem[AP_NR_FFT_MEM];

    /* LMS adaptive line enhancer (CW) */
    float w[AP_LMS_TAPS];
    float h[2 * (AP_LMS_TAPS + AP_LMS_DELAY)]; int hpos;
    float mu;
} ap_nr_t;

/* Returns 0 on success, -1 if the FFT state does not fit (AP_NR_FFT_MEM too small). */
int  ap_nr_init(ap_nr_t *nr);
void ap_nr_reset(ap_nr_t *nr);                   /* clear signal state, keep FFT setup */
void ap_nr_set_thresh(ap_nr_t *nr, int thresh);  /* AP_NR_THRESH_MIN..MAX, speech only */
/* Returns 1 if the model changed (the caller should ap_nr_reset), else 0. */
int  ap_nr_set_model(ap_nr_t *nr, int model);    /* ap_nr_model_t, clamped */
const char *ap_nr_model_name(int model);
void ap_nr_speech(ap_nr_t *nr, float *x, size_t n);  /* delay AP_NR_DELAY samples */
void ap_nr_cw(ap_nr_t *nr, float *x, size_t n);      /* no added delay */

/* ---- Auto notch (ANF) --------------------------------------------------- */
/* NLMS predictor with a decorrelation delay: it predicts what repeats (steady tones, heterodynes,
 * switch-mode supply lines) from the past and subtracts it; speech and noise are not predictable
 * at that delay, so they pass. Mode 1 LIGHT (32 taps) follows a few tones; mode 2 STRONG (128 taps)
 * also takes a comb of supply lines. Not for CW (it would remove the tone) or music (WFM). */
#define AP_ANF_TAPS_MAX 128
#define AP_ANF_RING     512         /* power of two >= taps + delay */
typedef struct {
    int   mode;                     /* 0 off, 1 light, 2 strong */
    int   taps, dly;
    float mu, leak;
    float w[AP_ANF_TAPS_MAX];
    float r[AP_ANF_RING];
    unsigned wr;
} ap_anf_t;
void ap_anf_init(ap_anf_t *a);
void ap_anf_set(ap_anf_t *a, int mode);          /* 0..2; a change of mode restarts the filter */
void ap_anf_process(ap_anf_t *a, float *x, size_t n);

/* ---- Equalizer ---------------------------------------------------------- */
#define AP_EQ_BANDS 5               /* LS 100 Hz, PK 300 Hz, PK 1 kHz, PK 3 kHz, HS 6 kHz */

typedef enum { AP_EQ_OFF = 0, AP_EQ_SOFT, AP_EQ_LIVE, AP_EQ_CLUB, AP_EQ_ROCK, AP_EQ_BASS,
               AP_EQ_JAZZ, AP_EQ_POP, AP_EQ_VOICE, AP_EQ_NPRESETS } ap_eq_preset_t;

typedef struct { float b0, b1, b2, a1, a2; float z1, z2; } ap_biquad_t;

typedef struct {
    ap_eq_preset_t preset;
    float fs;
    float pre;                      /* linear pre-gain (headroom) */
    int   nb;                       /* active sections */
    ap_biquad_t s[AP_EQ_BANDS];
} ap_eq_t;

/* fs: the sample rate the EQ runs at (16000 here; WFM audio may use another rate). */
void  ap_eq_design(ap_eq_t *eq, ap_eq_preset_t preset, float fs);
void  ap_eq_process(ap_eq_t *eq, float *x, size_t n);
float ap_eq_response_db(const ap_eq_t *eq, float f_hz);   /* analytic, incl. pre-gain */
const char *ap_eq_name(ap_eq_preset_t preset);
/* Preset table (band gains dB, before the pre-gain), for docs/UI. */
const float *ap_eq_preset_gains(ap_eq_preset_t preset);

/* ---- Squelch ------------------------------------------------------------ */
#define AP_SQ_FADE        80        /* samples (5 ms) mute/unmute ramp */

typedef enum { AP_ASQ_SNR = 0,      /* AM/SSB/CW: audio power vs tracked noise floor */
               AP_ASQ_FM_NOISE      /* NFM: high-frequency (> 4 kHz) noise share of the audio */
} ap_asq_kind_t;

typedef struct {
    int   sql_open, asq_open;
    float g;                        /* fade gain 0..1 */
    /* adaptive detectors */
    ap_biquad_t hp[2];              /* 4th-order high-pass at 4 kHz (FM noise) */
    float e_all, e_hf;              /* smoothed power, all / high band */
    float floor_p;                  /* tracked noise floor power (SNR kind) */
    int   warm;                     /* samples seen (floor tracker start-up) */
    int   hold;                     /* samples left before the adaptive gate closes */
    float last_metric_db;           /* last adaptive metric, for logs/tests */
} ap_sq_t;

void  ap_sq_init(ap_sq_t *s);
/* Threshold squelch: open when level_db > thresh_db, close when < thresh_db - hyst_db. */
void  ap_sq_threshold(ap_sq_t *s, float level_db, float thresh_db, float hyst_db);
/* Adaptive squelch: update the detector from the raw (pre-NR/AGC) audio block. */
void  ap_sq_adaptive(ap_sq_t *s, ap_asq_kind_t kind, const float *x, size_t n);
/* Ramp the gate toward `open` (5 ms) and apply it to x. */
void  ap_sq_gate(ap_sq_t *s, int open, float *x, size_t n);

/* ---- Whole chain -------------------------------------------------------- */
typedef struct {
    /* NR */
    int   nr_on;
    int   nr_thresh;                /* 1..10 (speech NR only) */
    int   nr_model;                 /* ap_nr_model_t (speech NR only; CW keeps the line enhancer) */
    int   nr_mix;                   /* 0..10: after the speech NR, add back nr_mix x 3 % of the original audio (hides the "water" sound) */
    int   anf_mode;                 /* 0 off, 1 light, 2 strong (speech bandwidths only; the caller sets 0 for CW and WFM) */
    float bw_hz;                   /* demod audio bandwidth: <= 1000 Hz selects the CW NR */
    /* AGC */
    ap_agc_mode_t agc_mode;
    float agc_lim_db;               /* AGC LIM: output peak, dBFS (-40..0) */
    float agc_gain_db;              /* AGC GAIN: max gain, dB (0..100) */
    float manual_gain_db;           /* MANUAL GAIN (AGC OFF), dB (-60..80) */
    /* EQ (caller sets AP_EQ_OFF outside WFM) */
    ap_eq_preset_t eq;
    /* squelch */
    int   sql_on;
    float sql_thresh_db;            /* same units as the level passed to audio_proc_run */
    float sql_hyst_db;              /* default 3 dB */
    int   asq_on;
    ap_asq_kind_t asq_kind;
} ap_config_t;

typedef struct {
    ap_config_t cfg;
    ap_nr_t  nr;
    ap_agc_t agc;
    ap_eq_t  eq;
    ap_sq_t  sq;
    ap_anf_t anf;
    float    mixdl[AP_NR_DELAY]; int mixpos;   /* original audio, delayed like the speech NR */
    ap_nr_kind_t nr_kind;
    ap_hn_t *hn;                    /* neural NR: heap, only while it is wanted (audio_proc_attach_hn); NULL = none */
    int      nr_active;
    int      open;                  /* combined gate state after the last block */
    /* stereo (WFM): side channel S = (L-R)/2 follows the mid channel's AGC gain,
     * look-ahead delay and squelch fade, with its own EQ state */
    ap_eq_t  eq_s;
    float    dl_s[AP_AGC_LOOKAHEAD];
} audio_proc_t;

void ap_config_default(ap_config_t *c);
/* Returns 0, or -1 if the NR FFT could not be set up. Applies ap_config_default(). */
float ap_hn_wet_for_level(int level);   /* NEURAL level 1..10 -> model share (dB-spaced floor) */
/* The neural state (47 KB) is not part of audio_proc_t: the caller allocates and ap_hn_init()s it while
 * NEURAL is wanted and attaches it here (audio interrupt masked), and detaches (NULL) and frees it after. */
void audio_proc_attach_hn(audio_proc_t *ap, ap_hn_t *hn);

int  audio_proc_init(audio_proc_t *ap);
/* Apply a new configuration. Cheap (EQ redesign only on preset change); call it from
 * the context that runs audio_proc_run, or between blocks. */
void audio_proc_config(audio_proc_t *ap, const ap_config_t *cfg);
/* Process one block in place: NR -> AGC -> EQ -> squelch gate -> clamp to +-1.
 * level_db: signal level for the threshold squelch (e.g. rx_take_level_db or S-meter dBm). */
void audio_proc_run(audio_proc_t *ap, float *x, size_t n, float level_db);
/* Stereo: l and r in place (n each). Mid (L+R)/2 runs the mono chain (squelch
 * detectors, AGC, EQ); side (L-R)/2 gets the same per-sample AGC gain and delay,
 * its own EQ and the same squelch fade; out L = M+S, R = M-S, clamped. With NR on
 * the output is mono (NR runs on the mid only). n <= AP_STEREO_MAX per call. */
#define AP_STEREO_MAX 256
void audio_proc_run_stereo(audio_proc_t *ap, float *l, float *r, size_t n, float level_db);
float audio_proc_agc_db(const audio_proc_t *ap);           /* AGC level indicator */
int   audio_proc_open(const audio_proc_t *ap);             /* squelch gate open */

#endif

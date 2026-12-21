/* rx_chain.h — portable receive DSP for the Malahit (runs on target and host).
 *
 *   SAI IQ (int16, 160 kHz, L slot = Q, R slot = I)
 *     -> complex x = I + jQ  (optional swap / Q invert = stock "IQ swap")
 *     -> NCO shift by -shift_hz (moves the wanted dial frequency to 0 Hz)
 *
 *   narrow modes (USB/LSB/CW/AM/SAM/SAMU/SAML):
 *     -> DEC1 /5 -> 32 kHz -> DEC2 /2 -> 16 kHz complex baseband
 *     -> demod: complex band-pass (SSB/CW), band-pass + envelope (AM),
 *        carrier PLL + band-pass + real part (SAM: both / upper / lower sideband)
 *   NFM:
 *     -> DEC1 /5 -> 32 kHz -> channel low-pass +-bw_hi -> FM discriminator
 *        (32 kHz: +-5 kHz deviation + 3 kHz audio = +-8 kHz Carson bandwidth does not
 *        fit the +-5 kHz flat / +-8 kHz Nyquist 16 kHz path) -> DEC2 /2 -> 16 kHz
 *        -> 750 us de-emphasis -> high-pass (bw_lo) -> 3 kHz low-pass
 *   WFM (broadcast, the station fills the whole 160 kHz window: tune with shift 0):
 *     -> discriminator at 160 kHz -> MPX (1.0 = 75 kHz deviation)
 *        -> 19 kHz pilot PLL (stereo flag), L-R demod with 2x pilot phase
 *        -> WFM1 /5 -> WFM2 /2 -> 16 kHz (audio limited to ~7 kHz by the 16 kHz
 *           audio path) -> matrix -> 50/75 us de-emphasis -> L, R
 *        -> RDS (dsp/rds.c) from the 160 kHz MPX
 *   all but WFM: manual notch (biquad) and LMS automatic notch at 16 kHz audio.
 *   -> real audio, 16 kHz, nominal full scale +-1.0
 *
 * The tuner LO sits at (dial - shift_hz) so the signal of interest is away from
 * the DC/LO-leakage spike at the centre of the IQ spectrum.
 * Pure C99, no allocation, no platform headers.
 *
 * Configuration rule: rx_set_mode() is the slow call (filter design); run it on a
 * staging rx_t and swap with rx_copy_mode() in a short critical section. The other
 * setters are cheap and safe to call while the ISR runs (single-word writes or a
 * double buffer).
 */
#ifndef RX_CHAIN_H
#define RX_CHAIN_H

#include <stdint.h>
#include <stddef.h>
#include "rds.h"

#define RX_FS_IN        160000
#define RX_FS_OUT       16000
#define RX_DECIM        (RX_FS_IN / RX_FS_OUT)   /* 10 */
#define RX_DEMOD_MAXTAPS 255                     /* odd */
#define RX_WFM1_MAX     32                       /* >= WFM1_TAPS */
#define RX_WFM2_MAX     56                       /* >= WFM2_TAPS */
#define RX_AN_TAPS      64                       /* auto-notch LMS predictor length */
#define RX_AN_DELAY     24                       /* auto-notch decorrelation delay (samples) */
#define RX_MPX_BLOCK    160                      /* MPX samples handed to RDS at a time */

typedef enum {
    RX_MODE_USB = 0, RX_MODE_LSB, RX_MODE_CW, RX_MODE_AM,   /* values kept from v1 */
    RX_MODE_SAM,        /* synchronous AM, both sidebands: passband +-bw_hi        */
    RX_MODE_SAMU,       /* synchronous AM, upper sideband: bw_lo..bw_hi           */
    RX_MODE_SAML,       /* synchronous AM, lower sideband: -bw_hi..-bw_lo         */
    RX_MODE_NFM,        /* narrow FM: channel +-bw_hi, audio high-pass at bw_lo   */
    RX_MODE_WFM,        /* broadcast FM, mono/stereo + RDS; bw ignored            */
    RX_MODE_COUNT
} rx_mode_t;

typedef struct { float re, im; } rx_cf32;
typedef struct { float b0, b1, b2, a1, a2; } rx_biquad_t;      /* a0 = 1 */
typedef struct { float x1, x2, y1, y2; } rx_bqstate_t;

/* Everything rx_set_mode() computes; rx_copy_mode() swaps it as one piece. */
typedef struct {
    rx_mode_t mode;
    float     bw_lo_hz, bw_hi_hz;    /* as requested (after clamping) */
    int       ntaps;                 /* demod / NFM channel filter */
    float     hr[RX_DEMOD_MAXTAPS], hi[RX_DEMOD_MAXTAPS];
    int       hpf_on, lpf_on;        /* audio high-pass (-6 dB at bw_lo), NFM 3 kHz low-pass */
    rx_biquad_t hpf, lpf;
    float     deemph_a;              /* NFM de-emphasis pole (0 = off) */
    float     out_gain;              /* audio scale */
} rx_modecfg_t;

typedef struct { int on; rx_biquad_t bq; float freq_hz, width_hz; } rx_notchcfg_t;

typedef struct {
    /* configuration */
    rx_modecfg_t m;
    int       iq_swap;               /* 0: I=R slot, Q=L slot (stock wiring) */
    int       q_invert;              /* flip spectrum (sideband orientation fix) */
    float     shift_hz;
    rx_notchcfg_t notch[2]; volatile int notch_sel;   /* double buffer: ISR reads [sel] */
    volatile int autonotch_on;
    volatile int stereo_on;          /* WFM: output L/R when the pilot is locked */
    volatile int rds_on;             /* WFM: run the RDS decoder */
    volatile float wfm_deemph_a;     /* WFM de-emphasis pole at 16 kHz (0 = off) */

    /* NCO (complex phasor recurrence, renormalised) */
    float nco_re, nco_im, step_re, step_im;
    int   nco_renorm;

    /* decimators: history duplicated so the FIR window is contiguous */
    rx_cf32 d1[2 * 32]; int d1_pos, d1_phase;
    rx_cf32 d2[2 * 48]; int d2_pos, d2_phase;

    /* demod / NFM channel filter history: fixed length so taps swap without a gap */
    rx_cf32 fh[2 * RX_DEMOD_MAXTAPS]; int f_pos;

    /* AM / SAM */
    float am_dc;                     /* carrier/DC removal */
    float sam_re, sam_im;            /* carrier phasor (conjugate applied) */
    float sam_freq;                  /* rad/sample at 16 kHz */
    rx_cf32 sam_c1, sam_c2;          /* carrier low-pass */
    float sam_amp, sam_lock;

    /* NFM */
    rx_cf32 fm_prev;
    float nfm_h[2 * 48]; int nfm_pos, nfm_phase;
    float deemph_y;

    /* audio post filters */
    rx_bqstate_t hpf_s, lpf_s, notch_s;
    float an_w[RX_AN_TAPS];
    float an_buf[2 * (RX_AN_TAPS + RX_AN_DELAY)]; int an_pos;
    float an_pow;

    /* WFM */
    rx_cf32 wfm_prev;
    float pl_re, pl_im;              /* pilot phasor: pilot ~ sin(theta) = pl_im */
    float pl_c0, pl_s0;              /* nominal 19 kHz step */
    float pl_int;                    /* loop integrator, rad/sample */
    float pl_i, pl_q;                /* lock detector: in-phase / quadrature pilot amplitude */
    float pl_e;                      /* filtered phase detector */
    int   pl_lock;
    float d_gain;                    /* L-R gain (discriminator sinc droop at 38 kHz) */
    rx_cf32 w1[2 * RX_WFM1_MAX]; int w1_pos, w1_phase;
    rx_cf32 w2[2 * RX_WFM2_MAX]; int w2_pos, w2_phase;
    float de_l, de_r;
    float mpx_buf[RX_MPX_BLOCK]; int mpx_n;
    rds_t rds;

    float lvl_acc; uint32_t lvl_n;   /* S-meter: channel power accumulator */
} rx_t;

void   rx_init(rx_t *rx);
/* Set where the wanted signal is in the 160 kHz IQ window (Hz, + = above LO). */
void   rx_set_shift(rx_t *rx, float shift_hz);
/* Select demod + passband. Recomputes the filters (not ISR-cheap).
 *   USB/CW, SAMU : bw_lo..bw_hi above the carrier; LSB, SAML: mirrored below.
 *   AM, SAM      : +-bw_hi; bw_lo > 20 Hz adds an audio high-pass, -6 dB at bw_lo.
 *   NFM          : channel +-bw_hi (2.5..8 kHz, default 6 kHz); audio high-pass at bw_lo.
 *   WFM          : bw ignored.
 * Edges are the -6 dB points. bw_hi is limited to 5 kHz by the 16 kHz path. */
void   rx_set_mode(rx_t *rx, rx_mode_t mode, float bw_lo_hz, float bw_hi_hz);
/* Copy the demod configuration (mode, passband, filter taps) from a staging rx_t
 * prepared with rx_set_mode(): lets the slow filter design run outside the ISR
 * and the swap happen in a short critical section. Same mode: history is kept
 * (no gap). Different mode: the demod state restarts. */
void   rx_copy_mode(rx_t *dst, const rx_t *src);
/* The same with a bare configuration (2 KB instead of a whole rx_t for staging):
 * rx_design_mode() is the slow part, rx_apply_mode() the short swap. */
void   rx_design_mode(rx_modecfg_t *m, rx_mode_t mode, float bw_lo_hz, float bw_hi_hz);
void   rx_apply_mode(rx_t *dst, const rx_modecfg_t *m);
/* Mean channel power since the last call, dBFS (full-scale tone = 0).
 * SSB/CW/AM: in the passband; SAM: 16 kHz channel; NFM: channel filter output
 * (before the discriminator); WFM: the whole 160 kHz IQ (before the discriminator). */
float  rx_take_level_db(rx_t *rx);
/* Process `frames` stereo int16 frames (L,R interleaved). Writes up to `cap`
 * 16 kHz audio samples to `audio`, returns the count (~frames/10, phase-exact).
 * WFM: the mono sum (L+R)/2. */
size_t rx_process(rx_t *rx, const int16_t *lr, size_t frames, float *audio, size_t cap);
/* As rx_process, with separate left/right outputs (each up to `cap`). Only WFM
 * with stereo enabled and the pilot locked gives L != R; otherwise both = mono. */
size_t rx_process_stereo(rx_t *rx, const int16_t *lr, size_t frames,
                         float *left, float *right, size_t cap);

/* WFM */
void   rx_set_stereo(rx_t *rx, int enable);              /* default on */
int    rx_stereo_pilot(const rx_t *rx);                  /* 1: 19 kHz pilot locked ("WFM-ST") */
void   rx_set_deemphasis(rx_t *rx, float tau_us);        /* 50 (default), 75, 0 = off */
void   rx_set_rds(rx_t *rx, int enable);                 /* default on */
const rds_t *rx_rds(const rx_t *rx);                     /* PS/RT/PI: see rds.h */

/* SAM */
int    rx_sam_locked(const rx_t *rx);
float  rx_sam_offset_hz(const rx_t *rx);                 /* carrier offset tracked by the PLL */

/* Audio notches (16 kHz audio, every mode except WFM) */
void   rx_set_notch(rx_t *rx, int enable, float freq_hz, float width_hz);
void   rx_set_autonotch(rx_t *rx, int enable);

#endif

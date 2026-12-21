/* sonde_iq.h — ISR-side front end for the radiosonde decoders (RS41).
 *
 *   SAI IQ (int16, 160 kHz, L slot = Q, R slot = I; same slot order, iq_swap and
 *   q_invert meaning as dsp/rx_chain.c)
 *     -> NCO shift by -shift_hz (same convention as rx_set_shift(): the dial
 *        frequency moves to 0 Hz)
 *     -> /5 decimating low-pass (48 taps, flat to +-10 kHz, >= 60 dB from 22 kHz)
 *     -> complex int16 at 32 kHz (x gain) into a lock-free single-producer /
 *        single-consumer ring that the main loop drains (decoders/rs41_rx.c).
 *
 * 32 kHz = 6.67 samples per 4800 Bd symbol. The +-10 kHz passband holds an RS41
 * (+-2.4 kHz deviation, ~9.6 kHz occupied) that is up to +-5 kHz off the dial.
 *
 * Cost per 160 kHz input frame: slot fetch + NCO (4 mul, 2 add, phasor update
 * 4 mul 2 add) + history push (4 stores), and every 5th frame a 48-tap real FIR
 * on complex data (96 MAC) + saturate + ring store: ~19 MAC per input frame.
 * Measured: ~100 Cortex-M7 instructions per input frame (Unicorn count, -O2),
 * 16 M instr/s at 160 kHz: roughly 2-3 % of the 480 MHz M7 (dual issue).
 *
 * Threading: sonde_iq_process() runs in the SAI DMA ISR (producer);
 * sonde_iq_read() / sonde_iq_available() in the main loop (consumer). The
 * setters are single-word writes, safe while the ISR runs. sonde_iq_attach()
 * must be called with the front end disabled (sonde_iq_enable(s, 0)) or before
 * the ISR is started.
 * Portable C11 (stdatomic), no allocation, no platform headers.
 */
#ifndef SONDE_IQ_H
#define SONDE_IQ_H

#include <stdint.h>
#include <stddef.h>
#include <stdatomic.h>

#define SONDE_IQ_FS_IN   160000
#define SONDE_IQ_DECIM   5
#define SONDE_IQ_FS_OUT  (SONDE_IQ_FS_IN / SONDE_IQ_DECIM)   /* 32000 */
#define SONDE_IQ_TAPS    48
#define SONDE_IQ_RING_DEFAULT 8192        /* complex samples (32 KB, 256 ms at 32 kHz) */

typedef struct { int16_t re, im; } sonde_iq_sample_t;

typedef struct {
    /* configuration: written by the main loop, read by the ISR */
    volatile int   enabled;
    volatile int   iq_swap, q_invert;   /* as rx_t: copy s_rx.iq_swap / s_rx.q_invert */
    volatile float step_re, step_im;    /* NCO step e^{-j 2 pi shift / Fs} */
    volatile float out_scale;           /* float (+-1.0 full scale) -> int16 */
    float shift_hz;

    /* ISR state */
    float nco_re, nco_im;
    int   nco_renorm;
    float hr[2 * SONDE_IQ_TAPS], hi[2 * SONDE_IQ_TAPS];   /* history, duplicated */
    int   pos, phase;
    float h[SONDE_IQ_TAPS];             /* decimation low-pass taps */

    /* ring (power-of-two length): ISR writes head, main loop writes tail */
    sonde_iq_sample_t *ring;
    uint32_t ring_mask;
    atomic_uint head, tail;
    atomic_uint overruns;               /* samples dropped because the ring was full */
    atomic_uint clipped;                /* output samples saturated to int16 */
} sonde_iq_t;

/* Zero the state and design the filter (slow: libm, call once at start).
 * ring may be NULL (then attach later); ring_len must be a power of two. */
void   sonde_iq_init(sonde_iq_t *s, sonde_iq_sample_t *ring, uint32_t ring_len);
/* Give / replace the ring (front end disabled, or before the ISR runs). */
void   sonde_iq_attach(sonde_iq_t *s, sonde_iq_sample_t *ring, uint32_t ring_len);
void   sonde_iq_enable(sonde_iq_t *s, int on);
/* Where the dial frequency is in the 160 kHz IQ (Hz above the tuner LO), exactly
 * the value passed to rx_set_shift(). Uses cos/sin: call on retune, not per sample. */
void   sonde_iq_set_shift(sonde_iq_t *s, float shift_hz);
void   sonde_iq_set_iq(sonde_iq_t *s, int iq_swap, int q_invert);
/* Output gain before int16 quantisation (default 4 = +12 dB: the 32 kHz channel
 * is 7 dB quieter than the 160 kHz input; the int16 saturates above -12 dBFS
 * in-channel, which the FM demodulator tolerates). */
void   sonde_iq_set_gain(sonde_iq_t *s, float gain);

/* ISR: `frames` stereo int16 frames (L,R interleaved), the same block that
 * rx_process() gets. Returns at once when disabled or without a ring. */
void   sonde_iq_process(sonde_iq_t *s, const int16_t *lr, size_t frames);

/* Main loop: samples waiting, read up to `max` (returns the count), drop all. */
uint32_t sonde_iq_available(sonde_iq_t *s);
size_t   sonde_iq_read(sonde_iq_t *s, sonde_iq_sample_t *dst, size_t max);
void     sonde_iq_flush(sonde_iq_t *s);
/* Counters since the last call (and reset them). */
uint32_t sonde_iq_take_overruns(sonde_iq_t *s);
uint32_t sonde_iq_take_clipped(sonde_iq_t *s);

#endif

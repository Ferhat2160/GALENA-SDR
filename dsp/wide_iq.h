/* wide_iq.h — ISR-side tap of the full-rate IQ for wide-band decoders (LoRa /
 * Meshtastic, decoders/mesh_rx.c).
 *
 *   SAI IQ (int16, 160 kHz, L slot = Q, R slot = I; same slot order, iq_swap and
 *   q_invert meaning as dsp/rx_chain.c)
 *     -> optional NCO shift by -shift_hz (same convention as rx_set_shift() and
 *        sonde_iq_set_shift(): the given frequency moves to 0 Hz)
 *     -> complex int16 at the full 160 kHz (no filtering, no decimation) into a
 *        lock-free single-producer / single-consumer ring the main loop drains.
 *
 * For mesh_rx, leave the shift at 0 (the stream stays centred on the codec's
 * alias-free passband, which the LoRa resampler is designed around) and give
 * the channel's position to the decoder instead (mesh cfg phy.chan_hz = the
 * value passed to rx_set_shift(), e.g. +12000). A non-zero shift here works too
 * (then set phy.band_center_hz = -shift_hz and phy.chan_hz = 0).
 *
 * Cost per 160 kHz input frame: shift 0 -> slot select + optional negate +
 * two 16-bit stores (integer only, ~8 instructions); with a shift: float NCO
 * (8 mul, 6 add) + rounding/saturation (~30 instructions). 1.3-5 M instr/s:
 * 0.3-1 % of the 480 MHz M7.
 *
 * Threading: wide_iq_process() runs in the SAI DMA ISR (producer);
 * wide_iq_read() / wide_iq_available() / wide_iq_flush() in the main loop
 * (consumer). Setters are single-word writes, safe while the ISR runs (a
 * set_shift() between the two step words gives one block with a slightly
 * wrong step, harmless). wide_iq_attach() must be called with the tap
 * disabled or before the ISR is started.
 * Portable C11 (stdatomic), no allocation, no platform headers.
 */
#ifndef WIDE_IQ_H
#define WIDE_IQ_H

#include <stdint.h>
#include <stddef.h>
#include <stdatomic.h>

#define WIDE_IQ_FS           160000
#define WIDE_IQ_RING_DEFAULT 16384        /* complex samples: 64 KB, 102 ms at 160 kHz */

typedef struct { int16_t re, im; } wide_iq_sample_t;

typedef struct {
    /* configuration: written by the main loop, read by the ISR */
    volatile int   enabled;
    volatile int   iq_swap, q_invert;   /* as rx_t: copy s_rx.iq_swap / s_rx.q_invert */
    volatile int   nco_on;              /* shift != 0 */
    volatile float step_re, step_im;    /* NCO step e^{-j 2 pi shift / Fs} */
    float shift_hz;

    /* ISR state */
    float nco_re, nco_im;
    int   nco_renorm;

    /* ring (power-of-two length): ISR writes head, main loop writes tail */
    wide_iq_sample_t *ring;
    uint32_t ring_mask;
    atomic_uint head, tail;
    atomic_uint overruns;               /* samples dropped because the ring was full */
    atomic_uint clipped;                /* NCO output saturated to int16 */
} wide_iq_t;

/* Zero the state. ring may be NULL (attach later); ring_len must be a power of two. */
void   wide_iq_init(wide_iq_t *s, wide_iq_sample_t *ring, uint32_t ring_len);
void   wide_iq_attach(wide_iq_t *s, wide_iq_sample_t *ring, uint32_t ring_len);
void   wide_iq_enable(wide_iq_t *s, int on);
/* Frequency (Hz above the tuner LO) that becomes 0 Hz; 0 = no NCO. cos/sin: call on retune only. */
void   wide_iq_set_shift(wide_iq_t *s, float shift_hz);
void   wide_iq_set_iq(wide_iq_t *s, int iq_swap, int q_invert);

/* ISR: `frames` stereo int16 frames (L,R interleaved), the same block that
 * rx_process() gets. Returns at once when disabled or without a ring. */
void   wide_iq_process(wide_iq_t *s, const int16_t *lr, size_t frames);

/* Main loop: samples waiting; read up to `max` complex samples into iq
 * (interleaved re,im: 2*max int16), returns the count; drop all. */
uint32_t wide_iq_available(wide_iq_t *s);
size_t   wide_iq_read(wide_iq_t *s, int16_t *iq, size_t max);
void     wide_iq_flush(wide_iq_t *s);
uint32_t wide_iq_take_overruns(wide_iq_t *s);
uint32_t wide_iq_take_clipped(wide_iq_t *s);

#endif

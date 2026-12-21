/* sstv_rx.h — slow-scan TV (SSTV) image decoder.
 *
 * Input: demodulated real audio, 16 kHz float, nominal +-1 (the same feed as
 * the other decoders): USB for HF SSTV (e.g. 14.230 MHz), NFM for the ISS
 * (145.800 MHz; FM discriminator -> 750 us de-emphasis -> 3 kHz low-pass, so
 * tone amplitudes are tilted: nothing here depends on amplitude).
 *
 * Chain (decoders/sstv_rx.c):
 *   16 kHz audio -> mix down by 1750 Hz -> complex 64-tap low-pass (+-1.3 kHz)
 *   decimating to 8 kHz -> FM discriminator arg(z[n] conj z[n-1]) (fast atan2;
 *   a sample whose power drops below 1/20 of the running mean holds the last
 *   frequency: click suppression) -> instantaneous frequency, 8 kHz, kept in
 *   a 2 s uint16 ring (1/16 Hz units) -> 1 ms means in a 1 s ring.
 *   VIS: on the 1 ms stream, every ms: leader 1900 (270 ms checked), start bit,
 *   7 data bits LSB first + even parity, stop bit, all at 30 ms; the offset of
 *   leader and start/stop bits from 1900/1200 Hz gives the mistuning (+-200 Hz
 *   by default); best-scoring alignment within 10 ms, then the 1900 -> 1200 Hz
 *   start-bit edge is located at 8 kHz resolution.
 *   Lines (buffered: a line is processed once all its samples plus the sync
 *   search window are in the ring): matched filter on a soft "sync-ness" of
 *   the frequency (1200 Hz -> 1, >= 1400 Hz -> 0) with guard bands, refined to
 *   a fraction of a sample on the sync's rising edge (1200 -> 1500 Hz porch,
 *   present in every mode). Sync times feed a robust least-squares line
 *   (intercept = timing, slope = line period: slant correction for the
 *   sender's sample clock, +-0.6 %); pixels are means of the frequency over
 *   each output pixel's span or the pixel window below, whichever is longer
 *   (so 512/640/800-pixel modes are box-filtered to 320), 1500 Hz = 0,
 *   2300 Hz = 255, after subtracting the offset (tracked from the sync pulses
 *   during the image).
 *   Colour: Martin/Scottie GBR; Robot/PD YCrCb, ITU-R BT.601 studio range
 *   (Y 16..235) as sent by MMSSTV/PySSTV (unverified against an on-air ISS
 *   image). Robot 36 alternates R-Y / B-Y per line (picked by the 1500/2300 Hz
 *   separator); lines are emitted in pairs sharing both chroma lines. PD sends
 *   two image lines per transmission line: both are emitted.
 *   Start without VIS (cfg.sync_start): in idle, sync pulses (1 ms stream) of
 *   a mode's sync length at its line period: 4 consecutive (any mode) or 3
 *   (cfg.force_mode, gaps allowed). The image starts at the oldest pulse of
 *   the chain, or earlier syncs found by stepping back one line period at a
 *   time while the 2 s ring allows; line numbers count from the earliest sync
 *   found, and lines that already left the ring are skipped (the first
 *   on_line index may then be > 0). The real line number is unknown here.
 *   Pixel window: each pixel is the mean frequency over at least 0.4 ms (luma,
 *   RGB) / 0.8 ms (chroma) centred on it - about the video bandwidth an SSB or
 *   NFM channel carries - widened up to 4x as the measured frequency noise
 *   inside the sync pulses grows (weak signals: less grain, softer picture).
 *   Abort: no valid sync for max(8 lines, 10 s), a new VIS, or reset.
 *
 * Modes (Dayton paper timings, slowrx/MMSSTV VIS codes): Robot 36, Robot 72,
 * Martin M1, M2, Scottie S1, S2, DX, PD 50/90/120/160/180/240/290.
 *
 * Sources (techniques only, fresh code): JL Barber, "Proposal for SSTV mode
 * specifications" (Dayton 2000); slowrx (Oona Raisanen, ISC); QSSTV (GPL).
 *
 * Memory (one malloc in sstv_rx_create, freed in sstv_rx_destroy;
 * sstv_rx_mem_bytes()): 50.5 KB on the M7: 32 KB frequency ring (2 s), 4 KB
 * 1 ms ring, 5 KB sync-time history (slant fit), 3.2 KB sync search work area,
 * 3.2 KB line buffers, 1.8 KB filter/mixer. No static state, no image held.
 *
 * CPU (Cortex-M7 instruction count in Unicorn, `make -C host sstv_m7`, 40 s of
 * PD 120 at 20 dB SNR incl. VIS): 6.1 M instructions per second of audio
 * (1.3 % of 480 MHz at CPI 1); largest sstv_rx_push(1024) 0.93 M instructions
 * (~2-3 ms). Per 16 kHz sample: mixer + half a 64-tap complex FIR; per 8 kHz
 * sample one atan2; each image line is processed in one go when complete.
 *
 * Callbacks are called from inside sstv_rx_push().
 */
#ifndef SSTV_RX_H
#define SSTV_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SSTV_MAX_WIDTH 320                   /* every emitted line is <= this */

typedef enum {
    SSTV_MODE_AUTO = 0,                      /* from the VIS code */
    SSTV_R36, SSTV_R72,
    SSTV_M1, SSTV_M2,
    SSTV_S1, SSTV_S2, SSTV_SDX,
    SSTV_PD50, SSTV_PD90, SSTV_PD120, SSTV_PD160, SSTV_PD180, SSTV_PD240, SSTV_PD290,
    SSTV_MODE_COUNT
} sstv_mode_t;

typedef enum { SSTV_IDLE = 0, SSTV_RECEIVING } sstv_state_t;

typedef struct {
    int         sample_rate;                 /* 16000 (only) */
    sstv_mode_t force_mode;                  /* AUTO: mode from the VIS (default). Else
                                                decode every image as this mode (VIS with
                                                any code, or sync-pulse start) */
    bool        sync_start;                  /* start on a train of sync pulses when the VIS
                                                was missed (default true) */
    bool        slant_correct;               /* fit the line period (default true) */
    float       max_offset_hz;               /* VIS mistuning search, default 200 */
} sstv_rx_cfg_t;

typedef struct {
    sstv_mode_t mode;
    const char *name;                        /* "Robot 36", "PD 120", ... */
    int         width;                       /* emitted pixels per line (<= 320) */
    int         height;                      /* image lines (true count, e.g. 496 for PD 120) */
    int         native_width;                /* transmitted pixels per line (640 for PD 120) */
    int         vis;                         /* VIS code heard, -1 if started on sync pulses */
    float       foff_hz;                     /* mistuning estimate at the start */
} sstv_image_info_t;

typedef struct {
    void (*on_start)(const sstv_image_info_t *info, void *user);
    /* line 0..height-1 in order, rgb = width * 3 bytes (R,G,B), valid during the call */
    void (*on_line)(int line, int width, const uint8_t *rgb, void *user);
    /* complete: all height lines sent; else aborted (signal lost, new VIS, reset) */
    void (*on_end)(bool complete, int lines_sent, void *user);
} sstv_rx_cbs_t;

typedef struct {
    sstv_state_t state;
    sstv_mode_t  mode;                       /* current / last image */
    int          line, height;               /* image lines sent so far / total */
    float        foff_hz;                    /* tuning offset (+ = tones too high) */
    float        sync_q;                     /* last lines' sync quality 0..1 (>0.6 good) */
    float        noise_hz;                   /* frequency rms jitter inside sync pulses */
    float        clock_ppm;                  /* sender line-period error from the slant fit */
    uint32_t     vis_ok, vis_unknown;        /* VIS codes decoded: known mode / other */
    uint32_t     images, images_complete, sync_starts;
    size_t       mem_bytes;
} sstv_rx_status_t;

typedef struct sstv_rx sstv_rx_t;

void        sstv_rx_default_cfg(sstv_rx_cfg_t *cfg);
/* Allocates everything (NULL on bad cfg / out of memory). cbs is copied. */
sstv_rx_t  *sstv_rx_create(const sstv_rx_cfg_t *cfg, const sstv_rx_cbs_t *cbs, void *user);
void        sstv_rx_destroy(sstv_rx_t *r);
/* Abort any image (on_end(false) if one was running) and clear the history. */
void        sstv_rx_reset(sstv_rx_t *r);
/* Change the forced mode (cheap, takes effect at the next image start). */
void        sstv_rx_set_force_mode(sstv_rx_t *r, sstv_mode_t m);
/* Push n samples of 16 kHz audio (any n). */
void        sstv_rx_push(sstv_rx_t *r, const float *x, size_t n);
void        sstv_rx_get_status(const sstv_rx_t *r, sstv_rx_status_t *st);
size_t      sstv_rx_mem_bytes(const sstv_rx_cfg_t *cfg);
/* Mode table: name, native size, VIS code, line period (ms). NULL/false for AUTO. */
const char *sstv_mode_name(sstv_mode_t m);
bool        sstv_mode_info(sstv_mode_t m, int *native_w, int *height, int *vis, float *line_ms);

#endif

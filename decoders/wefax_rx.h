/* wefax_rx.h — HF radiofax (WEFAX) picture decoder.
 *
 * HF weather fax (e.g. the Bureau of Meteorology's VMC Charleville and VMW
 * Wiluna): FM of an audio sub-carrier, 1500 Hz black .. 2300 Hz white
 * (centre 1900 Hz), received in USB with the dial 1.9 kHz below the assigned
 * frequency. 120 lines per minute, index of cooperation (IOC) 576: about 1810
 * pixels per line, sent left to right, the chart top first.
 * Sequence: start tone (black/white alternating at 300 Hz; 675 Hz for IOC 288)
 * for 5-10 s, phasing for 30 s (black lines with a white pulse 5 % of the line
 * long, centred on the line start), the chart, stop tone (450 Hz) for 5 s.
 *
 * Input: demodulated real audio, 16 kHz float (the decoder feed).
 * Chain (decoders/wefax_rx.c):
 *   audio -> mix down by centre_hz -> 48-tap complex low-pass (+-1.1 kHz)
 *   decimating to 8 kHz -> FM discriminator arg(z[n] conj z[n-1]) (a sample
 *   whose power is below 1/20 of the running mean holds the last frequency)
 *   -> grey = (f - centre + deviation) / (2 deviation), 0 black .. 1 white
 *   -> line assembly: a free-running line clock (60/lpm s), each output pixel
 *      the mean of its share of the line -> on_line.
 *   Start / stop tones: Goertzel at 300, 675 and 450 Hz on the discriminator
 *   output over 0.25 s blocks; the tone's share of the frequency variance
 *   > 0.4 for 1.5 s.
 *   Phasing: a line whose brightest 5 % stretch is far above the rest (rest
 *   dark) is a phasing line; three in a row at the same place (twenty while
 *   a chart is being received) set the line clock so that the pulse centre is
 *   the line start.
 * States: FREE (from start-up: lines are sent as they come, for a chart
 * already under way), START (start tone heard: on_start, waiting for
 * phasing; after 40 s without, the chart starts anyway), PHASING (lines not
 * sent), IMAGE (lines sent), DONE (stop tone: on_end; nothing sent until the
 * next start tone or phasing). Phasing seen in FREE, IMAGE or DONE starts a
 * new chart too (a missed start tone).
 *
 * Memory: the struct (~6 KB with a 640-pixel line); no allocation.
 * Callbacks are called from inside wefax_rx_push().
 */
#ifndef WEFAX_RX_H
#define WEFAX_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define WEFAX_MAX_W 640                      /* output pixels per line, at most */
#define WEFAX_FIR   48

typedef enum { WEFAX_FREE = 0, WEFAX_START, WEFAX_PHASING, WEFAX_IMAGE, WEFAX_DONE } wefax_state_t;

typedef struct {
    int   sample_rate;                       /* 16000 (even) */
    float center_hz;                         /* 1900 */
    float deviation_hz;                      /* 400: black centre-400, white centre+400 */
    float lpm;                               /* lines per minute, 120 */
    int   width;                             /* output pixels per line (<= WEFAX_MAX_W), default 320 */
} wefax_rx_cfg_t;

typedef struct {
    void (*on_start)(int ioc, void *user);   /* new chart: 576 / 288 from the start tone, 0 from phasing */
    /* one fax line, width pixels 0 (black) .. 255 (white), valid during the call */
    void (*on_line)(const uint8_t *px, int width, void *user);
    void (*on_end)(void *user);              /* stop tone */
} wefax_rx_cbs_t;

typedef struct {
    wefax_state_t state;
    uint32_t lines;                          /* lines sent in this chart */
    uint32_t charts, phasings;               /* start tones / phasing alignments seen */
    float    tone_hz;                        /* tone heard in the last block (0 = none) */
    float    level;                          /* mean grey of the last line, 0..1 */
} wefax_rx_status_t;

typedef struct {
    wefax_rx_cfg_t cfg;
    wefax_rx_cbs_t cbs;
    void          *user;
    float h[WEFAX_FIR];
    float xr[2 * WEFAX_FIR], xi[2 * WEFAX_FIR];
    int   xpos, odd;
    float nco_re, nco_im, rot_re, rot_im;
    int   renorm;
    float pr, pi_, pmean, fhold;             /* discriminator */
    /* tones */
    float g_c[3], g_s1[3], g_s2[3];          /* Goertzel 300, 450, 675 Hz */
    float t_sum, t_sum2;
    float dc;                                /* last block's mean frequency */
    int   t_n;
    int   run[3];                            /* consecutive blocks with each tone */
    float tone_hz;
    /* lines */
    float line_len;                          /* 8 kHz samples per line */
    float pos;
    bool  skip;                              /* the line under way is cut by a re-phase */
    float acc[WEFAX_MAX_W];
    uint16_t cnt[WEFAX_MAX_W];
    uint8_t px[WEFAX_MAX_W];
    uint8_t pend[WEFAX_MAX_W];               /* first line after phasing, held */
    int   ph_run, ph_last;                   /* phasing lines in a row, pulse position */
    wefax_state_t state;
    uint32_t start_lines;                    /* lines since the start tone */
    uint32_t lines, charts, phasings;
    float level;
} wefax_rx_t;

void wefax_rx_default_cfg(wefax_rx_cfg_t *cfg);
void wefax_rx_init(wefax_rx_t *rx, const wefax_rx_cfg_t *cfg, const wefax_rx_cbs_t *cbs, void *user);
void wefax_rx_reset(wefax_rx_t *rx);
void wefax_rx_push(wefax_rx_t *rx, const float *x, size_t n);
void wefax_rx_get_status(const wefax_rx_t *rx, wefax_rx_status_t *st);
const char *wefax_state_name(wefax_state_t s);

#endif

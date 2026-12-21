/* wspr_rx.h — WSPR-2 receive engine: slot capture + wsprd-derived decoder.
 *
 * Feed demodulated USB audio (real, e.g. 16 kHz) with the UTC time of each
 * block's first sample. The engine mixes the WSPR window (f_center +-150 Hz,
 * normally 1500 Hz) to complex baseband, decimates to 375 Hz and stores the
 * 114 s after each even UTC minute as block-floating int8. When the window is
 * complete a decode becomes pending; call wspr_rx_decode() from the main loop
 * (the slow part: ~0.2-0.5 s on the M7 for a few signals, ~3 s for a busy
 * band, see wspr_dec.h).
 *
 * Memory (all static, no malloc): 86.2 KB capture + 25.5 KB decoder scratch
 * in AXI SRAM (section .axisram on the target), 31 KB .bss; see wspr_dec.h.
 * Not reentrant; call push and decode from the same thread. Audio pushed while
 * a decode is pending is dropped (the next capture starts when the decode is
 * done, up to WSPR_RX_LATE_JOIN_S into the slot, the missed start zero-filled).
 */
#ifndef WSPR_RX_H
#define WSPR_RX_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "wspr_dec.h"

#define WSPR_RX_LATE_JOIN_S 10      /* join a slot at most this late (s) */

typedef struct {
    char    text[WSPR_MSG_LEN]; /* "K1ABC FN42 37", "PJ4/K1ABC 37", "<PJ4/K1ABC> FK52UD 37" */
    int     type;               /* WSPR message type 1, 2, 3 */
    float   snr_db;             /* WSJT-X style, 2500 Hz reference bandwidth */
    float   dt_s;               /* start time vs nominal (slot + 1 s), WSJT-X DT */
    float   freq_hz;            /* audio frequency, centre of the 4 tones */
    float   drift_hz;           /* frequency drift over the transmission (Hz) */
    int64_t slot_start_ms;      /* UTC ms of the slot (even minute) */
} wspr_decode_t;

typedef void (*wspr_rx_cb)(const wspr_decode_t *d, void *user);

/* sample_rate: 8000..16000 in 1000 Hz steps; f_center_hz: audio frequency of
 * the WSPR window centre (1500 for a standard dial). Clears the call hash table
 * only on the first start. Returns false on bad parameters. */
bool wspr_rx_start(int sample_rate, float f_center_hz);
void wspr_rx_stop(void);

/* Push audio. t0_ms = UTC milliseconds of x[0]. Returns true if a decode
 * became pending during this call. */
bool wspr_rx_push(const float *x, size_t n, int64_t t0_ms);

bool wspr_rx_decode_pending(void);
bool wspr_rx_capturing(void);
/* Seconds of the current slot captured so far (for a progress indicator). */
float wspr_rx_capture_s(void);

/* Decode the captured slot; calls cb per unique message (ascending frequency)
 * with snr_db >= min_snr_db. Returns the number reported. */
int  wspr_rx_decode(wspr_rx_cb cb, void *user, float min_snr_db);

/* Decoder tuning (passes, search range, Fano limits); defaults from
 * wspr_dec_default_cfg(). Takes effect at the next decode. */
wspr_dec_cfg_t *wspr_rx_cfg(void);

/* Direct access for tests / tools. */
wspr_iq_t *wspr_rx_iq(void);

#endif

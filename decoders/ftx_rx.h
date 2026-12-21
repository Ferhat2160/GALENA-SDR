/* ftx_rx.h — FT8 / FT4 receive engine on top of ft8_lib (kgoba, MIT).
 *
 * Feed 16 kHz demodulated USB audio with the UTC time of each block's first
 * sample. The engine aligns to the 15 s (FT8) / 7.5 s (FT4) slot grid, fills
 * the ft8_lib waterfall, and marks a decode as pending once enough of the slot
 * is captured. Call ftx_rx_decode() from the main loop (it is the slow part).
 *
 * The slot is kept as 4 kHz complex baseband (decoders/ftx_bb) and the
 * ft8_lib waterfall is computed from it. Decoding (default 2 passes, max 3):
 *   1. candidate search (ft8_lib Costas score) and LDPC on waterfall metrics;
 *   2. the strongest failures are re-demodulated coherently from the baseband
 *      (refined time/frequency, 3-symbol bit metrics as WSJT-X ft8b) and
 *      retried, also with a-priori bits (decoders/ftx_dec): "CQ" always,
 *      MYCALL / MYCALL+DXCALL once set;
 *   3. decoded signals are subtracted from the baseband (WSJT-X subtractft8
 *      style), the waterfall rebuilt, and the search repeated where it changed.
 *
 * Memory: baseband store + waterfall + FFT/work buffers come from malloc (put
 * the heap in AXI-SRAM on target). FT8 @16 kHz, 200..3000 Hz: 320 KiB, FT4:
 * 160 KiB; ftx_rx_mem_bytes() reports the exact figure. Cortex-M7 cost (host/
 * m7bench): ~0.64 G instructions for a crowded FT8 slot, ~0.46 G for FT4.
 */
#ifndef FTX_RX_H
#define FTX_RX_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef enum { FTX_RX_FT8 = 0, FTX_RX_FT4 = 1 } ftx_rx_proto_t;

typedef struct {
    char    text[40];      /* e.g. "CQ K1ABC FN42" */
    float   snr_db;        /* WSJT-X style, 2500 Hz reference bandwidth */
    float   dt_s;          /* time offset vs nominal 0.5 s start (WSJT-X DT) */
    float   freq_hz;       /* audio frequency of the lowest tone */
    int64_t slot_start_ms; /* UTC ms of the slot this came from */
    uint8_t pass;          /* 1..3: decode pass (2+ = found after subtraction) */
    uint8_t ap;            /* 0 = plain decode, else AP type (1 CQ, 2 MYCALL, 3 MYCALL+DXCALL) */
    uint8_t hard_errors;   /* received hard decisions that disagree with the codeword (of 174) */
} ftx_decode_t;

typedef void (*ftx_rx_cb)(const ftx_decode_t *d, void *user);

bool ftx_rx_start(ftx_rx_proto_t proto, int sample_rate, float f_min, float f_max);
void ftx_rx_stop(void);

/* Push audio. t0_ms = UTC milliseconds of x[0]. Cheap per sample; runs one
 * STFT block per symbol period. Returns true if a decode became pending. */
bool ftx_rx_push(const float *x, size_t n, int64_t t0_ms);

bool ftx_rx_decode_pending(void);
/* Run the decode for the captured slot; calls cb for each unique message.
 * Returns number of messages. min_snr_db filters weak decodes (MIN SNR knob). */
int  ftx_rx_decode(ftx_rx_cb cb, void *user, float min_snr_db);

/* ---- tuning / extras (optional; defaults are what the firmware should use) */
typedef struct {
    int   max_passes;          /* 1 = no subtraction; default 2 (pass 3: ~1% more, +15% time) */
    bool  ap;                  /* a-priori decoding; default true */
    int   max_candidates;      /* per pass (<= 200); default 120 */
    int   min_sync_score;      /* ft8_lib candidate threshold; default 10 */
    int   ldpc_iterations;     /* default 20 */
    int   llr_metric;          /* 0 = ft8_lib dB metric, 1 = linear amplitude; default 1 */
    int   ap_max_hard_errors;  /* reject AP decodes with more disagreeing bits; default see .c */
    int   fine_candidates;     /* per pass: candidates re-demodulated from the baseband (0 = off); default 40 */
    int   fine_sets;           /* fine-demod bit metrics tried: bit 0/1/2 = 1/2/3-symbol coherent; default 4 */
    int   ap_llr_set;          /* fine-demod bit metric used for AP: 0/1/2 = 1/2/3-symbol; default 2 */
    /* Optional time budget: stop starting new passes / AP tries once
     * clock_ms() - start >= budget_ms. clock_ms = NULL: no budget. */
    uint32_t (*clock_ms)(void);
    uint32_t budget_ms;
} ftx_rx_opts_t;

void ftx_rx_default_opts(ftx_rx_opts_t *o);
void ftx_rx_set_opts(const ftx_rx_opts_t *o);   /* persists across start/stop */
void ftx_rx_get_opts(ftx_rx_opts_t *o);

/* Own / QSO-partner callsign for AP decoding ("" or NULL = none). Standard
 * calls (and calls that hash into a standard message); /P is not used. */
void ftx_rx_set_mycall(const char *call);
void ftx_rx_set_dxcall(const char *call);

typedef struct {
    int candidates[3];         /* candidates tried per pass (waterfall metrics) */
    int fine[3];               /* candidates re-demodulated from the baseband, per pass */
    int decodes[3];            /* new messages per pass */
    int ap_decodes;            /* of which via AP */
    int passes;                /* passes run */
    /* CPU time per phase (only in builds with -DFTX_RX_PROFILE, uses clock()):
     * candidate search, waterfall LLR+LDPC, fine demod+LDPC+AP, subtraction, waterfall rebuild */
    float prof_ms[5];
} ftx_rx_stats_t;
void ftx_rx_last_stats(ftx_rx_stats_t *st);

/* Heap bytes held by the running engine (0 when stopped). */
size_t ftx_rx_mem_bytes(void);

#endif

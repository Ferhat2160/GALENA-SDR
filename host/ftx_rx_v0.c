/* ftx_rx_v0.c — the receiver as it was before signal subtraction / AP (commit
 * 296e18d: plain ft8_lib monitor + ftx_find_candidates + ftx_decode_candidate,
 * one pass), renamed ftx0_*. Host-only: the "baseline" in test_ftx_sens. */
#define ftx_rx_start          ftx0_start
#define ftx_rx_stop           ftx0_stop
#define ftx_rx_push           ftx0_push
#define ftx_rx_decode_pending ftx0_decode_pending
#define ftx_rx_decode         ftx0_decode
#include "ftx_rx.h"

#include <common/monitor.h>
#include <ft8/decode.h>
#include <ft8/encode.h>
#include <ft8/message.h>
#include <ft8/constants.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAX_CANDIDATES   120
#define LDPC_ITERATIONS  20
#define MIN_SYNC_SCORE   10
#define MAX_DECODED      50

/* ---- callsign hash table (needed to print hashed calls in std messages) --- */
#define HASH_SLOTS 128
static struct { char call[12]; uint32_t hash; } s_hash[HASH_SLOTS];

static void hash_save(const char *call, uint32_t n22)
{
    uint32_t i = n22 % HASH_SLOTS;
    for (int probe = 0; probe < HASH_SLOTS; ++probe, i = (i + 1) % HASH_SLOTS) {
        if (s_hash[i].call[0] == '\0' || ((s_hash[i].hash & 0x3FFFFFu) == n22 && !strcmp(s_hash[i].call, call))) {
            strncpy(s_hash[i].call, call, 11); s_hash[i].call[11] = '\0';
            s_hash[i].hash = n22;
            return;
        }
    }
}

static bool hash_lookup(ftx_callsign_hash_type_t type, uint32_t hash, char *call)
{
    uint8_t shift = (type == FTX_CALLSIGN_HASH_10_BITS) ? 12 : (type == FTX_CALLSIGN_HASH_12_BITS ? 10 : 0);
    for (int i = 0; i < HASH_SLOTS; ++i)
        if (s_hash[i].call[0] && ((s_hash[i].hash & 0x3FFFFFu) >> shift) == hash) { strcpy(call, s_hash[i].call); return true; }
    call[0] = '\0';
    return false;
}

static ftx_callsign_hash_interface_t s_hash_if = { .lookup_hash = hash_lookup, .save_hash = hash_save };

/* ---- engine state -------------------------------------------------------- */
static struct {
    bool       active;
    ftx_rx_proto_t proto;
    monitor_t  mon;
    int        fs;
    int        slot_ms;        /* 15000 / 7500 */
    int        stop_ms;        /* stop capturing at this slot phase, then decode */
    float     *block;          /* one symbol block being assembled */
    int        fill;
    int64_t    slot_start_ms;  /* slot being captured, or -1 */
    bool       capturing;
    bool       pending;
} S;

bool ftx_rx_start(ftx_rx_proto_t proto, int fs, float f_min, float f_max)
{
    ftx_rx_stop();
    monitor_config_t cfg = {
        .f_min = f_min, .f_max = f_max, .sample_rate = fs,
        .time_osr = 2, .freq_osr = 2,
        .protocol = (proto == FTX_RX_FT4) ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8,
    };
    monitor_init(&S.mon, &cfg);
    if (!S.mon.wf.mag || !S.mon.window || !S.mon.last_frame || !S.mon.fft_work) { monitor_free(&S.mon); return false; }
    S.block = malloc(sizeof(float) * S.mon.block_size);
    if (!S.block) { monitor_free(&S.mon); return false; }
    S.proto = proto;
    S.fs = fs;
    S.slot_ms = (proto == FTX_RX_FT4) ? 7500 : 15000;
    /* FT8: signal = 0.5 s + 12.64 s; capture to 14.0 s => DT up to ~+0.8 s,
     * leaving ~1 s for the decode before the next slot. FT4: 0.5 + 5.04 s. */
    S.stop_ms = (proto == FTX_RX_FT4) ? 6300 : 14000;
    S.fill = 0;
    S.slot_start_ms = -1;
    S.capturing = false;
    S.pending = false;
    S.active = true;
    return true;
}

void ftx_rx_stop(void)
{
    if (!S.active) return;
    monitor_free(&S.mon);
    free(S.block);
    memset(&S, 0, sizeof S);
}

static int64_t floor_div(int64_t a, int64_t b) { int64_t q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }

bool ftx_rx_push(const float *x, size_t n, int64_t t0_ms)
{
    if (!S.active) return false;
    bool became_pending = false;
    for (size_t i = 0; i < n; ++i) {
        /* sample time in microseconds for exact slot alignment */
        int64_t t_us = t0_ms * 1000 + (int64_t)i * 1000000 / S.fs;
        int64_t slot_us = (int64_t)S.slot_ms * 1000;
        int64_t slot_idx = floor_div(t_us, slot_us);
        int64_t phase_us = t_us - slot_idx * slot_us;

        if (!S.capturing) {
            /* Start in the first second of a slot (not while a decode waits). If we
             * join late (e.g. the previous decode overran the slot boundary), pad
             * the missed part with silence so block 0 stays aligned to the slot. */
            if (S.pending || phase_us >= 1000000 || slot_idx * S.slot_ms == S.slot_start_ms) continue;
            monitor_reset(&S.mon);
            S.fill = 0;
            S.slot_start_ms = slot_idx * S.slot_ms;
            S.capturing = true;
            int64_t missed = phase_us * S.fs / 1000000;
            while (missed-- > 0) {
                S.block[S.fill++] = 0.0f;
                if (S.fill == S.mon.block_size) { monitor_process(&S.mon, S.block); S.fill = 0; }
            }
        }
        if (slot_idx * S.slot_ms != S.slot_start_ms || phase_us >= (int64_t)S.stop_ms * 1000) {
            S.capturing = false;               /* window closed: hand over to decode */
            S.pending = true;
            became_pending = true;
            continue;
        }
        S.block[S.fill++] = x[i];
        if (S.fill == S.mon.block_size) {
            monitor_process(&S.mon, S.block);
            S.fill = 0;
        }
    }
    return became_pending;
}

bool ftx_rx_decode_pending(void) { return S.active && S.pending; }

/* WSJT-X-like SNR (2500 Hz reference): mean power on the decoded tone bins
 * minus the noise floor, over the noise floor. The floor is the median of all
 * waterfall cells in the slot (signals occupy a small fraction of cells). */
static float s_noise_db;

static void estimate_noise_floor(const ftx_waterfall_t *wf)
{
    static uint32_t hist[256];
    memset(hist, 0, sizeof hist);
    size_t cells = (size_t)wf->num_blocks * wf->block_stride, total = 0;
    for (size_t i = 0; i < cells; ++i) if (wf->mag[i]) { hist[wf->mag[i]]++; total++; }  /* 0 = padding */
    size_t acc = 0; int med = 0;
    for (; med < 256; ++med) { acc += hist[med]; if (acc * 2 >= total) break; }
    /* median of an exponential (chi^2, 2 dof) power is ln2 * mean */
    s_noise_db = WF_ELEM_MAG(med) - 10.0f * log10f(logf(2.0f));
}

static float estimate_snr(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const ftx_message_t *msg)
{
    uint8_t tones[FT4_NN > FT8_NN ? FT4_NN : FT8_NN];
    int nn;
    if (wf->protocol == FTX_PROTOCOL_FT4) { ft4_encode(msg->payload, tones); nn = FT4_NN; }
    else                                  { ft8_encode(msg->payload, tones); nn = FT8_NN; }
    int base = ((c->time_offset * wf->time_osr + c->time_sub) * wf->freq_osr + c->freq_sub) * wf->num_bins + c->freq_offset;
    double s = 0; int ns = 0;
    for (int k = 0; k < nn; ++k) {
        int block = c->time_offset + k;
        if (block < 0 || block >= wf->num_blocks || c->freq_offset + tones[k] >= wf->num_bins) continue;
        s += pow(10.0, WF_ELEM_MAG(wf->mag[base + k * wf->block_stride + tones[k]]) / 10.0);
        ++ns;
    }
    if (!ns) return -30.0f;
    double pn = pow(10.0, s_noise_db / 10.0);
    double ratio = (s / ns - pn) / pn;
    if (ratio < 1e-3) ratio = 1e-3;
    double bin_hz = (wf->protocol == FTX_PROTOCOL_FT4) ? 1.0 / FT4_SYMBOL_PERIOD : 1.0 / FT8_SYMBOL_PERIOD;
    return (float)(10.0 * log10(ratio) + 10.0 * log10(bin_hz / 2500.0));
}

int ftx_rx_decode(ftx_rx_cb cb, void *user, float min_snr_db)
{
    if (!ftx_rx_decode_pending()) return 0;
    const ftx_waterfall_t *wf = &S.mon.wf;
    static ftx_candidate_t cand[MAX_CANDIDATES];
    static ftx_message_t   seen[MAX_DECODED];
    int nseen = 0;

    estimate_noise_floor(wf);
    int nc = ftx_find_candidates(wf, MAX_CANDIDATES, cand, MIN_SYNC_SCORE);
    for (int i = 0; i < nc && nseen < MAX_DECODED; ++i) {
        ftx_message_t msg;
        ftx_decode_status_t st;
        if (!ftx_decode_candidate(wf, &cand[i], LDPC_ITERATIONS, &msg, &st)) continue;

        bool dup = false;
        for (int k = 0; k < nseen; ++k)
            if (seen[k].hash == msg.hash && !memcmp(seen[k].payload, msg.payload, sizeof msg.payload)) { dup = true; break; }
        if (dup) continue;
        seen[nseen++] = msg;

        ftx_decode_t d;
        ftx_message_offsets_t off;
        if (ftx_message_decode(&msg, &s_hash_if, d.text, &off) != FTX_MESSAGE_RC_OK) continue;
        d.snr_db  = estimate_snr(wf, &cand[i], &msg);
        if (d.snr_db < min_snr_db) continue;
        d.freq_hz = (S.mon.min_bin + cand[i].freq_offset + (float)cand[i].freq_sub / wf->freq_osr) / S.mon.symbol_period;
        float t   = (cand[i].time_offset + (float)cand[i].time_sub / wf->time_osr) * S.mon.symbol_period;
        /* The STFT magnitude for block b covers samples up to block b+1, so
         * ft8_lib's time index lags by one symbol; remove it (verified by
         * host/test_ftx_chain). Nominal start is 0.5 s into the slot. */
        d.dt_s    = t - S.mon.symbol_period - 0.5f;
        d.slot_start_ms = S.slot_start_ms;
        if (cb) cb(&d, user);
    }
    S.pending = false;
    return nseen;
}

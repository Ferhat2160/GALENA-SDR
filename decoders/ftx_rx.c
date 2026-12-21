/* ftx_rx.c — see ftx_rx.h. Built on ft8_lib (third_party/ft8_lib, MIT). */
#include "ftx_rx.h"
#include "ftx_dec.h"
#include "ftx_bb.h"

#include <ft8/decode.h>
#include <ft8/encode.h>
#include <ft8/message.h>
#include <ft8/constants.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAX_CAND_LIMIT   200
#define MAX_DECODED      100
#define MAX_PASSES       3
#define DEF_PASSES       2      /* pass 3 adds ~1% decodes for ~15% time */
#define AP_HARD_DEFAULT  40     /* see host/test_ftx_sens false-decode test */

static ftx_rx_opts_t s_opts = {
    .max_passes = DEF_PASSES, .ap = true, .max_candidates = 120, .min_sync_score = 10,
    .ldpc_iterations = 20, .llr_metric = 1, .ap_max_hard_errors = AP_HARD_DEFAULT,
    .fine_candidates = 40, .fine_sets = 4, .ap_llr_set = 2,
};
static char s_mycall[12], s_dxcall[12];
static ftx_rx_stats_t s_stats;

void ftx_rx_default_opts(ftx_rx_opts_t *o)
{
    *o = (ftx_rx_opts_t){ .max_passes = DEF_PASSES, .ap = true, .max_candidates = 120, .min_sync_score = 10,
                          .ldpc_iterations = 20, .llr_metric = 1, .ap_max_hard_errors = AP_HARD_DEFAULT,
                          .fine_candidates = 40, .fine_sets = 4, .ap_llr_set = 2 };
}
void ftx_rx_set_opts(const ftx_rx_opts_t *o)
{
    s_opts = *o;
    if (s_opts.max_passes < 1) s_opts.max_passes = 1;
    if (s_opts.max_passes > MAX_PASSES) s_opts.max_passes = MAX_PASSES;
    if (s_opts.max_candidates > MAX_CAND_LIMIT) s_opts.max_candidates = MAX_CAND_LIMIT;
    if (s_opts.max_candidates < 1) s_opts.max_candidates = 1;
    if (s_opts.fine_candidates > MAX_CAND_LIMIT) s_opts.fine_candidates = MAX_CAND_LIMIT;
    if (s_opts.ap_llr_set < 0 || s_opts.ap_llr_set > 2) s_opts.ap_llr_set = 0;
}
void ftx_rx_get_opts(ftx_rx_opts_t *o) { *o = s_opts; }
static void set_call(char *dst, const char *c)
{
    dst[0] = '\0';
    if (!c) return;
    size_t i = 0;
    for (; c[i] && i < 11; ++i) dst[i] = (c[i] >= 'a' && c[i] <= 'z') ? (char)(c[i] - 32) : c[i];
    dst[i] = '\0';
}
void ftx_rx_set_mycall(const char *call) { set_call(s_mycall, call); }
void ftx_rx_set_dxcall(const char *call) { set_call(s_dxcall, call); }
void ftx_rx_last_stats(ftx_rx_stats_t *st) { *st = s_stats; }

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
    /* full: replace the home slot (lookup scans every slot, so any slot will do) */
    i = n22 % HASH_SLOTS;
    strncpy(s_hash[i].call, call, 11); s_hash[i].call[11] = '\0';
    s_hash[i].hash = n22;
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
    ftxbb_t   *bb;             /* slot baseband + waterfall */
    int        fs;
    int        slot_ms;        /* 15000 / 7500 */
    int        stop_ms;        /* stop capturing at this slot phase, then decode */
    int64_t    slot_start_ms;  /* slot being captured, or -1 */
    bool       capturing;
    bool       pending;
} S;

bool ftx_rx_start(ftx_rx_proto_t proto, int fs, float f_min, float f_max)
{
    ftx_rx_stop();
    /* FT8: signal = 0.5 s + 12.64 s; capture to 14.0 s => DT up to ~+0.8 s,
     * leaving ~1 s for the decode before the next slot. FT4: 0.5 + 5.04 s. */
    S.stop_ms = (proto == FTX_RX_FT4) ? 6300 : 14000;
    S.bb = ftxbb_create(proto == FTX_RX_FT4 ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8, fs, f_min, f_max, S.stop_ms / 1000.0f);
    if (!S.bb) return false;
    S.proto = proto;
    S.fs = fs;
    S.slot_ms = (proto == FTX_RX_FT4) ? 7500 : 15000;
    S.slot_start_ms = -1;
    S.capturing = false;
    S.pending = false;
    S.active = true;
    return true;
}

void ftx_rx_stop(void)
{
    if (!S.active) return;
    ftxbb_destroy(S.bb);
    memset(&S, 0, sizeof S);
}

size_t ftx_rx_mem_bytes(void) { return S.active ? ftxbb_mem_bytes(S.bb) : 0; }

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
            if (S.pending || phase_us >= 1000000 || slot_idx * S.slot_ms == S.slot_start_ms) {
                ftxbb_put(S.bb, x[i], false);  /* filter history only */
                continue;
            }
            ftxbb_slot_start(S.bb);
            S.slot_start_ms = slot_idx * S.slot_ms;
            S.capturing = true;
            int64_t missed = phase_us * S.fs / 1000000;
            while (missed-- > 0) ftxbb_put(S.bb, 0.0f, true);
        }
        if (slot_idx * S.slot_ms != S.slot_start_ms || phase_us >= (int64_t)S.stop_ms * 1000) {
            S.capturing = false;               /* window closed: hand over to decode */
            S.pending = true;
            became_pending = true;
            ftxbb_put(S.bb, x[i], false);
            continue;
        }
        ftxbb_put(S.bb, x[i], true);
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

typedef struct { int16_t u, v; } pos_t;

static pos_t cand_pos(const ftx_waterfall_t *wf, const ftx_candidate_t *c)
{
    return (pos_t){ (int16_t)(c->time_offset * wf->time_osr + c->time_sub), (int16_t)(c->freq_offset * wf->freq_osr + c->freq_sub) };
}

/* does the candidate's tone span (+-1 tone) contain a sub-bin changed by the last subtraction? */
#define MAX_NV 1024
static uint8_t s_touched[MAX_NV];

static void mark_touched(const ftx_waterfall_t *wf, pos_t p, int ntones)
{
    int nv = wf->num_bins * wf->freq_osr;
    for (int v = p.v - 2 * wf->freq_osr; v <= p.v + (ntones + 1) * wf->freq_osr; ++v)
        if (v >= 0 && v < nv && v < MAX_NV) s_touched[v] = 1;
}

static bool region_touched(const ftx_waterfall_t *wf, pos_t p, int ntones)
{
    const uint8_t *t = s_touched;
    int nv = wf->num_bins * wf->freq_osr;
    if (nv > MAX_NV) return true;
    for (int v = p.v - wf->freq_osr; v <= p.v + ntones * wf->freq_osr; ++v)
        if (v >= 0 && v < nv && t[v]) return true;
    return false;
}

#ifdef FTX_RX_PROFILE
#include <time.h>
#define PROF_T0() clock_t _pt = clock()
#define PROF_ADD(i) do { clock_t _n = clock(); s_stats.prof_ms[i] += 1e3f * (float)(_n - _pt) / CLOCKS_PER_SEC; _pt = _n; } while (0)
#else
#define PROF_T0() do {} while (0)
#define PROF_ADD(i) do {} while (0)
#endif

typedef struct { ftx_message_t msg; ftx_candidate_t cand; } dec_t;

/* plain LDPC on one LLR set, then the AP variants; returns AP type used (0 = plain) or -1 */
static int try_ldpc(const float *llr, const ftxd_ap_t *ap, int nap, ftx_protocol_t proto, ftx_message_t *msg, ftxd_status_t *st)
{
    if (ftxd_decode(llr, NULL, proto, s_opts.ldpc_iterations, msg, st)) return 0;
    for (int a = 0; a < nap; ++a)
        if (ftxd_decode(llr, &ap[a], proto, s_opts.ldpc_iterations, msg, st) && st->hard_errors <= s_opts.ap_max_hard_errors)
            return ap[a].type;
    return -1;
}

/* new message? then remember it and report it */
static bool accept(dec_t *dec, int *ndec, const ftx_message_t *msg, const ftx_candidate_t *c, const ftxd_status_t *st,
                   int pass, int ap_used, float f_hz, float t_s, ftx_rx_cb cb, void *user, float min_snr_db)
{
    for (int k = 0; k < *ndec; ++k)
        if (!memcmp(dec[k].msg.payload, msg->payload, sizeof msg->payload)) return false;
    ftx_decode_t d;
    ftx_message_offsets_t off;
    if (ftx_message_decode(msg, &s_hash_if, d.text, &off) != FTX_MESSAGE_RC_OK || !d.text[0]) return false;
    dec[*ndec].msg = *msg;
    dec[*ndec].cand = *c;
    ++*ndec;
    s_stats.decodes[pass]++;
    if (ap_used) s_stats.ap_decodes++;
    const ftx_waterfall_t *wf = ftxbb_waterfall(S.bb);
    d.snr_db = estimate_snr(wf, c, msg);
    if (d.snr_db < min_snr_db) return true;
    /* tone 0 frequency; start of symbol 0 (the STFT row of a symbol ends half
     * a symbol after it, see ftx_bb.c) vs the nominal 0.5 s into the slot */
    d.freq_hz = f_hz;
    d.dt_s = t_s - 0.5f;
    d.slot_start_ms = S.slot_start_ms;
    d.pass = (uint8_t)(pass + 1);
    d.ap = (uint8_t)ap_used;
    d.hard_errors = (uint8_t)st->hard_errors;
    if (cb) cb(&d, user);
    return true;
}

static bool near(pos_t a, pos_t b, int du, int dv) { return abs(a.u - b.u) <= du && abs(a.v - b.v) <= dv; }

int ftx_rx_decode(ftx_rx_cb cb, void *user, float min_snr_db)
{
    if (!ftx_rx_decode_pending()) return 0;
    ftx_waterfall_t *wf = ftxbb_waterfall(S.bb);
    const ftx_protocol_t proto = wf->protocol;
    const int ntones = proto == FTX_PROTOCOL_FT4 ? 4 : 8;
    const int nv = wf->num_bins * wf->freq_osr;
    static ftx_candidate_t cand[MAX_CAND_LIMIT], fine[MAX_CAND_LIMIT];
    static dec_t dec[MAX_DECODED];
    static pos_t tried[MAX_CAND_LIMIT * MAX_PASSES];
    static uint8_t vmask[MAX_NV];
    int ndec = 0, ntried = 0;
    const uint32_t t_start = s_opts.clock_ms ? s_opts.clock_ms() : 0;
#define OVER_BUDGET() (s_opts.clock_ms && s_opts.budget_ms && (uint32_t)(s_opts.clock_ms() - t_start) >= s_opts.budget_ms)

    /* AP bit sets available this slot */
    static ftxd_ap_t ap[FTXD_AP_MAX];
    int nap = 0;
    if (s_opts.ap) {
        if (ftxd_ap_build(&ap[nap], FTXD_AP_CQ, proto, NULL, NULL)) ++nap;
        if (ftxd_ap_build(&ap[nap], FTXD_AP_MYCALL, proto, s_mycall, NULL)) ++nap;
        if (ftxd_ap_build(&ap[nap], FTXD_AP_MYCALL_DXCALL, proto, s_mycall, s_dxcall)) ++nap;
    }
    const bool use_fine = s_opts.fine_candidates > 0;

    memset(&s_stats, 0, sizeof s_stats);
    PROF_T0();
    estimate_noise_floor(wf);

    for (int pass = 0; pass < s_opts.max_passes; ++pass) {
        if (pass > 0 && OVER_BUDGET()) break;
        s_stats.passes = pass + 1;
        const int first_new = ndec;
        /* pass 2+: only where a subtraction changed the waterfall */
        const bool masked = pass > 0 && nv <= MAX_NV;
        if (masked) for (int v = 0; v < nv; ++v) vmask[v] = region_touched(wf, (pos_t){ 0, (int16_t)v }, ntones);
        int nc = ftxd_find_candidates(wf, s_opts.max_candidates, cand, s_opts.min_sync_score, masked ? vmask : NULL);
        PROF_ADD(0);

        /* stage 1: bit metrics straight from the waterfall (ft8_lib style) */
        int nfine = 0;
        for (int i = 0; i < nc && ndec < MAX_DECODED; ++i) {
            pos_t p = cand_pos(wf, &cand[i]);
            bool skip = false;   /* same spot as a message decoded in this pass: a duplicate */
            for (int k = first_new; k < ndec && !skip; ++k) skip = near(p, cand_pos(wf, &dec[k].cand), 1, 1);
            /* tried before and nothing changed under it since: same result */
            if (!skip && pass > 0 && !region_touched(wf, p, ntones))
                for (int k = 0; k < ntried && !skip; ++k) skip = tried[k].u == p.u && tried[k].v == p.v;
            if (skip) continue;
            if (ntried < (int)(sizeof tried / sizeof tried[0])) tried[ntried++] = p;
            s_stats.candidates[pass]++;

            float llr[FTX_LDPC_N];
            ftxd_llr(wf, &cand[i], (ftxd_metric_t)s_opts.llr_metric, llr);
            ftx_message_t msg;
            ftxd_status_t st;
            int ap_used = try_ldpc(llr, ap, use_fine ? 0 : nap, proto, &msg, &st);
            if (ap_used < 0) {
                /* keep one candidate per neighbourhood for stage 2 (it searches +-1/2 symbol, +-1/2 tone) */
                bool dup = false;
                for (int k = 0; k < nfine && !dup; ++k) dup = near(p, cand_pos(wf, &fine[k]), 1, 1);
                if (!dup && nfine < s_opts.fine_candidates) fine[nfine++] = cand[i];
                continue;
            }
            accept(dec, &ndec, &msg, &cand[i], &st, pass, ap_used, ftxbb_cand_freq(S.bb, &cand[i]),
                   ftxbb_cand_time(S.bb, &cand[i]), cb, user, min_snr_db);
        }
        PROF_ADD(1);

        /* stage 2: fine demodulation from the stored baseband, for the
         * strongest candidates stage 1 could not decode */
        for (int i = 0; i < nfine && ndec < MAX_DECODED; ++i) {
            if (OVER_BUDGET()) break;
            pos_t p = cand_pos(wf, &fine[i]);
            bool skip = false;
            for (int k = 0; k < ndec && !skip; ++k) skip = near(p, cand_pos(wf, &dec[k].cand), 2, 2);
            if (skip) continue;
            s_stats.fine[pass]++;
            static float llr3[3][FTX_LDPC_N];
            float f_hz, t_s, sync;
            const int sets = s_opts.fine_sets | (nap ? 1 << s_opts.ap_llr_set : 0);
            if (!ftxbb_demod(S.bb, &fine[i], sets, llr3, &f_hz, &t_s, &sync)) continue;
            ftx_message_t msg;
            ftxd_status_t st;
            int ap_used = -1;
            for (int set = 0; set < 3; ++set) if (sets & (1 << set)) ftxd_normalize(llr3[set]);
            for (int set = 0; set < 3 && ap_used < 0; ++set)
                if (s_opts.fine_sets & (1 << set)) ap_used = try_ldpc(llr3[set], ap, 0, proto, &msg, &st);
            if (ap_used < 0 && nap) ap_used = try_ldpc(llr3[s_opts.ap_llr_set], ap, nap, proto, &msg, &st);
            if (ap_used < 0) continue;
            accept(dec, &ndec, &msg, &fine[i], &st, pass, ap_used, f_hz, t_s, cb, user, min_snr_db);
        }
        PROF_ADD(2);

        if (ndec == first_new || pass + 1 >= s_opts.max_passes) break;
        /* subtract this pass's messages, then search again */
        memset(s_touched, 0, sizeof s_touched);
        for (int k = first_new; k < ndec; ++k) {
            uint8_t tones[FT4_NN > FT8_NN ? FT4_NN : FT8_NN];
            if (proto == FTX_PROTOCOL_FT4) ft4_encode(dec[k].msg.payload, tones);
            else                           ft8_encode(dec[k].msg.payload, tones);
            ftxbb_subtract(S.bb, &dec[k].cand, tones, NULL, NULL);
            mark_touched(wf, cand_pos(wf, &dec[k].cand), ntones);
        }
        PROF_ADD(3);
        ftxbb_rebuild_waterfall(S.bb);
        estimate_noise_floor(wf);
        PROF_ADD(4);
    }
#undef OVER_BUDGET
    S.pending = false;
    return ndec;
}

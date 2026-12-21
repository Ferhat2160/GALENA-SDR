/* aprs_rx.c — Bell 202 AFSK demodulator + HDLC/AX.25 framer (see aprs_rx.h).
 * Portable C11, no platform headers, one heap block. GPLv3.
 */
#include "aprs_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define MIN_FRAME      17          /* bytes incl. FCS: 2 addresses + control + FCS */
#define DUP_WINDOW_MS  30
#define FIX_DELAY_MS   40
#define AGC_ATTACK     0.70f       /* per sample (Dire Wolf "A" profile values) */
#define AGC_DECAY_44K  0.000090f   /* per sample at 44.1 kHz; scaled to the rate */
#define INERTIA_LOCK   0.74f
#define INERTIA_SEARCH 0.50f
#define NCAND          4           /* distinct bad-FCS copies of one frame kept for repair */

typedef struct {
    float    gain;                 /* space weight; < 0: normalised slicer */
    int32_t  pll;
    float    prev_d;
    uint8_t  prev_raw;
    uint8_t  in_frame;
    uint8_t  nbits, acc;
    uint32_t hist;                 /* raw (NRZI-decoded) bits, newest in bit 0 */
    uint16_t len;
    uint8_t  buf[APRS_MAX_FRAME + 2];
} slicer_t;

struct aprs_rx {
    aprs_rx_cfg_t cfg;
    aprs_rx_cb cb;
    void *user;
    int ntap;
    float *tap;                    /* [4][ntap]: mark cos, mark sin, space cos, space sin */
    float *hist;                   /* [2*ntap] duplicated history */
    int hpos;
    float hb0, hb1, ha1, ha2;      /* input high-pass (DC / FM offset removal), b2 = b0 */
    float hx1, hx2, hy1, hy2;
    uint32_t pll_step;
    float agc_decay;
    float m_pk, m_vl, s_pk, s_vl;
    uint32_t now;                  /* sample counter */
    /* duplicate suppression */
    uint32_t last_t; uint16_t last_fcs, last_len; bool last_valid;
    /* pending FCS repair */
    uint32_t pend_t; uint16_t pend_len; uint8_t pend_n;
    uint8_t pend_slicer[NCAND];
    uint8_t pend[NCAND][APRS_MAX_FRAME + 2];
    aprs_rx_status_t st;
    aprs_packet_t pkt;
    int nsl;
    slicer_t sl[];                 /* n_slicers */
};

void aprs_rx_default_cfg(aprs_rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    c->sample_rate = 16000;
    c->baud = 1200;
    c->mark_hz = 1200.0f;
    c->space_hz = 2200.0f;
    c->n_slicers = 9;
    c->corr_bits = 1.4f;
    c->fix_bits = true;
    c->fix_aggressive = false;
    c->report_ax25 = false;
}

static bool cfg_ok(const aprs_rx_cfg_t *c)
{
    return c->sample_rate >= 8000 && c->sample_rate <= 48000 && c->baud >= 100 && c->baud * 4 <= c->sample_rate &&
           c->mark_hz > 0 && c->space_hz > 0 && c->mark_hz < c->sample_rate / 2 && c->space_hz < c->sample_rate / 2 &&
           c->n_slicers >= 1 && c->n_slicers <= APRS_MAX_SLICERS && c->corr_bits >= 0.5f && c->corr_bits <= 3.0f;
}

static int ntaps(const aprs_rx_cfg_t *c)
{
    return (int)lroundf(c->corr_bits * (float)c->sample_rate / (float)c->baud);
}

static size_t align8(size_t x) { return (x + 7) & ~(size_t)7; }

size_t aprs_rx_mem_bytes(const aprs_rx_cfg_t *c)
{
    aprs_rx_cfg_t d;
    if (!c) { aprs_rx_default_cfg(&d); c = &d; }
    if (!cfg_ok(c)) return 0;
    int nt = ntaps(c);
    return align8(sizeof(struct aprs_rx) + (size_t)c->n_slicers * sizeof(slicer_t)) + (size_t)6 * nt * sizeof(float);
}

void aprs_rx_reset(aprs_rx_t *rx)
{
    memset(rx->hist, 0, sizeof(float) * 2 * (size_t)rx->ntap);
    rx->hpos = 0;
    rx->hx1 = rx->hx2 = rx->hy1 = rx->hy2 = 0.0f;
    rx->m_pk = rx->s_pk = 0.0f;
    rx->m_vl = rx->s_vl = 0.0f;
    rx->last_valid = false;
    rx->pend_n = 0;
    for (int i = 0; i < rx->nsl; ++i) {
        float g = rx->sl[i].gain;
        memset(&rx->sl[i], 0, sizeof rx->sl[i]);
        rx->sl[i].gain = g;
    }
}

aprs_rx_t *aprs_rx_create(const aprs_rx_cfg_t *cfg, aprs_rx_cb cb, void *user)
{
    aprs_rx_cfg_t d;
    if (!cfg) { aprs_rx_default_cfg(&d); cfg = &d; }
    size_t sz = aprs_rx_mem_bytes(cfg);
    if (!sz) return NULL;
    aprs_rx_t *rx = calloc(1, sz);
    if (!rx) return NULL;
    rx->cfg = *cfg;
    rx->cb = cb;
    rx->user = user;
    rx->nsl = cfg->n_slicers;
    rx->ntap = ntaps(cfg);
    rx->tap = (float *)((uint8_t *)rx + align8(sizeof(struct aprs_rx) + (size_t)rx->nsl * sizeof(slicer_t)));
    rx->hist = rx->tap + 4 * rx->ntap;
    int nt = rx->ntap;
    for (int k = 0; k < nt; ++k) {
        double w = sin(M_PI * (k + 0.5) / nt);
        w *= w;                                              /* Hann */
        double am = 2.0 * M_PI * cfg->mark_hz * k / cfg->sample_rate;
        double as = 2.0 * M_PI * cfg->space_hz * k / cfg->sample_rate;
        rx->tap[k] = (float)(w * cos(am));
        rx->tap[nt + k] = (float)(w * sin(am));
        rx->tap[2 * nt + k] = (float)(w * cos(as));
        rx->tap[3 * nt + k] = (float)(w * sin(as));
    }
    {   /* 2nd-order Butterworth high-pass at 0.6 x the lower tone (RBJ cookbook) */
        double fc = 0.6 * fmin(cfg->mark_hz, cfg->space_hz);
        double w0 = 2.0 * M_PI * fc / cfg->sample_rate, al = sin(w0) / (2.0 * 0.70710678), c = cos(w0);
        double a0 = 1.0 + al;
        rx->hb0 = (float)((1.0 + c) / 2.0 / a0);
        rx->hb1 = (float)(-(1.0 + c) / a0);
        rx->ha1 = (float)(-2.0 * c / a0);
        rx->ha2 = (float)((1.0 - al) / a0);
    }
    rx->pll_step = (uint32_t)llround(4294967296.0 * cfg->baud / cfg->sample_rate);
    rx->agc_decay = AGC_DECAY_44K * 44100.0f / (float)cfg->sample_rate;
    /* slicer 0: normalised; others: space gains log-spaced 0.5 .. 4 */
    rx->sl[0].gain = -1.0f;
    int ng = rx->nsl - 1;
    for (int i = 0; i < ng; ++i)
        rx->sl[1 + i].gain = ng == 1 ? 1.0f : (float)(0.5 * pow(8.0, (double)i / (ng - 1)));
    rx->st.mem_bytes = sz;
    aprs_rx_reset(rx);
    return rx;
}

void aprs_rx_destroy(aprs_rx_t *rx) { free(rx); }

void aprs_rx_get_status(const aprs_rx_t *rx, aprs_rx_status_t *st)
{
    *st = rx->st;
    st->dcd = false;
    for (int i = 0; i < rx->nsl; ++i) if (rx->sl[i].in_frame && rx->sl[i].len > 0) st->dcd = true;
}

/* ------------------------------------------------------------- reporting */

static void emit(aprs_rx_t *rx, const uint8_t *f, size_t len, int slicer, int fixed)
{
    uint16_t fcs = (uint16_t)(f[len - 2] | f[len - 1] << 8);
    uint32_t dupw = (uint32_t)(rx->cfg.sample_rate * DUP_WINDOW_MS / 1000);
    if (rx->last_valid && rx->last_fcs == fcs && rx->last_len == len && rx->now - rx->last_t < dupw) {
        rx->st.frames_dup++;
        return;
    }
    rx->last_valid = true;
    rx->last_fcs = fcs;
    rx->last_len = (uint16_t)len;
    rx->last_t = rx->now;
    rx->pend_n = 0;                                          /* the frame made it: no repair needed */
    if (fixed) rx->st.frames_fixed++; else rx->st.frames_ok++;
    rx->st.slicer_hits[slicer]++;
    aprs_packet_t *p = &rx->pkt;
    aprs_parse_frame(f, len - 2, p);
    p->slicer = (uint8_t)slicer;
    p->fixed_bits = (uint8_t)fixed;
    p->fcs = fcs;
    if (p->type == APRS_T_AX25 && !rx->cfg.report_ax25) return;
    if (rx->cb) rx->cb(p, rx->user);
}

static inline uint16_t crc_step0(uint16_t x) { return (x & 1) ? (uint16_t)((x >> 1) ^ 0x8408) : (uint16_t)(x >> 1); }

static uint16_t crc_reg(const uint8_t *f, size_t len)    /* register, no final xor */
{
    uint16_t r = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        r ^= f[i];
        for (int k = 0; k < 8; ++k) r = crc_step0(r);
    }
    return r;
}

/* One demodulator symbol error flips two adjacent decoded (NRZI) bits p, p+1.
 * By CRC linearity, flipping bit p of an N-bit message changes the register by
 * d_p = step^(N-1-p)(0x8408), so all N-1 positions are tested in one pass.
 * Returns the position (frame repaired in place) or -1. */
static long repair_one(uint8_t *f, size_t len)
{
    uint16_t want = (uint16_t)(crc_reg(f, len) ^ 0xF0B8);
    if (!want) return -1;
    long nbits = (long)len * 8;
    uint16_t d = 0x8408, dn = 0;                             /* d_p, d_{p+1} */
    for (long p = nbits - 1; p >= 0; --p) {
        if (p < nbits - 1 && (uint16_t)(d ^ dn) == want) {
            f[p >> 3] ^= (uint8_t)(1u << (p & 7));
            f[(p + 1) >> 3] ^= (uint8_t)(1u << ((p + 1) & 7));
            return p;
        }
        dn = d;
        d = crc_step0(d);
    }
    return -1;
}

static void accept_fix(aprs_rx_t *rx, const uint8_t *f, size_t len, int slicer, int nbits)
{
    uint16_t fcs = (uint16_t)(f[len - 2] | f[len - 1] << 8);
    if (aprs_crc16(f, len - 2) != fcs) return;
    if (!aprs_frame_sane(f, len - 2)) { rx->st.fix_rejected++; return; }
    emit(rx, f, len, slicer, nbits > 255 ? 255 : nbits);
}

/* FCS repair from the distinct bad copies of one frame (different slicers).
 * A single-symbol repair alone is a 1-in-(65536/N) lottery for a frame with
 * more errors (N ~ 1000 bit positions), so it is only trusted when two
 * different copies repair to the same frame; with three or more copies a
 * bitwise majority vote is tried first (no hypotheses: plain CRC odds). */
static void try_fix(aprs_rx_t *rx)
{
    int n = rx->pend_n;
    size_t len = rx->pend_len;
    rx->pend_n = 0;
    if (n >= 3) {
        uint8_t v[APRS_MAX_FRAME + 2];
        int diff = 0;
        for (size_t i = 0; i < len; ++i) {
            uint8_t b = 0;
            for (int k = 0; k < 8; ++k) {
                int ones = 0;
                for (int c = 0; c < n; ++c) ones += (rx->pend[c][i] >> k) & 1;
                int bit = 2 * ones > n ? 1 : 2 * ones < n ? 0 : (rx->pend[0][i] >> k) & 1;
                b |= (uint8_t)(bit << k);
            }
            v[i] = b;
            for (uint8_t x = (uint8_t)(b ^ rx->pend[0][i]); x; x &= (uint8_t)(x - 1)) diff++;
        }
        if (crc_reg(v, len) == 0xF0B8) { accept_fix(rx, v, len, rx->pend_slicer[0], diff); return; }
    }
    long pos[NCAND];
    for (int c = 0; c < n; ++c) {
        pos[c] = repair_one(rx->pend[c], len);
        if (pos[c] < 0) continue;
        for (int e = 0; e < c; ++e)
            if (pos[e] >= 0 && !memcmp(rx->pend[c], rx->pend[e], len)) {
                accept_fix(rx, rx->pend[c], len, rx->pend_slicer[c], 2);
                return;
            }
    }
    if (rx->cfg.fix_aggressive)
        for (int c = 0; c < n; ++c)
            if (pos[c] >= 0) { accept_fix(rx, rx->pend[c], len, rx->pend_slicer[c], 2); return; }
}

static void frame_end(aprs_rx_t *rx, slicer_t *s, int idx)
{
    size_t len = s->len;
    uint16_t fcs = (uint16_t)(s->buf[len - 2] | s->buf[len - 1] << 8);
    if (aprs_crc16(s->buf, len - 2) == fcs) {
        if (!aprs_ax25_addr_ok(s->buf, len - 2)) { rx->st.bad_addr++; return; }
        emit(rx, s->buf, len, idx, 0);
        return;
    }
    rx->st.fcs_fail++;
    if (!rx->cfg.fix_bits || rx->pend_n >= NCAND) return;
    if (rx->pend_n && len != rx->pend_len) return;
    /* recently reported (by another slicer): nothing to repair */
    uint32_t dupw = (uint32_t)(rx->cfg.sample_rate * DUP_WINDOW_MS / 1000);
    if (rx->last_valid && rx->now - rx->last_t < dupw && rx->last_len == len) return;
    if (len < 18 || !aprs_ax25_addr_ok(s->buf, len - 2)) return;
    for (int c = 0; c < rx->pend_n; ++c)
        if (!memcmp(rx->pend[c], s->buf, len)) return;        /* same errors: no new evidence */
    if (!rx->pend_n) { rx->pend_len = (uint16_t)len; rx->pend_t = rx->now; }
    memcpy(rx->pend[rx->pend_n], s->buf, len);
    rx->pend_slicer[rx->pend_n++] = (uint8_t)idx;
}

/* HDLC receive of one NRZI-decoded bit. */
static inline void hdlc_bit(aprs_rx_t *rx, slicer_t *s, int idx, unsigned bit)
{
    s->hist = (s->hist << 1) | bit;
    if ((s->hist & 0xFF) == 0x7E) {                          /* flag */
        if (s->in_frame && s->len >= MIN_FRAME && s->nbits == 7) frame_end(rx, s, idx);
        s->in_frame = 1;
        s->len = 0; s->nbits = 0; s->acc = 0;
        return;
    }
    if ((s->hist & 0x7F) == 0x7F) { s->in_frame = 0; return; }   /* abort / idle */
    if (!s->in_frame) return;
    if ((s->hist & 0x3F) == 0x3E) return;                    /* stuffed zero */
    s->acc = (uint8_t)((s->acc >> 1) | (bit << 7));
    if (++s->nbits == 8) {
        if (s->len >= sizeof s->buf) { s->in_frame = 0; return; }
        s->buf[s->len++] = s->acc;
        s->nbits = 0;
    }
}

static inline void slicer_run(aprs_rx_t *rx, slicer_t *s, int idx, float d)
{
    int32_t prev = s->pll;
    s->pll = (int32_t)((uint32_t)s->pll + rx->pll_step);
    if (prev > 0 && s->pll < 0) {                            /* mid-bit: sample */
        uint8_t raw = d > 0.0f;
        hdlc_bit(rx, s, idx, raw == s->prev_raw);            /* NRZI: no change = 1 */
        s->prev_raw = raw;
    }
    if ((d > 0.0f) != (s->prev_d > 0.0f))                    /* transition: pull towards 0 */
        s->pll = (int32_t)((float)s->pll * (s->in_frame ? INERTIA_LOCK : INERTIA_SEARCH));
    s->prev_d = d;
}

static inline float agc(float in, float att, float dec, float *pk, float *vl)
{
    *pk += (in >= *pk ? att : dec) * (in - *pk);
    *vl += (in <= *vl ? att : dec) * (in - *vl);
    float span = *pk - *vl;
    return span > 0.0f ? (in - 0.5f * (*pk + *vl)) / span : 0.0f;
}

void aprs_rx_push(aprs_rx_t *rx, const float *x, size_t n)
{
    const int nt = rx->ntap;
    const float *tmc = rx->tap, *tms = rx->tap + nt, *tsc = rx->tap + 2 * nt, *tss = rx->tap + 3 * nt;
    const uint32_t fixd = (uint32_t)(rx->cfg.sample_rate * FIX_DELAY_MS / 1000);
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        if (!(v == v)) v = 0.0f;                             /* NaN guard */
        float y = rx->hb0 * (v + rx->hx2) + rx->hb1 * rx->hx1 - rx->ha1 * rx->hy1 - rx->ha2 * rx->hy2;
        rx->hx2 = rx->hx1; rx->hx1 = v;
        rx->hy2 = rx->hy1; rx->hy1 = y;
        v = y;
        rx->hpos = rx->hpos == 0 ? nt - 1 : rx->hpos - 1;
        rx->hist[rx->hpos] = v;
        rx->hist[rx->hpos + nt] = v;
        const float *h = rx->hist + rx->hpos;                /* h[k] = x[n-k] */
        float mc = 0, ms = 0, sc = 0, ss = 0;
        for (int k = 0; k < nt; ++k) {
            float hk = h[k];
            mc += hk * tmc[k]; ms += hk * tms[k];
            sc += hk * tsc[k]; ss += hk * tss[k];
        }
        float m = sqrtf(mc * mc + ms * ms), s = sqrtf(sc * sc + ss * ss);
        float mn = agc(m, AGC_ATTACK, rx->agc_decay, &rx->m_pk, &rx->m_vl);
        float sn = agc(s, AGC_ATTACK, rx->agc_decay, &rx->s_pk, &rx->s_vl);
        rx->now++;
        slicer_run(rx, &rx->sl[0], 0, mn - sn);
        for (int j = 1; j < rx->nsl; ++j) slicer_run(rx, &rx->sl[j], j, m - rx->sl[j].gain * s);
        if (rx->pend_n && rx->now - rx->pend_t > fixd) try_fix(rx);
    }
}

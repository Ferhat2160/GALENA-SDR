/* rtty_rx.c — see rtty_rx.h. */
#include "rtty_rx.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f
#define TICK_HZ 2000

#define B_LTRS  0x1F
#define B_FIGS  0x1B
#define B_SPACE 0x04

/* Baudot, bit 0 = first data bit. 0 = not printed. US-TTY figures (the usual
 * amateur set: BELL on S, $ on D, ' on J, ! on F, & on G, # on H, ; on V). */
static const char k_ltrs[32] = {
    0,   'E', '\n', 'A', ' ', 'S', 'I', 'U', '\r', 'D', 'R', 'J', 'N', 'F', 'C', 'K',
    'T', 'Z', 'L',  'W', 'H', 'Y', 'P', 'Q', 'O',  'B', 'G', 0,   'M', 'X', 'V', 0 };
static const char k_figs[32] = {
    0,   '3', '\n', '-', ' ', '\a', '8', '7', '\r', '$', '4', '\'', ',', '!', ':', '(',
    '5', '"', ')',  '2', '#', '6',  '0', '1', '9',  '?', '&', 0,    '.', '/', ';', 0 };

static void set_tone(rtty_rx_t *rx, int i, float hz)
{
    float w = TWO_PI * hz / (float)rx->cfg.sample_rate;
    rx->rot_re[i] = cosf(w);
    rx->rot_im[i] = -sinf(w);
}

void rtty_rx_default_cfg(rtty_rx_cfg_t *c)
{
    c->sample_rate      = 16000;
    c->baud             = 45.45f;
    c->shift_hz         = 170.0f;
    c->center_hz        = 2210.0f;
    c->reverse          = false;
    c->auto_reverse     = false;
    c->unshift_on_space = true;
    c->stop_bits        = 1.5f;
    c->min_snr_db       = RTTY_RX_DEFAULT_MIN_SNR;
}

static void framer_reset(rtty_framer_t *f, float pol, uint32_t pos)
{
    f->pol = pol; f->pos = pos;
    f->score = 0; f->tries = 0;
}

void rtty_rx_reset(rtty_rx_t *rx)
{
    for (int i = 0; i < 2; ++i) {
        rx->nco_re[i] = 1; rx->nco_im[i] = 0;
        rx->acc_re[i] = rx->acc_im[i] = 0;
        rx->sum_re[i] = rx->sum_im[i] = 0;
        rx->env[i] = rx->floor_[i] = 0;
    }
    rx->acc_n = 0; rx->renorm = 0;
    memset(rx->ring_re, 0, sizeof rx->ring_re);
    memset(rx->ring_im, 0, sizeof rx->ring_im);
    rx->ring_pos = 0; rx->tick = 0;
    rx->v = 0;
    rx->p_on = rx->p_off = 0; rx->snr_db = 0; rx->gate = false;
    memset(rx->vh, 0, sizeof rx->vh);
    memset(rx->eh, 0, sizeof rx->eh);
    float pol = rx->cfg.reverse ? -1.0f : 1.0f;
    framer_reset(&rx->fr[0], pol, 1);
    framer_reset(&rx->fr[1], -pol, 1);
    rx->figs = false;
    rx->frames_ok = rx->frames_bad = 0;
}

void rtty_rx_configure(rtty_rx_t *rx, const rtty_rx_cfg_t *cfg)
{
    rx->cfg = *cfg;
    if (rx->cfg.sample_rate < TICK_HZ) rx->cfg.sample_rate = 16000;
    if (rx->cfg.baud < 34.0f) rx->cfg.baud = 34.0f;     /* history holds 8.5 bits */
    if (rx->cfg.baud > 100.0f) rx->cfg.baud = 100.0f;
    rx->dec = rx->cfg.sample_rate / TICK_HZ;
    float tick_hz = (float)rx->cfg.sample_rate / (float)rx->dec;
    rx->bit_ticks = tick_hz / rx->cfg.baud;
    rx->Lb = (int)(rx->bit_ticks + 0.5f);
    if (rx->Lb > RTTY_RX_RING) rx->Lb = RTTY_RX_RING;
    set_tone(rx, 0, rx->cfg.center_hz - 0.5f * rx->cfg.shift_hz);   /* mark */
    set_tone(rx, 1, rx->cfg.center_hz + 0.5f * rx->cfg.shift_hz);   /* space */
    rtty_rx_reset(rx);
}

void rtty_rx_init(rtty_rx_t *rx, const rtty_rx_cfg_t *cfg, rtty_rx_cb cb, void *user)
{
    memset(rx, 0, sizeof *rx);
    rx->cb = cb; rx->user = user;
    rtty_rx_configure(rx, cfg);
}

void rtty_rx_set_min_snr(rtty_rx_t *rx, float db) { rx->cfg.min_snr_db = db; }

static bool reverse_suspected(const rtty_rx_t *rx);

void rtty_rx_get_status(const rtty_rx_t *rx, rtty_rx_status_t *st)
{
    st->snr_db       = rx->snr_db;
    st->mark         = rx->fr[0].pol * rx->v > 0;
    st->gate_open    = rx->gate;
    st->reverse_hint = reverse_suspected(rx);
    st->reversed     = rx->fr[0].pol < 0;
    st->figs         = rx->figs;
    st->frames_ok    = rx->frames_ok;
    st->frames_bad   = rx->frames_bad;
}

/* ---- characters ---------------------------------------------------------- */
static void got_code(rtty_rx_t *rx, uint8_t code)
{
    if (code == B_LTRS) { rx->figs = false; return; }
    if (code == B_FIGS) { rx->figs = true;  return; }
    char c = rx->figs ? k_figs[code] : k_ltrs[code];
    if (code == B_SPACE && rx->cfg.unshift_on_space) rx->figs = false;
    if (!rx->gate || !rx->cb) return;
    if (c == '\n' || (c >= ' ' && c <= '~')) {
        char s[2] = { c, 0 };
        rx->cb(s, rx->user);
    }
}

/* ---- framer -------------------------------------------------------------- */
#define HMASK (RTTY_RX_HIST - 1)

/* History value at tick base + dt (dt may be fractional/negative): linear
 * interpolation. Times stay relative to a uint32 base for float precision. */
static float hist_at(const float *h, uint32_t base, float dt)
{
    float fl = floorf(dt);
    uint32_t i = base + (uint32_t)(int32_t)fl;
    float a = h[i & HMASK], b = h[(i + 1) & HMASK];
    return a + (b - a) * (dt - fl);
}

/* Fit a character to a start crossing at base + c (ticks). The crossing of
 * the matched-filter output lies T/2 after the start edge, so the start bit's
 * sample (its end) is near c + T/2. Search offsets -T/4..+T/2 (noise makes
 * the first crossing early more often than late) for the best metric
 * -start + stop + sum|data|. Returns the code (>= 0) or -2 on a framing
 * error; *t0 = start sample time (relative to base). */
static int frame_at(const rtty_rx_t *rx, const rtty_framer_t *f, uint32_t base, float c, float *t0)
{
    const float T = rx->bit_ticks, pol = f->pol;
    const float *vh = rx->vh;
    float best = -1e30f, bt0 = c + 0.5f * T;
    for (float d = -0.25f * T; d <= 0.5f * T; d += 1.0f) {
        float t = c + 0.5f * T + d;
        float m = pol * (hist_at(vh, base, t + 6.0f * T) - hist_at(vh, base, t));
        for (int k = 1; k <= 5; ++k) m += fabsf(hist_at(vh, base, t + (float)k * T));
        if (m > best) { best = m; bt0 = t; }
    }
    *t0 = bt0;
    if (pol * hist_at(vh, base, bt0) >= 0 || pol * hist_at(vh, base, bt0 + 6.0f * T) <= 0) return -2;
    int code = 0;
    for (int k = 1; k <= 5; ++k)
        if (pol * hist_at(vh, base, bt0 + (float)k * T) > 0) code |= 1 << (k - 1);
    return code;
}

/* The right polarity frames nearly every character; the wrong one about half. */
static bool reverse_suspected(const rtty_rx_t *rx)
{
    const rtty_framer_t *a = &rx->fr[0], *b = &rx->fr[1];
    if (b->tries < 8.0f || a->tries < 1.0f) return false;
    float ra = a->score / a->tries, rb = b->score / b->tries;
    return rb > 0.85f && rb > ra + 0.2f;
}

/* Detector SNR from the tone envelopes at the 7 bit samples of a frame. */
static void snr_update(rtty_rx_t *rx, uint32_t base, float t0)
{
    const float T = rx->bit_ticks;
    for (int k = 0; k <= 6; ++k) {
        float t = t0 + (float)k * T;
        float m = hist_at(rx->eh[0], base, t), s = hist_at(rx->eh[1], base, t);
        float pm = m * m, ps = s * s;
        float on = pm > ps ? pm : ps, off = pm > ps ? ps : pm;
        rx->p_on  += 0.03f * (on - rx->p_on);
        rx->p_off += 0.03f * (off - rx->p_off);
    }
    if (rx->p_off > 1e-20f) {
        float r = (rx->p_on - rx->p_off) / rx->p_off;
        rx->snr_db = r > 1e-6f ? 10.0f * log10f(r) : -60.0f;
    }
    rx->gate = rx->snr_db >= rx->cfg.min_snr_db - (rx->gate ? 1.0f : 0.0f);
}

static void swap_polarity(rtty_rx_t *rx)
{
    float pol = rx->fr[0].pol;
    uint32_t p0 = rx->fr[0].pos, p1 = rx->fr[1].pos;
    framer_reset(&rx->fr[0], -pol, p1);    /* the new active framer continues */
    framer_reset(&rx->fr[1], pol, p0);     /* where the inverted one was */
    rx->figs = false;
}

/* Scan framer idx for start crossings up to the newest tick n; frame each one
 * once the whole character is in the history. */
static void framer_run(rtty_rx_t *rx, int idx, uint32_t n)
{
    rtty_framer_t *f = &rx->fr[idx];
    const float T = rx->bit_ticks;
    const int32_t need = (int32_t)(7.0f * T) + 3;          /* ticks after the crossing */
    /* the oldest tick a frame reads is pos - 1: keep it inside the history */
    if ((int32_t)(n - f->pos) > RTTY_RX_HIST - 8) f->pos = n - (RTTY_RX_HIST - 8);
    while ((int32_t)(n - f->pos) >= 0) {
        uint32_t p = f->pos;
        float a = f->pol * rx->vh[(p - 1) & HMASK], b = f->pol * rx->vh[p & HMASK];
        if (!(a > 0 && b <= 0)) { f->pos++; continue; }
        if ((int32_t)(n - p) < need) return;                /* wait for the character */
        float t0;
        int code = frame_at(rx, f, p, -1.0f + a / (a - b), &t0);
        f->tries = 0.97f * f->tries + 1.0f;
        f->score *= 0.97f;
        if (idx == 0) snr_update(rx, p, t0);
        if (code >= 0) {
            f->score += 1.0f;
            /* resume after the stop sample: the next start crossing is >= T/2 later */
            f->pos = p + (uint32_t)(int32_t)floorf(t0 + 6.0f * T) + 1;
            if (idx == 0) { rx->frames_ok++; got_code(rx, (uint8_t)code); }
        } else {
            f->pos = p + 1;
            if (idx == 0) rx->frames_bad++;
        }
        if (rx->cfg.auto_reverse && reverse_suspected(rx)) { swap_polarity(rx); return; }
    }
}

/* ---- per tick (0.5 ms) ---------------------------------------------------- */
static void tick(rtty_rx_t *rx, const float *yr, const float *yi)
{
    int p = rx->ring_pos, L = rx->Lb;
    int old = (p - L) & (RTTY_RX_RING - 1);
    float e[2];
    uint32_t n = rx->tick++;
    bool resum = (n & 1023) == 1023;
    for (int i = 0; i < 2; ++i) {
        rx->sum_re[i] += yr[i] - rx->ring_re[i][old];
        rx->sum_im[i] += yi[i] - rx->ring_im[i][old];
        rx->ring_re[i][p] = yr[i];
        rx->ring_im[i][p] = yi[i];
        if (resum) {                                 /* kill float drift */
            float sr = 0, si = 0;
            for (int k = 0; k < L; ++k) {
                int j = (p - k) & (RTTY_RX_RING - 1);
                sr += rx->ring_re[i][j]; si += rx->ring_im[i][j];
            }
            rx->sum_re[i] = sr; rx->sum_im[i] = si;
        }
        e[i] = sqrtf(rx->sum_re[i] * rx->sum_re[i] + rx->sum_im[i] * rx->sum_im[i]);
    }
    rx->ring_pos = (p + 1) & (RTTY_RX_RING - 1);

    /* ATC (decision-directed): each tone's level is averaged while that tone
     * is on, its noise floor while it is off (~4 bits). The decision compares
     * floor-referenced envelopes and moves the threshold to half of each
     * tone's own level, so a faded tone does not bias the decision. */
    float a = 0.25f / (float)L;
    if (rx->v > 0) { rx->env[0] += a * (e[0] - rx->env[0]); rx->floor_[1] += a * (e[1] - rx->floor_[1]); }
    else           { rx->env[1] += a * (e[1] - rx->env[1]); rx->floor_[0] += a * (e[0] - rx->floor_[0]); }
    float v = (e[0] - rx->floor_[0]) - (e[1] - rx->floor_[1])
            - 0.5f * ((rx->env[0] - rx->floor_[0]) - (rx->env[1] - rx->floor_[1]));
    rx->v = v;
    rx->vh[n & HMASK] = v;
    rx->eh[0][n & HMASK] = e[0];
    rx->eh[1][n & HMASK] = e[1];

    framer_run(rx, 0, n);
    framer_run(rx, 1, n);
}

void rtty_rx_push(rtty_rx_t *rx, const float *x, size_t n)
{
    float cr0 = rx->nco_re[0], ci0 = rx->nco_im[0], cr1 = rx->nco_re[1], ci1 = rx->nco_im[1];
    const float rr0 = rx->rot_re[0], ri0 = rx->rot_im[0], rr1 = rx->rot_re[1], ri1 = rx->rot_im[1];
    const float inv = 1.0f / (float)rx->dec;
    for (size_t k = 0; k < n; ++k) {
        float s = x[k];
        rx->acc_re[0] += s * cr0; rx->acc_im[0] += s * ci0;
        rx->acc_re[1] += s * cr1; rx->acc_im[1] += s * ci1;
        float t0 = cr0 * rr0 - ci0 * ri0; ci0 = cr0 * ri0 + ci0 * rr0; cr0 = t0;
        float t1 = cr1 * rr1 - ci1 * ri1; ci1 = cr1 * ri1 + ci1 * rr1; cr1 = t1;
        if (++rx->acc_n >= rx->dec) {
            rx->acc_n = 0;
            if (++rx->renorm >= 128) {
                rx->renorm = 0;
                float g0 = 1.5f - 0.5f * (cr0 * cr0 + ci0 * ci0);
                float g1 = 1.5f - 0.5f * (cr1 * cr1 + ci1 * ci1);
                cr0 *= g0; ci0 *= g0; cr1 *= g1; ci1 *= g1;
            }
            float yr[2] = { rx->acc_re[0] * inv, rx->acc_re[1] * inv };
            float yi[2] = { rx->acc_im[0] * inv, rx->acc_im[1] * inv };
            rx->acc_re[0] = rx->acc_im[0] = rx->acc_re[1] = rx->acc_im[1] = 0;
            tick(rx, yr, yi);
        }
    }
    rx->nco_re[0] = cr0; rx->nco_im[0] = ci0; rx->nco_re[1] = cr1; rx->nco_im[1] = ci1;
}

/* cw_rx.c — see cw_rx.h. */
#include "cw_rx.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f

/* ---- Morse table ------------------------------------------------------- */
typedef struct { const char *pat, *txt; } morse_t;
static const morse_t k_morse[] = {
    {".-", "A"}, {"-...", "B"}, {"-.-.", "C"}, {"-..", "D"}, {".", "E"},
    {"..-.", "F"}, {"--.", "G"}, {"....", "H"}, {"..", "I"}, {".---", "J"},
    {"-.-", "K"}, {".-..", "L"}, {"--", "M"}, {"-.", "N"}, {"---", "O"},
    {".--.", "P"}, {"--.-", "Q"}, {".-.", "R"}, {"...", "S"}, {"-", "T"},
    {"..-", "U"}, {"...-", "V"}, {".--", "W"}, {"-..-", "X"}, {"-.--", "Y"},
    {"--..", "Z"},
    {"-----", "0"}, {".----", "1"}, {"..---", "2"}, {"...--", "3"}, {"....-", "4"},
    {".....", "5"}, {"-....", "6"}, {"--...", "7"}, {"---..", "8"}, {"----.", "9"},
    {".-.-.-", "."}, {"--..--", ","}, {"..--..", "?"}, {"-..-.", "/"},
    {"-....-", "-"}, {".----.", "'"}, {"---...", ":"}, {"-.-.-.", ";"},
    {".-..-.", "\""}, {".--.-.", "@"}, {"-.--.-", ")"}, {"-.-.--", "!"},
    {"..--.-", "_"}, {"...-..-", "$"}, {".-...", "&"},
    /* prosigns (their character twins '+', '=', '(' are shown as prosigns) */
    {".-.-.", "<AR>"}, {"...-.-", "<SK>"}, {"-...-", "<BT>"}, {"-.--.", "<KN>"},
    {"........", "<HH>"},
};

const char *cw_morse_lookup(const char *pattern)
{
    for (size_t i = 0; i < sizeof k_morse / sizeof k_morse[0]; ++i)
        if (!strcmp(k_morse[i].pat, pattern)) return k_morse[i].txt;
    return NULL;
}

/* ---- helpers ------------------------------------------------------------ */
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static float dot_min(void) { return 1200.0f / 50.0f; }   /* ms per dot at 50 WPM */
static float dot_max(void) { return 1200.0f / 5.0f; }    /* ... at 5 WPM */

static void set_nco(cw_rx_t *rx, float hz)
{
    float w = TWO_PI * hz / (float)rx->cfg.sample_rate;
    rx->rot_re = cosf(w);
    rx->rot_im = -sinf(w);            /* e^{-jw}: shifts the pitch to 0 Hz */
    rx->cfg.pitch_hz = hz;
}

/* Recompute the boxcar sum after L changed (or periodically, to kill float drift). */
static void filt_resum(cw_rx_t *rx)
{
    float sr = 0, si = 0;
    for (int k = 0; k < rx->L; ++k) {
        int i = (rx->ring_pos - 1 - k) & (CW_RX_RING - 1);
        sr += rx->ring_re[i]; si += rx->ring_im[i];
    }
    rx->sum_re = sr; rx->sum_im = si;
}

static void set_L_from_dot(cw_rx_t *rx)
{
    int L = (int)(rx->dot * 0.5f + 0.5f);
    if (L < 4) L = 4;
    if (L > 40) L = 40;
    if (L != rx->L) { rx->L = L; filt_resum(rx); }
}

static void goertzel_setup(cw_rx_t *rx)
{
    float lo = rx->cfg.search_lo_hz, hi = rx->cfg.search_hi_hz;
    if (hi < lo + 40.0f) hi = lo + 40.0f;
    int n = (int)((hi - lo) / 20.0f) + 1;
    if (n > CW_RX_NBINS) n = CW_RX_NBINS;
    rx->nbins = n;
    rx->g_lo = lo;
    for (int i = 0; i < n; ++i) {
        rx->g_coef[i] = 2.0f * cosf(TWO_PI * (lo + 20.0f * (float)i) / (float)rx->cfg.sample_rate);
        rx->g_s1[i] = rx->g_s2[i] = rx->g_pow[i] = 0;
    }
    rx->gn = 0;
    rx->gblock = rx->cfg.sample_rate * 64 / 1000;     /* 64 ms */
    rx->g_hits = 0;
    rx->g_cand = 0;
}

/* ---- public setup ------------------------------------------------------- */
void cw_rx_default_cfg(cw_rx_cfg_t *c)
{
    c->sample_rate  = 16000;
    c->pitch_hz     = 700.0f;
    c->auto_pitch   = false;
    c->search_lo_hz = 300.0f;
    c->search_hi_hz = 1200.0f;
    c->min_snr_db   = CW_RX_DEFAULT_MIN_SNR;
    c->init_wpm     = 20.0f;
}

void cw_rx_reset(cw_rx_t *rx)
{
    rx->nco_re = 1; rx->nco_im = 0;
    rx->acc_re = rx->acc_im = 0; rx->acc_n = 0; rx->renorm = 0;
    memset(rx->ring_re, 0, sizeof rx->ring_re);
    memset(rx->ring_im, 0, sizeof rx->ring_im);
    rx->ring_pos = 0; rx->sum_re = rx->sum_im = 0;
    rx->env = rx->hi = rx->lo = 0;
    rx->key = false; rx->pend = 0; rx->dur = 0;
    rx->snr_db = 0; rx->gate = false;
    float wpm = clampf(rx->cfg.init_wpm, 5.0f, 50.0f);
    rx->dot = 1200.0f / wpm;
    rx->bias = rx->last_mark = 0;
    rx->nhist = rx->hpos = 0;
    rx->nel = 0; rx->overflow = false; rx->word_pending = false;
    rx->L = 0;
    set_L_from_dot(rx);
    rx->tick = 0;
    goertzel_setup(rx);
}

void cw_rx_init(cw_rx_t *rx, const cw_rx_cfg_t *cfg, cw_rx_cb cb, void *user)
{
    memset(rx, 0, sizeof *rx);
    rx->cfg = *cfg;
    if (rx->cfg.sample_rate < 1000) rx->cfg.sample_rate = 16000;
    rx->cb = cb; rx->user = user;
    rx->dec = rx->cfg.sample_rate / 1000;
    set_nco(rx, rx->cfg.pitch_hz);
    cw_rx_reset(rx);
}

void cw_rx_set_pitch(cw_rx_t *rx, float hz) { set_nco(rx, hz); }
void cw_rx_set_auto_pitch(cw_rx_t *rx, bool on) { rx->cfg.auto_pitch = on; goertzel_setup(rx); }
void cw_rx_set_min_snr(cw_rx_t *rx, float db) { rx->cfg.min_snr_db = db; }

void cw_rx_get_status(const cw_rx_t *rx, cw_rx_status_t *st)
{
    st->pitch_hz  = rx->cfg.pitch_hz;
    st->wpm       = 1200.0f / rx->dot;
    st->snr_db    = rx->snr_db;
    st->key       = rx->key && rx->gate;
    st->gate_open = rx->gate;
}

/* ---- speed tracking ----------------------------------------------------- */
/* New mark of d ticks. Keep the last CW_RX_HIST marks; split them into two
 * clusters (dots / dashes) in the log domain. A clean split with a ratio of
 * 2..5 gives the dot length directly; otherwise classify against the current
 * estimate. The short history makes the tracker follow speed changes within
 * two or three characters. */
static void speed_update(cw_rx_t *rx, float d)
{
    if (d > 5.5f * rx->dot) {          /* far too long for a dash: big slow-down */
        rx->dot = d / 3.0f;
        rx->nhist = rx->hpos = 0;
    }
    rx->hist[rx->hpos] = d;
    rx->hpos = (rx->hpos + 1) % CW_RX_HIST;
    if (rx->nhist < CW_RX_HIST) rx->nhist++;

    float est = -1.0f;
    int n = rx->nhist;
    if (n >= 3) {
        float v[CW_RX_HIST];
        for (int i = 0; i < n; ++i) v[i] = logf(rx->hist[i]);
        for (int i = 1; i < n; ++i) {                 /* insertion sort */
            float t = v[i]; int j = i - 1;
            while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; --j; }
            v[j + 1] = t;
        }
        float best = 1e30f; int bs = -1; float bm1 = 0, bm2 = 0;
        for (int s = 1; s < n; ++s) {
            float m1 = 0, m2 = 0, e = 0;
            for (int i = 0; i < s; ++i) m1 += v[i];
            for (int i = s; i < n; ++i) m2 += v[i];
            m1 /= (float)s; m2 /= (float)(n - s);
            for (int i = 0; i < s; ++i) e += (v[i] - m1) * (v[i] - m1);
            for (int i = s; i < n; ++i) e += (v[i] - m2) * (v[i] - m2);
            if (e < best) { best = e; bs = s; bm1 = m1; bm2 = m2; }
        }
        float r = expf(bm2 - bm1);
        if (bs > 0 && r >= 2.0f && r <= 5.0f) {
            float dt = expf(bm1), da = expf(bm2) / 3.0f;
            est = ((float)bs * dt + (float)(n - bs) * da) / (float)n;
        }
    }
    if (est < 0) {
        /* No clean split: all marks look alike. Single-mark update. */
        est = (d < 2.0f * rx->dot) ? d : d / 3.0f;
        rx->dot += 0.3f * (est - rx->dot);
    } else {
        rx->dot += 0.5f * (est - rx->dot);
    }
    rx->dot = clampf(rx->dot, dot_min(), dot_max());
    set_L_from_dot(rx);
}

/* ---- character assembly ------------------------------------------------- */
static void emit(cw_rx_t *rx, const char *s) { if (rx->cb) rx->cb(s, rx->user); }

static void finish_char(cw_rx_t *rx)
{
    if (rx->nel == 0) return;
    const char *txt = NULL;
    if (!rx->overflow) {
        char pat[CW_RX_MAXEL + 1];
        float thr = 2.0f * rx->dot;
        for (int i = 0; i < rx->nel; ++i) pat[i] = ((float)rx->el_dur[i] + rx->bias < thr) ? '.' : '-';
        pat[rx->nel] = 0;
        txt = cw_morse_lookup(pat);
    }
    emit(rx, txt ? txt : "*");
    rx->nel = 0; rx->overflow = false;
    rx->word_pending = true;
}

/* ---- per-tick processing (1 ms) ----------------------------------------- */
static void tick(cw_rx_t *rx, float yr, float yi)
{
    /* boxcar matched filter */
    int p = rx->ring_pos;
    int old = (p - rx->L) & (CW_RX_RING - 1);
    rx->sum_re += yr - rx->ring_re[old];
    rx->sum_im += yi - rx->ring_im[old];
    rx->ring_re[p] = yr; rx->ring_im[p] = yi;
    rx->ring_pos = (p + 1) & (CW_RX_RING - 1);
    if (++rx->tick % 1024 == 0) filt_resum(rx);

    float invL = 1.0f / (float)rx->L;
    float zr = rx->sum_re * invL, zi = rx->sum_im * invL;
    float e = sqrtf(zr * zr + zi * zi);
    rx->env = e;

    rx->env_ring[p] = e;

    /* mark (hi) and space (lo) level averages, fed with the envelope from
     * 0.6 L ago and only when the state has lasted >= L: that sample lies
     * inside the state, clear of the boxcar's ramps (they would bias the
     * levels towards each other). hi also has a fast attack for acquisition. */
    float a_att = 4.0f / rx->dot;       /* follow a rising mark in ~1/4 dot */
    float a_avg = 0.25f / rx->dot;      /* average over ~4 dots */
    if (a_att > 1.0f) a_att = 1.0f;
    float ed = rx->env_ring[(p - (rx->L * 3) / 5) & (CW_RX_RING - 1)];
    bool settled = rx->dur >= rx->L && rx->pend == 0;
    if (e > rx->hi)                    rx->hi += a_att * (e - rx->hi);
    else if (rx->key && settled)       rx->hi += a_avg * (ed - rx->hi);
    else if (!rx->key)                 rx->hi += (rx->lo - rx->hi) * (0.066f / rx->dot); /* ~15 dots */
    if (!rx->key && settled)           rx->lo += a_avg * (ed - rx->lo);

    /* detector SNR: mark vs space envelope power */
    if ((rx->tick & 15) == 0) {
        float lo2 = rx->lo * rx->lo, hi2 = rx->hi * rx->hi;
        if (lo2 < 1e-20f) rx->snr_db = hi2 > 1e-20f ? 60.0f : 0.0f;
        else {
            float r = (hi2 - lo2) / lo2;
            rx->snr_db = r > 1e-6f ? 10.0f * log10f(r) : -60.0f;
        }
    }
    bool gate = rx->snr_db >= rx->cfg.min_snr_db - (rx->gate ? 1.0f : 0.0f);
    if (!gate && rx->gate) {             /* gate closed: drop the partial character */
        rx->nel = 0; rx->overflow = false;
    }
    rx->gate = gate;

    /* key decision: threshold at the mid level with +-5 % hysteresis,
     * then debounce (~dot/5): edges are delayed equally, durations kept */
    float span = rx->hi - rx->lo;
    float thr = rx->lo + span * (rx->key ? 0.45f : 0.55f);
    bool cand = e > thr;
    int deb = (int)(rx->dot * 0.15f);
    if (deb < 2) deb = 2;
    if (deb > 6) deb = 6;

    rx->dur++;
    if (cand != rx->key) {
        if (++rx->pend >= deb) {
            int d = rx->dur - rx->pend;        /* duration of the state that ended */
            rx->key = cand;
            rx->dur = rx->pend;
            rx->pend = 0;
            if (!cand) {                       /* mark ended */
                if (rx->gate && d > 0) {
                    if (rx->nel < CW_RX_MAXEL) rx->el_dur[rx->nel++] = (uint16_t)(d > 65535 ? 65535 : d);
                    else rx->overflow = true;
                    speed_update(rx, (float)d + rx->bias);
                    rx->last_mark = (float)d;
                }
            } else if (rx->gate && rx->last_mark > 0) {   /* space ended */
                /* element space after a dot: both should be 1 dot; half the
                 * difference is the mark shortening from threshold/hysteresis */
                float s = (float)d;
                if (s < 2.0f * rx->dot && rx->last_mark + rx->bias < 2.0f * rx->dot) {
                    rx->bias += 0.2f * (0.5f * (s - rx->last_mark) - rx->bias);
                    rx->bias = clampf(rx->bias, -0.3f * rx->dot, 0.3f * rx->dot);
                }
                rx->last_mark = 0;
            }
        }
    } else {
        rx->pend = 0;
    }

    /* while in space: character gap at 2 dots, word gap at 5 dots */
    if (!rx->key && rx->pend == 0) {
        float sp = (float)rx->dur - rx->bias;
        if (rx->nel > 0 && sp > 2.0f * rx->dot) finish_char(rx);
        if (rx->word_pending && rx->nel == 0 && sp > 5.0f * rx->dot) {
            if (rx->gate) emit(rx, " ");
            rx->word_pending = false;
        }
    }
}

/* ---- auto-pitch --------------------------------------------------------- */
static void goertzel_block(cw_rx_t *rx)
{
    int n = rx->nbins;
    float mx = 0; int k = -1; float tot = 0;
    for (int i = 0; i < n; ++i) {
        float s1 = rx->g_s1[i], s2 = rx->g_s2[i];
        float pw = s1 * s1 + s2 * s2 - rx->g_coef[i] * s1 * s2;
        rx->g_s1[i] = rx->g_s2[i] = 0;
        rx->g_pow[i] += 0.15f * (pw - rx->g_pow[i]);
        tot += rx->g_pow[i];
        if (rx->g_pow[i] > mx) { mx = rx->g_pow[i]; k = i; }
    }
    if (k <= 0 || k >= n - 1) { rx->g_hits = 0; return; }
    /* noise: mean of the bins away from the peak */
    float near = rx->g_pow[k - 1] + rx->g_pow[k] + rx->g_pow[k + 1];
    float noise = (tot - near) / (float)(n - 3);
    if (!(mx > 8.0f * noise)) { rx->g_hits = 0; return; }
    float a = sqrtf(rx->g_pow[k - 1]), b = sqrtf(mx), c = sqrtf(rx->g_pow[k + 1]);
    float den = a - 2.0f * b + c;
    float delta = den < 0 ? 0.5f * (a - c) / den : 0.0f;
    float f = rx->g_lo + 20.0f * ((float)k + clampf(delta, -0.5f, 0.5f));
    if (fabsf(f - rx->cfg.pitch_hz) < 6.0f) { rx->g_hits = 0; return; }
    if (rx->g_hits > 0 && fabsf(f - rx->g_cand) < 10.0f) {
        if (++rx->g_hits >= 3) { set_nco(rx, f); rx->g_hits = 0; }
    } else {
        rx->g_cand = f; rx->g_hits = 1;
    }
}

/* ---- streaming entry ---------------------------------------------------- */
void cw_rx_push(cw_rx_t *rx, const float *x, size_t n)
{
    float rr = rx->rot_re, ri = rx->rot_im;
    float cr = rx->nco_re, ci = rx->nco_im;
    const float inv = 1.0f / (float)rx->dec;
    for (size_t i = 0; i < n; ++i) {
        float s = x[i];
        rx->acc_re += s * cr;
        rx->acc_im += s * ci;
        float t = cr * rr - ci * ri;
        ci = cr * ri + ci * rr;
        cr = t;
        if (rx->cfg.auto_pitch) {
            for (int b = 0; b < rx->nbins; ++b) {
                float s0 = s + rx->g_coef[b] * rx->g_s1[b] - rx->g_s2[b];
                rx->g_s2[b] = rx->g_s1[b];
                rx->g_s1[b] = s0;
            }
            if (++rx->gn >= rx->gblock) {
                rx->gn = 0;
                goertzel_block(rx);         /* may retune the NCO */
                rr = rx->rot_re; ri = rx->rot_im;
            }
        }
        if (++rx->acc_n >= rx->dec) {
            rx->acc_n = 0;
            if (++rx->renorm >= 64) {          /* keep |nco| == 1 */
                rx->renorm = 0;
                float g = 1.5f - 0.5f * (cr * cr + ci * ci);
                cr *= g; ci *= g;
            }
            rx->nco_re = cr; rx->nco_im = ci;
            float yr = rx->acc_re * inv, yi = rx->acc_im * inv;
            rx->acc_re = rx->acc_im = 0;
            tick(rx, yr, yi);
        }
    }
    rx->nco_re = cr; rx->nco_im = ci;
}

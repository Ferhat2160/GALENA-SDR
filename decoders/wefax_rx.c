/* wefax_rx.c — see wefax_rx.h. */
#include "wefax_rx.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f
#define FS8    8000                          /* discriminator rate */
#define TBLK   2000                          /* tone block: 0.25 s */
#define TRUN   6                             /* blocks in a row: 1.5 s */

static const float TONES[3] = { 300.0f, 450.0f, 675.0f };

const char *wefax_state_name(wefax_state_t s)
{
    static const char *const N[] = { "free-running", "start tone", "phasing", "receiving", "done" };
    return (unsigned)s < 5 ? N[s] : "?";
}

void wefax_rx_default_cfg(wefax_rx_cfg_t *c)
{
    c->sample_rate = 16000;
    c->center_hz = 1900.0f;
    c->deviation_hz = 400.0f;
    c->lpm = 120.0f;
    c->width = 320;
}

static void line_clear(wefax_rx_t *rx)
{
    memset(rx->acc, 0, sizeof rx->acc);
    memset(rx->cnt, 0, sizeof rx->cnt);
}

void wefax_rx_reset(wefax_rx_t *rx)
{
    memset(rx->xr, 0, sizeof rx->xr); memset(rx->xi, 0, sizeof rx->xi);
    rx->xpos = 0; rx->odd = 0;
    rx->nco_re = 1; rx->nco_im = 0; rx->renorm = 0;
    rx->pr = 1; rx->pi_ = 0; rx->pmean = 0; rx->fhold = 0;
    memset(rx->g_s1, 0, sizeof rx->g_s1); memset(rx->g_s2, 0, sizeof rx->g_s2);
    rx->t_sum = rx->t_sum2 = 0; rx->t_n = 0; rx->dc = 0;
    memset(rx->run, 0, sizeof rx->run);
    rx->tone_hz = 0;
    rx->pos = 0; rx->skip = false;
    line_clear(rx);
    rx->ph_run = 0; rx->ph_last = -1;
    rx->state = WEFAX_FREE;
    rx->start_lines = 0;
    rx->lines = rx->charts = rx->phasings = 0;
    rx->level = 0;
}

void wefax_rx_init(wefax_rx_t *rx, const wefax_rx_cfg_t *cfg, const wefax_rx_cbs_t *cbs, void *user)
{
    memset(rx, 0, sizeof *rx);
    rx->cfg = *cfg;
    if (rx->cfg.sample_rate != 2 * FS8) rx->cfg.sample_rate = 2 * FS8;
    if (rx->cfg.width < 16 || rx->cfg.width > WEFAX_MAX_W) rx->cfg.width = 320;
    if (rx->cfg.lpm < 30.0f || rx->cfg.lpm > 240.0f) rx->cfg.lpm = 120.0f;
    if (rx->cfg.deviation_hz < 100.0f) rx->cfg.deviation_hz = 400.0f;
    if (cbs) rx->cbs = *cbs;
    rx->user = user;
    const float fc = 1100.0f / (float)rx->cfg.sample_rate;
    float sum = 0;
    for (int k = 0; k < WEFAX_FIR; ++k) {
        float m = (float)k - 0.5f * (WEFAX_FIR - 1);
        float s = m == 0 ? 2 * fc : sinf(TWO_PI * fc * m) / (3.14159265f * m);
        float w = 0.54f - 0.46f * cosf(TWO_PI * (float)k / (WEFAX_FIR - 1));
        rx->h[k] = s * w; sum += rx->h[k];
    }
    for (int k = 0; k < WEFAX_FIR; ++k) rx->h[k] /= sum;
    float w = TWO_PI * rx->cfg.center_hz / (float)rx->cfg.sample_rate;
    rx->rot_re = cosf(w); rx->rot_im = -sinf(w);
    for (int t = 0; t < 3; ++t) rx->g_c[t] = 2.0f * cosf(TWO_PI * TONES[t] / FS8);
    rx->line_len = FS8 * 60.0f / rx->cfg.lpm;
    wefax_rx_reset(rx);
}

static int circ_dist(int a, int b, int w)
{
    int d = a - b; if (d < 0) d = -d;
    return d > w - d ? w - d : d;
}

/* a phasing line: the brightest 5 % stretch well above a dark rest. Returns its
 * centre pixel, or -1. */
static int phasing_pos(const float *v, int w)
{
    int pw = w / 20; if (pw < 2) pw = 2;
    float tot = 0, s = 0;
    for (int x = 0; x < w; ++x) tot += v[x];
    for (int x = 0; x < pw; ++x) s += v[x];
    float best = s; int bx = 0;
    for (int x = 1; x < w; ++x) {                    /* window [x, x+pw) circularly */
        s += v[(x + pw - 1) % w] - v[x - 1];
        if (s > best) { best = s; bx = x; }
    }
    float in = best / pw, rest = (tot - best) / (w - pw);
    if (in - rest < 0.5f || rest > 0.35f) return -1;
    /* the rest must be uniformly dark: no other bright stretch */
    int bright = 0;
    for (int x = 0; x < w; ++x) {
        int dx = (x - bx + w) % w;
        if (dx >= pw + pw / 2 && dx < w - pw / 2 && v[x] > 0.6f) bright++;
    }
    if (bright > w / 50) return -1;
    return (bx + pw / 2) % w;
}

static void line_done(wefax_rx_t *rx)
{
    const int w = rx->cfg.width;
    float v[WEFAX_MAX_W];
    float last = 0, sum = 0;
    for (int x = 0; x < w; ++x) {
        v[x] = rx->cnt[x] ? rx->acc[x] / rx->cnt[x] : last;
        last = v[x]; sum += v[x];
    }
    line_clear(rx);
    rx->level = sum / w;
    if (rx->skip) { rx->skip = false; return; }
    int p = phasing_pos(v, w);
    if (p >= 0) {
        rx->ph_run = (rx->ph_run > 0 && rx->ph_last >= 0 && circ_dist(p, rx->ph_last, w) <= w / 80 + 1) ? rx->ph_run + 1 : 1;
        rx->ph_last = p;
    } else {
        rx->ph_run = 0;
    }
    /* 3 phasing lines in a row (of 60 sent); 20 inside a chart, where a dark band
     * with white margins looks like phasing for a few lines */
    if (rx->ph_run >= (rx->state == WEFAX_IMAGE ? 20 : 3)) {
        if (rx->state != WEFAX_PHASING) {
            if (rx->state != WEFAX_START) { rx->charts++; if (rx->cbs.on_start) rx->cbs.on_start(0, rx->user); }
            rx->state = WEFAX_PHASING;
            rx->phasings++;
        }
        if (circ_dist(p, 0, w) > 1) {                /* move the line start to the pulse centre */
            rx->pos += rx->line_len - (float)p * rx->line_len / (float)w;
            if (rx->pos >= rx->line_len) rx->pos -= rx->line_len;
            rx->skip = true;
            rx->ph_last = 0;
        }
        rx->start_lines = 0;
        return;
    }
    uint8_t *px = rx->px;
    for (int x = 0; x < w; ++x) {
        float g = v[x] * 255.0f + 0.5f;
        px[x] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
    }
    switch (rx->state) {
    case WEFAX_PHASING:                              /* two plain lines end the phasing: */
        if (p >= 0) { rx->start_lines = 0; return; } /* hold the first, send both */
        if (++rx->start_lines < 2) { memcpy(rx->pend, px, (size_t)w); return; }
        rx->state = WEFAX_IMAGE; rx->lines = 1;
        if (rx->cbs.on_line) rx->cbs.on_line(rx->pend, w, rx->user);
        break;
    case WEFAX_START:
        if (++rx->start_lines < 80) return;          /* no phasing in 40 s: start anyway */
        rx->state = WEFAX_IMAGE; rx->lines = 0;
        break;
    case WEFAX_DONE:
        return;
    default:
        break;
    }
    rx->lines++;
    if (rx->cbs.on_line) rx->cbs.on_line(px, w, rx->user);
}

static void tone_block(wefax_rx_t *rx)
{
    const float n = (float)rx->t_n, mean = rx->t_sum / n, var = rx->t_sum2 / n - mean * mean;
    int heard = -1;
    for (int t = 0; t < 3; ++t) {
        float s1 = rx->g_s1[t], s2 = rx->g_s2[t];
        float p = s1 * s1 + s2 * s2 - rx->g_c[t] * s1 * s2;
        float frac = var > 1.0f ? 2.0f * p / (n * n * var) : 0.0f;
        bool on = frac > 0.4f && var > 100.0f * 100.0f;
        rx->run[t] = on ? rx->run[t] + 1 : 0;
        if (on) heard = t;
        rx->g_s1[t] = rx->g_s2[t] = 0;
    }
    rx->tone_hz = heard >= 0 ? TONES[heard] : 0.0f;
    rx->t_sum = rx->t_sum2 = 0; rx->t_n = 0;
    if ((rx->run[0] == TRUN || rx->run[2] == TRUN) && rx->state != WEFAX_START) {
        rx->state = WEFAX_START; rx->start_lines = 0; rx->lines = 0; rx->charts++;
        rx->ph_run = 0;
        if (rx->cbs.on_start) rx->cbs.on_start(rx->run[0] == TRUN ? 576 : 288, rx->user);
    }
    if (rx->run[1] == TRUN && rx->state != WEFAX_DONE) {
        rx->state = WEFAX_DONE;
        if (rx->cbs.on_end) rx->cbs.on_end(rx->user);
    }
}

static void proc8k(wefax_rx_t *rx, float zr, float zi)
{
    /* FM discriminator */
    float re = zr * rx->pr + zi * rx->pi_, im = zi * rx->pr - zr * rx->pi_;
    rx->pr = zr; rx->pi_ = zi;
    float p = zr * zr + zi * zi;
    rx->pmean += (p - rx->pmean) * 0.001f;
    float f;
    if (p < rx->pmean * 0.05f) f = rx->fhold;
    else { f = atan2f(im, re) * (FS8 / TWO_PI); rx->fhold = f; }
    /* tones (on the frequency minus last block's mean) */
    float x = f - rx->dc;
    for (int t = 0; t < 3; ++t) {
        float s0 = x + rx->g_c[t] * rx->g_s1[t] - rx->g_s2[t];
        rx->g_s2[t] = rx->g_s1[t]; rx->g_s1[t] = s0;
    }
    rx->t_sum += x; rx->t_sum2 += x * x;
    if (++rx->t_n >= TBLK) { rx->dc += rx->t_sum / rx->t_n; tone_block(rx); }
    /* pixels */
    float g = (f + rx->cfg.deviation_hz) / (2.0f * rx->cfg.deviation_hz);
    if (g < 0) g = 0;
    if (g > 1) g = 1;
    int px = (int)(rx->pos * (float)rx->cfg.width / rx->line_len);
    if (px >= rx->cfg.width) px = rx->cfg.width - 1;
    if (px < 0) px = 0;
    rx->acc[px] += g; rx->cnt[px]++;
    rx->pos += 1.0f;
    if (rx->pos >= rx->line_len) { rx->pos -= rx->line_len; line_done(rx); }
}

void wefax_rx_push(wefax_rx_t *rx, const float *x, size_t n)
{
    for (size_t k = 0; k < n; ++k) {
        float re = x[k] * rx->nco_re, im = x[k] * rx->nco_im;
        float nr = rx->nco_re * rx->rot_re - rx->nco_im * rx->rot_im;
        rx->nco_im = rx->nco_re * rx->rot_im + rx->nco_im * rx->rot_re;
        rx->nco_re = nr;
        if (++rx->renorm >= 1024) {
            rx->renorm = 0;
            float m = sqrtf(rx->nco_re * rx->nco_re + rx->nco_im * rx->nco_im);
            rx->nco_re /= m; rx->nco_im /= m;
        }
        rx->xr[rx->xpos] = rx->xr[rx->xpos + WEFAX_FIR] = re;
        rx->xi[rx->xpos] = rx->xi[rx->xpos + WEFAX_FIR] = im;
        rx->xpos = (rx->xpos + 1) % WEFAX_FIR;
        if ((rx->odd ^= 1)) continue;
        const float *pr = rx->xr + rx->xpos, *pi = rx->xi + rx->xpos;
        float yr = 0, yi = 0;
        for (int j = 0; j < WEFAX_FIR; ++j) { yr += rx->h[j] * pr[j]; yi += rx->h[j] * pi[j]; }
        proc8k(rx, yr, yi);
    }
}

void wefax_rx_get_status(const wefax_rx_t *rx, wefax_rx_status_t *st)
{
    st->state = rx->state;
    st->lines = rx->lines;
    st->charts = rx->charts; st->phasings = rx->phasings;
    st->tone_hz = rx->tone_hz;
    st->level = rx->level;
}

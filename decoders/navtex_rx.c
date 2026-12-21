/* navtex_rx.c — see navtex_rx.h. */
#include "navtex_rx.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f
#define FS2    2000                          /* detector rate */

/* CCIR 476 codes (hex as in the table: 1 = B) */
#define C_ALPHA 0x0F                         /* phasing signal 1 (DX positions) */
#define C_BETA  0x33
#define C_RQ    0x66                         /* phasing signal 2 (RX positions) */
#define C_FIGS  0x36
#define C_LTRS  0x5A
#define C_SP    0x5C
#define C_BLK   0x6A
#define C_LF    0x6C
#define C_CR    0x78

static const char k_ltrs[128] = {
    [0x17] = 'J', [0x1B] = 'F', [0x1D] = 'C', [0x1E] = 'K', [0x27] = 'W', [0x2B] = 'Y', [0x2D] = 'P',
    [0x2E] = 'Q', [0x35] = 'G', [0x39] = 'M', [0x3A] = 'X', [0x3C] = 'V', [0x47] = 'A', [0x4B] = 'S',
    [0x4D] = 'I', [0x4E] = 'U', [0x53] = 'D', [0x55] = 'R', [0x56] = 'E', [0x59] = 'N', [0x63] = 'Z',
    [0x65] = 'L', [0x69] = 'H', [0x71] = 'O', [0x72] = 'B', [0x74] = 'T',
};
/* figures; BEL (J) and ENQ / WRU (D) are not printed, the pound sign (H) prints '#' */
static const char k_figs[128] = {
    [0x1B] = '!', [0x1D] = ':', [0x1E] = '(', [0x27] = '2', [0x2B] = '6', [0x2D] = '0',
    [0x2E] = '1', [0x35] = '&', [0x39] = '.', [0x3A] = '/', [0x3C] = '=', [0x47] = '-', [0x4B] = '\'',
    [0x4D] = '8', [0x4E] = '7', [0x55] = '4', [0x56] = '3', [0x59] = ',', [0x63] = '+',
    [0x65] = ')', [0x69] = '#', [0x71] = '9', [0x72] = '?', [0x74] = '5',
};

static int popc7(unsigned w) { w &= 0x7f; int n = 0; while (w) { n += (int)(w & 1u); w >>= 1; } return n; }
static unsigned rev7(unsigned w)
{
    unsigned r = 0;
    for (int i = 0; i < 7; ++i) if (w & (1u << i)) r |= 1u << (6 - i);
    return r;
}

void navtex_rx_default_cfg(navtex_rx_cfg_t *c)
{
    c->sample_rate = 16000;
    c->center_hz   = 1000.0f;
    c->shift_hz    = 170.0f;
    c->afc_hz      = 150.0f;
}

static void set_nco(navtex_rx_t *rx)
{
    float w = TWO_PI * (rx->cfg.center_hz + rx->afc) / (float)rx->cfg.sample_rate;
    rx->rot_re = cosf(w); rx->rot_im = -sinf(w);
}

static void afc_clear(navtex_rx_t *rx)
{
    for (int b = 0; b < NAVTEX_NBINS; ++b) {
        rx->b_pr[b] = 1; rx->b_pi[b] = 0;
        rx->b_acc_re[b] = rx->b_acc_im[b] = 0; rx->b_pow[b] = 0;
    }
    rx->b_n = 0;
}

static void chars_reset(navtex_rx_t *rx)
{
    rx->nch = 0;
    memset(rx->ch, 0, sizeof rx->ch);
    memset(rx->conf, 0, sizeof rx->conf);
    rx->dxv[0] = rx->dxv[1] = 0;
    rx->figs = false;
    rx->qn = 0; rx->err_run = 0;
}

void navtex_rx_reset(navtex_rx_t *rx)
{
    memset(rx->xr, 0, sizeof rx->xr); memset(rx->xi, 0, sizeof rx->xi);
    rx->xpos = 0; rx->phase_in = 0;
    rx->nco_re = 1; rx->nco_im = 0; rx->renorm = 0;
    for (int i = 0; i < 2; ++i) { rx->t_re[i] = 1; rx->t_im[i] = 0; rx->s_re[i] = rx->s_im[i] = 0; }
    memset(rx->bx_re, 0, sizeof rx->bx_re); memset(rx->bx_im, 0, sizeof rx->bx_im);
    rx->bx_pos = 0; rx->n2k = 0;
    memset(rx->eye, 0, sizeof rx->eye);
    rx->next_bit = NAVTEX_BIT;
    rx->nbits = 0; rx->sr = 0;
    memset(rx->soft, 0, sizeof rx->soft);
    memset(rx->score, 0, sizeof rx->score);
    memset(rx->fast, 0, sizeof rx->fast);
    rx->locked = false; rx->fpol = 0; rx->foff = 0;
    chars_reset(rx);
    rx->order = 0;
    rx->phasing = false; rx->text_since_phasing = false; rx->last_phasing = 0;
    rx->afc = 0;
    set_nco(rx);
    afc_clear(rx);
    rx->chars = rx->errors = 0;
}

void navtex_rx_init(navtex_rx_t *rx, const navtex_rx_cfg_t *cfg, navtex_rx_cb cb, void *user)
{
    memset(rx, 0, sizeof *rx);
    rx->cfg = *cfg;
    if (rx->cfg.sample_rate < FS2 || rx->cfg.sample_rate % FS2) rx->cfg.sample_rate = 16000;
    if (rx->cfg.afc_hz < 0) rx->cfg.afc_hz = 0;
    if (rx->cfg.afc_hz > 200) rx->cfg.afc_hz = 200;
    rx->cb = cb; rx->user = user;
    rx->dec = rx->cfg.sample_rate / FS2;
    /* low-pass: Hamming-windowed sinc, cut-off 350 Hz, unity DC gain */
    const float fc = 350.0f / (float)rx->cfg.sample_rate;
    float sum = 0;
    for (int k = 0; k < NAVTEX_FIR; ++k) {
        float m = (float)k - 0.5f * (NAVTEX_FIR - 1);
        float s = m == 0 ? 2 * fc : sinf(TWO_PI * fc * m) / (3.14159265f * m);
        float w = 0.54f - 0.46f * cosf(TWO_PI * (float)k / (NAVTEX_FIR - 1));
        rx->h[k] = s * w; sum += rx->h[k];
    }
    for (int k = 0; k < NAVTEX_FIR; ++k) rx->h[k] /= sum;
    /* tone detectors: hi tone (0) at +shift/2, lo tone (1) at -shift/2 */
    const float wt = TWO_PI * 0.5f * rx->cfg.shift_hz / FS2;
    rx->t_rr[0] = cosf(wt); rx->t_ri[0] = -sinf(wt);
    rx->t_rr[1] = cosf(wt); rx->t_ri[1] =  sinf(wt);
    /* AFC bins at -295 + 10 b Hz (so that +-85 Hz around a multiple of 10 lands on bins) */
    for (int b = 0; b < NAVTEX_NBINS; ++b) {
        float w = TWO_PI * (-295.0f + 10.0f * (float)b) / FS2;
        rx->b_rr[b] = cosf(w); rx->b_ri[b] = -sinf(w);
    }
    navtex_rx_reset(rx);
}

/* ---- characters ---- */

static void out(navtex_rx_t *rx, const char *s) { if (rx->cb) rx->cb(s, rx->user); }

static void flush(navtex_rx_t *rx)
{
    for (int i = 0; i < rx->qn; ++i) { char s[2] = { rx->q[i], 0 }; out(rx, s); }
    rx->qn = 0;
}

static void hold(navtex_rx_t *rx, char c)
{
    if (rx->qn == (int)sizeof rx->q) {
        char s[2] = { rx->q[0], 0 };
        out(rx, s);
        memmove(rx->q, rx->q + 1, sizeof rx->q - 1);
        rx->qn--;
    }
    rx->q[rx->qn++] = c;
    rx->chars++;
    if (c == '*') rx->errors++;
    rx->text_since_phasing = true;
}

/* signal lost: forget the held characters and the framing */
static void unlock(navtex_rx_t *rx)
{
    rx->locked = false;
    rx->qn = 0;
    for (int p = 0; p < 2; ++p) for (int o = 0; o < 7; ++o) { rx->score[p][o] *= 0.5f; rx->fast[p][o] = 0; }
    if (rx->text_since_phasing) { out(rx, "\n"); rx->text_since_phasing = false; }
}

static void emit(navtex_rx_t *rx, int code)
{
    char c;
    if (code < 0) {
        if (++rx->err_run >= 2) { unlock(rx); return; }
        hold(rx, '*');
        return;
    }
    rx->err_run = 0;
    switch (code) {
    case C_ALPHA: case C_RQ: case C_BETA: case C_BLK: case C_CR: return;
    case C_LTRS: rx->figs = false; return;
    case C_FIGS: rx->figs = true; return;
    case C_SP: c = ' '; break;
    case C_LF: c = '\n'; break;
    default: c = rx->figs ? k_figs[code & 0x7f] : k_ltrs[code & 0x7f]; break;
    }
    if (c) hold(rx, c);
}

/* raw: the 7 bits as received, first bit in bit 6 */
static void on_char(navtex_rx_t *rx, unsigned raw, float conf)
{
    const uint32_t i = rx->nch++;
    rx->ch[i & 7] = (uint8_t)raw; rx->conf[i & 7] = conf;
    rx->dxv[0] *= 0.97f; rx->dxv[1] *= 0.97f;
    if (i >= 1) {                                    /* phasing: alpha and RQ alternate */
        for (int lsb = 0; lsb < 2; ++lsb) {
            unsigned a = lsb ? rev7(raw) : raw, b = lsb ? rev7(rx->ch[(i - 1) & 7]) : rx->ch[(i - 1) & 7];
            if (!((a == C_ALPHA && b == C_RQ) || (a == C_RQ && b == C_ALPHA))) continue;
            rx->order += lsb ? 1 : -1;
            if (rx->order > 8) rx->order = 8;
            if (rx->order < -8) rx->order = -8;
            rx->dxv[(a == C_ALPHA ? i : i - 1) & 1] += 1.0f;
            flush(rx);
            if (!rx->phasing && rx->text_since_phasing) out(rx, "\n");
            rx->phasing = true; rx->text_since_phasing = false; rx->last_phasing = i;
        }
    }
    if (rx->phasing && i - rx->last_phasing > 12) rx->phasing = false;
    const bool lsb = rx->order >= 0;
    if (i >= 5 && raw == rx->ch[(i - 5) & 7] && popc7(raw) == 4) {
        unsigned c = lsb ? rev7(raw) : raw;
        if (c != C_ALPHA && c != C_RQ) rx->dxv[(i - 5) & 1] += 1.0f;
    }
    if (i < 5) return;
    const int dx = rx->dxv[0] >= rx->dxv[1] ? 0 : 1;
    if ((int)((i - 5) & 1) != dx) return;
    const float dmax = rx->dxv[dx], dmin = rx->dxv[dx ^ 1];
    if (dmax < 1.5f || dmax < 2.0f * dmin) return;   /* DX positions not known yet */
    unsigned a = rx->ch[(i - 5) & 7], b = raw;
    float ca = rx->conf[(i - 5) & 7], cb = conf;
    if (lsb) { a = rev7(a); b = rev7(b); }
    const bool va = popc7(a) == 4, vb = popc7(b) == 4;
    int code;
    if (va && vb) code = (int)(a == b || ca >= cb ? a : b);
    else if (va) code = (int)a;
    else if (vb) code = (int)b;
    else code = -1;
    emit(rx, code);
}

/* ---- bits ---- */

static void on_bit(navtex_rx_t *rx, float d)
{
    rx->sr = (uint8_t)(((rx->sr << 1) | (d > 0 ? 1u : 0u)) & 0x7fu);
    rx->soft[rx->nbits % 7] = fabsf(d);
    rx->nbits++;
    const int k = (int)(rx->nbits % 7);
    const int pc = popc7(rx->sr);
    rx->score[0][k] += ((pc == 4 ? 1.0f : 0.0f) - rx->score[0][k]) * (1.0f / 16.0f);
    rx->score[1][k] += ((pc == 3 ? 1.0f : 0.0f) - rx->score[1][k]) * (1.0f / 16.0f);
    rx->fast[0][k] += ((pc == 4 ? 1.0f : 0.0f) - rx->fast[0][k]) * 0.25f;
    rx->fast[1][k] += ((pc == 3 ? 1.0f : 0.0f) - rx->fast[1][k]) * 0.25f;
    int bp = 0, bo = 0;
    for (int p = 0; p < 2; ++p)
        for (int o = 0; o < 7; ++o)
            if (rx->score[p][o] > rx->score[bp][bo]) { bp = p; bo = o; }
    const float best = rx->score[bp][bo];
    if (!rx->locked) {
        if (best >= 0.65f) {
            rx->locked = true; rx->fpol = bp; rx->foff = bo; chars_reset(rx);
            rx->fast[bp][bo] = 1.0f;
        }
    } else if ((bp != rx->fpol || bo != rx->foff) && best > rx->score[rx->fpol][rx->foff] + 0.15f) {
        rx->fpol = bp; rx->foff = bo; chars_reset(rx);       /* clearly better framing */
    } else if (rx->score[rx->fpol][rx->foff] < 0.45f || rx->fast[rx->fpol][rx->foff] < 0.3f) {
        unlock(rx);
    }
    if (rx->locked && k == rx->foff) {
        float c = rx->soft[0];
        for (int j = 1; j < 7; ++j) if (rx->soft[j] < c) c = rx->soft[j];
        on_char(rx, rx->fpol ? (~rx->sr & 0x7fu) : rx->sr, c);
    }
}

/* ---- 2 kHz complex samples ---- */

static void afc_block(navtex_rx_t *rx)
{
    for (int b = 0; b < NAVTEX_NBINS; ++b) {
        float p = rx->b_acc_re[b] * rx->b_acc_re[b] + rx->b_acc_im[b] * rx->b_acc_im[b];
        rx->b_pow[b] += (p - rx->b_pow[b]) * 0.05f;
        rx->b_acc_re[b] = rx->b_acc_im[b] = 0;
        float m = sqrtf(rx->b_pr[b] * rx->b_pr[b] + rx->b_pi[b] * rx->b_pi[b]);
        if (m > 0) { rx->b_pr[b] /= m; rx->b_pi[b] /= m; }
    }
    if (++rx->b_n < 15 || rx->cfg.afc_hz <= 0) return;      /* 1.5 s of spectrum first */
    const float half = 0.5f * rx->cfg.shift_hz;
    float mean = 0;
    for (int b = 0; b < NAVTEX_NBINS; ++b) mean += rx->b_pow[b];
    mean /= NAVTEX_NBINS;
    int bo = 0; float bs = -1, s0 = 0;
    for (int o = -20; o <= 20; ++o) {                /* centre offset o * 10 Hz; bin b is at -295 + 10 b Hz */
        int lo = (int)lroundf((10.0f * (float)o - half + 295.0f) / 10.0f);
        int hi = (int)lroundf((10.0f * (float)o + half + 295.0f) / 10.0f);
        if (lo < 0 || hi >= NAVTEX_NBINS) continue;
        float s = rx->b_pow[lo] + rx->b_pow[hi];
        if (o == 0) s0 = s;
        float f = rx->afc + 10.0f * (float)o;
        if (fabsf(f) > rx->cfg.afc_hz) continue;
        if (s > bs) { bs = s; bo = o; }
    }
    if (bo == 0 || bs < 6.0f * mean || bs < 1.3f * s0) return;
    rx->afc += 10.0f * (float)bo;
    set_nco(rx);
    afc_clear(rx);
}

static void proc2k(navtex_rx_t *rx, float zr, float zi)
{
    /* AFC spectrum */
    for (int b = 0; b < NAVTEX_NBINS; ++b) {
        float pr = rx->b_pr[b], pi = rx->b_pi[b];
        rx->b_acc_re[b] += zr * pr - zi * pi;
        rx->b_acc_im[b] += zr * pi + zi * pr;
        rx->b_pr[b] = pr * rx->b_rr[b] - pi * rx->b_ri[b];
        rx->b_pi[b] = pr * rx->b_ri[b] + pi * rx->b_rr[b];
    }
    if ((rx->n2k % 200u) == 199u) afc_block(rx);
    /* tone detectors */
    float mag[2];
    for (int i = 0; i < 2; ++i) {
        float tr = rx->t_re[i], ti = rx->t_im[i];
        float yr = zr * tr - zi * ti, yi = zr * ti + zi * tr;
        rx->t_re[i] = tr * rx->t_rr[i] - ti * rx->t_ri[i];
        rx->t_im[i] = tr * rx->t_ri[i] + ti * rx->t_rr[i];
        rx->s_re[i] += yr - rx->bx_re[i][rx->bx_pos];
        rx->s_im[i] += yi - rx->bx_im[i][rx->bx_pos];
        rx->bx_re[i][rx->bx_pos] = yr; rx->bx_im[i][rx->bx_pos] = yi;
        mag[i] = sqrtf(rx->s_re[i] * rx->s_re[i] + rx->s_im[i] * rx->s_im[i]);
    }
    rx->bx_pos = (rx->bx_pos + 1) % NAVTEX_BIT;
    if ((rx->n2k & 1023u) == 1023u) {                /* renormalise rotators, re-sum the boxcars */
        for (int i = 0; i < 2; ++i) {
            float m = sqrtf(rx->t_re[i] * rx->t_re[i] + rx->t_im[i] * rx->t_im[i]);
            rx->t_re[i] /= m; rx->t_im[i] /= m;
            rx->s_re[i] = rx->s_im[i] = 0;
            for (int j = 0; j < NAVTEX_BIT; ++j) { rx->s_re[i] += rx->bx_re[i][j]; rx->s_im[i] += rx->bx_im[i][j]; }
        }
    }
    const float d = (mag[0] - mag[1]) / (mag[0] + mag[1] + 1e-20f);
    const int ph = (int)(rx->n2k % NAVTEX_BIT);
    rx->eye[ph] += (fabsf(d) - rx->eye[ph]) * (1.0f / 32.0f);
    if (--rx->next_bit <= 0) {
        on_bit(rx, d);
        int kb = 0;
        for (int k = 1; k < NAVTEX_BIT; ++k) if (rx->eye[k] > rx->eye[kb]) kb = k;
        int diff = kb - ph;
        if (diff >= NAVTEX_BIT / 2) diff -= NAVTEX_BIT;
        if (diff < -NAVTEX_BIT / 2) diff += NAVTEX_BIT;
        if (diff > 2) diff = 2;
        if (diff < -2) diff = -2;
        rx->next_bit = NAVTEX_BIT + diff;
    }
    rx->n2k++;
}

void navtex_rx_push(navtex_rx_t *rx, const float *x, size_t n)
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
        rx->xr[rx->xpos] = rx->xr[rx->xpos + NAVTEX_FIR] = re;
        rx->xi[rx->xpos] = rx->xi[rx->xpos + NAVTEX_FIR] = im;
        rx->xpos = (rx->xpos + 1) % NAVTEX_FIR;
        if (++rx->phase_in < rx->dec) continue;
        rx->phase_in = 0;
        const float *pr = rx->xr + rx->xpos, *pi = rx->xi + rx->xpos;
        float yr = 0, yi = 0;
        for (int j = 0; j < NAVTEX_FIR; ++j) { yr += rx->h[j] * pr[j]; yi += rx->h[j] * pi[j]; }
        proc2k(rx, yr, yi);
    }
}

void navtex_rx_get_status(const navtex_rx_t *rx, navtex_rx_status_t *st)
{
    float best = 0;
    for (int p = 0; p < 2; ++p) for (int o = 0; o < 7; ++o) if (rx->score[p][o] > best) best = rx->score[p][o];
    st->afc_hz = rx->afc;
    st->sync_q = rx->locked ? rx->score[rx->fpol][rx->foff] : best;
    st->locked = rx->locked;
    st->inverted = rx->fpol != 0;
    st->bit_lsb_first = rx->order >= 0;
    st->phasing = rx->phasing;
    st->chars = rx->chars; st->errors = rx->errors;
}

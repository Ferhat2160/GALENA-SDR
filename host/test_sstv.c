/* test_sstv.c — host test for decoders/sstv_rx.c.
 *
 * An independent SSTV encoder (VIS + Robot 36/72, Martin M1/M2, Scottie
 * S1/S2/DX, PD 50..290; timings written out here from the Dayton paper, not
 * taken from the decoder's table) renders a test picture (colour bars, RGB
 * gradients, grey ramp) to 16 kHz audio; the decoder's lines are compared with
 * the picture (box-filtered to 320 px for the wide PD modes).
 *
 * Metric: MAE = mean absolute error over every R, G and B value of every pixel
 * (0..255 scale); "bad" = fraction of pixels with any channel off by > 40.
 * The colour-bar edges are blurred by the decoder's ~1 kHz video bandwidth, so
 * even a noiseless decode is not 0.
 *
 * Cases: every mode clean (30 dB SNR in 3 kHz); SNR sweep; +-100 Hz
 * mistuning; +-200 ppm sender clock (slant); NFM through dsp/rx_chain.c
 * (160 kHz FM IQ, 750 us de-emphasis, 3 kHz low-pass); start without VIS on
 * sync pulses (forced mode and auto); noise only (no false images);
 * transmission cut short (abort); two images back to back; random push sizes.
 * Decoded pictures go to host/sstv_*.ppm (git-ignored).
 *
 *   ./test_sstv            all cases
 *   ./test_sstv quick      short set (ASan/UBSan build)
 *   ./test_sstv dump F     write 40 s of PD 120 audio (VIS + image, 20 dB) as
 *                          float32 to F for the Cortex-M7 instruction count
 */
#include "sstv_rx.h"
#include "rx_chain.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define FSA 16000

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL: "); } else printf("  ok:   "); \
                           printf(__VA_ARGS__); printf("\n"); } while (0)

/* ------------------------------------------------------------- utilities */

static uint64_t rng_s = 0x9E3779B97F4A7C15ull;
static void rng_seed(uint64_t s) { rng_s = s ? s : 1; }
static double urand(void)
{
    rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17;
    return ((rng_s >> 11) + 0.5) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

/* ---------------------------------------------------------------- encoder */

typedef struct { float *x; size_t n, cap; double t, ph, foff, clk; } enc_t;

static void tone(enc_t *e, double f, double ms)
{
    double end = e->t + ms * (FSA / 1000.0) * e->clk;
    double w = 2 * M_PI * (f / e->clk + e->foff) / FSA;
    while ((double)e->n < end) {
        if (e->n == e->cap) { e->cap = e->cap ? 2 * e->cap : 1 << 20; e->x = realloc(e->x, e->cap * sizeof(float)); }
        e->ph += w;
        if (e->ph > 2 * M_PI) e->ph -= 2 * M_PI;
        e->x[e->n++] = (float)(0.5 * sin(e->ph));
    }
    e->t = end;
}
static void silence(enc_t *e, double ms)
{
    double end = e->t + ms * (FSA / 1000.0);
    while ((double)e->n < end) {
        if (e->n == e->cap) { e->cap = e->cap ? 2 * e->cap : 1 << 20; e->x = realloc(e->x, e->cap * sizeof(float)); }
        e->x[e->n++] = 0;
    }
    e->t = end;
}
static double lum(double v) { return 1500 + 800 * v / 255.0; }

typedef struct {
    const char *name; sstv_mode_t id; int vis; char fam; int w, h; double px;   /* fam: M S r R P */
} tmode_t;
static const tmode_t TM[] = {
    { "R36",   SSTV_R36,   8,  'r', 320, 240, 0 },
    { "R72",   SSTV_R72,   12, 'R', 320, 240, 0 },
    { "M1",    SSTV_M1,    44, 'M', 320, 256, 0.4576 },
    { "M2",    SSTV_M2,    40, 'M', 320, 256, 0.2288 },
    { "S1",    SSTV_S1,    60, 'S', 320, 256, 0.432 },
    { "S2",    SSTV_S2,    56, 'S', 320, 256, 0.2752 },
    { "SDX",   SSTV_SDX,   76, 'S', 320, 256, 1.08 },
    { "PD50",  SSTV_PD50,  93, 'P', 320, 256, 0.286 },
    { "PD90",  SSTV_PD90,  99, 'P', 320, 256, 0.532 },
    { "PD120", SSTV_PD120, 95, 'P', 640, 496, 0.19 },
    { "PD160", SSTV_PD160, 98, 'P', 512, 400, 0.382 },
    { "PD180", SSTV_PD180, 96, 'P', 640, 496, 0.286 },
    { "PD240", SSTV_PD240, 97, 'P', 640, 496, 0.382 },
    { "PD290", SSTV_PD290, 94, 'P', 800, 616, 0.286 },
};
#define NTM ((int)(sizeof TM / sizeof TM[0]))
static const tmode_t *tm(sstv_mode_t id) { for (int i = 0; i < NTM; ++i) if (TM[i].id == id) return &TM[i]; return NULL; }

static void pic(int x, int y, int W, int H, double rgb[3])
{
    static const double bars[8][3] = { { 255, 255, 255 }, { 255, 255, 0 }, { 0, 255, 255 }, { 0, 255, 0 },
                                       { 255, 0, 255 }, { 255, 0, 0 }, { 0, 0, 255 }, { 0, 0, 0 } };
    int band = y * 3 / H;
    if (band == 0) { memcpy(rgb, bars[x * 8 / W], sizeof bars[0]); return; }
    if (band == 1) {
        double r = 255.0 * x / (W - 1), g = 255.0 * (y - H / 3) / (H / 3);
        rgb[0] = r; rgb[1] = g > 255 ? 255 : g; rgb[2] = 255 - r; return;
    }
    rgb[0] = rgb[1] = rgb[2] = 255.0 * x / (W - 1);
}
static void ycc(const double c[3], double *Y, double *Cr, double *Cb)
{
    *Y = 16 + (65.738 * c[0] + 129.057 * c[1] + 25.064 * c[2]) / 256;
    *Cr = 128 + (112.439 * c[0] - 94.154 * c[1] - 18.285 * c[2]) / 256;
    *Cb = 128 + (-37.945 * c[0] - 74.494 * c[1] + 112.439 * c[2]) / 256;
}

static void enc_vis(enc_t *e, int code)
{
    tone(e, 1900, 300); tone(e, 1200, 10); tone(e, 1900, 300); tone(e, 1200, 30);
    int ones = 0;
    for (int b = 0; b < 7; ++b) { int bit = (code >> b) & 1; ones += bit; tone(e, bit ? 1100 : 1300, 30); }
    tone(e, (ones & 1) ? 1100 : 1300, 30);
    tone(e, 1200, 30);
}

/* channel scan: comp 0..2 = R,G,B ; 3,4,5 = Y,Cr,Cb ; lines y (and y2 for chroma average) */
static void scan(enc_t *e, const tmode_t *m, int comp, int y, int y2, double ms)
{
    double px = ms / m->w;
    for (int x = 0; x < m->w; ++x) {
        double c[3], v;
        if (comp < 3) { pic(x, y, m->w, m->h, c); v = c[comp]; }
        else {
            double Y, Cr, Cb, Y2, Cr2, Cb2, c2[3];
            pic(x, y, m->w, m->h, c); ycc(c, &Y, &Cr, &Cb);
            pic(x, y2, m->w, m->h, c2); ycc(c2, &Y2, &Cr2, &Cb2);
            v = comp == 3 ? Y : comp == 4 ? 0.5 * (Cr + Cr2) : 0.5 * (Cb + Cb2);
        }
        tone(e, lum(v), px);
    }
}

static void enc_image(enc_t *e, const tmode_t *m, int lines, bool vis)
{
    if (vis) enc_vis(e, m->vis);
    double D = m->px * m->w;
    switch (m->fam) {
    case 'M':
        for (int y = 0; y < lines; ++y) {
            tone(e, 1200, 4.862); tone(e, 1500, 0.572);
            scan(e, m, 1, y, y, D); tone(e, 1500, 0.572);
            scan(e, m, 2, y, y, D); tone(e, 1500, 0.572);
            scan(e, m, 0, y, y, D); tone(e, 1500, 0.572);
        }
        break;
    case 'S':
        tone(e, 1200, 9);
        for (int y = 0; y < lines; ++y) {
            tone(e, 1500, 1.5); scan(e, m, 1, y, y, D);
            tone(e, 1500, 1.5); scan(e, m, 2, y, y, D);
            tone(e, 1200, 9); tone(e, 1500, 1.5); scan(e, m, 0, y, y, D);
        }
        break;
    case 'r':
        for (int y = 0; y < lines; ++y) {
            tone(e, 1200, 9); tone(e, 1500, 3); scan(e, m, 3, y, y, 88);
            bool odd = y & 1;
            tone(e, odd ? 2300 : 1500, 4.5); tone(e, 1900, 1.5);
            if (!odd) scan(e, m, 4, y, y + 1 < m->h ? y + 1 : y, 44);
            else scan(e, m, 5, y - 1, y, 44);
        }
        break;
    case 'R':
        for (int y = 0; y < lines; ++y) {
            tone(e, 1200, 9); tone(e, 1500, 3); scan(e, m, 3, y, y, 138);
            tone(e, 1500, 4.5); tone(e, 1900, 1.5); scan(e, m, 4, y, y, 69);
            tone(e, 2300, 4.5); tone(e, 1900, 1.5); scan(e, m, 5, y, y, 69);
        }
        break;
    case 'P':
        for (int y = 0; y + 1 < lines + 1 && y < m->h; y += 2) {
            tone(e, 1200, 20); tone(e, 1500, 2.08);
            scan(e, m, 3, y, y, D); scan(e, m, 4, y, y + 1, D);
            scan(e, m, 5, y, y + 1, D); scan(e, m, 3, y + 1, y + 1, D);
        }
        break;
    }
}

/* expected picture at the decoder's 320-px resolution */
static void expect(const tmode_t *m, int xo, int y, int ow, double out[3])
{
    double a = (double)xo * m->w / ow, b = (double)(xo + 1) * m->w / ow, s[3] = { 0, 0, 0 };
    for (int x = (int)a; x < m->w && x < b; ++x) {
        double lo = x > a ? x : a, hi = x + 1 < b ? x + 1 : b, c[3];
        pic(x, y, m->w, m->h, c);
        for (int i = 0; i < 3; ++i) s[i] += c[i] * (hi - lo);
    }
    for (int i = 0; i < 3; ++i) out[i] = s[i] / (b - a);
}

/* -------------------------------------------------------------- capture */

#define MAXH 616
typedef struct {
    int started, ended, complete, lines, order_err, w, h, vis;
    sstv_mode_t mode; float foff;
    int nimg; sstv_mode_t modes[4];
    int last, first;
    uint8_t img[MAXH][SSTV_MAX_WIDTH * 3];
    uint8_t got[MAXH];
} cap_t;

static void cb_start(const sstv_image_info_t *in, void *u)
{
    cap_t *c = u;
    c->started++; c->mode = in->mode; c->w = in->width; c->h = in->height; c->vis = in->vis;
    c->foff = in->foff_hz; c->last = -1; c->lines = 0;
    if (c->nimg < 4) c->modes[c->nimg] = in->mode;
    c->nimg++;
    memset(c->got, 0, sizeof c->got);
}
static void cb_line(int line, int w, const uint8_t *rgb, void *u)
{
    cap_t *c = u;
    if (line != c->last + 1 && !(c->last < 0 && line > 0)) c->order_err++;   /* sync start may skip lines */
    if (c->last < 0) c->first = line;
    c->last = line;
    if (line >= 0 && line < MAXH && w <= SSTV_MAX_WIDTH) { memcpy(c->img[line], rgb, (size_t)w * 3); c->got[line] = 1; }
    c->lines++;
}
static void cb_end(bool complete, int lines, void *u)
{
    cap_t *c = u;
    c->ended++; c->complete += complete;
}

static void write_ppm(const char *name, const cap_t *c)
{
    char fn[128];
    snprintf(fn, sizeof fn, "sstv_%s.ppm", name);
    FILE *f = fopen(fn, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", c->w, c->h);
    for (int y = 0; y < c->h; ++y) fwrite(c->img[y], 1, (size_t)c->w * 3, f);
    fclose(f);
}

typedef struct { double mae, bad; } q_t;
static q_t quality(const tmode_t *m, const cap_t *c, int nlines)
{
    double s = 0; long n = 0, bad = 0;
    for (int y = c->first; y < nlines && y < c->h; ++y) {
        if (!c->got[y]) { s += 128.0 * 3 * c->w; n += 3 * c->w; bad += c->w; continue; }
        for (int x = 0; x < c->w; ++x) {
            double e[3]; expect(m, x, y, c->w, e);
            int worst = 0;
            for (int i = 0; i < 3; ++i) {
                double d = fabs(c->img[y][3 * x + i] - e[i]);
                s += d; n++;
                if (d > worst) worst = (int)d;
            }
            if (worst > 40) bad++;
        }
    }
    q_t q = { n ? s / n : 999, n ? (double)bad * 3 / n : 1 };
    return q;
}

/* ------------------------------------------------------------- channels */

static float *add_noise(const float *x, size_t n, double snr_db)
{
    float *y = malloc(n * sizeof(float));
    double sig = 0.125;                                       /* 0.5 amplitude sine */
    double sd = snr_db > 90 ? 0 : sqrt(sig / pow(10, snr_db / 10) * (8000.0 / 3000.0));
    for (size_t i = 0; i < n; ++i) y[i] = (float)(x[i] + sd * gauss());
    return y;
}

static void push_random(sstv_rx_t *rx, const float *x, size_t n, bool randsz)
{
    for (size_t k = 0; k < n;) {
        size_t c = randsz ? 1 + (size_t)(urand() * 1024) : 1024;
        if (c > n - k) c = n - k;
        sstv_rx_push(rx, x + k, c);
        k += c;
    }
}

/* audio -> FM at 160 kHz IQ (3 kHz deviation for the 0.5 tone, carrier -20 dBFS at +20 kHz),
 * noise for the given CNR in 12 kHz -> rx_chain NFM -> 16 kHz audio -> decoder */
static void run_nfm(sstv_rx_t *rx, const float *x, size_t n, double cnr_db)
{
    static rx_t ch;
    rx_init(&ch);
    rx_set_shift(&ch, 20000);
    rx_set_mode(&ch, RX_MODE_NFM, 300, 6000);
    const double amp = 0.1, dev = 6000.0, sh = 20000.0;
    double sd = sqrt(amp * amp / pow(10, cnr_db / 10) * (160000.0 / 12000.0) / 2);
    static int16_t lr[2 * 1600];
    static float out[256];
    double ph = 0, phc = 0;
    for (size_t k = 0; k + 1 < n; k += 160) {
        size_t nb = n - 1 - k < 160 ? n - 1 - k : 160;
        for (size_t j = 0; j < nb * 10; ++j) {
            size_t i = k + j / 10; double fr = (j % 10) / 10.0;
            double a = x[i] * (1 - fr) + x[i + 1] * fr;
            ph += 2 * M_PI * dev * a / 160000.0;
            phc += 2 * M_PI * sh / 160000.0;
            double I = amp * cos(ph + phc) + sd * gauss(), Q = amp * sin(ph + phc) + sd * gauss();
            lr[2 * j] = (int16_t)lrint(Q * 32767); lr[2 * j + 1] = (int16_t)lrint(I * 32767);
        }
        if (phc > 1e6) phc = fmod(phc, 2 * M_PI);
        size_t got = rx_process(&ch, lr, nb * 10, out, 256);
        sstv_rx_push(rx, out, got);
    }
}

/* ------------------------------------------------------------------ cases */

typedef struct {
    double snr, foff, ppm, nfm_cnr;    /* nfm_cnr > 0: through rx_chain NFM */
    bool novis, randsz, noslant;
    sstv_mode_t force; bool nosync;
    int lines;                         /* transmitted lines (0 = all) */
    double tail_ms;                    /* silence after the image (default 2000) */
} cond_t;

static cap_t cap;

static sstv_rx_t *mk(const cond_t *c)
{
    sstv_rx_cfg_t cfg; sstv_rx_default_cfg(&cfg);
    cfg.force_mode = c->force;
    if (c->nosync) cfg.sync_start = false;
    if (c->noslant) cfg.slant_correct = false;
    sstv_rx_cbs_t cbs = { cb_start, cb_line, cb_end };
    memset(&cap, 0, sizeof cap);
    return sstv_rx_create(&cfg, &cbs, &cap);
}

static q_t run_case(const tmode_t *m, const cond_t *c, const char *ppm, sstv_rx_status_t *st)
{
    rng_seed(0x5EEDull + 131u * (unsigned)m->id + (uint64_t)(1000 + c->snr * 7 + c->foff * 3 + c->ppm + c->nfm_cnr * 11));
    enc_t e = { 0 };
    e.clk = 1 + c->ppm * 1e-6; e.foff = c->foff;
    silence(&e, 1000);
    int lines = c->lines ? c->lines : (m->fam == 'P' ? m->h : m->h);
    enc_image(&e, m, lines, !c->novis);
    silence(&e, c->tail_ms > 0 ? c->tail_ms : 2000);
    sstv_rx_t *rx = mk(c);
    if (c->nfm_cnr > 0) run_nfm(rx, e.x, e.n, c->nfm_cnr);
    else { float *y = add_noise(e.x, e.n, c->snr); push_random(rx, y, e.n, c->randsz); free(y); }
    sstv_rx_get_status(rx, st);
    sstv_rx_destroy(rx);
    free(e.x);
    if (ppm && cap.started) write_ppm(ppm, &cap);
    return quality(m, &cap, lines);
}

static bool quick;

static void t_clean(void)
{
    printf("every mode, 30 dB SNR (3 kHz), VIS start\n");
    for (int i = 0; i < NTM; ++i) {
        const tmode_t *m = &TM[i];
        if (quick && m->id != SSTV_R36 && m->id != SSTV_M2 && m->id != SSTV_PD50) continue;
        cond_t c = { .snr = 30, .randsz = (i & 1) };
        sstv_rx_status_t st;
        q_t q = run_case(m, &c, m->name, &st);
        CHECK(cap.started == 1 && cap.mode == m->id && cap.vis == m->vis && cap.complete == 1 && cap.lines == m->h
              && cap.order_err == 0 && q.mae < 8.0,
              "%-6s %dx%d: mode %s, lines %d/%d, complete %d, MAE %.2f, bad %.2f%%, sync_q %.2f, noise %.0f Hz",
              m->name, cap.w, cap.h, sstv_mode_name(cap.mode), cap.lines, m->h, cap.complete, q.mae, 100 * q.bad,
              st.sync_q, st.noise_hz);
    }
}

static void t_snr(void)
{
    printf("SNR sweep (dB in 3 kHz)\n");
    static const sstv_mode_t ms[] = { SSTV_R36, SSTV_M1, SSTV_S1, SSTV_PD120, SSTV_PD90 };
    static const double snrs[] = { 20, 15, 12, 10, 8 };
    static const double lim[] = { 6, 8.5, 11, 14, 18 };         /* x1.6 for Robot 36 (fast chroma) */
    for (size_t i = 0; i < sizeof ms / sizeof ms[0]; ++i) {
        const tmode_t *m = tm(ms[i]);
        for (size_t s = 0; s < sizeof snrs / sizeof snrs[0]; ++s) {
            rng_seed(100 + i * 10 + s);
            cond_t c = { .snr = snrs[s] };
            sstv_rx_status_t st;
            char nm[32]; snprintf(nm, sizeof nm, "%s_snr%.0f", m->name, snrs[s]);
            q_t q = run_case(m, &c, nm, &st);
            double l = lim[s] * (m->id == SSTV_R36 ? 1.6 : 1.0);
            CHECK(cap.started == 1 && cap.mode == m->id && cap.lines == m->h && q.mae < l,
                  "%-6s %4.0f dB: VIS %s, lines %d/%d, MAE %5.2f (< %.1f), bad %5.2f%%, sync_q %.2f",
                  m->name, snrs[s], cap.started ? sstv_mode_name(cap.mode) : "-", cap.lines, m->h, q.mae, l,
                  100 * q.bad, st.sync_q);
        }
    }
}

static void t_offset(void)
{
    printf("mistuning (USB), 25 dB\n");
    static const sstv_mode_t ms[] = { SSTV_R36, SSTV_M1, SSTV_PD90, SSTV_S2 };
    static const double offs[] = { 100, -100, 150, -150 };
    for (size_t i = 0; i < sizeof ms / sizeof ms[0]; ++i)
        for (size_t o = 0; o < 4; ++o) {
            if (quick && (i > 0 || o > 1)) continue;
            const tmode_t *m = tm(ms[i]);
            cond_t c = { .snr = 25, .foff = offs[o] };
            sstv_rx_status_t st;
            char nm[32]; snprintf(nm, sizeof nm, "%s_off%+.0f", m->name, offs[o]);
            q_t q = run_case(m, &c, o == 0 ? nm : NULL, &st);
            CHECK(cap.started == 1 && cap.mode == m->id && cap.lines == m->h && fabs(cap.foff - offs[o]) < 10
                  && fabs(st.foff_hz - offs[o]) < 5 && q.mae < 7,
                  "%-6s %+4.0f Hz: VIS offset %+6.1f, final %+6.1f Hz, lines %d, MAE %.2f",
                  m->name, offs[o], cap.foff, st.foff_hz, cap.lines, q.mae);
        }
}

static void t_slant(void)
{
    printf("sender clock error (slant), 25 dB\n");
    static const sstv_mode_t ms[] = { SSTV_M1, SSTV_S1, SSTV_PD120, SSTV_R36 };
    static const double ppms[] = { 200, -200, 1000 };
    for (size_t i = 0; i < sizeof ms / sizeof ms[0]; ++i)
        for (size_t p = 0; p < 3; ++p) {
            if (quick) continue;
            const tmode_t *m = tm(ms[i]);
            cond_t c = { .snr = 25, .ppm = ppms[p] };
            sstv_rx_status_t st;
            char nm[32]; snprintf(nm, sizeof nm, "%s_clk%+.0f", m->name, ppms[p]);
            q_t q = run_case(m, &c, p == 0 ? nm : NULL, &st);
            CHECK(cap.started == 1 && cap.lines == m->h && fabs(st.clock_ppm - ppms[p]) < 30 && q.mae < 7,
                  "%-6s %+5.0f ppm: fit %+7.1f ppm, lines %d, MAE %.2f", m->name, ppms[p], st.clock_ppm, cap.lines, q.mae);
        }
    if (quick) return;
    const tmode_t *m = tm(SSTV_M1);
    cond_t c = { .snr = 25, .ppm = 200, .noslant = true };
    sstv_rx_status_t st;
    q_t q = run_case(m, &c, "M1_clk+200_noslant", &st);
    printf("  info: M1 +200 ppm without slant correction (sync tracking only): MAE %.2f\n", q.mae);
}

static void t_nfm(void)
{
    printf("NFM path (dsp/rx_chain.c: FM 3 kHz dev, 750 us de-emphasis, 3 kHz LPF), CNR in 12 kHz\n");
    static const sstv_mode_t ms[] = { SSTV_PD120, SSTV_PD90, SSTV_R36 };
    static const double cnr[] = { 25, 15, 12 };
    static const double lim[] = { 7, 12, 25 };
    for (size_t i = 0; i < sizeof ms / sizeof ms[0]; ++i)
        for (size_t s = 0; s < 3; ++s) {
            if (quick) continue;
            rng_seed(500 + i * 10 + s);
            const tmode_t *m = tm(ms[i]);
            cond_t c = { .nfm_cnr = cnr[s] };
            sstv_rx_status_t st;
            char nm[32]; snprintf(nm, sizeof nm, "%s_nfm%.0f", m->name, cnr[s]);
            q_t q = run_case(m, &c, nm, &st);
            CHECK(cap.started == 1 && cap.mode == m->id && cap.lines == m->h && q.mae < lim[s],
                  "%-6s CNR %2.0f dB: VIS %s, lines %d/%d, MAE %5.2f (< %.0f), bad %5.2f%%, sync_q %.2f",
                  m->name, cnr[s], cap.started ? sstv_mode_name(cap.mode) : "-", cap.lines, m->h, q.mae, lim[s],
                  100 * q.bad, st.sync_q);
        }
}

static void t_novis(void)
{
    printf("no VIS: start on sync pulses, 25 dB\n");
    struct { sstv_mode_t m; sstv_mode_t force; } cs[] = {
        { SSTV_M1, SSTV_M1 }, { SSTV_PD120, SSTV_PD120 }, { SSTV_S1, SSTV_S1 },
        { SSTV_PD120, SSTV_MODE_AUTO }, { SSTV_S1, SSTV_MODE_AUTO }, { SSTV_R36, SSTV_MODE_AUTO },
        { SSTV_M2, SSTV_MODE_AUTO }, { SSTV_PD90, SSTV_MODE_AUTO },
    };
    for (size_t i = 0; i < sizeof cs / sizeof cs[0]; ++i) {
        if (quick && i != 0 && i != 5) continue;
        const tmode_t *m = tm(cs[i].m);
        cond_t c = { .snr = 25, .novis = true, .force = cs[i].force };
        sstv_rx_status_t st;
        q_t q = run_case(m, &c, NULL, &st);
        CHECK(cap.started == 1 && cap.mode == m->id && cap.vis == -1 && cap.first <= 4 && cap.lines == m->h - cap.first
              && cap.order_err == 0 && q.mae < 8,
              "%-6s force %-9s: started %d as %s, lines %d..%d, MAE %.2f",
              m->name, sstv_mode_name(cs[i].force), cap.started, cap.started ? sstv_mode_name(cap.mode) : "-",
              cap.first, cap.first + cap.lines - 1, q.mae);
    }
    /* VIS heard but forced to another mode: decoded as the forced mode */
    const tmode_t *m = tm(SSTV_M2);
    cond_t c = { .snr = 30, .force = SSTV_M2 };
    sstv_rx_status_t st;
    q_t q = run_case(m, &c, NULL, &st);
    CHECK(cap.started == 1 && cap.mode == SSTV_M2 && cap.lines == m->h && q.mae < 6,
          "M2 with VIS, force M2: lines %d, MAE %.2f", cap.lines, q.mae);
}

static void t_noise(void)
{
    double secs = quick ? 30 : 300;
    printf("noise only (%.0f s), and a SSB-like tone mix\n", secs);
    sstv_rx_cfg_t cfg; sstv_rx_default_cfg(&cfg);
    sstv_rx_cbs_t cbs = { cb_start, cb_line, cb_end };
    memset(&cap, 0, sizeof cap);
    sstv_rx_t *rx = sstv_rx_create(&cfg, &cbs, &cap);
    size_t n = (size_t)(secs * FSA);
    float *x = malloc(n * sizeof(float));
    rng_seed(77);
    for (size_t i = 0; i < n; ++i) x[i] = (float)(0.3 * gauss());
    /* add wandering tones (voice-like) in the second half */
    double ph = 0;
    for (size_t i = n / 2; i < n; ++i) {
        double f = 1000 + 600 * sin(2 * M_PI * 0.7 * i / FSA) + 300 * sin(2 * M_PI * 3.1 * i / FSA);
        ph += 2 * M_PI * f / FSA;
        x[i] += (float)(0.3 * sin(ph));
    }
    push_random(rx, x, n, true);
    sstv_rx_status_t st; sstv_rx_get_status(rx, &st);
    CHECK(cap.started == 0, "no image started (VIS ok %u, unknown %u, sync starts %u)",
          st.vis_ok, st.vis_unknown, st.sync_starts);
    sstv_rx_destroy(rx);
    free(x);
}

static void t_abort_and_pair(void)
{
    printf("transmission cut short; two images back to back; reset\n");
    const tmode_t *m = tm(SSTV_M1);
    cond_t c = { .snr = 25, .lines = 100, .tail_ms = 14000 };
    sstv_rx_status_t st;
    run_case(m, &c, NULL, &st);
    CHECK(cap.started == 1 && cap.ended == 1 && cap.complete == 0 && cap.lines >= 100 && cap.lines < 140,
          "M1 cut after 100 lines: ended %d complete %d, %d lines sent", cap.ended, cap.complete, cap.lines);

    /* R36 then PD50, plus a reset in the middle of a third image */
    enc_t e = { 0 }; e.clk = 1;
    silence(&e, 500);
    enc_image(&e, tm(SSTV_R36), 240, true);
    silence(&e, 300);
    enc_image(&e, tm(SSTV_PD50), 256, true);
    silence(&e, 1500);
    size_t mark = e.n;
    enc_image(&e, tm(SSTV_M2), 256, true);
    cond_t c2 = { 0 };
    sstv_rx_t *rx = mk(&c2);
    float *y = add_noise(e.x, e.n, 30);
    push_random(rx, y, mark, false);
    CHECK(cap.nimg == 2 && cap.modes[0] == SSTV_R36 && cap.modes[1] == SSTV_PD50 && cap.complete == 2,
          "R36 + PD50: %d images, %d complete", cap.nimg, cap.complete);
    push_random(rx, y + mark, (e.n - mark) / 3, false);
    sstv_rx_get_status(rx, &st);
    int ended = cap.ended;
    sstv_rx_reset(rx);
    CHECK(st.state == SSTV_RECEIVING && st.mode == SSTV_M2 && cap.ended == ended + 1 && cap.complete == 2,
          "reset during M2 (line %d): on_end(aborted)", st.line);
    sstv_rx_destroy(rx);
    free(y); free(e.x);
}

static void dump(const char *fn)
{
    enc_t e = { 0 }; e.clk = 1;
    silence(&e, 500);
    enc_image(&e, tm(SSTV_PD120), 496, true);
    size_t n = 40 * FSA < e.n ? 40 * FSA : e.n;
    float *y = add_noise(e.x, n, 20);
    FILE *f = fopen(fn, "wb");
    if (!f) { perror(fn); exit(1); }
    fwrite(y, sizeof(float), n, f);
    fclose(f);
    free(y); free(e.x);
}

int main(int argc, char **argv)
{
    if (argc > 2 && !strcmp(argv[1], "dump")) { dump(argv[2]); return 0; }
    quick = argc > 1 && !strcmp(argv[1], "quick");
    sstv_rx_cfg_t cfg; sstv_rx_default_cfg(&cfg);
    printf("sstv_rx: %zu bytes heap\n", sstv_rx_mem_bytes(&cfg));
    t_clean();
    t_offset();
    t_novis();
    t_noise();
    t_abort_and_pair();
    if (!quick) { t_snr(); t_slant(); t_nfm(); }
    printf("sstv_rx: %d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}

/* sstv_rx.c — SSTV image decoder, see sstv_rx.h.
 *
 * Fresh code. Mode timings and VIS codes from JL Barber's "Proposal for SSTV
 * mode specifications" (Dayton paper) as tabulated by slowrx (ISC) / MMSSTV;
 * YCrCb coefficients are ITU-R BT.601 (studio range, as MMSSTV/PySSTV send).
 *
 * Time base: everything runs on the 8 kHz frequency stream. n8 counts its
 * samples (int64, never wraps in practice); the 1 ms stream value i is the
 * mean of 8 kHz samples [8i, 8i+8). An image has an integer origin `org`
 * (8 kHz index) and a line model: sync start of transmission line k at
 * org + a + b*k (a, b in samples; b = line period, nominal P).
 */
#include "sstv_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FS_IN    16000
#define FS       8000                    /* internal rate */
#define SPMS     8.0f                    /* 8 kHz samples per ms */
#define RING     16384                   /* frequency ring, 2.05 s at 8 kHz */
#define RMASK    (RING - 1)
#define R1K      1024                    /* 1 ms stream ring, 1.02 s */
#define R1MASK   (R1K - 1)
#define NTAPS    64                      /* complex low-pass, at 16 kHz */
#define NMIX     64                      /* 1750 Hz = 7 cycles in 64 samples at 16 kHz */
#define F_MIX    1750.0f
#define F_CUT    1300.0f                 /* low-pass -6 dB point */
#define FSCALE   16.0f                   /* ring units per Hz */
#define SBUF     400                     /* sync search work area (>= 2*80+12+160*1.01+12+2) */
#define MAXPTS   320                     /* sync points kept (>= transmission lines of any mode) */
#define NPULSE   16
#define W_WIDE   80                      /* sync search +-10 ms until the fit has 3 points */
#define W_NARROW 24                      /* then +-3 ms */
#define G_BEFORE 12                      /* sync matched-filter guards, 1.5 ms */
#define G_AFTER  12
#define PIECE    1024                    /* input samples between line services */
#define TWO_PI   6.28318531f
/* pixel window (ms): luma / RGB and chroma minimum (the video bandwidth an SSB or NFM
 * channel carries), widened by noise_hz / PIX_NREF (1..PIX_NMAX) on weak signals */
#define PIX_WY   0.4f
#define PIX_WC   0.8f
#define PIX_NREF 20.0f
#define PIX_NMAX 4.0f

enum { FAM_MARTIN, FAM_SCOTTIE, FAM_R36, FAM_R72, FAM_PD };

typedef struct {
    const char *name;
    uint8_t  vis, fam, nch;
    uint16_t w, h;                       /* native pixels per line, image lines */
    float    line_ms, sync_ms;
    float    sync_off_ms;                /* sync start within the line */
    float    start_ms;                   /* first line starts this long after the VIS */
    float    ch_off[4], ch_len[4];       /* channel scans within the line (ms) */
} mdesc_t;

/* Martin: sync 4.862, porch 0.572, G, sep 0.572, B, sep, R, sep (all 1500 Hz) */
#define MARTIN(n, v, D) { n, v, FAM_MARTIN, 3, 320, 256, 5.434f + 3 * (D) + 1.716f, 4.862f, 0, 0, \
    { 5.434f, 5.434f + (D) + 0.572f, 5.434f + 2 * (D) + 1.144f, 0 }, { D, D, D, 0 } }
/* Scottie: (9 ms sync once after the VIS) sep 1.5, G, sep 1.5, B, sync 9, porch 1.5, R */
#define SCOTTIE(n, v, D) { n, v, FAM_SCOTTIE, 3, 320, 256, 13.5f + 3 * (D), 9.0f, 3.0f + 2 * (D), 9.0f, \
    { 1.5f, 3.0f + (D), 13.5f + 2 * (D), 0 }, { D, D, D, 0 } }
/* PD: sync 20, porch 2.08, Y(even line), R-Y, B-Y, Y(odd line) */
#define PDM(n, v, W, H, px) { n, v, FAM_PD, 4, W, H, 22.08f + 4 * (W) * (px), 20.0f, 0, 0, \
    { 22.08f, 22.08f + (W) * (px), 22.08f + 2 * (W) * (px), 22.08f + 3 * (W) * (px) }, \
    { (W) * (px), (W) * (px), (W) * (px), (W) * (px) } }

static const mdesc_t MODES[SSTV_MODE_COUNT] = {
    [SSTV_MODE_AUTO] = { "Auto", 0, 0, 0, 0, 0, 0, 0, 0, 0, { 0 }, { 0 } },
    /* Robot 36: sync 9, porch 3, Y 88, sep 4.5 (1500 even = R-Y / 2300 odd = B-Y), porch 1.5, C 44 */
    [SSTV_R36] = { "Robot 36", 8, FAM_R36, 2, 320, 240, 150.0f, 9.0f, 0, 0,
                   { 12.0f, 106.0f, 0, 0 }, { 88.0f, 44.0f, 0, 0 } },
    /* Robot 72: sync 9, porch 3, Y 138, sep 4.5 + porch 1.5, R-Y 69, sep 4.5 + porch 1.5, B-Y 69 */
    [SSTV_R72] = { "Robot 72", 12, FAM_R72, 3, 320, 240, 300.0f, 9.0f, 0, 0,
                   { 12.0f, 156.0f, 231.0f, 0 }, { 138.0f, 69.0f, 69.0f, 0 } },
    [SSTV_M1]    = MARTIN("Martin M1", 44, 146.432f),
    [SSTV_M2]    = MARTIN("Martin M2", 40, 73.216f),
    [SSTV_S1]    = SCOTTIE("Scottie S1", 60, 138.24f),
    [SSTV_S2]    = SCOTTIE("Scottie S2", 56, 88.064f),
    [SSTV_SDX]   = SCOTTIE("Scottie DX", 76, 345.6f),
    [SSTV_PD50]  = PDM("PD 50", 93, 320, 256, 0.286f),
    [SSTV_PD90]  = PDM("PD 90", 99, 320, 256, 0.532f),
    [SSTV_PD120] = PDM("PD 120", 95, 640, 496, 0.19f),
    [SSTV_PD160] = PDM("PD 160", 98, 512, 400, 0.382f),
    [SSTV_PD180] = PDM("PD 180", 96, 640, 496, 0.286f),
    [SSTV_PD240] = PDM("PD 240", 97, 640, 496, 0.382f),
    [SSTV_PD290] = PDM("PD 290", 94, 800, 616, 0.286f),
};

typedef struct { int16_t k; uint8_t ok; double s; } pt_t;
typedef struct { uint32_t t; uint16_t len; } pulse_t;

struct sstv_rx {
    sstv_rx_cfg_t cfg;
    sstv_rx_cbs_t cb;
    void         *user;

    /* front end */
    float    h[NTAPS], mc[NMIX], ms[NMIX];
    float    hre[2 * NTAPS], him[2 * NTAPS];
    int      mix_ph, hpos, dec_ph;
    float    zr, zi, pavg, flast;
    float    acc1; int nacc1;

    /* streams */
    int64_t  n8;                         /* 8 kHz samples written */
    uint32_t n1;                         /* 1 ms values written (= n8 / 8) */
    uint16_t fr[RING];
    float    r1[R1K];

    /* VIS */
    bool     vc_have; uint32_t vc_t; int vc_code; float vc_off, vc_err;
    uint32_t vis_hold;

    /* sync-pulse start */
    bool     pin; uint32_t pstart, plast;
    pulse_t  pul[NPULSE]; int npul;

    /* image */
    sstv_state_t state;
    sstv_mode_t  mode;
    const mdesc_t *m;
    int64_t  org;
    double   a, b, P;
    int      k, ntx, lines_sent, bad_run, bad_max, ow;
    pt_t     pts[MAXPTS]; int npts, ngood;
    float    off, syncq, noise;

    /* line work */
    float    sb[SBUF], cs[SBUF + 1];
    uint8_t  ch[4][SSTV_MAX_WIDTH];
    uint8_t  ypend[SSTV_MAX_WIDTH], crb[SSTV_MAX_WIDTH], cbb[SSTV_MAX_WIDTH];
    int      kpend; bool have_pend;
    uint8_t  rgb[SSTV_MAX_WIDTH * 3];

    uint32_t vis_ok, vis_unknown, images, images_complete, sync_starts;
};

/* ------------------------------------------------------------------ utils */

static float fast_atan2(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx <= 0.0f) return 0.0f;
    float t = mn / mx, s = t * t;
    float r = t * (0.99997726f + s * (-0.33262347f + s * (0.19354346f + s * (-0.11643287f
              + s * (0.05265332f + s * (-0.01172120f))))));
    if (ay > ax) r = 1.57079633f - r;
    if (x < 0.0f) r = 3.14159265f - r;
    return y < 0.0f ? -r : r;
}

static inline float fq(const sstv_rx_t *r, int64_t i) { return r->fr[i & RMASK] * (1.0f / FSCALE); }

static float m1(const sstv_rx_t *r, uint32_t a, uint32_t b)
{
    float s = 0;
    for (uint32_t i = a; i != b; ++i) s += r->r1[i & R1MASK];
    return s / (float)(b - a);
}

static inline uint8_t u8c(float v)
{
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)(v + 0.5f);
}

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

/* mean frequency over [x0, x1) (sample units from base; sample i covers [i-0.5, i+0.5)),
 * each sample clamped to [lo, hi] */
static float span_mean(const sstv_rx_t *r, int64_t base, float x0, float x1, float lo, float hi)
{
    x0 += 0.5f; x1 += 0.5f;
    int i0 = (int)floorf(x0), i1 = (int)floorf(x1);
    if (i1 <= i0) return clampf(fq(r, base + i0), lo, hi);
    float s = clampf(fq(r, base + i0), lo, hi) * ((float)(i0 + 1) - x0);
    for (int i = i0 + 1; i < i1; ++i) s += clampf(fq(r, base + i), lo, hi);
    s += clampf(fq(r, base + i1), lo, hi) * (x1 - (float)i1);
    return s / (x1 - x0);
}

/* ---------------------------------------------------------- image output */

static void emit(sstv_rx_t *r, int line, const uint8_t *rgb)
{
    if (line < 0 || line >= r->m->h) return;
    if (r->cb.on_line) r->cb.on_line(line, r->ow, rgb, r->user);
    r->lines_sent++;
}

static void ycc_line(sstv_rx_t *r, int line, const uint8_t *Y, const uint8_t *Cr, const uint8_t *Cb)
{
    uint8_t *o = r->rgb;
    for (int j = 0; j < r->ow; ++j) {
        float y = 1.164383f * ((float)Y[j] - 16.0f);
        float cr = (float)Cr[j] - 128.0f, cb = (float)Cb[j] - 128.0f;
        o[3 * j + 0] = u8c(y + 1.596027f * cr);
        o[3 * j + 1] = u8c(y - 0.812968f * cr - 0.391762f * cb);
        o[3 * j + 2] = u8c(y + 2.017232f * cb);
    }
    emit(r, line, o);
}

static void flush_pending(sstv_rx_t *r)
{
    if (r->have_pend) ycc_line(r, r->kpend, r->ypend, r->crb, r->cbb);
    r->have_pend = false;
}

static void end_image(sstv_rx_t *r, bool complete)
{
    if (r->state != SSTV_RECEIVING) return;
    flush_pending(r);
    r->state = SSTV_IDLE;
    if (complete) r->images_complete++;
    r->npul = 0; r->pin = false;
    if (r->cb.on_end) r->cb.on_end(complete, r->lines_sent, r->user);
}

static void start_image(sstv_rx_t *r, sstv_mode_t md, int vis, int64_t org, double a0)
{
    end_image(r, false);
    const mdesc_t *m = &MODES[md];
    r->mode = md; r->m = m;
    r->org = org;
    r->P = (double)m->line_ms * SPMS;
    r->a = a0; r->b = r->P;
    r->k = 0;
    r->ntx = m->fam == FAM_PD ? m->h / 2 : m->h;
    r->lines_sent = 0; r->npts = 0; r->ngood = 0; r->bad_run = 0;
    int bm = (int)ceilf(10000.0f / m->line_ms);
    r->bad_max = bm < 8 ? 8 : bm;
    r->ow = m->w < SSTV_MAX_WIDTH ? m->w : SSTV_MAX_WIDTH;
    r->have_pend = false;
    memset(r->crb, 128, sizeof r->crb);
    memset(r->cbb, 128, sizeof r->cbb);
    r->syncq = 0;
    r->state = SSTV_RECEIVING;
    r->images++;
    r->npul = 0; r->pin = false;
    if (r->cb.on_start) {
        sstv_image_info_t in = { md, m->name, r->ow, m->h, m->w, vis, r->off };
        r->cb.on_start(&in, r->user);
    }
}

/* ------------------------------------------------------------ line model */

static void refit(sstv_rx_t *r)
{
    for (int it = 0; it < 4; ++it) {
        int n = 0, kmin = 1 << 30, kmax = -1;
        double sk = 0, ss = 0;
        for (int i = 0; i < r->npts; ++i) {
            if (!r->pts[i].ok) continue;
            n++; sk += r->pts[i].k; ss += r->pts[i].s;
            if (r->pts[i].k < kmin) kmin = r->pts[i].k;
            if (r->pts[i].k > kmax) kmax = r->pts[i].k;
        }
        r->ngood = n;
        if (n == 0) return;
        double kb = sk / n, sbar = ss / n, b = r->P;
        if (!r->cfg.slant_correct) {                      /* nominal period, phase of the last sync */
            const pt_t *l = &r->pts[r->npts - 1];
            r->b = b; r->a = l->s - b * l->k;
            return;
        }
        if (n >= 3 && kmax - kmin >= 2) {
            double num = 0, den = 0;
            for (int i = 0; i < r->npts; ++i) {
                if (!r->pts[i].ok) continue;
                double dk = r->pts[i].k - kb;
                num += dk * (r->pts[i].s - sbar); den += dk * dk;
            }
            b = num / den;
            double lo = r->P * (1.0 - 0.006), hi = r->P * (1.0 + 0.006);
            if (b < lo) b = lo;
            if (b > hi) b = hi;
        }
        r->b = b;
        r->a = sbar - b * kb;
        if (n < 5) return;
        /* drop the worst outlier, if any, and refit */
        double e2 = 0, worst = 0; int wi = -1;
        for (int i = 0; i < r->npts; ++i) {
            if (!r->pts[i].ok) continue;
            double e = r->pts[i].s - (r->a + r->b * r->pts[i].k);
            e2 += e * e;
            if (fabs(e) > worst) { worst = fabs(e); wi = i; }
        }
        double thr = 4.0 * sqrt(e2 / n);
        if (thr < 4.0) thr = 4.0;
        if (worst <= thr) return;
        r->pts[wi].ok = 0;
    }
}

/* Robot 36 pairing: R-Y line then B-Y line share both chroma lines */
static void r36_line(sstv_rx_t *r, int k, bool is_cb)
{
    if (!is_cb) {
        flush_pending(r);                                 /* previous R-Y never got its B-Y */
        memcpy(r->crb, r->ch[1], (size_t)r->ow);
        memcpy(r->ypend, r->ch[0], (size_t)r->ow);
        r->kpend = k; r->have_pend = true;
    } else {
        memcpy(r->cbb, r->ch[1], (size_t)r->ow);
        flush_pending(r);
        ycc_line(r, k, r->ch[0], r->crb, r->cbb);
    }
}

typedef struct { float q, mu, nz; double s; bool good; } sync_t;

/* Search a sync pulse of length Ls (samples) starting within +-W of the absolute
 * position sp (8 kHz samples): matched filter on a soft sync-ness (1 at 1200 Hz,
 * 0 at >= 1400 Hz, after the offset) with guard bands, then the rising edge
 * (1200 -> 1500 Hz, crossing 1350 Hz) to a fraction of a sample. */
static sync_t sync_find(sstv_rx_t *r, double sp, int W, float Ls)
{
    sync_t o = { 0, 0, 0, sp, false };
    int L = (int)lrintf(Ls);
    int64_t i0 = (int64_t)floor(sp) - W - G_BEFORE;
    int n = 2 * W + G_BEFORE + L + G_AFTER + 1;
    if (n > SBUF) return o;
    float off = r->off;
    r->cs[0] = 0;
    for (int j = 0; j < n; ++j) {
        float f = fq(r, i0 + j) - off;
        r->sb[j] = f;
        r->cs[j + 1] = r->cs[j] + clampf((1400.0f - f) * (1.0f / 200.0f), 0.0f, 1.0f);
    }
    const float *cs = r->cs;
    int bt = G_BEFORE; float bs = -1e30f;
    for (int t = G_BEFORE; t <= G_BEFORE + 2 * W; ++t) {
        float sc = (cs[t + L] - cs[t]) - 2.0f * (cs[t + L + G_AFTER] - cs[t + L]) - (cs[t] - cs[t - G_BEFORE]);
        if (sc > bs) { bs = sc; bt = t; }
    }
    float in = (cs[bt + L - 2] - cs[bt + 2]) / (float)(L - 4);
    float after = (cs[bt + L + G_AFTER] - cs[bt + L + 2]) / (float)(G_AFTER - 2);
    o.q = in - after;
    int e = bt + L; float x = (float)e, bd = 1e9f;
    for (int j = e - 6; j <= e + 6; ++j) {
        if (j < 1 || j >= n) continue;
        float f0 = r->sb[j - 1], f1 = r->sb[j];
        if (f0 < 1350.0f && f1 >= 1350.0f) {
            float xx = (float)(j - 1) + (1350.0f - f0) / (f1 - f0);
            if (fabsf(xx - (float)e) < bd) { bd = fabsf(xx - (float)e); x = xx; }
        }
    }
    o.s = (double)i0 + x - Ls;
    float fs = 0, fs2 = 0; int nf = 0;
    for (int j = bt + 3; j < bt + L - 3; ++j) { fs += r->sb[j]; fs2 += r->sb[j] * r->sb[j]; nf++; }
    if (nf > 4) {
        o.mu = fs / nf;
        float var = fs2 / nf - o.mu * o.mu;
        o.nz = sqrtf(var > 0 ? var : 0);
        /* noise alone can reach q 0.5 at the best of the search positions; a real sync
         * pulse also sits near 1200 Hz with a moderate spread */
        o.good = o.q >= 0.5f && o.nz < 350.0f && fabsf(o.mu - 1200.0f) < 150.0f;
    }
    return o;
}

static void process_line(sstv_rx_t *r)
{
    const mdesc_t *m = r->m;
    double scale = r->b / r->P;
    double sp = r->a + r->b * r->k;                       /* predicted sync start, rel. org */
    int W = r->ngood >= 3 ? W_NARROW : W_WIDE;
    sync_t sy = sync_find(r, (double)r->org + sp, W, m->sync_ms * SPMS * (float)scale);
    float q = sy.q;
    bool good = sy.good;
    double smeas = sy.s - (double)r->org;
    if (sy.mu != 0.0f) {
        r->noise += 0.25f * (sy.nz - r->noise);
        if (good && q > 0.6f) {
            r->off += 0.25f * (sy.mu - 1200.0f);
            float lim = r->cfg.max_offset_hz + 50.0f;
            r->off = clampf(r->off, -lim, lim);
        }
    }
    r->syncq += 0.3f * (clampf(q, 0.0f, 1.0f) - r->syncq);
    if (good) {
        if (r->npts < MAXPTS) {
            r->pts[r->npts].k = (int16_t)r->k; r->pts[r->npts].s = smeas; r->pts[r->npts].ok = 1;
            r->npts++;
        }
        refit(r);
        r->bad_run = 0;
    } else {
        r->bad_run++;
    }

    /* pixels */
    scale = r->b / r->P;
    double T = r->a + r->b * r->k - (double)m->sync_off_ms * SPMS * scale;
    float lo = 1400.0f + r->off, hi = 2400.0f + r->off, f0 = 1500.0f + r->off;
    const float k255 = 255.0f / 800.0f;
    /* pixel window: at least the video bandwidth the channel carries, wider in noise */
    float nfac = clampf(r->noise * (1.0f / PIX_NREF), 1.0f, PIX_NMAX);
    float wy = PIX_WY * SPMS * nfac, wc = PIX_WC * SPMS * nfac;
    for (int c = 0; c < m->nch; ++c) {
        double st = T + (double)m->ch_off[c] * SPMS * scale;
        double fl = floor(st);
        int64_t base = r->org + (int64_t)fl;
        float x0 = (float)(st - fl);
        float step = m->ch_len[c] * SPMS * (float)scale / (float)r->ow;
        bool chroma = (m->fam == FAM_PD && (c == 1 || c == 2)) || ((m->fam == FAM_R72 || m->fam == FAM_R36) && c >= 1);
        float w = chroma ? wc : wy;
        float hw = 0.5f * (step > w ? step : w);
        for (int j = 0; j < r->ow; ++j) {
            float cx = x0 + step * ((float)j + 0.5f);
            float v = span_mean(r, base, cx - hw, cx + hw, lo, hi);
            r->ch[c][j] = u8c((v - f0) * k255);
        }
    }

    /* colour + emit */
    int k = r->k, ow = r->ow;
    uint8_t *o = r->rgb;
    switch (m->fam) {
    case FAM_MARTIN:
    case FAM_SCOTTIE:
        for (int j = 0; j < ow; ++j) {
            o[3 * j + 0] = r->ch[2][j]; o[3 * j + 1] = r->ch[0][j]; o[3 * j + 2] = r->ch[1][j];
        }
        emit(r, k, o);
        break;
    case FAM_R72:
        ycc_line(r, k, r->ch[0], r->ch[1], r->ch[2]);
        break;
    case FAM_PD:
        ycc_line(r, 2 * k, r->ch[0], r->ch[1], r->ch[2]);
        ycc_line(r, 2 * k + 1, r->ch[3], r->ch[1], r->ch[2]);
        break;
    case FAM_R36: {
        double ss = T + 100.5 * SPMS * scale;
        double fl = floor(ss);
        float sep = span_mean(r, r->org + (int64_t)fl, (float)(ss - fl), (float)(ss - fl) + 3.5f * SPMS,
                              1000.0f + r->off, 2600.0f + r->off) - r->off;
        bool is_cb = fabsf(sep - 1900.0f) < 150.0f ? (k & 1) : sep > 1900.0f;
        r36_line(r, k, is_cb);
        break;
    }
    }

    r->k++;
    if (r->k >= r->ntx) end_image(r, true);
    else if (r->bad_run >= r->bad_max) end_image(r, false);
}

static void service_lines(sstv_rx_t *r)
{
    while (r->state == SSTV_RECEIVING) {
        const mdesc_t *m = r->m;
        double scale = r->b / r->P;
        double sp = r->a + r->b * r->k;
        double tl = sp - (double)m->sync_off_ms * SPMS * scale;
        double end1 = tl + r->P * scale;
        double end2 = sp + W_WIDE + m->sync_ms * SPMS * scale + G_AFTER;
        double need = (end1 > end2 ? end1 : end2) + 8.0;
        if ((double)(r->n8 - r->org) < need) break;
        process_line(r);
    }
}

/* ------------------------------------------------------------------- VIS */

static sstv_mode_t mode_by_vis(int code)
{
    for (int i = 1; i < SSTV_MODE_COUNT; ++i)
        if (MODES[i].vis == code) return (sstv_mode_t)i;
    return SSTV_MODE_AUTO;
}

/* VIS whose stop bit ends at 1 ms index t (exclusive) */
static void vis_check(sstv_rx_t *r, uint32_t t)
{
    const float *v = r->r1;
    float mo = r->cfg.max_offset_hz + 60.0f;
    if (fabsf(v[(t - 15) & R1MASK] - 1200.0f) > mo || fabsf(v[(t - 285) & R1MASK] - 1200.0f) > mo
        || fabsf(v[(t - 450) & R1MASK] - 1900.0f) > mo) return;
    float s = 0, s2 = 0;
    for (uint32_t i = t - 580; i != t - 310; ++i) { float x = v[i & R1MASK]; s += x; s2 += x * x; }
    float Lm = s / 270.0f, var = s2 / 270.0f - Lm * Lm;
    if (var > 80.0f * 80.0f) return;
    float S1 = m1(r, t - 295, t - 275), S2 = m1(r, t - 25, t - 5);
    float offL = Lm - 1900.0f, offS = 0.5f * (S1 + S2) - 1200.0f;
    if (fabsf(offL - offS) > 60.0f || fabsf(S1 - S2) > 60.0f) return;
    float off = 0.5f * (offL + offS);
    if (fabsf(off) > r->cfg.max_offset_hz) return;
    float err = (offL - offS) * (offL - offS) + (S1 - S2) * (S1 - S2) + (var > 0 ? var : 0);
    int code = 0, ones = 0;
    for (int b = 0; b < 8; ++b) {
        uint32_t a0 = t - 270 + 30 * (uint32_t)b + 5;
        float mb = m1(r, a0, a0 + 20) - off;
        float d1 = mb - 1100.0f, d0 = mb - 1300.0f;
        int bit;
        if (fabsf(d1) < fabsf(d0)) { if (fabsf(d1) > 70.0f) return; bit = 1; err += d1 * d1; }
        else { if (fabsf(d0) > 70.0f) return; bit = 0; err += d0 * d0; }
        if (b < 7) code |= bit << b;
        ones += bit;
    }
    if (ones & 1) return;                                 /* even parity */
    if (!r->vc_have || err < r->vc_err) {
        r->vc_have = true; r->vc_t = t; r->vc_code = code; r->vc_off = off; r->vc_err = err;
    }
}

static void vis_fire(sstv_rx_t *r)
{
    r->vc_have = false;
    r->vis_hold = r->vc_t + 400;
    sstv_mode_t md = mode_by_vis(r->vc_code);
    if (md == SSTV_MODE_AUTO) r->vis_unknown++;
    else r->vis_ok++;
    if (r->cfg.force_mode != SSTV_MODE_AUTO) md = r->cfg.force_mode;
    if (md == SSTV_MODE_AUTO) return;
    r->off = r->vc_off;

    /* start-bit edge (1900 -> 1200 Hz) at 8 kHz resolution */
    int64_t e = 8 * (int64_t)(r->vc_t - 300);
    float thr = 1550.0f + r->off;
    double x = (double)e; int best = 1 << 30;
    for (int64_t i = e - 40; i <= e + 40; ++i) {
        float f0 = fq(r, i - 1), f1 = fq(r, i);
        if (f0 >= thr && f1 < thr) {
            int d = (int)(i - e); if (d < 0) d = -d;
            if (d < best) { best = d; x = (double)(i - 1) + (f0 - thr) / (f0 - f1); }
        }
    }
    double vend = x + 300.0 * SPMS;                       /* stop bit end */
    double fl = floor(vend);
    const mdesc_t *m = &MODES[md];
    start_image(r, md, r->vc_code, (int64_t)fl,
                (vend - fl) + (double)(m->start_ms + m->sync_off_ms) * SPMS);
}

/* --------------------------------------------------- start on sync pulses */

static void pulse_found(sstv_rx_t *r, uint32_t t0, uint32_t len)
{
    r->pul[r->npul % NPULSE] = (pulse_t){ t0, (uint16_t)(len > 65535 ? 65535 : len) };
    r->npul++;
    int have = r->npul < NPULSE ? r->npul : NPULSE;
    bool forced = r->cfg.force_mode != SSTV_MODE_AUTO;
    for (int md = 1; md < SSTV_MODE_COUNT; ++md) {
        if (forced && md != (int)r->cfg.force_mode) continue;
        const mdesc_t *m = &MODES[md];
        float tol = 0.3f * m->sync_ms; if (tol < 2.0f) tol = 2.0f;
        if (fabsf((float)len - m->sync_ms) > tol) continue;
        uint32_t chain[8]; int ck[8], cnt = 1;           /* pulse times, line numbers (newest 0) */
        chain[0] = t0; ck[0] = 0;
        uint32_t cur = t0;
        for (int j = 1; j < have && cnt < 8; ++j) {
            const pulse_t *q = &r->pul[(r->npul - 1 - j) % NPULSE];
            float d = (float)(cur - q->t);
            if (d > 2.6f * m->line_ms) break;
            if (fabsf((float)q->len - m->sync_ms) > tol) continue;
            float nn = roundf(d / m->line_ms);
            if (nn < 1.0f || nn > (forced ? 2.0f : 1.0f)) continue;
            if (fabsf(d - nn * m->line_ms) <= 2.0f + 0.003f * d) {
                chain[cnt] = q->t; ck[cnt] = ck[cnt - 1] - (int)nn; cnt++; cur = q->t;
            }
        }
        if (cnt < (forced ? 3 : 4)) continue;
        /* oldest pulse whose line is still in the ring, then earlier syncs the pulse
         * detector missed (e.g. the first one merged with noise before it) */
        int64_t oldest = r->n8 - RING + 400;
        double P = (double)m->line_ms * SPMS, so = (double)m->sync_off_ms * SPMS;
        float Ls = m->sync_ms * SPMS;
        for (int c = cnt - 1; c >= 0; --c) {
            double s8 = 8.0 * chain[c];
            if (s8 - so < (double)oldest) continue;
            int k0 = ck[c] - ck[cnt - 1];                 /* lines after the oldest pulse */
            for (int back = 0; back < 8 && s8 - P - so - 2 * W_WIDE >= (double)oldest; ++back) {
                sync_t sy = sync_find(r, s8 - P, W_WIDE / 2, Ls);
                if (!sy.good || sy.q < 0.7f) break;
                s8 = sy.s; k0--;
            }
            if (k0 < 0) k0 = 0;                           /* found syncs before the chain: number from there */
            r->sync_starts++;
            int64_t o = (int64_t)floor(s8);
            start_image(r, (sstv_mode_t)md, -1, o, s8 - (double)o - k0 * P);
            r->k = k0;
            return;
        }
    }
}

static void pulse_step(sstv_rx_t *r, uint32_t i)
{
    bool below = r->r1[i & R1MASK] - r->off < 1350.0f;
    if (below) {
        if (!r->pin) { r->pin = true; r->pstart = i; }
        r->plast = i;
    } else if (r->pin && i - r->plast >= 2) {
        r->pin = false;
        pulse_found(r, r->pstart, r->plast - r->pstart + 1);
    }
}

/* ------------------------------------------------------------- front end */

static void on_ms(sstv_rx_t *r)
{
    uint32_t t = r->n1;
    if (t >= 620 && (int32_t)(t - r->vis_hold) >= 0) vis_check(r, t);
    if (r->vc_have && t > r->vc_t + 10) vis_fire(r);
    if (r->state == SSTV_IDLE && r->cfg.sync_start) pulse_step(r, t - 1);
}

static void push_piece(sstv_rx_t *r, const float *x, size_t n)
{
    const float kf = (float)FS / TWO_PI;
    for (size_t i = 0; i < n; ++i) {
        float re = x[i] * r->mc[r->mix_ph], im = -x[i] * r->ms[r->mix_ph];
        r->mix_ph = (r->mix_ph + 1) & (NMIX - 1);
        r->hre[r->hpos] = r->hre[r->hpos + NTAPS] = re;
        r->him[r->hpos] = r->him[r->hpos + NTAPS] = im;
        if (++r->hpos == NTAPS) r->hpos = 0;
        if (++r->dec_ph < 2) continue;
        r->dec_ph = 0;
        const float *hr = r->hre + r->hpos, *hi = r->him + r->hpos;
        float yr = 0, yi = 0;
        for (int j = 0; j < NTAPS; ++j) { yr += r->h[j] * hr[j]; yi += r->h[j] * hi[j]; }
        float dr = yr * r->zr + yi * r->zi, di = yi * r->zr - yr * r->zi;
        float p = yr * yr + yi * yi;
        r->zr = yr; r->zi = yi;
        r->pavg += 0.01f * (p - r->pavg);
        float f;
        if (p < 0.05f * r->pavg || p < 1e-14f) f = r->flast;
        else f = clampf(F_MIX + fast_atan2(di, dr) * kf, 500.0f, 3500.0f);
        r->flast = f;
        r->fr[r->n8 & RMASK] = (uint16_t)(f * FSCALE + 0.5f);
        r->n8++;
        r->acc1 += f;
        if (++r->nacc1 == 8) {
            r->r1[r->n1 & R1MASK] = r->acc1 * 0.125f;
            r->n1++;
            r->acc1 = 0; r->nacc1 = 0;
            on_ms(r);
        }
    }
}

/* -------------------------------------------------------------------- API */

void sstv_rx_default_cfg(sstv_rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    c->sample_rate = FS_IN;
    c->force_mode = SSTV_MODE_AUTO;
    c->sync_start = true;
    c->slant_correct = true;
    c->max_offset_hz = 200.0f;
}

size_t sstv_rx_mem_bytes(const sstv_rx_cfg_t *cfg) { (void)cfg; return sizeof(sstv_rx_t); }

static void clear_state(sstv_rx_t *r)
{
    memset(r->hre, 0, sizeof r->hre); memset(r->him, 0, sizeof r->him);
    r->mix_ph = 0; r->hpos = 0; r->dec_ph = 0;
    r->zr = r->zi = 0; r->pavg = 0; r->flast = 1900.0f;
    r->acc1 = 0; r->nacc1 = 0;
    r->n8 = 0; r->n1 = 0;
    for (int i = 0; i < RING; ++i) r->fr[i] = (uint16_t)(1900.0f * FSCALE);
    for (int i = 0; i < R1K; ++i) r->r1[i] = 1900.0f;
    r->vc_have = false; r->vis_hold = 0;
    r->pin = false; r->npul = 0;
    r->state = SSTV_IDLE;
    r->off = 0; r->syncq = 0; r->noise = 0;
    r->have_pend = false;
}

sstv_rx_t *sstv_rx_create(const sstv_rx_cfg_t *cfg, const sstv_rx_cbs_t *cbs, void *user)
{
    sstv_rx_cfg_t c;
    if (cfg) c = *cfg; else sstv_rx_default_cfg(&c);
    if (c.sample_rate != FS_IN || (unsigned)c.force_mode >= SSTV_MODE_COUNT) return NULL;
    if (!(c.max_offset_hz >= 0.0f) || c.max_offset_hz > 400.0f) c.max_offset_hz = 200.0f;
    sstv_rx_t *r = calloc(1, sizeof *r);
    if (!r) return NULL;
    r->cfg = c;
    if (cbs) r->cb = *cbs;
    r->user = user;
    /* Hamming-windowed sinc, cut-off F_CUT at 16 kHz, unity DC gain */
    float sum = 0;
    for (int i = 0; i < NTAPS; ++i) {
        float t = (float)i - (NTAPS - 1) * 0.5f;
        float wc = TWO_PI * F_CUT / FS_IN;
        float sn = fabsf(t) < 1e-6f ? wc / 3.14159265f : sinf(wc * t) / (3.14159265f * t);
        float w = 0.54f - 0.46f * cosf(TWO_PI * (float)i / (NTAPS - 1));
        r->h[i] = sn * w; sum += r->h[i];
    }
    for (int i = 0; i < NTAPS; ++i) r->h[i] /= sum;
    for (int i = 0; i < NMIX; ++i) {
        float ph = TWO_PI * F_MIX * (float)i / FS_IN;
        r->mc[i] = cosf(ph); r->ms[i] = sinf(ph);
    }
    r->mode = c.force_mode;
    r->m = &MODES[SSTV_R36];
    clear_state(r);
    return r;
}

void sstv_rx_destroy(sstv_rx_t *r) { free(r); }

void sstv_rx_reset(sstv_rx_t *r)
{
    if (!r) return;
    end_image(r, false);
    clear_state(r);
}

void sstv_rx_set_force_mode(sstv_rx_t *r, sstv_mode_t m)
{
    if (r && (unsigned)m < SSTV_MODE_COUNT) r->cfg.force_mode = m;
}

void sstv_rx_push(sstv_rx_t *r, const float *x, size_t n)
{
    if (!r || !x) return;
    while (n) {
        size_t c = n < PIECE ? n : PIECE;
        push_piece(r, x, c);
        service_lines(r);
        x += c; n -= c;
    }
}

void sstv_rx_get_status(const sstv_rx_t *r, sstv_rx_status_t *st)
{
    memset(st, 0, sizeof *st);
    if (!r) return;
    st->state = r->state;
    st->mode = r->mode;
    st->line = r->lines_sent;
    st->height = r->mode != SSTV_MODE_AUTO ? MODES[r->mode].h : 0;
    st->foff_hz = r->off;
    st->sync_q = r->syncq;
    st->noise_hz = r->noise;
    st->clock_ppm = r->P > 0 ? (float)((r->b / r->P - 1.0) * 1e6) : 0.0f;
    st->vis_ok = r->vis_ok; st->vis_unknown = r->vis_unknown;
    st->images = r->images; st->images_complete = r->images_complete;
    st->sync_starts = r->sync_starts;
    st->mem_bytes = sizeof *r;
}

const char *sstv_mode_name(sstv_mode_t m)
{
    return (unsigned)m < SSTV_MODE_COUNT ? MODES[m].name : "?";
}

bool sstv_mode_info(sstv_mode_t m, int *native_w, int *height, int *vis, float *line_ms)
{
    if (m == SSTV_MODE_AUTO || (unsigned)m >= SSTV_MODE_COUNT) return false;
    if (native_w) *native_w = MODES[m].w;
    if (height) *height = MODES[m].h;
    if (vis) *vis = MODES[m].vis;
    if (line_ms) *line_ms = MODES[m].line_ms;
    return true;
}

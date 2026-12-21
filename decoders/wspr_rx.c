/* wspr_rx.c — see wspr_rx.h. GPLv3.
 *
 * Front end: real audio -> x exp(-j 2 pi fc t) -> FIR decimate by fs/1000
 * (Blackman sinc, 10*D taps, cutoff 500 Hz) -> 1000 Hz complex -> polyphase
 * resample 3/8 (Blackman sinc, 240 taps at 3 kHz, cutoff 187.5 Hz) -> 375 Hz
 * complex, flat to +-150 Hz. Output samples are time-stamped with the input
 * time minus the filters' group delay and stored at their slot position. */
#include "wspr_rx.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef WSPR_RAM_SECTION
#if defined(__arm__)
#define WSPR_RAM_SECTION __attribute__((section(".axisram")))
#else
#define WSPR_RAM_SECTION
#endif
#endif

#define PI_D     3.14159265358979323846
#define MAX_D1   16
#define MAX_N1   (10 * MAX_D1)
#define N2       240                    /* stage-2 prototype taps (3 phases x 80) */
#define N2P      (N2 / 3)
#define SLOT_US  120000000LL

/* 85.5 KB capture store from the heap while WSPR runs (shares the AXI-SRAM heap
 * with FT8/FT4, which never run at the same time) */
static wspr_iq_t *s_iqp;
#define s_iq (*s_iqp)

static struct {
    bool    active, capturing, pending;
    int     fs, d1, n1;
    float   fc;
    /* NCO */
    float   rot_r, rot_i, step_r, step_i;
    unsigned rot_n;
    /* stage 1 */
    float   h1[MAX_N1];
    float   x1[2 * MAX_N1][2];
    int     p1, c1;
    /* stage 2 */
    float   h2[N2];
    float   x2[2 * N2P][2];
    int     p2;
    int64_t i2, n2;                     /* 1 kHz input count, 375 Hz output count */
    int64_t gd_us;                      /* group delay of both stages */
    /* capture */
    int64_t slot_start_ms, last_slot_ms;
    int     idx, cur_blk, max_idx;
    float   blk[WSPR_NSPS][2];
} S;

static bool s_hash_init;

static void design(float *h, int n, double fc_norm, double gain)
{
    double sum = 0;
    for (int i = 0; i < n; ++i) {
        double m = i - (n - 1) / 2.0;
        double s = m == 0 ? 2 * fc_norm : sin(2 * PI_D * fc_norm * m) / (PI_D * m);
        double w = 0.42 - 0.5 * cos(2 * PI_D * i / (n - 1)) + 0.08 * cos(4 * PI_D * i / (n - 1));
        h[i] = (float)(s * w);
        sum += s * w;
    }
    for (int i = 0; i < n; ++i) h[i] = (float)((double)h[i] * gain / sum);
}

static wspr_dec_cfg_t s_cfg;
static bool s_cfg_init;

wspr_dec_cfg_t *wspr_rx_cfg(void)
{
    if (!s_cfg_init) { wspr_dec_default_cfg(&s_cfg); s_cfg_init = true; }
    return &s_cfg;
}
wspr_iq_t *wspr_rx_iq(void) { return s_iqp; }

bool wspr_rx_start(int fs, float f_center_hz)
{
    if (fs < 8000 || fs > 1000 * MAX_D1 || fs % 1000) return false;
    if (f_center_hz < 200.0f || f_center_hz > fs / 2.0f - 200.0f) return false;
    memset(&S, 0, sizeof S);
    if (!s_iqp) s_iqp = malloc(sizeof *s_iqp);
    if (!s_iqp) return false;
    memset(s_iqp, 0, sizeof *s_iqp);
    if (!s_hash_init) { wspr_hash_clear(); s_hash_init = true; }
    S.fs = fs;
    S.d1 = fs / 1000;
    S.n1 = 10 * S.d1;
    S.fc = f_center_hz;
    design(S.h1, S.n1, 500.0 / fs, 1.0);
    design(S.h2, N2, 187.5 / 3000.0, 3.0);
    S.gd_us = (int64_t)((S.n1 - 1) * 0.5e6 / fs + (N2 - 1) * 0.5e6 / 3000.0 + 0.5);
    S.rot_r = 1.0f; S.rot_i = 0.0f;
    S.step_r = (float)cos(2 * PI_D * (double)f_center_hz / fs);
    S.step_i = (float)-sin(2 * PI_D * (double)f_center_hz / fs);
    S.slot_start_ms = S.last_slot_ms = INT64_MIN;
    S.cur_blk = -1;
    S.active = true;
    return true;
}

void wspr_rx_stop(void) { memset(&S, 0, sizeof S); free(s_iqp); s_iqp = NULL; }

bool wspr_rx_decode_pending(void) { return S.active && S.pending; }
bool wspr_rx_capturing(void) { return S.active && S.capturing; }
float wspr_rx_capture_s(void) { return S.capturing ? (float)S.idx / WSPR_FS : 0.0f; }

/* ---- capture store (block-floating int8) ---------------------------------- */
static inline int rnd(float x) { return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

static void blk_flush(void)
{
    if (S.cur_blk < 0) return;
    float mx = 0;
    for (int j = 0; j < WSPR_NSPS; ++j) {
        float a = fabsf(S.blk[j][0]), b = fabsf(S.blk[j][1]);
        if (a > mx) mx = a;
        if (b > mx) mx = b;
    }
    float inv = mx > 0 ? 127.0f / mx : 0.0f;
    int8_t (*o)[2] = &s_iq.iq[S.cur_blk * WSPR_NSPS];
    for (int j = 0; j < WSPR_NSPS; ++j) {
        o[j][0] = (int8_t)rnd(S.blk[j][0] * inv);
        o[j][1] = (int8_t)rnd(S.blk[j][1] * inv);
    }
    s_iq.scale[S.cur_blk] = mx / 127.0f;
    S.cur_blk = -1;
}

static void blk_put(int idx, float re, float im)
{
    int b = idx / WSPR_NSPS;
    if (b != S.cur_blk) {
        blk_flush();
        memset(S.blk, 0, sizeof S.blk);
        S.cur_blk = b;
    }
    S.blk[idx % WSPR_NSPS][0] = re;
    S.blk[idx % WSPR_NSPS][1] = im;
}

static int64_t floor_div(int64_t a, int64_t b) { int64_t q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }

static bool capture(float re, float im, int64_t t_us)
{
    int64_t slot = floor_div(t_us, SLOT_US);
    int64_t phase_us = t_us - slot * SLOT_US;
    int64_t slot_ms = slot * (SLOT_US / 1000);
    int ideal = (int)((phase_us * 375 + 500000) / 1000000);

    if (!S.capturing) {
        if (S.pending || slot_ms == S.last_slot_ms || phase_us > WSPR_RX_LATE_JOIN_S * 1000000LL) return false;
        memset(&s_iq, 0, sizeof s_iq);
        S.capturing = true;
        S.slot_start_ms = slot_ms;
        S.idx = ideal;
        S.cur_blk = -1;
    }
    if (slot_ms != S.slot_start_ms) ideal = WSPR_NP;          /* slot over (gap in the audio) */
    if (ideal - S.idx > 3 || S.idx - ideal > 3) S.idx = ideal; /* timestamps jumped: resync */
    if (S.idx < WSPR_NP) {
        blk_put(S.idx, re, im);
        S.idx++;
    }
    if (S.idx >= WSPR_NP) {
        blk_flush();
        S.capturing = false;
        S.pending = true;
        S.last_slot_ms = S.slot_start_ms;
        return true;
    }
    return false;
}

/* ---- front end ----------------------------------------------------------- */
bool wspr_rx_push(const float *x, size_t n, int64_t t0_ms)
{
    if (!S.active) return false;
    bool became = false;
    for (size_t i = 0; i < n; ++i) {
        /* mix the WSPR window to 0 Hz */
        float zr = x[i] * S.rot_r, zi = x[i] * S.rot_i;
        float nr = S.rot_r * S.step_r - S.rot_i * S.step_i;
        S.rot_i = S.rot_r * S.step_i + S.rot_i * S.step_r;
        S.rot_r = nr;
        if (++S.rot_n >= 1024) {
            S.rot_n = 0;
            float g = 1.0f / sqrtf(S.rot_r * S.rot_r + S.rot_i * S.rot_i);
            S.rot_r *= g; S.rot_i *= g;
        }
        /* stage 1: decimate to 1 kHz */
        S.x1[S.p1][0] = S.x1[S.p1 + S.n1][0] = zr;
        S.x1[S.p1][1] = S.x1[S.p1 + S.n1][1] = zi;
        if (++S.p1 == S.n1) S.p1 = 0;
        if (++S.c1 < S.d1) continue;
        S.c1 = 0;
        float ar = 0, ai = 0;
        const float (*xp)[2] = &S.x1[S.p1];
        for (int k = 0; k < S.n1; ++k) { ar += S.h1[k] * xp[k][0]; ai += S.h1[k] * xp[k][1]; }
        /* stage 2: x2 history, newest at p2 + N2P - 1 */
        S.x2[S.p2][0] = S.x2[S.p2 + N2P][0] = ar;
        S.x2[S.p2][1] = S.x2[S.p2 + N2P][1] = ai;
        if (++S.p2 == N2P) S.p2 = 0;
        int64_t cur = S.i2++;
        /* outputs n with floor(8n/3) == cur */
        while ((8 * S.n2) / 3 <= cur) {
            int ph = (int)((8 * S.n2) % 3);
            const float (*hp)[2] = &S.x2[S.p2];    /* oldest .. newest */
            float br = 0, bi = 0;
            for (int m = 0; m < N2P; ++m) {        /* h2[ph + 3m] * x[cur - m] */
                float h = S.h2[ph + 3 * m];
                br += h * hp[N2P - 1 - m][0];
                bi += h * hp[N2P - 1 - m][1];
            }
            S.n2++;
            int64_t t_us = t0_ms * 1000 + (int64_t)i * 1000000 / S.fs - S.gd_us;
            if (capture(br, bi, t_us)) became = true;
        }
    }
    return became;
}

struct fwd_ctx { wspr_rx_cb cb; void *user; float min; int n; float fc; int64_t slot; };

static void fwd(const wspr_dec_result_t *r, void *u)
{
    struct fwd_ctx *c = u;
    if (r->snr_db < c->min) return;
    wspr_decode_t d;
    memset(&d, 0, sizeof d);
    memcpy(d.text, r->text, sizeof d.text);
    d.type = r->type;
    d.snr_db = r->snr_db;
    d.dt_s = r->dt_s;
    d.freq_hz = c->fc + r->freq_hz;
    d.drift_hz = r->drift_hz;
    d.slot_start_ms = c->slot;
    c->n++;
    if (c->cb) c->cb(&d, c->user);
}

int wspr_rx_decode(wspr_rx_cb cb, void *user, float min_snr_db)
{
    if (!S.active || !S.pending) return 0;
    struct fwd_ctx c = { cb, user, min_snr_db, 0, S.fc, S.slot_start_ms };
    wspr_decode_iq(&s_iq, wspr_rx_cfg(), fwd, &c);
    S.pending = false;
    return c.n;
}

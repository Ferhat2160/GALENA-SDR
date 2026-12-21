/* ap_nr.c — noise reduction for audio_proc (see audio_proc.h).
 *
 * Speech (BW > 1 kHz): short-time spectral Wiener filter. 256-point frames, hop 128,
 * sqrt-Hann analysis and synthesis windows (their product overlap-adds to 1), real
 * FFT from kiss_fft (BSD-3-Clause, third_party/ft8_lib/fft, already in the firmware).
 * Per bin: noise power tracked from frames that look like noise (power < 3x the
 * estimate) with a slow forced rise, capped at 2.5x the lowest estimate within
 * +-5 bins (so a steady carrier is not learned as noise); a priori SNR by Ephraim-Malah "decision
 * directed" smoothing (limits musical noise); gain = xi / (1 + xi), floored.
 * Threshold 1..10 sets the noise over-estimate (0..+5.7 dB) and the gain floor
 * (-8..-26 dB). Latency AP_NR_DELAY = 256 samples (16 ms).
 *
 * Models (AP_NRM_*, speech kind only). Same STFT, same Threshold 1..10; only the noise
 * estimate and the gain rule change:
 *   CLASSIC   the Wiener filter above, unchanged.
 *   SUBTRACT  power spectral subtraction g^2 = 1 - over*N/P, floored; the gain is smoothed
 *             over +-1 bin and falls slowly (fast attack) against musical noise.
 *   LSA       Ephraim-Malah MMSE log-spectral amplitude: Wiener gain x exp(E1(v)/2). Less
 *             musical noise and a more natural residual than Wiener.
 *   MINSTAT   Wiener gain with a minimum-statistics noise tracker (smoothed power, minimum
 *             over 1.5 s, bias-compensated): follows noise that changes level (QRN, fading)
 *             and never mistakes speech for noise.
 *   IMPULSE   click / static-crash remover in the time domain (sample-and-hold of samples
 *             far above the running mean), then a light LSA for the steady noise.
 *   STOCK     the recipe found in the stock Malahit 1.10d image (nr engine at 0x08001f68): minimum-
 *             statistics noise, a posteriori SNR gamma-1 clamped to 0..100, decision-directed a
 *             priori SNR, Ephraim-Malah gain, then a deep floor and almost no smoothing of the gain in
 *             time (0.8 new + 0.2 old). Reduces more than the others; the fast per-bin gain changes
 *             are what make it burble like water. Stock runs 1024-point frames at 40 kHz (39 Hz bins);
 *             here it shares the 256-point / 16 kHz STFT.
 *   VOICE     LSA gain shaped for speech: attenuates below 300 Hz and above 3.4 kHz, an
 *             extra -6 dB when no voice-band activity is seen, gain smoothed in freq/time.
 *
 * CW (BW <= 1 kHz): normalised-LMS adaptive line enhancer, 64 taps, decorrelation
 * delay 8. The predictor can only follow the periodic part of the input (the tone);
 * its output is the enhanced tone. No added latency. Threshold has no effect
 * (manual 6.14). */
#include "audio_proc.h"
#include "fft/kiss_fftr.h"
#include <float.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NR_DD_ALPHA     0.98f        /* decision-directed smoothing */
#define NR_NOISE_ALPHA  0.05f        /* noise tracking per frame (~160 ms) */
#define NR_NOISE_GATE   3.0f         /* a bin counts as noise if P < 3 N */
#define NR_RISE         1.0037f      /* forced rise of N per frame: +2 dB/s */
#define NR_INIT_FRAMES  8            /* first 64 ms: plain average for N */
#define NR_NOISE_BIAS   1.15f        /* the gated mean underestimates the true mean */
#define NR_LOCAL_W      5            /* +-312 Hz */
#define NR_LOCAL_CAP    2.5f
#define MS_ALPHA        0.85f        /* minimum statistics: power smoothing */
#define MS_BIAS         1.7f         /* min of smoothed power underestimates the mean */
#define IMP_ALPHA       0.001f       /* impulse remover: mean |x| (62 ms) */
#define IMP_MAXRUN      12           /* longest click held (0.75 ms) */
#define LMS_MU          0.004f       /* normalised step */
#define LMS_LEAK        0.99995f

/* test hook: lets a host test apply the same gains to shadow signals (no-op here) */
#ifndef AP_NR_GAIN_HOOK
#define AP_NR_GAIN_HOOK(nr, k, g) ((void)0)
#endif

_Static_assert(sizeof(kiss_fft_cpx) == sizeof(ap_cpx), "cpx layout");

int ap_nr_init(ap_nr_t *nr)
{
    memset(nr, 0, sizeof *nr);
    size_t len = sizeof nr->fwd_mem;
    nr->fwd = kiss_fftr_alloc(AP_NR_FFT, 0, nr->fwd_mem, &len);
    len = sizeof nr->inv_mem;
    nr->inv = kiss_fftr_alloc(AP_NR_FFT, 1, nr->inv_mem, &len);
    if (!nr->fwd || !nr->inv) return -1;
    for (int i = 0; i < AP_NR_FFT; ++i)
        nr->win[i] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / AP_NR_FFT));
    ap_nr_set_thresh(nr, 5);
    ap_nr_reset(nr);
    return 0;
}

void ap_nr_reset(ap_nr_t *nr)
{
    memset(nr->in, 0, sizeof nr->in);
    memset(nr->ola, 0, sizeof nr->ola);
    memset(nr->outq, 0, sizeof nr->outq);
    memset(nr->noise, 0, sizeof nr->noise);
    memset(nr->xprev, 0, sizeof nr->xprev);
    memset(nr->gprev, 0, sizeof nr->gprev);
    memset(nr->pms, 0, sizeof nr->pms);
    for (int k = 0; k < AP_NR_BINS; ++k) nr->msmin[k] = FLT_MAX;
    for (int s = 0; s < AP_MS_SUB; ++s)
        for (int k = 0; k < AP_NR_BINS; ++k) nr->mssub[s][k] = FLT_MAX;
    nr->ms_k = 0; nr->ms_i = 0;
    nr->imp_env = 0.0f; nr->imp_last = 0.0f; nr->imp_run = 0; nr->imp_n = 0;
    nr->k = 0; nr->frames = 0;
    memset(nr->w, 0, sizeof nr->w);
    memset(nr->h, 0, sizeof nr->h);
    nr->hpos = 0;
    nr->mu = LMS_MU;
}

void ap_nr_set_thresh(ap_nr_t *nr, int t)
{
    if (t < AP_NR_THRESH_MIN) t = AP_NR_THRESH_MIN;
    if (t > AP_NR_THRESH_MAX) t = AP_NR_THRESH_MAX;
    nr->thresh = t;
    nr->over   = 1.0f + 0.3f * (float)(t - 1);
    nr->gfloor = powf(10.0f, -(6.0f + 2.0f * (float)t) / 20.0f);
}

int ap_nr_set_model(ap_nr_t *nr, int m)
{
    if (m < 0) m = 0;
    if (m >= AP_NRM_COUNT) m = AP_NRM_COUNT - 1;
    int changed = nr->model != m;
    nr->model = m;
    return changed;
}

const char *ap_nr_model_name(int m)
{
    static const char *const n[AP_NRM_COUNT] = { "CLASSIC", "SUBTRACT", "LSA", "MINSTAT", "IMPULSE", "VOICE", "STOCK" };
    return (m >= 0 && m < AP_NRM_COUNT) ? n[m] : "?";
}

/* E1(x) exponential integral, x > 0: series below 1, Abramowitz & Stegun 5.1.56 above. */
static float expint_e1(float x)
{
    if (x < 1.0f) {
        if (x < 1e-4f) x = 1e-4f;
        return -0.5772157f - logf(x) + x * (1.0f - x * (0.25f - x * (1.0f / 18.0f - x / 96.0f)));
    }
    if (x > 30.0f) return 0.0f;                  /* e^-x / x < 1e-14, and x*x must not overflow */
    return expf(-x) / x * (x * x + 2.334733f * x + 0.250621f) / (x * x + 3.330657f * x + 1.681534f);
}

/* ---- noise trackers (fill nr->noise, nr->pw) -------------------------------- */
static void track_gated(ap_nr_t *nr, int init)
{
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float p = nr->spec[k].r * nr->spec[k].r + nr->spec[k].i * nr->spec[k].i;
        float *N = &nr->noise[k];
        if (init)                         *N += (p - *N) / (float)(nr->frames + 1);
        else if (p < NR_NOISE_GATE * *N)  *N += NR_NOISE_ALPHA * (p - *N);
        else                              *N *= NR_RISE;
        nr->pw[k] = p;
    }
}

/* Martin-style minimum statistics: P smoothed over ~6 frames, its minimum over the last
 * AP_MS_SUB sub-windows (1.5 s), times a bias factor. */
static void track_minstat(ap_nr_t *nr, int init)
{
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float p = nr->spec[k].r * nr->spec[k].r + nr->spec[k].i * nr->spec[k].i;
        nr->pw[k] = p;
        nr->pms[k] = nr->frames == 0 ? p : MS_ALPHA * nr->pms[k] + (1.0f - MS_ALPHA) * p;
        if (nr->pms[k] < nr->msmin[k]) nr->msmin[k] = nr->pms[k];
    }
    if (++nr->ms_k >= AP_MS_FRAMES) {                      /* close the sub-window */
        nr->ms_k = 0;
        for (int k = 0; k < AP_NR_BINS; ++k) { nr->mssub[nr->ms_i][k] = nr->msmin[k]; nr->msmin[k] = FLT_MAX; }
        nr->ms_i = (nr->ms_i + 1) % AP_MS_SUB;
    }
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float m = nr->msmin[k];
        for (int s = 0; s < AP_MS_SUB; ++s) if (nr->mssub[s][k] < m) m = nr->mssub[s][k];
        if (m == FLT_MAX) m = nr->pms[k];
        if (init) nr->noise[k] += (nr->pw[k] - nr->noise[k]) / (float)(nr->frames + 1);   /* plain mean first */
        else      nr->noise[k] = m * MS_BIAS;
    }
}

/* ---- gain rules (fill nr->g from nr->pw / nr->nuse) ------------------------- */
static void gain_wiener(ap_nr_t *nr, float over)
{
    const float gf2 = nr->gfloor * nr->gfloor;
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float p = nr->pw[k];
        float nn = nr->nuse[k] * NR_NOISE_BIAS * over + 1e-30f;
        float gamma = p / nn;
        float ml = gamma - 1.0f; if (ml < 0.0f) ml = 0.0f;
        float xi = NR_DD_ALPHA * nr->xprev[k] / nn + (1.0f - NR_DD_ALPHA) * ml;
        float g = xi / (1.0f + xi);
        if (g < nr->gfloor) g = nr->gfloor;
        nr->xprev[k] = g * g * p;
        if (nr->xprev[k] < gf2 * nn) nr->xprev[k] = gf2 * nn;   /* keeps xi from collapsing */
        nr->g[k] = g;
    }
}

static void gain_lsa(ap_nr_t *nr, float over)
{
    const float gf2 = nr->gfloor * nr->gfloor;
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float p = nr->pw[k];
        float nn = nr->nuse[k] * NR_NOISE_BIAS * over + 1e-30f;
        float gamma = p / nn;
        float ml = gamma - 1.0f; if (ml < 0.0f) ml = 0.0f;
        float xi = NR_DD_ALPHA * nr->xprev[k] / nn + (1.0f - NR_DD_ALPHA) * ml;
        float w = xi / (1.0f + xi);
        float v = w * gamma;
        float g = w * expf(0.5f * expint_e1(v));
        if (g > 1.0f) g = 1.0f;
        if (g < nr->gfloor) g = nr->gfloor;
        nr->xprev[k] = g * g * p;
        if (nr->xprev[k] < gf2 * nn) nr->xprev[k] = gf2 * nn;
        nr->g[k] = g;
    }
}

/* STOCK: see the model list at the top. Floor -14 dB (threshold 1) .. -50 dB (10); gain 0.8 new + 0.2 old. */
#define STOCK_DD_ALPHA  0.90f
#define STOCK_GAMMA_MAX 100.0f
#define STOCK_G_NEW     0.8f
static void gain_stock(ap_nr_t *nr)
{
    const float gfl = expf(-0.1151293f * (10.0f + 4.0f * (float)nr->thresh));   /* 10^(-(10+4t)/20) */
    const float gf2 = gfl * gfl;
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float p = nr->pw[k];
        float nn = nr->nuse[k] * NR_NOISE_BIAS * nr->over + 1e-30f;
        float gamma = p / nn;
        float ml = gamma - 1.0f;
        if (ml < 0.0f) ml = 0.0f; else if (ml > STOCK_GAMMA_MAX) ml = STOCK_GAMMA_MAX;
        float xi = STOCK_DD_ALPHA * nr->xprev[k] / nn + (1.0f - STOCK_DD_ALPHA) * ml;
        float w = xi / (1.0f + xi);
        float g = w * expf(0.5f * expint_e1(w * gamma));
        if (g > 1.0f) g = 1.0f;
        if (g < gfl) g = gfl;
        nr->xprev[k] = g * g * p;
        if (nr->xprev[k] < gf2 * nn) nr->xprev[k] = gf2 * nn;
        g = STOCK_G_NEW * g + (1.0f - STOCK_G_NEW) * nr->gprev[k];
        nr->gprev[k] = g;
        nr->g[k] = g;
    }
}

static void gain_subtract(ap_nr_t *nr)
{
    const float gf2 = nr->gfloor * nr->gfloor;
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float nn = nr->nuse[k] * NR_NOISE_BIAS;
        float g2 = 1.0f - nr->over * nn / (nr->pw[k] + 1e-30f);
        if (g2 < gf2) g2 = gf2;
        nr->g[k] = sqrtf(g2);
    }
}

static void gain_voice(ap_nr_t *nr)
{
    static const float lo_w[5] = { 0.10f, 0.20f, 0.40f, 0.65f, 0.85f };   /* bins 0..4: < 312 Hz */
    gain_lsa(nr, nr->over);
    int act = 0;                                         /* voice-band bins clearly above the noise */
    for (int k = 5; k <= 54; ++k)
        if (nr->pw[k] > 3.0f * nr->nuse[k] * NR_NOISE_BIAS) ++act;
    const float vad = act < 4 ? 0.5f : 1.0f;             /* no voice-like activity: -6 dB more */
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float w = 1.0f;
        if (k < 5) w = lo_w[k];
        else if (k > 54) { w = 1.0f - 0.10f * (float)(k - 54); if (w < 0.25f) w = 0.25f; }
        float g = nr->g[k] * w * vad;
        float fl = 0.5f * nr->gfloor;
        nr->g[k] = g < fl ? fl : g;
    }
}

/* Smooth the gains: optionally +-1 bin, then fast attack / slow release in time. */
static void smooth_gains(ap_nr_t *nr, int freq)
{
    float prev = nr->g[0], cur = nr->g[0];
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float next = k + 1 < AP_NR_BINS ? nr->g[k + 1] : cur;
        float gs = freq ? 0.25f * prev + 0.5f * cur + 0.25f * next : cur;
        prev = cur; cur = next;
        float gp = nr->gprev[k];
        nr->g[k] = gs > gp ? gs : 0.5f * gp + 0.5f * gs;
        nr->gprev[k] = nr->g[k];
    }
}

static void nr_frame(ap_nr_t *nr)
{
    const float scale = 1.0f / AP_NR_FFT;
    for (int i = 0; i < AP_NR_FFT; ++i) nr->tbuf[i] = nr->in[i] * nr->win[i];
    kiss_fftr((kiss_fftr_cfg)nr->fwd, nr->tbuf, (kiss_fft_cpx *)nr->spec);

    const int init = nr->frames < NR_INIT_FRAMES;
    /* 1: per-bin noise tracking (time) */
    if (nr->model == AP_NRM_MINSTAT || nr->model == AP_NRM_STOCK) track_minstat(nr, init);
    else                             track_gated(nr, init);
    /* 2: a steady narrowband line (carrier, CW note, hum harmonic) is stationary and
     * the time tracker learns it as noise. Noise is broadband, so cap each bin's
     * estimate at NR_LOCAL_CAP x the lowest estimate within +-NR_LOCAL_W bins. */
    for (int k = 0; k < AP_NR_BINS; ++k) {
        int lo = k - NR_LOCAL_W < 0 ? 0 : k - NR_LOCAL_W;
        int hi = k + NR_LOCAL_W >= AP_NR_BINS ? AP_NR_BINS - 1 : k + NR_LOCAL_W;
        float m = nr->noise[lo];
        for (int j = lo + 1; j <= hi; ++j) if (nr->noise[j] < m) m = nr->noise[j];
        float cap = NR_LOCAL_CAP * m;
        nr->nuse[k] = nr->noise[k] < cap ? nr->noise[k] : cap;
    }
    /* 3: gain rule of the selected model */
    int smooth = 0;
    switch (nr->model) {
    default:
    case AP_NRM_CLASSIC:  gain_wiener(nr, nr->over); break;
    case AP_NRM_MINSTAT:  gain_wiener(nr, nr->over); break;
    case AP_NRM_LSA:      gain_lsa(nr, nr->over); break;
    case AP_NRM_IMPULSE:  gain_lsa(nr, 1.0f + 0.5f * (nr->over - 1.0f)); break;   /* lighter: clicks are handled in time */
    case AP_NRM_SUBTRACT: gain_subtract(nr); smooth = 1; break;
    case AP_NRM_VOICE:    gain_voice(nr); smooth = 2; break;
    case AP_NRM_STOCK:    gain_stock(nr); break;
    }
    if (smooth) smooth_gains(nr, smooth == 1);
    for (int k = 0; k < AP_NR_BINS; ++k) {
        float g = nr->g[k];
        AP_NR_GAIN_HOOK(nr, k, g);
        nr->spec[k].r *= g * scale; nr->spec[k].i *= g * scale;
    }
    nr->frames++;

    kiss_fftri((kiss_fftr_cfg)nr->inv, (const kiss_fft_cpx *)nr->spec, nr->tbuf);
    for (int i = 0; i < AP_NR_FFT; ++i) nr->ola[i] += nr->tbuf[i] * nr->win[i];
    memcpy(nr->outq, nr->ola, sizeof nr->outq);
    memmove(nr->ola, nr->ola + AP_NR_HOP, (AP_NR_FFT - AP_NR_HOP) * sizeof(float));
    memset(nr->ola + AP_NR_FFT - AP_NR_HOP, 0, AP_NR_HOP * sizeof(float));
}

/* Click remover: a sample far above the running mean |x| is replaced by the last good
 * one, for at most IMP_MAXRUN samples (longer = real signal). Threshold 1..10 -> 9..4.5 x. */
static float impulse_filter(ap_nr_t *nr, float v)
{
    float a = fabsf(v);
    nr->imp_n++;
    if (nr->imp_n < 512) {                       /* warm-up: learn the level, pass everything */
        nr->imp_env += 0.02f * (a - nr->imp_env);
        nr->imp_last = v;
        return v;
    }
    const float K = 9.5f - 0.5f * (float)nr->thresh;
    if (a > K * nr->imp_env + 1e-4f) {
        if (++nr->imp_run <= IMP_MAXRUN) return nr->imp_last;
        nr->imp_env += 0.1f * (a - nr->imp_env); /* sustained: it is signal, follow it */
    } else {
        nr->imp_run = 0;
        nr->imp_env += IMP_ALPHA * (a - nr->imp_env);
    }
    nr->imp_last = v;
    return v;
}

void ap_nr_speech(ap_nr_t *nr, float *x, size_t n)
{
    /* in[] holds the frame; the newest hop is filled in place at in[FFT-HOP + k] */
    float *newhop = nr->in + (AP_NR_FFT - AP_NR_HOP);
    const int imp = nr->model == AP_NRM_IMPULSE;
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        if (imp) v = impulse_filter(nr, v);
        x[i] = nr->outq[nr->k];
        newhop[nr->k] = v;
        if (++nr->k == AP_NR_HOP) {
            nr->k = 0;
            nr_frame(nr);
            memmove(nr->in, nr->in + AP_NR_HOP, (AP_NR_FFT - AP_NR_HOP) * sizeof(float));
        }
    }
}

void ap_nr_cw(ap_nr_t *nr, float *x, size_t n)
{
    enum { L = AP_LMS_TAPS, D = AP_LMS_DELAY, H = AP_LMS_TAPS + AP_LMS_DELAY };
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        nr->hpos = (nr->hpos == 0) ? H - 1 : nr->hpos - 1;      /* newest at lower index */
        nr->h[nr->hpos] = v;
        nr->h[nr->hpos + H] = v;
        const float *ref = &nr->h[nr->hpos + D];                /* x[n-D] ... x[n-D-L+1] */
        float y = 0.0f, pw = 1e-9f;
        for (int k = 0; k < L; ++k) { y += nr->w[k] * ref[k]; pw += ref[k] * ref[k]; }
        float e = v - y;
        float m = nr->mu * e / pw;
        for (int k = 0; k < L; ++k) nr->w[k] = LMS_LEAK * nr->w[k] + m * ref[k];
        x[i] = y;
    }
}

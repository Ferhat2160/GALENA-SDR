/* rx_chain.c — see rx_chain.h. */
#include "rx_chain.h"
#include "filters_gen.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

_Static_assert(DEC1_TAPS <= 32, "d1 history too small");
_Static_assert(DEC2_TAPS <= 48, "d2 / nfm history too small");
_Static_assert(WFM1_TAPS <= RX_WFM1_MAX, "w1 history too small");
_Static_assert(WFM2_TAPS <= RX_WFM2_MAX, "w2 history too small");

#define AN_LEN (RX_AN_TAPS + RX_AN_DELAY)

#define WFM_SCALE  ((float)(RX_FS_IN / (2.0 * M_PI * 75000.0)))   /* rad/sample -> 75 kHz units */
#define NFM_SCALE  ((float)(32000.0 / (2.0 * M_PI * 5000.0)))     /* rad/sample -> 5 kHz units */

/* ------------------------------------------------------------------ helpers */

/* atan2 with |error| < 1e-5 rad (minimax polynomial on [0,1], octant folding). */
static inline float fast_atan2f(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0.0f) return 0.0f;
    float a = mn / mx, s = a * a;
    float r = ((((((-0.01172120f * s + 0.05265332f) * s - 0.11643287f) * s + 0.19354346f) * s
                 - 0.33262347f) * s + 0.99997726f) * a);
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return y < 0.0f ? -r : r;
}

/* Zeroth-order modified Bessel function, for the Kaiser window. */
static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 40; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* Complex band-pass = Kaiser-windowed low-pass prototype (cutoff = half-width, so
 * the -6 dB points are exactly at centre +- half_width) shifted to `centre_hz`.
 * Taps are scaled for unity gain at the centre. */
static void design_bandpass(rx_modecfg_t *m, double fs, double centre_hz, double half_width_hz,
                            double transition_hz)
{
    const double atten = 70.0;
    int n = (int)ceil((atten - 8.0) / (2.285 * 2.0 * M_PI * transition_hz / fs)) | 1;
    if (n > RX_DEMOD_MAXTAPS) n = RX_DEMOD_MAXTAPS;
    if (n < 31) n = 31;
    const double beta = 0.1102 * (atten - 8.7);
    const double fc = half_width_hz / fs;
    const int mid = (n - 1) / 2;
    const double i0b = bessel_i0(beta);
    double gain = 0.0;
    double lp[RX_DEMOD_MAXTAPS];
    for (int k = 0; k < n; ++k) {
        int t = k - mid;
        double sinc = (t == 0) ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t);
        double r = (double)t / mid;
        double w = bessel_i0(beta * sqrt(1.0 - r * r)) / i0b;
        lp[k] = sinc * w;
        gain += lp[k];
    }
    for (int k = 0; k < n; ++k) {
        int t = k - mid;
        double ph = 2.0 * M_PI * centre_hz * t / fs;
        /* FIR stores taps for y[n] = sum h[k] x[n-k]; history index 0 = newest. */
        m->hr[k] = (float)(lp[k] / gain * cos(ph));
        m->hi[k] = (float)(lp[k] / gain * sin(ph));
    }
    for (int k = n; k < RX_DEMOD_MAXTAPS; ++k) m->hr[k] = m->hi[k] = 0.0f;
    m->ntaps = n;
}

enum { BQ_LP, BQ_HP, BQ_NOTCH };

/* RBJ cookbook biquad at the 16 kHz audio rate. */
static rx_biquad_t bq_design(int type, double f0, double q)
{
    double w0 = 2.0 * M_PI * f0 / RX_FS_OUT, cw = cos(w0), sw = sin(w0), al = sw / (2.0 * q);
    double b0, b1, b2, a0 = 1.0 + al, a1 = -2.0 * cw, a2 = 1.0 - al;
    switch (type) {
    case BQ_LP: b0 = (1.0 - cw) / 2.0; b1 = 1.0 - cw; b2 = b0; break;
    case BQ_HP: b0 = (1.0 + cw) / 2.0; b1 = -(1.0 + cw); b2 = b0; break;
    default:    b0 = 1.0; b1 = -2.0 * cw; b2 = 1.0; break;
    }
    rx_biquad_t c = { (float)(b0 / a0), (float)(b1 / a0), (float)(b2 / a0), (float)(a1 / a0), (float)(a2 / a0) };
    return c;
}

static inline float bq_run(const rx_biquad_t *c, rx_bqstate_t *s, float x)
{
    float y = c->b0 * x + c->b1 * s->x1 + c->b2 * s->x2 - c->a1 * s->y1 - c->a2 * s->y2;
    s->x2 = s->x1; s->x1 = x; s->y2 = s->y1; s->y1 = y;
    return y;
}

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

/* ------------------------------------------------------------------ setup */

void rx_design_mode(rx_modecfg_t *m, rx_mode_t mode, float lo, float hi)
{
    const double BW_4TH = 1.3160740129524924;   /* 3^(1/4): 2nd-order Butterworth -6 dB / -3 dB */
    memset(m, 0, sizeof *m);
    m->mode = mode;
    m->out_gain = 1.0f;
    switch (mode) {
    case RX_MODE_USB: case RX_MODE_CW: case RX_MODE_LSB:
    case RX_MODE_SAMU: case RX_MODE_SAML: {
        lo = clampf(lo, 0.0f, 4900.0f);
        hi = clampf(hi, lo + 50.0f, 5000.0f);
        double c = (lo + hi) * 0.5;
        if (mode == RX_MODE_LSB || mode == RX_MODE_SAML) c = -c;
        design_bandpass(m, RX_FS_OUT, c, (hi - lo) * 0.5, 150.0);
        if (mode == RX_MODE_SAMU || mode == RX_MODE_SAML) m->out_gain = 2.0f;  /* one sideband = half */
        break;
    }
    case RX_MODE_AM: case RX_MODE_SAM:
        /* 6 kHz: the decimators and the audio interpolator are within 1 dB there, and
         * a channel 9 kHz away aliases to 7 kHz (DEC2 -23 dB), outside the filter */
        hi = clampf(hi, 500.0f, 6000.0f);
        lo = clampf(lo, 0.0f, hi - 100.0f);
        design_bandpass(m, RX_FS_OUT, 0.0, hi, 500.0);
        break;
    case RX_MODE_NFM: {
        hi = clampf(hi, 2500.0f, 8000.0f);
        lo = clampf(lo, 0.0f, 1000.0f);
        design_bandpass(m, 32000.0, 0.0, hi, 1500.0);          /* real taps (centre 0) */
        m->lpf_on = 1;
        m->lpf = bq_design(BQ_LP, 3000.0, 0.70710678);
        /* 750 us de-emphasis (one pole); output 0.5 for a 1 kHz tone at 5 kHz deviation */
        double a = exp(-1.0 / (750e-6 * RX_FS_OUT));
        double w = 2.0 * M_PI * 1000.0 / RX_FS_OUT;
        double h1k = (1.0 - a) / sqrt(1.0 - 2.0 * a * cos(w) + a * a);
        m->deemph_a = (float)a;
        m->out_gain = (float)(0.5 / h1k);
        break;
    }
    case RX_MODE_WFM: default:
        lo = 0.0f; hi = 0.0f; m->ntaps = 0;
        break;
    }
    if ((mode == RX_MODE_AM || mode == RX_MODE_SAM || mode == RX_MODE_NFM) && lo > 20.0f) {
        m->hpf_on = 1;
        m->hpf = bq_design(BQ_HP, lo * BW_4TH, 0.70710678);  /* -6 dB at lo */
    }
    m->bw_lo_hz = lo; m->bw_hi_hz = hi;
}

/* Demod state that depends on the mode: restart it on a mode change. */
static void reset_demod(rx_t *rx)
{
    memset(rx->d2, 0, sizeof rx->d2);
    memset(rx->fh, 0, sizeof rx->fh); rx->f_pos = 0;
    rx->am_dc = 0.0f;
    rx->sam_re = 1.0f; rx->sam_im = 0.0f; rx->sam_freq = 0.0f;
    rx->sam_c1.re = rx->sam_c1.im = rx->sam_c2.re = rx->sam_c2.im = 0.0f;
    rx->sam_amp = 0.0f; rx->sam_lock = 0.0f;
    rx->fm_prev.re = rx->fm_prev.im = 0.0f;
    memset(rx->nfm_h, 0, sizeof rx->nfm_h); rx->nfm_pos = 0;
    rx->deemph_y = 0.0f;
    memset(&rx->hpf_s, 0, sizeof rx->hpf_s);
    memset(&rx->lpf_s, 0, sizeof rx->lpf_s);
    memset(&rx->notch_s, 0, sizeof rx->notch_s);
    memset(rx->an_w, 0, sizeof rx->an_w);
    memset(rx->an_buf, 0, sizeof rx->an_buf); rx->an_pos = 0; rx->an_pow = 0.0f;
    rx->wfm_prev.re = rx->wfm_prev.im = 0.0f;
    rx->pl_re = 1.0f; rx->pl_im = 0.0f; rx->pl_int = 0.0f;
    rx->pl_i = rx->pl_q = rx->pl_e = 0.0f; rx->pl_lock = 0;
    memset(rx->w1, 0, sizeof rx->w1); rx->w1_pos = 0;
    memset(rx->w2, 0, sizeof rx->w2); rx->w2_pos = 0;
    rx->de_l = rx->de_r = 0.0f;
    rx->mpx_n = 0;
    rds_reset(&rx->rds);
}

void rx_init(rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
    rx->nco_re = 1.0f; rx->nco_im = 0.0f;
    rx_set_shift(rx, 0.0f);
    rx->stereo_on = 1;
    rx->rds_on = 1;
    rx_set_deemphasis(rx, 50.0f);
    rx->pl_c0 = (float)cos(2.0 * M_PI * 19000.0 / RX_FS_IN);
    rx->pl_s0 = (float)sin(2.0 * M_PI * 19000.0 / RX_FS_IN);
    /* The discriminator's phase difference integrates the instantaneous frequency
     * over one sample: |H(f)| = sinc(f/Fs), 0.912 at 38 kHz vs ~1 for L+R. */
    double x = M_PI * 38000.0 / RX_FS_IN;
    rx->d_gain = (float)(x / sin(x));
    rds_init(&rx->rds);
    reset_demod(rx);
    rx_set_mode(rx, RX_MODE_USB, 200.0f, 3000.0f);
}

void rx_set_shift(rx_t *rx, float shift_hz)
{
    rx->shift_hz = shift_hz;
    double w = -2.0 * M_PI * shift_hz / RX_FS_IN;     /* rotate wanted signal down to 0 Hz */
    rx->step_re = (float)cos(w);
    rx->step_im = (float)sin(w);
}

void rx_set_mode(rx_t *rx, rx_mode_t mode, float lo, float hi)
{
    rx_mode_t old = rx->m.mode;
    rx_design_mode(&rx->m, mode, lo, hi);
    if (old != mode) reset_demod(rx);
}

void rx_apply_mode(rx_t *dst, const rx_modecfg_t *m)
{
    rx_mode_t old = dst->m.mode;
    dst->m = *m;
    if (old != dst->m.mode) reset_demod(dst);
}

void rx_copy_mode(rx_t *dst, const rx_t *src) { rx_apply_mode(dst, &src->m); }

void rx_set_stereo(rx_t *rx, int enable) { rx->stereo_on = enable != 0; }
int  rx_stereo_pilot(const rx_t *rx)     { return rx->m.mode == RX_MODE_WFM && rx->pl_lock; }
void rx_set_rds(rx_t *rx, int enable)    { rx->rds_on = enable != 0; }
const rds_t *rx_rds(const rx_t *rx)      { return &rx->rds; }

void rx_set_deemphasis(rx_t *rx, float tau_us)
{
    rx->wfm_deemph_a = tau_us > 0.0f ? (float)exp(-1.0 / (tau_us * 1e-6 * RX_FS_OUT)) : 0.0f;
}

int rx_sam_locked(const rx_t *rx)
{
    rx_mode_t m = rx->m.mode;
    return (m == RX_MODE_SAM || m == RX_MODE_SAMU || m == RX_MODE_SAML) && rx->sam_lock > 0.9f;
}

float rx_sam_offset_hz(const rx_t *rx) { return rx->sam_freq * (float)(RX_FS_OUT / (2.0 * M_PI)); }

void rx_set_notch(rx_t *rx, int enable, float freq_hz, float width_hz)
{
    int next = rx->notch_sel ^ 1;
    rx_notchcfg_t *n = &rx->notch[next];
    freq_hz = clampf(freq_hz, 50.0f, 7500.0f);
    width_hz = clampf(width_hz, 10.0f, freq_hz);
    n->bq = bq_design(BQ_NOTCH, freq_hz, freq_hz / width_hz);
    n->freq_hz = freq_hz; n->width_hz = width_hz;
    n->on = enable != 0;
    rx->notch_sel = next;                            /* ISR picks it up at the next block */
}

void rx_set_autonotch(rx_t *rx, int enable) { rx->autonotch_on = enable != 0; }

float rx_take_level_db(rx_t *rx)
{
    float p = rx->lvl_n ? rx->lvl_acc / rx->lvl_n : 0.0f;
    rx->lvl_acc = 0; rx->lvl_n = 0;
    return 10.0f * log10f(p + 1e-20f);
}

/* ------------------------------------------------------------------ processing */

static inline rx_cf32 fir_cplx_real(const rx_cf32 *x, const float *h, int n)
{
    /* x[0] = newest sample, h symmetric so direction does not matter */
    float re = 0.0f, im = 0.0f;
    for (int k = 0; k < n; ++k) { re += h[k] * x[k].re; im += h[k] * x[k].im; }
    rx_cf32 y = { re, im };
    return y;
}

/* push into the fixed-length demod history, return the window (index 0 = newest) */
static inline const rx_cf32 *fh_push(rx_t *rx, rx_cf32 x)
{
    rx->f_pos = (rx->f_pos == 0) ? RX_DEMOD_MAXTAPS - 1 : rx->f_pos - 1;
    rx->fh[rx->f_pos] = x;
    rx->fh[rx->f_pos + RX_DEMOD_MAXTAPS] = x;
    return &rx->fh[rx->f_pos];
}

/* Re{h * x} over n taps */
static inline float fir_re(const rx_modecfg_t *m, const rx_cf32 *w)
{
    float acc = 0.0f;
    for (int k = 0; k < m->ntaps; ++k) acc += m->hr[k] * w[k].re - m->hi[k] * w[k].im;
    return acc;
}

/* SAM: carrier PLL on the 16 kHz baseband; returns the de-rotated sample. */
static inline rx_cf32 sam_track(rx_t *rx, rx_cf32 x)
{
    const float ka = 0.0755f;              /* 2 x one-pole 200 Hz carrier low-pass */
    const float kp = 0.0139f, ki = 9.6e-5f; /* 2nd-order loop, wn = 2pi*25 Hz, zeta 0.71 */
    float c = rx->sam_re, s = rx->sam_im;
    rx_cf32 y = { x.re * c + x.im * s, x.im * c - x.re * s };   /* x e^{-j phi} */
    rx->sam_c1.re += ka * (y.re - rx->sam_c1.re); rx->sam_c1.im += ka * (y.im - rx->sam_c1.im);
    rx->sam_c2.re += ka * (rx->sam_c1.re - rx->sam_c2.re); rx->sam_c2.im += ka * (rx->sam_c1.im - rx->sam_c2.im);
    float cr = rx->sam_c2.re, ci = rx->sam_c2.im;
    float mag = sqrtf(cr * cr + ci * ci);
    /* slow carrier level (~0.6 s): during a carrier fade the loop gain drops -> flywheel */
    rx->sam_amp += 1e-4f * (mag - rx->sam_amp);
    float ref = rx->sam_amp > mag ? rx->sam_amp : mag;
    float err = ref > 1e-9f ? ci / ref : 0.0f;
    rx->sam_freq = clampf(rx->sam_freq + ki * err, -0.12f, 0.12f);      /* +-300 Hz */
    float d = rx->sam_freq + kp * err;
    float cd = 1.0f - 0.5f * d * d, sd = d - d * d * d * (1.0f / 6.0f);
    float nr = c * cd - s * sd, ni = c * sd + s * cd;
    float g = 1.5f - 0.5f * (nr * nr + ni * ni);
    rx->sam_re = nr * g; rx->sam_im = ni * g;
    rx->sam_lock += 1e-3f * ((mag > 1e-9f ? cr / mag : 0.0f) - rx->sam_lock);
    return y;
}

/* One 16 kHz complex baseband sample -> audio (narrow modes except NFM). */
static inline float demod16(rx_t *rx, rx_cf32 x)
{
    const rx_modecfg_t *m = &rx->m;
    switch (m->mode) {
    case RX_MODE_AM: {
        const rx_cf32 *w = fh_push(rx, x);
        float re = 0.0f, im = 0.0f;
        for (int k = 0; k < m->ntaps; ++k) {
            re += m->hr[k] * w[k].re - m->hi[k] * w[k].im;
            im += m->hr[k] * w[k].im + m->hi[k] * w[k].re;
        }
        float p = re * re + im * im;
        rx->lvl_acc += p; rx->lvl_n++;
        float env = sqrtf(p);
        rx->am_dc += 0.0005f * (env - rx->am_dc);              /* ~1.3 Hz carrier tracker */
        return env - rx->am_dc;
    }
    case RX_MODE_SAM: case RX_MODE_SAMU: case RX_MODE_SAML: {
        rx->lvl_acc += x.re * x.re + x.im * x.im; rx->lvl_n++;
        rx_cf32 y = sam_track(rx, x);
        float a = fir_re(m, fh_push(rx, y));
        rx->am_dc += 0.0005f * (a - rx->am_dc);
        return a - rx->am_dc;
    }
    default: {                                                 /* USB / LSB / CW */
        float a = fir_re(m, fh_push(rx, x));
        rx->lvl_acc += 2.0f * a * a; rx->lvl_n++;              /* real tone keeps half */
        return a;
    }
    }
}

/* NFM, one 32 kHz sample; returns 1 with *a set when a 16 kHz sample is ready. */
static inline int nfm32(rx_t *rx, rx_cf32 x, float *a)
{
    const rx_modecfg_t *m = &rx->m;
    rx_cf32 c = fir_cplx_real(fh_push(rx, x), m->hr, m->ntaps);
    rx->lvl_acc += c.re * c.re + c.im * c.im; rx->lvl_n++;
    float dr = c.re * rx->fm_prev.re + c.im * rx->fm_prev.im;
    float di = c.im * rx->fm_prev.re - c.re * rx->fm_prev.im;
    rx->fm_prev = c;
    float f = fast_atan2f(di, dr) * NFM_SCALE;                 /* 1.0 = 5 kHz deviation */
    rx->nfm_pos = (rx->nfm_pos == 0) ? DEC2_TAPS - 1 : rx->nfm_pos - 1;
    rx->nfm_h[rx->nfm_pos] = f;
    rx->nfm_h[rx->nfm_pos + DEC2_TAPS] = f;
    if (++rx->d2_phase < 2) return 0;
    rx->d2_phase = 0;
    const float *w = &rx->nfm_h[rx->nfm_pos];
    float y = 0.0f;
    for (int k = 0; k < DEC2_TAPS; ++k) y += DEC2[k] * w[k];
    rx->deemph_y += (1.0f - m->deemph_a) * (y - rx->deemph_y);
    *a = rx->deemph_y;
    return 1;
}

/* Leaky NLMS line enhancer: predicts the input from samples RX_AN_DELAY back;
 * periodic components (carriers) are predictable and removed, speech/noise is
 * not. Same structure as UHSDR's automatic notch (LMS on delayed reference). */
static inline float autonotch(rx_t *rx, float x)
{
    const float mu = 0.02f, leak = 0.99995f;
    rx->an_pos = (rx->an_pos == 0) ? AN_LEN - 1 : rx->an_pos - 1;
    rx->an_buf[rx->an_pos] = x;
    rx->an_buf[rx->an_pos + AN_LEN] = x;
    const float *r = &rx->an_buf[rx->an_pos + RX_AN_DELAY];    /* r[k] = x[n-D-k] */
    float pred = 0.0f;
    for (int k = 0; k < RX_AN_TAPS; ++k) pred += rx->an_w[k] * r[k];
    float e = x - pred;
    rx->an_pow += 0.002f * (x * x - rx->an_pow);
    float g = mu * e / (RX_AN_TAPS * rx->an_pow + 1e-9f);
    for (int k = 0; k < RX_AN_TAPS; ++k) rx->an_w[k] = rx->an_w[k] * leak + g * r[k];
    return e;
}

static inline float audio_post(rx_t *rx, const rx_notchcfg_t *nc, float a)
{
    const rx_modecfg_t *m = &rx->m;
    if (m->hpf_on) a = bq_run(&m->hpf, &rx->hpf_s, a);
    if (m->lpf_on) a = bq_run(&m->lpf, &rx->lpf_s, a);
    a *= m->out_gain;
    if (nc->on) a = bq_run(&nc->bq, &rx->notch_s, a);
    if (rx->autonotch_on) a = autonotch(rx, a);
    return a;
}

/* WFM, one 160 kHz sample; returns 1 with L/R set when a 16 kHz sample is ready. */
static inline int wfm160(rx_t *rx, float xr, float xi, float *l, float *r)
{
    rx->lvl_acc += xr * xr + xi * xi; rx->lvl_n++;
    float dr = xr * rx->wfm_prev.re + xi * rx->wfm_prev.im;
    float di = xi * rx->wfm_prev.re - xr * rx->wfm_prev.im;
    rx->wfm_prev.re = xr; rx->wfm_prev.im = xi;
    float mpx = fast_atan2f(di, dr) * WFM_SCALE;               /* 1.0 = 75 kHz deviation */

    /* 19 kHz pilot PLL: pilot = A sin(theta); detector mpx*cos(theta^) ~ A/2 sin(err) */
    const float kp = 1.67e-3f, ki = 6.9e-7f, kl = 6.25e-4f;  /* wn = 2pi*15 Hz; 10 ms detector */
    float c = rx->pl_re, s = rx->pl_im;
    rx->pl_i += kl * (2.0f * mpx * s - rx->pl_i);
    rx->pl_q += kl * (2.0f * mpx * c - rx->pl_q);
    /* detector output pre-filtered (one pole, ~500 Hz) to drop the 38 kHz and audio x
     * 19 kHz products before the loop; linear (no clipping: that would bias it) */
    rx->pl_e += 0.02f * (mpx * c - rx->pl_e);
    float amp = rx->pl_i > 0.02f ? rx->pl_i : 0.02f;
    float e = rx->pl_e / amp;
    rx->pl_int = clampf(rx->pl_int + ki * e, -2.0e-3f, 2.0e-3f);   /* +-50 Hz */
    float d = rx->pl_int + kp * e;
    float cd = 1.0f - 0.5f * d * d;
    float sr = rx->pl_c0 * cd - rx->pl_s0 * d, si = rx->pl_s0 * cd + rx->pl_c0 * d;
    float nr = c * sr - s * si, ni = c * si + s * sr;
    float g = 1.5f - 0.5f * (nr * nr + ni * ni);
    rx->pl_re = nr * g; rx->pl_im = ni * g;

    /* L-R: x 2 sin(2 theta) = 4 s c, with the discriminator droop at 38 kHz undone */
    float dsb = mpx * 4.0f * s * c * rx->d_gain;

    if (rx->rds_on) {
        rx->mpx_buf[rx->mpx_n++] = mpx;
        if (rx->mpx_n == RX_MPX_BLOCK) { rds_process(&rx->rds, rx->mpx_buf, RX_MPX_BLOCK); rx->mpx_n = 0; }
    }

    rx->w1_pos = (rx->w1_pos == 0) ? WFM1_TAPS - 1 : rx->w1_pos - 1;
    rx->w1[rx->w1_pos].re = mpx; rx->w1[rx->w1_pos].im = dsb;
    rx->w1[rx->w1_pos + WFM1_TAPS] = rx->w1[rx->w1_pos];
    if (++rx->w1_phase < 5) return 0;
    rx->w1_phase = 0;
    rx_cf32 y1 = fir_cplx_real(&rx->w1[rx->w1_pos], WFM1, WFM1_TAPS);
    rx->w2_pos = (rx->w2_pos == 0) ? WFM2_TAPS - 1 : rx->w2_pos - 1;
    rx->w2[rx->w2_pos] = y1;
    rx->w2[rx->w2_pos + WFM2_TAPS] = y1;
    if (++rx->w2_phase < 2) return 0;
    rx->w2_phase = 0;
    rx_cf32 y = fir_cplx_real(&rx->w2[rx->w2_pos], WFM2, WFM2_TAPS);

    /* pilot lock with hysteresis (pilot is ~0.08..0.1 of full deviation) */
    float ai = rx->pl_i, aq = fabsf(rx->pl_q);
    rx->pl_lock = rx->pl_lock ? (ai > 0.02f && aq < 0.5f * ai) : (ai > 0.035f && aq < 0.2f * ai);

    float sum = y.re, dif = (rx->stereo_on && rx->pl_lock) ? y.im : 0.0f;
    float a = rx->wfm_deemph_a;
    rx->de_l += (1.0f - a) * (sum + dif - rx->de_l);
    rx->de_r += (1.0f - a) * (sum - dif - rx->de_r);
    *l = rx->de_l; *r = rx->de_r;
    return 1;
}

size_t rx_process_stereo(rx_t *rx, const int16_t *lr, size_t frames, float *left, float *right, size_t cap)
{
    const float scale = 1.0f / 32768.0f;
    const rx_mode_t mode = rx->m.mode;
    const rx_notchcfg_t *nc = &rx->notch[rx->notch_sel];
    size_t out = 0;
    for (size_t i = 0; i < frames; ++i) {
        float q = lr[2 * i + 0] * scale;          /* L slot */
        float in = lr[2 * i + 1] * scale;         /* R slot */
        if (rx->iq_swap) { float t = q; q = in; in = t; }
        if (rx->q_invert) q = -q;

        /* NCO mix: x * e^{-j w n} */
        float xr = in * rx->nco_re - q * rx->nco_im;
        float xi = in * rx->nco_im + q * rx->nco_re;
        float nr = rx->nco_re * rx->step_re - rx->nco_im * rx->step_im;
        float ni = rx->nco_re * rx->step_im + rx->nco_im * rx->step_re;
        rx->nco_re = nr; rx->nco_im = ni;
        if (++rx->nco_renorm >= 1024) {                          /* keep |nco| == 1 */
            float g = 1.0f / sqrtf(nr * nr + ni * ni);
            rx->nco_re *= g; rx->nco_im *= g; rx->nco_renorm = 0;
        }

        float al, ar;
        if (mode == RX_MODE_WFM) {
            if (!wfm160(rx, xr, xi, &al, &ar)) continue;
            if (!right) al = 0.5f * (al + ar);
        } else {
            /* DEC1: push, compute every 5th */
            rx->d1_pos = (rx->d1_pos == 0) ? DEC1_TAPS - 1 : rx->d1_pos - 1;
            rx->d1[rx->d1_pos].re = xr; rx->d1[rx->d1_pos].im = xi;
            rx->d1[rx->d1_pos + DEC1_TAPS] = rx->d1[rx->d1_pos];
            if (++rx->d1_phase < 5) continue;
            rx->d1_phase = 0;
            rx_cf32 y1 = fir_cplx_real(&rx->d1[rx->d1_pos], DEC1, DEC1_TAPS);

            float a;
            if (mode == RX_MODE_NFM) {
                if (!nfm32(rx, y1, &a)) continue;
            } else {
                /* DEC2: push, compute every 2nd */
                rx->d2_pos = (rx->d2_pos == 0) ? DEC2_TAPS - 1 : rx->d2_pos - 1;
                rx->d2[rx->d2_pos] = y1;
                rx->d2[rx->d2_pos + DEC2_TAPS] = y1;
                if (++rx->d2_phase < 2) continue;
                rx->d2_phase = 0;
                a = demod16(rx, fir_cplx_real(&rx->d2[rx->d2_pos], DEC2, DEC2_TAPS));
            }
            al = ar = audio_post(rx, nc, a);
        }
        if (out < cap) {
            left[out] = al;
            if (right) right[out] = ar;
            out++;
        }
    }
    return out;
}

size_t rx_process(rx_t *rx, const int16_t *lr, size_t frames, float *audio, size_t cap)
{
    return rx_process_stereo(rx, lr, frames, audio, NULL, cap);
}

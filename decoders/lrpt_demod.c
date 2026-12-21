/* lrpt_demod.c — see lrpt_demod.h */
#include "lrpt_demod.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979f

static float rrc(float t, float T, float b)
{
    float x = t / T;
    if (fabsf(x) < 1e-6f) return 1.0f - b + 4.0f * b / PI_F;
    if (fabsf(fabsf(x) - 1.0f / (4.0f * b)) < 1e-4f)
        return (b / sqrtf(2.0f)) * ((1.0f + 2.0f / PI_F) * sinf(PI_F / (4.0f * b)) + (1.0f - 2.0f / PI_F) * cosf(PI_F / (4.0f * b)));
    float num = sinf(PI_F * x * (1.0f - b)) + 4.0f * b * x * cosf(PI_F * x * (1.0f + b));
    float den = PI_F * x * (1.0f - (4.0f * b * x) * (4.0f * b * x));
    return num / den;
}

void lrpt_demod_reset(lrpt_demod_t *d)
{
    memset(d->xr, 0, sizeof d->xr); memset(d->xi, 0, sizeof d->xi);
    d->xpos = 0;
    memset(d->yr, 0, sizeof d->yr); memset(d->yi, 0, sizeof d->yi);
    d->ny = 0;
    d->pavg = 1.0f; d->gain = 1.0f; d->nsamp = 0;
    d->tau = 2.0f; d->th = d->th0; d->th_int = 0;
    d->z0r = d->z0i = d->z1r = d->z1i = 0;
    d->m = 0; d->have_pend = 0; d->pend_i = d->pend_q = 0;
    d->pc = 1.0f; d->ps = 0.0f; d->omega = 0; d->omega_base = 0; d->omega_i = 0;
    d->err_c_avg = 1.0f; d->evm = 1.0f;
    d->fpos = 0; d->fblocks = 0; d->fdec = 0; d->fdr = d->fdi = 0;
    memset(d->facc, 0, sizeof d->facc);
    d->coarse = 0; d->est_hz = 0; d->est_snr = 0;
}

float lrpt_demod_offset_hz(const lrpt_demod_t *d) { return (d->omega_base + d->omega_i) * d->rs / PI_F; }

/* in-place radix-2 FFT, N = LRPT_FFT_N */
static void fft_n(lrpt_demod_t *d)
{
    float *re = d->fre, *im = d->fim;
    const int N = LRPT_FFT_N;
    for (int i = 1, j = 0; i < N; i++) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= N; len <<= 1) {
        int step = N / len, half = len >> 1;
        for (int i = 0; i < N; i += len)
            for (int k = 0; k < half; k++) {
                float wr = d->tw_c[k * step], wi = -d->tw_s[k * step];
                int a = i + k, b = a + half;
                float xr = re[b] * wr - im[b] * wi, xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr; im[b] = im[a] - xi;
                re[a] += xr; im[a] += xi;
            }
    }
}

/* one block of the 4th-power signal is ready: accumulate, and after LRPT_FFT_AVG blocks look for the line */
static void coarse_block(lrpt_demod_t *d)
{
    const int N = LRPT_FFT_N;
    fft_n(d);
    for (int k = 0; k < N; k++) {                       /* Hann window in the frequency domain */
        int km = (k - 1) & (N - 1), kp = (k + 1) & (N - 1);
        float r = 0.5f * d->fre[k] - 0.25f * (d->fre[km] + d->fre[kp]);
        float i = 0.5f * d->fim[k] - 0.25f * (d->fim[km] + d->fim[kp]);
        d->facc[k] += r * r + i * i;
    }
    if (++d->fblocks < LRPT_FFT_AVG) return;
    d->fblocks = 0;
    /* line at 4 f: bins within +-4 * max_offset */
    const float fs2 = d->fs / 2.0f;                      /* the 4th-power signal runs at fs / 2 */
    const float bin_hz = fs2 / N;
    int w = (int)(4.0f * d->max_offset_hz / bin_hz);
    int best = 0; float bv = -1, sum = 0;
    for (int o = -w; o <= w; o++) {
        float v = d->facc[(o + N) & (N - 1)];
        sum += v;
        if (v > bv) { bv = v; best = o; }
    }
    float mean = sum / (float)(2 * w + 1);
    float snr = mean > 0 ? bv / mean : 0;
    float vm = d->facc[(best - 1 + N) & (N - 1)], vp = d->facc[(best + 1) & (N - 1)];
    float den = vm - 2 * bv + vp, frac = 0;
    if (den < 0) frac = 0.5f * (vm - vp) / den;
    float hz = ((float)best + frac) * bin_hz / 4.0f;
    d->est_snr = snr;
    memset(d->facc, 0, sizeof d->facc);
    if (snr >= 14.0f) {
        d->est_hz = hz;
        float target = PI_F * hz / d->rs;
        if (!d->coarse) { d->omega_base = target; d->omega_i = 0; }
        else {
            /* follow the estimate; what the Costas integrator had absorbed is folded in */
            d->omega_base += 0.6f * (target - d->omega_base);
            d->omega_i *= 0.5f;
        }
        d->coarse = 1;
    }
}

void lrpt_demod_set_tracking(lrpt_demod_t *d, int on) { d->tracking = on; }

void lrpt_demod_init(lrpt_demod_t *d, float fs, float rs, int oqpsk)
{
    memset(d, 0, sizeof *d);
    d->fs = fs; d->rs = rs; d->beta = 0.6f;
    d->oqpsk = oqpsk;
    d->soft_gain = 64.0f;
    d->kp_t = 0.02f;  d->ki_t = 0.0005f; d->kp_c = 0.08f;  d->ki_c = 0.003f;
    d->kp_t_trk = 0.006f; d->ki_t_trk = 0.00008f; d->kp_c_trk = 0.02f; d->ki_c_trk = 0.0004f;
    float T = fs / rs;                                  /* samples per symbol */
    float sum = 0;
    for (int n = 0; n < LRPT_TAPS; n++) { d->taps[n] = rrc((float)(n - LRPT_TAPS / 2), T, d->beta); sum += d->taps[n] * d->taps[n]; }
    float norm = 1.0f / sqrtf(sum);
    for (int n = 0; n < LRPT_TAPS; n++) d->taps[n] *= norm;
    d->th0 = T / 2.0f;
    d->max_offset_hz = 6000.0f;
    for (int k = 0; k < LRPT_FFT_N / 2; k++) {
        d->tw_c[k] = cosf(2.0f * PI_F * (float)k / (float)LRPT_FFT_N);
        d->tw_s[k] = sinf(2.0f * PI_F * (float)k / (float)LRPT_FFT_N);
    }
    lrpt_demod_reset(d);
}

static inline void cubic(const float *y, float mu, float *out)
{
    /* Lagrange 4-point through y[0..3] (at -1, 0, 1, 2), evaluated at mu in [0,1) between y[1] and y[2] */
    float c0 = -mu * (mu - 1.0f) * (mu - 2.0f) / 6.0f;
    float c1 = (mu + 1.0f) * (mu - 1.0f) * (mu - 2.0f) / 2.0f;
    float c2 = -(mu + 1.0f) * mu * (mu - 2.0f) / 2.0f;
    float c3 = (mu + 1.0f) * mu * (mu - 1.0f) / 6.0f;
    *out = c0 * y[0] + c1 * y[1] + c2 * y[2] + c3 * y[3];
}

static inline int8_t sat8(float v)
{
    return (int8_t)(v > 127.0f ? 127 : v < -127.0f ? -127 : (int)(v >= 0 ? v + 0.5f : v - 0.5f));
}

/* phasor *= exp(j*a), |a| < ~0.6 rad (Taylor to the 5th order: error < 1e-4), then a one-step renormalisation:
 * this replaces a sinf/cosf pair per strobe, which is the most expensive thing on a Cortex-M7 FPU */
static inline void rotate(lrpt_demod_t *d, float a)
{
    float a2 = a * a;
    float c = 1.0f - a2 * (0.5f - a2 * (1.0f / 24.0f));
    float s = a * (1.0f - a2 * ((1.0f / 6.0f) - a2 * (1.0f / 120.0f)));
    float nc = d->pc * c - d->ps * s, ns = d->ps * c + d->pc * s;
    float k = 1.5f - 0.5f * (nc * nc + ns * ns);
    d->pc = nc * k; d->ps = ns * k;
}

int lrpt_demod_push(lrpt_demod_t *d, const int16_t *iq, int nframes, int8_t *out, int out_max)
{
    int nout = 0;
    const int narrow = d->tracking || d->coarse;
    const float kp_t = narrow ? d->kp_t_trk : d->kp_t, ki_t = narrow ? d->ki_t_trk : d->ki_t;
    const float kp_c = narrow ? d->kp_c_trk : d->kp_c, ki_c = narrow ? d->ki_c_trk : d->ki_c;

    for (int n = 0; n < nframes; n++) {
        /* ---- matched filter ---- */
        {
            const float vr = iq[2 * n] * (1.0f / 32768.0f), vi = iq[2 * n + 1] * (1.0f / 32768.0f);
            d->xr[d->xpos] = d->xr[d->xpos + LRPT_TAPS] = vr;
            d->xi[d->xpos] = d->xi[d->xpos + LRPT_TAPS] = vi;
        }
        float ar = 0, ai = 0;
        {
            const float *pr = d->xr + d->xpos + LRPT_TAPS, *pi = d->xi + d->xpos + LRPT_TAPS;
            for (int k = 0; k < LRPT_TAPS; k++) { ar += d->taps[k] * pr[-k]; ai += d->taps[k] * pi[-k]; }
        }
        if (++d->xpos == LRPT_TAPS) d->xpos = 0;

        /* ---- AGC (power of the filtered signal) ---- */
        float p = ar * ar + ai * ai;
        float alpha = d->nsamp < 2000 ? 1.0f / (float)(d->nsamp + 8) : 0.0004f;
        d->nsamp++;
        d->pavg += alpha * (p - d->pavg);
        if ((d->nsamp & 15) == 0) d->gain = 1.0f / sqrtf(d->pavg + 1e-12f);

        {                                                  /* spectral estimator: (y^2)^2, 2:1 boxcar into the FFT block */
            float gr = ar * d->gain, gi = ai * d->gain;
            float qr = gr * gr - gi * gi, qi = 2.0f * gr * gi;
            float fr = qr * qr - qi * qi, fi = 2.0f * qr * qi;
            d->fdr += fr; d->fdi += fi;
            if (++d->fdec == 2) {
                d->fre[d->fpos] = 0.5f * d->fdr; d->fim[d->fpos] = 0.5f * d->fdi;
                d->fdr = d->fdi = 0; d->fdec = 0;
                if (++d->fpos == LRPT_FFT_N) { d->fpos = 0; coarse_block(d); }
            }
        }

        d->yr[0] = d->yr[1]; d->yr[1] = d->yr[2]; d->yr[2] = d->yr[3]; d->yr[3] = ar;
        d->yi[0] = d->yi[1]; d->yi[1] = d->yi[2]; d->yi[2] = d->yi[3]; d->yi[3] = ai;
        if (d->ny < 4) { d->ny++; continue; }

        /* ---- strobes between y[1] and y[2] ---- */
        d->tau -= 1.0f;
        while (d->tau < 1.0f) {
            float mu = d->tau < 0.0f ? 0.0f : d->tau;
            float zr, zi;
            cubic(d->yr, mu, &zr);
            cubic(d->yi, mu, &zi);
            zr *= d->gain; zi *= d->gain;
            /* derotate */
            float rr = zr * d->pc + zi * d->ps, ri = zi * d->pc - zr * d->ps;
            d->omega = d->omega_base + d->omega_i;
            rotate(d, d->omega);

            /* ---- timing error (Gardner) on the strobe triple z0, z1, (rr, ri) ---- */
            float et = 0; int have_et = 0;
            if (d->oqpsk) {
                if ((d->m & 1) == 0) et = d->z1r * (rr - d->z0r);          /* I rail: symbols on even strobes */
                else                 et = d->z1i * (ri - d->z0i);          /* Q rail: symbols on odd strobes */
                have_et = 1;
            } else if ((d->m & 1) == 0) {
                et = d->z1r * (rr - d->z0r) + d->z1i * (ri - d->z0i);
                have_et = 1;
            }
            d->z0r = d->z1r; d->z0i = d->z1i; d->z1r = rr; d->z1i = ri;

            float adj = 0;
            if (have_et) {
                if (et > 2.0f) et = 2.0f; else if (et < -2.0f) et = -2.0f;
                d->th_int -= ki_t * et;
                float lim = 3.0e-4f * d->th0;                 /* clock error: radio crystal + Doppler, well under 300 ppm */
                if (d->th_int > lim) d->th_int = lim; else if (d->th_int < -lim) d->th_int = -lim;
                adj = -kp_t * et;
            }
            d->tau += d->th0 + d->th_int + adj;

            /* ---- symbol pairing, carrier error ----
             * The carrier error is always taken from the pair (I at the even strobe, Q at the next odd strobe),
             * so the loops behave the same whatever q_lead is. q_lead only selects which strobes form the
             * output pair: after a 0/180 degree lock the pair is (even, next odd); after 90/270 it is (previous
             * odd, even) -- the caller tries both until frames decode. */
            int emit = 0, err = 0; float si = 0, sq = 0, ci = 0, cq = 0;
            if (d->oqpsk) {
                if ((d->m & 1) == 0) {
                    d->pend_i = rr;
                    if (d->q_lead && d->have_pend) { si = rr; sq = d->pend_q; emit = 1; }
                } else {
                    d->pend_q = ri; d->have_pend = 1;
                    ci = d->pend_i; cq = ri; err = 1;
                    if (!d->q_lead) { si = ci; sq = cq; emit = 1; }
                }
            } else if ((d->m & 1) == 0) { si = ci = rr; sq = cq = ri; emit = err = 1; }
            d->m++;

            if (err) {
                float ec = (ci > 0 ? 1.0f : -1.0f) * cq - (cq > 0 ? 1.0f : -1.0f) * ci;
                if (ec > 2.0f) ec = 2.0f; else if (ec < -2.0f) ec = -2.0f;
                d->omega_i += ki_c * ec;
                {   /* the integrator only trims the spectral estimate */
                    float lim = 0.02f;
                    if (d->omega_i > lim) d->omega_i = lim; else if (d->omega_i < -lim) d->omega_i = -lim;
                }
                rotate(d, kp_c * ec);
                d->err_c_avg += 0.002f * (fabsf(ec) - d->err_c_avg);
            }
            if (emit && nout + 2 <= out_max) {
                out[nout++] = sat8(si * d->soft_gain);
                out[nout++] = sat8(sq * d->soft_gain);
            }
        }
    }
    return nout;
}

/* horus_fsk.c — M-FSK demodulator for Project Horus telemetry.
 *
 * Ported from horusdemodlib (https://github.com/projecthorus/horusdemodlib,
 * commit 8cc43de5, 2026-07-30) src/fsk.c, the codec2 FSK modem:
 *   Copyright (C) 2016-2020 David Rowe; authors Brady O'Brien, David Rowe (and contributors).
 *   GNU LGPL-2.1. LGPL-2.1 section 3 lets a copy be distributed under the GNU
 *   GPL version 2 "or any later version"; this port is part of the Malahit-DSP
 *   open firmware and is distributed under the GNU GPL v3.
 *
 * Algorithm as upstream fsk_demod_core() (frame of Nsym symbols):
 *   1. tone estimation: Hann-windowed FFTs with 50 % overlap over the frame,
 *      |X| smoothed (tc 0.1) into Sf; either the M largest peaks (blanking
 *      +-0.75 Rs round each) or, with a known tone spacing, the best fit of a
 *      tone mask;
 *   2. each tone mixed to DC with a phase-continuous oscillator;
 *   3. integrate-and-dump over one symbol at P = 8 offsets per symbol;
 *   4. timing from the symbol-rate spectral line of sum |integrator|^2;
 *      the next frame takes N, N+Ts/2 or N-Ts/2 samples to follow the clock;
 *   5. per symbol: linear interpolation of the integrators at the timing
 *      estimate, largest tone wins; Eb/No from mean/std of the winner.
 * Changes (same results, much less RAM, real input):
 *   - input is real 8 kHz audio from a float ring (cubic resampling when the
 *     baud rate needs Fs = Rs*P*k != 8000), not a complex frame buffer;
 *   - real FFT (kiss_fftr), fixed Ndft = 1024; Sf keeps the positive half;
 *   - the mixer output is stored as block sums of Ts/P samples (the integrator
 *     windows start on block boundaries, so the sums are exact) instead of
 *     M * (N + 2 Ts) complex samples; integrators are summed on demand;
 *   - peak tones are refined by parabolic interpolation (upstream: bin centre);
 *   - mask estimator: every slot centred on its tone (upstream: slot 0 is one
 *     bin high);
 *   - after a decoded packet the tone spacing is remembered for ~30 s; a peak
 *     estimate that does not fit it (a split or missing tone during a burst)
 *     is replaced by the mask fit at that spacing;
 *   - an empty spectrum (silence) keeps the previous tone estimate;
 *   - no eye diagram, ppm, soft decisions or modulator.
 */
#include "horus_fsk.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "fft/kiss_fftr.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define NBIN (HFSK_NDFT / 2 + 1)

static int nsym_for(int Rs)
{
    int n = (Rs + 1) / 2;                /* ~0.5 s frames: 50 symbols at 100 Bd */
    if (n < 25) n = 25;
    if (n > 150) n = 150;
    return n;
}

static int k_for(int Rs)
{
    int k = (int)lrintf((float)HFSK_FS_IN / (float)(Rs * HFSK_P));
    return k < 1 ? 1 : k;
}

static int nb_for(int Rs)
{
    return (nsym_for(Rs) + 2) * HFSK_P;  /* (N + 2 Ts) / (Ts/P) */
}

size_t hfsk_mem_bytes(int M, int Rs)
{
    return sizeof(float) * NBIN + sizeof(float) * 2 * (size_t)M * (size_t)nb_for(Rs);
}

size_t hfsk_fft_mem_bytes(void)
{
    size_t len = 0;
    kiss_fftr_alloc(HFSK_NDFT, 0, NULL, &len);
    return len + sizeof(float) * HFSK_NDFT * 2 + sizeof(kiss_fft_cpx) * NBIN;
}

int hfsk_fft_init(hfsk_fft_t *f)
{
    memset(f, 0, sizeof *f);
    f->cfg = kiss_fftr_alloc(HFSK_NDFT, 0, NULL, NULL);
    f->in = malloc(sizeof(float) * HFSK_NDFT);
    f->hann = malloc(sizeof(float) * HFSK_NDFT);
    f->out = malloc(sizeof(kiss_fft_cpx) * NBIN);
    if (!f->cfg || !f->in || !f->hann || !f->out) { hfsk_fft_free(f); return -1; }
    for (int i = 0; i < HFSK_NDFT; i++)
        f->hann[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)(HFSK_NDFT - 1));
    return 0;
}

void hfsk_fft_free(hfsk_fft_t *f)
{
    free(f->cfg); free(f->in); free(f->hann); free(f->out);
    memset(f, 0, sizeof *f);
}

void hfsk_reset(hfsk_t *d, uint32_t ipos)
{
    memset(d->Sf, 0, sizeof(float) * NBIN);
    memset(d->blk, 0, sizeof(float) * 2 * (size_t)d->M * (size_t)d->NB);
    for (int m = 0; m < 4; m++) { d->phi_re[m] = 1.0f; d->phi_im[m] = 0.0f; d->f_est[m] = 0.0f; }
    d->snr_est = 0.0f;
    d->norm_rx_timing = 0.0f;
    d->nin = d->N;
    d->ipos = ipos;
    d->frac = 0.0f;
    d->frames = 0;
    d->learn_sp = 0.0f;
    d->learn_frame = 0;
}

int hfsk_init(hfsk_t *d, int M, int Rs, int tone_spacing, int fmin_hz, int fmax_hz)
{
    memset(d, 0, sizeof *d);
    if ((M != 2 && M != 4) || Rs < 50 || Rs > 600) return -1;
    d->M = M;
    d->Rs = Rs;
    d->P = HFSK_P;
    d->k = k_for(Rs);
    d->Fs = Rs * HFSK_P * d->k;
    d->Ts = HFSK_P * d->k;
    d->Nsym = nsym_for(Rs);
    d->N = d->Ts * d->Nsym;
    d->Nbits = M == 2 ? d->Nsym : 2 * d->Nsym;
    d->NB = nb_for(Rs);
    d->r = (float)HFSK_FS_IN / (float)d->Fs;
    d->direct = d->Fs == HFSK_FS_IN;
    d->tone_spacing = tone_spacing > 0 ? tone_spacing : 0;
    d->est_min = fmin_hz > 0 ? fmin_hz : 0;
    d->est_max = fmax_hz > d->est_min ? fmax_hz : HFSK_FS_IN / 2;
    d->est_space = (int)(0.75f * (float)Rs);
    d->Sf = malloc(sizeof(float) * NBIN);
    d->blk = malloc(sizeof(float) * 2 * (size_t)M * (size_t)d->NB);
    if (!d->Sf || !d->blk) { hfsk_free(d); return -1; }
    hfsk_reset(d, 1);                    /* start at 1: the cubic resampler reads one sample back */
    return 0;
}

void hfsk_free(hfsk_t *d)
{
    free(d->Sf); free(d->blk);
    d->Sf = NULL; d->blk = NULL;
}

uint32_t hfsk_need(const hfsk_t *d)
{
    if (d->direct) return (uint32_t)d->nin;
    return (uint32_t)ceilf(d->frac + (float)d->nin * d->r) + 3u;
}

/* sample j of the current frame (demod rate) */
static inline float frame_sample(const hfsk_t *d, const float *ring, uint32_t mask, int j)
{
    if (d->direct) return ring[(d->ipos + (uint32_t)j) & mask];
    float x = d->frac + (float)j * d->r;
    int i = (int)x;
    float t = x - (float)i;
    uint32_t b = d->ipos + (uint32_t)i;
    float y0 = ring[(b - 1u) & mask], y1 = ring[b & mask];
    float y2 = ring[(b + 1u) & mask], y3 = ring[(b + 2u) & mask];
    /* Catmull-Rom */
    float a = -0.5f * y0 + 1.5f * y1 - 1.5f * y2 + 0.5f * y3;
    float bq = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
    float c = -0.5f * y0 + 0.5f * y2;
    return ((a * t + bq) * t + c) * t + y1;
}

/* method 1 (upstream): the M largest peaks of Sf, blanking +-0.75 Rs round each;
 * parabolic refinement; ascending. False on an empty spectrum. */
static bool peak_est(const hfsk_t *d, float *s, float binhz, int st, int en, float *fe)
{
    const int M = d->M;
    const float *Sf = d->Sf;
    memcpy(s, Sf, sizeof(float) * NBIN);
    int f_zero = (int)((float)d->est_space / binhz);
    for (int m = 0; m < M; m++) {
        float mx = 0.0f;
        int imax = -1;
        for (int j = st; j < en; j++)
            if (s[j] > mx) { mx = s[j]; imax = j; }
        if (imax < 0) return false;
        float a = Sf[imax - 1], b = Sf[imax], c = Sf[imax + 1];
        float den = a - 2.0f * b + c, dlt = 0.0f;
        if (den < 0.0f) dlt = 0.5f * (a - c) / den;
        if (dlt > 0.5f) dlt = 0.5f;
        if (dlt < -0.5f) dlt = -0.5f;
        fe[m] = ((float)imax + dlt) * binhz;
        int lo = imax - f_zero, hi = imax + f_zero;
        if (lo < 0) lo = 0;
        if (hi > NBIN) hi = NBIN;
        for (int j = lo; j < hi; j++) s[j] = 0.0f;
    }
    for (int i = 1; i < M; i++)
        for (int j = i; j > 0 && fe[j] < fe[j - 1]; j--) { float t = fe[j]; fe[j] = fe[j - 1]; fe[j - 1] = t; }
    return true;
}

/* method 2 (upstream "mask"): slide 3-bin slots at the known spacing over Sf
 * and take the best sum. Upstream centres slot 0 one bin above the reported
 * tone 0 (its slots m >= 1 sit on the reported tones); here every slot is
 * centred on its reported tone. */
static bool mask_est(const hfsk_t *d, float binhz, int st, int en, float spacing, float *fe)
{
    const int M = d->M;
    const float *Sf = d->Sf;
    int c[4] = {0, 0, 0, 0};
    for (int m = 1; m < M; m++) c[m] = (int)lrintf((float)m * spacing / binhz);
    int b_max = -1;
    float corr_max = 0.0f;
    if (st < 1) st = 1;
    for (int b = st; b + c[M - 1] + 1 < en; b++) {
        float corr = 0.0f;
        for (int m = 0; m < M; m++) corr += Sf[b + c[m] - 1] + Sf[b + c[m]] + Sf[b + c[m] + 1];
        if (corr > corr_max) { corr_max = corr; b_max = b; }
    }
    if (b_max < 0) return false;
    for (int m = 0; m < M; m++) fe[m] = (float)b_max * binhz + (float)m * spacing;
    return true;
}

void hfsk_learn_spacing(hfsk_t *d, float spacing)
{
    d->learn_sp = spacing;
    d->learn_frame = d->frames;
}

static void freq_est(hfsk_t *d, hfsk_fft_t *f, const float *ring, uint32_t mask)
{
    const int Ndft = HFSK_NDFT, M = d->M;
    const float binhz = (float)d->Fs / (float)Ndft;
    kiss_fft_cpx *out = (kiss_fft_cpx *)f->out;
    float *Sf = d->Sf;
    int numffts = d->nin / (Ndft / 2) - 1;

    for (int j = 0; j < numffts; j++) {
        int a = j * Ndft / 2;
        for (int i = 0; i < Ndft; i++) f->in[i] = f->hann[i] * frame_sample(d, ring, mask, a + i);
        kiss_fftr((kiss_fftr_cfg)f->cfg, f->in, out);
        for (int i = 0; i < NBIN; i++)
            Sf[i] = Sf[i] * 0.9f + sqrtf(out[i].r * out[i].r + out[i].i * out[i].i) * 0.1f;
    }

    int st = (int)((float)d->est_min / binhz);
    int en = (int)((float)d->est_max / binhz);
    if (st < 1) st = 1;
    if (en > NBIN - 1) en = NBIN - 1;
    if (en <= st) return;

    float fe[4];
    float sp_learn = (d->learn_sp > 0.0f && d->frames - d->learn_frame < HFSK_LEARN_FRAMES) ? d->learn_sp : 0.0f;
    if (d->tone_spacing > 0) {
        if (!mask_est(d, binhz, st, en, (float)d->tone_spacing, fe)) return;
    } else {
        if (!peak_est(d, (float *)f->out, binhz, st, en, fe)) return;   /* scratch: FFTs are done */
        /* Peaks of a short FSK burst can split or miss a tone (upstream
         * behaviour). Within HFSK_LEARN_FRAMES of a decoded packet, a peak set
         * that does not fit its spacing is replaced by the mask fit at the
         * learned spacing; a self-consistent set (equal gaps, e.g. another
         * payload) is always accepted. */
        if (sp_learn > 0.0f) {
            float g = (fe[M - 1] - fe[0]) / (float)(M - 1);
            bool equal = true;
            for (int m = 1; m < M; m++) {
                float gm = fe[m] - fe[m - 1];
                if (fabsf(gm - g) > 0.15f * g) equal = false;
            }
            bool fits = fabsf(g - sp_learn) < 0.15f * sp_learn;
            if (M == 2 ? !fits : !equal) {
                float fm[4];
                if (mask_est(d, binhz, st, en, sp_learn, fm)) memcpy(fe, fm, sizeof fm);
            }
        }
    }
    for (int m = 0; m < M; m++) d->f_est[m] = fe[m];
}

void hfsk_demod(hfsk_t *d, hfsk_fft_t *f, const float *ring, uint32_t mask, uint8_t *bits)
{
    const int M = d->M, P = d->P, Ts = d->Ts, nsym = d->Nsym, nin = d->nin, NB = d->NB;
    const int bl = Ts / P;               /* samples per block */
    const int nshift = nin / bl;         /* nin is always a multiple of Ts/2, so of bl */

    freq_est(d, f, ring, mask);

    /* shift block memory, mix the new samples down and sum them into blocks */
    for (int m = 0; m < M; m++) {
        float *b = d->blk + 2 * m * NB;
        memmove(b, b + 2 * nshift, sizeof(float) * 2 * (size_t)(NB - nshift));
        float w = 2.0f * (float)M_PI * d->f_est[m] / (float)d->Fs;
        float dre = cosf(w), dim = sinf(w);
        float pre = d->phi_re[m], pim = d->phi_im[m];
        int j = 0;
        for (int k = NB - nshift; k < NB; k++) {
            float are = 0.0f, aim = 0.0f;
            for (int s = 0; s < bl; s++, j++) {
                float t = pre * dre - pim * dim;
                pim = pre * dim + pim * dre;
                pre = t;
                float x = frame_sample(d, ring, mask, j);
                are += x * pre;          /* x * conj(phi) */
                aim -= x * pim;
            }
            b[2 * k] = are;
            b[2 * k + 1] = aim;
        }
        float mag = sqrtf(pre * pre + pim * pim);
        d->phi_re[m] = pre / mag;
        d->phi_im[m] = pim / mag;
    }

    /* advance the read position */
    if (d->direct) {
        d->ipos += (uint32_t)nin;
    } else {
        float x = d->frac + (float)nin * d->r;
        int adv = (int)x;
        d->ipos += (uint32_t)adv;
        d->frac = x - (float)adv;
    }

    /* fine timing: symbol-rate line of sum_m |f_int|^2 */
    static const float ct[HFSK_P] = {1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f};
    static const float stb[HFSK_P] = {0.0f, 0.70710678f, 1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f};
    float tre = 0.0f, tim = 0.0f;
    for (int i = 0; i < (nsym + 1) * P; i++) {
        float ft1 = 0.0f;
        for (int m = 0; m < M; m++) {
            const float *b = d->blk + 2 * m * NB + 2 * i;
            float re = 0.0f, im = 0.0f;
            for (int q = 0; q < P; q++) { re += b[2 * q]; im += b[2 * q + 1]; }
            ft1 += re * re + im * im;
        }
        tre += ft1 * ct[i % HFSK_P];
        tim += ft1 * stb[i % HFSK_P];
    }
    if (isnan(tre) || isnan(tim)) return;
    float norm_rx_timing = atan2f(tim, tre) / (2.0f * (float)M_PI);
    float rx_timing = norm_rx_timing * (float)P;
    d->norm_rx_timing = norm_rx_timing;
    if (norm_rx_timing > 0.25f) d->nin = d->N + Ts / 2;
    else if (norm_rx_timing < -0.25f) d->nin = d->N - Ts / 2;
    else d->nin = d->N;

    int low = (int)floorf(rx_timing), high = (int)ceilf(rx_timing);
    float fract = rx_timing - (float)low;
    float meanebno = 0.0f, stdebno = 0.0f;

    for (int i = 0; i < nsym; i++) {
        int st = (i + 1) * P;
        float tmax[4], mx = -1.0f;
        int sym = 0;
        for (int m = 0; m < M; m++) {
            const float *bl0 = d->blk + 2 * m * NB + 2 * (st + low);
            const float *bh0 = d->blk + 2 * m * NB + 2 * (st + high);
            float lr = 0, li = 0, hr = 0, hi = 0;
            for (int q = 0; q < P; q++) {
                lr += bl0[2 * q]; li += bl0[2 * q + 1];
                hr += bh0[2 * q]; hi += bh0[2 * q + 1];
            }
            float re = (1.0f - fract) * lr + fract * hr, im = (1.0f - fract) * li + fract * hi;
            tmax[m] = re * re + im * im;
            if (tmax[m] > mx) { mx = tmax[m]; sym = m; }
        }
        if (M == 2) {
            bits[i] = (uint8_t)(sym == 1);
        } else {
            bits[2 * i] = (uint8_t)((sym >> 1) & 1);
            bits[2 * i + 1] = (uint8_t)(sym & 1);
        }
        stdebno += mx;
        meanebno += sqrtf(mx);
    }
    meanebno /= (float)nsym;
    stdebno = stdebno / (float)nsym - meanebno * meanebno;
    stdebno = stdebno > 0.0f ? sqrtf(stdebno) : 0.0f;
    float ebno = -6.0f + 20.0f * log10f((1e-6f + meanebno) / (1e-6f + stdebno));
    d->snr_est = 0.5f * d->snr_est + 0.5f * ebno;
    int hix = (int)(d->frames % HFSK_HIST);
    for (int m = 0; m < 4; m++) d->hist_f[hix][m] = d->f_est[m];
    d->hist_ebno[hix] = ebno;
    d->frames++;
}

static float snr_offset(const hfsk_t *d)
{
    return 10.0f * log10f((float)d->Rs * (d->M == 4 ? 2.0f : 1.0f) / 3000.0f);
}

void hfsk_span_stats(const hfsk_t *d, int lo, int hi, float tones[4], float *snr3k)
{
    int avail = d->frames < HFSK_HIST ? (int)d->frames : HFSK_HIST;
    if (lo < 0) lo = 0;
    if (hi > avail - 1) hi = avail - 1;
    if (hi < lo) {                       /* no history: current values */
        for (int m = 0; m < 4; m++) tones[m] = d->f_est[m];
        *snr3k = hfsk_snr3k(d);
        return;
    }
    float t[4] = {0, 0, 0, 0}, e = 0.0f;
    for (int a = lo; a <= hi; a++) {
        int ix = (int)((d->frames - 1u - (uint32_t)a) % HFSK_HIST);
        for (int m = 0; m < 4; m++) t[m] += d->hist_f[ix][m];
        e += d->hist_ebno[ix];
    }
    float n = (float)(hi - lo + 1);
    for (int m = 0; m < 4; m++) tones[m] = t[m] / n;
    *snr3k = e / n + snr_offset(d);
}

float hfsk_snr3k(const hfsk_t *d)
{
    return d->snr_est + snr_offset(d);
}

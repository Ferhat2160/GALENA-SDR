/* ap_cnr.c — Cooee NR network. See ap_cnr.h and tools/nr_train/stream_ref.py. */
#include "ap_cnr.h"
#include "fft/kiss_fftr.h"
#include <math.h>
#include <string.h>
#if defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>
#endif

typedef struct { const int8_t *q; const float *s, *b; int rows, cols; } cnr_lin_t;
typedef struct { const float *w, *b; } cnr_ln_t;
typedef struct {
    cnr_ln_t t_ln; cnr_lin_t t_ih, t_hh, t_fc;          /* time GRU (shared by the bands) */
    cnr_ln_t b_ln;
#if CNR_MIX_CONV
    cnr_lin_t b_conv;                                   /* 3-band convolution, input [y(k-1) y(k) y(k+1)] */
#else
    cnr_lin_t b_ih[2], b_hh[2], b_fc;                   /* band GRU, forward and reverse */
#endif
} cnr_block_t;

#include "ap_cnr_q8.h"

static const int k_widths[CNR_K] = CNR_WIDTHS;

/* scratch (about 22 KB) in ITCM on the radio: DTCM is full, and AXI SRAM is the heap the
 * big decoders need (FT8 takes 328 KB of it in one piece) */
#if defined(__arm__)
#define CNR_RAM __attribute__((section(".itcm_bss")))
#else
#define CNR_RAM
#endif
#define XMAX 128                          /* longest matrix input */
#define GMAX (3 * (CNR_N > CNR_BH ? CNR_N : CNR_BH))
_Static_assert(3 * CNR_N <= XMAX && 2 * CNR_BH <= XMAX, "XMAX");
_Static_assert(CNR_N % 4 == 0 && CNR_BH % 2 == 0, "linear_k and layer_norm take multiples of 4");

/* tanh by table and linear interpolation over -8..8 (step 1/32, |error| < 1e-4: no
 * divide, which costs 14 cycles on the M7); sigmoid from it */
#define TH_N 512
static float th_tab[TH_N + 2] CNR_RAM;   /* ITCM: DTCM is full */
static void th_init(void)
{
    for (int i = 0; i <= TH_N + 1; ++i) th_tab[i] = tanhf(-8.0f + (float)i * (16.0f / TH_N));
}
static inline float th(float x)
{
    /* branch free: clamp (VMAXNM / VMINNM), then the table; th_tab[TH_N + 1] = tanh(8 + 1/32)
     * covers the top end, and a NaN lands on the clamp's other operand */
    float u = fmaxf(0.0f, fminf((x + 8.0f) * (TH_N / 16.0f), (float)TH_N));
    int i = (int)u;
    float f = u - (float)i;
    float a = th_tab[i];
    return a + f * (th_tab[i + 1] - a);
}
static inline float sg(float x) { return 0.5f + 0.5f * th(0.5f * x); }

/* float to int16 at full scale: truncation (the M7's plain VCVT; the bias is half an
 * LSB of 32767, far below the int8 weights' error) */
static inline int16_t q16(float v) { return (int16_t)(int32_t)v; }

/* n a multiple of 4: four partial sums, so the adds do not wait on each other */
static void layer_norm(const float *restrict x, const cnr_ln_t *p, int n, float *restrict y)
{
    float m0 = 0.0f, m1 = 0.0f, m2 = 0.0f, m3 = 0.0f;
    for (int i = 0; i < n; i += 4) { m0 += x[i]; m1 += x[i + 1]; m2 += x[i + 2]; m3 += x[i + 3]; }
    const float m = ((m0 + m1) + (m2 + m3)) / (float)n;
    float v0 = 0.0f, v1 = 0.0f, v2 = 0.0f, v3 = 0.0f;
    for (int i = 0; i < n; i += 4) {
        float d0 = x[i] - m, d1 = x[i + 1] - m, d2 = x[i + 2] - m, d3 = x[i + 3] - m;
        v0 += d0 * d0; v1 += d1 * d1; v2 += d2 * d2; v3 += d3 * d3;
    }
    const float k = 1.0f / sqrtf(((v0 + v1) + (v2 + v3)) / (float)n + 1e-5f);
    const float *restrict w = p->w, *restrict b = p->b;
    for (int i = 0; i < n; ++i) y[i] = (x[i] - m) * k * w[i] + b[i];
}

/* y = W x + b: W int8 with a scale per row; x quantised to int16 with one scale; exact
 * int32 sums (on the M7 two multiply-adds per SMLAD). As ap_hamnoise_net.c. */
static void linear(const cnr_lin_t *L, const float *x, float *y)
{
    const int rows = L->rows, cols = L->cols;
    int16_t xq[XMAX];
    float mx = 0.0f;
    for (int c = 0; c < cols; ++c) { float a = fabsf(x[c]); if (a > mx) mx = a; }
    if (!(mx > 0.0f)) { for (int r = 0; r < rows; ++r) y[r] = L->b[r]; return; }
    const float inv = 32767.0f / mx, sx = mx / 32767.0f;
    for (int c = 0; c < cols; ++c) xq[c] = q16(x[c] * inv);
    const int n4 = cols & ~3;
#if defined(__ARM_FEATURE_DSP)
    uint32_t P[XMAX / 2];
    for (int g = 0; g < n4 / 4; ++g) {
        P[2 * g]     = (uint16_t)xq[4 * g]     | (uint32_t)(uint16_t)xq[4 * g + 2] << 16;
        P[2 * g + 1] = (uint16_t)xq[4 * g + 1] | (uint32_t)(uint16_t)xq[4 * g + 3] << 16;
    }
#endif
    for (int r = 0; r < rows; ++r) {
        const int8_t *w = L->q + r * cols;
        int32_t acc = 0;
#if defined(__ARM_FEATURE_DSP)
        for (int g = 0; g < n4 / 4; ++g) {
            uint32_t wv;
            memcpy(&wv, w + 4 * g, 4);
            acc = __smlad(__sxtb16(wv), P[2 * g], acc);
            acc = __smlad(__sxtb16((wv >> 8) | (wv << 24)), P[2 * g + 1], acc);
        }
#else
        for (int c = 0; c < n4; ++c) acc += w[c] * xq[c];
#endif
        for (int c = n4; c < cols; ++c) acc += w[c] * xq[c];
        y[r] = L->s[r] * sx * (float)acc + L->b[r];
    }
}

CNR_RAM static float win[CNR_NFFT];             /* sqrt-Hann, filled by ap_cnr_init */

/* Y[v] = W X[v] + b for nv vectors that share the weights (the bands): each weight word
 * is loaded and unpacked once for four vectors. cols must be a multiple of 4. */
static int linear_k_rows_only;           /* nrbench: skip the packing (input as last time) */
static void linear_k(const cnr_lin_t *L, const float *X, int ldx, float *Y, int ldy, int nv)
{
    static uint32_t P[CNR_K][XMAX / 2] __attribute__((aligned(8)));  /* DTCM: read for every row; per vector, int16 pairs as linear() packs them */
    CNR_RAM static float sx[CNR_K];
    const int rows = L->rows, cols = L->cols, ng = cols / 4;
    for (int v = 0; v < nv && !linear_k_rows_only; ++v) {
        const float *x = X + v * ldx;
        float x0 = 0.0f, x1 = 0.0f, x2 = 0.0f, x3 = 0.0f;
        for (int c = 0; c < cols; c += 4) {
            x0 = fmaxf(x0, fabsf(x[c])); x1 = fmaxf(x1, fabsf(x[c + 1]));
            x2 = fmaxf(x2, fabsf(x[c + 2])); x3 = fmaxf(x3, fabsf(x[c + 3]));
        }
        const float mx = fmaxf(fmaxf(x0, x1), fmaxf(x2, x3));
        const float inv = mx > 0.0f ? 32767.0f / mx : 0.0f;
        sx[v] = mx / 32767.0f;
        for (int g = 0; g < ng; ++g) {
            int16_t q[4];
            for (int j = 0; j < 4; ++j) q[j] = q16(x[4 * g + j] * inv);
            P[v][2 * g]     = (uint16_t)q[0] | (uint32_t)(uint16_t)q[2] << 16;
            P[v][2 * g + 1] = (uint16_t)q[1] | (uint32_t)(uint16_t)q[3] << 16;
        }
    }
    for (int r = 0; r < rows; ++r) {
        const int8_t *w = L->q + r * cols;
        const float s = L->s[r], b = L->b[r];
        int v = 0;
        for (; v + 4 <= nv; v += 4) {
            int32_t a0 = 0, a1 = 0, a2 = 0, a3 = 0;
#if defined(__ARM_FEATURE_DSP)
            /* four vectors at fixed offsets from one pointer, software pipelined: each
             * weight word is unpacked once (SXTB16) for 8 SMLADs (16 multiply-adds), the
             * activation pairs come by LDRD two instructions ahead of their use */
            _Static_assert(XMAX == 128, "the offsets below are XMAX / 2 words apart");
            if (ng > 0) {
                const uint32_t *pp = P[v];
                const int8_t *wp = w;
                int cnt = ng;
                uint32_t e, o, t0, t1, t2, t3;
                __asm volatile(
                    "1:\n\t"
                    "ldr    %[e], [%[wp]], #4\n\t"
                    "ldrd   %[t0], %[t1], [%[pp], #0]\n\t"
                    "ldrd   %[t2], %[t3], [%[pp], #256]\n\t"
                    "sxtb16 %[o], %[e], ror #8\n\t"
                    "sxtb16 %[e], %[e]\n\t"
                    "smlad  %[a0], %[e], %[t0], %[a0]\n\t"
                    "smlad  %[a1], %[e], %[t2], %[a1]\n\t"
                    "smlad  %[a0], %[o], %[t1], %[a0]\n\t"
                    "smlad  %[a1], %[o], %[t3], %[a1]\n\t"
                    "ldrd   %[t0], %[t1], [%[pp], #512]\n\t"
                    "ldrd   %[t2], %[t3], [%[pp], #768]\n\t"
                    "adds   %[pp], %[pp], #8\n\t"
                    "smlad  %[a2], %[e], %[t0], %[a2]\n\t"
                    "smlad  %[a3], %[e], %[t2], %[a3]\n\t"
                    "smlad  %[a2], %[o], %[t1], %[a2]\n\t"
                    "smlad  %[a3], %[o], %[t3], %[a3]\n\t"
                    "subs   %[n], %[n], #1\n\t"
                    "bne    1b\n\t"
                    : [a0] "+r" (a0), [a1] "+r" (a1), [a2] "+r" (a2), [a3] "+r" (a3),
                      [pp] "+r" (pp), [wp] "+r" (wp), [n] "+r" (cnt),
                      [e] "=&r" (e), [o] "=&r" (o), [t0] "=&r" (t0), [t1] "=&r" (t1), [t2] "=&r" (t2), [t3] "=&r" (t3)
                    :
                    : "cc", "memory");
            }
#else
            const uint32_t *p0 = P[v], *p1 = P[v + 1], *p2 = P[v + 2], *p3 = P[v + 3];
            for (int g = 0; g < ng; ++g) {
                const int8_t *wb = w + 4 * g;
                const uint32_t *pp[4] = { p0, p1, p2, p3 };
                int32_t *aa[4] = { &a0, &a1, &a2, &a3 };
                for (int j = 0; j < 4; ++j) {
                    uint32_t e = pp[j][2 * g], o = pp[j][2 * g + 1];
                    *aa[j] += wb[0] * (int16_t)e + wb[2] * (int16_t)(e >> 16) + wb[1] * (int16_t)o + wb[3] * (int16_t)(o >> 16);
                }
            }
#endif
            Y[v * ldy + r] = s * sx[v] * (float)a0 + b;
            Y[(v + 1) * ldy + r] = s * sx[v + 1] * (float)a1 + b;
            Y[(v + 2) * ldy + r] = s * sx[v + 2] * (float)a2 + b;
            Y[(v + 3) * ldy + r] = s * sx[v + 3] * (float)a3 + b;
        }
        for (; v < nv; ++v) {
            int32_t a0 = 0;
            for (int g = 0; g < ng; ++g) {
                const int8_t *wb = w + 4 * g;
                uint32_t e = P[v][2 * g], o = P[v][2 * g + 1];
                a0 += wb[0] * (int16_t)e + wb[2] * (int16_t)(e >> 16) + wb[1] * (int16_t)o + wb[3] * (int16_t)(o >> 16);
            }
            Y[v * ldy + r] = s * sx[v] * (float)a0 + b;
        }
    }
}

/* the GRU update from precomputed input and hidden gate sums (PyTorch order r, z, n) */
static void gru_update(const float *restrict gi, const float *restrict gh, float *restrict h, int H)
{
    for (int i = 0; i < H; ++i) {
        float r = sg(gi[i] + gh[i]);
        float z = sg(gi[H + i] + gh[H + i]);
        float n = th(gi[2 * H + i] + r * gh[2 * H + i]);
        h[i] = (1.0f - z) * n + z * h[i];
    }
}

int ap_cnr_init(ap_cnr_t *c)
{
    memset(c, 0, sizeof *c);
    size_t len = sizeof c->fft_mem[0];
    c->fwd = kiss_fftr_alloc(CNR_NFFT, 0, c->fft_mem[0], &len);
    len = sizeof c->fft_mem[1];
    c->inv = kiss_fftr_alloc(CNR_NFFT, 1, c->fft_mem[1], &len);
    if (!c->fwd || !c->inv) return -1;
    th_init();
    for (int n = 0; n < CNR_NFFT; ++n) win[n] = sinf((float)M_PI * (float)n / CNR_NFFT);   /* sqrt-Hann */
    ap_cnr_reset(c);
    return 0;
}

void ap_cnr_reset(ap_cnr_t *c)
{
    memset(c->inbuf, 0, sizeof c->inbuf);
    memset(c->ola, 0, sizeof c->ola);
    memset(c->ht, 0, sizeof c->ht);
    c->num = c->den = 0.0f;
    memset(c->out, 0, sizeof c->out);
    c->step = CNR_STEPS;                                           /* nothing in progress */
}

/* slice 0: the frame's spectrum, the level normaliser, the band encoders */
static void s_analyse(ap_cnr_t *c)
{
    CNR_RAM static float f[XMAX], t[XMAX];       /* scratch kept off the interrupt stack */
    CNR_RAM static float fr[CNR_NFFT];
    for (int n = 0; n < CNR_NFFT; ++n) fr[n] = c->inbuf[n] * win[n];
    kiss_fftr((kiss_fftr_cfg)c->fwd, fr, (kiss_fft_cpx *)c->X);
    const float *X = c->X;

    /* one-pole means of the frame power and of 1 */
    float e = 0.0f;
    for (int i = 0; i < CNR_NBIN; ++i) e += X[2 * i] * X[2 * i] + X[2 * i + 1] * X[2 * i + 1];
    e /= (float)CNR_NBIN;
    const float a = expf(-1.0f / CNR_NORM_TAU_FRAMES);
    c->num = a * c->num + e; c->den = a * c->den + 1.0f;
    const float kn = 1.0f / sqrtf(c->num / c->den + 1e-10f);

    /* band encoders on the compressed spectrum Xn / sqrt(|Xn|), re then im */
    for (int k = 0, o = 0; k < CNR_K; o += k_widths[k], ++k) {
        const int w = k_widths[k];
        for (int i = 0; i < w; ++i) {
            float re = X[2 * (o + i)] * kn, im = X[2 * (o + i) + 1] * kn;
            float m = 1.0f / sqrtf(sqrtf(re * re + im * im) + 1e-8f);
            f[i] = re * m; f[w + i] = im * m;
        }
        linear(&k_enc[k], f, t);
        layer_norm(t, &k_enc_ln[k], CNR_N, c->z[k]);
    }
}

CNR_RAM static float s_gi[2][CNR_K][GMAX], s_gh[CNR_K][GMAX];   /* gate sums for all bands */
CNR_RAM static float s_y[CNR_K][CNR_N];

static void s_time(ap_cnr_t *c, int b)
{
    const cnr_block_t *B = &k_blk[b];
    for (int k = 0; k < CNR_K; ++k) layer_norm(c->z[k], &B->t_ln, CNR_N, s_y[k]);
    linear_k(&B->t_ih, &s_y[0][0], CNR_N, &s_gi[0][0][0], GMAX, CNR_K);
    linear_k(&B->t_hh, &c->ht[b][0][0], CNR_N, &s_gh[0][0], GMAX, CNR_K);
    for (int k = 0; k < CNR_K; ++k) gru_update(s_gi[0][k], s_gh[k], c->ht[b][k], CNR_N);
    linear_k(&B->t_fc, &c->ht[b][0][0], CNR_N, &s_y[0][0], CNR_N, CNR_K);
    for (int k = 0; k < CNR_K; ++k) for (int i = 0; i < CNR_N; ++i) c->z[k][i] += s_y[k][i];
}

#if CNR_MIX_CONV
static void s_band(ap_cnr_t *c, int b)
{
    CNR_RAM static float cat[CNR_K][3 * CNR_N];
    const cnr_block_t *B = &k_blk[b];
    for (int k = 0; k < CNR_K; ++k) layer_norm(c->z[k], &B->b_ln, CNR_N, s_y[k]);
    for (int k = 0; k < CNR_K; ++k) {
        if (k > 0) memcpy(cat[k], s_y[k - 1], sizeof s_y[0]); else memset(cat[k], 0, sizeof s_y[0]);
        memcpy(cat[k] + CNR_N, s_y[k], sizeof s_y[0]);
        if (k + 1 < CNR_K) memcpy(cat[k] + 2 * CNR_N, s_y[k + 1], sizeof s_y[0]); else memset(cat[k] + 2 * CNR_N, 0, sizeof s_y[0]);
    }
    linear_k(&B->b_conv, &cat[0][0], 3 * CNR_N, &s_y[0][0], CNR_N, CNR_K);
    for (int k = 0; k < CNR_K; ++k) for (int i = 0; i < CNR_N; ++i) c->z[k][i] += s_y[k][i];
}
#else
static void s_band(ap_cnr_t *c, int b)
{
    CNR_RAM static float hb[CNR_K][2 * CNR_BH], gh[GMAX];   /* forward | reverse states per band */
    const cnr_block_t *B = &k_blk[b];
    for (int k = 0; k < CNR_K; ++k) layer_norm(c->z[k], &B->b_ln, CNR_N, s_y[k]);
    linear_k(&B->b_ih[0], &s_y[0][0], CNR_N, &s_gi[0][0][0], GMAX, CNR_K);
    linear_k(&B->b_ih[1], &s_y[0][0], CNR_N, &s_gi[1][0][0], GMAX, CNR_K);
    float h[CNR_BH];
    memset(h, 0, sizeof h);
    for (int k = 0; k < CNR_K; ++k) {
        linear(&B->b_hh[0], h, gh); gru_update(s_gi[0][k], gh, h, CNR_BH); memcpy(hb[k], h, sizeof h);
    }
    memset(h, 0, sizeof h);
    for (int k = CNR_K - 1; k >= 0; --k) {
        linear(&B->b_hh[1], h, gh); gru_update(s_gi[1][k], gh, h, CNR_BH); memcpy(hb[k] + CNR_BH, h, sizeof h);
    }
    linear_k(&B->b_fc, &hb[0][0], 2 * CNR_BH, &s_y[0][0], CNR_N, CNR_K);
    for (int k = 0; k < CNR_K; ++k) for (int i = 0; i < CNR_N; ++i) c->z[k][i] += s_y[k][i];
}
#endif

/* last slice: decoders (gains), masked spectrum, inverse FFT, overlap-add */
static void s_synth(ap_cnr_t *c)
{
    CNR_RAM static float f[XMAX], t[XMAX], fr[CNR_NFFT];
#if CNR_SHARED_DEC
    for (int k = 0; k < CNR_K; ++k) layer_norm(c->z[k], &k_dec_ln[k], CNR_N, s_y[k]);
    linear_k(&k_dec1[0], &s_y[0][0], CNR_N, &s_gi[0][0][0], CNR_N, CNR_K);   /* one layer, all bands */
#endif
    for (int k = 0, o = 0; k < CNR_K; o += k_widths[k], ++k) {
#if CNR_SHARED_DEC
        for (int i = 0; i < CNR_N; ++i) t[i] = th((&s_gi[0][0][0])[k * CNR_N + i]);
#else
        layer_norm(c->z[k], &k_dec_ln[k], CNR_N, f);
        linear(&k_dec1[k], f, t);
        for (int i = 0; i < CNR_N; ++i) t[i] = th(t[i]);
#endif
        linear(&k_dec2[k], t, f);
        for (int i = 0; i < k_widths[k]; ++i) c->g[o + i] = sg(f[i]);
    }
    for (int i = CNR_NBIN; i <= CNR_NFFT / 2; ++i) c->g[i] = c->g[CNR_NBIN - 1];
    for (int i = 0; i <= CNR_NFFT / 2; ++i) { c->X[2 * i] *= c->g[i]; c->X[2 * i + 1] *= c->g[i]; }
    kiss_fftri((kiss_fftr_cfg)c->inv, (const kiss_fft_cpx *)c->X, fr);
    const float k = 1.0f / (1.5f * CNR_NFFT);                      /* inverse FFT scale, COLA sum */
    for (int n = 0; n < CNR_NFFT; ++n) c->ola[n] += fr[n] * win[n] * k;
    memcpy(c->out, c->ola, CNR_HOP * sizeof(float));
    memmove(c->ola, c->ola + CNR_HOP, (CNR_NFFT - CNR_HOP) * sizeof(float));
    memset(c->ola + CNR_NFFT - CNR_HOP, 0, CNR_HOP * sizeof(float));
}

int ap_cnr_work(ap_cnr_t *c, int steps)
{
    for (; steps > 0 && c->step < CNR_STEPS; --steps, ++c->step) {
        int s = c->step;
        if (s == 0) s_analyse(c);
        else if (s == CNR_STEPS - 1) s_synth(c);
        else if (s & 1) s_time(c, (s - 1) / 2);
        else s_band(c, (s - 1) / 2);
    }
    return CNR_STEPS - c->step;
}

void ap_cnr_begin(ap_cnr_t *c, const float *in)
{
    ap_cnr_work(c, CNR_STEPS);                                     /* finish the last hop */
    memmove(c->inbuf, c->inbuf + CNR_HOP, (CNR_NFFT - CNR_HOP) * sizeof(float));
    memcpy(c->inbuf + CNR_NFFT - CNR_HOP, in, CNR_HOP * sizeof(float));
    c->step = 0;
}

void ap_cnr_hop(ap_cnr_t *c, const float *in, float *out)
{
    ap_cnr_begin(c, in);
    ap_cnr_work(c, CNR_STEPS);
    memcpy(out, c->out, sizeof c->out);
}

/* nrbench detail: cycles of the parts of one time slice (block 0), smallest of 20 runs:
 * [0] t_ih for all bands, [1] t_hh, [2] t_fc, [3] the GRU updates, [4] the layer norms,
 * [5] t_ih again with its input already packed (the matrix loop alone) */
void ap_cnr_bench_parts(ap_cnr_t *c, uint32_t (*cyc)(void), uint32_t out[6])
{
    const cnr_block_t *B = &k_blk[0];
    for (int i = 0; i < 6; ++i) out[i] = 0xFFFFFFFFu;
    for (int it = 0; it < 20; ++it) {
        uint32_t t[7];
        t[0] = cyc();
        linear_k(&B->t_ih, &s_y[0][0], CNR_N, &s_gi[0][0][0], GMAX, CNR_K);
        t[1] = cyc();
        linear_k(&B->t_hh, &c->ht[0][0][0], CNR_N, &s_gh[0][0], GMAX, CNR_K);
        t[2] = cyc();
        linear_k(&B->t_fc, &c->ht[0][0][0], CNR_N, &s_y[0][0], CNR_N, CNR_K);
        t[3] = cyc();
        for (int k = 0; k < CNR_K; ++k) gru_update(s_gi[0][k], s_gh[k], c->ht[0][k], CNR_N);
        t[4] = cyc();
        for (int k = 0; k < CNR_K; ++k) layer_norm(c->z[k], &B->t_ln, CNR_N, s_y[k]);
        t[5] = cyc();
        linear_k_rows_only = 1;
        linear_k(&B->t_ih, &s_y[0][0], CNR_N, &s_gi[0][0][0], GMAX, CNR_K);
        linear_k_rows_only = 0;
        t[6] = cyc();
        for (int i = 0; i < 6; ++i) if (t[i + 1] - t[i] < out[i]) out[i] = t[i + 1] - t[i];
    }
}

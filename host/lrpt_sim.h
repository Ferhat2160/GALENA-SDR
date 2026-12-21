/* lrpt_sim.h — transmitter-side helpers for the LRPT host tests (not part of the firmware). */
#ifndef LRPT_SIM_H
#define LRPT_SIM_H
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "lrpt_fec.h"

static inline double sim_rand(void) { return (rand() + 0.5) / (RAND_MAX + 1.0); }
static inline double sim_gauss(void) { return sqrt(-2.0 * log(sim_rand())) * cos(6.283185307179586 * sim_rand()); }

/* 892 payload bytes -> 1024-byte frame (sync + interleaved RS-coded, randomised) */
static inline void sim_build_frame(const uint8_t *vcdu, uint8_t *frame)
{
    static const uint8_t asm_b[4] = { 0x1A, 0xCF, 0xFC, 0x1D };
    uint8_t cw[255];
    uint8_t body[1020];
    for (int j = 0; j < 4; j++) {
        for (int i = 0; i < 223; i++) cw[i] = vcdu[i * 4 + j];
        lrpt_rs_encode(cw);
        for (int i = 0; i < 255; i++) body[i * 4 + j] = cw[i];
    }
    memcpy(frame, asm_b, 4);
    for (int i = 0; i < 1020; i++) frame[4 + i] = body[i] ^ lrpt_prand[i % 255];
}

/* apply sync-variant v (rotation r, I/Q swap) to a stream of soft pairs, as a receiver might see it */
static inline void sim_variant(int8_t *s, int n, int v)
{
    int r = v & 3, fl = v >> 2;
    for (int i = 0; i < n; i += 2) {
        int a = s[i], b = s[i + 1], t;
        if (fl) { t = a; a = b; b = t; }
        for (int k = 0; k < r; k++) { t = a; a = -b; b = t; }
        s[i] = (int8_t)a; s[i + 1] = (int8_t)b;
    }
}
#endif

/* ======================= image side: JPEG-like encoder + packetiser + VCDU framing ======================= */
#include "lrpt_img.h"

typedef struct { uint8_t *p; int pos; } sim_bw_t;
static inline void sim_put(sim_bw_t *w, unsigned v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        if ((v >> i) & 1) w->p[w->pos >> 3] |= (uint8_t)(0x80 >> (w->pos & 7));
        w->pos++;
    }
}
static const int sim_zz_scan[64] = {          /* scan position -> raster index (inverse of the decoder's table) */
     0, 1, 8,16, 9, 2, 3,10, 17,24,32,25,18,11, 4, 5, 12,19,26,33,40,48,41,34,27,20,13, 6, 7,14,21,28,
    35,42,49,56,57,50,43,36, 29,22,15,23,30,37,44,51, 58,59,52,45,38,31,39,46, 53,60,61,54,47,55,62,63 };
static const uint8_t sim_qt[64] = {
    16, 11, 10, 16, 24, 40, 51, 61,   12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,   14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68,109,103, 77,   24, 35, 55, 64, 81,104,113, 92,
    49, 64, 78, 87,103,121,120,101,   72, 92, 95, 98,112,100,103, 99 };

static inline int sim_cat(int v) { int a = v < 0 ? -v : v, c = 0; while (a) { c++; a >>= 1; } return c; }

/* encode `n` MCUs (8x8 blocks) taken from img (stride px) starting at block column bx0, block row by; returns bytes */
static inline int sim_jpeg_encode(const uint8_t *img, int stride, int bx0, int by, int n, int q, uint8_t *out)
{
    /* AC codes from the canonical table */
    static unsigned code_of[256]; static int len_of[256]; static int ready;
    if (!ready) {
        int code = 0, k = 0;
        for (int l = 1; l <= 16; l++) {
            for (int i = 0; i < lrpt_ac_bits[l - 1]; i++) { code_of[lrpt_ac_vals[k]] = (unsigned)(code + i); len_of[lrpt_ac_vals[k]] = l; k++; }
            code = (code + lrpt_ac_bits[l - 1]) << 1;
        }
        ready = 1;
    }
    static const struct { unsigned code; int len; } dc[12] = {
        {0,2},{2,3},{3,3},{4,3},{5,3},{6,3},{0xE,4},{0x1E,5},{0x3E,6},{0x7E,7},{0xFE,8},{0x1FE,9} };
    float f = (q > 20 && q < 50) ? 5000.0f / q : 200.0f - 2.0f * q;
    int dqt[64];
    for (int i = 0; i < 64; i++) { dqt[i] = (int)lroundf(f / 100.0f * sim_qt[i]); if (dqt[i] < 1) dqt[i] = 1; }
    memset(out, 0, 400 * (size_t)n);
    sim_bw_t w = { out, 0 };
    int prev = 0;
    for (int m = 0; m < n; m++) {
        double blk[64], co[64];
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) blk[y * 8 + x] = img[(by * 8 + y) * stride + (bx0 + m) * 8 + x] - 128.0;
        for (int v = 0; v < 8; v++) for (int u = 0; u < 8; u++) {
            double s = 0;
            for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++)
                s += blk[y * 8 + x] * cos((2 * x + 1) * u * M_PI / 16) * cos((2 * y + 1) * v * M_PI / 16);
            co[v * 8 + u] = s * (u ? 1 : M_SQRT1_2) * (v ? 1 : M_SQRT1_2) / 4;
        }
        int qz[64];                                           /* quantised, in scan order */
        for (int k = 0; k < 64; k++) { int r = sim_zz_scan[k]; qz[k] = (int)lround(co[r] / dqt[r]); }
        int diff = qz[0] - prev; prev = qz[0];
        int cat = sim_cat(diff);
        sim_put(&w, dc[cat].code, dc[cat].len);
        if (cat) sim_put(&w, (unsigned)(diff < 0 ? diff + (1 << cat) - 1 : diff), cat);
        int run = 0;
        for (int k = 1; k < 64; k++) {
            if (qz[k] == 0) { run++; continue; }
            while (run > 15) { sim_put(&w, code_of[0xF0], len_of[0xF0]); run -= 16; }
            int c = sim_cat(qz[k]);
            if (c > 10) c = 10;
            int sym = (run << 4) | c;
            sim_put(&w, code_of[sym], len_of[sym]);
            sim_put(&w, (unsigned)(qz[k] < 0 ? qz[k] + (1 << c) - 1 : qz[k]), c);
            run = 0;
        }
        if (run) sim_put(&w, code_of[0x00], len_of[0x00]);
    }
    return (w.pos + 7) / 8;
}

/* A stream of CVCDUs carrying `rows` MCU rows of channels 64, 65, 66 (+ the time packet), starting at packet counter pck0.
 * chan[c] points at a (1568 x rows*8) image. Calls emit(vcdu892) for every frame. */
typedef void (*sim_vcdu_cb)(const uint8_t *vcdu, void *u);
static inline void sim_make_image_stream(const uint8_t *const chan[3], int rows, int q, int pck0, int frame0,
                                         sim_vcdu_cb emit, void *u)
{
    static uint8_t stream[600000];
    static int      starts[20000];
    int len = 0, ns = 0, pck = pck0;
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < 3; c++)
            for (int pk = 0; pk < 14; pk++, pck++) {
                static uint8_t jb[14 * 400];
                int jl = sim_jpeg_encode(chan[c], 1568, pk * 14, r, 14, q, jb);
                int total = 8 + 6 + jl;                        /* bytes after the primary header */
                starts[ns++] = len;
                uint8_t *p = stream + len;
                p[0] = (uint8_t)(0x08 | 0); p[1] = (uint8_t)(64 + c);
                p[2] = (uint8_t)(0xC0 | ((pck >> 8) & 0x3F)); p[3] = (uint8_t)pck;
                p[4] = (uint8_t)((total - 1) >> 8); p[5] = (uint8_t)(total - 1);
                memset(p + 6, 0, 8);
                p[14] = (uint8_t)(pk * 14); p[15] = 0; p[16] = 0; p[17] = 0; p[18] = 0; p[19] = (uint8_t)q;
                memcpy(p + 20, jb, (size_t)jl);
                len += 6 + total;
            }
        /* time packet, APID 70 */
        starts[ns++] = len;
        uint8_t *p = stream + len;
        p[0] = 0x08; p[1] = 70; p[2] = (uint8_t)(0xC0 | ((pck >> 8) & 0x3F)); p[3] = (uint8_t)pck; pck++;
        int total = 8 + 12;
        p[4] = (uint8_t)((total - 1) >> 8); p[5] = (uint8_t)(total - 1);
        memset(p + 6, 0, 8 + 12);
        p[22] = 12; p[23] = 34; p[24] = (uint8_t)(r % 60); p[25] = 100;
        len += 6 + total;
    }
    /* cut into VCDUs: 892 bytes = 10 header + 882 data */
    int nfr = (len + 881) / 882, si = 0;
    for (int f = 0; f < nfr; f++) {
        uint8_t v[892];
        memset(v, 0, sizeof v);
        int fc = frame0 + f;
        v[0] = (uint8_t)(0x40 | 0x00); v[1] = (uint8_t)(0x01 | (0 << 6));       /* ver 1, fid 1 */
        v[2] = (uint8_t)(fc >> 16); v[3] = (uint8_t)(fc >> 8); v[4] = (uint8_t)fc;
        int base = f * 882, off = 2047;
        while (si < ns && starts[si] < base) si++;
        if (si < ns && starts[si] < base + 882) off = starts[si] - base;
        v[8] = (uint8_t)((off >> 8) & 0x07); v[9] = (uint8_t)off;
        int n = len - base < 882 ? len - base : 882;
        memcpy(v + 10, stream + base, (size_t)n);
        emit(v, u);
    }
}

/* ======================= modulator: OQPSK / QPSK, RRC pulse, offsets, noise ======================= */
static inline double sim_rrc(double x, double b)
{
    if (fabs(x) < 1e-9) return 1.0 - b + 4.0 * b / M_PI;
    if (fabs(fabs(x) - 1.0 / (4.0 * b)) < 1e-9)
        return (b / sqrt(2.0)) * ((1 + 2 / M_PI) * sin(M_PI / (4 * b)) + (1 - 2 / M_PI) * cos(M_PI / (4 * b)));
    return (sin(M_PI * x * (1 - b)) + 4 * b * x * cos(M_PI * x * (1 + b))) / (M_PI * x * (1 - (4 * b * x) * (4 * b * x)));
}

typedef struct {
    double fs, rs, beta;
    int    oqpsk, q_delay;         /* q_delay: 1 = Q delayed by T/2 (standard), 0 = Q advanced */
    double f0, drift_hz_s, phase;  /* carrier offset (Hz), drift (Hz/s), initial phase (rad) */
    double tshift;                 /* symbol clock offset, in symbols */
    double esn0_db;                /* Es/N0 of a QPSK symbol; < -100 = no noise */
    double amp;                    /* peak amplitude of the int16 samples */
} sim_mod_t;

/* a[k], b[k] in {-1,+1}. Returns samples written (iq has room for 2 * max). */
static inline int sim_modulate(const sim_mod_t *m, const int8_t *a, const int8_t *b, int nsym, int16_t *iq, int max)
{
    double T = m->fs / m->rs;
    int ns = (int)(nsym * T) - 20;
    if (ns > max) ns = max;
    double *re = malloc(sizeof(double) * (size_t)ns), *im = malloc(sizeof(double) * (size_t)ns);
    double pw = 0;
    for (int n = 0; n < ns; n++) {
        double x = n / T - m->tshift;
        int k0 = (int)floor(x);
        double si = 0, sq = 0;
        double qd = m->oqpsk ? (m->q_delay ? 0.5 : -0.5) : 0.0;
        for (int k = k0 - 9; k <= k0 + 10; k++) {
            if (k < 0 || k >= nsym) continue;
            si += a[k] * sim_rrc(x - k, m->beta);
            sq += b[k] * sim_rrc(x - k - qd, m->beta);
        }
        re[n] = si; im[n] = sq;
        pw += si * si + sq * sq;
    }
    pw /= ns;
    double esn0 = pow(10.0, m->esn0_db / 10.0);
    double sig = m->esn0_db < -100 ? 0 : sqrt(pw * (m->fs / m->rs) / esn0 / 2.0);
    double scale = m->amp / (sqrt(pw) * 3.0);               /* rms at amp/3 leaves room for noise */
    double ph = m->phase;
    for (int n = 0; n < ns; n++) {
        double f = m->f0 + m->drift_hz_s * n / m->fs;
        ph += 2 * M_PI * f / m->fs;
        double c = cos(ph), s = sin(ph);
        double r = re[n] * c - im[n] * s + sig * sim_gauss();
        double i = re[n] * s + im[n] * c + sig * sim_gauss();
        r *= scale; i *= scale;
        iq[2 * n]     = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
        iq[2 * n + 1] = (int16_t)(i > 32767 ? 32767 : i < -32768 ? -32768 : i);
    }
    free(re); free(im);
    return ns;
}

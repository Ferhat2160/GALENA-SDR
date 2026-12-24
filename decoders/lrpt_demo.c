/* lrpt_demo.c - synthetic Meteor LRPT signal (see lrpt_demo.h). Real time, no sinf/cosf per sample. */
#include "lrpt_demo.h"
#include "lrpt_fec.h"
#include "lrpt_img.h"
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define FS      160000
#define RS      72000
#define SPS_NUM 20                       /* 160000 / 72000 = 20 / 9: the symbol clock repeats every 20 samples */
#define SPS_DEN 9
#define NTAPS   20
#define RING    16384                    /* symbols kept (two frames' worth) */
#define NROWS   128                      /* MCU rows of the test card: 128 x 8 = 1024 lines */
#define IDLE_FRAMES 6
#define QUAL    90
#define BETA    0.6

struct lrpt_demo {
    uint32_t n;                          /* samples produced */
    float    hI[SPS_NUM][NTAPS], hQ[SPS_NUM][NTAPS];     /* pulse shapes per clock phase (Q is half a symbol late) */
    float    scale, sig;
    float    pc, ps, rc, rs, w, dw;      /* carrier phasor, its per-sample rotation, frequency and drift */
    uint32_t rng;
    int8_t   a[RING], b[RING];           /* the two bit streams (+-1) */
    uint32_t wr;                         /* symbols written */
    uint8_t  stream[4096]; int len, starts[96], ns;
    int      row; uint32_t pck, fcnt; int idle_left;
    int      dc_code, dc_len, eob_code, eob_len;
    int8_t   soft[LRPT_FRAME_SYMS];
    bool     done;
};

static const struct { unsigned code; int len; } DC[12] = {
    {0,2},{2,3},{3,3},{4,3},{5,3},{6,3},{0xE,4},{0x1E,5},{0x3E,6},{0x7E,7},{0xFE,8},{0x1FE,9} };

static double rrc(double x, double b)
{
    if (fabs(x) < 1e-9) return 1.0 - b + 4.0 * b / M_PI;
    if (fabs(fabs(x) - 1.0 / (4.0 * b)) < 1e-9)
        return (b / sqrt(2.0)) * ((1 + 2 / M_PI) * sin(M_PI / (4 * b)) + (1 - 2 / M_PI) * cos(M_PI / (4 * b)));
    return (sin(M_PI * x * (1 - b)) + 4 * b * x * cos(M_PI * x * (1 + b))) / (M_PI * x * (1 - (4 * b * x) * (4 * b * x)));
}

static float rnd_uniform(lrpt_demo_t *d) { d->rng ^= d->rng << 13; d->rng ^= d->rng >> 17; d->rng ^= d->rng << 5; return (float)(d->rng >> 8) * (1.0f / 16777216.0f); }
static float rnd_gauss(lrpt_demo_t *d) { return (rnd_uniform(d) + rnd_uniform(d) + rnd_uniform(d) + rnd_uniform(d) - 2.0f) * 1.7320508f; }

/* ---- bit writer for the JPEG-like MCU data ---- */
typedef struct { uint8_t *p; int pos; } bw_t;
static void put(bw_t *w, unsigned v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        if ((v >> i) & 1) w->p[w->pos >> 3] |= (uint8_t)(0x80 >> (w->pos & 7));
        w->pos++;
    }
}
static int cat_of(int v) { int a = v < 0 ? -v : v, c = 0; while (a) { c++; a >>= 1; } return c; }

/* the test card: pixel level of channel c (APID 64 + c) at MCU (col, row) */
static int card(int c, int col, int row)
{
    if (col < 3 || col >= LRPT_MCU_PER_LINE - 3 || row < 2) return 250;                        /* border */
    if (col == LRPT_MCU_PER_LINE / 2 || (row % 32) == 16) return c == 1 ? 20 : 250;             /* cross and lines */
    if (c == 0) return 20 + (col * 215) / LRPT_MCU_PER_LINE;                                    /* left to right ramp */
    if (c == 1) return 20 + ((row % 64) * 215) / 64;                                            /* sawtooth down the picture */
    const float dx = (float)(col - 98), dy = (float)(row % 64 - 32) * 1.6f;
    return 128 + (int)(100.0f * cosf(0.55f * sqrtf(dx * dx + dy * dy)));                       /* rings */
}

/* one packet of 14 MCUs of channel c, DC only (flat 8x8 blocks), into out; returns its length */
static int make_packet(lrpt_demo_t *d, uint8_t *out, int c, int row, int pk)
{
    uint8_t jb[14 * 4 + 4];
    memset(jb, 0, sizeof jb);
    bw_t w = { jb, 0 };
    const float f = (QUAL > 20 && QUAL < 50) ? 5000.0f / QUAL : 200.0f - 2.0f * QUAL;
    int dq0 = (int)lroundf(f / 100.0f * 16.0f); if (dq0 < 1) dq0 = 1;
    int prev = 0;
    for (int m = 0; m < 14; m++) {
        const int v = card(c, pk * 14 + m, row);
        const int q = (int)lroundf((v - 128) * 8.0f / (float)dq0);
        const int diff = q - prev; prev = q;
        const int cat = cat_of(diff) > 11 ? 11 : cat_of(diff);
        put(&w, DC[cat].code, DC[cat].len);
        if (cat) put(&w, (unsigned)(diff < 0 ? diff + (1 << cat) - 1 : diff), cat);
        put(&w, (unsigned)d->eob_code, d->eob_len);                                             /* no AC coefficients */
    }
    const int jl = (w.pos + 7) / 8, total = 8 + 6 + jl;
    out[0] = 0x08; out[1] = (uint8_t)(64 + c);
    out[2] = (uint8_t)(0xC0 | ((d->pck >> 8) & 0x3F)); out[3] = (uint8_t)d->pck; d->pck++;
    out[4] = (uint8_t)((total - 1) >> 8); out[5] = (uint8_t)(total - 1);
    memset(out + 6, 0, 8);
    out[14] = (uint8_t)(pk * 14); out[15] = out[16] = out[17] = out[18] = 0; out[19] = QUAL;
    memcpy(out + 20, jb, (size_t)jl);
    return 6 + total;
}

static void add_row(lrpt_demo_t *d)
{
    for (int c = 0; c < 3; c++)
        for (int pk = 0; pk < 14; pk++) {
            d->starts[d->ns++] = d->len;
            d->len += make_packet(d, d->stream + d->len, c, d->row, pk);
        }
    d->starts[d->ns++] = d->len;                                    /* time packet, APID 70 */
    uint8_t *p = d->stream + d->len;
    p[0] = 0x08; p[1] = 70; p[2] = (uint8_t)(0xC0 | ((d->pck >> 8) & 0x3F)); p[3] = (uint8_t)d->pck; d->pck++;
    p[4] = 0; p[5] = 8 + 12 - 1;
    memset(p + 6, 0, 8 + 12);
    p[22] = 12; p[23] = 34; p[24] = (uint8_t)(d->row % 60); p[25] = 100;
    d->len += 6 + 8 + 12;
    d->row++;
}

/* one 1024-byte frame -> 8192 symbol pairs appended to the ring */
static void send_frame(lrpt_demo_t *d, const uint8_t *vcdu)
{
    static const uint8_t asm_b[4] = { 0x1A, 0xCF, 0xFC, 0x1D };
    uint8_t cw[255], body[1020], frame[LRPT_FRAME_BYTES];
    for (int j = 0; j < 4; j++) {
        for (int i = 0; i < 223; i++) cw[i] = vcdu[i * 4 + j];
        lrpt_rs_encode(cw);
        for (int i = 0; i < 255; i++) body[i * 4 + j] = cw[i];
    }
    memcpy(frame, asm_b, 4);
    for (int i = 0; i < 1020; i++) frame[4 + i] = body[i] ^ lrpt_prand[i % 255];
    lrpt_conv_encode_frame(frame, d->soft);
    for (int k = 0; k < LRPT_FRAME_SYMS / 2; k++) {
        d->a[(d->wr + (uint32_t)k) % RING] = d->soft[2 * k] < 0 ? -1 : 1;
        d->b[(d->wr + (uint32_t)k) % RING] = d->soft[2 * k + 1] < 0 ? -1 : 1;
    }
    d->wr += LRPT_FRAME_SYMS / 2;
}

static void next_frame(lrpt_demo_t *d)
{
    uint8_t v[LRPT_VCDU_LEN];
    memset(v, 0, sizeof v);
    v[0] = 0x40;
    const uint32_t fc = 5000 + d->fcnt++;
    v[2] = (uint8_t)(fc >> 16); v[3] = (uint8_t)(fc >> 8); v[4] = (uint8_t)fc;
    if (d->idle_left > 0 || (d->done && d->len < 882)) {             /* idle frame (fid 0): the receiver locks onto it */
        if (d->idle_left > 0) d->idle_left--;
        v[1] = 0x00; v[8] = 0x07; v[9] = 0xFF;
        send_frame(d, v);
        return;
    }
    while (d->len < 882 && d->row < NROWS) add_row(d);
    if (d->row >= NROWS) d->done = true;
    v[1] = 0x01;
    int off = 2047;
    for (int i = 0; i < d->ns; i++) if (d->starts[i] >= 0 && d->starts[i] < 882) { off = d->starts[i]; break; }
    v[8] = (uint8_t)((off >> 8) & 0x07); v[9] = (uint8_t)off;
    const int n = d->len < 882 ? d->len : 882;
    memcpy(v + 10, d->stream, (size_t)n);
    memmove(d->stream, d->stream + n, (size_t)(d->len - n)); d->len -= n;
    int k = 0;
    for (int i = 0; i < d->ns; i++) if (d->starts[i] - n >= 0) d->starts[k++] = d->starts[i] - n;
    d->ns = k;
    send_frame(d, v);
}

lrpt_demo_t *lrpt_demo_start(int esn0_db, int offset_hz)
{
    lrpt_demo_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    lrpt_rs_init();
    {   /* EOB code from the AC table */
        int code = 0, k = 0;
        d->eob_code = 0xA; d->eob_len = 4;
        for (int l = 1; l <= 16; l++) {
            for (int i = 0; i < lrpt_ac_bits[l - 1]; i++) { if (lrpt_ac_vals[k] == 0x00) { d->eob_code = code + i; d->eob_len = l; } k++; }
            code = (code + lrpt_ac_bits[l - 1]) << 1;
        }
    }
    double pw = 0;
    for (int p = 0; p < SPS_NUM; p++) {
        const double fr = (double)((p * SPS_DEN) % SPS_NUM) / SPS_NUM;      /* position of the sample inside its symbol */
        double s = 0;
        for (int j = 0; j < NTAPS; j++) {
            d->hI[p][j] = (float)rrc(fr + (9 - j), BETA);          /* x - k = fr + (k0 - k), k = k0 + j - 9 */
            d->hQ[p][j] = (float)rrc(fr + (9 - j) - 0.5, BETA);
            s += (double)d->hI[p][j] * d->hI[p][j] + (double)d->hQ[p][j] * d->hQ[p][j];
        }
        pw += s;
    }
    pw /= SPS_NUM;
    d->scale = (float)(12000.0 / (sqrt(pw) * 3.0));
    d->sig = esn0_db < 0 ? 0.0f : (float)sqrt(pw * ((double)FS / RS) / pow(10.0, esn0_db / 10.0) / 2.0);
    d->pc = 1.0f; d->ps = 0.0f;
    d->w = (float)(2.0 * M_PI * offset_hz / FS);
    d->dw = (float)(2.0 * M_PI * 15.0 / FS / FS);                            /* 15 Hz/s drift */
    d->rc = cosf(d->w); d->rs = sinf(d->w);
    d->rng = 2463534242u;
    d->idle_left = IDLE_FRAMES;
    d->pck = 1234;
    return d;
}

void lrpt_demo_stop(lrpt_demo_t *d) { free(d); }

int lrpt_demo_percent(const lrpt_demo_t *d) { return d->done ? 100 : d->row * 100 / NROWS; }

void lrpt_demo_read(lrpt_demo_t *d, int16_t *iq, int n)
{
    for (int i = 0; i < n; i++, d->n++) {
        const uint32_t k0 = d->n * SPS_DEN / SPS_NUM;                        /* the symbol this sample falls in */
        const int ph = (int)(d->n % SPS_NUM);
        while (d->wr < k0 + 12) next_frame(d);                               /* the pulse reaches 10 symbols ahead */
        float si = 0, sq = 0;
        for (int j = 0; j < NTAPS; j++) {                                    /* symbols k0-9 .. k0+10 */
            const int64_t k = (int64_t)k0 + j - 9;
            if (k < 0) continue;
            si += (float)d->a[(uint32_t)k % RING] * d->hI[ph][j];
            sq += (float)d->b[(uint32_t)k % RING] * d->hQ[ph][j];
        }
        if ((d->n & 63u) == 0) {                                             /* every 64 samples: drift, and keep the phasor at length 1 */
            d->w += d->dw * 64.0f;
            d->rc = cosf(d->w); d->rs = sinf(d->w);
            const float m = 1.0f / sqrtf(d->pc * d->pc + d->ps * d->ps);
            d->pc *= m; d->ps *= m;
        }
        const float r = si * d->pc - sq * d->ps + d->sig * rnd_gauss(d);
        const float q = si * d->ps + sq * d->pc + d->sig * rnd_gauss(d);
        const float nc = d->pc * d->rc - d->ps * d->rs;
        d->ps = d->pc * d->rs + d->ps * d->rc; d->pc = nc;
        const float ro = r * d->scale, qo = q * d->scale;
        iq[2 * i]     = (int16_t)(ro > 32767 ? 32767 : ro < -32768 ? -32768 : ro);
        iq[2 * i + 1] = (int16_t)(qo > 32767 ? 32767 : qo < -32768 ? -32768 : qo);
    }
}

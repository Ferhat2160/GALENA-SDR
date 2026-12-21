/* lrpt_img.c — see lrpt_img.h. Derived from meteor_decoder (medet), Artyom Litvinovich, GPL-3.0. */
#include "lrpt_img.h"
#include <math.h>
#include <string.h>

/* ---- standard JPEG luminance AC Huffman table (counts per code length, then symbols) ---- */
const uint8_t lrpt_ac_bits[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125 };
const uint8_t lrpt_ac_vals[162] = {
      1,  2,  3,  0,  4, 17,  5, 18, 33, 49, 65,  6, 19, 81, 97,  7, 34,113, 20, 50,129,145,161,  8, 35, 66,177,193,
     21, 82,209,240, 36, 51, 98,114,130,  9, 10, 22, 23, 24, 25, 26, 37, 38, 39, 40, 41, 42, 52, 53, 54, 55,
     56, 57, 58, 67, 68, 69, 70, 71, 72, 73, 74, 83, 84, 85, 86, 87, 88, 89, 90, 99,100,101,102,103,104,
    105,106,115,116,117,118,119,120,121,122,131,132,133,134,135,136,137,138,146,147,
    148,149,150,151,152,153,154,162,163,164,165,166,167,168,169,170,178,179,180,181,
    182,183,184,185,186,194,195,196,197,198,199,200,201,202,210,211,212,213,214,215,
    216,217,218,225,226,227,228,229,230,231,232,233,234,241,242,243,244,245,246,247,
    248,249,250
};

static const uint8_t std_qt[64] = {
    16, 11, 10, 16, 24, 40, 51, 61,   12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,   14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68,109,103, 77,   24, 35, 55, 64, 81,104,113, 92,
    49, 64, 78, 87,103,121,120,101,   72, 92, 95, 98,112,100,103, 99
};
/* position in the scan of each raster index, as in medet */
static const uint8_t zigzag[64] = {
     0,  1,  5,  6, 14, 15, 27, 28,    2,  4,  7, 13, 16, 26, 29, 42,
     3,  8, 12, 17, 25, 30, 41, 43,    9, 11, 18, 24, 31, 40, 44, 53,
    10, 19, 23, 32, 39, 45, 52, 54,   20, 22, 33, 38, 46, 51, 55, 60,
    21, 34, 37, 47, 50, 56, 59, 61,   35, 36, 48, 49, 57, 58, 62, 63
};

/* canonical Huffman decoding state, built once */
static int      hf_ready;
static int      hf_maxcode[17], hf_valptr[17], hf_mincode[17];
static float    idct_c[8][8];

static void hf_init(void)
{
    if (hf_ready) return;
    int code = 0, k = 0;
    for (int l = 1; l <= 16; l++) {
        int n = lrpt_ac_bits[l - 1];
        hf_valptr[l] = k;
        hf_mincode[l] = code;
        code += n;
        k += n;
        hf_maxcode[l] = n ? code - 1 : -1;
        code <<= 1;
    }
    for (int x = 0; x < 8; x++)
        for (int u = 0; u < 8; u++)
            idct_c[x][u] = (float)((u == 0 ? 0.70710678118654752 : 1.0) * cos((2 * x + 1) * u * 3.14159265358979323846 / 16.0) * 0.5);
    hf_ready = 1;
}

typedef struct { const uint8_t *p; int nbits, pos; } br_t;

static inline unsigned br_peek16(const br_t *b)
{
    unsigned v = 0;
    for (int i = 0; i < 16; i++) {
        int pp = b->pos + i;
        unsigned bit = pp < b->nbits ? (b->p[pp >> 3] >> (7 - (pp & 7))) & 1u : 0u;
        v = (v << 1) | bit;
    }
    return v;
}
static inline unsigned br_get(br_t *b, int n)
{
    unsigned v = 0;
    for (int i = 0; i < n; i++) {
        int pp = b->pos + i;
        unsigned bit = pp < b->nbits ? (b->p[pp >> 3] >> (7 - (pp & 7))) & 1u : 0u;
        v = (v << 1) | bit;
    }
    b->pos += n;
    return v;
}

static int get_dc_cat(unsigned w, int *len)
{
    if ((w >> 14) == 0) { *len = 2; return 0; }
    switch (w >> 13) {
    case 2: *len = 3; return 1;
    case 3: *len = 3; return 2;
    case 4: *len = 3; return 3;
    case 5: *len = 3; return 4;
    case 6: *len = 3; return 5;
    }
    if ((w >> 12) == 0x00E) { *len = 4; return 6; }
    if ((w >> 11) == 0x01E) { *len = 5; return 7; }
    if ((w >> 10) == 0x03E) { *len = 6; return 8; }
    if ((w >>  9) == 0x07E) { *len = 7; return 9; }
    if ((w >>  8) == 0x0FE) { *len = 8; return 10; }
    if ((w >>  7) == 0x1FE) { *len = 9; return 11; }
    return -1;
}

/* AC symbol: returns the (run << 4 | size) byte, or -1 */
static int get_ac(br_t *b)
{
    unsigned w = br_peek16(b);
    int code = 0;
    for (int l = 1; l <= 16; l++) {
        code = (int)(w >> (16 - l));
        if (hf_maxcode[l] >= 0 && code >= hf_mincode[l] && code <= hf_maxcode[l]) {
            b->pos += l;
            return lrpt_ac_vals[hf_valptr[l] + code - hf_mincode[l]];
        }
    }
    return -1;
}

static inline int map_range(int cat, int vl)
{
    int maxval = (1 << cat) - 1;
    return (vl >> (cat - 1)) ? vl : vl - maxval;
}

static void idct8(float *res, const float *in)
{
    float tmp[64];
    for (int v = 0; v < 8; v++)                       /* columns of the result: sum over u */
        for (int x = 0; x < 8; x++) {
            float s = 0;
            for (int u = 0; u < 8; u++) s += idct_c[x][u] * in[v * 8 + u];
            tmp[v * 8 + x] = s;
        }
    for (int x = 0; x < 8; x++)
        for (int y = 0; y < 8; y++) {
            float s = 0;
            for (int v = 0; v < 8; v++) s += idct_c[y][v] * tmp[v * 8 + x];
            res[y * 8 + x] = s;
        }
}

static void fill_dqt(int *dqt, int q)
{
    float f = (q > 20 && q < 50) ? 5000.0f / q : 200.0f - 2.0f * q;
    for (int i = 0; i < 64; i++) {
        int v = (int)lroundf(f / 100.0f * std_qt[i]);
        dqt[i] = v < 1 ? 1 : v;
    }
}

int lrpt_jpeg_decode_packet(const uint8_t *p, int len, int q, int nmcu,
                            void (*out)(int idx, const uint8_t *px64, void *u), void *u)
{
    hf_init();
    br_t b = { p, len * 8, 0 };
    int dqt[64];
    fill_dqt(dqt, q);
    int prev_dc = 0, m;
    for (m = 0; m < nmcu; m++) {
        if (b.pos >= b.nbits) break;                  /* ran out of data */
        int dl;
        int dc_cat = get_dc_cat(br_peek16(&b), &dl);
        if (dc_cat < 0) return -1;
        b.pos += dl;
        unsigned n = br_get(&b, dc_cat);
        float zdct[64];
        int dc = (dc_cat ? map_range(dc_cat, (int)n) : 0) + prev_dc;
        zdct[0] = (float)dc;
        prev_dc = dc;
        int k = 1;
        while (k < 64) {
            int ac = get_ac(&b);
            if (ac < 0) return -2;
            int run = ac >> 4, size = ac & 15;
            if (run == 0 && size == 0) { for (int i = k; i < 64; i++) zdct[i] = 0; break; }
            for (int i = 0; i < run && k < 64; i++) zdct[k++] = 0;
            if (size) {
                unsigned v = br_get(&b, size);
                if (k < 64) zdct[k++] = (float)map_range(size, (int)v);
            } else if (run == 15 && k < 64) zdct[k++] = 0;
        }
        float dct[64], img[64];
        for (int i = 0; i < 64; i++) dct[i] = zdct[zigzag[i]] * (float)dqt[i];
        idct8(img, dct);
        uint8_t px[64];
        for (int i = 0; i < 64; i++) {
            int t = (int)lroundf(img[i] + 128.0f);
            px[i] = (uint8_t)(t < 0 ? 0 : t > 255 ? 255 : t);
        }
        out(m, px, u);
    }
    return m;
}

/* ---------------------------------------------------------------------- */
typedef struct { lrpt_img_t *g; int apid, row, col0; } emit_t;

static void emit_cb(int idx, const uint8_t *px, void *u)
{
    emit_t *e = u;
    int col = e->col0 + idx;
    if (col >= LRPT_MCU_PER_LINE) return;
    e->g->mcus++;
    if (e->g->cbs.on_mcu) e->g->cbs.on_mcu(e->apid, e->row, col, px, e->g->user);
}

void lrpt_img_reset(lrpt_img_t *g)
{
    g->last_mcu = -1; g->cur_y = 0; g->last_y = -1; g->first_pck = 0; g->prev_pck = 0;
    g->partial = 0; g->packet_off = 0; g->last_frame = 0;
}

void lrpt_img_init(lrpt_img_t *g, const lrpt_img_cbs_t *cbs, void *user)
{
    memset(g, 0, sizeof *g);
    if (cbs) g->cbs = *cbs;
    g->user = user;
    hf_init();
    lrpt_img_reset(g);
    g->last_row = -1;
}

static int progress_image(lrpt_img_t *g, int apid, int mcu_id, int pck_cnt)
{
    if (apid == 0 || apid == 70) return 0;
    if (g->last_mcu == -1) {
        if (mcu_id != 0) return 0;
        g->prev_pck = pck_cnt;
        g->first_pck = pck_cnt;
        if (apid == 65) g->first_pck -= 14;
        if (apid == 66) g->first_pck -= 2 * 14;
        if (apid == 68) g->first_pck -= 2 * 14;
        g->last_mcu = 0;
        g->cur_y = -1;
    }
    if (pck_cnt < g->prev_pck) g->first_pck -= 16384;
    g->prev_pck = pck_cnt;
    g->cur_y = 8 * ((pck_cnt - g->first_pck) / (14 + 14 + 14 + 1));
    if (g->cur_y < 0) return 0;
    g->last_y = g->cur_y;
    return 1;
}

static void act_packet(lrpt_img_t *g, const uint8_t *p, int len)   /* p = packet start, len = data bytes after the primary header */
{
    if (len < 8 + 6) return;
    int w = (p[0] << 8) | p[1];
    int apid = w & 0x7FF;
    int pck_cnt = ((p[2] << 8) | p[3]) & 0x3FFF;
    g->packets++;
    if (apid == 70) {
        if (g->cbs.on_time && len >= 8 + 12) {
            const uint8_t *t = p + 14;
            g->cbs.on_time(t[8], t[9], t[10], t[11] * 4, g->user);
        }
        return;
    }
    const uint8_t *d = p + 14;
    int mcu_id = d[0];
    int q = d[5];
    int dlen = len - 8 - 6;
    if (!progress_image(g, apid, mcu_id, pck_cnt)) return;
    g->last_row = g->cur_y / 8;
    emit_t e = { g, apid, g->cur_y / 8, mcu_id };
    int r = lrpt_jpeg_decode_packet(d + 6, dlen, q, LRPT_MCU_PER_PACKET, emit_cb, &e);
    if (r < 0) g->bad_huffman++;
}

/* returns bytes consumed, 0 if the packet is incomplete (partial = 1) */
static int parse_partial(lrpt_img_t *g, const uint8_t *p, int len)
{
    if (len < 6) { g->partial = 1; return 0; }
    int len_pck = (p[4] << 8) | p[5];
    if (len_pck >= len - 6) { g->partial = 1; return 0; }
    act_packet(g, p, len_pck + 1);
    g->partial = 0;
    return len_pck + 6 + 1;
}

void lrpt_img_vcdu(lrpt_img_t *g, const uint8_t *p)
{
    const int len = 892;
    int w = (p[0] << 8) | p[1];
    int ver = w >> 14, fid = w & 0x3F;
    int frame_cnt = (p[2] << 16) | (p[3] << 8) | p[4];
    w = (p[8] << 8) | p[9];
    int hdr_off = w & 0x7FF;
    if (ver == 0 || fid == 0) return;                          /* idle frame */

    int data_len = len - 10;
    if (frame_cnt == ((g->last_frame + 1) & 0xFFFFFF)) {
        if (g->partial) {
            if (hdr_off == 2047) {
                hdr_off = data_len;
                if (g->packet_off + hdr_off <= (int)sizeof g->packet_buf) {
                    memcpy(g->packet_buf + g->packet_off, p + 10, (size_t)hdr_off);
                    g->packet_off += hdr_off;
                } else { g->partial = 0; g->packet_off = 0; }
            } else if (hdr_off <= data_len && g->packet_off + hdr_off <= (int)sizeof g->packet_buf) {
                memcpy(g->packet_buf + g->packet_off, p + 10, (size_t)hdr_off);
                parse_partial(g, g->packet_buf, g->packet_off + hdr_off);
            } else { g->partial = 0; g->packet_off = 0; }
        }
    } else {
        if (hdr_off == 2047) return;
        g->partial = 0;
        g->packet_off = 0;
    }
    g->last_frame = frame_cnt;

    if (hdr_off > data_len) return;
    data_len -= hdr_off;
    int off = hdr_off;
    while (data_len > 0) {
        int n = parse_partial(g, p + 10 + off, data_len);
        if (g->partial) {
            g->packet_off = data_len;
            memcpy(g->packet_buf, p + 10 + off, (size_t)data_len);
            break;
        }
        off += n;
        data_len -= n;
    }
}

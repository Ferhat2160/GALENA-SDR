/* rds.c — see rds.h. Written for this project (GPLv3); algorithm per EN 50067. */
#include "rds.h"
#include "filters_gen.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

_Static_assert(RDSF_TAPS <= RDS_FIR_MAX, "RDS FIR history too small");

#define RDS_POLY   0x5B9u                 /* g(x) = x^10+x^8+x^7+x^5+x^4+x^3+1 */
#define BSTEP      (1187.5f / 16000.0f)   /* bit clock advance per 16 kHz sample (= 19/256) */
#define HALF       7                      /* half a bit at 16 kHz: 6.74 samples, rounded */

static const uint16_t k_offset[5] = { 0x0FC, 0x198, 0x168, 0x350, 0x1B4 };  /* A B C C' D */
static const int      k_off_pos[5] = { 0, 1, 2, 2, 3 };

static uint16_t rds_crc(uint16_t d)
{
    uint32_t r = (uint32_t)d << 10;
    for (int b = 25; b >= 10; --b)
        if ((r >> b) & 1u) r ^= RDS_POLY << (b - 10);
    return (uint16_t)(r & 0x3FFu);
}

uint32_t rds_encode_block(uint16_t data, int off)
{
    return ((uint32_t)data << 10) | (uint32_t)(rds_crc(data) ^ k_offset[off]);
}

/* Which offset word (0..4) this 26-bit block carries, -1 if none (syndrome != 0). */
static int block_offset(uint32_t w)
{
    uint16_t o = (uint16_t)((w & 0x3FFu) ^ rds_crc((uint16_t)(w >> 10)));
    for (int i = 0; i < 5; ++i) if (o == k_offset[i]) return i;
    return -1;
}

void rds_reset(rds_t *s)
{
    memset((char *)s + offsetof(rds_t, fh), 0, sizeof *s - offsetof(rds_t, fh));
    s->lo_pos = 0;
    s->d_prev = 1;
    s->presync_blk = -1;
    s->rt_ab = -1;
    s->rt_len = -1;
    memset(s->ps, ' ', 8);
    memset(s->ps_buf, ' ', 8);
    memset(s->rt_buf, ' ', 64);
}

void rds_init(rds_t *s)
{
    for (int k = 0; k < 160; ++k) {               /* 57 kHz * 160 / 160 kHz = 57 whole cycles */
        double ph = 2.0 * M_PI * 57000.0 * k / RDS_FS_IN;
        s->lo_re[k] = (float)cos(ph);
        s->lo_im[k] = (float)-sin(ph);
    }
    rds_reset(s);
}

static char rds_char(unsigned c) { return (c >= 0x20 && c < 0x7F) ? (char)c : ' '; }

/* PS: a clean block is taken at once; a repaired one only counts once the same two characters come again. */
static void ps_put(rds_t *s, unsigned seg, char a, char b, int clean)
{
    char *p = &s->ps_buf[2 * seg];
    if (clean || ((s->ps_mask >> seg) & 1u && p[0] == a && p[1] == b)) s->ps_conf |= (uint8_t)(1u << seg);
    else s->ps_conf &= (uint8_t)~(1u << seg);
    p[0] = a; p[1] = b;
    s->ps_mask |= (uint8_t)(1u << seg);
}

static void rt_store(rds_t *s, int pos, unsigned c)
{
    if (c == 0x0D) { if (s->rt_len < 0 || pos < s->rt_len) s->rt_len = pos; return; }
    s->rt_buf[pos] = rds_char(c);
}

/* RadioText segment of n (2 or 4) characters: same rule as ps_put; a repaired segment with a CR in it is ignored */
static void rt_seg(rds_t *s, unsigned seg, const unsigned *c, int n, int clean)
{
    char t[4]; int cr = 0;
    for (int i = 0; i < n; ++i) { if (c[i] == 0x0Du) cr = 1; t[i] = rds_char(c[i]); }
    if (!clean && cr) return;
    const int p = (int)seg * n;
    const int same = !cr && ((s->rt_mask >> seg) & 1u) && memcmp(&s->rt_buf[p], t, (size_t)n) == 0;
    for (int i = 0; i < n; ++i) rt_store(s, p + i, c[i]);
    if (clean || same) s->rt_conf |= 1u << seg; else s->rt_conf &= ~(1u << seg);
    s->rt_mask |= 1u << seg;
}

static void rt_check_complete(rds_t *s, int chars_per_seg)
{
    int len = 16 * chars_per_seg, nseg = 16;
    if (s->rt_len >= 0 && s->rt_len < len) {          /* CR seen: need up to its segment */
        len = s->rt_len;
        nseg = s->rt_len / chars_per_seg + 1;
    }
    uint32_t need = (1u << nseg) - 1u;
    if ((s->rt_mask & need) != need || (s->rt_conf & need) != need) return;
    char tmp[65];
    memcpy(tmp, s->rt_buf, (size_t)len);
    while (len > 0 && tmp[len - 1] == ' ') --len;      /* trailing padding */
    tmp[len] = 0;
    if (strcmp(tmp, s->rt) != 0) { memcpy(s->rt, tmp, (size_t)len + 1); s->seq++; }
}

/* One AF code of a 0A group (EN 50067 §3.2.1.6, methods A and B alike: the tuned
 * frequency of method B is a duplicate and drops out). 224..249 = count, 205 = filler,
 * 250 = an LF/MF frequency follows (skipped: the window lists FM only). */
static void af_code(rds_t *s, unsigned c)
{
    if (s->af_skip) { s->af_skip = 0; return; }
    if (c == 250u) { s->af_skip = 1; return; }
    if (c < 1u || c > 204u) return;
    for (unsigned i = 0; i < s->naf; ++i) if (s->af[i] == c) return;
    if (s->naf < RDS_AF_MAX) { s->af[s->naf++] = (uint8_t)c; s->seq++; }
}

static void decode_group(rds_t *s)
{
    const uint16_t *g = s->grp;
    const uint8_t *ok = s->grp_ok;
    if (ok[0] == 1 && g[0] != s->pi) {                      /* another station: forget what belonged to the last */
        s->pi = g[0]; s->seq++;
        s->naf = 0; s->af_skip = 0; s->has_ecc = 0; s->ct_valid = 0;
    }
    if (!ok[1]) return;
    s->groups++;
    unsigned type = g[1] >> 12, ver_b = (g[1] >> 11) & 1u;
    s->tp = (g[1] >> 10) & 1u;
    uint8_t pty = (g[1] >> 5) & 0x1Fu;
    if (pty != s->pty) { s->pty = pty; s->seq++; }
    if (ver_b && ok[2] == 1 && g[2] != s->pi) { s->pi = g[2]; s->seq++; }   /* C' repeats PI */

    if (type == 0) {                                   /* 0A / 0B: PS name */
        unsigned seg = g[1] & 3u;
        s->ta = (g[1] >> 4) & 1u;
        s->ms = (g[1] >> 3) & 1u;
        if (!ver_b && ok[2] == 1) { af_code(s, g[2] >> 8); af_code(s, g[2] & 0xFFu); }
        if (!ok[3]) return;
        ps_put(s, seg, rds_char(g[3] >> 8), rds_char(g[3] & 0xFFu), ok[3] == 1);
        if (s->ps_mask == 0x0F && s->ps_conf == 0x0F) {
            if (memcmp(s->ps, s->ps_buf, 8) != 0) { memcpy(s->ps, s->ps_buf, 8); s->seq++; }
            s->ps_mask = 0; s->ps_conf = 0;
        }
    } else if (type == 1) {                            /* 1A: extended country code (variant 0) */
        if (!ver_b && ok[2] == 1 && ((g[2] >> 12) & 7u) == 0) { s->has_ecc = 1; s->ecc = (uint8_t)(g[2] & 0xFFu); }
    } else if (type == 4) {                            /* 4A: clock time and date */
        if (ver_b || ok[2] != 1 || ok[3] != 1) return;     /* the clock only from clean blocks */
        unsigned h = ((g[2] & 1u) << 4) | (g[3] >> 12), m = (g[3] >> 6) & 63u, off = g[3] & 31u;
        if (h > 23u || m > 59u) return;
        s->ct_mjd = (int32_t)(((uint32_t)(g[1] & 3u) << 15) | (g[2] >> 1));
        s->ct_h = (uint8_t)h; s->ct_m = (uint8_t)m;
        s->ct_off = (int8_t)((g[3] & 0x20u) ? -(int)off : (int)off);
        s->ct_valid = 1; s->ct_seq++;
    } else if (type == 2) {                            /* 2A / 2B: RadioText */
        int ab = (g[1] >> 4) & 1u;
        unsigned seg = g[1] & 0xFu;
        if (ab != s->rt_ab) {                          /* A/B flag toggled: new text */
            if (s->rt_ab >= 0) memset(s->rt_buf, ' ', 64);
            s->rt_ab = ab; s->rt_mask = 0; s->rt_conf = 0; s->rt_len = -1;
        }
        if (!ver_b) {
            if (!ok[2] || !ok[3]) return;
            const unsigned c4[4] = { g[2] >> 8, g[2] & 0xFFu, g[3] >> 8, g[3] & 0xFFu };
            rt_seg(s, seg, c4, 4, ok[2] == 1 && ok[3] == 1);
            rt_check_complete(s, 4);
        } else {
            if (!ok[3]) return;
            const unsigned c2[2] = { g[3] >> 8, g[3] & 0xFFu };
            rt_seg(s, seg, c2, 2, ok[3] == 1);
            rt_check_complete(s, 2);
        }
    }
}

static void take_block(rds_t *s, int pos, uint32_t w, int ok)
{
    if (pos == 0) memset(s->grp_ok, 0, sizeof s->grp_ok);
    s->grp[pos] = (uint16_t)(w >> 10);
    s->grp_ok[pos] = (uint8_t)ok;
    if (ok) s->blocks_ok++; else s->blocks_bad++;       /* ok: 1 clean, 2 repaired */
    s->blk_pos = pos;
    if (pos == 3) decode_group(s);
}

void rds_push_bit(rds_t *s, int bit)
{
    s->reg = ((s->reg << 1) | (uint32_t)(bit & 1)) & 0x3FFFFFFu;
    s->nbits++;
    if (!s->synced) {
        if (s->nbits < 26) return;
        int off = block_offset(s->reg);
        if (off < 0) return;
        int pos = k_off_pos[off];
        uint32_t dist = s->nbits - s->presync_bit;
        if (s->presync_blk >= 0 && dist % 26u == 0 && dist <= 26u * 8u &&
            (int)((s->presync_blk + dist / 26u) & 3u) == pos) {
            s->synced = 1; s->bad_hist = 0; s->bitcnt = 0;
            memset(s->grp_ok, 0, sizeof s->grp_ok);
            take_block(s, pos, s->reg, 1);
        } else {
            s->presync_bit = s->nbits; s->presync_blk = pos;
        }
        return;
    }
    if (++s->bitcnt < 26) return;
    s->bitcnt = 0;
    int pos = (s->blk_pos + 1) & 3;
    int off = block_offset(s->reg);
    int ok = off >= 0 && k_off_pos[off] == pos;
    uint32_t w = s->reg;
    if (!ok && (pos == 2 || pos == 3) && s->grp_ok[1] == 1 && __builtin_popcount(s->bad_hist & 0xFFu) <= 2) {
        /* a data block with one wrong bit: its offset word is known (C or C' from B's version bit, or D) */
        const int want = pos == 3 ? 4 : (((s->grp[1] >> 11) & 1u) ? 3 : 2);
        for (int b = 0; b < 26; ++b) {
            const uint32_t t = w ^ (1u << b);
            if (((t & 0x3FFu) ^ rds_crc((uint16_t)(t >> 10))) == k_offset[want]) { w = t; ok = 2; s->blocks_fixed++; break; }
        }
    }
    s->bad_hist = (s->bad_hist << 1) | (uint32_t)(ok == 0);
    take_block(s, pos, w, ok);
    if (__builtin_popcount(s->bad_hist) > 16) {       /* > half of the last 32 bad */
        s->synced = 0; s->presync_blk = -1;
    }
}

/* Biphase correlator ending k samples before the newest: first half minus second. */
static rds_cf32 corr(const rds_t *s, int k)
{
    uint32_t e = s->r_pos - 1u - (uint32_t)k;
    float r1 = 0, i1 = 0, r2 = 0, i2 = 0;
    for (int j = 0; j < HALF; ++j) {
        const rds_cf32 *a = &s->ring[(e - (uint32_t)j) & (RDS_RING - 1)];
        const rds_cf32 *b = &s->ring[(e - (uint32_t)(j + HALF)) & (RDS_RING - 1)];
        r2 += a->re; i2 += a->im; r1 += b->re; i1 += b->im;
    }
    rds_cf32 z = { r1 - r2, i1 - i2 };
    return z;
}

static inline float mag(rds_cf32 z) { return sqrtf(z.re * z.re + z.im * z.im); }

static void demod16(rds_t *s, rds_cf32 y)
{
    s->ring[s->r_pos++ & (RDS_RING - 1)] = y;
    s->bclk += BSTEP;
    if (s->bclk < 1.0f) return;
    s->bclk -= 1.0f;

    /* timing: early-late gate on |z| (carrier phase independent) */
    rds_cf32 zl = corr(s, 0), zo = corr(s, 1), ze = corr(s, 2), zh = corr(s, 1 + HALF);
    float al = mag(zl), ao = mag(zo), ae = mag(ze);
    s->bclk -= 0.04f * (al - ae) / (al + ao + ae + 1e-20f);

    /* biphase half-bit ambiguity: on the right phase every bit gives full |z|; half a
     * bit off only the bits equal to their neighbour do. Slip if the other is stronger. */
    s->e_on   += 0.02f * (ao * ao - s->e_on);
    s->e_half += 0.02f * (mag(zh) * mag(zh) - s->e_half);
    if (s->slip_hold > 0) s->slip_hold--;
    else if (s->e_half > 1.4f * s->e_on) {
        s->bclk += 0.5f;
        s->e_on = s->e_half = 0.0f;
        s->slip_hold = 150;
    }

    /* carrier: decision-directed BPSK phase loop, updated once per bit */
    float c = cosf(s->cph), sn = sinf(s->cph);
    float zr = zo.re * c + zo.im * sn, zi = zo.im * c - zo.re * sn;
    int d = zr >= 0.0f ? 1 : -1;
    float m = ao + 1e-20f;
    float pe = (float)d * zi / m;
    s->cfreq += 0.003f * pe;
    if (s->cfreq > 0.2f) s->cfreq = 0.2f;              /* +-38 Hz */
    if (s->cfreq < -0.2f) s->cfreq = -0.2f;
    s->cph += s->cfreq + 0.15f * pe;
    if (s->cph > (float)M_PI) s->cph -= 2.0f * (float)M_PI;
    if (s->cph < -(float)M_PI) s->cph += 2.0f * (float)M_PI;
    s->quality += 0.01f * (fabsf(zr) / m - s->quality);

    int bit = d != s->d_prev;                          /* differential decoding */
    s->d_prev = d;
    rds_push_bit(s, bit);
}

void rds_process(rds_t *s, const float *mpx, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        float x = mpx[i];
        rds_cf32 v = { x * s->lo_re[s->lo_pos], x * s->lo_im[s->lo_pos] };
        if (++s->lo_pos == 160) s->lo_pos = 0;
        s->f_pos = (s->f_pos == 0) ? RDSF_TAPS - 1 : s->f_pos - 1;
        s->fh[s->f_pos] = v;
        s->fh[s->f_pos + RDSF_TAPS] = v;
        if (++s->f_phase < RDS_DECIM) continue;
        s->f_phase = 0;
        const rds_cf32 *w = &s->fh[s->f_pos];
        float re = 0.0f, im = 0.0f;
        for (int k = 0; k < RDSF_TAPS; ++k) { re += RDSF[k] * w[k].re; im += RDSF[k] * w[k].im; }
        rds_cf32 y = { re, im };
        demod16(s, y);
    }
}

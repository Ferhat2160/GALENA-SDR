/* lrpt_fec.c — see lrpt_fec.h. Derived from meteor_decoder (medet), Artyom Litvinovich, GPL-3.0. */
#include "lrpt_fec.h"
#include <string.h>

/* CCSDS PN sequence (255 bytes), as in medet's met_to_data.pas */
const uint8_t lrpt_prand[255] = {
    0xff,0x48,0x0e,0xc0,0x9a,0x0d,0x70,0xbc, 0x8e,0x2c,0x93,0xad,0xa7,0xb7,0x46,0xce,
    0x5a,0x97,0x7d,0xcc,0x32,0xa2,0xbf,0x3e, 0x0a,0x10,0xf1,0x88,0x94,0xcd,0xea,0xb1,
    0xfe,0x90,0x1d,0x81,0x34,0x1a,0xe1,0x79, 0x1c,0x59,0x27,0x5b,0x4f,0x6e,0x8d,0x9c,
    0xb5,0x2e,0xfb,0x98,0x65,0x45,0x7e,0x7c, 0x14,0x21,0xe3,0x11,0x29,0x9b,0xd5,0x63,
    0xfd,0x20,0x3b,0x02,0x68,0x35,0xc2,0xf2, 0x38,0xb2,0x4e,0xb6,0x9e,0xdd,0x1b,0x39,
    0x6a,0x5d,0xf7,0x30,0xca,0x8a,0xfc,0xf8, 0x28,0x43,0xc6,0x22,0x53,0x37,0xaa,0xc7,
    0xfa,0x40,0x76,0x04,0xd0,0x6b,0x85,0xe4, 0x71,0x64,0x9d,0x6d,0x3d,0xba,0x36,0x72,
    0xd4,0xbb,0xee,0x61,0x95,0x15,0xf9,0xf0, 0x50,0x87,0x8c,0x44,0xa6,0x6f,0x55,0x8f,
    0xf4,0x80,0xec,0x09,0xa0,0xd7,0x0b,0xc8, 0xe2,0xc9,0x3a,0xda,0x7b,0x74,0x6c,0xe5,
    0xa9,0x77,0xdc,0xc3,0x2a,0x2b,0xf3,0xe0, 0xa1,0x0f,0x18,0x89,0x4c,0xde,0xab,0x1f,
    0xe9,0x01,0xd8,0x13,0x41,0xae,0x17,0x91, 0xc5,0x92,0x75,0xb4,0xf6,0xe8,0xd9,0xcb,
    0x52,0xef,0xb9,0x86,0x54,0x57,0xe7,0xc1, 0x42,0x1e,0x31,0x12,0x99,0xbd,0x56,0x3f,
    0xd2,0x03,0xb0,0x26,0x83,0x5c,0x2f,0x23, 0x8b,0x24,0xeb,0x69,0xed,0xd1,0xb3,0x96,
    0xa5,0xdf,0x73,0x0c,0xa8,0xaf,0xcf,0x82, 0x84,0x3c,0x62,0x25,0x33,0x7a,0xac,0x7f,
    0xa4,0x07,0x60,0x4d,0x06,0xb8,0x5e,0x47, 0x16,0x49,0xd6,0xd3,0xdb,0xa3,0x67,0x2d,
    0x4b,0xbe,0xe6,0x19,0x51,0x5f,0x9f,0x05, 0x08,0x78,0xc4,0x4a,0x66,0xf5,0x58
};

/* ======================= Reed-Solomon (255,223), CCSDS field poly 0x187, roots 11*(112+i) ======================= */
static uint8_t gf_alpha[256], gf_idx[256];
static int     gf_ready;

/* generator polynomial coefficients (palindromic) */
static const uint8_t rs_poly[33] = {
      0,249, 59, 66,  4, 43,126,251, 97, 30,  3,213, 50, 66,170,  5,
     24,  5,170, 66, 50,213,  3, 30, 97,251,126, 43,  4, 66, 59,249,
      0
};

void lrpt_rs_init(void)
{
    if (gf_ready) return;
    unsigned x = 1;
    for (int i = 0; i < 255; i++) {
        gf_alpha[i] = (uint8_t)x;
        gf_idx[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100) x ^= 0x187;
    }
    gf_alpha[255] = 0;
    gf_idx[0] = 255;
    gf_ready = 1;
}

void lrpt_rs_encode(uint8_t *data)
{
    lrpt_rs_init();
    uint8_t *bb = data + 223;
    memset(bb, 0, 32);
    for (int i = 0; i < 223; i++) {
        int fb = gf_idx[data[i] ^ bb[0]];
        if (fb != 255)
            for (int j = 1; j < 32; j++) bb[j] ^= gf_alpha[(fb + rs_poly[32 - j]) % 255];
        memmove(bb, bb + 1, 31);
        bb[31] = (fb != 255) ? gf_alpha[(fb + rs_poly[0]) % 255] : 0;
    }
}

int lrpt_rs_decode(uint8_t *data)
{
    lrpt_rs_init();
    uint8_t lambda[33], b[33], reg[33], t[33], omega[33], root[33], s[32], loc[33];
    int i, j, r, el, deg_lambda, deg_omega, k, result, syn = 0;
    uint8_t q, tmp, num1, num2, den, discr;

    for (i = 0; i < 32; i++) s[i] = data[0];
    for (j = 1; j < 255; j++)
        for (i = 0; i < 32; i++)
            s[i] = s[i] == 0 ? data[j] : (uint8_t)(data[j] ^ gf_alpha[(gf_idx[s[i]] + (112 + i) * 11) % 255]);
    for (i = 0; i < 32; i++) { syn |= s[i]; s[i] = gf_idx[s[i]]; }
    if (!syn) return 0;

    memset(lambda + 1, 0, 32);
    lambda[0] = 1;
    for (i = 0; i < 33; i++) b[i] = gf_idx[lambda[i]];
    el = 0;
    for (r = 1; r <= 32; r++) {
        discr = 0;
        for (i = 0; i < r; i++)
            if (lambda[i] != 0 && s[r - i - 1] != 255)
                discr ^= gf_alpha[(gf_idx[lambda[i]] + s[r - i - 1]) % 255];
        discr = gf_idx[discr];
        if (discr == 255) {
            memmove(b + 1, b, 32);
            b[0] = 255;
        } else {
            t[0] = lambda[0];
            for (i = 0; i < 32; i++)
                t[i + 1] = (b[i] != 255) ? (uint8_t)(lambda[i + 1] ^ gf_alpha[(discr + b[i]) % 255]) : lambda[i + 1];
            if (2 * el <= r - 1) {
                el = r - el;
                for (i = 0; i < 32; i++)
                    b[i] = lambda[i] == 0 ? 255 : (uint8_t)((gf_idx[lambda[i]] - discr + 255) % 255);
            } else {
                memmove(b + 1, b, 32);
                b[0] = 255;
            }
            memcpy(lambda, t, 33);
        }
    }

    deg_lambda = 0;
    for (i = 0; i < 33; i++) {
        lambda[i] = gf_idx[lambda[i]];
        if (lambda[i] != 255) deg_lambda = i;
    }
    memcpy(reg + 1, lambda + 1, 32);
    result = 0;
    k = 115;
    for (i = 1; i <= 255; i++, k = (k + 116) % 255) {
        q = 1;
        for (j = deg_lambda; j >= 1; j--)
            if (reg[j] != 255) {
                reg[j] = (uint8_t)((reg[j] + j) % 255);
                q ^= gf_alpha[reg[j]];
            }
        if (q != 0) continue;
        root[result] = (uint8_t)i;
        loc[result] = (uint8_t)k;
        result++;
        if (result == deg_lambda) break;
    }
    if (deg_lambda != result) return -1;

    deg_omega = deg_lambda - 1;
    for (i = 0; i <= deg_omega; i++) {
        tmp = 0;
        for (j = i; j >= 0; j--)
            if (s[i - j] != 255 && lambda[j] != 255) tmp ^= gf_alpha[(s[i - j] + lambda[j]) % 255];
        omega[i] = gf_idx[tmp];
    }
    for (j = result - 1; j >= 0; j--) {
        num1 = 0;
        for (i = deg_omega; i >= 0; i--)
            if (omega[i] != 255) num1 ^= gf_alpha[(omega[i] + i * root[j]) % 255];
        num2 = gf_alpha[(root[j] * 111 + 255) % 255];
        den = 0;
        i = deg_lambda < 31 ? deg_lambda : 31;
        i &= ~1;
        for (; i >= 0; i -= 2)
            if (lambda[i + 1] != 255) den ^= gf_alpha[(lambda[i + 1] + i * root[j]) % 255];
        if (num1 != 0 && den != 0)
            data[loc[j]] ^= gf_alpha[(gf_idx[num1] + gf_idx[num2] + 255 - gf_idx[den]) % 255];
    }
    return result;
}

/* ======================= convolutional code: K = 7, G1 = 79, G2 = 109 ======================= */
#define POLY_A 79
#define POLY_B 109

static inline int par7(unsigned v) { v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1; }

void lrpt_conv_encode_frame(const uint8_t *in, int8_t *out)
{
    unsigned sh = 0;
    for (int i = 0; i < LRPT_FRAME_BYTES * 8; i++) {
        unsigned bit = (in[i >> 3] >> (7 - (i & 7))) & 1;
        sh = ((sh << 1) | bit) & 0x7F;
        out[2 * i]     = par7(sh & POLY_A) ? -127 : 127;
        out[2 * i + 1] = par7(sh & POLY_B) ? -127 : 127;
    }
}

/* expected output pair for the 7-bit register value (bit0 = newest input) */
static uint8_t cv_out[128];
static int cv_ready;

static void cv_init(void)
{
    if (cv_ready) return;
    for (int i = 0; i < 128; i++) cv_out[i] = (uint8_t)(par7(i & POLY_A) | (par7(i & POLY_B) << 1));
    cv_ready = 1;
}

/* Soft-decision Viterbi for one frame, with a sliding traceback (window LRPT_VIT_WIN bits, 128 emitted per pass,
 * which is about 3.6 constraint lengths of decision depth at the least). cost per symbol: matching sign 0 .. opposite 254 */
int lrpt_viterbi_frame(lrpt_fec_t *f, const int8_t *soft, uint8_t *out)
{
    cv_init();
    enum { NB = LRPT_FRAME_BYTES * 8, WIN = LRPT_VIT_WIN, STEP = WIN / 2 };
    uint32_t pm[2][64];
    int cur = 0;
    for (int s = 0; s < 64; s++) pm[0][s] = 1u << 24;
    pm[0][0] = 0;
    memset(out, 0, LRPT_FRAME_BYTES);
    int emitted = 0;

    for (int t = 0; t < NB; t++) {
        int a = soft[2 * t], b = soft[2 * t + 1];
        uint32_t c[4];
        uint32_t ca0 = (uint32_t)(127 - a), ca1 = (uint32_t)(127 + a);     /* expected 0 / 1 for symbol A */
        uint32_t cb0 = (uint32_t)(127 - b), cb1 = (uint32_t)(127 + b);
        c[0] = ca0 + cb0; c[1] = ca1 + cb0; c[2] = ca0 + cb1; c[3] = ca1 + cb1;
        uint64_t d = 0;
        const uint32_t *p = pm[cur];
        uint32_t *n = pm[cur ^ 1];
        for (int ns = 0; ns < 64; ns++) {
            int u = ns & 1;
            int p0 = ns >> 1, p1 = (ns >> 1) | 32;                 /* the two predecessor states */
            uint32_t m0 = p[p0] + c[cv_out[(p0 << 1) | u]];
            uint32_t m1 = p[p1] + c[cv_out[(p1 << 1) | u]];
            if (m1 < m0) { n[ns] = m1; d |= 1ull << ns; } else n[ns] = m0;
        }
        f->dec[t % WIN] = d;
        cur ^= 1;
        int done = t + 1;
        if (done >= WIN && ((done - WIN) % STEP) == 0 && done < NB) {
            int best = 0;
            for (int s = 1; s < 64; s++) if (pm[cur][s] < pm[cur][best]) best = s;
            int s = best, lo = done - WIN, hi = lo + STEP;      /* emit steps [lo, hi) */
            for (int k = done - 1; k >= lo; k--) {
                if (k < hi && (s & 1)) out[k >> 3] |= (uint8_t)(0x80 >> (k & 7));
                s = (s >> 1) | ((int)((f->dec[k % WIN] >> s) & 1) << 5);
            }
            emitted = hi;
        }
    }
    {   /* flush: trace back from the best final state over what is left */
        int best = 0;
        for (int s = 1; s < 64; s++) if (pm[cur][s] < pm[cur][best]) best = s;
        int s = best;
        for (int k = NB - 1; k >= emitted; k--) {
            if (s & 1) out[k >> 3] |= (uint8_t)(0x80 >> (k & 7));
            s = (s >> 1) | ((int)((f->dec[k % WIN] >> s) & 1) << 5);
        }
    }
    /* quality: re-encode and count hard-symbol mismatches */
    int bad = 0;
    unsigned sh = 0;
    for (int i = 0; i < NB; i++) {
        unsigned bit = (out[i >> 3] >> (7 - (i & 7))) & 1;
        sh = ((sh << 1) | bit) & 0x7F;
        int ea = par7(sh & POLY_A), eb = par7(sh & POLY_B);
        if ((soft[2 * i] < 0) != ea) bad++;
        if ((soft[2 * i + 1] < 0) != eb) bad++;
    }
    return bad;
}

/* ======================= sync + frame assembly ======================= */
static uint64_t sync_pat[8];
static int      sync_ready;
#define ASM_PAT 0x035d49c24ff2686bull      /* 0x1ACFFC1D convolutionally encoded from state 0, 64 symbols (1 = negative);
                                            * medet lists the complement, 0xfca2b63db00d9794, for 1 = positive */
#define SYNC_MASK_HI 0x000FFFFFFFFFFFFFull /* the newest 52 symbols: independent of the previous frame's tail */

static uint64_t rot_pat(uint64_t p, int k)    /* pairs (a,b) -> (~b, a), k times */
{
    for (int n = 0; n < k; n++) {
        uint64_t o = 0;
        for (int i = 0; i < 32; i++) {
            int a = (int)((p >> (63 - 2 * i)) & 1), b = (int)((p >> (62 - 2 * i)) & 1);
            o |= (uint64_t)(b ^ 1) << (63 - 2 * i);
            o |= (uint64_t)a << (62 - 2 * i);
        }
        p = o;
    }
    return p;
}
static uint64_t flip_pat(uint64_t p)          /* pairs (a,b) -> (b,a) */
{
    uint64_t o = 0;
    for (int i = 0; i < 32; i++) {
        int a = (int)((p >> (63 - 2 * i)) & 1), b = (int)((p >> (62 - 2 * i)) & 1);
        o |= (uint64_t)b << (63 - 2 * i);
        o |= (uint64_t)a << (62 - 2 * i);
    }
    return o;
}
static void sync_init(void)
{
    if (sync_ready) return;
    for (int r = 0; r < 4; r++) {
        sync_pat[r]     = rot_pat(ASM_PAT, r);
        sync_pat[4 + r] = rot_pat(flip_pat(ASM_PAT), r);
    }
    sync_ready = 1;
}

static inline int popc64(uint64_t v) { return __builtin_popcountll(v); }

/* undo variant v on a whole frame of soft pairs: received = rot_r(flip^f(true)) */
static void unfix(int8_t *s, int n, int v)
{
    int r = v & 3, fl = v >> 2;
    for (int i = 0; i < n; i += 2) {
        int a = s[i], b = s[i + 1], t;
        for (int k = 0; k < ((4 - r) & 3); k++) { t = a; a = b; b = -t; }   /* inverse rotation: (a,b) -> (b,-a) */
        if (fl) { t = a; a = b; b = t; }
        s[i] = (int8_t)(a < -127 ? -127 : a);
        s[i + 1] = (int8_t)(b < -127 ? -127 : b);
    }
}

void lrpt_fec_init(lrpt_fec_t *f)
{
    memset(f, 0, sizeof *f);
    sync_init();
    lrpt_rs_init();
    cv_init();
}

static int try_frame(lrpt_fec_t *f, uint8_t *vcdu)
{
    static const uint8_t asm_b[4] = { 0x1A, 0xCF, 0xFC, 0x1D };
    uint8_t dec[LRPT_FRAME_BYTES];
    int8_t *work = f->work;                          /* in the struct: 16 KB would be too much stack */
    memcpy(work, f->frame, LRPT_FRAME_SYMS);
    unfix(work, LRPT_FRAME_SYMS, f->variant);
    int bad = lrpt_viterbi_frame(f, work, dec);
    f->ber_permille = bad * 1000 / LRPT_FRAME_SYMS;

    /* the code is transparent to a global inversion: undo it if the sync word came out complemented */
    int d0 = 0, d1 = 0;
    for (int i = 0; i < 4; i++) { d0 += __builtin_popcount(dec[i] ^ asm_b[i]); d1 += __builtin_popcount((uint8_t)~dec[i] ^ asm_b[i]); }
    if (d1 < d0) for (int i = 0; i < LRPT_FRAME_BYTES; i++) dec[i] = (uint8_t)~dec[i];

    for (int j = 0; j < LRPT_FRAME_BYTES - 4; j++) dec[4 + j] ^= lrpt_prand[j % 255];
    uint8_t out[LRPT_FRAME_BYTES - 4];
    int fixed = 0;
    for (int j = 0; j < 4; j++) {
        uint8_t cw[255];
        for (int i = 0; i < 255; i++) cw[i] = dec[4 + i * 4 + j];
        int r = lrpt_rs_decode(cw);
        if (r < 0) return 0;
        fixed += r;
        for (int i = 0; i < 255; i++) out[i * 4 + j] = cw[i];
    }
    f->rs_fixed += (uint32_t)fixed;
    memcpy(vcdu, out, LRPT_VCDU_LEN);
    return 1;
}

void lrpt_fec_push(lrpt_fec_t *f, const int8_t *sym, int n, lrpt_frame_cb cb, void *user)
{
    for (int i = 0; i < n; i++) {
        int8_t s = sym[i];
        f->reg = (f->reg << 1) | (s < 0 ? 1u : 0u);
        f->hist[f->hist_pos] = s;
        f->hist_pos = (f->hist_pos + 1) & 63;

        if (f->collecting) {
            f->frame[f->fill++] = s;
            if (f->fill == LRPT_FRAME_SYMS) {
                uint8_t vcdu[LRPT_VCDU_LEN];
                if (try_frame(f, vcdu)) {
                    f->frames_ok++;
                    f->locked = 1;
                    if (cb) cb(vcdu, user);
                    f->last_variant = f->variant;
                    /* the next frame follows immediately; check its sync word when it has arrived */
                    f->fill = 0;
                    f->collecting = 1;
                } else {
                    f->frames_bad++;
                    f->locked = 0;
                    f->collecting = 0;
                }
            } else if (f->locked && f->fill == 64) {
                /* verify the next frame's sync word against the same variant: lenient */
                int mism = popc64((f->reg ^ sync_pat[f->variant]) & SYNC_MASK_HI);
                if (mism > 16) { f->locked = 0; f->collecting = 0; f->false_syncs++; }
            }
            continue;
        }
        /* hunting: 52 of the newest symbols must match one of the 8 patterns closely */
        for (int v = 0; v < 8; v++) {
            int mism = popc64((f->reg ^ sync_pat[v]) & SYNC_MASK_HI);
            if (mism <= 7) {
                f->variant = v;
                for (int k = 0; k < 64; k++) f->frame[k] = f->hist[(f->hist_pos + k) & 63];
                f->fill = 64;
                f->collecting = 1;
                f->syncs++;
                break;
            }
        }
    }
}

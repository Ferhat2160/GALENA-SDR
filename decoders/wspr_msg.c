/* wspr_msg.c — see wspr_msg.h. Ported from wsprd (WSJT-X), GPLv3. */
#include "wspr_msg.h"

#include <string.h>
#include <stdio.h>

const uint8_t wspr_sync_vec[WSPR_NSYM] = {
    1,1,0,0,0,0,0,0,1,0,0,0,1,1,1,0,0,0,1,0,
    0,1,0,1,1,1,1,0,0,0,0,0,0,0,1,0,0,1,0,1,
    0,0,0,0,0,0,1,0,1,1,0,0,1,1,0,1,0,0,0,1,
    1,0,1,0,0,0,0,1,1,0,1,0,1,0,1,0,1,0,0,1,
    0,0,1,0,1,1,0,0,0,1,1,0,1,0,1,0,0,0,1,0,
    0,0,0,0,1,0,0,1,0,0,1,1,1,0,1,1,0,0,1,1,
    0,1,0,0,0,1,1,1,0,0,0,0,0,1,0,1,0,0,1,1,
    0,0,0,0,0,0,0,1,1,0,1,0,1,1,0,0,0,1,1,0,
    0,0
};

/* ---- nhash: lookup3 hashlittle() (Bob Jenkins, public domain), byte-wise
 * path (gives the same value as wsprd's aligned path on little-endian). */
#define ROT(x, k) (((x) << (k)) | ((x) >> (32 - (k))))
uint32_t wspr_nhash(const char *key, size_t length)
{
    const uint8_t *k = (const uint8_t *)key;
    uint32_t a, b, c;
    a = b = c = 0xdeadbeefu + (uint32_t)length + 146u;
    while (length > 12) {
        a += k[0] | (uint32_t)k[1] << 8 | (uint32_t)k[2] << 16 | (uint32_t)k[3] << 24;
        b += k[4] | (uint32_t)k[5] << 8 | (uint32_t)k[6] << 16 | (uint32_t)k[7] << 24;
        c += k[8] | (uint32_t)k[9] << 8 | (uint32_t)k[10] << 16 | (uint32_t)k[11] << 24;
        a -= c; a ^= ROT(c, 4);  c += b;
        b -= a; b ^= ROT(a, 6);  a += c;
        c -= b; c ^= ROT(b, 8);  b += a;
        a -= c; a ^= ROT(c, 16); c += b;
        b -= a; b ^= ROT(a, 19); a += c;
        c -= b; c ^= ROT(b, 4);  b += a;
        length -= 12; k += 12;
    }
    switch (length) {
    case 12: c += (uint32_t)k[11] << 24; /* fall through */
    case 11: c += (uint32_t)k[10] << 16; /* fall through */
    case 10: c += (uint32_t)k[9] << 8;   /* fall through */
    case 9:  c += k[8];                  /* fall through */
    case 8:  b += (uint32_t)k[7] << 24;  /* fall through */
    case 7:  b += (uint32_t)k[6] << 16;  /* fall through */
    case 6:  b += (uint32_t)k[5] << 8;   /* fall through */
    case 5:  b += k[4];                  /* fall through */
    case 4:  a += (uint32_t)k[3] << 24;  /* fall through */
    case 3:  a += (uint32_t)k[2] << 16;  /* fall through */
    case 2:  a += (uint32_t)k[1] << 8;   /* fall through */
    case 1:  a += k[0]; break;
    case 0:  return c & 32767u;
    }
    c ^= b; c -= ROT(b, 14);
    a ^= c; a -= ROT(c, 11);
    b ^= a; b -= ROT(a, 25);
    c ^= b; c -= ROT(b, 16);
    a ^= c; a -= ROT(c, 4);
    b ^= a; b -= ROT(a, 14);
    c ^= b; c -= ROT(b, 24);
    return c & 32767u;
}

/* ---- hash table ---------------------------------------------------------- */
static struct { char call[16]; uint16_t h; uint8_t used; } s_hash[WSPR_HASH_SLOTS];
static unsigned s_hash_next;

void wspr_hash_clear(void) { memset(s_hash, 0, sizeof s_hash); s_hash_next = 0; }

void wspr_hash_add(const char *call)
{
    size_t len = strlen(call);
    if (len == 0 || len > 15) return;
    uint16_t h = (uint16_t)wspr_nhash(call, len);
    unsigned slot = s_hash_next;
    for (unsigned i = 0; i < WSPR_HASH_SLOTS; ++i)
        if (s_hash[i].used && s_hash[i].h == h) { slot = i; break; }   /* same hash: replace (as wsprd) */
    if (slot == s_hash_next) s_hash_next = (s_hash_next + 1) % WSPR_HASH_SLOTS;  /* round-robin eviction */
    memcpy(s_hash[slot].call, call, len + 1);
    s_hash[slot].h = h;
    s_hash[slot].used = 1;
}

bool wspr_hash_lookup(uint32_t h15, char call[16])
{
    for (unsigned i = 0; i < WSPR_HASH_SLOTS; ++i)
        if (s_hash[i].used && s_hash[i].h == h15) { strcpy(call, s_hash[i].call); return true; }
    call[0] = '\0';
    return false;
}

/* ---- convolutional encoder (KA9Q, Layland-Lushbaugh K=32 r=1/2) --------- */
#define POLY1 0xf2d05351u
#define POLY2 0xe4613c47u
static inline unsigned parity32(uint32_t x)
{
    x ^= x >> 16; x ^= x >> 8; x ^= x >> 4;
    return (0x6996u >> (x & 15u)) & 1u;
}

void wspr_interleave(uint8_t s[WSPR_NSYM])
{
    uint8_t tmp[WSPR_NSYM];
    unsigned p = 0;
    for (unsigned i = 0; p < WSPR_NSYM; ++i) {
        uint8_t j = (uint8_t)((((i & 0xffu) * 0x80200802ULL) & 0x0884422110ULL) * 0x0101010101ULL >> 32);
        if (j < WSPR_NSYM) tmp[j] = s[p++];
    }
    memcpy(s, tmp, WSPR_NSYM);
}

void wspr_deinterleave(uint8_t s[WSPR_NSYM])
{
    uint8_t tmp[WSPR_NSYM];
    unsigned p = 0;
    for (unsigned i = 0; p < WSPR_NSYM; ++i) {
        uint8_t j = (uint8_t)((((i & 0xffu) * 0x80200802ULL) & 0x0884422110ULL) * 0x0101010101ULL >> 32);
        if (j < WSPR_NSYM) tmp[p++] = s[j];
    }
    memcpy(s, tmp, WSPR_NSYM);
}

void wspr_data_to_symbols(const uint8_t data[11], uint8_t sym[WSPR_NSYM])
{
    uint32_t st = 0;
    unsigned n = 0;
    for (unsigned b = 0; b < 11 && n < WSPR_NSYM; ++b)
        for (int i = 7; i >= 0 && n < WSPR_NSYM; --i) {
            st = (st << 1) | ((data[b] >> i) & 1u);
            sym[n++] = (uint8_t)parity32(st & POLY1);
            sym[n++] = (uint8_t)parity32(st & POLY2);
        }
    wspr_interleave(sym);
    for (unsigned i = 0; i < WSPR_NSYM; ++i) sym[i] = (uint8_t)(2 * sym[i] + wspr_sync_vec[i]);
}

/* ---- packing ------------------------------------------------------------- */
static int call_code(char ch)       /* 0-9 -> 0..9, A-Z -> 10..35, ' ' -> 36 */
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'Z') return ch - 'A' + 10;
    if (ch == ' ') return 36;
    return -1;
}
static bool is_digit(char c) { return c >= '0' && c <= '9'; }
static bool is_alpha(char c) { return c >= 'A' && c <= 'Z'; }

/* Standard 28-bit callsign (<= 6 chars, digit in position 2 or 3), or a
 * 6-char rotated grid for type 3 (may contain spaces). */
static bool pack_call(const char *call, size_t len, uint32_t *n)
{
    char c6[6] = { ' ', ' ', ' ', ' ', ' ', ' ' };
    if (len < 2 || len > 6) return false;
    if (len > 2 && is_digit(call[2])) memcpy(c6, call, len);
    else if (is_digit(call[1]) && len <= 5) memcpy(c6 + 1, call, len);
    else return false;
    int v[6];
    for (int i = 0; i < 6; ++i) if ((v[i] = call_code(c6[i])) < 0) return false;
    if (v[1] > 35 || v[2] > 9) return false;
    for (int i = 3; i < 6; ++i) if (v[i] < 10) return false;      /* letters or space only */
    uint32_t r = (uint32_t)v[0];
    r = r * 36 + (uint32_t)v[1];
    r = r * 10 + (uint32_t)v[2];
    r = r * 27 + (uint32_t)(v[3] - 10);
    r = r * 27 + (uint32_t)(v[4] - 10);
    r = r * 27 + (uint32_t)(v[5] - 10);
    *n = r;
    return true;
}

static int round_power(int p)       /* to 0/3/7 endings, 0..60, as wsprsim */
{
    static const int nu[10] = { 0, -1, 1, 0, -1, 2, 1, 0, -1, 1 };
    if (p < 0) p = 0;
    if (p > 60) p = 60;
    return p + nu[p % 10];
}

static bool parse_int(const char *s, int *v)
{
    int sign = 1, r = 0, nd = 0;
    if (*s == '-') { sign = -1; ++s; } else if (*s == '+') ++s;
    while (is_digit(*s) && nd < 4) { r = r * 10 + (*s++ - '0'); ++nd; }
    if (nd == 0 || *s) return false;
    *v = sign * r;
    return true;
}

static void pack_bytes(uint32_t n, uint32_t m, uint8_t d[11])
{
    memset(d, 0, 11);
    d[0] = (uint8_t)(n >> 20);
    d[1] = (uint8_t)(n >> 12);
    d[2] = (uint8_t)(n >> 4);
    d[3] = (uint8_t)(((n & 0x0f) << 4) | ((m >> 18) & 0x0f));
    d[4] = (uint8_t)(m >> 10);
    d[5] = (uint8_t)(m >> 2);
    d[6] = (uint8_t)((m & 3) << 6);
}

int wspr_pack(const char *msg, uint8_t data[11])
{
    char buf[32], *tok[4];
    int nt = 0;
    size_t L = strlen(msg);
    if (L >= sizeof buf) return 0;
    memcpy(buf, msg, L + 1);
    for (char *p = buf; *p; ++p) if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 32);
    for (char *p = buf; *p && nt < 4;) {
        while (*p == ' ') *p++ = '\0';
        if (!*p) break;
        tok[nt++] = p;
        while (*p && *p != ' ') ++p;
    }
    int power;
    if (nt == 3 && tok[0][0] == '<') {                          /* type 3 */
        size_t cl = strlen(tok[0]);
        if (cl < 3 || tok[0][cl - 1] != '>') return 0;
        const char *call = tok[0] + 1;
        size_t clen = cl - 2;
        size_t gl = strlen(tok[1]);
        if ((gl != 4 && gl != 6) || !parse_int(tok[2], &power)) return 0;
        power = round_power(power);
        char g6[7] = "      ";
        memcpy(g6, tok[1], gl);
        if (!is_alpha(g6[0]) || !is_alpha(g6[1]) || g6[0] > 'R' || g6[1] > 'R' ||
            !is_digit(g6[2]) || !is_digit(g6[3])) return 0;
        char rot[6];                                             /* "FN42AX" -> "N42AXF" */
        memcpy(rot, g6 + 1, 5); rot[5] = g6[0];
        uint32_t n;
        if (!pack_call(rot, 6, &n)) return 0;
        uint32_t ih = wspr_nhash(call, clen);
        int ntype = -(power + 1);
        uint32_t m = (uint32_t)((int)(128 * ih) + ntype + 64);
        pack_bytes(n, m, data);
        return 3;
    }
    if (nt == 2 && strchr(tok[0], '/')) {                       /* type 2 */
        if (!parse_int(tok[1], &power)) return 0;
        power = round_power(power);
        char *call = tok[0];
        char *sl = strchr(call, '/');
        if (strchr(sl + 1, '/')) return 0;
        size_t pl = (size_t)(sl - call), sl_len = strlen(sl + 1);
        uint32_t n, N;
        if (sl_len >= 1 && sl_len <= 2 && pl >= 3) {             /* suffix: K1ABC/P, K1ABC/12 */
            if (!pack_call(call, pl, &n)) return 0;
            if (sl_len == 1) {
                int c = call_code(sl[1]);
                if (c < 0 || c > 35) return 0;
                N = 60000u + (uint32_t)c;
            } else {
                if (!is_digit(sl[1]) || !is_digit(sl[2])) return 0;
                N = 60000u + 26u + (uint32_t)(10 * (sl[1] - '0') + (sl[2] - '0'));
            }
        } else if (pl >= 1 && pl <= 3) {                         /* prefix: PJ4/K1ABC */
            if (!pack_call(sl + 1, sl_len, &n)) return 0;
            N = 0;
            for (size_t i = 0; i < 3 - pl; ++i) N = 37 * N + 36;
            for (size_t i = 0; i < pl; ++i) {
                int c = call_code(call[i]);
                if (c < 0 || c > 35) return 0;
                N = 37 * N + (uint32_t)c;
            }
        } else return 0;
        uint32_t nadd = N >= 32768u;
        uint32_t ng = N - 32768u * nadd;
        int ntype = power + 1 + (int)nadd;
        uint32_t m = 128u * ng + (uint32_t)(ntype + 64);
        pack_bytes(n, m, data);
        return 2;
    }
    if (nt == 3) {                                               /* type 1 */
        uint32_t n;
        if (!pack_call(tok[0], strlen(tok[0]), &n)) return 0;
        const char *g = tok[1];
        if (strlen(g) != 4 || !is_alpha(g[0]) || !is_alpha(g[1]) || g[0] > 'R' || g[1] > 'R' ||
            !is_digit(g[2]) || !is_digit(g[3])) return 0;
        if (!parse_int(tok[2], &power)) return 0;
        power = round_power(power);
        uint32_t m = (uint32_t)((179 - 10 * (g[0] - 'A') - (g[2] - '0')) * 180 + 10 * (g[1] - 'A') + (g[3] - '0'));
        m = m * 128u + (uint32_t)(power + 64);
        pack_bytes(n, m, data);
        return 1;
    }
    return 0;
}

int wspr_encode(const char *msg, uint8_t sym[WSPR_NSYM])
{
    uint8_t d[11];
    int t = wspr_pack(msg, d);
    if (t) wspr_data_to_symbols(d, sym);
    return t;
}

/* ---- unpacking ----------------------------------------------------------- */
static const char k_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ ";

/* raw 6 chars (with spaces) of a 28-bit call field */
static bool unpack_call6(uint32_t n, char c6[7])
{
    if (n >= 262177560u) return false;
    c6[5] = k_chars[n % 27 + 10]; n /= 27;
    c6[4] = k_chars[n % 27 + 10]; n /= 27;
    c6[3] = k_chars[n % 27 + 10]; n /= 27;
    c6[2] = k_chars[n % 10];      n /= 10;
    c6[1] = k_chars[n % 36];      n /= 36;
    c6[0] = k_chars[n];
    c6[6] = '\0';
    return true;
}

static void trim_spaces(const char *in, char *out)    /* drop all spaces */
{
    while (*in) { if (*in != ' ') *out++ = *in; ++in; }
    *out = '\0';
}

static bool unpack_grid(uint32_t ngrid, char g[5])
{
    ngrid >>= 7;
    if (ngrid >= 32400) return false;
    int dlat = (int)(ngrid % 180) - 90;
    int dlong = (int)(ngrid / 180) * 2 - 180 + 2;
    if (dlong < -180) dlong += 360;
    if (dlong > 180) dlong += 360;
    int nlong = (int)(60.0f * (180.0f - (float)dlong) / 5.0f);
    int n1 = nlong / 240, n2 = (nlong - 240 * n1) / 24;
    g[0] = k_chars[10 + n1];
    g[2] = k_chars[n2];
    int nlat = (int)(60.0f * (float)(dlat + 90) / 2.5f);
    n1 = nlat / 240; n2 = (nlat - 240 * n1) / 24;
    g[1] = k_chars[10 + n1];
    g[3] = k_chars[n2];
    g[4] = '\0';
    return true;
}

static bool add_pfx(uint32_t np, const char *base, char out[16])
{
    if (np < 60000u) {
        char pfx[4];
        uint32_t n = np;
        for (int i = 2; i >= 0; --i) { pfx[i] = k_chars[n % 37]; n /= 37; }
        pfx[3] = '\0';
        char p[4];
        trim_spaces(pfx, p);
        if (!p[0]) return false;
        snprintf(out, 16, "%s/%s", p, base);
        return true;
    }
    uint32_t nc = np - 60000u;
    if (nc <= 35) { snprintf(out, 16, "%s/%c", base, k_chars[nc]); return true; }
    if (nc <= 125) { snprintf(out, 16, "%s/%u%u", base, (unsigned)((nc - 26) / 10), (unsigned)((nc - 26) % 10)); return true; }
    return false;
}

static bool pwr_ok(int p) { int nu = p % 10; return p >= 0 && p <= 60 && (nu == 0 || nu == 3 || nu == 7); }

int wspr_unpack(const uint8_t d[11], char text[WSPR_MSG_LEN], char call[16])
{
    uint32_t n1 = (uint32_t)d[0] << 20 | (uint32_t)d[1] << 12 | (uint32_t)d[2] << 4 | (uint32_t)(d[3] >> 4);
    uint32_t n2 = (uint32_t)(d[3] & 15) << 18 | (uint32_t)d[4] << 10 | (uint32_t)d[5] << 2 | (uint32_t)(d[6] >> 6);
    char c6[7], base[8], grid[5];
    text[0] = call[0] = '\0';
    if (!unpack_call6(n1, c6)) return 0;
    if (!unpack_grid(n2, grid)) return 0;
    int ntype = (int)(n2 & 127) - 64;

    if (ntype >= 0 && ntype <= 62) {
        int nu = ntype % 10;
        trim_spaces(c6, base);
        if (!base[0]) return 0;
        if (nu == 0 || nu == 3 || nu == 7) {                     /* type 1 */
            snprintf(call, 16, "%s", base);
            snprintf(text, WSPR_MSG_LEN, "%s %s %2d", base, grid, ntype);
            wspr_hash_add(call);
            return 1;
        }
        int nadd = nu;                                           /* type 2 */
        if (nu > 3) nadd = nu - 3;
        if (nu > 7) nadd = nu - 7;
        uint32_t n3 = n2 / 128 + 32768u * (uint32_t)(nadd - 1);
        if (!add_pfx(n3, base, call)) return 0;
        int ndbm = ntype - nadd;
        if (!pwr_ok(ndbm)) return 0;
        snprintf(text, WSPR_MSG_LEN, "%s %2d", call, ndbm);
        wspr_hash_add(call);
        return 2;
    }
    if (ntype < 0) {                                             /* type 3 */
        int ndbm = -(ntype + 1);
        if (ntype == -64 || !pwr_ok(ndbm)) return 0;
        char g6raw[7], g6[7];
        g6raw[0] = c6[5]; memcpy(g6raw + 1, c6, 5); g6raw[6] = '\0';
        trim_spaces(g6raw, g6);
        if (!is_alpha(g6[0]) || !is_alpha(g6[1]) || !is_digit(g6[2]) || !is_digit(g6[3])) return 0;
        uint32_t ih = (uint32_t)((int)n2 - ntype - 64) / 128;
        char hc[16];
        if (wspr_hash_lookup(ih, hc)) {
            snprintf(call, 16, "<%.13s>", hc);
        } else {
            strcpy(call, "<...>");
        }
        snprintf(text, WSPR_MSG_LEN, "%s %s %2d", call, g6, ndbm);
        return 3;
    }
    return 0;
}

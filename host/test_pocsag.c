/* test_pocsag.c — host test of dsp/sonde_iq + decoders/pocsag_rx on synthetic POCSAG.
 *
 * Transmitter (written here independently of the decoder, except that the BCH
 * encoder is checked against an independent polynomial-division check below):
 *   preamble 576 bits 1010..., batches (sync + 8 frames x 2 codewords), address
 *   codewords in their frame (capcode & 7), idle fill, numeric (BCD, digits LSB
 *   first, padded with spaces) and alphanumeric (7-bit LSB first, zero padded)
 *   messages, several per batch and spanning batches.
 *   2FSK NRZ +-4.5 kHz (binary 1 = lower frequency), 512 / 1200 / 2400 Bd, at
 *   160 kHz with a mistuning offset, -20 dBFS peak, white Gaussian noise; mapped
 *   to the SAI L (Q) / R (I) slots, through sonde_iq (2048-frame SAI blocks,
 *   32 kHz out) and pocsag_rx in 512-sample chunks.
 * Checks: BCH (all 1-, 2-bit patterns corrected, all 3-bit patterns detected),
 * every message at each baud rate, both polarities (deviation sense and I/Q
 * slot swap), offsets -2..+2 kHz, symbol clock error, decode rate vs CNR,
 * noise and random-data FSK (no false messages).
 * Usage: test_pocsag [quick] | test_pocsag dump file.iq (32 kHz int16 for the M7 bench)
 *        | [SEED=n] [V=1] test_pocsag case baud offset_hz invert slot_swap cnr_db (one SET run)
 */
#include "sonde_iq.h"
#include "pocsag_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS      160000.0
#define BLOCK   2048
#define AMP     3277.0          /* -20 dBFS peak */
#define DEV     4500.0

static int g_fail;
#define CHECK(c, ...) do { if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd32(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (uint32_t)(g_rng >> 16); }
static double urand(void) { return ((rnd32() >> 8) + 0.5) * (1.0 / 16777216.0); }
static double gauss_slow(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }
static float g_gtab[65536];
static inline float gauss(void) { return g_gtab[rnd32() & 0xFFFF]; }

/* ------------------------------------------------------------------ BCH */

/* independent check: c(x) (31 bits) divisible by g(x), parity even */
static int is_codeword(uint32_t c)
{
    if (__builtin_popcount(c) & 1) return 0;
    uint64_t v = c >> 1;
    for (int i = 30; i >= 10; --i) if (v & (1ull << i)) v ^= (uint64_t)0x769 << (i - 10);
    return v == 0;
}

static void test_bch(void)
{
    CHECK(is_codeword(POCSAG_SYNC), "sync is a codeword");
    CHECK(is_codeword(POCSAG_IDLE), "idle is a codeword");
    CHECK(pocsag_bch_encode(POCSAG_SYNC >> 11) == POCSAG_SYNC, "encode(sync)");
    CHECK(pocsag_bch_encode(POCSAG_IDLE >> 11) == POCSAG_IDLE, "encode(idle)");
    int bad1 = 0, bad2 = 0, bad3 = 0, badenc = 0, bad2lim = 0;
    for (int t = 0; t < 40; ++t) {
        uint32_t d = t < 2 ? (t ? 0x1FFFFFu : 0u) : rnd32() & 0x1FFFFFu;
        uint32_t c = pocsag_bch_encode(d);
        if (!is_codeword(c) || (c >> 11) != d) badenc++;
        uint32_t x = c;
        if (pocsag_bch_correct(&x, 2) != 0 || x != c) badenc++;
        for (int i = 0; i < 32; ++i) {
            x = c ^ (1u << i);
            if (pocsag_bch_correct(&x, 2) != 1 || x != c) bad1++;
            x = c ^ (1u << i);
            if (pocsag_bch_correct(&x, 1) != 1 || x != c) bad1++;
            for (int j = i + 1; j < 32; ++j) {
                x = c ^ (1u << i) ^ (1u << j);
                if (pocsag_bch_correct(&x, 2) != 2 || x != c) bad2++;
                x = c ^ (1u << i) ^ (1u << j);
                if (pocsag_bch_correct(&x, 1) != -1) bad2lim++;
                for (int k = j + 1; k < 32; ++k) {
                    x = c ^ (1u << i) ^ (1u << j) ^ (1u << k);
                    if (pocsag_bch_correct(&x, 2) != -1) bad3++;
                }
            }
        }
    }
    printf("BCH: 40 codewords x (32 single, 496 double, 4960 triple) error patterns: "
           "enc %d, 1-bit %d, 2-bit %d, 2-bit@max1 %d, 3-bit undetected %d failures\n",
           badenc, bad1, bad2, bad2lim, bad3);
    CHECK(!badenc && !bad1 && !bad2 && !bad2lim && !bad3, "BCH");
}

/* ------------------------------------------------------------------ transmitter */

typedef struct { uint32_t addr; int func, type; const char *text; } txmsg_t;

#define MAXCW 4096
typedef struct { uint32_t cw[MAXCW]; int n, pos; } stream_t;

static void emit(stream_t *s, uint32_t c)
{
    if (s->pos == 16) s->pos = 0;
    if (s->pos == 0) s->cw[s->n++] = POCSAG_SYNC;
    s->cw[s->n++] = c;
    s->pos++;
}

static const char NUMSET[] = "0123456789*U -)(";

static void encode_msgs(stream_t *s, const txmsg_t *m, int nm)
{
    s->n = 0; s->pos = 0;
    for (int i = 0; i < nm; ++i) {
        int f = (int)(m[i].addr & 7);
        if (s->pos % 16 > 2 * f + 1) while (s->pos != 16) emit(s, POCSAG_IDLE);
        while (s->pos % 16 < 2 * f) emit(s, POCSAG_IDLE);
        emit(s, pocsag_bch_encode(((m[i].addr >> 3) << 2) | (uint32_t)m[i].func));
        const char *t = m[i].text;
        if (m[i].type == POCSAG_NUMERIC) {
            int n = (int)strlen(t);
            for (int k = 0; k < n; k += 5) {
                uint32_t d = 0;
                for (int j = 0; j < 5; ++j) {
                    unsigned v = 0xC;
                    if (k + j < n) v = (unsigned)(strchr(NUMSET, t[k + j]) - NUMSET);
                    unsigned r = ((v & 1) << 3) | ((v & 2) << 1) | ((v & 4) >> 1) | ((v & 8) >> 3);
                    d = (d << 4) | r;
                }
                emit(s, pocsag_bch_encode((1u << 20) | d));
            }
        } else if (m[i].type == POCSAG_ALPHA) {
            int n = (int)strlen(t), nb = 7 * n, ncw = (nb + 19) / 20;
            for (int k = 0; k < ncw; ++k) {
                uint32_t d = 0;
                for (int b = 0; b < 20; ++b) {
                    int bit = 20 * k + b, v = 0;
                    if (bit < nb) v = ((unsigned char)t[bit / 7] >> (bit % 7)) & 1;
                    d = (d << 1) | (uint32_t)v;
                }
                emit(s, pocsag_bch_encode((1u << 20) | d));
            }
        }
    }
    while (s->pos != 16) emit(s, POCSAG_IDLE);
}

/* stream -> bits (preamble first); returns the bit count */
static int to_bits(const stream_t *s, uint8_t *bits, int pre)
{
    int n = 0;
    for (int i = 0; i < pre; ++i) bits[n++] = (uint8_t)(!(i & 1));
    for (int i = 0; i < s->n; ++i)
        for (int b = 31; b >= 0; --b) bits[n++] = (s->cw[i] >> b) & 1u;
    return n;
}

/* ------------------------------------------------------------------ channel + receiver */

typedef struct {
    int n;
    pocsag_msg_t m[256];
} got_t;

static void on_msg(const pocsag_msg_t *m, void *u)
{
    got_t *g = u;
    if (g->n < 256) g->m[g->n++] = *m;
}

typedef struct {
    double off_hz;         /* signal above the dial */
    double shift_hz;       /* dial above the LO (sonde_iq shift) */
    int    invert;         /* deviation sense inverted at the transmitter */
    int    slot_swap;      /* I and Q slots swapped vs what sonde_iq is told */
    double cnr_db;         /* in a 12.5 kHz channel; > 200 = no noise */
    double clock_err;      /* relative symbol-clock error */
    double lead_s, tail_s; /* noise before / after */
} chan_t;

static sonde_iq_t g_sq;
static sonde_iq_sample_t g_ring[SONDE_IQ_RING_DEFAULT];
static FILE *g_dump;

typedef struct {
    pocsag_rx_t *rx;
    int16_t lr[2 * BLOCK];
    int nlr;
    double ph, phn;
} rxrun_t;

static void flush_block(rxrun_t *r)
{
    sonde_iq_process(&g_sq, r->lr, (size_t)r->nlr);
    r->nlr = 0;
    sonde_iq_sample_t buf[512];
    size_t k;
    while ((k = sonde_iq_read(&g_sq, buf, 512)) > 0) {
        if (g_dump) fwrite(buf, sizeof buf[0], k, g_dump);
        pocsag_rx_process(r->rx, (const int16_t *)buf, k);
    }
}

static inline int16_t clip16(double v)
{
    if (v > 32767.0) return 32767;
    if (v < -32768.0) return -32768;
    return (int16_t)lrint(v);
}

static void put(rxrun_t *r, const chan_t *c, double I, double Q, double sigma)
{
    I += sigma * gauss(); Q += sigma * gauss();
    int16_t si = clip16(I), sq = clip16(Q);
    if (c->slot_swap) { int16_t t = si; si = sq; sq = t; }
    r->lr[2 * r->nlr] = sq;          /* L = Q */
    r->lr[2 * r->nlr + 1] = si;      /* R = I */
    if (++r->nlr == BLOCK) flush_block(r);
}

static double sigma_for(const chan_t *c)
{
    if (c->cnr_db > 200) return 0.0;
    /* complex noise power 2 sigma^2 over 160 kHz; C = AMP^2 in 12.5 kHz */
    double n125 = AMP * AMP / pow(10.0, c->cnr_db / 10.0);
    return sqrt(n125 * FS / 12500.0 / 2.0);
}

static void noise_secs(rxrun_t *r, const chan_t *c, double secs)
{
    double sg = sigma_for(c);
    long n = (long)(secs * FS);
    for (long i = 0; i < n; ++i) put(r, c, 0.0, 0.0, sg);
}

/* bits as 2FSK into the receiver */
static void modulate(rxrun_t *r, const chan_t *c, const uint8_t *bits, int nb, int baud)
{
    double sg = sigma_for(c);
    double spb = FS / (baud * (1.0 + c->clock_err)), acc = 0.0;
    double w0 = 2.0 * M_PI * (c->shift_hz + c->off_hz) / FS;
    double wd = 2.0 * M_PI * DEV / FS * (c->invert ? -1.0 : 1.0);
    for (int b = 0; b < nb; ++b) {
        acc += spb;
        int ns = (int)acc; acc -= ns;
        double w = w0 + (bits[b] ? -wd : wd);
        for (int i = 0; i < ns; ++i) {
            r->ph += w;
            if (r->ph > M_PI) r->ph -= 2 * M_PI;
            if (r->ph < -M_PI) r->ph += 2 * M_PI;
            put(r, c, AMP * cos(r->ph), AMP * sin(r->ph), sg);
        }
    }
}

static void rx_begin(rxrun_t *r, got_t *g, const chan_t *c)
{
    memset(r, 0, sizeof *r);
    memset(g, 0, sizeof *g);
    sonde_iq_init(&g_sq, g_ring, SONDE_IQ_RING_DEFAULT);
    sonde_iq_set_shift(&g_sq, (float)c->shift_hz);
    sonde_iq_enable(&g_sq, 1);
    r->rx = pocsag_rx_create(SONDE_IQ_FS_OUT, on_msg, g);
    r->ph = urand() * 2 * M_PI;
}

static pocsag_stats_t g_last;
static void rx_end(rxrun_t *r)
{
    if (r->nlr) flush_block(r);
    pocsag_rx_get_stats(r->rx, &g_last);
    pocsag_rx_destroy(r->rx);
}

/* one transmission; returns the number of expected messages decoded exactly,
 * *extra = decoded messages that match none */
static int run_tx(const txmsg_t *m, int nm, int baud, const chan_t *c, int *extra, int *inv_seen, int verbose)
{
    static stream_t s;
    static uint8_t bits[600 + 32 * MAXCW];
    encode_msgs(&s, m, nm);
    int nb = to_bits(&s, bits, 576);
    rxrun_t r; static got_t g;
    rx_begin(&r, &g, c);
    noise_secs(&r, c, c->lead_s + 0.05 * urand());
    modulate(&r, c, bits, nb, baud);
    noise_secs(&r, c, c->tail_s);
    rx_end(&r);
    int ok = 0;
    uint8_t used[256] = { 0 };
    for (int i = 0; i < nm; ++i) {
        int found = 0;
        for (int k = 0; k < g.n; ++k) {
            const pocsag_msg_t *x = &g.m[k];
            if (used[k] || x->address != m[i].addr || x->function != m[i].func) continue;
            if (x->type == m[i].type && x->baud == baud && !strcmp(x->text, m[i].text)) { used[k] = 1; found = 1; break; }
        }
        ok += found;
        if (!found && verbose) printf("    missing: %u f%d '%s'\n", m[i].addr, m[i].func, m[i].text);
    }
    int ex = 0;
    for (int k = 0; k < g.n; ++k) if (!used[k]) {
        int known = 0;      /* a garbled copy of a sent message (same address) is not a false one */
        for (int i = 0; i < nm; ++i) known |= g.m[k].address == m[i].addr;
        if (!known) ex++;
        if (verbose) printf("    %s: %u f%d t%d %dBd inv%d err%d bad%d '%s'\n", known ? "garbled" : "EXTRA",
                            g.m[k].address, g.m[k].function, g.m[k].type, g.m[k].baud, g.m[k].inverted,
                            g.m[k].errors, g.m[k].bad_codewords, g.m[k].text);
    }
    if (extra) *extra = ex;
    if (inv_seen) { *inv_seen = 0; for (int k = 0; k < g.n; ++k) *inv_seen |= g.m[k].inverted << (k ? 1 : 0); }
    return ok;
}

/* ------------------------------------------------------------------ test sets */

static const txmsg_t SET[] = {
    { 1234567, 0, POCSAG_NUMERIC, "0123456789" },
    { 1234568, 3, POCSAG_ALPHA,   "Hello POCSAG world! The quick brown fox jumps over the lazy dog 0123456789." },
    { 200,     1, POCSAG_TONE,    "" },
    { 201,     0, POCSAG_NUMERIC, "112 U-(3)45" },
    { 2097151, 3, POCSAG_ALPHA,   "Line1<CR><LF>Line2" },     /* text with CR LF (sent as control chars) */
    { 5,       0, POCSAG_ALPHA,   "ALPHA SENT WITH FUNCTION 0" },
    { 6,       3, POCSAG_NUMERIC, "5551234" },
    { 77777,   2, POCSAG_ALPHA,   "func 2 alpha: ok?" },
    { 800000,  3, POCSAG_ALPHA,
      "A long message of two hundred characters, which spans several batches: "
      "Lorem ipsum dolor sit amet, consectetur adipiscing elit, sed do eiusmod "
      "tempor incididunt ut labore et dolore magna aliqua. Ut enim ad minim." },
    { 13,      0, POCSAG_NUMERIC, "999" },
};
#define NSET ((int)(sizeof SET / sizeof SET[0]))

/* the transmitted form of SET[] (CR/LF as control characters, an EOT pad on one) */
static txmsg_t g_tx[NSET];
static char g_txt[NSET][260];
static void make_tx(void)
{
    for (int i = 0; i < NSET; ++i) {
        g_tx[i] = SET[i];
        const char *p = SET[i].text; char *q = g_txt[i];
        while (*p) {
            if (!strncmp(p, "<CR>", 4)) { *q++ = '\r'; p += 4; }
            else if (!strncmp(p, "<LF>", 4)) { *q++ = '\n'; p += 4; }
            else *q++ = *p++;
        }
        if (i == 7) *q++ = 4;        /* EOT padding */
        *q = 0;
        g_tx[i].text = g_txt[i];
    }
}

/* run SET (as transmitted) but compare to SET (as escaped) */
static int run_set(int baud, const chan_t *c, int *extra, int verbose)
{
    static stream_t s;
    static uint8_t bits[600 + 32 * MAXCW];
    encode_msgs(&s, g_tx, NSET);
    int nb = to_bits(&s, bits, 576);
    rxrun_t r; static got_t g;
    rx_begin(&r, &g, c);
    noise_secs(&r, c, c->lead_s);
    modulate(&r, c, bits, nb, baud);
    noise_secs(&r, c, c->tail_s);
    rx_end(&r);
    int ok = 0, ex = 0;
    for (int i = 0; i < NSET; ++i) {
        int found = 0;
        for (int k = 0; k < g.n; ++k)
            if (g.m[k].address == SET[i].addr && g.m[k].function == SET[i].func && g.m[k].type == SET[i].type &&
                g.m[k].baud == baud && g.m[k].inverted == (c->invert ^ c->slot_swap) && !strcmp(g.m[k].text, SET[i].text))
                found = 1;
        ok += found;
        if (!found && verbose) printf("    missing %u '%s'\n", SET[i].addr, SET[i].text);
        if (!found && verbose && i == 0) printf("    stats: syncs %u batches %u ok %u corr %u bad %u\n", g_last.syncs, g_last.batches, g_last.cw_ok, g_last.cw_corrected, g_last.cw_bad);
    }
    for (int k = 0; k < g.n; ++k) {
        int known = 0;
        for (int i = 0; i < NSET; ++i) known |= g.m[k].address == SET[i].addr;
        ex += !known;
        if (verbose && (!known || g.n != NSET || ok != NSET))
            printf("    got %u f%d t%d inv%d err%u '%s'\n", g.m[k].address, g.m[k].function, g.m[k].type,
                   g.m[k].inverted, g.m[k].errors, g.m[k].text);
    }
    if (g.n != NSET) ex += g.n > NSET ? g.n - NSET : 0;
    *extra = ex;
    return ok;
}

/* random messages for the sensitivity sweep */
static void random_msgs(txmsg_t *m, char (*buf)[64], int n)
{
    for (int i = 0; i < n; ++i) {
        m[i].addr = (rnd32() & 0x1FFFFF) | 8;
        m[i].func = (int)(rnd32() & 1) * 3;
        m[i].type = m[i].func ? POCSAG_ALPHA : POCSAG_NUMERIC;
        int len = 5 + (int)(rnd32() % (m[i].func ? 40 : 15));
        for (int k = 0; k < len; ++k)
            buf[i][k] = m[i].func ? (char)('A' + rnd32() % 26) : (char)('0' + rnd32() % 10);
        buf[i][len] = 0;
        m[i].text = buf[i];
    }
}

int main(int argc, char **argv)
{
    int quick = argc > 1 && !strcmp(argv[1], "quick");
    for (int i = 0; i < 65536; ++i) g_gtab[i] = (float)gauss_slow();
    make_tx();
    printf("pocsag_rx state: %zu bytes\n", pocsag_rx_state_size());
    CHECK(pocsag_rx_state_size() < 32768, "state size");

    if (argc > 2 && !strcmp(argv[1], "dump")) {
        /* 32 kHz IQ for the M7 bench: SET at each rate, CNR 20 dB, +1 kHz */
        g_dump = fopen(argv[2], "wb");
        if (!g_dump) return 1;
        chan_t c = { .off_hz = 1000, .cnr_db = 20, .lead_s = 0.5, .tail_s = 0.5 };
        int ex, tot = 0;
        for (int b = 0; b < 3; ++b) tot += run_set((int[]){ 512, 1200, 2400 }[b], &c, &ex, 0);
        fclose(g_dump);
        printf("dumped %s (%d of %d messages decode)\n", argv[2], tot, 3 * NSET);
        return 0;
    }

    if (argc > 6 && !strcmp(argv[1], "case")) {
        chan_t c = { .off_hz = atof(argv[3]), .invert = atoi(argv[4]), .slot_swap = atoi(argv[5]),
                     .cnr_db = atof(argv[6]), .lead_s = 0.3, .tail_s = 0.3 };
        if (getenv("SEED")) g_rng += strtoull(getenv("SEED"), NULL, 0) * 0x9E3779B97F4A7C15ull;
        int ex, ok = run_set(atoi(argv[2]), &c, &ex, 1);
        printf("case: %d/%d, %d false\n", ok, NSET, ex);
        return 0;
    }
    test_bch();

    clock_t t0 = clock();
    static const int BAUDS[3] = { 512, 1200, 2400 };
    /* every message, every rate, both polarities, offsets */
    {
        const double offs[] = { -2000, 0, 2000 };
        for (int b = 0; b < 3; ++b)
            for (int o = 0; o < 3; ++o)
                for (int p = 0; p < 4; ++p) {
                    if (quick && o != 2) continue;
                    chan_t c = { .off_hz = offs[o], .invert = p & 1, .slot_swap = p >> 1, .cnr_db = 25,
                                 .lead_s = 0.3, .tail_s = 0.3, .shift_hz = (p == 0) ? 12000 : 0 };
                    int ex, ok = run_set(BAUDS[b], &c, &ex, 1);
                    printf("%4d Bd off %+5.0f Hz inv %d swap %d shift %5.0f: %2d/%d messages, %d false\n",
                           BAUDS[b], offs[o], c.invert, c.slot_swap, c.shift_hz, ok, NSET, ex);
                    CHECK(ok == NSET && ex == 0, "set %d Bd off %.0f p %d", BAUDS[b], offs[o], p);
                }
    }
    /* symbol clock error, max offset, no noise */
    for (int b = 0; b < 3; ++b) {
        const double ce[] = { -1e-3, 1e-3 };
        for (int k = 0; k < 2; ++k) {
            chan_t c = { .off_hz = -2000, .cnr_db = 300, .clock_err = ce[k], .lead_s = 0.2, .tail_s = 0.2 };
            int ex, ok = run_set(BAUDS[b], &c, &ex, 1);
            printf("%4d Bd clock %+.0f ppm, no noise: %d/%d\n", BAUDS[b], ce[k] * 1e6, ok, NSET);
            CHECK(ok == NSET && ex == 0, "clock err");
        }
    }

    /* decode rate vs CNR */
    {
        const double cnrs[] = { -6, -4, -2, 0, 2, 4, 6, 8, 10 };
        const int ncnr = 9, ntx = quick ? 2 : 6, nper = 8;
        int false_total = 0, false_low = 0;
        printf("decode rate vs CNR (12.5 kHz), %d random messages per point, offset random +-2 kHz:\n", ntx * nper);
        printf("  CNR dB :");
        for (int i = 0; i < ncnr; ++i) printf(" %6.0f", cnrs[i]);
        printf("\n");
        for (int b = 0; b < 3; ++b) {
            printf("  %4d Bd:", BAUDS[b]);
            for (int i = 0; i < ncnr; ++i) {
                int ok = 0, tot = 0;
                for (int t = 0; t < ntx; ++t) {
                    txmsg_t m[8]; char buf[8][64];
                    random_msgs(m, buf, nper);
                    chan_t c = { .off_hz = (urand() * 2 - 1) * 2000, .invert = (int)(rnd32() & 1),
                                 .cnr_db = cnrs[i], .lead_s = 0.2, .tail_s = 0.2 };
                    int ex;
                    ok += run_tx(m, nper, BAUDS[b], &c, &ex, NULL, getenv("V") != NULL);
                    tot += nper;
                    if (cnrs[i] >= 2) false_total += ex; else false_low += ex;
                }
                printf(" %5.0f%%", 100.0 * ok / tot);
                if (cnrs[i] >= 8) CHECK(ok == tot, "%d Bd at CNR %.0f: %d/%d", BAUDS[b], cnrs[i], ok, tot);
            }
            printf("   (Eb/N0 = CNR + %.1f dB)\n", 10 * log10(12500.0 / BAUDS[b]));
        }
        printf("  false messages (unknown address) in the sweep: %d at CNR >= 2 dB, %d below\n", false_total, false_low);
        CHECK(false_total == 0, "false messages in sweep");
    }

    /* noise only, and continuous FSK with random data at each rate */
    {
        double secs = quick ? 20 : 600;
        chan_t c = { .cnr_db = 10 };
        rxrun_t r; static got_t g;
        rx_begin(&r, &g, &c);
        for (double t = 0; t < secs; t += 10.0) {
            c.cnr_db = 0 + 20 * urand();   /* the noise level wanders */
            noise_secs(&r, &c, 10.0);
        }
        pocsag_stats_t st; pocsag_rx_get_stats(r.rx, &st);
        rx_end(&r);
        printf("noise only %.0f s: %d messages, %u syncs, %u batches\n", secs, g.n, st.syncs, st.batches);
        CHECK(g.n == 0, "messages from noise");

        double fsecs = quick ? 10 : 120;
        for (int b = 0; b < 3; ++b) {
            chan_t cf = { .off_hz = 500, .cnr_db = 20 };
            rx_begin(&r, &g, &cf);
            static uint8_t rb[2400 * 10];
            for (double t = 0; t < fsecs; t += 10.0) {
                int nb = BAUDS[b] * 10;
                for (int i = 0; i < nb; ++i) rb[i] = rnd32() & 1;
                modulate(&r, &cf, rb, nb, BAUDS[b]);
            }
            pocsag_rx_get_stats(r.rx, &st);
            rx_end(&r);
            printf("random-data FSK %4d Bd %.0f s: %d messages, %u syncs\n", BAUDS[b], fsecs, g.n, st.syncs);
            CHECK(g.n == 0, "messages from random FSK");
        }
    }

    printf("time %.1f s\n", (double)(clock() - t0) / CLOCKS_PER_SEC);
    printf(g_fail ? "test_pocsag: %d FAILED\n" : "test_pocsag: all passed\n", g_fail);
    return g_fail != 0;
}

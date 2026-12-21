/* test_navtex.c — host test of decoders/navtex_rx on synthetic 16 kHz audio.
 *
 * Independent SITOR-B (CCIR 476 FEC) encoder: text -> CCIR 476 codes with
 * LTRS/FIGS shifts, phasing (alpha in DX, RQ in RX positions), each character
 * sent in a DX position and again five positions later (RX), 7 bits per
 * character, 100 Bd continuous-phase FSK, 170 Hz shift, centre 1000 Hz +
 * offset; white Gaussian noise for an SNR in 500 Hz. Deterministic RNG.
 * Checks: character error rate (Levenshtein / length) clean, at 10 / 6 dB, with
 * mistuning (AFC), inverted tones, the other bit order, a sender clock error;
 * noise only prints (almost) nothing.
 */
#include "navtex_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS 16000
#define MAXS (FS * 200)

static float *g_buf;
static size_t g_n;
static uint64_t g_rng;
static double urand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return ((g_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(void) { double u1 = urand(), u2 = urand(); return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2); }

/* CCIR 476, hex as in the table (1 = B) */
static const struct { unsigned code; char l, f; } TAB[] = {
    {0x47,'A','-'}, {0x72,'B','?'}, {0x1D,'C',':'}, {0x53,'D',0}, {0x56,'E','3'}, {0x1B,'F','!'},
    {0x35,'G','&'}, {0x69,'H',0}, {0x4D,'I','8'}, {0x17,'J',0}, {0x1E,'K','('}, {0x65,'L',')'},
    {0x39,'M','.'}, {0x59,'N',','}, {0x71,'O','9'}, {0x2D,'P','0'}, {0x2E,'Q','1'}, {0x55,'R','4'},
    {0x4B,'S','\''}, {0x74,'T','5'}, {0x4E,'U','7'}, {0x3C,'V','='}, {0x27,'W','2'}, {0x3A,'X','/'},
    {0x2B,'Y','6'}, {0x63,'Z','+'},
};
enum { ALPHA = 0x0F, RQ = 0x66, FIGS = 0x36, LTRS = 0x5A, SP = 0x5C, LF = 0x6C, CR = 0x78 };

static int text_codes(const char *t, unsigned *out, int max)
{
    int n = 0, figs = -1;
    for (; *t && n < max - 3; ++t) {
        if (*t == '\n') { out[n++] = CR; out[n++] = LF; continue; }
        if (*t == ' ') { out[n++] = SP; continue; }
        int found = 0;
        for (unsigned i = 0; i < sizeof TAB / sizeof TAB[0] && !found; ++i) {
            if (TAB[i].l == *t) { if (figs != 0) { out[n++] = LTRS; figs = 0; } out[n++] = TAB[i].code; found = 1; }
            else if (TAB[i].f == *t) { if (figs != 1) { out[n++] = FIGS; figs = 1; } out[n++] = TAB[i].code; found = 1; }
        }
        if (!found) { fprintf(stderr, "no code for '%c'\n", *t); exit(2); }
    }
    return n;
}

typedef struct { double fc, amp, phase, baud, pos; int inv, msb_first; } gen_t;

static void put_bit(gen_t *g, int b)
{
    if (g->inv) b = !b;
    double f = g->fc + (b ? 85.0 : -85.0);         /* B = the higher tone */
    g->pos += FS / g->baud;
    while ((double)g_n < g->pos && g_n < MAXS) {
        g_buf[g_n++] = (float)(g->amp * sin(g->phase));
        g->phase += 2 * M_PI * f / FS;
    }
    g->phase = fmod(g->phase, 2 * M_PI);
}

static void put_code(gen_t *g, unsigned c)
{
    for (int i = 0; i < 7; ++i) put_bit(g, (c >> (g->msb_first ? 6 - i : i)) & 1);
}

static void put_silence(double s) { for (size_t k = 0; k < (size_t)(s * FS) && g_n < MAXS; ++k) g_buf[g_n++] = 0; }

/* phasing, then the message with FEC interleave, then the end phasing */
static void gen_msg(gen_t *g, const char *text, double phasing_s)
{
    static unsigned m[4096];
    int n = text_codes(text, m, 4096);
    int np = (int)(phasing_s * g->baud / 14);       /* DX+RX pairs */
    for (int k = 0; k < np; ++k) { put_code(g, ALPHA); put_code(g, RQ); }
    for (int k = 0; k < n + 2; ++k) {
        put_code(g, k < n ? m[k] : ALPHA);
        put_code(g, k - 2 >= 0 ? m[k - 2] : RQ);
    }
    for (int k = 0; k < 20; ++k) { put_code(g, ALPHA); put_code(g, RQ); }
}

static void add_noise(double snr_db, double amp)
{
    /* signal power amp^2/2; noise in 500 Hz of the 8 kHz band */
    double pn = amp * amp / 2 / pow(10, snr_db / 10) * (FS / 2.0) / 500.0;
    double s = sqrt(pn);
    for (size_t i = 0; i < g_n; ++i) g_buf[i] += (float)(s * gauss());
}

static char g_out[16384];
static size_t g_on;
static void cb(const char *t, void *u) { (void)u; size_t l = strlen(t); if (g_on + l < sizeof g_out) { memcpy(g_out + g_on, t, l); g_on += l; g_out[g_on] = 0; } }

static int lev(const char *a, const char *b)
{
    int la = (int)strlen(a), lb = (int)strlen(b);
    int *p = malloc((lb + 1) * sizeof *p), *q = malloc((lb + 1) * sizeof *q);
    for (int j = 0; j <= lb; ++j) p[j] = j;
    for (int i = 1; i <= la; ++i) {
        q[0] = i;
        for (int j = 1; j <= lb; ++j) {
            int c = p[j - 1] + (a[i - 1] != b[j - 1]);
            if (p[j] + 1 < c) c = p[j] + 1;
            if (q[j - 1] + 1 < c) c = q[j - 1] + 1;
            q[j] = c;
        }
        int *t = p; p = q; q = t;
    }
    int r = p[lb]; free(p); free(q);
    return r;
}

/* the decoded text, whitespace runs collapsed to one space, trimmed */
static void squash(const char *in, char *o, size_t n)
{
    size_t k = 0; int sp = 1;
    for (; *in && k + 1 < n; ++in) {
        if (*in == ' ' || *in == '\n') { if (!sp) o[k++] = ' '; sp = 1; }
        else { o[k++] = *in; sp = 0; }
    }
    while (k && o[k - 1] == ' ') k--;
    o[k] = 0;
}

static const char *MSG =
    "ZCZC NA01\n"
    "290930 UTC DEC 26\n"
    "NAVAREA X 123/26 BASS STRAIT.\n"
    "1. LIGHT 38-29.5S 145-07.1E UNLIT.\n"
    "2. CANCEL THIS MSG 301000 UTC DEC 26=\n"
    "NNNN\n";

static int g_fail;

static double run(const char *name, double snr, double off, int inv, int msb, double ppm, double max_cer)
{
    g_n = 0; g_on = 0; g_out[0] = 0; g_rng = 0x1234567;
    gen_t g = { 1000.0 + off, 0.3, 0, 100.0 * (1 + ppm * 1e-6), 0, inv, msb };
    put_silence(1.0);
    gen_msg(&g, MSG, 6.0);
    put_silence(1.0);
    if (snr < 99) add_noise(snr, 0.3);
    static navtex_rx_t rx;
    navtex_rx_cfg_t c; navtex_rx_default_cfg(&c);
    navtex_rx_init(&rx, &c, cb, NULL);
    for (size_t i = 0; i < g_n; i += 256) navtex_rx_push(&rx, g_buf + i, g_n - i < 256 ? g_n - i : 256);
    char a[4096], b[4096];
    squash(MSG, a, sizeof a); squash(g_out, b, sizeof b);
    double cer = (double)lev(a, b) / (double)strlen(a);
    navtex_rx_status_t st; navtex_rx_get_status(&rx, &st);
    int ok = cer <= max_cer;
    printf("%-34s CER %5.1f %%  afc %+4.0f Hz  inv %d lsb %d  chars %u err %u  %s\n", name, cer * 100, st.afc_hz,
           st.inverted, st.bit_lsb_first, st.chars, st.errors, ok ? "ok" : "FAIL");
    if (!ok) { printf("   got: %s\n", b); g_fail++; }
    return cer;
}

int main(int argc, char **argv)
{
    g_buf = malloc(MAXS * sizeof *g_buf);
    if (argc > 1 && !strcmp(argv[1], "sweep")) {
        for (double s = 0; s <= 12; s += 1) { char n[40]; snprintf(n, sizeof n, "SNR %.0f dB", s); run(n, s, 0, 0, 0, 0, 1); }
        return 0;
    }
    run("clean",                     100,    0, 0, 0,   0, 0.0);
    run("SNR 10 dB (500 Hz)",         10,    0, 0, 0,   0, 0.01);
    run("SNR 6 dB",                    6,    0, 0, 0,   0, 0.05);
    run("+90 Hz mistuned (AFC)",      15,   90, 0, 0,   0, 0.02);
    run("-130 Hz mistuned (AFC)",     15, -130, 0, 0,   0, 0.02);
    run("inverted tones",             15,    0, 1, 0,   0, 0.01);
    run("first bit = MSB",            15,    0, 0, 1,   0, 0.01);
    run("inverted + MSB first + 40 Hz",15,  40, 1, 1,   0, 0.02);
    run("sender clock +200 ppm",      15,    0, 0, 0, 200, 0.01);
    run("sender clock -200 ppm",      15,    0, 0, 0,-200, 0.01);
    /* noise only: next to nothing printed */
    {
        g_n = 0; g_on = 0; g_out[0] = 0; g_rng = 99;
        for (size_t i = 0; i < (size_t)FS * 120; ++i) g_buf[g_n++] = (float)(0.1 * gauss());
        static navtex_rx_t rx;
        navtex_rx_cfg_t c; navtex_rx_default_cfg(&c);
        navtex_rx_init(&rx, &c, cb, NULL);
        navtex_rx_push(&rx, g_buf, g_n);
        size_t printed = 0;
        for (size_t i = 0; i < g_on; ++i) if (g_out[i] != '\n' && g_out[i] != ' ') printed++;
        int ok = printed < 20;
        printf("%-34s %zu characters in 120 s  %s\n", "noise only", printed, ok ? "ok" : "FAIL");
        if (!ok) g_fail++;
    }
    printf(g_fail ? "test_navtex: %d FAILED\n" : "test_navtex: all passed\n", g_fail);
    return g_fail != 0;
}

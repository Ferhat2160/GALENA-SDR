/* test_rtty_rx.c — host test of decoders/rtty_rx on synthetic 16 kHz audio.
 *
 * Continuous-phase FSK keyed from Baudot (US-TTY), idle mark, configurable
 * stop length; white Gaussian noise scaled to an SNR in 300 Hz. Deterministic
 * RNG. Checks the character error rate (Levenshtein / length):
 *   - 45.45 / 50 Bd, 170 Hz: CER < 2 % at 5 dB, ~0 at >= 10 dB
 *   - 75 Bd; shifts 85/425/450/850; 1.5 and 2 stop bits; small mistuning
 *   - reversed signal: hint raised, garbage when not handled, clean with
 *     auto_reverse or reverse = true
 *   - unshift-on-space on/off; Min SNR gate on noise only
 */
#include "rtty_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS 16000
#define MAXS (FS * 300)

static float *g_buf;
static size_t g_n;

static uint64_t g_rng;
static double urand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return ((g_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(void)
{
    double u1 = urand(), u2 = urand();
    return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2);
}

/* ---- independent Baudot encoder ---- */
static const char LTRS[] = "\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0";
static const char FIGS[] = "\0" "3\n- \a87\r$4',!:(5\")2#6019?&\0./;\0";
enum { C_LTRS = 0x1F, C_FIGS = 0x1B, C_SPACE = 0x04 };

typedef struct {
    float mark, space, baud, stop, amp;
    double phase;
    int figs;       /* sender shift state */
    int usos;       /* sender assumes receiver unshifts on space */
} gen_t;

static void put_bit(gen_t *g, int mark, double bits)
{
    size_t n = (size_t)(bits * FS / g->baud + 0.5);
    double w = 2 * M_PI * (mark ? g->mark : g->space) / FS;
    for (size_t i = 0; i < n && g_n < MAXS; ++i) {
        g_buf[g_n++] = (float)(g->amp * sin(g->phase));
        g->phase += w;
    }
    g->phase = fmod(g->phase, 2 * M_PI);
}

static void put_code(gen_t *g, int code)
{
    put_bit(g, 0, 1);
    for (int b = 0; b < 5; ++b) put_bit(g, (code >> b) & 1, 1);
    put_bit(g, 1, g->stop);
}

static void put_char(gen_t *g, char c)
{
    if (c == ' ') { put_code(g, C_SPACE); if (g->usos) g->figs = 0; return; }
    for (int i = 0; i < 32; ++i) {
        if (i == C_SPACE || !LTRS[i]) continue;
        if (LTRS[i] == c) { if (g->figs) { put_code(g, C_LTRS); g->figs = 0; } put_code(g, i); return; }
    }
    for (int i = 0; i < 32; ++i) {
        if (i == C_SPACE || !FIGS[i]) continue;
        if (FIGS[i] == c) { if (!g->figs) { put_code(g, C_FIGS); g->figs = 1; } put_code(g, i); return; }
    }
}

static void put_text(gen_t *g, const char *s) { while (*s) put_char(g, *s++); }

static void add_noise(double snr_db_300, float amp)
{
    double ps = amp * amp / 2.0;
    double sigma = sqrt(ps / pow(10.0, snr_db_300 / 10.0) * (FS / 2.0) / 300.0);
    for (size_t i = 0; i < g_n; ++i) g_buf[i] += (float)(sigma * gauss());
}

/* Deterministic pseudo-QSO text: words of letters, numbers, punctuation. */
static void make_text(char *out, size_t len, uint64_t seed)
{
    static const char *words[] = {
        "CQ", "DE", "VK3TR", "K", "RYRYRY", "THE", "QUICK", "BROWN", "FOX", "JUMPS",
        "OVER", "LAZY", "DOG", "599", "TU", "73", "RTTY", "TEST", "QTH", "MELBOURNE",
        "NAME", "STEVE", "RIG", "50W", "14.080", "1234567890", "PSE", "KN", "BTU",
        "WX", "21C", "QSL?", "VIA", "BURO.", "TNX", "FER", "QSO", "-", "(OK)", "$5", "2/3",
    };
    uint64_t r = seed;
    size_t n = 0;
    out[0] = 0;
    while (n + 16 < len) {
        r ^= r << 13; r ^= r >> 7; r ^= r << 17;
        const char *w = words[r % (sizeof words / sizeof words[0])];
        size_t l = strlen(w);
        memcpy(out + n, w, l); n += l;
        out[n++] = ' ';
    }
    out[n - 1] = 0;
}

/* ---- decoding ---- */
static char g_out[16384];
static size_t g_on;
static void on_text(const char *t, void *u)
{
    (void)u;
    size_t l = strlen(t);
    if (g_on + l < sizeof g_out - 1) { memcpy(g_out + g_on, t, l); g_on += l; g_out[g_on] = 0; }
}

static rtty_rx_t g_rx;
static void run(const rtty_rx_cfg_t *cfg, rtty_rx_status_t *st, float *snr_mean)
{
    g_on = 0; g_out[0] = 0;
    rtty_rx_init(&g_rx, cfg, on_text, NULL);
    double acc = 0; int n = 0;
    for (size_t i = 0; i < g_n; i += 256) {
        rtty_rx_push(&g_rx, g_buf + i, (g_n - i) < 256 ? g_n - i : 256);
        if (i > 2 * FS && i + 2 * FS < g_n) { rtty_rx_status_t s; rtty_rx_get_status(&g_rx, &s); acc += s.snr_db; n++; }
    }
    if (st) rtty_rx_get_status(&g_rx, st);
    if (snr_mean) *snr_mean = n ? (float)(acc / n) : 0;
}

static int lev(const char *a, const char *b)
{
    size_t na = strlen(a), nb = strlen(b);
    static int r0[16384], r1[16384];
    for (size_t j = 0; j <= nb; ++j) r0[j] = (int)j;
    for (size_t i = 1; i <= na; ++i) {
        r1[0] = (int)i;
        for (size_t j = 1; j <= nb; ++j) {
            int c = r0[j - 1] + (a[i - 1] != b[j - 1]);
            if (r0[j] + 1 < c) c = r0[j] + 1;
            if (r1[j - 1] + 1 < c) c = r1[j - 1] + 1;
            r1[j] = c;
        }
        memcpy(r0, r1, (nb + 1) * sizeof(int));
    }
    return r0[nb];
}

static void trim(char *dst, const char *s)
{
    while (*s == ' ' || *s == '\n') ++s;
    strcpy(dst, s);
    size_t l = strlen(dst);
    while (l && (dst[l - 1] == ' ' || dst[l - 1] == '\n')) dst[--l] = 0;
}

static int g_fail;
static void check(int ok, const char *what)
{
    printf("  %-4s %s\n", ok ? "ok" : "FAIL", what);
    if (!ok) g_fail++;
}

typedef struct {
    const char *label;
    float baud, shift, snr, stop, offset_hz;
    int sig_reversed, cfg_reverse, auto_rev;
    size_t chars;
    double max_cer;
} case_t;

static double run_case(const case_t *c, uint64_t seed, rtty_rx_status_t *st_out)
{
    static char text[4096], got[16384], want[4096];
    make_text(text, c->chars, seed);
    g_rng = seed * 7919 + 1; g_n = 0;
    float center = 2210.0f + c->offset_hz;
    gen_t g = { center - c->shift / 2, center + c->shift / 2, c->baud, c->stop, 0.3f, 0, 0, 1 };
    if (c->sig_reversed) { float t = g.mark; g.mark = g.space; g.space = t; }
    put_bit(&g, 1, c->baud * 1.0);                    /* 1 s idle mark */
    put_code(&g, C_LTRS); put_code(&g, C_LTRS);
    put_text(&g, text);
    put_code(&g, C_LTRS);
    put_bit(&g, 1, c->baud * 1.0);
    add_noise(c->snr, g.amp);

    rtty_rx_cfg_t cfg; rtty_rx_default_cfg(&cfg);
    cfg.baud = c->baud; cfg.shift_hz = c->shift;
    cfg.reverse = c->cfg_reverse; cfg.auto_reverse = c->auto_rev;
    cfg.stop_bits = c->stop;
    rtty_rx_status_t st; float snr;
    run(&cfg, &st, &snr);
    trim(got, g_out); trim(want, text);
    double cer = (double)lev(got, want) / (double)strlen(want);
    char msg[256];
    snprintf(msg, sizeof msg, "%-34s CER=%5.2f%% (%zu ch) snr=%4.1f dB ok/bad=%u/%u%s",
             c->label, 100 * cer, strlen(want), snr, st.frames_ok, st.frames_bad,
             st.reverse_hint ? " REV?" : "");
    check(cer <= c->max_cer, msg);
    if (cer > c->max_cer || getenv("RTTY_DUMP")) printf("       got: \"%s\"\n      want: \"%s\"\n", got, want);
    if (st_out) *st_out = st;
    return cer;
}

int main(void)
{
    g_buf = malloc(sizeof(float) * MAXS);
    printf("test_rtty_rx\n");

    static const case_t cases[] = {
        /* label                          baud   shift  snr  stop  off  rev cfg auto chars  max */
        { "45.45 Bd 170 Hz 20 dB",        45.45f, 170, 20, 1.5f, 0, 0, 0, 0, 600, 0.0 },
        { "45.45 Bd 170 Hz 10 dB",        45.45f, 170, 10, 1.5f, 0, 0, 0, 0, 1000, 0.002 },
        { "45.45 Bd 170 Hz 5 dB",         45.45f, 170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "45.45 Bd 170 Hz 5 dB (seed 2)",45.45f, 170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "45.45 Bd 170 Hz 5 dB (seed 3)",45.45f, 170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "50 Bd 170 Hz 5 dB",            50.0f,  170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "50 Bd 170 Hz 5 dB (seed 2)",   50.0f,  170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "50 Bd 170 Hz 5 dB (seed 3)",   50.0f,  170,  5, 1.5f, 0, 0, 0, 0, 1500, 0.02 },
        { "75 Bd 170 Hz 7 dB",            75.0f,  170,  7, 1.5f, 0, 0, 0, 0, 1000, 0.02 },
        { "75 Bd 170 Hz 10 dB",           75.0f,  170, 10, 1.5f, 0, 0, 0, 0, 1000, 0.005 },
        { "45.45 Bd 85 Hz 10 dB",         45.45f,  85, 10, 1.5f, 0, 0, 0, 0, 600, 0.005 },
        { "45.45 Bd 425 Hz 10 dB",        45.45f, 425, 10, 1.5f, 0, 0, 0, 0, 600, 0.002 },
        { "45.45 Bd 450 Hz 10 dB",        45.45f, 450, 10, 1.5f, 0, 0, 0, 0, 600, 0.002 },
        { "50 Bd 850 Hz 10 dB",           50.0f,  850, 10, 1.5f, 0, 0, 0, 0, 600, 0.002 },
        { "45.45 Bd 2 stop bits 10 dB",   45.45f, 170, 10, 2.0f, 0, 0, 0, 0, 600, 0.002 },
        { "45.45 Bd 1 stop bit 10 dB",    45.45f, 170, 10, 1.0f, 0, 0, 0, 0, 600, 0.005 },
        { "45.45 Bd mistuned +10 Hz 8 dB",45.45f, 170,  8, 1.5f, 10, 0, 0, 0, 600, 0.01 },
        { "reversed sig, cfg reverse",    45.45f, 170, 10, 1.5f, 0, 1, 1, 0, 600, 0.002 },
        { "reversed sig, auto_reverse",   45.45f, 170, 10, 1.5f, 0, 1, 0, 1, 600, 0.03 },
        { "normal sig, auto_reverse on",  45.45f, 170,  5, 1.5f, 0, 0, 0, 1, 1500, 0.02 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i)
        run_case(&cases[i], 1000 + i, NULL);

    /* reversed signal, decoder not told: must be garbage and flagged */
    {
        case_t c = { "reversed sig, normal cfg", 45.45f, 170, 10, 1.5f, 0, 1, 0, 0, 300, 1.0 };
        rtty_rx_status_t st;
        double cer = run_case(&c, 77, &st);
        char msg[128];
        snprintf(msg, sizeof msg, "  -> polarity hint raised and copy is garbage (CER %.0f%%)", 100 * cer);
        check(st.reverse_hint && cer > 0.5, msg);
    }

    /* unshift on space: sender never re-sends FIGS after a space */
    {
        for (int usos = 0; usos < 2; ++usos) {
            g_rng = 5; g_n = 0;
            gen_t g = { 2125, 2295, 45.45f, 1.5f, 0.3f, 0, 0, 0 };
            put_bit(&g, 1, 45);
            put_code(&g, C_LTRS);
            put_text(&g, "QTH 123 456 ABC");      /* sender (usos=0) stays in FIGS across spaces */
            put_bit(&g, 1, 45);
            add_noise(20, g.amp);
            rtty_rx_cfg_t cfg; rtty_rx_default_cfg(&cfg);
            cfg.unshift_on_space = usos;
            run(&cfg, NULL, NULL);
            const char *want = usos ? "QTH 123 RTY ABC" : "QTH 123 456 ABC";
            char got[64]; trim(got, g_out);
            char msg[256];
            snprintf(msg, sizeof msg, "unshift_on_space=%d -> \"%s\" (want \"%s\")", usos, got, want);
            check(!strcmp(got, want), msg);
        }
    }

    /* noise only: gate keeps quiet; gate open copies garbage */
    {
        g_rng = 99; g_n = 0;
        size_t n = 60 * FS;
        for (size_t i = 0; i < n; ++i) g_buf[g_n++] = 0;
        add_noise(0, 0.3f);
        rtty_rx_cfg_t cfg; rtty_rx_default_cfg(&cfg);
        float snr;
        run(&cfg, NULL, &snr);
        char msg[128];
        snprintf(msg, sizeof msg, "noise only 60 s: %zu chars, mean snr %.1f dB (<= 5)", g_on, snr);
        check(g_on <= 5, msg);
        cfg.min_snr_db = -100;
        run(&cfg, NULL, NULL);
        snprintf(msg, sizeof msg, "noise only, gate open: %zu chars (gate is what stops them)", g_on);
        check(g_on > 20, msg);
    }

    free(g_buf);
    printf(g_fail ? "test_rtty_rx: %d FAILED\n" : "test_rtty_rx: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}

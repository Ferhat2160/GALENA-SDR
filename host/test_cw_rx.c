/* test_cw_rx.c — host test of decoders/cw_rx on synthetic 16 kHz audio.
 *
 * Signals: keyed sine with 5 ms raised-cosine edges, element/space timing
 * jitter (uniform +-10 %), white Gaussian noise scaled so the SNR is given in
 * a 500 Hz bandwidth (signal power while key-down). Deterministic RNG.
 * Checks: error-free copy at >= 10 dB / 500 Hz from 5 to 50 WPM, speed change
 * 12 -> 30 WPM, auto-pitch, WPM estimate, Min SNR gate on noise only.
 */
#include "cw_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS 16000
#define MAXS (FS * 400)

static float *g_buf;
static size_t g_n;

/* ---- deterministic RNG ---- */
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

/* ---- independent encoder table ---- */
static const struct { const char *t, *p; } enc[] = {
    {"A", ".-"}, {"B", "-..."}, {"C", "-.-."}, {"D", "-.."}, {"E", "."}, {"F", "..-."},
    {"G", "--."}, {"H", "...."}, {"I", ".."}, {"J", ".---"}, {"K", "-.-"}, {"L", ".-.."},
    {"M", "--"}, {"N", "-."}, {"O", "---"}, {"P", ".--."}, {"Q", "--.-"}, {"R", ".-."},
    {"S", "..."}, {"T", "-"}, {"U", "..-"}, {"V", "...-"}, {"W", ".--"}, {"X", "-..-"},
    {"Y", "-.--"}, {"Z", "--.."}, {"0", "-----"}, {"1", ".----"}, {"2", "..---"},
    {"3", "...--"}, {"4", "....-"}, {"5", "....."}, {"6", "-...."}, {"7", "--..."},
    {"8", "---.."}, {"9", "----."}, {".", ".-.-.-"}, {",", "--..--"}, {"?", "..--.."},
    {"/", "-..-."}, {"-", "-....-"}, {"'", ".----."}, {":", "---..."}, {"@", ".--.-."},
    {"<AR>", ".-.-."}, {"<SK>", "...-.-"}, {"<BT>", "-...-"}, {"<KN>", "-.--."},
};

static const char *pattern_of(const char *s, int *len)
{
    for (size_t i = 0; i < sizeof enc / sizeof enc[0]; ++i) {
        size_t l = strlen(enc[i].t);
        if (!strncmp(s, enc[i].t, l)) { *len = (int)l; return enc[i].p; }
    }
    *len = 1; return NULL;
}

/* ---- signal generation ---- */
typedef struct { float pitch, amp, jitter; double phase; } gen_t;

static double jit(const gen_t *g) { return 1.0 + g->jitter * (2.0 * urand() - 1.0); }

static void put_tone(gen_t *g, double ms, int on)
{
    size_t n = (size_t)(ms * FS / 1000.0 + 0.5);
    size_t edge = (size_t)(0.005 * FS);
    if (edge * 2 > n) edge = n / 2;
    double w = 2 * M_PI * g->pitch / FS;
    for (size_t i = 0; i < n && g_n < MAXS; ++i) {
        double a = 0;
        if (on) {
            a = g->amp;
            if (i < edge) a *= 0.5 - 0.5 * cos(M_PI * (double)i / edge);
            else if (i >= n - edge) a *= 0.5 - 0.5 * cos(M_PI * (double)(n - i) / edge);
        }
        g_buf[g_n++] = (float)(a * sin(g->phase));
        g->phase += w;
    }
    g->phase = fmod(g->phase, 2 * M_PI);
}

/* Key text at wpm. Word space = 7 dots, char space = 3, element space = 1. */
static void key_text(gen_t *g, const char *s, double wpm)
{
    double dot = 1200.0 / wpm;
    while (*s) {
        if (*s == ' ') { put_tone(g, 4 * dot * jit(g), 0); ++s; continue; }  /* +3 from char gap = 7 */
        int l; const char *p = pattern_of(s, &l);
        s += l;
        if (!p) continue;
        for (; *p; ++p) {
            put_tone(g, (*p == '.' ? 1 : 3) * dot * jit(g), 1);
            put_tone(g, (p[1] ? 1 : 3) * dot * jit(g), 0);
        }
    }
}

static void add_noise(double snr_db_500, float amp)
{
    double ps = amp * amp / 2.0;
    double sigma = sqrt(ps / pow(10.0, snr_db_500 / 10.0) * (FS / 2.0) / 500.0);
    for (size_t i = 0; i < g_n; ++i) g_buf[i] += (float)(sigma * gauss());
}

/* ---- decoding ---- */
static char g_out[8192];
static size_t g_on;
static void on_text(const char *t, void *u)
{
    (void)u;
    size_t l = strlen(t);
    if (g_on + l < sizeof g_out - 1) { memcpy(g_out + g_on, t, l); g_on += l; g_out[g_on] = 0; }
}

static cw_rx_t g_rx;

static void run(const cw_rx_cfg_t *cfg, cw_rx_status_t *st)
{
    g_on = 0; g_out[0] = 0;
    cw_rx_init(&g_rx, cfg, on_text, NULL);
    /* status: wpm at the end, snr averaged while the signal is on (all but
     * the 3 s tail) and after the first second */
    double snr = 0; int ns = 0;
    for (size_t i = 0; i < g_n; i += 160) {          /* 10 ms blocks */
        cw_rx_push(&g_rx, g_buf + i, (g_n - i) < 160 ? g_n - i : 160);
        if (i > FS && i + 3 * FS < g_n) {
            cw_rx_status_t s; cw_rx_get_status(&g_rx, &s);
            snr += s.snr_db; ns++;
        }
    }
    if (st) { cw_rx_get_status(&g_rx, st); if (ns) st->snr_db = (float)(snr / ns); }
}

static int lev(const char *a, const char *b)
{
    size_t na = strlen(a), nb = strlen(b);
    static int r0[8192], r1[8192];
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

/* Trim leading/trailing spaces into dst. */
static void trim(char *dst, const char *s)
{
    while (*s == ' ') ++s;
    strcpy(dst, s);
    size_t l = strlen(dst);
    while (l && dst[l - 1] == ' ') dst[--l] = 0;
}

static int g_fail;
static void check(int ok, const char *what)
{
    printf("  %-4s %s\n", ok ? "ok" : "FAIL", what);
    if (!ok) g_fail++;
}

static const char *TEXT =
    "CQ CQ DE VK3TR VK3TR K <BT> RST 599 599 NAME STEVE QTH MELBOURNE "
    "0123456789 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG. WX FB, TEMP 21C? "
    "RIG 5W/DIPOLE <AR> 73 <KN> TNX FER QSO <SK>";

static const char *SHORT = "CQ DE VK3TR 599 0123456789 <AR> <KN> TU <SK>";

/* Warm-up so the speed tracker sees dots and dashes before the payload. */
static const char *WARM = "VVV VVV ";

static int decode_case(double wpm, float pitch, double snr, double jitter, int auto_pitch,
                       float init_wpm, uint64_t seed, int allow_err, const char *label)
{
    const char *text = wpm < 10 ? SHORT : TEXT;
    g_rng = seed; g_n = 0;
    gen_t g = { pitch, 0.3f, (float)jitter, 0 };
    put_tone(&g, 500, 0);
    key_text(&g, WARM, wpm);
    key_text(&g, text, wpm);
    put_tone(&g, 3000, 0);
    add_noise(snr, g.amp);

    cw_rx_cfg_t cfg; cw_rx_default_cfg(&cfg);
    cfg.auto_pitch = auto_pitch;
    cfg.init_wpm = init_wpm;
    cw_rx_status_t st;
    run(&cfg, &st);

    /* payload: everything after the warm-up's last "V " */
    char got[8192], want[8192];
    const char *p = strstr(g_out, "CQ");
    trim(got, p ? p : g_out);
    trim(want, text);
    int e = lev(got, want);
    char msg[256];
    snprintf(msg, sizeof msg, "%-28s errs=%d/%zu  wpm_est=%.1f mean snr=%.1f dB pitch=%.0f",
             label, e, strlen(want), st.wpm, st.snr_db, st.pitch_hz);
    check(e <= allow_err && fabs(st.wpm - wpm) < 0.15 * wpm, msg);
    if (e > allow_err) printf("       got: \"%s\"\n", got);
    return e;
}

int main(void)
{
    g_buf = malloc(sizeof(float) * MAXS);
    printf("test_cw_rx\n");

    /* clean / 10 dB in 500 Hz, +-10 % jitter, 5..50 WPM */
    static const double speeds[] = { 5, 12, 20, 30, 40, 50 };
    for (size_t i = 0; i < sizeof speeds / sizeof speeds[0]; ++i)
        for (int k = 0; k < 3; ++k) {               /* 3 noise/jitter seeds each */
            char lab[64];
            snprintf(lab, sizeof lab, "%2.0f WPM 10 dB jit10%% s%d", speeds[i], k);
            decode_case(speeds[i], 700, 10, 0.10, 0, 20, 100 + 10 * i + k, 0, lab);
        }
    decode_case(25, 700, 40, 0.0, 0, 20, 7, 0, "25 WPM clean");
    decode_case(18, 700, 6, 0.05, 0, 20, 8, 3, "18 WPM 6 dB (<=3 errs)");

    /* auto-pitch: tone 150 Hz off the configured pitch */
    decode_case(20, 850, 10, 0.10, 1, 20, 9, 0, "auto-pitch 850 Hz");
    decode_case(20, 523, 10, 0.10, 1, 20, 10, 0, "auto-pitch 523 Hz");

    /* speed change 12 -> 30 WPM mid-stream (and back) */
    {
        g_rng = 11; g_n = 0;
        gen_t g = { 700, 0.3f, 0.10f, 0 };
        const char *A = "CQ CQ DE VK3TR VK3TR K ", *B = "TEST 1234 QRS QRQ ALL OK ", *C = "BK QRL? 5NN TU ";
        put_tone(&g, 500, 0);
        key_text(&g, WARM, 12); key_text(&g, A, 12); key_text(&g, B, 30); key_text(&g, C, 12);
        put_tone(&g, 3000, 0);
        add_noise(10, g.amp);
        cw_rx_cfg_t cfg; cw_rx_default_cfg(&cfg);
        run(&cfg, NULL);
        char want[512], got[8192];
        snprintf(want, sizeof want, "%s%s%s", A, B, C);
        const char *p = strstr(g_out, "CQ");
        trim(got, p ? p : g_out);
        char w2[512]; trim(w2, want);
        int e = lev(got, w2);
        char msg[128]; snprintf(msg, sizeof msg, "speed 12->30->12 WPM errs=%d/%zu (<=6)", e, strlen(w2));
        check(e <= 6, msg);
        printf("       got: \"%s\"\n", got);
    }

    /* noise only: Min SNR gate must keep the screen quiet */
    {
        g_rng = 12; g_n = 0;
        gen_t g = { 700, 0.3f, 0, 0 };
        put_tone(&g, 60000, 0);
        add_noise(0, 0.3f);
        cw_rx_cfg_t cfg; cw_rx_default_cfg(&cfg);
        cw_rx_status_t st;
        run(&cfg, &st);
        size_t junk = 0;
        for (size_t i = 0; i < g_on; ++i) junk += g_out[i] != ' ';
        char msg[128]; snprintf(msg, sizeof msg, "noise only 60 s: %zu chars, snr=%.1f dB (<=5)", junk, st.snr_db);
        check(junk <= 5, msg);
        cfg.min_snr_db = -100;     /* gate wide open: decoder copies noise */
        run(&cfg, &st);
        snprintf(msg, sizeof msg, "noise only, gate open: %zu chars (gate is what stops them)", g_on);
        check(g_on > 20, msg);
    }

    free(g_buf);
    printf(g_fail ? "test_cw_rx: %d FAILED\n" : "test_cw_rx: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}

/* test_wefax.c — host test of decoders/wefax_rx on synthetic 16 kHz audio.
 *
 * A radiofax transmission as sent (FM sub-carrier 1500 black .. 2300 Hz white,
 * 120 lpm, 1810 pixels per line): start tone (300 Hz black/white), 30 s of
 * phasing (black, white pulse 5 % centred on the line start), a 300-line test
 * chart, stop tone (450 Hz). It starts at a random point of the line period.
 * White Gaussian noise for an SNR in 2.5 kHz. Checks: one start, one end, the
 * chart's line count, and the decoded chart against the drawn one (best
 * horizontal and vertical offset, mean absolute grey error). Also: a missed
 * start tone (phasing starts the chart), a slight frequency offset.
 * `./test_wefax ppm FILE` writes the decoded chart as a PGM picture.
 */
#include "wefax_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS 16000
#define W 320
#define LINES 300
#define MAXL 400

static float *g_buf;
static size_t g_n, g_max;
static uint64_t g_rng;
static double urand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return ((g_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(void) { double u1 = urand(), u2 = urand(); return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2); }

static double g_ph, g_foff;
static void put(double v)                            /* one 16 kHz sample of grey v */
{
    if (g_n >= g_max) return;
    double f = 1900 + g_foff + 400 * (2 * v - 1);
    g_buf[g_n++] = (float)(0.3 * sin(g_ph));
    g_ph = fmod(g_ph + 2 * M_PI * f / FS, 2 * M_PI);
}

/* the test chart: white, black frame bars, a diagonal, a grey ramp, a block */
static double chart(double x, int line)
{
    if (x < 0.02 || x > 0.98) return 1.0;
    if (fabs(x - 0.25) < 0.02) return 0.0;
    if (fabs(x - (double)line / LINES) < 0.01) return 0.0;
    if (line >= 100 && line < 110) return 0.0;
    if (line >= 250) return x;
    if (line >= 150 && line < 200 && x > 0.6 && x < 0.8) return 0.3;
    return 1.0;
}

static void gen(int start_tone, int phasing, double lead_s, double foff)
{
    g_n = 0; g_ph = 0; g_foff = foff;
    const int L = FS / 2;                            /* 0.5 s per line */
    for (int i = 0; i < (int)(lead_s * FS); ++i) put(1.0);
    if (start_tone) for (int i = 0; i < 5 * FS; ++i) put(((i * 600) / FS) & 1 ? 1.0 : 0.0);
    if (phasing) for (int l = 0; l < 60; ++l) for (int i = 0; i < L; ++i) {
        double x = (double)i / L;
        put(x < 0.025 || x >= 0.975 ? 1.0 : 0.0);
    }
    for (int l = 0; l < LINES; ++l) for (int i = 0; i < L; ++i) put(chart((double)i / L, l));
    for (int i = 0; i < 5 * FS; ++i) put(((i * 900) / FS) & 1 ? 1.0 : 0.0);
    for (int i = 0; i < 3 * FS; ++i) put(1.0);
}

static void add_noise(double snr_db)
{
    double pn = 0.3 * 0.3 / 2 / pow(10, snr_db / 10) * (FS / 2.0) / 2500.0, s = sqrt(pn);
    for (size_t i = 0; i < g_n; ++i) g_buf[i] += (float)(s * gauss());
}

static uint8_t g_img[MAXL][W];
static int g_lines, g_starts, g_ends, g_start_ioc;
static void on_start(int ioc, void *u) { (void)u; g_starts++; g_lines = 0; g_start_ioc = ioc; }
static void on_line(const uint8_t *px, int w, void *u) { (void)u; if (g_lines < MAXL && w == W) memcpy(g_img[g_lines], px, W); g_lines++; }
static void on_end(void *u) { (void)u; g_ends++; }

static int g_fail;

static void run(const char *name, int start_tone, int phasing, double snr, double foff, double max_err, const char *pgm)
{
    g_rng = 77;
    double lead = 0.5 + urand() * 0.5;
    gen(start_tone, phasing, lead, foff);
    if (snr < 99) add_noise(snr);
    g_lines = g_starts = g_ends = 0; g_start_ioc = -1;
    static wefax_rx_t rx;
    wefax_rx_cfg_t c; wefax_rx_default_cfg(&c);
    wefax_rx_cbs_t cbs = { on_start, on_line, on_end };
    wefax_rx_init(&rx, &c, &cbs, NULL);
    for (size_t i = 0; i < g_n; i += 1000) wefax_rx_push(&rx, g_buf + i, g_n - i < 1000 ? g_n - i : 1000);
    /* best offsets */
    double best = 1e9; int bs = 0, bl = 0;
    for (int dl = -3; dl <= 3; ++dl) for (int ds = -12; ds <= 12; ++ds) {
        double e = 0; int n = 0;
        for (int l = 5; l < LINES - 5; ++l) {
            int dlin = l + dl;
            if (dlin < 0 || dlin >= g_lines || dlin >= MAXL) continue;
            for (int x = 0; x < W; ++x) {
                int xs = (x + ds + W) % W;
                e += fabs(g_img[dlin][xs] / 255.0 - chart((x + 0.5) / W, l)); n++;
            }
        }
        if (n && e / n < best) { best = e / n; bs = ds; bl = dl; }
    }
    int ok = g_starts == 1 && g_ends == 1 && abs(g_lines - LINES) <= 3 && best <= max_err && abs(bs) <= 2;
    printf("%-36s starts %d (ioc %d) ends %d lines %d  offset %+d px %+d lines  error %.3f  %s\n", name, g_starts,
           g_start_ioc, g_ends, g_lines, bs, bl, best, ok ? "ok" : "FAIL");
    if (!ok) g_fail++;
    if (pgm) {
        FILE *f = fopen(pgm, "wb");
        if (f) { fprintf(f, "P5 %d %d 255\n", W, g_lines < MAXL ? g_lines : MAXL); fwrite(g_img, W, g_lines < MAXL ? g_lines : MAXL, f); fclose(f); }
    }
}

int main(int argc, char **argv)
{
    g_max = (size_t)FS * 250;
    g_buf = malloc(g_max * sizeof *g_buf);
    const char *pgm = argc > 2 && !strcmp(argv[1], "ppm") ? argv[2] : NULL;
    run("clean",                           1, 1, 100,   0, 0.05, pgm);
    run("SNR 20 dB (2.5 kHz)",             1, 1,  20,   0, 0.08, NULL);
    run("SNR 10 dB",                       1, 1,  10,   0, 0.15, NULL);
    run("start tone missed (phasing)",     0, 1,  20,   0, 0.08, NULL);
    run("mistuned +30 Hz",                 1, 1,  20,  30, 0.10, NULL);
    printf(g_fail ? "test_wefax: %d FAILED\n" : "test_wefax: all passed\n", g_fail);
    return g_fail != 0;
}

/* test_horus.c — host tests for decoders/horus_rx (Project Horus telemetry).
 *
 *  1. Golay table == runtime-generated table (upstream RUN_TIME_TABLES code).
 *  2. horus_l2 encoder == upstream horusdemodlib horus_l2_encode_tx_packet()
 *     golden vectors (built with -DSCRAMBLER -DINTERLEAVER, commit 8cc43de5);
 *     decoder corrects 3 bit errors per codeword.
 *  3. End to end: Horus Binary v1 / v2 (4FSK 100 Bd, 270 Hz spacing, ~1500 Hz,
 *     offset + drift, AWGN) and UKHAS RTTY (7N2 100 Bd 425 Hz; 8N2 50 Bd;
 *     7N1 300 Bd) at 16 kHz into horus_rx_push(); decoded fields checked.
 *  4. Sensitivity sweep (SNR in 3 kHz) -> decode threshold.
 *  5. Noise only, AUTO mode: no decodes.
 *  6. Timing: host CPU per second of audio and the longest push() call.
 *
 * `./test_horus quick` skips the sweep (used by the ASan/UBSan build);
 * `./test_horus dump f.f32` writes audio for host/horus_m7 (make horus_m7).
 */
#include "horus_rx.h"
#include "horus_l2.h"
#include "horus_golay_tab.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS 16000
static int g_fail;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

/* ---- RNG / noise ------------------------------------------------------- */
static uint64_t s_rng = 0x9E3779B97F4A7C15ull;
static double urand(void)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return ((s_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

/* ---- signal buffer ----------------------------------------------------- */
typedef struct { float *x; size_t n, cap; double ph; double t; } sig_t;
static void sig_push(sig_t *s, float v)
{
    if (s->n == s->cap) { s->cap = s->cap ? s->cap * 2 : 65536; s->x = realloc(s->x, s->cap * sizeof(float)); }
    s->x[s->n++] = v;
}
/* tone for nsamp samples, freq f + drift*t (continuous phase), amplitude a (0 = silence) */
static void sig_tone(sig_t *s, double f, double drift, double a, int nsamp)
{
    for (int i = 0; i < nsamp; i++) {
        double fi = f + drift * s->t;
        s->ph += 2.0 * M_PI * fi / FS;
        if (s->ph > 2.0 * M_PI) s->ph -= 2.0 * M_PI;
        sig_push(s, a > 0 ? (float)(a * cos(s->ph)) : 0.0f);
        s->t += 1.0 / FS;
    }
}
static void sig_noise(sig_t *s, double sigma)
{
    for (size_t i = 0; i < s->n; i++) s->x[i] += (float)(sigma * gauss());
}

/* 4FSK: 2 bits per symbol MSB first, tone f1 + sym*sp (codec2 fsk_mod mapping) */
static void mod_4fsk(sig_t *s, const uint8_t *bytes, int nbytes, double f1, double sp, double drift, double a, int baud)
{
    int ts = FS / baud;
    for (int i = 0; i < nbytes; i++)
        for (int k = 3; k >= 0; k--) {
            int sym = (bytes[i] >> (2 * k)) & 3;
            sig_tone(s, f1 + sym * sp, drift, a, ts);
        }
}

/* async serial: start 0, nbits data LSB first, stop bits 1; mark (1) = higher tone */
static void mod_rtty(sig_t *s, const char *txt, int nbits, int stop, double fc, double shift, double drift,
                     double a, int baud)
{
    double ts = (double)FS / baud, acc = 0.0;
    double fm = fc + shift / 2, fsp = fc - shift / 2;
#define BIT(v) do { acc += ts; int n_ = (int)acc; acc -= n_; sig_tone(s, (v) ? fm : fsp, drift, a, n_); } while (0)
    for (const char *p = txt; *p; p++) {
        BIT(0);
        for (int b = 0; b < nbits; b++) BIT((*p >> b) & 1);
        for (int b = 0; b < stop; b++) BIT(1);
    }
#undef BIT
}

/* ---- payloads ---------------------------------------------------------- */
static void put16(uint8_t *b, unsigned v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static void putf(uint8_t *b, float f) { uint32_t u; memcpy(&u, &f, 4); for (int i = 0; i < 4; i++) b[i] = (uint8_t)(u >> (8 * i)); }

static int make_v1(uint8_t *pl, int seq)
{
    pl[0] = 54;                          /* VK3TRO-4FSK */
    put16(&pl[1], (unsigned)seq);
    pl[3] = 1; pl[4] = 23; pl[5] = 45;
    putf(&pl[6], -37.81234f); putf(&pl[10], 144.96321f);
    put16(&pl[14], 12345); pl[16] = 42; pl[17] = 9; pl[18] = (uint8_t)(int8_t)-23; pl[19] = 153;
    put16(&pl[20], horus_crc16(pl, 20));
    return 22;
}
static int make_v2(uint8_t *pl, int seq)
{
    memset(pl, 0, 32);
    put16(&pl[0], 299);                  /* VK3TRO-V2 */
    put16(&pl[2], (unsigned)seq);
    pl[4] = 22; pl[5] = 59; pl[6] = 7;
    putf(&pl[7], -34.9285f); putf(&pl[11], 138.6007f);
    put16(&pl[15], 30123); pl[17] = 88; pl[18] = 11; pl[19] = (uint8_t)(int8_t)-51; pl[20] = 170;
    for (int i = 21; i < 30; i++) pl[i] = (uint8_t)(i * 3);
    put16(&pl[30], horus_crc16(pl, 30));
    return 32;
}
static void make_sentence(char *out, size_t n, int seq)
{
    char body[128];
    snprintf(body, sizeof body, "VK3XYZ,%d,01:23:45,-37.81234,144.96321,12345,7,-12.3,3.21", seq);
    snprintf(out, n, "$$$$$%s*%04X\n", body, horus_crc16((const uint8_t *)body, strlen(body)));
}

/* ---- capture ----------------------------------------------------------- */
#define MAXP 512
static horus_rx_packet_t s_pk[MAXP];
static int s_np;
static void on_pkt(const horus_rx_packet_t *p, void *u)
{
    (void)u;
    if (s_np < MAXP) s_pk[s_np++] = *p;
}

static horus_rx_t *mk(horus_rx_mode_t mode, int rtty_baud, uint8_t framing)
{
    horus_rx_cfg_t c;
    horus_rx_default_cfg(&c);
    c.mode = mode;
    if (rtty_baud) c.rtty_baud = rtty_baud;
    if (framing) c.rtty_framing = framing;
    return horus_rx_create(&c, on_pkt, NULL);
}

static double s_push_max_ms, s_push_tot_s;
static void run(horus_rx_t *h, const sig_t *s)
{
    for (size_t i = 0; i < s->n; i += 1024) {
        size_t c = s->n - i < 1024 ? s->n - i : 1024;
        struct timespec a, b;
        clock_gettime(CLOCK_MONOTONIC, &a);
        horus_rx_push(h, s->x + i, c);
        clock_gettime(CLOCK_MONOTONIC, &b);
        double dt = (b.tv_sec - a.tv_sec) + (b.tv_nsec - a.tv_nsec) * 1e-9;
        s_push_tot_s += dt;
        if (dt * 1e3 > s_push_max_ms) s_push_max_ms = dt * 1e3;
    }
}

/* SNR in 3 kHz -> amplitude for noise sigma */
static double amp_for(double snr_db, double sigma)
{
    double pn = sigma * sigma * 3000.0 / (FS / 2.0);
    return sqrt(2.0 * pn * pow(10.0, snr_db / 10.0));
}

static double s_sp = 270;  /* 4FSK tone spacing */
static int s_npre = 16;  /* preamble bytes (0x1B: all four tones) */
static const uint8_t s_pre[] = {0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B,
                                0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B, 0x1B};

/* build a stream of npk binary packets; returns signal */
static void bin_stream(sig_t *s, int v2, int npk, double snr_db, double f1, double drift, double sigma)
{
    double a = amp_for(snr_db, sigma);
    sig_tone(s, 1000, 0, 0, FS);                       /* 1 s noise only */
    for (int k = 0; k < npk; k++) {
        uint8_t pl[32], tx[HORUS_L2_MAX_TX];
        int n = v2 ? make_v2(pl, 100 + k) : make_v1(pl, 100 + k);
        int ntx = horus_l2_encode(tx, pl, n);
        mod_4fsk(s, s_pre, s_npre, f1, s_sp, drift, a, 100);
        mod_4fsk(s, tx, ntx, f1, s_sp, drift, a, 100);
        sig_tone(s, 1000, 0, 0, FS / 2);              /* 0.5 s off between packets */
    }
    sig_tone(s, 1000, 0, 0, FS * 2);
    sig_noise(s, sigma);
}

static void rtty_stream(sig_t *s, int npk, double snr_db, int nbits, int stop, int baud, double shift,
                        double fc, double drift, double sigma)
{
    double a = amp_for(snr_db, sigma);
    sig_tone(s, 1000, 0, 0, FS);
    for (int k = 0; k < npk; k++) {
        char sen[160];
        make_sentence(sen, sizeof sen, 200 + k);
        sig_tone(s, fc + shift / 2, drift, a, FS / 2);  /* 0.5 s idle mark (carrier on) */
        mod_rtty(s, sen, nbits, stop, fc, shift, drift, a, baud);
        sig_tone(s, fc + shift / 2, drift, a, FS / 5);
    }
    sig_tone(s, 1000, 0, 0, FS * 2);
    sig_noise(s, sigma);
}

static int count_ok(horus_fmt_t fmt)
{
    int n = 0;
    for (int i = 0; i < s_np; i++) if (s_pk[i].fmt == fmt && s_pk[i].crc_ok) n++;
    return n;
}

/* ---- tests ------------------------------------------------------------- */
static void test_golay(void)
{
    static int t[2048];
    memset(t, 0, sizeof t);
    for (int x = 0; x < 23; x++) t[horus_golay23_syndrome(1 << x)] = 1 << x;
    for (int x = 0; x < 22; x++) for (int y = x + 1; y < 23; y++) {
        int d = (1 << x) | (1 << y); t[horus_golay23_syndrome(d)] = d; }
    for (int x = 0; x < 21; x++) for (int y = x + 1; y < 22; y++) for (int z = y + 1; z < 23; z++) {
        int d = (1 << x) | (1 << y) | (1 << z); t[horus_golay23_syndrome(d)] = d; }
    int bad = 0;
    for (int i = 0; i < 2048; i++) bad += t[i] != (int)horus_golay_dec_tab[i];
    CHECK(bad == 0, "golay table differs in %d entries", bad);
    /* every codeword with up to 3 errors (sampled) decodes */
    int errs = 0;
    for (int c = 0; c < 4096; c += 7) {
        int cw = (c << 11) | horus_golay23_syndrome(c << 11);
        for (int k = 0; k < 20; k++) {
            int e = 0;
            for (int j = 0; j < 3; j++) e |= 1 << (int)(urand() * 23);
            if ((horus_golay23_decode(cw ^ e) >> 11) != c) errs++;
        }
    }
    CHECK(errs == 0, "golay decode errors %d", errs);
    printf("golay: table matches upstream generator, <=3-bit errors corrected\n");
}

static void test_l2(void)
{
    static const uint8_t g1[45] = {0x24,0x24,0x6b,0x9a,0x93,0x15,0x55,0xa5,0x59,0xf7,0x13,0x14,0xbd,0xbe,0x17,0xa4,
        0x01,0xc0,0x12,0x41,0x30,0xa3,0x8e,0x6d,0x20,0xf1,0xe9,0x8f,0xcb,0xf5,0xce,0xe3,0xfb,0xe6,0xdb,0xdd,0xc2,
        0xd7,0x02,0x79,0xba,0x34,0x20,0x5c,0x48};
    static const uint8_t g2[65] = {0x24,0x24,0x7b,0xbd,0x1f,0xf1,0xb4,0xe8,0xd2,0xf4,0x8d,0x1d,0xa1,0x3e,0xb4,0xe4,
        0xc7,0x52,0x7d,0xc4,0x94,0x3d,0x24,0x07,0x21,0xa7,0xc0,0x76,0xe1,0x5c,0xd6,0x2a,0x76,0xb0,0xa2,0xd9,0x0a,
        0x42,0x50,0x46,0xd6,0xd2,0x2d,0x12,0xa4,0xc7,0xa5,0xed,0xd6,0xc0,0xa4,0x2e,0x4f,0xa9,0xb9,0x35,0x71,0x78,
        0xf7,0x44,0x73,0xf9,0x18,0xb4,0x35};
    uint8_t p1[22], p2[32], tx[HORUS_L2_MAX_TX], out[32];
    for (int i = 0; i < 22; i++) p1[i] = (uint8_t)(i * 37 + 5);
    for (int i = 0; i < 32; i++) p2[i] = (uint8_t)(i * 91 + 17);
    CHECK(horus_l2_num_tx_bytes(22) == 45 && horus_l2_num_tx_bytes(32) == 65, "tx sizes");
    int n = horus_l2_encode(tx, p1, 22);
    CHECK(n == 45 && !memcmp(tx, g1, 45), "v1 encoder differs from upstream golden vector");
    horus_l2_decode(out, tx, 22);
    CHECK(!memcmp(out, p1, 22), "v1 decode");
    n = horus_l2_encode(tx, p2, 32);
    CHECK(n == 65 && !memcmp(tx, g2, 65), "v2 encoder differs from upstream golden vector");
    /* scattered bit errors (BER 2 %) are corrected */
    int ok = 0, trials = 200;
    for (int t = 0; t < trials; t++) {
        horus_l2_encode(tx, p2, 32);
        for (int b = 16; b < 65 * 8; b++) if (urand() < 0.02) tx[b / 8] ^= (uint8_t)(0x80 >> (b % 8));
        horus_l2_decode(out, tx, 32);
        ok += !memcmp(out, p2, 32);
    }
    printf("horus_l2: encoder == upstream golden vectors (v1 45 B, v2 65 B); BER 2%%: %d/%d v2 payloads corrected\n", ok, trials);
    CHECK(ok >= trials * 9 / 10, "FEC at BER 2%%: %d/%d", ok, trials);
}

static const horus_rx_packet_t *find(horus_fmt_t fmt)
{
    for (int i = 0; i < s_np; i++) if (s_pk[i].fmt == fmt && s_pk[i].crc_ok) return &s_pk[i];
    return NULL;
}

static void test_e2e(void)
{
    const double sigma = 0.1;
    /* v1: tones 1095..1905 (centre 1500) */
    {
        sig_t s = {0};
        bin_stream(&s, 0, 3, 10.0, 1095, 0.0, sigma);
        horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
        s_np = 0;
        run(h, &s);
        const horus_rx_packet_t *p = find(HORUS_FMT_V1);
        CHECK(count_ok(HORUS_FMT_V1) == 3, "v1 clean: %d/3 decoded", count_ok(HORUS_FMT_V1));
        if (p) {
            printf("v1  id %u %s seq %u %02d:%02d:%02d %.5f %.5f %.0f m %.0f km/h sats %d %.0f C %.2f V | "
                   "SNR %.1f dB tones %.0f %.0f %.0f %.0f (centre %.0f, spacing %.0f, foff %+.0f) fec %d\n",
                   p->payload_id, p->callsign, p->seq, p->hour, p->min, p->sec, p->lat, p->lon, p->alt_m,
                   p->speed_kmh, p->sats, p->temp_c, p->batt_v, p->snr_db, p->tone_hz[0], p->tone_hz[1],
                   p->tone_hz[2], p->tone_hz[3], p->center_hz, p->spacing_hz, p->foff_hz, p->fec_corrected);
            CHECK(p->payload_id == 54 && !strcmp(p->callsign, "VK3TRO-4FSK") && p->seq == 100, "v1 id/seq");
            CHECK(p->hour == 1 && p->min == 23 && p->sec == 45, "v1 time");
            CHECK(fabs(p->lat + 37.81234) < 1e-4 && fabs(p->lon - 144.96321) < 1e-4, "v1 pos");
            CHECK(p->alt_m == 12345 && p->speed_kmh == 42 && p->sats == 9 && p->temp_c == -23, "v1 fields");
            CHECK(fabsf(p->batt_v - 3.0f) < 0.01f, "v1 batt %.3f", p->batt_v);
            CHECK(fabsf(p->center_hz - 1500) < 8 && fabsf(p->spacing_hz - 270) < 8, "v1 tones");
        }
        horus_rx_destroy(h);
        free(s.x);
    }
    /* v2: +230 Hz offset, drifting +3 Hz/s */
    {
        sig_t s = {0};
        bin_stream(&s, 1, 3, 10.0, 1095 + 230, 3.0, sigma);
        horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
        s_np = 0;
        run(h, &s);
        const horus_rx_packet_t *p = find(HORUS_FMT_V2);
        CHECK(count_ok(HORUS_FMT_V2) == 3, "v2 drift: %d/3 decoded", count_ok(HORUS_FMT_V2));
        CHECK(count_ok(HORUS_FMT_V1) == 0, "v2 stream gave v1 decodes");
        if (p) {
            printf("v2  id %u %s seq %u %02d:%02d:%02d %.4f %.4f %.0f m %.0f km/h sats %d %.0f C %.2f V | "
                   "SNR %.1f dB centre %.0f foff %+.0f\n",
                   p->payload_id, p->callsign, p->seq, p->hour, p->min, p->sec, p->lat, p->lon, p->alt_m,
                   p->speed_kmh, p->sats, p->temp_c, p->batt_v, p->snr_db, p->center_hz, p->foff_hz);
            CHECK(p->payload_id == 299 && !strcmp(p->callsign, "VK3TRO-V2") && p->seq == 100, "v2 id/seq");
            CHECK(p->hour == 22 && p->min == 59 && p->sec == 7, "v2 time");
            CHECK(fabs(p->lat + 34.9285) < 1e-4 && fabs(p->lon - 138.6007) < 1e-4, "v2 pos");
            CHECK(p->alt_m == 30123 && p->speed_kmh == 88 && p->sats == 11 && p->temp_c == -51, "v2 fields");
            CHECK(fabsf(p->batt_v - 3.333f) < 0.01f, "v2 batt");
            CHECK(p->foff_hz > 220 && p->foff_hz < 260, "v2 foff %.0f", p->foff_hz);
        }
        horus_rx_destroy(h);
        free(s.x);
    }
    /* RTTY 7N2 100 Bd 425 Hz, centre 1500, drift -2 Hz/s */
    {
        sig_t s = {0};
        rtty_stream(&s, 3, 10.0, 7, 2, 100, 425, 1500, -2.0, sigma);
        horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
        s_np = 0;
        run(h, &s);
        const horus_rx_packet_t *p = find(HORUS_FMT_RTTY);
        CHECK(count_ok(HORUS_FMT_RTTY) == 3, "rtty 7N2: %d/3 decoded", count_ok(HORUS_FMT_RTTY));
        if (p) {
            printf("rtty 7N2 100 Bd: \"%s\" -> %s seq %u %02d:%02d:%02d %.5f %.5f %.0f m | SNR %.1f dB tones %.0f/%.0f shift %.0f\n",
                   p->text, p->callsign, p->seq, p->hour, p->min, p->sec, p->lat, p->lon, p->alt_m, p->snr_db,
                   p->tone_hz[0], p->tone_hz[1], p->spacing_hz);
            CHECK(!strcmp(p->callsign, "VK3XYZ") && p->seq == 200 && p->hour == 1 && p->min == 23 && p->sec == 45,
                  "rtty fields");
            CHECK(fabs(p->lat + 37.81234) < 1e-6 && fabs(p->lon - 144.96321) < 1e-6 && p->alt_m == 12345, "rtty pos");
            CHECK(fabsf(p->spacing_hz - 425) < 25, "rtty shift %.0f", p->spacing_hz);
        }
        horus_rx_destroy(h);
        free(s.x);
    }
    /* level independence: the SSB feed has no AGC (-80 dB and +20 dB re the other tests) */
    {
        int got[2];
        const double sc[2] = {1e-4, 10.0};
        for (int k = 0; k < 2; k++) {
            sig_t s = {0};
            bin_stream(&s, 1, 3, 0.0, 1095, 1.0, sigma);
            for (size_t i = 0; i < s.n; i++) s.x[i] *= (float)sc[k];
            horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
            s_np = 0;
            run(h, &s);
            got[k] = count_ok(HORUS_FMT_V2);
            horus_rx_destroy(h);
            free(s.x);
        }
        printf("level: v2 at 0 dB SNR, audio x1e-4: %d/3, x10: %d/3\n", got[0], got[1]);
        CHECK(got[0] == 3 && got[1] == 3, "level dependence");
    }
    /* a second payload with another spacing right after a decode (learned
     * spacing must not lock it out) */
    {
        sig_t s = {0}, r = {0};
        bin_stream(&s, 0, 2, 3.0, 1095, 0.0, sigma);
        s_sp = 400;
        bin_stream(&r, 1, 3, 3.0, 800, 0.0, sigma);
        s_sp = 270;
        for (size_t i = 0; i < r.n; i++) sig_push(&s, r.x[i]);
        horus_rx_t *h = mk(HORUS_RX_BINARY, 0, 0);
        s_np = 0;
        run(h, &s);
        const horus_rx_packet_t *p = find(HORUS_FMT_V2);
        printf("spacing change 270 -> 400 Hz: v1 %d/2, v2 %d/3", count_ok(HORUS_FMT_V1), count_ok(HORUS_FMT_V2));
        if (p) printf(" (v2 spacing %.0f)", p->spacing_hz);
        printf("\n");
        CHECK(count_ok(HORUS_FMT_V1) == 2 && count_ok(HORUS_FMT_V2) == 3, "spacing change");
        horus_rx_destroy(h);
        free(s.x); free(r.x);
    }
    /* known tone spacing / shift: mask estimator */
    {
        sig_t s = {0}, r = {0};
        bin_stream(&s, 0, 3, -3.0, 1095, 1.0, sigma);
        rtty_stream(&r, 3, -1.0, 7, 2, 100, 425, 1500, 1.0, sigma);
        for (size_t i = 0; i < r.n; i++) sig_push(&s, r.x[i]);
        horus_rx_cfg_t c;
        horus_rx_default_cfg(&c);
        c.binary_spacing_hz = 270;
        c.rtty_shift_hz = 425;
        horus_rx_t *h = horus_rx_create(&c, on_pkt, NULL);
        s_np = 0;
        run(h, &s);
        const horus_rx_packet_t *p = find(HORUS_FMT_V1);
        printf("mask estimator (spacing 270 / shift 425 given): v1 at -3 dB %d/3, RTTY at -1 dB %d/3",
               count_ok(HORUS_FMT_V1), count_ok(HORUS_FMT_RTTY));
        if (p) printf(", v1 tones %.0f %.0f %.0f %.0f", p->tone_hz[0], p->tone_hz[1], p->tone_hz[2], p->tone_hz[3]);
        printf("\n");
        CHECK(count_ok(HORUS_FMT_V1) == 3 && count_ok(HORUS_FMT_RTTY) == 3, "mask estimator decodes");
        horus_rx_destroy(h);
        free(s.x); free(r.x);
    }
    /* RTTY 8N2 50 Bd 600 Hz shift; 7N1 300 Bd 1000 Hz (resampled demod) */
    {
        sig_t s = {0};
        rtty_stream(&s, 2, 10.0, 8, 2, 50, 600, 1300, 0.0, sigma);
        horus_rx_t *h = mk(HORUS_RX_RTTY, 50, 0);
        s_np = 0;
        run(h, &s);
        CHECK(count_ok(HORUS_FMT_RTTY) == 2, "rtty 8N2 50 Bd: %d/2", count_ok(HORUS_FMT_RTTY));
        printf("rtty 8N2 50 Bd 600 Hz: %d/2 decoded\n", count_ok(HORUS_FMT_RTTY));
        horus_rx_destroy(h);
        free(s.x);
    }
    {
        sig_t s = {0};
        rtty_stream(&s, 2, 14.0, 7, 1, 300, 1000, 1700, 0.0, sigma);
        horus_rx_t *h = mk(HORUS_RX_RTTY, 300, 0);
        s_np = 0;
        run(h, &s);
        CHECK(count_ok(HORUS_FMT_RTTY) == 2, "rtty 7N1 300 Bd: %d/2", count_ok(HORUS_FMT_RTTY));
        printf("rtty 7N1 300 Bd 1000 Hz (resampled demod): %d/2 decoded\n", count_ok(HORUS_FMT_RTTY));
        horus_rx_destroy(h);
        free(s.x);
    }
}

static void sweep(void)
{
    const double sigma = 0.1;
    const int npk = 20;
    printf("sensitivity, %d packets per point (SNR in 3 kHz; AUTO mode):\n  SNR  ", npk);
    for (int snr = -10; snr <= 4; snr += 1) printf("%4d", snr);
    printf("\n");
    const char *nm[3] = {"v1  ", "v2  ", "RTTY"};
    for (int kind = 0; kind < 3; kind++) {
        printf("  %s ", nm[kind]);
        double thr = NAN;
        for (int snr = -10; snr <= 4; snr += 1) {
            sig_t s = {0};
            if (kind < 2) bin_stream(&s, kind, npk, snr, 1095 + 50 * kind, 1.0, sigma);
            else rtty_stream(&s, npk, snr, 7, 2, 100, 425, 1500, 1.0, sigma);
            horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
            s_np = 0;
            run(h, &s);
            int ok = count_ok(kind == 0 ? HORUS_FMT_V1 : kind == 1 ? HORUS_FMT_V2 : HORUS_FMT_RTTY);
            printf("%4d", ok);
            fflush(stdout);
            if (isnan(thr) && ok >= npk / 2) thr = snr;
            horus_rx_destroy(h);
            free(s.x);
        }
        printf("   (50 %% at %.0f dB)\n", thr);
        if (kind == 0) CHECK(thr <= -5, "v1 threshold %.0f dB", thr);
        if (kind == 1) CHECK(thr <= -5, "v2 threshold %.0f dB", thr);
        if (kind == 2) CHECK(thr <= -2, "RTTY threshold %.0f dB", thr);
    }
}

static void test_noise(int seconds)
{
    sig_t s = {0};
    sig_tone(&s, 1000, 0, 0, FS * seconds);
    sig_noise(&s, 0.1);
    horus_rx_cfg_t c;
    horus_rx_default_cfg(&c);
    c.report_bad_crc = false;
    horus_rx_t *h = horus_rx_create(&c, on_pkt, NULL);
    s_np = 0;
    s_push_max_ms = s_push_tot_s = 0;
    run(h, &s);
    horus_rx_status_t st;
    horus_rx_get_status(h, &st);
    printf("noise only %d s (AUTO): %d packets, %u UW hits, %u CRC failures; host %.1f ms CPU per s of audio, "
           "max %.2f ms per 1024-sample push; heap %zu B\n",
           seconds, s_np, st.uw_hits, st.crc_fail, s_push_tot_s * 1e3 / seconds, s_push_max_ms, st.mem_bytes);
    CHECK(s_np == 0, "false decodes in noise: %d", s_np);
    horus_rx_destroy(h);
    free(s.x);
}

static void test_mem(void)
{
    horus_rx_cfg_t c;
    horus_rx_default_cfg(&c);
    size_t a = horus_rx_mem_bytes(&c);
    c.mode = HORUS_RX_BINARY;
    size_t b = horus_rx_mem_bytes(&c);
    c.mode = HORUS_RX_RTTY;
    size_t r = horus_rx_mem_bytes(&c);
    c.rtty_baud = 50;
    size_t r50 = horus_rx_mem_bytes(&c);
    printf("memory: AUTO %zu B, BINARY %zu B, RTTY %zu B (RTTY 50 Bd %zu B)\n", a, b, r, r50);
    CHECK(a < 96 * 1024, "memory over budget");
    c.sample_rate = 44100;
    CHECK(horus_rx_create(&c, NULL, NULL) == NULL, "bad cfg accepted");
}

/* float32 16 kHz test audio for host/horus_m7 (v2 packet then an RTTY sentence, 6 dB) */
static int dump(const char *fn)
{
    sig_t s = {0};
    bin_stream(&s, 1, 2, 6.0, 1200, 1.0, 0.1);
    sig_t r = {0};
    rtty_stream(&r, 1, 6.0, 7, 2, 100, 425, 1500, 0.0, 0.1);
    for (size_t i = 0; i < r.n; i++) sig_push(&s, r.x[i]);
    FILE *f = fopen(fn, "wb");
    if (!f) return 1;
    fwrite(s.x, sizeof(float), s.n, f);
    fclose(f);
    printf("%s: %.1f s\n", fn, (double)s.n / FS);
    free(s.x); free(r.x);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 2 && !strcmp(argv[1], "dump")) return dump(argv[2]);
    int quick = argc > 1 && !strcmp(argv[1], "quick");
    test_golay();
    test_l2();
    test_mem();
    test_e2e();
    test_noise(quick ? 60 : 600);
    if (!quick) sweep();
    /* short preamble: tone acquisition from (almost) the packet alone */
    if (!quick) {
        for (int npre = 0; npre <= 4; npre += 4) {
            s_npre = npre;
            int tot[2] = {0, 0};
            for (int v2 = 0; v2 < 2; v2++) {
                sig_t s = {0};
                bin_stream(&s, v2, 20, 0.0, 1095, 1.0, 0.1);
                horus_rx_t *h = mk(HORUS_RX_AUTO, 0, 0);
                s_np = 0;
                run(h, &s);
                tot[v2] = count_ok(v2 ? HORUS_FMT_V2 : HORUS_FMT_V1);
                horus_rx_destroy(h);
                free(s.x);
            }
            printf("preamble %d bytes, 0 dB, 0.5 s gaps: v1 %d/20, v2 %d/20\n", npre, tot[0], tot[1]);
            CHECK(tot[0] >= 18 && tot[1] >= 18, "short preamble %d: %d %d", npre, tot[0], tot[1]);
        }
        s_npre = 16;
    }
    printf(g_fail ? "test_horus: %d FAILED\n" : "test_horus: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}

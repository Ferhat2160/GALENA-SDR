/* test_wspr.c — WSPR-2 receiver end to end on the host.
 *  1. packing / convolutional code / interleaver vs golden vectors produced by
 *     wsprsim from WSJT-X (lib/wsprd, commit b4f9a431), unpack round trips,
 *     type-3 hash resolution;
 *  2. full 2-minute slots of 16 kHz USB audio (WSPR 4-FSK + AWGN, SNR in
 *     2500 Hz as WSJT-X), pushed in uneven blocks with UTC ms timestamps
 *     through wspr_rx (mix, decimate to 375 Hz, int8 capture, wsprd decoder):
 *     3 signals with DT/drift, type 2 then type 3, late join, sensitivity
 *     sweep, busy band, pure noise (no false decodes). Prints decode times.
 * Developer knobs (environment): WSPR_VERBOSE=1 (per-slot detail in the sweep),
 * WSPR_NREP=n (sweep slots per SNR), WSPR_MAXCYC / WSPR_BUDGET (Fano limits),
 * WSPR_SWEEP_ONLY / WSPR_BUSY_ONLY, WSPR_DUMP_DIR=dir (write each captured slot
 * as a wspr_iq_t image, input for host/wspr_m7/count.py). */
#include "wspr_rx.h"
#include "wspr_msg.h"
#include "wspr_dec.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS        16000
#define PRE_S     1                      /* audio pushed before the slot */
#define SLOT_N    ((120 + PRE_S) * FS)
#define T_BASE_MS 1767225600000LL        /* 2026-01-01 00:00:00 UTC (even minute) */

static int s_fail;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); s_fail++; } } while (0)

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ---- 1. message layer ------------------------------------------------------ */
static const struct { const char *msg; uint8_t data[7]; const char *sym; } k_golden[] = {
    { "K1ABC FN42 37", { 0xF7,0x0C,0x23,0x8B,0x0D,0x19,0x40, }, "330020001020131222100323133220200032012322002232110233210221321222033030301210212032132003323032203020201023021112330231212221332000010320132222202332323320031222" },
    { "G4XYZ IO91 23", { 0xF6,0x5E,0x96,0xC7,0xFA,0xB5,0xC0, }, "312000021000113222320123133202220010032102222210110213010003303222033030303210232032312221321010223002003203223312132211232201132020012120112220222330321320231020" },
    { "PJ4/K1ABC 37", { 0xF7,0x0C,0x23,0x81,0x0E,0x99,0xC0, }, "310220001022131020100123131220220230030322022010130031010003323222013010301210032032112203323030223022021023001310310031230021332000010120112222222132323102011022" },
    { "K1ABC/P 30", { 0xF7,0x0C,0x23,0x8D,0x4F,0x38,0x00, }, "310222001022111020120323113022000032012120022030130033030001303022033232321010012230110003123030223220021221001112310213230023312000010320132000202332103322013020" },
    { "<PJ4/K1ABC> FK52UD 37", { 0x88,0x24,0x7C,0x69,0xA2,0xE6,0x80, }, "332022223002133202300303131220222012032300200010310013210203103000211010103230210010130021123032201202221203021310130211012201112222032122310020000310101100011202" },
    { "VK3TR QF22 0", { 0xD5,0x4F,0x7C,0x91,0x85,0x10,0x00, }, "330200221200111020102123313002200010232322022010330031012003323020211212123030012212330223103030021022223223223112312211212201112002230120330020020312323102233000" },
};

static void test_messages(void)
{
    wspr_hash_clear();
    for (size_t g = 0; g < sizeof k_golden / sizeof k_golden[0]; ++g) {
        uint8_t d[11], sym[WSPR_NSYM];
        int t = wspr_pack(k_golden[g].msg, d);
        CHECK(t > 0, "pack '%s'", k_golden[g].msg);
        CHECK(!memcmp(d, k_golden[g].data, 7), "pack data '%s'", k_golden[g].msg);
        wspr_data_to_symbols(d, sym);
        int bad = 0;
        for (int i = 0; i < WSPR_NSYM; ++i) bad += sym[i] != k_golden[g].sym[i] - '0';
        CHECK(bad == 0, "channel symbols '%s': %d differ", k_golden[g].msg, bad);
        /* deinterleave(interleave(x)) == x */
        uint8_t a[WSPR_NSYM], b[WSPR_NSYM];
        for (int i = 0; i < WSPR_NSYM; ++i) a[i] = b[i] = (uint8_t)(i * 7 + g);
        wspr_interleave(a); wspr_deinterleave(a);
        CHECK(!memcmp(a, b, WSPR_NSYM), "interleaver round trip");
    }
    /* unpack round trips; the type 3 before its type 2 shows <...> */
    static const struct { const char *in, *out; int type; } rt[] = {
        { "<PJ4/K1ABC> FK52UD 37", "<...> FK52UD 37", 3 },
        { "K1ABC FN42 37", "K1ABC FN42 37", 1 },
        { "VK3TR QF22 0", "VK3TR QF22  0", 1 },
        { "G4XYZ IO91 23", "G4XYZ IO91 23", 1 },
        { "PJ4/K1ABC 37", "PJ4/K1ABC 37", 2 },
        { "<PJ4/K1ABC> FK52UD 37", "<PJ4/K1ABC> FK52UD 37", 3 },
        { "K1ABC/P 30", "K1ABC/P 30", 2 },
        { "K1ABC/12 33", "K1ABC/12 33", 2 },
        { "G/W1AW 10", "G/W1AW 10", 2 },
        { "<K1ABC> FN42 37", "<K1ABC> FN42 37", 3 },
        { "<K1ABC> FN42AB 7", "<K1ABC> FN42AB  7", 3 },
        { "2E0ABC IO90 27", "2E0ABC IO90 27", 1 },
    };
    for (size_t i = 0; i < sizeof rt / sizeof rt[0]; ++i) {
        uint8_t d[11];
        char text[WSPR_MSG_LEN], call[16];
        int t = wspr_pack(rt[i].in, d);
        int u = t ? wspr_unpack(d, text, call) : 0;
        CHECK(t == rt[i].type && u == rt[i].type && !strcmp(text, rt[i].out),
              "round trip '%s' -> type %d/%d '%s' (want '%s')", rt[i].in, t, u, u ? text : "", rt[i].out);
    }
    static const char *bad[] = { "K1ABC FN42", "KABC FN42 37", "K1ABC ZZ42 37", "K1ABC/P/Q 37", "<K1ABC> 37", "" };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        uint8_t d[11];
        CHECK(wspr_pack(bad[i], d) == 0, "pack should reject '%s'", bad[i]);
    }
    CHECK(wspr_nhash("K1ABC", 5) == wspr_nhash("K1ABC", 5) && wspr_nhash("K1ABC", 5) < 32768, "nhash");
    printf("messages: golden vectors, round trips, hash ok\n");
}

/* ---- 2. slot simulation ---------------------------------------------------- */
typedef struct { const char *msg; float f_hz, snr_db, dt_s, drift_hz; } sig_t;

static float s_audio[SLOT_N];
static uint64_t s_rng;

static double urand(void)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return ((s_rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static void gen_slot(const sig_t *sig, int nsig, uint64_t seed)
{
    s_rng = seed * 0x9E3779B97F4A7C15ULL + 1;
    for (int i = 0; i < SLOT_N; i += 2) {            /* AWGN, sigma = 1 */
        double r = sqrt(-2.0 * log(urand())), a = 2 * M_PI * urand();
        s_audio[i] = (float)(r * cos(a));
        if (i + 1 < SLOT_N) s_audio[i + 1] = (float)(r * sin(a));
    }
    const double ts = 8192.0 / 12000.0, tdf = 12000.0 / 8192.0;
    for (int s = 0; s < nsig; ++s) {
        uint8_t sym[WSPR_NSYM];
        if (!wspr_encode(sig[s].msg, sym)) { printf("cannot encode %s\n", sig[s].msg); exit(1); }
        /* SNR in 2500 Hz: noise power there = sigma^2 * 2500 / (fs/2) */
        double amp = sqrt(2.0 * 2500.0 / (FS / 2.0) * pow(10.0, sig[s].snr_db / 10.0));
        double t_start = PRE_S + 1.0 + sig[s].dt_s, phase = urand() * 2 * M_PI;
        int i0 = (int)ceil(t_start * FS), i1 = (int)(t_start * FS + WSPR_NSYM * ts * FS);
        if (i0 < 0) i0 = 0;
        if (i1 > SLOT_N) i1 = SLOT_N;
        for (int i = i0; i < i1; ++i) {
            double tr = i / (double)FS - t_start;
            int k = (int)(tr / ts);
            if (k >= WSPR_NSYM) break;
            double f = sig[s].f_hz + sig[s].drift_hz / 2.0 * (tr / ts - 81.0) / 81.0 + (sym[k] - 1.5) * tdf;
            phase += 2 * M_PI * f / FS;
            s_audio[i] += (float)(amp * cos(phase));
        }
    }
}

typedef struct { wspr_decode_t d[WSPR_MAX_RESULTS]; int n; } results_t;
static void collect(const wspr_decode_t *d, void *u)
{
    results_t *r = u;
    if (r->n < WSPR_MAX_RESULTS) r->d[r->n++] = *d;
}

static double s_dec_time, s_dec_max;
static int s_slots;

/* push one slot (from start_s into the audio) in uneven blocks, then decode */
static int run_slot(int64_t slot_ms, double start_s, results_t *res, int verbose)
{
    static const int blocks[] = { 160, 320, 96, 1000, 37, 512, 160 };
    int i = (int)(start_s * FS), b = 0, pend = 0;
    res->n = 0;
    while (i < SLOT_N) {
        int n = blocks[b++ % 7];
        if (n > SLOT_N - i) n = SLOT_N - i;
        int64_t t0 = slot_ms - PRE_S * 1000 + (int64_t)i * 1000 / FS;
        if (wspr_rx_push(&s_audio[i], (size_t)n, t0)) pend++;
        i += n;
    }
    if (!wspr_rx_decode_pending()) return -1;
    if (getenv("WSPR_DUMP_DIR")) {         /* captured slot for tools (e.g. the M7 instruction count) */
        char path[256];
        snprintf(path, sizeof path, "%s/slot%02d.iq", getenv("WSPR_DUMP_DIR"), s_slots);
        FILE *f = fopen(path, "wb");
        if (f) { fwrite(wspr_rx_iq(), sizeof(wspr_iq_t), 1, f); fclose(f); }
    }
    double t0 = now_s();
    int nd = wspr_rx_decode(collect, res, -99.0f);
    double dt = now_s() - t0;
    s_dec_time += dt; s_slots++;
    if (dt > s_dec_max) s_dec_max = dt;
    if (verbose) {
        const wspr_dec_stats_t *st = wspr_dec_last_stats();
        printf("  slot decode %.3f s: cand %d/%d/%d fine %d/%d/%d fano %u calls %.1f Mcycles%s\n", dt,
               st->cand[0], st->cand[1], st->cand[2], st->fine[0], st->fine[1], st->fine[2],
               st->fano_calls, st->fano_cycles / 1e6, st->budget_hit ? " (budget hit)" : "");
        for (int k = 0; k < res->n; ++k)
            printf("    %+5.0f dB %+5.1f s %7.1f Hz drift %+4.1f  %s\n", res->d[k].snr_db, res->d[k].dt_s,
                   res->d[k].freq_hz, res->d[k].drift_hz, res->d[k].text);
    }
    return nd;
}

/* canonical decoder text of a message ("VK3TR QF22 0" -> "VK3TR QF22  0") */
static const char *canon(const char *msg)
{
    static char text[WSPR_MSG_LEN];
    char call[16];
    uint8_t d[11];
    if (!wspr_pack(msg, d) || !wspr_unpack(d, text, call)) return msg;
    return text;
}

static const wspr_decode_t *find(const results_t *r, const char *msg)
{
    const char *text = canon(msg);
    for (int i = 0; i < r->n; ++i) if (!strcmp(r->d[i].text, text)) return &r->d[i];
    return NULL;
}

static int64_t s_slot = T_BASE_MS;
static int64_t next_slot(void) { s_slot += 120000; return s_slot; }

static void check_sig(const results_t *r, const sig_t *s, const char *expect)
{
    const wspr_decode_t *d = find(r, expect ? expect : s->msg);
    CHECK(d, "'%s' at %.0f Hz %.0f dB not decoded", s->msg, s->f_hz, s->snr_db);
    if (!d) return;
    CHECK(fabsf(d->freq_hz - s->f_hz) < 0.5f, "'%s' freq %.2f want %.2f", s->msg, d->freq_hz, s->f_hz);
    CHECK(fabsf(d->dt_s - s->dt_s) < 0.15f, "'%s' dt %.2f want %.2f", s->msg, d->dt_s, s->dt_s);
    CHECK(fabsf(d->drift_hz - s->drift_hz) < 1.01f, "'%s' drift %.1f want %.1f", s->msg, d->drift_hz, s->drift_hz);
    CHECK(fabsf(d->snr_db - s->snr_db) < 3.5f, "'%s' snr %.1f want %.1f", s->msg, d->snr_db, s->snr_db);
}

static void test_three(void)
{
    static const sig_t sig[] = {
        { "K1ABC FN42 37", 1460.0f, -18.0f, 0.0f, 0.0f },
        { "G4XYZ IO91 23", 1525.0f, -23.0f, 1.0f, 2.0f },
        { "VK3TR QF22 0",  1575.0f, -26.0f, -0.5f, -1.0f },
    };
    printf("three signals (-18/-23/-26 dB, DT 0/+1/-0.5 s, drift 0/+2/-1 Hz):\n");
    gen_slot(sig, 3, 1);
    results_t r;
    int64_t slot = next_slot();
    int n = run_slot(slot, 0, &r, 1);
    CHECK(n == 3, "three signals: %d decodes", n);
    for (int i = 0; i < 3; ++i) check_sig(&r, &sig[i], NULL);
    for (int i = 0; i < r.n; ++i) CHECK(r.d[i].slot_start_ms == slot, "slot time");
}

static void test_type23(void)
{
    printf("type 2 then type 3 (hash from the previous slot):\n");
    static const sig_t a = { "PJ4/K1ABC 37", 1480.0f, -22.0f, 0.3f, 0.0f };
    static const sig_t b = { "<PJ4/K1ABC> FK52UD 37", 1520.0f, -22.0f, -0.2f, 0.0f };
    results_t r;
    gen_slot(&a, 1, 2);
    run_slot(next_slot(), 0, &r, 1);
    check_sig(&r, &a, NULL);
    gen_slot(&b, 1, 3);
    run_slot(next_slot(), 0, &r, 1);
    check_sig(&r, &b, NULL);
}

static void test_late_join(void)
{
    printf("late join (audio starts 6 s into the slot):\n");
    static const sig_t s = { "K1ABC FN42 37", 1430.0f, -20.0f, 0.0f, 0.0f };
    results_t r;
    gen_slot(&s, 1, 4);
    int n = run_slot(next_slot(), PRE_S + 6.0, &r, 1);
    CHECK(n >= 1, "late join: no decode");
    if (n >= 1) check_sig(&r, &s, NULL);
}

/* a busy band: 12 signals, some below the threshold (they cost Fano time) */
static void test_busy(void)
{
    static const sig_t sig[] = {
        { "K1ABC FN42 37", 1408.0f, -12.0f,  0.2f,  0.0f },
        { "G4XYZ IO91 23", 1423.0f, -31.0f, -0.4f,  1.0f },
        { "VK3TR QF22 0",  1437.0f, -20.0f,  0.9f, -1.0f },
        { "W1AW FN31 30",  1452.0f, -33.0f,  0.0f,  0.0f },
        { "JA1XYZ PM95 33",1468.0f, -24.0f, -0.8f,  0.5f },
        { "DL1ABC JO62 27",1482.0f, -30.0f,  0.4f,  0.0f },
        { "ZL2AB RF70 37", 1497.0f, -8.0f,   0.0f,  0.0f },
        { "N0CAL EM10 20" ,1511.0f, -32.0f,  1.2f, -2.0f },
        { "F5ABC JN18 10", 1532.0f, -26.0f, -0.2f,  0.0f },
        { "PA0XYZ JO22 13",1548.0f, -34.0f,  0.6f,  0.0f },
        { "VE3ABC FN03 40",1566.0f, -22.0f,  0.0f,  1.5f },
        { "KH6XX BL11 30", 1590.0f, -29.0f, -1.0f,  0.0f },
    };
    const int ns = sizeof sig / sizeof sig[0];
    printf("busy band, %d signals -8..-34 dB:\n", ns);
    gen_slot(sig, ns, 7);
    results_t r;
    run_slot(next_slot(), 0, &r, 1);
    for (int i = 0; i < ns; ++i)
        if (sig[i].snr_db >= -26.0f) check_sig(&r, &sig[i], NULL);
    for (int i = 0; i < r.n; ++i) {
        int good = 0;
        for (int k = 0; k < ns; ++k) good |= !strcmp(r.d[i].text, canon(sig[k].msg));
        CHECK(good, "false decode '%s' in busy band", r.d[i].text);
    }
}

static void test_noise(int nslots)
{
    printf("pure noise, %d slots:\n", nslots);
    int false_dec = 0;
    for (int k = 0; k < nslots; ++k) {
        gen_slot(NULL, 0, 100 + (uint64_t)k);
        results_t r;
        int n = run_slot(next_slot(), 0, &r, k == 0);
        CHECK(n >= 0, "noise slot not captured");
        false_dec += n > 0 ? n : 0;
        for (int i = 0; i < r.n; ++i) printf("    FALSE: %s %.0f dB\n", r.d[i].text, r.d[i].snr_db);
    }
    CHECK(false_dec == 0, "%d false decodes on noise", false_dec);
}

static void test_sweep(void)
{
    static const char *msgs[] = { "K1ABC FN42 37", "G4XYZ IO91 23", "VK3TR QF22 0" };
    static const float freqs[] = { 1440.0f, 1500.0f, 1560.0f };
    static const float snrs[] = { -24, -25, -26, -27, -28, -29, -30 };
    const int nrep = getenv("WSPR_NREP") ? atoi(getenv("WSPR_NREP")) : 2;
    printf("sensitivity sweep (%d slots x 3 signals per SNR, random DT/drift):\n", nrep);
    int ok26 = 0, n26 = 0, ok28 = 0, n28 = 0;
    for (size_t s = 0; s < sizeof snrs / sizeof snrs[0]; ++s) {
        int ok = 0, tot = 0;
        for (int rep = 0; rep < nrep; ++rep) {
            sig_t sig[3];
            s_rng = (1000 + s * 10 + (uint64_t)rep) * 0x9E3779B97F4A7C15ULL + 7;
            for (int k = 0; k < 3; ++k) {
                sig[k].msg = msgs[k];
                sig[k].f_hz = freqs[k] + (float)(urand() * 20 - 10);
                sig[k].snr_db = snrs[s];
                sig[k].dt_s = (float)(urand() * 2 - 1);
                sig[k].drift_hz = (float)(urand() * 4 - 2);
            }
            gen_slot(sig, 3, 1000 + s * 10 + (uint64_t)rep);
            results_t r;
            run_slot(next_slot(), 0, &r, getenv("WSPR_VERBOSE") != NULL);
            for (int k = 0; k < 3; ++k) {
                const wspr_decode_t *d = find(&r, msgs[k]);
                tot++;
                if (d && fabsf(d->freq_hz - sig[k].f_hz) < 1.0f) ok++;
            }
            for (int i = 0; i < r.n; ++i) {
                int good = 0;
                for (int k = 0; k < 3; ++k) good |= !strcmp(r.d[i].text, canon(msgs[k]));
                CHECK(good, "false decode '%s' in sweep", r.d[i].text);
            }
        }
        printf("  %+5.0f dB: %d/%d\n", snrs[s], ok, tot);
        if (snrs[s] >= -26) { ok26 += ok; n26 += tot; }
        if (snrs[s] == -28) { ok28 += ok; n28 += tot; }
    }
    CHECK(ok26 * 10 >= n26 * 9, "sensitivity: only %d/%d decoded at >= -26 dB", ok26, n26);
    CHECK(ok28 * 2 >= n28, "sensitivity: only %d/%d decoded at -28 dB", ok28, n28);
}

int main(void)
{
    test_messages();
    CHECK(!wspr_rx_start(44100, 1500.0f) && !wspr_rx_start(FS, 7900.0f), "start accepts bad parameters");
    if (!wspr_rx_start(FS, 1500.0f)) { printf("FAIL: start\n"); return 1; }
    if (getenv("WSPR_MAXCYC")) wspr_rx_cfg()->maxcycles = (unsigned)atoi(getenv("WSPR_MAXCYC"));
    if (getenv("WSPR_BUDGET")) wspr_rx_cfg()->fano_budget = (unsigned)atoi(getenv("WSPR_BUDGET"));
    if (getenv("WSPR_SWEEP_ONLY")) { test_sweep(); printf("decode time: mean %.3f s, max %.3f s over %d slots (host)\n", s_dec_time / s_slots, s_dec_max, s_slots); return 0; }
    test_three();
    test_type23();
    test_late_join();
    test_busy();
    if (getenv("WSPR_BUSY_ONLY")) return 0;
    test_noise(4);
    test_sweep();
    printf("decode time: mean %.3f s, max %.3f s over %d slots (host)\n", s_dec_time / s_slots, s_dec_max, s_slots);
    if (s_fail) { printf("test_wspr: %d FAILED\n", s_fail); return 1; }
    printf("test_wspr: all passed\n");
    return 0;
}

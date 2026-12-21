/* test_ftx_sens.c — decoder-level FT8/FT4 tests for decoders/ftx_rx at the
 * audio interface (16 kHz real audio, WSJT-X GFSK waveforms, white noise).
 * Faster than test_ftx_chain (no 160 kHz front end), so it can run many trials:
 *
 *   - sensitivity sweep, baseline (host/ftx_rx_v0.c: the receiver before
 *     subtraction / AP / fine demodulation) vs. the current decoder, same noise;
 *   - close pair: a strong signal and one 15 dB weaker 5-10 Hz away (FT4:
 *     scaled by the tone spacing);
 *   - crowded band: 20 overlapping signals;
 *   - false decodes: noise-only slots with AP (CQ, MYCALL, DXCALL) enabled;
 *   - decode time per slot.
 *
 * usage: test_ftx_sens [q|full] [mem,sens,pair,crowd,noise]
 *          q: quick run with pass/fail checks (make test); full: more trials
 *        test_ftx_sens dump FILE ft8|ft4 [crowd|noise]
 *          write one slot of audio (float32, 16 kHz) for host/m7bench
 * FTX_OPTS=passes=2,ap=0,fine=20,... overrides the new decoder's options.
 */
#include "ftx_rx.h"

#include <ft8/message.h>
#include <ft8/encode.h>
#include <ft8/constants.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS 16000
#define NOISE_SIGMA 0.05

typedef struct { char text[40]; float f, snr, dt; } sig_t;

/* ---- PRNG (deterministic, fast) ------------------------------------------ */
static uint64_t g_rng = 1;
static void rng_seed(uint64_t s) { g_rng = s * 0x9E3779B97F4A7C15ull + 1; }
static uint32_t rng_u32(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (uint32_t)(g_rng >> 11); }
static double urand(double a, double b) { return a + (b - a) * ((rng_u32() & 0xFFFFFF) + 0.5) / 16777216.0; }
static double gauss(void)
{
    double u1 = ((rng_u32() & 0xFFFFFF) + 0.5) / 16777216.0, u2 = ((rng_u32() & 0xFFFFFF) + 0.5) / 16777216.0;
    return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2);
}

static bool dummy_lookup(ftx_callsign_hash_type_t t, uint32_t h, char *c) { (void)t; (void)h; c[0] = 0; return false; }
static void dummy_save(const char *c, uint32_t h) { (void)c; (void)h; }
static ftx_callsign_hash_interface_t hif = { dummy_lookup, dummy_save };

/* WSJT-X gen_ft8wave / gen_ft4wave: GFSK, h = 1, ramped ends */
static void add_signal(float *x, long n, long start, const uint8_t *tones, int nsym, double f0,
                       double symp, double bt, double amp, bool ft4)
{
    int nsps = (int)lround(FS * symp);
    long nw = (long)nsym * nsps;
    double *pulse = malloc(sizeof(double) * 3 * nsps), *dphi = calloc(nw + 2 * nsps, sizeof(double));
    const double c = M_PI * sqrt(2.0 / log(2.0));
    for (int i = 0; i < 3 * nsps; ++i) {
        double t = i / (double)nsps - 1.5;
        pulse[i] = 0.5 * (erf(c * bt * (t + 0.5)) - erf(c * bt * (t - 0.5)));
    }
    const double dpk = 2 * M_PI / nsps;
    for (int i = 0; i < nsym; ++i) for (int j = 0; j < 3 * nsps; ++j) dphi[j + i * nsps] += dpk * pulse[j] * tones[i];
    for (int j = 0; j < 2 * nsps; ++j) { dphi[j] += dpk * tones[0] * pulse[j + nsps]; dphi[j + nsym * nsps] += dpk * tones[nsym - 1] * pulse[j]; }
    double phi = urand(0, 2 * M_PI), w0 = 2 * M_PI * f0 / FS;
    int ramp = ft4 ? nsps : nsps / 8;
    for (long k = 0; k < nw; ++k) {
        double a = amp;
        if (k < ramp) a *= (1 - cos(M_PI * k / ramp)) / 2;
        if (k >= nw - ramp) a *= (1 + cos(M_PI * (k - nw + ramp) / ramp)) / 2;
        long idx = start + k;
        if (idx >= 0 && idx < n) x[idx] += (float)(a * cos(phi));
        phi = fmod(phi + w0 + dphi[k + nsps], 2 * M_PI);
    }
    free(pulse); free(dphi);
}

/* baseline: the receiver before this work (host/ftx_rx_v0.c) */
bool ftx0_start(ftx_rx_proto_t proto, int sample_rate, float f_min, float f_max);
void ftx0_stop(void);
bool ftx0_push(const float *x, size_t n, int64_t t0_ms);
bool ftx0_decode_pending(void);
int  ftx0_decode(ftx_rx_cb cb, void *user, float min_snr_db);
static bool g_base;     /* run the baseline instead of ftx_rx */

typedef struct { int n; ftx_decode_t d[128]; } results_t;
static void on_decode(const ftx_decode_t *d, void *u) { results_t *r = u; if (r->n < 128) r->d[r->n++] = *d; }

static double g_dec_time, g_dec_max; static int g_dec_runs;
static double g_prof[5]; static int g_cands, g_fine, g_pass_dec[3];

/* audio for one slot (+0.3 s lead), *n samples */
static float *make_audio(ftx_rx_proto_t proto, const sig_t *sigs, int nsig, long *n_out)
{
    const bool ft4 = proto == FTX_RX_FT4;
    const double slot = ft4 ? 7.5 : 15.0, symp = ft4 ? FT4_SYMBOL_PERIOD : FT8_SYMBOL_PERIOD;
    const double lead = 0.3;
    const long n = (long)((lead + slot) * FS);
    float *x = malloc(sizeof(float) * n);
    for (long k = 0; k < n; ++k) x[k] = (float)(NOISE_SIGMA * gauss());
    const double pn2500 = NOISE_SIGMA * NOISE_SIGMA * 2500.0 / (FS / 2);
    for (int s = 0; s < nsig; ++s) {
        ftx_message_t msg;
        if (ftx_message_encode(&msg, &hif, sigs[s].text) != FTX_MESSAGE_RC_OK) { printf("encode failed: %s\n", sigs[s].text); exit(2); }
        uint8_t tones[FT4_NN];
        int nsym = ft4 ? FT4_NN : FT8_NN;
        if (ft4) ft4_encode(msg.payload, tones); else ft8_encode(msg.payload, tones);
        double amp = sqrt(2 * pn2500 * pow(10, sigs[s].snr / 10));
        long start = (long)((lead + 0.5 + sigs[s].dt) * FS);
        add_signal(x, n, start, tones, nsym, sigs[s].f, symp, ft4 ? 1.0 : 2.0, amp, ft4);
    }
    *n_out = n;
    return x;
}

/* one slot: returns decodes in *res */
static void run_slot(ftx_rx_proto_t proto, const sig_t *sigs, int nsig, results_t *res)
{
    const double slot = proto == FTX_RX_FT4 ? 7.5 : 15.0, lead = 0.3;
    long n;
    float *x = make_audio(proto, sigs, nsig, &n);
    if (!(g_base ? ftx0_start : ftx_rx_start)(proto, FS, 200.0f, 3000.0f)) { printf("ftx_rx_start failed\n"); exit(2); }
    const int64_t slot0 = (int64_t)(slot * 1000) * 100000;
    res->n = 0;
    for (long k = 0; k + 1024 <= n; k += 1024) {
        (g_base ? ftx0_push : ftx_rx_push)(x + k, 1024, slot0 - (int64_t)(lead * 1000) + k * 1000 / FS);
        if ((g_base ? ftx0_decode_pending : ftx_rx_decode_pending)()) {
            clock_t c0 = clock();
            if (g_base) {
                ftx0_decode(on_decode, res, -40.0f);
                for (int i = 0; i < res->n; ++i) { res->d[i].pass = 1; res->d[i].ap = 0; res->d[i].hard_errors = 0; }
            } else ftx_rx_decode(on_decode, res, -40.0f);
            double t = (double)(clock() - c0) / CLOCKS_PER_SEC;
            g_dec_time += t; g_dec_runs++; if (t > g_dec_max) g_dec_max = t;
            ftx_rx_stats_t st; ftx_rx_last_stats(&st);
            if (g_base) memset(&st, 0, sizeof st);
            for (int i = 0; i < 5; ++i) g_prof[i] += st.prof_ms[i];
            g_cands += st.candidates[0] + st.candidates[1] + st.candidates[2];
            g_fine += st.fine[0] + st.fine[1] + st.fine[2];
            for (int i = 0; i < 3; ++i) g_pass_dec[i] += st.decodes[i];
            break;
        }
    }
    (g_base ? ftx0_stop : ftx_rx_stop)();
    free(x);
}

static const ftx_decode_t *find(const results_t *r, const char *text)
{
    for (int i = 0; i < r->n; ++i) if (!strcmp(r->d[i].text, text)) return &r->d[i];
    return NULL;
}
static int count_unexpected(const results_t *r, const sig_t *sigs, int nsig, bool print)
{
    int bad = 0;
    for (int i = 0; i < r->n; ++i) {
        bool known = false;
        for (int s = 0; s < nsig; ++s) if (!strcmp(r->d[i].text, sigs[s].text)) known = true;
        if (!known) { ++bad; if (print) printf("    FALSE DECODE: '%s' %.0f Hz %+.1f dB pass %d ap %d hard %d\n", r->d[i].text,
                                              r->d[i].freq_hz, r->d[i].snr_db, r->d[i].pass, r->d[i].ap, r->d[i].hard_errors); }
    }
    return bad;
}

/* ---- configurations -------------------------------------------------------- */
static void set_baseline(void) { g_base = true; }
/* FTX_OPTS="key=val,..." overrides defaults (experiments) */
static void set_new(void)
{
    g_base = false;
    ftx_rx_opts_t o; ftx_rx_default_opts(&o);
    const char *e = getenv("FTX_OPTS");
    while (e && *e) {
        char k[32]; int v;
        if (sscanf(e, "%31[^=]=%d", k, &v) == 2) {
            if (!strcmp(k, "passes")) o.max_passes = v;
            else if (!strcmp(k, "ap")) o.ap = v;
            else if (!strcmp(k, "cand")) o.max_candidates = v;
            else if (!strcmp(k, "sync")) o.min_sync_score = v;
            else if (!strcmp(k, "iter")) o.ldpc_iterations = v;
            else if (!strcmp(k, "metric")) o.llr_metric = v;
            else if (!strcmp(k, "aphard")) o.ap_max_hard_errors = v;
            else if (!strcmp(k, "fine")) o.fine_candidates = v;
            else if (!strcmp(k, "sets")) o.fine_sets = v;
            else if (!strcmp(k, "apset")) o.ap_llr_set = v;
        }
        e = strchr(e, ',');
        if (e) ++e;
    }
    ftx_rx_set_opts(&o);
}

static void random_call(char *c)
{
    static const char *pfx[] = { "K", "W", "N", "G", "F", "DL", "JA", "VK", "ZL", "PY", "EA", "I", "OH", "SM", "UA", "VE" };
    const char *p = pfx[rng_u32() % 16];
    int d = rng_u32() % 10;
    char s[4]; int ns = 1 + rng_u32() % 3;
    for (int i = 0; i < ns; ++i) s[i] = (char)('A' + rng_u32() % 26);
    s[ns] = 0;
    if (strlen(p) == 1 && rng_u32() % 2) sprintf(c, "%s%c%d%s", p, 'A' + rng_u32() % 26, d, s);
    else sprintf(c, "%s%d%s", p, d, s);
}
static void random_msg(char *t)
{
    char a[12], b[12];
    random_call(a); random_call(b);
    int k = rng_u32() % 4;
    char grid[5] = { (char)('A' + rng_u32() % 18), (char)('A' + rng_u32() % 18), (char)('0' + rng_u32() % 10), (char)('0' + rng_u32() % 10), 0 };
    if (k == 0) sprintf(t, "CQ %s %s", a, grid);
    else if (k == 1) sprintf(t, "%s %s %s", a, b, grid);
    else if (k == 2) sprintf(t, "%s %s %+03d", a, b, -(int)(rng_u32() % 24));
    else sprintf(t, "%s %s RR73", a, b);
}

/* ---- tests ------------------------------------------------------------------ */
static int g_fails;

/* decode probability vs SNR for one message, baseline vs new */
static void sweep(ftx_rx_proto_t proto, const char *text, const char *mycall, int snr_hi, int snr_lo, int trials, int expect_gain_snr)
{
    const bool ft4 = proto == FTX_RX_FT4;
    printf("\n%s sensitivity, '%s'%s%s, %d trials/SNR (random freq, DT, noise)\n", ft4 ? "FT4" : "FT8", text,
           mycall ? ", MYCALL " : "", mycall ? mycall : "", trials);
    printf("  SNR dB  baseline   new    (new: pass2+ / AP decodes)\n");
    int th_base = 99, th_new = 99;
    for (int snr = snr_hi; snr >= snr_lo; --snr) {
        int ok[2] = {0}, ap = 0, p2 = 0, falses = 0;
        for (int cfg = 0; cfg < 2; ++cfg) {
            if (cfg == 0) set_baseline(); else set_new();
            ftx_rx_set_mycall(cfg ? mycall : NULL);
            for (int t = 0; t < trials; ++t) {
                rng_seed(1000 + t * 7919 + (uint64_t)(snr + 100) * 104729 + (ft4 ? 55 : 0));
                sig_t s; strcpy(s.text, text); s.f = (float)urand(400, 2600); s.dt = (float)urand(-0.3, 0.6); s.snr = (float)snr;
                results_t r;
                run_slot(proto, &s, 1, &r);
                const ftx_decode_t *d = find(&r, text);
                if (d) { ok[cfg]++; if (cfg) { ap += d->ap != 0; p2 += d->pass > 1; } }
                falses += count_unexpected(&r, &s, 1, true);
            }
        }
        printf("  %4d    %3d%%     %3d%%   (%d / %d)%s\n", snr, 100 * ok[0] / trials, 100 * ok[1] / trials, p2, ap,
               falses ? "  <- false decodes" : "");
        g_fails += falses;
        if (2 * ok[0] >= trials) th_base = snr;
        if (2 * ok[1] >= trials) th_new = snr;
    }
    printf("  50%% threshold: baseline %d dB, new %d dB\n", th_base, th_new);
    if (th_new > th_base || th_new > expect_gain_snr) { printf("  FAIL: expected new threshold <= %d dB\n", expect_gain_snr); g_fails++; }
}

/* strong + weak (15 dB below) 5..10 Hz apart */
static void close_pair(ftx_rx_proto_t proto, int trials)
{
    const bool ft4 = proto == FTX_RX_FT4;
    const float strong = ft4 ? 4.0f : -1.0f, weak = strong - 15.0f;   /* weak 4-5 dB above the 50% limit */
    printf("\n%s close pair: strong %+.0f dB, weak %+.0f dB, 5..10 Hz apart (x tone spacing for FT4: %s), %d trials\n",
           ft4 ? "FT4" : "FT8", strong, weak, ft4 ? "yes" : "no", trials);
    int both[2] = {0}, weak_ok[2] = {0}, falses = 0;
    for (int cfg = 0; cfg < 2; ++cfg) {
        if (cfg == 0) set_baseline(); else set_new();
        ftx_rx_set_mycall(NULL);
        for (int t = 0; t < trials; ++t) {
            rng_seed(5000 + t * 31 + (ft4 ? 7 : 0));
            sig_t s[2];
            strcpy(s[0].text, "CQ K1ABC FN42"); strcpy(s[1].text, "K1ABC W9XYZ -15");
            s[0].f = (float)urand(800, 2200); s[0].snr = strong; s[0].dt = (float)urand(-0.2, 0.4);
            float df = (float)urand(5, 10) * (ft4 ? 20.833f / 6.25f : 1.0f);
            s[1].f = s[0].f + (rng_u32() & 1 ? df : -df); s[1].snr = weak;
            s[1].dt = (t & 1) ? s[0].dt : (float)urand(-0.2, 0.4);           /* half the trials: same DT */
            results_t r;
            run_slot(proto, s, 2, &r);
            bool a = find(&r, s[0].text), b = find(&r, s[1].text);
            both[cfg] += a && b; weak_ok[cfg] += b;
            falses += count_unexpected(&r, s, 2, true);
        }
    }
    printf("  both decoded: baseline %d/%d, new %d/%d (weak alone: %d / %d)\n", both[0], trials, both[1], trials, weak_ok[0], weak_ok[1]);
    g_fails += falses;
    if (both[1] * 10 < trials * 9) { printf("  FAIL: new decoder should decode both in >= 90%% of trials\n"); g_fails++; }
}

static void crowd_sigs(sig_t *s, int ns, bool ft4)
{
    for (int i = 0; i < ns; ++i) {
        random_msg(s[i].text);
        s[i].f = (float)urand(300, 2900 - (ft4 ? 83 : 50)); s[i].snr = (float)urand(-20, 5); s[i].dt = (float)urand(-0.3, 0.6);
    }
}

/* 20 overlapping signals */
static void crowded(ftx_rx_proto_t proto, int trials, bool timing)
{
    const bool ft4 = proto == FTX_RX_FT4;
    const int ns = 20;
    printf("\n%s crowded band: %d signals, 300..2900 Hz, SNR -20..+5 dB, DT -0.3..0.6 s, %d trials\n", ft4 ? "FT4" : "FT8", ns, trials);
    int got[2] = {0}, falses = 0, total = 0;
    double tdec[2] = {0}, tmax[2] = {0};
    int strong_miss = 0;
    for (int cfg = 0; cfg < 2; ++cfg) {
        if (cfg == 0) set_baseline(); else set_new();
        ftx_rx_set_mycall(NULL);
        g_dec_time = 0; g_dec_runs = 0; g_dec_max = 0; g_cands = 0; g_fine = 0;
        memset(g_prof, 0, sizeof g_prof); memset(g_pass_dec, 0, sizeof g_pass_dec);
        for (int t = 0; t < trials; ++t) {
            rng_seed(9000 + t * 131 + (ft4 ? 3 : 0));
            sig_t s[20];
            crowd_sigs(s, ns, ft4);
            results_t r;
            run_slot(proto, s, ns, &r);
            for (int i = 0; i < ns; ++i) {
                bool ok = find(&r, s[i].text) != NULL;
                got[cfg] += ok;
                if (cfg) strong_miss += (!ok && s[i].snr > -10);
            }
            if (cfg == 0) total += ns;
            falses += count_unexpected(&r, s, ns, true);
        }
        tdec[cfg] = g_dec_time / g_dec_runs; tmax[cfg] = g_dec_max;
        if (timing)
            printf("  %s: %.0f+%.0f candidates/slot, decodes per pass %d/%d/%d; ms/slot: search %.2f, waterfall LDPC %.2f, fine+AP %.2f, subtract %.2f, rebuild %.2f\n",
                   cfg ? "new" : "baseline", (double)g_cands / trials, (double)g_fine / trials, g_pass_dec[0], g_pass_dec[1], g_pass_dec[2], g_prof[0] / trials, g_prof[1] / trials,
                   g_prof[2] / trials, g_prof[3] / trials, g_prof[4] / trials);
    }
    printf("  decoded: baseline %d/%d (%.1f/slot), new %d/%d (%.1f/slot); new misses above -10 dB: %d\n",
           got[0], total, (double)got[0] / trials, got[1], total, (double)got[1] / trials, strong_miss);
    if (timing)
        printf("  host decode time per slot: baseline %.1f ms (max %.1f), new %.1f ms (max %.1f), ratio %.2f\n",
               1e3 * tdec[0], 1e3 * tmax[0], 1e3 * tdec[1], 1e3 * tmax[1], tdec[1] / tdec[0]);
    g_fails += falses;
    if (got[1] < got[0]) { printf("  FAIL: new decoder decodes fewer\n"); g_fails++; }
}

/* noise only, all AP types armed */
static void noise_only(ftx_rx_proto_t proto, int slots)
{
    const bool ft4 = proto == FTX_RX_FT4;
    set_new();
    ftx_rx_set_mycall("K1ABC");
    ftx_rx_set_dxcall("W9XYZ");
    int falses = 0, cands = 0;
    g_dec_time = 0; g_dec_runs = 0; g_dec_max = 0;
    for (int t = 0; t < slots; ++t) {
        rng_seed(777777 + t + (ft4 ? 1000000 : 0));
        results_t r;
        run_slot(proto, NULL, 0, &r);
        ftx_rx_stats_t st; ftx_rx_last_stats(&st);
        cands += st.candidates[0] + st.candidates[1] + st.candidates[2];
        falses += count_unexpected(&r, NULL, 0, true);
    }
    printf("\n%s noise only: %d slots, %d candidates tried (AP: CQ, MYCALL, MYCALL+DXCALL), %d false decodes; decode %.1f ms/slot\n",
           ft4 ? "FT4" : "FT8", slots, cands, falses, 1e3 * g_dec_time / g_dec_runs);
    ftx_rx_set_mycall(NULL); ftx_rx_set_dxcall(NULL);
    if (falses) { printf("  FAIL: false decodes\n"); g_fails += falses; }
}

int main(int argc, char **argv)
{
    if (argc > 3 && !strcmp(argv[1], "dump")) {          /* dump FILE ft8|ft4 [crowd|noise]: audio for host/m7bench */
        const bool ft4 = !strcmp(argv[3], "ft4"), noise = argc > 4 && !strcmp(argv[4], "noise");
        rng_seed(9000 + (ft4 ? 3 : 0));
        sig_t s[20];
        crowd_sigs(s, 20, ft4);
        long n;
        float *x = make_audio(ft4 ? FTX_RX_FT4 : FTX_RX_FT8, s, noise ? 0 : 20, &n);
        FILE *f = fopen(argv[2], "wb");
        if (!f || fwrite(x, sizeof(float), n, f) != (size_t)n) return 2;
        fclose(f);
        for (int i = 0; !noise && i < 20; ++i) printf("  %-24s %6.0f Hz %+5.1f dB DT %+.2f\n", s[i].text, s[i].f, s[i].snr, s[i].dt);
        return 0;
    }
    const bool full = argc > 1 && !strcmp(argv[1], "full");
    const char *only = argc > 2 ? argv[2] : "";
    const int tr = full ? 40 : 10;

    if (!*only || strstr(only, "mem")) {
        set_new();
        ftx_rx_start(FTX_RX_FT8, FS, 200.0f, 3000.0f);
        size_t m8 = ftx_rx_mem_bytes(); ftx_rx_stop();
        ftx_rx_start(FTX_RX_FT4, FS, 200.0f, 3000.0f);
        size_t m4 = ftx_rx_mem_bytes(); ftx_rx_stop();
        printf("ftx_rx heap: FT8 %zu bytes, FT4 %zu bytes\n", m8, m4);
    }
    if (!*only || strstr(only, "sens")) {
        sweep(FTX_RX_FT8, "CQ K1ABC FN42", NULL, -16, full ? -23 : -21, tr, -19);
        if (full) sweep(FTX_RX_FT8, "K1ABC W9XYZ -11", NULL, -16, -23, tr, -18);
        if (full) sweep(FTX_RX_FT8, "K1ABC W9XYZ -11", "K1ABC", -16, -23, tr, -19);
        sweep(FTX_RX_FT4, "CQ K1ABC FN42", NULL, -12, full ? -19 : -17, tr, -15);
    }
    if (!*only || strstr(only, "pair")) {
        close_pair(FTX_RX_FT8, full ? 40 : 10);
        close_pair(FTX_RX_FT4, full ? 40 : 10);
    }
    if (!*only || strstr(only, "crowd")) {
        crowded(FTX_RX_FT8, full ? 20 : 4, true);
        crowded(FTX_RX_FT4, full ? 20 : 4, true);
    }
    if (!*only || strstr(only, "noise")) {
        noise_only(FTX_RX_FT8, full ? 1000 : 100);
        noise_only(FTX_RX_FT4, full ? 1000 : 100);
    }
    printf(g_fails ? "\nFAILED (%d)\n" : "\nALL PASSED\n", g_fails);
    return g_fails ? 1 : 0;
}

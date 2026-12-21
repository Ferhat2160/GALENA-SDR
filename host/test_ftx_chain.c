/* test_ftx_chain.c — end-to-end host test of the firmware receive path.
 *
 * Builds synthetic Malahit IQ exactly as the SAI delivers it (int16, 160 kHz,
 * L slot = Q, R slot = I), with:
 *   - several FT8/FT4 signals in the USB passband at known freq / DT / SNR,
 *   - one signal on the LSB side (must NOT decode -> proves sideband handling),
 *   - a strong out-of-band carrier (+45 kHz) and DC/LO leakage,
 *   - white noise.
 * Then runs dsp/rx_chain + decoders/ftx_rx (the firmware code, unmodified),
 * streaming in 2048-frame DMA blocks with UTC timestamps that start before the
 * slot boundary, and checks what decodes.
 */
#include "rx_chain.h"
#include "ftx_rx.h"

#include <ft8/message.h>
#include <ft8/encode.h>
#include <ft8/constants.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS RX_FS_IN
#define DMA_FRAMES 2048
#define SHIFT_HZ 12000.0f      /* dial sits 12 kHz above the tuner LO */

typedef struct { const char *text; float audio_hz; float snr_db; float dt_s; int lsb; } sig_t;

static bool dummy_lookup(ftx_callsign_hash_type_t t, uint32_t h, char *c) { (void)t; (void)h; c[0] = 0; return false; }
static void dummy_save(const char *c, uint32_t h) { (void)c; (void)h; }
static ftx_callsign_hash_interface_t hif = { dummy_lookup, dummy_save };

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2);
}

/* GFSK pulse (as WSJT-X / ft8_lib gen_ft8) */
static void gfsk_pulse(int n_spsym, float bt, float *pulse)
{
    for (int i = 0; i < 3 * n_spsym; ++i) {
        float t = i / (float)n_spsym - 1.5f;
        float a1 = 2.0f * M_PI * bt * (t + 0.5f) / sqrtf(2 * logf(2));
        float a2 = 2.0f * M_PI * bt * (t - 0.5f) / sqrtf(2 * logf(2));
        pulse[i] = (erff(a1 / sqrtf(2)) - erff(a2 / sqrtf(2))) / 2;   /* scaled as in ft8_lib */
    }
}

/* Add one complex GFSK signal into (I,Q) double arrays at baseband offset f0. */
static void add_signal(double *I, double *Q, long n_total, long start, const uint8_t *tones, int nsym,
                       double f0, double sym_period, double bt, double amp)
{
    int nsps = (int)lround(FS * sym_period);
    long n_wave = (long)nsym * nsps;
    float *pulse = malloc(sizeof(float) * 3 * nsps);
    double *dphi = calloc(n_wave + 2 * nsps, sizeof(double));
    gfsk_pulse(nsps, (float)bt, pulse);
    double hmod = 1.0, dphi_peak = 2 * M_PI * hmod / nsps;
    for (int i = 0; i < nsym; ++i)
        for (int j = 0; j < 3 * nsps; ++j) dphi[j + i * nsps] += dphi_peak * pulse[j] * tones[i];
    for (int j = 0; j < 2 * nsps; ++j) {           /* dummy symbols at both ends */
        dphi[j] += dphi_peak * tones[0] * pulse[j + nsps];
        dphi[j + nsym * nsps] += dphi_peak * tones[nsym - 1] * pulse[j];
    }
    double phi = 0, w0 = 2 * M_PI * f0 / FS;
    int ramp = nsps / 8;
    for (long k = 0; k < n_wave; ++k) {
        long idx = start + k;
        double a = amp;
        if (k < ramp) a *= (1 - cos(M_PI * k / ramp)) / 2;
        if (k >= n_wave - ramp) a *= (1 + cos(M_PI * (k - n_wave + ramp) / ramp)) / 2;
        if (idx >= 0 && idx < n_total) { I[idx] += a * cos(phi); Q[idx] += a * sin(phi); }
        phi = fmod(phi + w0 + dphi[k + nsps], 2 * M_PI);
    }
    free(pulse); free(dphi);
}

typedef struct { int n; ftx_decode_t d[64]; } results_t;
static void on_decode(const ftx_decode_t *d, void *u) { results_t *r = u; if (r->n < 64) r->d[r->n++] = *d; }

static int g_quiet;
static int run_case(ftx_rx_proto_t proto, const sig_t *sigs, int nsig, double noise_snr_ref)
{
    const bool ft4 = proto == FTX_RX_FT4;
    const double slot = ft4 ? 7.5 : 15.0, symp = ft4 ? FT4_SYMBOL_PERIOD : FT8_SYMBOL_PERIOD;
    const double lead = 0.3;                         /* stream starts 0.3 s before the slot */
    const long n = (long)((lead + slot + 0.5) * FS);
    double *I = calloc(n, sizeof(double)), *Q = calloc(n, sizeof(double));
    (void)noise_snr_ref;

    /* noise: complex white, unit variance per component => N0 = 2/FS per Hz */
    const double sigma = 0.01;                       /* per-component std (int16 headroom) */
    const double n0 = 2 * sigma * sigma / FS;        /* noise power per Hz */
    for (long k = 0; k < n; ++k) { I[k] = sigma * gauss(); Q[k] = sigma * gauss(); }

    for (int s = 0; s < nsig; ++s) {
        ftx_message_t msg;
        if (ftx_message_encode(&msg, &hif, sigs[s].text) != FTX_MESSAGE_RC_OK) { printf("encode failed: %s\n", sigs[s].text); return 1; }
        uint8_t tones[FT4_NN];
        int nsym = ft4 ? FT4_NN : FT8_NN;
        if (ft4) ft4_encode(msg.payload, tones); else ft8_encode(msg.payload, tones);
        double amp = sqrt(n0 * 2500.0 * pow(10, sigs[s].snr_db / 10));   /* SNR in 2500 Hz */
        double f0 = SHIFT_HZ + (sigs[s].lsb ? -sigs[s].audio_hz : sigs[s].audio_hz);
        long start = (long)((lead + 0.5 + sigs[s].dt_s) * FS);
        add_signal(I, Q, n, start, tones, nsym, f0, symp, ft4 ? 1.0 : 2.0, amp);
    }
    /* strong out-of-band carrier at +45 kHz and DC/LO leakage */
    for (long k = 0; k < n; ++k) {
        I[k] += 0.05 * cos(2 * M_PI * 45000.0 * k / FS) + 0.02;
        Q[k] += 0.05 * sin(2 * M_PI * 45000.0 * k / FS) - 0.01;
    }

    /* to SAI format: int16 interleaved, L = Q, R = I */
    int16_t *lr = malloc(sizeof(int16_t) * 2 * n);
    for (long k = 0; k < n; ++k) {
        double q = Q[k] * 32767, i = I[k] * 32767;
        lr[2 * k]     = (int16_t)fmax(-32768, fmin(32767, lround(q)));
        lr[2 * k + 1] = (int16_t)fmax(-32768, fmin(32767, lround(i)));
    }

    static rx_t rx;
    rx_init(&rx);
    rx_set_shift(&rx, SHIFT_HZ);
    rx_set_mode(&rx, RX_MODE_USB, 100.0f, 3200.0f);
    if (!ftx_rx_start(proto, RX_FS_OUT, 200.0f, 3000.0f)) { printf("ftx_rx_start failed\n"); return 1; }

    const int64_t slot_ms = (int64_t)(slot * 1000) * 1000;   /* an arbitrary slot boundary */
    results_t res = {0};
    float audio[DMA_FRAMES];
    double t_dsp = 0, t_dec = 0;
    long produced = 0;
    for (long k = 0; k + DMA_FRAMES <= n; k += DMA_FRAMES) {
        clock_t c0 = clock();
        size_t m = rx_process(&rx, lr + 2 * k, DMA_FRAMES, audio, DMA_FRAMES);
        int64_t t0 = slot_ms - (int64_t)(lead * 1000) + (produced * 1000) / RX_FS_OUT;
        produced += m;
        ftx_rx_push(audio, m, t0);
        clock_t c1 = clock();
        t_dsp += (double)(c1 - c0) / CLOCKS_PER_SEC;
        if (ftx_rx_decode_pending()) {
            ftx_rx_decode(on_decode, &res, -30.0f);
            t_dec += (double)(clock() - c1) / CLOCKS_PER_SEC;
        }
    }
    ftx_rx_stop();

    if (g_quiet) { int hits = 0; for (int r = 0; r < res.n; ++r) if (!strcmp(res.d[r].text, sigs[0].text)) hits++;
        free(I); free(Q); free(lr); return hits; }
    printf("%s: host DSP %.2f s CPU for %.1f s of IQ, decode %.3f s CPU\n", ft4 ? "FT4" : "FT8", t_dsp, n / (double)FS, t_dec);
    int fails = 0;
    for (int s = 0; s < nsig; ++s) {
        const ftx_decode_t *hit = NULL;
        for (int r = 0; r < res.n; ++r) if (!strcmp(res.d[r].text, sigs[s].text)) hit = &res.d[r];
        bool want = !sigs[s].lsb;
        if (hit) printf("  %-4s %-24s sent %4.0f Hz %+5.1f dB DT %+4.2f | got %4.0f Hz %+5.1f dB DT %+4.2f\n",
                        want ? "OK" : "FAIL", sigs[s].text, sigs[s].audio_hz, sigs[s].snr_db, sigs[s].dt_s,
                        hit->freq_hz, hit->snr_db, hit->dt_s);
        else printf("  %-4s %-24s sent %4.0f Hz %+5.1f dB %s -> not decoded\n", want ? "MISS" : "OK",
                    sigs[s].text, sigs[s].audio_hz, sigs[s].snr_db, sigs[s].lsb ? "(LSB side)" : "");
        if ((hit != NULL) != want) ++fails;
        if (hit && want && (fabsf(hit->freq_hz - sigs[s].audio_hz) > 8 || fabsf(hit->dt_s - sigs[s].dt_s) > 0.1f)) { printf("       ^ freq/DT out of tolerance\n"); ++fails; }
    }
    for (int r = 0; r < res.n; ++r) {
        bool known = false;
        for (int s = 0; s < nsig; ++s) if (!strcmp(res.d[r].text, sigs[s].text)) known = true;
        if (!known) { printf("  FAIL unexpected decode: %s\n", res.d[r].text); ++fails; }
    }
    free(I); free(Q); free(lr);
    return fails;
}

int main(void)
{
    srand(1);
    const sig_t ft8[] = {
        { "CQ K1ABC FN42",      1000, -10, 0.00, 0 },
        { "W9XYZ K1ABC -11",    1500, -16, 0.30, 0 },
        { "CQ DX G4ABC IO91",   2100, -17, -0.20, 0 },
        { "K1ABC W9XYZ RR73",    600,  -5, 0.10, 0 },
        { "CQ JA1ZZZ PM95",     1800,  -8, 0.00, 1 },   /* LSB side: must be rejected */
    };
    const sig_t ft4[] = {
        { "CQ K1ABC FN42",      1000, -8, 0.00, 0 },
        { "W9XYZ K1ABC -11",    2000, -12, 0.20, 0 },
        { "CQ JA1ZZZ PM95",     1500,  -5, 0.00, 1 },
    };
    int fails = run_case(FTX_RX_FT8, ft8, 5, 0) + run_case(FTX_RX_FT4, ft4, 3, 0);

    /* sensitivity: decode probability vs SNR (single signal, 6 noise seeds) */
    g_quiet = 1;
    for (int p = 0; p < 2; ++p) {
        ftx_rx_proto_t proto = p ? FTX_RX_FT4 : FTX_RX_FT8;
        printf("\n%s sensitivity (2500 Hz ref):", p ? "FT4" : "FT8");
        float thr = 99;
        for (int snr = (p ? -8 : -12); snr >= (p ? -18 : -22); --snr) {
            int ok = 0;
            for (int trial = 0; trial < 6; ++trial) {
                srand(100 + trial);
                sig_t one = { "CQ K1ABC FN42", 1200, (float)snr, 0.0f, 0 };
                ok += run_case(proto, &one, 1, 0);
            }
            printf(" %d:%d/6", snr, ok);
            if (ok >= 3) thr = (float)snr;
        }
        printf("\n  50%% threshold ~ %.0f dB\n", thr);
        if (thr > (p ? -12 : -16)) { printf("  FAIL: sensitivity worse than expected\n"); fails++; }
    }
    printf(fails ? "\nFAILED (%d)\n" : "\nALL PASSED\n", fails);
    return fails ? 1 : 0;
}

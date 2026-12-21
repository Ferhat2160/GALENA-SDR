/* test_lrpt_demod.c — demodulator + FEC: synthetic Meteor LRPT signal at 160 kHz with offsets and noise. */
#include <stdio.h>
#include "lrpt_sim.h"
#include "lrpt_demod.h"

static int nok;
static void on_frame(const uint8_t *v, void *u) { (void)v; (void)u; nok++; }

typedef struct { const char *name; int oqpsk; double f0, drift, esn0, tshift, phase; } cas_t;

static lrpt_fec_t F;
static lrpt_demod_t D;

static int run_case(const cas_t *c, int nframes, int verbose)
{
    enum { MAXS = 160000 * 8 };
    int nsym = nframes * LRPT_FRAME_SYMS / 2;
    int8_t *a = malloc((size_t)nsym), *b = malloc((size_t)nsym);
    static int8_t soft[LRPT_FRAME_SYMS];
    for (int f = 0; f < nframes; f++) {
        uint8_t vcdu[LRPT_VCDU_LEN], frame[LRPT_FRAME_BYTES];
        for (int i = 0; i < LRPT_VCDU_LEN; i++) vcdu[i] = (uint8_t)rand();
        sim_build_frame(vcdu, frame);
        lrpt_conv_encode_frame(frame, soft);
        for (int k = 0; k < LRPT_FRAME_SYMS / 2; k++) {
            a[f * LRPT_FRAME_SYMS / 2 + k] = soft[2 * k] < 0 ? -1 : 1;
            b[f * LRPT_FRAME_SYMS / 2 + k] = soft[2 * k + 1] < 0 ? -1 : 1;
        }
    }
    sim_mod_t m = { 160000, 72000, 0.6, c->oqpsk, 1, c->f0, c->drift, c->phase, c->tshift, c->esn0, 12000 };
    int16_t *iq = malloc(sizeof(int16_t) * 2 * (size_t)MAXS);
    int ns = sim_modulate(&m, a, b, nsym, iq, MAXS);

    int best = 0, bestq = 0;
    for (int ql = 0; ql < (c->oqpsk ? 2 : 1); ql++) {
        lrpt_fec_init(&F);
        lrpt_demod_init(&D, 160000, 72000, c->oqpsk);
        D.q_lead = ql;
        nok = 0;
        static int8_t out[4096 + 16];
        for (int i = 0; i < ns; i += 2048) {
            int n = ns - i < 2048 ? ns - i : 2048;
            int w = lrpt_demod_push(&D, iq + 2 * i, n, out, (int)sizeof out);
            lrpt_fec_push(&F, out, w, on_frame, NULL);
            lrpt_demod_set_tracking(&D, lrpt_fec_locked(&F));
        }
        if (verbose) printf("   q_lead %d: frames ok %d bad %u syncs %u  freq %.0f Hz ber %d permille\n", ql, nok, F.frames_bad, F.syncs,
                            D.omega / (2 * M_PI) * 2 * 72000.0, F.ber_permille);
        if (nok > best) { best = nok; bestq = ql; }
    }
    free(a); free(b); free(iq);
    if (verbose) printf("   best %d of %d (q_lead %d)\n", best, nframes, bestq);
    return best;
}

int main(int argc, char **argv)
{
    int fails = 0;
    srand(7);
    static const cas_t cases[] = {
        { "OQPSK clean",                 1,     0, 0, -200, 0.0, 0.0 },
        { "OQPSK 10 dB",                 1,     0, 0,   10, 0.3, 1.0 },
        { "OQPSK +2 kHz 8 dB",           1,  2000, 0,    8, 0.6, 2.0 },
        { "OQPSK -3.5 kHz 8 dB",         1, -3500, 0,    8, 0.1, 0.5 },
        { "OQPSK +3.5 kHz drift 7 dB",   1,  3500, -60,  7, 0.8, 3.0 },
        { "QPSK clean",                  0,     0, 0, -200, 0.0, 0.0 },
        { "QPSK +3 kHz 8 dB",            0,  3000, 0,    8, 0.4, 1.0 },
    };
    int nc = (int)(sizeof cases / sizeof cases[0]);
    int verbose = argc > 1;
    for (int i = 0; i < nc; i++) {
        int nf = 8;
        printf("%s\n", cases[i].name);
        int ok = run_case(&cases[i], nf, 1);
        int need = nf - 3;                                  /* acquisition may eat the first frames */
        if (ok < need) { printf("   FAIL (%d < %d)\n", ok, need); fails++; }
        (void)verbose;
    }
    if (!fails) printf("lrpt_demod: OK\n");
    return fails != 0;
}

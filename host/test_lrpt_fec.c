/* test_lrpt_fec.c — Reed-Solomon, Viterbi, sync and frame assembly of the LRPT decoder. */
#include <stdio.h>
#include "lrpt_sim.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static int ngot, nbad;
static uint8_t expect[64][LRPT_VCDU_LEN];
static void on_frame(const uint8_t *v, void *u)
{
    (void)u;
    int hit = 0;
    for (int i = 0; i < 8 && !hit; i++) if (!memcmp(v, expect[i], LRPT_VCDU_LEN)) hit = 1;
    if (!hit) nbad++;
    ngot++;
}

int main(void)
{
    srand(1);
    lrpt_rs_init();
    /* RS: encode, corrupt up to 16 bytes, decode */
    for (int t = 0; t < 200; t++) {
        uint8_t ref[255], cw[255];
        for (int i = 0; i < 223; i++) ref[i] = (uint8_t)rand();
        memcpy(cw, ref, 223); lrpt_rs_encode(cw); memcpy(ref, cw, 255);
        int ne = t % 17;
        for (int k = 0; k < ne; k++) cw[rand() % 255] ^= (uint8_t)(1 + rand() % 255);
        int r = lrpt_rs_decode(cw);
        CHECK(r >= 0 && memcmp(ref, cw, 255) == 0, "RS with %d errors (r=%d)", ne, r);
    }
    { /* 17+ errors must be reported, not silently miscorrected most of the time */
        int rep = 0;
        for (int t = 0; t < 50; t++) {
            uint8_t cw[255];
            for (int i = 0; i < 223; i++) cw[i] = (uint8_t)rand();
            lrpt_rs_encode(cw);
            for (int k = 0; k < 40; k++) cw[rand() % 255] ^= (uint8_t)(1 + rand() % 255);
            if (lrpt_rs_decode(cw) < 0) rep++;
        }
        CHECK(rep > 45, "RS flags overloaded blocks (%d/50)", rep);
    }

    static lrpt_fec_t F;
    /* frames through the whole chain, every variant, with noise */
    for (int variant = 0; variant < 8; variant++) {
        for (int noise = 0; noise < 2; noise++) {
            lrpt_fec_init(&F);
            ngot = nbad = 0;
            enum { NF = 5 };
            static int8_t stream[NF * LRPT_FRAME_SYMS + 3000];
            int pre = 1000 + variant * 37 + noise;           /* random leading symbols, odd or even */
            for (int i = 0; i < pre; i++) stream[i] = (int8_t)((rand() & 1) ? 100 : -100);
            for (int f = 0; f < NF; f++) {
                uint8_t vcdu[LRPT_VCDU_LEN], frame[LRPT_FRAME_BYTES];
                for (int i = 0; i < LRPT_VCDU_LEN; i++) vcdu[i] = (uint8_t)rand();
                memcpy(expect[f], vcdu, LRPT_VCDU_LEN);
                sim_build_frame(vcdu, frame);
                lrpt_conv_encode_frame(frame, stream + pre + f * LRPT_FRAME_SYMS);
            }
            int total = pre + NF * LRPT_FRAME_SYMS;
            /* variant applies per pair; frames start at pair boundaries relative to the first frame */
            sim_variant(stream + pre, NF * LRPT_FRAME_SYMS, variant);
            if (noise) for (int i = 0; i < total; i++) {
                double v = stream[i] * 0.55 + sim_gauss() * 40.0;     /* hard BER ~ 4 % */
                stream[i] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
            }
            for (int i = 0; i < total; i += 997) lrpt_fec_push(&F, stream + i, (total - i) < 997 ? total - i : 997, on_frame, NULL);
            CHECK(F.last_variant == variant, "variant %d: sync reported variant %d", variant, F.last_variant);
            CHECK(ngot >= NF - 1 && nbad == 0, "variant %d noise %d: frames %d (ok %u bad %u syncs %u), mismatches %d",
                  variant, noise, ngot, F.frames_ok, F.frames_bad, F.syncs, nbad);
        }
    }
    if (!fails) printf("lrpt_fec: OK (RS, Viterbi, sync variants, 5 frames x 16 cases)\n");
    return fails != 0;
}

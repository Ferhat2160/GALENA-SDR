/* test_cnr.c — the Cooee NR network (dsp/ap_cnr.c) against the PyTorch model it was
 * exported from (cnr_golden.h, written by tools/nr_train/export_c.py), and the sliced
 * execution against whole hops. */
#include "ap_cnr.h"
#include "cnr_golden.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("  FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    printf("Cooee NR network (%s: %d int8 + %d float parameters)\n", CNR_MODEL_NAME, CNR_PARAMS_Q8, CNR_PARAMS_F32);
    static ap_cnr_t a, b;
    CHECK(ap_cnr_init(&a) == 0 && ap_cnr_init(&b) == 0, "init");
    enum { N = CNR_GOLDEN_N, H = CNR_HOP };
    static float ya[N + CNR_DELAY + H], yb[N + CNR_DELAY + H];
    float in[H];
    int nh = (N + CNR_DELAY + H - 1) / H;
    for (int h = 0; h < nh; ++h) {
        for (int i = 0; i < H; ++i) in[i] = h * H + i < N ? k_cnr_gold_in[h * H + i] : 0.0f;
        ap_cnr_hop(&a, in, ya + h * H);                 /* whole hops */
        ap_cnr_begin(&b, in);                           /* slices, one at a time */
        int left = CNR_STEPS, guard = 0;
        while ((left = ap_cnr_work(&b, 1)) > 0 && ++guard < 100) {}
        memcpy(yb + h * H, b.out, sizeof b.out);
    }
    double e = 0, p = 0, d = 0;
    const int skip = 10 * H;                            /* level normaliser settling */
    for (int i = skip; i < N - CNR_DELAY; ++i) {
        double r = k_cnr_gold_out[i], c = ya[i + CNR_DELAY];
        e += (c - r) * (c - r); p += r * r;
        d += fabs((double)ya[i] - yb[i]);
    }
    double err_db = 10 * log10(e / (p + 1e-30) + 1e-30);
    printf("  C int8 vs PyTorch: error %.1f dB of the output; slices vs whole hops: difference %.3g\n", err_db, d);
    CHECK(err_db < -35.0, "C engine departs from the trained model (%.1f dB)", err_db);
    CHECK(d == 0.0, "sliced execution differs from whole hops");
    printf(fails ? "FAILED\n" : "ALL PASSED\n");
    return fails != 0;
}

/* test_lrpt.c — the whole receiver: synthetic Meteor LRPT image -> modulated I/Q at 160 kHz -> decoded image. */
#include <stdio.h>
#include "lrpt_sim.h"
#include "lrpt_rx.h"

#define ROWS 24
#define W (LRPT_MCU_PER_LINE * 8)
static uint8_t src[3][W * ROWS * 8], got[3][W * ROWS * 8];
static uint8_t seen[3][ROWS * LRPT_MCU_PER_LINE];
static int ntime, nrows_max = -1;

static void on_mcu(int apid, int row, int col, const uint8_t *px, void *u)
{
    (void)u;
    int c = apid - 64;
    if (c < 0 || c > 2 || row >= ROWS) return;
    for (int y = 0; y < 8; y++) memcpy(&got[c][(row * 8 + y) * W + col * 8], px + y * 8, 8);
    seen[c][row * LRPT_MCU_PER_LINE + col] = 1;
    if (row > nrows_max) nrows_max = row;
}
static void on_time(int h, int m, int s, int ms, void *u) { (void)u; (void)h; (void)m; (void)s; (void)ms; ntime++; }

static uint8_t (*frames)[LRPT_FRAME_BYTES];
static int nframes_tx;
static void collect(const uint8_t *v, void *u) { (void)u; sim_build_frame(v, frames[nframes_tx++]); }

static lrpt_rx_t *R;

int main(void)
{
    int fails = 0;
    srand(9);
    for (int c = 0; c < 3; c++)
        for (int y = 0; y < ROWS * 8; y++)
            for (int x = 0; x < W; x++) {
                double v = 128 + 80 * sin(x * (0.012 + 0.003 * c) + y * 0.02) * cos(y * 0.04) + ((x / 96 + y / 24) & 1) * 22;
                src[c][y * W + x] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
            }
    const uint8_t *ch[3] = { src[0], src[1], src[2] };
    frames = malloc((size_t)400 * LRPT_FRAME_BYTES);
    sim_make_image_stream(ch, ROWS, 90, 1234, 5000, collect, NULL);
    int nf = nframes_tx;
    /* a few idle frames in front (fid 0) so the receiver has something to lock to first */
    printf("transmitting %d frames (%.1f s)\n", nf, nf * 16384 / 2.0 / 72000);

    int nsym = nf * LRPT_FRAME_SYMS / 2;
    int8_t *a = malloc((size_t)nsym), *b = malloc((size_t)nsym);
    static int8_t soft[LRPT_FRAME_SYMS];
    for (int f = 0; f < nf; f++) {
        lrpt_conv_encode_frame(frames[f], soft);
        for (int k = 0; k < LRPT_FRAME_SYMS / 2; k++) { a[f * 8192 + k] = soft[2*k] < 0 ? -1 : 1; b[f * 8192 + k] = soft[2*k+1] < 0 ? -1 : 1; }
    }
    long maxs = (long)nsym * 160000 / 72000 + 100;
    int16_t *iq = malloc(sizeof(int16_t) * 2 * (size_t)maxs);
    sim_mod_t m = { 160000, 72000, 0.6, 1, 1, 2750, 15, 1.3, 0.37, 9.0, 12000 };
    int ns = sim_modulate(&m, a, b, nsym, iq, (int)maxs);

    R = malloc(sizeof *R);
    lrpt_img_cbs_t cb = { on_mcu, on_time };
    lrpt_rx_init(R, &cb, NULL, 1);
    for (int i = 0; i < ns; i += 1000) lrpt_rx_push_iq(R, iq + 2 * i, ns - i < 1000 ? ns - i : 1000);

    lrpt_rx_status_t st; lrpt_rx_status(R, &st);
    long cnt = 0, miss = 0; double err = 0;
    for (int c = 0; c < 3; c++) {
        for (int r = 4; r < ROWS - 1; r++)               /* skip the rows lost to acquisition and the tail */
            for (int col = 0; col < LRPT_MCU_PER_LINE; col++) {
                if (!seen[c][r * LRPT_MCU_PER_LINE + col]) { miss++; continue; }
                for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) {
                    err += abs(src[c][(r * 8 + y) * W + col * 8 + x] - got[c][(r * 8 + y) * W + col * 8 + x]); cnt++;
                }
            }
    }
    double mae = cnt ? err / cnt : 999;
    printf("frames ok %u bad %u, packets %u, mcus %u, rows to %d, offset %d Hz, q_lead %d, missing MCUs (rows 4..): %ld, mean abs error %.2f\n",
           st.frames_ok, st.frames_bad, st.packets, st.mcus, nrows_max, st.offset_hz, st.q_lead, miss, mae);
    if (miss > 3 * LRPT_MCU_PER_LINE || mae > 4.0 || fabs(st.offset_hz - (2750 + 15.0 * ns / 160000)) > 100) { printf("FAIL\n"); fails++; }
    else printf("lrpt: OK (whole chain)\n");
    return fails;
}

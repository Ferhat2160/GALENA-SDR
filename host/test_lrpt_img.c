/* test_lrpt_img.c — packet reassembly + JPEG decoding of the LRPT image layer. */
#include <stdio.h>
#include "lrpt_sim.h"

#define ROWS 6
#define W (LRPT_MCU_PER_LINE * 8)
static uint8_t src[3][W * ROWS * 8], got[3][W * ROWS * 8];
static uint8_t seen[3][ROWS * LRPT_MCU_PER_LINE];
static int ntime;

static void on_mcu(int apid, int row, int col, const uint8_t *px, void *u)
{
    (void)u;
    int c = apid - 64;
    if (c < 0 || c > 2 || row >= ROWS) return;
    for (int y = 0; y < 8; y++) memcpy(&got[c][(row * 8 + y) * W + col * 8], px + y * 8, 8);
    seen[c][row * LRPT_MCU_PER_LINE + col] = 1;
}
static void on_time(int h, int m, int s, int ms, void *u) { (void)u; ntime++; if (h != 12 || m != 34 || ms != 400) printf("bad time %d:%d:%d.%d\n", h, m, s, ms); }
static lrpt_img_t G;
static void on_vcdu(const uint8_t *v, void *u) { (void)u; lrpt_img_vcdu(&G, v); }

int main(void)
{
    int fails = 0;
    srand(3);
    for (int c = 0; c < 3; c++)
        for (int y = 0; y < ROWS * 8; y++)
            for (int x = 0; x < W; x++) {
                double v = 128 + 70 * sin(x * (0.01 + 0.004 * c)) * cos(y * 0.05) + 30 * sin((x + y) * 0.2) + ((x / 64 + y / 16) & 1) * 25;
                src[c][y * W + x] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
            }
    const uint8_t *ch[3] = { src[0], src[1], src[2] };
    lrpt_img_cbs_t cb = { on_mcu, on_time };
    lrpt_img_init(&G, &cb, NULL);
    sim_make_image_stream(ch, ROWS, 90, 100, 1000, on_vcdu, NULL);

    long cnt = 0; double err = 0;
    int missing = 0;
    for (int c = 0; c < 3; c++) {
        for (int i = 0; i < ROWS * LRPT_MCU_PER_LINE; i++) if (!seen[c][i]) missing++;
        for (int i = 0; i < W * ROWS * 8; i++) { err += fabs((double)src[c][i] - got[c][i]); cnt++; }
    }
    double mae = err / cnt;
    printf("lrpt_img: packets %u mcus %u missing %d mean abs error %.2f time packets %d bad huffman %u\n",
           G.packets, G.mcus, missing, mae, ntime, G.bad_huffman);
    if (missing || mae > 4.0 || ntime != ROWS || G.bad_huffman) { printf("FAIL\n"); fails++; }
    else printf("lrpt_img: OK\n");
    return fails;
}

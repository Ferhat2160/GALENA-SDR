/* test_lrpt_demo.c - the on-board synthetic Meteor signal (decoders/lrpt_demo.c) must decode back into its test card. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lrpt_demo.h"
#include "lrpt_rx.h"

#define ROWS 128
static int seen[3][ROWS], nmcu, maxrow = -1;
static uint8_t px0[ROWS][LRPT_MCU_PER_LINE][64];
static void on_mcu(int apid, int row, int col, const uint8_t *px, void *u)
{
    (void)u;
    if (apid < 64 || apid > 66 || row < 0 || row >= ROWS) return;
    if (apid == 64) memcpy(px0[row][col], px, 64);
    seen[apid - 64][row]++; nmcu++;
    if (row > maxrow) maxrow = row;
}
static void on_time(int h, int m, int s, int ms, void *u) { (void)h; (void)m; (void)s; (void)ms; (void)u; }

static int run(int esn0, int off)
{
    memset(seen, 0, sizeof seen); nmcu = 0; maxrow = -1;
    lrpt_demo_t *d = lrpt_demo_start(esn0, off);
    lrpt_rx_t *r = malloc(sizeof *r);
    if (!d || !r) { puts("no memory"); return 1; }
    lrpt_img_cbs_t cb = { on_mcu, on_time };
    lrpt_rx_init(r, &cb, NULL, 1);
    static int16_t iq[2 * 2048];
    long total = 0;
    while (lrpt_demo_percent(d) < 100 && total < 160000L * 70) { lrpt_demo_read(d, iq, 2048); lrpt_rx_push_iq(r, iq, 2048); total += 2048; }
    for (int i = 0; i < 40; i++) { lrpt_demo_read(d, iq, 2048); lrpt_rx_push_iq(r, iq, 2048); }       /* the tail */
    lrpt_rx_status_t st; lrpt_rx_status(r, &st);
    int full = 0; for (int y = 0; y < ROWS; y++) if (seen[0][y] >= 190 && seen[1][y] >= 190 && seen[2][y] >= 190) full++;
    printf("Es/N0 %d dB, offset %+d Hz: %.1f s of signal, frames ok %lu bad %lu, rows complete %d of %d, MCUs %d\n", esn0, off,
           total / 160000.0, (unsigned long)st.frames_ok, (unsigned long)st.frames_bad, full, ROWS, nmcu);
    /* the image: channel 0 is a left-to-right ramp 20 + col*215/196 over the middle of the picture */
    int bad = 0, chk = 0;
    for (int y = 20; y < ROWS - 4; y += 7) for (int x = 10; x < 186; x += 9) {
        if ((y % 32) == 16 || x == 98) continue;
        const int want = 20 + (x * 215) / LRPT_MCU_PER_LINE; int got = px0[y][x][27];
        chk++; if (abs(got - want) > 12) bad++;
    }
    printf("   channel 0 ramp: %d of %d samples off by more than 12\n", bad, chk);
    lrpt_demo_stop(d); free(r);
    return !(full >= ROWS - 12 && bad * 20 <= chk);
}

int main(void)
{
    int fails = 0;
    fails += run(-1, 0);                 /* no noise */
    fails += run(10, 2750);              /* the default of `lrpt sim` */
    fails += run(8, -3000);
    puts(fails ? "lrpt_demo: FAILED" : "lrpt_demo: OK");
    return fails != 0;
}

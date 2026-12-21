/* test_display.c — display + touch drivers against fake hardware.
 *  1. Fake ILI9488: interprets CASET/PASET/RAMWR and 18-bpp pixel stream into
 *     a 480x320 image; checks our init sequence == stock 1.10d (emulated).
 *  2. Renders the bench screen (spectrum from synthetic IQ, waterfall, decodes)
 *     and writes host/bench_screen.ppm for visual inspection.
 *  3. Fake FT6336U register file: checks init writes, coordinate mapping,
 *     INT handling and the 5-px jitter filter (stock behaviour). */
#include "ili9488.h"
#include "ft6x36.h"
#include "gfx.h"
#include "spectrum.h"
#include "screen_bench.h"
#include "spec_fft.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- fake panel ---------------- */
static uint8_t fb[LCD_H][LCD_W][3];
static int cx0, cx1, cy0, cy1, px, py, in_ram, sub;
static uint8_t cur[3];
static int reset_level = 1, reset_pulses;
static struct { uint8_t cmd; uint8_t d[16]; int n; } cmdlog[64];
static int ncmd, pixels_written;

void lcd_bus_reset_pin(bool h) { if (reset_level && !h) reset_pulses++; reset_level = h; }
void lcd_bus_delay_ms(uint32_t ms) { (void)ms; }
void lcd_bus_cmd(uint8_t c, const uint8_t *d, size_t n)
{
    if (ncmd < 64 && c != 0x2A && c != 0x2B && c != 0x2C) { cmdlog[ncmd].cmd = c; cmdlog[ncmd].n = (int)n; memcpy(cmdlog[ncmd].d, d, n); ncmd++; }
    in_ram = 0;
    if (c == 0x2A) { cx0 = d[0] << 8 | d[1]; cx1 = d[2] << 8 | d[3]; }
    if (c == 0x2B) { cy0 = d[0] << 8 | d[1]; cy1 = d[2] << 8 | d[3]; }
    if (c == 0x2C) { in_ram = 1; px = cx0; py = cy0; sub = 0; }
}
void lcd_bus_pixels_begin(void) { if (!in_ram) { printf("FAIL: pixels without RAMWR\n"); exit(1); } }
void lcd_bus_pixels(const uint8_t *rgb, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        cur[sub++] = rgb[i];
        if (sub == 3) {
            sub = 0;
            if (py <= cy1 && px < LCD_W && py < LCD_H) { memcpy(fb[py][px], cur, 3); pixels_written++; }
            else { printf("FAIL: pixel outside window\n"); exit(1); }
            if (++px > cx1) { px = cx0; py++; }
        }
    }
}
void lcd_bus_pixels_end(void) { if (sub) { printf("FAIL: partial pixel\n"); exit(1); } }

/* ---------------- fake FT6336U ---------------- */
static uint8_t treg[256];
static int tint_low, twrites[256], trst_seq[8], ntrst;
bool touch_i2c_read(uint8_t r, uint8_t *v) { *v = treg[r]; return true; }
bool touch_i2c_write(uint8_t r, uint8_t v) { treg[r] = v; twrites[r]++; return true; }
void touch_reset_pin(bool h) { if (ntrst < 8) trst_seq[ntrst++] = h; }
bool touch_int_pin(void) { return !tint_low; }
void touch_delay_ms(uint32_t ms) { (void)ms; }

static void set_touch(int panel_x, int panel_y, int npts)
{
    treg[0x02] = (uint8_t)npts;
    treg[0x03] = (uint8_t)(0x80 | (panel_x >> 8)); treg[0x04] = (uint8_t)panel_x;   /* event = contact */
    treg[0x05] = (uint8_t)(panel_y >> 8);          treg[0x06] = (uint8_t)panel_y;   /* touch id 0 */
    tint_low = npts > 0;
}

static void write_ppm(const char *path)
{
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", LCD_W, LCD_H);
    fwrite(fb, 1, sizeof fb, f);
    fclose(f);
}

int main(void)
{
    int fails = 0;
    /* 1. init sequence vs stock (from Unicorn emulation of stock 0x0801cbf8) */
    static const struct { uint8_t c; int n; uint8_t d[15]; } STOCK[] = {
        {0xE0,15,{0x00,0x03,0x09,0x08,0x16,0x0a,0x3f,0x78,0x4c,0x09,0x0a,0x08,0x16,0x1a,0x0f}},
        {0xE1,15,{0x00,0x16,0x19,0x03,0x0f,0x05,0x32,0x45,0x46,0x04,0x0e,0x0d,0x35,0x37,0x0f}},
        {0x0E,1,{0x0e}},{0xC0,2,{0x17,0x15}},{0xC1,1,{0x41}},{0xC5,3,{0x00,0x12,0x80}},{0x36,1,{0x28}},
        {0x3A,1,{0x66}},{0xB0,1,{0x81}},{0xB1,2,{0xa0,0x1f}},{0xB4,1,{0x02}},{0xB6,2,{0x02,0x02}},
        {0xE9,1,{0x00}},{0xF7,4,{0xa9,0x51,0x2c,0x82}},{0x11,0,{0}},{0x29,0,{0}} };
    ili9488_init();
    int nst = (int)(sizeof STOCK / sizeof STOCK[0]);
    int bad = ncmd != nst;
    for (int i = 0; i < nst && !bad; ++i)
        bad |= cmdlog[i].cmd != STOCK[i].c || cmdlog[i].n != STOCK[i].n || memcmp(cmdlog[i].d, STOCK[i].d, STOCK[i].n);
    printf("%s ILI9488 init sequence == stock 1.10d (%d commands), reset pulses %d\n", bad ? "FAIL" : "OK  ", ncmd, reset_pulses);
    fails += bad || reset_pulses != 1;

    /* 2. render the bench screen */
    gfx_init();
    screen_init();
    screen_freq(14074000);
    screen_mode_step("USB", 100);
    screen_smeter(-81.0f);
    screen_clock(12LL * 3600000 + 30 * 60000 + 15000, 2);
    screen_status("ZOOM x1  VOL 48  FT8  touch 123,45");
    static spec_t sp; spec_init(&sp);
    spec_fft_init();
    static int16_t iq[SPEC_FFT_N * 2];
    srand(3);
    for (int row = 0; row < WF_ROWS + 10; ++row) {
        for (int k = 0; k < SPEC_FFT_N; ++k) {
            double I = 0, Q = 0;
            const double tones[][2] = { {12000 + 1500, 0.02}, {-30000, 0.2}, {45000, 0.05}, {12000 + 600 + 50 * sin(row / 5.0), 0.01} };
            for (unsigned t = 0; t < 4; ++t) {
                double ph = 2 * M_PI * tones[t][0] * (k + row * SPEC_FFT_N) / 160000.0;
                I += tones[t][1] * cos(ph); Q += tones[t][1] * sin(ph);
            }
            I += 0.0005 * ((rand() % 2001) - 1000) / 1000.0; Q += 0.0005 * ((rand() % 2001) - 1000) / 1000.0;
            iq[2 * k] = (int16_t)(Q * 32767); iq[2 * k + 1] = (int16_t)(I * 32767);
        }
        float col[SPEC_COLS]; spec_fft_columns(iq, 0, 0, 1, 0.0f, col);
        spec_push(&sp, col);
    }
    sp.marker_x = 240 + (int)lroundf(12000 / spec_fft_hz_per_col(1));
    pixels_written = 0;
    screen_spectrum(&sp);
    int spec_px = pixels_written;
    screen_decode("123000 -12 +0.2 1000 ~ CQ K1ABC FN42");
    screen_decode("123000 -17 +0.3 1500 ~ W9XYZ K1ABC -11");
    screen_decode("123000  -6 +0.1  600 ~ K1ABC W9XYZ RR73");
    write_ppm("bench_screen.ppm");
    printf("%s spectrum+waterfall = %d pixels (480x180 expected)\n", spec_px == 480 * 180 ? "OK  " : "FAIL", spec_px);
    fails += spec_px != 480 * 180;
    /* the strong -30 kHz carrier must show as the tallest column near x = 240 - 90 */
    int best = 0; for (int i = 1; i < 480; ++i) if (sp.avg_db[i] > sp.avg_db[best]) best = i;
    printf("%s strongest spectrum column x=%d (expect ~150 for -30 kHz)\n", abs(best - 150) <= 1 ? "OK  " : "FAIL", best);
    fails += abs(best - 150) > 1;

    /* zoom: a +15 kHz tone must sit at 240 + 15000/(333/zoom) columns */
    for (int z = 1; z <= 4; z *= 2) {
        for (int k = 0; k < SPEC_FFT_N; ++k) {
            double ph = 2 * M_PI * 15000.0 * k / 160000.0;
            iq[2 * k] = (int16_t)(0.3 * sin(ph) * 32767); iq[2 * k + 1] = (int16_t)(0.3 * cos(ph) * 32767);
        }
        float col[SPEC_COLS]; spec_fft_columns(iq, 0, 0, z, 0.0f, col);
        int bx = 0; for (int i = 1; i < SPEC_COLS; ++i) if (col[i] > col[bx]) bx = i;
        int want = 240 + (int)lroundf(15000.0f / spec_fft_hz_per_col(z));
        printf("%s zoom x%d: +15 kHz tone at column %d (expect %d), peak %.1f dBFS\n", abs(bx - want) <= 1 ? "OK  " : "FAIL", z, bx, want, col[bx]);
        fails += abs(bx - want) > 1;
        /* centred on the dial (12 kHz above the LO, as the firmware tunes): the tone at
         * the dial must be in the middle column at every zoom */
        float cc[SPEC_COLS]; spec_fft_columns(iq, 0, 0, z, 15000.0f, cc);
        int cx = 0; for (int i = 1; i < SPEC_COLS; ++i) if (cc[i] > cc[cx]) cx = i;
        int nodata = 0; for (int i = 0; i < SPEC_COLS; ++i) nodata += cc[i] == SPEC_NO_DATA_DB;
        int want_nd = z == 1 ? (int)lroundf(15000.0f / spec_fft_hz_per_col(1)) : 0;   /* x1: the far edge is past +80 kHz */
        bool ok = abs(cx - 240) <= 1 && abs(nodata - want_nd) <= 1;
        printf("%s zoom x%d centred on +15 kHz: tone at column %d (expect 240), %d no-data columns (expect %d)\n",
               ok ? "OK  " : "FAIL", z, cx, nodata, want_nd);
        fails += !ok;
    }
    int hits_ok = screen_hit(400, 10) == HIT_CLOCK && screen_hit(300, 30) == HIT_SMETER &&
                  screen_hit(100, 100) == HIT_SPECTRUM && screen_hit(100, 250) == HIT_TEXT && screen_hit(100, 10) == HIT_NONE;
    printf("%s tap regions (clock / S-meter / spectrum / text)\n", hits_ok ? "OK  " : "FAIL");
    fails += !hits_ok;

    /* 3. touch */
    treg[0xA3] = 0x64;
    uint8_t id = ft6x36_init();
    int wr_ok = id == 0x64 && treg[0x86] == 1 && treg[0x87] == 2 && treg[0x89] == 0x1e && treg[0x88] == 4 && treg[0xA5] == 1 && treg[0xA4] == 0;
    int rst_ok = ntrst == 3 && trst_seq[0] == 1 && trst_seq[1] == 0 && trst_seq[2] == 1;
    printf("%s FT6336U init: id 0x%02x, register writes as stock, reset sequence %s\n", wr_ok && rst_ok ? "OK  " : "FAIL", id, rst_ok ? "ok" : "BAD");
    fails += !(wr_ok && rst_ok);
    touch_t t;
    set_touch(0, 0, 0);
    bool d0 = ft6x36_poll(&t);
    set_touch(300 - 45, 123, 1);              /* panel X=255 -> screen y 65; panel Y=123 -> screen x 123 */
    ft6x36_poll(&t);
    int map_ok = !d0 && t.down && t.x == 123 && t.y == 65;
    set_touch(300 - 45 - 3, 126, 1);          /* moved 3 px: filtered */
    ft6x36_poll(&t);
    int jit_ok = t.x == 123 && t.y == 65;
    set_touch(300 - 45 - 20, 200, 1);
    ft6x36_poll(&t);
    jit_ok &= t.x == 200 && t.y == 85;
    printf("%s touch mapping x=Y, y=320-X (got %d,%d), INT idle -> no touch, jitter filter %s\n",
           map_ok ? "OK  " : "FAIL", t.x, t.y, jit_ok ? "ok" : "BAD");
    fails += !(map_ok && jit_ok);

    printf(fails ? "FAILED\n" : "PASSED\n");
    return fails;
}

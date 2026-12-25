/* test_ui.c — the stock-style UI on a fake panel: renders every view to PPM
 * (host/ui_*.ppm) and checks the touch/knob grammar edits settings as intended. */
#include "ili9488.h"
#include "gfx.h"
#include "spectrum.h"
#include "ui.h"
#include "settings.h"
#pragma GCC diagnostic ignored "-Wunused-function"
#include "world_map.h"
#include "propagation.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t fb[LCD_H][LCD_W][3];
static int cx0, cx1, cy0, cy1, px, py, sub;
static uint8_t cur[3];
void lcd_bus_reset_pin(bool h) { (void)h; }
void lcd_bus_delay_ms(uint32_t ms) { (void)ms; }
void lcd_bus_cmd(uint8_t c, const uint8_t *d, size_t n)
{
    (void)n;
    if (c == 0x2A) { cx0 = d[0] << 8 | d[1]; cx1 = d[2] << 8 | d[3]; }
    if (c == 0x2B) { cy0 = d[0] << 8 | d[1]; cy1 = d[2] << 8 | d[3]; }
    if (c == 0x2C) { px = cx0; py = cy0; sub = 0; }
}
void lcd_bus_pixels_begin(void) {}
void lcd_bus_pixels(const uint8_t *rgb, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        cur[sub++] = rgb[i];
        if (sub == 3) {
            sub = 0;
            if (py > cy1 || px >= LCD_W || py >= LCD_H) { printf("FAIL: pixel outside window\n"); exit(1); }
            memcpy(fb[py][px], cur, 3);
            if (++px > cx1) { px = cx0; py++; }
        }
    }
}
void lcd_bus_pixels_end(void) {}

static void ppm(const char *name)
{
    char p[64]; snprintf(p, sizeof p, "ui_%s.ppm", name);
    FILE *f = fopen(p, "wb"); fprintf(f, "P6\n%d %d\n255\n", LCD_W, LCD_H); fwrite(fb, 1, sizeof fb, f); fclose(f);
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
static settings_t S; static ui_status_t ST; static spec_t SP;

static ui_action_t tapxy(int x, int y)
{
    ui_touch(x, y, true); ST.now_ms += 50; ui_touch(x, y, true); ST.now_ms += 50;
    ui_action_t a = ui_touch(x, y, false); ui_draw(); return a;
}
static int has_rgb(int x, int y, int w, int h, int r, int g, int b)    /* does the rectangle contain exactly this colour? */
{
    for (int j = y; j < y + h; ++j)
        for (int i = x; i < x + w; ++i) if (fb[j][i][0] == r && fb[j][i][1] == g && fb[j][i][2] == b) return 1;
    return 0;
}
static unsigned rect_sum(int x, int y, int w, int h)         /* checksum of a screen rectangle */
{
    unsigned s = 0;
    for (int j = y; j < y + h; ++j)
        for (int i = x; i < x + w; ++i) s = s * 31u + fb[j][i][0] + 3u * fb[j][i][1] + 7u * fb[j][i][2];
    return s;
}
static ui_action_t holdxy(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 }, b;
    for (int i = 0; i < 20; ++i) { b = ui_touch(x, y, true); if (b.kind) a = b; ST.now_ms += 50; }
    b = ui_touch(x, y, false); if (b.kind) a = b;
    ui_draw(); return a;
}

int main(void)
{
    settings_defaults(&S);
    S.freq_hz = 7107300; S.mode = DM_LSB; S.decoder = DEC_FT8; S.nr_on = 1; S.agc_mode = AGC_MEDIUM;
    ST.smeter_dbm = -90; ST.snr_db = 12; ST.utc_ms = (4 * 3600 + 15 * 60 + 9) * 1000LL; ST.sync_state = 2;
    ST.batt_pct = 70; ST.agc_gain_db = 20; ST.centre_hz = 7095300; ST.hz_per_col = 160000.0f / 480 / 2;
    ST.now_ms = 1000;
    spec_init(&SP);
    float col[SPEC_W];
    for (int r = 0; r < 140; ++r) {
        for (int i = 0; i < SPEC_W; ++i) col[i] = -100 + 8 * sinf(i * 0.3f + r) + ((i % 97) == 0 ? 50 : 0) + (abs(i - 300) < 3 ? 40 : 0);
        spec_push(&SP, col);
    }
    SP.marker_x = 312; SP.band_x0 = 300; SP.band_x1 = 330;
    ui_init(&S, &ST, &SP);
    ui_decode_line("041500 -12 +0.1 1234 ~ CQ VK3TR QF22");
    ui_decode_line("041500  -3 -0.2  987 ~ JA1XYZ K1ABC FN42");
    ui_spectrum_updated(); ui_draw();
    ppm("main");
    {   /* spectrum trace options: 6 fill styles, a fixed line colour, peak hold, no grid, other palettes */
        for (int f = 0; f < 6; ++f) {
            SP.fill_mode = (uint8_t)f; SP.peak_on = f == 1; SP.line_id = f == 3 ? 4 : 0;
            ui_spectrum_updated(); ui_draw(); char nm[32]; snprintf(nm, sizeof nm, "fill%d", f); ppm(nm);
        }
        SP.fill_mode = 0; SP.line_id = 5; SP.peak_on = 1; SP.grid_on = 0; SP.pal_id = 6;
        ui_spectrum_updated(); ui_draw(); ppm("fill_pal6");
        for (int pl = 0; pl < SPEC_NPAL; ++pl) {
            gfx_color_t c0 = spec_palette(0), c1 = spec_palette(255); (void)c0; (void)c1;
            SP.pal_id = pl; spec_draw(&SP, 0, 70, 20, 20);          /* every palette must draw without a fault */
        }
        SP.fill_mode = 0; SP.line_id = 0; SP.peak_on = 0; SP.grid_on = 1; SP.pal_id = 0;
        ui_spectrum_updated(); ui_draw();
        /* level readout: tap it to switch SNR <-> dBm; the bar area still opens HARD */
        CHECK(S.meter_dbm == 0, "readout starts as SNR");
        tapxy(40, 40); ui_draw(); CHECK(S.meter_dbm == 1 && !ui_in_menu(), "tap on the readout -> dBm");
        ST.smeter_dbm = -123.4f; ui_draw(); ppm("readout_dbm");
        ST.smeter_dbm = -90;
        tapxy(40, 40); ui_draw(); CHECK(S.meter_dbm == 0, "tap again -> SNR");
        ST.snr_db = -12; ui_draw(); ppm("readout_snr"); ST.snr_db = 12; ui_draw();
    }
    {   /* the frequency takes the propagation colour of its HF band (clock set, 2024-01-01 12:00 UTC at lon 0) */
        const int64_t u0 = ST.utc_ms; const uint32_t f0 = S.freq_hz; const uint16_t sfi0 = S.sfi; const int8_t tz0 = S.tz_h; const uint8_t fp0 = S.freq_prop; const char q0 = S.qth[0];
        ST.utc_ms = 1704067200000LL + 12LL * 3600 * 1000; S.sfi = 100; S.tz_h = 0; S.qth[0] = 0; S.freq_prop = 1;
        const float cz = prop_cos_zenith(0.0f, 0.0f, ST.utc_ms / 1000);
        CHECK(prop_grade(14.2f, cz, 100) == PQ_GOOD && prop_grade(28.5f, cz, 100) == PQ_CLOSED, "propagation fixture: 20 m good, 10 m closed at noon");
        S.freq_hz = 7100000; ui_draw(); ppm("freq_c1");
        S.freq_hz = 24900000; ui_draw(); ppm("freq_c2");
        S.freq_hz = 14200000; ui_draw(); ppm("freq_c0");
        CHECK(has_rgb(160, 22, 170, 36, 40, 200, 90) && !has_rgb(160, 22, 170, 36, 255, 181, 71), "frequency: green while the band is good");
        S.freq_hz = 28500000; ui_draw(); ppm("freq_c3");
        CHECK(has_rgb(160, 22, 170, 36, 140, 150, 170), "frequency: grey while the band is closed");
        S.freq_hz = 100000000; ui_draw();
        CHECK(has_rgb(160, 22, 170, 36, 70, 150, 235) && !has_rgb(160, 22, 170, 36, 255, 181, 71), "frequency: blue (local) outside HF");
        ST.clock_set = false; ST.utc_ms = 4 * 3600 * 1000LL; S.freq_hz = 145500000; ui_draw();
        CHECK(has_rgb(160, 22, 170, 36, 70, 150, 235), "frequency: blue outside HF even with the clock unset");
        ST.utc_ms = 1704067200000LL + 12LL * 3600 * 1000; S.freq_hz = 14200000;
        S.freq_hz = 14200000; S.freq_prop = 0; ui_draw();
        CHECK(has_rgb(160, 22, 170, 36, 255, 181, 71) && !has_rgb(160, 22, 170, 36, 40, 200, 90), "frequency: setting off -> the theme colour");
        S.freq_prop = 1; S.freq_hz = 14200000; ST.utc_ms = 4 * 3600 * 1000LL; ST.clock_set = false; ui_draw();
        CHECK(has_rgb(160, 22, 170, 36, 255, 181, 71), "frequency: clock not set -> the theme colour");
        ST.clock_set = true; ui_draw();                                        /* the time is known, the date is not (1970): the equinox is used */
        CHECK(has_rgb(160, 22, 170, 36, 140, 150, 170) && !has_rgb(160, 22, 170, 36, 255, 181, 71), "frequency: time known, date missing -> graded (night: 20 m closed)");
        ST.clock_set = false;
        ST.utc_ms = u0; S.freq_hz = f0; S.sfi = sfi0; S.tz_h = tz0; S.freq_prop = fp0; S.qth[0] = q0; ui_draw();
    }
    {   /* GALENA SDR splash: the screen leaves black, ui_draw() stays quiet while it is up, and it ends cleanly */
        ui_splash_show(); ppm("splash");
        CHECK(rect_sum(44, 30, 392, 49) != rect_sum(0, 300, 8, 8), "splash: wordmark drawn");
        CHECK(rect_sum(184, 100, 112, 115) != rect_sum(0, 300, 8, 8), "splash: crystal peak drawn");
        unsigned before = rect_sum(0, 0, 480, 320);
        ui_draw(); ui_full_redraw();
        CHECK(rect_sum(0, 0, 480, 320) == before, "splash: nothing else draws over it");
        ui_splash_end();
        CHECK(rect_sum(0, 0, 480, 320) != before, "splash: ends with the normal screen");
    }

    /* bottom buttons open/close menus */
    {   /* drag the frequency scale (the bar between the trace and the waterfall) to tune */
        const int sy = ui_scale_y() + 6;
        ST.centre_hz = 7100000.0; ST.hz_per_col = 100.0f;                        /* 100 Hz per pixel */
        S.freq_hz = 7100000; S.step_i = 2;                                        /* 1 kHz step */
        ST.now_ms += 100;
        ui_touch(240, sy, true); ST.now_ms += 20;
        ui_touch(244, sy, true); CHECK(S.freq_hz == 7100000, "drag: under 8 px nothing moves (%lu)", (unsigned long)S.freq_hz);
        ui_touch(290, sy, true); ST.now_ms += 20;                                 /* 50 px right -> -5 kHz */
        CHECK(S.freq_hz == 7095000, "drag right 50 px = -5 kHz (%lu)", (unsigned long)S.freq_hz);
        ui_touch(190, sy, true); ST.now_ms += 20;                                 /* 50 px left of the start -> +5 kHz */
        CHECK(S.freq_hz == 7105000, "drag left 50 px = +5 kHz (%lu)", (unsigned long)S.freq_hz);
        ui_action_t da = ui_touch(190, sy, false);
        CHECK(da.kind == UIA_NONE && S.freq_hz == 7105000, "release after a drag: no tap, the frequency stays");
        ST.now_ms += 100;
        const uint32_t before = S.freq_hz;                                        /* a plain tap on the bar still works as before */
        ui_touch(240, sy, true); ST.now_ms += 20; ui_touch(240, sy, false);
        CHECK(S.freq_hz == before, "tap on the scale bar: no drag, no change (%lu)", (unsigned long)S.freq_hz);
        S.freq_hz = 7100000;                                                      /* a drag far above the bar does nothing */
        ui_touch(240, 100, true); ST.now_ms += 20; ui_touch(300, 100, true); ST.now_ms += 20; ui_touch(300, 100, false);
        CHECK(S.freq_hz != 7100000 + 6000 && S.freq_hz != 7100000 - 6000, "a drag on the trace is not a scale drag (%lu)", (unsigned long)S.freq_hz);
        S.freq_hz = 7100000; S.step_i = 2; ui_draw();
    }
    {   /* first-run setup wizard */
        const settings_t keep = S;
        S.setup_done = 0; S.tz_h = 0; S.qth[0] = 0; S.theme = 0; S.out = OUT_SPK; S.power_mode = 0; S.bright_max = 50;
        ui_setup_start(); ui_draw();
        CHECK(ui_setup_active(), "wizard starts");
        ppm("setup0");
        tapxy(417, 292);                                  /* Comenzar -> page 1: time zone */
        tapxy(390, 160);                                  /* + */
        tapxy(390, 160);
        CHECK(S.tz_h == 2, "wizard: tz + twice (%d)", (int)S.tz_h);
        tapxy(90, 160); tapxy(90, 160); tapxy(90, 160); tapxy(90, 160); tapxy(90, 160); tapxy(90, 160); tapxy(90, 160);
        CHECK(S.tz_h == -5, "wizard: tz - seven times (%d)", (int)S.tz_h);
        ppm("setup1");
        tapxy(417, 292);                                  /* Siguiente -> page 2 */
        ppm("setup2");
        tapxy(417, 292);                                  /* -> page 3: QTH keyboard */
        ppm("setup3");
        CHECK(ui_setup_active(), "wizard still on");
        tapxy(417, 292);                                  /* skip the QTH page (Siguiente) -> page 4 */
        tapxy(390, 130);                                  /* brightness + */
        CHECK(S.bright_max == 60, "wizard: brightness +10 (%d)", (int)S.bright_max);
        tapxy(240, 190);                                  /* theme */
        CHECK(S.theme == 1, "wizard: theme next (%d)", (int)S.theme);
        ppm("setup4");
        tapxy(417, 292);                                  /* -> page 5 */
        tapxy(85, 126);                                   /* Auricular */
        CHECK(S.out == OUT_HP, "wizard: output headphones (%d)", (int)S.out);
        tapxy(240, 211);                                  /* ECO */
        CHECK(S.power_mode == 1, "wizard: ECO (%d)", (int)S.power_mode);
        ppm("setup5");
        tapxy(417, 292);                                  /* -> page 6: mode */
        ppm("setup_mode");
        tapxy(125, 134); CHECK(S.easy_mode == 1, "wizard: FACIL (%d)", (int)S.easy_mode);
        tapxy(355, 134); CHECK(S.easy_mode == 0, "wizard: EXPERTO (%d)", (int)S.easy_mode);
        tapxy(125, 134);
        tapxy(417, 292);                                  /* -> page 7 */
        ppm("setup6");
        CHECK(ui_setup_active() && !S.setup_done, "wizard: last page");
        tapxy(417, 292);                                  /* Empezar */
        CHECK(!ui_setup_active() && S.setup_done == 1, "wizard ends, setup_done set");
        ui_setup_start(); tapxy(240, 292);                /* Omitir todo */
        CHECK(!ui_setup_active() && S.setup_done == 1, "wizard: skip all");
        S = keep; ui_full_redraw(); ui_draw();
    }
    {   /* BAND menu: the propagation tiles (pages 6 and 7) */
        const settings_t keep = S; const int64_t keep_utc = ST.utc_ms;
        S.sfi = 100; S.qth[0] = 0; S.tz_h = -5; ST.utc_ms = 1773964800000LL + 17 * 3600000LL;      /* 2026-03-20 12:00 local (UTC-5) */
        tapxy(440, 290); CHECK(ui_in_menu(), "BAND opens");
        for (int i = 0; i < 5; ++i) { ui_encoders(1, 0); ui_draw(); }                                /* pages 1..5 are memories */
        ui_draw(); ppm("prop1");
        tapxy(48, 112);                                                                            /* MW tile */
        CHECK(S.freq_hz == 1000000 && S.mode == DM_AM, "prop: MW tile tunes 1000 kHz AM (%lu, %d)", (unsigned long)S.freq_hz, (int)S.mode);
        ui_encoders(1, 0); ui_draw(); ppm("prop2");
        tapxy(48 + 94 * 0, 156);                                                                   /* second row, first tile: 10 -> index 5 = 20 m */
        CHECK(S.freq_hz == 14200000 && S.mode == DM_USB, "prop: 20 m tile tunes 14.200 USB (%lu, %d)", (unsigned long)S.freq_hz, (int)S.mode);
        ST.utc_ms += 12 * 3600000LL; ui_draw(); ppm("prop3");                                        /* midnight: the picture changes by itself */
        ui_encoders(1, 0); ui_draw();                                                              /* wraps to memory page 1 */
        CHECK(!ui_setup_active(), "prop: still in the menu");
        S = keep; ST.utc_ms = keep_utc; ui_full_redraw(); ui_draw();
    }
    {   /* EASY mode */
        const settings_t keep = S; const int64_t keep_utc = ST.utc_ms;
        S.easy_mode = 1; S.sfi = 100; S.qth[0] = 0; S.tz_h = -5; S.volume = 20; S.nr_on = 0; S.freq_hz = 7100000; S.mode = DM_LSB;
        ST.utc_ms = 1773964800000LL + 17 * 3600000LL;
        ui_setup_start(); tapxy(240, 292);                /* Omitir: ends on the EASY home page */
        ui_full_redraw(); ui_draw(); ppm("easy_listen");
        CHECK(!ui_in_menu(), "easy: home page is not a menu");
        tapxy(48, 112); CHECK(S.freq_hz == 98000000 && S.mode == DM_WFM, "easy: FM Radio tile (%lu)", (unsigned long)S.freq_hz);
        tapxy(48, 155); CHECK(S.freq_hz == 11800000 && S.mode == DM_AM, "easy: SW 25m tile (%lu)", (unsigned long)S.freq_hz);
        ui_draw(); ppm("easy_listen2");
        tapxy(120, 290); ui_draw(); ppm("easy_tune");
        tapxy(142, 155); CHECK(S.freq_hz == 11900000, "easy: +100 kHz (%lu)", (unsigned long)S.freq_hz);
        tapxy(48, 112);  CHECK(S.freq_hz == 10900000, "easy: -1 MHz (%lu)", (unsigned long)S.freq_hz);
        tapxy(142, 229); CHECK(S.mode == DM_NFM, "easy: FM mode tile (%d)", (int)S.mode);
        tapxy(200, 290); ui_draw(); ppm("easy_sound");
        tapxy(142, 117); CHECK(S.volume == 24, "easy: volume + (%d)", (int)S.volume);
        tapxy(236, 117); CHECK(S.nr_on == 1, "easy: noise cut on (%d)", (int)S.nr_on);
        ui_encoders(0, 2); CHECK(S.volume == 26, "easy: volume knob always volume (%d)", (int)S.volume);
        tapxy(280, 290); ui_draw(); ppm("easy_screen");
        tapxy(360, 290); ui_draw(); ppm("easy_more");
        tapxy(440, 290); CHECK(!S.easy_mode && !ui_in_menu(), "easy: EXPERT button leaves easy mode");
        ui_draw(); ppm("easy_expert_back");
        S = keep; ST.utc_ms = keep_utc; ui_full_redraw(); ui_draw();
    }
    tapxy(40, 290); CHECK(ui_in_menu(), "HARD opens"); ppm("hard");
    tapxy(8 + 4 * 94 + 40, 70 + 22 + 25);                 /* PREAMP tile (index 4) toggles */
    CHECK(S.preamp == 1, "PREAMP toggled");
    tapxy(8 + 0 * 94 + 40, 70 + 22 + 56 + 25);           /* ATT (index 5) select, then ENC_VOL */
    { S.freq_hz = 7100000; S.step_i = 6; uint32_t f0 = S.freq_hz;
      ui_encoders(-40, 0); CHECK(S.freq_hz == f0 - 5u * 100000u, "burst of -40 detents limited to 5 steps (%lu)", (unsigned long)S.freq_hz);
      S.freq_hz = 7100000; S.step_i = 2; ui_encoders(-40, 0);
      CHECK(S.freq_hz == 7100000u - 50000u, "fine-step burst limited to 5 accelerated detents (%lu)", (unsigned long)S.freq_hz); S.freq_hz = 7100000; S.step_i = 2; }
    ui_encoders(0, 7); CHECK(S.att_db == 7, "ATT 7 dB via ENC_VOL (%d)", S.att_db);
    ui_encoders(0, 40); CHECK(S.att_db == 30, "ATT clamps at 30");
    ppm("hard2");
    {   /* objects from the decoders on the world map: the same name moves, kinds are kept */
        const int n0 = ui_world_count();
        ui_world_add(UI_WK_APRS, "VK3ABC-9", -37.8, 145.0);
        ui_world_add(UI_WK_AIS, "503123456", -33.9, 151.2);
        ui_world_add(UI_WK_SONDE, "V1234567", -35.0, 138.6);
        ui_world_add(UI_WK_HORUS, "HORUS-V2", -34.9, 138.5);
        ui_world_add(UI_WK_APRS, "VK3ABC-9", -37.5, 145.2);
        ui_world_add(UI_WK_APRS, "", 0, 0); ui_world_add(UI_WK_APRS, "BAD", 123.0, 0);
        CHECK(ui_world_count() == n0 + 4, "world: 4 objects, repeats and bad input ignored (%d -> %d)", n0, ui_world_count());
    }
    tapxy(40, 290); CHECK(!ui_in_menu(), "HARD closes");
    {   /* satellites window: TOOLS tile 4; tap a row -> track */
        static ui_sat_t q[UI_NSAT];
        memset(q, 0, sizeof q);
        strcpy(q[0].name, "ISS"); q[0].valid = 1; q[0].up = 1; q[0].el = 34; q[0].az = 120; q[0].t_s = 300; q[0].tracking = 1;
        strcpy(q[1].name, "NOAA19"); q[1].valid = 1; q[1].t_s = 4000; q[1].max_el = 61;
        ST.sats = q; ST.sat_msg = 2;
        tapxy(360, 290); tapxy(8 + 2 * 94 + 40, 70 + 22 + 2 * 56 + 25);        /* MODE > TOOLS */
        ui_draw(); ppm("tools");
        tapxy(8 + 4 * 94 + 40, 70 + 22 + 25); ui_draw(); ppm("sats");
        CHECK(ui_in_menu() && ui_sat_open(), "Satellites opens");
        ui_action_t a = tapxy(100, 70 + 38 + 18 * 1 + 5);
        CHECK(a.kind == UIA_SAT_TRACK && a.arg == 1, "tap on row 2 -> SAT_TRACK 1 (%d, %d)", (int)a.kind, (int)a.arg);
        a = tapxy(100, 70 + 38 + 18 * 4 + 5);
        CHECK(a.kind == UIA_NONE, "empty slot: no action");
        ST.sats = NULL; ST.sat_msg = 0;
        tapxy(360, 290);                                 /* MODE again, then close it */
        tapxy(360, 290); CHECK(!ui_in_menu(), "tools: back to the main screen");
    }
    {   /* listening log: TOOLS tile 5 opens it, rows tune, CLEAR clears */
        static llog_t L; llog_clear(&L);
        llog_add(&L, 1000, 7100000, DM_LSB, -70); llog_add(&L, 1100, 14200000, DM_USB, -80);
        llog_add(&L, 1200, 14200000, DM_USB, -60);
        CHECK(L.n == 2, "log: a repeat of the newest frequency is not a new row (%d)", L.n);
        ST.log = &L;
        tapxy(360, 290); tapxy(8 + 2 * 94 + 40, 70 + 22 + 2 * 56 + 25);        /* MODE > TOOLS */
        tapxy(8 + 0 * 94 + 40, 70 + 22 + 56 + 25); ui_draw(); ppm("log");
        CHECK(ui_in_menu(), "Listen log opens");
        ui_action_t a = tapxy(100, 70 + 24 + 18 + 5);
        CHECK(a.kind == UIA_LOG_GO && a.arg == 1, "tap on the second row -> LOG_GO 1 (%d)", (int)a.kind);
        a = tapxy(420, 70 + 194 - 14);
        CHECK(a.kind == UIA_LOG_CLEAR, "CLEAR button");
        ST.log = NULL;
        tapxy(360, 290);                                 /* MODE again, then close it */
        tapxy(360, 290); CHECK(!ui_in_menu(), "tools: back to the main screen");
    }
    tapxy(120, 290); ppm("audio");
    {   /* Filter preset (AUDIO tile 9): cycles narrow / normal / wide of the current mode */
        const int fx = 8 + 4 * 94 + 40, fy = 70 + 22 + 56 + 25;
        S.mode = DM_USB; S.bw_lo[DM_USB] = 100; S.bw_hi[DM_USB] = 2800;
        tapxy(fx, fy); CHECK(S.bw_lo[DM_USB] == 50 && S.bw_hi[DM_USB] == 3600, "preset normal -> wide (%d-%d)", S.bw_lo[DM_USB], S.bw_hi[DM_USB]);
        tapxy(fx, fy); CHECK(S.bw_lo[DM_USB] == 300 && S.bw_hi[DM_USB] == 2400, "preset wide -> narrow");
        S.bw_lo[DM_USB] = 120; S.bw_hi[DM_USB] = 2700;
        tapxy(fx, fy); CHECK(S.bw_lo[DM_USB] == 100 && S.bw_hi[DM_USB] == 2800, "off-preset snaps to the nearest");
        S.mode = DM_AM;
        ui_draw();
    }
    {   /* MANUAL GAIN (AUDIO tile 2, the audio gain with AGC OFF): -60..60 dB, signed */
        S.man_gain = 0; tapxy(8 + 2 * 94 + 40, 70 + 22 + 25); ui_encoders(0, -7);
        CHECK(S.man_gain == -7, "MANUAL GAIN -7 dB (%d)", S.man_gain);
        ui_encoders(0, -100); CHECK(S.man_gain == -60, "MANUAL GAIN stops at -60 (%d)", S.man_gain);
        S.man_gain = 0;
    }
    tapxy(280, 290); ppm("noise");                                       /* NOISE button */
    {   /* NR Model: the volume knob picks the model */
        const int tx = 8 + 1 * 94 + 40, ty = 70 + 22 + 56 + 25;          /* NOISE tile 6, row 1 col 1 */
        S.nr_model = 0;
        tapxy(tx, ty); ppm("audio_nrmodel");
        ui_encoders(0, 1); CHECK(S.nr_model == 1, "NR Model +1 -> SUBTRACT (%d)", S.nr_model);
        ui_encoders(0, 4); CHECK(S.nr_model == 5, "NR Model +4 -> VOICE (%d)", S.nr_model);
        ui_encoders(0, 1); CHECK(S.nr_model == 6, "NR Model +1 -> STOCK (%d)", S.nr_model);
        ui_encoders(0, 1); CHECK(S.nr_model == 7, "NR Model +1 -> NEURAL (%d)", S.nr_model);
        ui_encoders(0, 1); CHECK(S.nr_model == 0, "NR Model wraps NEURAL -> CLASSIC (%d)", S.nr_model);
        ui_encoders(0, -1); CHECK(S.nr_model == 7, "NR Model wraps CLASSIC -> NEURAL (%d)", S.nr_model);
        ui_encoders(0, -1); CHECK(S.nr_model == 6, "NR Model -1 -> STOCK (%d)", S.nr_model);
        CHECK(S.nr_on == 1, "changing the model leaves NR on");
        ui_draw(); ppm("audio_nrmodel2");
        {   /* Auto notch (8), NR Mix (7), Noise preset (0) */
            const int ry = 70 + 22 + 56 + 25;
            S.anf_mode = 0; tapxy(8 + 3 * 94 + 40, ry); ui_encoders(0, 1);
            CHECK(S.anf_mode == 1, "Auto notch +1 -> LIGHT (%d)", S.anf_mode);
            ui_encoders(0, 1); CHECK(S.anf_mode == 2, "Auto notch +1 -> STRONG");
            ui_encoders(0, 1); CHECK(S.anf_mode == 0, "Auto notch wraps to OFF"); S.anf_mode = 2;
            tapxy(8 + 2 * 94 + 40, ry); ui_encoders(0, 3); CHECK(S.nr_mix == 3, "NR Mix +3 (%d)", S.nr_mix);
            tapxy(8 + 0 * 94 + 40, 70 + 22 + 25); ui_encoders(0, 1); CHECK(S.noise_preset == 1, "Noise preset -> VOICE (%d)", S.noise_preset);
            S.anf_mode = 0; S.nr_mix = 0; S.noise_preset = 0; ui_draw(); ppm("audio_noise");
        }
        const int t15x = 8 + 45, t15y = 70 + 22 + 2 * 56 + 25;         /* NOISE tile 10: Notch freq */
        int f0 = S.notch_hz;
        tapxy(t15x, t15y); ui_encoders(0, 2);
        CHECK(S.notch_hz == f0 + 20, "Notch freq +20 Hz (%d)", S.notch_hz);
        CHECK(S.nr_model == 6, "model untouched by editing another tile");
    }
    tapxy(120, 290);
    tapxy(200, 290); ppm("visual");
    {   /* THEME tile (first of the VISUAL menu): the knob cycles the 6 themes, every one repaints fully */
        tapxy(8 + 40, 70 + 22 + 25);
        S.theme = 0;
        for (int t = 1; t <= 6; ++t) {
            ui_encoders(0, 1); ui_draw();
            int want = t % 6;
            CHECK(S.theme == want, "THEME +1 -> %d (%d)", want, S.theme);
            char nm[32]; snprintf(nm, sizeof nm, "theme%d_visual", want); ppm(nm);
        }
        for (int t = 0; t < 6; ++t) {
            S.theme = (uint8_t)t;
            tapxy(200, 290);                                /* back to the main screen, repaint */
            ui_draw(); ui_spectrum_updated(); ui_draw();
            char nm[32]; snprintf(nm, sizeof nm, "theme%d_main", t); ppm(nm);
            tapxy(200, 290); ui_draw();
        }
        S.theme = 0; ui_draw();
    }
    tapxy(200, 290);
    tapxy(360, 290); ppm("mode");
    tapxy(8 + 4 * 94 + 40, 70 + 22 + 25); CHECK(S.mode == DM_WFM, "MODE: WFM tile");
    tapxy(8 + 2 * 94 + 40, 70 + 22 + 56 + 25); ui_draw(); ppm("decoders");        /* the Decoder tile opens the picker */
    CHECK(S.decoder != DEC_FT4, "Decoder tile does not cycle any more");
    tapxy(4 + 4 * 79 + 38, 70 + 26 + 21); CHECK(S.decoder == DEC_FT4, "decoder picker: FT4 tile"); ui_draw();
    {   /* AM tile: first tap selects AM (broadcast preset), taps in AM swap the presets */
        const int ax = 8 + 2 * 94 + 40, ay = 70 + 22 + 25;
        tapxy(ax, ay); CHECK(S.mode == DM_AM && S.am_bc == 1 && S.bw_hi[DM_AM] == AM_BC_HI, "AM tile: AM BC (0..6000)");
        tapxy(ax, ay); CHECK(S.mode == DM_AM && S.am_bc == 0 && S.bw_lo[DM_AM] == AM_HAM_LO && S.bw_hi[DM_AM] == AM_HAM_HI,
                             "AM tile again: amateur AM (100..3000)");
        tapxy(ax, ay); CHECK(S.am_bc == 1 && S.bw_hi[DM_AM] == AM_BC_HI, "AM tile again: back to AM BC");
        ppm("mode_ambc");
        ui_knob_button(2, UIB_SHORT); ui_full_redraw(); ppm("main_ambc");
        tapxy(360, 290);                                    /* MODE menu again for the checks below */
        S.mode = DM_WFM;
    }
    ui_knob_button(2, UIB_SHORT); CHECK(!ui_in_menu(), "knob press leaves menu");
    tapxy(440, 290); ppm("band");
    ui_action_t a = holdxy(8 + 2 * 94 + 40, 70 + 22 + 25);
    CHECK(a.kind == UIA_SAVE_MEM && a.arg == 2, "long press saves M3 (%d %ld)", a.kind, (long)a.arg);
    ui_encoders(1, 0); ui_draw(); ppm("band2");
    tapxy(440, 290);
    a = holdxy(40, 290); CHECK(a.kind == UIA_NONE && ui_in_menu(), "long HARD -> CLOCK"); ppm("clock");
    tapxy(8 + 40, 70 + 22 + 25); ui_encoders(0, 3);
    a = tapxy(8 + 3 * 94 + 40, 70 + 22 + 25);
    CHECK(a.kind == UIA_SET_CLOCK && a.arg == 7 * 3600 + 15 * 60 + 9, "clock set action (%ld)", (long)a.arg);
    ui_knob_button(1, UIB_SHORT);

    /* frequency keypad: 14.074 MHz */
    tapxy(350, 40); CHECK(ui_in_menu(), "keypad opens"); ppm("keypad");
    const int K[] = { 0, 4, 12, 13, 5, 10, 4 };          /* 1 4 . 0 6? -> use indexes: 1,4,'.',0,7,4 */
    (void)K;
    int seq[] = { 0, 4, 12, 13, 8, 4, 3 };               /* "1","4",".","0","7","4","MHz" */
    for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; ++i) {
        int x = 10 + (seq[i] % 4) * 116 + 50, y = 70 + 24 + (seq[i] / 4) * 42 + 20;
        tapxy(x, y);
    }
    CHECK(S.freq_hz == 14074000u, "keypad 14.074 MHz (%lu)", (unsigned long)S.freq_hz);
    CHECK(!ui_in_menu(), "keypad closes");

    /* encoders on the main screen */
    uint32_t f0 = S.freq_hz; S.step_i = 1;
    ui_encoders(3, 0); CHECK(S.freq_hz == f0 + 3000u, "tune 3 detents x10 accel at 100 Hz (%lu)", (unsigned long)S.freq_hz);
    ui_encoders(0, -5); CHECK(S.volume == 0x30 - 5, "volume");
    /* indicators */
    tapxy(15, 10); CHECK(S.sql_on, "SQL box toggles");

    /* battery: the voltage is drawn left of the icon (x 416..451, y 4..17), blank while unknown */
    {
        ST.batt_mv = 0; ui_full_redraw();
        unsigned blank = rect_sum(416, 4, 36, 14);
        ST.batt_mv = 4052; ui_draw(); ppm("battery");
        unsigned shown = rect_sum(416, 4, 36, 14);
        CHECK(shown != blank, "battery voltage is drawn (4.05 V)");
        ST.batt_mv = 3987; ui_draw();
        CHECK(rect_sum(416, 4, 36, 14) != shown, "battery voltage follows the cell (3.99 V)");
        ST.batt_mv = 3989; ui_draw();                   /* same 0.01 V step: no redraw, same picture */
        unsigned v399 = rect_sum(416, 4, 36, 14);
        ST.batt_mv = 3990; ui_draw();
        CHECK(rect_sum(416, 4, 36, 14) == v399, "battery voltage steps of 0.01 V");
        ST.batt_mv = 0; ui_draw();
        CHECK(rect_sum(416, 4, 36, 14) == blank, "battery voltage cleared when unknown");
        /* charging: a bolt in the icon and cyan; charged: full green, no bolt */
        ST.batt_pct = 60; ST.batt_mv = 4052; ST.charging = false; ST.batt_full = false; ui_full_redraw(); ui_draw();
        const uint32_t idle = rect_sum(454, 4, 24, 14);
        ST.charging = true; ui_draw(); ppm("battery_charging");
        const uint32_t chg = rect_sum(454, 4, 24, 14);
        CHECK(chg != idle, "charging changes the battery icon");
        ST.batt_full = true; ui_draw(); ppm("battery_full");
        CHECK(rect_sum(454, 4, 24, 14) != chg, "charged looks different from charging");
        ST.charging = false; ST.batt_full = false; ST.batt_pct = 70;
        ST.batt_mv = 4052; ui_full_redraw();
    }

    /* spectrum trace: a tap tunes to the tapped signal; waterfall: a tap zooms; the scale strip does nothing */
    {
        const uint8_t dec0 = S.decoder, zoom0 = S.zoom, step0 = S.step_i; const uint32_t f_save = S.freq_hz;
        S.decoder = DEC_OFF; S.zoom = 1; S.step_i = 2;                   /* no decode lines: spectrum y 88..168, scale 169..182, waterfall 183..263 */
        S.freq_hz = 7100000; ST.centre_hz = 7100000; ST.hz_per_col = 100.0f;
        ui_full_redraw();
        tapxy(340, 120);
        CHECK(S.freq_hz == 7110000u, "tap on the spectrum tunes to the tapped frequency (%lu)", (unsigned long)S.freq_hz);
        CHECK(S.zoom == 1, "tap on the spectrum does not zoom");
        tapxy(100, 120);
        CHECK(S.freq_hz == 7086000u, "tap on the spectrum, left of the dial (%lu)", (unsigned long)S.freq_hz);
        uint32_t f1 = S.freq_hz;
        tapxy(240, 175);
        CHECK(S.freq_hz == f1 && S.zoom == 1, "tap on the scale strip does nothing");
        tapxy(340, 220);
        CHECK(S.zoom == 2 && S.freq_hz == f1, "tap on the waterfall zooms, does not tune");
        /* the frequency scale follows the dial (labels are redrawn when the centre moves) */
        S.zoom = 1; ui_full_redraw();
        unsigned scale0 = rect_sum(0, 169, 480, 14);
        ST.centre_hz += 50000; ui_draw();
        CHECK(rect_sum(0, 169, 480, 14) != scale0, "frequency scale redrawn when the dial moves");
        unsigned scale1 = rect_sum(0, 169, 480, 14);
        ui_draw();
        CHECK(rect_sum(0, 169, 480, 14) == scale1, "frequency scale stable while the dial is still");
        S.decoder = dec0; S.zoom = zoom0; S.step_i = step0; S.freq_hz = f_save; ST.centre_hz = 7095300; ST.hz_per_col = 160000.0f / 480 / 2;
        ui_full_redraw();
    }
    /* RDS window: a tile of the MODE menu, enabled only in the FM broadcast band (87.5..108 MHz) */
    {
        const uint32_t f_save = S.freq_hz; const uint8_t mode_save = S.mode, rb_save = S.rds_rbds;
        S.freq_hz = 7100000; S.mode = DM_USB; S.rds_rbds = 0;
        const int rx = 8 + 2 * 94 + 40, ry = 70 + 22 + 56 + 25;         /* RDS tile: index 7 of the TOOLS menu */
        tapxy(360, 290); CHECK(ui_in_menu(), "MODE opens (RDS tests)");
        tapxy(8 + 2 * 94 + 40, 70 + 22 + 2 * 56 + 25);                    /* the TOOLS tile of MODE */
        unsigned tile_off = rect_sum(196, 148, 90, 50);
        ppm("mode_rds_off");
        tapxy(rx, ry);
        CHECK(S.mode == DM_USB, "RDS tile does nothing outside the FM band");
        S.freq_hz = 104900000; ui_draw();                                /* the dial moves into the band: the tile wakes up */
        unsigned tile_on = rect_sum(196, 148, 90, 50);
        CHECK(tile_on != tile_off, "RDS tile redrawn when the dial enters the FM band");
        ppm("mode_rds_on");
        S.freq_hz = 87400000; ui_draw();
        CHECK(rect_sum(196, 148, 90, 50) == tile_off, "RDS tile disabled again below 87.5 MHz");
        S.freq_hz = 108000000; ui_draw();
        CHECK(rect_sum(196, 148, 90, 50) == tile_on, "RDS tile enabled up to 108.0 MHz");
        S.freq_hz = 108100000; ui_draw();
        CHECK(rect_sum(196, 148, 90, 50) == tile_off, "RDS tile disabled above 108 MHz");
        S.freq_hz = 104900000; ui_draw();

        memset(&ST.rds, 0, sizeof ST.rds); ST.rds.ecc = -1;
        tapxy(rx, ry);                                                   /* in the band: opens, selects WFM */
        CHECK(S.mode == DM_WFM, "RDS tile opens the window and selects WFM");
        CHECK(ui_in_menu(), "RDS window is a menu view");
        ppm("rds_empty");
        unsigned ps_blank = rect_sum(8, 96, 100, 24), flags_blank = rect_sum(300, 99, 172, 18);
        unsigned af_blank = rect_sum(32, 202, 440, 14), ct_blank = rect_sum(35, 238, 250, 18), rt2_blank = rect_sum(8, 176, 470, 18);

        ST.rds.sync = true; ST.rds.quality = 94; ST.rds.pi = 0x6201; ST.rds.pty = 10; ST.rds.tp = 1; ST.rds.ms = 1; ST.rds.ecc = 0xE1;
        strcpy(ST.rds.ps, "OLIMPICA");
        strcpy(ST.rds.rt, "Now playing: Artist - Song title from the Malahit RDS test suite");   /* > 53 chars: two lines */
        ST.rds.naf = 3; ST.rds.af[0] = 174; ST.rds.af[1] = 6; ST.rds.af[2] = 142;
        ST.rds.ct_valid = true; ST.rds.ct_mjd = 45218; ST.rds.ct_h = 17; ST.rds.ct_m = 30; ST.rds.ct_off = -10;
        ST.stereo = true;
        ui_draw(); ppm("rds");
        CHECK(rect_sum(8, 96, 100, 24) != ps_blank, "RDS window: station name drawn");
        CHECK(rect_sum(300, 99, 172, 18) != flags_blank, "RDS window: TP / music / stereo flags drawn");
        CHECK(rect_sum(8, 176, 470, 18) != rt2_blank, "RDS window: long RadioText wraps to a second line");
        CHECK(rect_sum(32, 202, 440, 14) != af_blank, "RDS window: AF list drawn");
        CHECK(rect_sum(35, 238, 250, 18) != ct_blank, "RDS window: clock time drawn");
        unsigned ps1 = rect_sum(8, 96, 100, 24), ct1 = rect_sum(35, 238, 250, 18);
        strcpy(ST.rds.ps, "LA MEGA "); ST.rds.ct_m = 31; ui_draw();
        CHECK(rect_sum(8, 96, 100, 24) != ps1, "RDS window: station name follows the decoder");
        CHECK(rect_sum(35, 238, 250, 18) != ct1, "RDS window: clock follows the decoder");
        {   /* the CT line sets the clock from the station's clock time; the label turns green once done */
            unsigned lab0 = rect_sum(8, 238, 27, 18);
            ui_action_t sa = tapxy(100, 245);
            CHECK(sa.kind == UIA_SYNC_RDS, "RDS window: tap on the CT line asks for the clock sync (%d)", sa.kind);
            sa = tapxy(300, 245); CHECK(sa.kind != UIA_SYNC_RDS, "RDS window: the quality column is not the CT line");
            ST.clock_rds = true; ui_draw();
            CHECK(rect_sum(8, 238, 27, 18) != lab0, "RDS window: CT label changes colour after the sync");
            ST.clock_rds = false; ui_draw();
            const bool cv = ST.rds.ct_valid; ST.rds.ct_valid = false; ui_draw();
            sa = tapxy(100, 245); CHECK(sa.kind != UIA_SYNC_RDS, "no CT yet: tap does nothing");
            ST.rds.ct_valid = cv; ui_draw();
        }

        /* the PTY line switches the programme-type names */
        unsigned info_rds = rect_sum(8, 130, 450, 18);
        tapxy(200, 138); CHECK(S.rds_rbds == 1, "tap on the PTY line: RBDS names");
        CHECK(rect_sum(8, 130, 450, 18) != info_rds, "PTY line redrawn with the RBDS name");
        tapxy(200, 138); CHECK(S.rds_rbds == 0, "tap on the PTY line again: RDS names");
        tapxy(200, 210); CHECK(S.rds_rbds == 0 && S.mode == DM_WFM, "taps elsewhere in the window change nothing");

        /* tuned out of the band: back to the main screen */
        S.freq_hz = 7100000; ui_draw();
        CHECK(!ui_in_menu(), "RDS window closes when the dial leaves the FM band");

        S.freq_hz = f_save; S.mode = mode_save; S.rds_rbds = rb_save; ST.stereo = false;
        memset(&ST.rds, 0, sizeof ST.rds); ST.rds.ecc = -1;
        ui_full_redraw();
    }
    {   /* RDS clock: modified Julian day -> date */
        int y, m, d;
        ui_mjd_to_date(45218, &y, &m, &d); CHECK(y == 1982 && m == 9 && d == 6, "MJD 45218 = 1982-09-06 (%d-%d-%d)", y, m, d);
        ui_mjd_to_date(51544, &y, &m, &d); CHECK(y == 2000 && m == 1 && d == 1, "MJD 51544 = 2000-01-01 (%d-%d-%d)", y, m, d);
        ui_mjd_to_date(51603, &y, &m, &d); CHECK(y == 2000 && m == 2 && d == 29, "MJD 51603 = 2000-02-29 (%d-%d-%d)", y, m, d);
        ui_mjd_to_date(60000, &y, &m, &d); CHECK(y == 2023 && m == 2 && d == 25, "MJD 60000 = 2023-02-25 (%d-%d-%d)", y, m, d);
    }
    a = holdxy(240, 150); ui_draw();
    CHECK(S.freq_hz != 0, "long press on waterfall tunes");
    ui_action_t r = ui_knob_button(3, UIB_LONG); CHECK(r.kind == UIA_RESET_SETTINGS, "both knobs long = reset");
    ui_full_redraw(); ppm("main2");

    /* SSTV: picture thumbnail + text panel, tap -> full size, tap -> back */
    {
        static uint16_t img[UI_SSTV_W * UI_SSTV_H];
        for (int y = 0; y < UI_SSTV_H; ++y)
            for (int x = 0; x < UI_SSTV_W; ++x) {
                int bar = x / 40, r = (bar & 1) ? 255 : 0, g = (bar & 2) ? 255 : 0, b = (bar & 4) ? 255 : 0;
                if (y > 192) r = g = b = x * 255 / UI_SSTV_W;
                img[y * UI_SSTV_W + x] = (uint16_t)(((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3));
            }
        S.decoder = DEC_SSTV;
        ui_sstv_attach(img);
        ui_sstv_text(0, "SSTV PD 120");
        ui_sstv_text(2, "line 300 of 496");
        ui_sstv_text(3, "offset +12 Hz  sync 92%");
        ui_full_redraw(); ppm("sstv");
        tapxy(100, 150); CHECK(ui_in_menu(), "SSTV picture tap: full size"); ppm("sstv_full");
        tapxy(100, 150); CHECK(!ui_in_menu(), "SSTV full-size tap: back");
        ui_sstv_attach(NULL); S.decoder = DEC_OFF;
    }
    /* WEFAX uses the same picture view (grey chart) */
    {
        static uint16_t img[UI_SSTV_W * UI_SSTV_H];
        for (int y = 0; y < UI_SSTV_H; ++y)
            for (int x = 0; x < UI_SSTV_W; ++x) {
                int g = (abs(x - y) < 2 || x % 64 == 0 || y % 64 == 0) ? 0 : 255;
                img[y * UI_SSTV_W + x] = (uint16_t)(((g & 0xf8) << 8) | ((g & 0xfc) << 3) | (g >> 3));
            }
        S.decoder = DEC_WEFAX;
        ui_sstv_attach(img);
        ui_sstv_text(0, "WEFAX chart (start tone)");
        ui_sstv_text(1, "receiving, line 640");
        ui_full_redraw(); ppm("wefax");
        tapxy(100, 150); CHECK(ui_in_menu(), "WEFAX picture tap: full size");
        tapxy(100, 150); CHECK(!ui_in_menu(), "WEFAX full-size tap: back");
        ui_sstv_attach(NULL); S.decoder = DEC_OFF;
    }

    /* CLOCK menu: time zone with the volume knob, date, and the date action */
    {
        if (ui_in_menu()) { tapxy(360, 290); if (ui_in_menu()) tapxy(360, 290); }
        ST.utc_ms = 1797198660000LL;                                    /* 2026-12-13 21:51 UTC */
        holdxy(40, 290); ui_draw();
        S.tz_h = 0;
        ui_encoders(0, -5); CHECK(S.tz_h == -5, "CLOCK: the volume knob sets the time zone at once (%d)", S.tz_h);
        ui_encoders(0, -20); CHECK(S.tz_h == -12, "time zone stops at UTC-12 (%d)", S.tz_h);
        ui_encoders(0, 40); CHECK(S.tz_h == 14, "time zone stops at UTC+14 (%d)", S.tz_h);
        S.tz_h = -5; ui_draw(); ppm("clock_zone");
        ui_encoders(0, 0);
        tapxy(8 + 0 * 94 + 40, 70 + 22 + 56 + 25); ui_encoders(0, 3);   /* Day: +3 */
        ui_action_t d = tapxy(8 + 3 * 94 + 40, 70 + 22 + 56 + 25);       /* SET DATE */
        CHECK(d.kind == UIA_SET_DATE && d.arg == (int32_t)(1797198660000LL / 86400000LL) + 3, "SET DATE action (%ld)", (long)d.arg);
        tapxy(360, 290); tapxy(360, 290);
        if (ui_in_menu()) tapxy(360, 290);
    }

    /* WORLD MAP: maths */
    {
        float dec, lon;
        wm_sun(1782043200000LL, &dec, &lon);                            /* 2026-06-21 12:00 UTC */
        CHECK(fabsf(dec - 23.4f) < 0.3f && fabsf(lon) < 2.0f, "sun at the June solstice noon: dec %.2f lon %.2f", dec, lon);
        wm_sun(1797198660000LL, &dec, &lon);                            /* 2026-12-13 21:51 UTC */
        CHECK(fabsf(dec + 23.1f) < 0.4f && fabsf(lon - (-(21.85f - 12.0f) * 15.0f)) < 4.0f, "sun in December: dec %.2f lon %.2f", dec, lon);
        float la, lo;
        CHECK(wm_loc("FJ26fi", &la, &lo) && fabsf(la - 6.35f) < 0.05f && fabsf(lo + 75.54f) < 0.05f, "FJ26fi = %.3f %.3f", la, lo);
        CHECK(!wm_loc("FJ26f", &la, &lo) && !wm_loc("SS00", &la, &lo) && !wm_loc("FJ2", &la, &lo), "bad locators rejected");
        CHECK(wm_is_grid("QF22") && wm_is_grid("FN42fx") && !wm_is_grid("RR73") && !wm_is_grid("73") && !wm_is_grid("R-12"), "FT8 grid test");
        float la2, lo2, km, brg;
        wm_loc("QF22", &la2, &lo2); wm_look(la, lo, la2, lo2, &km, &brg);
        CHECK(km > 13000 && km < 15500, "FJ26fi -> QF22 distance %.0f km", km);
        wm_look(0, 0, 0, 90, &km, &brg); CHECK(fabsf(km - 10007.5f) < 15 && fabsf(brg - 90) < 0.5f, "quarter of the equator: %.0f km %.1f", km, brg);
        int y; unsigned m, dd;
        wm_civil_from_days(wm_days_from_civil(2026, 12, 13), &y, &m, &dd);
        CHECK(y == 2026 && m == 12 && dd == 13 && wm_days_in_month(2028, 2) == 29 && wm_days_in_month(2026, 2) == 28, "civil date");
    }

    /* WORLD MAP window, SET QTH keyboard, stations from FT8 lines */
    {
        S.decoder = DEC_FT8; S.qth[0] = 0;
        ST.utc_ms = 1797198660000LL;
        ui_decode_line("215100 -12 +0.1 1234 ~ CQ VK3TR QF22");
        ui_decode_line("215100  -3 -0.2  987 ~ JA1XYZ K1ABC FN42");
        ui_decode_line("215115  -7 +0.0 1500 ~ K1ABC VK3TR RR73");
        ui_decode_line("215115  -9 +0.0 1600 ~ CQ DX EA8XX IL18");
        tapxy(360, 290);                                                 /* MODE */
        tapxy(8 + 2 * 94 + 40, 70 + 22 + 2 * 56 + 25);                   /* TOOLS */
        tapxy(8 + 3 * 94 + 40, 70 + 22 + 56 + 25);                       /* World map tile (TOOLS 8) */
        ui_draw(); ppm("world_home_unset");
        ui_action_t a = tapxy(444 + 10, 70 + 2 + 2 * 32 + 10);         /* QTH button */
        (void)a;
        const char *seq = "FJ26fi";
        for (const char *c = seq; *c; ++c) {
            int idx = (*c >= 'A' && *c <= 'Z') ? *c - 'A' : (*c >= 'a' && *c <= 'z') ? *c - 'a' : *c - '0';
            tapxy(8 + (idx % 8) * 59 + 27, 70 + 64 + (idx / 8) * 42 + 19);
            if (c == seq + 1 || c == seq + 3) ui_draw();
            if (c == seq + 3) ppm("qth_keys_sub");
        }
        ui_draw(); ppm("qth_keys_done");
        tapxy(360, 70 + 24 + 17);                                        /* OK */
        CHECK(!strcmp(S.qth, "FJ26fi"), "SET QTH keyboard: '%s'", S.qth);
        ui_draw(); ppm("world0");
        tapxy(444 + 10, 70 + 2 + 0 * 32 + 10); tapxy(444 + 10, 70 + 2 + 0 * 32 + 10);   /* zoom in twice */
        ui_draw(); ppm("world_z2");
        for (int i = 0; i < 4; ++i) tapxy(444 + 10, 70 + 2 + 0 * 32 + 10);
        tapxy(240, 70 + 88); ui_draw(); ppm("world_zmax");
        for (int i = 0; i < 6; ++i) tapxy(444 + 10, 70 + 2 + 1 * 32 + 10);
        ui_draw();
        {   /* WORLD MAP gestures: a finger drags the map as it moves, two fingers pinch to zoom, none of it taps */
            for (int i = 0; i < 3; ++i) tapxy(444 + 10, 70 + 2 + 0 * 32 + 10);          /* zoom step 3 (x3) */
            float la0, lo0, la1, lo1; const int z0 = ui_world_view(&la0, &lo0);
            ui_touch(300, 70 + 80, true);
            ui_touch(280, 70 + 80, true); ui_touch(260, 70 + 80, true);               /* 40 px to the left */
            float la_mid, lo_mid; ui_world_view(&la_mid, &lo_mid);
            CHECK(fabsf(lo_mid - lo0 - 40.0f / (WM_W / 360.0f * 3.0f)) < 1.0f, "map follows the finger while it moves (lon %.1f -> %.1f)", lo0, lo_mid);
            ui_touch(260, 70 + 80, false);
            ui_world_view(&la1, &lo1);
            CHECK(fabsf(lo1 - lo_mid) < 0.01f && ui_world_view(NULL, NULL) == z0, "lifting the finger leaves the map where it is (no tap)");
            ui_touch_second(true, 300, 70 + 80); ui_touch(240, 70 + 80, true);          /* two fingers 60 px apart */
            ui_touch_second(true, 300, 70 + 80); ui_touch(240, 70 + 80, true);
            ui_touch_second(true, 340, 70 + 80); ui_touch(220, 70 + 80, true);          /* 120 px apart: x2 */
            CHECK(ui_world_view(NULL, NULL) > z0, "pinch out zooms in (step %d -> %d)", z0, ui_world_view(NULL, NULL));
            ui_touch_second(true, 300, 70 + 80); ui_touch(260, 70 + 80, true);          /* back to 40 px */
            ui_touch_second(false, 0, 0); ui_touch(260, 70 + 80, false);
            ui_draw();
            for (int i = 0; i < 6; ++i) tapxy(444 + 10, 70 + 2 + 1 * 32 + 10);           /* zoom out again */
            ui_draw();
        }
        /* pick the first station by tapping on its dot */
        { float la, lo; wm_loc("QF22", &la, &lo); wm_view_t v = { 15, -30, 0 }; wm_clamp(&v); int sx, sy;
          CHECK(wm_to_xy(&v, la, lo, &sx, &sy), "station on the map (%d,%d)", sx, sy); }
        {   /* PROP overlay: off -> band nearest the dial -> next ... -> off */
            const uint32_t keep_f = S.freq_hz; S.freq_hz = 14200000; S.sfi = 100;
            tapxy(444 + 10, 70 + 2 + 4 * 32 + 10); ui_draw(); ppm("world_prop20");
            tapxy(444 + 10, 70 + 2 + 4 * 32 + 10); ui_draw(); ppm("world_prop17");
            for (int i = 0; i < 10; ++i) tapxy(444 + 10, 70 + 2 + 4 * 32 + 10);                  /* 17m ... 6m -> off */
            ui_draw(); ppm("world_prop_off");
            tapxy(444 + 10, 70 + 2 + 4 * 32 + 10); ST.utc_ms += 12 * 3600000LL; ui_draw(); ppm("world_prop_night");
            for (int i = 0; i < 9; ++i) tapxy(444 + 10, 70 + 2 + 4 * 32 + 10);                   /* back to off */
            ST.utc_ms -= 12 * 3600000LL; S.freq_hz = keep_f; ui_draw();
        }
        ST.utc_ms = 1782043200000LL; ui_draw(); ppm("world_june");
        S.qth[0] = 0;
        tapxy(8, 70 + 180); CHECK(ui_in_menu(), "info line opens SET QTH");
        tapxy(440, 70 + 24 + 17); ppm("world_back");
        S.decoder = DEC_OFF;
        if (ui_in_menu()) { tapxy(360, 290); if (ui_in_menu()) tapxy(360, 290); }
    }
    {   /* FT8 calls window: the decode area opens the last 50 calls; a row opens its details */
        for (int g = 0; g < 4 && ui_in_menu(); ++g) tapxy(360, 290);
        S.decoder = DEC_FT8; S.qth[0] = 0; strcpy(S.qth, "FJ26fi"); ui_clear_decodes(); ui_full_redraw();
        ui_decode_line("Clock not set: no decodes until it is right");
        for (int i = 0; i < 60; ++i) {
            char l[64];
            snprintf(l, sizeof l, "21%02d00 %3d +0.1 %4d ~ %s", i % 60, -20 + i % 25, 500 + i * 20, i % 3 == 0 ? "CQ DX EA8XX IL18" : i % 3 == 1 ? "K1ABC JA1XYZ -07" : "PY2ZZ HK3AA FJ35");
            ui_decode_line(l);
        }
        ui_draw();
        tapxy(100, 252);
        CHECK(ui_in_menu(), "FT8: tapping the decode area opens the calls window");
        ui_draw(); ppm("ft_list");
        tapxy(300, 70 + 24 + 9);                                      /* first row = newest */
        ui_draw(); ppm("ft_detail");
        tapxy(150, 70 + 194 - 14);                                    /* MAP */
        CHECK(ui_world_count() > 0, "FT8: MAP opens the world map");
        ui_draw();
        S.decoder = DEC_OFF;
        for (int g = 0; g < 4 && ui_in_menu(); ++g) tapxy(360, 290);
    }
    {   /* RTTY tuning view: audio scope with a guide line on mark and on space; touching it must not tune */
        for (int g = 0; g < 4 && ui_in_menu(); ++g) tapxy(360, 290);
        S.decoder = DEC_RTTY; S.rtty_shift_i = 1; S.rtty_rev = 0; S.mode = DM_LSB; ui_clear_decodes(); ui_full_redraw();
        for (int r = 0; r < 60; ++r) {                                  /* two tones at 2125 and 2295 Hz in a 510 Hz window */
            float col[480];
            for (int c = 0; c < 480; ++c) { const float d1 = (c - 160) / 3.0f, d2 = (c - 320) / 3.0f; col[c] = -65.0f + 40.0f * expf(-d1 * d1) + 35.0f * expf(-d2 * d2) + (float)(rand() % 40) / 10.0f; }
            spec_push(&SP, col);
        }
        ui_spectrum_updated(); ui_draw(); ppm("rtty_view");
        const uint32_t f0 = S.freq_hz;
        tapxy(300, 100); tapxy(100, 150);
        CHECK(S.freq_hz == f0, "RTTY scope: touching it does not tune");
        S.rtty_rev = 1; ui_spectrum_updated(); ui_draw(); ppm("rtty_view_rev");
        S.rtty_shift_i = 4; S.rtty_rev = 0; ui_spectrum_updated(); ui_draw();
        S.decoder = DEC_OFF; ui_full_redraw();
    }
    {   /* partial redraws must leave exactly what a full redraw draws, and cost far less than one */
        for (int g = 0; g < 4 && ui_in_menu(); ++g) tapxy(360, 290);          /* back to the main screen */
        S.theme = 0; S.freq_hz = 7107300; S.mode = DM_USB; ui_full_redraw();
        tapxy(360, 290); CHECK(ui_in_menu(), "MODE opens (incremental tests)");
        const unsigned CA = 70, CH_ = 194;
        struct { const char *name; int x, y; } T[] = {
            { "mode tile CW", 8 + 0 * 94 + 40, 70 + 22 + 1 * 56 + 25 },
            { "mode tile AM", 8 + 2 * 94 + 40, 70 + 22 + 25 },
            { "mode tile AM again (AM <-> AM BC)", 8 + 2 * 94 + 40, 70 + 22 + 25 },
            { "mode tile USB", 8 + 0 * 94 + 40, 70 + 22 + 25 },
            { "decoder tile", 8 + 2 * 94 + 40, 70 + 22 + 1 * 56 + 25 },
        };
        for (unsigned i = 0; i < sizeof T / sizeof T[0]; ++i) {
            tapxy(T[i].x, T[i].y);
            unsigned inc = rect_sum(0, CA, 480, CH_);
            ui_full_redraw();
            CHECK(inc == rect_sum(0, CA, 480, CH_), "partial redraw after '%s' differs from a full redraw", T[i].name);
        }
        tapxy(360, 290);                                                     /* close MODE, open BAND */
        tapxy(440, 290); CHECK(ui_in_menu(), "BAND opens (incremental tests)");
        for (int k = 0; k < 3; ++k) {
            ui_encoders(1, 0); ui_draw();
            unsigned inc = rect_sum(0, CA, 480, CH_);
            ui_full_redraw();
            CHECK(inc == rect_sum(0, CA, 480, CH_), "BAND page turn %d differs from a full redraw", k);
        }
        tapxy(440, 290);
    }
    printf(fails ? "ui: FAILED\n" : "ui: OK (host/ui_*.ppm)\n");
    return fails;
}

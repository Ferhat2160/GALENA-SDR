/* spectrum.h — 160 kHz panorama: averaged spectrum trace + scrolling waterfall.
 * Input: one row of LCD_W column magnitudes in dB (from dsp/spec_fft). */
#ifndef SPECTRUM_H
#define SPECTRUM_H
#include <stdint.h>
#include "gfx.h"

#define SPEC_W     480
#define WF_ROWS    128
#define SPEC_NPAL  12            /* waterfall palettes */
#define SPEC_NLINE 8             /* trace colours (0 = theme) */

typedef struct {
    float   avg_db[SPEC_W];
    uint8_t wf[WF_ROWS][SPEC_W];      /* palette indices, ring */
    int     wf_head;
    float   ref_db, range_db;         /* top of scale and span (stock "FFT scale") */
    int     marker_x;                 /* tuned-frequency marker column, -1 none */
    float   avg_k;                    /* averaging factor (stock "FFT ave") */
    int     band_x0, band_x1;         /* receive passband shading (stock cyan band), -1 none */
    int     pal_id;                   /* waterfall palette 0..SPEC_NPAL-1 (stock "FFT color") */
    uint8_t fill_mode;                /* 0 SOLID 1 GRADIENT 2 LINE 3 PALETTE 4 BARS 5 GLOW */
    uint8_t line_id;                  /* 0 = theme colours, 1..SPEC_NLINE-1 = fixed trace colour */
    uint8_t peak_on, grid_on;         /* peak-hold line, background grid */
    float   peak_db[SPEC_W];
    float   wf_gain_db;               /* waterfall brightness offset (stock "WTF Gain") */
    /* trace panel colours (0xRRGGBB), set by the UI theme; spec_init() gives the stock look */
    gfx_color_t c_bg, c_grid, c_fill, c_top, c_band, c_mark;
} spec_t;

void spec_init(spec_t *s);
void spec_push(spec_t *s, const float *col_db);
void spec_draw(spec_t *s, int x, int y, int h_spec, int h_wf);
void spec_draw_at(spec_t *s, int x, int y, int h_spec, int y_wf, int h_wf);
gfx_color_t spec_palette(uint8_t v);
#endif

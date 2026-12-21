/* screen_bench.c — see screen_bench.h */
#include "screen_bench.h"
#include "gfx.h"
#include <stdio.h>
#include <string.h>

#define BG      RGB(0, 0, 0)
#define FG      RGB(230, 230, 230)
#define DIM     RGB(130, 130, 130)
#define ACCENT  RGB(255, 200, 40)
#define LINES   4
#define SM_X    244
#define SM_Y    28
#define SM_W    150
#define SM_H    10

static char s_lines[LINES][54];
static int  s_nlines;

void screen_init(void)
{
    gfx_fill(0, 0, 480, 320, BG);
    gfx_fill(0, SCR_TEXT_Y - 1, 480, 1, RGB(60, 60, 80));
    gfx_rect(SM_X - 1, SM_Y - 1, SM_W + 2, SM_H + 2, RGB(70, 70, 90));
    s_nlines = 0;
}

void screen_freq(uint32_t hz)
{
    char b[16];
    snprintf(b, sizeof b, "%4u.%03u.%03u", (unsigned)(hz / 1000000u), (unsigned)(hz / 1000u % 1000u), (unsigned)(hz % 1000u));
    gfx_text_field(0, 0, &font_big, b, 12, FG, BG);
}

void screen_mode_step(const char *mode, uint32_t step)
{
    char b[12];
    gfx_text_field(SM_X, 0, &font_med, mode, 3, ACCENT, BG);
    if (step >= 1000) snprintf(b, sizeof b, "%luk", (unsigned long)(step / 1000)); else snprintf(b, sizeof b, "%lu", (unsigned long)step);
    gfx_text_field(SM_X + 42, 5, &font_small, b, 4, DIM, BG);
}

void screen_clock(int64_t utc_ms, int st)
{
    char b[16];
    int64_t t = utc_ms / 1000;
    snprintf(b, sizeof b, "%02d:%02d:%02d", (int)((t / 3600) % 24), (int)((t / 60) % 60), (int)(t % 60));
    gfx_color_t c = st == 2 ? RGB(80, 230, 80) : st == 1 ? RGB(230, 200, 60) : RGB(230, 70, 70);
    gfx_text_field(384, 0, &font_med, b, 8, c, BG);
}

/* bar from -130 dBFS to -10 dBFS; green to "S9" (-73 dBFS placeholder until calibrated), red above */
void screen_smeter(float db)
{
    int w = (int)((db + 130.0f) / 120.0f * SM_W);
    if (w < 0) w = 0; else if (w > SM_W) w = SM_W;
    int s9 = (int)((-73.0f + 130.0f) / 120.0f * SM_W);
    int g = w < s9 ? w : s9;
    gfx_fill(SM_X, SM_Y, g, SM_H, RGB(60, 200, 80));
    if (w > s9) gfx_fill(SM_X + s9, SM_Y, w - s9, SM_H, RGB(230, 60, 40));
    gfx_fill(SM_X + w, SM_Y, SM_W - w, SM_H, RGB(10, 10, 20));
    char b[12]; snprintf(b, sizeof b, "%4d dB", (int)(db < -199 ? -199 : db));
    gfx_text_field(SM_X + SM_W + 6, 24, &font_small, b, 9, DIM, BG);
}

void screen_status(const char *s) { gfx_text_field(2, 300, &font_small, s, 53, DIM, BG); }

static void redraw_lines(void)
{
    for (int i = 0; i < LINES; ++i)
        gfx_text_field(2, SCR_TEXT_Y + 2 + i * 19, &font_small, i < s_nlines ? s_lines[i] : "", 53, FG, BG);
}

void screen_decode(const char *line)
{
    if (s_nlines == LINES) { memmove(s_lines[0], s_lines[1], sizeof s_lines[0] * (LINES - 1)); s_nlines--; }
    snprintf(s_lines[s_nlines++], sizeof s_lines[0], "%s", line);
    redraw_lines();
}

void screen_clear_decodes(void) { s_nlines = 0; redraw_lines(); }

void screen_spectrum(spec_t *s) { spec_draw(s, 0, SCR_SPEC_Y, SCR_SPEC_H, SCR_WF_H); }

screen_hit_t screen_hit(int x, int y)
{
    if (y < 24 && x >= 384) return HIT_CLOCK;
    if (y >= 22 && y < SCR_SPEC_Y && x >= SM_X) return HIT_SMETER;
    if (y >= SCR_SPEC_Y && y < SCR_TEXT_Y) return HIT_SPECTRUM;
    if (y >= SCR_TEXT_Y) return HIT_TEXT;
    return HIT_NONE;
}

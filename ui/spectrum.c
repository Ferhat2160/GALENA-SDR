/* spectrum.c — see spectrum.h */
#include "spectrum.h"
#include <string.h>

void spec_init(spec_t *s)
{
    memset(s, 0, sizeof *s);
    for (int i = 0; i < SPEC_W; ++i) s->avg_db[i] = -140.0f;
    s->ref_db = -20.0f; s->range_db = 90.0f; s->marker_x = -1; s->avg_k = 0.35f;
    s->band_x0 = s->band_x1 = -1; s->grid_on = 1;
    for (int i = 0; i < SPEC_W; ++i) s->peak_db[i] = -140.0f;
    s->c_bg = RGB(0, 0, 24); s->c_grid = RGB(24, 32, 64); s->c_fill = RGB(30, 90, 160);
    s->c_top = RGB(255, 255, 160); s->c_band = RGB(20, 70, 100); s->c_mark = RGB(255, 40, 40);
}

static uint8_t level(const spec_t *s, float db)
{
    float v = (db - (s->ref_db - s->range_db)) / s->range_db;
    if (v < 0) v = 0; else if (v > 1) v = 1;
    return (uint8_t)(v * 255.0f);
}

void spec_push(spec_t *s, const float *col_db)
{
    s->wf_head = (s->wf_head + WF_ROWS - 1) % WF_ROWS;    /* newest row on top */
    for (int i = 0; i < SPEC_W; ++i) {
        s->avg_db[i] += s->avg_k * (col_db[i] - s->avg_db[i]);
        s->peak_db[i] = s->avg_db[i] > s->peak_db[i] - 0.25f ? s->avg_db[i] : s->peak_db[i] - 0.25f;   /* falls 0.25 dB per row */
    }
    /* waterfall: the time-averaged level (FFT ave sets how much), softened 1-2-1 across the frequency. The raw FFT of noise
     * swings by several dB from bin to bin and frame to frame: drawn as it is, the picture looks like sandpaper. */
    for (int i = 0; i < SPEC_W; ++i) {
        const float l = s->avg_db[i > 0 ? i - 1 : i], c = s->avg_db[i], r = s->avg_db[i < SPEC_W - 1 ? i + 1 : i];
        s->wf[s->wf_head][i] = level(s, 0.25f * l + 0.5f * c + 0.25f * r + s->wf_gain_db);
    }
}

static int s_pal_id;
gfx_color_t spec_palette(uint8_t v)
{
    /* 0: black -> blue -> cyan -> yellow -> red -> white (default)
     * 1: green phosphor, 2: grey scale, 3: blue -> white */
    static const uint8_t P[SPEC_NPAL][6][3] = {
        { {0,0,0}, {0,0,200}, {0,200,220}, {240,230,0}, {240,30,0}, {255,255,255} },        /* 0 RAINBOW */
        { {0,0,0}, {0,40,0}, {0,110,20}, {40,200,40}, {160,255,120}, {255,255,255} },       /* 1 GREEN phosphor */
        { {0,0,0}, {40,40,40}, {90,90,90}, {150,150,150}, {210,210,210}, {255,255,255} },   /* 2 GREY */
        { {0,0,0}, {0,0,90}, {20,60,180}, {80,140,255}, {180,210,255}, {255,255,255} },     /* 3 BLUE */
        { {0,0,0}, {60,0,0}, {190,30,0}, {255,120,0}, {255,220,60}, {255,255,255} },        /* 4 FIRE */
        { {0,0,0}, {0,20,60}, {0,90,150}, {0,180,210}, {150,235,245}, {255,255,255} },      /* 5 ICE */
        { {13,8,135}, {84,2,163}, {156,23,158}, {204,71,120}, {248,149,64}, {240,249,33} }, /* 6 PLASMA */
        { {68,1,84}, {65,68,135}, {42,120,142}, {34,168,132}, {122,209,81}, {253,231,37} }, /* 7 VIRIDIS */
        { {0,0,4}, {59,15,112}, {140,41,129}, {222,73,104}, {254,159,109}, {252,253,191} }, /* 8 MAGMA */
        { {0,0,0}, {40,20,0}, {110,60,0}, {200,120,0}, {255,190,50}, {255,245,200} },       /* 9 AMBER */
        { {48,18,59}, {62,155,254}, {24,214,203}, {164,250,60}, {251,167,32}, {122,4,3} },  /* 10 SPECTRUM */
        { {0,0,0}, {40,0,80}, {180,0,200}, {255,0,120}, {0,255,255}, {255,255,255} },       /* 11 NEON */
    };
    const uint8_t (*K)[3] = P[(unsigned)s_pal_id < SPEC_NPAL ? s_pal_id : 0];
    int seg = v * 5 / 256, f = (v * 5) % 256;
    const uint8_t *a = K[seg], *b = K[seg + 1 > 5 ? 5 : seg + 1];
    return RGB(a[0] + (b[0] - a[0]) * f / 255, a[1] + (b[1] - a[1]) * f / 255, a[2] + (b[2] - a[2]) * f / 255);
}

typedef struct {
    const spec_t *s; int h;
    uint8_t top[SPEC_W], peak[SPEC_W];
    gfx_color_t c_line, c_fill;              /* effective trace colours (theme or the chosen one) */
} trace_ctx;

/* trace colour choices 1..7 (0 = the theme's) */
static gfx_color_t line_colour(int id)
{
    static const gfx_color_t C[SPEC_NLINE] = { 0, RGB(255,255,255), RGB(255,235,60), RGB(60,255,90),
                                               RGB(60,230,255), RGB(255,150,30), RGB(255,60,60), RGB(255,80,230) };
    return C[(unsigned)id < SPEC_NLINE ? id : 1];
}
/* c scaled by num/256 */
static gfx_color_t shade(gfx_color_t c, int num)
{
    return RGB((((c >> 16) & 255) * num) >> 8, (((c >> 8) & 255) * num) >> 8, ((c & 255) * num) >> 8);
}

static void row_trace(int row, uint8_t *p, int w, void *vctx)
{
    trace_ctx *t = vctx;
    const spec_t *sp = t->s;
    const int from_bottom = t->h - 1 - row;
    const int grid = sp->grid_on && (row % (t->h / 4) == 0);
    for (int x = 0; x < w; ++x, p += 3) {
        gfx_color_t c = sp->c_bg;
        if (grid || (sp->grid_on && x % 60 == 0)) c = sp->c_grid;
        if (x >= sp->band_x0 && x <= sp->band_x1) c = sp->c_band;
        const int top = t->top[x];
        switch (sp->fill_mode) {
        case 2: {                                         /* LINE: a connected 2 px outline, no fill */
            int lo = top;
            if (x > 0 && t->top[x - 1] < lo) lo = t->top[x - 1];
            if (x + 1 < w && t->top[x + 1] < lo) lo = t->top[x + 1];
            if (from_bottom <= top && from_bottom >= (lo < top - 1 ? lo : top - 1)) c = t->c_line;
            break; }
        default:
            if (from_bottom < top) {
                gfx_color_t f = t->c_fill;
                const int d = top - from_bottom;                                   /* depth under the line */
                switch (sp->fill_mode) {
                case 1: f = shade(t->c_fill, 80 + 176 * from_bottom / top); break;   /* GRADIENT: dim foot, bright at the line */
                case 3: f = spec_palette((uint8_t)(from_bottom * 255 / (t->h - 1))); break;   /* PALETTE: waterfall colours by height */
                case 4: if (x % 3 == 2) f = c; break;                                /* BARS: every third column empty */
                case 5: f = d > 28 ? c : shade(t->c_fill, 256 - d * 9); break;       /* GLOW: fades out within 28 px */
                }
                c = f;
            } else if (from_bottom == top) c = t->c_line;
            break;
        }
        if (sp->peak_on && from_bottom == t->peak[x] && t->peak[x] > top) c = RGB(235, 235, 235);
        if (x == sp->marker_x) c = sp->c_mark;
        gfx_put(p, c);
    }
}

typedef struct { const spec_t *s; uint8_t pal[256][3]; } wf_ctx;

static void row_wf(int row, uint8_t *p, int w, void *vctx)
{
    wf_ctx *c = vctx;
    const uint8_t *src = c->s->wf[(c->s->wf_head + row) % WF_ROWS];
    for (int x = 0; x < w; ++x, p += 3) {
        const uint8_t *q = c->pal[src[x]];
        p[0] = q[0]; p[1] = q[1]; p[2] = q[2];
    }
}

void spec_draw(spec_t *s, int x, int y, int h_spec, int h_wf) { spec_draw_at(s, x, y, h_spec, y + h_spec, h_wf); }

void spec_draw_at(spec_t *s, int x, int y, int h_spec, int y_wf, int h_wf)
{
    static trace_ctx t;
    t.s = s; t.h = h_spec;
    for (int i = 0; i < SPEC_W; ++i) {
        t.top[i]  = (uint8_t)(level(s, s->avg_db[i]) * (h_spec - 1) / 255);
        t.peak[i] = (uint8_t)(level(s, s->peak_db[i]) * (h_spec - 1) / 255);
    }
    if (s->line_id) { t.c_line = line_colour(s->line_id); t.c_fill = shade(t.c_line, 100); }
    else            { t.c_line = s->c_top;                t.c_fill = s->c_fill; }
    gfx_rows(x, y, SPEC_W, h_spec, row_trace, &t);
    static wf_ctx w; static int pal_ready;
    w.s = s;
    if (!pal_ready || s_pal_id != s->pal_id) {
        s_pal_id = s->pal_id;
        for (int i = 0; i < 256; ++i) gfx_put(w.pal[i], spec_palette((uint8_t)i));
        pal_ready = 1;
    }
    gfx_rows(x, y_wf, SPEC_W, h_wf < WF_ROWS ? h_wf : WF_ROWS, row_wf, &w);
}

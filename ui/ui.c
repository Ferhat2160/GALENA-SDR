/* ui.c — see ui.h. Stock look from the manual's screen photos (§4, §5). */
#include "version.h"
#include "ui.h"
#include "gfx.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "world_map.h"
#include "flags.h"
#include "rtty_view.h"
#include "band_plan.h"
#include "propagation.h"

/* ---------------------------------------------------------------- colours / themes
 * Every colour comes from the active theme (VISUAL menu, "THEME"). CLASSIC is
 * the original flat look (square boxes, stock colours); the others use rounded boxes with a
 * bevel highlight. The trace panel's colours are copied into spec_t when a theme is applied. */
typedef struct {
    const char *name;
    bool round;                                   /* rounded corners + bevel (off: flat stock look) */
    gfx_color_t bg, panel, fg, dim, grid, cyan, green, yellow, red, orange, freq,
                tile_bg, tile_lbl, btn_bg, btn_on, edge, hi, lo, scale_bg, meter_off,
                sp_bg, sp_grid, sp_fill, sp_top, sp_band, sp_mark;
} theme_t;

#define NTHEMES 6
static const theme_t THEMES[NTHEMES] = {
    { "GALENA", true,   /* new default: deep navy, cyan and amber */
      RGB(5, 9, 16), RGB(12, 20, 33), RGB(232, 238, 245), RGB(122, 136, 158), RGB(40, 56, 82),
      RGB(61, 214, 245), RGB(53, 224, 138), RGB(255, 194, 71), RGB(255, 92, 92), RGB(255, 150, 60), RGB(255, 181, 71),
      RGB(22, 36, 60), RGB(255, 194, 71), RGB(28, 50, 86), RGB(44, 100, 172), RGB(84, 128, 196), RGB(110, 160, 230), RGB(8, 14, 26),
      RGB(9, 15, 26), RGB(26, 38, 58),
      RGB(4, 9, 20), RGB(20, 34, 60), RGB(22, 74, 128), RGB(130, 236, 255), RGB(18, 66, 100), RGB(255, 72, 72) },
    { "CLASSIC", false,   /* the original look */
      RGB(0, 0, 0), RGB(0, 0, 0), RGB(235, 235, 235), RGB(120, 120, 128), RGB(70, 72, 84),
      RGB(60, 200, 230), RGB(60, 210, 70), RGB(240, 210, 40), RGB(235, 60, 50), RGB(250, 140, 30), RGB(250, 150, 40),
      RGB(78, 82, 96), RGB(235, 200, 60), RGB(96, 100, 116), RGB(150, 156, 176), RGB(170, 175, 190), RGB(0, 0, 0), RGB(0, 0, 0),
      RGB(10, 10, 18), RGB(40, 40, 48),
      RGB(0, 0, 24), RGB(24, 32, 64), RGB(30, 90, 160), RGB(255, 255, 160), RGB(20, 70, 100), RGB(255, 40, 40) },
    { "AMBER", true,    /* monochrome amber, easy on the eyes */
      RGB(6, 3, 0), RGB(18, 10, 2), RGB(255, 190, 90), RGB(150, 98, 32), RGB(70, 42, 10),
      RGB(255, 176, 64), RGB(255, 214, 110), RGB(255, 226, 140), RGB(255, 90, 40), RGB(255, 140, 30), RGB(255, 170, 40),
      RGB(40, 24, 6), RGB(255, 214, 110), RGB(70, 40, 8), RGB(140, 84, 14), RGB(190, 120, 30), RGB(230, 160, 60), RGB(20, 10, 0),
      RGB(14, 8, 2), RGB(40, 24, 8),
      RGB(8, 4, 0), RGB(46, 28, 8), RGB(120, 66, 10), RGB(255, 214, 110), RGB(80, 46, 8), RGB(255, 90, 40) },
    { "NEON", true,     /* violet with cyan and magenta */
      RGB(7, 3, 18), RGB(16, 8, 36), RGB(240, 236, 255), RGB(140, 120, 190), RGB(62, 32, 112),
      RGB(0, 240, 255), RGB(90, 255, 170), RGB(255, 240, 90), RGB(255, 56, 130), RGB(255, 130, 60), RGB(255, 70, 210),
      RGB(36, 18, 70), RGB(0, 240, 255), RGB(62, 26, 112), RGB(150, 40, 200), RGB(190, 90, 255), RGB(220, 140, 255), RGB(16, 6, 36),
      RGB(12, 6, 28), RGB(36, 20, 64),
      RGB(8, 3, 22), RGB(40, 20, 80), RGB(100, 30, 150), RGB(0, 240, 255), RGB(60, 20, 110), RGB(255, 70, 210) },
    { "DAY", true,      /* light, for bright sunlight */
      RGB(238, 242, 248), RGB(255, 255, 255), RGB(16, 24, 38), RGB(98, 110, 130), RGB(184, 196, 214),
      RGB(0, 118, 190), RGB(0, 138, 66), RGB(176, 110, 0), RGB(200, 30, 40), RGB(200, 90, 0), RGB(176, 84, 0),
      RGB(214, 224, 242), RGB(150, 80, 0), RGB(176, 196, 228), RGB(92, 134, 206), RGB(110, 134, 176), RGB(255, 255, 255), RGB(130, 146, 176),
      RGB(226, 232, 242), RGB(208, 216, 230),
      RGB(230, 236, 247), RGB(190, 204, 226), RGB(140, 176, 230), RGB(18, 66, 160), RGB(198, 222, 255), RGB(214, 30, 30) },
    { "NIGHT", true,    /* red only, keeps night vision */
      RGB(0, 0, 0), RGB(16, 0, 0), RGB(255, 72, 60), RGB(120, 30, 26), RGB(64, 14, 12),
      RGB(255, 90, 70), RGB(255, 120, 90), RGB(255, 150, 110), RGB(255, 40, 30), RGB(255, 100, 50), RGB(255, 60, 40),
      RGB(40, 6, 6), RGB(255, 130, 100), RGB(70, 10, 10), RGB(130, 20, 18), RGB(190, 40, 34), RGB(230, 80, 70), RGB(14, 0, 0),
      RGB(12, 0, 0), RGB(36, 8, 8),
      RGB(6, 0, 0), RGB(44, 10, 8), RGB(110, 16, 14), RGB(255, 110, 90), RGB(70, 12, 10), RGB(255, 120, 90) },
};
static const theme_t *TH = &THEMES[0];
#define BG       (TH->bg)
#define PANEL    (TH->panel)
#define FG       (TH->fg)
#define DIM      (TH->dim)
#define GRID     (TH->grid)
#define CYAN     (TH->cyan)
#define GREEN    (TH->green)
#define YELLOW   (TH->yellow)
#define RED      (TH->red)
#define ORANGE   (TH->orange)
#define FREQ_C   (TH->freq)                 /* the big frequency digits */
#define TILE_BG  (TH->tile_bg)
#define TILE_LBL (TH->tile_lbl)
#define BTN_BG   (TH->btn_bg)
#define BTN_ON   (TH->btn_on)

/* ---------------------------------------------------------------- layout */
#define TOP_H     22
#define HDR_Y     22
#define RD_W      130                        /* left block: S value + SNR/dBm readout (tap: SNR <-> dBm) */
#define BAR_X     8                          /* the thin S-meter bar under the frequency */
#define BAR_W     464
#define BAR_Y     59
#define BAR_H     6
#define FREQ_Y    22                         /* the frequency, centred (font_freq) */
#define FQ_Y      24                         /* the output icon */
#define ICON_X    456
#define CONT_Y    70
#define CONT_H    194                        /* 70 .. 263 */
#define INFO_H    18
#define SCALE_H   14
#define DEC_LINES 3
#define DEC_LH    18
#define BTN_Y     266
#define BTN_H     54
#define BTN_W     80

const uint32_t ui_steps[7] = { 10, 100, 1000, 5000, 9000, 10000, 100000 };

static const char *const MODE_NAMES[DM_COUNT] = { "AM", "LSB", "USB", "NFM", "WFM", "CW", "SAM" };
const char *ui_mode_name(int dm) { return dm >= 0 && dm < DM_COUNT ? MODE_NAMES[dm] : "?"; }

/* ---------------------------------------------------------------- state */
typedef enum { V_MAIN = 0, V_HARD, V_AUDIO, V_VISUAL, V_MODE, V_BAND, V_CLOCK, V_KEYPAD, V_SSTV, V_RDS, V_WORLD, V_QTH, V_LOG, V_SAT, V_NOISE, V_TOOLS, V_FT, V_DEC,
               V_E_LISTEN, V_E_TUNE, V_E_SOUND, V_E_SCREEN, V_E_MORE } view_t;     /* the last five: EASY mode's pages */

static settings_t  *S;
static const char *ui_am_name(void) { return S->am_bc ? "AM BC" : "AM"; }   /* the two AM presets */
static ui_status_t *ST;
/* the FM broadcast band: the RDS window is only available here */
static bool rds_band(void) { return S->freq_hz >= 87500000u && S->freq_hz <= 108000000u; }
static spec_t      *SP;
static view_t s_view;
static bool is_easy_view(view_t v) { return v >= V_E_LISTEN && v <= V_E_MORE; }
static view_t home_view(void) { return S && S->easy_mode ? V_E_LISTEN : V_MAIN; }     /* where "leave the menu" goes */
static bool is_home(void) { return s_view == V_MAIN || (S && S->easy_mode && is_easy_view(s_view)); }
static int    s_sel = -1;                    /* selected tile in a menu */
static int    s_band_page;                     /* 0..4 memories, 5..6 the propagation tiles */
#define NMEMPAGES ((int)(SET_NMEM / 10))
#define NBANDPAGES (NMEMPAGES + PROP_PAGES)
static void flt_preset_next(settings_t *s);
static bool   s_flt_pbt;                     /* FLT edit, second stage: the tune knob slides the whole passband (PBT) */
static bool   s_flt_focus;                   /* FLT box tapped: knobs edit the filter */
static char   s_dec[DEC_LINES][56];
static int    s_ndec;
static bool   s_dec_dirty = true, s_full = true, s_content_dirty = true, s_spec_dirty;
static char   s_keys[16];                    /* keypad entry */
static int    s_clock[6];                    /* CLOCK menu: h, m, s, day, month, year */

/* touch / long press */
static bool     s_drag_ok, s_drag;          /* touch started on the frequency scale: dragging it tunes */
static uint32_t s_drag_f0;
static bool     s_down;
static int      s_dx, s_dy;
static uint32_t s_down_ms;
static bool     s_long_done;

/* draw cache: last text drawn per element */
enum { E_SQL, E_NB, E_NR, E_AGC, E_ANT, E_PRE, E_MODE, E_AGCL, E_VOL, E_FLT, E_BAT,
       E_SMETER, E_SNR, E_FREQ, E_ICON, E_DOT, E_INFO, E_CLOCK, E_BTNS,
       E_DEC,                                                    /* decoder picker */
       E_FT,                                                     /* FT8/FT4 calls window */
       E_SAT,                                                    /* satellites window (hash of its rows) */
       E_WORLD,                                                  /* WORLD MAP window (one key for the whole picture) */
       E_RDS_PS, E_RDS_FLAGS, E_RDS_INFO, E_RDS_RT, E_RDS_AF, E_RDS_CT, E_RDS_Q,    /* RDS window */
       E_COUNT };
static char s_cache[E_COUNT][96];             /* 96: the RDS window keys hold a whole RadioText (64) */

static bool changed(int e, const char *now)
{
    if (!s_full && strncmp(s_cache[e], now, sizeof s_cache[e] - 1) == 0) return false;
    snprintf(s_cache[e], sizeof s_cache[e], "%s", now);
    return true;
}

/* ---------------------------------------------------------------- primitives */
/* blend: a over b, weight pa/255 on a */
static gfx_color_t mixc(gfx_color_t a, gfx_color_t b, int pa)
{
    return RGB(((((a >> 16) & 255) * pa) + (((b >> 16) & 255) * (255 - pa))) / 255,
               ((((a >> 8) & 255) * pa) + (((b >> 8) & 255) * (255 - pa))) / 255,
               (((a & 255) * pa) + ((b & 255) * (255 - pa))) / 255);
}

/* filled rectangle with the corners cut by radius r (0 square, 1 one pixel, 2 two) when the
 * theme is a rounded one; the flat theme always draws a plain rectangle */
static void rfill(int x, int y, int w, int h, gfx_color_t c, int r)
{
    if (!TH->round || r == 0 || w < 8 || h < 8) { gfx_fill(x, y, w, h, c); return; }
    if (r >= 2) {
        gfx_fill(x + 2, y, w - 4, 1, c);
        gfx_fill(x + 1, y + 1, w - 2, 1, c);
        gfx_fill(x, y + 2, w, h - 4, c);
        gfx_fill(x + 1, y + h - 2, w - 2, 1, c);
        gfx_fill(x + 2, y + h - 1, w - 4, 1, c);
    } else {
        gfx_fill(x + 1, y, w - 2, 1, c);
        gfx_fill(x, y + 1, w, h - 2, c);
        gfx_fill(x + 1, y + h - 1, w - 2, 1, c);
    }
}

#define RB_BEVEL 1                              /* highlight line on top, shadow line at the bottom */
#define RB_THICK 2                              /* 2 px border (the selected tile) */
/* bordered box. Flat theme: fill + 1 px outline. Rounded themes: rounded outline, inner fill
 * and optionally a bevel (the highlight and shadow sit on the border-adjacent rows, so text
 * inside never meets a different background). */
/* left inset of row r of a w x h shape drawn by rfill() with radius rad: the same cut corners, so a box
 * can be built row by row (one pass, no pixel written twice) and look exactly as the layered fills did */
static int rfill_inset(int r, int w, int h, int rad)
{
    if (!TH->round || rad == 0 || w < 8 || h < 8) return 0;
    if (rad >= 2) return (r == 0 || r == h - 1) ? 2 : (r == 1 || r == h - 2) ? 1 : 0;
    return (r == 0 || r == h - 1) ? 1 : 0;
}

/* rbox() paints a box once, row by row (the layered fills wrote every pixel two or three times). Rounded
 * boxes cannot write their cut corners (what lies under them is not known), so the four corner rows are
 * separate windows, narrower by the cut, and the rows between are one. */
typedef struct { int w, h, flags, row0, li; gfx_color_t fill, edge; } rbox_ctx;
static void row_rbox(int k, uint8_t *p, int wwin, void *vctx)
{
    const rbox_ctx *c = vctx;
    static gfx_color_t line[480];
    const int row = c->row0 + k, w = c->w, h = c->h, thick = (c->flags & RB_THICK) != 0;
    if (!TH->round) {                                       /* flat: fill and a 1 px (thick: 2 px) outline */
        const bool edge_row = row == 0 || row == h - 1 || (thick && (row == 1 || row == h - 2));
        for (int x = 0; x < w; ++x)
            line[x] = (edge_row || x == 0 || x == w - 1 || (thick && (x == 1 || x == w - 2))) ? c->edge : c->fill;
    } else {
        /* layers in drawing order: the outer edge, then the inner fill (thick: an inner edge, then the fill) */
        const int nl = thick ? 3 : 2;
        for (int l = 0; l < nl; ++l) {
            const int o = l == 0 ? 0 : l == 1 ? 1 : 2;
            const int o_use = (!thick && l == 1) ? 1 : o;
            const int lw = w - 2 * o_use, lh = h - 2 * o_use, rad = l == 0 ? 2 : 1;
            const gfx_color_t col = (l == 0 || (thick && l == 1)) ? c->edge : c->fill;
            const int r = row - o_use;
            if (r < 0 || r >= lh) continue;
            const int in = rfill_inset(r, lw, lh, rad);
            for (int x = o_use + in; x < w - o_use - in; ++x) line[x] = col;
        }
        if (c->flags & RB_BEVEL) {
            const int o = thick ? 2 : 1;
            if (row == o)         for (int x = o + 2; x < w - o - 2; ++x) line[x] = TH->hi;
            if (row == h - 1 - o) for (int x = o + 2; x < w - o - 2; ++x) line[x] = TH->lo;
        }
    }
    for (int x = 0; x < wwin; ++x, p += 3) gfx_put(p, line[c->li + x]);
}

static void rbox(int x, int y, int w, int h, gfx_color_t fill, gfx_color_t edge, int flags)
{
    if (w >= 12 && h >= 12 && w <= 480) {
        rbox_ctx c = { w, h, flags, 0, 0, fill, edge };
        if (!TH->round) { gfx_rows(x, y, w, h, row_rbox, &c); return; }
        static const struct { int r0, n, li; } B[5] = { { 0, 1, 2 }, { 1, 1, 1 }, { 2, -4, 0 }, { 0, 1, 1 }, { 0, 1, 2 } };
        for (int i = 0; i < 5; ++i) {
            c.row0 = i == 0 ? 0 : i == 1 ? 1 : i == 2 ? 2 : i == 3 ? h - 2 : h - 1;
            c.li = B[i].li;
            const int n = i == 2 ? h - 4 : 1;
            gfx_rows(x + c.li, y + c.row0, w - 2 * c.li, n, row_rbox, &c);
        }
        return;
    }
    if (!TH->round) {
        gfx_fill(x, y, w, h, fill); gfx_rect(x, y, w, h, edge);
        if (flags & RB_THICK) gfx_rect(x + 1, y + 1, w - 2, h - 2, edge);
        return;
    }
    rfill(x, y, w, h, edge, 2);
    if (flags & RB_THICK) { rfill(x + 1, y + 1, w - 2, h - 2, edge, 1); rfill(x + 2, y + 2, w - 4, h - 4, fill, 1); }
    else rfill(x + 1, y + 1, w - 2, h - 2, fill, 1);
    if (flags & RB_BEVEL) {
        const int o = (flags & RB_THICK) ? 2 : 1;
        gfx_fill(x + o + 2, y + o, w - 2 * o - 4, 1, TH->hi);
        gfx_fill(x + o + 2, y + h - 1 - o, w - 2 * o - 4, 1, TH->lo);
    }
}

/* inset of a row k rows from the nearest end of a rounded shape of radius r (a quarter circle, no anti-aliasing) */
static int rinset(int k, int r)
{
    if (k >= r) return 0;
    int in = 0;
    while (in < r && (2 * r - 2 * in - 1) * (2 * r - 2 * in - 1) + (2 * r - 2 * k - 1) * (2 * r - 2 * k - 1) > 4 * r * r) ++in;
    return in;
}

/* capsule / large-radius button: a 1 px edge round a fill. Rounded themes get the real curve (radius r), the flat
 * theme a plain outlined rectangle. One fill per row, so it is meant for things that are not redrawn every frame. */
static void pillbox(int x, int y, int w, int h, int r, gfx_color_t fill, gfx_color_t edge)
{
    if (!TH->round || r < 3 || w < 2 * r || h < 2 * r) { rbox(x, y, w, h, fill, edge, 0); return; }
    for (int dy = 0; dy < h; ++dy) {
        const int k = dy < r ? dy : (h - 1 - dy < r ? h - 1 - dy : r);
        const int in = rinset(k, r);
        gfx_fill(x + in, y + dy, w - 2 * in, 1, edge);
        if (dy >= 1 && dy <= h - 2) {
            const int j = dy - 1, hh = h - 2, rr = r - 1;
            const int k2 = j < rr ? j : (hh - 1 - j < rr ? hh - 1 - j : rr);
            const int in2 = rinset(k2, rr);
            gfx_fill(x + 1 + in2, y + dy, w - 2 - 2 * in2, 1, fill);
        }
    }
}

static void box(int x, int y, int w, int h, const char *t, gfx_color_t fg, gfx_color_t border, gfx_color_t bg)
{
    gfx_color_t fill = bg;
    if (TH->round && border != GRID) fill = mixc(border, bg, 40);       /* an active indicator is tinted */
    rbox(x, y, w, h, fill, border, 0);
    int tw = gfx_text_width(&font_tiny, t);
    gfx_text(x + (w - tw) / 2, y + (h - font_tiny.h) / 2, &font_tiny, t, fg, fill);
}

static int tiny_w(const char *t) { return gfx_text_width(&font_tiny, t); }

/* ---------------------------------------------------------------- tiles */
typedef enum { T_TOGGLE, T_INT, T_ENUM, T_ACTION, T_MODESEL, T_DECODER, T_MEM, T_BAND } tkind_t;     /* T_BAND: EASY mode station tile, act = index in EB[] */
typedef struct {
    const char *label;
    tkind_t kind;
    uint8_t  sz;                 /* 1 u8, 2 s8, 3 u16, 4 s32, 5 int (ext) */
    size_t   off;                /* offset in settings_t (or index into ext) */
    int32_t  mn, mx, step;
    const char *const *names;    /* T_ENUM / T_TOGGLE labels */
    const char *unit;
    int      act;                /* T_ACTION / T_MODESEL: value */
} tile_t;

#define F(field)  offsetof(settings_t, field)
#define ACT_EVOL_DN 1010             /* EASY SOUND: volume down / up */
#define ACT_EVOL_UP 1011
#define ACT_CLOCK  1009              /* EASY MORE: opens the clock window */
#define ACT_KEYPAD 1008              /* EASY TUNE: type a frequency */
#define ACT_EASY   1007              /* TOOLS / EASY MORE: switch EASY mode on or off */
#define ACT_ESTEP  2000              /* EASY TUNE: ACT_ESTEP + k = tune by ESTEP_HZ[k] */
#define ACT_SETUP  1006              /* TOOLS menu: run the setup wizard again */
#define ACT_TOOLS  1005              /* MODE menu: opens TOOLS */
#define ACT_SAT    1004              /* HARD menu: opens the satellites window */
#define ACT_LOG    1003              /* HARD menu: opens the listening log */
#define ACT_FLTPRE 1002              /* AUDIO menu: next filter preset for the current mode */
#define ACT_WORLD 1001               /* MODE menu: opens the WORLD MAP window */
#define ACT_RDS   1000               /* T_ACTION value of the MODE menu's RDS tile (UIA_* are small) */
static const char *const ONOFF[] = { "Disable", "Enable" };
static const char *const ANT[]   = { "50 Ohm", "Hi-Z" };
static const char *const VBAT[]  = { "Standart", "Low" };
static const char *const AGCN[]  = { "OFF", "FAST", "MEDIUM", "SLOW", "LONG" };
static const char *const EQN[]   = { "OFF", "SOFT", "LIVE", "CLUB", "ROCK", "BASS", "JAZZ", "POP", "VOICE" };
static const char *const THEMN[] = { "GALENA", "CLASSIC", "AMBER", "NEON", "DAY", "NIGHT" };   /* THEMES[] order */
static const char *const NRM[]   = { "CLASSIC", "SUBTRACT", "LSA", "MINSTAT", "IMPULSE", "VOICE", "STOCK", "NEURAL" };   /* AP_NRM_* (NEURAL: the Cooee NR network, only in a build with HN=1) */
static const char *const COLN[]  = { "RAINBOW", "GREEN", "GREY", "BLUE", "FIRE", "ICE", "PLASMA", "VIRIDIS",
                                     "MAGMA", "AMBER", "SPECTRUM", "NEON" };           /* spectrum.c palettes */
static const char *const OVLN[]  = { "AUTO", "MANUAL" };
static const char *const ANFN[]  = { "OFF", "LIGHT", "STRONG" };
static const char *const NPRN[]  = { "MANUAL", "VOICE", "CW", "HOME", "QRN" };
static const char *const SCSRC[] = { "MEMORIES", "BAND" };
static const char *const PWRN[]  = { "NORMAL", "ECO", "MAX ECO" };
static const char *const CPUN[]  = { "MAX", "1/2" };
static const char *const EMIN[]  = { "OFF", "LOW", "HIGH" };
static const char *const LRCH[]  = { "COLOR", "APID64", "APID65", "APID66", "APID67", "APID68", "APID69" };
static const char *const LRMD[]  = { "OQPSK", "QPSK" };
static const char *const PHN[]   = { "POWER OFF", "SLEEP" };
static const char *const TFN[]   = { "OFF", "LOW", "MID", "HIGH" };
static const char *const RDON[]  = { "SNR", "dBm" };
static const char *const FILLN[] = { "SOLID", "GRADIENT", "LINE", "PALETTE", "BARS", "GLOW" };
static const char *const LINEN[] = { "THEME", "WHITE", "YELLOW", "GREEN", "CYAN", "ORANGE", "RED", "MAGENTA" };
static const char *const NBC[]   = { "1", "2", "3", "4", "5 CUBIC", "6 CUBIC" };
static const char *const BAUDN[] = { "45.45", "50", "75" };
static const char *const SHIFTN[] = { "85", "170", "425", "450", "850" };

static const tile_t T_HARD[] = {
    { "EN1 reverse", T_TOGGLE, 1, F(enc1_rev), 0, 1, 1, ONOFF, NULL, 0 },
    { "EN2 reverse", T_TOGGLE, 1, F(enc2_rev), 0, 1, 1, ONOFF, NULL, 0 },
    { "Vbat control", T_TOGGLE, 1, F(vbat_low), 0, 1, 1, VBAT, NULL, 0 },
    { "SW antenna",  T_TOGGLE, 1, F(ant_hiz), 0, 1, 1, ANT, NULL, 0 },
    { "PREAMP",      T_TOGGLE, 1, F(preamp), 0, 1, 1, ONOFF, NULL, 0 },
    { "ATT",         T_INT,    1, F(att_db), 0, 30, 1, NULL, "dB", 0 },
    { "RF GAIN",     T_INT,    1, F(rf_gain), 0, 59, 1, NULL, "", 0 },
    { "LNA/MIX1 GR", T_TOGGLE, 1, F(lna_gr), 0, 1, 1, ONOFF, NULL, 0 },
    { "MIX/MIX2 GR", T_TOGGLE, 1, F(mix_gr), 0, 1, 1, ONOFF, NULL, 0 },
    { "F correct",   T_INT,    4, F(fcorr_hz), -20000, 20000, 1, NULL, "Hz", 0 },
    { "USB audio",   T_TOGGLE, 1, F(usb_audio), 0, 1, 1, ONOFF, NULL, 0 },
    { "POWER",       T_ENUM,   1, F(power_mode), 0, 2, 1, PWRN, NULL, 0 },          /* battery saver */
    { "Overload",    T_ENUM,   1, F(ovl_manual), 0, 1, 1, OVLN, NULL, 0 },        /* AUTO: IF gain backs off while it clips; MANUAL: only RF GAIN */
    { "Batt warn",   T_TOGGLE, 1, F(batt_warn), 0, 1, 1, ONOFF, NULL, 0 },        /* blink + dim at 15 % / 5 % */
    { "CPU speed",   T_ENUM,   1, F(cpu_step), 0, 1, 1, CPUN, NULL, 0 },          /* MAX 480 MHz, 1/2 = 240: moves the clock spurs */
};
static const tile_t T_AUDIO[] = {
    { "AGC MODE",    T_ENUM,   1, F(agc_mode), 0, AGC_COUNT - 1, 1, AGCN, NULL, 0 },
    { "AGC LIM",     T_INT,    1, F(agc_lim), 10, 100, 1, NULL, "%", 0 },
    { "MANUAL GAIN", T_INT,   2, F(man_gain), -60, 60, 1, NULL, "dB", 0 },   /* audio gain with AGC MODE = OFF */
    { "AGC GAIN",    T_INT,    1, F(agc_gain), 0, 100, 1, NULL, "dB", 0 },
    { "EQ TYPE",     T_ENUM,   1, F(eq_type), 0, 8, 1, EQN, NULL, 0 },
    { "WFM stereo",  T_TOGGLE, 1, F(wfm_stereo), 0, 1, 1, ONOFF, NULL, 0 },
    { "SQL",         T_TOGGLE, 1, F(sql_on), 0, 1, 1, ONOFF, NULL, 0 },
    { "SQL Threshold", T_INT,  1, F(sql_thresh), 0, 100, 1, NULL, "", 0 },
    { "Adaptive SQL", T_TOGGLE, 1, F(asql_on), 0, 1, 1, ONOFF, NULL, 0 },
    { "Filter preset", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_FLTPRE },   /* narrow / normal / wide for this mode */
};

/* NOISE: everything that fights noise, in the order the signal meets it (NB on the I/Q, then auto notch, NR, notch) */
static const tile_t T_NOISE[] = {
    { "Noise preset", T_ENUM,  1, F(noise_preset), 0, 4, 1, NPRN, NULL, 0 }, /* voice / CW / home noise / QRN: sets NB, NR, auto notch */
    { "NB",          T_TOGGLE, 1, F(nb_on), 0, 1, 1, ONOFF, NULL, 0 },
    { "NB Threshold", T_INT,   1, F(nb_thresh), 1, 50, 1, NULL, "", 0 },
    { "NB Config",   T_ENUM,   1, F(nb_config), 0, 5, 1, NBC, NULL, 0 },
    { "NR",          T_TOGGLE, 1, F(nr_on), 0, 1, 1, ONOFF, NULL, 0 },
    { "NR Threshold", T_INT,   1, F(nr_thresh), 1, 10, 1, NULL, "", 0 },
    { "NR Model",    T_ENUM,   1, F(nr_model), 0, COOEE_HN ? 7 : 6, 1, NRM, NULL, 0 },   /* volume knob while selected */
    { "NR Mix",      T_INT,    2, F(nr_mix), 0, 10, 1, NULL, "x3%", 0 },     /* gives back part of the original audio: less "water" */
    { "Auto notch",  T_ENUM,   1, F(anf_mode), 0, 2, 1, ANFN, NULL, 0 },     /* removes steady tones / heterodynes by itself (not CW, not WFM) */
    { "Notch",       T_TOGGLE, 1, F(notch_on), 0, 1, 1, ONOFF, NULL, 0 },
    { "Notch freq",  T_INT,    3, F(notch_hz), 100, 4000, 10, NULL, "Hz", 0 },
    { "EMI reduce",  T_ENUM,   1, F(emi_mode), 0, 2, 1, EMIN, NULL, 0 },     /* redraw the screen less often while idle: less display noise in the signal */
};
static const tile_t T_VISUAL[] = {
    { "THEME",       T_ENUM,   1, F(theme), 0, NTHEMES - 1, 1, THEMN, NULL, 0 },   /* volume knob while selected */
    { "BRIGHT MIN",  T_INT,    1, F(bright_min), 1, 100, 1, NULL, "", 0 },
    { "BRIGHT MAX",  T_INT,    1, F(bright_max), 1, 100, 1, NULL, "", 0 },
    { "REDUCE TIME", T_INT,    1, F(reduce_time), 0, 240, 5, NULL, "sec", 0 },
    { "SLEEP TIME",  T_INT,    1, F(sleep_time), 0, 240, 5, NULL, "sec", 0 },
    { "LCD SLEEP",   T_TOGGLE, 1, F(lcd_sleep), 0, 1, 1, ONOFF, NULL, 0 },
    { "FFT ave",     T_INT,    1, F(fft_ave), 0, 10, 1, NULL, "", 0 },
    { "FFT max",     T_INT,    2, F(fft_max), -60, 0, 5, NULL, "dB", 0 },      /* top of the level scale: lower it to brighten weak signals */
    { "FFT min",     T_INT,    2, F(fft_min), -120, -30, 5, NULL, "dB", 0 },   /* bottom of the scale (noise floor): raise it for more contrast */
    { "FFT color",   T_ENUM,   1, F(fft_color), 0, 11, 1, COLN, NULL, 0 },          /* waterfall palette */
    { "FFT fill",    T_ENUM,   1, F(fft_fill), 0, 5, 1, FILLN, NULL, 0 },
    { "FFT line",    T_ENUM,   1, F(fft_line), 0, 7, 1, LINEN, NULL, 0 },
    { "FFT peak",    T_TOGGLE, 1, F(fft_peak), 0, 1, 1, ONOFF, NULL, 0 },
    { "FFT grid",    T_TOGGLE, 1, F(fft_grid), 0, 1, 1, ONOFF, NULL, 0 },
    { "Readout",     T_ENUM,   1, F(meter_dbm), 0, 1, 1, RDON, NULL, 0 },          /* next to the S-meter: SNR or dBm */
    { "Pan percent", T_INT,    1, F(pan_percent), 10, 90, 5, NULL, "", 0 },
    { "WTF delay",   T_INT,    1, F(wtf_delay), 0, 10, 1, NULL, "", 0 },
    { "WTF Gain",    T_INT,    1, F(wtf_gain), 0, 100, 5, NULL, "", 0 },
    { "IF offset",   T_TOGGLE, 1, F(if_shift_on), 0, 1, 1, ONOFF, NULL, 0 },      /* ON: dial above the LO (black strip at the right); OFF: dial on the LO */
    { "IF off kHz",  T_INT,    1, F(if_shift_khz), 1, 40, 1, NULL, "kHz", 0 },
};
static const tile_t T_MODE[] = {
    { "USB", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_USB },
    { "LSB", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_LSB },
    { "AM",  T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_AM },
    { "NFM", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_NFM },
    { "WFM", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_WFM },
    { "CW",  T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_CW },
    { "SAM", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_SAM },
    { "Decoder", T_DECODER, 1, F(decoder), 0, DEC_COUNT - 1, 1, NULL, NULL, 0 },
    { "Min SNR", T_INT,     2, F(min_snr), -30, 30, 1, NULL, "dB", 0 },
    { "RTTY baud", T_ENUM,  1, F(rtty_baud_i), 0, 2, 1, BAUDN, NULL, 0 },
    { "RTTY shift", T_ENUM, 1, F(rtty_shift_i), 0, 4, 1, SHIFTN, NULL, 0 },
    { "RTTY reverse", T_TOGGLE, 1, F(rtty_rev), 0, 1, 1, ONOFF, NULL, 0 },
    { "TOOLS",     T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_TOOLS },     /* scanner, satellites, log, map, RDS */
    { "LRPT image", T_ENUM, 1, F(lrpt_chan), 0, 6, 1, LRCH, NULL, 0 },      /* Meteor LRPT: colour or one channel */
    { "LRPT mod", T_ENUM, 1, F(lrpt_qpsk), 0, 1, 1, LRMD, NULL, 0 },        /* OQPSK (M2-3, M2-4) or QPSK (old M2) */
};

/* TOOLS: scanner, satellites, log, world map, RDS (opened from the MODE menu, last tile) */
static const tile_t T_TOOLS[] = {
    { "Scanner",   T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_SCAN_TOGGLE },   /* start / stop */
    { "Scan from", T_ENUM,   1, F(scan_src), 0, 1, 1, SCSRC, NULL, 0 },
    { "Scan level", T_INT,   2, F(scan_thr), -120, -20, 1, NULL, "dBm", 0 },
    { "Scan hold", T_INT,    2, F(scan_hold), 1, 30, 1, NULL, "s", 0 },
    { "Satellites", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_SAT },         /* passes + Doppler tracking */
    { "Listen log", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_LOG },        /* list of what was heard */
    { "Log add",   T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_LOG_ADD },     /* log this frequency now */
    { "RDS", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_RDS },      /* opens the RDS window, FM band only */
    { "World map", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_WORLD },   /* map, day/night, FT8 stations */
    { "Solar flux", T_INT, 3, F(sfi), 60, 300, 5, NULL, "SFI", 0 },                 /* band tiles: how active the Sun is (about 70 quiet .. 200 active) */
    { "Setup wizard", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_SETUP },       /* the first-run questions again */
    { "Easy mode", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_EASY },          /* big-tile interface for beginners; EXPERT button to come back */
    { "Touch filter", T_ENUM,  1, F(touch_filter), 0, 3, 1, TFN, NULL, 0 },        /* ignores ghost touches: the contact must last 40/60/80 ms */
    { "Power hold", T_ENUM,   1, F(power_hold), 0, 1, 1, PHN, NULL, 0 },          /* hold the power button: switch off (stock) or SLEEP (wakes at once) */
    { "Freq color", T_TOGGLE, 1, F(freq_prop), 0, 1, 1, ONOFF, NULL, 0 },         /* the frequency takes the propagation colour of its band */
    { "Enc filter", T_ENUM, 1, F(enc_filter), 0, 2, 1, EMIN, NULL, 0 },        /* worn encoders: recovers a lost edge, drops contact chatter */
};
static const tile_t T_CLOCKM[] = {
    { "Hour",   T_INT, 5, 0, 0, 23, 1, NULL, "", 0 },
    { "Minute", T_INT, 5, 1, 0, 59, 1, NULL, "", 0 },
    { "Second", T_INT, 5, 2, 0, 59, 1, NULL, "", 0 },
    { "SET (UTC)", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_SET_CLOCK },
    { "Time zone", T_INT, 2, F(tz_h), -12, 14, 1, NULL, "h", 0 },        /* volume knob: local time = UTC + zone */
    { "Day",    T_INT, 5, 3, 1, 31, 1, NULL, "", 0 },
    { "Month",  T_INT, 5, 4, 1, 12, 1, NULL, "", 0 },
    { "Year",   T_INT, 5, 5, 2024, 2099, 1, NULL, "", 0 },
    { "SET DATE", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_SET_DATE },
};
/* ---- EASY mode: friendly tiles. LISTEN = what to hear (coloured by how open the band is now, propagation.h),
 * TUNE = step buttons and modes, SOUND, SCREEN, MORE. Everything uses the normal tile machinery. */
typedef struct { const char *name; uint32_t hz; uint8_t mode; float f_mhz; } eband_t;      /* f_mhz 0: local (VHF/UHF/FM), no grade */
static const eband_t EB[15] = {
    { "FM Radio",   98000000u, DM_WFM, 0 },      { "AM Radio",    1000000u, DM_AM, 1.0f },    { "Shortwave 49m", 6000000u, DM_AM, 6.0f },
    { "Shortwave 41m", 7300000u, DM_AM, 7.3f },  { "Shortwave 31m", 9700000u, DM_AM, 9.7f },
    { "Shortwave 25m", 11800000u, DM_AM, 11.8f }, { "Shortwave 19m", 15400000u, DM_AM, 15.4f }, { "Shortwave 16m", 17700000u, DM_AM, 17.7f },
    { "Airplanes",  124000000u, DM_AM, 0 },      { "Boats (VHF)", 156800000u, DM_NFM, 0 },   { "Walkie PMR", 446100000u, DM_NFM, 0 },
    { "CB radio",    27185000u, DM_AM, 27.2f },  { "Hams 2 m",   145500000u, DM_NFM, 0 },
    { "Hams 20 m",   14200000u, DM_USB, 14.2f }, { "Hams 40 m",    7100000u, DM_LSB, 7.1f } };
static const int32_t ESTEP_HZ[8] = { -1000000, -100000, -10000, -1000, 1000000, 100000, 10000, 1000 };
static const char *const EZ_ONOFF[] = { "OFF", "ON" };
static const char *const EZ_OUT[]   = { "PHONES", "SPEAKER", "BOTH" };
static const tile_t T_E_LISTEN[15] = {
    { "FM Radio", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 0 },  { "AM Radio", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 1 },
    { "SW 49m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 2 },    { "SW 41m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 3 },
    { "SW 31m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 4 },    { "SW 25m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 5 },
    { "SW 19m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 6 },    { "SW 16m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 7 },
    { "Air", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 8 },       { "Boats", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 9 },
    { "PMR", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 10 },      { "CB", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 11 },
    { "2 m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 12 },      { "20 m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 13 },
    { "40 m", T_BAND, 0, 0, 0, 0, 0, NULL, NULL, 14 },
};
static const tile_t T_E_TUNE[15] = {
    { "-1 MHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 0 },   { "-100 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 1 },
    { "-10 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 2 },  { "-1 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 3 },
    { "Type freq", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_KEYPAD },
    { "+1 MHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 4 },   { "+100 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 5 },
    { "+10 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 6 },  { "+1 kHz", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_ESTEP + 7 },
    { "Scan", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_SCAN_TOGGLE },
    { "AM", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_AM },    { "FM", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_NFM },
    { "FM RADIO", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_WFM }, { "SSB UP", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_USB },
    { "SSB LOW", T_MODESEL, 0, 0, 0, 0, 0, NULL, NULL, DM_LSB },
};
static const tile_t T_E_SOUND[11] = {
    { "Volume -", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_EVOL_DN },  { "Volume +", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_EVOL_UP },
    { "Noise cut", T_TOGGLE, 1, F(nr_on), 0, 1, 1, EZ_ONOFF, NULL, 0 },     { "Click filter", T_TOGGLE, 1, F(nb_on), 0, 1, 1, EZ_ONOFF, NULL, 0 },
    { "Auto volume", T_ENUM, 1, F(agc_mode), 0, AGC_COUNT - 1, 1, AGCN, NULL, 0 },
    { "Hiss mute", T_TOGGLE, 1, F(sql_on), 0, 1, 1, EZ_ONOFF, NULL, 0 },    { "Output", T_ENUM, 1, F(out), 0, 2, 1, EZ_OUT, NULL, 0 },
    { "Tone", T_ENUM, 1, F(eq_type), 0, 8, 1, EQN, NULL, 0 },               { "Noise mode", T_ENUM, 1, F(noise_preset), 0, 4, 1, NPRN, NULL, 0 },
    { "Filter", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_FLTPRE },
    { "Screen noise", T_ENUM, 1, F(emi_mode), 0, 2, 1, EMIN, NULL, 0 },
};
static const tile_t T_E_SCREEN[4] = {
    { "Theme", T_ENUM, 1, F(theme), 0, NTHEMES - 1, 1, THEMN, NULL, 0 },   { "Brightness", T_INT, 1, F(bright_max), 10, 100, 10, NULL, "%", 0 },
    { "Touch filter", T_ENUM, 1, F(touch_filter), 0, 3, 1, TFN, NULL, 0 }, { "Battery alert", T_TOGGLE, 1, F(batt_warn), 0, 1, 1, EZ_ONOFF, NULL, 0 },
};
static const tile_t T_E_MORE[12] = {
    { "World map", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_WORLD },  { "Satellites", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_SAT },
    { "Clock", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_CLOCK },      { "Listen log", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_LOG },
    { "RDS", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_RDS },
    { "Time zone", T_INT, 2, F(tz_h), -12, 14, 1, NULL, "h", 0 },     { "Solar flux", T_INT, 3, F(sfi), 60, 300, 10, NULL, "SFI", 0 },
    { "Setup wizard", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_SETUP }, { "Easy mode", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, ACT_EASY },
    { "Scanner", T_ACTION, 0, 0, 0, 0, 0, NULL, NULL, UIA_SCAN_TOGGLE },
    { "Power hold", T_ENUM, 1, F(power_hold), 0, 1, 1, PHN, NULL, 0 },
    { "Freq color", T_TOGGLE, 1, F(freq_prop), 0, 1, 1, ONOFF, NULL, 0 },
};
static const char *const DECN[DEC_COUNT] = { "OFF", "CW", "RTTY", "FT8", "FT4", "WSPR", "SONDE", "HORUS",
                                              "APRS", "AIS", "POCSAG", "SSTV", "MESH", "NAVTEX", "WEFAX", "LRPT" };

static const tile_t *tiles(view_t v, int *n)
{
    switch (v) {
    case V_HARD:   *n = (int)(sizeof T_HARD / sizeof T_HARD[0]); return T_HARD;
    case V_AUDIO:  *n = (int)(sizeof T_AUDIO / sizeof T_AUDIO[0]); return T_AUDIO;
    case V_VISUAL: *n = (int)(sizeof T_VISUAL / sizeof T_VISUAL[0]); return T_VISUAL;
    case V_MODE:   *n = (int)(sizeof T_MODE / sizeof T_MODE[0]); return T_MODE;
    case V_NOISE:  *n = (int)(sizeof T_NOISE / sizeof T_NOISE[0]); return T_NOISE;
    case V_TOOLS:  *n = (int)(sizeof T_TOOLS / sizeof T_TOOLS[0]); return T_TOOLS;
    case V_CLOCK:  *n = (int)(sizeof T_CLOCKM / sizeof T_CLOCKM[0]); return T_CLOCKM;
    case V_E_LISTEN: *n = 15; return T_E_LISTEN;
    case V_E_TUNE:   *n = 15; return T_E_TUNE;
    case V_E_SOUND:  *n = 11; return T_E_SOUND;
    case V_E_SCREEN: *n = 4;  return T_E_SCREEN;
    case V_E_MORE:   *n = 12; return T_E_MORE;
    default: *n = 0; return NULL;
    }
}

static int32_t tget(const tile_t *t)
{
    if (t->sz == 5) return s_clock[t->off];
    const uint8_t *p = (const uint8_t *)S + t->off;
    switch (t->sz) {
    case 1: return *p;
    case 2: return *(const int8_t *)p;
    case 3: { uint16_t v; memcpy(&v, p, 2); return v; }
    case 4: { int32_t v; memcpy(&v, p, 4); return v; }
    }
    return 0;
}
static void tset(const tile_t *t, int32_t v)
{
    if (v < t->mn) v = t->mn;
    if (v > t->mx) v = t->mx;
    if (t->sz == 5) { s_clock[t->off] = v; return; }
    uint8_t *p = (uint8_t *)S + t->off;
    switch (t->sz) {
    case 1: *p = (uint8_t)v; break;
    case 2: *(int8_t *)p = (int8_t)v; break;
    case 3: { uint16_t u = (uint16_t)v; memcpy(p, &u, 2); break; }
    case 4: memcpy(p, &v, 4); break;
    }
}

#define TILE_W 90
#define TILE_H 50
#define TILE_X0 8
#define TILE_DX 94
#define TILE_Y0 (CONT_Y + 22)
#define TILE_DY 56
#define TILES_PER_ROW 5

/* A menu with more than 3 rows of tiles (AUDIO) uses a compact grid so the 4th row clears
 * the button bar: 40 px tiles every 43 px. */
#define TILE_H_C  40
#define TILE_DY_C 43
static bool tile_compact(void) { int n; return tiles(s_view, &n) && n > 3 * TILES_PER_ROW; }
static int  tile_h(void)  { return tile_compact() ? TILE_H_C : TILE_H; }
static void tile_rect(int i, int *x, int *y)
{
    *x = TILE_X0 + (i % TILES_PER_ROW) * TILE_DX;
    *y = TILE_Y0 + (i / TILES_PER_ROW) * (tile_compact() ? TILE_DY_C : TILE_DY);
}

/* FFT min at its lowest setting = AUTO: the stock scale (top -20 dB, 60 dB span); FFT max is then ignored and drawn dim */
#define FFT_AUTO_MIN (-120)
static bool fft_auto(void) { return S->fft_min <= FFT_AUTO_MIN; }

static void tile_value(const tile_t *t, char *b, size_t n)
{
    int32_t v = tget(t);
    switch (t->kind) {
    case T_TOGGLE: case T_ENUM: snprintf(b, n, "%s", t->names[v]); break;
    case T_INT:
        if (t->unit && t->unit[0]) snprintf(b, n, "%ld %s", (long)v, t->unit); else snprintf(b, n, "%ld", (long)v);
        if (t->off == F(reduce_time) || t->off == F(sleep_time)) { if (v == 0) snprintf(b, n, "OFF"); }
        if (t->off == F(fft_min) && v <= FFT_AUTO_MIN) snprintf(b, n, "AUTO");
        if (t->sz == 2 && t->off == F(tz_h)) { if (v == 0) snprintf(b, n, "UTC"); else snprintf(b, n, "UTC%+ld", (long)v); }
        break;
    case T_DECODER: snprintf(b, n, "%s", DECN[S->decoder]); break;
    default: b[0] = 0; break;
    }
}

static void prop_where(float *lat, float *lon);
static bool prop_clock_ok(void);
static int prop_time_key(void);
static int64_t prop_utc_s(void);
static void draw_eband(const eband_t *b, int x, int y, int th)
{
    float lat, lon; prop_where(&lat, &lon);
    prop_q_t q = b->f_mhz <= 0.0f ? PQ_LOCAL : prop_grade(b->f_mhz, prop_cos_zenith(lat, lon, prop_utc_s()), (int)S->sfi);
    if (!prop_clock_ok() && q != PQ_LOCAL) q = PQ_CLOSED;
    const gfx_color_t fill = q == PQ_GOOD ? RGB(22, 118, 56) : q == PQ_FAIR ? RGB(150, 118, 18) : q == PQ_POOR ? RGB(140, 40, 40)
                           : q == PQ_LOCAL ? RGB(30, 78, 128) : RGB(50, 54, 62);
    const int64_t df = (int64_t)S->freq_hz - (int64_t)b->hz;
    const bool cur = S->mode == b->mode && (df < 0 ? -df : df) <= (int64_t)(b->hz / 50u + 20000u);
    rbox(x, y, TILE_W, th, fill, cur ? GREEN : GRID, RB_BEVEL | (cur ? RB_THICK : 0));
    const gfx_font_t *f = gfx_text_width(&font_small, b->name) <= TILE_W - 6 ? &font_small : &font_tiny;
    gfx_text(x + (TILE_W - gfx_text_width(f, b->name)) / 2, y + (f == &font_small ? 5 : 7), f, b->name, RGB(244, 247, 250), fill);
    char fq[20];
    if (b->hz < 2000000u) snprintf(fq, sizeof fq, "%lu kHz", (unsigned long)(b->hz / 1000u));
    else { const unsigned long t = (b->hz + 50000u) / 100000u; snprintf(fq, sizeof fq, "%lu.%lu MHz", t / 10, t % 10); }
    gfx_text(x + (TILE_W - tiny_w(fq)) / 2, y + th - 15, &font_tiny, fq, RGB(220, 226, 232), fill);
}

static void draw_tile(view_t v, int i)
{
    int n; const tile_t *t = tiles(v, &n);
    if (!t || i >= n) return;
    int x, y; tile_rect(i, &x, &y);
    const tile_t *ti = &t[i];
    bool active = (ti->kind == T_MODESEL && S->mode == ti->act);
    const int th = tile_h();
    const bool cmp = th != TILE_H;
    if (ti->kind == T_BAND) { draw_eband(&EB[ti->act], x, y, th); return; }
    rbox(x, y, TILE_W, th, TILE_BG, i == s_sel ? GREEN : GRID, RB_BEVEL | (i == s_sel ? RB_THICK : 0));
    if (ti->kind == T_MODESEL || ti->kind == T_ACTION) {
        const char *lb = (ti->kind == T_MODESEL && ti->act == DM_AM) ? ui_am_name() : ti->label;
        /* mode tiles: big letters; action tiles: the small font, the tiny one when the name is long */
        const gfx_font_t *lf = ti->kind == T_MODESEL && gfx_text_width(&font_med, lb) <= TILE_W - 6 ? &font_med
                             : gfx_text_width(&font_small, lb) <= TILE_W - 6 ? &font_small : &font_tiny;
        int w = gfx_text_width(lf, lb);
        const bool off = ti->kind == T_ACTION && ti->act == ACT_RDS && !rds_band();   /* RDS: FM band only */
        gfx_text(x + (TILE_W - w) / 2, y + (lf == &font_med ? 8 : lf == &font_small ? 12 : 14), lf, lb, off ? DIM : FG, TILE_BG);
        if (off) {
            static const char note[] = "FM band only";
            gfx_text(x + (TILE_W - tiny_w(note)) / 2, y + 33, &font_tiny, note, DIM, TILE_BG);
        }
        if (ti->kind == T_MODESEL) gfx_fill(x + 25, y + th - 8, TILE_W - 50, 3, active ? GREEN : mixc(GREEN, TILE_BG, 70));
        return;
    }
    char val[24]; tile_value(ti, val, sizeof val);
    const bool dim = ti->kind == T_INT && ti->off == F(fft_max) && fft_auto();       /* FFT max: not used while FFT min is AUTO */
    const gfx_color_t vc = dim ? DIM : FG, lc = dim ? DIM : TILE_LBL;
    int lw = tiny_w(ti->label);
    gfx_text(x + (TILE_W - lw) / 2, y + (cmp ? 3 : 6), &font_tiny, ti->label, lc, TILE_BG);
    int vw = gfx_text_width(&font_small, val);
    if (vw > TILE_W - 4) { vw = tiny_w(val); gfx_text(x + (TILE_W - vw) / 2, y + (cmp ? 21 : 28), &font_tiny, val, vc, TILE_BG); }
    else gfx_text(x + (TILE_W - vw) / 2, y + (cmp ? 19 : 24), &font_small, val, vc, TILE_BG);
}

static void title(const char *t)
{
    gfx_fill(0, CONT_Y, 480, 1, BG);
    gfx_fill(0, CONT_Y + 1, 480, 1, GRID);
    gfx_fill(0, CONT_Y + 2, 480, 17, PANEL);                    /* title strip (= BG in the flat theme) */
    int w = gfx_text_width(&font_small, t);
    gfx_fill(0, CONT_Y + 19, 480, 1, TH->round ? mixc(CYAN, BG, 150) : GRID);
    gfx_fill(0, CONT_Y + 20, 480, CONT_H - 20, BG);
    gfx_text((480 - w) / 2, CONT_Y + 2, &font_small, t, FG, PANEL);
}

/* ---------------------------------------------------------------- BAND */
static bool s_band_light;                       /* BAND page turn: skip clearing the whole content area */
static void draw_mem(int cell)
{
    int i = cell - s_band_page * 10;
    int x, y; tile_rect(i, &x, &y);
    const mem_cell_t *m = &S->mem[cell];
    rbox(x, y, TILE_W, TILE_H, TILE_BG, (m->used && m->freq_hz == S->freq_hz) ? GREEN : GRID, RB_BEVEL);
    char l[16], v[24];
    snprintf(l, sizeof l, "M%d", cell + 1);
    if (m->used) snprintf(v, sizeof v, "%lu.%03lu", (unsigned long)(m->freq_hz / 1000000u), (unsigned long)(m->freq_hz / 1000u % 1000u));
    else snprintf(v, sizeof v, "---");
    gfx_text(x + (TILE_W - tiny_w(l)) / 2, y + 6, &font_tiny, l, TILE_LBL, TILE_BG);
    int vw = gfx_text_width(&font_small, v);
    gfx_text(x + (TILE_W - vw) / 2, y + 24, &font_small, v, FG, TILE_BG);
    if (m->used) {
        const char *mn = ui_mode_name(m->mode);
        gfx_text(x + TILE_W - tiny_w(mn) - 3, y + 6, &font_tiny, mn, DIM, TILE_BG);
    }
}

/* ---------------------------------------------------------------- keypad */
static const char *const KEYS[16] = { "1", "2", "3", "MHz", "4", "5", "6", "kHz", "7", "8", "9", "CLR", ".", "0", "<", "X" };
static void key_rect(int i, int *x, int *y, int *w, int *h)
{
    *w = 110; *h = 40;
    *x = 10 + (i % 4) * 116; *y = CONT_Y + 24 + (i / 4) * 42;
}
static void draw_keypad(void)
{
    char t[40]; snprintf(t, sizeof t, "FREQUENCY: %s_", s_keys);
    title(t);
    for (int i = 0; i < 16; ++i) {
        int x, y, w, h; key_rect(i, &x, &y, &w, &h);
        rbox(x, y, w, h, TILE_BG, GRID, RB_BEVEL);
        int tw = gfx_text_width(&font_med, KEYS[i]);
        gfx_text(x + (w - tw) / 2, y + 8, &font_med, KEYS[i], (i % 4 == 3) ? TILE_LBL : FG, TILE_BG);
    }
}

/* ---------------------------------------------------------------- SSTV picture
 * The application owns the picture (RGB565, UI_SSTV_W x UI_SSTV_H, heap) and
 * tells the UI which rows changed. Main view: the picture scaled 11/16 (220 x 176)
 * left of a text panel; tap it for the full-size picture (V_SSTV), tap again to
 * return. */
#define SSTV_TW   220                        /* thumbnail: 320 x 256 * 11/16 */
#define SSTV_TH   176
#define SSTV_TX   0
#define SSTV_PX   (SSTV_TW + 6)              /* text panel */
#define SSTV_LINES 9
static const uint16_t *s_img;
static int  s_img_r0 = 0, s_img_r1 = 0;      /* dirty source rows [r0, r1) */
static bool s_img_full_dirty;
static char s_sstv_txt[SSTV_LINES][32];
static bool s_sstv_txt_dirty;
static bool s_need_full;                     /* leaving the full-screen picture: redraw all */

static bool sstv_layout(void) { return s_img && (S->decoder == DEC_SSTV || S->decoder == DEC_WEFAX || S->decoder == DEC_LRPT); }

void ui_sstv_attach(const uint16_t *img)
{
    s_img = img; s_img_r0 = 0; s_img_r1 = UI_SSTV_H;
    memset(s_sstv_txt, 0, sizeof s_sstv_txt);
    if (!img && s_view == V_SSTV) { s_view = V_MAIN; s_need_full = true; }
    s_content_dirty = true;
}

void ui_sstv_rows(int r0, int r1)
{
    if (r0 < 0) r0 = 0;
    if (r1 > UI_SSTV_H) r1 = UI_SSTV_H;
    if (r0 >= r1) return;
    if (s_img_r0 >= s_img_r1) { s_img_r0 = r0; s_img_r1 = r1; return; }
    if (r0 < s_img_r0) s_img_r0 = r0;
    if (r1 > s_img_r1) s_img_r1 = r1;
}

void ui_sstv_text(int line, const char *t)
{
    if (line < 0 || line >= SSTV_LINES) return;
    if (strncmp(s_sstv_txt[line], t, sizeof s_sstv_txt[0] - 1)) {
        snprintf(s_sstv_txt[line], sizeof s_sstv_txt[0], "%s", t);
        s_sstv_txt_dirty = true;
    }
}

typedef struct { int d0, num, den; } img_ctx;  /* window row r = dest row d0 + r -> src row (d0 + r) * num / den */

static void row_img(int row, uint8_t *p, int w, void *vctx)
{
    const img_ctx *c = vctx;
    int sy = (c->d0 + row) * c->num / c->den;
    if (sy >= UI_SSTV_H) sy = UI_SSTV_H - 1;
    const uint16_t *src = s_img + (size_t)sy * UI_SSTV_W;
    for (int x = 0; x < w; ++x) {
        int sx = x * c->num / c->den;
        uint16_t v = src[sx < UI_SSTV_W ? sx : UI_SSTV_W - 1];
        gfx_put(p + x * 3, RGB((v >> 8) & 0xf8, (v >> 3) & 0xfc, (v << 3) & 0xf8));
    }
}

/* Draw source rows [r0, r1) of the picture scaled by den/num (num/den source px per
 * screen px), the picture's top-left at (x, y). */
static void draw_img_rows(int x, int y, int num, int den, int r0, int r1)
{
    int dh = UI_SSTV_H * den / num, dw = UI_SSTV_W * den / num;
    int d0 = r0 * den / num, d1 = (r1 * den + num - 1) / num;
    if (d1 > dh) d1 = dh;
    if (d0 >= d1 || !s_img) return;
    img_ctx c = { d0, num, den };
    gfx_rows(x, y + d0, dw, d1 - d0, row_img, &c);
}

static void draw_sstv_panel(bool all)
{
    if (!all && !s_sstv_txt_dirty) return;
    s_sstv_txt_dirty = false;
    int y0 = CONT_Y + INFO_H;
    for (int i = 0; i < SSTV_LINES; ++i)
        gfx_text_field(SSTV_PX, y0 + 2 + i * 19, &font_small, s_sstv_txt[i], (480 - SSTV_PX) / font_small.w,
                       i == 0 ? TILE_LBL : FG, BG);
}

static void draw_sstv_main(bool all)
{
    int y0 = CONT_Y + INFO_H;
    if (all) { s_img_r0 = 0; s_img_r1 = UI_SSTV_H; }
    if (s_img_r0 < s_img_r1) {
        draw_img_rows(SSTV_TX, y0, 16, 11, s_img_r0, s_img_r1);
        s_img_r0 = s_img_r1 = 0;
    }
    draw_sstv_panel(all);
}

#define SSTV_FX ((480 - UI_SSTV_W) / 2)
#define SSTV_FY (320 - UI_SSTV_H - 4)
static void draw_sstv_full(void)
{
    if (s_img_full_dirty) {
        s_img_full_dirty = false;
        gfx_fill(0, 0, 480, 320, BG);
        gfx_text(SSTV_FX, 6, &font_small, s_sstv_txt[0], TILE_LBL, BG);
        gfx_text(480 - SSTV_FX - gfx_text_width(&font_small, "tap: back"), 6, &font_small, "tap: back", DIM, BG);
        s_img_r0 = 0; s_img_r1 = UI_SSTV_H;
    }
    if (s_img_r0 < s_img_r1) { draw_img_rows(SSTV_FX, SSTV_FY, 1, 1, s_img_r0, s_img_r1); s_img_r0 = s_img_r1 = 0; }
}

/* ---------------------------------------------------------------- main view */
static int spec_heights(int *hs, int *hw, int *y_spec, int *y_scale, int *y_wf, int *y_dec)
{
    int dec = S->decoder != DEC_OFF ? DEC_LINES * DEC_LH : 0;
    int avail = CONT_H - INFO_H - SCALE_H - dec;
    *hs = avail * S->pan_percent / 100;
    *hw = avail - *hs;
    if (*hw > WF_ROWS) { *hs += *hw - WF_ROWS; *hw = WF_ROWS; }
    *y_spec = CONT_Y + INFO_H;
    *y_scale = *y_spec + *hs;
    *y_wf = *y_scale + SCALE_H;
    *y_dec = *y_wf + *hw;
    return dec;
}

/* what the frequency scale was last drawn for: the labels depend on the dial and the
 * zoom, so draw_main_content() redraws the strip when either changes */
static double s_scale_centre = -1.0, s_scale_hpc = -1.0;

static void draw_scale(int y)
{
    gfx_fill(0, y, 480, SCALE_H, TH->scale_bg);
    s_scale_centre = ST->centre_hz; s_scale_hpc = ST->hz_per_col;
    if (ST->hz_per_col <= 0) return;
    /* a label every 120 px, at round frequencies */
    double span = ST->hz_per_col * 480.0;
    double stepf = span / 4.0;
    static const double nice[] = { 1e3, 2e3, 5e3, 1e4, 2e4, 25e3, 5e4, 1e5 };
    double st = nice[0];
    for (unsigned i = 0; i < sizeof nice / sizeof nice[0]; ++i) if (nice[i] <= stepf) st = nice[i];
    double f0 = ST->centre_hz - 240.0 * ST->hz_per_col;
    double first = ((long long)(f0 / st) + 1) * st;
    for (double f = first; f < f0 + span; f += st) {
        int x = (int)((f - f0) / ST->hz_per_col);
        char b[16];
        snprintf(b, sizeof b, "%.3f", f / 1e6);
        gfx_fill(x, y, 1, 4, YELLOW);
        int w = tiny_w(b);
        if (x - w / 2 >= 0 && x + w / 2 < 480) gfx_text(x - w / 2, y + 1, &font_tiny, b, YELLOW, TH->scale_bg);
    }
    /* amateur bands: a 2 px bar along the bottom of the strip, where the band is on screen */
    const band_t *prev = NULL; int x0 = 0;
    for (int x = 0; x <= 480; ++x) {
        const band_t *bd = NULL;
        if (x < 480) {
            double f = f0 + (x + 0.5) * ST->hz_per_col;
            bd = (f >= 0 && f < 4e9) ? band_of((uint32_t)f) : NULL;
        }
        if (bd != prev) {
            if (prev) gfx_fill(x0, y + SCALE_H - 2, x - x0, 2, GREEN);
            x0 = x; prev = bd;
        }
    }
}

/* ---- RTTY tuning view: the panorama is an audio scope (about 500 Hz wide) with a guide line on mark and on space.
 * Tune with the knob until the two peaks sit on the two lines; the shift setting decides how far apart the lines are. ---- */
static bool rtty_layout(void) { return S->decoder == DEC_RTTY; }
#define RT_MARK  RGB(255, 110, 40)
#define RT_SPACE RGB(70, 210, 255)
static float rt_shift(void) { static const float SH[] = { 85, 170, 425, 450, 850 }; return SH[S->rtty_shift_i < 5 ? S->rtty_shift_i : 1]; }
static bool  rt_rev(void)   { return ((S->mode == DM_USB) ^ (S->rtty_rev != 0)) != 0; }      /* as the decoder: USB inverts mark and space */

static void draw_rtty_scale(int y)
{
    const float span = rtty_view_span(rt_shift()), lo = RTTY_CENTRE_HZ - span / 2, hpc = span / 480.0f;
    gfx_fill(0, y, 480, SCALE_H, TH->scale_bg);
    const int step = span <= 700 ? 100 : span <= 1500 ? 200 : 500;
    for (int f = ((int)lo / step + 1) * step; f < lo + span; f += step) {
        const int x = (int)(((float)f - lo) / hpc);
        char b[8]; snprintf(b, sizeof b, "%d", f);
        gfx_fill(x, y, 1, 4, YELLOW);
        const int w = tiny_w(b);
        if (x - w / 2 >= 0 && x + w / 2 < 480) gfx_text(x - w / 2, y + 1, &font_tiny, b, YELLOW, TH->scale_bg);
    }
    gfx_text(2, y + SCALE_H - font_tiny.h, &font_tiny, "Hz", DIM, TH->scale_bg);
}

static void draw_rtty_lines(int ys, int hs, int yw, int hw)
{
    const float span = rtty_view_span(rt_shift()), lo = RTTY_CENTRE_HZ - span / 2, hpc = span / 480.0f;
    for (int k = 0; k < 2; ++k) {
        const float f = RTTY_CENTRE_HZ + (k ? 0.5f : -0.5f) * rt_shift();
        const bool is_mark = (k == 0) != rt_rev();                 /* the lower tone is the mark unless reversed */
        const gfx_color_t c = is_mark ? RT_MARK : RT_SPACE;
        const int x = (int)((f - lo) / hpc + 0.5f);
        if (x < 1 || x > 478) continue;
        for (int r = 0; r < hs; r += 4) gfx_fill(x, ys + r, 1, r + 2 <= hs ? 2 : hs - r, c);          /* dashed: the signal stays visible under it */
        for (int r = 0; r < hw; r += 4) gfx_fill(x, yw + r, 1, r + 2 <= hw ? 2 : hw - r, c);
        gfx_text(k ? x - 2 - font_tiny.w : x + 3, ys + 1, &font_tiny, is_mark ? "M" : "S", c, SP->c_bg);
    }
}

static void draw_decodes(int y)
{
    for (int i = 0; i < DEC_LINES; ++i)
        gfx_text_field(2, y + i * DEC_LH, &font_small, i < s_ndec ? s_dec[i] : "", 53, FG, BG);
}

/* one chip of the info line: a capsule (the text sits 9 px in, clear of the curve) */
static void chip(int *x, const char *t, gfx_color_t fg)
{
    const int w = gfx_text_width(&font_small, t) + 18;
    if (*x + w > 396) return;                                   /* the clock owns the right end */
    const gfx_color_t c = mixc(CYAN, BG, 45);
    pillbox(*x, CONT_Y, w, INFO_H, 9, c, c);
    gfx_text(*x + 9, CONT_Y, &font_small, t, fg, c);
    *x += w + 4;
}

static void draw_info(void)
{
    char b[48];
    char dec[16] = "";
    if (S->decoder != DEC_OFF) snprintf(dec, sizeof dec, "%s%s", DECN[S->decoder], ST->decoder_busy ? " *" : "");
    char step[12]; uint32_t st = ui_steps[S->step_i];
    if (st >= 1000) snprintf(step, sizeof step, "%lukHz", (unsigned long)(st / 1000)); else snprintf(step, sizeof step, "%luHz", (unsigned long)st);
    const band_t *bnd = band_of(S->freq_hz);
    const int span_k = ST->hz_per_col > 0 ? (int)(ST->hz_per_col * 480.0 / 1000.0 + 0.5) : 0;     /* the width of the panorama */
    snprintf(b, sizeof b, "%d|%s|%s|%d|%.8s|%.6s|%d", span_k, step, dec, S->mode == DM_WFM && ST->stereo, S->mode == DM_WFM ? ST->rds_ps : "", bnd ? bnd->name : "", ST->scan_on);
    if (changed(E_INFO, b)) {
        gfx_fill(0, CONT_Y, 398, INFO_H, BG);
        int x = 4;
        if (S->mode == DM_WFM && ST->rds_ps[0]) chip(&x, ST->rds_ps, YELLOW);
        else if (S->mode != DM_WFM && bnd) chip(&x, bnd->name, GREEN);          /* the amateur band we are in */
        if (S->mode == DM_WFM && ST->stereo) chip(&x, "STEREO", GREEN);
        if (dec[0]) chip(&x, dec, ST->decoder_busy ? GREEN : CYAN);
        if (ST->scan_on) chip(&x, "SCAN", ORANGE);
        char t[24];
        if (span_k >= 1000) snprintf(t, sizeof t, "%d.%d MHz", span_k / 1000, span_k % 1000 / 100); else snprintf(t, sizeof t, "%d kHz", span_k);
        chip(&x, t, FG);
        snprintf(t, sizeof t, "step %s", step);
        chip(&x, t, DIM);
    }
    /* local time = UTC + tz_h (display only); wrap into 0..86399 s, the clock reads 0 before it is set */
    int64_t t = ((ST->utc_ms / 1000 + (int64_t)S->tz_h * 3600) % 86400 + 86400) % 86400;
    snprintf(b, sizeof b, "%02d:%02d:%02d%d", (int)((t / 3600) % 24), (int)((t / 60) % 60), (int)(t % 60), ST->sync_state);
    if (changed(E_CLOCK, b)) {
        b[8] = 0;
        gfx_color_t c = ST->sync_state == 2 ? CYAN : ST->sync_state == 1 ? YELLOW : RED;
        gfx_text_field(400, CONT_Y + 1, &font_small, b, 8, c, BG);
    }
}

static void draw_main_content(bool all)
{
    int hs, hw, ys, ysc, yw, yd;
    int dec = spec_heights(&hs, &hw, &ys, &ysc, &yw, &yd);
    if (all) {
        gfx_fill(0, CONT_Y, 480, CONT_H, BG);
        s_cache[E_INFO][0] = s_cache[E_CLOCK][0] = 0;
        draw_scale(ysc);
        s_dec_dirty = true;
        s_spec_dirty = true;
    }
    draw_info();
    if (sstv_layout()) {                              /* SSTV: picture + text instead of the panorama */
        if (all) gfx_fill(0, CONT_Y + INFO_H, 480, CONT_H - INFO_H, BG);
        draw_sstv_main(all);
        s_spec_dirty = false; s_dec_dirty = false;
        return;
    }
    if (rtty_layout()) {                              /* RTTY: audio scope with the mark / space guide lines */
        static int s_rt_key = -1;
        const int key = S->rtty_shift_i * 4 + (S->rtty_rev ? 2 : 0) + (S->mode == DM_USB ? 1 : 0);
        if (all || key != s_rt_key) { s_rt_key = key; draw_rtty_scale(ysc); }
        if (s_spec_dirty) { spec_draw_at(SP, 0, ys, hs, yw, hw); draw_rtty_lines(ys, hs, yw, hw); s_spec_dirty = false; }
        if (dec && s_dec_dirty) { draw_decodes(yd); s_dec_dirty = false; }
        return;
    }
    /* the dial moved (or the zoom changed) since the scale was drawn: its labels are stale */
    if (!all && (ST->centre_hz != s_scale_centre || ST->hz_per_col != s_scale_hpc)) draw_scale(ysc);
    if (s_spec_dirty) { spec_draw_at(SP, 0, ys, hs, yw, hw); s_spec_dirty = false; }
    if (dec && s_dec_dirty) { draw_decodes(yd); s_dec_dirty = false; }
}

/* ---------------------------------------------------------------- header */
static void draw_battery(int x, int y)
{
    const unsigned cv = (ST->batt_mv + 5u) / 10u;        /* cell voltage in 0.01 V: no flicker below that */
    const int blink = ST->batt_low ? (int)((ST->now_ms / 500u) & 1u) + 1 : 0;      /* low / critical: the outline blinks red */
    char b[28]; snprintf(b, sizeof b, "%d%d%d%u%d%d", ST->batt_pct, ST->charging, ST->batt_full, cv, ST->batt_low, blink);
    if (!changed(E_BAT, b)) return;
    gfx_fill(x, y, 24, 14, BG);
    const gfx_color_t oc = blink == 2 ? RED : FG;
    gfx_rect(x, y, 21, 14, oc);
    gfx_fill(x + 21, y + 4, 3, 6, oc);
    int p = ST->batt_pct < 0 ? 0 : ST->batt_pct > 100 ? 100 : ST->batt_pct;
    gfx_color_t c = p > 40 ? GREEN : p > 15 ? YELLOW : RED;
    if (ST->batt_full) { p = 100; c = GREEN; }
    if (ST->batt_pct >= 0 || ST->batt_full) gfx_fill(x + 2, y + 2, 17 * p / 100, 10, ST->charging && !ST->batt_full ? CYAN : c);
    if (ST->charging && !ST->batt_full) {                /* white lightning bolt in the middle of the icon */
        static const uint8_t BOLT[7] = { 0x03, 0x06, 0x0c, 0x1f, 0x06, 0x0c, 0x18 };   /* 5 columns, bit 4 = left */
        for (int r = 0; r < 7; ++r)
            for (int k = 0; k < 5; ++k)
                if (BOLT[r] & (1u << (4 - k))) gfx_fill(x + 8 + k, y + 3 + r, 1, 1, FG);
    }
    /* the voltage, left of the icon ("4.05V", 5 cells of the tiny font; blank while unknown) */
    char v[8] = "";
    if (cv) snprintf(v, sizeof v, "%u.%02uV", cv / 100u, cv % 100u);
    gfx_text_field(x - 3 - 5 * font_tiny.w, y, &font_tiny, v, 5, ST->batt_full ? GREEN : ST->charging ? CYAN : c, BG);
}

static void indicator(int e, int x, int w, const char *t, gfx_color_t fg, gfx_color_t border)
{
    char key[48]; snprintf(key, sizeof key, "%.30s%06lx%06lx", t, (unsigned long)fg, (unsigned long)border);
    if (changed(e, key)) box(x, 2, w, 18, t, fg, border, BG);
}

static int s_ind_x[E_BAT + 1], s_ind_w[E_BAT + 1];

static void draw_top(void)
{
    char b[24];
    int x = 2;
    /* boxes are 6 px wider than their text (3 px a side), 2 px apart: that leaves room for the
     * battery voltage ("4.05V", 35 px) left of the battery icon */
#define IND(e, w, t, fg, br) do { s_ind_x[e] = x; s_ind_w[e] = (w); indicator(e, x, (w), t, fg, br); x += (w) + 2; } while (0)
    IND(E_SQL, 27, "SQL", S->sql_on ? RED : DIM, S->sql_on ? RED : GRID);
    IND(E_NB, 20, "NB", S->nb_on ? RED : DIM, S->nb_on ? RED : GRID);
    IND(E_NR, 20, "NR", S->nr_on ? (S->nr_model == 7 ? CYAN : GREEN) : DIM, S->nr_on ? (S->nr_model == 7 ? CYAN : GREEN) : GRID);   /* cyan: NEURAL */
    static const char *const AGCI[] = { "AGC", "AGC-F", "AGC-M", "AGC-S", "AGC-L" };
    IND(E_AGC, 41, AGCI[S->agc_mode], S->agc_mode ? YELLOW : DIM, S->agc_mode ? YELLOW : GRID);
    IND(E_ANT, 27, "ANT", S->ant_hiz ? GREEN : DIM, S->ant_hiz ? GREEN : GRID);
    IND(E_PRE, 27, "PRE", S->preamp ? GREEN : DIM, S->preamp ? GREEN : GRID);
    IND(E_MODE, 41, S->mode == DM_AM ? ui_am_name() : ui_mode_name(S->mode), GREEN, GREEN);
    if (S->agc_mode) snprintf(b, sizeof b, "AGC %d", (int)(ST->agc_gain_db + 0.5f)); else snprintf(b, sizeof b, "OFF");
    IND(E_AGCL, 50, b, CYAN, CYAN);
    snprintf(b, sizeof b, "VOL %d", S->volume);
    IND(E_VOL, 48, b, CYAN, CYAN);
    snprintf(b, sizeof b, "%s %d-%d", s_flt_pbt ? "PBT" : "FLT", S->bw_lo[S->mode], S->bw_hi[S->mode]);
    int fw = 480 - 28 - 5 * font_tiny.w - 3 - x - 2;     /* the voltage text sits between this box and the battery */
    IND(E_FLT, fw, b, s_flt_focus ? YELLOW : CYAN, s_flt_focus ? YELLOW : CYAN);
#undef IND
    s_ind_x[E_BAT] = 480 - 26; s_ind_w[E_BAT] = 24;
    draw_battery(480 - 26, 4);
}

static int smx(float dbm)                       /* S-meter scale: S1 = -121 dBm .. +40 = -33 dBm, in bar pixels */
{
    float v = (dbm + 127.0f) / (127.0f - 33.0f);
    if (v < 0) v = 0; else if (v > 1) v = 1;
    return (int)(v * (float)BAR_W);
}

/* "S7", or "S9+17" (dB over S9) */
static void smeter_txt(float dbm, char *o, size_t n, bool *over)
{
    int db = (int)(dbm + 73.0f + 100.5f) - 100;
    if (db > 99) db = 99;
    *over = db > 0;
    if (db > 0) { snprintf(o, n, "S9+%d", db); return; }
    int sv = (int)((dbm + 127.0f) / 6.0f + 100.5f) - 100;
    if (sv < 0) sv = 0; else if (sv > 9) sv = 9;
    snprintf(o, n, "S%d", sv);
}

/* The frequency's colour, with the colours of the BAND mosaics and the world map: on HF (1.6 to 30 MHz) the propagation
 * grade of the band right now (green good, yellow fair, red poor, grey closed); everywhere else (MW, FM, air, VHF, UHF:
 * ground wave or line of sight, no skip) blue, "local". HF with the clock unset, or the setting off: the theme's colour. */
static gfx_color_t freq_color(void)
{
    if (!S->freq_prop) return FREQ_C;
    const bool light = ((BG >> 16 & 255) + (BG >> 8 & 255) + (BG & 255)) > 384;      /* light theme: the darker tile colours */
    const float mhz = (float)S->freq_hz / 1.0e6f;
    if (mhz < 1.6f || mhz > 30.0f) return light ? RGB(30, 78, 128) : RGB(70, 150, 235);
    if (!prop_clock_ok()) return FREQ_C;
    static int s_k1 = -1, s_k2 = -1;
    static prop_q_t s_q = PQ_CLOSED;
    const int k1 = prop_time_key(), k2 = (int)(mhz * 10.0f);
    if (k1 != s_k1 || k2 != s_k2) {
        float lat, lon; prop_where(&lat, &lon);
        s_q = prop_grade(mhz, prop_cos_zenith(lat, lon, prop_utc_s()), (int)S->sfi);
        s_k1 = k1; s_k2 = k2;
    }
    switch (s_q) {
    case PQ_GOOD: return light ? RGB(22, 118, 56)  : RGB(40, 200, 90);
    case PQ_FAIR: return light ? RGB(150, 118, 18) : RGB(230, 190, 40);
    case PQ_POOR: return light ? RGB(140, 40, 40)  : RGB(220, 60, 50);
    default:      return light ? RGB(96, 104, 120) : RGB(140, 150, 170);
    }
}

/* output icons, 24 x 12 px, '#' = lit: headphones and a speaker with sound waves */
static const char *const ICON_HP[12] = {
    "........########........", "......##........##......", ".....#............#.....", "....#..............#....",
    "....#..............#....", "...##..............##...", "..####............####..", "..####............####..",
    "..####............####..", "..####............####..", "...##..............##...", "........................" };
static const char *const ICON_SPK[12] = {
    "..........#.............",
    ".........##......#......",
    "........###.......#.....",
    "..#########..#.....#....",
    "..#########...#....#....",
    "..#########...#....#....",
    "..#########...#....#....",
    "..#########...#....#....",
    "..#########..#.....#....",
    "........###.......#.....",
    ".........##......#......",
    "..........#............." };
static void draw_bits(int x, int y, const char *const *rows, int n, gfx_color_t c)
{
    for (int j = 0; j < n; ++j)
        for (int i = 0; rows[j][i]; ) {
            if (rows[j][i] != '#') { ++i; continue; }
            int k = i; while (rows[j][k] == '#') ++k;
            gfx_fill(x + i, y + j, k - i, 1, c);
            i = k;
        }
}

static void draw_header(void)
{
    char b[40];
    if (s_full) {
        gfx_fill(0, HDR_Y, 480, CONT_Y - HDR_Y, BG);
        gfx_fill(0, CONT_Y - 3, 480, 1, TH->round ? mixc(CYAN, BG, 110) : GRID);
        static const float TK[] = { -121, -109, -97, -85, -73, -53, -33 };           /* S1 S3 S5 S7 S9 +20 +40 */
        for (unsigned i = 0; i < sizeof TK / sizeof TK[0]; ++i)
            gfx_fill(BAR_X + smx(TK[i]) - (i == 6 ? 1 : 0), BAR_Y + BAR_H, 1, 2, TK[i] > -73 ? RED : DIM);
    }
    const int w = smx(ST->smeter_dbm);
    char st[10]; bool over;
    smeter_txt(ST->smeter_dbm, st, sizeof st, &over);
    snprintf(b, sizeof b, "%d%s", w, st);
    if (changed(E_SMETER, b)) {
        const int s9 = smx(-73.0f), g = w < s9 ? w : s9;
        if (g > 0) gfx_fill(BAR_X, BAR_Y, g, BAR_H, GREEN);
        if (w > s9) gfx_fill(BAR_X + s9, BAR_Y, w - s9, BAR_H, RED);
        if (w < BAR_W) gfx_fill(BAR_X + w, BAR_Y, BAR_W - w, BAR_H, TH->meter_off);
        gfx_text_field(4, FREQ_Y, &font_med, st, 5, over ? RED : GREEN, BG);
    }
    {   /* under the S value: SNR (dB) or the signal level (dBm); tap the block to switch */
        const bool dbm = S->meter_dbm != 0;
        const float v = dbm ? ST->smeter_dbm : ST->snr_db;
        const int iv = (int)(v + (v < 0 ? -0.5f : 0.5f));
        snprintf(b, sizeof b, "%d%d", dbm, iv);
        if (changed(E_SNR, b)) {
            char t[16];
            if (dbm) snprintf(t, sizeof t, "%d dBm", iv); else snprintf(t, sizeof t, "SNR %d", iv);
            gfx_text_field(4, FREQ_Y + 23, &font_tiny, t, 8, DIM, BG);
        }
    }

    uint32_t f = S->freq_hz;
    if (f >= 1000000000u) snprintf(b, sizeof b, "%u.%03u.%02u", (unsigned)(f / 1000000u), (unsigned)(f / 1000u % 1000u), (unsigned)(f / 10u % 100u));
    else snprintf(b, sizeof b, "%u.%03u.%03u", (unsigned)(f / 1000000u), (unsigned)(f / 1000u % 1000u), (unsigned)(f % 1000u));
    const gfx_color_t fcol = freq_color();
    char fkey[64]; snprintf(fkey, sizeof fkey, "%s|%06lx", b, (unsigned long)fcol);
    if (changed(E_FREQ, fkey)) {
        /* MHz.kHz big, the last group (Hz) small and in cyan, on the same baseline; centred on the screen */
        int dot = 0;
        for (int i = 0; b[i]; ++i) if (b[i] == '.') dot = i;
        char big[16];
        memcpy(big, b, (size_t)dot); big[dot] = 0;
        const int wb = gfx_text_width(&font_freq, big), ws = gfx_text_width(&font_med, b + dot);
        const int x0 = 240 - (wb + ws) / 2;
        gfx_fill(RD_W, FREQ_Y, ICON_X - RD_W, font_freq.h, BG);
        gfx_text(x0, FREQ_Y, &font_freq, big, fcol, BG);
        gfx_text(x0 + wb, FREQ_Y + 28 - 19, &font_med, b + dot, CYAN, BG);          /* ascent 28 (freq) and 19 (med) */
    }
    static const char *const OUTN[] = { "HP", "SPK", "BOTH" };
    snprintf(b, sizeof b, "%s", OUTN[S->out]);
    if (changed(E_ICON, b)) {
        gfx_fill(ICON_X, FQ_Y, 24, 26, BG);
        if (S->out != OUT_SPK) draw_bits(ICON_X, FQ_Y + 1, ICON_HP, 12, GREEN);
        if (S->out != OUT_HP)  draw_bits(ICON_X, FQ_Y + 14, ICON_SPK, 12, FG);
    }
    bool flash = (int32_t)(ST->saved_flash_ms - ST->now_ms) > 0;
    snprintf(b, sizeof b, "%d%d", ST->dirty_settings, flash);
    if (changed(E_DOT, b)) gfx_fill(ICON_X + 6, FQ_Y + 32, 10, 8, ST->dirty_settings ? ORANGE : flash ? GREEN : BG);
}

static const char *const BTN_T[6] = { "HARD", "AUDIO", "VISUAL", "NOISE", "MODE", "BAND" };
static const char *const BTN_E[6] = { "LISTEN", "TUNE", "SOUND", "SCREEN", "MORE", "EXPERT" };
static void draw_buttons(void)
{
    char b[16];
    snprintf(b, sizeof b, "%d%d", (int)s_view, (int)S->easy_mode);
    if (!changed(E_BTNS, b)) return;
    for (int i = 0; i < 6; ++i) {
        bool on = S->easy_mode ? (i < 5 && s_view == (view_t)(V_E_LISTEN + i)) : (i == 0 && (s_view == V_HARD || s_view == V_CLOCK)) || (i == 1 && s_view == V_AUDIO) ||
                  (i == 2 && s_view == V_VISUAL) || (i == 3 && s_view == V_NOISE) || (i == 4 && (s_view == V_MODE || s_view == V_TOOLS || s_view == V_RDS || s_view == V_WORLD || s_view == V_QTH || s_view == V_LOG || s_view == V_SAT || s_view == V_FT || s_view == V_DEC)) || (i == 5 && s_view == V_BAND);
        const int bx = i * BTN_W + 2, bw = BTN_W - 4, by = BTN_Y + 3, bh = BTN_H - 6;      /* a rounded pad inside the touch cell */
        const gfx_color_t fc = on ? BTN_ON : BTN_BG;
        gfx_fill(i * BTN_W, BTN_Y, BTN_W, BTN_H, BG);
        pillbox(bx, by, bw, bh, 12, fc, TH->edge);
        const char *bl = S->easy_mode ? BTN_E[i] : BTN_T[i];
        int w = gfx_text_width(&font_med, bl);
        gfx_text(bx + (bw - w) / 2, by + (bh - font_med.h) / 2, &font_med, bl, FG, fc);
        if (on && TH->round) rfill(bx + 20, by + bh - 7, bw - 40, 3, CYAN, 1);            /* "lit" marker */
    }
}

/* ---------------------------------------------------------------- RDS window
 * MODE menu -> RDS tile, only inside the FM broadcast band (87.5..108 MHz): station name,
 * programme type, TP / TA / music-speech flags, RadioText, alternative frequencies, the
 * broadcaster's clock and the quality of the lock. Opening it selects WFM, the only mode
 * that runs the RDS decoder. Tap the PTY line to switch the programme-type names between
 * RDS (Europe) and RBDS (North America). */
static const char *const PTY_RDS[32] = {
    "None", "News", "Current Affairs", "Information", "Sport", "Education", "Drama", "Culture",
    "Science", "Varied", "Pop Music", "Rock Music", "Easy Listening", "Light Classical",
    "Serious Classical", "Other Music", "Weather", "Finance", "Children's", "Social Affairs",
    "Religion", "Phone In", "Travel", "Leisure", "Jazz Music", "Country Music", "National Music",
    "Oldies Music", "Folk Music", "Documentary", "Alarm Test", "Alarm" };
static const char *const PTY_RBDS[32] = {
    "None", "News", "Information", "Sports", "Talk", "Rock", "Classic Rock", "Adult Hits",
    "Soft Rock", "Top 40", "Country", "Oldies", "Soft", "Nostalgia", "Jazz", "Classical",
    "Rhythm & Blues", "Soft R&B", "Foreign Language", "Religious Music", "Religious Talk",
    "Personality", "Public", "College", "Unassigned", "Unassigned", "Unassigned", "Unassigned",
    "Unassigned", "Weather", "Emergency Test", "Emergency" };

/* modified Julian day -> calendar date (MJD 40587 = 1970-01-01; Howard Hinnant's civil_from_days) */
void ui_mjd_to_date(int32_t mjd, int *year, int *month, int *day)
{
    const int64_t z = (int64_t)mjd - 40587 + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    const unsigned d = doy - (153 * mp + 2) / 5 + 1;
    const unsigned m = mp < 10 ? mp + 3 : mp - 9;
    *year = (int)(yoe + (uint64_t)era * 400) + (m <= 2);
    *month = (int)m; *day = (int)d;
}

#define RDS_PTY_Y   130                      /* the PTY line (tap: RDS / RBDS names) */
#define RDS_LINE_W  51                       /* RadioText characters per line (small font) */

/* split RadioText over two lines at a space where possible */
static void rds_split(const char *rt, char *l1, char *l2)
{
    size_t n = strlen(rt), cut = n;
    l2[0] = 0;
    if (n > RDS_LINE_W) {
        cut = RDS_LINE_W;
        for (size_t i = RDS_LINE_W; i > RDS_LINE_W / 2; --i) if (rt[i] == ' ') { cut = i; break; }
        const char *r = rt + cut;
        while (*r == ' ') ++r;
        snprintf(l2, RDS_LINE_W + 1, "%s", r);
    }
    snprintf(l1, cut + 1 > RDS_LINE_W + 1 ? RDS_LINE_W + 1 : cut + 1, "%s", rt);
}

static void draw_rds(bool all)
{
    if (!rds_band()) {                                   /* tuned out of the band: back to the main screen */
        s_view = home_view(); s_sel = -1; s_content_dirty = true;
        return;
    }
    const ui_rds_t *r = &ST->rds;
    const bool sync = r->sync;
    char b[96], b2[96];
    if (all) {
        title("RDS - tap PTY for RDS/RBDS names");
        for (int e = E_RDS_PS; e <= E_RDS_Q; ++e) s_cache[e][0] = 0;
    }

    /* station name, flags */
    bool blank = true;
    for (int i = 0; r->ps[i]; ++i) if (r->ps[i] != ' ') blank = false;
    snprintf(b, sizeof b, "P%d|%s", sync, r->ps);
    if (changed(E_RDS_PS, b)) {
        gfx_text_field(8, 96, &font_med, blank ? "--------" : r->ps, 8, blank || !sync ? DIM : YELLOW, BG);
    }
    snprintf(b, sizeof b, "F%d%d%d%d%d", sync, r->tp, r->ta, r->ms, ST->stereo);
    if (changed(E_RDS_FLAGS, b)) {
        int x = 472 - (27 + 27 + 55 + 55 + 9);
        box(x, 99, 27, 18, "TP", sync && r->tp ? GREEN : DIM, sync && r->tp ? GREEN : GRID, BG); x += 30;
        box(x, 99, 27, 18, "TA", sync && r->ta ? ORANGE : DIM, sync && r->ta ? ORANGE : GRID, BG); x += 30;
        box(x, 99, 55, 18, !sync ? "M/S" : r->ms ? "MUSIC" : "SPEECH", sync ? CYAN : DIM, sync ? CYAN : GRID, BG); x += 58;
        box(x, 99, 55, 18, "STEREO", ST->stereo ? GREEN : DIM, ST->stereo ? GREEN : GRID, BG);
    }

    /* PI, programme type, extended country code */
    snprintf(b, sizeof b, "I%d|%04x|%u|%d|%d", sync, r->pi, r->pty, r->ecc, S->rds_rbds);
    if (changed(E_RDS_INFO, b)) {
        gfx_text(8, RDS_PTY_Y, &font_small, "PI", TILE_LBL, BG);
        snprintf(b2, sizeof b2, "%04X", r->pi);
        gfx_text_field(8 + 27, RDS_PTY_Y, &font_small, r->pi ? b2 : "----", 4, r->pi ? FG : DIM, BG);
        gfx_text(110, RDS_PTY_Y, &font_small, "PTY", TILE_LBL, BG);
        snprintf(b2, sizeof b2, "%u %s", r->pty, (S->rds_rbds ? PTY_RBDS : PTY_RDS)[r->pty & 31]);
        gfx_text_field(146, RDS_PTY_Y, &font_small, sync ? b2 : "--", 21, sync ? FG : DIM, BG);
        gfx_text_field(334, RDS_PTY_Y + 2, &font_tiny, S->rds_rbds ? "RBDS" : "RDS", 4, DIM, BG);
        gfx_text(374, RDS_PTY_Y, &font_small, "ECC", TILE_LBL, BG);
        snprintf(b2, sizeof b2, "%02X", r->ecc);
        gfx_text_field(374 + 31, RDS_PTY_Y, &font_small, r->ecc >= 0 ? b2 : "--", 2, r->ecc >= 0 ? FG : DIM, BG);
    }

    /* RadioText */
    snprintf(b, sizeof b, "R%d|%s", sync, r->rt);
    if (changed(E_RDS_RT, b)) {
        char l1[RDS_LINE_W + 2], l2[RDS_LINE_W + 2];
        rds_split(r->rt, l1, l2);
        const bool none = !r->rt[0];
        gfx_text_field(8, 156, &font_small, none ? (sync ? "(waiting for RadioText)" : "(no RDS signal)") : l1, RDS_LINE_W, none ? DIM : FG, BG);
        gfx_text_field(8, 176, &font_small, l2, RDS_LINE_W, FG, BG);
    }

    /* alternative frequencies: two lines of ten, "104.9" style */
    snprintf(b, sizeof b, "A%u", r->naf);
    for (unsigned i = 0; i < r->naf && i < 25; ++i) { char t[6]; snprintf(t, sizeof t, "%02x", r->af[i]); strncat(b, t, sizeof b - strlen(b) - 1); }
    if (changed(E_RDS_AF, b)) {
        gfx_text(8, 202, &font_tiny, "AF", TILE_LBL, BG);
        char ln[2][72] = { "", "" };
        if (!r->naf) snprintf(ln[0], sizeof ln[0], "--");
        for (unsigned i = 0; i < r->naf && i < 20; ++i) {
            unsigned t10 = 875u + r->af[i];
            char e[8]; snprintf(e, sizeof e, "%u.%u ", t10 / 10u, t10 % 10u);
            strncat(ln[i / 10], e, sizeof ln[0] - strlen(ln[i / 10]) - 1);
        }
        if (r->naf > 20) { char e[8]; snprintf(e, sizeof e, "+%u", r->naf - 20u); strncat(ln[1], e, sizeof ln[1] - strlen(ln[1]) - 1); }
        gfx_text_field(32, 202, &font_tiny, ln[0], 66, r->naf ? FG : DIM, BG);
        gfx_text_field(32, 218, &font_tiny, ln[1], 66, FG, BG);
    }

    /* the broadcaster's clock (group 4A): shown as local time with its UTC offset */
    snprintf(b, sizeof b, "C%d|%ld|%u|%u|%d|%d", r->ct_valid, (long)r->ct_mjd, r->ct_h, r->ct_m, r->ct_off, ST->clock_rds);
    if (changed(E_RDS_CT, b)) {
        gfx_text(8, 238, &font_small, "CT", ST->clock_rds ? GREEN : TILE_LBL, BG);        /* green: the clock follows RDS */
        if (r->ct_valid) {
            int32_t mjd = r->ct_mjd;
            int mins = r->ct_h * 60 + r->ct_m + r->ct_off * 30;
            while (mins < 0) { mins += 1440; mjd--; }
            while (mins >= 1440) { mins -= 1440; mjd++; }
            int y, mo, d; ui_mjd_to_date(mjd, &y, &mo, &d);
            const int ao = r->ct_off < 0 ? -r->ct_off : r->ct_off;
            char z[12];
            if (ao % 2) snprintf(z, sizeof z, "UTC%c%d:30", r->ct_off < 0 ? '-' : '+', ao / 2);
            else snprintf(z, sizeof z, "UTC%c%d", r->ct_off < 0 ? '-' : '+', ao / 2);
            snprintf(b2, sizeof b2, "%02d:%02d %02d/%02d/%04d %s", mins / 60, mins % 60, d, mo, y, z);
            gfx_text_field(8 + 27, 238, &font_small, b2, 27, FG, BG);
        } else gfx_text_field(8 + 27, 238, &font_small, "--:--", 27, DIM, BG);
    }

    /* lock quality: the share of good blocks among the last 32 */
    snprintf(b, sizeof b, "Q%d|%u", sync, r->quality);
    if (changed(E_RDS_Q, b)) {
        gfx_fill(290, 238, 190, 18, BG);
        gfx_text(296, 241, &font_tiny, "LOCK", TILE_LBL, BG);
        if (sync) {
            const int bx = 332, bw = 138, bh = 12, by = 241;
            const int q = r->quality > 100 ? 100 : r->quality;
            gfx_rect(bx, by, bw, bh, GRID);
            gfx_fill(bx + 1, by + 1, (bw - 2) * q / 100, bh - 2, q >= 75 ? GREEN : q >= 40 ? YELLOW : RED);
        } else gfx_text(332, 241, &font_tiny, "searching...", DIM, BG);
    }
}

/* ---------------------------------------------------------------- WORLD MAP
 * MODE menu -> "World map": colour map (ui/world_map.h) with the day/night shade, zoom, the
 * home square (settings qth), the stations heard by the FT8/FT4 decoder (the locator in the
 * message) and the great-circle path / distance / bearing to the selected one. SET QTH is a
 * keyboard that only offers the characters a Maidenhead locator allows at each position. */
#define WM_MAXST 32
typedef struct { char call[11]; char loc[7]; float lat, lon; uint8_t kind; } wm_st_t;   /* kind: UI_WK_* */
static wm_st_t s_wst[WM_MAXST];
static int     s_wst_n, s_wst_sel = -1, s_wst_seq;      /* stations, selected (-1 = the latest), change counter */
static wm_view_t s_wv = { 15.0f, -30.0f, 0 };
static wm_ctx_t  s_wctx __attribute__((section(".axisram")));
/* band-condition overlay: the map shows, for one HF band and the current hour, how well a signal
 * between the home square and each point should get through (propagation.h, hop by hop) */
static const struct { const char *n; float f; } WP[] = {
    { "160m", 1.9f }, { "80m", 3.7f }, { "40m", 7.1f }, { "30m", 10.12f }, { "20m", 14.2f },
    { "17m", 18.1f }, { "15m", 21.2f }, { "12m", 24.9f }, { "10m", 28.4f }, { "6m", 50.15f } };
#define WP_N ((int)(sizeof WP / sizeof WP[0]))
static int s_wprop;                                     /* 0 = off, 1..WP_N = WP[s_wprop - 1] */
static char s_qbuf[9];                                  /* SET QTH: locator typed so far */
static int  s_qlen;
static void go(view_t v);

/* remember (or update) a station / object on the map; the same name moves its dot and becomes the latest */
static void wm_put(int kind, const char *call, const char *loc, float la, float lo)
{
    int k = -1;
    for (int i = 0; i < s_wst_n; ++i) if (!strcmp(s_wst[i].call, call)) { k = i; break; }
    if (k < 0) {
        if (s_wst_n == WM_MAXST) { memmove(&s_wst[0], &s_wst[1], sizeof s_wst[0] * (WM_MAXST - 1)); s_wst_n--; if (s_wst_sel > 0) s_wst_sel--; else s_wst_sel = -1; }
        k = s_wst_n++;
    } else {                                            /* heard again: move it to the end = the latest */
        wm_st_t tmp = s_wst[k]; memmove(&s_wst[k], &s_wst[k + 1], sizeof s_wst[0] * (size_t)(s_wst_n - k - 1)); k = s_wst_n - 1; s_wst[k] = tmp;
        s_wst_sel = -1;
    }
    snprintf(s_wst[k].call, sizeof s_wst[k].call, "%s", call);
    snprintf(s_wst[k].loc, sizeof s_wst[k].loc, "%s", loc);
    s_wst[k].lat = la; s_wst[k].lon = lo; s_wst[k].kind = (uint8_t)kind;
    s_wst_seq++;
}

void ui_world_add(int kind, const char *name, double lat, double lon)
{
    static const char *const KN[] = { "", "APRS", "AIS", "SONDE", "HORUS" };
    if (!name || !name[0] || lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return;
    wm_put(kind > 0 && kind <= UI_WK_HORUS ? kind : UI_WK_APRS, name, KN[kind > 0 && kind <= UI_WK_HORUS ? kind : 1], (float)lat, (float)lon);
}

/* a decoded FT8/FT4 line "hhmmss snr dt freq ~ CQ CALL GRID": remember CALL at GRID */
static void wm_note_line(const char *line)
{
    char b[80]; snprintf(b, sizeof b, "%s", line);
    char *t[16]; int n = 0;
    for (char *p = strtok(b, " "); p && n < 16; p = strtok(NULL, " ")) t[n++] = p;
    int g = -1;
    for (int i = n - 1; i >= 1; --i) if (wm_is_grid(t[i])) { g = i; break; }
    if (g < 1) return;
    const char *call = t[g - 1];
    size_t cl = strlen(call); bool dig = false, let = false;
    for (size_t i = 0; i < cl; ++i) { if (call[i] >= '0' && call[i] <= '9') dig = true; else if (call[i] >= 'A' && call[i] <= 'Z') let = true; else if (call[i] != '/') return; }
    if (cl < 3 || cl > 10 || !dig || !let) return;
    float la, lo;
    if (!wm_loc(t[g], &la, &lo)) return;
    wm_put(UI_WK_FT, call, t[g], la, lo);
}

int ui_world_count(void) { return s_wst_n; }
int ui_world_view(float *clat, float *clon) { if (clat) *clat = s_wv.clat; if (clon) *clon = s_wv.clon; return s_wv.zi; }

/* WORLD MAP gestures: one finger drags the map (it follows the finger as it moves), two fingers pinch to zoom,
 * keeping the point between them where it is. A gesture is never a tap. */
static bool s_two, s_w_on, s_pinch;
static int  s_x2, s_y2;
static float s_pd0, s_pz0, s_p_lat, s_p_lon;
static wm_view_t s_w_c0;
void ui_touch_second(bool two, int x2, int y2) { s_two = two; s_x2 = x2; s_y2 = y2; }

static void wm_dot(int x, int y, int r, gfx_color_t c)
{
    if (x < r + 1 || y < r + 1 || x >= WM_W - r - 1 || y >= WM_H - r - 1) return;
    gfx_fill(x - r - 1, CONT_Y + y - r - 1, 2 * r + 3, 2 * r + 3, RGB(0, 0, 0));
    gfx_fill(x - r, CONT_Y + y - r, 2 * r + 1, 2 * r + 1, c);
}

#define WM_BX 444
#define WM_BW 34
#define WM_BH 28
#define WM_BDY 32

static gfx_color_t flag_rgb(unsigned c) { return RGB(((c >> 8) & 15) * 17, ((c >> 4) & 15) * 17, (c & 15) * 17); }

/* a 16x10 flag at screen x,y (window pixels, CONT_Y added by the caller) */
static void flag_draw(int x, int y, const flag_t *f)
{
    const gfx_color_t c0 = flag_rgb(f->c[0]), c1 = flag_rgb(f->c[1]), c2 = flag_rgb(f->c[2]);
    gfx_fill(x - 1, y - 1, FLAG_W + 2, FLAG_H + 2, RGB(0, 0, 0));
    switch (f->kind) {
    case 1:  gfx_fill(x, y, 6, FLAG_H, c0); gfx_fill(x + 6, y, 4, FLAG_H, c1); gfx_fill(x + 10, y, 6, FLAG_H, c2); break;
    case 2:  for (int i = 0; i < FLAG_H; ++i) gfx_fill(x, y + i, FLAG_W, 1, (i & 1) ? c1 : c2);
             gfx_fill(x, y, 7, 6, c0); for (int i = 0; i < 3; ++i) for (int j = 0; j < 2; ++j) gfx_fill(x + 1 + i * 2, y + 1 + j * 2, 1, 1, c1); break;
    case 3:  gfx_fill(x, y, FLAG_W, FLAG_H, c0); gfx_fill(x + 5, y + 2, 6, 6, c1); gfx_fill(x + 4, y + 3, 8, 4, c1); break;
    case 4:  gfx_fill(x, y, FLAG_W, FLAG_H, c0); gfx_fill(x + 4, y, 3, FLAG_H, c1); gfx_fill(x, y + 3, FLAG_W, 3, c1); break;
    case 5:  gfx_fill(x, y, FLAG_W, FLAG_H, c0); gfx_fill(x + 6, y, 4, FLAG_H, c1); gfx_fill(x, y + 3, FLAG_W, 4, c1);
             gfx_fill(x + 7, y, 2, FLAG_H, c2); gfx_fill(x, y + 4, FLAG_W, 2, c2); break;
    case 6:  gfx_fill(x, y, FLAG_W, FLAG_H, c0); gfx_fill(x, y, 8, 5, c0); gfx_fill(x + 3, y, 2, 5, c1); gfx_fill(x, y + 2, 8, 1, c1);
             gfx_fill(x + 11, y + 6, 2, 2, c1); gfx_fill(x + 12, y + 2, 1, 1, c1); gfx_fill(x + 14, y + 4, 1, 1, c1); break;
    case 7:  gfx_fill(x, y, FLAG_W, 5, c0); gfx_fill(x, y + 5, FLAG_W, 3, c1); gfx_fill(x, y + 8, FLAG_W, 2, c2); break;
    default: gfx_fill(x, y, FLAG_W, 4, c0); gfx_fill(x, y + 4, FLAG_W, 3, c1); gfx_fill(x, y + 7, FLAG_W, 3, c2); break;
    }
}

static bool wm_home(float *la, float *lo) { return S->qth[0] && wm_loc(S->qth, la, lo); }
static int  wm_cur(void) { return s_wst_sel >= 0 && s_wst_sel < s_wst_n ? s_wst_sel : s_wst_n - 1; }   /* shown station */

static void wm_prop_fill(bool home, float hla, float hlo, int64_t utc_s)
{
    const float f = WP[s_wprop - 1].f;
    for (int cy = 0; cy < WM_PR; ++cy)
        for (int cx = 0; cx < WM_PC; ++cx) {
            float la, lo; wm_from_xy(&s_wv, cx * WM_PCELL + WM_PCELL / 2, cy * WM_PCELL + WM_PCELL / 2, &la, &lo);
            if (la > 90.0f) la = 90.0f; else if (la < -90.0f) la = -90.0f;
            int q;
            if (!home) q = (int)prop_grade(f, prop_cos_zenith(la, lo, utc_s), (int)S->sfi);
            else {
                float km, brg; wm_look(hla, hlo, la, lo, &km, &brg);
                int hops = (int)(km / 4000.0f) + 1; if (hops > 5) hops = 5;     /* every hop of about 4000 km has its own mid point */
                q = PQ_GOOD;
                for (int h = 0; h < hops; ++h) {
                    float ml, mo; wm_gc_point(hla, hlo, la, lo, (h + 0.5f) / hops, &ml, &mo);
                    const int g = (int)prop_grade(f, prop_cos_zenith(ml, mo, utc_s), (int)S->sfi);
                    if (g < q) q = g;
                }
            }
            s_wctx.prop[cy][cx] = (uint8_t)(q > 3 ? 3 : q);
        }
}

static void draw_world(void)
{
    const int64_t utc = ST->utc_ms;
    char key[96];
    /* int and long only: the newlib-nano printf of the firmware has no %lld and misreads the arguments after it */
    snprintf(key, sizeof key, "%d %ld %ld %ld %ld %d %s %d", s_wv.zi, (long)(s_wv.clat * 10.0f), (long)(s_wv.clon * 10.0f),
             (long)(utc / 60000), (long)(s_wst_seq * 64 + s_wst_sel), s_wst_n, S->qth, (int)S->theme * 1000 + s_wprop * 10 + (s_wprop ? (int)S->sfi : 0) * 100000);
    if (!changed(E_WORLD, key)) return;
    wm_clamp(&s_wv);
    s_wctx.v = s_wv; s_wctx.night = true;
    wm_sun(utc, &s_wctx.sdec, &s_wctx.slon);
    float hla = 0, hlo = 0;
    const bool home = wm_home(&hla, &hlo);
    s_wctx.prop_on = s_wprop > 0;
    if (s_wprop) wm_prop_fill(home, hla, hlo, utc / 1000);
    wm_render(&s_wctx, 0, CONT_Y);

    int x, y;
    if (wm_to_xy(&s_wv, s_wctx.sdec, s_wctx.slon, &x, &y)) { wm_dot(x, y, 5, RGB(255, 140, 20)); wm_dot(x, y, 3, RGB(255, 236, 90)); }   /* the Sun */

    const int cur = wm_cur();
    if (home && cur >= 0) {                              /* path to the shown station */
        int px = -1000, py = 0;
        for (int k = 0; k <= 72; ++k) {
            float la, lo; wm_gc_point(hla, hlo, s_wst[cur].lat, s_wst[cur].lon, k / 72.0f, &la, &lo);
            if (!wm_to_xy(&s_wv, la, lo, &x, &y)) { px = -1000; continue; }
            if (px > -1000 && abs(x - px) < 100 && abs(y - py) < 100 && (k & 1)) gfx_fill(x, CONT_Y + y, 2, 2, RGB(255, 255, 255));
            px = x; py = y;
        }
    }
    if (home) {                                          /* the other recent stations: dim paths under the bright one */
        const int first = s_wst_n > 16 ? s_wst_n - 16 : 0;
        for (int i = first; i < s_wst_n; ++i) {
            if (i == cur) continue;
            int qx = -1000, qy = 0;
            for (int k = 0; k <= 48; ++k) {
                float la, lo; wm_gc_point(hla, hlo, s_wst[i].lat, s_wst[i].lon, k / 48.0f, &la, &lo);
                if (!wm_to_xy(&s_wv, la, lo, &x, &y)) { qx = -1000; continue; }
                if (qx > -1000 && abs(x - qx) < 100 && abs(y - qy) < 100 && (k & 1)) gfx_fill(x, CONT_Y + y, 1, 1, RGB(90, 105, 130));
                qx = x; qy = y;
            }
        }
    }
    for (int i = 0; i < s_wst_n; ++i) {
        if (!wm_to_xy(&s_wv, s_wst[i].lat, s_wst[i].lon, &x, &y)) continue;
        static const uint8_t KC[5][3] = { {90, 235, 255}, {255, 170, 40}, {90, 150, 255}, {255, 90, 255}, {255, 90, 255} };   /* FT, APRS, AIS, sonde, Horus */
        const uint8_t *kc = KC[s_wst[i].kind < 5 ? s_wst[i].kind : 0];
        wm_dot(x, y, i == cur ? 3 : 2, i == cur ? RGB(255, 60, 60) : RGB(kc[0], kc[1], kc[2]));
    }
    if (home && wm_to_xy(&s_wv, hla, hlo, &x, &y)) {     /* home: white diamond with a red heart */
        wm_dot(x, y, 4, RGB(255, 255, 255)); wm_dot(x, y, 2, RGB(220, 20, 20));
    }

    if (cur >= 0 && s_wst[cur].kind == 0) {              /* country flag of the shown station */
        const flag_t *fl = flag_for_call(s_wst[cur].call);
        if (fl) flag_draw(5, CONT_Y + 5, fl);
    }

    /* buttons on the right */
    static const char *const BT[5] = { "+", "-", "QTH", "CLR", "PROP" };
    for (int i = 0; i < 5; ++i) {
        const bool dim = (i == 0 && s_wv.zi == WM_NZOOM - 1) || (i == 1 && s_wv.zi == 0) || (i == 3 && s_wst_n == 0);
        const int by = CONT_Y + 2 + i * WM_BDY;
        rbox(WM_BX, by, WM_BW, WM_BH, PANEL, dim ? GRID : TH->edge, RB_BEVEL);
        const gfx_font_t *f = i < 2 ? &font_med : &font_tiny;
        const char *bt = i == 4 && s_wprop ? WP[s_wprop - 1].n : BT[i];
        const int w = gfx_text_width(f, bt);
        gfx_text(WM_BX + (WM_BW - w) / 2, by + (WM_BH - f->h) / 2, f, bt, dim ? DIM : (i == 4 && s_wprop ? GREEN : FG), PANEL);
    }

    /* info line */
    char b[96], c[40] = "", d[24] = "";
    if (cur >= 0) {
        if (home) { float km, brg; wm_look(hla, hlo, s_wst[cur].lat, s_wst[cur].lon, &km, &brg);
                    snprintf(c, sizeof c, "%s %s %ld km brg %03d", s_wst[cur].call, s_wst[cur].loc, (long)(km + 0.5f), (int)(brg + 0.5f) % 360); }
        else snprintf(c, sizeof c, "%s %s (set QTH for km)", s_wst[cur].call, s_wst[cur].loc);
    } else snprintf(c, sizeof c, "no stations (FT8/FT4)");
    if (utc < 1704067200000LL) snprintf(d, sizeof d, " SET DATE");           /* before 2024: a stand-in date */
    snprintf(b, sizeof b, "QTH %-6s %s  x%d.%d%s", S->qth[0] ? S->qth : "--", c,
             (int)WM_ZOOMS[s_wv.zi], (int)(WM_ZOOMS[s_wv.zi] * 10.0f) % 10, d);
    gfx_fill(0, CONT_Y + WM_H, 480, CONT_H - WM_H, PANEL);
    if (s_wprop) {                                       /* overlay on: which band, and the colour key */
        snprintf(b, sizeof b, "%s %s SFI %d%s", WP[s_wprop - 1].n, home ? "from QTH" : "local sun", (int)S->sfi, d);
        gfx_text_field(4, CONT_Y + WM_H + 2, &font_tiny, b, 34, FG, PANEL);
        static const char *const LG[4] = { "GOOD", "FAIR", "POOR", "SHUT" };
        static const uint8_t LQ[4] = { 3, 2, 1, 0 };
        for (int i = 0; i < 4; ++i) {
            const int lx = 270 + i * 52;
            gfx_fill(lx, CONT_Y + WM_H + 4, 10, 10, WM_PQCOL[LQ[i]]);
            gfx_text(lx + 13, CONT_Y + WM_H + 2, &font_tiny, LG[i], DIM, PANEL);
        }
    } else gfx_text_field(4, CONT_Y + WM_H + 2, &font_tiny, b, 68, FG, PANEL);
}

/* ---- listening log window: newest first, tap a row to tune to it ---- */
#define LG_Y0  (CONT_Y + 24)
#define LG_DY  18
#define LG_ROWS 8
static unsigned s_log_seen = ~0u;

static void draw_log(void)
{
    title("LISTENING LOG");
    const llog_t *L = ST->log;
    s_log_seen = L ? L->seq : 0;
    char b[64];
    snprintf(b, sizeof b, "%d", L ? (int)L->n : 0);
    gfx_text(440 - gfx_text_width(&font_small, b), CONT_Y + 2, &font_small, b, DIM, BG);
    for (int i = 0; i < LG_ROWS; ++i) {
        const llog_entry_t *e = L ? llog_get(L, i) : NULL;
        if (!e) { gfx_fill(0, LG_Y0 + i * LG_DY, 480, LG_DY, BG); if (i == 0) gfx_text(8, LG_Y0, &font_small, "empty: TOOLS > Log add, or the scanner", DIM, BG); continue; }
        int64_t t = ((int64_t)e->utc_s + (int64_t)S->tz_h * 3600) % 86400; if (t < 0) t += 86400;
        if (e->utc_s) snprintf(b, sizeof b, "%02d:%02d:%02d", (int)(t / 3600), (int)(t / 60 % 60), (int)(t % 60)); else snprintf(b, sizeof b, "--:--:--");
        char r[96];
        snprintf(r, sizeof r, "%s %lu.%03lu.%03lu %-4s %4d", b, (unsigned long)(e->hz / 1000000u),
                 (unsigned long)(e->hz / 1000u % 1000u), (unsigned long)(e->hz % 1000u), ui_mode_name(e->mode), (int)e->dbm);
        gfx_text_field(8, LG_Y0 + i * LG_DY, &font_small, r, 50, i == 0 ? YELLOW : FG, BG);
    }
    rbox(380, CONT_Y + CONT_H - 26, 92, 24, BTN_BG, TH->edge, RB_BEVEL);
    gfx_text(380 + (92 - gfx_text_width(&font_small, "CLEAR")) / 2, CONT_Y + CONT_H - 24, &font_small, "CLEAR", FG, BTN_BG);
}

static ui_action_t tap_log(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (x >= 380 && y >= CONT_Y + CONT_H - 28) { a.kind = UIA_LOG_CLEAR; s_content_dirty = true; return a; }
    const int i = (y - LG_Y0) / LG_DY;
    if (y >= LG_Y0 && i < LG_ROWS && ST->log && i < (int)ST->log->n) { a.kind = UIA_LOG_GO; a.arg = i; }
    return a;
}

/* ---- satellites window: 8 slots, tap a row to track it (the dial follows the Doppler) ---- */
static void sat_time(char *o, size_t n, int32_t s)
{
    if (s < 0) snprintf(o, n, "--");
    else if (s >= 3600) snprintf(o, n, "%dh%02dm", (int)(s / 3600), (int)(s / 60 % 60));
    else snprintf(o, n, "%dm%02ds", (int)(s / 60), (int)(s % 60));
}

#define SAT_Y0 (CONT_Y + 38)                       /* title, one line for a warning, then 8 rows */
static void draw_sat(void)
{
    const ui_sat_t *q = ST->sats;
    char rows[UI_NSAT][96]; gfx_color_t col[UI_NSAT];
    unsigned h = 2166136261u ^ ST->sat_msg;
    for (int i = 0; i < UI_NSAT; ++i) {
        char t[16];
        col[i] = FG;
        if (!q || !q[i].valid) { snprintf(rows[i], sizeof rows[i], "%d  -", i + 1); col[i] = DIM; }
        else if (q[i].up) {
            sat_time(t, sizeof t, q[i].t_s);
            snprintf(rows[i], sizeof rows[i], "%d %-8s UP el %2d az %3d LOS %s%s", i + 1, q[i].name, (int)q[i].el, (int)q[i].az, t, q[i].tracking ? " TRK" : "");
            col[i] = q[i].tracking ? GREEN : YELLOW;
        } else {
            sat_time(t, sizeof t, q[i].t_s);
            snprintf(rows[i], sizeof rows[i], "%d %-8s AOS %s max %2d%s", i + 1, q[i].name, t, (int)q[i].max_el, q[i].tracking ? " TRK" : "");
            col[i] = q[i].tracking ? GREEN : FG;
        }
        for (const char *c = rows[i]; *c; ++c) h = (h ^ (unsigned char)*c) * 16777619u;
    }
    char key[16]; snprintf(key, sizeof key, "%08x", h);
    if (!changed(E_SAT, key)) return;
    title("SATELLITES");
    gfx_fill(0, CONT_Y + 22, 480, SAT_Y0 - CONT_Y - 22, BG);
    if (ST->sat_msg) gfx_text(8, CONT_Y + 22, &font_tiny, ST->sat_msg == 1 ? "set your QTH first (World map > QTH)" : "the clock is not set: no pass times (RDS, FT8 or CLOCK)", RED, BG);
    for (int i = 0; i < UI_NSAT; ++i) gfx_text_field(8, SAT_Y0 + i * LG_DY, &font_small, rows[i], 52, col[i], BG);
}

bool ui_sat_open(void) { return s_view == V_SAT; }

static ui_action_t tap_sat(int x, int y)
{
    (void)x;
    ui_action_t a = { UIA_NONE, 0 };
    const int i = (y - SAT_Y0) / LG_DY;
    if (y >= SAT_Y0 && i < UI_NSAT && ST->sats && ST->sats[i].valid) { a.kind = UIA_SAT_TRACK; a.arg = i; }
    return a;
}

/* ---- decoder picker: opened by the MODE menu's Decoder tile ---- */
#define DM_COLS 6
#define DM_TW   76
#define DM_TH   42
static void dm_rect(int i, int *x, int *y) { *x = 4 + (i % DM_COLS) * 79; *y = CONT_Y + 26 + (i / DM_COLS) * 48; }

static void draw_dec_menu(void)
{
    char key[8]; snprintf(key, sizeof key, "%d", S->decoder);
    if (!changed(E_DEC, key)) return;
    title("DECODERS");
    for (int i = 0; i < DEC_COUNT; ++i) {
        int x, y; dm_rect(i, &x, &y);
        const bool cur = i == S->decoder;
        rbox(x, y, DM_TW, DM_TH, cur ? BTN_ON : TILE_BG, cur ? GREEN : GRID, RB_BEVEL | (cur ? RB_THICK : 0));
        const gfx_font_t *f = &font_small;
        gfx_text(x + (DM_TW - gfx_text_width(f, DECN[i])) / 2, y + (DM_TH - f->h) / 2, f, DECN[i], cur ? GREEN : FG, cur ? BTN_ON : TILE_BG);
    }
}

static ui_action_t tap_dec(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    for (int i = 0; i < DEC_COUNT; ++i) {
        int tx, ty; dm_rect(i, &tx, &ty);
        if (x >= tx && x < tx + DM_TW && y >= ty && y < ty + DM_TH) {
            S->decoder = (uint8_t)i;
            s_view = V_MODE; s_sel = -1; s_content_dirty = true; s_cache[E_DEC][0] = 0;       /* back to the MODE menu */
            break;
        }
    }
    return a;
}

/* ---- FT8/FT4 calls window: the last 50 decodes (newest first); tap one for its details ---- */
#define FT_MAX  50
#define FT_ROWS 8
static char s_ft[FT_MAX][56];
static int  s_ft_n, s_ft_pg, s_ft_sel = -1, s_ft_seq;     /* s_ft_sel: row counted from the newest, -1 = the list */

static void ft_add(const char *line)
{
    if (line[0] < '0' || line[0] > '9' || strlen(line) < 16) return;       /* decodes only, not status lines */
    if (s_ft_n == FT_MAX) { memmove(s_ft[0], s_ft[1], sizeof s_ft[0] * (FT_MAX - 1)); s_ft_n--; }
    snprintf(s_ft[s_ft_n++], sizeof s_ft[0], "%s", line);
    s_ft_seq++;
}

typedef struct { char t[8]; int snr, hz; float dt; char msg[40]; char sender[11]; char grid[7]; bool cq; } ft_info_t;

static bool ft_is_call(const char *c)
{
    const size_t n = strlen(c); bool dig = false, let = false;
    for (size_t i = 0; i < n; ++i) { if (c[i] >= '0' && c[i] <= '9') dig = true; else if (c[i] >= 'A' && c[i] <= 'Z') let = true; else if (c[i] != '/') return false; }
    return n >= 3 && n <= 10 && dig && let;
}

static float ft_atof(const char *s)                      /* "+0.1" / "-0.2": no strtod needed */
{
    float sg = 1.0f, v = 0.0f, f = 0.1f;
    if (*s == '-') { sg = -1.0f; s++; } else if (*s == '+') s++;
    for (; *s >= '0' && *s <= '9'; ++s) v = v * 10.0f + (float)(*s - '0');
    if (*s == '.') for (++s; *s >= '0' && *s <= '9'; ++s, f *= 0.1f) v += (float)(*s - '0') * f;
    return sg * v;
}

static void ft_parse(const char *line, ft_info_t *o)
{
    memset(o, 0, sizeof *o);
    char b[56]; snprintf(b, sizeof b, "%s", line);
    char *t[16]; int n = 0;
    for (char *p = strtok(b, " "); p && n < 16; p = strtok(NULL, " ")) t[n++] = p;
    if (n < 6) { snprintf(o->msg, sizeof o->msg, "%s", line); return; }
    snprintf(o->t, sizeof o->t, "%s", t[0]);
    o->snr = atoi(t[1]); o->dt = ft_atof(t[2]); o->hz = atoi(t[3]);
    for (int i = 5; i < n; ++i) {
        if (i > 5) strncat(o->msg, " ", sizeof o->msg - strlen(o->msg) - 1);
        strncat(o->msg, t[i], sizeof o->msg - strlen(o->msg) - 1);
    }
    o->cq = !strcmp(t[5], "CQ");
    if (o->cq) { for (int i = 6; i < n; ++i) if (ft_is_call(t[i])) { snprintf(o->sender, sizeof o->sender, "%s", t[i]); break; } }
    else if (n > 6 && ft_is_call(t[6])) snprintf(o->sender, sizeof o->sender, "%s", t[6]);
    else snprintf(o->sender, sizeof o->sender, "%s", t[5]);
    for (int i = n - 1; i > 5; --i) if (wm_is_grid(t[i])) { snprintf(o->grid, sizeof o->grid, "%s", t[i]); break; }
}

static const char *ft_line(int k) { return s_ft[s_ft_n - 1 - k]; }       /* k-th from the newest */

static void ft_hhmmss(char *o, size_t n, const char *t)
{
    if (strlen(t) >= 6) snprintf(o, n, "%.2s:%.2s:%.2s", t, t + 2, t + 4); else snprintf(o, n, "%s", t);
}

static void ft_button(int x, int y, int w, const char *t, bool dim)
{
    rbox(x, y, w, 24, BTN_BG, dim ? GRID : TH->edge, RB_BEVEL);
    gfx_text(x + (w - gfx_text_width(&font_small, t)) / 2, y + 2, &font_small, t, dim ? DIM : FG, BTN_BG);
}
#define FT_BY (CONT_Y + CONT_H - 26)

static void draw_ft(void)
{
    char key[40]; snprintf(key, sizeof key, "%d.%d.%d.%d.%s", s_ft_n, s_ft_seq, s_ft_pg, s_ft_sel, S->qth);
    if (!changed(E_FT, key)) return;
    char b[80];
    if (s_ft_sel < 0 || s_ft_sel >= s_ft_n) {
        s_ft_sel = -1;
        const int pages = s_ft_n ? (s_ft_n + FT_ROWS - 1) / FT_ROWS : 1;
        if (s_ft_pg >= pages) s_ft_pg = pages - 1;
        title(S->decoder == DEC_FT4 ? "FT4 CALLS" : "FT8 CALLS");
        if (!s_ft_n) gfx_text(8, LG_Y0, &font_small, "no decodes yet", DIM, BG);
        for (int r = 0; r < FT_ROWS; ++r) {
            const int k = s_ft_pg * FT_ROWS + r;
            if (k >= s_ft_n) break;
            ft_info_t f; ft_parse(ft_line(k), &f);
            const int y = LG_Y0 + r * LG_DY;
            const flag_t *fl = flag_for_call(f.sender);
            if (fl) flag_draw(6, y + 3, fl);
            char hm[12]; ft_hhmmss(hm, sizeof hm, f.t);
            snprintf(b, sizeof b, "%s %3d %4d %s", hm, f.snr, f.hz, f.msg);
            gfx_text_field(28, y, &font_small, b, 46, f.cq ? GREEN : FG, BG);
        }
        ft_button(8, FT_BY, 56, "UP", s_ft_pg == 0);
        ft_button(72, FT_BY, 56, "DN", s_ft_pg + 1 >= pages);
        snprintf(b, sizeof b, "%d/%d  %d calls", s_ft_pg + 1, pages, s_ft_n);
        gfx_text(144, FT_BY + 2, &font_small, b, DIM, BG);
        ft_button(380, FT_BY, 92, "CLEAR", false);
        return;
    }
    ft_info_t f; ft_parse(ft_line(s_ft_sel), &f);
    title("CALL DETAIL");
    const flag_t *fl = flag_for_call(f.sender);
    if (fl) flag_draw(8, LG_Y0 + 4, fl);
    gfx_text(fl ? 32 : 8, LG_Y0, &font_med, f.sender, YELLOW, BG);
    int y = LG_Y0 + 24;
    char hm[12]; ft_hhmmss(hm, sizeof hm, f.t);
    snprintf(b, sizeof b, "Message  %s", f.msg);                         gfx_text_field(8, y, &font_small, b, 52, FG, BG); y += LG_DY;
    snprintf(b, sizeof b, "Time     %s UTC   SNR %d dB   DT %+.1f s", hm, f.snr, (double)f.dt); gfx_text_field(8, y, &font_small, b, 52, FG, BG); y += LG_DY;
    snprintf(b, sizeof b, "Audio    %d Hz   %s", f.hz, f.cq ? "CQ call" : "answering / report");   gfx_text_field(8, y, &font_small, b, 52, FG, BG); y += LG_DY;
    float la = 0, lo = 0, hla = 0, hlo = 0;
    const bool pos = f.grid[0] && wm_loc(f.grid, &la, &lo);
    if (pos) snprintf(b, sizeof b, "Locator  %s  (%d.%d, %d.%d)", f.grid, (int)la, abs((int)(la * 10)) % 10, (int)lo, abs((int)(lo * 10)) % 10);
    else snprintf(b, sizeof b, "Locator  none in this message");
    gfx_text_field(8, y, &font_small, b, 52, FG, BG); y += LG_DY;
    if (pos && wm_home(&hla, &hlo)) { float km, brg; wm_look(hla, hlo, la, lo, &km, &brg);
        snprintf(b, sizeof b, "Distance %ld km   bearing %03d deg", (long)(km + 0.5f), (int)(brg + 0.5f) % 360); }
    else snprintf(b, sizeof b, "Distance %s", pos ? "set your QTH (World map) to see it" : "-");
    gfx_text_field(8, y, &font_small, b, 52, FG, BG); y += LG_DY;
    int heard = 0;
    for (int k = 0; k < s_ft_n; ++k) { ft_info_t g; ft_parse(ft_line(k), &g); if (!strcmp(g.sender, f.sender)) heard++; }
    snprintf(b, sizeof b, "Heard    %d time%s in the last %d", heard, heard == 1 ? "" : "s", s_ft_n);
    gfx_text_field(8, y, &font_small, b, 52, FG, BG);
    ft_button(8, FT_BY, 92, "BACK", false);
    ft_button(108, FT_BY, 92, "MAP", !pos);
}

static ui_action_t tap_ft(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (s_ft_sel >= 0 && s_ft_sel < s_ft_n) {            /* detail */
        if (y >= FT_BY - 2 && x < 104) { s_ft_sel = -1; s_cache[E_FT][0] = 0; }
        else if (y >= FT_BY - 2 && x >= 104 && x < 204) {
            ft_info_t f; ft_parse(ft_line(s_ft_sel), &f);
            float la, lo;
            if (f.grid[0] && wm_loc(f.grid, &la, &lo)) {
                wm_put(UI_WK_FT, f.sender, f.grid, la, lo);
                s_wst_sel = s_wst_n - 1; s_wst_seq++;
                go(V_WORLD);
            }
        }
        return a;
    }
    const int pages = s_ft_n ? (s_ft_n + FT_ROWS - 1) / FT_ROWS : 1;
    if (y >= FT_BY - 2) {
        if (x < 68 && s_ft_pg > 0) s_ft_pg--;
        else if (x >= 68 && x < 132 && s_ft_pg + 1 < pages) s_ft_pg++;
        else if (x >= 376) { s_ft_n = 0; s_ft_pg = 0; s_ft_seq++; ui_clear_decodes(); a.kind = UIA_CLEAR_DECODES; }
        s_cache[E_FT][0] = 0;
        return a;
    }
    const int r = (y - LG_Y0) / LG_DY, k = s_ft_pg * FT_ROWS + r;
    if (y >= LG_Y0 && r < FT_ROWS && k < s_ft_n) { s_ft_sel = k; s_cache[E_FT][0] = 0; }
    return a;
}

static ui_action_t tap_world(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    const int my = y - CONT_Y;
    if (my < 0) return a;
    if (my >= WM_H) { go(V_QTH); return a; }              /* the info line: set QTH */
    if (x >= WM_BX) {
        const int i = (my - 2) / WM_BDY;
        if (i == 0 && s_wv.zi < WM_NZOOM - 1) s_wv.zi++;
        else if (i == 1 && s_wv.zi > 0) s_wv.zi--;
        else if (i == 2) { go(V_QTH); return a; }
        else if (i == 3) { s_wst_n = 0; s_wst_sel = -1; s_wst_seq++; }
        else if (i == 4) {                                /* PROP: off -> the band nearest to the dial -> next band ... -> off */
            if (s_wprop == 0) {
                const float mhz = (float)S->freq_hz / 1.0e6f; int best = 4; float bd = 1e9f;
                for (int k = 0; k < WP_N; ++k) { const float d = fabsf(logf(WP[k].f / (mhz > 0.5f ? mhz : 0.5f))); if (d < bd) { bd = d; best = k; } }
                s_wprop = best + 1;
            } else s_wprop = s_wprop >= WP_N ? 0 : s_wprop + 1;
            s_wst_seq++;
        }
        wm_clamp(&s_wv);
        return a;
    }
    int best = -1, bd = 12 * 12;
    for (int i = 0; i < s_wst_n; ++i) {
        int sx, sy;
        if (!wm_to_xy(&s_wv, s_wst[i].lat, s_wst[i].lon, &sx, &sy)) continue;
        const int d = (sx - x) * (sx - x) + (sy - my) * (sy - my);
        if (d < bd) { bd = d; best = i; }
    }
    if (best >= 0) { s_wst_sel = best; s_wst_seq++; return a; }                    /* pick a station */
    float la, lo; wm_from_xy(&s_wv, x, my, &la, &lo);                               /* else: centre on the tap */
    s_wv.clat = la; s_wv.clon = lo; wm_clamp(&s_wv);
    return a;
}

static int s_su = -1;                                   /* first-run wizard page, -1 = not running */
static void su_next(void);

/* ---- SET QTH keyboard */
#define QK_X0 8
#define QK_DX 59
#define QK_W 55
#define QK_Y0 (CONT_Y + 64)
#define QK_DY 42
#define QK_H 38
static int qth_keys(char *o)                             /* characters allowed at position s_qlen */
{
    int n = 0; const int p = s_qlen;
    if (p < 2) for (char c = 'A'; c <= 'R'; ++c) o[n++] = c;
    else if (p == 2 || p == 3 || (p >= 6 && p < 8)) for (char c = '0'; c <= '9'; ++c) o[n++] = c;
    else if (p < 6) for (char c = 'a'; c <= 'x'; ++c) o[n++] = c;
    return n;
}
static void draw_qth(void)
{
    title("SET QTH (MAIDENHEAD LOCATOR)");
    char f[9]; const int slots = s_qlen >= 6 ? 8 : 6;
    for (int i = 0; i < slots; ++i) f[i] = i < s_qlen ? s_qbuf[i] : '_';
    f[slots] = 0;
    rbox(8, CONT_Y + 24, 250, 34, PANEL, CYAN, 0);
    gfx_text(8 + (250 - gfx_text_width(&font_med, f)) / 2, CONT_Y + 28, &font_med, f, FG, PANEL);
    const bool okay = s_qlen == 4 || s_qlen == 6 || s_qlen == 8;
    static const struct { const char *t; int x, w; } BB[3] = { { "<", 268, 56 }, { "OK", 332, 64 }, { "X", 404, 68 } };
    for (int i = 0; i < 3; ++i) {
        const bool dim = (i == 1 && !okay) || (i == 0 && s_qlen == 0);
        rbox(BB[i].x, CONT_Y + 24, BB[i].w, 34, i == 1 && okay ? BTN_ON : BTN_BG, dim ? GRID : TH->edge, RB_BEVEL);
        gfx_text(BB[i].x + (BB[i].w - gfx_text_width(&font_med, BB[i].t)) / 2, CONT_Y + 28, &font_med, BB[i].t, dim ? DIM : FG,
                 i == 1 && okay ? BTN_ON : BTN_BG);
    }
    char k[26]; const int n = qth_keys(k);
    for (int i = 0; i < n; ++i) {
        const int x = QK_X0 + (i % 8) * QK_DX, y = QK_Y0 + (i / 8) * QK_DY;
        const char t[2] = { k[i], 0 };
        rbox(x, y, QK_W, QK_H, TILE_BG, GRID, RB_BEVEL);
        gfx_text(x + (QK_W - 12) / 2, y + 7, &font_med, t, FG, TILE_BG);
    }
    if (n == 0) gfx_text(8, QK_Y0 + 10, &font_small, "8 characters: press OK", DIM, BG);
}
static ui_action_t tap_qth(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (y >= CONT_Y + 24 && y < CONT_Y + 58) {
        if (x >= 268 && x < 324) { if (s_qlen) s_qbuf[--s_qlen] = 0; s_content_dirty = true; }
        else if (x >= 332 && x < 396 && (s_qlen == 4 || s_qlen == 6 || s_qlen == 8)) {
            memset(S->qth, 0, sizeof S->qth); memcpy(S->qth, s_qbuf, (size_t)s_qlen);
            s_wst_seq++; if (s_su >= 0) su_next(); else go(V_WORLD);
        } else if (x >= 404) { if (s_su >= 0) su_next(); else go(V_WORLD); }
        return a;
    }
    char k[26]; const int n = qth_keys(k);
    for (int i = 0; i < n; ++i) {
        const int kx = QK_X0 + (i % 8) * QK_DX, ky = QK_Y0 + (i / 8) * QK_DY;
        if (x >= kx && x < kx + QK_W && y >= ky && y < ky + QK_H) { s_qbuf[s_qlen++] = k[i]; s_qbuf[s_qlen] = 0; s_content_dirty = true; break; }
    }
    return a;
}



/* ---------------------------------------------------------------- band propagation tiles
 * BAND menu pages 6 and 7: broadcast bands, then amateur and other services, each tile coloured by
 * how likely the band is open now (propagation.h: an estimate from time, place and solar flux).
 * Tap a tile to tune the band. */
#define PROP_X0 TILE_X0
#define PROP_Y0 (CONT_Y + 22)
#define PROP_DY 44
#define PROP_H 40
static int s_prop_key = -1;
static void prop_rect(int i, int *x, int *y) { *x = PROP_X0 + (i % TILES_PER_ROW) * TILE_DX; *y = PROP_Y0 + (i / TILES_PER_ROW) * PROP_DY; }
static void prop_where(float *lat, float *lon)
{
    if (S->qth[0] && wm_loc(S->qth, lat, lon)) return;
    *lat = 0.0f; *lon = (float)S->tz_h * 15.0f;           /* no QTH: the time zone gives the longitude */
}
/* the propagation grades need the time of day (and the season). A radio can know the time but not the date (no RTC
 * battery, `make settime` sets the time only): then the Sun's declination is taken at the March equinox */
static int64_t prop_utc_s(void)
{
    const int64_t s = ST->utc_ms / 1000;
    if (s > 1704067200) return s;                                  /* a real date */
    return 1710892800 + (s % 86400 + 86400) % 86400;               /* 2024-03-20 + the time of day */
}
static bool prop_clock_ok(void) { return ST->utc_ms / 1000 > 1704067200 || ST->clock_set; }
static int prop_time_key(void) { return (int)(ST->utc_ms / 300000) * 1000 + (int)S->sfi + (S->qth[0] ? S->qth[0] + S->qth[1] : 0) + (int)S->tz_h; }

static void draw_prop(void)
{
    const int pg = s_band_page - NMEMPAGES;
    char t[64]; snprintf(t, sizeof t, "BAND CONDITIONS %d OF %d: %s", pg + 1, PROP_PAGES, pg == 0 ? "BROADCAST" : "AMATEUR / OTHER");
    title(t);
    float lat, lon; prop_where(&lat, &lon);
    const int64_t us = prop_utc_s();
    const float cz = prop_cos_zenith(lat, lon, us);
    const bool ok = prop_clock_ok();
    int n; const pband_t *B = prop_bands(pg, &n);
    static const char *const QN[5] = { "CLOSED", "POOR", "FAIR", "GOOD", "LOCAL" };
    for (int i = 0; i < n; ++i) {
        int x, y; prop_rect(i, &x, &y);
        prop_q_t q = B[i].local ? PQ_LOCAL : prop_grade(B[i].f_mhz, cz, (int)S->sfi);
        gfx_color_t fill = q == PQ_GOOD ? RGB(22, 118, 56) : q == PQ_FAIR ? RGB(150, 118, 18) : q == PQ_POOR ? RGB(140, 40, 40)
                         : q == PQ_LOCAL ? RGB(30, 78, 128) : RGB(50, 54, 62);
        const char *w = QN[q];
        if (!ok && !B[i].local) { fill = RGB(50, 54, 62); w = "NO CLOCK"; }
        const bool cur = S->freq_hz >= B[i].lo_hz && S->freq_hz <= B[i].hi_hz;
        rbox(x, y, TILE_W, PROP_H, fill, cur ? GREEN : GRID, RB_BEVEL | (cur ? RB_THICK : 0));
        gfx_text(x + (TILE_W - gfx_text_width(&font_small, B[i].name)) / 2, y + 4, &font_small, B[i].name, RGB(244, 247, 250), fill);
        gfx_text(x + (TILE_W - tiny_w(w)) / 2, y + 25, &font_tiny, w, RGB(220, 226, 232), fill);
    }
    char b[64];
    if (!ok) snprintf(b, sizeof b, "Clock not set (RDS, FT8 or CLOCK)");
    else {
        const int64_t l = ((us + (int64_t)S->tz_h * 3600) % 86400 + 86400) % 86400;
        snprintf(b, sizeof b, "Local %02d:%02d   Sun: %s   SFI %d", (int)(l / 3600), (int)(l / 60 % 60),
                 cz > 0.12f ? "DAY" : cz < -0.12f ? "NIGHT" : "GREY LINE", (int)S->sfi);
    }
    gfx_text((480 - gfx_text_width(&font_small, b)) / 2, PROP_Y0 + 3 * PROP_DY + 2, &font_small, b, FG, BG);
    const char *h = S->qth[0] ? "Estimate for 3000 km paths. Tap a band to tune it. SFI: TOOLS."
                              : "Set your QTH (TOOLS > World map) for the best estimate. Tap = tune.";
    gfx_text((480 - tiny_w(h)) / 2, PROP_Y0 + 3 * PROP_DY + 22, &font_tiny, h, DIM, BG);
}
static ui_action_t tap_prop(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    const int pg = s_band_page - NMEMPAGES;
    int n; const pband_t *B = prop_bands(pg, &n);
    for (int i = 0; i < n; ++i) {
        int tx, ty; prop_rect(i, &tx, &ty);
        if (x >= tx && x < tx + TILE_W && y >= ty && y < ty + PROP_H) {
            S->freq_hz = B[i].dial_hz; S->mode = B[i].mode;      /* the main loop retunes and sets the mode's filter */
            s_content_dirty = true;
            break;
        }
    }
    return a;
}

/* ---------------------------------------------------------------- first-run setup wizard
 * Full screen, like a phone's first start: welcome, time zone, clock, QTH, screen, audio and
 * battery, done. Every step can be skipped ("Omitir todo") and the wizard can be run again from
 * TOOLS. Texts are plain ASCII Spanish (the fonts have no accents). It edits the settings
 * directly, like the menus; setup_done is set when it ends. */
#define SU_PAGES 8
static const char *const SU_TITLE[SU_PAGES] = { "Bienvenido", "Zona horaria", "Hora y fecha", "Tu ubicacion (QTH)", "Pantalla", "Audio y bateria", "Modo de uso", "Listo" };
static const char *const SU_HINT[SU_PAGES] = {
    "GALENA SDR - configuracion inicial", "Para mostrar la hora local", "El reloj se pone en hora solo",
    "Cuadricula Maidenhead, por ejemplo FJ34", "Brillo y colores", "Salida de sonido y ahorro", "Facil o experto", "La radio esta lista" };
#define SU_NAV_Y (BTN_Y + 8)
#define SU_NAV_H 38

static void su_button(int x, int y, int w, int h, const char *t, bool on)
{
    rbox(x, y, w, h, on ? BTN_ON : BTN_BG, on ? GREEN : TH->edge, RB_BEVEL);
    gfx_text(x + (w - gfx_text_width(&font_med, t)) / 2, y + (h - 16) / 2, &font_med, t, FG, on ? BTN_ON : BTN_BG);
}
static void su_centre_on(int y, const gfx_font_t *f, const char *t, gfx_color_t c, gfx_color_t bg)
{
    gfx_text((480 - gfx_text_width(f, t)) / 2, y, f, t, c, bg);
}
static void su_centre(int y, const gfx_font_t *f, const char *t, gfx_color_t c) { su_centre_on(y, f, t, c, BG); }

static void draw_setup(void)
{
    gfx_fill(0, 0, 480, 320, BG);
    /* header: step title, hint and progress dots */
    gfx_fill(0, 0, 480, CONT_Y - 1, PANEL);
    su_centre_on(6, &font_med, SU_TITLE[s_su], FG, PANEL);
    for (int i = 0; i < SU_PAGES; ++i) rfill(240 - SU_PAGES * 9 + i * 18 + 3, 34, 8, 8, i == s_su ? GREEN : i < s_su ? mixc(GREEN, BG, 110) : GRID, 3);
    su_centre_on(48, &font_small, SU_HINT[s_su], DIM, PANEL);
    gfx_fill(0, CONT_Y - 1, 480, 1, GRID);
    const int y0 = CONT_Y + 14;
    char b[40];
    switch (s_su) {
    case 0:
        su_centre(y0 + 8, &font_med, "GALENA SDR", GREEN);
        su_centre(y0 + 56, &font_small, "Te haremos unas preguntas para dejar la radio lista:", FG);
        su_centre(y0 + 78, &font_small, "zona horaria, ubicacion, pantalla, audio y bateria.", FG);
        su_centre(y0 + 110, &font_small, "Puedes omitir cualquier paso y cambiarlo despues.", DIM);
        break;
    case 1:
        su_button(40, y0 + 22, 100, 64, "-", false);
        su_button(340, y0 + 22, 100, 64, "+", false);
        if (S->tz_h == 0) snprintf(b, sizeof b, "UTC"); else snprintf(b, sizeof b, "UTC%+d", (int)S->tz_h);
        rbox(150, y0 + 22, 180, 64, PANEL, CYAN, 0);
        gfx_text(150 + (180 - gfx_text_width(&font_med, b)) / 2, y0 + 40, &font_med, b, FG, PANEL);
        su_centre(y0 + 104, &font_small, "Toca - o + para cambiarla.", FG);
        su_centre(y0 + 126, &font_small, "Colombia, Peru y Ecuador: UTC-5", DIM);
        break;
    case 2: {
        const int64_t t = ST->utc_ms / 1000;
        if (t > 1704067200) {                              /* after 2024: the clock has been set */
            const int64_t l = ((t + (int64_t)S->tz_h * 3600) % 86400 + 86400) % 86400;
            snprintf(b, sizeof b, "Hora local: %02d:%02d", (int)(l / 3600), (int)(l / 60 % 60));
            su_centre(y0 + 4, &font_med, b, GREEN);
        } else su_centre(y0 + 4, &font_med, "Hora sin ajustar", ORANGE);
        su_centre(y0 + 40, &font_small, "El reloj se pone solo de dos maneras:", FG);
        su_centre(y0 + 64, &font_small, "- con el RDS de una emisora FM (modo WFM)", FG);
        su_centre(y0 + 84, &font_small, "- con una senal FT8 (decodificador FT8)", FG);
        su_centre(y0 + 116, &font_small, "A mano: pulsacion larga en HARD (menu CLOCK)", DIM);
        break; }
    case 3: draw_qth(); break;
    case 4:
        su_centre(y0 - 2, &font_small, "Brillo de la pantalla", FG);
        su_button(40, y0 + 18, 100, 48, "-", false);
        su_button(340, y0 + 18, 100, 48, "+", false);
        snprintf(b, sizeof b, "%d %%", (int)S->bright_max);
        rbox(150, y0 + 18, 180, 48, PANEL, CYAN, 0);
        gfx_text(150 + (180 - gfx_text_width(&font_med, b)) / 2, y0 + 34, &font_med, b, FG, PANEL);
        su_centre(y0 + 84, &font_small, "Tema de colores (toca para cambiar)", FG);
        su_button(40, y0 + 104, 400, 48, THEMN[S->theme % NTHEMES], false);
        break;
    case 5: {
        su_centre(y0 - 2, &font_small, "Salida de sonido", FG);
        static const char *const OUTN[3] = { "Auricular", "Altavoz", "Ambos" };
        for (int i = 0; i < 3; ++i) su_button(15 + i * 160, y0 + 18, 140, 46, OUTN[i], S->out == i);
        su_centre(y0 + 84, &font_small, "Ahorro de bateria", FG);
        for (int i = 0; i < 3; ++i) su_button(15 + i * 160, y0 + 104, 140, 46, PWRN[i], S->power_mode == i);
        break; }
    case 6:
        su_centre(y0 - 2, &font_small, "Como quieres usar la radio?", FG);
        su_button(20, y0 + 18, 210, 66, "FACIL", S->easy_mode == 1);
        su_button(250, y0 + 18, 210, 66, "EXPERTO", S->easy_mode == 0);
        su_centre(y0 + 98, &font_small, "Facil: mosaicos grandes para empezar.", FG);
        su_centre(y0 + 118, &font_small, "Experto: espectro, cascada y todos los ajustes.", FG);
        su_centre(y0 + 140, &font_small, "Cambia cuando quieras: TOOLS > Easy mode", DIM);
        break;
    default:
        su_centre(y0 + 8, &font_med, "Listo!", GREEN);
        su_centre(y0 + 56, &font_small, "Cambia cualquier ajuste despues en los menus.", FG);
        su_centre(y0 + 80, &font_small, "Repetir: MODE > TOOLS > Setup wizard", DIM);
        su_centre(y0 + 104, &font_small, S->easy_mode ? "Modo FACIL: boton EXPERT para el modo completo" : "Modo EXPERTO", DIM);
        break;
    }
    /* navigation */
    if (s_su > 0 && s_su < SU_PAGES - 1) su_button(8, SU_NAV_Y, 110, SU_NAV_H, "Atras", false);
    if (s_su < SU_PAGES - 1) su_button(185, SU_NAV_Y, 110, SU_NAV_H, "Omitir", false);
    su_button(362, SU_NAV_Y, 110, SU_NAV_H, s_su == SU_PAGES - 1 ? "Empezar" : s_su == 0 ? "Comenzar" : "Siguiente", true);
}

static void su_goto(int p)
{
    s_su = p;
    if (p == 3) { s_qlen = 0; memset(s_qbuf, 0, sizeof s_qbuf); }
    s_content_dirty = true;
}
static void su_finish(void)
{
    s_su = -1;
    S->setup_done = 1;
    s_view = home_view(); s_sel = -1; s_flt_focus = s_flt_pbt = false;
    s_need_full = true; s_content_dirty = true;
}
static void su_next(void) { if (s_su >= SU_PAGES - 1) su_finish(); else su_goto(s_su + 1); }

void ui_setup_start(void)
{
    s_view = home_view(); s_flt_focus = s_flt_pbt = false;
    su_goto(0);
}
bool ui_setup_active(void) { return s_su >= 0; }

static ui_action_t tap_setup(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (y >= BTN_Y) {                                        /* navigation row */
        if (y < SU_NAV_Y || y >= SU_NAV_Y + SU_NAV_H) return a;
        if (x >= 362 && x < 472) su_next();
        else if (x >= 185 && x < 295 && s_su < SU_PAGES - 1) su_finish();
        else if (x >= 8 && x < 118 && s_su > 0 && s_su < SU_PAGES - 1) su_goto(s_su - 1);
        return a;
    }
    const int y0 = CONT_Y + 14;
    switch (s_su) {
    case 1:
        if (y >= y0 + 22 && y < y0 + 86) {
            if (x >= 40 && x < 140 && S->tz_h > -12) S->tz_h--;
            else if (x >= 340 && x < 440 && S->tz_h < 14) S->tz_h++;
            s_content_dirty = true;
        }
        break;
    case 3: return tap_qth(x, y);
    case 4:
        if (y >= y0 + 18 && y < y0 + 66) {
            int v = S->bright_max;
            if (x >= 40 && x < 140) v -= 10; else if (x >= 340 && x < 440) v += 10; else break;
            if (v < 10) v = 10;
            if (v > 100) v = 100;
            if (v < S->bright_min) v = S->bright_min;
            S->bright_max = (uint8_t)v; s_content_dirty = true;
        } else if (y >= y0 + 104 && y < y0 + 152 && x >= 40 && x < 440) {
            S->theme = (uint8_t)((S->theme + 1) % NTHEMES); s_content_dirty = true;
        }
        break;
    case 5:
        if (y >= y0 + 18 && y < y0 + 64) {
            for (int i = 0; i < 3; ++i) if (x >= 15 + i * 160 && x < 155 + i * 160) { S->out = (uint8_t)i; s_content_dirty = true; }
        } else if (y >= y0 + 104 && y < y0 + 150) {
            for (int i = 0; i < 3; ++i) if (x >= 15 + i * 160 && x < 155 + i * 160) { S->power_mode = (uint8_t)i; s_content_dirty = true; }
        }
        break;
    case 6:
        if (y >= y0 + 18 && y < y0 + 84) { if (x >= 20 && x < 230) S->easy_mode = 1; else if (x >= 250 && x < 460) S->easy_mode = 0; s_content_dirty = true; }
        break;
    default: break;
    }
    return a;
}

/* ---------------------------------------------------------------- content */
static int  s_el_key;
static bool s_rds_tile_en;                  /* the MODE menu's RDS tile was last drawn enabled */
static void draw_content(void)
{
    if (s_view == V_E_LISTEN) {                          /* colours follow the clock, the dial follows the knob */
        const int k = prop_time_key() ^ (int)(S->freq_hz / 1000u) * 7 ^ ((int)S->mode << 24);
        if (k != s_el_key) { s_el_key = k; s_content_dirty = true; }
    }
    if (s_view == V_MAIN) { draw_main_content(s_content_dirty); s_content_dirty = false; return; }
    if (s_view == V_RDS) { const bool all = s_content_dirty; s_content_dirty = false; draw_rds(all); return; }
    if (s_view == V_WORLD) { s_content_dirty = false; draw_world(); return; }
    if (s_view == V_DEC) { s_content_dirty = false; draw_dec_menu(); return; }
    if (s_view == V_FT) { s_content_dirty = false; draw_ft(); return; }
    if (s_view == V_SAT) { draw_sat(); return; }          /* 8 text rows, once per ui_draw() */
    if (s_view == V_LOG) { if (s_content_dirty || (ST->log ? ST->log->seq : 0u) != s_log_seen) { s_content_dirty = false; draw_log(); } return; }
    if (s_view == V_QTH) { if (s_content_dirty) { s_content_dirty = false; draw_qth(); } return; }
    if (s_view == V_TOOLS) {                             /* the RDS tile follows the dial in and out of the FM band */
        const bool en = rds_band();
        if (en != s_rds_tile_en) { s_rds_tile_en = en; s_content_dirty = true; }
    }
    if (s_view == V_BAND && s_band_page >= NMEMPAGES) {   /* the tiles follow the clock (every 5 minutes) and the settings */
        const int k = prop_time_key();
        if (k != s_prop_key) { s_prop_key = k; s_content_dirty = true; }
    }
    if (!s_content_dirty) return;
    s_content_dirty = false;
    switch (s_view) {
    case V_HARD:   title("HARD SETTING"); break;
    case V_AUDIO:  title("AUDIO SETTING"); break;
    case V_VISUAL: title("VISUAL SETTING"); break;
    case V_MODE:   title("SELECT MODE"); break;
    case V_NOISE:  title("NOISE SETTING"); break;
    case V_TOOLS:  title("TOOLS"); break;
    case V_E_LISTEN: title("LISTEN: tap one. Green good, red poor, blue local"); break;
    case V_E_TUNE:   title("TUNE: steps, type a frequency, or pick how it sounds"); break;
    case V_E_SOUND:  title("SOUND: volume, noise and output"); break;
    case V_E_SCREEN: title("SCREEN: colours and brightness"); break;
    case V_E_MORE:   title("MORE: map, satellites, clock and settings"); break;
    case V_CLOCK:  title("CLOCK / DATE SETTING (UTC)"); break;
    case V_BAND: {
        if (s_band_page >= NMEMPAGES) { s_band_light = false; draw_prop(); return; }
        char t[32]; snprintf(t, sizeof t, "BAND PAGE %d OF %d", s_band_page + 1, NBANDPAGES);
        if (s_band_light) {                              /* page turn: the strip's text and the cells are all that changes */
            s_band_light = false;
            gfx_fill(0, CONT_Y + 2, 480, 17, PANEL);
            gfx_text((480 - gfx_text_width(&font_small, t)) / 2, CONT_Y + 2, &font_small, t, FG, PANEL);
        } else title(t);
        for (int i = 0; i < 10; ++i) draw_mem(s_band_page * 10 + i);
        return; }
    case V_KEYPAD: draw_keypad(); return;
    default: return;
    }
    int n; tiles(s_view, &n);
    for (int i = 0; i < n; ++i) draw_tile(s_view, i);
}

/* ---------------------------------------------------------------- splash
 * "GALENA SDR / by Selenium2106", shown at boot and when the display comes back on.
 * While it is up, ui_draw() and ui_full_redraw() draw nothing; ui_splash_end()
 * redraws the whole screen. */
static bool s_splash;

/* GALENA SDR logo (sketch C): the name in 5x7 block letters over a spectrum whose centre
 * peak is a crystal point, with a faded reflection. Drawn with plain rectangles, so it
 * needs no bitmap and no font glyphs. */
static const struct { char c; uint8_t r[7]; } SPLASH_PX[] = {
    { 'G', { 0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E } },
    { 'A', { 0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 } },
    { 'L', { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F } },
    { 'E', { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F } },
    { 'N', { 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 } },
    { 'S', { 0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E } },
    { 'D', { 0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E } },
    { 'R', { 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 } },
};

static void splash_text(int x, int y, int s, const char *t, gfx_color_t c)
{
    for (; *t; ++t, x += 6 * s) {
        for (unsigned k = 0; k < sizeof SPLASH_PX / sizeof SPLASH_PX[0]; ++k) {
            if (SPLASH_PX[k].c != *t) continue;
            for (int r = 0; r < 7; ++r) {
                const uint8_t b = SPLASH_PX[k].r[r];
                for (int col = 0; col < 5;) {
                    if (!(b & (0x10 >> col))) { ++col; continue; }
                    int e = col;
                    while (e < 5 && (b & (0x10 >> e))) ++e;
                    gfx_fill(x + col * s, y + r * s, (e - col) * s, s, c);
                    col = e;
                }
            }
            break;
        }
    }
}

static gfx_color_t mix_color(gfx_color_t a, int pa)     /* a over black, weight pa/255 */
{
    return mixc(a, RGB(0, 0, 0), pa);
}

/* one 16 px bar of height h on baseline y; dir -1 grows up, +1 down (reflection).
 * peak: the 8 rows at the tip are a point, 45 degrees. */
static void splash_bar(int x, int base, int h, int dir, bool peak, gfx_color_t c)
{
    const int body = peak ? h - 8 : h;
    if (dir < 0) gfx_fill(x, base - body, 16, body, c); else gfx_fill(x, base, 16, body, c);
    if (!peak) return;
    for (int r = 0; r < 8; ++r) {                         /* tip row r is 2*(r+1) px wide */
        const int w = 2 * (r + 1);
        gfx_fill(x + 8 - w / 2, dir < 0 ? base - h + r : base + h - 1 - r, w, 1, c);
    }
}

void ui_splash_show(void)
{
    static const uint8_t H[17] = { 22, 34, 28, 46, 40, 64, 52, 86, 112, 86, 52, 64, 40, 46, 28, 34, 22 };
    const gfx_color_t col[7] = { RGB(255, 154, 46), RGB(183, 216, 58), RGB(56, 210, 107), RGB(56, 210, 107),
                                 RGB(47, 168, 200), RGB(47, 168, 200), RGB(42, 111, 219) };
    const int s = 7, base = 215, x0 = 48;
    s_splash = true;
    gfx_fill(0, 0, 480, 320, RGB(0, 0, 0));                 /* the logo has its own colours, whatever the theme */
    splash_text(44, 30, s, "GALENA", RGB(232, 238, 243));
    splash_text(44 + 6 * 6 * s + 3 * s, 30, s, "SDR", RGB(56, 210, 107));
    for (int i = 0; i < 17; ++i) {
        const int d = i < 8 ? 8 - i : i - 8;
        const gfx_color_t c = col[d > 6 ? 6 : d];
        splash_bar(x0 + 23 * i, base, H[i], -1, d == 0, c);
        splash_bar(x0 + 23 * i, base + 3, H[i] / 2, +1, d == 0, mix_color(c, 55));
    }
    {   /* release number, centred under the name */
        static const char ver[] = "v" GALENA_VERSION;
        gfx_text((480 - gfx_text_width(&font_small, ver)) / 2, 84, &font_small, ver, RGB(255, 154, 46), RGB(0, 0, 0));
    }
    gfx_fill(x0 - 4, base, 392, 2, RGB(159, 176, 191));
    static const char cr[] = "by Selenium2106";
    gfx_text((480 - gfx_text_width(&font_small, cr)) / 2, 288, &font_small, cr, RGB(120, 128, 140), RGB(0, 0, 0));
}

void ui_splash_end(void)
{
    if (!s_splash) return;
    s_splash = false;
    ui_full_redraw();
}

static int s_theme_applied = -1;
/* make S->theme the active colour set; the whole screen and the trace panel are repainted */
static void theme_apply(void)
{
    int t = S->theme < NTHEMES ? S->theme : 0;
    TH = &THEMES[t];
    s_theme_applied = S->theme;
    if (SP) {
        SP->c_bg = TH->sp_bg;     SP->c_grid = TH->sp_grid; SP->c_fill = TH->sp_fill;
        SP->c_top = TH->sp_top;   SP->c_band = TH->sp_band; SP->c_mark = TH->sp_mark;
    }
    s_need_full = true; s_spec_dirty = true;
}

void ui_draw(void)
{
    if (s_splash) return;
    if (S->theme != s_theme_applied) theme_apply();
    if (s_su >= 0) {                                      /* the setup wizard owns the whole screen */
        if (s_need_full) { s_need_full = false; s_content_dirty = true; }
        if (s_content_dirty) { s_content_dirty = false; draw_setup(); }
        return;
    }
    if (s_view == V_SSTV) { draw_sstv_full(); return; }
    if (s_need_full) { s_need_full = false; ui_full_redraw(); return; }
    draw_top();
    draw_header();
    draw_content();
    draw_buttons();
    s_full = false;
}

void ui_full_redraw(void)
{
    s_full = true; s_content_dirty = true; s_band_light = false;
    if (s_splash) return;                 /* ui_splash_end() redraws */
    /* the header (22..69) and the content area repaint every pixel they own; the top bar and the button
     * bar leave gaps (corners of the rounded boxes, margins), so only those two are cleared first */
    gfx_fill(0, 0, 480, HDR_Y, BG);
    gfx_fill(0, CONT_Y + CONT_H, 480, 320 - (CONT_Y + CONT_H), BG);
    ui_draw();
}

void ui_init(settings_t *s, ui_status_t *st, spec_t *spec)
{
    S = s; ST = st; SP = spec;
    theme_apply();
    s_view = home_view(); s_sel = -1; s_ndec = 0;
    ui_full_redraw();
}

void ui_spectrum_updated(void) { s_spec_dirty = true; }
bool ui_in_menu(void) { return !is_home(); }

void ui_decode_line(const char *line)
{
    if (s_ndec == DEC_LINES) { memmove(s_dec[0], s_dec[1], sizeof s_dec[0] * (DEC_LINES - 1)); s_ndec--; }
    snprintf(s_dec[s_ndec++], sizeof s_dec[0], "%s", line);
    s_dec_dirty = true;
    if (S && (S->decoder == DEC_FT8 || S->decoder == DEC_FT4)) { wm_note_line(line); ft_add(line); }
}
void ui_decode_text(const char *t)
{
    const size_t W = 53;                                 /* characters per decode line */
    if (s_ndec == 0) { s_ndec = 1; s_dec[0][0] = 0; }
    for (; *t; ++t) {
        char *l = s_dec[s_ndec - 1];
        size_t n = strlen(l);
        if (*t == '\n' || n >= W) {
            if (s_ndec == DEC_LINES) { memmove(s_dec[0], s_dec[1], sizeof s_dec[0] * (DEC_LINES - 1)); s_ndec--; }
            s_dec[s_ndec++][0] = 0;
            if (*t == '\n') continue;
            l = s_dec[s_ndec - 1]; n = 0;
        }
        if ((unsigned char)*t >= 32) { l[n] = *t; l[n + 1] = 0; }
    }
    s_dec_dirty = true;
}
void ui_clear_decodes(void) { s_ndec = 0; s_dec_dirty = true; }

/* ---------------------------------------------------------------- events */
static void go(view_t v)
{
    if (s_view == V_SSTV) { s_view = V_MAIN; s_need_full = true; }
    s_view = (s_view == v) ? home_view() : v;
    s_sel = -1; s_flt_focus = s_flt_pbt = false;
    s_content_dirty = true;
    if (s_view == V_CLOCK) {
        int64_t t = ST->utc_ms / 1000;
        s_clock[0] = (int)((t / 3600) % 24); s_clock[1] = (int)((t / 60) % 60); s_clock[2] = (int)(t % 60);
        int y; unsigned mo, d;
        wm_civil_from_days(t / 86400, &y, &mo, &d);
        s_clock[3] = (int)d; s_clock[4] = (int)mo; s_clock[5] = y < 2024 ? 2024 : y > 2099 ? 2099 : y;
        s_sel = 4;                                       /* the knob edits the time zone right away */
    }
    s_cache[E_WORLD][0] = 0; s_cache[E_SAT][0] = 0; s_cache[E_FT][0] = 0; s_cache[E_DEC][0] = 0;
    if (s_view == V_FT) { s_ft_pg = 0; s_ft_sel = -1; }
    if (s_view == V_QTH) s_qlen = 0, memset(s_qbuf, 0, sizeof s_qbuf);
    if (s_view == V_BAND) s_band_page = 0;
    if (s_view == V_KEYPAD) s_keys[0] = 0;
}

static int hit_tile(int x, int y, int n)
{
    for (int i = 0; i < n; ++i) {
        int tx, ty; tile_rect(i, &tx, &ty);
        if (x >= tx && x < tx + TILE_W && y >= ty && y < ty + tile_h()) return i;
    }
    return -1;
}

static void retile(int old, int now)
{
    if (old >= 0) draw_tile(s_view, old);
    if (now >= 0) draw_tile(s_view, now);
}

static void easy_set(bool on)
{
    S->easy_mode = on ? 1 : 0;
    s_view = home_view(); s_sel = -1; s_flt_focus = s_flt_pbt = false;
    s_need_full = true; s_content_dirty = true;
}

static ui_action_t tap_menu(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    int n; const tile_t *t = tiles(s_view, &n);
    int i = hit_tile(x, y, n);
    if (i < 0) return a;
    const tile_t *ti = &t[i];
    int old = s_sel; s_sel = i;
    switch (ti->kind) {
    case T_TOGGLE: tset(ti, !tget(ti)); break;
    case T_BAND: {                                       /* EASY LISTEN: tune the service, select its mode */
        S->freq_hz = EB[ti->act].hz; S->mode = EB[ti->act].mode;
        s_sel = -1; s_content_dirty = true;
        return a; }
    case T_ENUM:                                         /* EASY: a tap steps the value (the knobs keep volume and tuning) */
        if (S->easy_mode) { int32_t span = ti->mx - ti->mn + 1; tset(ti, ti->mn + ((tget(ti) + 1 - ti->mn) % span + span) % span); }
        break;
    case T_INT:
        if (S->easy_mode) { int32_t v = tget(ti) + ti->step; tset(ti, v > ti->mx ? ti->mn : v); }
        break;
    case T_DECODER: s_sel = old; go(V_DEC); return a;                 /* the decoder picker: one tile per decoder */
    case T_MODESEL: {
        const uint8_t om = S->mode;
        if (ti->act == DM_AM && S->mode == DM_AM) settings_am_toggle(S);   /* AM <-> AM BC */
        S->mode = (uint8_t)ti->act;
        /* the active bar moves from the old mode's tile to this one (and the AM tile's name may change):
         * redraw those, not the whole menu; the tapped and the previously selected tile follow in retile() */
        for (int j = 0; j < n; ++j)
            if (j != i && j != old && t[j].kind == T_MODESEL && (t[j].act == om || t[j].act == DM_AM)) draw_tile(s_view, j);
        break; }
    case T_ACTION:
        if (ti->act == UIA_SET_CLOCK) { a.kind = UIA_SET_CLOCK; a.arg = s_clock[0] * 3600 + s_clock[1] * 60 + s_clock[2]; }
        else if (ti->act == UIA_SET_DATE) {
            const int dm = wm_days_in_month(s_clock[5], s_clock[4]);
            if (s_clock[3] > dm) s_clock[3] = dm;
            a.kind = UIA_SET_DATE; a.arg = (int32_t)wm_days_from_civil(s_clock[5], (unsigned)s_clock[4], (unsigned)s_clock[3]);
            s_content_dirty = true;
        }
        else if (ti->act == ACT_FLTPRE) flt_preset_next(S);
        else if (ti->act == ACT_LOG) { go(V_LOG); return a; }
        else if (ti->act == ACT_SAT) { go(V_SAT); return a; }
        else if (ti->act == ACT_TOOLS) { go(V_TOOLS); return a; }
        else if (ti->act == ACT_EASY) { easy_set(!S->easy_mode); return a; }
        else if (ti->act == ACT_KEYPAD) { go(V_KEYPAD); return a; }
        else if (ti->act == ACT_CLOCK) { go(V_CLOCK); return a; }
        else if (ti->act == ACT_EVOL_DN || ti->act == ACT_EVOL_UP) { int v = S->volume + (ti->act == ACT_EVOL_UP ? 4 : -4); S->volume = (uint8_t)(v < 0 ? 0 : v > 63 ? 63 : v); }
        else if (ti->act >= ACT_ESTEP && ti->act < ACT_ESTEP + 8) {
            int64_t f = (int64_t)S->freq_hz + ESTEP_HZ[ti->act - ACT_ESTEP];
            S->freq_hz = (uint32_t)(f < 50000 ? 50000 : f > 2000000000 ? 2000000000 : f);
        }
        else if (ti->act == ACT_SETUP) { ui_setup_start(); return a; }
        else if (ti->act == UIA_LOG_ADD) { a.kind = UIA_LOG_ADD; a.arg = 0; }
        else if (ti->act == UIA_SCAN_TOGGLE) { a.kind = UIA_SCAN_TOGGLE; a.arg = 0; }
        else if (ti->act == ACT_WORLD) { go(V_WORLD); return a; }
        else if (ti->act == ACT_RDS) {
            if (!rds_band()) { s_sel = old; return a; }      /* outside the FM band: the tile is disabled */
            S->mode = DM_WFM;                                /* only WFM runs the RDS decoder */
            go(V_RDS);
            return a;
        }
        break;
    default: break;
    }
    retile(old, i);
    return a;
}

/* three passband presets per mode (narrow / normal / wide), tile "Filter preset": each tap goes to the next
 * one (from whichever is closest to the current edges); the FLT box shows the result */
static void flt_preset_next(settings_t *s)
{
    static const int16_t P[DM_COUNT][3][2] = {
        /* AM  */ { {0, 3000},   {0, 4500},   {0, AM_BC_HI} },
        /* LSB */ { {300, 2400}, {100, 2800}, {50, 3600} },
        /* USB */ { {300, 2400}, {100, 2800}, {50, 3600} },
        /* NFM */ { {0, 4000},   {0, 6000},   {0, 8000} },
        /* WFM */ { {0, 8000},   {0, 12000},  {0, 15000} },
        /* CW  */ { {550, 850},  {400, 900},  {300, 1100} },
        /* SAM */ { {0, 3000},   {0, 4500},   {0, 6000} },
    };
    const int m = s->mode;
    int best = 0, bd = 1 << 30;
    for (int i = 0; i < 3; ++i) {
        int d = abs(P[m][i][0] - s->bw_lo[m]) + abs(P[m][i][1] - s->bw_hi[m]);
        if (d < bd) { bd = d; best = i; }
    }
    const int nx = bd == 0 ? (best + 1) % 3 : best;       /* not on a preset: snap to the nearest first */
    s->bw_lo[m] = P[m][nx][0]; s->bw_hi[m] = P[m][nx][1];
    settings_sanitize(s);
}

static ui_action_t tap_keypad(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    for (int i = 0; i < 16; ++i) {
        int kx, ky, w, h; key_rect(i, &kx, &ky, &w, &h);
        if (x < kx || x >= kx + w || y < ky || y >= ky + h) continue;
        size_t n = strlen(s_keys);
        const char *k = KEYS[i];
        if (!strcmp(k, "X")) { go(V_KEYPAD); return a; }
        if (!strcmp(k, "CLR")) s_keys[0] = 0;
        else if (!strcmp(k, "<")) { if (n) s_keys[n - 1] = 0; }
        else if (!strcmp(k, "MHz") || !strcmp(k, "kHz")) {
            double v = atof(s_keys) * (k[0] == 'M' ? 1e6 : 1e3);
            if (v >= 50000.0 && v <= 2e9) S->freq_hz = (uint32_t)(v + 0.5);
            go(V_KEYPAD);
            return a;
        } else if (n < 12) { s_keys[n] = k[0]; s_keys[n + 1] = 0; }
        char t[40]; snprintf(t, sizeof t, "FREQUENCY: %s_", s_keys);
        gfx_fill(0, CONT_Y + 2, 480, 17, BG);
        int w2 = gfx_text_width(&font_small, t);
        gfx_text((480 - w2) / 2, CONT_Y + 2, &font_small, t, FG, BG);
        return a;
    }
    return a;
}

/* Tune to the frequency under screen column x of the panorama (it is centred on the dial),
 * rounded to the step, at most 1 kHz: "the tapped signal or close to it". */
int ui_scale_y(void) { int hs, hw, ys, ysc, yw, yd; spec_heights(&hs, &hw, &ys, &ysc, &yw, &yd); return ysc; }

static void tune_to_column(int x)
{
    if (ST->hz_per_col <= 0) return;
    double f = ST->centre_hz + (x - 240) * (double)ST->hz_per_col;
    uint32_t st = ui_steps[S->step_i] < 1000 ? ui_steps[S->step_i] : 1000;
    if (f > 2e9) f = 2e9;
    if (f > 50000) S->freq_hz = (uint32_t)(f / st + 0.5) * st;
}

static ui_action_t tap(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (s_su >= 0) return tap_setup(x, y);
    if (s_view == V_SSTV) { s_view = V_MAIN; ui_full_redraw(); return a; }
    if (y >= BTN_Y) {                                    /* bottom buttons */
        int b = x / BTN_W;
        if (S->easy_mode) { if (b == 5) easy_set(false); else go((view_t)(V_E_LISTEN + b)); return a; }
        if (b == 0) go(V_HARD); else if (b == 1) go(V_AUDIO); else if (b == 2) go(V_VISUAL);
        else if (b == 3) go(V_NOISE); else if (b == 4) go(V_MODE); else if (b == 5) go(V_BAND);
        return a;
    }
    if (S->easy_mode && y < CONT_Y && !(y >= HDR_Y && y < BAR_Y - 2 && x >= RD_W)) return a;   /* EASY: only the frequency and the output icon react up here */
    if (y < TOP_H) {                                     /* indicator boxes */
        for (int e = E_SQL; e <= E_FLT; ++e) {
            if (x < s_ind_x[e] || x >= s_ind_x[e] + s_ind_w[e]) continue;
            switch (e) {
            case E_SQL: S->sql_on ^= 1; break;
            case E_NB:  S->nb_on ^= 1; break;
            case E_NR:  S->nr_on ^= 1; break;
            case E_AGC: S->agc_mode = (uint8_t)((S->agc_mode + 1) % AGC_COUNT); break;
            case E_ANT: S->ant_hiz ^= 1; break;
            case E_PRE: S->preamp ^= 1; break;
            case E_MODE: go(V_MODE); break;
            case E_FLT:                                   /* tap: edit edges -> slide passband (PBT) -> off */
                if (!s_flt_focus) s_flt_focus = true;
                else if (!s_flt_pbt) s_flt_pbt = true;
                else s_flt_focus = s_flt_pbt = false;
                break;
            default: break;
            }
        }
        return a;
    }
    if (y < CONT_Y) {
        if (y >= BAR_Y - 2) go(V_HARD);                  /* stock: signal level (the bar) -> HARD */
        else if (x < RD_W) S->meter_dbm ^= 1;            /* the readout: SNR <-> dBm */
        else if (x < ICON_X) go(V_KEYPAD);              /* stock: frequency -> direct entry */
        else S->out = (uint8_t)((S->out + 2) % 3);       /* output icon cycles */
        return a;
    }
    switch (s_view) {
    case V_MAIN: {
        if (sstv_layout()) {                           /* picture: full size; panel: clear the text */
            if (x < SSTV_PX) { s_view = V_SSTV; s_img_full_dirty = true; }
            return a;
        }
        int hs, hw, ys, ysc, yw, yd;
        int dec = spec_heights(&hs, &hw, &ys, &ysc, &yw, &yd);
        if (dec && y >= yd) {
            if (S->decoder == DEC_FT8 || S->decoder == DEC_FT4) go(V_FT);      /* the calls window: last 50, details */
            else { a.kind = UIA_CLEAR_DECODES; ui_clear_decodes(); }
        }
        else if (rtty_layout()) { }                                      /* RTTY scope: audio, not RF: nothing to tune by touch */
        else if (y >= ys && y < ysc) tune_to_column(x);                  /* spectrum trace: tune to the tapped signal */
        else if (y >= yw && y < yd) { S->zoom = S->zoom == 4 ? 1 : (uint8_t)(S->zoom * 2); s_content_dirty = true; }   /* waterfall: zoom */
        return a; }
    case V_BAND: {
        if (s_band_page >= NMEMPAGES) return tap_prop(x, y);
        int i = hit_tile(x, y, 10);
        if (i >= 0 && S->mem[s_band_page * 10 + i].used) { a.kind = UIA_RECALL_MEM; a.arg = s_band_page * 10 + i; s_content_dirty = true; }
        return a; }
    case V_KEYPAD: return tap_keypad(x, y);
    case V_WORLD: return tap_world(x, y);
    case V_QTH: return tap_qth(x, y);
    case V_LOG: return tap_log(x, y);
    case V_SAT: return tap_sat(x, y);
    case V_FT: return tap_ft(x, y);
    case V_DEC: return tap_dec(x, y);
    case V_RDS:                                          /* the PTY line switches RDS / RBDS programme-type names */
        if (y >= RDS_PTY_Y - 4 && y < RDS_PTY_Y + 22 && x >= 100 && x < 370) { S->rds_rbds ^= 1; s_cache[E_RDS_INFO][0] = 0; }
        else if (y >= 232 && y < 258 && x < 286 && ST->rds.ct_valid) { a.kind = UIA_SYNC_RDS; a.arg = 0; }   /* the CT line */
        return a;
    default: return tap_menu(x, y);
    }
}

static ui_action_t long_press(int x, int y)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (s_su >= 0) return a;
    if (y >= BTN_Y && x < BTN_W && !S->easy_mode) { s_view = V_MAIN; go(V_CLOCK); return a; }       /* stock: long HARD -> CLOCK */
    if (s_view == V_BAND && s_band_page < NMEMPAGES && y >= CONT_Y && y < BTN_Y) {
        int i = hit_tile(x, y, 10);
        if (i >= 0) { a.kind = UIA_SAVE_MEM; a.arg = s_band_page * 10 + i; s_content_dirty = true; }
        return a;
    }
    if (s_view == V_MAIN && y >= CONT_Y && y < BTN_Y && ST->hz_per_col > 0 && !sstv_layout()) {  /* tune to the tapped signal */
        int hs, hw, ys, ysc, yw, yd;
        spec_heights(&hs, &hw, &ys, &ysc, &yw, &yd);
        if (y >= ys && y < yd && !rtty_layout()) tune_to_column(x);          /* long press: tune from the waterfall too */
    }
    return a;
}

static void world_gesture(int x, int y)
{
    if (s_two) {
        const float fx = (float)(s_x2 - x), fy = (float)(s_y2 - y);
        const float d = sqrtf(fx * fx + fy * fy);
        const int mx = (x + s_x2) / 2, my = (y + s_y2) / 2 - CONT_Y;
        if (!s_pinch) {
            s_pinch = true; s_drag = true; s_long_done = true;
            s_pd0 = d > 1.0f ? d : 1.0f; s_pz0 = WM_ZOOMS[s_wv.zi];
            wm_from_xy(&s_wv, mx, my, &s_p_lat, &s_p_lon);
        } else {
            const float want = s_pz0 * d / s_pd0;
            int zi = 0; float best = 1e9f;
            for (int k = 0; k < WM_NZOOM; ++k) { const float e = fabsf(logf(WM_ZOOMS[k] / want)); if (e < best) { best = e; zi = k; } }
            if (zi != s_wv.zi) {
                s_wv.zi = zi;
                const float sc = wm_scale(&s_wv);                 /* the point under the fingers stays under them */
                s_wv.clon = wm_wrap180(s_p_lon - (mx + 0.5f - WM_W / 2) / sc);
                s_wv.clat = s_p_lat - (WM_H / 2 - my - 0.5f) / sc;
                wm_clamp(&s_wv);
            }
        }
        return;
    }
    if (s_pinch) {                                              /* one finger left: keep panning from where it is */
        s_pinch = false; s_dx = x; s_dy = y; s_w_c0 = s_wv;
        return;
    }
    const int dx = x - s_dx, dy = y - s_dy;
    if (!s_drag && abs(dx) < 6 && abs(dy) < 6) return;
    s_drag = true; s_long_done = true;
    const float sc = wm_scale(&s_wv);
    s_wv.clon = wm_wrap180(s_w_c0.clon - dx / sc);
    s_wv.clat = s_w_c0.clat + dy / sc;
    wm_clamp(&s_wv);
}

ui_action_t ui_touch(int x, int y, bool down)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (down && !s_down) {
        s_down = true; s_dx = x; s_dy = y; s_down_ms = ST->now_ms; s_long_done = false;
        int hs, hw, ys, ysc, yw, yd; spec_heights(&hs, &hw, &ys, &ysc, &yw, &yd);
        s_drag = false; s_drag_f0 = S->freq_hz;
        s_pinch = false; s_w_c0 = s_wv;
        s_w_on = s_su < 0 && s_view == V_WORLD && x < WM_BX && y >= CONT_Y && y < CONT_Y + WM_H;   /* a gesture on the map itself */
        s_drag_ok = s_su < 0 && s_view == V_MAIN && !rtty_layout() && ST->hz_per_col > 0 && y >= ysc - 8 && y < ysc + SCALE_H + 8;   /* the scale bar and a finger's width around it */
    } else if (down && s_down && s_w_on) {
        world_gesture(x, y);
    } else if (down && s_down && s_drag_ok) {            /* drag the scale: the spectrum follows the finger */
        const int dx = x - s_dx;
        if (!s_drag && abs(dx) >= 8) { s_drag = true; s_long_done = true; }
        if (s_drag) {
            double f = (double)s_drag_f0 - dx * (double)ST->hz_per_col;
            const uint32_t st = ui_steps[S->step_i] < 1000 ? ui_steps[S->step_i] : 1000;
            if (f < 50000.0) f = 50000.0;
            if (f > 2e9) f = 2e9;
            S->freq_hz = (uint32_t)(f / st + 0.5) * st;
        }
    } else if (down && s_down) {
        if (!s_long_done && ST->now_ms - s_down_ms >= 800u && abs(x - s_dx) < 20 && abs(y - s_dy) < 20) {
            s_long_done = true;
            a = long_press(s_dx, s_dy);
        }
    } else if (!down && s_down) {
        s_down = false;
        if (!s_long_done && !s_drag) a = tap(s_dx, s_dy);
        s_drag = s_drag_ok = s_w_on = s_pinch = false;
    }
    return a;
}

void ui_tick(void) {}

ui_action_t ui_encoders(int dt, int dv)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (s_su >= 0 || s_view == V_KEYPAD) return a;
    if (s_flt_focus) {
        int m = S->mode;
        int stepw = m == DM_WFM ? 500 : 50;
        if (s_flt_pbt) {                                   /* PBT: both edges move together, the width stays */
            int sh = dt * 50 + dv * 50;
            if (S->bw_lo[m] + sh < 0) sh = -S->bw_lo[m];
            if (S->bw_hi[m] + sh > 15000) sh = 15000 - S->bw_hi[m];
            S->bw_lo[m] = (int16_t)(S->bw_lo[m] + sh); S->bw_hi[m] = (int16_t)(S->bw_hi[m] + sh);
            settings_sanitize(S);
            return a;
        }
        S->bw_hi[m] = (int16_t)(S->bw_hi[m] + dv * stepw);
        S->bw_lo[m] = (int16_t)(S->bw_lo[m] + dt * 50);
        settings_sanitize(S);
        return a;
    }
    if (dv) {
        if (s_view == V_MAIN || s_view == V_BAND || s_sel < 0 || S->easy_mode) {
            int v = S->volume + dv; S->volume = (uint8_t)(v < 0 ? 0 : v > 63 ? 63 : v);
        } else {
            int n; const tile_t *t = tiles(s_view, &n);
            if (t && s_sel < n && (t[s_sel].kind == T_INT || t[s_sel].kind == T_ENUM || t[s_sel].kind == T_TOGGLE)) {
                const tile_t *ti = &t[s_sel];
                if (ti->kind == T_INT && ti->off == F(fft_max) && fft_auto()) return a;     /* FFT min is AUTO: this one is off */
                int32_t v = tget(ti) + dv * ti->step;
                if (ti->kind == T_ENUM) { int32_t span = ti->mx - ti->mn + 1; v = ti->mn + ((v - ti->mn) % span + span) % span; }
                tset(ti, v);
                draw_tile(s_view, s_sel);
                if (ti->kind == T_INT && ti->off == F(fft_min))          /* AUTO on/off dims or lights the FFT max tile */
                    for (int j = 0; j < n; ++j) if (t[j].kind == T_INT && t[j].off == F(fft_max)) draw_tile(s_view, j);
            }
        }
    }
    if (dt) {
        if (s_view == V_BAND) {
            int p = s_band_page + (dt > 0 ? 1 : -1), np = NBANDPAGES;
            s_band_page = (p % np + np) % np;
            s_prop_key = -1;
            s_content_dirty = true; s_band_light = true;      /* only the title and the 10 cells change */
        } else {
            /* A burst of edges (contact bounce, a stalled main loop) must not throw the dial across the
             * whole range: at most 5 detents per 20 ms poll (a fast hand gives 2-3), and the x10
             * acceleration only on the fine steps (x10 on a 100 kHz step is 1 MHz per detent). */
            if (dt > 5) dt = 5; else if (dt < -5) dt = -5;
            int32_t mult = ((dt > 2 || dt < -2) && ui_steps[S->step_i] <= 1000) ? 10 : 1;   /* acceleration */
            int64_t st = ui_steps[S->step_i];
            int64_t f = (int64_t)S->freq_hz + (int64_t)dt * mult * st;
            f -= f % st;
            if (f < 50000) f = 50000;
            if (f > 2000000000) f = 2000000000;
            S->freq_hz = (uint32_t)f;
        }
    }
    return a;
}

ui_action_t ui_knob_button(int knob, ui_btn_t ev)
{
    ui_action_t a = { UIA_NONE, 0 };
    if (s_su >= 0) return a;
    if (knob == 3 && ev == UIB_LONG && s_view == V_MAIN) { a.kind = UIA_RESET_SETTINGS; return a; }   /* manual §6.1 */
    if (!is_home() || s_flt_focus) {                                   /* stock: a knob press leaves a menu */
        if (ev == UIB_SHORT) { s_view = home_view(); s_flt_focus = s_flt_pbt = false; s_sel = -1; s_content_dirty = true; }
        return a;
    }
    if (knob == 1) {
        if (ev == UIB_SHORT) S->step_i = (uint8_t)((S->step_i + 1) % 7);
        else if (ev == UIB_LONG) {                                     /* AM -> USB -> LSB -> AM (bench) */
            S->mode = S->mode == DM_AM ? DM_USB : S->mode == DM_USB ? DM_LSB : DM_AM;
        }
    } else if (knob == 2) {
        if (ev == UIB_SHORT) S->out = (uint8_t)((S->out + 2) % 3);   /* SPK -> HP -> BOTH */
        else if (ev == UIB_LONG) a.kind = UIA_SAVE_NOW;
    }
    return a;
}

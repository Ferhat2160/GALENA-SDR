/* ui.h — the stock-style user interface (stock manual §4-§5).
 *
 * Layout (480 x 320, as the stock screen photos in the manual):
 *   y   0..21  indicator boxes: SQL NB NR AGC ANT PRE <mode> AGC nn VOL nn FLT lo-hi battery
 *   y  22..67  S-meter + SNR (left; tap = HARD menu), step + frequency (right; tap = keypad),
 *              audio-output icon, settings-saved dot
 *   y  70..263 main: info strip (zoom, decoder, clock), spectrum, frequency scale,
 *              waterfall, decoder text; or a menu (title + tiles); or the keypad
 *   y 266..319 buttons HARD AUDIO VISUAL NR MODE BAND
 *
 * The UI edits a settings_t in place; the application compares it with what it
 * last applied (radio layer) and reprograms the hardware. Actions that are not
 * settings (save memory, reset, set clock) come back as ui_action_t. Portable:
 * drawing via gfx, no hardware access. */
#ifndef UI_H
#define UI_H
#include <stdint.h>
#include <stdbool.h>
#include "settings.h"
#include "listenlog.h"
#include "spectrum.h"

#define UI_NSAT 8
typedef struct {                       /* one row of the satellites window (filled by main.c) */
    char    name[9];
    uint8_t valid, up, tracking;       /* up: above the horizon now */
    float   az, el, max_el;
    int32_t t_s;                       /* seconds to AOS (up = 0: not above) or to LOS (up = 1); -1: no pass found */
} ui_sat_t;

typedef struct {                   /* what the RDS window shows (the application copies it from the decoder) */
    bool     sync;                 /* block sync */
    uint8_t  quality;              /* 0..100: good blocks among the last 32 */
    uint16_t pi;
    uint8_t  pty, tp, ta, ms;      /* ms: 1 music, 0 speech */
    int16_t  ecc;                  /* extended country code, -1 unknown */
    char     ps[9];
    char     rt[65];
    uint8_t  naf;                  /* alternative frequencies: code 1..204 = 87.5 MHz + 0.1 MHz * code */
    uint8_t  af[25];
    bool     ct_valid;             /* clock time: UTC hour/minute and modified Julian day ... */
    uint8_t  ct_h, ct_m;
    int8_t   ct_off;               /* ... plus the broadcaster's local offset, half hours */
    int32_t  ct_mjd;
} ui_rds_t;

typedef struct {                   /* live values the UI shows (owned by the application) */
    float    smeter_dbm;           /* calibrated signal level */
    float    snr_db;
    int64_t  utc_ms;
    int      sync_state;           /* 0 unsynced, 1 acquiring, 2 locked */
    bool     clock_set;            /* the UTC time of day is known (RTC, CLOCK menu, make settime, RDS or FT8); the date may still be missing */
    int      batt_pct;             /* -1 unknown */
    uint16_t batt_mv;              /* cell voltage in mV, about 0.5 s average; 0 unknown */
    bool     charging;
    bool     batt_full;            /* charging and the cell is full */
    const ui_sat_t *sats;          /* UI_NSAT rows, NULL: none */
    uint8_t  sat_msg;              /* 0 ok, 1 no QTH, 2 clock not set */
    const llog_t *log;             /* listening log (NULL: none) */
    bool     scan_on;              /* the scanner runs: "SCAN" in the info line */
    uint8_t  batt_low;             /* 0 ok, 1 low (<= 15 %), 2 critical (<= 5 %): the icon blinks */
    float    agc_gain_db;
    bool     stereo;               /* WFM pilot locked */
    bool     squelch_open;
    bool     dirty_settings;       /* changed since the last save (orange dot) */
    uint32_t saved_flash_ms;       /* green dot until this time */
    bool     decoder_busy;         /* activity indicator */
    uint32_t centre_hz;            /* frequency at the spectrum's centre column (the dial) */
    float    hz_per_col;           /* spectrum scale at the current zoom */
    const char *decoder_name;      /* label on the MODE-menu decoder tile */
    uint32_t now_ms;
    char     rds_ps[9];            /* WFM: RDS station name, "" if none */
    char     rds_rt[65];           /* WFM: RDS RadioText */
    ui_rds_t rds;                  /* WFM: everything for the RDS window */
    bool     clock_rds;            /* the clock was set from an RDS clock time (CT label turns green) */
} ui_status_t;

typedef enum {
    UIA_NONE = 0,
    UIA_SAVE_MEM,                  /* arg = cell */
    UIA_RECALL_MEM,                /* arg = cell */
    UIA_RESET_SETTINGS,
    UIA_SET_CLOCK,                 /* arg = seconds of day (UTC) */
    UIA_SET_DATE,                  /* arg = days since 1970-01-01 (keeps the time of day) */
    UIA_LOG_ADD,                   /* HARD menu: log the frequency now */
    UIA_LOG_CLEAR,                 /* log window: CLEAR */
    UIA_LOG_GO,                    /* log window: tap an entry, arg = k (0 = newest): tune to it */
    UIA_SAT_TRACK,                 /* satellites window: arg = slot 0..7, track it (Doppler) / stop */
    UIA_SCAN_TOGGLE,               /* MODE menu: start / stop the scanner */
    UIA_SYNC_RDS,                  /* RDS window, tap on the CT line: set the clock from the station's clock time */
    UIA_CLEAR_DECODES,
    UIA_SAVE_NOW,
} ui_action_kind_t;
typedef struct { ui_action_kind_t kind; int32_t arg; } ui_action_t;

typedef enum { UIB_NONE = 0, UIB_SHORT, UIB_LONG } ui_btn_t;

void ui_init(settings_t *s, ui_status_t *st, spec_t *spec);
/* events; each may return an action for the application */
void         ui_touch_second(bool two, int x2, int y2);     /* call before ui_touch: a second finger is down (pinch zoom) */
ui_action_t ui_touch(int x, int y, bool down);         /* call every poll (down/up), long press inside */
ui_action_t ui_encoders(int tune_detents, int vol_detents);
ui_action_t ui_knob_button(int knob, ui_btn_t ev);      /* knob 1 = tuning, 2 = volume, 3 = both (long = reset) */
void        ui_tick(void);                              /* long-press timing; uses st->now_ms */
/* drawing: call often; redraws only what changed */
void ui_draw(void);
void ui_full_redraw(void);
void ui_splash_show(void);                              /* "GALENA SDR / by Selenium2106" until ui_splash_end() */
void ui_splash_end(void);
void ui_setup_start(void);                              /* first-run setup wizard (full screen); sets settings.setup_done when it ends */
bool ui_setup_active(void);
void ui_spectrum_updated(void);                         /* new spectrum row pushed */
void ui_decode_line(const char *line);
/* World map: a moving object heard by a decoder (APRS station, ship, balloon). The same name just moves. */
enum { UI_WK_FT = 0, UI_WK_APRS, UI_WK_AIS, UI_WK_SONDE, UI_WK_HORUS };
void ui_world_add(int kind, const char *name, double lat, double lon);
bool ui_sat_open(void);                                 /* the satellites window is showing (main.c computes passes only then) */
int  ui_scale_y(void);                                  /* top row of the frequency scale bar (tests) */
int  ui_world_view(float *clat, float *clon);              /* WORLD MAP centre (tests); returns the zoom step
int  ui_world_count(void);                              /* objects on the map (tests) */
void ui_decode_text(const char *text);                  /* CW/RTTY: append to the last line, wrap, \n = new line */
void ui_clear_decodes(void);
/* SSTV picture (RGB565, owned by the application; NULL detaches). Shown instead of
 * the panorama while the decoder is SSTV; tap it for the full-size view. */
#define UI_SSTV_W 320
#define UI_SSTV_H 256
void ui_sstv_attach(const uint16_t *img);
void ui_sstv_rows(int r0, int r1);                      /* rows [r0, r1) changed */
void ui_sstv_text(int line, const char *t);            /* text panel line 0..8 (0 = title) */
/* step table shared with the application */
extern const uint32_t ui_steps[7];
const char *ui_mode_name(int dm);
/* modified Julian day (RDS clock time) -> calendar date; exported for the host tests */
void ui_mjd_to_date(int32_t mjd, int *year, int *month, int *day);
/* hit regions for tests */
bool ui_in_menu(void);
#endif

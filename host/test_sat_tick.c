#include <stdio.h>
#include <stdarg.h>
#include "sat.h"
#include "settings.h"
#include "ui.h"
#define rtt_printf printf
typedef struct { uint32_t sat_msg; const ui_sat_t *sats; } fake_st_t;
static settings_t s_set; static struct { uint8_t sat_msg; const ui_sat_t *sats; } s_st;
static llog_t s_log_unused;
static uint8_t fram[4096]; static int64_t g_utc;
static bool fram_write(uint16_t a, const void *s, uint32_t n) { memcpy(fram + (a - 0x4400), s, n); return true; }
static bool fram_read(uint16_t a, void *d, uint32_t n) { memcpy(d, fram + (a - 0x4400), n); return true; }
static int64_t utc_now_ms(void) { return g_utc; }
static bool geo_locator_to_latlon(const char *q, double *la, double *lo) { (void)q; *la = -37.8; *lo = 145.0; return true; }
static bool sat_open = true;
bool ui_sat_open(void) { return sat_open; }
const char *ui_mode_name(int m) { (void)m; return "NFM"; }
/* ---- satellites: FRAM 0x4400 (after the settings), TLEs from the PC (tools/sat_load.py), tracking ---- */
#define SAT_FRAM_ADDR 0x4400u
#define SAT_MAGIC     0x31544153u                    /* "SAT1" */
static sat_t      s_sat[SAT_N];
static ui_sat_t   s_sat_ui[UI_NSAT];
static int        s_sat_track = -1;                  /* slot being tracked (Doppler), -1 = none */
static uint32_t   s_sat_hz;                          /* the frequency tracking last set (a different dial = the user took over) */

static uint8_t    s_sat_have[SAT_N];                 /* pass search done for this slot (sat_tick) */
static void sat_save(void)
{
    memset(s_sat_have, 0, sizeof s_sat_have);
    uint32_t m = SAT_MAGIC;
    if (!fram_write(SAT_FRAM_ADDR, &m, 4) || !fram_write(SAT_FRAM_ADDR + 4, s_sat, sizeof s_sat))
        rtt_printf("sat: FRAM write failed\n");
}
static void sat_load(void)
{
    uint32_t m = 0;
    memset(s_sat, 0, sizeof s_sat);
    if (fram_read(SAT_FRAM_ADDR, &m, 4) && m == SAT_MAGIC) {
        fram_read(SAT_FRAM_ADDR + 4, s_sat, sizeof s_sat);
        for (int i = 0; i < SAT_N; ++i) { s_sat[i].name[8] = 0; if (s_sat[i].valid && !(s_sat[i].mm > 0.5 && s_sat[i].mm < 20.0)) memset(&s_sat[i], 0, sizeof s_sat[i]); }
    }
}
static void sat_list(void)
{
    for (int i = 0; i < SAT_N; ++i) {
        const sat_t *s = &s_sat[i];
        if (!s->name[0] && !s->has1 && !s->has2) continue;
        rtt_printf("sat %d %s %lu Hz %s  TLE %c%c %s\n", i + 1, s->name, (unsigned long)s->freq_hz, ui_mode_name(s->mode),
                   s->has1 ? '1' : '-', s->has2 ? '2' : '-', s->valid ? "ok" : "incomplete");
    }
    rtt_printf("> ");
}

/* once per second: positions for the window (and the passes, one satellite per second, only while it is open),
 * and the Doppler of the tracked satellite */
static void sat_tick(uint32_t now)
{
    static uint32_t last; static int rr; static double aos[SAT_N], los[SAT_N], mx[SAT_N]; uint8_t *const have = s_sat_have;
    if (now - last < 1000u) return;
    last = now;
    double hl, ho; const bool qth = s_set.qth[0] && geo_locator_to_latlon(s_set.qth, &hl, &ho);
    const int64_t um = utc_now_ms();
    const bool clk = um > 1704067200000LL;                       /* before 2024: not a real clock */
    const double t = (double)um / 1000.0;
    s_st.sat_msg = !qth ? 1 : !clk ? 2 : 0;
    if (ui_sat_open() || s_sat_track >= 0) {
        for (int i = 0; i < SAT_N; ++i) {
            ui_sat_t *u = &s_sat_ui[i];
            memset(u, 0, sizeof *u);
            const sat_t *s = &s_sat[i];
            if (!s->valid) { have[i] = 0; continue; }
            u->valid = 1; snprintf(u->name, sizeof u->name, "%s", s->name); u->tracking = i == s_sat_track;
            u->t_s = -1;
            if (!qth || !clk) continue;
            sat_look_t l; sat_look_at(s, hl, ho, t, &l);
            u->az = (float)l.az; u->el = (float)l.el; u->up = l.el > 0.0;
            if (have[i] && t >= (u->up ? los[i] : aos[i]) + 1.0) have[i] = 0;          /* that pass is over: search again */
            if (have[i]) { u->t_s = (int32_t)((u->up ? los[i] : aos[i]) - t); u->max_el = (float)mx[i]; }
        }
        if (ui_sat_open() && qth && clk) {                                              /* one search per second */
            for (int k = 0; k < SAT_N; ++k) {
                const int i = (rr + k) % SAT_N;
                if (!s_sat[i].valid || have[i]) continue;
                sat_pass_t p; sat_next_pass(&s_sat[i], hl, ho, t, 10.0 * 3600.0, &p);
                if (p.found) { aos[i] = p.aos_s; los[i] = p.los_s; mx[i] = p.max_el; have[i] = 1; }
                rr = (i + 1) % SAT_N;
                break;
            }
        }
    }
    s_st.sats = s_sat_ui;
    if (s_sat_track >= 0) {                                                             /* Doppler */
        const sat_t *s = &s_sat[s_sat_track];
        if (!s->valid || !qth || !clk || s_set.freq_hz != s_sat_hz) {
            if (s_set.freq_hz != s_sat_hz) rtt_printf("sat: tracking off (dial moved)\n");
            s_sat_track = -1;
        } else {
            sat_look_t l; sat_look_at(s, hl, ho, t, &l);
            const uint32_t f = sat_doppler_hz(s->freq_hz, l.rr_kms);
            if ((int32_t)(f - s_set.freq_hz) >= 100 || (int32_t)(s_set.freq_hz - f) >= 100) { s_set.freq_hz = f; s_sat_hz = f; }
        }
    }
}


int main(void)
{
    memset(&s_set, 0, sizeof s_set); strcpy(s_set.qth, "QF22");
    sat_load();
    memset(&s_sat[0], 0, sizeof s_sat[0]);
    strcpy(s_sat[0].name, "ISS"); s_sat[0].freq_hz = 145800000u; s_sat[0].mode = DM_NFM;
    sat_tle1(&s_sat[0], "1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927");
    sat_tle2(&s_sat[0], "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537");
    s_sat[0].epoch_s = 1790000000.0;                   /* same orbit, moved to a date the clock check accepts (after 2024) */
    sat_save();
    memset(s_sat, 0, sizeof s_sat); sat_load();
    int fails = 0;
    if (!s_sat[0].valid || strcmp(s_sat[0].name, "ISS")) { printf("FAIL reload from FRAM\n"); fails++; }
    g_utc = (int64_t)(s_sat[0].epoch_s + 3600) * 1000;
    uint32_t now = 5000;
    int found = 0;
    for (int k = 0; k < 4000 && !found; ++k) { sat_tick(now); now += 1000; g_utc += 1000; if (s_sat_ui[0].t_s >= 0 && s_sat_ui[0].valid) found = 1; }
    if (!found) { printf("FAIL no pass found by the tick\n"); fails++; }
    else printf("pass in %d s, max el %.0f\n", (int)s_sat_ui[0].t_s, (double)s_sat_ui[0].max_el);
    /* track through a pass: the dial must follow the Doppler by more than 3 kHz in total and never jump */
    ui_action_t a = { UIA_SAT_TRACK, 0 }; (void)a;
    { const int wait = s_sat_ui[0].t_s - 150; g_utc += (int64_t)wait * 1000; now += (uint32_t)wait * 1000u; }   /* 150 s before rise */
    s_sat_track = 0; s_set.freq_hz = s_sat_hz = s_sat[0].freq_hz;
    g_utc += 1000; now += 1000; sat_tick(now);              /* the first retune from the nominal frequency may be big */
    uint32_t fmin = ~0u, fmax = 0, prev;
    prev = s_set.freq_hz; int jumps = 0;
    for (int k = 0; k < 1100; ++k) {
        g_utc += 1000; now += 1000; sat_tick(now);
        if (s_sat_track < 0) { printf("FAIL tracking stopped by itself at %d\n", k); fails++; break; }
        if (s_set.freq_hz < fmin) fmin = s_set.freq_hz;
        if (s_set.freq_hz > fmax) fmax = s_set.freq_hz;
        const int d = (int)(s_set.freq_hz - prev); if (d > 400 || d < -400) jumps++; prev = s_set.freq_hz;
    }
    printf("track range %lu..%lu Hz (span %lu), jumps %d\n", (unsigned long)fmin, (unsigned long)fmax, (unsigned long)(fmax - fmin), jumps);
    if (fmax - fmin < 5000 || fmax - fmin > 9000) { printf("FAIL span\n"); fails++; }
    if (jumps) { printf("FAIL jumps\n"); fails++; }
    s_set.freq_hz += 1000; sat_tick(now + 1000);
    if (s_sat_track != -1) { printf("FAIL dial moved should stop tracking\n"); fails++; }
    printf(fails ? "sat tick: FAIL\n" : "sat tick: OK\n");
    return fails != 0;
}

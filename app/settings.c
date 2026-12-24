/* settings.c — see settings.h. */
#include "settings.h"
#include "band_plan.h"
#include <stddef.h>
#include <string.h>

typedef struct { uint32_t magic, version, len, crc; } hdr_t;
_Static_assert(sizeof(hdr_t) + sizeof(settings_t) <= SET_FRAM_SIZE, "settings record too big for its FRAM area");

uint32_t settings_crc32(const void *p, uint32_t n)
{
    const uint8_t *b = p;
    uint32_t c = 0xffffffffu;
    while (n--) {
        c ^= *b++;
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & -(c & 1u));
    }
    return ~c;
}

void settings_defaults(settings_t *s)
{
    memset(s, 0, sizeof *s);
    s->freq_hz = 774000u; s->mode = DM_AM;           /* owner's choice (bench 2026-12-12) */
    s->step_i = 2;                                    /* 1 kHz */
    s->volume = 0x30; s->out = OUT_SPK;
    static const int16_t LO[DM_COUNT] = { 0,   100,  100,  0,    0,     400, 0 };
    static const int16_t HI[DM_COUNT] = { AM_BC_HI, 2800, 2800, 6000, 15000, 900, 4500 };
    for (int m = 0; m < DM_COUNT; ++m) { s->bw_lo[m] = LO[m]; s->bw_hi[m] = HI[m]; }
    s->enc1_rev = s->enc2_rev = 1;                    /* owner's radio (bench) */
    /* LNA gain reduction off: on MW it costs ~13 dB of SNR (bench 2026-12-13, 774 kHz:
     * carrier/noise 19.5 dB with it, 32.9 dB without; IF gain 30 vs 40 makes no SNR
     * difference). Strong stations are handled by the IF gain back-off in main.c. */
    s->lna_gr = 0;
    s->rf_gain = 30;                                  /* see main.c: 40 clipped on the bench */
    s->agc_mode = AGC_MEDIUM; s->agc_lim = 70; s->agc_gain = 60;
    s->nb_thresh = 10; s->nb_config = 1;
    s->nr_thresh = 5;
    s->sql_thresh = 20;
    s->wfm_stereo = 1;
    s->notch_hz = 1000;
    s->bright_min = 20; s->bright_max = 50;           /* stock power-on 50 % */
    s->reduce_time = 0; s->sleep_time = 0; s->lcd_sleep = 0;
    s->fft_ave = 3; s->fft_scale = 60; s->fft_color = 0; s->fft_grid = 1; s->batt_warn = 1; s->scan_thr = -90; s->scan_hold = 3; s->touch_filter = 1; s->sfi = 100; s->freq_prop = 1; s->enc_filter = 1; s->lrpt_chan = 0; s->lrpt_qpsk = 0; s->fft_max = -20; s->fft_min = -80; s->power_hold = 1; s->emi_mode = 0; s->if_shift_on = 1; s->if_shift_khz = 12;
    s->pan_percent = 50; s->wtf_delay = 1; s->wtf_gain = 50;
    s->zoom = 1;
    s->decoder = DEC_OFF; s->min_snr = -20;
    s->rtty_baud_i = 0; s->rtty_shift_i = 1;
    s->am_bc = 1; s->am_alt_lo = AM_HAM_LO; s->am_alt_hi = AM_HAM_HI;   /* broadcast active */
    settings_mem_page(s, SET_MEM_NAVTEX, DEC_NAVTEX);
    settings_mem_page(s, SET_MEM_WEFAX, DEC_WEFAX);
}

int settings_mem_page(settings_t *s, unsigned first, int dec)
{
    int n = 0;
    const uint32_t *hz = band_plan_list(dec, &n);
    if (first >= SET_NMEM) return 0;
    if (n > (int)(SET_NMEM - first)) n = (int)(SET_NMEM - first);
    if (n > 10) n = 10;
    for (int i = 0; i < n; ++i) {
        mem_cell_t *c = &s->mem[first + i];
        c->used = 1; c->freq_hz = hz[i]; c->mode = DM_USB;
        c->bw_lo = s->bw_lo[DM_USB]; c->bw_hi = s->bw_hi[DM_USB];
    }
    return n;
}

void settings_am_toggle(settings_t *s)
{
    int16_t lo = s->bw_lo[DM_AM], hi = s->bw_hi[DM_AM];
    s->bw_lo[DM_AM] = s->am_alt_lo; s->bw_hi[DM_AM] = s->am_alt_hi;
    s->am_alt_lo = lo; s->am_alt_hi = hi;
    s->am_bc ^= 1;
}

#define CLAMP(f, lo, hi) do { if ((f) < (lo)) (f) = (lo); if ((f) > (hi)) (f) = (hi); } while (0)

void settings_sanitize(settings_t *s)
{
    CLAMP(s->freq_hz, 50000u, 2000000000u);
    if (s->mode >= DM_COUNT) s->mode = DM_AM;
    CLAMP(s->step_i, 0, 6);
    CLAMP(s->volume, 0, 63);
    if (s->out > OUT_BOTH) s->out = OUT_SPK;
    for (int m = 0; m < DM_COUNT; ++m) {
        CLAMP(s->bw_lo[m], 0, 15000);
        CLAMP(s->bw_hi[m], 100, m == DM_WFM ? 15000 : 8000);
        if (s->bw_hi[m] <= s->bw_lo[m] + 50) s->bw_hi[m] = (int16_t)(s->bw_lo[m] + 50);
    }
    s->am_bc &= 1;
    CLAMP(s->am_alt_lo, 0, 15000);
    CLAMP(s->am_alt_hi, 100, 8000);
    if (s->am_alt_hi <= s->am_alt_lo + 50) s->am_alt_hi = (int16_t)(s->am_alt_lo + 50);
    s->enc1_rev &= 1; s->enc2_rev &= 1; s->vbat_low &= 1; s->ant_hiz &= 1; s->preamp &= 1;
    CLAMP(s->att_db, 0, 30);
    CLAMP(s->rf_gain, 0, 59);
    s->lna_gr &= 1; s->mix_gr &= 1; s->usb_audio &= 1;
    CLAMP(s->fcorr_hz, -20000, 20000);
    if (s->agc_mode >= AGC_COUNT) s->agc_mode = AGC_MEDIUM;
    CLAMP(s->agc_lim, 10, 100); CLAMP(s->agc_gain, 0, 100);
    s->nb_on &= 1; CLAMP(s->nb_thresh, 1, 50); CLAMP(s->nb_config, 0, 5);
    s->nr_on &= 1; CLAMP(s->nr_thresh, 1, 10);
    s->sql_on &= 1; CLAMP(s->sql_thresh, 0, 100); s->asql_on &= 1;
    CLAMP(s->eq_type, 0, 8);
    s->wfm_stereo &= 1; s->notch_on &= 1; CLAMP(s->notch_hz, 100, 4000);
    CLAMP(s->bright_min, 1, 100); CLAMP(s->bright_max, 1, 100);
    if (s->bright_min > s->bright_max) s->bright_min = s->bright_max;
    CLAMP(s->reduce_time, 0, 240); CLAMP(s->sleep_time, 0, 240); s->lcd_sleep &= 1;
    CLAMP(s->fft_ave, 0, 10); CLAMP(s->fft_scale, 20, 120); CLAMP(s->fft_color, 0, 11);
    CLAMP(s->fft_fill, 0, 5); CLAMP(s->fft_line, 0, 7); s->fft_peak &= 1; s->fft_grid &= 1; s->meter_dbm &= 1; CLAMP(s->power_mode, 0, 2); s->batt_warn &= 1; s->scan_src &= 1; CLAMP(s->scan_thr, -120, -20); CLAMP(s->scan_hold, 1, 30); CLAMP(s->anf_mode, 0, 2); CLAMP(s->nr_mix, 0, 10); CLAMP(s->noise_preset, 0, 4); s->if_shift_on &= 1; CLAMP(s->if_shift_khz, 1, 40); CLAMP(s->sfi, 60, 300); s->freq_prop &= 1; CLAMP(s->enc_filter, 0, 2); CLAMP(s->lrpt_chan, 0, 6); s->lrpt_qpsk &= 1; s->setup_done &= 1; s->easy_mode &= 1; CLAMP(s->touch_filter, 0, 3); CLAMP(s->power_hold, 0, 1); CLAMP(s->emi_mode, 0, 2); CLAMP(s->fft_max, -60, 0); CLAMP(s->fft_min, -120, -30); if (s->fft_min > s->fft_max - 10) s->fft_min = (int8_t)(s->fft_max - 10); CLAMP(s->cpu_step, 0, 1);   /* 1/4 (step 2) froze the radio on the bench: clamped, so a saved 2 cannot boot-loop */ s->ovl_manual &= 1; CLAMP(s->man_gain, -60, 60);
    CLAMP(s->pan_percent, 10, 90); CLAMP(s->wtf_delay, 0, 10); CLAMP(s->wtf_gain, 0, 100);
    if (s->zoom != 1 && s->zoom != 2 && s->zoom != 4) s->zoom = 1;
    if (s->decoder >= DEC_COUNT) s->decoder = DEC_OFF;
    CLAMP(s->min_snr, -30, 30);
    CLAMP(s->rtty_baud_i, 0, 2); CLAMP(s->rtty_shift_i, 0, 4); s->rtty_rev &= 1;
    s->mycall[sizeof s->mycall - 1] = 0;
    s->qth[sizeof s->qth - 1] = 0;
    CLAMP(s->tz_h, -12, 14);
    s->rds_rbds &= 1;
    CLAMP(s->nr_model, 0, 7);                          /* 0..6 spectral models, 7 NEURAL (AP_NRM_*) */
    CLAMP(s->theme, 0, 5);
    for (unsigned i = 0; i < SET_NMEM; ++i) {
        mem_cell_t *c = &s->mem[i];
        c->used &= 1;
        if (!c->used) { memset(c, 0, sizeof *c); continue; }
        if (c->mode >= DM_COUNT) c->mode = DM_AM;
        CLAMP(c->freq_hz, 50000u, 2000000000u);
    }
}

static bool blank(const uint8_t *p, uint32_t n)
{
    bool z = true, f = true;
    for (uint32_t i = 0; i < n; ++i) { z &= p[i] == 0x00; f &= p[i] == 0xff; }
    return z || f;
}

set_load_t settings_load(settings_t *s, set_read_fn rd)
{
    settings_defaults(s);
    hdr_t h;
    if (!rd(SET_FRAM_ADDR, &h, sizeof h)) return SET_IO_ERROR;
    if (h.magic != SET_MAGIC) {
        uint8_t area[64];
        for (uint32_t a = 0; a < SET_FRAM_SIZE; a += sizeof area) {
            if (!rd((uint16_t)(SET_FRAM_ADDR + a), area, sizeof area)) return SET_IO_ERROR;
            if (!blank(area, sizeof area)) return SET_FOREIGN;
        }
        return SET_BLANK;
    }
    if (h.len == 0 || h.len > sizeof(settings_t)) return SET_BAD_CRC;
    static settings_t tmp;
    settings_defaults(&tmp);                         /* fields added in later versions keep defaults */
    if (!rd(SET_FRAM_ADDR + sizeof h, &tmp, h.len)) return SET_IO_ERROR;
    if (settings_crc32(&tmp, h.len) != h.crc) return SET_BAD_CRC;
    if (h.version != SET_VERSION) {                  /* only version 1 exists: keep defaults */
        return SET_BAD_CRC;
    }
    /* a record from before the AM presets: its length (or its trailing padding) does
     * not hold them, so put the defaults back; an AM filter still at the old default
     * width (0..4500) becomes the broadcast preset's 0..6000 */
    if (h.len < offsetof(settings_t, am_alt_hi) + sizeof tmp.am_alt_hi) {
        tmp.am_bc = 1; tmp.am_alt_lo = AM_HAM_LO; tmp.am_alt_hi = AM_HAM_HI;
        if (tmp.bw_lo[DM_AM] == 0 && tmp.bw_hi[DM_AM] == 4500) tmp.bw_hi[DM_AM] = AM_BC_HI;
    }
    /* a record from before the time-zone field: keep the default (UTC), whatever the
     * trailing padding of the old record held */
    if (h.len < offsetof(settings_t, tz_h) + sizeof tmp.tz_h) tmp.tz_h = 0;
    if (h.len < offsetof(settings_t, nr_model) + sizeof tmp.nr_model) tmp.nr_model = 0;
    if (h.len < offsetof(settings_t, theme) + sizeof tmp.theme) tmp.theme = 0;
    if (h.len < offsetof(settings_t, fft_grid) + sizeof tmp.fft_grid) {      /* record from before the trace options */
        tmp.fft_fill = 0; tmp.fft_line = 0; tmp.fft_peak = 0; tmp.fft_grid = 1;
    }
    if (h.len < offsetof(settings_t, meter_dbm) + sizeof tmp.meter_dbm) tmp.meter_dbm = 0;
    if (h.len < offsetof(settings_t, power_mode) + sizeof tmp.power_mode) tmp.power_mode = 0;
    if (h.len < offsetof(settings_t, ovl_manual) + sizeof tmp.ovl_manual) { tmp.ovl_manual = 0; tmp.man_gain = 0; }
    if (h.len < offsetof(settings_t, noise_preset) + sizeof tmp.noise_preset) { tmp.anf_mode = 0; tmp.nr_mix = 0; tmp.noise_preset = 0; }
    if (h.len < offsetof(settings_t, batt_warn) + sizeof tmp.batt_warn) { tmp.batt_warn = 1; tmp.scan_src = 0; tmp.scan_thr = -90; tmp.scan_hold = 3; }
    if (h.len < offsetof(settings_t, setup_done) + sizeof tmp.setup_done) tmp.setup_done = 1;   /* already in use: no wizard */
    if (h.len < offsetof(settings_t, fft_min) + sizeof tmp.fft_min) { tmp.fft_max = -20; tmp.fft_min = (int8_t)(-20 - (tmp.fft_scale < 20 || tmp.fft_scale > 120 ? 60 : tmp.fft_scale)); }   /* keep the old span */
    *s = tmp;
    settings_sanitize(s);
    return SET_LOADED;
}

bool settings_save(const settings_t *s, set_write_fn wr, set_read_fn rd)
{
    hdr_t h = { SET_MAGIC, SET_VERSION, sizeof *s, settings_crc32(s, sizeof *s) };
    /* payload first, header last: a power cut mid-write leaves a bad CRC, not a
     * header that claims new data */
    if (!wr(SET_FRAM_ADDR + sizeof h, s, sizeof *s)) return false;
    if (!wr(SET_FRAM_ADDR, &h, sizeof h)) return false;
    hdr_t back;
    return rd(SET_FRAM_ADDR, &back, sizeof back) && back.crc == h.crc && back.magic == SET_MAGIC;
}

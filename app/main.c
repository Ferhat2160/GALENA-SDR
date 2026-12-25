/* main.c — Malahit open firmware.
 *
 * Structure:
 *   - SAI DMA IRQ (app_sai_block): IQ -> rx_chain -> audio out; decoder audio ring;
 *     spectrum snapshot; IQ statistics.
 *   - main loop: UI (ui/ui.c) edits the settings record; apply_settings() compares
 *     it with what the hardware was last set to and reprograms only what changed;
 *     settings are saved to FRAM a few seconds after the last change and on
 *     power-off (stock saves on power-off; the orange/green dot shows the state).
 *   - USB: log + console (ttyACM if00) and TS-480 CAT (if02).
 *   - Clock: RTC (LSE + backup battery) at boot, FT8 DT sync, `make settime`.
 * Hold the volume-encoder button at power-on for USB DFU (as stock).
 */
#include "hal.h"
#include "rtt.h"
#include "msi001.h"
#include "codec_nau88c22.h"
#include "frontend.h"
#include "rx_chain.h"
#include "audio_out.h"
#include "ftx_rx.h"
#include "cw_rx.h"
#include "rtty_rx.h"
#include "rtty_scope.h"
#include "rtty_view.h"
#include "navtex_rx.h"
#include "wefax_rx.h"
#include "wspr_rx.h"
#include "geo.h"
#include "band_plan.h"
#include "battery.h"
#include "charger.h"
#include "sonde_iq.h"
#include "rs41_rx.h"
#include "pocsag_rx.h"
#include "sstv_rx.h"
#include "aprs_rx.h"
#include "ais_rx.h"
#include "wide_iq.h"
#include "mesh_rx.h"
#include "lrpt_rx.h"
#include "lrpt_demo.h"
#include "version.h"
#include "horus_rx.h"
#include "audio_proc.h"
#if COOEE_CNR
#include "ap_cnr.h"
#endif
#include "noise_blanker.h"
#include "rds.h"
#include "ft8_timesync.h"
#include "utc_clock.h"
#include "ili9488.h"
#include "ft6x36.h"
#include "gfx.h"
#include "spectrum.h"
#include "spec_fft.h"
#include "console.h"
#include "settings.h"
#include "scan.h"
#include "listenlog.h"
#include "sat.h"
#include "ui.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <malloc.h>

#define SPLASH_MS 2000u                   /* "Galena SDR" splash at boot and on wake */

#ifndef FW_GIT_REV
#define FW_GIT_REV "unknown"
#endif

#define WFM_SHIFT_HZ 0u               /* WFM needs the whole 160 kHz: station at the centre */
#define SAVE_DELAY_MS 4000u

__attribute__((section(".axisram"))) static rx_t s_rx;
__attribute__((section(".axisram"))) static aout_t s_aout;
static nb_t   s_nb;
__attribute__((section(".axisram"))) static audio_proc_t s_ap;
static ap_config_t s_ap_cfg;                  /* main loop -> ISR */
static volatile bool s_ap_pending;
static volatile float s_level_dbfs = -120.0f; /* passband level for the squelch (main loop, 4 Hz) */
__attribute__((section(".axisram"))) static cw_rx_t   s_cw;
__attribute__((section(".axisram"))) static rtty_rx_t s_rtty;
static rtty_scope_t *s_rscope;                 /* audio spectrum around the RTTY tones (tuning view): heap, only while RTTY is selected */
__attribute__((section(".axisram"))) static navtex_rx_t s_navtex;
static volatile bool s_running;

/* decoder audio ring (16 kHz float) with time stamp of the newest sample */
#define DRING 32768u
__attribute__((section(".d2_ram"))) static float s_dring[DRING];   /* 128 KB, D2-SRAM (non-cacheable, sequential use) */
static volatile uint32_t s_dw;
static volatile int64_t  s_dw_utc;
static volatile uint32_t s_dw_seq;

/* panorama snapshot: ISR copies SPEC_FFT_N IQ frames when the main loop asks */
__attribute__((section(".axisram"))) static int16_t s_snap[SPEC_FFT_N * 2];
static volatile bool s_snap_req, s_snap_ready;
__attribute__((section(".axisram"))) static spec_t s_spec;

/* stats */
static volatile uint32_t s_isr_cycles, s_isr_blocks;
static volatile float    s_iq_peak;
typedef struct { int32_t mn[2], mx[2]; int64_t sum[2]; uint64_t sq[2]; uint32_t n, full; } iqstat_t;
static iqstat_t s_iqs = { { 32767, 32767 }, { -32768, -32768 }, { 0, 0 }, { 0, 0 }, 0, 0 };
static volatile int32_t s_out_peak;
static volatile bool    s_tone;
static int16_t  s_tone_tab[160];
static uint32_t s_tone_ph;
static volatile bool s_iq_log = true;

/* settings: what the UI edits, what the hardware has, what FRAM has */
static settings_t s_set;
/* DTCM is full: these two copies live in AXI-SRAM (not zeroed at start, see the memset in main) */
__attribute__((section(".axisram"))) static settings_t s_hw, s_saved;
static bool s_hw_valid, s_save_ok;
static uint32_t s_cpu_apply_at;               /* boot: when to apply the saved CPU speed (0 = nothing pending) */
static uint8_t  s_slow_blocks;                /* consecutive audio blocks that used > 85 % of their time */
static uint32_t s_changed_at;
static ui_status_t s_st;
static uint32_t s_real_lo;
/* overload protection (ours, not stock): IF gain backs off while the codec clips */
static int s_backoff_db;
static volatile uint32_t s_clip_count;
static volatile float s_pk250;
static int eff_gain(void) { int g = (int)s_set.rf_gain - s_backoff_db; return g < 0 ? 0 : g; }
static char s_boot_fram[120], s_boot_clock[80];
/* RDS clock time (group 4A): the broadcaster's UTC at the start of a minute, and when we saw it */
static int64_t  s_ct_utc_ms;
static uint32_t s_ct_t0_ms, s_ct_seen_seq;
static bool     s_ct_have;
static scan_t     s_scan;
/* ---- satellites: FRAM 0x4400 (after the settings), TLEs from the PC (tools/sat_load.py), tracking ---- */
#define SAT_FRAM_ADDR 0x4400u
#define SAT_MAGIC     0x31544153u                    /* "SAT1" */
static sat_t      s_sat[SAT_N];
static ui_sat_t   s_sat_ui[UI_NSAT];
static int        s_sat_track = -1;                  /* slot being tracked (Doppler), -1 = none */
static uint32_t   s_sat_hz;                          /* the frequency tracking last set (a different dial = the user took over) */
static llog_t     s_log;                      /* listening log (RAM) */
static uint8_t    s_pm_eff;                   /* POWER mode in force: the setting, or more when the battery is low */
static volatile bool s_asleep;             /* deep sleep: the I/Q block handler returns at once, the codec and amp are off */
static bool     s_screen_dim;               /* backlight is dimmed or off: the panorama is not needed (POWER modes) */
#define RDS_CT_LATENCY_MS 250            /* poll interval of the status loop (<= 250 ms) + the group's own 88 ms + audio path */
static bool s_clock_set;               /* UTC came from the RTC, the CLOCK menu or `make settime` */
static uint32_t s_rtc_synced_at;       /* board_millis() of the last FT8 write-back check, 0 = never */

void app_tick_1khz(void) { utc_tick_1khz(); }

/* SONDE decoder: its own 32 kHz complex tap of the 160 kHz I/Q (RS41 is 4800 Bd GFSK,
 * too wide for the 16 kHz audio the other decoders use) */
static sonde_iq_t s_siq;
static pocsag_rx_t *s_pocsag;
static sstv_rx_t *s_sstv;
static wefax_rx_t *s_wefax;                  /* WEFAX (heap while selected; draws into s_sstv_img) */
static aprs_rx_t *s_aprs;
static uint16_t *s_sstv_img;                 /* UI_SSTV_W x UI_SSTV_H RGB565, heap */
static int s_sstv_w = UI_SSTV_W, s_sstv_h = UI_SSTV_H;
static sonde_iq_sample_t *s_siq_ring;
static sonde_iq_t s_siq2;                    /* AIS channel B (s_siq = channel A) */
static sonde_iq_sample_t *s_siq2_ring;
static ais_rx_t *s_ais[2];
static wide_iq_t s_wiq;                      /* MESH: full-rate 160 kHz I/Q tap */
static wide_iq_sample_t *s_wiq_ring;
static mesh_rx_t *s_mesh;
static lrpt_demo_t *s_demo;                  /* `lrpt sim`: a synthetic Meteor signal replaces the radio's I/Q */
static uint32_t s_demo_t, s_demo_due, s_demo_say;
static lrpt_rx_t *s_lrpt;                    /* LRPT (heap while selected): shares the wide_iq ring, draws into s_sstv_img */
#define WIQ_RING WIDE_IQ_RING_DEFAULT
#define AIS_SPLIT_HZ 25000                   /* dial 162.000: A 161.975, B 162.025 */
#define AIS_NAMES 48
typedef struct { uint32_t mmsi; char name[35]; } ais_name_t;   /* as ais_msg_t.name */
static ais_name_t *s_ais_names;               /* heap, with the decoder */
static unsigned s_ais_next;

static rs41_rx_t *s_rs41;
#define SIQ_RING 8192u
static horus_rx_t *s_horus;          /* HORUS decoder (USB audio, heap while selected) */

void app_sai_block(const int16_t *iq, int16_t *out, uint32_t frames)
{
    if (s_asleep) { memset(out, 0, (size_t)frames * 2u * sizeof out[0]); return; }   /* sleeping: no DSP at all */
    uint32_t c0 = DWT->CYCCNT;
    float audio[SAI_FRAMES / RX_DECIM + 4], right[SAI_FRAMES / RX_DECIM + 4];
    if (s_ap_pending) { audio_proc_config(&s_ap, &s_ap_cfg); s_ap_pending = false; }
    nb_process_iq16(&s_nb, (int16_t *)iq, frames);   /* in place on our own DMA buffer (half not in use by DMA) */
    /* WFM stereo: L in audio[], R in right[] (both = mono until the pilot locks) */
    const bool stereo = s_rx.m.mode == RX_MODE_WFM && s_rx.stereo_on;
    size_t n = rx_process_stereo(&s_rx, iq, frames, audio, stereo ? right : NULL, sizeof audio / sizeof audio[0]);
    float mono[SAI_FRAMES / RX_DECIM + 4];
    if (stereo) for (size_t i = 0; i < n; ++i) mono[i] = 0.5f * (audio[i] + right[i]);
    float *dec_in = stereo ? mono : audio;            /* decoders and USB audio get mono */
    sonde_iq_process(&s_siq, iq, frames);            /* return at once unless a 32 kHz I/Q decoder is on */
    sonde_iq_process(&s_siq2, iq, frames);
    wide_iq_process(&s_wiq, iq, frames);

    int16_t pk = 0;
    for (uint32_t i = 0; i < frames * 2; i += 16) { int16_t v = iq[i] < 0 ? -iq[i] : iq[i]; if (v > pk) pk = v; }
    if (pk / 32768.0f > s_iq_peak) s_iq_peak = pk / 32768.0f;
    if (pk / 32768.0f > s_pk250) s_pk250 = pk / 32768.0f;
    for (uint32_t i = 0; i < frames; ++i) {
        const int32_t v[2] = { iq[2 * i + 1], iq[2 * i] };     /* I (R), Q (L) */
        for (int c = 0; c < 2; ++c) {
            if (v[c] < s_iqs.mn[c]) s_iqs.mn[c] = v[c];
            if (v[c] > s_iqs.mx[c]) s_iqs.mx[c] = v[c];
            s_iqs.sum[c] += v[c];
            s_iqs.sq[c]  += (uint64_t)(v[c] * v[c]);
            if (v[c] >= 32767 || v[c] <= -32767) { s_iqs.full++; s_clip_count++; }
        }
    }
    s_iqs.n += frames;

    uint32_t w = s_dw;
    for (size_t i = 0; i < n; ++i) s_dring[(w + i) % DRING] = dec_in[i];
    s_dw_seq++;
    s_dw = w + (uint32_t)n;
    s_dw_utc = utc_now_ms();
    s_dw_seq++;

    if (s_snap_req && !s_snap_ready) {
        memcpy(s_snap, iq, sizeof s_snap);
        s_snap_req = false; s_snap_ready = true;
    }

    if (stereo) {
        audio_proc_run_stereo(&s_ap, audio, right, n, s_level_dbfs);
        for (size_t i = 0; i < n; ++i) mono[i] = 0.5f * (audio[i] + right[i]);
        usb_audio_push(iq, frames, mono, (uint32_t)n);
        aout_push_stereo(&s_aout, audio, right, n);
    } else {
        audio_proc_run(&s_ap, audio, n, s_level_dbfs);   /* NR, AGC, EQ, squelch */
        usb_audio_push(iq, frames, audio, (uint32_t)n);
        aout_push(&s_aout, audio, n);
    }
    aout_render(&s_aout, out, frames);
    if (s_tone)
        for (uint32_t i = 0; i < frames; ++i) {
            out[2 * i] = out[2 * i + 1] = s_tone_tab[s_tone_ph];
            if (++s_tone_ph == 160) s_tone_ph = 0;
        }
    int32_t op = s_out_peak;
    for (uint32_t i = 0; i < frames * 2; i += 4) { int32_t v = out[i] < 0 ? -out[i] : out[i]; if (v > op) op = v; }
    s_out_peak = op;

    const uint32_t used = DWT->CYCCNT - c0;
    s_isr_cycles += used;
    s_isr_blocks++;
    /* CPU speed too low for the DSP: the main loop would starve (frozen screen), so step back up from here */
    if (s_set.cpu_step && used > (uint32_t)((uint64_t)clock_cpu_hz() * frames / HAL_SAI_FS_HZ / 100u * 85u)) {
        if (++s_slow_blocks >= 4) { s_slow_blocks = 0; s_set.cpu_step--; clock_set_speed(s_set.cpu_step); }
    } else s_slow_blocks = 0;
}

/* ------------------------------------------------------------------ radio */
static rx_mode_t rx_mode_for(int dm)
{
    switch (dm) {
    case DM_LSB: return RX_MODE_LSB;
    case DM_USB: return RX_MODE_USB;
    case DM_CW:  return RX_MODE_CW;
    case DM_NFM: return RX_MODE_NFM;
    case DM_WFM: return RX_MODE_WFM;
    case DM_SAM: return RX_MODE_SAM;
    default:     return RX_MODE_AM;
    }
}

static void set_demod(int dm, int lo, int hi)
{
    static rx_modecfg_t staging;            /* filter design outside the ISR */
    rx_design_mode(&staging, rx_mode_for(dm), (float)lo, (float)hi);
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    rx_apply_mode(&s_rx, &staging);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
}

static void rx_locked(void (*f)(rx_t *, int), int v) { NVIC_DisableIRQ(DMA2_Stream5_IRQn); f(&s_rx, v); NVIC_EnableIRQ(DMA2_Stream5_IRQn); }

/* AUDIO menu -> audio_proc + noise blanker. Value ranges are ours (stock ranges unrecovered). */
/* Stock's S-meter correction for "LNA/MIX1 GR" depends on the band (0x08008668..0x0800871e):
 * -24 dB below 250 MHz, -7 dB 250 MHz-1 GHz, -4.5 dB 1-2 GHz. "MIX/MIX2 GR" is -19 dB at
 * every frequency (0x080086f4). The preamp +15 dB is ours (unverified). */
static float lna_gr_db(uint32_t hz) { return hz < 250000000u ? 24.0f : hz < 1000000000u ? 7.0f : 4.5f; }

/* front-end gain in use, dB, for the S-meter and the squelch threshold */
static float front_gain_db(void)
{
    return (float)eff_gain() - (s_set.lna_gr ? lna_gr_db(s_set.freq_hz) : 0.0f) - (s_set.mix_gr ? 19.0f : 0.0f)
           + (s_set.preamp ? 15.0f : 0.0f);
}

/* Neural NR memory (ap_hn_t, 47 KB): heap, only while NR Model NEURAL is on. Kept in AXI SRAM it left FT8 and
 * LRPT no room to start. Attached and detached with the audio interrupt masked: that interrupt is the only
 * user. */
static ap_hn_t *s_hn;

static void hn_release(void)
{
    if (!s_hn) return;
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    audio_proc_attach_hn(&s_ap, NULL);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    free(s_hn); s_hn = NULL;
}

static bool hn_acquire(void)
{
    if (s_hn) return true;
    ap_hn_t *h = malloc(sizeof *h);
    if (!h || ap_hn_init(h) != 0) { free(h); return false; }
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    audio_proc_attach_hn(&s_ap, h);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    s_hn = h;
    return true;
}

/* NEURAL cannot get its memory (a big decoder holds the heap): NR off, and say so. */
static void hn_give_up(const char *why)
{
    hn_release();
    if (s_set.nr_model != AP_NRM_NEURAL) return;
    s_set.nr_on = 0;
    ui_decode_line("NR NEURAL: no room next to this decoder (NR off)");
    rtt_printf("NR NEURAL: %s; NR off\n", why);
}

static void apply_audio(void)
{
    ap_config_t c;
    ap_config_default(&c);
#if !COOEE_HN
    if (s_set.nr_model == AP_NRM_NEURAL) s_set.nr_model = AP_NRM_CLASSIC;           /* this build has no neural NR */
#endif
    if (s_set.nr_on && s_set.nr_model == AP_NRM_NEURAL) { if (!hn_acquire()) hn_give_up("no heap for its 47 KB"); }
    else hn_release();
    c.nr_on = s_set.nr_on; c.nr_thresh = s_set.nr_thresh; c.nr_model = s_set.nr_model;
    c.nr_mix = s_set.nr_mix;
    c.anf_mode = (s_set.mode == DM_WFM || s_set.mode == DM_CW) ? 0 : s_set.anf_mode;   /* it would eat the CW tone / the music */
    c.bw_hz = (float)(s_set.bw_hi[s_set.mode] - (s_set.mode == DM_USB || s_set.mode == DM_LSB || s_set.mode == DM_CW ? s_set.bw_lo[s_set.mode] : 0));
    c.agc_mode = (ap_agc_mode_t)s_set.agc_mode;
    c.agc_lim_db = 20.0f * log10f(s_set.agc_lim / 100.0f);
    c.agc_gain_db = s_set.agc_gain;
    c.manual_gain_db = (float)s_set.man_gain;
    c.eq = s_set.mode == DM_WFM ? (ap_eq_preset_t)s_set.eq_type : AP_EQ_OFF;
    c.sql_on = s_set.sql_on;
    /* SQL threshold 0..100 on the S-meter scale (-127..-33 dBm) -> passband dBFS */
    float thr_dbm = -127.0f + s_set.sql_thresh * 0.94f;
    float g = front_gain_db();
    c.sql_thresh_db = thr_dbm + g + 45.0f;
    c.sql_hyst_db = 3.0f;
    c.asq_on = s_set.asql_on;
    c.asq_kind = s_set.mode == DM_NFM ? AP_ASQ_FM_NOISE : AP_ASQ_SNR;
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);               /* the SAI block reads s_ap_cfg */
    s_ap_cfg = c;
    s_ap_pending = true;
    nb_set(&s_nb, s_set.nb_on, (float)s_set.nb_thresh, s_set.nb_config + 1);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
}

/* MESH: LO on the channel centre (LoRa is wider than the I/Q; keep it symmetric) */
/* the dial sits if_shift_khz above the tuner LO (away from the DC spike); IF offset OFF puts it on the LO */
static uint32_t if_shift(void)
{
    if (s_set.mode == DM_WFM || s_set.decoder == DEC_MESH || s_set.decoder == DEC_LRPT || !s_set.if_shift_on) return WFM_SHIFT_HZ;
    return (uint32_t)s_set.if_shift_khz * 1000u;
}

/* where the taps' channels sit in the I/Q (dial, or AIS A/B either side of it) */
static void siq_set_shifts(void)
{
    float base = (float)((int64_t)s_set.freq_hz - (int64_t)s_real_lo);
    float split = s_set.decoder == DEC_AIS ? (float)AIS_SPLIT_HZ : 0.0f;
    sonde_iq_set_shift(&s_siq, base - split);
    sonde_iq_set_shift(&s_siq2, base + split);
    sonde_iq_set_iq(&s_siq, s_rx.iq_swap, s_rx.q_invert);
    sonde_iq_set_iq(&s_siq2, s_rx.iq_swap, s_rx.q_invert);
    wide_iq_set_shift(&s_wiq, base);                   /* channel centre to 0 Hz */
    wide_iq_set_iq(&s_wiq, s_rx.iq_swap, s_rx.q_invert);
}

static void spec_marks(void);
static void retune(void)
{
    uint32_t dial = s_set.freq_hz;
    uint32_t lo = dial - if_shift();
    /* F correct: Hz of error at 100 MHz, scaled with frequency (a reference-oscillator error) */
    int64_t corr = (int64_t)lo * s_set.fcorr_hz / 100000000LL;
    msi001_gain_t g = { .if_gain_db = (uint8_t)eff_gain(), .lna_reduce = s_set.lna_gr, .mixer_reduce = s_set.mix_gr };
    uint32_t real = msi001_tune((uint32_t)((int64_t)lo + corr), &g);
    real = (uint32_t)((int64_t)real - corr);
    fe_set_frequency(dial);
    rx_set_shift(&s_rx, (float)((int64_t)dial - real));
    s_real_lo = real;
    siq_set_shifts();
    if (s_rs41) rs41_rx_reset(s_rs41);
    if (s_pocsag) pocsag_rx_reset(s_pocsag);
    for (int i = 0; i < 2; ++i) if (s_ais[i]) ais_rx_reset(s_ais[i]);
    if (s_mesh) lora_rx_reset(mesh_rx_phy(s_mesh));
    if (s_sstv) sstv_rx_reset(s_sstv);
    if (s_aprs) aprs_rx_reset(s_aprs);
    if (s_horus) horus_rx_reset(s_horus);
    s_st.centre_hz = dial; s_st.hz_per_col = spec_fft_hz_per_col(s_set.zoom);
    spec_marks();
}

/* tuned-frequency marker and passband shading of the RF panorama (RTTY shows the audio scope instead: none) */
static void spec_marks(void)
{
    float hpc = spec_fft_hz_per_col(s_set.zoom);
    s_spec.marker_x = 240;                            /* the spectrum is centred on the dial (spec_fft) */
    /* passband shading */
    int lo_e = s_set.bw_lo[s_set.mode], hi_e = s_set.bw_hi[s_set.mode];
    float a, b;
    switch (s_set.mode) {
    case DM_LSB: a = -hi_e; b = -lo_e; break;
    case DM_USB: case DM_CW: a = lo_e; b = hi_e; break;
    default: a = -hi_e; b = hi_e; break;
    }
    s_spec.band_x0 = s_spec.marker_x < 0 ? -1 : s_spec.marker_x + (int)lroundf(a / hpc);
    s_spec.band_x1 = s_spec.marker_x < 0 ? -1 : s_spec.marker_x + (int)lroundf(b / hpc);
    if (s_set.decoder == DEC_RTTY) s_spec.marker_x = s_spec.band_x0 = s_spec.band_x1 = -1;
}

static void on_text(const char *t, void *u) { (void)u; ui_decode_text(t); rtt_printf("%s", t); }

static void on_wspr(const wspr_decode_t *d, void *u)
{
    (void)u;
    int64_t t = d->slot_start_ms / 1000;
    char line[80];
    snprintf(line, sizeof line, "%02d%02d %+3d %+4.1f %4.0f %+d %s", (int)((t / 3600) % 24), (int)((t / 60) % 60),
             (int)lroundf(d->snr_db), d->dt_s, d->freq_hz, (int)lroundf(d->drift_hz), d->text);
    rtt_printf("wspr: %s\n", line);
    ui_decode_line(line);
}

/* "from home" part of a balloon line: distance, bearing, elevation (needs `qth`) */
static void look_text(char *o, size_t n, double lat, double lon, double alt_m)
{
    double hl, ho;
    if (!s_set.qth[0] || !geo_locator_to_latlon(s_set.qth, &hl, &ho)) { snprintf(o, n, "set qth for range/bearing"); return; }
    geo_look_t g = geo_look(hl, ho, 0.0, lat, lon, alt_m);
    snprintf(o, n, "%.1f km  brg %03.0f  el %.1f", g.dist_km, g.bearing_deg, g.elev_deg);
}

static void on_rs41(const rs41_frame_t *f, void *u)
{
    (void)u;
    char l1[64], l2[64], l3[64], lk[40];
    snprintf(l1, sizeof l1, "RS41 %s #%lu%s", f->serial[0] ? f->serial : "?", (unsigned long)f->frame,
             f->burstkill == 1 ? " BK" : "");
    if (f->have_pos) {
        snprintf(l2, sizeof l2, "%.5f %.5f %.0fm %+.1fm/s", f->lat, f->lon, f->alt_m, f->climb);
        look_text(lk, sizeof lk, f->lat, f->lon, f->alt_m);
        snprintf(l3, sizeof l3, "%s  %+.1fk", lk, f->freq_offset_hz / 1000.0f);
    } else {
        snprintf(l2, sizeof l2, "no GPS position yet");
        snprintf(l3, sizeof l3, "SNR %.0f dB  off %+.1f kHz", f->snr_db, f->freq_offset_hz / 1000.0f);
    }
    ui_clear_decodes();
    ui_decode_line(l1); ui_decode_line(l2); ui_decode_line(l3);
    if (f->have_pos) ui_world_add(UI_WK_SONDE, f->serial[0] ? f->serial : "RS41", f->lat, f->lon);
    rtt_printf("RS41 %s #%lu %.5f %.5f %.0fm %.1fm/s %.0fdeg %+.1fm/s sv%d rs%d/%d snr%.1fdB off%+.0fHz fq%lu batt%.1fV%s\n",
               f->serial, (unsigned long)f->frame, f->have_pos ? f->lat : 0.0, f->have_pos ? f->lon : 0.0,
               f->have_pos ? f->alt_m : 0.0, f->vel_h, f->heading, f->climb, f->sats, f->rs_errors[0], f->rs_errors[1],
               f->snr_db, f->freq_offset_hz, (unsigned long)f->tx_freq_khz, f->batt_v, f->burstkill == 1 ? " burstkill" : "");
}

static void on_horus(const horus_rx_packet_t *p, void *u)
{
    (void)u;
    char l1[64], l2[64], l3[64], lk[40], id[28];
    if (p->callsign[0]) snprintf(id, sizeof id, "%s", p->callsign);
    else snprintf(id, sizeof id, "ID %u", (unsigned)p->payload_id);
    const char *fmt = p->fmt == HORUS_FMT_V1 ? "v1" : p->fmt == HORUS_FMT_V2 ? "v2" : "RTTY";
    if (p->hour >= 0) snprintf(l1, sizeof l1, "%s %s #%lu %02d:%02d:%02d", fmt, id, (unsigned long)p->seq, p->hour, p->min, p->sec);
    else snprintf(l1, sizeof l1, "%s %s #%lu", fmt, id, (unsigned long)p->seq);
    bool pos = !isnan(p->lat) && !isnan(p->lon);
    if (pos) snprintf(l2, sizeof l2, "%.5f %.5f %.0fm", p->lat, p->lon, isnan(p->alt_m) ? 0.0 : (double)p->alt_m);
    else snprintf(l2, sizeof l2, "no position");
    if (pos) look_text(lk, sizeof lk, p->lat, p->lon, isnan(p->alt_m) ? 0.0 : (double)p->alt_m);
    else lk[0] = 0;
    snprintf(l3, sizeof l3, "%s%sSNR %.0f %+.0fHz", lk, lk[0] ? "  " : "", (double)p->snr_db, (double)p->foff_hz);
    ui_clear_decodes();
    ui_decode_line(l1); ui_decode_line(l2); ui_decode_line(l3);
    if (pos) ui_world_add(UI_WK_HORUS, id, p->lat, p->lon);
    rtt_printf("HORUS %s %s seq %lu %02d:%02d:%02d %.5f %.5f %.0fm %.0fkm/h sv%d %.1fC %.2fV snr%.1fdB tones %.0f..%.0fHz off%+.0fHz fec%d%s\n",
               fmt, id, (unsigned long)p->seq, p->hour, p->min, p->sec, pos ? p->lat : 0.0, pos ? p->lon : 0.0,
               isnan(p->alt_m) ? 0.0 : (double)p->alt_m, isnan(p->speed_kmh) ? 0.0 : (double)p->speed_kmh, p->sats,
               isnan(p->temp_c) ? 0.0 : (double)p->temp_c, isnan(p->batt_v) ? 0.0 : (double)p->batt_v, (double)p->snr_db,
               (double)p->tone_hz[0], (double)p->tone_hz[p->n_tones > 0 ? p->n_tones - 1 : 0], (double)p->foff_hz,
               p->fec_corrected, p->crc_ok ? "" : " CRC BAD");
    if (p->fmt == HORUS_FMT_RTTY) rtt_printf("  $$%s\n", p->text);
}

static void horus_stop(void) { horus_rx_destroy(s_horus); s_horus = NULL; }

static bool horus_start(void)
{
    horus_stop();
    horus_rx_cfg_t c; horus_rx_default_cfg(&c);
    c.sample_rate = RX_FS_OUT;
    s_horus = horus_rx_create(&c, on_horus, NULL);
    if (s_horus) rtt_printf("horus: %lu bytes of heap; USB, dial ~1.5 kHz below the payload frequency\n",
                            (unsigned long)horus_rx_mem_bytes(&c));
    return s_horus != NULL;
}

/* 32 kHz I/Q taps (dsp/sonde_iq.c) for the decoders that demodulate themselves:
 * SONDE (RS41), POCSAG, AIS (two channels). */
static void siq_stop(void)
{
    if (!s_siq_ring && !s_siq2_ring) return;
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);              /* not inside sonde_iq_process */
    sonde_iq_enable(&s_siq, 0);
    sonde_iq_attach(&s_siq, NULL, 0);
    sonde_iq_enable(&s_siq2, 0);
    sonde_iq_attach(&s_siq2, NULL, 0);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    free(s_siq_ring); s_siq_ring = NULL;
    free(s_siq2_ring); s_siq2_ring = NULL;
}

static bool siq_start(bool two)
{
    siq_stop();
    s_siq_ring = malloc(SIQ_RING * sizeof *s_siq_ring);
    if (two) s_siq2_ring = malloc(SIQ_RING * sizeof *s_siq2_ring);
    if (!s_siq_ring || (two && !s_siq2_ring)) { siq_stop(); return false; }
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    sonde_iq_attach(&s_siq, s_siq_ring, SIQ_RING);
    sonde_iq_flush(&s_siq);
    sonde_iq_enable(&s_siq, 1);
    if (two) {
        sonde_iq_attach(&s_siq2, s_siq2_ring, SIQ_RING);
        sonde_iq_flush(&s_siq2);
        sonde_iq_enable(&s_siq2, 1);
    }
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    siq_set_shifts();
    return true;
}

static void sonde_stop(void)
{
    rs41_rx_destroy(s_rs41); s_rs41 = NULL;
    pocsag_rx_destroy(s_pocsag); s_pocsag = NULL;
    for (int i = 0; i < 2; ++i) { ais_rx_destroy(s_ais[i]); s_ais[i] = NULL; }
    free(s_ais_names); s_ais_names = NULL;
    siq_stop();
}

static bool sonde_start(void)
{
    sonde_stop();
    s_rs41 = rs41_rx_create((float)SONDE_IQ_FS_OUT, on_rs41, NULL);
    if (!s_rs41 || !siq_start(false)) { sonde_stop(); return false; }
    return true;
}

static void on_pocsag(const pocsag_msg_t *m, void *u)
{
    (void)u;
    static const char *const T[] = { "TONE", "NUM", "ALPHA" };
    const char *ty = m->type <= POCSAG_ALPHA ? T[m->type] : "?";
    char b[300];
    snprintf(b, sizeof b, "\n%lu/%u %s", (unsigned long)m->address, (unsigned)m->function, m->text);
    ui_decode_text(b);
    rtt_printf("POCSAG%u %lu/%u %s%s err%u%s: %s\n", (unsigned)m->baud, (unsigned long)m->address, (unsigned)m->function,
               ty, m->inverted ? " inv" : "", (unsigned)m->errors, m->truncated ? " truncated" : "", m->text);
}

/* ---- SSTV: the decoder sends finished lines; we keep the picture (RGB565) for the UI */
static void sstv_on_start(const sstv_image_info_t *in, void *u)
{
    (void)u;
    s_sstv_w = in->width > 0 ? in->width : UI_SSTV_W;
    s_sstv_h = in->height > 0 ? in->height : UI_SSTV_H;
    memset(s_sstv_img, 0, UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img);
    ui_sstv_rows(0, UI_SSTV_H);
    char t[32]; snprintf(t, sizeof t, "SSTV %s", in->name);
    ui_sstv_text(0, t);
    ui_sstv_text(5, "");
    rtt_printf("SSTV start: %s %dx%d (sent %d wide), VIS %d, offset %+.0f Hz\n", in->name, in->width, in->height,
               in->native_width, in->vis, (double)in->foff_hz);
}

static void sstv_on_line(int line, int width, const uint8_t *rgb, void *u)
{
    (void)u;
    int row = s_sstv_h > UI_SSTV_H ? line * UI_SSTV_H / s_sstv_h : line;   /* PD 120 etc.: 496 -> 256 rows */
    if (row < 0 || row >= UI_SSTV_H || width <= 0) return;
    uint16_t *d = s_sstv_img + (size_t)row * UI_SSTV_W;
    for (int x = 0; x < UI_SSTV_W; ++x) {
        const uint8_t *p = rgb + 3 * (x * width / UI_SSTV_W);
        d[x] = (uint16_t)(((p[0] & 0xf8) << 8) | ((p[1] & 0xfc) << 3) | (p[2] >> 3));
    }
    ui_sstv_rows(row, row + 1);
}

static void sstv_on_end(bool complete, int lines, void *u)
{
    (void)u;
    char t[32]; snprintf(t, sizeof t, "%s, %d lines", complete ? "complete" : "stopped", lines);
    ui_sstv_text(5, t);
    rtt_printf("SSTV %s after %d lines\n", complete ? "complete" : "aborted", lines);
}

static void sstv_stop(void)
{
    ui_sstv_attach(NULL);
    sstv_rx_destroy(s_sstv); s_sstv = NULL;
    free(s_sstv_img); s_sstv_img = NULL;
}

static bool sstv_start(void)
{
    sstv_stop();
    sstv_rx_cfg_t c; sstv_rx_default_cfg(&c);
    c.sample_rate = RX_FS_OUT;
    static const sstv_rx_cbs_t cbs = { sstv_on_start, sstv_on_line, sstv_on_end };
    s_sstv_img = calloc(UI_SSTV_W * UI_SSTV_H, sizeof *s_sstv_img);
    s_sstv = s_sstv_img ? sstv_rx_create(&c, &cbs, NULL) : NULL;
    if (!s_sstv) { sstv_stop(); return false; }
    ui_sstv_attach(s_sstv_img);
    ui_sstv_text(0, "SSTV waiting");
    ui_sstv_text(1, "USB 14.230 / NFM 145.800");
    rtt_printf("sstv: %lu + %lu bytes of heap (decoder + picture)\n", (unsigned long)sstv_rx_mem_bytes(&c),
               (unsigned long)(UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img));
    return true;
}

/* ---- WEFAX: fax lines (320 px) are averaged into picture rows with the chart's own
 * aspect (IOC 576: pi * 576 = 1810 pixels per line, so 5.65 lines per 320-pixel row);
 * past the bottom the picture scrolls up. */
#define WF_LINES_PER_ROW (3.14159265f * 576.0f / (float)UI_SSTV_W)
static float s_wf_acc[UI_SSTV_W];
static int s_wf_n, s_wf_row, s_wf_rows_done;
static uint32_t s_wf_lines;

static void wefax_row_out(void)
{
    if (!s_wf_n) return;
    int row = s_wf_rows_done;
    if (row >= UI_SSTV_H) {                           /* scroll up one row */
        memmove(s_sstv_img, s_sstv_img + UI_SSTV_W, (size_t)(UI_SSTV_H - 1) * UI_SSTV_W * sizeof *s_sstv_img);
        row = UI_SSTV_H - 1;
    }
    uint16_t *d = s_sstv_img + (size_t)row * UI_SSTV_W;
    for (int x = 0; x < UI_SSTV_W; ++x) {
        unsigned g = (unsigned)(s_wf_acc[x] / (float)s_wf_n + 0.5f);
        if (g > 255) g = 255;
        d[x] = (uint16_t)(((g & 0xf8) << 8) | ((g & 0xfc) << 3) | (g >> 3));
        s_wf_acc[x] = 0;
    }
    s_wf_n = 0;
    if (s_wf_rows_done++ >= UI_SSTV_H) ui_sstv_rows(0, UI_SSTV_H);
    else ui_sstv_rows(row, row + 1);
}

static void wefax_clear(void)
{
    memset(s_sstv_img, 0xff, UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img);   /* white */
    memset(s_wf_acc, 0, sizeof s_wf_acc);
    s_wf_n = 0; s_wf_row = 0; s_wf_rows_done = 0; s_wf_lines = 0;
    ui_sstv_rows(0, UI_SSTV_H);
}

static void wefax_on_start(int ioc, void *u)
{
    (void)u;
    wefax_clear();
    ui_sstv_text(0, ioc ? "WEFAX chart (start tone)" : "WEFAX chart (phasing)");
    ui_sstv_text(1, ioc ? "start tone, then phasing" : "phasing");
    ui_sstv_text(2, ioc == 288 ? "IOC 288: drawn as 576" : "");
    ui_sstv_text(5, "");
    rtt_printf("WEFAX: new chart (%s)\n", ioc ? (ioc == 576 ? "start tone, IOC 576" : "start tone, IOC 288") : "phasing");
}

static void wefax_on_line(const uint8_t *px, int width, void *u)
{
    (void)u;
    if (width != UI_SSTV_W) return;
    int row = (int)((float)s_wf_lines / WF_LINES_PER_ROW);
    if (row != s_wf_row) { wefax_row_out(); s_wf_row = row; }
    for (int x = 0; x < UI_SSTV_W; ++x) s_wf_acc[x] += px[x];
    s_wf_n++;
    s_wf_lines++;
    if (s_wf_lines % 20u == 0) {
        wefax_rx_status_t st; wefax_rx_get_status(s_wefax, &st);
        char t[32]; snprintf(t, sizeof t, "%s, line %lu", wefax_state_name(st.state), (unsigned long)s_wf_lines);
        ui_sstv_text(1, t);
    }
}

static void wefax_on_end(void *u)
{
    (void)u;
    wefax_row_out();
    char t[32]; snprintf(t, sizeof t, "complete, %lu lines", (unsigned long)s_wf_lines);
    ui_sstv_text(1, "done: waiting for the next");
    ui_sstv_text(5, t);
    rtt_printf("WEFAX: stop tone after %lu lines\n", (unsigned long)s_wf_lines);
}

static void wefax_stop(void)
{
    if (!s_wefax) return;
    ui_sstv_attach(NULL);
    free(s_wefax); s_wefax = NULL;
    free(s_sstv_img); s_sstv_img = NULL;
}

static bool wefax_start(void)
{
    wefax_stop();
    s_wefax = malloc(sizeof *s_wefax);
    s_sstv_img = s_wefax ? malloc(UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img) : NULL;
    if (!s_sstv_img) { free(s_wefax); s_wefax = NULL; return false; }
    wefax_rx_cfg_t c; wefax_rx_default_cfg(&c);
    c.sample_rate = RX_FS_OUT; c.width = UI_SSTV_W;
    static const wefax_rx_cbs_t cbs = { wefax_on_start, wefax_on_line, wefax_on_end };
    wefax_rx_init(s_wefax, &c, &cbs, NULL);
    wefax_clear();
    ui_sstv_attach(s_sstv_img);
    ui_sstv_text(0, "WEFAX 120 lpm, IOC 576");
    ui_sstv_text(1, "free-running");
    ui_sstv_text(3, "USB, dial 1.9 kHz below");
    ui_sstv_text(4, "BAND page 5: VMC, VMW");
    rtt_printf("wefax: %lu + %lu bytes of heap (decoder + picture)\n", (unsigned long)sizeof *s_wefax,
               (unsigned long)(UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img));
    return true;
}

/* ---- APRS: one line per packet: call, range/bearing from `qth`, text */
static void on_aprs(const aprs_packet_t *p, void *u)
{
    (void)u;
    char where[24] = "", line[96];
    double hl, ho;
    if (p->have_pos && s_set.qth[0] && geo_locator_to_latlon(s_set.qth, &hl, &ho)) {
        geo_look_t g = geo_look(hl, ho, 0.0, p->lat, p->lon, 0.0);
        snprintf(where, sizeof where, " %.0fkm %03.0f", g.dist_km, g.bearing_deg);
    } else if (p->have_pos) snprintf(where, sizeof where, " %.3f %.3f", p->lat, p->lon);
    const char *text = p->type == APRS_T_MESSAGE ? p->comment : p->mice_msg && !p->comment[0] ? p->mice_msg : p->comment;
    if (p->type == APRS_T_OBJECT || p->type == APRS_T_ITEM)
        snprintf(line, sizeof line, "%s:%s%s %s", p->src, p->name, where, text);
    else if (p->type == APRS_T_MESSAGE)
        snprintf(line, sizeof line, "%s>%s %s", p->src, p->name, text);
    else snprintf(line, sizeof line, "%s%s %s", p->src, where, text);
    ui_decode_line(line);
    if (p->have_pos && p->src[0]) ui_world_add(UI_WK_APRS, p->type == APRS_T_OBJECT || p->type == APRS_T_ITEM ? p->name : p->src, p->lat, p->lon);
    rtt_printf("APRS %s%s\n", p->monitor, p->fixed_bits ? " (repaired)" : "");
    if (p->have_pos)
        rtt_printf("  pos %.5f %.5f%s alt %.0f m, %.0f km/h %.0f deg\n", p->lat, p->lon, where,
                   isnan(p->alt_m) ? 0.0 : (double)p->alt_m, isnan(p->speed_kmh) ? 0.0 : (double)p->speed_kmh,
                   isnan(p->course_deg) ? 0.0 : (double)p->course_deg);
}

static void aprs_stop(void) { aprs_rx_destroy(s_aprs); s_aprs = NULL; }

static bool aprs_start(void)
{
    aprs_stop();
    aprs_rx_cfg_t c; aprs_rx_default_cfg(&c);
    c.sample_rate = RX_FS_OUT;
    s_aprs = aprs_rx_create(&c, on_aprs, NULL);
    if (s_aprs) rtt_printf("aprs: %lu bytes of heap; NFM 145.175 MHz (AU)\n", (unsigned long)aprs_rx_mem_bytes(&c));
    return s_aprs != NULL;
}

/* ---- AIS: ship names arrive in static reports (5, 19, 24), positions in others;
 * a small table puts names on position lines */

static const char *ais_name(uint32_t mmsi, const char *nm)
{
    if (!s_ais_names) return "";
    for (int i = 0; i < AIS_NAMES; ++i)
        if (s_ais_names[i].mmsi == mmsi) {
            if (nm && nm[0]) snprintf(s_ais_names[i].name, sizeof s_ais_names[i].name, "%s", nm);
            return s_ais_names[i].name;
        }
    if (!nm || !nm[0]) return "";
    ais_name_t *e = &s_ais_names[s_ais_next++ % AIS_NAMES];
    e->mmsi = mmsi; snprintf(e->name, sizeof e->name, "%s", nm);
    return e->name;
}

static void on_ais(const ais_msg_t *m, void *u)
{
    (void)u;
    for (int i = 0; i < m->n_nmea; ++i) rtt_printf("%s\n", m->nmea[i]);
    const char *nm = ais_name(m->mmsi, m->name);
    char line[96], where[24] = "";
    if (m->have_pos) {
        double hl, ho;
        if (s_set.qth[0] && geo_locator_to_latlon(s_set.qth, &hl, &ho)) {
            geo_look_t g = geo_look(hl, ho, 0.0, m->lat, m->lon, 0.0);
            snprintf(where, sizeof where, " %.1fkm %03.0f", g.dist_km, g.bearing_deg);
        } else snprintf(where, sizeof where, " %.4f %.4f", m->lat, m->lon);
        char mv[24] = "";
        if (m->sog_kn >= 0.0f) snprintf(mv, sizeof mv, " %.1fkn", (double)m->sog_kn);
        if (m->sog_kn >= 0.1f && m->cog >= 0.0f) snprintf(mv + strlen(mv), sizeof mv - strlen(mv), " %03.0f", (double)m->cog);
        snprintf(line, sizeof line, "%c %09lu %s%s%s", m->channel, (unsigned long)m->mmsi, nm[0] ? nm : (m->type == 4 ? "BASE" : "?"), where, mv);
    } else if (m->name[0] || m->callsign[0] || m->destination[0])
        snprintf(line, sizeof line, "%c %09lu %s %s%s%s", m->channel, (unsigned long)m->mmsi, nm, m->callsign,
                 m->destination[0] ? " > " : "", m->destination);
    else snprintf(line, sizeof line, "%c %09lu type %u", m->channel, (unsigned long)m->mmsi, (unsigned)m->type);
    ui_decode_line(line);
    if (m->have_pos) { char id[12]; snprintf(id, sizeof id, "%09lu", (unsigned long)m->mmsi); ui_world_add(UI_WK_AIS, id, m->lat, m->lon); }
}

static bool ais_start(void)
{
    sonde_stop();
    s_ais_names = calloc(AIS_NAMES, sizeof *s_ais_names);
    s_ais[0] = ais_rx_create((float)SONDE_IQ_FS_OUT, 'A', on_ais, NULL);
    s_ais[1] = ais_rx_create((float)SONDE_IQ_FS_OUT, 'B', on_ais, NULL);
    if (!s_ais_names || !s_ais[0] || !s_ais[1] || !siq_start(true)) { sonde_stop(); return false; }
    rtt_printf("ais: 2 x %lu bytes of heap; dial 162.000 MHz, channels A 161.975 / B 162.025\n",
               (unsigned long)ais_rx_state_size());
    return true;
}

/* ---- Meshtastic (LoRa LongFast, default channel key) */
static void on_mesh(const mesh_pkt_t *p, void *u)
{
    (void)u;
    rtt_printf("MESH %s (SF%d BW%d snr %.1f dB cfo %+.0f Hz)\n", p->summary, p->sf, p->bw_hz / 1000,
               (double)p->snr_db, (double)p->cfo_hz);
    if (p->undecodable) return;                       /* likely a CRC collision near the noise floor */
    char line[96], where[24] = "";
    double hl, ho;
    if (p->has_pos && s_set.qth[0] && geo_locator_to_latlon(s_set.qth, &hl, &ho)) {
        geo_look_t g = geo_look(hl, ho, 0.0, p->lat, p->lon, 0.0);
        snprintf(where, sizeof where, " %.1fkm %03.0f", g.dist_km, g.bearing_deg);
    }
    if (p->decrypted && p->text[0]) {                 /* text: wrapped over the decode lines */
        char t[MESH_TEXT_MAX + 16];
        snprintf(t, sizeof t, "\n!%08lx: %s", (unsigned long)p->from, p->text);
        ui_decode_text(t);
        return;
    }
    if (p->decrypted && p->has_user) snprintf(line, sizeof line, "!%08lx %s (%s)", (unsigned long)p->from, p->long_name, p->short_name);
    else if (p->decrypted && p->has_pos)  snprintf(line, sizeof line, "!%08lx pos %.4f %.4f%s", (unsigned long)p->from, p->lat, p->lon, where);
    else snprintf(line, sizeof line, "%.60s", p->summary);
    ui_decode_line(line);
}

static void mesh_stop(void)
{
    if (s_wiq_ring) {
        NVIC_DisableIRQ(DMA2_Stream5_IRQn);
        wide_iq_enable(&s_wiq, 0);
        wide_iq_attach(&s_wiq, NULL, 0);
        NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    }
    mesh_rx_destroy(s_mesh); s_mesh = NULL;
    free(s_wiq_ring); s_wiq_ring = NULL;
}

static bool mesh_start(void)
{
    mesh_stop();
    mesh_rx_cfg_t c; mesh_rx_default_cfg(&c);
    c.phy.chan_hz = 0.0f;                             /* the tap shifts the channel centre to 0 Hz */
    s_wiq_ring = malloc(WIQ_RING * sizeof *s_wiq_ring);
    s_mesh = s_wiq_ring ? mesh_rx_create(&c, on_mesh, NULL) : NULL;
    if (!s_mesh) { mesh_stop(); return false; }
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    wide_iq_attach(&s_wiq, s_wiq_ring, WIQ_RING);
    wide_iq_flush(&s_wiq);
    wide_iq_enable(&s_wiq, 1);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    siq_set_shifts();
    rtt_printf("mesh: %lu + %lu bytes of heap; LongFast 919.875 MHz (AU_915), default key\n",
               (unsigned long)mesh_rx_mem_bytes(s_mesh), (unsigned long)(WIQ_RING * sizeof *s_wiq_ring));
    return true;
}

/* ---- Meteor LRPT: 160 kHz I/Q -> lrpt_rx. The picture is the 8x8 blocks averaged to 2x2, the middle 320 of the
 * 392 columns, and the newest 128 block rows (256 px) scrolling up. Colour = APID 66/65/64 as R/G/B (RGB565 updated
 * in place); a single channel shows in grey. */
#define LR_X0 36
static int s_lr_top, s_lr_maxrow;
static uint32_t s_lr_pass;
static char s_lr_time[24];

static void lrpt_clear_img(void)
{
    memset(s_sstv_img, 0, UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img);
    s_lr_top = 0; s_lr_maxrow = 0;
    ui_sstv_rows(0, UI_SSTV_H);
}

static void lrpt_on_mcu(int apid, int row, int col, const uint8_t *px, void *u)
{
    (void)u;
    if (!s_sstv_img || row < 0 || col < 0 || col >= LRPT_MCU_PER_LINE) return;
    int sel = s_set.lrpt_chan;
    if (sel ? apid != 63 + sel : (apid < 64 || apid > 66)) return;
    if (row > s_lr_top + UI_SSTV_H / 2 - 1) {           /* scroll the picture up */
        int nt = row - (UI_SSTV_H / 2 - 1), sh = (nt - s_lr_top) * 2;
        if (sh > UI_SSTV_H) sh = UI_SSTV_H;
        memmove(s_sstv_img, s_sstv_img + (size_t)sh * UI_SSTV_W, (size_t)(UI_SSTV_H - sh) * UI_SSTV_W * sizeof *s_sstv_img);
        memset(s_sstv_img + (size_t)(UI_SSTV_H - sh) * UI_SSTV_W, 0, (size_t)sh * UI_SSTV_W * sizeof *s_sstv_img);
        s_lr_top = nt;
        ui_sstv_rows(0, UI_SSTV_H);
    }
    if (row < s_lr_top) return;
    if (row > s_lr_maxrow) s_lr_maxrow = row;
    int y0 = (row - s_lr_top) * 2, x0 = col * 2 - LR_X0;
    for (int dy = 0; dy < 2; ++dy)
        for (int dx = 0; dx < 2; ++dx) {
            int x = x0 + dx;
            if (x < 0 || x >= UI_SSTV_W) continue;
            unsigned sum = 0;
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i) sum += px[(dy * 4 + j) * 8 + dx * 4 + i];
            unsigned v = sum >> 4;
            uint16_t *d = s_sstv_img + (size_t)(y0 + dy) * UI_SSTV_W + x;
            if (sel) *d = (uint16_t)(((v & 0xf8) << 8) | ((v & 0xfc) << 3) | (v >> 3));
            else if (apid == 66) *d = (uint16_t)((*d & 0x07ff) | ((v & 0xf8) << 8));
            else if (apid == 65) *d = (uint16_t)((*d & 0xf81f) | ((v & 0xfc) << 3));
            else *d = (uint16_t)((*d & 0xffe0) | (v >> 3));
        }
    ui_sstv_rows(y0, y0 + 2);
}

static void lrpt_on_time(int h, int m, int s, int ms, void *u)
{
    (void)u; (void)ms;
    snprintf(s_lr_time, sizeof s_lr_time, "satellite %02d:%02d:%02d", h, m, s);
}

/* `lrpt sim` does not use the radio's I/Q: hand its 64 KB ring back to the heap while it runs, and take it again after. */
static void wiq_give_back(void)
{
    if (!s_wiq_ring) return;
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    wide_iq_enable(&s_wiq, 0);
    wide_iq_attach(&s_wiq, NULL, 0);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    free(s_wiq_ring); s_wiq_ring = NULL;
}
static void wiq_take_again(void)
{
    if (s_wiq_ring || !s_lrpt) return;
    s_wiq_ring = malloc(WIQ_RING * sizeof *s_wiq_ring);
    if (!s_wiq_ring) return;
    wide_iq_attach(&s_wiq, s_wiq_ring, WIQ_RING);
    wide_iq_flush(&s_wiq);
    wide_iq_enable(&s_wiq, 1);
}

static void lrpt_stop(void)
{
    if (s_demo) { lrpt_demo_stop(s_demo); s_demo = NULL; }
    ui_sstv_attach(NULL);
    free(s_lrpt); s_lrpt = NULL;
    if (s_sstv_img && !s_sstv && !s_wefax) { free(s_sstv_img); s_sstv_img = NULL; }
}

static bool lrpt_start(void)
{
    lrpt_stop();
    if (s_hn) hn_give_up("LRPT needs the heap");        /* the picture, the I/Q ring and the decoder take almost all of it */
    mesh_stop();                                      /* frees the shared I/Q ring */
    s_lrpt = malloc(sizeof *s_lrpt);
    s_sstv_img = s_lrpt ? calloc(UI_SSTV_W * UI_SSTV_H, sizeof *s_sstv_img) : NULL;
    s_wiq_ring = s_sstv_img ? malloc(WIQ_RING * sizeof *s_wiq_ring) : NULL;
    if (!s_wiq_ring) {
        struct mallinfo mi = mallinfo();
        rtt_printf("lrpt: no heap: needs %lu + %lu + %lu bytes (decoder, picture, I/Q ring); %lu in use, %lu free\n", (unsigned long)sizeof *s_lrpt,
                   (unsigned long)(UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img), (unsigned long)(WIQ_RING * sizeof *s_wiq_ring),
                   (unsigned long)mi.uordblks, (unsigned long)(mi.fordblks + heap_unclaimed()));
        free(s_sstv_img); s_sstv_img = NULL; free(s_lrpt); s_lrpt = NULL; return false;
    }
    static const lrpt_img_cbs_t cbs = { lrpt_on_mcu, lrpt_on_time };
    lrpt_rx_init(s_lrpt, &cbs, NULL, !s_set.lrpt_qpsk);
    s_lr_top = 0; s_lr_maxrow = 0; s_lr_pass = 0; s_lr_time[0] = 0;
    NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    wide_iq_attach(&s_wiq, s_wiq_ring, WIQ_RING);
    wide_iq_flush(&s_wiq);
    wide_iq_enable(&s_wiq, 1);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    siq_set_shifts();
    ui_sstv_attach(s_sstv_img);
    ui_sstv_text(0, "LRPT waiting");
    ui_sstv_text(1, "137.100 / 137.900 MHz");
    ui_sstv_text(2, "Meteor-M N2-3, N2-4");
    rtt_printf("lrpt: %lu + %lu + %lu bytes of heap (decoder, picture, I/Q ring), %s\n", (unsigned long)sizeof *s_lrpt,
               (unsigned long)(UI_SSTV_W * UI_SSTV_H * sizeof *s_sstv_img), (unsigned long)(WIQ_RING * sizeof *s_wiq_ring),
               s_set.lrpt_qpsk ? "QPSK" : "OQPSK");
    return true;
}

static void lrpt_status(void)
{
    lrpt_rx_status_t q; lrpt_rx_status(s_lrpt, &q);
    if (q.pass != s_lr_pass) { s_lr_pass = q.pass; if (s_lr_pass > 1) lrpt_clear_img(); }
    char t[32];
    ui_sstv_text(0, q.locked ? "LRPT LOCKED" : q.frames_ok ? "LRPT lost" : "LRPT searching");
    snprintf(t, sizeof t, "frames %lu ok %lu bad", (unsigned long)q.frames_ok, (unsigned long)q.frames_bad);
    ui_sstv_text(1, t);
    snprintf(t, sizeof t, "offset %+d Hz", q.offset_hz);
    ui_sstv_text(2, t);
    snprintf(t, sizeof t, "BER %d.%d%%  row %d", q.ber_permille / 10, q.ber_permille % 10, q.row);
    ui_sstv_text(3, t);
    snprintf(t, sizeof t, "%lu packets", (unsigned long)q.packets);
    ui_sstv_text(4, t);
    ui_sstv_text(5, s_lr_time);
}

static bool pocsag_start(void)
{
    sonde_stop();
    s_pocsag = pocsag_rx_create((float)SONDE_IQ_FS_OUT, on_pocsag, NULL);
    if (!s_pocsag || !siq_start(false)) { sonde_stop(); return false; }
    return true;
}

/* FT8/FT4/WSPR decode only within about 2 s (FT4: 1 s) of the right time */
static void clock_warning(int dec)
{
    if (s_clock_set || !(dec == DEC_FT8 || dec == DEC_FT4 || dec == DEC_WSPR)) return;
    ui_decode_line("Clock not set: no decodes until it is right");
    ui_decode_line("Set it: make settime (USB) or the CLOCK menu");
    rtt_printf("decoder: the clock is not set; FT8/FT4/WSPR need UTC to within ~1-2 s (make settime)\n");
}

static void start_decoder(int dec)
{
    ftx_rx_stop();
    wspr_rx_stop();
    sonde_stop();
    horus_stop();
    sstv_stop();
    wefax_stop();
    aprs_stop();
    lrpt_stop();
    mesh_stop();
    free(s_rscope); s_rscope = NULL;                 /* give the RTTY scope's 40 KB back: LRPT needs the heap */
    {   /* FT8/FT4 time budget: the decoder ring holds 2.05 s of audio (agent measurement:
         * crowded FT8 slot ~1.1-2.0 s on the M7 without a budget) */
        ftx_rx_opts_t o; ftx_rx_default_opts(&o);
        o.clock_ms = board_millis;
        o.budget_ms = dec == DEC_FT4 ? 900u : 1500u;
        ftx_rx_set_opts(&o);
        ftx_rx_set_mycall(s_set.mycall);
    }
    ui_clear_decodes();
    clock_warning(dec);
    if (dec == DEC_CW) {
        cw_rx_cfg_t c; cw_rx_default_cfg(&c);
        c.sample_rate = RX_FS_OUT;
        int m = s_set.mode;
        c.pitch_hz = (m == DM_CW || m == DM_USB || m == DM_LSB) ? 0.5f * (s_set.bw_lo[m] + s_set.bw_hi[m]) : 700.0f;
        if (m != DM_CW) c.auto_pitch = true;            /* SSB passband: find the tone */
        cw_rx_init(&s_cw, &c, on_text, NULL);
    } else if (dec == DEC_WSPR) {
        /* WSPR: dial 1.5 kHz below the band's WSPR window (e.g. 14.0956 USB), audio 1400-1600 Hz */
        if (!wspr_rx_start(RX_FS_OUT, 1500.0f)) rtt_printf("decoder: WSPR start failed\n");
    } else if (dec == DEC_RTTY) {
        static const float BAUD[] = { 45.45f, 50.0f, 75.0f }, SHIFT[] = { 85, 170, 425, 450, 850 };
        rtty_rx_cfg_t c; rtty_rx_default_cfg(&c);
        c.sample_rate = RX_FS_OUT;
        c.baud = BAUD[s_set.rtty_baud_i]; c.shift_hz = SHIFT[s_set.rtty_shift_i];
        /* defaults are for LSB reception; USB inverts mark/space */
        c.reverse = (s_set.mode == DM_USB) ^ (s_set.rtty_rev != 0);
        rtty_rx_init(&s_rtty, &c, on_text, NULL);
        s_rscope = malloc(sizeof *s_rscope);
        if (s_rscope) rtty_scope_init(s_rscope);
        memset(s_spec.wf, 0, sizeof s_spec.wf);
    } else if (dec == DEC_NAVTEX) {
        navtex_rx_cfg_t c; navtex_rx_default_cfg(&c);       /* USB, dial 1 kHz below: tones 915 / 1085 Hz */
        c.sample_rate = RX_FS_OUT;
        navtex_rx_init(&s_navtex, &c, on_text, NULL);
    }
    if (dec == DEC_FT8 || dec == DEC_FT4) {
        const ftx_rx_proto_t p = dec == DEC_FT8 ? FTX_RX_FT8 : FTX_RX_FT4;
        bool ok = ftx_rx_start(p, RX_FS_OUT, 200.0f, 3000.0f);
        if (!ok && s_hn) { hn_give_up("FT8/FT4 needs the heap"); ok = ftx_rx_start(p, RX_FS_OUT, 200.0f, 3000.0f); }
        if (!ok) rtt_printf("decoder: start failed (heap)\n");
    }
    if (dec == DEC_HORUS && !horus_start()) rtt_printf("decoder: HORUS start failed (heap)\n");
    if (dec == DEC_SONDE && !sonde_start()) rtt_printf("decoder: SONDE start failed (heap)\n");
    if (dec == DEC_LRPT && !lrpt_start()) rtt_printf("decoder: LRPT start failed (heap)\n");
    if (dec == DEC_MESH && !mesh_start()) rtt_printf("decoder: MESH start failed (heap)\n");
    if (dec == DEC_AIS && !ais_start()) rtt_printf("decoder: AIS start failed (heap)\n");
    if (dec == DEC_APRS && !aprs_start()) rtt_printf("decoder: APRS start failed (heap)\n");
    if (dec == DEC_SSTV && !sstv_start()) rtt_printf("decoder: SSTV start failed (heap)\n");
    if (dec == DEC_POCSAG && !pocsag_start()) rtt_printf("decoder: POCSAG start failed (heap)\n");
    if (dec == DEC_WEFAX && !wefax_start()) rtt_printf("decoder: WEFAX start failed (heap)\n");
    rtt_printf("decoder: %s\n", dec == DEC_OFF ? "off" : dec == DEC_FT8 ? "FT8" : dec == DEC_FT4 ? "FT4" :
               dec == DEC_CW ? "CW" : dec == DEC_RTTY ? "RTTY" : dec == DEC_SONDE ? "SONDE (RS41, 400-406 MHz, NFM to listen)" :
               dec == DEC_HORUS ? "HORUS" : dec == DEC_POCSAG ? "POCSAG (512/1200/2400 Bd, NFM to listen)" :
               dec == DEC_APRS ? "APRS (AFSK 1200, NFM)" : dec == DEC_AIS ? "AIS (both channels)" :
               dec == DEC_MESH ? "MESH (Meshtastic LongFast, receive only)" : dec == DEC_SSTV ? "SSTV (USB on HF, NFM for the ISS; tap the picture for full size)" :
               dec == DEC_WSPR ? "WSPR (2-minute slots, even minutes)" :
               dec == DEC_NAVTEX ? "NAVTEX (SITOR-B, USB with the dial 1 kHz below; BAND page 4)" :
               dec == DEC_WEFAX ? "WEFAX (120 lpm, IOC 576, USB with the dial 1.9 kHz below; BAND page 5)" :
               dec == DEC_LRPT ? "LRPT (Meteor-M N2-3/N2-4, 137.900 or 137.100 MHz, raw I/Q; needs a good antenna)" : "(not available yet)");
}

#define CH(f) (!s_hw_valid || memcmp(&s_set.f, &s_hw.f, sizeof s_set.f) != 0)
/* Picking a decoder (not at boot) changes neither the frequency nor the mode: every decoder
 * works anywhere in the receiver's range (e.g. SSTV from the satellites on 2 m, FT8 on any
 * band). app/band_plan.c still knows each decoder's usual frequency and mode; here it only
 * produces a hint on the console when the current mode is not the decoder's usual one. */
static void decoder_preset(int dec)
{
    uint32_t hz; uint8_t mode = s_set.mode;
    band_plan_preset(dec, s_set.freq_hz, &hz, &mode);
    if (dec != DEC_OFF && mode != s_set.mode)
        rtt_printf("decoder: frequency and mode left as they are (%s); its usual mode here is %s\n",
                   ui_mode_name(s_set.mode), ui_mode_name(mode));
}

/* NOISE preset (AUDIO menu): one choice sets the noise blanker, the NR and the auto notch */
static void apply_noise_preset(int p)
{
    switch (p) {
    case 1:  /* voice on a quiet band */
        s_set.nb_on = 0; s_set.nr_on = 1; s_set.nr_model = AP_NRM_VOICE; s_set.nr_thresh = 4; s_set.nr_mix = 3; s_set.anf_mode = 1; break;
    case 2:  /* CW: the line enhancer; the auto notch stays off in CW anyway */
        s_set.nb_on = 0; s_set.nr_on = 1; s_set.nr_thresh = 5; s_set.nr_mix = 0; s_set.anf_mode = 0; s_set.notch_on = 0; break;
    case 3:  /* house noise: switch-mode supplies (lines) and pulses */
        s_set.nb_on = 1; s_set.nb_thresh = 8; s_set.nb_config = 4; s_set.nr_on = 1; s_set.nr_model = AP_NRM_MINSTAT; s_set.nr_thresh = 5;
        s_set.nr_mix = 3; s_set.anf_mode = 2; break;
    case 4:  /* atmospheric crashes */
        s_set.nb_on = 1; s_set.nb_thresh = 6; s_set.nb_config = 5; s_set.nr_on = 1; s_set.nr_model = AP_NRM_IMPULSE; s_set.nr_thresh = 5;
        s_set.nr_mix = 2; s_set.anf_mode = 0; break;
    default: break;
    }
    rtt_printf("noise preset %d applied\n", p);
}

static void apply_settings(void)
{
    if (s_hw_valid && CH(noise_preset) && s_set.noise_preset) apply_noise_preset(s_set.noise_preset);
    settings_sanitize(&s_set);
    if (s_hw_valid && CH(decoder)) decoder_preset(s_set.decoder);
    bool tune_needed = CH(decoder) || CH(freq_hz) || CH(rf_gain) || CH(lna_gr) || CH(mix_gr) || CH(fcorr_hz) || CH(if_shift_on) || CH(if_shift_khz) || CH(zoom) || CH(mode) || CH(bw_lo) || CH(bw_hi);
    if (CH(mode) || CH(bw_lo) || CH(bw_hi)) {
        set_demod(s_set.mode, s_set.bw_lo[s_set.mode], s_set.bw_hi[s_set.mode]);
        if (s_hw_valid && CH(mode)) rtt_printf("mode %s\n", ui_mode_name(s_set.mode));
    }
    if (tune_needed) retune();
    if (CH(cpu_step)) {
        if (!s_hw_valid) s_cpu_apply_at = board_millis() | 1u;   /* the saved speed waits 5 s after boot: time to undo a bad one */
        else { s_cpu_apply_at = 0; clock_set_speed(s_set.cpu_step); rtt_printf("cpu %lu MHz\n", (unsigned long)(clock_cpu_hz() / 1000000u)); }
    }
    if (CH(att_db)) fe_set_attenuator_db(s_set.att_db);
    if (CH(preamp)) fe_preamp(s_set.preamp);
    if (CH(volume)) codec_set_volume(s_set.volume);
    if (CH(out)) codec_set_output((codec_out_t)s_set.out);
    if (CH(enc_filter)) { g_enc_tune.filter = g_enc_vol.filter = s_set.enc_filter; }
    if (CH(fft_ave)) s_spec.avg_k = 1.0f / (1.0f + s_set.fft_ave);
    if (CH(fft_max) || CH(fft_min)) {                    /* top and bottom of the FFT / waterfall level scale */
        if (s_set.fft_min <= -120) {                     /* AUTO: the stock scale, top -20 dB and the stock span (FFT scale, 60 dB) */
            s_spec.ref_db = -20.0f; s_spec.range_db = (float)s_set.fft_scale;
        } else {
            s_spec.ref_db = s_set.fft_max;
            s_spec.range_db = (float)(s_set.fft_max - s_set.fft_min > 10 ? s_set.fft_max - s_set.fft_min : 10);
        }
    }
    if (CH(fft_color)) s_spec.pal_id = s_set.fft_color;
    if (CH(fft_fill)) s_spec.fill_mode = s_set.fft_fill;
    if (CH(fft_line)) s_spec.line_id = s_set.fft_line;
    if (CH(fft_peak)) s_spec.peak_on = s_set.fft_peak;
    if (CH(fft_grid)) s_spec.grid_on = s_set.fft_grid;
    if (CH(wtf_gain)) s_spec.wf_gain_db = (s_set.wtf_gain - 50) * 0.4f;
    if (CH(mycall)) ftx_rx_set_mycall(s_set.mycall);
    if (CH(decoder) || (s_set.decoder == DEC_LRPT && CH(lrpt_qpsk)) || ((s_set.decoder == DEC_CW || s_set.decoder == DEC_RTTY) &&
                        (CH(mode) || CH(bw_lo) || CH(bw_hi) || CH(rtty_baud_i) || CH(rtty_shift_i) || CH(rtty_rev))))
        { start_decoder(s_set.decoder); spec_marks(); if (CH(decoder)) memset(s_spec.wf, 0, sizeof s_spec.wf); }
    if (CH(wfm_stereo)) rx_locked(rx_set_stereo, s_set.wfm_stereo);
    if (CH(notch_on) || CH(notch_hz)) {
        NVIC_DisableIRQ(DMA2_Stream5_IRQn);
        rx_set_notch(&s_rx, s_set.notch_on, (float)s_set.notch_hz, 80.0f);
        NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    }
    if (CH(nr_on) || CH(nr_thresh) || CH(nr_model) || CH(nr_mix) || CH(anf_mode) || CH(agc_mode) || CH(agc_lim) || CH(agc_gain) || CH(man_gain) || CH(eq_type) || CH(sql_on) ||
        CH(sql_thresh) || CH(asql_on) || CH(nb_on) || CH(nb_thresh) || CH(nb_config) || CH(mode) || CH(bw_lo) || CH(bw_hi) ||
        CH(rf_gain) || CH(lna_gr) || CH(mix_gr) || CH(preamp))
        apply_audio();
    else if (CH(freq_hz) && s_set.lna_gr && lna_gr_db(s_set.freq_hz) != lna_gr_db(s_hw.freq_hz))
        apply_audio();                                /* squelch threshold follows the S-meter band */
    if (s_hw_valid && CH(usb_audio)) rtt_printf("USB audio %s: takes effect at the next power-on\n", s_set.usb_audio ? "on" : "off");
    if (CH(enc1_rev) || CH(enc2_rev)) { g_enc_tune.reverse = s_set.enc1_rev; g_enc_vol.reverse = s_set.enc2_rev; }
    if (s_hw_valid && memcmp(&s_set, &s_hw, sizeof s_set) != 0) s_changed_at = board_millis() | 1u;
    s_hw = s_set;
    s_hw_valid = true;
    static const int TSM[DM_COUNT] = { 5, 1, 2, 4, 4, 3, 5 };   /* TS-480 mode digits */
    usb_cat_publish(s_set.freq_hz, TSM[s_set.mode], 0, s_set.volume * 4);
}

static bool fram_rd(uint16_t a, void *d, uint32_t n) { return fram_read(a, d, n); }
static bool fram_wr(uint16_t a, const void *s, uint32_t n) { return fram_write(a, s, n); }

static void save_settings(const char *why)
{
    if (!s_save_ok) { rtt_printf("settings: not saved (FRAM area not ours or no FRAM)\n"); return; }
    bool ok = settings_save(&s_set, fram_wr, fram_rd);
    if (ok) { s_saved = s_set; s_st.saved_flash_ms = board_millis() + 1500u; }
    rtt_printf("settings: %s (%s)\n", ok ? "saved" : "SAVE FAILED", why);
}

/* POWER HOLD = SLEEP: settings saved, then the same MCU Standby as a power-off (board_power_off: 3.3 V rail
 * off, clocks and peripherals released, a few uA in the MCU). A press of the power button wakes it through a normal boot:
 * the dial, mode and decoder come back from the saved settings. Does not return. (It used to idle at half speed with
 * the tuner and codec powered: 150-160 mA.) */
static void deep_sleep(void)
{
    rtt_printf("sleep: Standby, the power button restarts\n");
    save_settings("sleep");
    lcd_backlight(0); ili9488_sleep(true);
    board_delay_ms(50);
    board_power_off();
}

/* FT8/FT4 time sync is locked and has nothing left to slew: the UTC clock is right
 * to a few tens of ms. Put it in the RTC (at most every 10 min, and only when the
 * RTC is more than 50 ms off), so that the next boot starts on time and the RTC's
 * drift does not build up between `make settime`s. */
static void rtc_from_timesync(void)
{
    const uint32_t now = board_millis();
    if (!rtc_ok() || utc_slew_pending() != 0) return;
    if (s_rtc_synced_at && now - s_rtc_synced_at < 10u * 60u * 1000u) return;
    s_rtc_synced_at = now ? now : 1u;
    const int64_t DAY = 86400000;
    int64_t r, u = utc_now_ms();
    long off = 0;
    const bool have = rtc_read_ms(&r);
    if (have) {                                /* time of day only: the date may be a stand-in */
        int64_t dd = ((u - r) % DAY + DAY) % DAY;
        off = (long)(dd > DAY / 2 ? dd - DAY : dd);
        if (off >= -50 && off <= 50) return;
    }
    if (rtc_write_ms(utc_now_ms())) {
        s_clock_set = true;
        if (have) rtt_printf("RTC corrected by %+ld ms from the FT8 time sync\n", off);
        else rtt_printf("RTC set from the FT8 time sync\n");
    }
}

/* Set UTC from the last RDS clock time (a station's 4A group arrives at the start of each minute).
 * No RTC battery in this radio: this is the way to get the date and the time of day without a PC.
 * Accuracy ~ +-0.15 s, FT8/FT4 time sync refines it. false when there is no recent CT. */
static bool clock_from_rds(const char *why)
{
    const uint32_t age = board_millis() - s_ct_t0_ms;
    if (!s_ct_have || age > 150000u) return false;
    const int64_t t = s_ct_utc_ms + (int64_t)age + RDS_CT_LATENCY_MS;
    utc_set_ms(t); rtc_write_ms(t); s_clock_set = true; s_st.clock_rds = true;
    rtt_printf("clock set from RDS clock time (%s)\n", why);
    return true;
}

static void on_decode(const ftx_decode_t *d, void *u)
{
    (void)u;
    int64_t t = d->slot_start_ms / 1000;
    int hh = (int)((t / 3600) % 24), mm = (int)((t / 60) % 60), ss = (int)(t % 60);
    char line[80];
    snprintf(line, sizeof line, "%02d%02d%02d %+3d %+4.1f %4.0f ~ %s", hh, mm, ss, (int)lroundf(d->snr_db), d->dt_s, d->freq_hz, d->text);
    rtt_printf("%s\n", line);
    ui_decode_line(line);
    ts_add_dt(d->dt_s);
}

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

static void log_now(void)
{
    const int64_t u = utc_now_ms();
    llog_add(&s_log, u > 0 && s_clock_set ? (uint32_t)(u / 1000) : 0u, s_set.freq_hz, s_set.mode, (int)(s_st.smeter_dbm - 0.5f));
    rtt_printf("log: %lu Hz %s %d dBm\n", (unsigned long)s_set.freq_hz, ui_mode_name(s_set.mode), (int)s_st.smeter_dbm);
}

static void do_action(ui_action_t a)
{
    switch (a.kind) {
    case UIA_SAVE_MEM: {
        mem_cell_t *c = &s_set.mem[a.arg];
        c->used = 1; c->freq_hz = s_set.freq_hz; c->mode = s_set.mode;
        c->bw_lo = s_set.bw_lo[s_set.mode]; c->bw_hi = s_set.bw_hi[s_set.mode];
        rtt_printf("memory M%ld = %lu Hz %s\n", (long)a.arg + 1, (unsigned long)c->freq_hz, ui_mode_name(c->mode));
        break; }
    case UIA_RECALL_MEM: {
        const mem_cell_t *c = &s_set.mem[a.arg];
        s_set.freq_hz = c->freq_hz; s_set.mode = c->mode;
        s_set.bw_lo[c->mode] = c->bw_lo; s_set.bw_hi[c->mode] = c->bw_hi;
        break; }                                  /* exactly the stored frequency: decoders are not tied to one */
    case UIA_RESET_SETTINGS:
        settings_defaults(&s_set);
        rtt_printf("settings: reset to defaults (both knobs held)\n");
        ui_setup_start();                         /* like a new phone: the setup questions again */
        ui_full_redraw();
        break;
    case UIA_SET_CLOCK: {
        const int64_t DAY = 86400000;
        int64_t now = utc_now_ms(), t = now - now % DAY + (int64_t)a.arg * 1000;
        utc_set_ms(t); rtc_write_ms(t); s_clock_set = true;
        rtt_printf("clock set from the CLOCK menu\n");
        break; }
    case UIA_SAT_TRACK:
        if (a.arg == s_sat_track) { s_sat_track = -1; rtt_printf("sat: tracking off\n"); }
        else if (a.arg >= 0 && a.arg < SAT_N && s_sat[a.arg].valid) {
            scan_stop(&s_scan);
            s_sat_track = a.arg; s_set.mode = s_sat[a.arg].mode; s_set.freq_hz = s_sat_hz = s_sat[a.arg].freq_hz;
            rtt_printf("sat: tracking %s (%lu Hz nominal)\n", s_sat[a.arg].name, (unsigned long)s_sat[a.arg].freq_hz);
        }
        break;
    case UIA_LOG_ADD:
        log_now();
        break;
    case UIA_LOG_CLEAR: llog_clear(&s_log); break;
    case UIA_LOG_GO: {
        const llog_entry_t *e = llog_get(&s_log, a.arg);
        if (e) { scan_stop(&s_scan); s_set.freq_hz = e->hz; s_set.mode = e->mode; }
        break; }
    case UIA_SCAN_TOGGLE:
        if (s_scan.on) scan_stop(&s_scan); else scan_start(&s_scan, &s_set, board_millis());
        rtt_printf("scanner %s\n", s_scan.on ? "on" : "off");
        break;
    case UIA_SYNC_RDS:
        if (!clock_from_rds("tap in the RDS window")) rtt_printf("RDS: no recent clock time yet (a station sends it once a minute)\n");
        break;
    case UIA_SET_DATE: {                                   /* date from the CLOCK menu, time of day kept */
        const int64_t DAY = 86400000;
        int64_t now = utc_now_ms(), t = (int64_t)a.arg * DAY + now % DAY;
        utc_set_ms(t); rtc_write_ms(t); s_clock_set = true;
        rtt_printf("date set from the CLOCK menu\n");
        break; }
    case UIA_CLEAR_DECODES: break;
    case UIA_SAVE_NOW: save_settings("volume knob held"); break;
    default: break;
    }
}

/* SNR: strongest column in the receive passband over the median of the whole panorama */
static float snr_from_columns(const float *cols)
{
    static float tmp[SPEC_COLS];
    memcpy(tmp, cols, sizeof tmp);
    for (int i = 1; i < SPEC_COLS; ++i) {           /* insertion sort is fine for 480 once per frame */
        float v = tmp[i]; int j = i - 1;
        while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; }
        tmp[j + 1] = v;
    }
    float noise = tmp[SPEC_COLS / 2], sig = -200.0f;
    int x0 = s_spec.band_x0, x1 = s_spec.band_x1;
    if (x0 < 0 || x1 < 0) return 0.0f;
    if (x0 > x1) { int t = x0; x0 = x1; x1 = t; }
    for (int x = x0 < 0 ? 0 : x0; x <= x1 && x < SPEC_COLS; ++x) if (cols[x] > sig) sig = cols[x];
    float snr = sig - noise;
    return snr < 0 ? 0 : snr;
}

/* S-meter in dBm. NOT calibrated against a generator: passband dBFS minus the tuner
 * gain in use, plus a constant chosen so the bench noise floor (IF gain 30, 20 m,
 * owner's antenna) reads about S3. Stock subtracts the GR flags as here (front_gain_db). */
static float smeter_dbm(float dbfs)
{
    return dbfs - front_gain_db() - 45.0f;
}

#if COOEE_CNR
/* console "nrbench": the voice NR network (dsp/ap_cnr.c) on 200 hops (2 s) of noise and a
 * tone, timed per slice with the cycle counter. The audio interrupt keeps running, so the
 * smallest time of each slice is the clean figure; the mean includes preemption. */
static uint32_t nr_cyc(void) { return DWT->CYCCNT; }
static void nr_bench(void)
{
    ap_cnr_t *c = malloc(sizeof *c);
    if (!c || ap_cnr_init(c)) { rtt_printf("nrbench: no heap (%lu bytes)\n", (unsigned long)sizeof *c); free(c); return; }
    uint32_t mn[CNR_STEPS]; uint64_t tot = 0; uint32_t st = 1;
    for (int s = 0; s < CNR_STEPS; ++s) mn[s] = 0xFFFFFFFFu;
    float in[CNR_HOP], ph = 0.0f;
    const int H = 200;
    for (int h = 0; h < H; ++h) {
        for (int i = 0; i < CNR_HOP; ++i) {
            st = st * 1664525u + 1013904223u;
            ph += 0.3076f; if (ph > 6.2832f) ph -= 6.2832f;
            in[i] = 0.1f * sinf(ph) + 0.05f * ((float)(st >> 8) / 16777216.0f - 0.5f);
        }
        ap_cnr_begin(c, in);
        for (int s = 0; s < CNR_STEPS; ++s) {
            uint32_t c0 = DWT->CYCCNT;
            ap_cnr_work(c, 1);
            uint32_t dc = DWT->CYCCNT - c0;
            tot += dc; if (dc < mn[s]) mn[s] = dc;
        }
        wdg_kick();
    }
    float mhz = (float)clock_cpu_hz() / 1e6f;
    uint32_t sum = 0, big = 0;
    for (int s = 0; s < CNR_STEPS; ++s) { sum += mn[s]; if (mn[s] > big) big = mn[s]; }
    rtt_printf("nrbench: %s (%d int8 weights), per 10 ms hop: %.2f M cycles clean (%.1f %% of the CPU), mean %.2f M; largest slice %.2f ms\n  slices (k cycles):",
               CNR_MODEL_NAME, CNR_PARAMS_Q8, (double)(sum / 1e6f), (double)(sum * 100.0f / (mhz * 1e4f)),
               (double)((float)tot / H / 1e6f), (double)(big / mhz / 1000.0f));
    for (int s = 0; s < CNR_STEPS; ++s) rtt_printf(" %lu", (unsigned long)(mn[s] / 1000));
    rtt_printf("\n");
    uint32_t pt[6];
    ap_cnr_bench_parts(c, nr_cyc, pt);
    rtt_printf("  time slice parts (k cycles): t_ih %lu, t_hh %lu, t_fc %lu, GRU update %lu, layer norm %lu; t_ih matrix loop only %lu\n",
               (unsigned long)(pt[0] / 1000), (unsigned long)(pt[1] / 1000), (unsigned long)(pt[2] / 1000),
               (unsigned long)(pt[3] / 1000), (unsigned long)(pt[4] / 1000), (unsigned long)(pt[5] / 1000));
    free(c);
}
#endif

static void console_request(int rc, int32_t ra, int32_t ra2)
{
    switch (rc) {
    case CMD_GAIN:  s_set.rf_gain = (uint8_t)ra; s_backoff_db = 0; break;
    case CMD_LNA:   s_set.lna_gr = ra != 0; break;
    case CMD_MIXER: s_set.mix_gr = ra != 0; break;
    case CMD_ATT:   s_set.att_db = (uint8_t)ra; break;
    case CMD_TUNE:  s_set.freq_hz = (uint32_t)ra * 1000u; break;
    case CMD_CAT_FREQ: s_set.freq_hz = (uint32_t)ra; break;
    case CMD_CAT_MODE: {
        static const int8_t M[10] = { -1, DM_LSB, DM_USB, DM_CW, DM_NFM, DM_AM, DM_USB, DM_CW, -1, DM_USB };
        if (ra >= 0 && ra < 10 && M[ra] >= 0) s_set.mode = (uint8_t)M[ra];
        break; }
    case CMD_CAT_AF: s_set.volume = (uint8_t)(ra / 4 > 63 ? 63 : ra / 4); break;
    case CMD_TONE:  s_tone = ra != 0; rtt_printf("tone %s (1 kHz, -6 dBFS)\n", ra ? "on" : "off"); break;
    case CMD_SPK:   board_speaker(ra != 0); rtt_printf("PE1 speaker enable %s\n", ra ? "high" : "low"); break;
    case CMD_CODEC: codec_write((uint8_t)ra, (uint16_t)ra2); rtt_printf("codec R%ld = 0x%03lx\n", (long)ra, (long)ra2); break;
    case CMD_UTC: {
        const int64_t DAY = 86400000;
        int64_t now = utc_now_ms(), t = now - now % DAY + ra;
        if (t - now >  DAY / 2) t -= DAY;
        if (now - t >  DAY / 2) t += DAY;
        if (t < 0) t += DAY;
        utc_set_ms(t); s_clock_set = true;     /* applied at the next 1 kHz tick: write t, not utc_now_ms() */
        bool r = rtc_write_ms(t);
        rtt_printf("clock set from host (was %+ld ms off)%s\n", (long)(now - t), r ? ", RTC updated" : ", no RTC");
        break; }
    case CMD_PRESEL: fe_force_lf((uint8_t)ra); rtt_printf("preselector forced to 0x%02lx\n", (long)ra); break;
#if COOEE_CNR
    case CMD_NRBENCH: nr_bench(); rtt_printf("> "); return;
#endif
    case CMD_STATUS:
        rtt_printf("stack: %lu of %lu bytes used at most\n", (unsigned long)fault_stack_used(), (unsigned long)fault_stack_size());
        { struct mallinfo mi = mallinfo();
          rtt_printf("heap: %lu bytes in use, %lu free (%lu in the arena + %lu never claimed)\n", (unsigned long)mi.uordblks,
                     (unsigned long)(mi.fordblks + heap_unclaimed()), (unsigned long)mi.fordblks, (unsigned long)heap_unclaimed()); }
        rtt_printf("autosave: changed_at %lu now %lu, set!=hw %d, set!=saved %d\n", (unsigned long)s_changed_at,
                   (unsigned long)board_millis(), memcmp(&s_set, &s_hw, sizeof s_set) != 0, memcmp(&s_set, &s_saved, sizeof s_set) != 0);
        rtt_printf("%s\n%s\n%s\nsettings record %u bytes, %s\nbattery raw %u (%lu mV), RTC %s\n> ", clock_report(), s_boot_fram, s_boot_clock,
                   (unsigned)sizeof(settings_t), memcmp(&s_set, &s_saved, sizeof s_set) ? "unsaved changes" : "saved",
                   battery_adc_read(), (unsigned long)battery_mv(battery_adc_read()), rtc_ok() ? "running" : "off");
        return;
    case CMD_SAVE: save_settings("console"); rtt_printf("> "); return;
    case CMD_FRAMSCAN:
        for (uint32_t blk = 0; blk < 32; ++blk) {
            uint8_t b[64]; int last = -1, nz = 0, nf = 0;
            for (uint32_t o = 0; o < 1024; o += 64) {
                fram_read((uint16_t)(blk * 1024 + o), b, 64);
                for (int i = 0; i < 64; ++i) { if (b[i] != 0) nz++; if (b[i] != 0xff) { nf++; } if (b[i] != 0 && b[i] != 0xff) last = (int)(o + i); }
            }
            rtt_printf("fram %04lx: %s nonzero %d non-ff %d last-mixed +%d\n", (unsigned long)blk * 1024,
                       nz == 0 ? "all 00" : nf == 0 ? "all ff" : "used  ", nz, nf, last);
        }
        rtt_printf("> ");
        return;
    case CMD_FRAM: {
        uint8_t b[32]; bool ok = fram_read((uint16_t)ra, b, sizeof b);
        rtt_printf("fram %04lx:", (long)ra);
        for (int i = 0; i < 32; ++i) rtt_printf(" %02x", b[i]);
        rtt_printf("%s\n> ", ok ? "" : " (bus error)");
        return; }
    case CMD_MODE: { static const uint8_t M[7] = { DM_AM, DM_USB, DM_LSB, DM_NFM, DM_WFM, DM_CW, DM_SAM }; s_set.mode = M[ra]; break; }
    case CMD_DEC:  s_set.decoder = (uint8_t)ra; break;
    case CMD_LRPT_SIM:
        if (ra < 0) { if (s_demo) { lrpt_demo_stop(s_demo); s_demo = NULL; } wiq_take_again(); rtt_printf("lrpt sim: stopped\n> "); return; }
        if (s_set.decoder != DEC_LRPT || !s_lrpt) { rtt_printf("lrpt sim: choose the LRPT decoder first (dec lrpt)\n> "); return; }
        if (s_demo) { lrpt_demo_stop(s_demo); s_demo = NULL; }
        {   static const lrpt_img_cbs_t cbs = { lrpt_on_mcu, lrpt_on_time };
            lrpt_rx_init(s_lrpt, &cbs, NULL, !s_set.lrpt_qpsk);
            lrpt_clear_img(); s_lr_top = 0; s_lr_maxrow = 0; s_lr_pass = 0; }
        wiq_give_back();
        s_demo = lrpt_demo_start(ra, 2750);
        if (!s_demo) { struct mallinfo mi = mallinfo(); rtt_printf("lrpt sim: no memory (%lu in use, %lu free)\n> ", (unsigned long)mi.uordblks, (unsigned long)(mi.fordblks + heap_unclaimed())); wiq_take_again(); return; }
        s_demo_t = board_millis(); s_demo_due = 0; s_demo_say = s_demo_t;
        if (s_demo) rtt_printf("lrpt sim: sending the test card (Es/N0 %d dB, +2750 Hz, about 30 s)\n> ", (int)ra);
        else rtt_printf("lrpt sim: no memory\n> ");
        return;
    case CMD_MYCALL: {
        uint32_t a[2] = { (uint32_t)ra, (uint32_t)ra2 };
        memset(s_set.mycall, 0, sizeof s_set.mycall);
        for (int i = 0; i < 8; ++i) s_set.mycall[i] = (char)(a[i / 4] >> (8 * (i % 4)));
        rtt_printf("mycall %s (FT8/FT4 a-priori)\n", s_set.mycall);
        break; }
    case CMD_QTH: {
        const uint32_t a[2] = { (uint32_t)ra, (uint32_t)ra2 };
        char q[9] = {0};
        for (int i = 0; i < 8; ++i) q[i] = (char)(a[i / 4] >> (8 * (i % 4)));
        double la, lo;
        if (geo_locator_to_latlon(q, &la, &lo)) {
            memset(s_set.qth, 0, sizeof s_set.qth);
            memcpy(s_set.qth, q, 8);
            rtt_printf("qth %s = %.4f %.4f (balloon distance/bearing from here)\n", s_set.qth, la, lo);
        } else rtt_printf("qth: '%s' is not a 4, 6 or 8 character locator\n", q);
        break; }
    case CMD_SFI:
        if (ra == 0) { rtt_printf("sfi %d (solar flux for the BAND propagation tiles)\n> ", (int)s_set.sfi); return; }
        s_set.sfi = (uint16_t)ra;
        rtt_printf("sfi %d\n", (int)ra);
        apply_settings();
        break;
    case CMD_TZ:
        if (ra == 100) { rtt_printf("tz %+d h from UTC (display only)\n> ", (int)s_set.tz_h); return; }
        s_set.tz_h = (int8_t)ra;
        rtt_printf("tz %+d h: the on-screen clock now shows UTC%+d (internal clock and decoders stay UTC)\n", (int)ra, (int)ra);
        ui_full_redraw();
        apply_settings();                     /* marks the settings changed: autosave */
        rtt_printf("> ");
        return;
    case CMD_SAT: {
        static const uint8_t SM[7] = { DM_AM, DM_USB, DM_LSB, DM_NFM, DM_WFM, DM_CW, DM_SAM };
        const int n = (int)(ra & 0xff) - 1, m = (int)((ra >> 8) & 0xff) - 1;
        if (n < 0) { sat_list(); return; }
        if (n >= SAT_N) break;
        if (m < 0) { memset(&s_sat[n], 0, sizeof s_sat[n]); if (s_sat_track == n) s_sat_track = -1; rtt_printf("sat %d cleared\n", n + 1); }
        else if (m < 7) {
            memset(&s_sat[n], 0, sizeof s_sat[n]);                        /* a new satellite: its TLE lines follow */
            snprintf(s_sat[n].name, sizeof s_sat[n].name, "%s", g_con_text);
            s_sat[n].freq_hz = (uint32_t)ra2; s_sat[n].mode = SM[m];
            rtt_printf("sat %d %s %lu Hz %s: send its TLE lines\n", n + 1, s_sat[n].name, (unsigned long)ra2, ui_mode_name(s_sat[n].mode));
        }
        sat_save();
        break; }
    case CMD_TLE: {
        const int n = (int)(ra & 0xff) - 1, ln = (int)((ra >> 8) & 0xff);
        if (n < 0 || n >= SAT_N) break;
        if (!s_sat[n].name[0]) { rtt_printf("tle: define the satellite first (sat N NAME HZ MODE)\n"); break; }
        const bool ok = ln == 1 ? sat_tle1(&s_sat[n], g_con_text) : sat_tle2(&s_sat[n], g_con_text);
        rtt_printf("tle %d line %d: %s%s\n", n + 1, ln, ok ? "ok" : "REJECTED (checksum or values)", s_sat[n].valid ? " - satellite ready" : "");
        if (ok) sat_save();
        break; }
    case CMD_MEM: {
        static const uint8_t M[7] = { DM_AM, DM_USB, DM_LSB, DM_NFM, DM_WFM, DM_CW, DM_SAM };
        int n = (int)(ra & 0xff) - 1, m = (int)((ra >> 8) & 0xff) - 1;
        if (n < 0 || n >= (int)SET_NMEM || m >= 7) break;
        mem_cell_t *c = &s_set.mem[n];
        if (m < 0) { memset(c, 0, sizeof *c); rtt_printf("memory M%d cleared\n", n + 1); }
        else {
            c->used = 1; c->freq_hz = (uint32_t)ra2; c->mode = M[m];
            c->bw_lo = s_set.bw_lo[c->mode]; c->bw_hi = s_set.bw_hi[c->mode];
            rtt_printf("memory M%d (page %d) = %lu Hz %s\n", n + 1, n / 10 + 1, (unsigned long)c->freq_hz, ui_mode_name(c->mode));
        }
        ui_full_redraw();
        apply_settings();                     /* marks the settings changed: autosave */
        rtt_printf("> ");
        return; }
    case CMD_PREAMP: s_set.preamp = ra != 0; break;
    case CMD_OUT:    s_set.out = (uint8_t)ra; break;
    default: break;
    }
    apply_settings();
    if (rc == CMD_CAT_FREQ || rc == CMD_CAT_MODE || rc == CMD_CAT_AF) return;     /* CAT: no console echo */
    if (rc == CMD_TONE || rc == CMD_SPK || rc == CMD_CODEC || rc == CMD_UTC || rc == CMD_PRESEL) rtt_printf("> ");
    else rtt_printf("set: dial %lu Hz %s, IF gain %u dB, LNA/MIX1 GR %s, MIX/MIX2 GR %s, preamp %s, att %u dB\n> ",
                    (unsigned long)s_set.freq_hz, ui_mode_name(s_set.mode), s_set.rf_gain, s_set.lna_gr ? "on" : "off",
                    s_set.mix_gr ? "on" : "off", s_set.preamp ? "on" : "off", s_set.att_db);
}

int main(void)
{
    {   /* ITCM working buffers (linker .itcm_bss, NOLOAD): zero them like .bss */
        extern uint32_t _sitcm[], _eitcm[];
        for (volatile uint32_t *p = _sitcm; p < _eitcm; ++p) *p = 0;
    }
    dfu_boot_check();                 /* stock: volume-encoder button held at power-on -> USB DFU */
    clock_init();
    mpu_cache_init();
    board_init();
    utc_init(0);
    rtt_printf("\nGalena SDR v" GALENA_VERSION " %s - CPU %lu MHz, SAI Fs %lu Hz\n", FW_GIT_REV,
               (unsigned long)(clock_cpu_hz() / 1000000u), (unsigned long)HAL_SAI_FS_HZ);
    rtt_printf("%s\n", clock_report());
    rtt_printf("%s\n", fault_report());
    rtt_printf("boot: DFU check read PA1 %s (0 = knob held)\n", dfu_boot_pa1_reads());
    if (board_off_report()) rtt_printf("%s\n", board_off_report());

    /* clock from the RTC (stock keeps it on LSE + backup battery) */
    bool rtc = rtc_start();
    int64_t t_rtc;
    if (rtc && rtc_read_ms(&t_rtc)) { utc_set_ms(t_rtc); s_clock_set = true; snprintf(s_boot_clock, sizeof s_boot_clock, "clock: from RTC"); }
    else snprintf(s_boot_clock, sizeof s_boot_clock, "clock: %s (set it with make settime or the CLOCK menu)", rtc ? "RTC not set yet" : "no LSE crystal / RTC");
    rtt_printf("%s\n", s_boot_clock);

    /* settings from FRAM */
    bool fram = fram_init();
    set_load_t ld = fram ? settings_load(&s_set, fram_rd) : SET_IO_ERROR;
    if (fram) sat_load();
    s_save_ok = fram && (ld == SET_LOADED || ld == SET_BLANK || ld == SET_BAD_CRC);
    snprintf(s_boot_fram, sizeof s_boot_fram, "settings: FRAM id %08lx, %s%s", fram ? (unsigned long)fram_id() : 0ul,
               ld == SET_LOADED ? "loaded" : ld == SET_BLANK ? "area blank, defaults" : ld == SET_FOREIGN ? "area holds other data, defaults, saving OFF" :
               ld == SET_BAD_CRC ? "record damaged, defaults" : "FRAM not answering, defaults", s_save_ok ? "" : " (not saving)");
    rtt_printf("%s\n", s_boot_fram);
    if (ld != SET_LOADED) settings_defaults(&s_set);
    /* safe boot: after a crash or hang, start with the decoder off so a state that
     * hangs at start-up cannot lock the radio in a reset loop (not saved) */
    if (fault_last_crashed() && (s_set.decoder != DEC_OFF || s_set.usb_audio)) {
        rtt_printf("safe boot after a crash/hang: decoder %u and USB audio off for this boot\n", s_set.decoder);
        s_set.decoder = DEC_OFF;
        s_set.usb_audio = 0;
    }
    memset(&s_hw, 0, sizeof s_hw);
    s_saved = s_set;

    usb_audio_boot_check();
    bool usba_test = g_usb_audio;
    if (s_set.usb_audio) usb_audio_enable();
    usb_init();
    if (usba_test) rtt_printf("USB audio TEST BOOT: 16 kHz audio + 160 kHz I/Q, watchdog on; any reset reverts\n");
    else if (g_usb_audio) rtt_printf("USB audio: on (HARD menu); 16 kHz audio + 160 kHz I/Q\n");

    lcd_bus_init();
    ili9488_init();
    gfx_init();
    ui_splash_show();                 /* drawn before the backlight comes on */
    uint32_t splash_at = board_millis();
    bool splash = true;
    lcd_backlight(s_set.bright_max);
    spec_init(&s_spec);
    spec_fft_init();
    touch_bus_init();
    uint8_t tid = ft6x36_init();
    rtt_printf("touch controller: %s (id 0x%02x)\n", tid ? "FT6x36 found" : "NOT FOUND", tid);

    fe_init();
    msi001_init();
    for (int i = 0; i < 160; ++i) s_tone_tab[i] = (int16_t)(16384.0f * sinf(6.2831853f * (float)i / 160.0f));
    rx_init(&s_rx);
    aout_init(&s_aout);
    s_aout.agc_bypass = 1;
    nb_init(&s_nb);
    if (audio_proc_init(&s_ap) != 0) rtt_printf("audio_proc: init FAILED (NR off)\n");
    input_init(s_set.enc1_rev, s_set.enc2_rev);

    sonde_iq_init(&s_siq, NULL, 0);   /* the 32 kHz I/Q taps: filter + NCO (no ring until a decoder needs one) */
    sonde_iq_init(&s_siq2, NULL, 0);
    wide_iq_init(&s_wiq, NULL, 0);
    sai_dma_start();                  /* stock order: DMA + SAI first (MCLK running) ... */
    board_delay_ms(10);
    codec_init();                     /* ... then the codec */
    board_delay_ms(300);
    ts_init();
    s_hw_valid = false;
    apply_settings();
    board_speaker(true);
    s_running = true;
    stack_paint();
    wdg_start();
    rtt_printf("tune dial %lu Hz %s\n", (unsigned long)s_set.freq_hz, ui_mode_name(s_set.mode));

    s_st.batt_pct = -1;
    s_st.rds.ecc = -1;
    s_st.now_ms = board_millis();
    s_st.utc_ms = utc_now_ms();
    s_st.clock_set = s_clock_set;
    ui_init(&s_set, &s_st, &s_spec);
    clock_warning(s_set.decoder);                    /* ui_init() cleared what start_decoder() put up */

    uint32_t rd = 0, last_report = 0, last_spec = 0, last_status = 0, last_touch = 0, last_input = 0, last_batt = 0;
    uint32_t last_activity = board_millis(), wf_skip = 0, pwr_down_at = 0;
    bool lcd_off = false, pwr_prev = input_power_button();
    touch_t tp = {0};
    button_t btn = {0}, btn_vol = {0}, btn_both = {0};
    static float buf[1024];
    for (;;) {
        uint32_t now_ms = board_millis();
        s_st.now_ms = now_ms;

        /* decoder ring -> active decoder */
        uint32_t seq, w; int64_t w_utc;
        do { seq = s_dw_seq; w = s_dw; w_utc = s_dw_utc; } while (seq != s_dw_seq || (seq & 1u));
        if (w - rd > DRING) rd = w - DRING;
        uint32_t avail = w - rd;
        if (avail) {
            uint32_t n = avail > 1024 ? 1024 : avail;
            for (uint32_t i = 0; i < n; ++i) buf[i] = s_dring[(rd + i) % DRING];
            int64_t t0 = w_utc - (int64_t)(w - rd) * 1000 / RX_FS_OUT;
            if (s_set.decoder == DEC_FT8 || s_set.decoder == DEC_FT4) ftx_rx_push(buf, n, t0);
            else if (s_set.decoder == DEC_CW) cw_rx_push(&s_cw, buf, n);
            else if (s_set.decoder == DEC_RTTY) {
                rtty_rx_push(&s_rtty, buf, n);
                static float rcols[RSC_COLS];                 /* the tuning scope: audio around mark and space */
                static const float SH[] = { 85, 170, 425, 450, 850 };
                if (s_rscope && rtty_scope_push(s_rscope, buf, (int)n, (float)RX_FS_OUT, RTTY_CENTRE_HZ, rtty_view_span(SH[s_set.rtty_shift_i]), rcols)) {
                    spec_push(&s_spec, rcols); ui_spectrum_updated();
                }
            }
            else if (s_set.decoder == DEC_NAVTEX) navtex_rx_push(&s_navtex, buf, n);
            else if (s_set.decoder == DEC_WEFAX && s_wefax) wefax_rx_push(s_wefax, buf, n);
            else if (s_set.decoder == DEC_WSPR) wspr_rx_push(buf, n, t0);
            else if (s_set.decoder == DEC_HORUS && s_horus) horus_rx_push(s_horus, buf, n);
            else if (s_set.decoder == DEC_SSTV && s_sstv) sstv_rx_push(s_sstv, buf, n);
            else if (s_set.decoder == DEC_APRS && s_aprs) aprs_rx_push(s_aprs, buf, n);
            rd += n;
        }
        if (s_siq_ring) {                                /* 32 kHz I/Q decoders */
            static sonde_iq_sample_t sb[512];
            size_t k;
            for (int lim = 0; lim < 16 && (k = sonde_iq_read(&s_siq, sb, 512)) > 0; ++lim) {
                if (s_rs41) rs41_rx_process(s_rs41, (const int16_t *)sb, k);
                if (s_pocsag) pocsag_rx_process(s_pocsag, (const int16_t *)sb, k);
                if (s_ais[0]) ais_rx_process(s_ais[0], (const int16_t *)sb, k);
            }
            if (s_siq2_ring && s_ais[1])                 /* AIS channel B */
                for (int lim = 0; lim < 16 && (k = sonde_iq_read(&s_siq2, sb, 512)) > 0; ++lim)
                    ais_rx_process(s_ais[1], (const int16_t *)sb, k);
        }
        if ((s_mesh || s_lrpt) && s_wiq_ring) {         /* 160 kHz I/Q: drain the ring (102 ms deep) */
            __attribute__((section(".axisram"))) static int16_t wb[2 * 1024];
            size_t k;
            const uint32_t t0 = board_millis();
            for (int lim = 0; lim < 24 && (k = wide_iq_read(&s_wiq, wb, 1024)) > 0; ++lim) {
                if (s_mesh) mesh_rx_process(s_mesh, wb, k);
                else if (!s_demo) {                       /* (with `lrpt sim` the radio's samples are dropped) */
                    lrpt_rx_push_iq(s_lrpt, wb, (int)k);
                    if (board_millis() - t0 >= 8u) break;     /* leave the screen and the touch their turn: the ring drops samples if we are slow */
                }
            }
        }
        if (s_lrpt && s_demo) {                         /* synthetic signal, produced in real time (160 samples per ms) */
            __attribute__((section(".axisram"))) static int16_t db[2 * 512];
            const uint32_t now = board_millis();
            uint32_t el = now - s_demo_t; s_demo_t = now;
            if (el > 100u) el = 100u;
            s_demo_due += el * 160u;
            while (s_demo_due >= 512u && board_millis() - now < 8u) {
                lrpt_demo_read(s_demo, db, 512); lrpt_rx_push_iq(s_lrpt, db, 512); s_demo_due -= 512u;
            }
            if (s_demo_due > 160u * 200u) s_demo_due = 0;                    /* cannot keep up: do not pile up */
            if (now - s_demo_say >= 5000u) { s_demo_say = now; rtt_printf("lrpt sim: %d%% of the picture sent\n", lrpt_demo_percent(s_demo)); }
        }
        if ((s_set.decoder == DEC_FT8 || s_set.decoder == DEC_FT4) && ftx_rx_decode_pending()) {
            s_st.decoder_busy = true; ui_draw();
            uint32_t c0 = board_millis();
            int k = ftx_rx_decode(on_decode, NULL, (float)s_set.min_snr);
            /* Clock never set (no RTC battery, nothing from the PC / CLOCK menu / RDS): its seconds are unknown,
             * and FT8/FT4 only decode within ~2 s of the right time. Walk the clock 3 s (FT4 1.5 s) on after
             * every empty slot until something decodes: at most 5 slots (75 s). The hour then stays wrong
             * until make settime / the CLOCK menu / an RDS clock time; FT8 does not need it. */
            if (!s_clock_set) {
                if (k == 0) {
                    const int64_t step = s_set.decoder == DEC_FT4 ? 1500 : 3000;
                    utc_set_ms(utc_now_ms() + step);
                } else {
                    s_clock_set = true;
                    rtt_printf("clock: FT8/FT4 time found by scanning; hour and date still need settime, the CLOCK menu or RDS\n");
                }
            }
            int32_t corr = ts_end_slot();
            if (k >= TS_MIN_DECODES && ts_state() == TS_LOCKED && corr == 0) rtc_from_timesync();   /* locked on this slot */
            s_st.decoder_busy = false;
            rtt_printf("-- %d decodes in %lu ms, time sync %s, correction %+ld ms\n", k,
                       (unsigned long)(board_millis() - c0),
                       ts_state() == TS_LOCKED ? "LOCKED" : ts_state() == TS_ACQUIRING ? "acquiring" : "unsynced",
                       (long)corr);
        }

        if (s_set.decoder == DEC_WSPR && wspr_rx_decode_pending()) {
            s_st.decoder_busy = true; ui_draw();
            uint32_t c0 = board_millis();
            wdg_kick();
            int k = wspr_rx_decode(on_wspr, NULL, (float)s_set.min_snr);
            s_st.decoder_busy = false;
            rtt_printf("-- WSPR: %d decodes in %lu ms\n", k, (unsigned long)(board_millis() - c0));
        }

        /* panorama (~10 fps; "WTF delay" skips waterfall rows) */
        if (s_snap_ready) {
            static float cols[SPEC_COLS];
            spec_fft_columns(s_snap, s_rx.iq_swap, s_rx.q_invert, s_set.zoom, (float)((int64_t)s_set.freq_hz - (int64_t)s_real_lo), cols);
            s_snap_ready = false;
            if (s_set.decoder != DEC_RTTY && wf_skip++ >= s_set.wtf_delay) { spec_push(&s_spec, cols); wf_skip = 0; ui_spectrum_updated(); }
            s_st.snr_db = snr_from_columns(cols);
        }
        /* panorama request: 10 fps; ECO 5 fps, MAX ECO 2.5 fps; none while the screen is dimmed (nobody is looking) */
        /* EMI reduction: with nobody touching the radio (2 s) the panorama is asked for, and the screen redrawn, less often */
        const bool emi_idle = s_set.emi_mode && (int32_t)(now_ms - last_activity) >= 2000;
        uint32_t spec_ms = s_pm_eff == 2 ? 400u : s_pm_eff == 1 ? 200u : 100u;
        if (emi_idle) { const uint32_t e = s_set.emi_mode == 2 ? 1000u : 400u; if (e > spec_ms) spec_ms = e; }
        if (now_ms - last_spec >= spec_ms) {
            last_spec = now_ms;
            if (!(s_pm_eff && s_screen_dim)) s_snap_req = true;
        }

        /* status values */
        if (now_ms - last_status >= 250) {
            last_status = now_ms;
            if (s_lrpt) lrpt_status();
            if (s_sstv) {
                sstv_rx_status_t q; sstv_rx_get_status(s_sstv, &q);
                char t[32];
                if (q.state == SSTV_RECEIVING) snprintf(t, sizeof t, "line %d of %d", q.line, q.height);
                else snprintf(t, sizeof t, "waiting for VIS/sync");
                ui_sstv_text(2, t);
                snprintf(t, sizeof t, "offset %+.0f Hz  sync %.0f%%", (double)q.foff_hz, (double)(q.sync_q * 100.0f));
                ui_sstv_text(3, t);
                snprintf(t, sizeof t, "slant %+.0f ppm", (double)q.clock_ppm);
                ui_sstv_text(4, t);
                snprintf(t, sizeof t, "pictures %lu", (unsigned long)q.images_complete);
                ui_sstv_text(7, t);
            }
            s_st.utc_ms = utc_now_ms();
            s_st.clock_set = s_clock_set;
            s_st.sync_state = (int)ts_state();
            __disable_irq(); float lvl = rx_take_level_db(&s_rx); __enable_irq();
            s_st.smeter_dbm = smeter_dbm(lvl);
            s_level_dbfs = lvl;
            /* overload protection: >0.05 % clipped samples in 250 ms -> -3 dB; recover +3 dB
             * after 3 s with the peak below -9 dBFS (IQ peak tracked by the 5 s report) */
            {
                static uint32_t calm_since, clip_prev;
                uint32_t clips = s_clip_count - clip_prev; clip_prev = s_clip_count;
                float pk = s_pk250; s_pk250 = 0.0f;
                int old = s_backoff_db;
                if (s_set.ovl_manual) {                                              /* MANUAL: the user sets RF GAIN; only say it clips */
                    s_backoff_db = 0;
                    static uint32_t warn_at;
                    if (clips > 40u && now_ms - warn_at > 5000u) { warn_at = now_ms; rtt_printf("overload: the codec clips (%lu samples), lower RF GAIN\n", (unsigned long)clips); }
                } else if (clips > 40u && eff_gain() > 0) { s_backoff_db += 3; calm_since = now_ms; }
                else if (clips == 0 && pk <= 0.25f && s_backoff_db > 0) {
                    if (now_ms - calm_since > 3000u) { s_backoff_db -= 3; if (s_backoff_db < 0) s_backoff_db = 0; calm_since = now_ms; }
                } else if (clips || pk > 0.25f) calm_since = now_ms;   /* recover only with 12 dB headroom */
                if (s_backoff_db != old) {
                    retune(); apply_audio();
                    rtt_printf("overload: IF gain %d dB (set %u, back-off %d)\n", eff_gain(), s_set.rf_gain, s_backoff_db);
                }
            }
            s_st.agc_gain_db = audio_proc_agc_db(&s_ap);
            s_st.squelch_open = audio_proc_open(&s_ap);
            s_st.stereo = s_set.mode == DM_WFM && rx_stereo_pilot(&s_rx);
            if (s_set.mode == DM_WFM && rds_synced(rx_rds(&s_rx))) {
                snprintf(s_st.rds_ps, sizeof s_st.rds_ps, "%s", rds_ps(rx_rds(&s_rx)));
                snprintf(s_st.rds_rt, sizeof s_st.rds_rt, "%s", rds_rt(rx_rds(&s_rx)));
            } else s_st.rds_ps[0] = s_st.rds_rt[0] = 0;
            /* everything the RDS window shows (the decoder updates it from the audio interrupt:
             * a torn character at worst, as for PS/RT above) */
            if (s_set.mode == DM_WFM) {
                const rds_t *r = rx_rds(&s_rx);
                ui_rds_t *u = &s_st.rds;
                u->sync = rds_synced(r) != 0;
                u->quality = u->sync ? (uint8_t)((32 - __builtin_popcount(r->bad_hist)) * 100 / 32) : 0;
                u->pi = r->pi; u->pty = r->pty; u->tp = r->tp; u->ta = r->ta; u->ms = r->ms;
                u->ecc = r->has_ecc ? (int16_t)r->ecc : -1;
                memcpy(u->ps, r->ps, sizeof u->ps); u->ps[sizeof u->ps - 1] = 0;
                memcpy(u->rt, r->rt, sizeof u->rt); u->rt[sizeof u->rt - 1] = 0;
                u->naf = r->naf > sizeof u->af ? (uint8_t)sizeof u->af : r->naf;
                memcpy(u->af, r->af, u->naf);
                u->ct_valid = r->ct_valid != 0; u->ct_h = r->ct_h; u->ct_m = r->ct_m;
                u->ct_off = r->ct_off; u->ct_mjd = r->ct_mjd;
                if (r->ct_valid && r->ct_seq != s_ct_seen_seq) {        /* a new 4A group: the minute has just started */
                    s_ct_seen_seq = r->ct_seq;
                    s_ct_utc_ms = rds_ct_utc_ms(r->ct_mjd, r->ct_h, r->ct_m);
                    s_ct_t0_ms = board_millis(); s_ct_have = true;
                    if (!s_clock_set) clock_from_rds("clock was not set");     /* automatic only when nothing set it */
                }
            } else {
                memset(&s_st.rds, 0, sizeof s_st.rds);
                s_st.rds.ecc = -1;
            }
            s_st.dirty_settings = memcmp(&s_set, &s_saved, sizeof s_set) != 0;
            static const int TSM[DM_COUNT] = { 5, 1, 2, 4, 4, 3, 5 };
            int sm = (int)((s_st.smeter_dbm + 127.0f) / 94.0f * 30.0f);
            usb_cat_publish(s_set.freq_hz, TSM[s_set.mode], sm < 0 ? 0 : sm > 30 ? 30 : sm, s_set.volume * 4);
        }
        /* the cell is read 4 times a second. The voltage next to the icon is a ~0.5 s average (it used to
         * be 4 s and looked frozen); the percentage keeps its slow average (the audio load moves the
         * voltage by tens of mV) but takes the charge drop off while charging. charger.c decides whether
         * a charger is plugged in. */
        if (now_ms - last_batt >= 250 || !last_batt) {
            last_batt = now_ms | 1u;
            static batt_avg_t avg_pct;
            static charger_t chg;
            static unsigned batt_tick;
            uint16_t raw = battery_adc_read();
            static uint8_t bad_reads;
            if (raw == 0xffff) {                          /* one failed read keeps the last value; 8 in a row = no battery reading */
                if (++bad_reads >= 8) { s_st.batt_pct = -1; s_st.batt_mv = 0; s_st.charging = s_st.batt_full = false; }
            } else {
                bad_reads = 0;
                const uint32_t mv = battery_mv(raw);
                const bool was = chg.charging, wasf = chg.full;
                s_st.batt_mv = (uint16_t)charger_update(&chg, mv, usb_host_active(), now_ms);
                s_st.charging = chg.charging; s_st.batt_full = chg.full;
                if (chg.charging != was || chg.full != wasf)
                    rtt_printf("battery: %s (%u mV, USB host %s)\n", chg.full ? "charged" : chg.charging ? "charging" : "on battery",
                               (unsigned)s_st.batt_mv, usb_host_active() ? "awake" : "none");
                if (batt_tick++ % 20 == 0 || chg.charging != was || chg.full != wasf)
                    s_st.batt_pct = batt_pct_from_mv(batt_avg_push(&avg_pct, charger_gauge_mv(&chg)));
            }
            /* low battery: 15 % -> blink + ECO, 5 % -> blink + MAX ECO; leaves again 3 % higher (no flapping) */
            {
                const int pc = s_st.batt_pct;
                uint8_t lo = s_st.batt_low;
                if (!s_set.batt_warn || pc < 0 || s_st.charging) lo = 0;
                else {
                    if (lo == 0 && pc <= 15) lo = 1;
                    if (lo < 2 && pc <= 5) lo = 2;
                    if (lo == 2 && pc > 8) lo = 1;
                    if (lo == 1 && pc > 18) lo = 0;
                }
                if (lo != s_st.batt_low) {
                    s_st.batt_low = lo;
                    rtt_printf("battery: %s (%d %%)\n", lo == 2 ? "CRITICAL, MAX ECO" : lo == 1 ? "LOW, ECO" : "ok again", pc);
                }
                s_pm_eff = s_set.power_mode > lo ? s_set.power_mode : lo;
            }
        }

        /* console + CAT requests */
        int rc; int32_t ra, ra2;
        while (usb_take_request(&rc, &ra, &ra2)) console_request(rc, ra, ra2);

        /* knobs (20 ms) */
        if (now_ms - last_input >= 20) {
            last_input = now_ms;
            int32_t d = input_take(&g_enc_tune), v = input_take(&g_enc_vol);
            if (d || v) { do_action(ui_encoders((int)d, (int)v)); last_activity = now_ms; }
            /* knob buttons: ADC ladder on PA1, 1 = tuning, 2 = volume, 3 = both (bench) */
            uint16_t kadc = knob_adc_read();
            int kc = knob_code(kadc);
            static int kc_prev; static bool both_seen;
            if (kc != kc_prev) { rtt_printf("knob: adc %u -> code %d\n", kadc, kc); kc_prev = kc; last_activity = now_ms; }
            if (kc == 3) both_seen = true;
            btn_event_t ev  = btn_update(&btn, kc == 1, now_ms);
            btn_event_t evv = btn_update(&btn_vol, kc == 2, now_ms);
            btn_event_t evb = btn_update(&btn_both, kc == 3, now_ms);
            if (both_seen) { ev = evv = BTN_NONE; if (kc == 0 && !btn.stable && !btn_vol.stable && !btn_both.stable) both_seen = false; }
            if (ev)  do_action(ui_knob_button(1, ev == BTN_SHORT ? UIB_SHORT : UIB_LONG));
            if (evv) do_action(ui_knob_button(2, evv == BTN_SHORT ? UIB_SHORT : UIB_LONG));
            if (evb == BTN_LONG) do_action(ui_knob_button(3, UIB_LONG));

            /* power button PC13 (high = pressed): hold 1.5 s = save + power off (stock:
             * long press until the display goes out); short press = display on/off */
            bool pwr = input_power_button();
            if (pwr && !pwr_prev) pwr_down_at = now_ms | 1u;       /* | 1: never 0. The tests below use a signed difference: when now_ms is even this value is 1 ms in the future */
            if (pwr && pwr_down_at && (int32_t)(now_ms - pwr_down_at) >= 1500 && s_set.power_hold == 1) {
                deep_sleep();
                now_ms = board_millis(); pwr_down_at = 0; pwr_prev = false; lcd_off = false; last_activity = now_ms;
                ui_splash_show(); splash = true; splash_at = now_ms;
                lcd_backlight(s_set.bright_max);
                continue;
            }
            if (pwr && pwr_down_at && (int32_t)(now_ms - pwr_down_at) >= 1500) {
                rtt_printf("power: off (settings saved first)\n");
                save_settings("power off");
                lcd_backlight(0); ili9488_sleep(true);
                board_delay_ms(50);
                board_power_off();
            }
            if (!pwr && pwr_prev && pwr_down_at) {
                lcd_off = !lcd_off; pwr_down_at = 0;
                if (!lcd_off) { ui_splash_show(); splash = true; splash_at = now_ms; last_activity = now_ms; }
                lcd_backlight(lcd_off ? 0 : s_set.bright_max);
            }
            pwr_prev = pwr;
        }

        /* touch (20 ms) */
        if (tid && now_ms - last_touch >= 20) {
            last_touch = now_ms;
            static int up_polls, held; static bool was_down;
            bool raw = ft6x36_poll(&tp);
            up_polls = raw ? 0 : up_polls + 1;
            /* ghost-touch filter: a contact reaches the UI only after it has lasted need polls (20 ms each);
             * the indicator row (AGC, NB, NR...) asks for 3 more, since that is where ghosts do the most harm */
            if (raw) held++; else {
                if (held > 0 && !was_down && s_set.touch_filter) rtt_printf("touch ignored: %d ms\n", held * 20);
                held = 0;
            }
            int need = s_set.touch_filter ? 1 + s_set.touch_filter : 0;
            if (raw && tp.y < 24 && need) need += 3;
            bool armed = raw && held >= need;
            bool down = armed || (was_down && up_polls < 3);
            if (raw) last_activity = now_ms;
            if (lcd_off && raw) {
                lcd_off = false;
                ui_splash_show(); splash = true; splash_at = now_ms;
                lcd_backlight(s_set.bright_max);
            }
            else { ui_touch_second(down && raw && tp.two, tp.x2, tp.y2); do_action(ui_touch(tp.x, tp.y, down)); }
            if (armed && !was_down) rtt_printf("touch %d,%d\n", tp.x, tp.y);
            was_down = down;
        }

        /* backlight: dim after REDUCE TIME, off after SLEEP TIME if LCD SLEEP (stock VISUAL) */
        if (!lcd_off) {
            uint32_t idle_s = (now_ms - last_activity) / 1000u;
            /* POWER: ECO caps the brightness at 40 %, dims after 20 s; MAX ECO caps it at 25 %, dims after 8 s
             * and blanks the backlight after 60 s (a touch brings it back). The VISUAL times still apply if shorter. */
            const unsigned pm = s_pm_eff;
            const uint8_t cap = pm == 2 ? 25 : pm == 1 ? 40 : 100;
            const uint8_t bmax = s_set.bright_max < cap ? s_set.bright_max : cap;
            const uint8_t bmin = s_set.bright_min < bmax ? s_set.bright_min : bmax;
            uint32_t red = s_set.reduce_time;
            if (pm) { const uint32_t er = pm == 2 ? 8u : 20u; if (!red || red > er) red = er; }
            uint8_t b = bmax;
            if (red && idle_s >= red) b = bmin;
            if (s_set.lcd_sleep && s_set.sleep_time && idle_s >= s_set.sleep_time) b = 0;
            if (pm == 2 && idle_s >= 60u) b = 0;
            s_screen_dim = b < bmax;
            static uint8_t b_prev = 255;
            if (b != b_prev) { lcd_backlight(b); b_prev = b; }
        }

        {   /* scanner: retune when the engine says so (it stops by itself if the user moves the dial) */
            uint32_t shz; uint8_t smode; int16_t slo, shi;
            if (scan_tick(&s_scan, &s_set, ui_steps[s_set.step_i], now_ms, s_st.smeter_dbm, &shz, &smode, &slo, &shi)) {
                s_set.freq_hz = shz; s_set.mode = smode;
                if (slo || shi) { s_set.bw_lo[smode] = slo; s_set.bw_hi[smode] = shi; }
            }
            sat_tick(now_ms);
            s_st.scan_on = s_scan.on;
            if (s_scan.found) { s_scan.found = false; log_now(); }
            s_st.log = &s_log;
        }
        wdg_kick();
        if (s_cpu_apply_at && (int32_t)(board_millis() - s_cpu_apply_at) >= 5000) { s_cpu_apply_at = 0; clock_set_speed(s_set.cpu_step); }
        apply_settings();
        if (s_changed_at && (int32_t)(board_millis() - s_changed_at) >= (int32_t)SAVE_DELAY_MS) { s_changed_at = 0; if (memcmp(&s_set, &s_saved, sizeof s_set)) save_settings("auto"); }
        if (splash && board_millis() - splash_at >= SPLASH_MS) { splash = false; if (!s_set.setup_done) ui_setup_start(); ui_splash_end(); }
        {   /* EMI reduction: idle, the screen is redrawn at most every 250 ms (LOW) or 1 s (HIGH); a touch or a knob brings full speed back */
            static uint32_t last_draw;
            const uint32_t gap = s_set.emi_mode == 2 ? 1000u : s_set.emi_mode == 1 ? 250u : 0u;
            if (!gap || (int32_t)(board_millis() - last_activity) < 2000 || splash || board_millis() - last_draw >= gap) { last_draw = board_millis(); ui_draw(); }
        }

        if (board_millis() - last_report >= 5000) {
            last_report = board_millis();
            uint32_t blocks = s_isr_blocks; uint32_t cyc = s_isr_cycles;
            s_isr_blocks = 0; s_isr_cycles = 0;
            float load = blocks ? (float)cyc / blocks / ((float)clock_cpu_hz() * SAI_FRAMES / HAL_SAI_FS_HZ) * 100.0f : 0.0f;
            if (s_set.cpu_step && load > 90.0f) {          /* too slow for the DSP: one step back up, so the audio never breaks up */
                s_set.cpu_step--;
                rtt_printf("cpu: DSP load %.0f%% too high, speed raised\n", (double)load);
            }
            int32_t opk = s_out_peak; s_out_peak = 0;
            rtt_printf("stat: SAI blocks %lu (expect %lu), DSP load %.1f%%, IQ peak %.1f dBFS, S %.0f dBm, SNR %.0f dB, AGC %.1f dB%s, out peak %.1f dBFS, underruns %lu\n",
                       (unsigned long)blocks, (unsigned long)(5u * HAL_SAI_FS_HZ / SAI_FRAMES), (double)load,
                       (double)(20.0f * log10f(s_iq_peak + 1e-6f)), (double)s_st.smeter_dbm, (double)s_st.snr_db,
                       (double)audio_proc_agc_db(&s_ap), audio_proc_open(&s_ap) ? "" : " (squelched)",
                       (double)(20.0f * log10f((float)opk / 32768.0f + 1e-6f)), (unsigned long)s_aout.underruns);
            s_iq_peak = 0;
            __disable_irq();
            iqstat_t q = s_iqs;
            s_iqs = (iqstat_t){ { 32767, 32767 }, { -32768, -32768 }, { 0, 0 }, { 0, 0 }, 0, 0 };
            __enable_irq();
            if (q.n && s_iq_log) {
                float dc[2], rms[2];
                for (int c = 0; c < 2; ++c) {
                    dc[c]  = (float)q.sum[c] / (float)q.n;
                    rms[c] = sqrtf((float)q.sq[c] / (float)q.n - dc[c] * dc[c]);
                }
                rtt_printf("iq: I min %ld max %ld dc %.0f rms %.0f | Q min %ld max %ld dc %.0f rms %.0f | full-scale %lu of %lu\n",
                           (long)q.mn[0], (long)q.mx[0], (double)dc[0], (double)rms[0],
                           (long)q.mn[1], (long)q.mx[1], (double)dc[1], (double)rms[1],
                           (unsigned long)q.full, (unsigned long)(2u * q.n));
            }
            if (s_horus) {
                horus_rx_status_t hs; horus_rx_get_status(s_horus, &hs);
                rtt_printf("horus: 4FSK tones %.0f %.0f %.0f %.0f Hz SNR %.1f dB | RTTY tones %.0f %.0f SNR %.1f dB | packets %lu, CRC fail %lu, sync %lu\n",
                           (double)hs.bin_tone_hz[0], (double)hs.bin_tone_hz[1], (double)hs.bin_tone_hz[2], (double)hs.bin_tone_hz[3],
                           (double)hs.bin_snr_db, (double)hs.rtty_tone_hz[0], (double)hs.rtty_tone_hz[1], (double)hs.rtty_snr_db,
                           (unsigned long)hs.packets, (unsigned long)hs.crc_fail, (unsigned long)hs.uw_hits);
            }
            if (s_rs41) {
                rs41_stats_t st; rs41_rx_get_stats(s_rs41, &st);
                rtt_printf("sonde: %s, offset %+.0f Hz, headers %lu, frames ok %lu bad %lu, ring overruns %lu, clipped %lu\n",
                           rs41_rx_locked(s_rs41) ? "LOCKED" : "searching", (double)rs41_rx_freq_offset_hz(s_rs41),
                           (unsigned long)st.syncs, (unsigned long)st.frames_ok, (unsigned long)st.frames_bad,
                           (unsigned long)sonde_iq_take_overruns(&s_siq), (unsigned long)sonde_iq_take_clipped(&s_siq));
            }
            if (s_lrpt) {
                lrpt_rx_status_t q; lrpt_rx_status(s_lrpt, &q);
                rtt_printf("lrpt: %s, offset %+d Hz, frames ok %lu bad %lu, BER %d/1000, packets %lu, row %d, ring overruns %lu\n",
                           q.locked ? "LOCKED" : "searching", q.offset_hz, (unsigned long)q.frames_ok, (unsigned long)q.frames_bad,
                           q.ber_permille, (unsigned long)q.packets, q.row, (unsigned long)wide_iq_take_overruns(&s_wiq));
            }
            if (s_mesh) {
                lora_rx_stats_t q; lora_rx_get_stats(mesh_rx_phy(s_mesh), &q);
                rtt_printf("mesh: detects %lu, syncs %lu, headers ok %lu bad %lu, crc ok %lu bad %lu, ring overruns %lu\n",
                           (unsigned long)q.detects, (unsigned long)q.syncs, (unsigned long)q.hdr_ok, (unsigned long)q.hdr_bad,
                           (unsigned long)q.crc_ok, (unsigned long)q.crc_bad, (unsigned long)wide_iq_take_overruns(&s_wiq));
            }
            if (s_ais[0] && s_ais[1]) {
                ais_stats_t a, b; ais_rx_get_stats(s_ais[0], &a); ais_rx_get_stats(s_ais[1], &b);
                rtt_printf("ais: A %lu msgs (crc fail %lu), B %lu msgs (crc fail %lu), ring overruns %lu/%lu\n",
                           (unsigned long)a.frames_ok, (unsigned long)a.crc_fail, (unsigned long)b.frames_ok,
                           (unsigned long)b.crc_fail, (unsigned long)sonde_iq_take_overruns(&s_siq),
                           (unsigned long)sonde_iq_take_overruns(&s_siq2));
            }
            if (s_pocsag) {
                pocsag_stats_t st; pocsag_rx_get_stats(s_pocsag, &st);
                int r = pocsag_rx_locked(s_pocsag);
                rtt_printf("pocsag: %s%s, offset %+.0f Hz, syncs %lu, batches %lu, codewords ok %lu fixed %lu bad %lu, messages %lu, ring overruns %lu\n",
                           r ? "SYNC " : "searching", r ? (r == 512 ? "512" : r == 1200 ? "1200" : "2400") : "",
                           (double)pocsag_rx_freq_offset_hz(s_pocsag), (unsigned long)st.syncs, (unsigned long)st.batches,
                           (unsigned long)st.cw_ok, (unsigned long)st.cw_corrected, (unsigned long)st.cw_bad,
                           (unsigned long)st.messages, (unsigned long)sonde_iq_take_overruns(&s_siq));
            }
            if (g_usb_audio) {
                uint32_t iu, io, au, ao; bool ion, aon;
                usb_audio_stats(&iu, &io, &au, &ao, &ion, &aon);
                rtt_printf("usb audio: I/Q %s (under %lu over %lu), audio %s (under %lu over %lu)\n", ion ? "streaming" : "idle",
                           (unsigned long)iu, (unsigned long)io, aon ? "streaming" : "idle", (unsigned long)au, (unsigned long)ao);
            }
            static uint32_t nb;
            if ((nb++ % 12) == 0) rtt_printf("battery: raw %u (%lu mV)%s%s\n", battery_adc_read(), (unsigned long)battery_mv(battery_adc_read()), s_st.charging ? ", charging" : "", s_st.batt_full ? " (full)" : "");
        }
        /* nothing left to do this pass: sleep the core until the next interrupt (SysTick 1 kHz at the latest,
         * the SAI DMA, USB and the touch/encoder lines earlier). The loop used to spin flat out. Peripherals
         * and DMA keep running in Sleep, so audio and the decoders are not affected. */
        __WFI();
    }
}

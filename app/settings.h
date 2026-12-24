/* settings.h — everything the receiver remembers (stock: FRAM, saved on power-off
 * and by the "settings changed" indicator). Portable: no hardware access; the
 * caller supplies the storage functions. The layout is our own (stock's FRAM layout
 * is not used): one 1 KB record at 0x4000 of the 32 KB FM25W256. Bench scan of the
 * owner's FRAM after stock use (console `framscan`): stock data in 0x0000-0x0C7F and
 * 0x7000-0x7FFF, 0x1000-0x6FFF all 0xFF. We write only if our area is blank or
 * already ours. */
#ifndef SETTINGS_H
#define SETTINGS_H
#include <stdint.h>
#include <stdbool.h>

#define SET_FRAM_ADDR   0x4000u
#define SET_FRAM_SIZE   0x0400u
#define SET_MAGIC       0x4D4C4831u          /* "MLH1" */
#define SET_VERSION     1u
#ifndef COOEE_HN
#define COOEE_HN 1                           /* 0: no neural NR in this build (make HN=0) */
#endif
#define SET_NMEM        50u                  /* BAND memory cells: 5 pages of 10 (manual §5.6) */
#define SET_MEM_NAVTEX  30u                  /* page 4: NAVTEX / HF MSI (defaults) */
#define SET_MEM_WEFAX   40u                  /* page 5: BoM radiofax VMC, VMW (defaults) */

/* demodulators, in MODE-menu order */
enum { DM_AM = 0, DM_LSB, DM_USB, DM_NFM, DM_WFM, DM_CW, DM_SAM, DM_COUNT };
/* decoders, cycled by the MODE-menu Decoder button */
enum { DEC_OFF = 0, DEC_CW, DEC_RTTY, DEC_FT8, DEC_FT4, DEC_WSPR, DEC_SONDE, DEC_HORUS,
       DEC_APRS, DEC_AIS, DEC_POCSAG, DEC_SSTV, DEC_MESH, DEC_NAVTEX, DEC_WEFAX, DEC_LRPT, DEC_COUNT };
enum { AGC_OFF = 0, AGC_FAST, AGC_MEDIUM, AGC_SLOW, AGC_LONG, AGC_COUNT };
enum { OUT_HP = 0, OUT_SPK, OUT_BOTH };

typedef struct {
    uint32_t freq_hz;
    uint8_t  mode;
    uint8_t  used;
    int16_t  bw_lo, bw_hi;                   /* audio passband, Hz */
} mem_cell_t;

typedef struct {
    /* receiver */
    uint32_t freq_hz;
    uint8_t  mode;                           /* DM_* */
    uint8_t  step_i;                         /* index into the step table */
    uint8_t  volume;                         /* 0..63 codec */
    uint8_t  out;                            /* OUT_* */
    int16_t  bw_lo[DM_COUNT], bw_hi[DM_COUNT];
    /* HARD menu */
    uint8_t  enc1_rev, enc2_rev;
    uint8_t  vbat_low;                       /* Vbat control: 0 standard, 1 low */
    uint8_t  ant_hiz;                        /* SW antenna 0 = 50 ohm, 1 = Hi-Z (optional board) */
    uint8_t  preamp;
    uint8_t  att_db;                         /* 0..30 */
    uint8_t  rf_gain;                        /* MSI001 IF gain 0..59 (manual: RF GAIN) */
    uint8_t  lna_gr, mix_gr;
    int32_t  fcorr_hz;                       /* F correct, Hz at 100 MHz (scaled with frequency) */
    /* AUDIO menu */
    uint8_t  agc_mode;                       /* AGC_* */
    uint8_t  agc_lim;                        /* max output, % of full scale */
    uint8_t  agc_gain;                       /* max gain dB (manual gain when OFF) */
    uint8_t  nb_on, nb_thresh, nb_config;
    uint8_t  nr_on, nr_thresh;
    uint8_t  sql_on, sql_thresh, asql_on;
    uint8_t  eq_type;                        /* 0 OFF .. 8 VOICE (WFM only) */
    uint8_t  wfm_stereo;
    uint8_t  notch_on; uint16_t notch_hz;
    /* VISUAL menu */
    uint8_t  bright_min, bright_max;         /* % */
    uint8_t  reduce_time, sleep_time;        /* s / min, 0 = off */
    uint8_t  lcd_sleep;
    uint8_t  fft_ave, fft_scale, fft_color;
    uint8_t  pan_percent, wtf_delay, wtf_gain;
    uint8_t  zoom;                           /* 1, 2, 4 */
    /* decoders */
    uint8_t  decoder;                        /* DEC_* */
    int8_t   min_snr;                        /* CW/RTTY trigger, FT8-family floor (dB) */
    uint8_t  rtty_baud_i, rtty_shift_i, rtty_rev;
    char     mycall[12];
    /* BAND memories */
    mem_cell_t mem[SET_NMEM];
    /* added after the first records were written: keep new fields at the end */
    uint8_t  usb_audio;            /* 1: USB audio streams at every boot (HARD menu) */
    char     qth[10];              /* home Maidenhead locator (balloon distance/bearing), "" = unset */
    /* AM has two filter presets; tapping the AM tile in AM swaps them. bw_lo/hi[DM_AM]
     * hold the active one, am_alt_lo/hi the other. */
    uint8_t  am_bc;                /* 1: broadcast (wide) preset active, 0: amateur */
    int16_t  am_alt_lo, am_alt_hi; /* edges of the preset not in use */
    /* display only: hours added to UTC for the clock shown on the main screen
     * (console `tz -5` for Colombia). The internal clock, the RTC and the decoders stay UTC. */
    int8_t   tz_h;                 /* -12..+14, 0 = UTC */
    /* RDS window: programme-type names, 0 = RDS (Europe), 1 = RBDS (North America; tap the PTY line) */
    uint8_t  rds_rbds;
    /* noise reduction model (AUDIO menu, "NR Model", volume knob): 0 CLASSIC, 1 SUBTRACT,
     * 2 LSA, 3 MINSTAT, 4 IMPULSE, 5 VOICE, 6 STOCK (dsp/audio_proc.h AP_NRM_*) */
    uint8_t  nr_model;
    /* colour theme (VISUAL menu, "THEME"): 0 GALENA, 1 CLASSIC, 2 AMBER, 3 NEON, 4 DAY, 5 NIGHT */
    uint8_t  theme;
    /* spectrum trace (VISUAL menu): fill style 0 SOLID, 1 GRADIENT, 2 LINE, 3 PALETTE, 4 BARS, 5 GLOW;
     * line colour 0 = the theme's, 1..7 fixed; peak hold on/off; grid on/off (default on) */
    uint8_t  fft_fill, fft_line, fft_peak, fft_grid;
    uint8_t  power_mode;           /* HARD "POWER": 0 NORMAL, 1 ECO, 2 MAX ECO (backlight cap, earlier dimming, slower / paused panorama) */
    uint8_t  meter_dbm;            /* main-screen level readout: 0 = SNR, 1 = signal level in dBm (tap it, or VISUAL "Readout") */
    /* round 3 (see settings_load): low-battery warning on/off */
    /* scanner (MODE menu): 0 = BAND memories, 1 = the current amateur band */
    uint8_t  scan_src;
    int8_t   scan_thr;             /* dBm: stop on a signal above this */
    uint8_t  scan_hold;            /* seconds to stay after the signal drops */
    uint8_t  batt_warn;            /* 1: warn and dim at 15 % (ECO) / 5 % (MAX ECO) */
    /* noise reduction, round 4: auto notch (0 off, 1 light, 2 strong), NR residual mix (x 3 %),
     * NOISE preset (0 manual, 1 voice, 2 CW, 3 home, 4 QRN: applied when chosen, see apply_noise_preset) */
    uint8_t  anf_mode, nr_mix, noise_preset;
    int8_t   man_gain;             /* MANUAL GAIN, dB: the audio gain when AGC MODE is OFF (-60..60, default 0) */
    uint8_t  ovl_manual;           /* 0: the IF gain backs off by itself while the codec clips (default); 1: never, the RF GAIN tile is the only control */
    uint8_t  if_shift_on;          /* 1: the dial sits if_shift_khz above the tuner LO (default; leaves the DC spike off the dial); 0: dial on the LO */
    uint8_t  if_shift_khz;         /* 1..40, default 12: this is also the black strip at the right of the spectrum */
    uint8_t  touch_filter;         /* 0 OFF (stock), 1 LOW 40 ms, 2 MID 60 ms, 3 HIGH 80 ms: a touch counts only after this long (ghost touches); the indicator row needs 60 ms more. Default 1 */
    uint8_t  cpu_step;             /* CPU speed: 0 MAX (480 MHz, 400 on rev Y), 1 HALF (1/4 froze on the bench, clamped) */
    uint16_t sfi;                  /* solar flux (SFI) for the band-condition tiles, 60..300, default 100 */
    uint8_t  setup_done;           /* 0: the first-run setup wizard is shown at power-on; 1: done or skipped. A record from an older firmware counts as done. */
    uint8_t  easy_mode;            /* 1: EASY mode (big tiles, no spectrum and waterfall), 0: expert (default). TOOLS > Easy mode, the EXPERT button or the wizard change it. */
    int8_t   fft_max, fft_min;     /* FFT and waterfall level range in dB: top and bottom of the scale (default -20 / -80). A narrower window shows weak signals with more contrast. Replaces fft_scale (kept for old records). */
    uint8_t  power_hold;           /* what holding the power button does: 0 = power off (stock), 1 = SLEEP (default: screen, amp and DSP off, the button wakes it at once) */
    uint8_t  emi_mode;             /* EMI reduction (Malahit 2.4 has it too): 0 OFF, 1 LOW, 2 HIGH. The display is redrawn less often while nobody touches the radio, so its bus noise does not land in the received signal. */
    uint8_t  freq_prop;            /* the main-screen frequency takes the propagation colour of its HF band (green good, yellow fair, red poor, grey closed); 0 off, default 1 */
    uint8_t  _unused_nco;          /* the slot of a removed field: keeps enc_filter where earlier records stored it */
    uint8_t  enc_filter;           /* encoder filter for worn encoders: 0 OFF, 1 LOW, 2 HIGH (see drivers/encoder.h). Default 1. */
    uint8_t  lrpt_chan;            /* Meteor LRPT picture: 0 = colour (APID 66/65/64 as R/G/B), 1..6 = one channel (APID 64..69) in grey. Default 0. */
    uint8_t  lrpt_qpsk;            /* 0 = OQPSK (Meteor-M N2-3 / N2-4, default), 1 = QPSK (the older Meteor-M N2) */
} settings_t;

#define AM_BC_LO   0                /* broadcast: 6 kHz audio, the widest the 16 kHz chain passes flat */
#define AM_BC_HI   6000
#define AM_HAM_LO  100              /* amateur: 3 kHz audio, 100 Hz low cut */
#define AM_HAM_HI  3000
/* swap the AM presets (in AM mode, from the AM tile) */
void     settings_am_toggle(settings_t *s);

void     settings_defaults(settings_t *s);
/* Fill memory cells first.. with decoder dec's frequency list (app/band_plan.c), USB,
 * the current USB passband; at most 10 (one page). Returns the cells written. */
int      settings_mem_page(settings_t *s, unsigned first, int dec);
/* clamp every field to its legal range (after load, and after UI edits) */
void     settings_sanitize(settings_t *s);

/* storage: blob = magic, version, length, CRC32, payload */
typedef bool (*set_read_fn)(uint16_t addr, void *dst, uint32_t n);
typedef bool (*set_write_fn)(uint16_t addr, const void *src, uint32_t n);
typedef enum { SET_LOADED = 0, SET_BLANK, SET_FOREIGN, SET_BAD_CRC, SET_IO_ERROR } set_load_t;
/* Loads into *s (defaults on anything but SET_LOADED). SET_FOREIGN = the area holds
 * data that is not ours: saving is then disabled to protect it. */
set_load_t settings_load(settings_t *s, set_read_fn rd);
bool       settings_save(const settings_t *s, set_write_fn wr, set_read_fn rd);
uint32_t   settings_crc32(const void *p, uint32_t n);
#endif

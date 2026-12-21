/* test_soak.c — the firmware's per-block DSP path (NB -> rx_chain -> audio_proc ->
 * audio_out, decoders in the "main loop") on clipped, noisy IQ for several minutes of
 * signal time, with the mode / filter / gain / decoder changes the bench session made,
 * under ASan + UBSan. Looks for crashes, NaN/Inf and runaway loops (bench 2026-12-12:
 * one hang during FT8 on 40 m, cause unknown). */
#include "rx_chain.h"
#include "noise_blanker.h"
#include "audio_proc.h"
#include "audio_out.h"
#include "ftx_rx.h"
#include "cw_rx.h"
#include "rtty_rx.h"
#include "wspr_rx.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FR 2048
static rx_t rx; static nb_t nb; static audio_proc_t ap; static aout_t ao;
static cw_rx_t cw; static rtty_rx_t rt;
static int fails;
static uint32_t rng = 1;
static float urand(void) { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0f; }
static float gauss(void) { float u = urand() + 1e-7f, v = urand(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }
static void on_ft(const ftx_decode_t *d, void *u) { (void)d; (void)u; }
static void on_w(const wspr_decode_t *d, void *u) { (void)d; (void)u; }
static void on_t(const char *t, void *u) { (void)t; (void)u; }

static void config(int mode, int agc, int nr, int sql, int nbon, float sqthr)
{
    static rx_modecfg_t m;
    static const float LO[RX_MODE_COUNT] = { 100, 100, 400, 0, 0, 0, 0, 0, 0 };
    static const float HI[RX_MODE_COUNT] = { 2800, 2800, 900, 4500, 4500, 2800, 2800, 6000, 15000 };
    rx_design_mode(&m, (rx_mode_t)mode, LO[mode], HI[mode]);
    rx_apply_mode(&rx, &m);
    ap_config_t c; ap_config_default(&c);
    c.nr_on = nr; c.nr_thresh = 5; c.bw_hz = HI[mode] - LO[mode];
    c.agc_mode = (ap_agc_mode_t)agc; c.agc_lim_db = -3; c.agc_gain_db = 60; c.manual_gain_db = 20;
    c.eq = mode == RX_MODE_WFM ? AP_EQ_ROCK : AP_EQ_OFF;
    c.sql_on = sql; c.sql_thresh_db = sqthr; c.sql_hyst_db = 3; c.asq_on = sql; c.asq_kind = mode == RX_MODE_NFM ? AP_ASQ_FM_NOISE : AP_ASQ_SNR;
    audio_proc_config(&ap, &c);
    nb_set(&nb, nbon, 10, 1 + (mode % 4));
}

int main(void)
{
    rx_init(&rx); nb_init(&nb); aout_init(&ao); ao.agc_bypass = 1;
    if (audio_proc_init(&ap)) { printf("FAIL audio_proc_init\n"); return 1; }
    cw_rx_cfg_t cc; cw_rx_default_cfg(&cc); cc.sample_rate = 16000; cc.auto_pitch = true; cw_rx_init(&cw, &cc, on_t, 0);
    rtty_rx_cfg_t rc; rtty_rx_default_cfg(&rc); rc.sample_rate = 16000; rtty_rx_init(&rt, &rc, on_t, 0);
    static int16_t iq[FR * 2]; static int16_t out[FR * 2]; float audio[FR / RX_DECIM + 4];
    const int blocks = (int)(6.5 * 60 * 160000 / FR);           /* 6.5 minutes */
    int64_t t_ms = 3600000LL * 5;                                /* 05:00:00 UTC */
    double ph = 0; long nan = 0; int dec = 0, ndec = 0;
    float shift = 12000;
    for (int b = 0; b < blocks; ++b) {
        int sec = (int)(b * (double)FR / 160000.0);
        /* the bench sequence, compressed: AM -> WFM -> USB+FT8 -> overload back-off steps -> CW -> RTTY -> WSPR */
        static int stage = -1;
        int st = sec < 10 ? 0 : sec < 20 ? 1 : sec < 120 ? 2 : sec < 160 ? 3 : sec < 200 ? 4 : 5;
        if (st != stage) {
            stage = st;
            ftx_rx_stop(); wspr_rx_stop();
            switch (st) {
            case 0: config(RX_MODE_AM, 2, 0, 0, 0, -60); break;
            case 1: config(RX_MODE_WFM, 2, 0, 1, 0, -60); shift = 0; break;
            case 2: config(RX_MODE_USB, 2, 1, 0, 1, -60); shift = 12000; dec = 1; ftx_rx_start(FTX_RX_FT8, 16000, 200, 3000); break;
            case 3: config(RX_MODE_CW, 3, 1, 1, 1, -80); dec = 2; break;
            case 4: config(RX_MODE_LSB, 1, 0, 0, 0, -60); dec = 3; break;
            case 5: config(RX_MODE_USB, 4, 1, 1, 1, -70); dec = 4; wspr_rx_start(16000, 1500); break;
            }
            rx_set_shift(&rx, shift);
        }
        if (st == 2 && (b % 20) == 0) { config(RX_MODE_USB, 2, 1, b & 1, 1, -60 + (b % 7)); rx_set_shift(&rx, shift + (b % 3)); }  /* back-off retunes */
        if (st == 1 && (b % 40) == 0) { rx_set_stereo(&rx, b & 1); rx_set_notch(&rx, 0, 1000, 80); }
        if (st == 0 && (b % 50) == 0) rx_set_notch(&rx, 1, 1000, 80);
        /* IQ: heavily clipped strong carrier + noise (as the bench log: rms 26000, 20 % full scale) */
        for (int i = 0; i < FR; ++i) {
            ph += 6.2831853 * (shift + 1000.0 + (st == 1 ? 75000.0 * sin(i * 0.001) : 0.0)) / 160000.0;
            float I = 40000.0f * (float)cos(ph) + 9000.0f * gauss(), Q = 40000.0f * (float)sin(ph) + 9000.0f * gauss();
            if ((rng & 0xfff) == 7) { I = 32767; Q = -32768; }          /* impulses */
            I = I > 32767 ? 32767 : I < -32768 ? -32768 : I; Q = Q > 32767 ? 32767 : Q < -32768 ? -32768 : Q;
            iq[2 * i] = (int16_t)Q; iq[2 * i + 1] = (int16_t)I;
        }
        nb_process_iq16(&nb, iq, FR);
        /* as the firmware ISR: WFM uses the stereo path (L in audio, R in right) */
        const int stereo = rx.m.mode == RX_MODE_WFM && rx.stereo_on;
        float right[FR / RX_DECIM + 4];
        size_t n = rx_process_stereo(&rx, iq, FR, audio, stereo ? right : NULL, sizeof audio / sizeof audio[0]);
        float lvl = rx_take_level_db(&rx);
        float dring[FR / RX_DECIM + 4];
        for (size_t i = 0; i < n; ++i) dring[i] = stereo ? 0.5f * (audio[i] + right[i]) : audio[i];
        if (stereo) {
            audio_proc_run_stereo(&ap, audio, right, n, lvl);
            for (size_t i = 0; i < n; ++i) if (!isfinite(right[i])) nan++;
            aout_push_stereo(&ao, audio, right, n);
        } else {
            audio_proc_run(&ap, audio, n, lvl);
            aout_push(&ao, audio, n);
        }
        for (size_t i = 0; i < n; ++i) if (!isfinite(audio[i]) || !isfinite(dring[i])) nan++;
        aout_render(&ao, out, FR);
        if (dec == 1) { ftx_rx_push(dring, n, t_ms); if (ftx_rx_decode_pending()) { ftx_rx_decode(on_ft, 0, -25); ndec++; } }
        if (dec == 2) cw_rx_push(&cw, dring, n);
        if (dec == 3) rtty_rx_push(&rt, dring, n);
        if (dec == 4) { wspr_rx_push(dring, n, t_ms); if (wspr_rx_decode_pending()) { wspr_rx_decode(on_w, 0, -30); ndec++; } }
        t_ms += (int64_t)n * 1000 / 16000;
    }
    if (nan) { printf("FAIL: %ld non-finite audio samples\n", nan); fails++; }
    if (ndec < 6) { printf("FAIL: only %d decoder runs\n", ndec); fails++; }
    printf(fails ? "soak: FAILED\n" : "soak: OK (6.5 min of clipped IQ, %d decoder runs, mode/config churn, ASan+UBSan)\n", ndec);
    return fails;
}

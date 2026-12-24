/* audio_proc.c — AGC, equalizer, squelch and the whole-chain wrapper. See audio_proc.h.
 * Noise reduction is in ap_nr.c. Parameter values: docs/audio-proc.md. */
#include "audio_proc.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float db2lin(float db) { return powf(10.0f, db / 20.0f); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* ======================================================================== AGC
 * Peak AGC with look-ahead. A peak detector (instant attack, hang, exponential
 * decay) runs on the newest sample; the gain envelope rises toward it with the
 * attack tau (1 ms) and follows its decay. The gain is applied to the sample
 * AP_AGC_LOOKAHEAD (4 ms) older, so it has already fallen when a transient reaches
 * the output (residual overshoot e^-4 of the envelope step, caught by the final
 * limiter at LIM). gain = LIM / max(env, LIM / GAIN). Time constants follow the
 * PowerSDR/WDSP convention (FAST 50 ms, MED 250 ms, SLOW hang 1 s + 500 ms,
 * LONG hang 2 s + 2 s); the stock values are unknown. */
static const float k_agc_times[AP_AGC_NMODES][3] = {
    /*            attack  hang    decay (ms) */
    [AP_AGC_OFF]    = { 1.0f,    0.0f,    0.0f },
    [AP_AGC_FAST]   = { 1.0f,    0.0f,   50.0f },
    [AP_AGC_MEDIUM] = { 1.0f,    0.0f,  250.0f },
    [AP_AGC_SLOW]   = { 1.0f, 1000.0f,  500.0f },
    [AP_AGC_LONG]   = { 1.0f, 2000.0f, 2000.0f },
};

void ap_agc_mode_times(ap_agc_mode_t mode, float *attack_ms, float *hang_ms, float *decay_ms)
{
    if ((unsigned)mode >= AP_AGC_NMODES) mode = AP_AGC_MEDIUM;
    *attack_ms = k_agc_times[mode][0];
    *hang_ms   = k_agc_times[mode][1];
    *decay_ms  = k_agc_times[mode][2];
}

void ap_agc_init(ap_agc_t *a)
{
    memset(a, 0, sizeof *a);
    ap_agc_set(a, AP_AGC_MEDIUM, -3.0f, 60.0f, 20.0f);
    a->env = a->pk = a->lim / a->gmax;
    a->gain = a->gmax;
    a->over_max = 1.0f;
}

void ap_agc_set(ap_agc_t *a, ap_agc_mode_t mode, float lim_db, float gain_db, float manual_db)
{
    if ((unsigned)mode >= AP_AGC_NMODES) mode = AP_AGC_MEDIUM;
    a->mode = mode;
    a->lim  = db2lin(clampf(lim_db, -40.0f, 0.0f));
    a->gmax = db2lin(clampf(gain_db, 0.0f, 100.0f));
    a->gman = db2lin(clampf(manual_db, -60.0f, 80.0f));
    float at, hg, dc;
    ap_agc_mode_times(mode, &at, &hg, &dc);
    a->atk  = 1.0f - expf(-1000.0f / (at * AP_FS));
    a->dec  = dc > 0.0f ? expf(-1000.0f / (dc * AP_FS)) : 1.0f;
    a->hang = (int)(hg * AP_FS / 1000.0f);
    /* hold at least for the look-ahead: the gain must not rise while the peak that
     * set it is still in the delay line */
    if (a->hang < AP_AGC_LOOKAHEAD) a->hang = AP_AGC_LOOKAHEAD;
    if (a->hang_cnt > a->hang) a->hang_cnt = a->hang;
}

void ap_agc_process(ap_agc_t *a, float *x, size_t n) { ap_agc_process_g(a, x, n, NULL); }

void ap_agc_process_g(ap_agc_t *a, float *x, size_t n, float *gout)
{
    const float lim = a->lim;
    const float floor_env = lim / a->gmax;          /* env below this -> max gain */
    float pk = a->pk, env = a->env, g = a->gain;
    int dpos = a->dpos;
    for (size_t i = 0; i < n; ++i) {
        float in = x[i];
        if (a->mode != AP_AGC_OFF) {
            /* peak hold: instant attack, hang, exponential decay */
            float m = fabsf(in);
            if (m >= pk)              { pk = m; a->hang_cnt = a->hang; }
            else if (a->hang_cnt > 0) { a->hang_cnt--; }
            else                      { pk *= a->dec; }
            if (pk < floor_env) pk = floor_env;
            /* the gain envelope rises toward the peak with the attack time constant
             * (no gain step: no click) and follows the decay directly */
            if (pk > env) env += a->atk * (pk - env); else env = pk;
            g = lim / env;
        } else {
            g = a->gman;
        }
        if (gout) gout[i] = g;
        float y = a->dl[dpos] * g;
        a->dl[dpos] = in;
        if (++dpos == AP_AGC_LOOKAHEAD) dpos = 0;
        float ay = fabsf(y);
        if (ay > lim) {                             /* safety limiter (LIM = max output) */
            if (ay > a->over_max * lim) a->over_max = ay / lim;
            if (ay > 1.01f * lim) a->clipped++;     /* ignore rounding-level overs */
            y = y > 0.0f ? lim : -lim;
        }
        x[i] = y;
    }
    a->pk = pk; a->env = env; a->gain = g; a->dpos = dpos;
}

float ap_agc_gain_db(const ap_agc_t *a) { return 20.0f * log10f(a->gain + 1e-20f); }

/* ======================================================================== EQ
 * Five RBJ-cookbook sections: low shelf 100 Hz, peaks at 300 Hz / 1 kHz / 3 kHz
 * (Q 1), high shelf 6 kHz (S 1). Presets are typical media-player curves (the
 * stock curves are unknown). Pre-gain = -(largest boost)/2 dB for headroom.
 * 0 dB sections are skipped. */
static const float k_eq_f[AP_EQ_BANDS] = { 100.0f, 300.0f, 1000.0f, 3000.0f, 6000.0f };
static const float k_eq_gain[AP_EQ_NPRESETS][AP_EQ_BANDS] = {
    [AP_EQ_OFF]   = {  0,  0,  0,  0,  0 },
    [AP_EQ_SOFT]  = {  2,  1,  0, -2, -4 },
    [AP_EQ_LIVE]  = { -2,  0,  2,  3,  2 },
    [AP_EQ_CLUB]  = {  0,  3,  4,  3,  0 },
    [AP_EQ_ROCK]  = {  5, -2, -3,  2,  5 },
    [AP_EQ_BASS]  = {  8,  4,  0,  0,  0 },
    [AP_EQ_JAZZ]  = {  3,  1, -1,  2,  3 },
    [AP_EQ_POP]   = { -1,  2,  4,  2, -1 },
    [AP_EQ_VOICE] = { -8, -2,  3,  4, -3 },
};
static const char *const k_eq_name[AP_EQ_NPRESETS] = {
    "OFF", "SOFT", "LIVE", "CLUB", "ROCK", "BASS", "JAZZ", "POP", "VOICE"
};

const char *ap_eq_name(ap_eq_preset_t p) { return (unsigned)p < AP_EQ_NPRESETS ? k_eq_name[p] : "?"; }
const float *ap_eq_preset_gains(ap_eq_preset_t p) { return k_eq_gain[(unsigned)p < AP_EQ_NPRESETS ? p : 0]; }

enum { BQ_LS, BQ_PK, BQ_HS, BQ_HP };

static void biquad_design(ap_biquad_t *s, int type, double f0, double fs, double gain_db, double q)
{
    if (f0 > 0.45 * fs) f0 = 0.45 * fs;
    const double A = pow(10.0, gain_db / 40.0), w0 = 2.0 * M_PI * f0 / fs;
    const double cs = cos(w0), sn = sin(w0);
    double b0, b1, b2, a0, a1, a2;
    if (type == BQ_PK) {
        double al = sn / (2.0 * q);
        b0 = 1 + al * A; b1 = -2 * cs; b2 = 1 - al * A;
        a0 = 1 + al / A; a1 = -2 * cs; a2 = 1 - al / A;
    } else if (type == BQ_HP) {
        double al = sn / (2.0 * q);
        b0 = (1 + cs) / 2; b1 = -(1 + cs); b2 = (1 + cs) / 2;
        a0 = 1 + al; a1 = -2 * cs; a2 = 1 - al;
    } else {
        double al = sn / 2.0 * sqrt(2.0), ra = 2.0 * sqrt(A) * al;   /* shelf slope S = 1 */
        if (type == BQ_LS) {
            b0 = A * ((A + 1) - (A - 1) * cs + ra); b1 = 2 * A * ((A - 1) - (A + 1) * cs);
            b2 = A * ((A + 1) - (A - 1) * cs - ra);
            a0 = (A + 1) + (A - 1) * cs + ra; a1 = -2 * ((A - 1) + (A + 1) * cs);
            a2 = (A + 1) + (A - 1) * cs - ra;
        } else {
            b0 = A * ((A + 1) + (A - 1) * cs + ra); b1 = -2 * A * ((A - 1) + (A + 1) * cs);
            b2 = A * ((A + 1) + (A - 1) * cs - ra);
            a0 = (A + 1) - (A - 1) * cs + ra; a1 = 2 * ((A - 1) - (A + 1) * cs);
            a2 = (A + 1) - (A - 1) * cs - ra;
        }
    }
    s->b0 = (float)(b0 / a0); s->b1 = (float)(b1 / a0); s->b2 = (float)(b2 / a0);
    s->a1 = (float)(a1 / a0); s->a2 = (float)(a2 / a0);
    s->z1 = s->z2 = 0.0f;
}

static inline float biquad_run(ap_biquad_t *s, float x)
{
    float y = s->b0 * x + s->z1;                    /* transposed direct form II */
    s->z1 = s->b1 * x - s->a1 * y + s->z2;
    s->z2 = s->b2 * x - s->a2 * y;
    return y;
}

void ap_eq_design(ap_eq_t *eq, ap_eq_preset_t preset, float fs)
{
    memset(eq, 0, sizeof *eq);
    if ((unsigned)preset >= AP_EQ_NPRESETS) preset = AP_EQ_OFF;
    eq->preset = preset; eq->fs = fs;
    const float *g = k_eq_gain[preset];
    float boost = 0.0f;
    for (int b = 0; b < AP_EQ_BANDS; ++b) {
        if (g[b] > boost) boost = g[b];
        if (g[b] == 0.0f) continue;
        int type = b == 0 ? BQ_LS : (b == AP_EQ_BANDS - 1 ? BQ_HS : BQ_PK);
        biquad_design(&eq->s[eq->nb++], type, k_eq_f[b], fs, g[b], 1.0);
    }
    eq->pre = db2lin(-boost * 0.5f);
}

void ap_eq_process(ap_eq_t *eq, float *x, size_t n)
{
    if (eq->preset == AP_EQ_OFF) return;
    for (size_t i = 0; i < n; ++i) {
        float v = x[i] * eq->pre;
        for (int b = 0; b < eq->nb; ++b) v = biquad_run(&eq->s[b], v);
        x[i] = v;
    }
}

static double biquad_mag2(const ap_biquad_t *s, double w)
{
    double c1 = cos(w), s1 = sin(w), c2 = cos(2 * w), s2 = sin(2 * w);
    double nr = s->b0 + s->b1 * c1 + s->b2 * c2, ni = -(s->b1 * s1 + s->b2 * s2);
    double dr = 1.0 + s->a1 * c1 + s->a2 * c2,   di = -(s->a1 * s1 + s->a2 * s2);
    return (nr * nr + ni * ni) / (dr * dr + di * di);
}

float ap_eq_response_db(const ap_eq_t *eq, float f_hz)
{
    if (eq->preset == AP_EQ_OFF) return 0.0f;
    double w = 2.0 * M_PI * f_hz / eq->fs, p = 1.0;
    for (int b = 0; b < eq->nb; ++b) p *= biquad_mag2(&eq->s[b], w);
    return (float)(10.0 * log10(p) + 20.0 * log10(eq->pre));
}

/* =================================================================== Squelch
 * Threshold: level supplied by the caller, open above thresh, close below
 * thresh - hyst. Adaptive (runs on the raw audio, before NR/AGC):
 *  - SNR kind: short-term power (tau 20 ms) vs a noise floor that follows the power
 *    down at once and rises 0.5 dB/s; open at +9 dB, close below +6 dB (300 ms hold).
 *  - FM noise kind: share of the audio power above 4 kHz (discriminator noise rises
 *    with frequency; a carrier quietens it). open below -12 dB, close above -8 dB.
 * The gate ramps over AP_SQ_FADE samples. */
#define SQ_TAU_SAMPLES   320.0f                     /* 20 ms */
#define SQ_RISE_DB_S     0.5f
#define SQ_SNR_OPEN_DB   9.0f
#define SQ_SNR_CLOSE_DB  6.0f
#define SQ_FM_OPEN_DB  (-12.0f)
#define SQ_FM_CLOSE_DB  (-8.0f)
#define SQ_HOLD          (AP_FS * 3 / 10)           /* 300 ms */
#define SQ_WARM          (AP_FS / 20)               /* 50 ms before the floor is trusted */

void ap_sq_init(ap_sq_t *s)
{
    memset(s, 0, sizeof *s);
    s->sql_open = 1; s->asq_open = 1; s->g = 1.0f;
    biquad_design(&s->hp[0], BQ_HP, 4000.0, AP_FS, 0.0, 0.5412);
    biquad_design(&s->hp[1], BQ_HP, 4000.0, AP_FS, 0.0, 1.3066);
}

void ap_sq_threshold(ap_sq_t *s, float level_db, float thresh_db, float hyst_db)
{
    if (s->sql_open) { if (level_db < thresh_db - hyst_db) s->sql_open = 0; }
    else             { if (level_db > thresh_db) s->sql_open = 1; }
}

void ap_sq_adaptive(ap_sq_t *s, ap_asq_kind_t kind, const float *x, size_t n)
{
    const float a = 1.0f / SQ_TAU_SAMPLES;
    const float rise = powf(10.0f, SQ_RISE_DB_S / 10.0f / AP_FS);
    float e_all = s->e_all, e_hf = s->e_hf, fl = s->floor_p;
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        float h = biquad_run(&s->hp[1], biquad_run(&s->hp[0], v));
        e_all += a * (v * v - e_all);
        e_hf  += a * (h * h - e_hf);
        if (s->warm < SQ_WARM) { s->warm++; fl = e_all; }
        else if (e_all < fl)   fl = e_all;
        else                   fl *= rise;
    }
    s->e_all = e_all; s->e_hf = e_hf; s->floor_p = fl;

    int want;
    if (kind == AP_ASQ_FM_NOISE) {
        float r = 10.0f * log10f((e_hf + 1e-30f) / (e_all + 1e-30f));
        s->last_metric_db = r;
        want = s->asq_open ? (r < SQ_FM_CLOSE_DB) : (r < SQ_FM_OPEN_DB);
    } else {
        float snr = 10.0f * log10f((e_all + 1e-30f) / (fl + 1e-30f));
        s->last_metric_db = snr;
        want = s->asq_open ? (snr > SQ_SNR_CLOSE_DB) : (snr > SQ_SNR_OPEN_DB);
    }
    if (s->warm < SQ_WARM) want = 0;
    if (want) { s->asq_open = 1; s->hold = SQ_HOLD; }
    else if (s->asq_open) {
        s->hold -= (int)n;
        if (s->hold <= 0) { s->asq_open = 0; s->hold = 0; }
    }
}

void ap_sq_gate(ap_sq_t *s, int open, float *x, size_t n)
{
    const float step = 1.0f / AP_SQ_FADE;
    float g = s->g;
    if (open && g >= 1.0f) return;
    for (size_t i = 0; i < n; ++i) {
        if (open) { g += step; if (g > 1.0f) g = 1.0f; }
        else      { g -= step; if (g < 0.0f) g = 0.0f; }
        x[i] *= g;
    }
    s->g = g;
}

/* ============================================================== Auto notch */
void ap_anf_init(ap_anf_t *a) { memset(a, 0, sizeof *a); ap_anf_set(a, 0); }

void ap_anf_set(ap_anf_t *a, int mode)
{
    if (mode < 0) mode = 0;
    if (mode > 2) mode = 2;
    if (mode == a->mode) return;
    a->mode = mode;
    memset(a->w, 0, sizeof a->w); memset(a->r, 0, sizeof a->r); a->wr = 0;
    if (mode == 1) { a->taps = 32;  a->dly = 24; a->mu = 0.010f; a->leak = 0.99995f; }
    else           { a->taps = 128; a->dly = 48; a->mu = 0.006f; a->leak = 0.99998f; }
}

void ap_anf_process(ap_anf_t *a, float *x, size_t n)
{
    if (!a->mode) return;
    const unsigned M = AP_ANF_RING - 1;
    const int taps = a->taps, dly = a->dly;
    for (size_t i = 0; i < n; ++i) {
        const unsigned base = a->wr - (unsigned)dly;
        float pred = 0.0f, en = 1e-6f;
        for (int k = 0; k < taps; ++k) { const float v = a->r[(base - (unsigned)k) & M]; pred += a->w[k] * v; en += v * v; }
        const float e = x[i] - pred;
        const float g = a->mu * e / en;
        for (int k = 0; k < taps; ++k) a->w[k] = a->w[k] * a->leak + g * a->r[(base - (unsigned)k) & M];
        a->r[a->wr & M] = x[i];
        a->wr++;
        x[i] = e;
    }
}

/* ============================================================== Whole chain */
void ap_config_default(ap_config_t *c)
{
    memset(c, 0, sizeof *c);
    c->nr_on = 0; c->nr_thresh = 5; c->bw_hz = 2800.0f;
    c->agc_mode = AP_AGC_MEDIUM; c->agc_lim_db = -3.0f; c->agc_gain_db = 60.0f;
    c->manual_gain_db = 20.0f;
    c->eq = AP_EQ_OFF;
    c->sql_on = 0; c->sql_thresh_db = -100.0f; c->sql_hyst_db = 3.0f;
    c->asq_on = 0; c->asq_kind = AP_ASQ_SNR;
}

int audio_proc_init(audio_proc_t *ap)
{
    memset(ap, 0, sizeof *ap);
    if (ap_nr_init(&ap->nr) != 0) return -1;
    ap_agc_init(&ap->agc);
    ap_anf_init(&ap->anf);
    ap_sq_init(&ap->sq);
    ap_config_default(&ap->cfg);
    ap->cfg.eq = AP_EQ_NPRESETS;                    /* force the first design */
    ap_config_t c;
    ap_config_default(&c);
    audio_proc_config(ap, &c);
    ap->open = 1;
    return 0;
}

/* Neural NR level -> the model's share. Mixing in the dry signal sets a floor under the
 * model's gain (out = (1 - w + w g) X), so the levels are spaced as floors in dB: level 1
 * takes at most 3 dB off, each step about 3.4 dB more, level 9 about 30 dB, and level 10
 * is the model alone. */
float ap_hn_wet_for_level(int t)
{
    if (t >= 10) return 1.0f;
    if (t < 1) t = 1;
    float floor_db = -(3.0f + (float)(t - 1) * 27.0f / 8.0f);
    return 1.0f - powf(10.0f, floor_db / 20.0f);
}

static void hn_set(audio_proc_t *ap, const ap_config_t *cfg, ap_nr_kind_t kind)
{
    int t = cfg->nr_thresh < AP_NR_THRESH_MIN ? AP_NR_THRESH_MIN : (cfg->nr_thresh > AP_NR_THRESH_MAX ? AP_NR_THRESH_MAX : cfg->nr_thresh);
    ap_hn_set(ap->hn, kind == AP_NR_CW ? AP_HN_CW : AP_HN_VOICE, ap_hn_wet_for_level(t));
}

void audio_proc_attach_hn(audio_proc_t *ap, ap_hn_t *hn)
{
    ap->hn = hn;
    if (!hn) return;
    ap_hn_reset(hn);                                /* fresh state, then the current model and level */
    hn_set(ap, &ap->cfg, ap->cfg.bw_hz <= AP_NR_CW_MAX_BW ? AP_NR_CW : AP_NR_SPEECH);
}

void audio_proc_config(audio_proc_t *ap, const ap_config_t *cfg)
{
    ap_nr_kind_t kind = cfg->bw_hz <= AP_NR_CW_MAX_BW ? AP_NR_CW : AP_NR_SPEECH;
    if (cfg->nr_on && (!ap->nr_active || kind != ap->nr_kind)) ap_nr_reset(&ap->nr);
    if (cfg->nr_on && cfg->nr_model == AP_NRM_NEURAL && ap->hn) {
        if (!ap->nr_active || ap->cfg.nr_model != AP_NRM_NEURAL) ap_hn_reset(ap->hn);
        hn_set(ap, cfg, kind);
    }
    ap->nr_active = cfg->nr_on;
    ap->nr_kind = kind;
    if (ap_nr_set_model(&ap->nr, cfg->nr_model >= AP_NRM_COUNT ? AP_NRM_CLASSIC : cfg->nr_model)) ap_nr_reset(&ap->nr);   /* new model: fresh state */
    ap_nr_set_thresh(&ap->nr, cfg->nr_thresh);
    ap_anf_set(&ap->anf, cfg->bw_hz <= AP_NR_CW_MAX_BW ? 0 : cfg->anf_mode);
    ap_agc_set(&ap->agc, cfg->agc_mode, cfg->agc_lim_db, cfg->agc_gain_db, cfg->manual_gain_db);
    if (cfg->eq != ap->cfg.eq) { ap_eq_design(&ap->eq, cfg->eq, AP_FS); ap_eq_design(&ap->eq_s, cfg->eq, AP_FS); }
    if (cfg->sql_on && !ap->cfg.sql_on) ap->sq.sql_open = 0;   /* re-evaluate from closed */
    ap->cfg = *cfg;
}

/* auto notch, then the NR; for the speech NR, optionally add back part of the original audio */
static void noise_stage(audio_proc_t *ap, float *x, size_t n)
{
    ap_anf_process(&ap->anf, x, n);
    if (!ap->nr_active) return;
    if (ap->cfg.nr_model == AP_NRM_NEURAL) {        /* CW model for narrow filters, the voice network above (ap_hamnoise.c) */
        if (ap->hn) ap_hn_process(ap->hn, x, n);    /* no state attached (no heap): no NR, the caller says so */
        return;
    }
    if (ap->nr_kind == AP_NR_CW) { ap_nr_cw(&ap->nr, x, n); return; }
    const float m = 0.03f * (float)(ap->cfg.nr_mix < 0 ? 0 : ap->cfg.nr_mix > 10 ? 10 : ap->cfg.nr_mix);
    if (m <= 0.0f) { ap_nr_speech(&ap->nr, x, n); return; }
    float pre[128];
    while (n) {
        const size_t k = n > 128 ? 128 : n;
        memcpy(pre, x, k * sizeof *x);
        ap_nr_speech(&ap->nr, x, k);
        for (size_t i = 0; i < k; ++i) {
            x[i] += m * ap->mixdl[ap->mixpos];
            ap->mixdl[ap->mixpos] = pre[i];
            if (++ap->mixpos == AP_NR_DELAY) ap->mixpos = 0;
        }
        x += k; n -= k;
    }
}

void audio_proc_run(audio_proc_t *ap, float *x, size_t n, float level_db)
{
    const ap_config_t *c = &ap->cfg;
    /* squelch detectors look at the raw audio (NR and AGC would hide the noise) */
    ap_sq_adaptive(&ap->sq, c->asq_kind, x, n);
    if (c->sql_on) ap_sq_threshold(&ap->sq, level_db, c->sql_thresh_db, c->sql_hyst_db);
    ap->open = (!c->sql_on || ap->sq.sql_open) && (!c->asq_on || ap->sq.asq_open);

    noise_stage(ap, x, n);
    ap_agc_process(&ap->agc, x, n);
    ap_eq_process(&ap->eq, x, n);
    ap_sq_gate(&ap->sq, ap->open, x, n);
    for (size_t i = 0; i < n; ++i) x[i] = clampf(x[i], -1.0f, 1.0f);
}

void audio_proc_run_stereo(audio_proc_t *ap, float *l, float *r, size_t n, float level_db)
{
    while (n > AP_STEREO_MAX) {
        audio_proc_run_stereo(ap, l, r, AP_STEREO_MAX, level_db);
        l += AP_STEREO_MAX; r += AP_STEREO_MAX; n -= AP_STEREO_MAX;
    }
    const ap_config_t *c = &ap->cfg;
    float g[AP_STEREO_MAX];
    for (size_t i = 0; i < n; ++i) { float m = 0.5f * (l[i] + r[i]), s = 0.5f * (l[i] - r[i]); l[i] = m; r[i] = s; }
    float *m = l, *s = r;
    ap_sq_adaptive(&ap->sq, c->asq_kind, m, n);
    if (c->sql_on) ap_sq_threshold(&ap->sq, level_db, c->sql_thresh_db, c->sql_hyst_db);
    ap->open = (!c->sql_on || ap->sq.sql_open) && (!c->asq_on || ap->sq.asq_open);
    noise_stage(ap, m, n);
    if (ap->nr_active) for (size_t i = 0; i < n; ++i) s[i] = 0.0f;
    int dpos = ap->agc.dpos;                        /* the side delay line runs in step */
    ap_agc_process_g(&ap->agc, m, n, g);
    for (size_t i = 0; i < n; ++i) {
        float y = ap->dl_s[dpos] * g[i];
        ap->dl_s[dpos] = s[i];
        if (++dpos == AP_AGC_LOOKAHEAD) dpos = 0;
        s[i] = y;
    }
    ap_eq_process(&ap->eq, m, n);
    ap_eq_process(&ap->eq_s, s, n);
    /* squelch fade on both: the gate's gain per sample, applied to mid and side */
    float gs = ap->sq.g;
    ap_sq_gate(&ap->sq, ap->open, m, n);
    if (!(ap->open && gs >= 1.0f)) {
        const float step = 1.0f / AP_SQ_FADE;
        for (size_t i = 0; i < n; ++i) {
            if (ap->open) { gs += step; if (gs > 1.0f) gs = 1.0f; }
            else          { gs -= step; if (gs < 0.0f) gs = 0.0f; }
            s[i] *= gs;
        }
    }
    for (size_t i = 0; i < n; ++i) {
        float a = m[i] + s[i], b = m[i] - s[i];
        l[i] = clampf(a, -1.0f, 1.0f); r[i] = clampf(b, -1.0f, 1.0f);
    }
}

float audio_proc_agc_db(const audio_proc_t *ap) { return ap_agc_gain_db(&ap->agc); }
int   audio_proc_open(const audio_proc_t *ap)   { return ap->open; }

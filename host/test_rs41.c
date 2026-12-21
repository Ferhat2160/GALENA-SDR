/* test_rs41.c — host test of dsp/sonde_iq + decoders/rs41_rx on a synthetic RS41.
 *
 * Transmitter (independent of the decoder except the RS encoder, which is checked
 * against the decoder's own syndrome test and random-error correction here):
 *   320-byte frames: header, 2 x 24 RS parity, frame type 0x0F, sub-blocks
 *   0x79 (frame no., serial "T4321987", battery, calibration fragment cycling
 *   0x00 / 0x02 / 0x31 / 0x32), 0x7A (random PTU), 0x7C (GPS week / TOW),
 *   0x7D (random raw GPS), 0x7B (ECEF position -34.93, 138.60, 12345 m + a
 *   velocity of 12 m/s toward 60 deg, climbing 5 m/s, 9 sats), 0x76 padding,
 *   each with CRC-16; whitened; LSB first; one frame per second, random bits
 *   between frames.
 *   GFSK 4800 Bd, BT 0.5, +-2.4 kHz deviation (Vaisala: 4.8 kHz peak-to-peak),
 *   generated directly at 160 kHz (33.3 samples per symbol), placed at the
 *   firmware's IF shift (dial 12 kHz above the LO) + a mistuning offset, with
 *   white Gaussian noise; mapped to the SAI L/R slots for each iq_swap /
 *   q_invert setting; through sonde_iq (in 2048-frame SAI blocks) and rs41_rx.
 * Checks: RS codec, decode at offsets -5..+5 kHz, both slot mappings, inverted
 * deviation sense, deviation 1.6..3.2 kHz, +-150 ppm symbol clock, injected byte
 * errors (12 per codeword corrected, 13 not), an extended (518 byte) frame,
 * Eb/N0 sweep (threshold reported), noise only (no false frames), timing.
 */
#include "sonde_iq.h"
#include "rs41_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS      160000.0
#define IF_HZ   12000.0
#define BLOCK   2048

static int g_fail;
#define CHECK(c, ...) do { if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd32(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (uint32_t)(g_rng >> 16); }
static double urand(void) { return ((rnd32() >> 8) + 0.5) * (1.0 / 16777216.0); }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

/* ------------------------------------------------------------------ frame builder */

#define LAT0  (-34.93)
#define LON0  (138.60)
#define ALT0  (12345.0)
#define SER0  "T4321987"

static void llh_to_ecef(double lat, double lon, double h, double *x, double *y, double *z)
{
    const double a = 6378137.0, f = 1.0 / 298.257223563, e2 = f * (2.0 - f);
    double p = lat * M_PI / 180.0, l = lon * M_PI / 180.0;
    double N = a / sqrt(1.0 - e2 * sin(p) * sin(p));
    *x = (N + h) * cos(p) * cos(l);
    *y = (N + h) * cos(p) * sin(l);
    *z = (N * (1.0 - e2) + h) * sin(p);
}

static void put16(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i)); }

static int add_block(uint8_t *f, int pos, uint8_t id, const uint8_t *d, int len)
{
    f[pos] = id; f[pos + 1] = (uint8_t)len;
    memcpy(f + pos + 2, d, (size_t)len);
    put16(f + pos + 2 + len, rs41_crc16(d, (size_t)len));
    return pos + 2 + len + 2;
}

typedef struct { double lat, lon, alt, ve, vn, vu; int frame; int ext; } truth_t;

/* builds a de-whitened frame with RS parity; returns its length */
static int build_frame(uint8_t *f, const truth_t *t)
{
    static const uint8_t hdr[8] = { 0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60 };
    int len = t->ext ? RS41_FRAME_EXT : RS41_FRAME_STD;
    memset(f, 0, RS41_FRAME_EXT);
    memcpy(f, hdr, 8);
    f[56] = t->ext ? 0xF0 : 0x0F;
    uint8_t d[96];
    int pos = 57;

    memset(d, 0, sizeof d);                              /* 0x79 status, 40 bytes */
    put16(d, (unsigned)t->frame);
    memcpy(d + 2, SER0, 8);
    d[10] = 29;                                          /* 2.9 V */
    static const uint8_t frags[4] = { 0x00, 0x02, 0x31, 0x32 };
    uint8_t fr = frags[t->frame & 3];
    d[23] = fr;
    uint8_t *c = d + 24;
    if (fr == 0x00) { c[2] = 0x80; c[3] = 39; }          /* 400000 + 39*40 + 0x80*10/64 = 401580 kHz */
    if (fr == 0x02) { c[11] = 1; put16(c + 7, 0xFFFF); }
    if (fr == 0x31) { put16(c + 6, 30600); }
    if (fr == 0x32) { put16(c + 0, 0xFFFF); }
    pos = add_block(f, pos, 0x79, d, 40);

    for (int i = 0; i < 42; ++i) d[i] = (uint8_t)rnd32();
    pos = add_block(f, pos, 0x7A, d, 42);

    for (int i = 0; i < 30; ++i) d[i] = (uint8_t)rnd32();
    put16(d, 2345);                                      /* GPS week */
    put32(d + 2, (uint32_t)(3 * 86400 + 12 * 3600 + 34 * 60 + 56 + 18) * 1000u + 0u * (uint32_t)t->frame);
    pos = add_block(f, pos, 0x7C, d, 30);

    for (int i = 0; i < 89; ++i) d[i] = (uint8_t)rnd32();
    pos = add_block(f, pos, 0x7D, d, 89);

    double x, y, z;
    llh_to_ecef(t->lat, t->lon, t->alt, &x, &y, &z);
    double p = t->lat * M_PI / 180.0, l = t->lon * M_PI / 180.0;
    double vx = -sin(l) * t->ve - sin(p) * cos(l) * t->vn + cos(p) * cos(l) * t->vu;
    double vy =  cos(l) * t->ve - sin(p) * sin(l) * t->vn + cos(p) * sin(l) * t->vu;
    double vz =  cos(p) * t->vn + sin(p) * t->vu;
    memset(d, 0, 21);
    put32(d, (uint32_t)(int32_t)lround(x * 100.0));
    put32(d + 4, (uint32_t)(int32_t)lround(y * 100.0));
    put32(d + 8, (uint32_t)(int32_t)lround(z * 100.0));
    put16(d + 12, (uint16_t)(int16_t)lround(vx * 100.0));
    put16(d + 14, (uint16_t)(int16_t)lround(vy * 100.0));
    put16(d + 16, (uint16_t)(int16_t)lround(vz * 100.0));
    d[18] = 9; d[19] = 3; d[20] = 12;
    pos = add_block(f, pos, 0x7B, d, 21);

    if (t->ext) {                                         /* 0x7E aux, then 0x76 to the end */
        for (int i = 0; i < 40; ++i) d[i] = (uint8_t)rnd32();
        pos = add_block(f, pos, 0x7E, d, 40);
    }
    int zl = len - pos - 4;
    memset(d, 0, sizeof d);
    if (zl > (int)sizeof d) {                             /* long padding */
        uint8_t big[256] = { 0 };
        pos = add_block(f, pos, 0x76, big, zl);
    } else pos = add_block(f, pos, 0x76, d, zl);
    if (pos != len) { printf("builder: pos %d != len %d\n", pos, len); exit(2); }

    for (int c2 = 0; c2 < 2; ++c2) {
        uint8_t cw[255] = { 0 };
        for (int i = 0; i < 231; ++i) { int q = 56 + 2 * i + c2; cw[24 + i] = q < len ? f[q] : 0; }
        rs41_rs_encode(cw);
        memcpy(f + 8 + 24 * c2, cw, 24);
    }
    return len;
}

/* ------------------------------------------------------------------ transmitter */

typedef struct {
    double off_hz, dev_hz, bt, ebn0_db, amp, ppm;
    int    swap, inv, frames, ext;
    int    err_cw[2];          /* byte errors injected per codeword (frame 0 only: all frames) */
    int    no_signal;
    int    garbage;            /* valid header, random bytes after it (parser fuzz) */
} txcfg_t;

typedef struct {
    int n, ok_pos, ok_status, rs_ok, rs_corr, inverted, crc_bad_frames;
    int freq_ok, bk_ok, time_ok;
    double off_sum; double snr_sum;
    double max_pos_err;
    int last_frame;
} result_t;

static uint8_t *g_bits;        /* one bit per symbol */
static int g_nbits;

static void cb(const rs41_frame_t *f, void *user)
{
    result_t *r = user;
    r->n++;
    if (f->rs_ok) { r->rs_ok++; r->rs_corr += f->rs_errors[0] + f->rs_errors[1]; }
    if (f->crc_bad) r->crc_bad_frames++;
    if (f->inverted) r->inverted++;
    r->off_sum += f->freq_offset_hz;
    r->snr_sum += f->snr_db;
    if (f->have_status && !strcmp(f->serial, SER0) && f->batt_v > 2.85f && f->batt_v < 2.95f) r->ok_status++;
    if (f->have_pos) {
        double dn = (f->lat - LAT0) * 111000.0, de = (f->lon - LON0) * 111000.0 * cos(LAT0 * M_PI / 180.0);
        double e = sqrt(dn * dn + de * de + (f->alt_m - ALT0) * (f->alt_m - ALT0));
        if (e > r->max_pos_err) r->max_pos_err = e;
        if (e < 1.0 && fabsf(f->vel_h - 12.0f) < 0.05f && fabsf(f->heading - 60.0f) < 0.5f &&
            fabsf(f->climb - 5.0f) < 0.05f && f->sats == 9)
            r->ok_pos++;
    }
    if (f->tx_freq_khz == 401580) r->freq_ok++;
    if (f->burstkill == 1 && f->bursttimer_s == 30600) r->bk_ok++;
    if (f->have_time && f->gps_week == 2345 && f->utc_h == 12 && f->utc_m == 34 && f->utc_s == 56) r->time_ok++;
    r->last_frame = f->frame;
}

/* GFSK frequency pulse: rect(T) convolved with the Gaussian of bandwidth BT */
static double gpulse(double u, double bt)
{
    double s = sqrt(log(2.0)) / (2.0 * M_PI * bt);       /* Gaussian sigma, symbols */
    return 0.5 * (erf((u + 0.5) / (sqrt(2.0) * s)) - erf((u - 0.5) / (sqrt(2.0) * s)));
}

static void make_bits(const txcfg_t *c)
{
    /* per second: 4800 bits; frame starts after 600 random bits */
    g_nbits = (c->frames + 1) * RS41_BAUD;
    free(g_bits);
    g_bits = malloc((size_t)g_nbits);
    for (int i = 0; i < g_nbits; ++i) g_bits[i] = rnd32() & 1;
    if (c->no_signal) return;
    uint8_t f[RS41_FRAME_EXT];
    for (int k = 0; k < c->frames; ++k) {
        truth_t t = { LAT0, LON0, ALT0, 12.0 * sin(60.0 * M_PI / 180.0), 12.0 * cos(60.0 * M_PI / 180.0), 5.0, 1000 + k, c->ext };
        int len = build_frame(f, &t);
        if (c->garbage) for (int i = 8; i < len; ++i) f[i] = (uint8_t)rnd32();
        for (int i = 0; i < len; ++i) f[i] ^= rs41_whitening[i & 63];
        for (int cw = 0; cw < 2; ++cw) {                   /* byte errors in codeword cw's data bytes */
            int used[RS41_FRAME_EXT] = { 0 };
            for (int e = 0; e < c->err_cw[cw]; ++e) {
                int q;
                do { q = 56 + 2 * (int)(rnd32() % 132) + cw; } while (used[q]);
                used[q] = 1;
                f[q] ^= (uint8_t)(1 + rnd32() % 255);
            }
        }
        int b0 = (k + 1) * RS41_BAUD - 4200;
        for (int i = 0; i < len; ++i)
            for (int b = 0; b < 8; ++b) g_bits[b0 + 8 * i + b] = (f[i] >> b) & 1;
    }
}

static void run(const txcfg_t *c, result_t *r)
{
    memset(r, 0, sizeof *r);
    r->last_frame = -1;
    make_bits(c);
    static sonde_iq_sample_t ring[SONDE_IQ_RING_DEFAULT];
    static sonde_iq_t siq;
    sonde_iq_init(&siq, ring, SONDE_IQ_RING_DEFAULT);
    sonde_iq_set_shift(&siq, (float)IF_HZ);
    sonde_iq_set_iq(&siq, c->swap, c->inv);
    sonde_iq_enable(&siq, 1);
    rs41_rx_t *rx = rs41_rx_create(SONDE_IQ_FS_OUT, cb, r);

    const double T = FS / (RS41_BAUD * (1.0 + c->ppm * 1e-6));   /* samples per symbol */
    const double amp = c->amp;
    /* Eb/N0 = A^2 Fs / (sigma^2 4800); sigma^2 = complex noise power per sample */
    const double sigma = c->no_signal ? amp * 0.5 : amp * sqrt(FS / RS41_BAUD / pow(10.0, c->ebn0_db / 10.0));
    const double s_amp = c->no_signal ? 0.0 : amp;
    long nsamp = (long)((g_nbits - 8) * T);
    double ph = 0.0;
    int16_t blk[2 * BLOCK];
    sonde_iq_sample_t rd[1024];
    long n = 0;
    while (n < nsamp) {
        for (int i = 0; i < BLOCK; ++i, ++n) {
            double u = n / T;
            int k0 = (int)u;
            double fdev = 0.0;
            for (int k = k0 - 3; k <= k0 + 3; ++k) {
                if (k < 0 || k >= g_nbits) continue;
                fdev += (g_bits[k] ? 1.0 : -1.0) * gpulse(u - k - 0.5, c->bt);
            }
            ph += 2.0 * M_PI * (IF_HZ + c->off_hz + c->dev_hz * fdev) / FS;
            if (ph > M_PI) ph -= 2.0 * M_PI;
            double I = s_amp * cos(ph) + sigma * M_SQRT1_2 * gauss();
            double Q = s_amp * sin(ph) + sigma * M_SQRT1_2 * gauss();
            double sl_q = c->inv ? -Q : Q, sl_i = I;          /* rx: q = L (or R if swap), then negate */
            double L = c->swap ? sl_i : sl_q, R = c->swap ? sl_q : sl_i;
            long li = lround(L), ri = lround(R);
            if (li > 32767) li = 32767;
            if (li < -32768) li = -32768;
            if (ri > 32767) ri = 32767;
            if (ri < -32768) ri = -32768;
            blk[2 * i] = (int16_t)li; blk[2 * i + 1] = (int16_t)ri;
        }
        sonde_iq_process(&siq, blk, BLOCK);
        size_t m;
        while ((m = sonde_iq_read(&siq, rd, 1024)) > 0) rs41_rx_process(rx, (const int16_t *)rd, m);
    }
    CHECK(sonde_iq_take_overruns(&siq) == 0, "ring overrun");
    rs41_rx_destroy(rx);
}

/* ------------------------------------------------------------------ tests */

static void test_rs(void)
{
    int bad = 0, miss = 0;
    for (int trial = 0; trial < 2000; ++trial) {
        uint8_t cw[255], ref[255];
        for (int i = 24; i < 255; ++i) cw[i] = (uint8_t)rnd32();
        rs41_rs_encode(cw);
        memcpy(ref, cw, sizeof cw);
        if (rs41_rs_decode(cw, NULL) != 0) bad++;
        int ne = trial % 14;                                /* 0..13 errors */
        int used[255] = { 0 };
        for (int e = 0; e < ne; ++e) {
            int q; do { q = (int)(rnd32() % 255); } while (used[q]);
            used[q] = 1;
            cw[q] ^= (uint8_t)(1 + rnd32() % 255);
        }
        int r = rs41_rs_decode(cw, NULL);
        if (ne <= 12) { if (r != ne || memcmp(cw, ref, 255)) bad++; }
        else if (r >= 0 && !memcmp(cw, ref, 255)) bad++;    /* 13: cannot come back right */
        else if (r < 0) miss++;
    }
    CHECK(bad == 0, "RS: %d wrong results", bad);
    printf("RS(255,231): 0..12 errors corrected in all trials; 13 errors flagged uncorrectable in %d/%d\n", miss, 2000 / 14);
    uint8_t z[5] = { 0x31, 0x32, 0x33, 0x34, 0x35 };       /* CRC-16/CCITT-FALSE check value */
    uint8_t s9[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    CHECK(rs41_crc16(s9, 9) == 0x29B1, "crc16(\"123456789\") = %04x", rs41_crc16(s9, 9));
    (void)z;
}

static txcfg_t base(void)
{
    txcfg_t c = { .off_hz = 3000, .dev_hz = 2400, .bt = 0.5, .ebn0_db = 25, .amp = 3000, .frames = 6 };
    return c;
}

static void expect_all(const char *name, const txcfg_t *c, int need_rs)
{
    result_t r;
    run(c, &r);
    int want = c->frames;
    printf("%-38s frames %d/%d pos %d status %d rs_ok %d corr %d inv %d off %.0f Hz snr %.1f dB\n",
           name, r.n, want, r.ok_pos, r.ok_status, r.rs_ok, r.rs_corr, r.inverted,
           r.n ? r.off_sum / r.n : 0.0, r.n ? r.snr_sum / r.n : 0.0);
    CHECK(r.n == want && r.ok_pos == want && r.ok_status == want, "%s: decoded %d pos %d status %d of %d (max pos err %.2f m)",
          name, r.n, r.ok_pos, r.ok_status, want, r.max_pos_err);
    if (need_rs) CHECK(r.rs_ok == want, "%s: rs_ok %d", name, r.rs_ok);
    if (r.n) CHECK(fabs(r.off_sum / r.n - c->off_hz) < 150.0, "%s: AFC offset %.0f vs %.0f", name, r.off_sum / r.n, c->off_hz);
}

int main(int argc, char **argv)
{
    printf("rs41_rx state %zu bytes, sonde_iq_t %zu bytes, ring %zu bytes\n",
           rs41_rx_state_size(), sizeof(sonde_iq_t), sizeof(sonde_iq_sample_t) * SONDE_IQ_RING_DEFAULT);
    test_rs();
    int quick = argc > 1 && !strcmp(argv[1], "quick");

    /* field contents + slot mappings */
    for (int sw = 0; sw < 2; ++sw)
        for (int iv = 0; iv < 2; ++iv) {
            txcfg_t c = base();
            c.swap = sw; c.inv = iv;
            char nm[64]; snprintf(nm, sizeof nm, "iq_swap %d q_invert %d (+3 kHz)", sw, iv);
            result_t r;
            run(&c, &r);
            printf("%-38s frames %d/%d pos %d freq %d bk %d time %d rs_corr %d off %.0f Hz\n", nm, r.n, c.frames,
                   r.ok_pos, r.freq_ok, r.bk_ok, r.time_ok, r.rs_corr, r.n ? r.off_sum / r.n : 0.0);
            CHECK(r.n == c.frames && r.ok_pos == c.frames && r.ok_status == c.frames && r.rs_ok == c.frames,
                  "%s: %d/%d frames, pos %d", nm, r.n, c.frames, r.ok_pos);
            CHECK(r.freq_ok >= 1 && r.bk_ok >= 1 && r.time_ok == c.frames, "%s: calib freq %d bk %d time %d", nm, r.freq_ok, r.bk_ok, r.time_ok);
            CHECK(r.last_frame == 1000 + c.frames - 1, "%s: last frame %d", nm, r.last_frame);
        }

    /* AFC range */
    const double offs[] = { -5000, -3000, 0, 3000, 5000 };
    for (int i = 0; i < 5; ++i) {
        txcfg_t c = base(); c.off_hz = offs[i]; c.ebn0_db = 18;
        char nm[64]; snprintf(nm, sizeof nm, "offset %+.0f Hz, Eb/N0 18 dB", offs[i]);
        expect_all(nm, &c, 1);
    }
    /* polarity, deviation, clock */
    { txcfg_t c = base(); c.dev_hz = -2400; expect_all("inverted deviation sense", &c, 1); }
    { txcfg_t c = base(); c.dev_hz = 1600; expect_all("deviation 1.6 kHz", &c, 1); }
    { txcfg_t c = base(); c.dev_hz = 3200; expect_all("deviation 3.2 kHz", &c, 1); }
    { txcfg_t c = base(); c.bt = 0.3; expect_all("BT 0.3", &c, 1); }
    { txcfg_t c = base(); c.ppm = 150; expect_all("symbol clock +150 ppm", &c, 1); }
    { txcfg_t c = base(); c.ppm = -150; expect_all("symbol clock -150 ppm", &c, 1); }
    { txcfg_t c = base(); c.ext = 1; expect_all("extended 518-byte frame", &c, 1); }
    { txcfg_t c = base(); c.amp = 25000; c.ebn0_db = 30; expect_all("strong (int16 saturation)", &c, 1); }
    { txcfg_t c = base(); c.amp = 300; c.ebn0_db = 20; expect_all("weak (-40 dBFS)", &c, 1); }

    /* RS with injected byte errors */
    {
        txcfg_t c = base(); c.err_cw[0] = 12; c.err_cw[1] = 12;
        result_t r; run(&c, &r);
        printf("%-38s frames %d rs_ok %d corrected %d (expect %d)\n", "12+12 byte errors", r.n, r.rs_ok, r.rs_corr, 24 * c.frames);
        CHECK(r.rs_ok == c.frames && r.rs_corr == 24 * c.frames && r.ok_pos == c.frames, "RS 12+12: rs_ok %d corr %d pos %d", r.rs_ok, r.rs_corr, r.ok_pos);
        c.err_cw[0] = 13; c.err_cw[1] = 0;
        run(&c, &r);
        printf("%-38s frames %d rs_ok %d crc_bad %d pos %d\n", "13 byte errors (uncorrectable)", r.n, r.rs_ok, r.crc_bad_frames, r.ok_pos);
        CHECK(r.rs_ok == 0, "RS 13 errors: rs_ok %d", r.rs_ok);
    }

    /* noise only: no frames delivered */
    {
        txcfg_t c = base(); c.no_signal = 1; c.frames = 10;
        result_t r; run(&c, &r);
        printf("%-38s frames %d\n", "noise only, 10 s", r.n);
        CHECK(r.n == 0, "noise only: %d frames", r.n);
    }

    /* headers followed by random bytes: nothing valid may come out (and, under
     * the sanitizers, the block walker must stay in bounds) */
    {
        txcfg_t c = base(); c.garbage = 1; c.frames = 30;
        result_t r; run(&c, &r);
        printf("%-38s frames %d pos %d\n", "30 headers + random bytes", r.n, r.ok_pos);
        CHECK(r.ok_pos == 0 && r.rs_ok == 0, "garbage: pos %d rs_ok %d", r.ok_pos, r.rs_ok);
    }

    /* sensitivity */
    if (!quick) {
        printf("Eb/N0 sweep (+3 kHz offset, 20 frames each; C/N0 = Eb/N0 + 36.8 dB-Hz):\n");
        double thr = 99;
        for (double e = 6.0; e <= 16.0; e += 1.0) {
            txcfg_t c = base(); c.ebn0_db = e; c.frames = 20;
            result_t r; run(&c, &r);
            printf("  Eb/N0 %4.1f dB  C/N0 %4.1f dB-Hz: position %2d/20  rs_ok %2d  RS bytes corrected %4d  eye SNR %.1f dB\n",
                   e, e + 10.0 * log10(4800.0), r.ok_pos, r.rs_ok, r.rs_corr, r.n ? r.snr_sum / r.n : 0.0);
            if (r.ok_pos >= 18 && thr > 98) thr = e;
            if (r.ok_pos < 18) thr = 99;
        }
        printf("threshold (>= 90%% frames with position): Eb/N0 %.0f dB (C/N0 %.1f dB-Hz)\n", thr, thr + 10.0 * log10(4800.0));
        CHECK(thr <= 13.0, "sensitivity threshold %.0f dB", thr);
    }

    /* host timing of the ISR front end */
    {
        static sonde_iq_sample_t ring[SONDE_IQ_RING_DEFAULT];
        static sonde_iq_t s;
        static int16_t blk[2 * BLOCK];
        for (int i = 0; i < 2 * BLOCK; ++i) blk[i] = (int16_t)(rnd32() & 0xFFF);
        sonde_iq_init(&s, ring, SONDE_IQ_RING_DEFAULT);
        sonde_iq_set_shift(&s, 12000.0f);
        sonde_iq_enable(&s, 1);
        clock_t t0 = clock();
        int reps = 2000;
        for (int k = 0; k < reps; ++k) { sonde_iq_process(&s, blk, BLOCK); sonde_iq_flush(&s); }
        double ns = (double)(clock() - t0) / CLOCKS_PER_SEC * 1e9 / ((double)reps * BLOCK);
        printf("sonde_iq_process host: %.1f ns per 160 kHz frame\n", ns);
    }

    free(g_bits);
    printf(g_fail ? "test_rs41: %d FAILED\n" : "test_rs41: all passed\n", g_fail);
    return g_fail != 0;
}

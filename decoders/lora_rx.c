/* lora_rx.c — LoRa receiver PHY, see lora_rx.h. GPLv3 (Malahit-DSP open firmware).
 *
 * Signal model at fs = BW, N = 2^SF samples per symbol. Base up-chirp
 * c(n) = exp(j 2 pi (n^2 / 2N - n / 2)) (N-periodic, c(N-n) = c(n)); symbol s
 * is c(n + s), dechirp x(n) c*(n) gives a tone in FFT bin s. A window that
 * starts tau samples before the symbol (signal delayed by tau) of a signal with
 * carrier offset D bins shows an up-chirp at bin D - tau and a down-chirp
 * (dechirped with c(n)) at bin D + tau.
 */
#include "lora_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "fft/kiss_fft.h"

#ifdef LORA_RX_DEBUG
#include <stdio.h>
#define DBG(...) printf(__VA_ARGS__)
#else
#define DBG(...) do { } while (0)
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RING_EXTRA  64
#define MAXPTS      64
#define TOPN        8

enum { ST_DETECT = 0, ST_SYNC, ST_DOWN2, ST_DATA };

struct lora_rx {
    lora_rx_cfg_t c;
    lora_rx_cb cb;
    void *user;
    int sf, N;
    bool ldro;
    float bin_hz, theta_base;
    size_t mem;

    /* NCO to the resampler's band centre (only when that is not 0 Hz) */
    int   mix_on, mix_ren;
    float mre, mim, msr, msi;
    float center0, center;    /* resampler band centre: designed / now (moved onto the CFO in a packet) */
    float extra_bins;         /* (center0 - center) / bin_hz */

    /* polyphase resampler 160 kHz -> BW: L phases of K taps, history duplicated */
    int   L, M, K, acc, hpos;
    float *h, *hx;            /* taps [phase][K]; history re,im interleaved, 2K complex (duplicated) */

    /* sample ring at fs = BW; ridx can run ahead of the data (avail < 0) */
    kiss_fft_cpx *ring;
    int   cap, widx, ridx, avail;

    kiss_fft_cfg fft;
    kiss_fft_cpx *fin, *fout, *chirp;     /* fout doubles as the |X|^2 array */
    lora_fft_fn fft_fn;                   /* optional platform FFT (in place on fin) */
    void *fft_ctx;
    float pk, tot;                        /* last FFT: peak power, total power */

    uint32_t nin;
    int   state;

    /* detection / sync */
    int   run, prev_k, nwin, hist_n;
    float u_ref;                          /* latest preamble peak (follows the timing drift) */
    int   hist[3];                        /* up-chirp peaks of the last 3 windows (latest last) */
    int   prev_kd;                        /* previous window, down-dechirped: peak, fraction, power ratio */
    float prev_dd, prev_ratio;
    double tw;                            /* current window start, symbols since the run began */
    float pt_t[MAXPTS], pt_u[MAXPTS];
    int   npts;
    float d1;
    int   d1k;
    double t_d1;

    /* packet */
    float delta, rate;        /* CFO (bins), timing drift (samples per symbol, + = TX late) */
    double tfrac;             /* timing correction not yet applied (samples) */
    int   nsym, nsym_total, blk, pkt_len, pkt_cr, pkt_crc, nnib;
    float llr[8][12];
    uint8_t nib[2 * LORA_MAX_PAYLOAD + 32];
    uint8_t bytes[LORA_MAX_PAYLOAD + 4];
    double sig_acc, nb_acc;
    int   n_acc;

    lora_rx_stats_t st;
};

/* ---------------------------------------------------------------- helpers */

void lora_rx_default_cfg(lora_rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    c->sf = 11;
    c->bw_hz = 250000;
    c->cr = 1;
    c->sync_word = 0x2B;
    c->preamble_len = 16;
    c->ldro = -1;
    c->has_crc = true;
    c->chan_hz = 0.0f;
    c->band_center_hz = 0.0f;
    c->band_half_hz = 72000.0f;
    c->detect_run = 3;
    c->sync_strict = 0;
}

bool lora_ldro(const lora_rx_cfg_t *c)
{
    if (c->ldro >= 0) return c->ldro != 0;
    /* RadioLib / Semtech: on when the symbol is >= 16 ms */
    return (double)(1u << c->sf) / (double)c->bw_hz >= 0.016;
}

static inline int cdist(int a, int b, int N)
{
    int d = (a - b) & (N - 1);
    return d > N / 2 ? N - d : d;
}

static inline int wrap_s(int k, int N) { k &= N - 1; return k >= N / 2 ? k - N : k; }

uint8_t lora_whitening_byte(int i)
{
    uint8_t s = 0xFF;
    for (int k = 0; k < i; ++k) {
        int b = ((s >> 7) ^ (s >> 5) ^ (s >> 4) ^ (s >> 3)) & 1;
        s = (uint8_t)((s << 1) | b);
    }
    return s;
}

static inline uint8_t white_next(uint8_t s)
{
    int b = ((s >> 7) ^ (s >> 5) ^ (s >> 4) ^ (s >> 3)) & 1;
    return (uint8_t)((s << 1) | b);
}

uint8_t lora_hamming_enc(uint8_t nib, int cr)
{
    /* gr-lora_sdr: data_bin MSB first, codeword = data LSB first then parity */
    int D0 = (nib >> 3) & 1, D1 = (nib >> 2) & 1, D2 = (nib >> 1) & 1, D3 = nib & 1;
    int p0 = D3 ^ D2 ^ D1, p1 = D2 ^ D1 ^ D0, p2 = D3 ^ D2 ^ D0, p3 = D3 ^ D1 ^ D0;
    int p4 = D0 ^ D1 ^ D2 ^ D3;
    if (cr == 1) return (uint8_t)(D3 << 4 | D2 << 3 | D1 << 2 | D0 << 1 | p4);
    int cw = D3 << 7 | D2 << 6 | D1 << 5 | D0 << 4 | p0 << 3 | p1 << 2 | p2 << 1 | p3;
    return (uint8_t)(cw >> (4 - cr));
}

uint8_t lora_header_checksum(const uint8_t in[3])
{
    int c4 = ((in[0] >> 3) ^ (in[0] >> 2) ^ (in[0] >> 1) ^ in[0]) & 1;
    int c3 = ((in[0] >> 3) ^ (in[1] >> 3) ^ (in[1] >> 2) ^ (in[1] >> 1) ^ in[2]) & 1;
    int c2 = ((in[0] >> 2) ^ (in[1] >> 3) ^ in[1] ^ (in[2] >> 3) ^ (in[2] >> 1)) & 1;
    int c1 = ((in[0] >> 1) ^ (in[1] >> 2) ^ in[1] ^ (in[2] >> 2) ^ (in[2] >> 1) ^ in[2]) & 1;
    int c0 = (in[0] ^ (in[1] >> 1) ^ (in[2] >> 3) ^ (in[2] >> 2) ^ (in[2] >> 1) ^ in[2]) & 1;
    return (uint8_t)(c4 << 4 | c3 << 3 | c2 << 2 | c1 << 1 | c0);
}

static uint16_t crc16_ccitt(const uint8_t *p, int n)
{
    uint16_t crc = 0;
    for (int i = 0; i < n; ++i) {
        uint8_t b = p[i];
        for (int k = 0; k < 8; ++k) {
            if (((crc & 0x8000) >> 8) ^ (b & 0x80)) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
            b <<= 1;
        }
    }
    return crc;
}

uint16_t lora_payload_crc(const uint8_t *p, int len)
{
    /* Semtech: CRC-CCITT over all but the last two bytes, xor'ed with them */
    if (len <= 0) return 0;
    if (len == 1) return p[0];
    uint16_t crc = crc16_ccitt(p, len - 2);
    return (uint16_t)(crc ^ p[len - 1] ^ (p[len - 2] << 8));
}

int lora_num_symbols(const lora_rx_cfg_t *c, int len)
{
    int sf_app = lora_ldro(c) ? c->sf - 2 : c->sf;
    int rem = 2 * len + (c->has_crc ? 4 : 0) - (c->sf - 7);
    int blocks = rem > 0 ? (rem + sf_app - 1) / sf_app : 0;
    return 8 + blocks * (4 + c->cr);
}

static inline unsigned gray_inv(unsigned x)
{
    unsigned y = x;
    for (unsigned s = x >> 1; s; s >>= 1) y ^= s;
    return y;
}

static bool cfg_ok(const lora_rx_cfg_t *c)
{
    if (c->sf < 7 || c->sf > 12) return false;
    if (c->bw_hz != 62500 && c->bw_hz != 125000 && c->bw_hz != 250000) return false;
    if (c->cr < 1 || c->cr > 4) return false;
    return true;
}

int lora_encode(const lora_rx_cfg_t *c, const uint8_t *p, int len, uint16_t *sym, int max_sym)
{
    if (!cfg_ok(c) || len < 0 || len > LORA_MAX_PAYLOAD) return 0;
    const int sf = c->sf, N = 1 << sf;
    const bool ldro = lora_ldro(c);
    int nsym = lora_num_symbols(c, len);
    if (nsym > max_sym) return 0;

    uint8_t nib[2 * LORA_MAX_PAYLOAD + 32];
    int nn = 0;
    nib[nn++] = (uint8_t)(len >> 4);
    nib[nn++] = (uint8_t)(len & 15);
    nib[nn++] = (uint8_t)((c->cr << 1) | (c->has_crc ? 1 : 0));
    uint8_t chk = lora_header_checksum(nib);
    nib[nn++] = (uint8_t)(chk >> 4);
    nib[nn++] = (uint8_t)(chk & 15);
    uint8_t w = 0xFF;
    for (int i = 0; i < len; ++i) {
        uint8_t b = p[i] ^ w;
        w = white_next(w);
        nib[nn++] = b & 15;
        nib[nn++] = b >> 4;
    }
    if (c->has_crc) {
        uint16_t crc = lora_payload_crc(p, len);
        nib[nn++] = crc & 15;
        nib[nn++] = (crc >> 4) & 15;
        nib[nn++] = (crc >> 8) & 15;
        nib[nn++] = (crc >> 12) & 15;
    }

    int ni = 0, ns = 0;
    for (int blk = 0; ns < nsym; ++blk) {
        const bool reduced = blk == 0 || ldro;
        const int sf_app = reduced ? sf - 2 : sf;
        const int cr_app = blk == 0 ? 4 : c->cr;
        const int cw_len = 4 + cr_app;
        uint8_t cw[12];
        for (int k = 0; k < sf_app; ++k) {
            uint8_t n = ni < nn ? nib[ni] : 0;
            ni++;
            cw[k] = lora_hamming_enc(n, cr_app);
        }
        for (int i = 0; i < cw_len; ++i) {
            unsigned word = 0;
            for (int j = 0; j < sf_app; ++j) {
                int k = ((i - j - 1) % sf_app + sf_app) % sf_app;
                int bit = (cw[k] >> (cw_len - 1 - i)) & 1;
                word |= (unsigned)bit << (sf_app - 1 - j);
            }
            unsigned v = gray_inv(word);
            if (reduced) v <<= 2;
            sym[ns++] = (uint16_t)((v + 1) & (N - 1));
        }
    }
    return nsym;
}

/* ML soft decision of one block: llr[i][j] = bit j (MSB first) of symbol i,
 * positive = 1. Writes sf_app nibbles. */
static void decode_block(float llr[][12], int cw_len, int sf_app, int cr_app, uint8_t *out)
{
    uint8_t cws[16];
    for (int d = 0; d < 16; ++d) cws[d] = lora_hamming_enc((uint8_t)d, cr_app);
    for (int k = 0; k < sf_app; ++k) {
        float L[8];
        for (int i = 0; i < cw_len; ++i) {
            int j = ((i - k - 1) % sf_app + sf_app) % sf_app;
            L[i] = llr[i][j];
        }
        float best = -1e30f;
        int bd = 0;
        for (int d = 0; d < 16; ++d) {
            float s = 0.0f;
            for (int i = 0; i < cw_len; ++i)
                s += ((cws[d] >> (cw_len - 1 - i)) & 1) ? L[i] : -L[i];
            if (s > best) { best = s; bd = d; }
        }
        out[k] = (uint8_t)bd;
    }
}

static bool parse_header(const uint8_t *nib, int *len, int *cr, int *crc)
{
    uint8_t chk = lora_header_checksum(nib);
    uint8_t rx = (uint8_t)(((nib[3] & 1) << 4) | nib[4]);
    *len = nib[0] << 4 | nib[1];
    *cr = nib[2] >> 1;
    *crc = nib[2] & 1;
    return chk == rx && *cr >= 1 && *cr <= 4 && *len >= 1;
}

/* nibbles after the header -> payload bytes; returns crc_ok (false if no CRC) */
static bool assemble(const uint8_t *nib, int len, int has_crc, uint8_t *out)
{
    uint8_t w = 0xFF;
    for (int i = 0; i < len; ++i) {
        out[i] = (uint8_t)((nib[2 * i + 1] << 4 | nib[2 * i]) ^ w);
        w = white_next(w);
    }
    if (!has_crc) return false;
    const uint8_t *q = nib + 2 * len;
    uint16_t crc = (uint16_t)((q[1] << 4 | q[0]) | (q[3] << 4 | q[2]) << 8);
    return crc == lora_payload_crc(out, len);
}

int lora_decode_symbols(const lora_rx_cfg_t *c, const uint16_t *sym, int nsym, uint8_t *out, bool *crc_ok)
{
    *crc_ok = false;
    if (!cfg_ok(c) || nsym < 8) return -1;
    const int sf = c->sf, N = 1 << sf;
    const bool ldro = lora_ldro(c);
    uint8_t nib[2 * LORA_MAX_PAYLOAD + 32];
    int nn = 0, len = 0, cr = 0, crc = 0, total = 8, ns = 0;
    float llr[8][12];
    for (int blk = 0; ns < total; ++blk) {
        const bool reduced = blk == 0 || ldro;
        const int sf_app = reduced ? sf - 2 : sf;
        const int cr_app = blk == 0 ? 4 : cr;
        const int cw_len = 4 + cr_app;
        if (ns + cw_len > nsym) return -1;
        for (int i = 0; i < cw_len; ++i) {
            unsigned b = sym[ns++] & (N - 1);
            unsigned v = reduced ? (((b + 1) & (N - 1)) >> 2) : ((b - 1) & (N - 1));
            unsigned g = v ^ (v >> 1);
            for (int j = 0; j < sf_app; ++j) llr[i][j] = ((g >> (sf_app - 1 - j)) & 1) ? 1.0f : -1.0f;
        }
        decode_block(llr, cw_len, sf_app, cr_app, nib + nn);
        nn += sf_app;
        if (blk == 0) {
            if (!parse_header(nib, &len, &cr, &crc)) return -1;
            lora_rx_cfg_t c2 = *c;
            c2.cr = cr;
            c2.has_crc = crc != 0;
            total = lora_num_symbols(&c2, len);
        }
    }
    *crc_ok = assemble(nib + 5, len, crc, out);
    return len;
}

/* ---------------------------------------------------------------- receiver */

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 60; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* NCO ahead of the resampler: the band centre moves to 0 Hz */
static void set_center(lora_rx_t *rx, float center)
{
    rx->center = center;
    rx->extra_bins = (rx->center0 - center) / rx->bin_hz;
    rx->mix_on = fabsf(center) > 0.5f;
    double w = -2.0 * M_PI * center / LORA_FS_IN;
    rx->msr = (float)cos(w);
    rx->msi = (float)sin(w);
}

static int gcd(int a, int b) { while (b) { int t = a % b; a = b; b = t; } return a; }

static bool design_resampler(lora_rx_t *rx)
{
    const lora_rx_cfg_t *c = &rx->c;
    const double fs = LORA_FS_IN, bw = c->bw_hz;
    const double blo = c->band_center_hz - c->band_half_hz, bhi = c->band_center_hz + c->band_half_hz;
    double center, fc, tw;
    if (bw >= fs) {
        /* upsampling: keep the whole alias-free band, reject the images at fs - f */
        center = c->band_center_hz;
        fc = fs / 2.0;
        tw = fs / 2.0 - c->band_half_hz;
        if (tw < 4000.0) tw = 4000.0;
    } else {
        /* decimating to fs = BW: a BW-wide band around the channel, inside the codec band */
        double lo = fmax(blo, c->chan_hz - bw / 2.0), hi = fmin(bhi, c->chan_hz + bw / 2.0);
        center = hi > lo ? 0.5 * (lo + hi) : c->chan_hz;
        fc = bw / 2.0;
        tw = bw >= 125000 ? 6000.0 : 4000.0;
    }
    int g = gcd(c->bw_hz, LORA_FS_IN);
    rx->L = c->bw_hz / g;
    rx->M = LORA_FS_IN / g;
    if (rx->L > 64) return false;
    /* Kaiser, 40 dB (images / aliases of the band land outside it or are noise
     * at -40 dB); length in input samples from the transition width 2*tw */
    const double A = 40.0, beta = 0.5842 * pow(A - 21.0, 0.4) + 0.07886 * (A - 21.0);
    int K = (int)ceil((A - 8.0) / (2.285 * 2.0 * M_PI * (2.0 * tw) / fs)) + 1;
    K = (K + 3) & ~3;
    if (K < 16) K = 16;
    if (K > 64) K = 64;
    rx->K = K;
    const int L = rx->L, n = L * K;
    double *proto = malloc(sizeof(double) * (size_t)n);
    rx->h = malloc(sizeof(float) * (size_t)n);
    rx->hx = calloc(4 * (size_t)K, sizeof(float));
    if (!proto || !rx->h || !rx->hx) { free(proto); return false; }
    rx->mem += sizeof(float) * ((size_t)n + 4 * (size_t)K);
    const double fsu = fs * L, mid = (n - 1) / 2.0, i0b = bessel_i0(beta), f = fc / fsu;
    double sum = 0.0;
    for (int i = 0; i < n; ++i) {
        double t = i - mid, r = t / (mid + 0.5);
        double s = fabs(t) < 1e-9 ? 2.0 * f : sin(2.0 * M_PI * f * t) / (M_PI * t);
        proto[i] = s * bessel_i0(beta * sqrt(fmax(0.0, 1.0 - r * r))) / i0b;
        sum += proto[i];
    }
    for (int p = 0; p < L; ++p)
        for (int k = 0; k < K; ++k) rx->h[p * K + k] = (float)(proto[p + k * L] * L / sum);
    free(proto);

    rx->center0 = (float)center;
    set_center(rx, (float)center);
    rx->theta_base = (float)((c->chan_hz - center) / rx->bin_hz);
    return true;
}

lora_rx_t *lora_rx_create(const lora_rx_cfg_t *c, lora_rx_cb cb, void *user)
{
    if (!cfg_ok(c)) return NULL;
    lora_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->c = *c;
    if (rx->c.detect_run < 2) rx->c.detect_run = 2;
    if (rx->c.preamble_len < rx->c.detect_run + 2) rx->c.preamble_len = rx->c.detect_run + 2;
    if (rx->c.band_half_hz <= 0.0f) rx->c.band_half_hz = 72000.0f;
    rx->cb = cb;
    rx->user = user;
    rx->sf = c->sf;
    rx->N = 1 << c->sf;
    rx->ldro = lora_ldro(c);
    rx->bin_hz = (float)c->bw_hz / (float)rx->N;
    rx->mem = sizeof *rx;
    const int N = rx->N;

    rx->cap = N + RING_EXTRA;
    rx->ring = malloc(sizeof(kiss_fft_cpx) * (size_t)rx->cap);
    rx->fin = malloc(sizeof(kiss_fft_cpx) * (size_t)N);
    rx->fout = malloc(sizeof(kiss_fft_cpx) * (size_t)N);
    rx->chirp = malloc(sizeof(kiss_fft_cpx) * (size_t)N);
    size_t lenmem = 0;
    kiss_fft_alloc(N, 0, NULL, &lenmem);
    rx->fft = kiss_fft_alloc(N, 0, NULL, NULL);
    if (!rx->ring || !rx->fin || !rx->fout || !rx->chirp || !rx->fft || !design_resampler(rx)) {
        lora_rx_destroy(rx);
        return NULL;
    }
    rx->mem += sizeof(kiss_fft_cpx) * ((size_t)rx->cap + 3 * (size_t)N) + lenmem;
    /* up-dechirp reference c*(n) e^{-j 2 pi theta_base n / N} (known channel offset folded in) */
    for (int n = 0; n < N; ++n) {
        double cyc = (double)n * n / (2.0 * N) - n / 2.0 + (double)rx->theta_base * n / N;
        double ph = -2.0 * M_PI * (cyc - floor(cyc));
        rx->chirp[n].r = (float)cos(ph);
        rx->chirp[n].i = (float)sin(ph);
    }
    lora_rx_reset(rx);
    return rx;
}

void lora_rx_destroy(lora_rx_t *rx)
{
    if (!rx) return;
    free(rx->ring); free(rx->fin); free(rx->fout); free(rx->chirp);
    free(rx->h); free(rx->hx);
    free(rx->fft);
    free(rx);
}

size_t lora_rx_mem_bytes(const lora_rx_t *rx) { return rx ? rx->mem : 0; }

static void to_detect(lora_rx_t *rx)
{
    if (rx->center != rx->center0) set_center(rx, rx->center0);
    rx->state = ST_DETECT;
    rx->run = 0;
    rx->npts = 0;
    rx->tw = 0.0;
}

void lora_rx_reset(lora_rx_t *rx)
{
    rx->mre = 1.0f; rx->mim = 0.0f; rx->mix_ren = 0;
    rx->acc = 0; rx->hpos = 0;
    memset(rx->hx, 0, sizeof(float) * 4 * (size_t)rx->K);
    rx->widx = rx->ridx = rx->avail = 0;
    to_detect(rx);
}

void lora_rx_set_fft(lora_rx_t *rx, lora_fft_fn fn, void *ctx)
{
    rx->fft_ctx = ctx;
    rx->fft_fn = fn;
}

void lora_rx_get_stats(const lora_rx_t *rx, lora_rx_stats_t *s) { *s = rx->st; }
bool lora_rx_busy(const lora_rx_t *rx) { return rx->state == ST_DOWN2 || rx->state == ST_DATA; }

/* Dechirp the window at ridx (up: x c*, down: x c), remove theta_base + extra
 * bins, FFT, |X|^2 into fin (as float[N]). Returns the peak bin; rx->pk /
 * rx->tot set. */
static int window_fft(lora_rx_t *rx, float extra, int down)
{
    const int N = rx->N, cap = rx->cap;
    const kiss_fft_cpx *ring = rx->ring, *T = rx->chirp;
    kiss_fft_cpx *in = rx->fin;
    int idx = rx->ridx;
    if (!down && extra == 0.0f) {
        for (int n = 0; n < N; ++n) {
            const kiss_fft_cpx x = ring[idx], c = T[n];
            if (++idx == cap) idx = 0;
            in[n].r = x.r * c.r - x.i * c.i;
            in[n].i = x.r * c.i + x.i * c.r;
        }
    } else {
        /* down: conj(T) = c e^{+j theta_base}, so rotate by 2 theta_base more */
        const float theta = down ? 2.0f * rx->theta_base + extra : extra;
        const float cs = down ? -1.0f : 1.0f;
        double w = -2.0 * M_PI * theta / N;
        const float sr = (float)cos(w), si = (float)sin(w);
        float rr = 1.0f, ri = 0.0f;
        for (int n = 0; n < N; ++n) {
            const kiss_fft_cpx x = ring[idx];
            if (++idx == cap) idx = 0;
            const float cr = T[n].r, ci = cs * T[n].i;
            const float ar = x.r * cr - x.i * ci, ai = x.r * ci + x.i * cr;
            in[n].r = ar * rr - ai * ri;
            in[n].i = ar * ri + ai * rr;
            const float t = rr * sr - ri * si;
            ri = rr * si + ri * sr;
            rr = t;
        }
    }
    const kiss_fft_cpx *X;
    if (rx->fft_fn) { rx->fft_fn(rx->fft_ctx, (float *)rx->fin, N); X = rx->fin; }
    else { kiss_fft(rx->fft, rx->fin, rx->fout); X = rx->fout; }
    /* |X|^2 as float[N] over fout: float k overlays X[k/2], already read */
    float *pw = (float *)rx->fout;
    float best = -1.0f, tot = 0.0f;
    int bk = 0;
    for (int k = 0; k < N; ++k) {
        float p = X[k].r * X[k].r + X[k].i * X[k].i;
        pw[k] = p;
        tot += p;
        if (p > best) { best = p; bk = k; }
    }
    rx->pk = best;
    rx->tot = tot;
    return bk;
}

/* parabolic interpolation on |X| around bin k: offset in [-0.5, 0.5] */
static float peak_frac(const float *pw, int N, int k)
{
    float a = sqrtf(pw[(k - 1) & (N - 1)]), b = sqrtf(pw[k]), c = sqrtf(pw[(k + 1) & (N - 1)]);
    float den = a - 2.0f * b + c;
    if (den > -1e-20f) return 0.0f;
    float d = 0.5f * (a - c) / den;
    return d > 0.5f ? 0.5f : d < -0.5f ? -0.5f : d;
}

static void fit_line(const lora_rx_t *rx, float *a, float *b)
{
    const int n = rx->npts;
    *a = 0.0f; *b = 0.0f;
    if (n == 0) return;
    double tm = 0, um = 0;
    for (int i = 0; i < n; ++i) { tm += rx->pt_t[i]; um += rx->pt_u[i]; }
    tm /= n; um /= n;
    double stt = 0, stu = 0;
    for (int i = 0; i < n; ++i) {
        double dt = rx->pt_t[i] - tm;
        stt += dt * dt;
        stu += dt * (rx->pt_u[i] - um);
    }
    double slope = (n >= 4 && stt > 4.0) ? stu / stt : 0.0;
    double lim = rx->N * 80e-6;                   /* +-80 ppm */
    if (slope > lim) slope = lim;
    if (slope < -lim) slope = -lim;
    *b = (float)slope;
    *a = (float)(um - slope * tm);
}

/* per-bit LLRs (positive = 1) of one symbol from the |X|^2 array */
static void symbol_llrs(const lora_rx_t *rx, const float *pw, bool reduced, float *llr)
{
    const int N = rx->N, nb = reduced ? rx->sf - 2 : rx->sf;
    float tp[TOPN];
    int tk[TOPN];
    for (int i = 0; i < TOPN; ++i) { tp[i] = -1.0f; tk[i] = 0; }
    for (int k = 0; k < N; ++k) {
        float p = pw[k];
        if (p <= tp[TOPN - 1]) continue;
        int i = TOPN - 1;
        while (i > 0 && tp[i - 1] < p) { tp[i] = tp[i - 1]; tk[i] = tk[i - 1]; --i; }
        tp[i] = p; tk[i] = k;
    }
    unsigned g[TOPN];
    for (int i = 0; i < TOPN; ++i) {
        unsigned k = (unsigned)tk[i];
        unsigned v = reduced ? (((k + 1) & (unsigned)(N - 1)) >> 2) : ((k - 1) & (unsigned)(N - 1));
        g[i] = v ^ (v >> 1);
    }
    const float m0 = sqrtf(tp[0]);
    for (int j = 0; j < nb; ++j) {
        const int sh = nb - 1 - j;
        const unsigned b0 = (g[0] >> sh) & 1;
        float other = sqrtf(tp[TOPN - 1] > 0.0f ? tp[TOPN - 1] : 0.0f);
        for (int i = 1; i < TOPN; ++i)
            if (((g[i] >> sh) & 1) != b0) { other = sqrtf(tp[i]); break; }
        float l = m0 - other;
        llr[j] = b0 ? l : -l;
    }
}

static void finish_packet(lora_rx_t *rx)
{
    const int len = rx->pkt_len;
    bool ok = assemble(rx->nib + 5, len, rx->pkt_crc, rx->bytes);
    if (!rx->pkt_crc) rx->st.no_crc++;
    else if (!ok) { rx->st.crc_bad++; DBG("crc bad\n"); }
    else {
        rx->st.crc_ok++;
        if (rx->cb) {
            lora_pkt_t p;
            memset(&p, 0, sizeof p);
            const double N = rx->N;
            double sig = rx->n_acc ? rx->sig_acc / rx->n_acc : 0.0;
            double nb = rx->n_acc ? rx->nb_acc / rx->n_acc : 1e-30;
            double cover = (double)(2.0f * rx->c.band_half_hz) / rx->c.bw_hz;
            if (cover > 1.0) cover = 1.0;
            if (sig < 1e-30) sig = 1e-30;
            if (nb < 1e-30) nb = 1e-30;
            p.data = rx->bytes;
            p.len = len;
            p.sf = rx->sf;
            p.bw_hz = rx->c.bw_hz;
            p.cr = rx->pkt_cr;
            p.ldro = rx->ldro;
            p.has_crc = true;
            p.crc_ok = true;
            p.snr_db = (float)(10.0 * log10(sig / (N * nb)));
            p.level_dbfs = (float)(10.0 * log10(sig / (cover * N * N)));
            p.noise_dbfs = (float)(10.0 * log10(nb / (cover * N)));
            p.cfo_hz = rx->delta * rx->bin_hz;
            p.drift_ppm = (float)(-rx->rate / N * 1e6);
            p.nsym = rx->nsym;
            p.t_samples = rx->nin;
            rx->cb(&p, rx->user);
        }
    }
    to_detect(rx);
}

/* Move the symbol grid x samples later: whole samples through the window
 * advance, the fraction by delaying the resampler's output phase (1/M sample
 * steps). Only future samples change: when a window is processed the ring
 * holds exactly that window. */
static void apply_delay(lora_rx_t *rx, double x, int *adv)
{
    rx->tfrac += x;
    double fl = floor(rx->tfrac);
    int q = (int)fl;
    int units = (int)lrint((rx->tfrac - fl) * rx->M);
    if (units >= rx->M) { units -= rx->M; q++; }
    rx->tfrac -= q + (double)units / rx->M;
    *adv += q;
    rx->acc += units;
}

/* The second SFD down-chirp (window at ridx, peak kd / fine d2) is in; d1
 * from the first. Estimate CFO and timing, set up the payload. Returns the
 * window advance. */
static int start_payload(lora_rx_t *rx, int kd, float d2)
{
    const int N = rx->N;
    int adv;
    float d = rx->d1;
    if (cdist(kd, rx->d1k, N) <= 1) {
        float diff = d2 - rx->d1;
        if (diff > N / 2) diff -= N;
        if (diff < -N / 2) diff += N;
        d = rx->d1 + 0.5f * diff;
    }
    if (d < 0) d += N;
    if (d >= N) d -= N;
    float a, b;
    fit_line(rx, &a, &b);
#ifdef LORA_RX_DEBUG
    DBG("pts:");
    for (int i = 0; i < rx->npts; ++i) DBG(" %.1f:%.2f", rx->pt_t[i], rx->pt_u[i]);
    DBG("\n");
#endif
    float uD = a + b * (float)(rx->t_d1 + 1.0);
    float delta = 0.5f * (d + uD);
    while (delta >= N / 4) delta -= N / 2;
    while (delta < -N / 4) delta += N / 2;
    /* window misalignment (samples) at the D windows, extrapolated to the
     * payload (u drifts by b per symbol: timing moves by -b) */
    float tau = delta - uD - b * 1.75f;
    adv = N;
    rx->tfrac = 0.0;
    apply_delay(rx, N / 4 + (double)tau, &adv);
    rx->delta = delta;
    if (rx->c.bw_hz < LORA_FS_IN) {
        /* BW <= 125 kHz: the low-pass is only BW wide; centre it on the
         * signal (channel + CFO) for the payload, inside the codec band.
         * No sample of the payload has been resampled yet. */
        const float bw = (float)rx->c.bw_hz, f = rx->c.chan_hz + delta * rx->bin_hz;
        const float blo = rx->c.band_center_hz - rx->c.band_half_hz, bhi = rx->c.band_center_hz + rx->c.band_half_hz;
        float lo = fmaxf(blo, f - bw / 2), hi = fminf(bhi, f + bw / 2);
        if (hi > lo) set_center(rx, 0.5f * (lo + hi));
    }
    rx->rate = -b;
    rx->state = ST_DATA;
    rx->nsym = 0;
    rx->blk = 0;
    rx->nnib = 0;
    rx->nsym_total = 8;
    rx->sig_acc = rx->nb_acc = 0.0;
    rx->n_acc = 0;
    rx->st.syncs++;
    DBG("down2 d=%.2f a=%.3f b=%.4f uD=%.2f delta=%.2f tau=%.2f adv=%d acc=%d\n", d, a, b, uD, delta, tau, adv, rx->acc);
    return adv;
}

/* One window of N samples at ridx is available. Returns how far to move ridx. */
static int process_window(lora_rx_t *rx)
{
    const int N = rx->N;
    int adv = N;
    float *pw = (float *)rx->fout;

    switch (rx->state) {
    case ST_DETECT: {
        int k = window_fft(rx, 0.0f, 0);
        float du = peak_frac(pw, N, k);
        if (rx->run > 0 && cdist(k, rx->prev_k, N) <= 1) rx->run++;
        else { rx->run = 1; rx->npts = 0; rx->tw = 0.0; }
        rx->prev_k = k;
        if (rx->npts < MAXPTS) {
            rx->pt_t[rx->npts] = (float)(rx->tw + 0.5);
            rx->pt_u[rx->npts] = (float)k + du;     /* made relative at alignment */
            rx->npts++;
        }
        if (rx->run >= rx->c.detect_run) {
            for (int i = 0; i < rx->npts; ++i) {
                int ki = (int)floorf(rx->pt_u[i] + 0.5f);
                float fr = rx->pt_u[i] - (float)ki;
                rx->pt_u[i] = (float)wrap_s(ki - k, N) + fr;
            }
            int T = (N - k) & (N - 1);
            adv = N + T;
            rx->state = ST_SYNC;
            rx->nwin = 0;
            rx->hist_n = 0;
            rx->u_ref = rx->npts ? rx->pt_u[rx->npts - 1] : 0.0f;
            /* the detection windows straddle two chirps at an arbitrary
             * fractional offset (phase step at the chirp wrap): their fine
             * peak is biased, keep only the aligned windows for the fit */
            rx->npts = 0;
            rx->st.detects++;
            DBG("detect k=%d run=%d T=%d\n", k, rx->run, T);
        }
        break;
    }
    case ST_SYNC: {
        int ku = window_fft(rx, 0.0f, 0);
        float pu = rx->pk, du = peak_frac(pw, N, ku);
        int kd = window_fft(rx, 0.0f, 1);
        float pd = rx->pk, md = rx->tot / N, dd = peak_frac(pw, N, kd);
        rx->nwin++;
        /* a down-chirp window: the down-dechirped peak beats the up one (the
         * first SFD window may still hold up to N/4 of the second sync symbol) */
        if (pd > pu && pd > 6.0f * md && rx->hist_n >= 2) {
            const int s1 = (rx->c.sync_word >> 4) << 3, s2 = (rx->c.sync_word & 15) << 3;
            const int ur = (int)lrintf(rx->u_ref), need = rx->c.sync_strict ? 2 : 1;
            int ok = (cdist(rx->hist[1], s1 + ur, N) <= 2) + (cdist(rx->hist[2], s2 + ur, N) <= 2);
            /* or this is the second down-chirp and the first one was missed */
            int late = rx->hist_n >= 3 && rx->prev_ratio > 0.5f && cdist(kd, rx->prev_kd, N) <= 1 ?
                       (cdist(rx->hist[0], s1 + ur, N) <= 2) + (cdist(rx->hist[1], s2 + ur, N) <= 2) : 0;
            DBG("sfd kd=%d pd/pu=%.1f hist %d %d %d ok=%d late=%d nwin=%d npts=%d\n", kd, pd / pu, rx->hist[0], rx->hist[1],
                rx->hist[2], ok, late, rx->nwin, rx->npts);
            if (ok >= need) {
                rx->d1 = (float)kd + dd;
                rx->d1k = kd;
                rx->t_d1 = rx->tw;
                rx->state = ST_DOWN2;
                break;
            }
            if (late >= need) {
                rx->d1 = (float)rx->prev_kd + rx->prev_dd;
                rx->d1k = rx->prev_kd;
                rx->t_d1 = rx->tw - 1.0;
                adv = start_payload(rx, kd, (float)kd + dd);
                break;
            }
        }
        const int ur = (int)lrintf(rx->u_ref);
        int s = wrap_s(ku - ur, N) + ur;
        if (s >= ur - 1 && s <= ur + 1 && pu > pd) {
            rx->u_ref = (float)s + du;
            if (rx->npts < MAXPTS) {
                rx->pt_t[rx->npts] = (float)(rx->tw + 0.5);
                rx->pt_u[rx->npts] = rx->u_ref;
                rx->npts++;
            }
        }
        rx->hist[0] = rx->hist[1];
        rx->hist[1] = rx->hist[2];
        rx->hist[2] = ku;
        rx->hist_n++;
        rx->prev_kd = kd;
        rx->prev_dd = dd;
        rx->prev_ratio = pd / (pu + 1e-30f);
        DBG("  sync win ku=%d du=%.2f pu/pd=%.1f\n", ku, du, pu / pd);
        if (rx->nwin > rx->c.preamble_len + 4) { DBG("sync timeout\n"); to_detect(rx); }
        break;
    }
    case ST_DOWN2: {
        int kd = window_fft(rx, 0.0f, 1);
        adv = start_payload(rx, kd, (float)kd + peak_frac(pw, N, kd));
        break;
    }
    case ST_DATA: {
        const bool hdr = rx->nsym < 8;
        const bool reduced = hdr || rx->ldro;
        int k = window_fft(rx, rx->delta + rx->extra_bins, 0);
        float pk = rx->pk, du = peak_frac(pw, N, k);
        /* SNR bookkeeping: +-2 bins around the peak = signal */
        float sig = 0.0f;
        for (int i = -2; i <= 2; ++i) sig += pw[(k + i) & (N - 1)];
        float nb = (rx->tot - sig) / (float)(N - 5);
        rx->sig_acc += sig - 5.0f * nb;
        rx->nb_acc += nb;
        rx->n_acc++;
        /* decision-directed offset error */
        float e;
        if (reduced) {
            unsigned v = (((unsigned)k + 1) & (unsigned)(N - 1)) >> 2;
            int ideal = (int)((4 * v + 1) & (unsigned)(N - 1));
            e = (float)wrap_s(k - ideal, N) + du;
        } else {
            e = du;
        }
        /* e > 0: the symbol came early -> advance the window grid */
        const float alpha = reduced ? 0.25f : 0.15f, beta = reduced ? 0.02f : 0.008f;
        double x = rx->rate;
        if (pk > 8.0f * nb) {
            x -= alpha * e;
            rx->rate -= beta * e;
        }
        apply_delay(rx, x, &adv);
        DBG("  sym %d k=%d e=%.2f rate=%.4f pk/nb=%.0f adv=%d\n", rx->nsym, k, e, rx->rate, pk / nb, adv);
        symbol_llrs(rx, pw, reduced, rx->llr[rx->blk]);
        rx->blk++;
        rx->nsym++;
        if (hdr) {
            if (rx->nsym == 8) {
                decode_block(rx->llr, 8, rx->sf - 2, 4, rx->nib);
                rx->nnib = rx->sf - 2;
                rx->blk = 0;
                if (!parse_header(rx->nib, &rx->pkt_len, &rx->pkt_cr, &rx->pkt_crc)) {
                    rx->st.hdr_bad++;
                    DBG("header bad\n");
                    to_detect(rx);
                    break;
                }
                rx->st.hdr_ok++;
                lora_rx_cfg_t c2 = rx->c;
                c2.cr = rx->pkt_cr;
                c2.has_crc = rx->pkt_crc != 0;
                rx->nsym_total = lora_num_symbols(&c2, rx->pkt_len);
            }
        } else if (rx->blk == 4 + rx->pkt_cr) {
            const int sf_app = rx->ldro ? rx->sf - 2 : rx->sf;
            decode_block(rx->llr, 4 + rx->pkt_cr, sf_app, rx->pkt_cr, rx->nib + rx->nnib);
            rx->nnib += sf_app;
            rx->blk = 0;
        }
        if (rx->state == ST_DATA && rx->nsym >= rx->nsym_total) finish_packet(rx);
        break;
    }
    }
    rx->tw += (double)adv / N;
    return adv;
}

void lora_rx_process(lora_rx_t *rx, const int16_t *iq, size_t n)
{
    const float sc = 1.0f / 32768.0f;
    const int K = rx->K, L = rx->L, M = rx->M, N = rx->N, cap = rx->cap;
    const float *h = rx->h;
    float *hx = rx->hx;
    for (size_t i = 0; i < n; ++i) {
        float xr = iq[2 * i] * sc, xi = iq[2 * i + 1] * sc;
        if (rx->mix_on) {
            float yr = xr * rx->mre - xi * rx->mim;
            float yi = xr * rx->mim + xi * rx->mre;
            xr = yr; xi = yi;
            float t = rx->mre * rx->msr - rx->mim * rx->msi;
            rx->mim = rx->mre * rx->msi + rx->mim * rx->msr;
            rx->mre = t;
            if (++rx->mix_ren >= 1024) {
                float g = 1.0f / sqrtf(rx->mre * rx->mre + rx->mim * rx->mim);
                rx->mre *= g; rx->mim *= g; rx->mix_ren = 0;
            }
        }
        int pos = rx->hpos = rx->hpos == 0 ? K - 1 : rx->hpos - 1;
        hx[2 * pos] = hx[2 * (pos + K)] = xr;
        hx[2 * pos + 1] = hx[2 * (pos + K) + 1] = xi;
        while (rx->acc < L) {
            const float *hp = h + rx->acc * K, *x = hx + 2 * pos;
            float r0 = 0, r1 = 0, i0 = 0, i1 = 0;
            for (int k = 0; k < K; k += 4, x += 8) {
                const float h0 = hp[k], h1 = hp[k + 1], h2 = hp[k + 2], h3 = hp[k + 3];
                r0 += h0 * x[0]; i0 += h0 * x[1];
                r1 += h1 * x[2]; i1 += h1 * x[3];
                r0 += h2 * x[4]; i0 += h2 * x[5];
                r1 += h3 * x[6]; i1 += h3 * x[7];
            }
            rx->ring[rx->widx].r = r0 + r1;
            rx->ring[rx->widx].i = i0 + i1;
            if (++rx->widx == cap) rx->widx = 0;
            if (++rx->avail >= N) {
                int adv = process_window(rx);
                rx->avail -= adv;
                rx->ridx = (int)(((long)rx->ridx + adv) % cap);
            }
            rx->acc += M;
        }
        rx->acc -= L;
    }
    rx->nin += (uint32_t)n;
}

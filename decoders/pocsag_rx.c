/* pocsag_rx.c — POCSAG pager decoder. See pocsag_rx.h for the chain, the format
 * and the sources. GPLv3 (Malahit-DSP open firmware). */
#include "pocsag_rx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ BCH(31,21) + parity */

#define BCH_GEN 0x769u          /* x^10+x^9+x^8+x^6+x^5+x^3+1 */

static inline int popcount32(uint32_t v)
{
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (int)((((v + (v >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
}

/* remainder of the 31-bit polynomial c (bit 30 = x^30) modulo g(x) */
static uint32_t bch_rem(uint32_t c)
{
    for (int i = 30; i >= 10; --i)
        if (c & (1u << i)) c ^= BCH_GEN << (i - 10);
    return c;
}

uint32_t pocsag_bch_encode(uint32_t data21)
{
    uint32_t c = (data21 & 0x1FFFFFu) << 10;
    c |= bch_rem(c);
    c <<= 1;
    return c | (uint32_t)(popcount32(c) & 1);
}

int pocsag_bch_correct(uint32_t *cw, int max_err)
{
    uint32_t c = *cw;
    uint32_t s = bch_rem(c >> 1);
    int par = popcount32(c) & 1;            /* 1 = odd number of errors */
    if (!s) {
        if (!par) return 0;
        *cw = c ^ 1u;                       /* the parity bit itself */
        return 1;
    }
    /* syndromes of single errors at x^i, i = 0..30 (codeword bit i + 1) */
    uint16_t syn[31];
    uint32_t r = 1;
    for (int i = 0; i < 31; ++i) {
        syn[i] = (uint16_t)r;
        r <<= 1;
        if (r & 0x400u) r ^= BCH_GEN;
    }
    for (int i = 0; i < 31; ++i) {
        if (syn[i] != s) continue;
        if (par) { *cw = c ^ (2u << i); return 1; }
        if (max_err < 2) return -1;
        *cw = c ^ (2u << i) ^ 1u;           /* one BCH bit + the parity bit */
        return 2;
    }
    if (max_err < 2 || par) return -1;      /* a double error keeps the parity even */
    for (int i = 0; i < 31; ++i)
        for (int j = i + 1; j < 31; ++j)
            if ((uint32_t)(syn[i] ^ syn[j]) == s) { *cw = c ^ (2u << i) ^ (2u << j); return 2; }
    return -1;
}

/* ------------------------------------------------------------------ state */

#define CH_TAPS    31
#define MF_MAX     16
#define YH_LEN     32           /* matched-filter history for the interpolator */
#define AFC_BLOCK  256
#define NSLICER    3
#define CH_DECIM   2           /* channel filter output / discriminator at fs / 2 */

#define SYNC_HUNT_ERR    2      /* sync bit errors accepted when hunting (with preamble) */
#define SYNC_TENT_ERR    1      /* ... without a preamble (tentative) */
#define SYNC_CONFIRM_ERR 3      /* the sync after a tentative batch */
#define SYNC_LOCK_ERR    4      /* the sync of a following batch while in sync */
#define PRE_ERR          4      /* preamble bits (of 32) that may be wrong */
#define BATCH_MAXBAD     5      /* uncorrectable codewords: more = signal lost */
#define TENT_MAXBAD      2

enum { HUNT = 0, TENT, LOCK };

typedef struct {
    /* demodulator */
    uint16_t baud;
    int   dec, dcnt; float dacc;
    float sps;
    int   mfl, mfpos; float mfbuf[MF_MAX]; float mfsum;
    float yh[YH_LEN]; int yhpos;
    float tc, yprev, amp, dc;

    /* framing */
    int      state, pol, nbits, ncw;
    uint64_t sr;
    uint32_t cur;
    uint32_t cw[16];

    /* message being assembled */
    int      msg_active, mcw, trunc;
    uint32_t addr; uint8_t func;
    uint16_t errs, bad;
    uint32_t mbits[POCSAG_MSG_MAXCW];        /* 20 data bits per codeword */
} slicer_t;

struct pocsag_rx {
    pocsag_cb_t cb; void *user;
    float fs;
    unsigned rates;
    int   max_err;

    /* AFC */
    float w_off, w_max;
    float nre, nim, sre, sim;
    float rre, rim; int rcnt;
    float mre, mim;                          /* previous mixed (unfiltered) sample */

    /* channel low-pass (real symmetric taps), complex history duplicated */
    float h[CH_TAPS];
    float cr[2 * CH_TAPS], ci[2 * CH_TAPS]; int cpos;
    float pre, pim;
    int   dph;

    slicer_t sl[NSLICER];
    uint32_t nsamp;
    pocsag_stats_t st;
};

size_t pocsag_rx_state_size(void) { return sizeof(struct pocsag_rx); }

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0, q = x * x / 4.0;
    for (int k = 1; k < 40; ++k) { term *= q / ((double)k * k); sum += term; if (term < 1e-12 * sum) break; }
    return sum;
}

/* Kaiser low-pass, -6 dB at fc_hz, ~50 dB stopband (31 taps: 3 kHz transition at 32 kHz). */
static void design_channel(pocsag_rx_t *rx, double fc_hz)
{
    const double atten = 50.0, beta = 0.5842 * pow(atten - 21.0, 0.4) + 0.07886 * (atten - 21.0);
    const int n = CH_TAPS, mid = (n - 1) / 2;
    const double fc = fc_hz / rx->fs, i0b = bessel_i0(beta);
    double g = 0.0, h[CH_TAPS];
    for (int k = 0; k < n; ++k) {
        int t = k - mid;
        double r = (double)t / mid;
        h[k] = (t == 0 ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t)) * bessel_i0(beta * sqrt(1.0 - r * r)) / i0b;
        g += h[k];
    }
    for (int k = 0; k < n; ++k) rx->h[k] = (float)(h[k] / g);
}

static void set_nco(pocsag_rx_t *rx)
{
    rx->sre = cosf(-rx->w_off);
    rx->sim = sinf(-rx->w_off);
}

static void slicer_reset(slicer_t *s)
{
    s->dcnt = 0; s->dacc = 0.0f;
    memset(s->mfbuf, 0, sizeof s->mfbuf); s->mfpos = 0; s->mfsum = 0.0f;
    memset(s->yh, 0, sizeof s->yh); s->yhpos = 0;
    s->tc = s->sps; s->yprev = 0.0f; s->amp = 0.0f; s->dc = 0.0f;
    s->state = HUNT; s->sr = 0; s->nbits = 0; s->ncw = 0; s->cur = 0;
    s->msg_active = 0;
}

void pocsag_rx_reset(pocsag_rx_t *rx)
{
    rx->w_off = 0.0f; set_nco(rx);
    rx->nre = 1.0f; rx->nim = 0.0f;
    rx->rre = rx->rim = 0.0f; rx->rcnt = 0;
    memset(rx->cr, 0, sizeof rx->cr); memset(rx->ci, 0, sizeof rx->ci); rx->cpos = 0;
    rx->pre = rx->pim = 0.0f; rx->dph = 0;
    rx->mre = rx->mim = 0.0f;
    for (int i = 0; i < NSLICER; ++i) slicer_reset(&rx->sl[i]);
}

pocsag_rx_t *pocsag_rx_create(float fs_hz, pocsag_cb_t cb, void *user)
{
    if (fs_hz < 30000.0f || fs_hz > 34000.0f) return NULL;
    pocsag_rx_t *rx = calloc(1, sizeof *rx);
    if (!rx) return NULL;
    rx->cb = cb; rx->user = user;
    rx->fs = fs_hz;
    rx->rates = POCSAG_RATE_ALL;
    rx->max_err = 2;
    rx->w_max = (float)(2.0 * M_PI * 4000.0 / fs_hz);
    design_channel(rx, 7000.0);
    static const uint16_t baud[NSLICER] = { 512, 1200, 2400 };
    static const uint8_t  dec[NSLICER]  = { 2, 1, 1 };   /* at 16 kHz: 15.6 / 13.3 / 6.7 sps */
    for (int i = 0; i < NSLICER; ++i) {
        slicer_t *s = &rx->sl[i];
        s->baud = baud[i];
        s->dec = dec[i];
        s->sps = fs_hz / (float)(CH_DECIM * dec[i]) / (float)baud[i];
        s->mfl = (int)(s->sps + 0.5f);
        if (s->mfl > MF_MAX) s->mfl = MF_MAX;
    }
    pocsag_rx_reset(rx);
    return rx;
}

void pocsag_rx_destroy(pocsag_rx_t *rx) { free(rx); }

void pocsag_rx_set_rates(pocsag_rx_t *rx, unsigned mask)
{
    rx->rates = mask & POCSAG_RATE_ALL;
    for (int i = 0; i < NSLICER; ++i)
        if (!(rx->rates & (1u << i))) slicer_reset(&rx->sl[i]);
}

void pocsag_rx_set_max_errors(pocsag_rx_t *rx, int n) { rx->max_err = n >= 2 ? 2 : 1; }

float pocsag_rx_freq_offset_hz(const pocsag_rx_t *rx)
{
    return rx->w_off * rx->fs * (float)(1.0 / (2.0 * M_PI));
}

int pocsag_rx_locked(const pocsag_rx_t *rx)
{
    for (int i = 0; i < NSLICER; ++i)
        if (rx->sl[i].state == LOCK) return rx->sl[i].baud;
    return 0;
}

void pocsag_rx_get_stats(const pocsag_rx_t *rx, pocsag_stats_t *st) { *st = rx->st; st->samples = rx->nsamp; }

/* ------------------------------------------------------------------ messages */

static const char NUM_CHARS[16] = { '0','1','2','3','4','5','6','7','8','9','*','U',' ','-',')','(' };

typedef struct { char *p; int n, max, trunc; } outbuf_t;

static void out_str(outbuf_t *o, const char *s)
{
    int l = (int)strlen(s);
    if (o->n + l > o->max) { o->trunc = 1; return; }
    memcpy(o->p + o->n, s, (size_t)l);
    o->n += l;
}

static void out_char(outbuf_t *o, unsigned c)
{
    char b[6];
    if (c >= 0x20 && c < 0x7F) { b[0] = (char)c; b[1] = 0; }
    else if (c == '\r') { out_str(o, "<CR>"); return; }
    else if (c == '\n') { out_str(o, "<LF>"); return; }
    else if (c == '\t') { out_str(o, "<TAB>"); return; }
    else {
        static const char hx[] = "0123456789ABCDEF";
        b[0] = '<'; b[1] = hx[(c >> 4) & 15]; b[2] = hx[c & 15]; b[3] = '>'; b[4] = 0;
    }
    out_str(o, b);
}

/* digit k (0..4) of a message codeword's 20 data bits, sent LSB first */
static unsigned num_digit(uint32_t d20, int k)
{
    unsigned v = (d20 >> (16 - 4 * k)) & 15u;
    return ((v & 1u) << 3) | ((v & 2u) << 1) | ((v & 4u) >> 1) | ((v & 8u) >> 3);
}

/* 7-bit character k of the message: bits from the stream (MSB of each 20-bit
 * group first), the first bit of a character its LSB */
static unsigned alpha_char(const uint32_t *mb, int k)
{
    unsigned c = 0;
    for (int b = 0; b < 7; ++b) {
        int bit = 7 * k + b;
        unsigned v = (mb[bit / 20] >> (19 - bit % 20)) & 1u;
        c |= v << b;
    }
    return c;
}

static int alpha_pad(unsigned c) { return c == 0 || c == 3 || c == 4; }

static void deliver(pocsag_rx_t *rx, slicer_t *s)
{
    if (!s->msg_active) return;
    s->msg_active = 0;
    pocsag_msg_t m;
    memset(&m, 0, sizeof m);
    m.baud = s->baud;
    m.address = s->addr;
    m.function = s->func;
    m.inverted = (uint8_t)s->pol;
    m.truncated = (uint8_t)s->trunc;
    m.codewords = (uint16_t)s->mcw;
    m.errors = s->errs;
    m.bad_codewords = s->bad;
    m.freq_offset_hz = pocsag_rx_freq_offset_hz(rx);
    outbuf_t o = { m.text, 0, POCSAG_TEXT_MAX, 0 };

    const int ncw = s->mcw < POCSAG_MSG_MAXCW ? s->mcw : POCSAG_MSG_MAXCW;
    if (ncw == 0) {
        m.type = POCSAG_TONE;
    } else {
        /* numeric: length without trailing spaces, rare digits counted */
        int nd = 5 * ncw;
        while (nd > 0 && num_digit(s->mbits[(nd - 1) / 5], (nd - 1) % 5) == 0xC) nd--;
        int nrare = 0;
        for (int k = 0; k < nd; ++k) {
            unsigned v = num_digit(s->mbits[k / 5], k % 5);
            nrare += v == 0xA || v == 0xE || v == 0xF;
        }
        int num_ok = nd > 0 && nrare * 10 <= nd && ncw <= 8;
        int num_good = num_ok && nrare == 0;
        /* alpha: length without trailing padding; control characters and
         * punctuation (not letter / digit / space) counted */
        int na = 20 * ncw / 7;
        while (na > 0 && alpha_pad(alpha_char(s->mbits, na - 1))) na--;
        int nctl = 0, npun = 0;
        for (int k = 0; k < na; ++k) {
            unsigned c = alpha_char(s->mbits, k);
            if ((c < 0x20 && c != '\r' && c != '\n') || c == 0x7F) nctl++;
            else if (!((c >= '0' && c <= '9') || ((c | 0x20) >= 'a' && (c | 0x20) <= 'z') || c == ' ' || c == '\r' || c == '\n')) npun++;
        }
        int alpha_ok = na > 0 && nctl * 10 <= na;
        int alpha_good = alpha_ok && npun * 4 <= na;

        int numeric;
        if (s->func == 0)      numeric = num_ok || !alpha_ok;
        else if (s->func == 3) numeric = !alpha_good && num_good;
        else                   numeric = !alpha_good && num_ok;
        if (numeric) {
            m.type = POCSAG_NUMERIC;
            for (int k = 0; k < nd; ++k) {
                char b[2] = { NUM_CHARS[num_digit(s->mbits[k / 5], k % 5)], 0 };
                out_str(&o, b);
            }
        } else {
            m.type = POCSAG_ALPHA;
            for (int k = 0; k < na; ++k) out_char(&o, alpha_char(s->mbits, k));
        }
    }
    m.text[o.n] = 0;
    if (o.trunc) m.truncated = 1;
    rx->st.messages++;
    if (rx->cb) rx->cb(&m, rx->user);
}

static void codeword(pocsag_rx_t *rx, slicer_t *s, uint32_t raw, int idx)
{
    uint32_t c = raw;
    int n = pocsag_bch_correct(&c, rx->max_err);
    /* a 2-bit correction that yields an address is not trusted: at low SNR a
     * message or idle codeword with 4+ errors is miscorrected into a false
     * address (tone-only "messages" to random capcodes) far more often than a
     * real address has exactly 2 errors */
    if (n == 2 && !(c & 0x80000000u) && c != POCSAG_IDLE && c != POCSAG_SYNC) n = -1;
    if (n < 0) {
        rx->st.cw_bad++;
        if (s->msg_active) {             /* keep the message going, data uncorrected */
            if (s->mcw < POCSAG_MSG_MAXCW) s->mbits[s->mcw] = (raw >> 11) & 0xFFFFFu;
            else s->trunc = 1;
            s->mcw++;
            s->bad++;
        }
        return;
    }
    if (n) rx->st.cw_corrected++; else rx->st.cw_ok++;
    if (c == POCSAG_IDLE || c == POCSAG_SYNC) { deliver(rx, s); return; }
    if (c & 0x80000000u) {
        if (!s->msg_active) return;      /* message without its address: dropped */
        if (s->mcw < POCSAG_MSG_MAXCW) s->mbits[s->mcw] = (c >> 11) & 0xFFFFFu;
        else s->trunc = 1;
        s->mcw++;
        s->errs = (uint16_t)(s->errs + n);
        return;
    }
    deliver(rx, s);
    s->msg_active = 1;
    s->addr = (((c >> 13) & 0x3FFFFu) << 3) | (uint32_t)(idx >> 1);
    s->func = (uint8_t)((c >> 11) & 3u);
    s->mcw = 0; s->trunc = 0;
    s->errs = (uint16_t)n; s->bad = 0;
}

/* uncorrectable codewords in the batch (many = no signal / lost sync) */
static int batch_bad(const pocsag_rx_t *rx, const slicer_t *s)
{
    int bad = 0;
    for (int i = 0; i < 16; ++i) {
        uint32_t c = s->cw[i];
        bad += pocsag_bch_correct(&c, rx->max_err) < 0;
    }
    return bad;
}

static void run_batch(pocsag_rx_t *rx, slicer_t *s)
{
    rx->st.batches++;
    for (int i = 0; i < 16; ++i) codeword(rx, s, s->cw[i], i);
}

static void lose(pocsag_rx_t *rx, slicer_t *s)
{
    deliver(rx, s);
    s->state = HUNT;
    s->sr = 0;
}

static void on_bit(pocsag_rx_t *rx, slicer_t *s, int bit)
{
    s->sr = (s->sr << 1) | (uint64_t)bit;
    if (s->state == HUNT) {
        int d = popcount32((uint32_t)s->sr ^ POCSAG_SYNC);
        int pol;
        if (d <= SYNC_HUNT_ERR) pol = 0;
        else if (d >= 32 - SYNC_HUNT_ERR) { pol = 1; d = 32 - d; }
        else return;
        uint32_t pre = (uint32_t)(s->sr >> 32);
        int dp = popcount32(pre ^ 0xAAAAAAAAu);
        if (32 - dp < dp) dp = 32 - dp;
        if (dp <= PRE_ERR) { s->state = LOCK; rx->st.syncs++; }
        else if (d <= SYNC_TENT_ERR) s->state = TENT;
        else return;
        s->pol = pol;
        s->nbits = 0; s->ncw = 0; s->cur = 0;
        return;
    }
    s->cur = (s->cur << 1) | (uint32_t)(bit ^ s->pol);
    if (++s->nbits < 32) return;
    s->nbits = 0;
    if (s->ncw < 16) {
        s->cw[s->ncw++] = s->cur;
        if (s->ncw == 16 && s->state == LOCK) {
            if (batch_bad(rx, s) > BATCH_MAXBAD) { lose(rx, s); return; }
            run_batch(rx, s);
        }
        return;
    }
    /* the sync slot after a batch */
    int d = popcount32(s->cur ^ POCSAG_SYNC);
    s->ncw = 0;
    if (s->state == TENT) {
        if (d <= SYNC_CONFIRM_ERR && batch_bad(rx, s) <= TENT_MAXBAD) {
            s->state = LOCK;
            rx->st.syncs++;
            run_batch(rx, s);
        } else {
            s->state = HUNT;
        }
        return;
    }
    if (d > SYNC_LOCK_ERR) lose(rx, s);
}

/* ------------------------------------------------------------------ samples */

static inline float fast_atan2f(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0.0f) return 0.0f;
    float a = mn / mx, s = a * a;
    float r = ((((((-0.01172120f * s + 0.05265332f) * s - 0.11643287f) * s + 0.19354346f) * s
                 - 0.33262347f) * s + 0.99997726f) * a);
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return y < 0.0f ? -r : r;
}

static inline float yh_at(const slicer_t *s, float d)
{
    int k = (int)d;
    float fr = d - (float)k;
    float a = s->yh[(s->yhpos - k) & (YH_LEN - 1)];
    float b = s->yh[(s->yhpos - k - 1) & (YH_LEN - 1)];
    return a + fr * (b - a);
}

/* one (decimated) discriminator sample into a slicer */
static void slicer_sample(pocsag_rx_t *rx, slicer_t *s, float d)
{
    s->mfsum += d - s->mfbuf[s->mfpos];
    s->mfbuf[s->mfpos] = d;
    if (++s->mfpos == s->mfl) {
        s->mfpos = 0;
        float a = 0.0f;                                 /* drop rounding drift */
        for (int k = 0; k < s->mfl; ++k) a += s->mfbuf[k];
        s->mfsum = a;
    }
    s->yhpos = (s->yhpos + 1) & (YH_LEN - 1);
    s->yh[s->yhpos] = s->mfsum;

    /* Gardner timing: strobe when the countdown passes 0 */
    s->tc -= 1.0f;
    if (s->tc > 0.0f) return;
    float fr = -s->tc;
    float yc = yh_at(s, fr) - s->dc;
    float ym = yh_at(s, fr + 0.5f * s->sps) - s->dc;
    s->amp += 0.02f * (fabsf(yc) - s->amp);
    float e = ym * (s->yprev - yc) / (s->amp * s->amp + 1e-9f);
    if (e > 1.0f) e = 1.0f;
    if (e < -1.0f) e = -1.0f;
    s->tc += s->sps + 0.04f * s->sps * e;
    /* residual DC: mean while hunting (balanced preamble), decision-directed in
     * sync (message data need not be balanced) */
    if (s->state == HUNT) s->dc += 0.01f * yc;
    else s->dc += 0.01f * (yc - (yc > 0.0f ? s->amp : -s->amp));
    s->yprev = yc;
    /* POCSAG: lower frequency (negative discriminator) = binary 1 */
    on_bit(rx, s, yc < 0.0f);
}

void pocsag_rx_process(pocsag_rx_t *rx, const int16_t *iq, size_t n)
{
    const float sc = 1.0f / 32768.0f;
    const int nt = CH_TAPS, mid = CH_TAPS >> 1;
    for (size_t i = 0; i < n; ++i) {
        float xr = iq[2 * i] * sc, xi = iq[2 * i + 1] * sc;
        rx->nsamp++;

        /* AFC mix */
        float mr = xr * rx->nre - xi * rx->nim;
        float mi = xr * rx->nim + xi * rx->nre;
        float t = rx->nre * rx->sre - rx->nim * rx->sim;
        rx->nim = rx->nre * rx->sim + rx->nim * rx->sre;
        rx->nre = t;

        /* AFC: angle of the summed lag-1 products = power-weighted mean frequency.
         * Taken before the channel filter (the +-10 kHz sonde_iq passband): after
         * the filter one FSK tone near its edge is weaker than the other, and the
         * loop could run away and lock onto a single tone. Noise pulls the
         * estimate toward 0 by S/(S+N); the slicers' DC removal takes the rest. */
        rx->rre += mr * rx->mre + mi * rx->mim;
        rx->rim += mi * rx->mre - mr * rx->mim;
        rx->mre = mr; rx->mim = mi;
        if (++rx->rcnt == AFC_BLOCK) {
            int busy = 0;
            for (int k = 0; k < NSLICER; ++k) busy |= rx->sl[k].state != HUNT;
            float g = busy ? 0.002f : 0.15f;
            float e = fast_atan2f(rx->rim, rx->rre);
            rx->w_off += g * e;
            if (rx->w_off > rx->w_max) rx->w_off = rx->w_max;
            if (rx->w_off < -rx->w_max) rx->w_off = -rx->w_max;
            set_nco(rx);
            float gn = 1.5f - 0.5f * (rx->nre * rx->nre + rx->nim * rx->nim);   /* renormalise */
            rx->nre *= gn; rx->nim *= gn;
            rx->rre = rx->rim = 0.0f; rx->rcnt = 0;
        }


        /* channel filter */
        rx->cpos = rx->cpos == 0 ? nt - 1 : rx->cpos - 1;
        rx->cr[rx->cpos] = rx->cr[rx->cpos + nt] = mr;
        rx->ci[rx->cpos] = rx->ci[rx->cpos + nt] = mi;
        if (++rx->dph < CH_DECIM) continue;     /* filter output at 16 kHz */
        rx->dph = 0;
        const float *wr = &rx->cr[rx->cpos], *wi = &rx->ci[rx->cpos];
        float zr = rx->h[mid] * wr[mid], zi = rx->h[mid] * wi[mid];
        for (int k = 0; k < mid; ++k) {
            zr += rx->h[k] * (wr[k] + wr[nt - 1 - k]);
            zi += rx->h[k] * (wi[k] + wi[nt - 1 - k]);
        }

        /* discriminator: z[n] conj(z[n-1]) */
        float pr = zr * rx->pre + zi * rx->pim;
        float pi = zi * rx->pre - zr * rx->pim;
        rx->pre = zr; rx->pim = zi;
        float d = fast_atan2f(pi, pr);

        for (int k = 0; k < NSLICER; ++k) {
            if (!(rx->rates & (1u << k))) continue;
            slicer_t *s = &rx->sl[k];
            s->dacc += d;
            if (++s->dcnt < s->dec) continue;
            float v = s->dacc;
            s->dacc = 0.0f; s->dcnt = 0;
            slicer_sample(rx, s, v);
        }
    }
}

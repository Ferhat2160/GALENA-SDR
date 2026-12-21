/* horus_rx.c — Project Horus telemetry decoder (Horus Binary v1/v2 4FSK and
 * UKHAS RTTY), see horus_rx.h.
 *
 * Packet layer ported from horusdemodlib (https://github.com/projecthorus/
 * horusdemodlib, commit 8cc43de5, 2026-07-30) src/horus_api.c (David Rowe,
 * Mark Jessop and contributors; LGPL-2.1, distributed here under GPLv3 via the
 * LGPL-2.1 section 3 GPL option): unique-word search, horus_rx() bit buffer,
 * extract_horus_binary_v1/v2(), extract_horus_rtty(). Payload layouts from
 * horusdemodlib/decoder.py (HORUS_PACKET_FORMATS). Payload IDs from
 * payload_id_list.txt.
 *
 * Differences from upstream horus_api.c:
 *   - one 2FSK demodulator feeds all RTTY framings (upstream: one mode per
 *     instance), and binary + RTTY run in parallel (mode AUTO);
 *   - each unique-word hit is decoded once per payload size, as soon as its
 *     bits are in (upstream retries every hit every frame until it leaves the
 *     buffer); v3 (ASN.1) sizes are not tried;
 *   - an RTTY sentence is decoded as soon as '*' and the 4 CRC digits are in
 *     (upstream waits for a full 120-character buffer); a hit is dropped at the
 *     first non-printable character before '*';
 *   - payload fields are parsed here (upstream returns hex / text).
 * Framing is as upstream: RTTY characters are assumed back to back (start bit
 * right after the stop bits) for the whole sentence.
 */
#include "horus_rx.h"
#include "horus_fsk.h"
#include "horus_l2.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define RING        8192                 /* float audio ring at 8 kHz (~1 s) */
#define RMASK       (RING - 1)
#define CHUNK       1024                 /* input samples per service step */
#define MAX_UW      32                   /* upstream MAX_UW_TO_TRACK */
#define BIN_UW_LEN  16
#define V1_BITS     360                  /* horus_l2_num_tx_bytes(22) * 8 */
#define V2_BITS     520                  /* horus_l2_num_tx_bytes(32) * 8 */
#define RTTY_MAXCH  120                  /* upstream HORUS_RTTY_MAX_CHARS */
#define HB_HALF     16                   /* halfband: 63 taps, 16 distinct odd taps */

typedef struct { int pos; uint8_t tried; } uwt_t;

typedef struct {
    bool    on;
    uint8_t nfield, stop, step, ulen;
    int8_t  uw[24];                      /* +-1 */
    uwt_t   t[MAX_UW];
    int     n;
} rframe_t;

struct horus_rx {
    horus_rx_cfg_t cfg;
    horus_rx_cb    cb;
    void          *user;
    size_t         mem;
    /* 16k -> 8k halfband decimator */
    bool  dec2;
    float hbc[HB_HALF], hbc_c;
    float dl[128];
    int   dlp, ph;
    /* audio ring */
    float    ring[RING];
    uint32_t w;
    hfsk_fft_t fft;
    /* binary (4FSK) */
    bool     bin_on;
    hfsk_t   bin;
    uint8_t *bbits;
    int      blen;
    int8_t   buw[BIN_UW_LEN];
    uwt_t    bt[MAX_UW];
    int      nbt;
    /* RTTY (2FSK) */
    bool     rtty_on;
    hfsk_t   rtty;
    uint8_t *rbits;
    int      rlen;
    rframe_t rf[3];
    /* stats */
    uint32_t packets, crc_fail, uw_hits;
};

/* ---- payload IDs (horusdemodlib payload_id_list.txt: Horus test IDs and the
 *      VK entries; extend as needed) ---------------------------------------- */
static const struct { uint16_t id; const char *call; } s_ids[] = {
    {0, "4FSKTEST"}, {1, "HORUSBINARY"}, {2, "VK5BRL"}, {3, "STRATOS"},
    {4, "HORUSBINARY2"}, {5, "HORUSBINARY3"}, {18, "VK8TH-4FSK"}, {19, "VK5NTM-4FSK"},
    {50, "VK5LJG-4FSK"}, {54, "VK3TRO-4FSK"}, {110, "VK5ST-4FSK"}, {264, "VK5BRL-V2"},
    {299, "VK3TRO-V2"}, {301, "VK5ST-V2"}, {322, "VK3PZ-V2"}, {361, "VK2ZTH"},
    {381, "VK2ARX"}, {406, "VK3DNS-JMSS"}, {513, "VK3FUR"}, {601, "VK3VSM"},
    {907, "VK6SMA"}, {955, "VK6ADV"}, {31415, "HORUS-V2"}, {31417, "HORUSRADMON"},
    {31418, "HORUSGEIGER"}, {31419, "VI25AREG"}, {31420, "VK5ARG"},
};

const char *horus_payload_callsign(uint16_t id)
{
    for (size_t i = 0; i < sizeof s_ids / sizeof s_ids[0]; i++)
        if (s_ids[i].id == id) return s_ids[i].call;
    return NULL;
}

/* ---- config / memory ---------------------------------------------------- */
void horus_rx_default_cfg(horus_rx_cfg_t *c)
{
    memset(c, 0, sizeof *c);
    c->sample_rate = 16000;
    c->mode = HORUS_RX_AUTO;
    c->binary_baud = 100;
    c->binary_spacing_hz = 0;
    c->rtty_baud = 100;
    c->rtty_shift_hz = 0;
    c->rtty_framing = HORUS_RTTY_7N1 | HORUS_RTTY_7N2 | HORUS_RTTY_8N2;
    c->fmin_hz = 100;
    c->fmax_hz = 3000;
    c->center_ref_hz = 1500.0f;
    c->report_bad_crc = false;
}

static int nbits_per_frame(int M, int Rs)
{
    int nsym = (Rs + 1) / 2;
    if (nsym < 25) nsym = 25;
    if (nsym > 150) nsym = 150;
    return M == 4 ? 2 * nsym : nsym;
}

static int bin_len(int Rs) { return V2_BITS + 2 * nbits_per_frame(4, Rs) + BIN_UW_LEN; }
static int rtty_len(int Rs) { return RTTY_MAXCH * 11 + 2 * nbits_per_frame(2, Rs) + 24; }

static bool cfg_ok(const horus_rx_cfg_t *c)
{
    if (c->sample_rate != 16000 && c->sample_rate != 8000) return false;
    if (c->mode != HORUS_RX_RTTY && (c->binary_baud < 50 || c->binary_baud > 600)) return false;
    if (c->mode != HORUS_RX_BINARY && (c->rtty_baud < 50 || c->rtty_baud > 600 || !c->rtty_framing)) return false;
    return true;
}

size_t horus_rx_mem_bytes(const horus_rx_cfg_t *c)
{
    if (!cfg_ok(c)) return 0;
    size_t m = sizeof(struct horus_rx) + hfsk_fft_mem_bytes();
    if (c->mode != HORUS_RX_RTTY) m += hfsk_mem_bytes(4, c->binary_baud) + (size_t)bin_len(c->binary_baud);
    if (c->mode != HORUS_RX_BINARY) m += hfsk_mem_bytes(2, c->rtty_baud) + (size_t)rtty_len(c->rtty_baud);
    return m;
}

/* ---- create / destroy --------------------------------------------------- */
static void rframe_setup(rframe_t *f, bool on, int nfield, int stop)
{
    memset(f, 0, sizeof *f);
    f->on = on;
    f->nfield = (uint8_t)nfield;
    f->stop = (uint8_t)stop;
    f->step = (uint8_t)(nfield + stop + 1);
    f->ulen = (uint8_t)(2 * f->step);
    /* '$' (0x24) LSB first, stop bits (1), start bit (0); twice (upstream uw_horus_rtty_*) */
    for (int r = 0; r < 2; r++) {
        int8_t *u = f->uw + r * f->step;
        for (int b = 0; b < nfield; b++) u[b] = ((0x24 >> b) & 1) ? 1 : -1;
        for (int b = 0; b < stop; b++) u[nfield + b] = 1;
        u[nfield + stop] = -1;
    }
}

horus_rx_t *horus_rx_create(const horus_rx_cfg_t *cfg, horus_rx_cb cb, void *user)
{
    if (!cfg_ok(cfg)) return NULL;
    horus_rx_t *h = calloc(1, sizeof *h);
    if (!h) return NULL;
    h->cfg = *cfg;
    h->cb = cb;
    h->user = user;
    h->dec2 = cfg->sample_rate == 16000;
    /* halfband: Blackman-windowed sinc, cutoff fs/4, 63 taps (flat to ~3.3 kHz) */
    float sum = 0.5f;
    for (int i = 0; i < HB_HALF; i++) {
        int n = 2 * i + 1;
        float s = sinf((float)M_PI * (float)n / 2.0f) / ((float)M_PI * (float)n);
        float wv = 0.42f + 0.5f * cosf((float)M_PI * (float)n / 32.0f) + 0.08f * cosf(2.0f * (float)M_PI * (float)n / 32.0f);
        h->hbc[i] = s * wv;
        sum += 2.0f * h->hbc[i];
    }
    for (int i = 0; i < HB_HALF; i++) h->hbc[i] /= sum;
    h->hbc_c = 0.5f / sum;

    if (hfsk_fft_init(&h->fft)) goto fail;
    h->bin_on = cfg->mode != HORUS_RX_RTTY;
    h->rtty_on = cfg->mode != HORUS_RX_BINARY;
    if (h->bin_on) {
        if (hfsk_init(&h->bin, 4, cfg->binary_baud, cfg->binary_spacing_hz, cfg->fmin_hz, cfg->fmax_hz)) goto fail;
        h->blen = bin_len(cfg->binary_baud);
        h->bbits = calloc((size_t)h->blen, 1);
        if (!h->bbits) goto fail;
        for (int b = 0; b < BIN_UW_LEN; b++) h->buw[b] = ((0x24 >> (7 - b % 8)) & 1) ? 1 : -1;  /* "$$" MSB first */
    }
    if (h->rtty_on) {
        if (hfsk_init(&h->rtty, 2, cfg->rtty_baud, cfg->rtty_shift_hz, cfg->fmin_hz, cfg->fmax_hz)) goto fail;
        h->rlen = rtty_len(cfg->rtty_baud);
        h->rbits = calloc((size_t)h->rlen, 1);
        if (!h->rbits) goto fail;
        rframe_setup(&h->rf[0], cfg->rtty_framing & HORUS_RTTY_7N1, 7, 1);
        rframe_setup(&h->rf[1], cfg->rtty_framing & HORUS_RTTY_7N2, 7, 2);
        rframe_setup(&h->rf[2], cfg->rtty_framing & HORUS_RTTY_8N2, 8, 2);
    }
    h->mem = horus_rx_mem_bytes(cfg);
    return h;
fail:
    horus_rx_destroy(h);
    return NULL;
}

void horus_rx_destroy(horus_rx_t *h)
{
    if (!h) return;
    hfsk_free(&h->bin);
    hfsk_free(&h->rtty);
    hfsk_fft_free(&h->fft);
    free(h->bbits);
    free(h->rbits);
    free(h);
}

void horus_rx_reset(horus_rx_t *h)
{
    memset(h->dl, 0, sizeof h->dl);
    memset(h->ring, 0, sizeof h->ring);
    h->dlp = h->ph = 0;
    h->w = 0;
    if (h->bin_on) { hfsk_reset(&h->bin, 1); memset(h->bbits, 0, (size_t)h->blen); h->nbt = 0; }
    if (h->rtty_on) {
        hfsk_reset(&h->rtty, 1);
        memset(h->rbits, 0, (size_t)h->rlen);
        for (int i = 0; i < 3; i++) h->rf[i].n = 0;
    }
}

/* ---- helpers ------------------------------------------------------------ */
/* tones / SNR averaged over the frames that carried bits pos..pos+nbits-1 of a
 * buffer of len bits (frames fully inside the packet; else all it touches) */
static void fill_modem(const horus_rx_t *h, const hfsk_t *d, int len, int pos, int nbits, horus_rx_packet_t *p)
{
    int Nb = d->Nbits;
    int first = (len - 1 - pos) / Nb, last = (len - pos - nbits) / Nb;     /* frames ago */
    int lo = last, hi = first;
    if (pos + nbits < len && (len - pos - nbits) % Nb) lo++;               /* partial newest frame */
    if ((len - pos) % Nb) hi--;                                            /* partial oldest frame */
    if (hi < lo) { lo = last; hi = first; }
    float tones[4];
    hfsk_span_stats(d, lo, hi, tones, &p->snr_db);
    p->n_tones = d->M;
    float s = 0.0f;
    for (int m = 0; m < d->M; m++) { p->tone_hz[m] = tones[m]; s += tones[m]; }
    p->center_hz = s / (float)d->M;
    p->spacing_hz = (d->f_est[d->M - 1] - d->f_est[0]) / (float)(d->M - 1);
    p->foff_hz = p->center_hz - h->cfg.center_ref_hz;
    p->baud = d->Rs;
}

static void pkt_init(horus_rx_packet_t *p)
{
    memset(p, 0, sizeof *p);
    p->hour = p->min = p->sec = -1;
    p->lat = p->lon = NAN;
    p->alt_m = p->speed_kmh = p->temp_c = p->batt_v = NAN;
    p->sats = -1;
}

static uint16_t le16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }
static float lef32(const uint8_t *b)
{
    uint32_t u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}

/* ---- Horus Binary ------------------------------------------------------- */
static void uw_shift(uwt_t *t, int *n, int by)
{
    int k = 0;
    for (int i = 0; i < *n; i++)
        if (t[i].pos - by >= 0) { t[k] = t[i]; t[k].pos -= by; k++; }
    *n = k;
}

static void uw_drop_before(uwt_t *t, int *n, int end)
{
    int k = 0;
    for (int i = 0; i < *n; i++)
        if (t[i].pos >= end) t[k++] = t[i];
    *n = k;
}

static int uw_search(const uint8_t *bits, int len, int nnew, const int8_t *uw, int ulen, int thresh,
                     uwt_t *t, int *n)
{
    int hits = 0;
    for (int p = len - nnew - ulen; p < len - ulen; p++) {
        if (p < 0) continue;
        int corr = 0;
        for (int j = 0; j < ulen; j++) corr += bits[p + j] ? uw[j] : -uw[j];
        if (corr >= thresh && *n < MAX_UW) { t[*n].pos = p; t[*n].tried = 0; (*n)++; hits++; }
    }
    return hits;
}

/* returns true if a valid packet was decoded */
static bool bin_try(horus_rx_t *h, int pos, int nbytes_payload)
{
    int ntx = horus_l2_num_tx_bytes(nbytes_payload);
    uint8_t rx[HORUS_L2_MAX_TX], pl[HORUS_L2_MAX_PAYLOAD];
    for (int i = 0; i < ntx; i++) {
        uint8_t v = 0;
        for (int j = 0; j < 8; j++) v = (uint8_t)((v << 1) | h->bbits[pos + 8 * i + j]);
        rx[i] = v;
    }
    int ncorr = horus_l2_decode(pl, rx, nbytes_payload);
    uint16_t crc = horus_crc16(pl, (size_t)nbytes_payload - 2);
    if (crc != le16(&pl[nbytes_payload - 2])) { h->crc_fail++; return false; }

    horus_rx_packet_t p;
    pkt_init(&p);
    p.crc_ok = true;
    p.fec_corrected = ncorr;
    const uint8_t *b;
    if (nbytes_payload == 22) {          /* '<BH3sffHBBbBH' */
        p.fmt = HORUS_FMT_V1;
        p.payload_id = pl[0];
        p.seq = le16(&pl[1]);
        b = &pl[3];
    } else {                             /* '<HH3sffHBBbB9sH' */
        p.fmt = HORUS_FMT_V2;
        p.payload_id = le16(&pl[0]);
        p.seq = le16(&pl[2]);
        b = &pl[4];
    }
    if (b[0] < 24 && b[1] < 60 && b[2] < 60) { p.hour = (int8_t)b[0]; p.min = (int8_t)b[1]; p.sec = (int8_t)b[2]; }
    float lat = lef32(b + 3), lon = lef32(b + 7);
    if (fabsf(lat) <= 90.0f) p.lat = lat;
    if (fabsf(lon) <= 180.0f) p.lon = lon;
    p.alt_m = (float)le16(b + 11);
    p.speed_kmh = (float)b[13];
    p.sats = b[14];
    p.temp_c = (float)(int8_t)b[15];
    p.batt_v = 5.0f * (float)b[16] / 255.0f;
    const char *cs = horus_payload_callsign(p.payload_id);
    if (cs) snprintf(p.callsign, sizeof p.callsign, "%s", cs);
    for (int i = 0; i < nbytes_payload && 2 * i + 2 < (int)sizeof p.text; i++)
        snprintf(&p.text[2 * i], 3, "%02X", pl[i]);
    fill_modem(h, &h->bin, h->blen, pos, ntx * 8, &p);
    if (h->cfg.binary_spacing_hz <= 0) hfsk_learn_spacing(&h->bin, p.spacing_hz);
    h->packets++;
    if (h->cb) h->cb(&p, h->user);
    return true;
}

static void bin_frame(horus_rx_t *h)
{
    int Nb = h->bin.Nbits, len = h->blen;
    memmove(h->bbits, h->bbits + Nb, (size_t)(len - Nb));
    hfsk_demod(&h->bin, &h->fft, h->ring, RMASK, h->bbits + len - Nb);
    uw_shift(h->bt, &h->nbt, Nb);
    h->uw_hits += (uint32_t)uw_search(h->bbits, len, Nb, h->buw, BIN_UW_LEN, BIN_UW_LEN - 2, h->bt, &h->nbt);

    for (int i = 0; i < h->nbt; i++) {
        uwt_t *t = &h->bt[i];
        int pos = t->pos;
        if (!(t->tried & 1) && pos + V1_BITS <= len) {
            t->tried |= 1;
            if (bin_try(h, pos, 22)) { uw_drop_before(h->bt, &h->nbt, pos + V1_BITS); i = -1; continue; }
        }
        if (!(t->tried & 2) && pos + V2_BITS <= len) {
            t->tried |= 2;
            if (bin_try(h, pos, 32)) { uw_drop_before(h->bt, &h->nbt, pos + V2_BITS); i = -1; continue; }
        }
    }
    /* drop hits tried at both sizes */
    int k = 0;
    for (int i = 0; i < h->nbt; i++) if (h->bt[i].tried != 3) h->bt[k++] = h->bt[i];
    h->nbt = k;
}

/* ---- UKHAS RTTY --------------------------------------------------------- */
static int hexv(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* minimal decimal parser: [-+]digits[.digits]; NAN if no digits */
static double parse_num(const char *s, const char *e)
{
    double v = 0.0, sc = 1.0;
    int neg = 0, nd = 0, frac = 0;
    if (s < e && (*s == '-' || *s == '+')) { neg = *s == '-'; s++; }
    for (; s < e; s++) {
        if (*s >= '0' && *s <= '9') {
            nd++;
            if (frac) { sc *= 0.1; v += (*s - '0') * sc; }
            else v = v * 10.0 + (*s - '0');
        } else if (*s == '.' && !frac) {
            frac = 1;
        } else {
            return NAN;
        }
    }
    if (!nd) return NAN;
    return neg ? -v : v;
}

static void parse_ukhas(horus_rx_packet_t *p, const char *s)
{
    const char *f[8];
    int nf = 0;
    const char *q = s;
    f[nf++] = q;
    for (; *q && nf < 8; q++) if (*q == ',') f[nf++] = q + 1;
    for (int i = nf; i < 8; i++) f[i] = NULL;
    const char *end = s + strlen(s);
#define FEND(i) ((i) + 1 < nf ? f[(i) + 1] - 1 : end)
    size_t cl = (size_t)(FEND(0) - f[0]);
    if (cl >= sizeof p->callsign) cl = sizeof p->callsign - 1;
    memcpy(p->callsign, f[0], cl);
    p->callsign[cl] = 0;
    if (nf > 1) { double v = parse_num(f[1], FEND(1)); if (!isnan(v) && v >= 0) p->seq = (uint32_t)v; }
    if (nf > 2) {
        const char *t = f[2], *te = FEND(2);
        int d[6], n = 0;
        for (; t < te && n < 6; t++) if (*t >= '0' && *t <= '9') d[n++] = *t - '0';
        if (n == 6) {
            int hh = d[0] * 10 + d[1], mm = d[2] * 10 + d[3], ss = d[4] * 10 + d[5];
            if (hh < 24 && mm < 60 && ss < 60) { p->hour = (int8_t)hh; p->min = (int8_t)mm; p->sec = (int8_t)ss; }
        }
    }
    if (nf > 3) { double v = parse_num(f[3], FEND(3)); if (fabs(v) <= 90.0) p->lat = v; }
    if (nf > 4) { double v = parse_num(f[4], FEND(4)); if (fabs(v) <= 180.0) p->lon = v; }
    if (nf > 5) { double v = parse_num(f[5], FEND(5)); if (!isnan(v)) p->alt_m = (float)v; }
#undef FEND
}

/* 0: need more bits, 1: done with this hit (decoded or rejected) */
static int rtty_try(horus_rx_t *h, rframe_t *f, int pos)
{
    char buf[RTTY_MAXCH + 1];
    int nout = 0, star = -1;
    const uint8_t *bits = h->rbits;
    for (int c = 0; c < RTTY_MAXCH; c++) {
        int i = pos + c * f->step;
        if (i + f->nfield > h->rlen) return 0;
        int ch = 0;
        for (int j = 0; j < f->nfield; j++) ch |= bits[i + j] << j;
        if (star < 0) {
            if (ch == '*') star = nout;
            else if (ch < 0x20 || ch > 0x7e) return 1;
        }
        buf[nout++] = (char)ch;
        if (star >= 0 && nout >= star + 5) break;
    }
    if (star < 0 || nout < star + 5) return 1;
    buf[nout] = 0;

    int st = 0;
    while (st < 8 && st < star && buf[st] == '$') st++;
    uint16_t rx_crc = horus_crc16((const uint8_t *)&buf[st], (size_t)(star - st));
    int tx_crc = 0, okhex = 1;
    for (int i = 0; i < 4; i++) {
        int v = hexv(buf[star + 1 + i]);
        if (v < 0) okhex = 0;
        tx_crc = (tx_crc << 4) | (v & 15);
    }
    bool ok = okhex && tx_crc == rx_crc;
    if (!ok) h->crc_fail++;
    if (!ok && !h->cfg.report_bad_crc) return 1;

    horus_rx_packet_t p;
    pkt_init(&p);
    p.fmt = HORUS_FMT_RTTY;
    p.crc_ok = ok;
    buf[star + 5] = 0;
    snprintf(p.text, sizeof p.text, "%s", &buf[st]);
    buf[star] = 0;
    parse_ukhas(&p, &buf[st]);
    fill_modem(h, &h->rtty, h->rlen, pos, nout * f->step, &p);
    if (ok) {
        h->packets++;
        if (h->cfg.rtty_shift_hz <= 0) hfsk_learn_spacing(&h->rtty, p.spacing_hz);
        int end = pos + nout * f->step;
        for (int k = 0; k < 3; k++) uw_drop_before(h->rf[k].t, &h->rf[k].n, end);
    }
    if (h->cb) h->cb(&p, h->user);
    return 1;
}

static void rtty_frame(horus_rx_t *h)
{
    int Nb = h->rtty.Nbits, len = h->rlen;
    memmove(h->rbits, h->rbits + Nb, (size_t)(len - Nb));
    hfsk_demod(&h->rtty, &h->fft, h->ring, RMASK, h->rbits + len - Nb);
    for (int k = 0; k < 3; k++) {
        rframe_t *f = &h->rf[k];
        if (!f->on) continue;
        uw_shift(f->t, &f->n, Nb);
        h->uw_hits += (uint32_t)uw_search(h->rbits, len, Nb, f->uw, f->ulen, f->ulen - 2, f->t, &f->n);
    }
    for (int k = 0; k < 3; k++) {
        rframe_t *f = &h->rf[k];
        if (!f->on) continue;
        for (int i = 0; i < f->n; i++) {
            if (f->t[i].tried == 3) continue;
            int before = f->n;
            if (rtty_try(h, f, f->t[i].pos)) {
                if (f->n != before) { i = -1; continue; }   /* a decode pruned the list */
                f->t[i].tried = 3;                           /* mark done */
            }
        }
        int m = 0;
        for (int i = 0; i < f->n; i++) if (f->t[i].tried != 3) f->t[m++] = f->t[i];
        f->n = m;
    }
}

/* ---- streaming ---------------------------------------------------------- */
/* float: the SSB audio feed has no AGC, so the level is unknown (weak signals
 * can sit far below full scale); the demodulator is scale invariant */
static void put_ring(horus_rx_t *h, float y)
{
    if (!(y == y) || y > 1e6f || y < -1e6f) y = 0.0f;   /* NaN / inf guard */
    h->ring[h->w & RMASK] = y;
    h->w++;
}

static void service(horus_rx_t *h, hfsk_t *d, bool rtty)
{
    for (int guard = 0; guard < 2; guard++) {
        int32_t avail = (int32_t)(h->w - d->ipos);
        if (avail > RING - 2 * CHUNK) {          /* fell behind (should not happen): resync */
            hfsk_reset(d, h->w);
            if (rtty) { for (int k = 0; k < 3; k++) h->rf[k].n = 0; }
            else h->nbt = 0;
            return;
        }
        if (avail < (int32_t)hfsk_need(d)) return;
        if (rtty) rtty_frame(h);
        else bin_frame(h);
    }
}

void horus_rx_push(horus_rx_t *h, const float *x, size_t n)
{
    while (n) {
        size_t c = n > CHUNK ? CHUNK : n;
        if (!h->dec2) {
            for (size_t i = 0; i < c; i++) put_ring(h, x[i]);
        } else {
            for (size_t i = 0; i < c; i++) {
                h->dl[h->dlp] = h->dl[h->dlp + 64] = x[i];
                h->dlp = (h->dlp + 1) & 63;
                if ((h->ph ^= 1) == 0) continue;
                const float *s = &h->dl[h->dlp + 1];      /* 63 newest, s[62] newest */
                float y = h->hbc_c * s[31];
                for (int k = 0; k < HB_HALF; k++) y += h->hbc[k] * (s[30 - 2 * k] + s[32 + 2 * k]);
                put_ring(h, y);
            }
        }
        if (h->bin_on) service(h, &h->bin, false);
        if (h->rtty_on) service(h, &h->rtty, true);
        x += c;
        n -= c;
    }
}

void horus_rx_get_status(const horus_rx_t *h, horus_rx_status_t *st)
{
    memset(st, 0, sizeof *st);
    st->bin_on = h->bin_on;
    st->rtty_on = h->rtty_on;
    if (h->bin_on) {
        st->bin_snr_db = hfsk_snr3k(&h->bin);
        for (int m = 0; m < 4; m++) st->bin_tone_hz[m] = h->bin.f_est[m];
        st->frames += h->bin.frames;
    }
    if (h->rtty_on) {
        st->rtty_snr_db = hfsk_snr3k(&h->rtty);
        for (int m = 0; m < 2; m++) st->rtty_tone_hz[m] = h->rtty.f_est[m];
        st->frames += h->rtty.frames;
    }
    st->packets = h->packets;
    st->crc_fail = h->crc_fail;
    st->uw_hits = h->uw_hits;
    st->mem_bytes = h->mem;
}

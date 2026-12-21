/* test_mesh.c — Meshtastic / LoRa receiver tests (decoders/lora_rx.c,
 * decoders/mesh_rx.c, dsp/wide_iq.c).
 *
 *   ./test_mesh            unit tests + end-to-end checks + a short sensitivity check
 *   ./test_mesh quick      unit tests + end-to-end checks (no sensitivity, short noise run)
 *   ./test_mesh sweep [n]  packet success vs SNR: LongFast, LongSlow and the
 *                          SF11/BW125 reference (n packets per point, default 40)
 *   ./test_mesh dump f.iq  write 10 s of LongFast traffic as int16 IQ at 160 kHz
 *
 * Channel model for the end-to-end tests: LoRa modulator at 640 kHz complex
 * (TX clock error = timing drift and bandwidth scale, carrier offset, random
 * start phase / time), complex AWGN with the SNR defined in the LoRa bandwidth,
 * the NAU88C22 decimation filter (passband 0.4535 Fs, stopband 0.5465 Fs,
 * 70 dB; parameters below, unverified for this part), /4 to 160 kHz, scaled to
 * -20 dBFS rms and quantised to int16, packed as SAI frames (L = Q, R = I),
 * through wide_iq in 256-frame ISR blocks, drained in 1024-sample chunks into
 * mesh_rx_process(). The LO sits 12 kHz below the channel (as the firmware
 * tunes), so the channel is at +12 kHz in the IQ.
 */
#include "lora_rx.h"
#include "mesh_rx.h"
#include "wide_iq.h"
#include "fft/kiss_fft.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

/* codec filter model (fractions of the 160 kHz rate) */
static double g_codec_pass = 0.4535, g_codec_stop = 0.5465, g_codec_att = 70.0;

/* ------------------------------------------------------------------ rng */
static uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd32(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return (uint32_t)(g_rng >> 16);
}
static double urand(void) { return (rnd32() + 0.5) / 4294967296.0; }
static double gauss(void)
{
    static int have = 0;
    static double save;
    if (have) { have = 0; return save; }
    double r = sqrt(-2.0 * log(urand())), a = 2.0 * M_PI * urand();
    save = r * sin(a); have = 1;
    return r * cos(a);
}

/* ------------------------------------------------------------------ unit tests */
static int hex2bin(const char *h, uint8_t *o)
{
    int n = 0;
    while (h[0] && h[1]) { unsigned v; sscanf(h, "%2x", &v); o[n++] = (uint8_t)v; h += 2; }
    return n;
}

static void test_aes(void)
{
    uint8_t k[16], p[16], c[16], o[16];
    hex2bin("000102030405060708090a0b0c0d0e0f", k);
    hex2bin("00112233445566778899aabbccddeeff", p);
    hex2bin("69c4e0d86a7b0430d8cdb78070b4c55a", c);
    mesh_aes128_encrypt(k, p, o);
    CHECK(!memcmp(o, c, 16), "AES-128 FIPS-197 C.1");
    hex2bin("2b7e151628aed2a6abf7158809cf4f3c", k);
    hex2bin("3243f6a8885a308d313198a2e0370734", p);
    hex2bin("3925841d02dc09fbdc118597196a0b32", c);
    mesh_aes128_encrypt(k, p, o);
    CHECK(!memcmp(o, c, 16), "AES-128 FIPS-197 B");
    /* SP 800-38A F.5.1 CTR-AES128 block 1 (counter f0f1..ff) */
    hex2bin("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff", p);
    hex2bin("ec8cdf7398607cb0f2d21675ea9ea1e4", c);
    mesh_aes128_encrypt(k, p, o);
    CHECK(!memcmp(o, c, 16), "AES-128 SP800-38A keystream");
    /* CTR round trip, 3 blocks */
    uint8_t buf[40], ref[40];
    for (int i = 0; i < 40; ++i) ref[i] = buf[i] = (uint8_t)(i * 7 + 3);
    mesh_aes_ctr(mesh_default_psk, 0x12345678u, 0xCAFEBABEu, buf, 40);
    CHECK(memcmp(buf, ref, 40) != 0, "CTR changes the data");
    mesh_aes_ctr(mesh_default_psk, 0x12345678u, 0xCAFEBABEu, buf, 40);
    CHECK(!memcmp(buf, ref, 40), "CTR round trip");
    /* keystream block 0 = AES(nonce): id LE u64, from LE u32, 0 */
    uint8_t z[16] = {0}, nonce[16] = { 0xBE, 0xBA, 0xFE, 0xCA, 0, 0, 0, 0, 0x78, 0x56, 0x34, 0x12, 0, 0, 0, 0 }, ks[16];
    mesh_aes_ctr(mesh_default_psk, 0x12345678u, 0xCAFEBABEu, z, 16);
    mesh_aes128_encrypt(mesh_default_psk, nonce, ks);
    CHECK(!memcmp(z, ks, 16), "CTR nonce layout");
    printf("aes: ok\n");
}

static void test_lora_coding(void)
{
    static const uint8_t wref[16] = { 0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1, 0xC2, 0x85, 0x0B, 0x17, 0x2F, 0x5E, 0xBC, 0x78, 0xF1, 0xE3 };
    for (int i = 0; i < 16; ++i) CHECK(lora_whitening_byte(i) == wref[i], "whitening byte %d", i);

    /* Hamming: minimum distances 2 (4/5, 4/6), 3 (4/7), 4 (4/8) */
    for (int cr = 1; cr <= 4; ++cr) {
        int dmin = 99;
        for (int a = 0; a < 16; ++a)
            for (int b = a + 1; b < 16; ++b) {
                int d = __builtin_popcount(lora_hamming_enc((uint8_t)a, cr) ^ lora_hamming_enc((uint8_t)b, cr));
                if (d < dmin) dmin = d;
            }
        static const int want[5] = { 0, 2, 2, 3, 4 };
        CHECK(dmin == want[cr], "Hamming 4/%d dmin %d", cr + 4, dmin);
    }
    CHECK(lora_hamming_enc(0x0, 4) == 0x00 && lora_hamming_enc(0xF, 4) == 0xFF, "Hamming 4/8 0/F");

    /* header checksum: all 4096 headers distinct from their 1-bit neighbours */
    int bad = 0;
    for (int h = 0; h < 4096; ++h) {
        uint8_t n[3] = { (uint8_t)(h >> 8), (uint8_t)((h >> 4) & 15), (uint8_t)(h & 15) };
        uint8_t c0 = lora_header_checksum(n);
        for (int b = 0; b < 12; ++b) {
            int h2 = h ^ (1 << b);
            uint8_t m[3] = { (uint8_t)(h2 >> 8), (uint8_t)((h2 >> 4) & 15), (uint8_t)(h2 & 15) };
            if (lora_header_checksum(m) == c0) bad++;
        }
    }
    CHECK(bad == 0, "header checksum misses %d single-bit errors", bad);

    /* CRC: payload "123456789" checks against itself; flipping a bit breaks it */
    const uint8_t s9[] = "123456789";
    uint16_t c9 = lora_payload_crc(s9, 9);
    uint8_t t9[9];
    memcpy(t9, s9, 9);
    t9[3] ^= 1;
    CHECK(lora_payload_crc(t9, 9) != c9, "CRC detects a bit flip");

    /* encode -> hard decode round trip over SF, CR, LDRO, lengths */
    uint16_t sym[1400];
    uint8_t pl[255], out[255];
    int rt = 0;
    for (int sf = 7; sf <= 12; ++sf)
        for (int cr = 1; cr <= 4; ++cr)
            for (int ld = 0; ld <= 1; ++ld)
                for (int len = 1; len <= 255; len += (len < 20 ? 1 : 37)) {
                    lora_rx_cfg_t c;
                    lora_rx_default_cfg(&c);
                    c.sf = sf; c.cr = cr; c.ldro = ld;
                    for (int i = 0; i < len; ++i) pl[i] = (uint8_t)rnd32();
                    int ns = lora_encode(&c, pl, len, sym, 1400);
                    CHECK(ns == lora_num_symbols(&c, len), "symbol count sf%d cr%d", sf, cr);
                    bool ok;
                    int l = lora_decode_symbols(&c, sym, ns, out, &ok);
                    CHECK(l == len && ok && !memcmp(out, pl, (size_t)len), "round trip sf%d cr%d ldro%d len%d", sf, cr, ld, len);
                    /* the header block is reduced rate: every symbol value - 1 is a multiple of 4 */
                    for (int i = 0; i < 8; ++i) CHECK(((sym[i] - 1) & 3) == 0, "header symbol %d not /4", i);
                    rt++;
                    /* CR 4/7, 4/8: one symbol off by +-1 bin (Gray: one bit) is corrected */
                    if (cr >= 3 && ns > 10) {
                        int k = 8 + (int)(rnd32() % (unsigned)(ns - 8));
                        uint16_t keep = sym[k];
                        sym[k] = (uint16_t)((sym[k] + (ld ? 4 : 1)) & ((1 << sf) - 1));
                        l = lora_decode_symbols(&c, sym, ns, out, &ok);
                        CHECK(l == len && ok && !memcmp(out, pl, (size_t)len), "1-bin error not corrected sf%d cr%d", sf, cr);
                        sym[k] = keep;
                    }
                }
    /* Meshtastic LongFast: 50-byte packet = 8 + 10 x 5 symbols */
    lora_rx_cfg_t lf;
    lora_rx_default_cfg(&lf);
    CHECK(lora_num_symbols(&lf, 50) == 58, "LongFast 50 B: %d symbols", lora_num_symbols(&lf, 50));
    CHECK(!lora_ldro(&lf), "LongFast LDRO off");
    lf.sf = 12; lf.bw_hz = 125000;
    CHECK(lora_ldro(&lf), "SF12/BW125 LDRO on");
    printf("lora coding: ok (%d round trips)\n", rt);
}

/* --- protobuf writer for the tests --- */
typedef struct { uint8_t b[256]; int n; } pbw_t;
static void pw_var(pbw_t *w, uint64_t v) { do { uint8_t c = v & 0x7f; v >>= 7; w->b[w->n++] = c | (v ? 0x80 : 0); } while (v); }
static void pw_key(pbw_t *w, int f, int wt) { pw_var(w, (uint64_t)(f << 3 | wt)); }
static void pw_u(pbw_t *w, int f, uint64_t v) { pw_key(w, f, 0); pw_var(w, v); }
static void pw_f32(pbw_t *w, int f, uint32_t v) { pw_key(w, f, 5); for (int i = 0; i < 4; ++i) w->b[w->n++] = (uint8_t)(v >> (8 * i)); }
static void pw_flt(pbw_t *w, int f, float x) { uint32_t u; memcpy(&u, &x, 4); pw_f32(w, f, u); }
static void pw_bytes(pbw_t *w, int f, const void *d, int n) { pw_key(w, f, 2); pw_var(w, (uint64_t)n); memcpy(w->b + w->n, d, (size_t)n); w->n += n; }
static void pw_str(pbw_t *w, int f, const char *s) { pw_bytes(w, f, s, (int)strlen(s)); }

/* Meshtastic over-the-air packet: header + AES-CTR(Data{portnum, payload}) */
static int build_mesh(uint8_t *out, uint32_t to, uint32_t from, uint32_t id, int hop_limit, int hop_start,
                      uint8_t chash, const uint8_t *key, int port, const uint8_t *pl, int pll)
{
    pbw_t d = { .n = 0 };
    pw_u(&d, 1, (uint64_t)port);
    pw_bytes(&d, 2, pl, pll);
    for (int i = 0; i < 4; ++i) {
        out[i] = (uint8_t)(to >> (8 * i));
        out[4 + i] = (uint8_t)(from >> (8 * i));
        out[8 + i] = (uint8_t)(id >> (8 * i));
    }
    out[12] = (uint8_t)((hop_limit & 7) | ((hop_start & 7) << 5));
    out[13] = chash;
    out[14] = 0;
    out[15] = (uint8_t)(from & 0xFF);
    memcpy(out + 16, d.b, (size_t)d.n);
    mesh_aes_ctr(key, from, id, out + 16, d.n);
    return 16 + d.n;
}

static void test_mesh_layer(void)
{
    uint8_t h = mesh_channel_hash("LongFast", mesh_default_psk, 16);
    CHECK(h == 0x08, "LongFast channel hash %02X (expected 08)", h);
    double f = mesh_channel_freq_hz(915e6, 928e6, 0, 250e3, "LongFast");
    CHECK(fabs(f - 919.875e6) < 1, "ANZ LongFast %.3f MHz (expected 919.875)", f / 1e6);
    double fus = mesh_channel_freq_hz(902e6, 928e6, 0, 250e3, "LongFast");
    CHECK(fabs(fus - 906.875e6) < 1, "US LongFast %.3f MHz (expected 906.875)", fus / 1e6);

    mesh_rx_cfg_t c;
    mesh_rx_default_cfg(&c);
    mesh_pkt_t p;
    uint8_t pkt[256];

    /* text */
    const char *msg = "G'day from VK3 - test 123";
    int n = build_mesh(pkt, 0xFFFFFFFFu, 0xA1B2C3D4u, 0x11223344u, 3, 3, h, mesh_default_psk, 1, (const uint8_t *)msg, (int)strlen(msg));
    CHECK(mesh_parse(&c, pkt, n, &p), "parse text");
    CHECK(p.decrypted && p.portnum == 1 && !strcmp(p.text, msg), "text: dec %d port %d '%s'", p.decrypted, p.portnum, p.text);
    CHECK(p.from == 0xA1B2C3D4u && p.to == 0xFFFFFFFFu && p.id == 0x11223344u, "header ids");
    CHECK(p.hop_limit == 3 && p.hop_start == 3 && !p.want_ack && !p.via_mqtt && p.relay_node == 0xD4, "flags");
    printf("  %s\n", p.summary);

    /* position: -37.8136, 144.9631, 31 m; and a negative altitude */
    pbw_t pos = { .n = 0 };
    pw_f32(&pos, 1, (uint32_t)(int32_t)-378136000);
    pw_f32(&pos, 2, (uint32_t)(int32_t)1449631000);
    pw_u(&pos, 3, (uint64_t)(int64_t)-12);          /* int32 negative: 10-byte varint */
    pw_f32(&pos, 4, 1700000000u);
    n = build_mesh(pkt, 0xFFFFFFFFu, 0x0BADF00Du, 77, 7, 7, h, mesh_default_psk, 3, pos.b, pos.n);
    mesh_parse(&c, pkt, n, &p);
    CHECK(p.decrypted && p.has_pos && fabs(p.lat + 37.8136) < 1e-6 && fabs(p.lon - 144.9631) < 1e-6 && p.alt_m == -12,
          "position %f %f %d", p.lat, p.lon, (int)p.alt_m);
    printf("  %s\n", p.summary);

    /* node info */
    pbw_t u = { .n = 0 };
    pw_str(&u, 1, "!0badf00d");
    pw_str(&u, 2, "Malahit test node");
    pw_str(&u, 3, "MLHT");
    uint8_t mac[6] = { 1, 2, 3, 4, 5, 6 };
    pw_bytes(&u, 4, mac, 6);
    pw_u(&u, 5, 43);
    pw_u(&u, 7, 1);
    n = build_mesh(pkt, 0xFFFFFFFFu, 0x0BADF00Du, 78, 3, 3, h, mesh_default_psk, 4, u.b, u.n);
    mesh_parse(&c, pkt, n, &p);
    CHECK(p.decrypted && p.has_user && !strcmp(p.user_id, "!0badf00d") && !strcmp(p.long_name, "Malahit test node") &&
          !strcmp(p.short_name, "MLHT") && p.hw_model == 43, "nodeinfo");
    printf("  %s\n", p.summary);

    /* telemetry: device metrics */
    pbw_t dm = { .n = 0 }, t = { .n = 0 };
    pw_u(&dm, 1, 87);
    pw_flt(&dm, 2, 4.05f);
    pw_flt(&dm, 3, 12.5f);
    pw_flt(&dm, 4, 1.25f);
    pw_u(&dm, 5, 3600);
    pw_f32(&t, 1, 1700000000u);
    pw_bytes(&t, 2, dm.b, dm.n);
    n = build_mesh(pkt, 0xFFFFFFFFu, 0x0BADF00Du, 79, 3, 3, h, mesh_default_psk, 67, t.b, t.n);
    mesh_parse(&c, pkt, n, &p);
    CHECK(p.decrypted && p.has_dev && p.battery == 87 && fabs(p.voltage - 4.05f) < 1e-6 && fabs(p.ch_util - 12.5f) < 1e-6 &&
          p.uptime_s == 3600, "telemetry");
    printf("  %s\n", p.summary);

    /* other port: traceroute */
    uint8_t rd[4] = { 0x0a, 0x00, 0x00, 0x00 };
    n = build_mesh(pkt, 0x01020304u, 0x0BADF00Du, 80, 2, 5, h, mesh_default_psk, 70, rd, 4);
    mesh_parse(&c, pkt, n, &p);
    CHECK(p.decrypted && p.portnum == 70 && !strcmp(p.portname, "TRACEROUTE") && p.hop_limit == 2 && p.hop_start == 5, "traceroute");
    printf("  %s\n", p.summary);

    /* unknown channel (private key): header only */
    uint8_t key2[16];
    for (int i = 0; i < 16; ++i) key2[i] = (uint8_t)(i * 13 + 1);
    n = build_mesh(pkt, 0xFFFFFFFFu, 0x0BADF00Du, 81, 3, 3, mesh_channel_hash("Secret", key2, 16), key2, 1, (const uint8_t *)"hidden", 6);
    mesh_parse(&c, pkt, n, &p);
    CHECK(!p.decrypted && !p.undecodable && p.portnum == -1 && p.from == 0x0BADF00Du, "private channel stays encrypted");
    printf("  %s\n", p.summary);

    /* same hash, wrong key: the protobuf check rejects most garbage */
    int fooled = 0;
    for (int k = 0; k < 200; ++k) {
        for (int i = 0; i < 16; ++i) key2[i] = (uint8_t)rnd32();
        char txt[64];
        snprintf(txt, sizeof txt, "message number %d with some text", k);
        n = build_mesh(pkt, 0xFFFFFFFFu, rnd32(), rnd32(), 3, 3, h, key2, 1, (const uint8_t *)txt, (int)strlen(txt));
        mesh_parse(&c, pkt, n, &p);
        fooled += p.decrypted;
        CHECK(p.decrypted != p.undecodable, "same hash: decrypted or flagged undecodable");
    }
    printf("  wrong key with a matching hash: %d/200 parsed as Data (garbage)\n", fooled);
    CHECK(fooled < 40, "too many wrong-key packets parse: %d", fooled);

    /* malformed / short */
    CHECK(!mesh_parse(&c, pkt, 10, &p), "short packet rejected");
    printf("mesh layer: ok\n");
}

/* ------------------------------------------------------------------ channel */

typedef struct {
    double snr_db;        /* in the LoRa bandwidth */
    double chan_hz;       /* channel centre in the IQ (LO offset) */
    double cfo_hz;        /* carrier error */
    double sfo_ppm;       /* TX clock error (timing + bandwidth) */
    int    wide_shift;    /* 1: wide_iq shifts the channel to 0 Hz (decoder chan_hz 0) */
} chan_t;

#define FS_HI 640000.0
#define DEC   4

typedef struct {
    float *re, *im;       /* 640 kHz work */
    size_t n, cap;
} sig_t;

static void sig_reserve(sig_t *s, size_t n)
{
    if (n <= s->cap) return;
    s->re = realloc(s->re, n * sizeof(float));
    s->im = realloc(s->im, n * sizeof(float));
    s->cap = n;
}

/* append one LoRa frame (preamble .. last symbol) at amplitude 1 starting at sample
 * s->n + lead (fractional start is random) */
static void modulate(sig_t *s, const lora_rx_cfg_t *c, const uint16_t *sym, int nsym, const chan_t *ch, double lead_s)
{
    const int N = 1 << c->sf;
    const double k = 1.0 + ch->sfo_ppm * 1e-6;
    const double bw = c->bw_hz * k, ts = N / (double)c->bw_hz / k;
    const int np = c->preamble_len;
    const int nseg = np + 2 + 3 + nsym;
    const double total = (np + 4.25 + nsym) * ts;
    const double t0 = lead_s + urand() / FS_HI;
    size_t start = s->n, end = s->n + (size_t)((t0 + total) * FS_HI) + 2;
    sig_reserve(s, end);
    for (size_t i = start; i < end; ++i) s->re[i] = s->im[i] = 0.0f;
    double ph = 2.0 * M_PI * urand();
    const double foff = ch->chan_hz + ch->cfo_hz;
    const int s1 = (c->sync_word >> 4) << 3, s2 = (c->sync_word & 15) << 3;
    for (size_t i = start; i < end; ++i) {
        double t = (double)(i - start) / FS_HI - t0;
        double f = 0.0;
        int on = 0;
        if (t >= 0.0 && t < total) {
            double u = t / ts;                 /* symbols since the start */
            int seg = (int)floor(u);
            double frac = u - seg;
            int up = 1, val = 0;
            if (seg < np) val = 0;
            else if (seg == np) val = s1;
            else if (seg == np + 1) val = s2;
            else if (u < np + 4.25) { up = 0; frac = u - (np + 2); frac -= floor(frac); }
            else {
                double ud = u - (np + 4.25);
                int ds = (int)floor(ud);
                frac = ud - ds;
                if (ds >= nsym) ds = nsym - 1;
                val = sym[ds];
            }
            (void)nseg;
            double p = val + frac * N;
            p -= floor(p / N) * N;
            f = up ? (p / N - 0.5) * bw : (0.5 - p / N) * bw;
            on = 1;
        }
        if (on) {
            s->re[i] = (float)cos(ph);
            s->im[i] = (float)sin(ph);
        }
        ph += 2.0 * M_PI * (f + foff) / FS_HI;
        if (ph > 1e4) ph = fmod(ph, 2.0 * M_PI);
    }
    s->n = end;
}

static void add_silence(sig_t *s, double secs)
{
    size_t m = (size_t)(secs * FS_HI);
    sig_reserve(s, s->n + m);
    memset(s->re + s->n, 0, m * sizeof(float));
    memset(s->im + s->n, 0, m * sizeof(float));
    s->n += m;
}

static float *g_codec_h;
static int g_codec_nt;

static void codec_design(void)
{
    free(g_codec_h);
    const double fs = FS_HI, fp = g_codec_pass * 160000.0, fsb = g_codec_stop * 160000.0;
    const double fc = 0.5 * (fp + fsb), A = g_codec_att, beta = 0.1102 * (A - 8.7);
    int n = (int)ceil((A - 8.0) / (2.285 * 2.0 * M_PI * (fsb - fp) / fs)) + 1;
    n |= 1;
    g_codec_nt = n;
    g_codec_h = malloc(sizeof(float) * (size_t)n);
    double mid = (n - 1) / 2.0, sum = 0.0, i0b;
    {
        double s = 1, t = 1, q = beta * beta / 4;
        for (int k = 1; k < 60; ++k) { t *= q / ((double)k * k); s += t; }
        i0b = s;
    }
    for (int i = 0; i < n; ++i) {
        double t = i - mid, r = t / (mid + 0.5);
        double x = beta * sqrt(fmax(0.0, 1.0 - r * r)), s = 1, tt = 1, q = x * x / 4;
        for (int k = 1; k < 60; ++k) { tt *= q / ((double)k * k); s += tt; if (tt < 1e-14 * s) break; }
        double h = (t == 0.0) ? 2.0 * fc / fs : sin(2.0 * M_PI * fc / fs * t) / (M_PI * t);
        g_codec_h[i] = (float)(h * s / i0b);
        sum += g_codec_h[i];
    }
    for (int i = 0; i < n; ++i) g_codec_h[i] = (float)(g_codec_h[i] / sum);
}

/* noise, codec filter, /4, scale, int16 SAI frames (L = Q, R = I) */
static int16_t *to_sai(sig_t *s, const chan_t *ch, int bw_hz, size_t *frames, double rms_dbfs)
{
    const double sigma = sqrt(FS_HI / (bw_hz * pow(10.0, ch->snr_db / 10.0)) / 2.0);
    for (size_t i = 0; i < s->n; ++i) {
        s->re[i] += (float)(sigma * gauss());
        s->im[i] += (float)(sigma * gauss());
    }
    const int nt = g_codec_nt;
    size_t nout = s->n > (size_t)nt ? (s->n - (size_t)nt) / DEC : 0;
    float *yr = malloc(sizeof(float) * nout), *yi = malloc(sizeof(float) * nout);
    double pw = 0.0;
    for (size_t o = 0; o < nout; ++o) {
        const float *ar = s->re + o * DEC, *ai = s->im + o * DEC;
        float r = 0, q = 0;
        for (int k = 0; k < nt; ++k) { r += g_codec_h[k] * ar[k]; q += g_codec_h[k] * ai[k]; }
        yr[o] = r; yi[o] = q;
        pw += (double)r * r + (double)q * q;
    }
    double g = pow(10.0, rms_dbfs / 20.0) * 32768.0 / sqrt(pw / (nout ? nout : 1) + 1e-30);
    int16_t *lr = malloc(sizeof(int16_t) * 2 * nout);
    for (size_t o = 0; o < nout; ++o) {
        double vi = yr[o] * g, vq = yi[o] * g;
        if (vi > 32767) vi = 32767;
        if (vi < -32767) vi = -32767;
        if (vq > 32767) vq = 32767;
        if (vq < -32767) vq = -32767;
        lr[2 * o] = (int16_t)lrint(vq);        /* L slot = Q */
        lr[2 * o + 1] = (int16_t)lrint(vi);    /* R slot = I */
    }
    free(yr); free(yi);
    *frames = nout;
    return lr;
}

/* ------------------------------------------------------------------ e2e harness */

#define MAXREF 64
typedef struct {
    uint8_t ref[MAXREF][256];
    int reflen[MAXREF], nref;
    int got[MAXREF];
    int good, bad, dup;
    float last_snr, last_cfo, last_drift;
    mesh_pkt_t last;
    int verbose;
    int flagged;
} sink_t;

static void on_mesh(const mesh_pkt_t *p, void *user)
{
    sink_t *k = user;
    /* rebuild the over-the-air bytes from the header + raw payload is not possible
     * after decryption, so match on (from, id) */
    int hit = -1;
    for (int i = 0; i < k->nref; ++i) {
        const uint8_t *r = k->ref[i];
        uint32_t from = (uint32_t)(r[4] | r[5] << 8 | r[6] << 16 | (uint32_t)r[7] << 24);
        uint32_t id = (uint32_t)(r[8] | r[9] << 8 | r[10] << 16 | (uint32_t)r[11] << 24);
        if (from == p->from && id == p->id) { hit = i; break; }
    }
    if (hit < 0 && p->undecodable) {
        /* CRC-16 collision on a corrupt packet, flagged by the mesh layer (does not
         * decrypt to a valid Data message): not a false packet as shown to the user */
        k->flagged++;
        printf("    flagged: %s (from %08lx id %08lx SNR %.1f)\n", p->summary, (unsigned long)p->from,
               (unsigned long)p->id, p->snr_db);
    }
    else if (hit < 0) {
        k->bad++;
        printf("    FALSE: %s (from %08lx id %08lx len %d SNR %.1f)\n", p->summary, (unsigned long)p->from,
               (unsigned long)p->id, p->payload_len, p->snr_db);
    }
    else if (k->got[hit]) k->dup++;
    else { k->got[hit] = 1; k->good++; }
    k->last_snr = p->snr_db;
    k->last_cfo = p->cfo_hz;
    k->last_drift = p->drift_ppm;
    k->last = *p;
    if (k->verbose) printf("    rx: %s | SNR %.1f dB, level %.1f dBFS, CFO %+.0f Hz, drift %+.1f ppm\n",
                           p->summary, p->snr_db, p->level_dbfs, p->cfo_hz, p->drift_ppm);
}

/* run the SAI frames through wide_iq + mesh_rx */
static double g_dec_secs;
static void run_rx(mesh_rx_t *rx, const int16_t *lr, size_t frames, const chan_t *ch)
{
    static wide_iq_sample_t ring[WIDE_IQ_RING_DEFAULT];
    static wide_iq_t w;
    wide_iq_init(&w, ring, WIDE_IQ_RING_DEFAULT);
    wide_iq_set_iq(&w, 0, 0);
    wide_iq_set_shift(&w, ch->wide_shift ? (float)ch->chan_hz : 0.0f);
    wide_iq_enable(&w, 1);
    int16_t buf[2 * 1024];
    clock_t t0 = clock();
    for (size_t i = 0; i < frames; i += 256) {
        size_t m = frames - i < 256 ? frames - i : 256;
        wide_iq_process(&w, lr + 2 * i, m);
        size_t r;
        while ((r = wide_iq_read(&w, buf, 1024)) > 0) mesh_rx_process(rx, buf, r);
    }
    g_dec_secs += (double)(clock() - t0) / CLOCKS_PER_SEC;
    CHECK(wide_iq_take_overruns(&w) == 0, "wide_iq overruns");
}

static mesh_rx_t *make_rx(const mesh_rx_cfg_t *mc, const chan_t *ch, sink_t *sink)
{
    mesh_rx_cfg_t c = *mc;
    if (ch->wide_shift) { c.phy.chan_hz = 0.0f; c.phy.band_center_hz = (float)-ch->chan_hz; }
    else { c.phy.chan_hz = (float)ch->chan_hz; c.phy.band_center_hz = 0.0f; }
    return mesh_rx_create(&c, on_mesh, sink);
}

/* make a random Meshtastic text packet of `tlen` characters */
static int rand_mesh_packet(uint8_t *out, int tlen)
{
    char txt[200];
    for (int i = 0; i < tlen; ++i) txt[i] = (char)(' ' + rnd32() % 95);
    uint8_t h = mesh_channel_hash("LongFast", mesh_default_psk, 16);
    return build_mesh(out, 0xFFFFFFFFu, rnd32() | 1, rnd32(), 3, 3, h, mesh_default_psk, 1, (const uint8_t *)txt, tlen);
}

/* npk packets through one channel realisation per packet; returns successes */
static int trial(const mesh_rx_cfg_t *mc, chan_t ch, int npk, int tlen, int randomise, sink_t *sink, int *false_pk)
{
    memset(sink, 0, sizeof *sink);
    mesh_rx_t *rx = make_rx(mc, &ch, sink);
    if (!rx) { CHECK(0, "mesh_rx_create"); return 0; }
    const lora_rx_cfg_t *lc = &mc->phy;
    sig_t s = { 0 };
    uint16_t sym[1400];
    int done = 0;
    while (done < npk) {
        /* a batch of up to 8 packets per signal buffer */
        int nb = npk - done < 8 ? npk - done : 8;
        s.n = 0;
        int i0 = sink->nref;
        for (int b = 0; b < nb && sink->nref < MAXREF; ++b) {
            chan_t cb = ch;
            if (randomise) {
                cb.cfo_hz = ch.cfo_hz * (2.0 * urand() - 1.0);
                cb.sfo_ppm = ch.sfo_ppm * (2.0 * urand() - 1.0);
            }
            int idx = sink->nref++;
            sink->reflen[idx] = rand_mesh_packet(sink->ref[idx], tlen);
            lora_rx_cfg_t c2 = *lc;
            c2.has_crc = true;
            int ns = lora_encode(&c2, sink->ref[idx], sink->reflen[idx], sym, 1400);
            if (getenv("TXSYM")) { printf("tx:"); for (int q = 0; q < ns; ++q) printf(" %d", sym[q]); printf("\n"); }
            modulate(&s, &c2, sym, ns, &cb, 0.05 + 0.2 * urand());
        }
        add_silence(&s, 0.3);
        size_t frames;
        int16_t *lr = to_sai(&s, &ch, lc->bw_hz, &frames, -20.0);
        run_rx(rx, lr, frames, &ch);
        free(lr);
        done += sink->nref - i0;
        if (sink->nref >= MAXREF) {
            /* recycle the reference table (keep counts) */
            sink->nref = 0;
            memset(sink->got, 0, sizeof sink->got);
        }
    }
    free(s.re); free(s.im);
    if (false_pk) *false_pk = sink->bad;
    int good = sink->good;
    mesh_rx_destroy(rx);
    return good;
}

static void preset_cfg(mesh_rx_cfg_t *c, mesh_preset_t p)
{
    mesh_rx_default_cfg(c);
    mesh_rx_set_preset(c, p);
    /* the test packets are on the LongFast channel name/key whatever the preset */
    snprintf(c->channel_name, sizeof c->channel_name, "LongFast");
}

/* platform-FFT hook test: in place through a kiss plan + scratch */
typedef struct { kiss_fft_cfg cfg; kiss_fft_cpx *tmp; int n, calls; } hook_t;
static void hook_fft(void *ctx, float *buf, int n)
{
    hook_t *h = ctx;
    if (h->n != n) {
        free(h->cfg); free(h->tmp);
        h->cfg = kiss_fft_alloc(n, 0, NULL, NULL);
        h->tmp = malloc(sizeof(kiss_fft_cpx) * (size_t)n);
        h->n = n;
    }
    kiss_fft(h->cfg, (const kiss_fft_cpx *)buf, h->tmp);
    memcpy(buf, h->tmp, sizeof(kiss_fft_cpx) * (size_t)n);
    h->calls++;
}

static void test_e2e(void)
{
    struct { mesh_preset_t p; const char *name; double cfo, sfo; int shift; double snr; } cases[] = {
        { MESH_PRESET_LONG_FAST, "LongFast  +15 kHz +20 ppm", 15000, 20, 0, 0 },
        { MESH_PRESET_LONG_FAST, "LongFast  -18 kHz -20 ppm", -18000, -20, 0, 0 },
        { MESH_PRESET_LONG_FAST, "LongFast  +18 kHz -40 ppm (NCO in wide_iq)", 18000, -40, 1, 0 },
        { MESH_PRESET_LONG_SLOW, "LongSlow  +10 kHz +20 ppm", 10000, 20, 0, 0 },
        { MESH_PRESET_LONG_SLOW, "LongSlow  -12 kHz -40 ppm", -12000, -40, 0, 0 },
        { MESH_PRESET_LONG_MODERATE, "LongModerate +8 kHz +30 ppm", 8000, 30, 0, 0 },
        { MESH_PRESET_MEDIUM_FAST, "MediumFast -9 kHz +20 ppm", -9000, 20, 0, 0 },
        { MESH_PRESET_SHORT_FAST, "ShortFast +18 kHz -20 ppm", 18000, -20, 0, 0 },
        { (mesh_preset_t)100, "SF9/BW62.5 CR4/6 +6 kHz +20 ppm", 6000, 20, 0, 0 },
        { (mesh_preset_t)101, "SF7/BW125 CR4/5 -20 kHz -20 ppm", -20000, -20, 0, 0 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        mesh_rx_cfg_t c;
        preset_cfg(&c, cases[i].p < 100 ? cases[i].p : MESH_PRESET_LONG_FAST);
        if (cases[i].p == 100) { c.phy.sf = 9; c.phy.bw_hz = 62500; c.phy.cr = 2; }
        if (cases[i].p == 101) { c.phy.sf = 7; c.phy.bw_hz = 125000; c.phy.cr = 1; c.phy.sync_word = 0x12; }
        chan_t ch = { cases[i].snr, 12000.0, cases[i].cfo, cases[i].sfo, cases[i].shift };
        sink_t sink;
        int fp = 0;
        int n = 4;
        int ok = trial(&c, ch, n, 40, 0, &sink, &fp);
        printf("e2e %-44s %d/%d  SNR %5.1f dB  CFO %+6.0f Hz  drift %+5.1f ppm\n", cases[i].name, ok, n,
               sink.last_snr, sink.last_cfo, sink.last_drift);
        CHECK(ok == n && fp == 0, "%s: %d/%d decoded, %d false", cases[i].name, ok, n, fp);
        CHECK(fabs(sink.last_cfo - cases[i].cfo) < 300, "%s: CFO %.0f vs %.0f", cases[i].name, sink.last_cfo, cases[i].cfo);
        CHECK(fabs(sink.last_snr - 0.0) < 3.0 || cases[i].p != MESH_PRESET_LONG_FAST, "%s: SNR estimate %.1f", cases[i].name, sink.last_snr);
    }
    /* longest packet, LongFast, -40 ppm (drift over 2 s) */
    {
        mesh_rx_cfg_t c;
        preset_cfg(&c, MESH_PRESET_LONG_FAST);
        chan_t ch = { 0.0, 12000.0, 5000, -40, 0 };
        sink_t sink;
        int fp;
        int ok = trial(&c, ch, 2, 190, 0, &sink, &fp);
        printf("e2e LongFast 237-byte packets, -40 ppm          %d/2\n", ok);
        CHECK(ok == 2 && fp == 0, "long packets");
    }
    /* verbose example */
    {
        mesh_rx_cfg_t c;
        preset_cfg(&c, MESH_PRESET_LONG_FAST);
        chan_t ch = { -5.0, 12000.0, 3100, 7, 0 };
        sink_t sink;
        memset(&sink, 0, sizeof sink);
        sink.verbose = 1;
        mesh_rx_t *rx = make_rx(&c, &ch, &sink);
        sig_t s = { 0 };
        uint16_t sym[1400];
        const char *msg = "Hello mesh from the Malahit";
        sink.reflen[0] = build_mesh(sink.ref[0], 0xFFFFFFFFu, 0xDA63A1B4u, 0x5EED1234u, 3, 3, 0x08, mesh_default_psk, 1,
                                    (const uint8_t *)msg, (int)strlen(msg));
        sink.nref = 1;
        int ns = lora_encode(&c.phy, sink.ref[0], sink.reflen[0], sym, 1400);
        modulate(&s, &c.phy, sym, ns, &ch, 0.1);
        add_silence(&s, 0.2);
        size_t frames;
        int16_t *lr = to_sai(&s, &ch, c.phy.bw_hz, &frames, -20.0);
        run_rx(rx, lr, frames, &ch);
        CHECK(sink.good == 1 && !strcmp(sink.last.text, msg), "example text");
        CHECK(fabs(sink.last.cfo_hz - 3100) < 100, "example CFO %.0f", sink.last.cfo_hz);
        CHECK(fabs(sink.last.snr_db + 5.0) < 2.0, "example SNR estimate %.1f (-5)", sink.last.snr_db);
        /* the same through the platform-FFT hook */
        hook_t hk = { 0 };
        lora_rx_set_fft(mesh_rx_phy(rx), hook_fft, &hk);
        sink.good = 0;
        memset(sink.got, 0, sizeof sink.got);
        run_rx(rx, lr, frames, &ch);
        CHECK(sink.good == 1 && hk.calls > 100, "FFT hook: %d packets, %d calls", sink.good, hk.calls);
        lora_rx_set_fft(mesh_rx_phy(rx), NULL, NULL);
        free(hk.cfg); free(hk.tmp);
        printf("  memory: %zu bytes (LongFast)\n", mesh_rx_mem_bytes(rx));
        free(lr); free(s.re); free(s.im);
        mesh_rx_destroy(rx);
        preset_cfg(&c, MESH_PRESET_LONG_SLOW);
        rx = make_rx(&c, &ch, &sink);
        printf("  memory: %zu bytes (LongSlow)\n", mesh_rx_mem_bytes(rx));
        mesh_rx_destroy(rx);
    }
}

/* noise only: no packets, few sync attempts reaching the header */
static void test_noise(double secs)
{
    mesh_preset_t ps[2] = { MESH_PRESET_LONG_FAST, MESH_PRESET_LONG_SLOW };
    for (int i = 0; i < 2; ++i) {
        mesh_rx_cfg_t c;
        preset_cfg(&c, ps[i]);
        chan_t ch = { -100.0, 12000.0, 0, 0, 0 };
        sink_t sink;
        memset(&sink, 0, sizeof sink);
        mesh_rx_t *rx = make_rx(&c, &ch, &sink);
        sig_t s = { 0 };
        double left = secs;
        while (left > 0) {
            double d = left > 10 ? 10 : left;
            s.n = 0;
            add_silence(&s, d);
            size_t frames;
            int16_t *lr = to_sai(&s, &ch, c.phy.bw_hz, &frames, -20.0);
            run_rx(rx, lr, frames, &ch);
            free(lr);
            left -= d;
        }
        lora_rx_stats_t st;
        lora_rx_get_stats(mesh_rx_phy(rx), &st);
        printf("noise %s %.0f s: %d packets; detects %u syncs %u hdr ok %u bad %u crc bad %u\n",
               i ? "LongSlow" : "LongFast", secs, sink.good + sink.bad, st.detects, st.syncs, st.hdr_ok, st.hdr_bad, st.crc_bad);
        CHECK(sink.good + sink.bad == 0, "false packets in noise");
        free(s.re); free(s.im);
        mesh_rx_destroy(rx);
    }
}

static void sweep(mesh_preset_t p, const char *name, double lo, double hi, double step, int npk, int ldro_force, int cr)
{
    mesh_rx_cfg_t c;
    preset_cfg(&c, p);
    if (ldro_force >= 0) c.phy.ldro = ldro_force;
    if (cr) c.phy.cr = cr;
    printf("%s (SF%d BW%.1f CR4/%d%s), %d packets/point, 40-char text (%d bytes), CFO +-15 kHz, drift +-20 ppm:\n",
           name, c.phy.sf, c.phy.bw_hz / 1e3, c.phy.cr + 4, lora_ldro(&c.phy) ? " LDRO" : "", npk, 16 + 44);
    for (double snr = hi; snr >= lo - 1e-9; snr -= step) {
        chan_t ch = { snr, 12000.0, 15000, 20, 0 };
        sink_t sink;
        int fp = 0;
        int ok = trial(&c, ch, npk, 40, 1, &sink, &fp);
        printf("  SNR %6.1f dB: %3d/%d  (%5.1f %%)%s\n", snr, ok, npk, 100.0 * ok / npk, fp ? "  FALSE PACKETS" : "");
        fflush(stdout);
        CHECK(fp == 0, "false packets at %.1f dB", snr);
    }
}

int main(int argc, char **argv)
{
    const char *mode = argc > 1 ? argv[1] : "";
    if (getenv("SEED")) g_rng ^= (uint64_t)strtoull(getenv("SEED"), NULL, 0) * 0x2545F4914F6CDD1Dull;
    if (getenv("CODEC_PASS")) g_codec_pass = atof(getenv("CODEC_PASS"));
    if (getenv("CODEC_STOP")) g_codec_stop = atof(getenv("CODEC_STOP"));
    codec_design();
    if (!strcmp(mode, "one") && argc >= 6) {
        mesh_rx_cfg_t c;
        preset_cfg(&c, (mesh_preset_t)atoi(argv[2]));
        chan_t ch = { atof(argv[5]), 12000.0, atof(argv[3]), atof(argv[4]), argc > 6 ? atoi(argv[6]) : 0 };
        sink_t sink;
        int fp;
        int ok = trial(&c, ch, argc > 7 ? atoi(argv[7]) : 1, 40, 0, &sink, &fp);
        printf("one: %d (false %d) cfo %.0f drift %.1f snr %.1f\n", ok, fp, sink.last_cfo, sink.last_drift, sink.last_snr);
        return 0;
    }
    if (!strcmp(mode, "dump") && argc >= 3) {
        /* ~10 s of decoder input (int16 re,im at 160 kHz after wide_iq): 5 packets
         * at -5 dB; preset from argv[3] (0 LongFast, 1 LongSlow) */
        mesh_rx_cfg_t c;
        preset_cfg(&c, argc > 3 ? (mesh_preset_t)atoi(argv[3]) : MESH_PRESET_LONG_FAST);
        chan_t ch = { -5.0, 12000.0, 7000, 10, 0 };
        sig_t s = { 0 };
        uint16_t sym[1400];
        uint8_t pkt[256];
        const int npk = c.phy.sf == 12 ? 2 : 5;
        for (int i = 0; i < npk; ++i) {
            int n = rand_mesh_packet(pkt, 40);
            int ns = lora_encode(&c.phy, pkt, n, sym, 1400);
            modulate(&s, &c.phy, sym, ns, &ch, i ? 1.0 : 0.5);
        }
        add_silence(&s, 10.0 - (double)s.n / FS_HI > 0.5 ? 10.0 - (double)s.n / FS_HI : 0.5);
        size_t frames;
        int16_t *lr = to_sai(&s, &ch, c.phy.bw_hz, &frames, -20.0);
        FILE *f = fopen(argv[2], "wb");
        if (!f) return 1;
        for (size_t i = 0; i < frames; ++i) {
            int16_t v[2] = { lr[2 * i + 1], lr[2 * i] };       /* re = I (R slot), im = Q (L slot) */
            fwrite(v, sizeof v, 1, f);
        }
        fclose(f);
        printf("dump: %zu samples, %d packets\n", frames, npk);
        return 0;
    }
    if (!strcmp(mode, "point") && argc >= 5) {
        mesh_rx_cfg_t c;
        preset_cfg(&c, (mesh_preset_t)atoi(argv[2]));
        if (argc > 5) { c.phy.cr = atoi(argv[5]); c.phy.ldro = atoi(argv[6]); }
        chan_t ch = { atof(argv[3]), 12000.0, 15000, 20, 0 };
        if (getenv("CFO")) ch.cfo_hz = atof(getenv("CFO"));
        if (getenv("SFO")) ch.sfo_ppm = atof(getenv("SFO"));
        if (getenv("CHAN")) ch.chan_hz = atof(getenv("CHAN"));
        sink_t sink;
        int fp;
        int n = atoi(argv[4]);
        int ok = trial(&c, ch, n, 40, 1, &sink, &fp);
        printf("point: %d/%d (false %d)\n", ok, n, fp);
        return 0;
    }
    if (!strcmp(mode, "sweep")) {
        int n = argc > 2 ? atoi(argv[2]) : 40;
        sweep(MESH_PRESET_LONG_FAST, "LongFast", -19, -11, 1, n, -1, 0);
        sweep(MESH_PRESET_LONG_MODERATE, "Reference SF11/BW125 (fits the codec band), CR4/5 no LDRO", -21, -14, 1, n, 0, 1);
        sweep(MESH_PRESET_LONG_SLOW, "LongSlow", -25, -19, 1, n, -1, 0);
        printf("decoder time %.1f s\n", g_dec_secs);
        return g_fail ? 1 : 0;
    }
    test_aes();
    test_lora_coding();
    test_mesh_layer();
    test_e2e();
    int quick = !strcmp(mode, "quick");
    test_noise(quick ? 10 : 60);
    if (!quick) {
        /* short sensitivity check: LongFast at -14 dB and LongSlow at -20 dB (~97 %, ~100 % in the 80/pt sweep) must mostly decode */
        mesh_rx_cfg_t c;
        sink_t sink;
        int fp;
        preset_cfg(&c, MESH_PRESET_LONG_FAST);
        chan_t ch = { -14.0, 12000.0, 15000, 20, 0 };
        int ok = trial(&c, ch, 16, 40, 1, &sink, &fp);
        printf("sensitivity LongFast -14 dB: %d/16\n", ok);
        CHECK(ok >= 13 && fp == 0, "LongFast at -14 dB: %d/16", ok);
        preset_cfg(&c, MESH_PRESET_LONG_SLOW);
        ch.snr_db = -20.0;
        ok = trial(&c, ch, 8, 40, 1, &sink, &fp);
        printf("sensitivity LongSlow -20 dB: %d/8\n", ok);
        CHECK(ok >= 7 && fp == 0, "LongSlow at -20 dB: %d/8", ok);
    }
    printf("decoder time %.1f s\n", g_dec_secs);
    printf(g_fail ? "test_mesh: %d FAILURES\n" : "test_mesh: all passed\n", g_fail);
    return g_fail ? 1 : 0;
}

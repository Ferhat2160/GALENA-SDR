/* test_aprs.c — host tests for decoders/aprs_rx (AFSK 1200 modem + AX.25/APRS parser).
 *
 *   1. CRC-16/X.25 check value, AX.25 address sanity.
 *   2. Parser: hand-verified real-world-format packets (uncompressed with and
 *      without timestamp, ambiguity, compressed with course/speed and with
 *      altitude, Mic-E, object, item, message, status, digipeated path, /A=).
 *   3. Modem on clean 16 kHz audio: levels 0.01..1, tone tilt +-6 dB, random
 *      push sizes.
 *   4. End-to-end: AX.25 frame -> HDLC/NRZI -> AFSK 1200/2200 -> transmitter
 *      pre-emphasis (none / 75 us / 750 us) -> FM +-3 kHz (peak) -> 160 kHz IQ
 *      with a 600 Hz carrier offset and +0.05 % baud error, complex Gaussian
 *      noise -> dsp/rx_chain.c RX_MODE_NFM (0..6 kHz, the radio default) ->
 *      aprs_rx_push in the chunks the chain produces. Decode rate vs C/N0;
 *      every report is checked against the frame sent (no wrong / duplicate
 *      reports). Fix-bits on vs off at the threshold.
 *   5. 10 minutes of receiver noise (no carrier) -> no reports.
 * Usage: test_aprs [quick]          (quick: shorter sweep and 60 s of noise)
 *        test_aprs dump file.f32 [C/N0] (16 kHz audio of 30 packets, for `make aprs_m7`)
 *        test_aprs sweep [npk]      (tuning: decodes vs C/N0 46..51 dB-Hz; env APRS_CORR,
 *                                    APRS_NSL, APRS_AGGR override the cfg, APRS_BW the NFM channel)
 */
#include "aprs_rx.h"
#include "rx_chain.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
#define CHECK(cond, ...) do { int ok_ = (cond); printf("  %s ", ok_ ? "ok  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) failures++; } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static uint64_t rng_s = 0x9E3779B97F4A7C15ull;
static void rng_seed(uint64_t s) { rng_s = s ? s : 1; }
static double urand(void)
{
    rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17;
    return ((rng_s >> 11) + 0.5) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

/* ------------------------------------------------------------ frame build */

static int put_addr(uint8_t *f, const char *call, int last, int h)
{
    char c[7] = "      ";
    int ssid = 0, k = 0;
    while (*call && *call != '-' && *call != '*' && k < 6) c[k++] = *call++;
    if (*call == '-') ssid = atoi(call + 1);
    for (int i = 0; i < 6; ++i) f[i] = (uint8_t)(c[i] << 1);
    f[6] = (uint8_t)(0x60 | (ssid << 1) | (last ? 1 : 0) | (h ? 0x80 : 0));
    return 7;
}

/* "SRC>DEST,DIGI1,DIGI2*:info" -> AX.25 UI frame (no FCS). '*' marks the
 * last repeated digi (H bit on it and every digi before it). */
static size_t build_frame(const char *mon, uint8_t *f)
{
    char tmp[512];
    strcpy(tmp, mon);
    char *colon = strchr(tmp, ':');
    *colon = 0;
    const char *info = mon + (colon - tmp) + 1;
    char *gt = strchr(tmp, '>');
    *gt = 0;
    char *addr[10];
    int na = 0;
    addr[na++] = gt + 1;                                     /* dest first in the list for now */
    for (char *p = strchr(gt + 1, ','); p; p = strchr(p + 1, ',')) { *p = 0; addr[na++] = p + 1; }
    int hlast = -1;
    for (int i = 1; i < na; ++i) if (strchr(addr[i], '*')) hlast = i;
    size_t k = 0;
    k += put_addr(f + k, addr[0], 0, 0);                     /* dest */
    k += put_addr(f + k, tmp, na == 1, 0);                   /* src */
    for (int i = 1; i < na; ++i) k += put_addr(f + k, addr[i], i == na - 1, i <= hlast);
    f[k++] = 0x03; f[k++] = 0xF0;
    size_t n = strlen(info);
    memcpy(f + k, info, n);
    return k + n;
}

static size_t add_fcs(uint8_t *f, size_t n)
{
    uint16_t c = aprs_crc16(f, n);
    f[n] = (uint8_t)c; f[n + 1] = (uint8_t)(c >> 8);
    return n + 2;
}

/* HDLC bits (one per byte, 0/1), flags + stuffed frame + flags. */
static size_t hdlc_bits(const uint8_t *f, size_t n, int npre, int npost, uint8_t *bits)
{
    size_t k = 0;
    for (int i = 0; i < npre; ++i) for (int b = 0; b < 8; ++b) bits[k++] = (0x7E >> b) & 1;
    int ones = 0;
    for (size_t i = 0; i < n; ++i)
        for (int b = 0; b < 8; ++b) {
            uint8_t v = (f[i] >> b) & 1;
            bits[k++] = v;
            if (v) { if (++ones == 5) { bits[k++] = 0; ones = 0; } }
            else ones = 0;
        }
    for (int i = 0; i < npost; ++i) for (int b = 0; b < 8; ++b) bits[k++] = (0x7E >> b) & 1;
    return k;
}

/* ------------------------------------------------------------ parser tests */

static aprs_packet_t P;
static void parse(const char *mon)
{
    uint8_t f[400];
    size_t n = build_frame(mon, f);
    bool ok = aprs_parse_frame(f, n, &P);
    if (!ok) printf("  (parse failed: %s)\n", mon);
}

static void test_parser(void)
{
    printf("CRC / address\n");
    CHECK(aprs_crc16((const uint8_t *)"123456789", 9) == 0x906E, "CRC-16/X.25(\"123456789\") = 0x%04X (0x906E)",
          aprs_crc16((const uint8_t *)"123456789", 9));
    uint8_t f[400];
    size_t n = build_frame("VK3TR-9>APRS:>hi", f);
    CHECK(aprs_ax25_addr_ok(f, n) && aprs_frame_sane(f, n), "valid frame passes the sanity checks");
    f[2] = 'a' << 1;
    CHECK(!aprs_ax25_addr_ok(f, n), "lower-case callsign rejected");
    n = build_frame("VK3TR-9>APRS:>hi", f);
    f[13] &= 0xFE;                                           /* no end-of-address bit */
    CHECK(!aprs_ax25_addr_ok(f, n), "missing address extension bit rejected");
    n = build_frame("VK3TR-9>APRS:>h\001", f);
    CHECK(!aprs_frame_sane(f, n), "control character in the info field: not sane");

    printf("Parser\n");
    parse("VK3TR-9>APRS,VK3RMD*,WIDE2-1:!3750.00S/14500.00E>Test /A=001234");
    CHECK(!strcmp(P.src, "VK3TR-9") && !strcmp(P.dest, "APRS") && !strcmp(P.path, "VK3RMD*,WIDE2-1") && P.n_digis == 2,
          "addresses: %s > %s via %s", P.src, P.dest, P.path);
    CHECK(!strcmp(P.monitor, "VK3TR-9>APRS,VK3RMD*,WIDE2-1:!3750.00S/14500.00E>Test /A=001234"), "monitor: %s", P.monitor);
    CHECK(P.type == APRS_T_POSITION && P.have_pos && NEAR(P.lat, -37.8333333, 1e-6) && NEAR(P.lon, 145.0, 1e-6) &&
          P.sym_table == '/' && P.sym_code == '>' && !P.messaging,
          "uncompressed: %.6f %.6f sym %c%c", P.lat, P.lon, P.sym_table, P.sym_code);
    CHECK(NEAR(P.alt_m, 376.1232, 0.01) && !strcmp(P.comment, "Test") && isnan(P.speed_kmh),
          "altitude %.2f m (1234 ft), comment \"%s\"", P.alt_m, P.comment);

    parse("N0CALL>APRS,WIDE1-1,WIDE2*:@092345z4903.50N/07201.75W_090/005g010t077");
    CHECK(!strcmp(P.path, "WIDE1-1,WIDE2*"), "path H bits: %s", P.path);
    CHECK(P.type == APRS_T_POSITION && P.messaging && !strcmp(P.timestamp, "092345z") &&
          NEAR(P.lat, 49.0583333, 1e-6) && NEAR(P.lon, -72.0291667, 1e-6) && P.sym_code == '_',
          "timestamped: %s %.6f %.6f", P.timestamp, P.lat, P.lon);
    CHECK(NEAR(P.course_deg, 90, 0) && NEAR(P.speed_kmh, 9.26, 0.001) && !strcmp(P.comment, "g010t077"),
          "course %.0f speed %.2f km/h comment \"%s\"", P.course_deg, P.speed_kmh, P.comment);

    parse("N0CALL>APRS:!4903.  N/07201.  W-");
    CHECK(P.have_pos && P.ambiguity == 2 && NEAR(P.lat, 49.0583333, 1e-6) && NEAR(P.lon, -72.025, 1e-6),
          "ambiguity %d -> box centre %.6f %.6f", P.ambiguity, P.lat, P.lon);

    /* APRS101 ch. 9 example: 49 30' N, 72 45' W, course 88, speed 36.2 kn */
    parse("N0CALL>APRS:=/5L!!<*e7>7P[");
    CHECK(P.have_pos && P.compressed && NEAR(P.lat, 49.5, 1e-5) && NEAR(P.lon, -72.75, 1e-5) &&
          P.sym_table == '/' && P.sym_code == '>', "compressed: %.6f %.6f sym %c%c", P.lat, P.lon, P.sym_table, P.sym_code);
    CHECK(NEAR(P.course_deg, 88, 0) && NEAR(P.speed_kmh, (pow(1.08, 47) - 1) * 1.852, 0.01) && NEAR(P.speed_kmh / 1.852, 36.2, 0.1),
          "compressed course %.0f speed %.1f kn", P.course_deg, P.speed_kmh / 1.852);
    /* APRS101 ch. 9: cs "S]" with GGA T = altitude 10004 ft */
    parse("N0CALL>APRS:=/5L!!<*e7OS]S");
    CHECK(NEAR(P.alt_m / 0.3048, 10004, 1) && isnan(P.speed_kmh), "compressed altitude %.0f ft", P.alt_m / 0.3048);

    /* Mic-E, hand-encoded: 37 50.12 S, 145 03.45 E, 25 kn, 251 deg, "En Route",
     * symbol /> , Kenwood ']' type, altitude 120 m ("54} = 10120 base 91) */
    parse("VK3TR-9>SW50Q2,WIDE1-1:`I[InPO>/]\"54}Hello");
    CHECK(P.type == APRS_T_MICE && P.have_pos && NEAR(P.lat, -37.8353333, 1e-6) && NEAR(P.lon, 145.0575, 1e-6),
          "Mic-E: %.6f %.6f", P.lat, P.lon);
    CHECK(NEAR(P.speed_kmh, 25 * 1.852, 0.001) && NEAR(P.course_deg, 251, 0) && P.sym_table == '/' && P.sym_code == '>',
          "Mic-E speed %.1f kn course %.0f sym %c%c", P.speed_kmh / 1.852, P.course_deg, P.sym_table, P.sym_code);
    CHECK(P.mice_msg && !strcmp(P.mice_msg, "En Route") && NEAR(P.alt_m, 120, 0) && !strcmp(P.comment, "Hello"),
          "Mic-E msg \"%s\" alt %.0f m comment \"%s\"", P.mice_msg ? P.mice_msg : "?", P.alt_m, P.comment);
    /* Mic-E, North/West, 12 34.56 N 8 07.45 W, speed 0, Emergency. dest: '1' '2' '3'
     * (msg bits 000), 'T' (4, North), 'U' (5, +100), 'V' (6, West). info: d = 8+90+28
     * = '~' (198-190 = 8), m = 7+60+28 = '_', h = 45+28 = 'I', SP = 80+28 = 'l'
     * (800-800 = 0 kn), DC = SE = 0+28 = 0x1C, symbol '>' table '/' */
    parse("N0CALL>123TUV:`~_Il\x1c\x1c>/");
    CHECK(P.have_pos && NEAR(P.lat, 12 + 34.56 / 60, 1e-6) && NEAR(P.lon, -(8 + 7.45 / 60), 1e-6) &&
          NEAR(P.speed_kmh, 0, 0) && NEAR(P.course_deg, 0, 0) && P.mice_msg && !strcmp(P.mice_msg, "Emergency"),
          "Mic-E N/W: %.6f %.6f %s", P.lat, P.lon, P.mice_msg ? P.mice_msg : "?");
    CHECK(strstr(P.monitor, "<0x1c><0x1c>") != NULL, "monitor shows non-printables: %s", P.monitor);

    parse("VK3TR>APRS:;LEADER   *092345z4903.50N/07201.75W>088/036");
    CHECK(P.type == APRS_T_OBJECT && !strcmp(P.name, "LEADER") && !P.killed && P.have_pos &&
          NEAR(P.lat, 49.0583333, 1e-6) && NEAR(P.course_deg, 88, 0) && NEAR(P.speed_kmh, 36 * 1.852, 1e-3),
          "object \"%s\" %.5f %.5f", P.name, P.lat, P.lon);
    parse("VK3TR>APRS:)AID #2!4903.50N/07201.75WA");
    CHECK(P.type == APRS_T_ITEM && !strcmp(P.name, "AID #2") && P.have_pos && P.sym_code == 'A',
          "item \"%s\" sym %c", P.name, P.sym_code);
    parse("VK3TR>APRS:)AID #2_4903.50N/07201.75WA");
    CHECK(P.type == APRS_T_ITEM && P.killed, "killed item");
    parse("VK3TR-7>APRS:=/5L!!<*e7> sT");                       /* c = ' ': no course/speed */
    CHECK(P.have_pos && isnan(P.speed_kmh) && isnan(P.alt_m), "compressed, cs unused");

    parse("VK3TR>APRS,WIDE2-2::VK3ABC-1 :Hello there{12");
    CHECK(P.type == APRS_T_MESSAGE && !strcmp(P.name, "VK3ABC-1") && !strcmp(P.comment, "Hello there{12"),
          "message to \"%s\": \"%s\"", P.name, P.comment);
    parse("VK3TR>APRS:>092345zNet tonight 8pm");
    CHECK(P.type == APRS_T_STATUS && !strcmp(P.timestamp, "092345z") && !strcmp(P.comment, "Net tonight 8pm"),
          "status \"%s\" at %s", P.comment, P.timestamp);
    parse("VK3TR>APRS:T#005,199,000,255,073,123,01101001");
    CHECK(P.type == APRS_T_TELEMETRY && !P.have_pos, "telemetry type");
    parse("VK3TR>APRS:Garbage !4903.50N/07201.75W-x");
    CHECK(P.type == APRS_T_POSITION && P.have_pos && !strcmp(P.comment, "x"), "'!' within 40 chars: position");
    parse("VK3TR>APRS:!49O3.50N/07201.75W-");
    CHECK(P.type == APRS_T_POSITION && !P.have_pos, "malformed latitude: no position");
}

/* ---------------------------------------------------------- clean modem */

typedef struct {
    int n, dup, wrong;
    char expect_mon[128], expect_info[160];
    uint16_t expect_len;
    int got_this;
    int fixed;
    int quiet;
} rec_t;

static void on_pkt(const aprs_packet_t *p, void *u)
{
    rec_t *r = u;
    r->n++;
    if (p->fixed_bits) r->fixed++;
    if (r->expect_len && p->frame_len == r->expect_len && !strcmp(p->monitor, r->expect_mon) && !strcmp(p->info, r->expect_info)) {
        if (r->got_this++) r->dup++;
    } else {
        r->wrong++;
        if (!r->quiet) printf("    unexpected: %s\n", p->monitor);
    }
}

static void expect(rec_t *r, const uint8_t *f, size_t n)
{
    static aprs_packet_t q;
    aprs_parse_frame(f, n, &q);
    strcpy(r->expect_mon, q.monitor);
    strcpy(r->expect_info, q.info);
    r->expect_len = (uint16_t)n;
    r->got_this = 0;
}

static const char *const SAMPLES[] = {
    "VK3TR-9>APRS,WIDE1-1,WIDE2-1:!3750.12S/14503.45E>Cooee SDR test /A=000420",
    "VK3TR-9>SW50Q2,WIDE1-1:`I[InPO>/]\"54}",
    "VK3RMD>APRS,TCPIP*:@120102z3742.50S/14457.30E#PHG5360 Mt Dandenong digi",
    "VK3ABC-7>APRS,VK3RMD*,WIDE2-1:=/5L!!<*e7>7P[ mobile",
    "VK2XYZ>APRS,WIDE2-2::VK3TR-9  :Meet at the club rooms 8pm{42",
    "VK3TR>APRS:>Cooee SDR firmware, APRS decoder bench test",
    "VK3TR-1>APRS,WIDE2-1:;REPEATER *111111z3749.00S/14458.00Er146.700MHz T091 -060",
};
#define NSAMPLES (int)(sizeof SAMPLES / sizeof SAMPLES[0])

/* AFSK audio directly at 16 kHz (no radio): mark/space amplitudes am/as. */
static double g_tone_scale = 1.0;                           /* TX tone frequency error */
static size_t afsk_audio(const uint8_t *bits, size_t nb, double am, double as, double baud, float *out, double *ph, int *tone)
{
    size_t k = 0;
    double spb = 16000.0 / baud;
    for (size_t i = 0; i < nb; ++i) {
        if (!bits[i]) *tone ^= 1;
        size_t end = (size_t)llround((i + 1) * spb);
        for (; k < end; ++k) {
            *ph += 2 * M_PI * (*tone ? 2200.0 : 1200.0) * g_tone_scale / 16000.0;
            out[k] = (float)((*tone ? as : am) * sin(*ph));
        }
    }
    return k;
}

static void test_clean(void)
{
    printf("Modem, clean 16 kHz audio\n");
    static uint8_t bits[8192];
    static float audio[16000 * 2];
    uint8_t f[400];
    const double lev[] = { 0.01, 0.3, 1.0 };
    const double tilt_db[] = { -6, 0, 6 };
    for (int L = 0; L < 3; ++L)
        for (int T = 0; T < 3; ++T) {
            rec_t r = { 0 };
            aprs_rx_t *rx = aprs_rx_create(NULL, on_pkt, &r);
            double ph = 0; int tone = 0, good = 0;
            float sil[1600] = { 0 };
            for (int s = 0; s < NSAMPLES; ++s) {
                size_t n = add_fcs(f, build_frame(SAMPLES[s], f));
                expect(&r, f, n - 2);
                size_t nb = hdlc_bits(f, n, 10, 2, bits);
                double as = lev[L] * pow(10, tilt_db[T] / 20);
                size_t na = afsk_audio(bits, nb, lev[L], as, 1200, audio, &ph, &tone);
                for (size_t k = 0; k < na;) {                 /* random push sizes */
                    size_t m = 1 + (size_t)(urand() * 1024);
                    if (m > na - k) m = na - k;
                    aprs_rx_push(rx, audio + k, m);
                    k += m;
                }
                aprs_rx_push(rx, sil, 1600);
                good += r.got_this > 0;
            }
            aprs_rx_status_t st;
            aprs_rx_get_status(rx, &st);
            CHECK(good == NSAMPLES && r.wrong == 0 && r.dup == 0 && st.frames_fixed == 0,
                  "level %.2f, space %+.0f dB: %d/%d (dups suppressed %u)", lev[L], tilt_db[T], good, NSAMPLES, st.frames_dup);
            aprs_rx_destroy(rx);
        }
    /* transmitter tone / baud errors: tones +-3 %, baud +-1 % */
    for (int e = 0; e < 4; ++e) {
        rec_t r = { 0 };
        aprs_rx_t *rx = aprs_rx_create(NULL, on_pkt, &r);
        double ph = 0, baud = 1200 * (e & 1 ? 1.01 : 0.99);
        int tone = 0, good = 0;
        float sil[1600] = { 0 };
        g_tone_scale = e & 2 ? 1.03 : 0.97;
        for (int s = 0; s < NSAMPLES; ++s) {
            size_t n = add_fcs(f, build_frame(SAMPLES[s], f));
            expect(&r, f, n - 2);
            size_t nb = hdlc_bits(f, n, 10, 2, bits);
            size_t na = afsk_audio(bits, nb, 0.3, 0.3, baud, audio, &ph, &tone);
            aprs_rx_push(rx, audio, na);
            aprs_rx_push(rx, sil, 1600);
            good += r.got_this > 0;
        }
        CHECK(good == NSAMPLES && r.wrong == 0, "tones x%.2f, baud %.0f: %d/%d", g_tone_scale, baud, good, NSAMPLES);
        aprs_rx_destroy(rx);
    }
    g_tone_scale = 1.0;
    aprs_rx_cfg_t c;
    aprs_rx_default_cfg(&c);
    printf("  memory: %zu bytes (default cfg)\n", aprs_rx_mem_bytes(&c));
    CHECK(aprs_rx_mem_bytes(&c) < 8192, "memory < 8 KB");
}

/* ------------------------------------------------------------ radio sim */

#define FS 160000.0
#define BLK 2048

typedef struct {
    rx_t rx;
    aprs_rx_t *dec;
    double A, sigma, off_hz, tau, gnorm, baud;
    double cph, aph, xprev;
    int16_t lr[2 * BLK];
    int nlr;
    float audio[BLK];
    FILE *dump;
} sim_t;

static void sim_flush(sim_t *s)
{
    if (!s->nlr) return;
    size_t got = rx_process(&s->rx, s->lr, (size_t)s->nlr, s->audio, BLK);
    if (s->dump) fwrite(s->audio, sizeof(float), got, s->dump);
    if (s->dec) aprs_rx_push(s->dec, s->audio, got);
    s->nlr = 0;
}

static inline void sim_put(sim_t *s, double I, double Q)
{
    I += s->sigma * gauss(); Q += s->sigma * gauss();
    double vi = I * 32767.0, vq = Q * 32767.0;
    if (vi > 32767) vi = 32767;
    if (vi < -32768) vi = -32768;
    if (vq > 32767) vq = 32767;
    if (vq < -32768) vq = -32768;
    s->lr[2 * s->nlr] = (int16_t)lrint(vq);
    s->lr[2 * s->nlr + 1] = (int16_t)lrint(vi);
    if (++s->nlr == BLK) sim_flush(s);
}

static void sim_gap(sim_t *s, double sec)
{
    long n = (long)(sec * FS);
    for (long i = 0; i < n; ++i) sim_put(s, 0, 0);
}

/* Transmit HDLC bits: NRZI AFSK -> pre-emphasis -> FM, peak deviation 3 kHz. */
static void sim_tx(sim_t *s, const uint8_t *bits, size_t nb)
{
    int tone = 0;
    double spb = FS / s->baud;
    long i = 0;
    for (size_t b = 0; b < nb; ++b) {
        if (!bits[b]) tone ^= 1;
        long end = (long)llround((b + 1) * spb);
        double w = 2 * M_PI * (tone ? 2200.0 : 1200.0) / FS;
        for (; i < end; ++i) {
            s->aph += w;
            double x = sin(s->aph);
            double y = (x + s->tau * FS * (x - s->xprev)) * s->gnorm;
            s->xprev = x;
            s->cph += 2 * M_PI * (s->off_hz + 3000.0 * y) / FS;
            if (s->cph > M_PI) s->cph -= 2 * M_PI;
            sim_put(s, s->A * cos(s->cph), s->A * sin(s->cph));
        }
    }
}

static void sim_init(sim_t *s, double cn0_db, double tau_us, aprs_rx_t *dec)
{
    memset(s, 0, sizeof *s);
    rx_init(&s->rx);
    rx_set_shift(&s->rx, 20000);
    rx_set_mode(&s->rx, RX_MODE_NFM, 0, getenv("APRS_BW") ? (float)atof(getenv("APRS_BW")) : 6000.0f);
    s->dec = dec;
    s->A = 0.05;
    s->sigma = cn0_db > 200 ? 0 : sqrt(s->A * s->A * FS / (2.0 * pow(10, cn0_db / 10)));
    s->off_hz = 20000 + 600;
    s->tau = tau_us * 1e-6;
    double h1 = hypot(1, 2 * M_PI * 1200 * s->tau), h2 = hypot(1, 2 * M_PI * 2200 * s->tau);
    s->gnorm = 1.0 / (h1 > h2 ? h1 : h2);
    s->baud = 1200 * 1.0005;
}

static uint8_t g_bits[16384];

/* npk packets cycling through SAMPLES; returns decoded count. */
/* fix: 0 = no FCS repair, 1 = default (agreement / vote), 2 = aggressive */
static int run_packets(double cn0, double tau_us, int npk, int fix, rec_t *r, aprs_rx_status_t *st, FILE *dump)
{
    static sim_t s;
    aprs_rx_cfg_t c;
    aprs_rx_default_cfg(&c);
    c.fix_bits = fix > 0;
    c.fix_aggressive = fix > 1;
    if (getenv("APRS_CORR")) c.corr_bits = (float)atof(getenv("APRS_CORR"));   /* tuning experiments */
    if (getenv("APRS_NSL")) c.n_slicers = atoi(getenv("APRS_NSL"));
    if (getenv("APRS_AGGR")) c.fix_aggressive = atoi(getenv("APRS_AGGR")) != 0;
    aprs_rx_t *dec = aprs_rx_create(&c, on_pkt, r);
    sim_init(&s, cn0, tau_us, dec);
    s.dump = dump;
    uint8_t f[400];
    int good = 0;
    sim_gap(&s, 0.3);
    for (int k = 0; k < npk; ++k) {
        size_t n = add_fcs(f, build_frame(SAMPLES[k % NSAMPLES], f));
        expect(r, f, n - 2);
        size_t nb = hdlc_bits(f, n, 24, 3, g_bits);          /* ~160 ms TXDELAY */
        sim_tx(&s, g_bits, nb);
        sim_gap(&s, 0.25);
        sim_flush(&s);
        good += r->got_this > 0;
    }
    if (st) aprs_rx_get_status(dec, st);
    aprs_rx_destroy(dec);
    return good;
}

static void test_e2e(bool quick)
{
    printf("End-to-end: FM +-3 kHz -> rx_chain NFM (0..6 kHz) -> aprs_rx; %s packets per point\n", quick ? "21" : "70");
    printf("  C/N0 = carrier / noise density; Eb/N0 = C/N0 - 30.8 dB; CNR in 12.5 kHz = C/N0 - 41.0 dB\n");
    const double taus[3] = { 0, 75, 750 };
    const char *tn[3] = { "flat", "75us", "750us" };
    const int npk = quick ? 21 : 70;
    double thr90[3] = { 0 };
    printf("  C/N0 dB-Hz  ");
    for (int t = 0; t < 3; ++t) printf("  %-6s", tn[t]);
    printf("\n");
    int wrong = 0, dup = 0;
    int ok100 = 1;
    for (double cn0 = 40; cn0 <= 56 + 1e-9; cn0 += quick ? 4 : 2) {
        printf("  %5.0f       ", cn0);
        for (int t = 0; t < 3; ++t) {
            rec_t r = { 0 };
            r.quiet = 1;
            int good = run_packets(cn0, taus[t], npk, 1, &r, NULL, NULL);
            wrong += r.wrong; dup += r.dup;
            double pc = 100.0 * good / npk;
            printf("  %5.1f%%", pc);
            if (pc >= 90 && !thr90[t]) thr90[t] = cn0;
            if (cn0 >= 52 && good != npk) ok100 = 0;
        }
        printf("\n");
        fflush(stdout);
    }
    printf("  90%% point: flat %.0f, 75us %.0f, 750us %.0f dB-Hz\n", thr90[0], thr90[1], thr90[2]);
    CHECK(ok100, "100%% decoded at C/N0 >= 52 dB-Hz (CNR 11 dB in 12.5 kHz) for all three emphasis cases");
    CHECK(wrong == 0 && dup == 0, "no wrong (%d) or duplicate (%d) reports in the sweep", wrong, dup);

    const int nfx = quick ? 60 : 200;
    printf("  FCS repair, same noise for each setting (%d packets per point): decoded (repaired, wrong)\n", nfx);
    int wr2 = 0;
    for (double cn0 = 48; cn0 <= 49 + 1e-9; cn0 += 1)
        for (int t = 0; t < 3; t += 2) {
            int g[3], fx[3], wr[3];
            for (int m = 0; m < 3; ++m) {
                rec_t r = { 0 };
                r.quiet = 1;
                aprs_rx_status_t st;
                rng_seed(1000 + (uint64_t)cn0 * 10 + (uint64_t)t);
                g[m] = run_packets(cn0, taus[t], nfx, m, &r, &st, NULL);
                fx[m] = (int)st.frames_fixed;
                wr[m] = r.wrong;
            }
            wr2 += wr[0] + wr[1];
            printf("    %-5s %.0f dB-Hz: off %3d, default %3d (%d, %d), aggressive %3d (%d, %d)\n",
                   tn[t], cn0, g[0], g[1], fx[1], wr[1], g[2], fx[2], wr[2]);
        }
    CHECK(wr2 == 0, "no wrong reports without repair or with the default repair");
}

static void test_noise(double sec)
{
    printf("Noise only (no carrier): %.0f s through rx_chain NFM\n", sec);
    static sim_t s;
    rec_t r = { 0 };
    aprs_rx_t *dec = aprs_rx_create(NULL, on_pkt, &r);
    sim_init(&s, 0, 0, dec);
    s.sigma = 0.02;                                          /* -34 dBFS per component */
    long n = (long)(sec * FS);
    for (long i = 0; i < n; ++i) sim_put(&s, 0, 0);
    sim_flush(&s);
    aprs_rx_status_t st;
    aprs_rx_get_status(dec, &st);
    printf("  closed frames with bad FCS %u, FCS-good with invalid address %u, repairs refused %u\n",
           st.fcs_fail, st.bad_addr, st.fix_rejected);
    CHECK(r.n == 0, "no packets reported (%d)", r.n);
    aprs_rx_destroy(dec);
}

int main(int argc, char **argv)
{
    rng_seed(7);
    if (argc >= 3 && !strcmp(argv[1], "dump")) {
        FILE *fo = fopen(argv[2], "wb");
        if (!fo) return 1;
        rec_t r = { 0 };
        int good = run_packets(argc >= 4 ? atof(argv[3]) : 50, 0, 30, 1, &r, NULL, fo);
        fclose(fo);
        printf("dumped %d packets (%d decoded) to %s\n", 30, good, argv[2]);
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "sweep")) {           /* tuning: decode %% vs C/N0, 100 packets */
        int np = argc >= 3 ? atoi(argv[2]) : 100;
        for (double cn0 = 46; cn0 <= 51; cn0 += 1) {
            printf("%4.0f", cn0);
            for (int t = 0; t < 3; ++t) {
                rec_t r = { 0 };
                aprs_rx_status_t st;
                int g = run_packets(cn0, t == 0 ? 0 : t == 1 ? 75 : 750, np, 1, &r, &st, NULL);
                printf("  %4d (fix %u, refused %u, wrong %d)", g, st.frames_fixed, st.fix_rejected, r.wrong);
            }
            printf("\n");
        }
        return 0;
    }
    bool quick = argc >= 2 && !strcmp(argv[1], "quick");
    test_parser();
    test_clean();
    test_e2e(quick);
    test_noise(quick ? 60 : 600);
    printf(failures ? "APRS: %d FAILURES\n" : "APRS: all tests passed\n", failures);
    return failures != 0;
}

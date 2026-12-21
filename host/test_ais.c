/* test_ais.c — host test of decoders/ais_rx (message layer + the whole receive
 * chain through two dsp/sonde_iq taps).
 *
 * Message layer: CRC-16/X.25 check value; parser against pyais' published
 * decodes of public !AIVDM sentences (types 1, 3, 4, 5, 18, 19, 21, 24 A/B,
 * 27); NMEA checksums; armour round trip and fragment split.
 * Transmitter (written independently of the decoder): message bits -> octets
 * (bit-reversed, LSB first on air) + FCS (bit-serial CRC) -> ramp (8 bits),
 * training 0101... (24), flag, bit-stuffed data + FCS, flag, 4 buffer bits ->
 * NRZI -> GMSK BT 0.4, h 0.5, 9600 Bd (+-ppm), generated at 160 kHz. Channel A
 * at -25 kHz, B at +25 kHz from the LO (dial 162.000 MHz), each packet with
 * its own frequency offset and timing; complex white noise; peaks ~ -20 dBFS;
 * int16 SAI L/R slots (L = Q, R = I) in 2048-frame blocks -> two sonde_iq taps
 * (shift -25 / +25 kHz, 32 kHz out) -> two ais_rx.
 * Checks: the public sentences over the air give the same NMEA; frequency
 * offset sweep; Eb/N0 sweep (decode rate, false decodes, crosstalk); noise
 * only for many minutes (no CRC-passing frames reported); host timing.
 * usage: test_ais [quick]   |   test_ais dump file.iq (32 kHz int16 IQ, ch. A, 30 s)
 */
#include "sonde_iq.h"
#include "ais_rx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS      160000.0
#define BLOCK   2048
#define CH_HZ   25000.0
#define AMP     3277.0           /* -20 dBFS peak per channel */

static int g_fail;
#define CHECK(c, ...) do { if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static uint64_t g_rng = 0x9E3779B97F4A7C15ull;
static uint32_t rnd32(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (uint32_t)(g_rng >> 16); }
static double urand(void) { return ((rnd32() >> 8) + 0.5) * (1.0 / 16777216.0); }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand()); }

/* ------------------------------------------------------------------ message layer */

static void test_crc(void)
{
    uint16_t c = ais_crc16((const uint8_t *)"123456789", 9);
    CHECK(c == 0x906E, "CRC-16/X.25 check value %04X", c);
}

/* parse one or more fragments (same message) */
static int parse_nmea(const char *const *s, int n, ais_msg_t *m)
{
    char payload[256]; int len = 0, fill = 0; char ch = 0;
    for (int i = 0; i < n; ++i) {
        const char *p = s[i];
        const char *star = strchr(p, '*');
        CHECK(star != NULL, "no checksum in %s", p);
        if (!star) return -1;
        unsigned ck = (unsigned)strtoul(star + 1, NULL, 16);
        CHECK(ck == ais_nmea_checksum(p), "checksum %02X vs %02X in %s", ais_nmea_checksum(p), ck, p);
        /* fields: tag, count, index, seq, channel, payload, fill */
        const char *f[7]; int k = 0;
        f[k++] = p;
        for (const char *q = p; *q && q < star && k < 7; ++q) if (*q == ',') f[k++] = q + 1;
        if (k < 7) return -1;
        ch = *f[4] != ',' ? *f[4] : 0;
        const char *e = strchr(f[5], ',');
        memcpy(payload + len, f[5], (size_t)(e - f[5])); len += (int)(e - f[5]);
        fill = *f[6] - '0';
    }
    uint8_t bits[AIS_MAX_BYTES + 8];
    int nb = ais_nmea_dearmour(payload, len, fill, bits, (int)sizeof bits);
    CHECK(nb > 0, "dearmour failed %s", s[0]);
    if (nb <= 0) return -1;
    return ais_parse(bits, nb, ch, 0, m);
}

static int parse1(const char *s, ais_msg_t *m) { return parse_nmea(&s, 1, m); }

static void test_parser(void)
{
    ais_msg_t m;
    /* --- type 1 (pyais test_msg_type_1_a) */
    CHECK(parse1("!AIVDM,1,1,,B,15M67FC000G?ufbE`FepT@3n00Sa,0*5C", &m) == 1, "t1a");
    CHECK(m.type == 1 && m.mmsi == 366053209 && m.nav_status == 3 && m.have_rot && m.rot_raw == 0, "t1a id");
    CHECK(m.sog_kn == 0.0f && m.pos_accuracy == 0 && m.have_pos, "t1a sog");
    CHECK(NEAR(m.lon, -122.341618, 1e-6) && NEAR(m.lat, 37.802118, 1e-6), "t1a pos %.6f %.6f", m.lat, m.lon);
    CHECK(NEAR(m.cog, 219.3, 0.01) && m.heading == 1 && m.second == 59 && m.channel == 'B', "t1a cog");
    /* type 1, ROT/course/heading n/a (test_to_json) */
    CHECK(parse1("!AIVDM,1,1,,A,15NPOOPP00o?b=bE`UNv4?w428D;,0*24", &m) == 1, "t1b");
    CHECK(m.mmsi == 367533950 && m.nav_status == 0 && !m.have_rot && m.rot_raw == -128, "t1b id");
    CHECK(m.sog_kn == 0.0f && m.pos_accuracy == 1 && NEAR(m.lon, -122.408232, 1e-6) && NEAR(m.lat, 37.808418, 1e-6), "t1b pos");
    CHECK(m.cog < 0.0f && m.heading == -1 && m.second == 34, "t1b n/a");
    CHECK(parse1("!AIVDM,1,1,,B,181:Kjh01ewHFRPDK1s3IRcn06sd,0*08", &m) == 1, "t1c");
    CHECK(m.mmsi == 538090443 && NEAR(m.sog_kn, 10.9, 0.01) && NEAR(m.cog, 87.0, 0.01) && m.rot_raw == 0, "t1c");
    /* --- type 3 */
    CHECK(parse1("!AIVDM,1,1,,A,35NSH95001G?wopE`beasVk@0E5:,0*6F", &m) == 1, "t3");
    CHECK(m.type == 3 && m.mmsi == 367581220 && m.nav_status == 5 && m.rot_raw == 0 && NEAR(m.sog_kn, 0.1, 0.01), "t3 id");
    CHECK(NEAR(m.lat, 37.8107, 5e-5) && NEAR(m.lon, -122.3343, 5e-5) && NEAR(m.cog, 254.2, 0.01), "t3 pos");
    CHECK(m.heading == 217 && m.second == 40 && m.pos_accuracy == 0, "t3 hdg");
    CHECK(parse1("!ANVDM,1,1,,A,35O5WS1000r9FSHF@jBoLCACp000,0*42", &m) == 1, "t3b");
    CHECK(m.mmsi == 368142220 && m.nav_status == 1 && m.sog_kn == 0.0f && m.pos_accuracy == 1, "t3b id");
    CHECK(NEAR(m.lon, -81.84302, 1e-6) && NEAR(m.lat, 38.906152, 1e-6) && NEAR(m.cog, 190.5, 0.01) && m.heading == 104 && m.second == 41, "t3b pos");
    /* --- type 4 */
    CHECK(parse1("!AIVDM,1,1,,A,403OviQuMGCqWrRO9>E6fE700@GO,0*4D", &m) == 1, "t4a");
    CHECK(NEAR(m.lon, -76.352362, 1e-6) && NEAR(m.lat, 36.883767, 1e-6) && m.pos_accuracy == 1, "t4a pos");
    CHECK(m.year == 2007 && m.month == 5 && m.day == 14 && m.minute == 57 && m.second == 39, "t4a time");
    CHECK(parse1("!AIVDM,1,1,,B,403OtVAv>lba;o?Ia`E`4G?02H6k,0*44", &m) == 1, "t4b");
    CHECK(m.mmsi == 3669145 && m.year == 2019 && m.month == 11 && m.day == 9 && m.hour == 10 && m.minute == 41 && m.second == 11, "t4b time");
    CHECK(m.epfd == 15 && NEAR(m.lon, -122.4648, 5e-5) && NEAR(m.lat, 37.7943, 5e-5), "t4b pos");
    /* --- type 5, two fragments */
    {
        const char *s[2] = { "!AIVDM,2,1,1,A,55?MbV02;H;s<HtKR20EHE:0@T4@Dn2222222216L961O5Gf0NSQEp6ClRp8,0*1C",
                             "!AIVDM,2,2,1,A,88888888880,2*25" };
        CHECK(parse_nmea(s, 2, &m) == 1 && m.type == 5 && m.nbits == 424, "t5a");
        CHECK(!strcmp(m.callsign, "3FOF8") && !strcmp(m.name, "EVER DIADEM") && m.ship_type == 70, "t5a text '%s' '%s'", m.callsign, m.name);
        CHECK(m.to_bow == 225 && m.to_stern == 70 && m.to_port == 1 && m.to_starboard == 31, "t5a dims");
        CHECK(NEAR(m.draught_m, 12.2, 0.01) && !strcmp(m.destination, "NEW YORK") && m.epfd == 1, "t5a dest '%s'", m.destination);
        /* our armouring reproduces the payloads; fragment 1 carries 60 chars */
        CHECK(m.n_nmea == 2 && strstr(m.nmea[1], ",A,88888888880,2*") != NULL, "t5a nmea %s", m.nmea[1]);
        CHECK(!strncmp(m.nmea[0] + 12, s[0] + 12, strlen(s[0]) - 15) && strlen(m.nmea[0]) + 2 <= 82, "t5a frag %s", m.nmea[0]);
    }
    /* pyais test_msg_with_more_that_82_chars_payload: its source says *35, but the
     * XOR of the sentence is 0x36 (pyais does not check by default) */
    CHECK(parse1("!AIVDM,1,1,,B,53ktrJ82>ia4=50<0020<5=@Dhv0t8T@u<0000001PV854Si0;mR@CPH13p0hDm1C3h0000,2*36", &m) == 1, "t5b");
    CHECK(m.mmsi == 255801960 && m.imo == 9356945 && !strcmp(m.callsign, "CQPC") && !strcmp(m.name, "CASTELO OBIDOS"), "t5b id");
    CHECK(m.ship_type == 0 && m.to_bow == 12 && m.to_stern == 38 && m.to_port == 8 && m.to_starboard == 5 && m.epfd == 1, "t5b dims");
    CHECK(m.eta_month == 2 && m.eta_day == 7 && m.eta_hour == 17 && m.eta_minute == 0 && NEAR(m.draught_m, 4.7, 0.01), "t5b eta");
    CHECK(!strcmp(m.destination, "VIANA DO CASTELO"), "t5b dest '%s'", m.destination);
    /* --- type 18 */
    CHECK(parse1("!AIVDM,1,1,,A,B5NJ;PP005l4ot5Isbl03wsUkP06,0*76", &m) == 1, "t18");
    CHECK(m.type == 18 && m.mmsi == 367430530 && m.sog_kn == 0.0f && m.pos_accuracy == 0, "t18 id");
    CHECK(NEAR(m.lat, 37.79, 0.005) && NEAR(m.lon, -122.27, 0.005) && m.cog == 0.0f && m.heading == -1 && m.second == 55, "t18 pos");
    CHECK(parse1("!AIVDO,1,1,,A,B5NJ;PP2aUl4ot5Isbl6GwsUkP06,0*35", &m) == 1 && NEAR(m.sog_kn, 67.8, 0.01) && NEAR(m.cog, 10.1, 0.01), "t18 speed");
    CHECK(parse1("!AIVDO,1,1,,,B>qc:003wk?8mP=18D3Q3wgTiT;T,0*13", &m) == 1, "t18 empty");
    CHECK(m.mmsi == 1000000000 && m.sog_kn < 0.0f && !m.have_pos && m.cog < 0.0f && m.heading == -1 && m.second == 31 && m.channel == 0, "t18 n/a");
    /* --- type 19 */
    CHECK(parse1("!AIVDM,1,1,,B,C5N3SRgPEnJGEBT>NhWAwwo862PaLELTBJ:V00000000S0D:R220,0*0B", &m) == 1, "t19");
    CHECK(m.type == 19 && m.mmsi == 367059850 && NEAR(m.sog_kn, 8.7, 0.01) && m.pos_accuracy == 0 && NEAR(m.lat, 29.543695, 1e-6), "t19 pos");
    CHECK(NEAR(m.cog, 335.9, 0.01) && m.heading == -1 && m.second == 46 && !strcmp(m.name, "CAPT.J.RIMES") && m.ship_type == 70, "t19 '%s'", m.name);
    CHECK(m.to_bow == 5 && m.to_stern == 21 && m.to_port == 4 && m.to_starboard == 4 && m.epfd == 1, "t19 dims");
    /* --- type 21 */
    {
        const char *s[2] = { "!AIVDM,2,1,7,B,E4eHJhPR37q0000000000000000KUOSc=rq4h00000a,0*4A", "!AIVDM,2,2,7,B,@20,4*54" };
        CHECK(parse_nmea(s, 2, &m) == 1 && m.type == 21 && m.nbits == 272, "t21a");
        CHECK(m.mmsi == 316021442 && m.aid_type == 1 && !strcmp(m.name, "DFO2") && m.pos_accuracy == 1, "t21a id '%s'", m.name);
        CHECK(NEAR(m.lat, 48.65457, 1e-6) && NEAR(m.lon, -123.429155, 1e-6) && m.to_bow == 0 && m.off_position && m.epfd == 1, "t21a pos");
        CHECK(m.virtual_aid == 0 && m.n_nmea == 1, "t21a nmea");
    }
    CHECK(parse1("!AIVDM,1,1,,B,E>lt;KLab21@1bb@I@@@@@@@@@@D8k2tnmvs000003v0@,2*52", &m) == 1, "t21b");
    CHECK(m.mmsi == 995036013 && m.aid_type == 25 && !strcmp(m.name, "STDB CUT 2") && m.pos_accuracy == 1, "t21b id %u '%s'", m.aid_type, m.name);
    CHECK(NEAR(m.lon, 115.691833, 1e-6) && NEAR(m.lat, -32.004333, 1e-6) && m.epfd == 7 && m.second == 60 && !m.off_position, "t21b pos");
    CHECK(parse1("!AIVDM,1,1,,B,E>jHDL1W73nWaanah7S39T7a2h;wror=@5nL`A2AISd002CQ1PDS@0,4*39", &m) == 1, "t21c");
    CHECK(!strcmp(m.name, "NNG-OSS-S OFFSHORE WINDFARM"), "t21c ext '%s'", m.name);
    /* --- type 24 */
    CHECK(parse1("!AIVDM,1,1,,A,H52KMeDU653hhhi0000000000000,0*1A", &m) == 1, "t24b");
    CHECK(m.part == 1 && m.mmsi == 338091445 && m.ship_type == 37 && !strcmp(m.vendor, "FEC") && m.callsign[0] == 0 && m.to_bow == 0, "t24b");
    CHECK(parse1("!AIVDO,1,1,,A,H8=;nnT000000000000000Wg8Jb0,0*26", &m) == 1, "t24b2");
    CHECK(m.mmsi == 550696666 && m.to_bow == 317 && m.to_stern == 456 && m.to_port == 26 && m.to_starboard == 42 && !m.mothership_mmsi, "t24b2 dims");
    CHECK(parse1("!AIVDO,1,1,,A,H>W@vFTe6??406t2??21J0Wg8Jb0,0*6F", &m) == 1, "t24aux");
    CHECK(m.mmsi == 980696666 && m.ship_type == 45 && !strcmp(m.vendor, "FOO") && !strcmp(m.callsign, "BOOBAZ") && m.mothership_mmsi == 666666666 && m.to_bow == 0, "t24aux");
    CHECK(parse1("!ANVDM,1,1,,B,H5NuKGTUCBD8SaUG4:omol0hC33t,0*54", &m) == 1, "t24b3");
    CHECK(m.mmsi == 368008030 && m.ship_type == 37 && !strcmp(m.vendor, "SRT") && !strcmp(m.callsign, "WDJ7574"), "t24b3 '%s'", m.callsign);
    CHECK(m.to_bow == 6 && m.to_stern == 19 && m.to_port == 3 && m.to_starboard == 3, "t24b3 dims");
    CHECK(parse1("!AIVDO,1,1,,A,H1mg=5@EP4m0hF1<PU000000000,2*77", &m) == 1 && m.part == 0 && m.mmsi == 123456789 && m.nbits == 160, "t24a");
    /* --- type 27 */
    CHECK(parse1("!AIVDM,1,1,,B,KC5E2b@U19PFdLbMuc5=ROv62<7m,0*16", &m) == 1, "t27");
    CHECK(m.mmsi == 206914217 && m.pos_accuracy == 0 && m.nav_status == 2 && NEAR(m.lon, 137.023333, 1e-6) && NEAR(m.lat, 4.84, 1e-6), "t27 pos");
    CHECK(m.sog_kn == 57.0f && m.cog == 167.0f, "t27 sog");
    CHECK(parse1("!AIVDO,1,1,,A,K01;FQh?PbtE3P00,0*75", &m) == 1 && m.mmsi == 1234567 &&
          NEAR(m.lon, -13.368333, 1e-6) && NEAR(m.lat, -50.121667, 1e-6), "t27 signed");
    /* --- other types: type + MMSI only */
    CHECK(parse1("!AIVDM,1,1,,A,23aFfl0P00PCR?0MEB@h0?w020S7,0*68", &m) == 1 && m.type == 2, "t2");

    /* --- NMEA rebuild: single-fragment !AIVDM sentences come back verbatim */
    static const char *const same[] = {
        "!AIVDM,1,1,,B,15M67FC000G?ufbE`FepT@3n00Sa,0*5C", "!AIVDM,1,1,,A,15NPOOPP00o?b=bE`UNv4?w428D;,0*24",
        "!AIVDM,1,1,,A,35NSH95001G?wopE`beasVk@0E5:,0*6F", "!AIVDM,1,1,,B,403OtVAv>lba;o?Ia`E`4G?02H6k,0*44",
        "!AIVDM,1,1,,A,B5NJ;PP005l4ot5Isbl03wsUkP06,0*76", "!AIVDM,1,1,,B,C5N3SRgPEnJGEBT>NhWAwwo862PaLELTBJ:V00000000S0D:R220,0*0B",
        "!AIVDM,1,1,,B,E>lt;KLab21@1bb@I@@@@@@@@@@D8k2tnmvs000003v0@,2*52", "!AIVDM,1,1,,A,H52KMeDU653hhhi0000000000000,0*1A",
        "!AIVDM,1,1,,B,KC5E2b@U19PFdLbMuc5=ROv62<7m,0*16",
    };
    for (size_t i = 0; i < sizeof same / sizeof same[0]; ++i) {
        parse1(same[i], &m);
        CHECK(m.n_nmea == 1 && !strcmp(m.nmea[0], same[i]), "rebuild %s -> %s", same[i], m.nmea[0]);
    }
    /* 1008 bits -> 3 fragments of <= 82 chars with CR LF */
    {
        uint8_t b[AIS_MAX_BYTES];
        for (int i = 0; i < AIS_MAX_BYTES; ++i) b[i] = (uint8_t)rnd32();
        char out[AIS_NMEA_MAX][AIS_NMEA_LEN];
        int n = ais_nmea_build(b, AIS_MAX_BITS, 'A', 7, out);
        CHECK(n == 3, "3 fragments");
        char pl[200] = { 0 };
        for (int f = 0; f < n; ++f) {
            CHECK(strlen(out[f]) + 2 <= 82 && !strncmp(out[f], "!AIVDM,3,", 9) && out[f][11] == '7', "frag %s", out[f]);
            const char *p = out[f];
            for (int c = 0; c < 5; ++c) p = strchr(p, ',') + 1;   /* payload field */
            strncat(pl, p, (size_t)(strchr(p, ',') - p));
        }
        uint8_t b2[AIS_MAX_BYTES + 8];
        CHECK(ais_nmea_dearmour(pl, (int)strlen(pl), 0, b2, (int)sizeof b2) == AIS_MAX_BITS &&
              !memcmp(b, b2, AIS_MAX_BYTES), "1008-bit round trip");
    }
    /* trailing '@' / spaces trimmed; type 24 A name */
    {
        uint8_t b[21] = { 0 };
        const char *nm = "TEST BOAT  @@@@@@@@@";
        int pos = 0;
        #define PUT(v, n) do { for (int _k = (n) - 1; _k >= 0; --_k, ++pos) if (((v) >> _k) & 1) b[pos >> 3] |= (uint8_t)(0x80 >> (pos & 7)); } while (0)
        PUT(24u, 6); PUT(0u, 2); PUT(503123456u, 30); PUT(0u, 2);
        for (int i = 0; i < 20; ++i) { unsigned c = (unsigned char)nm[i]; PUT(c >= 64 ? c - 64 : c, 6); }
        #undef PUT
        CHECK(ais_parse(b, 160, 'B', 0, &m) == 1 && m.part == 0 && m.mmsi == 503123456 && !strcmp(m.name, "TEST BOAT"), "t24a name '%s'", m.name);
    }
}

/* ------------------------------------------------------------------ transmitter */

#define MAXSYM 4000

typedef struct {
    double t0;                   /* start, samples at 160 kHz */
    double baud, foff;           /* actual symbol rate, offset Hz */
    char   ch;
    int    nsym;
    int8_t a[MAXSYM];            /* NRZ levels +-1 */
    int    nbits; uint8_t bits[AIS_MAX_BYTES];
    int    hit;                  /* decoded */
} pkt_t;

static uint16_t tx_crc(const uint8_t *oct, int n)   /* bit-serial, bits in air order */
{
    uint16_t c = 0xFFFF;
    for (int i = 0; i < 8 * n; ++i) {
        unsigned b = (oct[i >> 3] >> (i & 7)) & 1u;
        unsigned fb = (c ^ b) & 1u;
        c >>= 1;
        if (fb) c ^= 0x8408;
    }
    return (uint16_t)(c ^ 0xFFFF);
}

static void build_pkt(pkt_t *p, const uint8_t *bits, int nb)
{
    uint8_t oct[AIS_MAX_BYTES + 2];
    int no = nb / 8;
    for (int i = 0; i < no; ++i) {
        uint8_t v = bits[i], r = 0;
        for (int k = 0; k < 8; ++k) r = (uint8_t)((r << 1) | ((v >> k) & 1));
        oct[i] = r;
    }
    uint16_t fcs = tx_crc(oct, no);
    oct[no] = (uint8_t)fcs; oct[no + 1] = (uint8_t)(fcs >> 8);
    static uint8_t raw[MAXSYM];
    int n = 0;
    for (int i = 0; i < 8; ++i) raw[n++] = 0;                 /* ramp-up */
    for (int i = 0; i < 24; ++i) raw[n++] = (uint8_t)(i & 1);  /* training 0101... */
    for (int i = 0; i < 8; ++i) raw[n++] = (uint8_t)((0x7E >> i) & 1);
    int ones = 0;
    for (int i = 0; i < 8 * (no + 2); ++i) {
        uint8_t b = (oct[i >> 3] >> (i & 7)) & 1;
        raw[n++] = b;
        if (b && ++ones == 5) { raw[n++] = 0; ones = 0; }
        else if (!b) ones = 0;
    }
    for (int i = 0; i < 8; ++i) raw[n++] = (uint8_t)((0x7E >> i) & 1);
    for (int i = 0; i < 4; ++i) raw[n++] = 0;                  /* buffer */
    int lev = (rnd32() & 1) ? 1 : -1;
    for (int i = 0; i < n; ++i) { if (!raw[i]) lev = -lev; p->a[i] = (int8_t)lev; }
    p->nsym = n;
    p->nbits = nb;
    memcpy(p->bits, bits, (size_t)(nb + 7) / 8);
    p->hit = 0;
}

/* GMSK frequency pulse: rect(1 symbol) * Gaussian (BT 0.4), x in symbols */
#define PT_RES 1024
#define PT_HALF 3
static float g_pt[2 * PT_HALF * PT_RES + 2];
static void init_pulse(void)
{
    const double sig = sqrt(log(2.0)) / (2.0 * M_PI * 0.4);
    for (int i = 0; i <= 2 * PT_HALF * PT_RES + 1; ++i) {
        double x = (double)i / PT_RES - PT_HALF;
        g_pt[i] = (float)(0.5 * (erf((x + 0.5) / (sig * sqrt(2.0))) - erf((x - 0.5) / (sig * sqrt(2.0)))));
    }
}
static inline double pulse(double x)
{
    if (x <= -PT_HALF || x >= PT_HALF) return 0.0;
    double u = (x + PT_HALF) * PT_RES;
    int k = (int)u;
    return g_pt[k] + (u - k) * (g_pt[k + 1] - g_pt[k]);
}

typedef struct {
    pkt_t *pk; int npk, cur;
    double phase;
} tx_t;

/* complex sample of one channel's transmitter (at its own baseband, before the
 * +-25 kHz placement), time n (160 kHz samples) */
static void tx_sample(tx_t *t, long n, double *re, double *im)
{
    *re = *im = 0.0;
    while (t->cur < t->npk) {
        pkt_t *p = &t->pk[t->cur];
        double u = (n - p->t0) * p->baud / FS;                  /* symbols since start */
        if (u < 0.0) return;
        if (u >= p->nsym + 2) { t->cur++; continue; }
        int k0 = (int)floor(u);
        double f = 0.0;
        for (int k = k0 - PT_HALF; k <= k0 + PT_HALF; ++k) {
            int kk = k < 0 ? 0 : k >= p->nsym ? p->nsym - 1 : k;
            f += p->a[kk] * pulse(u - k - 0.5);
        }
        t->phase += 2.0 * M_PI * (2400.0 * f + p->foff) / FS;
        if (t->phase > M_PI) t->phase -= 2.0 * M_PI;
        if (t->phase < -M_PI) t->phase += 2.0 * M_PI;
        double env = 1.0;
        if (u < 8.0) env = u / 8.0;                             /* power ramps */
        else if (u > p->nsym - 2) env = fmax(0.0, (p->nsym + 2 - u) / 4.0);
        *re = AMP * env * cos(t->phase); *im = AMP * env * sin(t->phase);
        return;
    }
}

/* ------------------------------------------------------------------ receiver side */

typedef struct {
    ais_msg_t msg[4096]; int n;
} rxlog_t;

static void on_msg(const ais_msg_t *m, void *u)
{
    rxlog_t *l = u;
    if (l->n < 4096) l->msg[l->n++] = *m;
}

static sonde_iq_sample_t g_ring[2][8192];
static rxlog_t g_log[2];
static int16_t g_lr[2 * BLOCK];

typedef struct {
    sonde_iq_t iq[2];
    ais_rx_t *rx[2];
    double clk_s;                /* host seconds in ais_rx_process */
    FILE *dump;
} chain_t;

static void chain_init(chain_t *c)
{
    memset(c, 0, sizeof *c);
    for (int k = 0; k < 2; ++k) {
        sonde_iq_init(&c->iq[k], g_ring[k], 8192);
        sonde_iq_set_shift(&c->iq[k], k == 0 ? -CH_HZ : CH_HZ);
        sonde_iq_enable(&c->iq[k], 1);
        g_log[k].n = 0;
        c->rx[k] = ais_rx_create(SONDE_IQ_FS_OUT, k == 0 ? 'A' : 'B', on_msg, &g_log[k]);
    }
}

static void chain_free(chain_t *c) { for (int k = 0; k < 2; ++k) ais_rx_destroy(c->rx[k]); }

static void chain_block(chain_t *c, const int16_t *lr, int frames)
{
    sonde_iq_sample_t buf[512];
    for (int k = 0; k < 2; ++k) {
        sonde_iq_process(&c->iq[k], lr, (size_t)frames);
        size_t n;
        while ((n = sonde_iq_read(&c->iq[k], buf, 512)) > 0) {
            if (k == 0 && c->dump) fwrite(buf, sizeof buf[0], n, c->dump);
            clock_t t0 = clock();
            ais_rx_process(c->rx[k], (const int16_t *)buf, n);
            c->clk_s += (double)(clock() - t0) / CLOCKS_PER_SEC;
        }
    }
}

/* run both channel transmitters for `nsamp` samples plus noise (per-component
 * sigma in int16 units) through the chain */
static void run(chain_t *c, tx_t *tx, long nsamp, double sigma)
{
    for (long n0 = 0; n0 < nsamp; n0 += BLOCK) {
        int fr = (int)(nsamp - n0 < BLOCK ? nsamp - n0 : BLOCK);
        for (int i = 0; i < fr; ++i) {
            long n = n0 + i;
            double I = sigma * gauss(), Q = sigma * gauss();
            for (int k = 0; k < 2; ++k) {
                if (!tx) break;
                double r, im;
                tx_sample(&tx[k], n, &r, &im);
                if (r == 0.0 && im == 0.0) continue;
                double w = 2.0 * M_PI * (k == 0 ? -CH_HZ : CH_HZ) * n / FS;
                double cw = cos(w), sw = sin(w);
                I += r * cw - im * sw; Q += r * sw + im * cw;
            }
            long qi = lround(Q), ii = lround(I);
            qi = qi > 32767 ? 32767 : qi < -32768 ? -32768 : qi;
            ii = ii > 32767 ? 32767 : ii < -32768 ? -32768 : ii;
            g_lr[2 * i] = (int16_t)qi;       /* L slot = Q */
            g_lr[2 * i + 1] = (int16_t)ii;   /* R slot = I */
        }
        chain_block(c, g_lr, fr);
    }
}

/* match decodes to transmitted packets: returns false decodes (incl. crosstalk) */
static int match(tx_t *tx, int *hits, int *total)
{
    int fals = 0;
    *hits = *total = 0;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < g_log[k].n; ++j) {
            const ais_msg_t *m = &g_log[k].msg[j];
            int found = 0;
            for (int i = 0; i < tx[k].npk && !found; ++i) {
                pkt_t *p = &tx[k].pk[i];
                if (!p->hit && p->nbits == m->nbits && !memcmp(p->bits, m->bits, (size_t)(p->nbits + 7) / 8)) {
                    p->hit = 1; found = 1;
                }
            }
            if (!found) fals++;
        }
        for (int i = 0; i < tx[k].npk; ++i) { *hits += tx[k].pk[i].hit; (*total)++; }
    }
    return fals;
}

static void rand_type1(uint8_t *b)
{
    memset(b, 0, 21);
    for (int i = 0; i < 21; ++i) b[i] = (uint8_t)rnd32();
    b[0] = (uint8_t)((1u << 2) | (b[0] & 3));                  /* type 1 */
}

/* schedule npk packets per channel from `start` with gaps; returns end time */
static long schedule(tx_t *tx, pkt_t *store, int npk, double foff_max, double fixed_off, int use_fixed)
{
    long end = 0;
    for (int k = 0; k < 2; ++k) {
        tx[k].pk = store + k * npk; tx[k].npk = npk; tx[k].cur = 0; tx[k].phase = 0.0;
        double t = 2000.0 + 3000.0 * urand();
        for (int i = 0; i < npk; ++i) {
            pkt_t *p = &tx[k].pk[i];
            uint8_t b[21];
            rand_type1(b);
            build_pkt(p, b, 168);
            p->ch = k ? 'B' : 'A';
            p->t0 = t;
            p->baud = 9600.0 * (1.0 + 50e-6 * (2.0 * urand() - 1.0));
            p->foff = use_fixed ? fixed_off : foff_max * (2.0 * urand() - 1.0);
            t += (p->nsym + 4) * FS / 9600.0 + 300.0 + 1500.0 * urand();
        }
        if ((long)t > end) end = (long)t;
    }
    return end + 4000;
}

static double sigma_for(double ebn0_db)
{
    /* Ps = AMP^2 per channel; N0 = sigma_c^2 / FS; Eb = Ps / 9600 */
    double sc2 = AMP * AMP * FS / (9600.0 * pow(10.0, ebn0_db / 10.0));
    return sqrt(sc2 / 2.0);
}

/* ------------------------------------------------------------------ tests */

static void test_known_over_air(void)
{
    static const char *const s[] = {
        "!AIVDM,1,1,,B,15M67FC000G?ufbE`FepT@3n00Sa,0*5C", "!AIVDM,1,1,,A,15NPOOPP00o?b=bE`UNv4?w428D;,0*24",
        "!AIVDM,1,1,,B,181:Kjh01ewHFRPDK1s3IRcn06sd,0*08", "!AIVDM,1,1,,A,35NSH95001G?wopE`beasVk@0E5:,0*6F",
        "!AIVDM,1,1,,A,403OviQuMGCqWrRO9>E6fE700@GO,0*4D", "!AIVDM,1,1,,B,403OtVAv>lba;o?Ia`E`4G?02H6k,0*44",
        "!AIVDM,1,1,,B,53ktrJ82>ia4=50<0020<5=@Dhv0t8T@u<0000001PV854Si0;mR@CPH13p0hDm1C3h0000,2*36",
        "!AIVDM,1,1,,A,B5NJ;PP005l4ot5Isbl03wsUkP06,0*76", "!AIVDM,1,1,,B,C5N3SRgPEnJGEBT>NhWAwwo862PaLELTBJ:V00000000S0D:R220,0*0B",
        "!AIVDM,1,1,,A,H52KMeDU653hhhi0000000000000,0*1A", "!AIVDM,1,1,,B,KC5E2b@U19PFdLbMuc5=ROv62<7m,0*16",
        "!AIVDM,1,1,,A,23aFfl0P00PCR?0MEB@h0?w020S7,0*68", "!AIVDM,1,1,,B,H5NuKGTUCBD8SaUG4:omol0hC33t,0*53",
    };
    const int ns = (int)(sizeof s / sizeof s[0]);
    static pkt_t pk[2][16];
    tx_t tx[2] = { { pk[0], 0, 0, 0 }, { pk[1], 0, 0, 0 } };
    double t[2] = { 3000.0, 3500.0 };
    for (int i = 0; i < ns; ++i) {
        ais_msg_t m;
        parse1(s[i], &m);
        int k = m.channel == 'B';
        pkt_t *p = &pk[k][tx[k].npk++];
        build_pkt(p, m.bits, m.nbits);
        p->ch = m.channel; p->t0 = t[k];
        p->baud = 9600.0 * (1.0 + 40e-6 * (2.0 * urand() - 1.0));
        p->foff = 1000.0 * (2.0 * urand() - 1.0);
        t[k] += (p->nsym + 4) * FS / 9600.0 + 1000.0;
    }
    chain_t c;
    chain_init(&c);
    run(&c, tx, (long)fmax(t[0], t[1]) + 5000, sigma_for(30.0));
    int hits, total, fals = match(tx, &hits, &total);
    CHECK(hits == ns && fals == 0, "known sentences over the air: %d/%d, %d false", hits, ns, fals);
    int same = 0;
    for (int k = 0; k < 2; ++k)
        for (int j = 0; j < g_log[k].n; ++j)
            for (int i = 0; i < ns; ++i)
                if (g_log[k].msg[j].n_nmea == 1 && !strcmp(g_log[k].msg[j].nmea[0], s[i])) same++;
    /* the type 5 (424 bits) is re-split into two fragments by us */
    CHECK(same == ns - 1, "NMEA identical after the air: %d of %d single-fragment", same, ns - 1);
    for (int j = 0; j < g_log[1].n; ++j)
        if (g_log[1].msg[j].type == 5) {
            const ais_msg_t *m = &g_log[1].msg[j];
            CHECK(m->n_nmea == 2 && !strcmp(m->name, "CASTELO OBIDOS") && !strncmp(m->nmea[0], "!AIVDM,2,1,0,B,53ktrJ", 21), "type 5 over the air: %s", m->nmea[0]);
            printf("  type 5 over the air: %s\n                       %s\n", m->nmea[0], m->nmea[1]);
        }
    if (g_log[0].n) {
        const ais_msg_t *m = &g_log[0].msg[0];
        printf("  ch A first: %s  (%.1f dBFS, SNR %.1f dB, offset %+.0f Hz, lane %u)\n",
               m->nmea[0], m->level_dbfs, m->snr_db, m->freq_offset_hz, m->lane);
    }
    ais_stats_t st[2];
    ais_rx_get_stats(c.rx[0], &st[0]); ais_rx_get_stats(c.rx[1], &st[1]);
    printf("  known sentences over the air (Eb/N0 30 dB, +-1 kHz): %d/%d, NMEA identical %d, dup suppressed %u+%u\n",
           hits, ns, same, st[0].duplicates, st[1].duplicates);
    chain_free(&c);
}

static pkt_t g_store[2 * 400];

static double rate_at(double ebn0, int npk, double foff_max, double fixed, int use_fixed, int *fals_out, chain_t *keep)
{
    tx_t tx[2];
    long end = schedule(tx, g_store, npk, foff_max, fixed, use_fixed);
    chain_t c;
    chain_init(&c);
    run(&c, tx, end, sigma_for(ebn0));
    int hits, total;
    *fals_out = match(tx, &hits, &total);
    if (keep) *keep = c; else chain_free(&c);
    return (double)hits / total;
}

static void test_offsets(int quick)
{
    printf("  frequency offset (Eb/N0 20 dB, %d packets per channel per point): decode rate (mean reported offset)\n   ", quick ? 10 : 40);
    for (int off = -1500; off <= 1500; off += 250) {
        int f;
        double r = rate_at(20.0, quick ? 10 : 40, 0, off, 1, &f, NULL);
        double fo = 0.0; int nm = 0;
        for (int k = 0; k < 2; ++k)
            for (int j = 0; j < g_log[k].n; ++j) { fo += g_log[k].msg[j].freq_offset_hz; nm++; }
        fo = nm ? fo / nm : 0.0;
        printf(" %+d:%.0f%% (%+.0f)", off, 100.0 * r, fo);
        CHECK(nm && fabs(fo - off) < 60.0, "offset %d Hz reported as %.0f Hz", off, fo);
        if (abs(off) <= 1000) CHECK(r == 1.0, "offset %d Hz: %.1f %%", off, 100.0 * r);
        CHECK(f == 0, "offset %d: %d false", off, f);
    }
    printf("\n");
}

static void test_snr(int quick)
{
    const int npk = quick ? 30 : 300;
    printf("  Eb/N0 sweep (2 x %d type-1 packets per point, random +-1 kHz, +-50 ppm, both channels at once):\n", npk);
    double r50 = 0.0, r90 = 0.0;
    for (double e = 6.0; e <= 20.0; e += 1.0) {
        int f;
        chain_t c;
        double r = rate_at(e, npk, 1000.0, 0, 0, &f, &c);
        ais_stats_t a, b;
        ais_rx_get_stats(c.rx[0], &a); ais_rx_get_stats(c.rx[1], &b);
        double snr = 0.0, foe = 0.0; int ns = 0, fixd = 0;
        for (int k = 0; k < 2; ++k)
            for (int j = 0; j < g_log[k].n; ++j) { snr += g_log[k].msg[j].snr_db; fixd += g_log[k].msg[j].corrected != 0; ns++; }
        (void)foe;
        printf("   %4.1f dB: %6.2f %%  (%3d corrected)  false %d  crc-fail %4u  dup %4u  rejected %u  reported SNR %5.1f dB\n",
               e, 100.0 * r, fixd, f, a.crc_fail + b.crc_fail, a.duplicates + b.duplicates, a.rejected + b.rejected, ns ? snr / ns : 0.0);
        chain_free(&c);
        CHECK(f == 0, "Eb/N0 %.0f: %d false decodes", e, f);
        if (r >= 0.5 && r50 == 0.0) r50 = e;
        if (r >= 0.9 && r90 == 0.0) r90 = e;
        if (e >= 13.0) CHECK(r >= (e >= 15.0 ? 0.98 : 0.90), "Eb/N0 %.0f dB: %.2f %%", e, 100.0 * r);
        if (e >= 17.0) CHECK(r == 1.0, "Eb/N0 %.0f dB: %.2f %% (want 100 %%)", e, 100.0 * r);
    }
    printf("  50 %% at %.0f dB, 90 %% at %.0f dB Eb/N0\n", r50, r90);
}

/* a start flag followed by a long alternating signal (every symbol a change,
 * so every bit 0): the frame never sees an end flag or a run of ones and must
 * stop at the raw buffer's end, then a normal packet must still decode */
static void test_zero_run(void)
{
    static pkt_t pk[2][2];
    tx_t tx[2] = { { pk[0], 0, 0, 0 }, { pk[1], 0, 0, 0 } };
    pkt_t *z = &pk[0][tx[0].npk++];
    int n = 0, lev = 1;
    static uint8_t raw[MAXSYM];
    for (int i = 0; i < 8; ++i) raw[n++] = 0;
    for (int i = 0; i < 24; ++i) raw[n++] = (uint8_t)(i & 1);
    for (int i = 0; i < 8; ++i) raw[n++] = (uint8_t)((0x7E >> i) & 1);
    while (n < MAXSYM - 4) raw[n++] = 0;
    for (int i = 0; i < n; ++i) { if (!raw[i]) lev = -lev; z->a[i] = (int8_t)lev; }
    z->nsym = n; z->nbits = 0; z->hit = 1;      /* not a message: not counted */
    z->t0 = 3000.0; z->baud = 9600.0; z->foff = 0.0; z->ch = 'A';
    ais_msg_t m;
    parse1("!AIVDM,1,1,,A,15NPOOPP00o?b=bE`UNv4?w428D;,0*24", &m);
    pkt_t *p = &pk[0][tx[0].npk++];
    build_pkt(p, m.bits, m.nbits);
    p->ch = 'A'; p->t0 = z->t0 + (n + 4) * FS / 9600.0 + 1000.0;
    p->baud = 9600.0; p->foff = 0.0;
    chain_t c;
    chain_init(&c);
    run(&c, tx, (long)(p->t0 + (p->nsym + 4) * FS / 9600.0) + 5000, sigma_for(30.0));
    int hits, total, fals = match(tx, &hits, &total);
    CHECK(pk[0][1].hit && fals == 0, "long zero-bit run after a start flag: next packet %s, %d false",
          pk[0][1].hit ? "decoded" : "lost", fals);
    printf("  %d-symbol zero-bit run after a start flag: stopped at the buffer end, next packet %s\n",
           n - 40, pk[0][1].hit ? "decoded" : "lost");
    chain_free(&c);
}

static void test_noise(double minutes)
{
    chain_t c;
    chain_init(&c);
    long total = (long)(minutes * 60.0 * FS);
    /* half at a quiet floor (-50 dBFS rms per component), half loud (-20 dBFS) */
    run(&c, NULL, total / 2, 32768.0 * pow(10.0, -50.0 / 20.0));
    run(&c, NULL, total - total / 2, 32768.0 * pow(10.0, -20.0 / 20.0));
    ais_stats_t a, b;
    ais_rx_get_stats(c.rx[0], &a); ais_rx_get_stats(c.rx[1], &b);
    int n = g_log[0].n + g_log[1].n;
    printf("  noise only, %.1f min x 2 channels: %d reported, flags %u, crc-fail %u, crc-ok but implausible %u\n",
           minutes, n, a.flags + b.flags, a.crc_fail + b.crc_fail, a.rejected + b.rejected);
    CHECK(n == 0, "noise: %d false decodes", n);
    printf("  host: ais_rx_process %.2f us per 32 kHz sample per channel (%.2f %% of one host core per channel)\n",
           1e6 * c.clk_s / (2.0 * a.samples), 100.0 * c.clk_s / (2.0 * a.samples / 32000.0));
    chain_free(&c);
}

/* 30 s of channel A at 32 kHz (int16 IQ) with traffic at Eb/N0 15 dB, for host/ais_m7 */
static int dump(const char *path)
{
    tx_t tx[2];
    static pkt_t st[2 * 1000];
    int npk = 1000;
    long end = schedule(tx, st, npk, 1000.0, 0, 0);
    long n = (long)(30.0 * FS);
    if (end < n) n = end;
    chain_t c;
    chain_init(&c);
    c.dump = fopen(path, "wb");
    if (!c.dump) { perror(path); return 1; }
    run(&c, tx, n, sigma_for(15.0));
    fclose(c.dump);
    printf("dumped %.1f s, %d messages on A\n", n / FS, g_log[0].n);
    chain_free(&c);
    return 0;
}

int main(int argc, char **argv)
{
    int quick = argc > 1 && !strcmp(argv[1], "quick");
    init_pulse();
    if (argc > 2 && !strcmp(argv[1], "dump")) return dump(argv[2]);
    printf("test_ais: state %zu bytes per channel, message struct %zu bytes\n", ais_rx_state_size(), sizeof(ais_msg_t));
    test_crc();
    test_parser();
    test_known_over_air();
    test_zero_run();
    test_offsets(quick);
    test_snr(quick);
    test_noise(quick ? 0.5 : 10.0);
    printf("test_ais: %s (%d failures)\n", g_fail ? "FAIL" : "OK", g_fail);
    return g_fail != 0;
}

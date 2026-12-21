/* test_rds.c — the RDS group layer: alternative frequencies (0A), extended country
 * code (1A), clock time (4A) and what resets them. Groups are built with
 * rds_encode_block() and fed to the bit layer, as test_rx_modes.c does for PS/RT. */
#include "rds.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

#define PI_A 0x3A5C
#define PI_B 0x6201

/* push one group (blocks A..D; C may use the C' offset) */
static void group(rds_t *s, uint16_t pi, uint16_t b, uint16_t c, uint16_t d, int c_prime)
{
    const uint16_t data[4] = { pi, b, c, d };
    const int off[4] = { 0, 1, c_prime ? 3 : 2, 4 };
    for (int k = 0; k < 4; ++k) {
        uint32_t w = rds_encode_block(data[k], off[k]);
        for (int i = 25; i >= 0; --i) rds_push_bit(s, (int)((w >> i) & 1u));
    }
}

/* block B of a group: type, version, TP, PTY, 5 free bits */
static uint16_t blk_b(unsigned type, unsigned ver_b, unsigned low5)
{
    return (uint16_t)((type << 12) | (ver_b << 11) | (1u << 10) | (10u << 5) | (low5 & 0x1Fu));
}

static void sync_up(rds_t *s, uint16_t pi)
{
    for (int i = 0; i < 12; ++i) group(s, pi, blk_b(0, 0, (unsigned)(i & 3)), 0xCDCD, 0x2020, 0);   /* 0A, filler AFs */
}

static unsigned mhz10(unsigned code) { return rds_af_tenths_mhz(code); }

int main(void)
{
    static rds_t s;
    rds_init(&s);
    sync_up(&s, PI_A);
    CHECK(rds_synced(&s) && rds_pi(&s) == PI_A, "sync and PI");
    CHECK(s.naf == 0, "filler codes are no AFs (%u)", s.naf);

    /* AF list, method A: count code, then pairs. 104.9 = code 174, 88.1 = 6, 101.7 = 142 */
    group(&s, PI_A, blk_b(0, 0, 0), (uint16_t)((224u + 3u) << 8 | 174u), 0x2020, 0);
    group(&s, PI_A, blk_b(0, 0, 1), (uint16_t)(6u << 8 | 142u), 0x2020, 0);
    CHECK(s.naf == 3, "3 AFs (%u)", s.naf);
    CHECK(s.naf == 3 && mhz10(s.af[0]) == 1049 && mhz10(s.af[1]) == 881 && mhz10(s.af[2]) == 1017,
          "AF frequencies 104.9 88.1 101.7 (%u %u %u)", mhz10(s.af[0]), mhz10(s.af[1]), mhz10(s.af[2]));
    group(&s, PI_A, blk_b(0, 0, 2), (uint16_t)(6u << 8 | 174u), 0x2020, 0);        /* repeats */
    CHECK(s.naf == 3, "repeated AFs are not added (%u)", s.naf);
    /* the edges of the FM code range: code 1 = 87.6, 204 = 107.9 */
    group(&s, PI_A, blk_b(0, 0, 3), (uint16_t)(1u << 8 | 204u), 0x2020, 0);
    CHECK(s.naf == 5 && mhz10(s.af[3]) == 876 && mhz10(s.af[4]) == 1079, "AF range edges");
    /* 250: the next code is an LF/MF frequency, not an FM one; 0 and 205 are no frequencies */
    group(&s, PI_A, blk_b(0, 0, 0), (uint16_t)(250u << 8 | 50u), 0x2020, 0);
    group(&s, PI_A, blk_b(0, 0, 1), (uint16_t)(0u << 8 | 205u), 0x2020, 0);
    CHECK(s.naf == 5, "LF/MF follow-up code and unused codes skipped (%u)", s.naf);
    /* 0B groups carry no AFs in block C (it repeats the PI) */
    group(&s, PI_A, blk_b(0, 1, 2), PI_A, 0x2020, 1);
    CHECK(s.naf == 5, "0B group adds no AF (%u)", s.naf);

    /* the list is capped at 25 */
    for (unsigned c = 10; c < 10 + 40; c += 2)
        group(&s, PI_A, blk_b(0, 0, 0), (uint16_t)(c << 8 | (c + 1)), 0x2020, 0);
    CHECK(s.naf == RDS_AF_MAX, "AF list capped at %d (%u)", RDS_AF_MAX, s.naf);

    /* 1A, variant 0: ECC; another variant is not an ECC */
    CHECK(!s.has_ecc, "no ECC yet");
    group(&s, PI_A, blk_b(1, 0, 0), 0x2000 | 0x00E1, 0x0000, 0);                   /* variant 2 */
    CHECK(!s.has_ecc, "variant 2 is not an ECC");
    group(&s, PI_A, blk_b(1, 0, 0), 0x00E1, 0x0000, 0);
    CHECK(s.has_ecc && s.ecc == 0xE1, "ECC E1 (%u %02X)", s.has_ecc, s.ecc);

    /* 4A: MJD 45218 = 1982-09-06 (EN 50067 Annex G example), 17:30 UTC, local = UTC-5 */
    {
        const uint32_t mjd = 45218; const unsigned h = 17, m = 30, off = 10;
        uint16_t b = (uint16_t)(blk_b(4, 0, 0) | ((mjd >> 15) & 3u));
        uint16_t c = (uint16_t)(((mjd & 0x7FFFu) << 1) | (h >> 4));
        uint16_t d = (uint16_t)(((h & 15u) << 12) | (m << 6) | (1u << 5) | off);
        group(&s, PI_A, b, c, d, 0);
        CHECK(s.ct_valid && s.ct_mjd == 45218 && s.ct_h == 17 && s.ct_m == 30 && s.ct_off == -10,
              "clock time (%u mjd %ld %02u:%02u off %d)", s.ct_valid, (long)s.ct_mjd, s.ct_h, s.ct_m, s.ct_off);
        /* positive offset (UTC+1 = 2 half hours), a sane hour only */
        d = (uint16_t)(((h & 15u) << 12) | (m << 6) | 2u);
        group(&s, PI_A, b, c, d, 0);
        CHECK(s.ct_off == 2, "positive offset (%d)", s.ct_off);
        CHECK(s.ct_seq >= 2, "ct_seq counts the 4A groups (%lu)", (unsigned long)s.ct_seq);
        s.ct_valid = 0;
        d = (uint16_t)((9u << 12) | (m << 6));                                      /* hour 16 + c's bit: 25 */
        c = (uint16_t)(((mjd & 0x7FFFu) << 1) | 1u);
        group(&s, PI_A, b, c, d, 0);
        CHECK(!s.ct_valid, "hour 25 rejected");
    }

    /* a different station: everything that belonged to the old one is dropped */
    for (int i = 0; i < 4; ++i) group(&s, PI_B, blk_b(0, 0, (unsigned)i), 0xCDCD, 0x2020, 0);
    CHECK(s.pi == PI_B && s.naf == 0 && !s.has_ecc && !s.ct_valid, "PI change clears AF/ECC/CT");

    /* rds_reset clears the new fields too */
    group(&s, PI_B, blk_b(0, 0, 0), (uint16_t)(230u << 8 | 100u), 0x2020, 0);
    CHECK(s.naf == 1, "AF after the new PI");
    rds_reset(&s);
    CHECK(s.naf == 0 && !s.has_ecc && !s.ct_valid && !s.af_skip, "rds_reset clears AF/ECC/CT");

    CHECK(rds_ct_utc_ms(45218, 17, 30) == (4631LL * 86400 + 17 * 3600 + 30 * 60) * 1000, "rds_ct_utc_ms 1982-09-06 17:30");
    CHECK(rds_ct_utc_ms(40587, 0, 0) == 0, "MJD 40587 = 1970-01-01");
    /* --- one wrong bit in the C / D blocks: repaired, and the text is only used once confirmed --- */
    {
        static rds_t t; rds_init(&t);
        static const char NAME[] = "TESTFM  ", RT[] = "Hello from the test station   ";
        unsigned rng = 12345u;
        #define RND() (rng = rng * 1664525u + 1013904223u, rng >> 8)
        #define SEND(pi, b, c, d, cp, errs) do { \
            const uint16_t data[4] = { (pi), (b), (c), (d) }; const int off[4] = { 0, 1, (cp) ? 3 : 2, 4 }; \
            for (int k_ = 0; k_ < 4; ++k_) { uint32_t w_ = rds_encode_block(data[k_], off[k_]); \
                if ((errs) && k_ >= 2 && RND() % 100 < 35) w_ ^= 1u << (RND() % 26); \
                for (int i_ = 25; i_ >= 0; --i_) rds_push_bit(&t, (int)((w_ >> i_) & 1u)); } } while (0)
        for (int i = 0; i < 12; ++i) SEND(PI_A, blk_b(0, 0, (unsigned)(i & 3)), 0xCDCD, 0x2020, 0, 0);
        int wrong = 0, got = 0;
        for (int n = 0; n < 400; ++n) {
            const unsigned seg = (unsigned)(n & 3);
            SEND(PI_A, blk_b(0, 0, seg), 0xCDCD, (uint16_t)((unsigned char)NAME[2 * seg] << 8 | (unsigned char)NAME[2 * seg + 1]), 0, 1);
            if (strncmp(rds_ps(&t), "        ", 8) != 0) { got = 1; if (strncmp(rds_ps(&t), NAME, 8) != 0) wrong++; }
            const unsigned rs = (unsigned)((n >> 2) & 15);
            if ((n & 3) == 3 && rs < 8) {
                const unsigned char *r = (const unsigned char *)RT + 4 * rs;
                SEND(PI_A, blk_b(2, 0, rs), (uint16_t)(r[0] << 8 | r[1]), (uint16_t)(r[2] << 8 | r[3]), 0, 1);
            }
        }
        CHECK(rds_synced(&t), "repair: still synced with 35%% of the C/D blocks hit");
        CHECK(got && wrong == 0, "repair: PS found, never wrong (%d wrong, got %d)", wrong, got);
        CHECK(t.blocks_fixed > 20, "repair: blocks repaired (%u)", (unsigned)t.blocks_fixed);
        CHECK(!strncmp(rds_ps(&t), NAME, 8), "repair: PS '%.8s'", rds_ps(&t));
        /* a block with 3 wrong bits must never be taken as good */
        rds_init(&t);
        for (int i = 0; i < 12; ++i) SEND(PI_A, blk_b(0, 0, (unsigned)(i & 3)), 0xCDCD, 0x2020, 0, 0);
        int wrong2 = 0; char last[9] = "";
        for (int n = 0; n < 2000; ++n) {
            const unsigned seg = (unsigned)(n & 3);
            const uint16_t d = (uint16_t)((unsigned char)NAME[2 * seg] << 8 | (unsigned char)NAME[2 * seg + 1]);
            const uint16_t data[4] = { PI_A, blk_b(0, 0, seg), 0xCDCD, d }; const int off[4] = { 0, 1, 2, 4 };
            for (int k = 0; k < 4; ++k) {
                uint32_t w = rds_encode_block(data[k], off[k]);
                if (k == 3 && RND() % 100 < 30) { for (int e = 0; e < 3; ++e) w ^= 1u << (RND() % 26); }
                for (int i = 25; i >= 0; --i) rds_push_bit(&t, (int)((w >> i) & 1u));
            }
            if (strncmp(rds_ps(&t), last, 8) != 0) {          /* count the times the PS changed to something wrong */
                memcpy(last, rds_ps(&t), 8); last[8] = 0;
                if (strncmp(last, "        ", 8) != 0 && strncmp(last, NAME, 8) != 0) wrong2++;
            }
        }
        CHECK(wrong2 <= 2, "repair: with 3-bit errors the PS rarely turns wrong (%d times in 2000 groups; only a 3-bit pattern that is itself a valid code word can)", wrong2);
        #undef SEND
        #undef RND
    }
    printf(fails ? "rds: FAILED\n" : "rds: OK\n");
    return fails;
}

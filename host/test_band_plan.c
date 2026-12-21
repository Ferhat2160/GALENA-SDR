/* test_band_plan.c — decoder presets: this band, nearest band, 20 m, stay. */
#include "band_plan.h"
#include "settings.h"
#include <stdio.h>

static int fails;
static void chk(const char *what, int dec, uint32_t cur, uint8_t mode0, uint32_t want_hz, int want_mode)
{
    uint32_t hz; uint8_t mode = mode0;
    band_plan_preset(dec, cur, &hz, &mode);
    int ok = hz == want_hz && mode == want_mode;
    printf("  %s  %-34s %10lu -> %10lu mode %d%s\n", ok ? "ok  " : "FAIL", what, (unsigned long)cur,
           (unsigned long)hz, mode, ok ? "" : " (unexpected)");
    if (!ok) fails++;
}

int main(void)
{
    /* 1. the decoder's frequency in the current band */
    chk("FT8 on 40 m",               DEC_FT8,  7083000u,   DM_AM,  7074000u,   DM_USB);
    chk("FT8 on 6 m",                DEC_FT8,  50150000u,  DM_USB, 50313000u,  DM_USB);
    chk("WSPR on 20 m",              DEC_WSPR, 14200000u,  DM_LSB, 14095600u,  DM_USB);
    chk("CW on 30 m",                DEC_CW,   10130000u,  DM_USB, 10116000u,  DM_CW);
    chk("RTTY on 15 m",              DEC_RTTY, 21300000u,  DM_USB, 21085000u,  DM_LSB);
    chk("LRPT from 2 m -> 137.900",  DEC_LRPT, 145000000u, DM_NFM, 137900000u, DM_NFM);
    chk("SSTV on 2 m (ISS)",         DEC_SSTV, 146500000u, DM_USB, 145800000u, DM_NFM);
    /* 2. nearest band */
    chk("FT8 from 7.4 MHz (SW BC)",  DEC_FT8,  7400000u,   DM_AM,  7074000u,   DM_USB);
    chk("FT8 from 100 MHz (FM BC)",  DEC_FT8,  100000000u, DM_WFM, 144174000u, DM_USB);
    chk("FT8 from 600 kHz (MW BC)",  DEC_FT8,  600000u,    DM_AM,  1840000u,   DM_USB);
    chk("CW from 13.9 MHz",          DEC_CW,   13900000u,  DM_AM,  14060000u,  DM_CW);
    /* 3. 20 m when neither the current nor the nearest band has one */
    chk("SSTV on 6 m -> 20 m",       DEC_SSTV, 50150000u,  DM_USB, 14230000u,  DM_USB);
    chk("RTTY on 2 m -> 20 m",       DEC_RTTY, 145000000u, DM_NFM, 14085000u,  DM_LSB);
    chk("FT4 on 160 m -> 20 m",      DEC_FT4,  1850000u,   DM_LSB, 14080000u,  DM_USB);
    chk("WSPR on 60 m (AU: no slot)", DEC_WSPR, 5360000u,   DM_USB, 14095600u,  DM_USB);
    /* single-channel services */
    chk("APRS from HF",              DEC_APRS, 7074000u,   DM_USB, 145175000u, DM_NFM);
    chk("AIS",                       DEC_AIS,  145175000u, DM_NFM, 162000000u, DM_NFM);
    chk("MESH",                      DEC_MESH, 14074000u,  DM_USB, 919875000u, DM_NFM);
    chk("HORUS",                     DEC_HORUS, 403000000u, DM_NFM, 434198500u, DM_USB);
    /* stay */
    chk("SONDE in 400-406 stays",    DEC_SONDE, 403250000u, DM_USB, 403250000u, DM_NFM);
    chk("SONDE from HF -> 401.5",    DEC_SONDE, 14074000u,  DM_USB, 401500000u, DM_NFM);
    chk("SONDE from 70 cm -> 401.5", DEC_SONDE, 434198500u, DM_USB, 401500000u, DM_NFM);
    chk("POCSAG -> 450.375",         DEC_POCSAG, 148812500u, DM_AM, 450375000u, DM_NFM);
    chk("POCSAG from HF -> 450.375", DEC_POCSAG, 7074000u,  DM_USB, 450375000u, DM_NFM);
    chk("OFF stays, mode kept",      DEC_OFF,  7074000u,   DM_USB, 7074000u,   DM_USB);
    /* NAVTEX / WEFAX: the nearest listed frequency, USB */
    chk("NAVTEX from MW 774 kHz",    DEC_NAVTEX, 774000u,  DM_AM,  517000u,    DM_USB);
    chk("NAVTEX from 40 m",          DEC_NAVTEX, 7074000u, DM_USB, 6313000u,   DM_USB);
    chk("NAVTEX on 4209.5 stays",    DEC_NAVTEX, 4208500u, DM_USB, 4208500u,   DM_USB);
    chk("WEFAX from 40 m -> VMW 7535", DEC_WEFAX, 7074000u, DM_USB, 7533100u,  DM_USB);
    chk("WEFAX from 20 m -> VMC 13920", DEC_WEFAX, 14074000u, DM_LSB, 13918100u, DM_USB);
    chk("WEFAX from MW -> VMC 2628", DEC_WEFAX, 774000u,   DM_AM,  2626100u,   DM_USB);

    /* band change (BAND memory recall) with a decoder on: snap within the band only */
    struct { const char *what; int dec; uint32_t hz; uint8_t mode0; bool snap; uint32_t want_hz; int want_mode; } S[] = {
        { "FT8, 20 m memory 14.200 LSB",  DEC_FT8,    14200000u, DM_LSB, true,  14074000u,  DM_USB },
        { "FT4, 40 m memory 7.150",       DEC_FT4,     7150000u, DM_LSB, true,   7047500u,  DM_USB },
        { "WSPR, 30 m memory",            DEC_WSPR,   10120000u, DM_CW,  true,  10138700u,  DM_USB },
        { "CW, 80 m memory 3.700",        DEC_CW,      3700000u, DM_LSB, true,   3560000u,  DM_CW  },
        { "RTTY, 60 m (no RTTY freq)",    DEC_RTTY,    5357000u, DM_USB, false,  5357000u,  DM_USB },
        { "FT8, MW broadcast memory",     DEC_FT8,      774000u, DM_AM,  false,   774000u,  DM_AM  },
        { "FT8, 7.4 MHz SW broadcast",    DEC_FT8,     7400000u, DM_AM,  false,  7400000u,  DM_AM  },
        { "SSTV, 2 m memory -> ISS",      DEC_SSTV,  146500000u, DM_NFM, true, 145800000u,  DM_NFM },
        { "APRS, 2 m memory -> 145.175",  DEC_APRS,  147000000u, DM_NFM, true, 145175000u,  DM_NFM },
        { "APRS, 70 cm memory stays",     DEC_APRS,  439000000u, DM_NFM, false, 439000000u, DM_NFM },
        { "HORUS, 70 cm memory",          DEC_HORUS, 439000000u, DM_NFM, true, 434198500u,  DM_USB },
        { "SONDE, 403 MHz never snaps",   DEC_SONDE, 403250000u, DM_NFM, false, 403250000u, DM_NFM },
        { "AIS, outside amateur bands",   DEC_AIS,   156800000u, DM_NFM, false, 156800000u, DM_NFM },
        { "decoder off",                  DEC_OFF,    14200000u, DM_LSB, false, 14200000u,  DM_LSB },
        { "WEFAX, memory on 11030 (assigned)", DEC_WEFAX, 11030000u, DM_AM, true, 11028100u, DM_USB },
        { "WEFAX, 7.4 MHz memory: too far", DEC_WEFAX,  7400000u, DM_AM,  false,  7400000u,  DM_AM  },
        { "NAVTEX, memory on 518 kHz",    DEC_NAVTEX,   518000u, DM_AM,  true,    517000u,  DM_USB },
    };
    for (unsigned i = 0; i < sizeof S / sizeof S[0]; ++i) {
        uint32_t hz; uint8_t mode = S[i].mode0;
        bool sn = band_plan_snap(S[i].dec, S[i].hz, &hz, &mode);
        int ok = sn == S[i].snap && hz == S[i].want_hz && mode == S[i].want_mode;
        printf("  %s  snap: %-30s %10lu -> %10lu mode %d%s\n", ok ? "ok  " : "FAIL", S[i].what, (unsigned long)S[i].hz,
               (unsigned long)hz, mode, ok ? "" : " (unexpected)");
        if (!ok) fails++;
    }

    int n;
    const uint32_t *l = band_plan_list(DEC_WEFAX, &n);
    if (n != 10 || l[0] != 2626100u || l[5] != 5753100u) { printf("  FAIL WEFAX list\n"); fails++; }
    l = band_plan_list(DEC_NAVTEX, &n);
    if (n != 10 || l[1] != 517000u) { printf("  FAIL NAVTEX list\n"); fails++; }
    if (band_plan_list(DEC_FT8, &n) || n) { printf("  FAIL FT8 has no list\n"); fails++; }

    const band_t *b = band_of(14074000u);
    if (!b || b->lo_hz != 14000000u) { printf("  FAIL band_of 20 m\n"); fails++; }
    if (band_of(100000000u)) { printf("  FAIL band_of FM broadcast\n"); fails++; }
    printf(fails ? "band_plan: FAILED\n" : "band_plan: all passed\n");
    return fails != 0;
}

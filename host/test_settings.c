/* settings: defaults, sanitize, FRAM round trip, blank/foreign/corrupt areas. */
#include "settings.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static uint8_t fram[32768];
static bool rd(uint16_t a, void *d, uint32_t n) { if (a + n > sizeof fram) return false; memcpy(d, fram + a, n); return true; }
static bool wr(uint16_t a, const void *s, uint32_t n) { if (a + n > sizeof fram) return false; memcpy(fram + a, s, n); return true; }
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    settings_t s, t;
    printf("settings_t = %u bytes (area %u)\n", (unsigned)sizeof s, SET_FRAM_SIZE);
    memset(fram, 0xff, sizeof fram);
    CHECK(settings_load(&s, rd) == SET_BLANK, "blank FF");
    memset(fram, 0x00, sizeof fram);
    CHECK(settings_load(&s, rd) == SET_BLANK, "blank 00");
    CHECK(s.freq_hz == 774000u && s.mode == DM_AM, "defaults");
    settings_t d; settings_defaults(&d); t = d; settings_sanitize(&t);
    CHECK(memcmp(&d, &t, sizeof d) == 0, "defaults survive sanitize");

    s.freq_hz = 14074000u; s.mode = DM_USB; s.mem[3].used = 1; s.mem[3].freq_hz = 7074000u;
    strcpy(s.mycall, "VK3TR");
    CHECK(settings_save(&s, wr, rd), "save");
    CHECK(settings_load(&t, rd) == SET_LOADED && memcmp(&s, &t, sizeof s) == 0, "round trip");
    for (unsigned a = 0; a < SET_FRAM_ADDR; ++a) CHECK(fram[a] == 0, "wrote below the area at %u", a);

    fram[SET_FRAM_ADDR + 40] ^= 1;
    CHECK(settings_load(&t, rd) == SET_BAD_CRC && t.freq_hz == 774000u, "corrupt -> defaults");

    memset(fram, 0xff, sizeof fram); fram[SET_FRAM_ADDR + 700] = 0x12;     /* stock data there? */
    CHECK(settings_load(&t, rd) == SET_FOREIGN, "foreign data detected");

    s.mode = 99; s.volume = 200; s.zoom = 3; s.bw_lo[DM_USB] = 3000; s.bw_hi[DM_USB] = 100;
    settings_sanitize(&s);
    CHECK(s.mode == DM_AM && s.volume == 63 && s.zoom == 1 && s.bw_hi[DM_USB] > s.bw_lo[DM_USB], "sanitize");
    CHECK(settings_crc32("123456789", 9) == 0xCBF43926u, "crc32 check value");

    /* BAND pages 4 and 5: NAVTEX and BoM radiofax by default, USB */
    {
        settings_t m; settings_defaults(&m);
        CHECK(m.mem[29].used == 0 && m.mem[30].used && m.mem[31].freq_hz == 517000u && m.mem[39].freq_hz == 22375000u,
              "page 4: NAVTEX");
        CHECK(m.mem[40].freq_hz == 2626100u && m.mem[44].freq_hz == 20467100u && m.mem[45].freq_hz == 5753100u &&
              m.mem[49].freq_hz == 18058100u && m.mem[49].mode == DM_USB, "page 5: VMC then VMW");
        CHECK(settings_mem_page(&m, 45, DEC_NAVTEX) == 5 && m.mem[49].freq_hz == 6313000u, "a page fill stops at the last cell");
        CHECK(settings_mem_page(&m, 0, DEC_FT8) == 0 && !m.mem[0].used, "no list: nothing written");
    }

    /* AM presets: broadcast by default, the AM tile swaps them and keeps each one's edges */
    settings_t a; settings_defaults(&a);
    CHECK(a.am_bc == 1 && a.bw_lo[DM_AM] == AM_BC_LO && a.bw_hi[DM_AM] == AM_BC_HI &&
          a.am_alt_lo == AM_HAM_LO && a.am_alt_hi == AM_HAM_HI, "AM defaults: broadcast 0..6000, amateur 100..3000 stored");
    settings_am_toggle(&a);
    CHECK(a.am_bc == 0 && a.bw_lo[DM_AM] == AM_HAM_LO && a.bw_hi[DM_AM] == AM_HAM_HI, "AM toggle -> amateur");
    a.bw_hi[DM_AM] = 2500;                                    /* FLT edit in the amateur preset */
    settings_am_toggle(&a);
    CHECK(a.am_bc == 1 && a.bw_hi[DM_AM] == AM_BC_HI && a.am_alt_hi == 2500, "AM toggle back keeps both presets' edges");

    /* a record saved before the AM presets: shorter, AM at the old default 0..4500 */
    {
        typedef struct { uint32_t magic, version, len, crc; } hdr_t;
        settings_t o; settings_defaults(&o);
        o.bw_lo[DM_AM] = 0; o.bw_hi[DM_AM] = 4500; o.freq_hz = 774000u;
        uint32_t old_len = (uint32_t)offsetof(settings_t, am_bc);
        memset(fram, 0xA5, sizeof fram);                      /* garbage past the old record */
        memcpy(fram + SET_FRAM_ADDR + sizeof(hdr_t), &o, old_len);
        hdr_t h = { SET_MAGIC, SET_VERSION, old_len, settings_crc32(&o, old_len) };
        memcpy(fram + SET_FRAM_ADDR, &h, sizeof h);
        CHECK(settings_load(&t, rd) == SET_LOADED, "old record loads");
        CHECK(t.am_bc == 1 && t.bw_hi[DM_AM] == AM_BC_HI && t.am_alt_lo == AM_HAM_LO && t.am_alt_hi == AM_HAM_HI,
              "old record: AM presets from defaults, 0..4500 widened to 6000 (got bc %u, %d..%d, alt %d..%d)",
              t.am_bc, t.bw_lo[DM_AM], t.bw_hi[DM_AM], t.am_alt_lo, t.am_alt_hi);
        o.bw_hi[DM_AM] = 3800;                                /* the owner's own width stays */
        memcpy(fram + SET_FRAM_ADDR + sizeof(hdr_t), &o, old_len);
        h.crc = settings_crc32(&o, old_len); memcpy(fram + SET_FRAM_ADDR, &h, sizeof h);
        CHECK(settings_load(&t, rd) == SET_LOADED && t.bw_hi[DM_AM] == 3800, "old record: a chosen AM width is kept");
    }
    /* FFT level window: a record from before fft_max / fft_min keeps its span; bad values are clamped */
    {
        typedef struct { uint32_t magic, version, len, crc; } hdr_t;
        settings_t o; settings_defaults(&o);
        CHECK(o.fft_max == -20 && o.fft_min == -80, "FFT window defaults (%d, %d)", o.fft_max, o.fft_min);
        CHECK(o.power_hold == 1, "power hold default: sleep");
        CHECK(o.emi_mode == 0, "EMI reduction default: off");
        CHECK(o.enc_filter == 1, "encoder filter default: low");
        CHECK(offsetof(settings_t, freq_prop) == 748 && offsetof(settings_t, enc_filter) == 750, "settings layout: the tail stays where saved records have it");
        CHECK(offsetof(settings_t, lrpt_chan) == 751 && offsetof(settings_t, lrpt_qpsk) == 752 && o.lrpt_chan == 0 && o.lrpt_qpsk == 0, "LRPT settings: appended, colour OQPSK by default");
        { settings_t q; settings_defaults(&q); q.emi_mode = 9; settings_sanitize(&q); CHECK(q.emi_mode == 2, "EMI mode clamped (%d)", q.emi_mode); }
        { settings_t q; settings_defaults(&q); q.power_hold = 7; settings_sanitize(&q); CHECK(q.power_hold == 1, "power hold clamped (%d)", q.power_hold); }
        o.fft_scale = 40;
        uint32_t old_len = (uint32_t)offsetof(settings_t, fft_max);
        memcpy(fram + SET_FRAM_ADDR + sizeof(hdr_t), &o, old_len);
        hdr_t h = { SET_MAGIC, SET_VERSION, old_len, settings_crc32(&o, old_len) };
        memcpy(fram + SET_FRAM_ADDR, &h, sizeof h);
        CHECK(settings_load(&t, rd) == SET_LOADED && t.fft_max == -20 && t.fft_min == -60, "old record: span 40 dB -> -20 / -60 (%d, %d)", t.fft_max, t.fft_min);
        settings_t b; settings_defaults(&b);
        b.fft_max = -50; b.fft_min = -45; settings_sanitize(&b);
        CHECK(b.fft_min <= b.fft_max - 10, "min kept at least 10 dB under max (%d, %d)", b.fft_max, b.fft_min);
        b.fft_max = 20; b.fft_min = -128; settings_sanitize(&b);
        CHECK(b.fft_max == 0 && b.fft_min == -120, "limits (%d, %d)", b.fft_max, b.fft_min);
    }
    printf(fails ? "settings: FAILED\n" : "settings: OK\n");
    return fails;
}

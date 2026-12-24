/* USB console: log ring (CRLF, drop-when-full, drop count) and command parser. */
#include "console.h"
#include <stdio.h>
#include <string.h>
static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static cmd_t feed(cline_t *c, const char *s)
{
    cmd_t last = CMD_NONE;
    for (; *s; ++s) { cmd_t r = cline_feed(c, *s); if (r != CMD_NONE) last = r; }
    return last;
}

int main(void)
{
    char buf[16], out[64];
    cring_t r; cring_init(&r, buf, sizeof buf);

    /* LF becomes CR LF */
    cring_put_crlf(&r, "ab\n", 3);
    uint32_t n = cring_get(&r, out, sizeof out); out[n] = 0;
    CHECK(n == 4 && !strcmp(out, "ab\r\n"), "crlf: got %u '%s'", (unsigned)n, out);

    /* full ring keeps the oldest text and counts what was dropped */
    cring_put_crlf(&r, "0123456789abcdef", 16);
    cring_put_crlf(&r, "XYZ", 3);
    CHECK(cring_used(&r) == 16, "full ring used %u", (unsigned)cring_used(&r));
    CHECK(cring_take_dropped(&r) == 3 && cring_take_dropped(&r) == 0, "drop count");
    n = cring_get(&r, out, sizeof out); out[n] = 0;
    CHECK(!strcmp(out, "0123456789abcdef"), "oldest kept: '%s'", out);

    /* CR LF is never split: one free byte is not enough for "\n" */
    cring_put_crlf(&r, "012345678901234", 15);
    cring_put_crlf(&r, "\n", 1);
    CHECK(cring_used(&r) == 15 && cring_take_dropped(&r) == 1, "CR LF split");
    cring_get(&r, out, sizeof out);

    /* indices wrap freely */
    for (int i = 0; i < 1000; ++i) { cring_put_crlf(&r, "hello\n", 6); n = cring_get(&r, out, sizeof out); }
    out[n] = 0;
    CHECK(!strcmp(out, "hello\r\n") && cring_used(&r) == 0, "wrap: '%s'", out);

    /* commands: case, CR LF / CR / LF endings, backspace, overflow */
    cline_t c; cline_init(&c);
    CHECK(feed(&c, "dfu\r\n") == CMD_DFU, "dfu CRLF");
    CHECK(feed(&c, "DFU\n") == CMD_DFU, "DFU LF");
    CHECK(feed(&c, "help\r") == CMD_HELP, "help");
    CHECK(feed(&c, "?\r") == CMD_HELP, "?");
    CHECK(feed(&c, "ver\r") == CMD_VERSION, "ver");
    CHECK(feed(&c, "dfx\b\x7f" "fu\r") == CMD_DFU, "backspace");
    CHECK(feed(&c, "\r") == CMD_EMPTY, "empty line");
    CHECK(feed(&c, "dfu now\r") == CMD_UNKNOWN, "dfu with junk must not reboot");
    CHECK(feed(&c, "AT\r") == CMD_UNKNOWN, "modem probe");
    CHECK(feed(&c, "dfuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuuu\r") == CMD_UNKNOWN, "overflow");
    CHECK(feed(&c, "dfu\r") == CMD_DFU, "recovers after overflow");

    /* radio commands with values */
    CHECK(feed(&c, "gain 20\r") == CMD_GAIN && c.arg == 20, "gain 20 (arg %ld)", (long)c.arg);
    CHECK(feed(&c, "GAIN  0\r") == CMD_GAIN && c.arg == 0, "gain 0");
    CHECK(feed(&c, "gain 60\r") == CMD_BADARG, "gain out of range");
    CHECK(feed(&c, "gain\r") == CMD_BADARG, "gain without value");
    CHECK(feed(&c, "gain -5\r") == CMD_BADARG, "negative");
    CHECK(feed(&c, "att 31\r") == CMD_ATT && c.arg == 31, "att 31");
    CHECK(feed(&c, "att 32\r") == CMD_BADARG, "att 32");
    CHECK(feed(&c, "lna on\r") == CMD_LNA && c.arg == 1, "lna on");
    CHECK(feed(&c, "mixer OFF\r") == CMD_MIXER && c.arg == 0, "mixer OFF");
    CHECK(feed(&c, "lna maybe\r") == CMD_BADARG, "lna bad value");
    CHECK(feed(&c, "tune 7074\r") == CMD_TUNE && c.arg == 7074, "tune 7074");
    CHECK(feed(&c, "tune 99999999999\r") == CMD_BADARG, "tune overflow");
    CHECK(feed(&c, "dfu now\r") == CMD_UNKNOWN, "dfu with junk still refused");
    CHECK(feed(&c, "tone on\r") == CMD_TONE && c.arg == 1, "tone on");
    CHECK(feed(&c, "spk off\r") == CMD_SPK && c.arg == 0, "spk off");
    CHECK(feed(&c, "codec 52 0x1bf\r") == CMD_CODEC && c.arg == 52 && c.arg2 == 0x1bf, "codec hex");
    CHECK(feed(&c, "codec 0x34 447\r") == CMD_CODEC && c.arg == 52 && c.arg2 == 447, "codec dec");
    CHECK(feed(&c, "codec 52\r") == CMD_BADARG, "codec one arg");
    CHECK(feed(&c, "codec 80 1\r") == CMD_BADARG, "codec reg range");
    CHECK(feed(&c, "codec 1 0x200\r") == CMD_BADARG, "codec value range");
    CHECK(feed(&c, "mem 31 517000 usb\r") == CMD_MEM && c.arg == (31 | (2 << 8)) && c.arg2 == 517000, "mem N HZ MODE");
    CHECK(feed(&c, "mem 50 19679500 USB\r") == CMD_MEM && (c.arg & 0xff) == 50 && c.arg2 == 19679500, "mem 50, case");
    CHECK(feed(&c, "mem 7 off\r") == CMD_MEM && c.arg == 7, "mem N off");
    CHECK(feed(&c, "mem 9 145175000 nfm\r") == CMD_MEM && c.arg2 == 145175000, "mem 9-digit decimal Hz");
    CHECK(feed(&c, "mem 9 1999999999 nfm\r") == CMD_MEM && c.arg2 == 1999999999, "mem 10-digit decimal Hz");
    CHECK(feed(&c, "mem 9 2000000001 nfm\r") == CMD_BADARG, "mem above 2 GHz");
    CHECK(feed(&c, "mem 9 99999999999 nfm\r") == CMD_BADARG, "mem 11 digits");
    CHECK(feed(&c, "mem 9 4294967296 nfm\r") == CMD_BADARG, "mem past 32 bits");
    CHECK(feed(&c, "mem 51 517000 usb\r") == CMD_BADARG, "mem cell range");
    CHECK(feed(&c, "mem 1 517000\r") == CMD_BADARG, "mem without mode");
    CHECK(feed(&c, "mem 1 517000 fm\r") == CMD_BADARG, "mem bad mode");
    CHECK(feed(&c, "dec navtex\r") == CMD_DEC && c.arg == 13, "dec navtex");
    CHECK(feed(&c, "dec wefax\r") == CMD_DEC && c.arg == 14, "dec wefax");
    CHECK(feed(&c, "dec lrpt\r") == CMD_DEC && c.arg == 15, "dec lrpt");
    CHECK(feed(&c, "lrpt sim\r") == CMD_LRPT_SIM && c.arg == 10, "lrpt sim (default 10 dB)");
    CHECK(feed(&c, "lrpt sim 6\r") == CMD_LRPT_SIM && c.arg == 6, "lrpt sim 6");
    CHECK(feed(&c, "lrpt sim 99\r") == CMD_BADARG, "lrpt sim range");
    CHECK(feed(&c, "lrpt stop\r") == CMD_LRPT_SIM && c.arg == -1, "lrpt stop");
    CHECK(feed(&c, "lrpt foo\r") == CMD_BADARG, "lrpt bad word");
    CHECK(feed(&c, "gain 0x\r") == CMD_BADARG, "bare 0x");
    CHECK(feed(&c, "out spk\r") == CMD_OUT && c.arg == 1, "out spk");
    CHECK(feed(&c, "OUT Both\r") == CMD_OUT && c.arg == 2, "out both");
    CHECK(feed(&c, "out hp\r") == CMD_OUT && c.arg == 0, "out hp");
    CHECK(feed(&c, "out loud\r") == CMD_BADARG, "out bad");
    CHECK(feed(&c, "preamp on\r") == CMD_PREAMP && c.arg == 1, "preamp on");
    CHECK(feed(&c, "mode USB\r") == CMD_MODE && c.arg == 1, "mode usb");
    CHECK(feed(&c, "mode fm\r") == CMD_BADARG, "mode bad");
    CHECK(feed(&c, "utc 86399999\r") == CMD_UTC && c.arg == 86399999, "utc max");
    CHECK(feed(&c, "utc 86400000\r") == CMD_BADARG, "utc range");

    {   /* satellites: sat N NAME HZ MODE, sat N off, tle N 1|2 LINE */
        cline_t c; cline_init(&c);
        CHECK(feed(&c, "sat\r") == CMD_SAT && c.arg == 0, "sat lists");
        CHECK(feed(&c, "sat 2 ISS 145800000 nfm\r") == CMD_SAT && (c.arg & 255) == 2 && (c.arg >> 8) == 4 && c.arg2 == 145800000 && !strcmp(g_con_text, "ISS"), "sat 2 ISS");
        CHECK(feed(&c, "sat 2 off\r") == CMD_SAT && c.arg == 2 && c.arg2 == 0, "sat 2 off");
        CHECK(feed(&c, "sat 9 ISS 145800000 nfm\r") == CMD_BADARG, "sat 9: bad slot");
        CHECK(feed(&c, "sat 1 ISS 145800000 xx\r") == CMD_BADARG, "sat: bad mode");
        CHECK(feed(&c, "tle 3 1 1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927\r") == CMD_TLE
              && (c.arg & 255) == 3 && (c.arg >> 8) == 1 && g_con_text[0] == '1' && strlen(g_con_text) == 69, "tle 3 1 (%d, '%s')", (int)c.arg, g_con_text);
        CHECK(feed(&c, "tle 3 2 short\r") == CMD_BADARG, "tle: short line");
        CHECK(feed(&c, "tle 3 3 1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927\r") == CMD_BADARG, "tle: bad line number");
    }
    printf("console: %s\n", fails ? "FAILED" : "ring + commands OK");
    return fails != 0;
}

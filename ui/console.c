/* console.c — see console.h */
#include "console.h"
#include <stdio.h>
#include <string.h>

const char CONSOLE_HELP[] =
    "commands:\r\n"
    "  help     this list\r\n"
    "  ver      firmware version\r\n"
    "  dfu      restart into the STM32 USB DFU bootloader (for dfu-util)\r\n"
    "  gain N   tuner IF gain, 0..59 dB (stock default 40)\r\n"
    "  att N    front-end attenuator, 0..31 dB\r\n"
    "  lna on|off    tuner LNA gain reduction\r\n"
    "  mixer on|off  tuner mixer gain reduction\r\n"
    "  tune N   tune to N kHz (100..2000000)\r\n"
    "  tone on|off   1 kHz test tone to the codec instead of the receiver audio\r\n"
    "  spk on|off    speaker amplifier enable (PE1)\r\n"
    "  codec R V     write codec register R (0..79) = V (0..0x1ff); 0x.. accepted\r\n"
    "  out hp|spk|both  audio output (as the stock output selector)\r\n"
    "  preamp on|off RF preamp (PE0, stock HARD menu PREAMP)\r\n"
    "  mode am|usb|lsb|nfm|wfm|cw|sam  demodulator\r\n"
    "  dec off|cw|rtty|ft8|ft4|wspr|sonde|horus|aprs|ais|pocsag|sstv|mesh|navtex|wefax|lrpt\r\n"
    "                decoder\r\n"
    "  lrpt sim [N]  with dec lrpt: a synthetic Meteor signal (Es/N0 N dB, default 10) instead of the radio, to test\r\n"
    "                the decoder and the picture without a satellite;  lrpt stop  ends it\r\n"
    "  mem N HZ MODE BAND memory N (1..50) = HZ in MODE (am|usb|lsb|nfm|wfm|cw|sam);\r\n"
    "  mem N off     clear memory N\r\n"
    "  sat               list the satellites (MODE > TOOLS > Satellites shows passes and tracks the Doppler)\r\n"
    "  sat N NAME HZ MODE  satellite N (1..8): name, downlink, mode;  sat N off  clears it\r\n"
    "  tle N 1|2 LINE    TLE line 1 or 2 of satellite N (tools/sat_load.py sends them)\r\n"
    "  mycall CALL   your call sign (FT8/FT4 a-priori decoding), up to 8 characters\r\n"
    "  qth LOCATOR   your Maidenhead locator (balloon distance/bearing), e.g. PF95hb\r\n"
    "  presel N      force HF-board filter bits (0x1c LPF 500k, 0x16 0.5-1.5M,\r\n"
    "                0x02 1.5-4.5M, 0x08 HPF 4.5M, 0 none) until the next tune\r\n"
    "  utc MS        set the clock: UTC milliseconds since midnight (make settime)\r\n"
    "  sfi N        solar flux for the band tiles (60..300); sfi = show (tools/prop_load.py sends it)\r\n"
    "  tz H          clock shown on screen = UTC + H hours (-12..14), e.g. tz -5; tz = show\r\n"
    "  status        boot report again: FRAM, settings, RTC, battery, receiver\r\n"
    "  save          save the settings to FRAM now\r\n"
    "  nrbench       time the neural noise-reduction network (2 s of hops)\r\n"
    "  fram ADDR     hex dump of 32 FRAM bytes (read only)\r\n"
    "  framscan      per 1 KB FRAM block: blank (00/ff) or used, highest used byte\r\n"
    "  usbaudio      restart once with USB audio (16 kHz audio + 160 kHz I/Q);\r\n"
    "                any reset returns to the normal USB layout\r\n";

void cring_init(cring_t *r, char *buf, uint32_t size_pow2)
{
    r->buf = buf; r->size = size_pow2; r->wr = r->rd = 0; r->dropped = 0;
}

uint32_t cring_used(const cring_t *r) { return r->wr - r->rd; }

static bool put1(cring_t *r, char c)
{
    if (r->wr - r->rd >= r->size) return false;
    r->buf[r->wr & (r->size - 1)] = c;
    __asm volatile("" ::: "memory");      /* data before index (single core, SPSC) */
    r->wr++;
    return true;
}

uint32_t cring_put_crlf(cring_t *r, const char *s, uint32_t n)
{
    uint32_t stored = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (s[i] == '\n') {
            /* keep CR LF together: need room for both */
            if (r->size - (r->wr - r->rd) < 2) { r->dropped += n - i; break; }
            put1(r, '\r'); put1(r, '\n'); stored += 2;
        } else if (put1(r, s[i])) {
            stored++;
        } else {
            r->dropped += n - i;
            break;
        }
    }
    return stored;
}

uint32_t cring_get(cring_t *r, char *out, uint32_t max)
{
    uint32_t n = 0;
    while (n < max && r->rd != r->wr) {
        out[n++] = r->buf[r->rd & (r->size - 1)];
        __asm volatile("" ::: "memory");
        r->rd++;
    }
    return n;
}

uint32_t cring_take_dropped(cring_t *r)
{
    uint32_t d = r->dropped;
    r->dropped -= d;
    return d;
}

void cline_init(cline_t *c) { c->n = 0; c->overflow = false; }

static bool eq(const char *a, const char *b)
{
    for (; *a && *b; ++a, ++b) {
        char x = *a >= 'A' && *a <= 'Z' ? (char)(*a + 32) : *a;
        if (x != *b) return false;
    }
    return *a == *b;
}

/* decimal or 0x-hex, non-negative, up to INT32_MAX (frequencies to 2 GHz) */
static bool number(const char *p, int32_t *out)
{
    int64_t v = 0; int nd = 0;
    bool hex = p[0] == '0' && (p[1] == 'x' || p[1] == 'X');
    if (hex) p += 2;
    for (; *p; ++p, ++nd) {
        int d = *p >= '0' && *p <= '9' ? *p - '0'
              : hex && *p >= 'a' && *p <= 'f' ? *p - 'a' + 10
              : hex && *p >= 'A' && *p <= 'F' ? *p - 'A' + 10 : -1;
        if (d < 0 || nd >= 10) return false;
        v = v * (hex ? 16 : 10) + d;
        if (v > INT32_MAX) return false;
    }
    if (!nd) return false;
    *out = (int32_t)v;
    return true;
}

/* "word" or "word arg [arg2]": arg is a number or on/off */
char g_con_text[80];

static cmd_t parse(cline_t *c)
{
    char *sp = c->line;
    while (*sp && *sp != ' ') sp++;
    const char *argp = NULL;
    if (*sp) { *sp = 0; argp = sp + 1; while (*argp == ' ') argp++; if (!*argp) argp = NULL; }
    const char *w = c->line;

    if (argp && (eq(w, "mycall") || eq(w, "qth"))) {   /* up to 8 characters, packed 4 + 4 into arg/arg2 */
        bool qth = eq(w, "qth");
        uint32_t a[2] = { 0, 0 };
        for (int i = 0; argp[i]; ++i) {
            char ch = argp[i];
            if (i >= 8 || !((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '/'))
                return CMD_BADARG;
            if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
            a[i / 4] |= (uint32_t)(uint8_t)ch << (8 * (i % 4));
        }
        c->arg = (int32_t)a[0]; c->arg2 = (int32_t)a[1];
        return qth ? CMD_QTH : CMD_MYCALL;
    }
    if (argp && eq(w, "tz")) {                      /* signed whole hours, display only */
        const char *p = argp;
        bool neg = false;
        if (*p == '-' || *p == '+') { neg = *p == '-'; p++; }
        int v = 0, nd = 0;
        for (; *p; ++p, ++nd) {
            if (*p < '0' || *p > '9' || nd >= 2) return CMD_BADARG;
            v = v * 10 + (*p - '0');
        }
        if (!nd) return CMD_BADARG;
        if (neg) v = -v;
        if (v < -12 || v > 14) return CMD_BADARG;
        c->arg = v;
        return CMD_TZ;
    }
    if (argp && eq(w, "lrpt")) {
        if (eq(argp, "stop")) { c->arg = -1; return CMD_LRPT_SIM; }
        if (argp[0] == 's' && argp[1] == 'i' && argp[2] == 'm' && (argp[3] == 0 || argp[3] == ' ')) {
            int32_t v = 10; const char *q = argp + 3;
            while (*q == ' ') q++;
            if (*q && (!number(q, &v) || v > 40)) return CMD_BADARG;
            c->arg = v; return CMD_LRPT_SIM;
        }
        return CMD_BADARG;
    }
    if (argp && eq(w, "dec")) {
        static const char *const D[] = { "off", "cw", "rtty", "ft8", "ft4", "wspr", "sonde", "horus",
                                         "aprs", "ais", "pocsag", "sstv", "mesh", "navtex", "wefax", "lrpt" };
        for (int i = 0; i < (int)(sizeof D / sizeof D[0]); ++i) if (eq(argp, D[i])) { c->arg = i; return CMD_DEC; }
        return CMD_BADARG;
    }
    if (eq(w, "sat") && !argp) { c->arg = 0; return CMD_SAT; }
    if (argp && eq(w, "sat")) {                     /* sat N NAME HZ MODE | sat N off */
        static const char *const M[] = { "am", "usb", "lsb", "nfm", "wfm", "cw", "sam" };
        char *a = (char *)argp, *b;
        for (b = a; *b && *b != ' '; ++b) {}
        if (!*b) return CMD_BADARG;
        *b++ = 0; while (*b == ' ') b++;
        int32_t n;
        if (!number(a, &n) || n < 1 || n > 8) return CMD_BADARG;
        char *nm = b, *f = b;
        for (; *f && *f != ' '; ++f) {}
        if (*f) { *f++ = 0; while (*f == ' ') f++; }
        if (eq(nm, "off") && !*f) { c->arg = n; c->arg2 = 0; g_con_text[0] = 0; return CMD_SAT; }
        char *m = f;
        for (; *m && *m != ' '; ++m) {}
        if (!*m) return CMD_BADARG;
        *m++ = 0; while (*m == ' ') m++;
        int32_t hz, mode = -1;
        if (!number(f, &hz) || hz < 50000 || hz > 2000000000) return CMD_BADARG;
        for (int i = 0; i < 7; ++i) if (eq(m, M[i])) mode = i;
        if (mode < 0 || strlen(nm) > 8) return CMD_BADARG;
        for (int i = 0; nm[i]; ++i) { char ch = nm[i]; if (!((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '-' || ch == '_')) return CMD_BADARG; }
        snprintf(g_con_text, sizeof g_con_text, "%s", nm);
        c->arg = n | ((mode + 1) << 8); c->arg2 = hz;
        return CMD_SAT;
    }
    if (argp && eq(w, "tle")) {                     /* tle N 1|2 <TLE line, 69 characters> */
        char *a = (char *)argp, *b;
        for (b = a; *b && *b != ' '; ++b) {}
        if (!*b) return CMD_BADARG;
        *b++ = 0; while (*b == ' ') b++;
        char *t = b;
        for (; *t && *t != ' '; ++t) {}
        if (!*t) return CMD_BADARG;
        *t++ = 0;
        int32_t n, ln;
        if (!number(a, &n) || n < 1 || n > 8 || !number(b, &ln) || ln < 1 || ln > 2) return CMD_BADARG;
        if (strlen(t) < 69 || strlen(t) >= sizeof g_con_text) return CMD_BADARG;
        snprintf(g_con_text, sizeof g_con_text, "%s", t);
        c->arg = n | (ln << 8); c->arg2 = 0;
        return CMD_TLE;
    }
    if (argp && eq(w, "mem")) {                     /* mem N HZ MODE | mem N off */
        static const char *const M[] = { "am", "usb", "lsb", "nfm", "wfm", "cw", "sam" };
        char *a = (char *)argp, *b, *m = NULL;
        for (b = a; *b && *b != ' '; ++b) {}
        if (!*b) return CMD_BADARG;
        *b++ = 0; while (*b == ' ') b++;
        int32_t n, hz = 0, mode = -1;
        if (!number(a, &n) || n < 1 || n > 50) return CMD_BADARG;
        if (eq(b, "off")) mode = -1;
        else {
            for (m = b; *m && *m != ' '; ++m) {}
            if (!*m) return CMD_BADARG;
            *m++ = 0; while (*m == ' ') m++;
            if (!number(b, &hz) || hz < 50000 || hz > 2000000000) return CMD_BADARG;
            for (int i = 0; i < 7; ++i) if (eq(m, M[i])) mode = i;
            if (mode < 0) return CMD_BADARG;
        }
        c->arg = n | ((mode + 1) << 8); c->arg2 = hz;
        return CMD_MEM;
    }
    if (argp && eq(w, "mode")) {          /* arg: 0 AM, 1 USB, 2 LSB */
        if (eq(argp, "am")) c->arg = 0; else if (eq(argp, "usb")) c->arg = 1;
        else if (eq(argp, "lsb")) c->arg = 2; else if (eq(argp, "nfm")) c->arg = 3;
        else if (eq(argp, "wfm")) c->arg = 4; else if (eq(argp, "cw")) c->arg = 5;
        else if (eq(argp, "sam")) c->arg = 6; else return CMD_BADARG;
        return CMD_MODE;
    }
    if (argp && eq(w, "out")) {
        if (eq(argp, "hp")) c->arg = 0; else if (eq(argp, "spk")) c->arg = 1;
        else if (eq(argp, "both")) c->arg = 2; else return CMD_BADARG;
        return CMD_OUT;
    }
    if (!argp) {
        if (eq(w, "help") || eq(w, "?")) return CMD_HELP;
        if (eq(w, "ver") || eq(w, "version")) return CMD_VERSION;
        if (eq(w, "dfu")) return CMD_DFU;
        if (eq(w, "status")) return CMD_STATUS;
        if (eq(w, "save")) return CMD_SAVE;
        if (eq(w, "nrbench")) return CMD_NRBENCH;
        if (eq(w, "tz")) { c->arg = 100; return CMD_TZ; }
        if (eq(w, "sfi")) { c->arg = 0; return CMD_SFI; }
        if (eq(w, "framscan")) return CMD_FRAMSCAN;
        if (eq(w, "usbaudio")) return CMD_USBAUDIO;
    }
    static const struct { const char *name; cmd_t cmd; int32_t lo, hi; bool onoff; } T[] = {
        { "gain", CMD_GAIN, 0, 59, false }, { "att", CMD_ATT, 0, 31, false },
        { "lna", CMD_LNA, 0, 1, true }, { "mixer", CMD_MIXER, 0, 1, true },
        { "tune", CMD_TUNE, 100, 2000000, false },
        { "sfi", CMD_SFI, 60, 300, false },
        { "utc", CMD_UTC, 0, 86399999, false },
        { "presel", CMD_PRESEL, 0, 0x1e, false },
        { "tone", CMD_TONE, 0, 1, true }, { "spk", CMD_SPK, 0, 1, true },
        { "preamp", CMD_PREAMP, 0, 1, true },
        { "codec", CMD_CODEC, 0, 79, false },
        { "fram", CMD_FRAM, 0, 0xffff, false },
    };
    for (unsigned i = 0; i < sizeof T / sizeof T[0]; ++i) {
        if (!eq(w, T[i].name)) continue;
        if (!argp) return CMD_BADARG;
        char *a2 = NULL;
        if (T[i].cmd == CMD_CODEC) {                     /* two numbers */
            char *q = (char *)argp;
            while (*q && *q != ' ') q++;
            if (!*q) return CMD_BADARG;
            *q = 0; a2 = q + 1; while (*a2 == ' ') a2++;
        }
        int32_t v;
        if (T[i].onoff && eq(argp, "on")) v = 1;
        else if (T[i].onoff && eq(argp, "off")) v = 0;
        else if (!number(argp, &v)) return CMD_BADARG;
        if (v < T[i].lo || v > T[i].hi) return CMD_BADARG;
        if (a2) {
            int32_t v2;
            if (!number(a2, &v2) || v2 > 0x1ff) return CMD_BADARG;
            c->arg2 = v2;
        }
        c->arg = v;
        return T[i].cmd;
    }
    return CMD_UNKNOWN;
}

cmd_t cline_feed(cline_t *c, char ch)
{
    if (ch == '\r' || ch == '\n') {
        if (c->n == 0 && !c->overflow) return ch == '\r' ? CMD_EMPTY : CMD_NONE;   /* LF after CR */
        c->line[c->n] = 0;
        cmd_t r = c->overflow ? CMD_UNKNOWN : parse(c);
        c->n = 0; c->overflow = false;
        return r;
    }
    if (ch == 0x08 || ch == 0x7f) { if (c->n) c->n--; return CMD_NONE; }  /* backspace */
    if ((unsigned char)ch < 0x20) return CMD_NONE;
    if (c->n < sizeof c->line - 1) c->line[c->n++] = ch; else c->overflow = true;
    return CMD_NONE;
}

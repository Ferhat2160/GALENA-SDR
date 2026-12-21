/* cat.c — see cat.h. */
#include "cat.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

void cat_init(cat_t *c) { memset(c, 0, sizeof *c); }

static void put(char *out, size_t cap, size_t *len, const char *s)
{
    size_t k = strlen(s);
    if (*len + k + 1 > cap) return;
    memcpy(out + *len, s, k); *len += k; out[*len] = 0;
}

static bool digits(const char *p, size_t n)
{
    for (size_t i = 0; i < n; ++i) if (!isdigit((unsigned char)p[i])) return false;
    return n > 0;
}

static void command(cat_t *c, const cat_radio_t *r, const char *cmd, char *out, size_t cap, size_t *len)
{
    char b[48];
    size_t n = strlen(cmd);
    if (n < 2) { put(out, cap, len, "?;"); return; }
    char k0 = (char)toupper((unsigned char)cmd[0]), k1 = (char)toupper((unsigned char)cmd[1]);
    const char *a = cmd + 2; size_t na = n - 2;
#define IS(x, y) (k0 == (x) && k1 == (y))
    if (IS('I', 'D') && na == 0) { put(out, cap, len, "ID020;"); return; }
    if ((IS('F', 'A') || IS('F', 'B'))) {          /* one VFO: B mirrors A */
        if (na == 0) { snprintf(b, sizeof b, "F%c%011lu;", k1, (unsigned long)r->get_freq()); put(out, cap, len, b); return; }
        if (na == 11 && digits(a, 11)) { r->set_freq((uint32_t)strtoul(a, NULL, 10)); return; }
    }
    if (IS('M', 'D')) {
        if (na == 0) { snprintf(b, sizeof b, "MD%d;", r->get_mode()); put(out, cap, len, b); return; }
        if (na == 1 && digits(a, 1)) { r->set_mode(a[0] - '0'); return; }
    }
    if (IS('I', 'F') && na == 0) {
        /* TS-480 IF: P1 freq(11) P2 step(5 spaces) P3 RIT(+00000) P4 RIT P5 XIT P6 bank(0)
         * P7 ch(00) P8 RX/TX(0) P9 mode P10 VFO(0) P11 scan(0) P12 split(0) P13 tone(0)
         * P14 tone no(00) P15 0 — matches the stock reply layout (38 chars) */
        snprintf(b, sizeof b, "IF%011lu     +0000000000%d000000 ;", (unsigned long)r->get_freq(), r->get_mode());
        put(out, cap, len, b); return;
    }
    if (IS('A', 'I')) {
        if (na == 0) { snprintf(b, sizeof b, "AI%d;", c->ai); put(out, cap, len, b); return; }
        if (na == 1 && digits(a, 1)) { c->ai = a[0] - '0'; return; }
    }
    if (IS('P', 'S')) { if (na == 0) { put(out, cap, len, "PS1;"); return; } if (na == 1) return; }
    if ((IS('F', 'R') || IS('F', 'T'))) {
        if (na == 0) { snprintf(b, sizeof b, "F%c0;", k1); put(out, cap, len, b); return; }
        if (na == 1) return;
    }
    if (IS('R', 'X') && na == 0) { put(out, cap, len, "RX0;"); return; }
    if (IS('T', 'X')) { put(out, cap, len, "?;"); return; }               /* receiver only */
    if (IS('S', 'M') && (na == 0 || (na == 1 && a[0] == '0'))) {
        snprintf(b, sizeof b, "SM0%04d;", r->get_smeter()); put(out, cap, len, b); return;
    }
    if (IS('A', 'G')) {
        if (na == 1 && a[0] == '0') { snprintf(b, sizeof b, "AG0%03d;", r->get_af()); put(out, cap, len, b); return; }
        if (na == 4 && digits(a, 4)) { r->set_af(atoi(a + 1)); return; }
    }
    if (IS('F', 'W') && na == 0) { put(out, cap, len, "FW0000;"); return; }
    if (IS('R', 'S') && na == 0) { put(out, cap, len, "RS0;"); return; }
    if (IS('K', 'S') && na == 0) { put(out, cap, len, "KS020;"); return; }
    if (IS('E', 'X')) { put(out, cap, len, "?;"); return; }
#undef IS
    put(out, cap, len, "?;");
}

size_t cat_feed(cat_t *c, const cat_radio_t *r, const char *in, size_t n, char *out, size_t cap)
{
    size_t len = 0;
    if (cap) out[0] = 0;
    for (size_t i = 0; i < n; ++i) {
        char ch = in[i];
        if (ch == '\r' || ch == '\n' || ch == ' ') continue;
        if (ch == ';') {
            c->line[c->n] = 0;
            if (c->n && !c->overflow) command(c, r, c->line, out, cap, &len);
            c->n = 0;
            c->overflow = false;
        } else if (c->overflow) {
            /* rest of an overlong command: skip to its ';' */
        } else if (c->n < sizeof c->line - 1) {
            c->line[c->n++] = ch;
        } else {
            c->n = 0;                                 /* overlong: drop all of it */
            c->overflow = true;
        }
    }
    return len;
}

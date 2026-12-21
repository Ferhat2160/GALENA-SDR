/* CAT: TS-480 replies as the stock radio gave them (findings §13). */
#include "cat.h"
#include <stdio.h>
#include <string.h>
static uint32_t f = 145825000u; static int md = 4, af = 100;
static uint32_t gf(void) { return f; } static void sf(uint32_t h) { f = h; }
static int gm(void) { return md; } static void sm(int m) { md = m; }
static int gs(void) { return 7; } static int ga(void) { return af; } static void sa(int v) { af = v; }
static const cat_radio_t R = { gf, sf, gm, sm, gs, ga, sa };
static int fails;
static void t(const char *in, const char *want)
{
    static cat_t c; static int init; if (!init) { cat_init(&c); init = 1; }
    char out[256]; cat_feed(&c, &R, in, strlen(in), out, sizeof out);
    if (strcmp(out, want)) { printf("FAIL %s -> '%s' want '%s'\n", in, out, want); fails++; }
}
int main(void)
{
    t("ID;", "ID020;");
    t("FA;", "FA00145825000;");
    t("MD;", "MD4;");
    t("IF;", "IF00145825000     +00000000004000000 ;");     /* exact stock reply */
    t("FA00014074000;", ""); t("MD2;", "");
    t("FA;MD;", "FA00014074000;MD2;");
    t("IF;", "IF00014074000     +00000000002000000 ;");
    t("TX;", "?;"); t("ZZ;", "?;"); t("SM0;", "SM00007;");
    t("AG0;", "AG0100;"); t("AG0050;", ""); t("AG0;", "AG0050;");
    t("F", ""); t("A;", "FA00014074000;");                     /* split across reads */
    /* an overlong command is dropped up to its ';', so a tail that looks like FA does not retune */
    t("XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXFA00007000000;", "");
    t("FA;", "FA00014074000;");
    t("XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX", ""); t("XXXXFA00007000000;", "");  /* across reads */
    t("FA;", "FA00014074000;");
    if (strlen("IF00145825000     +00000000004000000 ;") != 38) { printf("FAIL IF length\n"); fails++; }
    printf(fails ? "cat: FAILED\n" : "cat: OK\n");
    return fails;
}

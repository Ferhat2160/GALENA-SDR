/* Golden vectors: register words produced by STOCK 1.10d tune (emulated with
 * Unicorn from the recovery image, IF gain 40). Our driver must match exactly. */
#include "msi001.h"
#include <stdio.h>
#include <stdlib.h>
void msi001_write24(uint32_t w) { (void)w; }
static const struct { uint32_t f; uint32_t w[5]; } V[] = {
    {     153000, { 0x023e10, 0x000131, 0x280865, 0x180032, 0x00ba43 } },
    {    1000000, { 0x023e10, 0x000131, 0x280865, 0x180182, 0x005d13 } },
    {    7074000, { 0x023e10, 0x000131, 0x280865, 0x190262, 0x005923 } },
    {   14074000, { 0x023e10, 0x000131, 0x280865, 0x1a04a2, 0x00e4d3 } },
    {   59000000, { 0x023e10, 0x000131, 0x280865, 0x220612, 0x007453 } },
    {   60000000, { 0x023c20, 0x000131, 0x280435, 0x150362, 0x00d173 } },
    {  100000000, { 0x023c20, 0x000131, 0x280435, 0x240182, 0x005d13 } },
    {  145000000, { 0x023c40, 0x000131, 0x280865, 0x1a0302, 0x00ba23 } },
    {  435000000, { 0x023c80, 0x000131, 0x282195, 0x1319e2, 0x00f453 } },
    { 1296000000, { 0x023d00, 0x000131, 0x284325, 0x5d1e82, 0x002e83 } },
};
/* reg1 with the gain-reduction flags, stock tune 0x08008430 emulated with tune-struct
 * byte 15 (IF gain) = 30, byte 8 (LNA/MIX1 GR), byte 9 (MIX/MIX2 GR). Below 60 MHz
 * stock sets "LNA/MIX1 GR" as reg1 bits 10-11 (0x08008668: 0xc01), above as bit 13. */
static const struct { uint32_t f; bool lna, mix; uint32_t reg1; } G[] = {
    {   774000, false, false, 0x0001d1 }, {   774000, true, false, 0x000dd1 }, {   774000, false, true, 0x0011d1 },
    { 14074000, true,  false, 0x000dd1 }, { 14074000, false, true, 0x0011d1 },
    { 59999999, true,  false, 0x000dd1 }, { 60000000, true, false, 0x0021d1 }, { 60000000, false, true, 0x0011d1 },
    {145000000, true,  false, 0x0021d1 }, {145000000, false, true, 0x0011d1 },
};
int main(void)
{
    int fails = 0;
    for (unsigned i = 0; i < sizeof G / sizeof G[0]; ++i) {
        msi001_gain_t gg = { 30, G[i].lna, G[i].mix };
        uint32_t w[5]; msi001_words(G[i].f, &gg, w);
        if (w[1] != G[i].reg1) { printf("FAIL reg1 %u Hz lna %d mix %d: got %06x want %06x\n", G[i].f, G[i].lna, G[i].mix, w[1], G[i].reg1); fails++; }
    }
    msi001_gain_t g = { 40, false, false };
    for (unsigned i = 0; i < sizeof V / sizeof V[0]; ++i) {
        uint32_t w[5]; msi001_words(V[i].f, &g, w);
        int bad = 0; for (int k = 0; k < 5; ++k) bad |= w[k] != V[i].w[k];
        uint32_t r = msi001_realized_hz(V[i].f);
        printf("%-4s %10u Hz  realized %10u (%+d Hz)", bad ? "FAIL" : "OK", V[i].f, r, (int)(r - V[i].f));
        if (bad) { printf("  got"); for (int k = 0; k < 5; ++k) printf(" %06x", w[k]); }
        printf("\n"); fails += bad;
        if (abs((int)(r - V[i].f)) > 40) { printf("     realized error too large\n"); fails++; }
    }
    printf(fails ? "FAILED\n" : "PASSED (matches stock 1.10d bit-for-bit)\n");
    return fails;
}

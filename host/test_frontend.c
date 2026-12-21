/* Golden vectors from STOCK 1.10d (Unicorn emulation of 0x08007eb4, 0x080076f0,
 * 0x0800776c): band lines, LF preselector and attenuator bus sequences. */
#include "frontend.h"
#include <stdio.h>
#include <string.h>
static uint8_t seq[64]; static int nseq;
void fe_bpf_lines(uint8_t v) { (void)v; }
void fe_sr_write(uint8_t b) { if (nseq < 64) seq[nseq++] = b; }
void fe_preamp(bool on) { (void)on; }
void fe_delay_us(uint32_t us) { (void)us; }
int main(void)
{
    int fails = 0;
    static const struct { uint32_t f; uint8_t code; } BPF[] = {
        {10000,0x14},{11999999,0x14},{12000000,0x0c},{26999999,0x0c},{27000000,0x30},{59999999,0x30},
        {60000000,0x08},{119999999,0x08},{120000000,0x0b},{249999999,0x0b},{250000000,0x09},
        {999999999,0x09},{1000000000,0x0a},{2000000000,0x0a} };
    for (unsigned i = 0; i < sizeof BPF / sizeof *BPF; ++i)
        if (fe_bpf_code(BPF[i].f) != BPF[i].code) { printf("FAIL bpf %u: %02x want %02x\n", BPF[i].f, fe_bpf_code(BPF[i].f), BPF[i].code); fails++; }
    static const struct { uint32_t f; uint8_t code; } LF[] = {
        {10000,0x1c},{539999,0x1c},{540000,0x1c},{540001,0x16},{1000000,0x16},{1499999,0x16},{1500000,0x16},
        {1500001,0x02},{4499999,0x02},{4500000,0x02},{4500001,0x08},{7000000,0x08},{30000000,0x08} };
    for (unsigned i = 0; i < sizeof LF / sizeof *LF; ++i)
        if (fe_lf_code(LF[i].f) != LF[i].code) { printf("FAIL lf %u: %02x want %02x\n", LF[i].f, fe_lf_code(LF[i].f), LF[i].code); fails++; }
    static const struct { uint8_t db; uint8_t s[22]; } ATT[] = {
        { 1, {0x00,0x00,0x00,0x40,0x40,0x00,0x40,0x40,0x00,0x40,0x40,0x00,0x40,0xc0,0x80,0xc0,0x40,0x00,0x40,0x40,0x60,0x20}},
        {10, {0x00,0x00,0x00,0x40,0xc0,0x80,0xc0,0x40,0x00,0x40,0xc0,0x80,0xc0,0x40,0x00,0x40,0x40,0x00,0x40,0x40,0x60,0x20}},
        {31, {0x00,0x80,0x80,0xc0,0xc0,0x80,0xc0,0xc0,0x80,0xc0,0xc0,0x80,0xc0,0xc0,0x80,0xc0,0x40,0x00,0x40,0x40,0x60,0x20}} };
    for (unsigned i = 0; i < 3; ++i) {
        fe_init(); nseq = 0;
        fe_set_attenuator_db(ATT[i].db);
        if (nseq != 22 || memcmp(seq, ATT[i].s, 22)) { printf("FAIL att %d dB sequence\n", ATT[i].db); fails++; }
    }
    printf(fails ? "FAILED\n" : "PASSED (front-end matches stock 1.10d)\n");
    return fails;
}

/* frontend.c — see frontend.h */
#include "frontend.h"

static uint8_t s_sr;          /* shadow of the shift register (stock 0x20004070) */
static int     s_bpf = -1, s_lf = -1, s_att = -1;

uint8_t fe_bpf_code(uint32_t f)
{
    if (f <   12000000u) return 0x14;   /* 010100 */
    if (f <   27000000u) return 0x0c;   /* 001100 */
    if (f <   60000000u) return 0x30;   /* 110000 */
    if (f <  120000000u) return 0x08;   /* 001000 */
    if (f <  250000000u) return 0x0b;   /* 001011 */
    if (f < 1000000000u) return 0x09;   /* 001001 */
    return 0x0a;                        /* 001010 */
}

uint8_t fe_lf_code(uint32_t f)
{
    /* stock 0x080076f0 */
    if (f <=   540000u) return 0x1c;
    if (f <=  1500000u) return 0x16;
    if (f <=  4500000u) return 0x02;
    return 0x08;
}

void fe_init(void)
{
    s_sr = 0x20;                 /* attenuator LE idles high (stock) */
    fe_sr_write(s_sr);
    s_bpf = s_lf = s_att = -1;
}

/* bench test: force the LF preselector field (bits 1..4); the next frequency change
 * restores the automatic choice */
void fe_force_lf(uint8_t lf)
{
    s_sr = (uint8_t)((s_sr & ~0x1eu) | (lf & 0x1eu)); fe_sr_write(s_sr); s_lf = -1;
}

void fe_set_frequency(uint32_t f)
{
    uint8_t b = fe_bpf_code(f);
    if (b != s_bpf) { fe_bpf_lines(b); s_bpf = b; }
    uint8_t lf = fe_lf_code(f);
    if (lf != s_lf) { s_sr = (uint8_t)((s_sr & ~0x1eu) | lf); fe_sr_write(s_sr); s_lf = lf; }
}

void fe_set_attenuator_db(uint8_t db)
{
    if (db > 31) db = 31;
    if (db == s_att) return;
    s_att = db;
    uint8_t word = (uint8_t)(db << 1);          /* 0.5 dB LSB */
    s_sr &= ~0x20u; fe_sr_write(s_sr);          /* LE low */
    for (int i = 5; i >= 0; --i) {
        s_sr = (word >> i & 1u) ? (s_sr | 0x80u) : (s_sr & 0x7fu); fe_sr_write(s_sr);
        s_sr &= ~0x40u; fe_sr_write(s_sr); fe_delay_us(1);
        s_sr |= 0x40u;  fe_sr_write(s_sr); fe_delay_us(1);
    }
    s_sr &= 0x7fu; fe_sr_write(s_sr);
    s_sr |= 0x20u; fe_sr_write(s_sr);           /* LE high: latch */
    s_sr &= ~0x40u; fe_sr_write(s_sr);
}

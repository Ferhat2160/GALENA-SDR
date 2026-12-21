/* msi001.h — Mirics MSI001 tuner, register sequence matched to stock 1.10d.
 *
 * Algorithm recovered from stock firmware (tune 0x08008430 -> 0x080081ac,
 * verified by emulation; golden vectors in host/test_msi001.c):
 *   band        div_lo  f_if1     reg0
 *   < 60 MHz      16    132 MHz   0x023e10  (AM path, up-conversion)
 *   60..120       32    0         0x023c20
 *   120..250      16    0         0x023c40
 *   250..1000      4    0         0x023c80
 *   1000..2000     2    0         0x023d00  (reg2 bit 22 set)
 *   f_vco = div_lo * (f_lo + f_if1),  pre = 4 * F_REF = 88 MHz
 *   thresh = pre / (div_lo * 40960);  n = f_vco / pre
 *   y = floor(f_vco * 4096 * thresh / pre) - n * 4096 * thresh
 *   reg5 = 5 | thresh<<4 | 0x280000 ; reg2 = 2 | (y>>12)<<4 | n<<16 (| bit22 L-band)
 *   reg3 = 3 | (y & 0xfff)<<4 ;  reg1 = 1 | (59-if_gain)<<4 | mixer/LNA bits
 * Write order per tune: reg0, reg1, reg5, reg2, reg3. Step ~10 Hz.
 * Init (stock 0x08008138): 063000 014001 201982 000003 000004 000205 1f4286 023e10 014001
 */
#ifndef MSI001_H
#define MSI001_H
#include <stdint.h>
#include <stdbool.h>

#define MSI001_F_REF_HZ 22000000u

typedef struct {
    uint8_t if_gain_db;     /* 0..59 (stock default 40) */
    bool    lna_reduce;     /* "LNA/MIX1 GR": reg1 bits 10-11 below 60 MHz (first mixer of
                             * the AM path), bit 13 (LNA) above; stock 0x08008668 */
    bool    mixer_reduce;   /* "MIX/MIX2 GR": reg1 bit 12 (stock S-meter allows 19 dB) */
} msi001_gain_t;

/* transport (board): shift 24 bits MSB first, latch pulse. */
void     msi001_write24(uint32_t word);

void     msi001_init(void);
/* Compute the register words for an LO frequency (pure; used by tests). */
int      msi001_words(uint32_t f_lo_hz, const msi001_gain_t *g, uint32_t out[5]);
/* Tune: writes only registers that changed (like stock). Returns realized LO Hz. */
uint32_t msi001_tune(uint32_t f_lo_hz, const msi001_gain_t *g);
uint32_t msi001_realized_hz(uint32_t f_lo_hz);
#endif

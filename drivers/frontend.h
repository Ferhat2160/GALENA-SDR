/* frontend.h — RF front-end switching, recovered from stock 1.10d.
 *
 * 1) Band switch lines PE10..PE15 (RF switches PE42641/PE4259; BINARY-CODED,
 *    not one-hot). Stock 0x08007eb4, thresholds by emulated sweep:
 *       <12M 010100 | 12-27M 001100 | 27-60M 110000 | 60-120M 001000
 *       120-250M 001011 | 250M-1G 001001 | >=1G 001010   (bits PE15..PE10)
 * 2) 8-bit shift register on PD10 (latch, active low) / PD12 (data) / PD13 (clk)
 *    — NOT on the 2020 schematic (PD10-15 "reserved"): later board revision.
 *      bits 1..4: LF preselector  (<=540k 0x1c, 540k-1.5M 0x16, 1.5-4.5M 0x02, >4.5M 0x08)
 *      bits 5/6/7: LE/CLK/DATA of a 6-bit serial step attenuator, word = dB*2
 * 3) PE0 = preamp enable.
 */
#ifndef FRONTEND_H
#define FRONTEND_H
#include <stdint.h>
#include <stdbool.h>

/* board transport */
void fe_bpf_lines(uint8_t pe15_10);       /* drive PE10..PE15 (bit0 = PE10) */
void fe_sr_write(uint8_t byte);           /* shift-register write, latched */
void fe_preamp(bool on);
void fe_delay_us(uint32_t us);

uint8_t fe_bpf_code(uint32_t f_hz);       /* pure, for tests */
uint8_t fe_lf_code(uint32_t f_hz);        /* pure: bits 1..4 value */

void fe_init(void);
void fe_set_frequency(uint32_t f_hz);     /* BPF + LF preselector (write on change) */
void fe_set_attenuator_db(uint8_t db);    /* 0..31 */
void fe_force_lf(uint8_t lf);             /* bench: force bits 1..4 until the next retune */
#endif

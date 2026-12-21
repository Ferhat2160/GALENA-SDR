/* lrpt_img.h — Meteor-M LRPT image layer: CVCDU -> CCSDS packets -> JPEG-like MCUs -> 8x8 pixel blocks.
 *
 * Derived from meteor_decoder ("medet") by Artyom Litvinovich (GPL-3.0): packet reassembly
 * (met_packet.pas), MCU decoding and quantisation (met_jpg.pas), Huffman tables (huffman.pas).
 * Portable C11, no allocation, no platform headers.
 *
 * An image line group ("MCU row") is 196 MCUs of 8x8 pixels = 1568 x 8 pixels per channel. Each channel
 * (APID 64..69) arrives as packets of 14 MCUs; the three transmitted channels and one time packet
 * (APID 70) repeat every 43 packets, which is how rows are numbered.
 */
#ifndef LRPT_IMG_H
#define LRPT_IMG_H

#include <stdint.h>

#define LRPT_MCU_PER_LINE   196
#define LRPT_MCU_PER_PACKET 14

typedef struct {
    /* one decoded 8x8 block of channel `apid` (64..69) at MCU row `row` (0 = first row received), column `col` */
    void (*on_mcu)(int apid, int row, int col, const uint8_t *px64, void *user);
    /* onboard time of day from the APID 70 packets (optional) */
    void (*on_time)(int h, int m, int s, int ms, void *user);
} lrpt_img_cbs_t;

typedef struct {
    lrpt_img_cbs_t cbs;
    void *user;

    /* packet reassembly */
    int      last_frame;
    int      partial;
    int      packet_off;
    uint8_t  packet_buf[2048];

    /* row tracking */
    int      last_mcu, cur_y, last_y, first_pck, prev_pck;

    uint32_t packets, mcus, bad_huffman;
    int      last_row;
} lrpt_img_t;

void lrpt_img_init(lrpt_img_t *g, const lrpt_img_cbs_t *cbs, void *user);
void lrpt_img_reset(lrpt_img_t *g);                       /* new pass: forget the row anchor */
void lrpt_img_vcdu(lrpt_img_t *g, const uint8_t *vcdu);    /* LRPT_VCDU_LEN (892) bytes */

/* exposed for the tests */
int  lrpt_jpeg_decode_packet(const uint8_t *p, int len, int q, int nmcu,
                             void (*out)(int idx, const uint8_t *px64, void *u), void *u);
extern const uint8_t lrpt_ac_bits[16], lrpt_ac_vals[162];

#endif

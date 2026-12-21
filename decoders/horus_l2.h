/* horus_l2.h — Project Horus Binary layer 2: Golay (23,12) FEC, interleaver,
 * scrambler, CRC16. Port of horusdemodlib src/horus_l2.c + golay23.c
 * (David Rowe, Tomas Hardin; LGPL-2.1, used here under its GPL-upgrade clause,
 * GPLv3). See horus_l2.c for the provenance notes.
 *
 * Packet on air (bytes sent MSB first, 4FSK: 2 bits per symbol, MSB first):
 *   '$' '$' | scrambled( interleaved( payload bytes | Golay parity bits ) )
 * v1: 22 payload bytes -> 45 bytes (360 bits); v2: 32 -> 65 bytes (520 bits).
 */
#ifndef HORUS_L2_H
#define HORUS_L2_H

#include <stddef.h>
#include <stdint.h>

#define HORUS_L2_MAX_PAYLOAD 32          /* v1: 22, v2: 32 (v3 ASN.1 sizes not supported) */
#define HORUS_L2_MAX_TX      65          /* horus_l2_num_tx_bytes(32) */

/* CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection, no final xor), as
 * horus_l2_gen_crc16(): Horus Binary (stored little-endian in the last two
 * payload bytes) and UKHAS RTTY sentences (4 hex digits after '*'). */
uint16_t horus_crc16(const uint8_t *p, size_t n);

/* Bytes on air for a payload of n bytes, including the 2-byte UW. */
int horus_l2_num_tx_bytes(int payload_bytes);

/* Transmitter side (tests / reference): out gets horus_l2_num_tx_bytes(n) bytes. */
int horus_l2_encode(uint8_t *out, const uint8_t *payload, int payload_bytes);

/* Receiver: rx holds horus_l2_num_tx_bytes(n) bytes starting with the UW; it is
 * descrambled/deinterleaved in place. Writes n payload bytes (FEC corrected).
 * Returns the number of Golay codewords that needed correction. */
int horus_l2_decode(uint8_t *payload, uint8_t *rx, int payload_bytes);

int horus_golay23_syndrome(int c);
int horus_golay23_decode(int c);         /* returns corrected codeword (data in bits 22..11) */

#endif

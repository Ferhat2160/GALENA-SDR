/* wspr_fano.h — soft-decision Fano sequential decoder for the WSPR K=32 r=1/2
 * code (Layland-Lushbaugh polynomials 0xf2d05351 / 0xe4613c47).
 *
 * Port of fano.c from wsprd (WSJT-X), Copyright 1994 Phil Karn KA9Q, minor
 * modifications K1JT; GPLv3. Changes: node array is static (no malloc),
 * 32-bit encoder state, int16 metric table
 * built once from wsprd's metric_tables[2] with bias 0.45.
 */
#ifndef WSPR_FANO_H
#define WSPR_FANO_H

#include <stdint.h>

/* Build the integer metric table (call once; cheap). */
void wspr_fano_init(float bias);

/* Decode nbits (<= 81) from 2*nbits deinterleaved soft symbols (0..255,
 * 128 = erasure, >128 = "1"). Writes nbits/8 bytes. Returns 0 on success,
 * -1 on timeout (maxcycles per bit). */
int wspr_fano(unsigned *metric, unsigned *cycles, unsigned *maxnp, uint8_t *data,
              const uint8_t *symbols, unsigned nbits, int delta, unsigned maxcycles);

#endif

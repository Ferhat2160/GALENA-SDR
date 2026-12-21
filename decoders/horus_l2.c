/* horus_l2.c — Project Horus Binary layer 2 (Golay (23,12), interleaver,
 * scrambler, CRC16).
 *
 * Ported from horusdemodlib (https://github.com/projecthorus/horusdemodlib,
 * commit 8cc43de5, 2026-07-30):
 *   src/horus_l2.c  David Rowe, Dec 2015 (and contributors)
 *   src/golay23.c   Copyright (C) 2016 Tomas Hardin & David Rowe
 * Both GNU LGPL-2.1. LGPL-2.1 section 3 lets a copy be distributed under the
 * GNU GPL version 2 "or any later version"; this port is part of the
 * Malahit-DSP open firmware and is distributed under the GNU GPL v3.
 *
 * Changes from upstream: one file; no asserts, VLAs or stdio; the Golay
 * decoding table is const (decoders/horus_golay_tab.h, identical to upstream
 * golaydectable.h); the bit-level encoder, decoder, interleaver (incl. the
 * fixed b = 337 / 389 for 43 / 63 bytes) and the DVB additive scrambler
 * (seed 0x4a80) are unchanged; the decoder reports how many codewords it
 * corrected.
 */
#include "horus_l2.h"
#include "horus_golay_tab.h"

#include <string.h>

#define UW_BYTES 2                       /* '$' '$' */

uint16_t horus_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        uint8_t x = (uint8_t)((crc >> 8) ^ *p++);
        x ^= (uint8_t)(x >> 4);
        crc = (uint16_t)((crc << 8) ^ ((uint16_t)(x << 12)) ^ ((uint16_t)(x << 5)) ^ (uint16_t)x);
    }
    return crc;
}

int horus_golay23_syndrome(int c)
{
    for (int x = 11; x >= 0; x--)
        if (c & ((1 << 11) << x)) c ^= 0xC75 << x;   /* 0xAE3 reversed */
    return c;
}

int horus_golay23_decode(int c)
{
    c &= 0x7FFFFF;
    return c ^ (int)horus_golay_dec_tab[horus_golay23_syndrome(c)];
}

int horus_l2_num_tx_bytes(int payload_bytes)
{
    int nbits = payload_bytes * 8;
    int ncw = nbits / 12 + ((nbits % 12) ? 1 : 0);
    int ntx = UW_BYTES * 8 + nbits + ncw * 11;
    return ntx / 8 + ((ntx % 8) ? 1 : 0);
}

static int next_prime(int x)
{
    for (;;) {
        x++;
        int p = 1;
        for (int i = 2; i < x; i++) if (x % i == 0) { p = 0; break; }
        if (p) return x;
    }
}

/* "On the Analysis and Design of Good Algebraic Interleavers", Xie et al., eq (5) */
static void interleave(uint8_t *inout, int nbytes, int dir)
{
    uint8_t out[HORUS_L2_MAX_TX];
    uint32_t nbits = (uint32_t)nbytes * 8u, b;
    if (nbytes > HORUS_L2_MAX_TX) return;
    memset(out, 0, (size_t)nbytes);
    if (nbytes == 43) b = 337;                         /* horus v1 */
    else if (nbytes == 63) b = 389;                    /* horus v2 */
    else b = (uint32_t)next_prime((int)((float)nbits / 1.62f));
    for (uint32_t n = 0; n < nbits; n++) {
        uint32_t i = n, j = (b * i) % nbits;
        if (dir) { uint32_t t = j; j = i; i = t; }
        uint32_t ibit = (inout[i / 8] >> (i % 8)) & 1u;
        out[j / 8] |= (uint8_t)(ibit << (j % 8));
    }
    memcpy(inout, out, (size_t)nbytes);
}

/* 16 bit DVB additive scrambler; self-inverse */
static void scramble(uint8_t *inout, int nbytes)
{
    uint16_t s = 0x4a80;
    for (int i = 0; i < nbytes * 8; i++) {
        uint16_t so = (uint16_t)(((s & 0x2) >> 1) ^ (s & 0x1));
        int ib = i / 8, sh = i % 8;
        int bit = ((inout[ib] >> sh) & 1) ^ so;
        inout[ib] = (uint8_t)((inout[ib] & ~(1 << sh)) | (bit << sh));
        s >>= 1;
        s |= (uint16_t)(so << 14);
    }
}

int horus_l2_encode(uint8_t *out, const uint8_t *in, int nbytes)
{
    int ntx = horus_l2_num_tx_bytes(nbytes);
    uint8_t *pout = out;
    int nin = nbytes * 8, ninbit = 0, ningolay = 0, nparity = 0;
    int32_t ingolay = 0, paritybyte = 0, parity;

    if (nbytes > HORUS_L2_MAX_PAYLOAD) return 0;
    *pout++ = '$'; *pout++ = '$';
    memcpy(pout, in, (size_t)nbytes); pout += nbytes;

    while (ninbit < nin) {
        int inbit = (in[ninbit / 8] >> (7 - ninbit % 8)) & 1;
        ninbit++;
        ingolay |= inbit;
        ningolay++;
        if (ningolay % 12) {
            ingolay <<= 1;
        } else {
            parity = horus_golay23_syndrome(ingolay << 11);
            ingolay = 0;
            for (int i = 0; i < 11; i++) {
                paritybyte |= (parity >> (10 - i)) & 1;
                nparity++;
                if (nparity % 8) paritybyte <<= 1;
                else { *pout++ = (uint8_t)paritybyte; paritybyte = 0; }
            }
        }
    }
    if (ningolay % 12) {                                /* final partial codeword (as upstream) */
        ingolay >>= 1;
        parity = horus_golay23_syndrome(ingolay << 12);
        for (int i = 0; i < 11; i++) {
            paritybyte |= (parity >> (10 - i)) & 1;
            nparity++;
            if (nparity % 8) paritybyte <<= 1;
            else { *pout++ = (uint8_t)paritybyte; paritybyte = 0; }
        }
    }
    if (nparity % 8) {
        paritybyte <<= 7 - (nparity % 8);
        *pout++ = (uint8_t)paritybyte;
    }
    interleave(&out[UW_BYTES], ntx - UW_BYTES, 0);
    scramble(&out[UW_BYTES], ntx - UW_BYTES);
    return ntx;
}

int horus_l2_decode(uint8_t *payload, uint8_t *rx, int nbytes)
{
    int ntx = horus_l2_num_tx_bytes(nbytes);
    int nbits = nbytes * 8, ninbit = 0, ingolay = 0, ningolay = 0, nparity = 0;
    int noutbits = 0, outbyte = 0, ncorr = 0;
    uint8_t *pout = payload;

    if (nbytes > HORUS_L2_MAX_PAYLOAD) return 0;
    scramble(&rx[UW_BYTES], ntx - UW_BYTES);
    interleave(&rx[UW_BYTES], ntx - UW_BYTES, 1);

    const uint8_t *pin = rx + UW_BYTES + nbytes;
    int paritybyte = *pin++;

    while (ninbit < nbits) {
        int inbit = (rx[ninbit / 8 + UW_BYTES] >> (7 - ninbit % 8)) & 1;
        ninbit++;
        ingolay |= inbit;
        ningolay++;
        ingolay <<= 1;
        if ((ningolay % 12) == 0) {
            for (int i = 0; i < 11; i++) {
                ingolay |= (paritybyte >> (7 - nparity % 8)) & 1;
                if (i != 10) ingolay <<= 1;
                nparity++;
                if ((nparity % 8) == 0 && pin < rx + ntx) paritybyte = *pin++;
            }
            int cw = horus_golay23_decode(ingolay);
            if (cw != ingolay) ncorr++;
            int outdata = cw >> 11;
            for (int i = 0; i < 12; i++) {
                outbyte |= (outdata >> (11 - i)) & 1;
                noutbits++;
                if (noutbits % 8) outbyte <<= 1;
                else { *pout++ = (uint8_t)outbyte; outbyte = 0; }
            }
            ingolay = 0;
        }
    }
    if (ningolay % 12) {                                /* final partial codeword (as upstream) */
        int parity = 0;
        for (int i = 0; i < 11; i++) {
            parity |= (paritybyte >> (7 - nparity % 8)) & 1;
            if (i != 10) parity <<= 1;
            nparity++;
            /* upstream reads one byte past the parity on the last bit; stay in bounds */
            if ((nparity % 8) == 0 && pin < rx + ntx) paritybyte = *pin++;
        }
        ingolay >>= 1;
        int cw0 = (ingolay << 12) + parity;
        int cw = horus_golay23_decode(cw0);
        if (cw != cw0) ncorr++;
        int outdata = cw >> 11;
        int ntogo = nbits - noutbits;
        for (int i = 0; i < ntogo; i++) {
            outbyte |= (outdata >> (ntogo - i)) & 1;
            noutbits++;
            if (noutbits % 8) outbyte <<= 1;
            else { *pout++ = (uint8_t)outbyte; outbyte = 0; }
        }
    }
    return ncorr;
}

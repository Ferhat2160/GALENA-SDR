/* rds.h — RDS (EN 50067 / IEC 62106) receiver: 57 kHz BPSK subcarrier of the WFM
 * multiplex -> bits -> blocks/groups -> PI, PTY, PS name (0A/0B), RadioText (2A/2B).
 *
 *   MPX (real, 160 kHz, the WFM discriminator output)
 *     -> x e^{-j 2pi 57k t} (exact 160-entry table: 160 samples = 57 cycles)
 *     -> RDSF low-pass /10 -> 16 kHz complex baseband (+-2.4 kHz kept)
 *     -> biphase (Manchester) correlator, 13.47 samples per bit, at three
 *        offsets (early / on time / late) for timing, half-bit slip detector
 *     -> carrier phase loop at the bit rate (decision directed, BPSK)
 *     -> differential decoding -> 26-bit blocks, syndrome check against the
 *        offset words A, B, C, C', D -> groups. A C or D block with exactly one wrong bit is
 *        repaired when the link is otherwise good (A and B never are: they say which station
 *        and which kind of group this is); text from a repaired block is only used once it
 *        has been seen twice alike.
 *
 * Portable C99, no allocation, no platform headers. Not thread safe: the strings
 * may be read by the UI while the ISR updates them (a torn character at worst);
 * `seq` changes whenever PS/RT/PI/PTY change.
 */
#ifndef RDS_H
#define RDS_H

#include <stdint.h>
#include <stddef.h>

#define RDS_FS_IN       160000
#define RDS_DECIM       10                       /* -> 16 kHz complex */
#define RDS_FIR_MAX     48                       /* >= RDSF_TAPS (filters_gen.h) */
#define RDS_RING        32                       /* complex 16 kHz history, power of 2 */
#define RDS_AF_MAX      25                       /* an AF list holds at most 25 frequencies */

typedef struct { float re, im; } rds_cf32;

typedef struct {
    /* --- demodulator --- */
    float    lo_re[160], lo_im[160]; int lo_pos;  /* 57 kHz LO, conj, one period of 160 */
    rds_cf32 fh[2 * RDS_FIR_MAX]; int f_pos, f_phase;
    rds_cf32 ring[RDS_RING]; uint32_t r_pos;
    float    bclk;                                /* bit clock phase, bits */
    float    cph, cfreq;                          /* carrier phase (rad), freq (rad/bit) */
    float    e_on, e_half;                        /* energy on time / half a bit off */
    int      d_prev, slip_hold;
    float    quality;                             /* 0..1: |Re| share of the symbol (lock) */

    /* --- block / group layer --- */
    uint32_t reg;                                 /* last 26 bits, newest in bit 0 */
    uint32_t nbits;                               /* bits received */
    int      synced, blk_pos, bitcnt;
    uint32_t presync_bit; int presync_blk;        /* last valid block seen while hunting */
    uint32_t bad_hist;                            /* 1 = bad block, last 32 blocks */
    uint16_t grp[4]; uint8_t grp_ok[4];

    /* --- decoded data --- */
    uint16_t pi;
    uint8_t  pty, tp, ta, ms;
    char     ps[9];                               /* last complete PS, NUL terminated */
    char     ps_buf[9]; uint8_t ps_mask;
    uint8_t  ps_conf;                             /* PS segments confirmed: received clean, or twice alike when a bit had to be repaired */
    char     rt[65];                              /* last complete RadioText */
    char     rt_buf[65]; uint32_t rt_mask; int rt_ab, rt_len;
    uint32_t rt_conf;                             /* the same for RadioText segments */
    uint32_t groups, blocks_ok, blocks_bad, blocks_fixed, seq;   /* blocks_fixed: C/D blocks saved by the 1-bit repair (also counted in blocks_ok) */

    /* --- more decoded data, for the RDS window (all cleared by rds_reset) --- */
    uint8_t  af[RDS_AF_MAX], naf;                 /* alternative frequencies (0A): FM codes 1..204, unique */
    uint8_t  af_skip;                             /* the next AF code is an LF/MF frequency (after code 250) */
    uint8_t  has_ecc, ecc;                        /* extended country code (1A, variant 0) */
    uint8_t  ct_valid, ct_h, ct_m;                /* clock time (4A): UTC hour/minute ... */
    int8_t   ct_off;                              /* ... local offset in half hours (UTC-5 = -10) */
    int32_t  ct_mjd;                              /* ... and the modified Julian day */
    uint32_t ct_seq;                              /* +1 for every valid 4A group (never reset): the minute just began */
} rds_t;

/* UTC of a 4A clock time (milliseconds since 1970, the start of that minute). MJD 40587 = 1970-01-01. */
static inline int64_t rds_ct_utc_ms(int32_t mjd, int h, int m)
{
    return ((int64_t)(mjd - 40587) * 86400 + h * 3600 + m * 60) * 1000;
}

void rds_init(rds_t *s);
/* Clear the receiver and decoded data, keep the LO table (cheap enough for an ISR). */
void rds_reset(rds_t *s);
/* Feed `n` MPX samples at 160 kHz (deviation units: 1.0 = 75 kHz, any scale works). */
void rds_process(rds_t *s, const float *mpx, size_t n);
/* Bit layer entry (after differential decoding); used by rds_process and tests. */
void rds_push_bit(rds_t *s, int bit);

/* Block check word for 16 data bits and an offset word (encoder helper for tests):
 * returns the 26-bit block, data in bits 25..10. */
uint32_t rds_encode_block(uint16_t data, int offset_index /*0=A 1=B 2=C 3=C' 4=D*/);

/* AF code 1..204 -> frequency in units of 100 kHz: 87.5 MHz + 0.1 MHz * code (code 1 = 87.6 MHz) */
static inline unsigned    rds_af_tenths_mhz(unsigned code) { return 875u + code; }

static inline const char *rds_ps(const rds_t *s)     { return s->ps; }
static inline const char *rds_rt(const rds_t *s)     { return s->rt; }
static inline unsigned    rds_pi(const rds_t *s)     { return s->pi; }
static inline int         rds_synced(const rds_t *s) { return s->synced; }

#endif

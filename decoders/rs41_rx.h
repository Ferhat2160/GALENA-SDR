/* rs41_rx.h — Vaisala RS41 radiosonde decoder (main-loop side).
 *
 * Input: complex int16 baseband at 32 kHz (dsp/sonde_iq.c: the dial frequency at
 * 0 Hz). Chain:
 *   AFC NCO (+-8 kHz pull-in; lag-1 autocorrelation frequency estimator, which
 *   noise does not drag away)  -> channel low-pass (+-6 kHz, 31 taps)
 *   -> FM discriminator (atan2 of z[n] z*[n-1]) -> boxcar matched filter
 *   -> Gardner symbol timing (4800 Bd, linear interpolation) -> sign slicer
 *   -> 64-bit header search, both polarities (so an inverted spectrum or
 *      deviation sense from iq_swap / q_invert is handled automatically)
 *   -> bytes LSB first -> de-whitening (64-byte XOR mask)
 *   -> Reed-Solomon (255,231) t=12 on the two interleaved codewords
 *   -> sub-blocks (id, len, data, CRC-16/CCITT-FALSE) walked by their length
 *   -> 0x79 status (frame no., serial, battery, calibration fragment:
 *      TX frequency, burst-kill settings), 0x7C GPS week/TOW, 0x7B ECEF
 *      position + velocity (-> lat/lon/alt, speed, heading, climb, sats).
 *
 * Frame format, whitening mask, RS and block layout from the public
 * reverse-engineering work (written fresh here, no code copied):
 *   - rs1729/RS (Zilog-) demod/mod/rs41mod.c and ecc/bch_ecc_mod.c (GPL-3)
 *     https://github.com/rs1729/RS
 *   - bazjo/RS41_Decoding  https://github.com/bazjo/RS41_Decoding
 *   - projecthorus/radiosonde_auto_rx (GPL-3)
 *   - Vaisala RS41-SG/SGP datasheet: GFSK, 4800 bit/s, 4.8 kHz p-p deviation.
 *
 * Memory: one heap block of rs41_rx_state_size() bytes (2.7 KB on the host) from
 * rs41_rx_create(); nothing else. CPU: ~400 Cortex-M7 instructions per 32 kHz
 * sample (Unicorn count), ~13 M instr/s in the main loop; RS only per frame.
 * Portable C11, no platform headers. GPLv3.
 */
#ifndef RS41_RX_H
#define RS41_RX_H

#include <stdint.h>
#include <stddef.h>

#define RS41_BAUD        4800
#define RS41_FRAME_STD   320
#define RS41_FRAME_EXT   518

/* crc_ok / crc_bad bits: sub-blocks seen in the frame */
#define RS41_BLK_STATUS  (1u << 0)   /* 0x79 frame no. + serial + calibration */
#define RS41_BLK_PTU     (1u << 1)   /* 0x7A measurements (not decoded) */
#define RS41_BLK_GPSINFO (1u << 2)   /* 0x7C GPS week / TOW / sats */
#define RS41_BLK_GPSRAW  (1u << 3)   /* 0x7D pseudoranges (not decoded) */
#define RS41_BLK_GPSPOS  (1u << 4)   /* 0x7B ECEF position / velocity */
#define RS41_BLK_ZERO    (1u << 5)   /* 0x76 padding */
#define RS41_BLK_AUX     (1u << 6)   /* 0x7E XDATA (ozone etc., not decoded) */
#define RS41_BLK_CRYPT   (1u << 7)   /* 0x80 encrypted (RS41-SGM military): no position */
#define RS41_BLK_OTHER   (1u << 8)

typedef struct {
    /* identity */
    char     serial[9];          /* e.g. "T1234567", "" until a good 0x79 block */
    uint16_t frame;              /* frame counter (1 per second) */
    uint8_t  have_status;        /* serial + frame valid (0x79 CRC ok) */
    float    batt_v;             /* battery voltage, V */

    /* GPS (have_pos = 0x7B CRC ok and altitude plausible) */
    uint8_t  have_pos;
    double   lat, lon;           /* degrees, WGS84 */
    float    alt_m;              /* ellipsoid height, m */
    float    vel_h;              /* horizontal speed, m/s */
    float    heading;            /* degrees true, 0..360 */
    float    climb;              /* vertical speed, m/s (+ up) */
    uint8_t  sats;               /* satellites used in the fix */
    uint8_t  have_time;
    uint16_t gps_week;
    uint32_t gps_tow_ms;
    uint8_t  utc_h, utc_m, utc_s; /* from TOW, 18 leap seconds */

    /* calibration-fragment data (kept across frames of the same serial; 0 = not yet) */
    uint32_t tx_freq_khz;        /* the sonde's programmed frequency (fragment 0x00) */
    int8_t   burstkill;          /* -1 unknown, 0 off, 1 on (fragment 0x02) */
    uint16_t killtimer_s;        /* 0xFFFF = none/unknown (fragment 0x02) */
    uint16_t bursttimer_s;       /* 0 = unknown (fragment 0x31) */
    uint16_t countdown_s;        /* 0xFFFF = none/unknown (fragment 0x32) */
    uint8_t  calib_frag;         /* this frame's fragment index 0..50 */
    uint8_t  calib_have;         /* fragments seen so far (count of 51) */

    /* frame quality */
    uint16_t len;                /* 320 standard, 518 with XDATA */
    int8_t   rs_errors[2];       /* bytes corrected per codeword, -1 = uncorrectable */
    uint8_t  rs_ok;              /* both codewords decoded */
    uint16_t crc_ok, crc_bad;    /* RS41_BLK_* */
    uint8_t  inverted;           /* frame found with inverted bit polarity */
    float    snr_db;             /* eye SNR: mean^2 / variance of |symbol| */
    float    freq_offset_hz;     /* AFC: signal is this far above the dial */
    float    level_dbfs;         /* input channel power, dBFS of the int16 input */
} rs41_frame_t;

typedef void (*rs41_cb_t)(const rs41_frame_t *f, void *user);

typedef struct rs41_rx rs41_rx_t;

typedef struct {
    uint32_t syncs;              /* headers found */
    uint32_t frames_ok;          /* RS ok (or every present block CRC ok) */
    uint32_t frames_bad;         /* RS failed and some CRC bad */
    uint32_t rs_corrected;       /* bytes corrected, total */
    uint32_t samples;
} rs41_stats_t;

/* fs_hz: input rate (SONDE_IQ_FS_OUT = 32000 recommended; 24..64 kHz work).
 * Returns NULL if out of memory. The callback runs inside rs41_rx_process(). */
rs41_rx_t *rs41_rx_create(float fs_hz, rs41_cb_t cb, void *user);
void   rs41_rx_destroy(rs41_rx_t *rx);
void   rs41_rx_reset(rs41_rx_t *rx);       /* restart acquisition (e.g. after retune) */
size_t rs41_rx_state_size(void);

/* n complex samples, interleaved re,im int16. */
void   rs41_rx_process(rs41_rx_t *rx, const int16_t *iq, size_t n);

/* AFC estimate: Hz the signal sits above the dial (UI: show it / offer to retune). */
float  rs41_rx_freq_offset_hz(const rs41_rx_t *rx);
/* 1 while frames decode (a good frame in the last 3 s). */
int    rs41_rx_locked(const rs41_rx_t *rx);
void   rs41_rx_get_stats(const rs41_rx_t *rx, rs41_stats_t *st);

/* Exposed for tests: Reed-Solomon (255,231) over GF(2^8) poly 0x11D, roots
 * alpha^0..alpha^23. cw[i] = coefficient of x^i, cw[0..23] parity.
 * valid[i] (may be NULL) marks positions that may hold an error (shortened code).
 * Returns the number of corrected symbols, or -1 if uncorrectable. */
int    rs41_rs_decode(uint8_t cw[255], const uint8_t *valid);
void   rs41_rs_encode(uint8_t cw[255]);      /* fills cw[0..23] from cw[24..254] */
uint16_t rs41_crc16(const uint8_t *p, size_t n);
extern const uint8_t rs41_whitening[64];

#endif

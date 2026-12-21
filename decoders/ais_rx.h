/* ais_rx.h — marine AIS receiver (one instance per channel, main-loop side).
 *
 * Input: complex int16 baseband at 32 kHz with the AIS channel at 0 Hz
 * (dsp/sonde_iq.c; for AIS the dial sits on 162.000 MHz and two sonde_iq taps
 * shift 161.975 MHz (channel A) and 162.025 MHz (channel B) to 0 Hz).
 * Chain, per channel:
 *   channel low-pass (Kaiser, 19 taps, -6 dB at 6.5 kHz)
 *   -> FM discriminator (atan2 of z[n] z*[n-1]) accumulated into a wrapping
 *      fixed-point phase ring
 *   -> symbol integrate-and-dump: y(t) = phase(t) - phase(t - T), read with
 *      linear interpolation at any fractional time (T = 3.33 samples), wrapped
 *      to +-pi (= 1-symbol differential detection: FM clicks cancel)
 *   -> timing: brute force, no loop. AIS_LANES (6) independent receivers sample
 *      y at phases k T/6; each runs its own slicers, NRZI, HDLC and CRC. The
 *      CRC is the arbiter; the same frame from several lanes is reported once.
 *      A packet is at most ~1250 symbols, so +-100 ppm of clock error moves the
 *      sampling phase by < 0.13 T: no tracking needed.
 *   -> frequency offset: the mean discriminator over 24 symbols ending 8
 *      symbols back (the 24-bit training sequence 0101... NRZI-encodes to a
 *      balanced ++--++-- pattern). A hunt slicer uses it continuously and looks
 *      for training + start flag (the 16 training bits before the flag re-sliced
 *      with the offset at the flag, <= 2 wrong). There the lane opens a frame
 *      context that keeps that offset for the whole frame (data are not
 *      whitened: a running mean would be biased). Two contexts per lane, so a
 *      noise "frame" in progress cannot hide a real start, nor a false start a
 *      frame in progress. Tolerates +-1.5 kHz (host-tested).
 *   -> frame context: symbol signs stored; at the end flag: NRZI, de-stuffing,
 *      CRC-16/X.25 over the HDLC octets. On a CRC failure with at most 4
 *      near-zero symbols, each of the 4 least reliable symbols is flipped in
 *      turn (single-symbol soft correction, ~+1 dB).
 *   -> checks: whole number of octets, type 1..27 with a length in that type's
 *      range, duplicate (other lane) suppression.
 *   -> message bits (each octet bit-reversed: the air sends LSB first, the ITU
 *      fields are MSB first) -> ais_parse() -> NMEA !AIVDM sentence(s).
 *
 * Host test (host/test_ais.c, two channels through two sonde_iq taps, random
 * +-1 kHz offsets, +-50 ppm): 50 % of packets at Eb/N0 11 dB, 90 % at 13 dB,
 * 100 % from 16 dB; no false messages in 10 min of noise per channel, nor in
 * any of the weak-signal runs.
 *
 * Sources: ITU-R M.1371 (GMSK BT 0.4, 9600 Bd, NRZI, HDLC, CRC-16), field
 * layouts from Eric S. Raymond's "AIVDM/AIVDO protocol decoding" (gpsd, v1.58),
 * parser tests against pyais' published decodes. Written fresh, no code copied.
 * On-air bit order (octets LSB first, message bits MSB first after reversal)
 * follows the common open decoders' convention: not yet verified on air.
 *
 * Memory: one heap block of ais_rx_state_size() bytes (5.4 KB on the M7) per
 * channel from ais_rx_create(); nothing else (no tables, no statics). The
 * callback gets a message that lives in that block.
 * CPU (host/ais_m7, Unicorn count, one channel at ~100 % slot load):
 * ~550 Cortex-M7 instructions per 32 kHz sample = 17.6 M instr/s, 3.7 % of
 * 480 MHz at CPI 1; largest 512-sample call 0.41 M instr (0.85 ms).
 * Portable C11, no platform headers. GPLv3 (Malahit-DSP open firmware).
 */
#ifndef AIS_RX_H
#define AIS_RX_H

#include <stdint.h>
#include <stddef.h>

#define AIS_BAUD        9600
#define AIS_MAX_BITS    1008                  /* longest payload we accept (5 slots) */
#define AIS_MAX_BYTES   (AIS_MAX_BITS / 8)
#define AIS_NMEA_MAX    3                     /* fragments for 1008 bits (60 chars each) */
#define AIS_NMEA_LEN    83                    /* 82 chars incl. CR LF; we store no CR LF */

typedef struct {
    char     channel;            /* 'A' / 'B' (as given to create / the parser) */
    uint8_t  type;               /* 1..27 */
    uint8_t  repeat;
    uint32_t mmsi;

    /* position (types 1/2/3, 4, 18, 19, 21, 27); have_pos = lat/lon valid */
    uint8_t  have_pos;
    uint8_t  pos_accuracy;       /* 1 = high (< 10 m) */
    double   lat, lon;           /* degrees, + north / + east */
    int8_t   nav_status;         /* 0..15 (1/2/3, 27), -1 = not in this message */
    float    sog_kn;             /* speed over ground, knots; -1 = n/a */
    float    cog;                /* course over ground, degrees; -1 = n/a */
    int16_t  heading;            /* true heading 0..359; -1 = n/a */
    uint8_t  have_rot;           /* rate of turn given (1/2/3) */
    int8_t   rot_raw;            /* ROT_AIS as sent (-128 = n/a) */
    float    rot_dpm;            /* degrees per minute (+ = right); +-127 raw -> +-720 */
    uint8_t  second;             /* UTC second of the report (60 = n/a) */

    /* type 4 base station UTC (year 0 = n/a) */
    uint16_t year;
    uint8_t  month, day, hour, minute;

    /* static data (5, 19, 21, 24); strings NUL-terminated, '@' / space trimmed */
    uint32_t imo;
    char     callsign[8];
    char     name[35];           /* 20 chars; type 21 appends the name extension (<= 14) */
    char     destination[21];    /* (text: trailing '@' / spaces and leading spaces trimmed) */
    char     vendor[4];          /* type 24 B */
    uint8_t  ship_type;          /* 0 = n/a */
    uint16_t to_bow, to_stern;   /* metres */
    uint8_t  to_port, to_starboard;
    uint32_t mothership_mmsi;    /* type 24 B from an auxiliary craft (98xxxxxxx) */
    float    draught_m;
    uint8_t  eta_month, eta_day, eta_hour, eta_minute;
    uint8_t  epfd;
    uint8_t  part;               /* type 24: 0 = A, 1 = B */
    uint8_t  aid_type, virtual_aid, off_position;   /* type 21 */

    /* raw payload: bit i of the message = bits[i / 8] bit (7 - i % 8) */
    uint16_t nbits;
    uint8_t  bits[AIS_MAX_BYTES];

    /* NMEA 0183 !AIVDM sentence(s), without CR LF */
    uint8_t  n_nmea;
    char     nmea[AIS_NMEA_MAX][AIS_NMEA_LEN];

    /* reception (0 when parsed from NMEA) */
    float    level_dbfs;         /* input power near the end of the frame, dBFS */
    float    snr_db;             /* channel power over its noise floor (~13 kHz bandwidth) */
    float    freq_offset_hz;     /* signal this far above the channel centre */
    uint8_t  lane;               /* sampling phase that decoded it first */
    uint8_t  corrected;          /* 0, or 1 / 2 symbols flipped to pass the CRC */
} ais_msg_t;

typedef void (*ais_cb_t)(const ais_msg_t *m, void *user);

typedef struct ais_rx ais_rx_t;

typedef struct {
    uint32_t flags;              /* start flags found (all lanes; mostly noise) */
    uint32_t frames_ok;          /* messages reported */
    uint32_t crc_fail;           /* frames (>= 56 bits) failing the CRC, retries included */
    uint32_t rejected;           /* CRC ok but type / length implausible */
    uint32_t duplicates;         /* same frame from another lane, suppressed */
    uint32_t corrected;          /* reported after flipping weak symbols */
    uint32_t samples;
} ais_stats_t;

/* fs_hz: input rate (SONDE_IQ_FS_OUT = 32000; 24..48 kHz work). channel: 'A' or
 * 'B' (any character: goes into the NMEA channel field). NULL if out of memory.
 * The callback runs inside ais_rx_process(). */
ais_rx_t *ais_rx_create(float fs_hz, char channel, ais_cb_t cb, void *user);
void   ais_rx_destroy(ais_rx_t *rx);
void   ais_rx_reset(ais_rx_t *rx);
size_t ais_rx_state_size(void);

/* n complex samples, interleaved re,im int16 (any n; 512 per call is typical). */
void   ais_rx_process(ais_rx_t *rx, const int16_t *iq, size_t n);
void   ais_rx_get_stats(const ais_rx_t *rx, ais_stats_t *st);

/* ---- message layer (also usable on NMEA input; exposed for tests) ---- */

/* Parse nbits message bits (MSB-first packed, as ais_msg_t.bits) into m: fills
 * every field, m->bits/nbits and the NMEA sentences (sequence id seq_id 0..9,
 * used only when more than one fragment is needed). Returns 1 if the type is
 * known and long enough for its fields, 0 otherwise (type and MMSI still set
 * when nbits >= 38). */
int    ais_parse(const uint8_t *bits, int nbits, char channel, int seq_id, ais_msg_t *m);
/* Armour bits into !AIVDM sentences (60 payload chars per fragment). Returns the
 * number of sentences written (0 if nbits is out of range). */
int    ais_nmea_build(const uint8_t *bits, int nbits, char channel, int seq_id,
                      char out[AIS_NMEA_MAX][AIS_NMEA_LEN]);
/* Un-armour a payload string (len chars, fill bits) into MSB-first packed bits
 * (zeroing maxbytes first). Returns nbits, or -1 on a bad character / too long. */
int    ais_nmea_dearmour(const char *payload, int len, int fill, uint8_t *bits, int maxbytes);
/* NMEA checksum: XOR of the characters between '!' (or '$') and '*'. */
uint8_t ais_nmea_checksum(const char *s);
/* CRC-16/X.25 (reflected 0x1021, init and xorout 0xFFFF) over HDLC octets as sent
 * (bit 0 first); check value "123456789" -> 0x906E. The FCS goes out low byte first. */
uint16_t ais_crc16(const uint8_t *p, size_t n);

#endif

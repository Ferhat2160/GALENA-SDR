/* horus_rx.h — Project Horus high-altitude-balloon telemetry decoder.
 *
 * Decodes, from demodulated real USB audio (16 kHz float, nominal +-1, the
 * same s_dring feed as the other decoders):
 *   - Horus Binary v1 (22-byte payload) and v2 (32-byte payload): 4FSK,
 *     100 Bd by default, any tone spacing (RS41ng / horus payloads: 270 Hz),
 *     '$$' unique word, Golay (23,12) FEC, interleaver, scrambler, CRC16;
 *   - UKHAS ASCII RTTY: "$$CALL,seq,hh:mm:ss,lat,lon,alt,...*CRC16" sentences,
 *     2FSK 7N1 / 7N2 / 8N2, 100 Bd by default (50..600), any shift.
 * Modem and protocol are a port of horusdemodlib (David Rowe, Mark Jessop et
 * al., LGPL-2.1 -> GPLv3): decoders/horus_fsk.c (codec2 FSK demod with tone
 * estimation) and decoders/horus_l2.c (FEC/interleaver/scrambler/CRC).
 *
 * Tones may sit anywhere in fmin_hz..fmax_hz (default 100..3000 Hz of audio);
 * the estimator follows drift. USB reception: higher tone = higher symbol / RTTY
 * mark (as horusdemodlib); no LSB / reversed polarity.
 *
 * Mode AUTO runs the 4FSK (binary) and 2FSK (RTTY) demodulators in parallel
 * on the same audio; the RTTY bit stream is searched for every enabled
 * framing (7N1/7N2/8N2) at once. Only packets that pass their CRC are
 * reported (plus, with report_bad_crc, RTTY sentences whose CRC fails).
 *
 * Memory (malloc'd in horus_rx_create, freed in horus_rx_destroy; exact figure
 * from horus_rx_mem_bytes()): AUTO at 100 Bd 86.6 KB, BINARY 76.5 KB, RTTY
 * 70.6 KB. Of that: 32 KB float audio ring (8 kHz, ~1 s), 22.8 KB shared
 * 1024-point real FFT work area, per demodulator 2 KB spectrum + M x 3.3 KB
 * block integrators + 1.4 KB state/tone history, bit buffers 0.8 / 1.5 KB.
 * Nothing else (no static state); the Golay table is const (flash, 8 KB).
 *
 * CPU (AUTO, 100 Bd; Cortex-M7 instruction count in Unicorn, `make -C host
 * horus_m7`): 5.6 M instructions per second of audio (~1.2 % of 480 MHz at
 * CPI 1); the largest single horus_rx_push(1024 samples) call is 2.0 M
 * instructions (~4 ms at CPI 1, ~6 ms at CPI 1.5). Work is done in frames of
 * ~0.5 s per demodulator; push() takes the input in 1024-sample pieces and
 * runs at most two frames per demodulator per piece.
 */
#ifndef HORUS_RX_H
#define HORUS_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    HORUS_RX_AUTO = 0,                   /* binary + RTTY in parallel (default) */
    HORUS_RX_BINARY,                     /* Horus Binary v1/v2 only */
    HORUS_RX_RTTY,                       /* UKHAS RTTY only */
} horus_rx_mode_t;

typedef enum {
    HORUS_FMT_V1 = 1,                    /* Horus Binary v1, 22-byte payload */
    HORUS_FMT_V2 = 2,                    /* Horus Binary v2, 32-byte payload */
    HORUS_FMT_RTTY = 3,                  /* UKHAS ASCII sentence */
} horus_fmt_t;

#define HORUS_RTTY_7N1 0x01
#define HORUS_RTTY_7N2 0x02
#define HORUS_RTTY_8N2 0x04

typedef struct {
    int   sample_rate;                   /* input rate: 16000 (default) or 8000 */
    horus_rx_mode_t mode;                /* default HORUS_RX_AUTO */
    int   binary_baud;                   /* 100 (50..600) */
    int   binary_spacing_hz;             /* 0 = unknown: peak tone estimator (horusdemodlib
                                            default); > 0 (e.g. 270): mask estimator */
    int   rtty_baud;                     /* 100 (50..600) */
    int   rtty_shift_hz;                 /* 0 = unknown (peak estimator); > 0 mask estimator */
    uint8_t rtty_framing;                /* HORUS_RTTY_* mask; default 7N2 | 8N2 | 7N1 */
    int   fmin_hz, fmax_hz;              /* tone search range, default 100..3000 Hz */
    float center_ref_hz;                 /* foff_hz reference, default 1500 Hz */
    bool  report_bad_crc;                /* also report RTTY sentences failing the CRC */
} horus_rx_cfg_t;

typedef struct {
    horus_fmt_t fmt;
    bool     crc_ok;
    uint16_t payload_id;                 /* v1/v2 numeric ID; 0 for RTTY */
    char     callsign[24];               /* v1/v2: from the built-in ID table ("" if not
                                            listed); RTTY: sentence field 0 */
    uint32_t seq;                        /* sequence number / sentence id */
    int8_t   hour, min, sec;             /* UTC from the payload; -1 if unknown */
    double   lat, lon;                   /* degrees; NAN if unknown */
    float    alt_m;                      /* NAN if unknown */
    float    speed_kmh;                  /* NAN if unknown (RTTY: not parsed) */
    int      sats;                       /* -1 if unknown */
    float    temp_c;                     /* NAN if unknown */
    float    batt_v;                     /* NAN if unknown */
    float    snr_db;                     /* modem SNR estimate in 3 kHz (horusdemodlib scale) */
    int      n_tones;                    /* 4 (binary) or 2 (RTTY) */
    float    tone_hz[4];                 /* measured audio tone frequencies, ascending */
    float    center_hz;                  /* mean of the tones */
    float    spacing_hz;                 /* mean tone spacing / RTTY shift */
    float    foff_hz;                    /* center_hz - cfg.center_ref_hz */
    int      baud;
    int      fec_corrected;              /* binary: Golay codewords corrected */
    char     text[128];                  /* RTTY: sentence after the '$$' up to the CRC;
                                            binary: payload as hex */
} horus_rx_packet_t;

typedef struct {
    bool     bin_on, rtty_on;            /* demodulators running */
    float    bin_snr_db, rtty_snr_db;    /* SNR in 3 kHz (meaningful while a signal is present) */
    float    bin_tone_hz[4], rtty_tone_hz[2];
    uint32_t packets, crc_fail, uw_hits;
    uint32_t frames;
    size_t   mem_bytes;
} horus_rx_status_t;

typedef void (*horus_rx_cb)(const horus_rx_packet_t *pkt, void *user);

typedef struct horus_rx horus_rx_t;

void        horus_rx_default_cfg(horus_rx_cfg_t *cfg);
/* Allocates everything (NULL on bad cfg / out of memory). */
horus_rx_t *horus_rx_create(const horus_rx_cfg_t *cfg, horus_rx_cb cb, void *user);
void        horus_rx_destroy(horus_rx_t *h);
void        horus_rx_reset(horus_rx_t *h);  /* e.g. after retuning */
/* Push n audio samples (cfg.sample_rate). Calls cb from inside. */
void        horus_rx_push(horus_rx_t *h, const float *x, size_t n);
void        horus_rx_get_status(const horus_rx_t *h, horus_rx_status_t *st);
/* Bytes horus_rx_create would allocate for cfg (whole decoder). */
size_t      horus_rx_mem_bytes(const horus_rx_cfg_t *cfg);
/* Callsign for a Horus Binary payload ID (built-in table of the AU/ZL and Horus
 * IDs from horusdemodlib payload_id_list.txt), or NULL. */
const char *horus_payload_callsign(uint16_t id);

#endif

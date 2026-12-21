/* aprs_rx.h — APRS / AX.25 packet decoder (Bell 202 AFSK, 1200 Bd).
 *
 * Input: real audio, 16 kHz float, nominal +-1, from the NFM demodulator
 * (dsp/rx_chain.c RX_MODE_NFM: discriminator -> 750 us de-emphasis -> 3 kHz
 * low-pass). Any input level works (every slicer decision is a sign; the
 * normalised slicer has its own AGC).
 *
 * Chain (decoders/aprs_rx.c):
 *   audio -> 2nd-order high-pass at 720 Hz (removes the DC an FM carrier offset
 *            leaves in the discriminator output: unfiltered it leaks into the
 *            short correlators as much as the tones themselves)
 *         -> two complex correlators (mark 1200 Hz, space 2200 Hz), each a
 *            Hann-windowed 1.4-bit (19-tap) FIR of the real input (no mixer)
 *         -> tone amplitudes |M|, |S|
 *         -> N slicers (default 9), one decision signal each:
 *              slicer 0      : AGC-normalised  mn - sn  (fast-attack/slow-decay
 *                              peak/valley trackers per tone, as Dire Wolf)
 *              slicers 1..N-1: |M| - g * |S|, g log-spaced 0.5 .. 4
 *            (the gains cover the tone tilt of flat and pre-emphasised
 *            transmitters seen through the 750 us de-emphasis: a flat
 *            transmitter arrives with space ~5 dB under mark)
 *         -> per slicer: bit clock PLL (32-bit phase accumulator, nudged at
 *            every zero crossing, inertia 0.5 searching / 0.74 in a frame),
 *            NRZI decode, HDLC (0x7E flags, abort on 7 ones, bit unstuffing,
 *            byte alignment check)
 *         -> FCS CRC-16/X.25 (residue 0xF0B8) -> AX.25 address sanity
 *         -> duplicate suppression (the same frame from several slicers within
 *            30 ms is reported once, by the first slicer to finish)
 *         -> FCS repair ("fix bits") when no slicer got the frame: up to 4
 *            distinct bad copies (different slicers) are kept for 40 ms; with
 *            >= 3 a bitwise majority vote is CRC-checked; each copy is searched
 *            for one demodulator symbol error (two adjacent decoded bits; the
 *            CRC syndrome finds it in one pass over the bits) and the repair
 *            is trusted only when two different copies repair to the same
 *            frame (fix_aggressive: one copy is enough). Repaired frames must
 *            also pass a strict APRS sanity check.
 *         -> AX.25 + APRS parser (decoders/aprs_parse.c), callback.
 * Design after Dire Wolf (WB2OSZ, GPL-2+, "A" profile + multiple slicers +
 * FIX_BITS); written fresh, no code copied. APRS formats: APRS Protocol
 * Reference 1.0.1 (APRS101.pdf) + the 1.1 addendum (Mic-E altitude). Mark,
 * space and baud are configurable (e.g. 300 Bd HF packet 1600/1800 Hz from USB
 * audio) but only 1200 Bd is tested.
 *
 * Performance (host/test_aprs.c, through the real dsp/rx_chain.c NFM path,
 * 0..6 kHz channel, +-3 kHz deviation, 70-130 byte frames): 90 % of packets at
 * C/N0 50 dB-Hz (CNR 9 dB in 12.5 kHz), 100 % from 52 dB-Hz, flat, 75 us and
 * 750 us transmitter pre-emphasis alike (the FM threshold sets the cliff; the
 * demodulator variants tried differ by < 0.5 dB). Zero reports in 10 minutes
 * of receiver noise. FCS repair: default +2..4 % decodes at the threshold and no
 * wrong frames seen; aggressive +~0.5 dB, but about 1 wrong frame per 100
 * repairs in a 9000-packet threshold run, so it is off by default.
 *
 * Memory (malloc'd in aprs_rx_create, freed in aprs_rx_destroy; exact figure
 * from aprs_rx_mem_bytes()): 5.8 KB with the default cfg (9 slicers x 0.36 KB
 * frame buffers, 4 x 0.34 KB repair copies, 0.6 KB packet record, 0.5 KB
 * correlator taps/history). No static state; < 0.5 KB of stack (repair vote buffer).
 *
 * CPU (Cortex-M7 instruction count in Unicorn, `make -C host aprs_m7`, 26 s of
 * packets in NFM noise): 9.5 M instructions per second of audio (2.0 % of
 * 480 MHz at CPI 1, ~3 % at CPI 1.5); largest aprs_rx_push(1024) 0.64 M
 * instructions (1.3 ms). Work is per sample; no bursts beyond the per-frame
 * parse/repair (< 0.1 M instructions).
 */
#ifndef APRS_RX_H
#define APRS_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define APRS_MAX_FRAME   340      /* AX.25 frame without FCS: 10 addresses + ctl/pid + 256 info */
#define APRS_MAX_SLICERS 12

typedef enum {
    APRS_T_NONE = 0,            /* not parsed / unknown data type identifier */
    APRS_T_POSITION,            /* ! = / @ (with or without timestamp, compressed or not) */
    APRS_T_MICE,                /* ` ' Mic-E */
    APRS_T_STATUS,              /* > */
    APRS_T_MESSAGE,             /* : (also bulletins, acks, telemetry definitions) */
    APRS_T_OBJECT,              /* ; */
    APRS_T_ITEM,                /* ) */
    APRS_T_WEATHER,             /* _ positionless weather (not decoded further) */
    APRS_T_TELEMETRY,           /* T#  (not decoded further) */
    APRS_T_NMEA,                /* $   raw NMEA (not decoded further) */
    APRS_T_THIRDPARTY,          /* }   third-party (not decoded further) */
    APRS_T_OTHER,               /* any other APRS data type */
    APRS_T_AX25,                /* valid AX.25 frame that is not a UI/PID F0 frame */
} aprs_type_t;

typedef struct {
    /* AX.25 */
    char     src[10];           /* "VK3TR-9" */
    char     dest[10];          /* "APRS", Mic-E: encoded latitude "S7PVQ0" */
    char     path[90];          /* "WIDE1-1,VK3RMD*,WIDE2-1" ('*' after the last repeated digi) */
    uint8_t  n_digis;
    uint8_t  ctl, pid;
    /* APRS */
    aprs_type_t type;
    char     dti;               /* data type identifier (first info byte), 0 if none */
    char     sym_table;         /* '/', '\\' or overlay char; 0 if none */
    char     sym_code;
    bool     have_pos;
    bool     compressed;        /* position came from a compressed / Mic-E field */
    bool     messaging;         /* '=' / '@': station accepts messages */
    bool     killed;            /* object/item killed ('_') */
    uint8_t  ambiguity;         /* position ambiguity digits (0..4); lat/lon = box centre */
    double   lat, lon;          /* degrees, +N +E (NAN if !have_pos) */
    float    alt_m;             /* NAN if absent (/A=, compressed cs, Mic-E "xxx}") */
    float    speed_kmh;         /* NAN if absent */
    float    course_deg;        /* NAN if absent (0 = unknown per spec, 360 = north) */
    char     timestamp[8];      /* "092345z" / "234517h" / "" */
    char     name[10];          /* object / item name, message addressee (trailing spaces trimmed) */
    const char *mice_msg;       /* Mic-E message ("En Route", "Custom-3", ...), NULL if not Mic-E */
    char     comment[65];       /* comment / status / message text (truncated) */
    char     info[129];         /* raw info field, non-printables as '.' (truncated) */
    uint16_t info_len;          /* full info length */
    char     monitor[101];      /* "VK3TR-9>APRS,WIDE1-1:!3750.00S/14500.00E>hi" (truncated;
                                   non-printables as <0xNN>) */
    /* modem */
    uint8_t  slicer;            /* slicer that decoded it (0 = AGC-normalised) */
    uint8_t  fixed_bits;        /* 0, or the number of bits flipped by the FCS repair */
    uint16_t fcs;
    uint16_t frame_len;         /* AX.25 bytes without FCS */
} aprs_packet_t;

typedef struct {
    int   sample_rate;          /* 16000 (8000..48000) */
    int   baud;                 /* 1200 */
    float mark_hz, space_hz;    /* 1200 / 2200 */
    int   n_slicers;            /* 9 (1..APRS_MAX_SLICERS); 1 = normalised slicer only */
    float corr_bits;            /* correlator window, bit times: 1.4 */
    bool  fix_bits;             /* FCS repair by agreement / vote of slicer copies (true) */
    bool  fix_aggressive;       /* also trust a one-symbol repair seen in a single copy
                                   (false; ~+0.3 dB, but ~1 wrong frame per 100 repairs) */
    bool  report_ax25;          /* also report valid non-APRS AX.25 frames (false) */
} aprs_rx_cfg_t;

typedef struct {
    uint32_t frames_ok;         /* reported, FCS good */
    uint32_t frames_fixed;      /* reported after FCS repair */
    uint32_t frames_dup;        /* suppressed duplicates (other slicers) */
    uint32_t fcs_fail;          /* closed frames (>= 17 bytes, aligned) with a bad FCS */
    uint32_t fix_rejected;      /* repairs found but refused by the sanity check */
    uint32_t bad_addr;          /* FCS good but AX.25 address field invalid */
    uint32_t slicer_hits[APRS_MAX_SLICERS];  /* first-to-decode count per slicer */
    bool     dcd;               /* some slicer is inside a frame right now */
    size_t   mem_bytes;
} aprs_rx_status_t;

typedef void (*aprs_rx_cb)(const aprs_packet_t *pkt, void *user);
typedef struct aprs_rx aprs_rx_t;

void       aprs_rx_default_cfg(aprs_rx_cfg_t *cfg);
/* Allocates everything (NULL on bad cfg / out of memory). cfg NULL = defaults. */
aprs_rx_t *aprs_rx_create(const aprs_rx_cfg_t *cfg, aprs_rx_cb cb, void *user);
void       aprs_rx_destroy(aprs_rx_t *rx);
void       aprs_rx_reset(aprs_rx_t *rx);              /* e.g. after retuning */
/* Push n audio samples (cfg.sample_rate). Calls cb from inside. */
void       aprs_rx_push(aprs_rx_t *rx, const float *x, size_t n);
void       aprs_rx_get_status(const aprs_rx_t *rx, aprs_rx_status_t *st);
size_t     aprs_rx_mem_bytes(const aprs_rx_cfg_t *cfg);

/* --- frame layer, also used by the tests (decoders/aprs_parse.c) --- */
/* CRC-16/X.25 (init 0xFFFF, reflected 0x8408, xorout 0xFFFF): the FCS value. */
uint16_t   aprs_crc16(const uint8_t *p, size_t n);
/* AX.25 address field sanity: 2..10 addresses, A-Z/0-9 callsigns, space padded. */
bool       aprs_ax25_addr_ok(const uint8_t *f, size_t n);
/* Strict APRS sanity (used to accept repaired frames): addresses ok, UI/F0,
 * info printable (or Mic-E bytes 0x1C..0x7F). */
bool       aprs_frame_sane(const uint8_t *f, size_t n);
/* Parse an AX.25 frame (without FCS). Returns false if the address field is
 * invalid (pkt then has only partial content). Fills every field except the
 * modem ones (slicer, fixed_bits, fcs). */
bool       aprs_parse_frame(const uint8_t *f, size_t n, aprs_packet_t *pkt);
/* Parse just an APRS information field (dest is needed for Mic-E). */
void       aprs_parse_info(const char *dest, const uint8_t *info, size_t n, aprs_packet_t *pkt);

#endif

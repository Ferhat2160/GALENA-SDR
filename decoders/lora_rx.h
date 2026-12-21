/* lora_rx.h — LoRa (CSS) receiver PHY for the 160 kHz complex IQ stream.
 *
 * Input: complex int16 (interleaved re,im) at 160 kHz, e.g. dsp/wide_iq.c.
 * The NAU88C22's decimation filter leaves an alias-free band of about
 * +-72.6 kHz (0.4535 Fs) around the tuner LO: a 125 kHz LoRa channel fits, a
 * 250 kHz one does not. The receiver still decodes BW 250: a chirp only
 * occupies its instantaneous frequency, so every symbol is seen while it sweeps
 * through the passband (145/250 = 58 % of the symbol). Dechirp + FFT of the
 * band-limited symbol is still the matched filter of each symbol hypothesis
 * (the template's out-of-band part meets no signal and no noise); the cost is
 * the missing 42 % of the energy (-2.4 dB) and the loss of orthogonality
 * between neighbouring symbols (the dechirped tone is only 0.58 N long, so the
 * +-1 bins carry -5.5 dB of the peak). Soft-decision decoding (per-bit LLRs from
 * the FFT magnitudes, ML decode of each Hamming codeword) recovers most of the
 * +-1-bin errors, which Gray mapping turns into single-bit errors. Measured
 * penalty vs. the same decoder on a channel that fits: see host/test_mesh.c.
 *
 * Chain: (NCO to the passband centre) -> polyphase rational resampler
 * 160 kHz -> BW (25/16, 25/32, 25/64; Kaiser low-pass designed for the codec
 * band and the channel) -> symbol windows of N = 2^SF samples at fs = BW ->
 * preamble detection (equal dechirped peak in `detect_run` consecutive windows)
 * -> time alignment -> sync word (two network-ID symbols, nibble x 8) -> the
 * 2.25 down-chirp SFD (up and down dechirp of each window) -> CFO + STO
 * (integer and fractional: up-chirps give CFO-STO, down-chirps CFO+STO) and the
 * timing drift (least-squares slope of the preamble peak) -> per symbol:
 * dechirp with the tracked offset, FFT, per-bit LLRs (-1 offset convention,
 * Gray, /4 for the header and LDRO) -> diagonal deinterleaver -> soft Hamming
 * (4,5..8) -> explicit header (CR 4/8, SF-2, checksum) -> dewhitening -> CRC-16.
 * A decision-directed 2nd-order loop tracks the residual frequency/timing
 * (sample-clock offsets of tens of ppm move a SF12 symbol by ~1 bin in 6
 * symbols), with whole-sample window slips.
 *
 * Bit-level conventions follow the public reverse engineering (Tapparel et al.,
 * "Towards an SDR implementation of LoRa", EPFL gr-lora_sdr; rpp0/gr-lora;
 * M. Knight); the code is new. Not verified on air yet (see the report in
 * host/test_mesh.c for what was simulated).
 *
 * CFO pull-in: |CFO| < BW/4 after the known channel offset (cfg.chan_hz) is
 * removed (62 kHz at BW 250, 31 kHz at BW 125, 15.6 kHz at BW 62.5).
 *
 * Memory: everything malloc'd in lora_rx_create (lora_rx_mem_bytes()): FFT
 * plan N complex, two N-complex work buffers, a sample ring of N+64 complex,
 * the N-entry dechirp table (complex) and the resampler taps.
 * LongFast (SF11) 88.6 KB, LongSlow (SF12) 171 KB.
 * Portable C11, no platform headers. FFT = kiss_fft (third_party/ft8_lib/fft),
 * or a platform FFT through lora_rx_set_fft() (e.g. CMSIS arm_cfft_f32).
 */
#ifndef LORA_RX_H
#define LORA_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LORA_FS_IN        160000
#define LORA_MAX_PAYLOAD  255

typedef struct {
    int     sf;              /* spreading factor 7..12 */
    int     bw_hz;           /* 62500, 125000 or 250000 */
    int     cr;              /* 1..4 = 4/5..4/8; used by the encoder (the explicit header carries it on RX) */
    uint8_t sync_word;       /* 0x2B Meshtastic, 0x12 private, 0x34 LoRaWAN */
    int     preamble_len;    /* transmitted preamble up-chirps (Meshtastic 16) */
    int     ldro;            /* low data rate optimisation: -1 auto (symbol >= 16 ms, as RadioLib), 0 off, 1 on */
    bool    has_crc;         /* encoder only (the header says it on RX) */
    float   chan_hz;         /* LoRa channel centre in the input stream, Hz (e.g. +12000 when the LO is 12 kHz below) */
    float   band_center_hz;  /* centre of the codec's alias-free band in the input stream (0 when the stream is LO-centred) */
    float   band_half_hz;    /* half width of that band (72000; NAU88C22 passband 0.4535 Fs, unverified) */
    int     detect_run;      /* consecutive windows with the same peak that start a sync attempt (3) */
    int     sync_strict;     /* 1: both network-ID symbols must match; 0 (default): one of two */
} lora_rx_cfg_t;

typedef struct {
    const uint8_t *data;     /* payload (CRC removed) */
    int     len;
    int     sf, bw_hz, cr;   /* cr from the header, 1..4 */
    bool    ldro, has_crc, crc_ok;
    float   snr_db;          /* in the full LoRa bandwidth (corrected for the part the codec cuts off) */
    float   level_dbfs;      /* signal power re a full-scale complex tone at the decoder input */
    float   noise_dbfs;      /* noise power in the LoRa bandwidth, same reference */
    float   cfo_hz;          /* carrier offset from cfg.chan_hz (RF error of TX + our LO) */
    float   drift_ppm;       /* timing drift TX vs. our sample clock (positive: TX clock fast) */
    int     nsym;            /* symbols after the SFD (header + payload) */
    uint32_t t_samples;      /* input-sample count (160 kHz) at the end of the packet */
} lora_pkt_t;

typedef struct {
    uint32_t detects;        /* preamble detections (sync attempts) */
    uint32_t syncs;          /* sync word + SFD found */
    uint32_t hdr_ok, hdr_bad;
    uint32_t crc_ok, crc_bad, no_crc;
} lora_rx_stats_t;

typedef void (*lora_rx_cb)(const lora_pkt_t *pkt, void *user);
typedef struct lora_rx lora_rx_t;

/* Meshtastic LongFast (SF11, BW 250, CR 4/5, sync 0x2B, preamble 16). */
void   lora_rx_default_cfg(lora_rx_cfg_t *c);
/* NULL on bad configuration or out of memory. Slow (filter design, FFT plan). */
lora_rx_t *lora_rx_create(const lora_rx_cfg_t *c, lora_rx_cb cb, void *user);
void   lora_rx_destroy(lora_rx_t *rx);
size_t lora_rx_mem_bytes(const lora_rx_t *rx);
/* n complex samples (2n int16, re,im) at 160 kHz; any chunk size. Only
 * packets that pass their CRC are reported (headers without CRC are counted). */
void   lora_rx_process(lora_rx_t *rx, const int16_t *iq, size_t n);
void   lora_rx_reset(lora_rx_t *rx);           /* drop any packet in progress */
void   lora_rx_get_stats(const lora_rx_t *rx, lora_rx_stats_t *s);
bool   lora_rx_busy(const lora_rx_t *rx);      /* inside a packet (sync found) */
bool   lora_ldro(const lora_rx_cfg_t *c);       /* LDRO in effect for this configuration */
/* Optional FFT override, e.g. CMSIS-DSP from platform code (kiss_fft costs
 * ~2/3 of the main-loop time at SF11/BW250): forward complex FFT of n points,
 * in place on interleaved floats (re,im), unscaled, X[k] = sum x[n] e^{-j2pi kn/N}
 * (arm_cfft_f32(&arm_cfft_sR_f32_len<n>, buf, 0, 1) does exactly this).
 * NULL restores kiss_fft. Call between lora_rx_process() calls. */
typedef void (*lora_fft_fn)(void *ctx, float *buf, int n);
void   lora_rx_set_fft(lora_rx_t *rx, lora_fft_fn fn, void *ctx);

/* --- encoder / helpers (tests, and anyone who wants to transmit) --- */
/* Payload -> chirp symbol values (the FFT bin of each data symbol after the SFD,
 * 0..2^SF-1, "+1" convention included). Returns the symbol count, 0 on error. */
int    lora_encode(const lora_rx_cfg_t *c, const uint8_t *payload, int len, uint16_t *sym, int max_sym);
/* Hard-decision decode of such symbols (no channel). Returns payload length,
 * -1 on header error; *crc_ok set. */
int    lora_decode_symbols(const lora_rx_cfg_t *c, const uint16_t *sym, int nsym, uint8_t *out, bool *crc_ok);
/* Number of symbols after the SFD for a payload of len bytes. */
int    lora_num_symbols(const lora_rx_cfg_t *c, int len);
uint8_t  lora_hamming_enc(uint8_t nibble, int cr);
uint8_t  lora_whitening_byte(int i);                 /* i-th byte of the whitening sequence */
uint16_t lora_payload_crc(const uint8_t *p, int len);  /* the CRC value sent after the payload */
uint8_t  lora_header_checksum(const uint8_t nib[3]);   /* 5-bit checksum of the first 3 header nibbles */

#endif

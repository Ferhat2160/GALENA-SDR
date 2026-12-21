/* pocsag_rx.h — POCSAG pager decoder, 512 / 1200 / 2400 Bd (main-loop side).
 *
 * Input: complex int16 baseband at 32 kHz (dsp/sonde_iq.c: the dial frequency at
 * 0 Hz, passband +-10 kHz). Chain:
 *   AFC NCO (+-4 kHz pull-in; lag-1 autocorrelation frequency estimator over
 *   256-sample blocks, fast while hunting, nearly frozen while a slicer is in
 *   sync so unbalanced message data cannot drag it)
 *   -> channel low-pass (-6 dB at +-7 kHz, 31 taps; 2FSK +-4.5 kHz at 2400 Bd
 *      has a Carson bandwidth of +-5.7 kHz), output every 2nd sample (16 kHz)
 *   -> FM discriminator at 16 kHz (atan2 of z[n] z*[n-1]; DC-coupled: POCSAG
 *      is NRZ; range +-8 kHz)
 *   -> three slicers in parallel, one per baud rate, each:
 *        integrate-and-dump decimation (/2 for 512 Bd, /1 for 1200 and 2400:
 *        15.6 / 13.3 / 6.7 samples per symbol) -> boxcar matched filter
 *        -> Gardner symbol timing (linear interpolation) -> residual DC removal
 *        (plain mean while hunting on the balanced preamble, decision-directed
 *        once in sync) -> sign slicer
 *        -> frame sync search, both polarities (inverted deviation sense and
 *           I/Q swap are handled automatically)
 *        -> batches of 16 codewords -> BCH(31,21) + even parity correction
 *        -> address / message / idle codewords -> message assembly
 *   Whichever slicer finds the sync decodes; the others see no sync.
 *
 * Synchronisation (false-message protection): a frame sync codeword 0x7CD215D8
 * (<= 2 bit errors) is accepted at once if the 32 bits before it are preamble
 * (1010..., <= 4 errors). Without a preamble (joining a long transmission
 * mid-way) a sync with <= 1 error is only tentative: its batch is held and is
 * decoded only if the next sync turns up exactly one batch (544 bits) later.
 * In sync, each following sync may have <= 4 errors; a missing sync or a batch
 * with more than 5 uncorrectable codewords ends the transmission (the pending
 * message is delivered).
 *
 * Error correction: BCH(31,21), generator x^10+x^9+x^8+x^6+x^5+x^3+1 (0x769),
 * plus an even parity bit: the (32,21) code has distance 6, so up to 2 bit
 * errors per codeword are corrected (default, as multimon-ng) and 3 are always
 * detected. pocsag_rx_set_max_errors(rx, 1) limits correction to 1 bit.
 * Exception: an address codeword is accepted with at most 1 corrected bit (a
 * 2-bit correction that yields an address is treated as uncorrectable): at low
 * SNR, garbled message/idle codewords otherwise turn into false addresses.
 * An uncorrectable codeword inside a message is used as is (its 20 data bits
 * uncorrected) and counted in bad_codewords.
 *
 * Codewords: bit 31 (sent first) 0 = address, 1 = message. Address: bits 30..13
 * = the upper 18 bits of the 21-bit address (capcode), the low 3 bits are the
 * frame (codeword pair 0..7) it is sent in; bits 12..11 = function 0..3.
 * Message: bits 30..11 = 20 data bits. Idle 0x7A89C197 (or an address) ends a
 * message, which may span batches.
 * Numeric: 4-bit BCD, each digit sent LSB first, 5 per codeword, character set
 *   "0123456789*U -)(" (0xA spare shown as '*', 0xB urgency 'U', 0xC space,
 *   0xD hyphen, 0xE ')', 0xF '('; ITU-R M.584 prints 0xE/0xF as ']' '[').
 *   Trailing spaces (padding) are dropped.
 * Alphanumeric: 7-bit ASCII, each character sent LSB first, packed across
 *   codewords. Trailing NUL / ETX / EOT (padding) are dropped. Control
 *   characters are escaped: <CR>, <LF>, <TAB>, else <XX> (hex); printable
 *   0x20..0x7E as is (national variants such as German umlauts on [\]{|}~
 *   are not mapped).
 * Numeric vs alpha (own rule, in the spirit of multimon-ng's auto mode):
 *   no message codewords -> tone only. Otherwise both decodings are scored:
 *     alpha ok    : <= 10 % control characters (other than CR/LF)
 *     alpha good  : ok and <= 25 % punctuation (not letter/digit/space/CR/LF)
 *     numeric ok  : <= 8 codewords (40 digits) and <= 10 % of the digits are
 *                   the rare 0xA ('*'), 0xE, 0xF
 *     numeric good: ok and none of the rare digits
 *   Function 0 -> numeric unless numeric is not ok and alpha is ok.
 *   Function 3 -> alpha unless alpha is not good and numeric is good.
 *   Functions 1, 2 -> alpha if good, else numeric if ok, else alpha.
 *   Only one text is reported (type says which).
 *
 * Polarity: ITU-R M.584: the higher frequency (+4.5 kHz) is binary 0, the
 * lower binary 1. `inverted` = the message was found with the opposite sense
 * (some transmitters, or I/Q swapped).
 *
 * Format references (no code copied): ITU-R M.584-2; multimon-ng pocsag.c
 * (GPL-2) for the numeric table / auto-mode idea; Wikipedia "POCSAG".
 *
 * Memory: one heap block of pocsag_rx_state_size() bytes (2.8 KB) from
 * pocsag_rx_create(); nothing else, no static tables.
 * CPU (host/pocsag_m7, `make -C host pocsag_m7`: Unicorn instruction count of
 * an -O2 Cortex-M7 build over 27 s of signal at all three rates): ~275
 * instructions per 32 kHz sample = 8.8 M instr/s = 1.8 % of the 480 MHz M7 at
 * CPI 1 (~2.7 % at CPI 1.5); largest 512-sample call 220 k instr (0.46 ms).
 * BCH correction and message decoding run only per batch / message.
 * Sensitivity (host/test_pocsag, AWGN, +-2 kHz offsets): 100 % of messages
 * from a CNR (12.5 kHz) of ~0 dB at 512 Bd, ~2 dB at 1200, ~6 dB at 2400.
 * Portable C11, no platform headers. GPLv3.
 */
#ifndef POCSAG_RX_H
#define POCSAG_RX_H

#include <stdint.h>
#include <stddef.h>

#define POCSAG_SYNC      0x7CD215D8u
#define POCSAG_IDLE      0x7A89C197u
#define POCSAG_TEXT_MAX  240          /* output characters (escapes included) */
#define POCSAG_MSG_MAXCW 80           /* message codewords kept (200 alpha chars) */

enum { POCSAG_TONE = 0, POCSAG_NUMERIC = 1, POCSAG_ALPHA = 2 };

/* rate mask for pocsag_rx_set_rates() */
#define POCSAG_RATE_512   (1u << 0)
#define POCSAG_RATE_1200  (1u << 1)
#define POCSAG_RATE_2400  (1u << 2)
#define POCSAG_RATE_ALL   7u

typedef struct {
    uint16_t baud;               /* 512, 1200 or 2400 */
    uint32_t address;            /* capcode, 21 bits (18 from the codeword + frame no.) */
    uint8_t  function;           /* 0..3 */
    uint8_t  type;               /* POCSAG_TONE / _NUMERIC / _ALPHA */
    uint8_t  inverted;           /* found with inverted bit polarity */
    uint8_t  truncated;          /* message longer than POCSAG_MSG_MAXCW or the text buffer */
    uint16_t codewords;          /* message codewords (0 for tone only) */
    uint16_t errors;             /* bits corrected in the address + message codewords */
    uint16_t bad_codewords;      /* uncorrectable message codewords (used uncorrected) */
    float    freq_offset_hz;     /* AFC: signal this far above the dial */
    char     text[POCSAG_TEXT_MAX + 1];
} pocsag_msg_t;

typedef void (*pocsag_cb_t)(const pocsag_msg_t *m, void *user);

typedef struct pocsag_rx pocsag_rx_t;

typedef struct {
    uint32_t syncs;              /* transmissions acquired (sync confirmed) */
    uint32_t batches;            /* batches decoded */
    uint32_t cw_ok;              /* codewords without error */
    uint32_t cw_corrected;       /* codewords corrected (1 or 2 bits) */
    uint32_t cw_bad;             /* uncorrectable codewords */
    uint32_t messages;           /* callbacks */
    uint32_t samples;
} pocsag_stats_t;

/* fs_hz: input rate (SONDE_IQ_FS_OUT = 32000; 30..34 kHz work: the channel
 * filter and decimation are fixed for 32 kHz). Returns NULL if out of memory.
 * The callback runs inside pocsag_rx_process(). */
pocsag_rx_t *pocsag_rx_create(float fs_hz, pocsag_cb_t cb, void *user);
void   pocsag_rx_destroy(pocsag_rx_t *rx);
void   pocsag_rx_reset(pocsag_rx_t *rx);      /* restart acquisition (e.g. after retune) */
size_t pocsag_rx_state_size(void);
/* Which baud rates to search (POCSAG_RATE_* mask, default all). */
void   pocsag_rx_set_rates(pocsag_rx_t *rx, unsigned mask);
/* Bits corrected per codeword: 1 or 2 (default 2). */
void   pocsag_rx_set_max_errors(pocsag_rx_t *rx, int n);

/* n complex samples, interleaved re,im int16 (any n; the firmware uses <= 512). */
void   pocsag_rx_process(pocsag_rx_t *rx, const int16_t *iq, size_t n);

/* AFC estimate: Hz the signal sits above the dial. */
float  pocsag_rx_freq_offset_hz(const pocsag_rx_t *rx);
/* Baud rate of a slicer currently in sync (receiving batches), else 0. */
int    pocsag_rx_locked(const pocsag_rx_t *rx);
void   pocsag_rx_get_stats(const pocsag_rx_t *rx, pocsag_stats_t *st);

/* Exposed for tests. Codeword = 21 data bits (bits 31..11) + 10 BCH check bits
 * (10..1) + even parity (bit 0). */
uint32_t pocsag_bch_encode(uint32_t data21);
/* Corrects *cw in place; returns bits corrected (0..max_err) or -1. */
int      pocsag_bch_correct(uint32_t *cw, int max_err);

#endif

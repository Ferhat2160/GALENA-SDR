/* ftx_bb.h — FT8/FT4 slot capture as complex baseband + STFT waterfall, and
 * time-domain subtraction of decoded signals.
 *
 * Replaces ft8_lib's monitor (common/monitor.c) for the receiver:
 *   audio (fs_in, real) -> mix by -fc (centre of f_min..f_max) -> FIR low-pass
 *   -> decimate to 4 kHz complex -> stored for the whole slot (int8 I/Q with
 *   one float scale per 32 samples: ~2 bytes/sample)
 * and the waterfall (ft8_lib ftx_waterfall_t: uint8 dB, time_osr = freq_osr = 2)
 * is the same STFT ft8_lib computes (Hann over 2 symbols, hop 1/2 symbol,
 * 2/nfft normalisation, same frame timing), from the stored baseband. Because
 * the slot is kept as baseband, decoded signals can be subtracted coherently
 * (WSJT-X subtractft8 style) and the waterfall rebuilt for another pass.
 *
 * Portable (host-testable). FT8, 200..3000 Hz: ~320 KiB heap (120 KiB of it
 * the baseband store, 169 KiB the waterfall).
 */
#ifndef FTX_BB_H
#define FTX_BB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <ft8/decode.h>

typedef struct ftxbb ftxbb_t;

/* fs_in must be a multiple of 4000; f_max - f_min <= 2900 Hz. capture_s: slot
 * time captured (FT8 14.0, FT4 6.3). */
ftxbb_t *ftxbb_create(ftx_protocol_t proto, int fs_in, float f_min, float f_max, float capture_s);
void     ftxbb_destroy(ftxbb_t *b);
size_t   ftxbb_mem_bytes(const ftxbb_t *b);

ftx_waterfall_t *ftxbb_waterfall(ftxbb_t *b);
/* audio frequency (Hz) of tone 0 and time (s from slot start) of symbol 0 */
float ftxbb_cand_freq(const ftxbb_t *b, const ftx_candidate_t *c);
float ftxbb_cand_time(const ftxbb_t *b, const ftx_candidate_t *c);

/* Start capturing a new slot: the next ftxbb_put(.., true) sample is t = 0. */
void ftxbb_slot_start(ftxbb_t *b);
/* One input sample. capture=false only updates the filter history (samples
 * before the slot); capture=true also stores the slot and grows the waterfall. */
void ftxbb_put(ftxbb_t *b, float x, bool capture);

/* Recompute the whole waterfall from the stored baseband (after subtraction). */
void ftxbb_rebuild_waterfall(ftxbb_t *b);

/* Subtract one decoded signal (tones from ft8_encode/ft4_encode) from the
 * stored baseband. Refines time and frequency first; returns the refined
 * values (audio Hz of tone 0, s from slot start of symbol 0) if non-NULL.
 * The waterfall is not updated until ftxbb_rebuild_waterfall(). */
void ftxbb_subtract(ftxbb_t *b, const ftx_candidate_t *c, const uint8_t *tones, float *f_hz, float *t_s);

/* Fine demodulation of a candidate from the stored baseband (as WSJT-X ft8b):
 * the candidate's band is mixed down and decimated to 32 samples/symbol, then
 * Costas sync over +-1/2 symbol and +-1/4 tone (plus phase-slope frequency
 * fit), complex tone amplitudes on the exact symbol grid, and bit metrics:
 * llr[0] single symbol (non-coherent), llr[1] / llr[2] coherent over 2 / 3
 * symbols (only the sets in bitmask `sets`). Not normalised. Returns 0 if the
 * candidate lies outside the capture.
 * sync: fraction of Costas symbols whose strongest tone is the right one. */
int ftxbb_demod(ftxbb_t *b, const ftx_candidate_t *c, int sets, float llr[3][174], float *f_hz, float *t_s, float *sync);

#endif

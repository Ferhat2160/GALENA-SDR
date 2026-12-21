/* band_plan.h — where each decoder usually listens (reference only: since the decoders were
 * freed from fixed frequencies, picking one does not tune the radio; app/main.c only prints a
 * mode hint). Originally: where each decoder listens: amateur bands (Australia, WIA) and the
 * well-known activity frequencies per decoder, used when a decoder is picked.
 *
 * Rule (band_plan_preset):
 *   - single-channel services (APRS, AIS, MESH, HORUS, POCSAG 450.375): their channel;
 *     SONDE: stay inside 400-406 MHz, else 401.5 MHz;
 *   - services with a list of their own frequencies (NAVTEX, WEFAX): the listed
 *     frequency nearest the current one (by ratio);
 *   - HF/VHF modes with a frequency table (FT8, FT4, WSPR, CW, RTTY, SSTV):
 *       1. the decoder's frequency in the band the radio is in;
 *       2. else its frequency in the nearest amateur band;
 *       3. else its 20 m frequency;
 *       4. else stay on the current frequency;
 * The mode is set in every case (the decoder's mode, or the entry's).
 * Portable (no platform headers): host-tested in host/test_band_plan.c. */
#ifndef BAND_PLAN_H
#define BAND_PLAN_H
#include <stdbool.h>
#include <stdint.h>

typedef struct { const char *name; uint32_t lo_hz, hi_hz; } band_t;

/* Amateur band containing hz, or NULL. */
const band_t *band_of(uint32_t hz);
/* Nearest amateur band (by frequency ratio; the band itself when inside). */
const band_t *band_nearest(uint32_t hz);

/* Where to go when decoder `dec` (DEC_*) is picked while tuned to cur_hz.
 * *hz / *mode are always written (*hz = cur_hz when staying, *mode unchanged when the
 * decoder has no preferred mode). Returns true if the frequency changes. */
bool band_plan_preset(int dec, uint32_t cur_hz, uint32_t *hz, uint8_t *mode);

/* After a band change (a BAND memory recall) with decoder `dec` active: if new_hz is
 * in an amateur band where the decoder has a standard frequency, *hz / *mode = the
 * closest one and true; else false and *hz = new_hz, *mode unchanged. Services
 * outside the amateur bands (SONDE, AIS, MESH, POCSAG) never snap; NAVTEX and WEFAX
 * snap to a listed frequency within 5 kHz. */
bool band_plan_snap(int dec, uint32_t new_hz, uint32_t *hz, uint8_t *mode);

/* NAVTEX / WEFAX: the dial frequencies (USB) of the decoder's list, in list order;
 * NULL and *n = 0 for the others. */
const uint32_t *band_plan_list(int dec, int *n);

#endif

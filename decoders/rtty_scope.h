/* Small audio spectrum around the RTTY tones (for the tuning view): 2048-point FFT of the demodulated audio,
 * one 480-column line every 1024 samples (64 ms at 16 kHz). Levels are dB relative to a full-scale sine. */
#ifndef RTTY_SCOPE_H
#define RTTY_SCOPE_H
#include <stdbool.h>
#include <stdint.h>
#define RSC_N   2048
#define RSC_HOP 1024
#define RSC_COLS 480
#define RSC_FLOOR_DB (-65.0f)       /* where the median (noise) of the window is drawn: low on the stock -20..-80 scale */
typedef struct {
    float ring[RSC_N]; uint32_t pos, count; int since;
    float re[RSC_N], im[RSC_N];
    float tw_c[RSC_N / 2], tw_s[RSC_N / 2], win[RSC_N];
    bool  ready;
} rtty_scope_t;
void rtty_scope_init(rtty_scope_t *s);
/* feed audio; true when `cols` (RSC_COLS values) holds a new line for the window centre +- span/2 */
bool rtty_scope_push(rtty_scope_t *s, const float *x, int n, float fs, float centre_hz, float span_hz, float *cols);
#endif

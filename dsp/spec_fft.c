/* spec_fft.c — see spec_fft.h. Uses kiss_fft (BSD, vendored with ft8_lib). */
#include "spec_fft.h"
#include "rx_chain.h"
#include <fft/kiss_fft.h>
#include <math.h>
#include <string.h>

#ifndef BULK_RAM_SECTION
#define BULK_RAM_SECTION                     /* target: D2 SRAM (".d2_ram") */
#endif
BULK_RAM_SECTION static float s_win[SPEC_FFT_N];
static float s_norm;
BULK_RAM_SECTION static kiss_fft_cpx s_in[SPEC_FFT_N], s_out[SPEC_FFT_N];
BULK_RAM_SECTION static char s_cfg_mem[SPEC_FFT_N * 16 + 512];
static kiss_fft_cfg s_cfg;

void spec_fft_init(void)
{
    double sum = 0;
    for (int i = 0; i < SPEC_FFT_N; ++i) {          /* 4-term Blackman-Harris */
        double a = 2 * M_PI * i / (SPEC_FFT_N - 1);
        s_win[i] = (float)(0.35875 - 0.48829 * cos(a) + 0.14128 * cos(2 * a) - 0.01168 * cos(3 * a));
        sum += s_win[i];
    }
    s_norm = (float)(1.0 / sum);                   /* full-scale complex tone -> 0 dBFS */
    size_t len = sizeof s_cfg_mem;
    s_cfg = kiss_fft_alloc(SPEC_FFT_N, 0, s_cfg_mem, &len);
}

float spec_fft_hz_per_col(int zoom) { return (float)RX_FS_IN / zoom / SPEC_COLS; }

void spec_fft_columns(const int16_t *iq, int iq_swap, int q_invert, int zoom, float centre_hz, float *col_db)
{
    const float sc = 1.0f / 32768.0f;
    for (int i = 0; i < SPEC_FFT_N; ++i) {
        float q = iq[2 * i] * sc, in = iq[2 * i + 1] * sc;
        if (iq_swap) { float t = q; q = in; in = t; }
        if (q_invert) q = -q;
        s_in[i].r = in * s_win[i] * s_norm;
        s_in[i].i = q * s_win[i] * s_norm;
    }
    kiss_fft(s_cfg, s_in, s_out);
    if (zoom != 2 && zoom != 4) zoom = 1;
    const int off = (int)lroundf(centre_hz * SPEC_FFT_N / (float)RX_FS_IN);   /* centre, in bins from the LO */
    const int span = SPEC_FFT_N / zoom, first = (SPEC_FFT_N - span) / 2 + off;
    for (int c = 0; c < SPEC_COLS; ++c) {
        int b0 = first + c * span / SPEC_COLS, b1 = first + (c + 1) * span / SPEC_COLS;
        if (b1 <= b0) b1 = b0 + 1;
        if (b0 < 0 || b1 > SPEC_FFT_N) { col_db[c] = SPEC_NO_DATA_DB; continue; }   /* beyond +-80 kHz */
        float pk = 1e-20f;
        for (int b = b0; b < b1; ++b) {
            int k = (b + SPEC_FFT_N / 2) % SPEC_FFT_N;     /* fftshift: column 0 = -80 kHz */
            float p = s_out[k].r * s_out[k].r + s_out[k].i * s_out[k].i;
            if (p > pk) pk = p;
        }
        col_db[c] = 10.0f * log10f(pk);
    }
}

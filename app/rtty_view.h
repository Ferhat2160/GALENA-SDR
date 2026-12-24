/* RTTY tuning view: the audio window the scope shows and where the two tones sit in it (shared by main.c and ui.c) */
#ifndef RTTY_VIEW_H
#define RTTY_VIEW_H
#define RTTY_CENTRE_HZ 2210.0f                       /* mid-point of mark and space in the audio (same as rtty_rx) */
static inline float rtty_view_span(float shift_hz) { float s = shift_hz * 3.0f; return s < 500.0f ? 500.0f : s > 2400.0f ? 2400.0f : s; }
#endif

/* encoder.h — quadrature decoding as stock 1.10d (EXTI handlers 0x08010470/
 * 0x080104a4/0x0800f990/0x0800f9c0 -> 0x0800f8c4):
 *   idx = prev_state*4 + new_state (2-bit A/B), count += TABLE[idx] (+-1 per edge,
 *   table at stock 0x0803ef24), sign flipped by the HARD-menu "EN reverse" flag.
 * Interrupts on both edges of both pins, so a full electrical cycle = 4 counts.
 * Detent size is a board/encoder property: ENC_COUNTS_PER_DETENT (verify on bench). */
#ifndef ENCODER_H
#define ENCODER_H
#include <stdint.h>
#include <stdbool.h>

#ifndef ENC_COUNTS_PER_DETENT
#define ENC_COUNTS_PER_DETENT 4
#endif

typedef struct {
    volatile int32_t count;     /* ISR accumulates */
    uint8_t  state;             /* last 2-bit A/B */
    bool     reverse;
    int32_t  residue;           /* counts not yet forming a full detent */
    /* worn / cheap encoders (not in stock): filter 0 off, 1 low, 2 high. enc_edge: a 2-step jump (an edge lost, A and B
     * changed together) is counted as 2 in the last direction instead of 0. enc_take_detents_f: a lone detent turning
     * the other way right after a detent is contact chatter and is dropped (80 ms low, 150 ms high). */
    uint8_t  filter;
    int8_t   last_dir;          /* last counted direction (+1/-1) */
    int8_t   det_dir;           /* direction of the last detent handed out */
    uint32_t det_ms;            /* ... and when */
} encoder_t;

void    enc_init(encoder_t *e, uint8_t ab_now, bool reverse);
void    enc_edge(encoder_t *e, uint8_t ab);          /* ISR: A = bit0, B = bit1 */
/* Main loop: whole detents since last call (signed). */
int32_t enc_take_detents(encoder_t *e);
/* The same with the chatter guard; now_ms from the caller's clock. */
int32_t enc_take_detents_f(encoder_t *e, uint32_t now_ms);

/* Knob push buttons: a resistor ladder on PA1 read by ADC1 channel 17 (16-bit,
 * oversampled), classified as stock 0x08009748 does:
 *   20000..23000 -> 2,  37000..41000 -> 1,  10000..19000 -> 3,  else 0 (none).
 * Bench (2026-12-12): idle ~800, tuning knob ~39200 (1), volume knob ~20900 (2),
 * both ~17100 (3). */
int knob_code(uint16_t adc);

/* Debounced push button with short / long press. */
typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } btn_event_t;
typedef struct {
    bool     stable, raw_prev;
    uint32_t t_change, t_down;
    bool     long_sent;
} button_t;
#define BTN_DEBOUNCE_MS 30
#define BTN_LONG_MS     1000        /* stock compares button timestamps with +1000 ms (0x0800f6dc) */
btn_event_t btn_update(button_t *b, bool pressed, uint32_t now_ms);
#endif

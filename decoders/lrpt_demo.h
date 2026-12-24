/* lrpt_demo.h - a synthetic Meteor LRPT transmitter for testing the receiver without a satellite or a signal source.
 *
 * Makes a colour test card (ramps, rings, a border and a cross), frames it like Meteor-M (VCDU, Reed-Solomon,
 * convolutional code), modulates it OQPSK at 72 ksym/s into 160 kHz I/Q with a carrier offset, drift and noise,
 * in real time. The console command `lrpt sim` feeds it to the LRPT decoder instead of the radio's I/Q.
 * It uses about 60 KB of heap. Not a transmitter: it only produces samples in memory.
 */
#ifndef LRPT_DEMO_H
#define LRPT_DEMO_H
#include <stdint.h>

typedef struct lrpt_demo lrpt_demo_t;

/* esn0_db: signal quality (Es/N0, e.g. 10 = clean, 6 = marginal; < 0 = no noise); offset_hz: carrier offset
 * (a real pass drifts +-3 kHz). NULL when there is no memory. */
lrpt_demo_t *lrpt_demo_start(int esn0_db, int offset_hz);
void lrpt_demo_stop(lrpt_demo_t *d);
/* n samples of 160 kHz I/Q (re, im interleaved) */
void lrpt_demo_read(lrpt_demo_t *d, int16_t *iq, int n);
/* how much of the picture has been sent, 0..100 */
int  lrpt_demo_percent(const lrpt_demo_t *d);

#endif

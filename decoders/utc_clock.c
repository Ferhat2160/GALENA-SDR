/* utc_clock.c — see utc_clock.h.
 * Concurrency: the tick ISR is the only writer of s_ms/s_seq/s_pending;
 * other contexts post requests via single-word mailboxes and read s_ms with a
 * sequence counter, so no 64-bit tearing and no lost read-modify-write. */
#include "utc_clock.h"

static volatile int64_t  s_ms;
static volatile uint32_t s_seq;          /* odd while the ISR is updating */
static volatile int32_t  s_pending;      /* ISR-owned remaining correction */
static volatile int32_t  s_req_add;      /* mailbox: correction to add (main) */
static volatile uint32_t s_req_add_seq, s_req_add_ack;
static volatile int64_t  s_req_set;      /* mailbox: hard set */
static volatile uint32_t s_req_set_seq, s_req_set_ack;
static uint32_t s_div;

void utc_init(int64_t utc_ms)
{
    s_ms = utc_ms; s_pending = 0; s_seq = 0; s_div = 0;
    s_req_add_seq = s_req_add_ack = s_req_set_seq = s_req_set_ack = 0;
}

void utc_tick_1khz(void)
{
    s_seq++;
    if (s_req_set_seq != s_req_set_ack) { s_ms = s_req_set; s_pending = 0; s_req_set_ack = s_req_set_seq; }
    if (s_req_add_seq != s_req_add_ack) { s_pending += s_req_add; s_req_add_ack = s_req_add_seq; }
    int64_t step = 1;
    if (s_pending != 0 && ++s_div >= UTC_SLEW_PERIOD) {
        s_div = 0;
        if (s_pending > 0) { step = 2; s_pending--; }   /* run 10 % fast */
        else               { step = 0; s_pending++; }   /* hold one tick: never backwards */
    }
    s_ms += step;
    s_seq++;
}

int64_t utc_now_ms(void)
{
    uint32_t a, b; int64_t v;
    do { a = s_seq; v = s_ms; b = s_seq; } while (a != b || (a & 1u));
    return v;
}

void utc_set_ms(int64_t utc_ms)
{
    s_req_set = utc_ms;
    s_req_set_seq++;
}

void utc_slew_ms(int32_t delta_ms)
{
    while (s_req_add_seq != s_req_add_ack) { /* previous request not yet consumed (<= 1 ms) */ }
    s_req_add = delta_ms;
    s_req_add_seq++;
}

int32_t utc_slew_pending(void) { return s_pending; }

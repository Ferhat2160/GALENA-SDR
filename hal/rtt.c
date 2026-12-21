/* rtt.c — see rtt.h. Control-block layout per SEGGER RTT (public format). */
#include "rtt.h"
#include "hal.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UP_SIZE 4096
typedef struct { const char *name; char *buf; unsigned size; volatile unsigned wr; volatile unsigned rd; unsigned flags; } rtt_ring_t;
typedef struct { char id[16]; int max_up; int max_down; rtt_ring_t up[1]; rtt_ring_t down[1]; } rtt_cb_t;

static char s_up[UP_SIZE];
static char s_down[16];
__attribute__((used, aligned(16))) rtt_cb_t _SEGGER_RTT = {
    .id = {0}, .max_up = 1, .max_down = 1,
    .up   = { { "Terminal", s_up, UP_SIZE, 0, 0, 0 } },     /* flags 0: skip if full */
    .down = { { "Terminal", s_down, sizeof s_down, 0, 0, 0 } },
};

static void rtt_init_id(void)
{
    if (_SEGGER_RTT.id[0] == 'S') return;
    /* written at runtime so a stale copy in flash is never mistaken for the live block */
    memcpy(_SEGGER_RTT.id, "SEGGER RTT", 11);
}

void rtt_write(const char *s, unsigned n)
{
    usb_log_write(s, n);                           /* same text on the USB serial port */
    rtt_init_id();
    rtt_ring_t *r = &_SEGGER_RTT.up[0];
    for (unsigned i = 0; i < n; ++i) {
        unsigned next = (r->wr + 1) % r->size;
        if (next == r->rd) return;                 /* host not reading: drop */
        r->buf[r->wr] = s[i];
        __asm volatile("" ::: "memory");
        r->wr = next;
    }
}

void rtt_printf(const char *fmt, ...)
{
    char b[160];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n > 0) rtt_write(b, (unsigned)(n < (int)sizeof b ? n : (int)sizeof b - 1));
}

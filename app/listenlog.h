/* listenlog.h — listening log: the last LLOG_N stations/frequencies heard (RAM ring, header-only,
 * host-tested by host/test_scan.c). Entries are added by hand (HARD menu, "Log add") and by the
 * scanner when it stops on a signal. Time is UTC seconds (0 when the clock was never set). */
#ifndef LISTENLOG_H
#define LISTENLOG_H
#include <stdint.h>

#define LLOG_N 32

typedef struct { uint32_t utc_s; uint32_t hz; uint8_t mode; int8_t dbm; } llog_entry_t;
typedef struct { llog_entry_t e[LLOG_N]; uint8_t head, n; unsigned seq; } llog_t;

static inline void llog_clear(llog_t *l) { l->head = 0; l->n = 0; l->seq++; }

/* k = 0: newest; NULL when k >= n */
static inline const llog_entry_t *llog_get(const llog_t *l, int k)
{
    if (k < 0 || k >= l->n) return 0;
    return &l->e[(l->head + LLOG_N - 1 - k) % LLOG_N];
}

/* adds an entry; a repeat of the newest frequency just refreshes it (time and level) */
static inline void llog_add(llog_t *l, uint32_t utc_s, uint32_t hz, uint8_t mode, int dbm)
{
    const int8_t d = (int8_t)(dbm < -127 ? -127 : dbm > 0 ? 0 : dbm);
    llog_entry_t *last = l->n ? &l->e[(l->head + LLOG_N - 1) % LLOG_N] : 0;
    if (last && last->hz == hz && last->mode == mode) { last->utc_s = utc_s; last->dbm = d; l->seq++; return; }
    l->e[l->head] = (llog_entry_t){ utc_s, hz, mode, d };
    l->head = (uint8_t)((l->head + 1) % LLOG_N);
    if (l->n < LLOG_N) l->n++;
    l->seq++;
}
#endif

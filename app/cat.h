/* cat.h — Kenwood TS-480 CAT on the second USB serial port, as stock (ID020).
 * Stock replies observed from the host (findings §13): ID; FA; MD; IF; with the exact
 * TS-480 IF layout. This is a receiver: TX requests are refused (reply "?;").
 * Portable: the radio is reached through the callbacks in cat_radio_t. */
#ifndef CAT_H
#define CAT_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* TS-480 mode digits: 1 LSB, 2 USB, 3 CW, 4 FM, 5 AM, 6 FSK, 7 CW-R, 9 FSK-R */
typedef struct {
    uint32_t (*get_freq)(void);
    void     (*set_freq)(uint32_t hz);
    int      (*get_mode)(void);          /* TS-480 digit */
    void     (*set_mode)(int ts_mode);
    int      (*get_smeter)(void);        /* 0..30 (TS-480 SM0 scale) */
    int      (*get_af)(void);            /* 0..255 */
    void     (*set_af)(int v);
} cat_radio_t;

typedef struct {
    char   line[48];
    size_t n;
    bool   overflow;                     /* overlong command: drop it up to its ';' */
    int    ai;                           /* auto-information (AI) level, stored only */
} cat_t;

void cat_init(cat_t *c);
/* Feed received bytes; replies are appended to out (NUL-terminated, cap bytes incl. NUL).
 * Returns the reply length. Commands end with ';'. */
size_t cat_feed(cat_t *c, const cat_radio_t *r, const char *in, size_t n, char *out, size_t cap);
#endif

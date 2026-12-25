/* console.h — USB serial console, portable part (host-testable, no CMSIS).
 *
 * Log ring: the firmware writes log text with cring_put_crlf() (main context);
 * the USB pump drains it with cring_get(). When nobody is reading, new text is
 * dropped (the oldest text, normally the boot log, is kept) and counted, so the
 * reader can be told how much was lost.
 *
 * Command line: bytes typed on the terminal are fed to cline_feed(); a finished
 * line (CR or LF) returns the command. Commands are case-insensitive. */
#ifndef CONSOLE_H
#define CONSOLE_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    char *buf;
    uint32_t size;               /* power of two */
    volatile uint32_t wr, rd;    /* free-running indices */
    volatile uint32_t dropped;   /* bytes lost since the reader last took the count */
} cring_t;

void     cring_init(cring_t *r, char *buf, uint32_t size_pow2);
uint32_t cring_used(const cring_t *r);
/* copies s, turning "\n" into "\r\n"; drops what does not fit (whole log line
 * granularity is not guaranteed). Returns bytes stored. */
uint32_t cring_put_crlf(cring_t *r, const char *s, uint32_t n);
uint32_t cring_get(cring_t *r, char *out, uint32_t max);
uint32_t cring_take_dropped(cring_t *r);

typedef enum {
    CMD_NONE, CMD_EMPTY, CMD_HELP, CMD_VERSION, CMD_DFU, CMD_UNKNOWN, CMD_BADARG,
    /* radio settings, applied by the main loop; value in cline_t.arg */
    CMD_GAIN, CMD_ATT, CMD_LNA, CMD_MIXER, CMD_TUNE,
    CMD_TONE, CMD_SPK, CMD_CODEC, CMD_OUT, CMD_PREAMP, CMD_MODE, CMD_UTC, CMD_PRESEL,
    CMD_STATUS, CMD_SAVE, CMD_FRAM, CMD_FRAMSCAN, CMD_DEC, CMD_USBAUDIO, CMD_MYCALL, CMD_QTH,
    CMD_NRBENCH,                                /* time the neural NR network */
    CMD_LRPT_SIM,                               /* arg = Es/N0 in dB (0..40) of the synthetic Meteor signal, -1: stop it */
    CMD_SFI,                                    /* arg = solar flux 60..300 (0: show the current value) */
    CMD_TZ,                                     /* arg = hours from UTC, -12..14 (100: show the current value) */
    CMD_SAT,                                  /* arg = N (1..8) | (mode + 1) << 8 (0: clear), arg2 = Hz, name in g_con_text; N = 0: list */
    CMD_TLE,                                  /* arg = N (1..8) | line (1|2) << 8, the TLE line in g_con_text */
    CMD_MEM,                                  /* arg = N (1..50) | (mode + 1) << 8 (0: clear), arg2 = Hz */
    CMD_CAT_FREQ, CMD_CAT_MODE, CMD_CAT_AF,     /* from the CAT port: arg = Hz / TS-480 mode / 0..255 */
} cmd_t;

typedef struct {
    char line[100];              /* long enough for a TLE line (`tle N 1 <69 characters>`) */
    uint8_t n;
    bool overflow;
    int32_t arg;                 /* argument of the last command (number, or on=1/off=0) */
    int32_t arg2;                /* second argument (codec R V) */
} cline_t;

void  cline_init(cline_t *c);
/* feed one received byte; returns CMD_NONE until a line ends. A radio command
 * with a missing or out-of-range argument returns CMD_BADARG. */
cmd_t cline_feed(cline_t *c, char ch);

extern const char CONSOLE_HELP[];
/* text argument of the last CMD_SAT / CMD_TLE (the main loop reads it when it takes the command; send them one at a time) */
extern char g_con_text[80];
#endif

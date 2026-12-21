/* syscalls.c — minimal newlib hooks: heap in AXI-SRAM, stdout -> rtt log. */
#include <errno.h>
#include <stddef.h>
#include <sys/stat.h>
#include "rtt.h"

extern char _heap_start[], _heap_end[];
static char *s_brk = _heap_start;

void *_sbrk(ptrdiff_t inc)
{
    if (s_brk + inc > _heap_end || s_brk + inc < _heap_start) { errno = ENOMEM; return (void *)-1; }
    char *old = s_brk; s_brk += inc; return old;
}
unsigned long heap_unclaimed(void) { return (unsigned long)(_heap_end - s_brk); }
int _write(int fd, const char *buf, int len) { (void)fd; rtt_write(buf, (unsigned)len); return len; }
int _read(int fd, char *b, int n) { (void)fd; (void)b; (void)n; return 0; }
int _close(int fd) { (void)fd; return -1; }
int _lseek(int fd, int p, int d) { (void)fd; (void)p; (void)d; return 0; }
int _fstat(int fd, struct stat *st) { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
void _exit(int c) { (void)c; for (;;) {} }
int _kill(int p, int s) { (void)p; (void)s; return -1; }
int _getpid(void) { return 1; }

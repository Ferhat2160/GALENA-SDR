/* rtc.c — RTC on LSE 32.768 kHz with the backup battery, as stock 1.10d
 * (0x0801ffdc: RCC BDCR LSEON, RTCSEL = LSE, RTCEN; never a backup-domain reset).
 * The calendar holds UTC as far as this firmware is concerned (stock's CLOCK menu
 * may have left local time in it: harmless for FT8/FT4, which only need the
 * seconds; the DT time sync and `make settime` correct it).
 * Unverified: whether the owner's board has the LSE crystal and VBAT cell fitted;
 * rtc_start() reports it, and nothing else depends on it. */
#include "hal.h"

static bool s_ok;

static uint32_t bcd2(uint32_t v) { return (v >> 4) * 10u + (v & 0xfu); }
static uint32_t tobcd(uint32_t v) { return (v / 10u) << 4 | (v % 10u); }

/* days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant) */
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}
static void civil_from_days(int64_t z, int *y, unsigned *m, unsigned *d)
{
    z += 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = (int)(yoe + era * 400) + (*m <= 2);
}

bool rtc_start(void)
{
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; (void)RCC->APB4ENR;
    PWR->CR1 |= PWR_CR1_DBP;
    if (!(RCC->BDCR & RCC_BDCR_LSEON)) RCC->BDCR |= RCC_BDCR_LSEON;
    for (uint32_t t0 = DWT->CYCCNT; !(RCC->BDCR & RCC_BDCR_LSERDY);)       /* LSE start-up: up to 2 s */
        if (DWT->CYCCNT - t0 > clock_cpu_hz() * 2u) { s_ok = false; return false; }   /* no crystal */
    if ((RCC->BDCR & RCC_BDCR_RTCSEL) == 0) RCC->BDCR |= 1u << RCC_BDCR_RTCSEL_Pos;   /* LSE */
    if ((RCC->BDCR & RCC_BDCR_RTCSEL) != (1u << RCC_BDCR_RTCSEL_Pos)) { s_ok = false; return false; }
    RCC->BDCR |= RCC_BDCR_RTCEN;
    /* after a reset the shadow registers read 0 until RSF: wait before the first read */
    RTC->WPR = 0xCA; RTC->WPR = 0x53;
    RTC->ISR &= ~RTC_ISR_RSF;
    RTC->WPR = 0xFF;
    for (uint32_t t0 = DWT->CYCCNT; !(RTC->ISR & RTC_ISR_RSF);)   /* 2 LSE cycles, ~61 us */
        if (DWT->CYCCNT - t0 > clock_cpu_hz() / 10u) break;
    s_ok = true;
    return true;
}

/* true when the calendar has been set (INITS) */
bool rtc_read_ms(int64_t *utc_ms)
{
    if (!s_ok || !(RTC->ISR & RTC_ISR_INITS)) return false;
    uint32_t tr, dr, ss, tr2;
    do { ss = RTC->SSR; tr = RTC->TR; dr = RTC->DR; tr2 = RTC->TR; } while (tr != tr2);
    uint32_t prediv_s = RTC->PRER & 0x7fffu;
    int y = 2000 + (int)bcd2(dr >> 16 & 0xffu);
    unsigned mo = bcd2(dr >> 8 & 0x1fu), d = bcd2(dr & 0x3fu);
    uint32_t h = bcd2(tr >> 16 & 0x3fu), mi = bcd2(tr >> 8 & 0x7fu), s = bcd2(tr & 0x7fu);
    if (mo < 1 || mo > 12 || d < 1 || d > 31) return false;
    int64_t days = days_from_civil(y, mo, d);
    int64_t ms = (((days * 24 + h) * 60 + mi) * 60 + s) * 1000;
    ms += (int64_t)(prediv_s - (ss & 0xffffu)) * 1000 / (prediv_s + 1u);
    *utc_ms = ms;
    return true;
}

/* Set the calendar to utc_ms, to the millisecond: whole seconds in init mode, then
 * the sub-second part with a shift (SHIFTR: ADD1S advances one second, SUBFS takes
 * back SUBFS/(PREDIV_S+1) s). Each write costs < 1 ms with the main loop blocked. */
#define RTC_PREDIV_S 255u                                      /* 32768 / 128 / 256 = 1 Hz */
bool rtc_write_ms(int64_t utc_ms)
{
    if (!s_ok || utc_ms < 0) return false;
    int64_t sec = utc_ms / 1000, days = sec / 86400;
    uint32_t tod = (uint32_t)(sec % 86400), frac_ms = (uint32_t)(utc_ms % 1000);
    int y; unsigned mo, d;
    civil_from_days(days, &y, &mo, &d);
    /* A clock without a date (set by time of day only, `make settime` or the CLOCK
     * menu): 2001-01-01, not 2000. INITS ("calendar set") reads 1 only when the year
     * field is not 0, so with year 2000 the next boot found the RTC "not set". */
    if (y < 2001 || y > 2099) { y = 2001; mo = 1; d = 1; days = days_from_civil(y, mo, d); }
    unsigned wd = (unsigned)((days + 3) % 7) + 1;              /* 1 = Monday */
    const uint32_t tmo = clock_cpu_hz() / 10u;                 /* 100 ms; the steps take µs */
    RTC->WPR = 0xCA; RTC->WPR = 0x53;
    RTC->ISR |= RTC_ISR_INIT;
    for (uint32_t t0 = DWT->CYCCNT; !(RTC->ISR & RTC_ISR_INITF);)
        if (DWT->CYCCNT - t0 > tmo) { RTC->WPR = 0xFF; return false; }
    RTC->PRER = (127u << 16) | RTC_PREDIV_S;
    RTC->CR &= ~RTC_CR_FMT;                                    /* 24 h */
    RTC->TR = tobcd(tod / 3600) << 16 | tobcd(tod / 60 % 60) << 8 | tobcd(tod % 60);
    RTC->DR = tobcd((unsigned)(y - 2000)) << 16 | wd << 13 | tobcd(mo) << 8 | tobcd(d);
    RTC->ISR &= ~(RTC_ISR_INIT | RTC_ISR_RSF);                 /* run; shadow registers re-sync */
    /* sub-second: advance by frac = 1 - SUBFS/(PREDIV_S+1) */
    uint32_t subfs = ((1000u - frac_ms) * (RTC_PREDIV_S + 1u) + 500u) / 1000u;
    if (frac_ms && subfs <= RTC_PREDIV_S) {
        for (uint32_t t0 = DWT->CYCCNT; RTC->ISR & RTC_ISR_SHPF;)
            if (DWT->CYCCNT - t0 > tmo) break;
        RTC->SHIFTR = RTC_SHIFTR_ADD1S | subfs;
        RTC->ISR &= ~RTC_ISR_RSF;
        for (uint32_t t0 = DWT->CYCCNT; RTC->ISR & RTC_ISR_SHPF;)
            if (DWT->CYCCNT - t0 > tmo) break;
    }
    for (uint32_t t0 = DWT->CYCCNT; !(RTC->ISR & RTC_ISR_RSF);) /* reads after this are current */
        if (DWT->CYCCNT - t0 > tmo) break;
    RTC->WPR = 0xFF;
    return true;
}
bool rtc_ok(void) { return s_ok; }

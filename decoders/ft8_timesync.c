/* ft8_timesync.c — see ft8_timesync.h. */
#include "ft8_timesync.h"
#include "utc_clock.h"

#define TS_MAX 64
static int32_t    s_dt[TS_MAX];
static int        s_n;
static ts_state_t s_state;
static int        s_good;                       /* consecutive thin slots inside the lock window */

void ts_init(void) { s_n = 0; s_good = 0; s_state = TS_UNSYNCED; }
ts_state_t ts_state(void) { return s_state; }

void ts_add_dt(float dt_s)
{
    if (s_n < TS_MAX) s_dt[s_n++] = (int32_t)(dt_s * 1000.0f + (dt_s >= 0 ? 0.5f : -0.5f));
}

int32_t ts_end_slot(void)
{
    int n = s_n; s_n = 0;
    if (n < TS_MIN_ACQ) return 0;
    for (int i = 1; i < n; ++i) {                    /* insertion sort, n <= 64 */
        int32_t k = s_dt[i]; int j = i - 1;
        while (j >= 0 && s_dt[j] > k) { s_dt[j + 1] = s_dt[j]; --j; }
        s_dt[j + 1] = k;
    }
    int32_t med = (n & 1) ? s_dt[n / 2] : (s_dt[n / 2 - 1] + s_dt[n / 2]) / 2;
    int32_t a = med < 0 ? -med : med;
    /* Few decodes (quiet band, weak signals) used to leave the clock unsynced for ever: a slot with
     * 1-2 decodes now steers at half gain and locks after TS_GOOD_SLOTS agreeing slots in a row. */
    const bool thin = n < TS_MIN_DECODES;
    s_good = (a <= TS_LOCK_MS) ? s_good + 1 : 0;
    if (a <= TS_LOCK_MS && (!thin || s_good >= TS_GOOD_SLOTS)) s_state = TS_LOCKED;
    else if (a > TS_LOCK_MS || s_state == TS_UNSYNCED) s_state = TS_ACQUIRING;
    if (a <= TS_DEADBAND_MS) return 0;
    int32_t corr = thin ? -med / 2 : -med;             /* DT>0: we are ahead -> retard */
    if (thin && corr == 0) corr = med > 0 ? -1 : 1;
    if (corr >  TS_MAX_STEP_MS) corr =  TS_MAX_STEP_MS;
    if (corr < -TS_MAX_STEP_MS) corr = -TS_MAX_STEP_MS;
    utc_slew_ms(corr);
    return corr;
}

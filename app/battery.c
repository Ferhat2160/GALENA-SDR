/* battery.c — see battery.h. */
#include "battery.h"

/* Typical Li-ion / Li-polymer open-circuit voltage against state of charge. */
static const struct { uint16_t mv; uint8_t pct; } T[] = {
    { 3270,   0 }, { 3610,   5 }, { 3690,  10 }, { 3710,  15 }, { 3730,  20 },
    { 3750,  25 }, { 3770,  30 }, { 3790,  35 }, { 3800,  40 }, { 3820,  45 },
    { 3840,  50 }, { 3850,  55 }, { 3870,  60 }, { 3910,  65 }, { 3950,  70 },
    { 3980,  75 }, { 4020,  80 }, { 4080,  85 }, { 4110,  90 }, { 4150,  95 },
    { 4200, 100 },
};
#define NT (int)(sizeof T / sizeof T[0])

int batt_pct_from_mv(uint32_t mv)
{
    if (mv <= T[0].mv) return 0;
    if (mv >= T[NT - 1].mv) return 100;
    int i = 1;
    while (mv > T[i].mv) ++i;
    const int dv = T[i].mv - T[i - 1].mv, dp = T[i].pct - T[i - 1].pct;
    return T[i - 1].pct + (int)(((int)mv - T[i - 1].mv) * dp + dv / 2) / dv;
}

uint32_t batt_avg_push(batt_avg_t *a, uint32_t mv)
{
    if (a->n++ == 0) a->mv = (float)mv;
    else a->mv += 0.25f * ((float)mv - a->mv);
    return (uint32_t)(a->mv + 0.5f);
}

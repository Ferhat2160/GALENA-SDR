/* msi001.c — see msi001.h. Pure register math + write-on-change. */
#include "msi001.h"

typedef struct { uint32_t fmax; uint32_t div_lo; uint32_t if1; uint32_t reg0; uint32_t reg2_extra; } band_t;
static const band_t BANDS[] = {
    {   59999999u, 16, 132000000u, 0x023e10u, 0 },
    {  119999999u, 32, 0,          0x023c20u, 0 },
    {  249999999u, 16, 0,          0x023c40u, 0 },
    {  999999999u,  4, 0,          0x023c80u, 0 },
    { 0xffffffffu,  2, 0,          0x023d00u, 1u << 22 },
};
#define PRE   (4u * MSI001_F_REF_HZ)
#define STEPK 40960u

static const band_t *band_for(uint32_t f)
{
    const band_t *b = BANDS;
    while (f > b->fmax) ++b;
    return b;
}

int msi001_words(uint32_t f, const msi001_gain_t *g, uint32_t w[5])
{
    const band_t *b = band_for(f);
    uint64_t vco = (uint64_t)b->div_lo * ((uint64_t)f + b->if1);
    uint32_t thresh = PRE / (b->div_lo * STEPK);
    uint32_t n = (uint32_t)(vco / PRE);
    uint64_t y = (vco * 4096u * thresh) / PRE - (uint64_t)n * 4096u * thresh;
    uint32_t frac = (uint32_t)(y >> 12), rem = (uint32_t)(y & 0xfffu);
    uint8_t ifg = g ? g->if_gain_db : 40;
    if (ifg > 59) ifg = 59;
    w[0] = b->reg0;
    w[1] = 1u | ((uint32_t)(59u - ifg) << 4)
              | ((g && g->mixer_reduce) ? (1u << 12) : 0)
              | ((g && g->lna_reduce) ? (f < 60000000u ? 0xc00u : 0x2000u) : 0);   /* stock 0x08008668 */
    w[2] = 5u | ((thresh << 4) & 0xffffu) | 0x280000u;
    w[3] = 2u | ((frac << 4) & 0xffffu) | ((n << 16) & 0x3f0000u) | b->reg2_extra;
    w[4] = 3u | ((rem << 4) & 0xffffu);
    return 5;
}

uint32_t msi001_realized_hz(uint32_t f)
{
    const band_t *b = band_for(f);
    uint64_t vco = (uint64_t)b->div_lo * ((uint64_t)f + b->if1);
    uint32_t thresh = PRE / (b->div_lo * STEPK);
    uint64_t n = vco / PRE;
    uint64_t y = (vco * 4096u * thresh) / PRE - n * 4096u * thresh;
    /* f_vco_real = PRE * (n + y / (4096*thresh)) */
    uint64_t vco_r = PRE * n + (PRE * y) / (4096ull * thresh);
    return (uint32_t)(vco_r / b->div_lo - b->if1);
}

static uint32_t s_shadow[5];
static bool s_valid;

void msi001_init(void)
{
    static const uint32_t init[] = { 0x063000, 0x014001, 0x201982, 0x000003, 0x000004,
                                     0x000205, 0x1f4286, 0x023e10, 0x014001 };
    for (unsigned i = 0; i < sizeof init / sizeof init[0]; ++i) msi001_write24(init[i]);
    s_valid = false;
}

uint32_t msi001_tune(uint32_t f, const msi001_gain_t *g)
{
    uint32_t w[5];
    msi001_words(f, g, w);
    for (int i = 0; i < 5; ++i)
        if (!s_valid || w[i] != s_shadow[i]) { msi001_write24(w[i]); s_shadow[i] = w[i]; }
    s_valid = true;
    return msi001_realized_hz(f);
}

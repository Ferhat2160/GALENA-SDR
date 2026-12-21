/* codec_nau88c22.c — register sequence recovered from stock 1.10d by emulating
 * its audio init (0x080091e0 -> 0x08008c20). Keep it verbatim; comments give
 * the WM8978/NAU8822 meaning where known. */
#include "codec_nau88c22.h"

static const struct { uint8_t reg; uint16_t val; } STOCK_INIT[] = {
    { 0,  0x1ff },  /* software reset */
    { 49, 0x006 },  /* output ctrl: SPKBOOST | TSEN (thermal shutdown) */
    { 1,  0x10d },  /* PWR1: DCBUFEN, BIASEN, IOBUFEN, VMIDSEL=75k */
    { 2,  0x1bf },  /* PWR2: HP L/R, BOOST L/R, PGA L/R, ADC L/R */
    { 3,  0x06f },  /* PWR3: SPK L/R, MIX L/R, DAC L/R */
    { 4,  0x010 },  /* audio IF: I2S, 16 bit */
    { 6,  0x000 },  /* clock: slave, MCLK direct */
    { 7,  0x000 },  /* SMPLR code 48k (filters) — stock runs it at 160 kHz */
    { 10, 0x000 },  /* DAC ctrl */
    { 14, 0x108 },  /* ADC: HPF on, 128x OSR */
    { 43, 0x010 },  /* right speaker inverted -> BTL mono speaker */
    { 9,  0x050 },  /* jack detect enable (GPIO2) */
    { 13, 0x0de },  /* jack detect: switch speaker/headphone outputs */
    { 50, 0x001 },  /* L mixer <- DAC L */
    { 51, 0x001 },  /* R mixer <- DAC R */
    { 44, 0x033 },  /* inputs: L/R differential mic pins -> PGA (Q=L, I=R) */
    { 45, 0x180 },  /* L PGA -12 dB, update, zero-cross */
    { 46, 0x180 },  /* R PGA */
    { 65, 0x114 },  /* vendor register (stock value) */
    { 52, 0x180 },  /* HP L vol min (ramped up below) */
    { 53, 0x180 },
    { 55, 0x180 },  /* SPK R vol min */
    { 54, 0x180 },  /* SPK L vol min */
    { 11, 0x1ff },  /* DAC L digital 0 dB */
    { 12, 0x1ff },  /* DAC R digital 0 dB */
    { 15, 0x1ff },  /* ADC L digital 0 dB */
    { 16, 0x1ff },  /* ADC R digital 0 dB */
};

void codec_init(void)
{
    for (unsigned i = 0; i < sizeof STOCK_INIT / sizeof STOCK_INIT[0]; ++i) {
        codec_write(STOCK_INIT[i].reg, STOCK_INIT[i].val);
        if (i == 0) codec_delay_ms(10);
        if (STOCK_INIT[i].reg == 1) codec_delay_ms(50);       /* VMID settle */
    }
}

void codec_set_volume(uint8_t vol)
{
    uint16_t v = 0x180u | (vol & 0x3fu);                   /* update | zero-cross | vol */
    codec_write(53, v); codec_write(52, v); codec_write(55, v); codec_write(54, v);
}

void codec_set_iq_gain(uint8_t pga)
{
    uint16_t v = 0x180u | (pga & 0x3fu);
    codec_write(45, v); codec_write(46, v);
}

void codec_mute(bool on) { codec_write(10, on ? 0x040 : 0x000); }

void codec_set_output(codec_out_t out)
{
    /* stock: mode 0 -> 0x011 (0x0800876c), 1 -> 0x022, 2 -> 0x033 (0x08009012) */
    uint16_t n = out == CODEC_OUT_HP ? 1u : out == CODEC_OUT_SPK ? 2u : 3u;
    codec_write(13, (uint16_t)(n << 4 | n));
}

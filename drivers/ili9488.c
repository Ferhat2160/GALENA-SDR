/* ili9488.c — see ili9488.h. Sequence copied from stock 1.10d; verified against
 * an emulation of stock in host/test_display.c. */
#include "ili9488.h"

typedef struct { uint8_t cmd, n; uint8_t d[15]; } init_t;
static const init_t INIT[] = {
    { 0xE0, 15, {0x00,0x03,0x09,0x08,0x16,0x0A,0x3F,0x78,0x4C,0x09,0x0A,0x08,0x16,0x1A,0x0F} }, /* +gamma */
    { 0xE1, 15, {0x00,0x16,0x19,0x03,0x0F,0x05,0x32,0x45,0x46,0x04,0x0E,0x0D,0x35,0x37,0x0F} }, /* -gamma */
    { 0x0E,  1, {0x0E} },                    /* stock sends this (read cmd, harmless) */
    { 0xC0,  2, {0x17,0x15} },               /* power control 1 */
    { 0xC1,  1, {0x41} },                    /* power control 2 */
    { 0xC5,  3, {0x00,0x12,0x80} },          /* VCOM */
    { 0x36,  1, {0x28} },                    /* MADCTL: MV | BGR -> landscape */
    { 0x3A,  1, {0x66} },                    /* 18 bpp */
    { 0xB0,  1, {0x81} },                    /* interface mode */
    { 0xB1,  2, {0xA0,0x1F} },               /* frame rate */
    { 0xB4,  1, {0x02} },                    /* inversion: 2-dot */
    { 0xB6,  2, {0x02,0x02} },               /* display function */
    { 0xE9,  1, {0x00} },                    /* image function: 24-bit bus off */
    { 0xF7,  4, {0xA9,0x51,0x2C,0x82} },     /* adjust control 3 */
};

void ili9488_init(void)
{
    /* stock: 520 ms settle, RST high 5 ms, low 20 ms, high 150 ms */
    lcd_bus_delay_ms(520);
    lcd_bus_reset_pin(true);  lcd_bus_delay_ms(5);
    lcd_bus_reset_pin(false); lcd_bus_delay_ms(20);
    lcd_bus_reset_pin(true);  lcd_bus_delay_ms(150);
    for (unsigned i = 0; i < sizeof INIT / sizeof INIT[0]; ++i) lcd_bus_cmd(INIT[i].cmd, INIT[i].d, INIT[i].n);
    lcd_bus_cmd(0x11, 0, 0); lcd_bus_delay_ms(120);    /* sleep out */
    lcd_bus_cmd(0x29, 0, 0); lcd_bus_delay_ms(120);    /* display on */
}

void ili9488_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t c[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t p[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    lcd_bus_cmd(0x2A, c, 4);
    lcd_bus_cmd(0x2B, p, 4);
    lcd_bus_cmd(0x2C, 0, 0);
}

void ili9488_sleep(bool on)
{
    if (on) { lcd_bus_cmd(0x28, 0, 0); lcd_bus_cmd(0x10, 0, 0); }
    else    { lcd_bus_cmd(0x11, 0, 0); lcd_bus_delay_ms(120); lcd_bus_cmd(0x29, 0, 0); }
}

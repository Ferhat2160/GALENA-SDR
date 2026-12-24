/* ft6x36.c — see ft6x36.h */
#include "ft6x36.h"

static uint16_t s_x, s_y;

uint8_t ft6x36_init(void)
{
    touch_reset_pin(true);  touch_delay_ms(20);         /* stock: high, 20 ms, low */
    touch_reset_pin(false); touch_delay_ms(10);
    touch_reset_pin(true);  touch_delay_ms(300);        /* release, 300 ms boot */
    uint8_t id = 0;
    if (!touch_i2c_read(0xA3, &id) || (id != 0x36 && id != 0x64)) return 0;
    touch_delay_ms(20);
    static const uint8_t W[][2] = { {0x86,0x01}, {0x87,0x02}, {0x89,0x1E}, {0x88,0x04}, {0xA5,0x01}, {0xA4,0x00} };
    for (unsigned i = 0; i < sizeof W / sizeof W[0]; ++i) touch_i2c_write(W[i][0], W[i][1]);
    return id;
}

static uint16_t filt(uint16_t prev, int v)
{
    int d = v - (int)prev; if (d < 0) d = -d;
    return (d > 5) ? (uint16_t)v : prev;
}

bool ft6x36_poll(touch_t *t)
{
    t->down = false;
    if (touch_int_pin()) return false;
    uint8_t n = 0, xh, xl, yh, yl;
    if (!touch_i2c_read(0x02, &n)) return false;
    t->points = n & 0x0f;
    if (t->points < 1 || t->points > 2) return false;
    if (!touch_i2c_read(0x05, &yh) || !touch_i2c_read(0x06, &yl) ||
        !touch_i2c_read(0x03, &xh) || !touch_i2c_read(0x04, &xl)) return false;
    int sx = ((yh & 0x0f) << 8) | yl;                     /* panel Y -> screen x */
    if (sx > 480) sx = 480;
    int px = ((xh & 0x0f) << 8) | xl;                     /* panel X -> screen y = 320 - X */
    if (px > 320) px = 320;
    int sy = 320 - px;
    s_x = filt(s_x, sx);
    s_y = filt(s_y, sy);
    t->x = s_x; t->y = s_y;
    t->two = false;
    if (t->points == 2) {                                  /* second finger: registers 0x09..0x0C, mapped like the first */
        uint8_t x2h, x2l, y2h, y2l;
        if (touch_i2c_read(0x0B, &y2h) && touch_i2c_read(0x0C, &y2l) && touch_i2c_read(0x09, &x2h) && touch_i2c_read(0x0A, &x2l)) {
            int sx2 = ((y2h & 0x0f) << 8) | y2l; if (sx2 > 480) sx2 = 480;
            int px2 = ((x2h & 0x0f) << 8) | x2l; if (px2 > 320) px2 = 320;
            t->x2 = (uint16_t)sx2; t->y2 = (uint16_t)(320 - px2);
            t->two = t->x2 >= 1 && t->x2 <= 478 && t->y2 >= 1 && t->y2 <= 318;
        }
    }
    t->down = (s_x >= 1 && s_x <= 478 && s_y >= 1 && s_y <= 318);
    return t->down;
}

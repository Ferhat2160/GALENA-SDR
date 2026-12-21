/* ili9488.h — ILI9488 480x320 panel on SPI3, init = stock 1.10d (0x0801cbf8).
 * Interface: 4-wire SPI, 8-bit, 18 bpp (COLMOD 0x66) => 3 bytes per pixel
 * (R,G,B; top 6 bits used). MADCTL 0x28 (row/col exchange, BGR) = landscape.
 * Columns (0x2A) = x 0..479, pages (0x2B) = y 0..319. */
#ifndef ILI9488_H
#define ILI9488_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define LCD_W 480
#define LCD_H 320

/* ---- board transport (hal/lcd_bus.c; host fake in host/) ---- */
void lcd_bus_reset_pin(bool high);                        /* PD1 */
void lcd_bus_delay_ms(uint32_t ms);
void lcd_bus_cmd(uint8_t cmd, const uint8_t *data, size_t n);   /* DC low for cmd, high for data; CS framed */
void lcd_bus_pixels_begin(void);                          /* after RAMWR: CS low, DC high */
void lcd_bus_pixels(const uint8_t *rgb, size_t nbytes);   /* may be async (DMA); buffer must stay valid until next call/end */
void lcd_bus_pixels_end(void);                            /* wait for completion, CS high */

void ili9488_init(void);
void ili9488_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);  /* inclusive, then RAMWR */
void ili9488_sleep(bool on);
#endif

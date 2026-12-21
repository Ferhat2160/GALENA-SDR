/* gfx.h — frame-buffer-less 18-bpp graphics for the ILI9488.
 * Everything is drawn as rectangular windows streamed row-strip by row-strip
 * through two DMA strip buffers (rendering of strip N+1 overlaps the DMA of N).
 * Portable: runs against the real SPI bus or the host fake panel. */
#ifndef GFX_H
#define GFX_H
#include <stdint.h>
#include <stddef.h>

typedef uint32_t gfx_color_t;                 /* 0xRRGGBB */
#define RGB(r,g,b) ((gfx_color_t)(((r) << 16) | ((g) << 8) | (b)))

typedef struct {
    uint8_t w, h;                             /* cell size (monospace) */
    const char *chars;                        /* glyphs present, in order */
    const uint8_t *data;                      /* 4 bpp alpha, 2 px/byte, row-major w*h */
    const uint32_t *offs;                     /* byte offset of each glyph */
} gfx_font_t;

extern const gfx_font_t font_tiny, font_small, font_med, font_big, font_freq;
extern const gfx_font_t font_title, font_sub;  /* splash glyphs only */

/* Row renderer: fill `w` pixels (3 bytes each) for row `row` (0-based in the window). */
typedef void (*gfx_row_fn)(int row, uint8_t *rgb, int w, void *ctx);

void gfx_init(void);
void gfx_rows(int x, int y, int w, int h, gfx_row_fn fn, void *ctx);
void gfx_fill(int x, int y, int w, int h, gfx_color_t c);
int  gfx_text(int x, int y, const gfx_font_t *f, const char *s, gfx_color_t fg, gfx_color_t bg);
/* Fixed-width field: pads/clears to `cells` characters so old text never lingers. */
int  gfx_text_field(int x, int y, const gfx_font_t *f, const char *s, int cells, gfx_color_t fg, gfx_color_t bg);
int  gfx_text_width(const gfx_font_t *f, const char *s);
void gfx_rect(int x, int y, int w, int h, gfx_color_t c);  /* 1 px outline */

static inline void gfx_put(uint8_t *p, gfx_color_t c)
{
#ifdef LCD_SWAP_RB                            /* bench switch if red/blue appear swapped */
    p[0] = (uint8_t)c; p[1] = (uint8_t)(c >> 8); p[2] = (uint8_t)(c >> 16);
#else
    p[0] = (uint8_t)(c >> 16); p[1] = (uint8_t)(c >> 8); p[2] = (uint8_t)c;
#endif
}
#endif

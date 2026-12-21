/* lcd_bus.c — ILI9488 transport + backlight, register values as stock 1.10d:
 *   SPI3 (0x0801cb0a): CFG1 DSIZE=8 bit, TXDMAEN, MBR /2; CFG2 MASTER, CPOL, CPHA,
 *        SSM, SSIOP; kernel = pll1_q 120 MHz (SPI123SEL=0, stock default) -> 60 MHz SCK
 *   pins: PC10 SCK, PC11 MISO, PC12 MOSI (AF6); PA15 CS, PD0 DC, PD1 RST (GPIO)
 *   pixels: DMA1 Stream2 <- DMAMUX1 ch2 = 62 (SPI3_TX), 8-bit, very high prio (0x0801ce50)
 *   backlight (0x08009880): TIM4 CH3 on PB8 AF2, PSC 2, ARR 1279 -> 62.5 kHz */
#include "hal.h"
#include "ili9488.h"

#define CS(v)  (GPIOA->BSRR = (v) ? (1u << 15) : (1u << 31))
#define DC(v)  (GPIOD->BSRR = (v) ? (1u << 0)  : (1u << 16))

static volatile bool s_dma_busy;

static void gpio_af(GPIO_TypeDef *p, uint32_t pin, uint32_t af)
{
    p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(0xfu << ((pin & 7) * 4))) | (af << ((pin & 7) * 4));
    p->MODER = (p->MODER & ~(3u << (2 * pin))) | (2u << (2 * pin));
    p->OSPEEDR |= 3u << (2 * pin);
}
static void gpio_out(GPIO_TypeDef *p, uint32_t pin, bool v)
{
    p->BSRR = v ? (1u << pin) : (1u << (pin + 16));
    p->MODER = (p->MODER & ~(3u << (2 * pin))) | (1u << (2 * pin));
    p->OSPEEDR |= 3u << (2 * pin);
}

void lcd_bus_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_SPI3EN | RCC_APB1LENR_TIM4EN;
    RCC->AHB1ENR  |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    RCC->D2CCIP1R &= ~RCC_D2CCIP1R_SPI123SEL;          /* pll1_q (stock default) */

    gpio_af(GPIOC, 10, 6); gpio_af(GPIOC, 11, 6); gpio_af(GPIOC, 12, 6);
    gpio_out(GPIOA, 15, 1); gpio_out(GPIOD, 0, 1); gpio_out(GPIOD, 1, 1);

    SPI3->CR1 = 0;
    SPI3->CFG1 = (7u << SPI_CFG1_DSIZE_Pos) | SPI_CFG1_TXDMAEN;           /* MBR=0: /2 */
    SPI3->CFG2 = SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_SSM | SPI_CFG2_SSIOP | SPI_CFG2_MASTER;
    SPI3->CR2 = 0;                                                         /* TSIZE 0: endless */
    SPI3->CR1 = SPI_CR1_SPE;

    /* backlight PWM */
    gpio_af(GPIOB, 8, 2);
    TIM4->PSC = 2; TIM4->ARR = 1279; TIM4->CCR3 = 639;
    TIM4->CCMR2 = (TIM4->CCMR2 & ~0xffu) | 0x68u;                          /* PWM1, preload */
    TIM4->CCER |= TIM_CCER_CC3E;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void lcd_backlight(uint8_t percent)
{
    if (percent > 100) percent = 100;
    TIM4->CCR3 = 1279u * percent / 100u;            /* stock: 50 % -> 639 */
}

static void spi_wait_txc(void)
{
    while (!(SPI3->SR & SPI_SR_TXC)) {}
    while (SPI3->SR & SPI_SR_RXP) (void)*(volatile uint8_t *)&SPI3->RXDR;  /* drain */
    SPI3->IFCR = SPI_IFCR_OVRC | SPI_IFCR_UDRC | SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
}

static void spi_byte(uint8_t b)
{
    SPI3->CR1 |= SPI_CR1_CSTART;
    *(volatile uint8_t *)&SPI3->TXDR = b;
    spi_wait_txc();
}

void lcd_bus_reset_pin(bool high) { GPIOD->BSRR = high ? (1u << 1) : (1u << 17); }
void lcd_bus_delay_ms(uint32_t ms) { board_delay_ms(ms); }

void lcd_bus_cmd(uint8_t cmd, const uint8_t *d, size_t n)
{
    DC(0); CS(0);
    spi_byte(cmd);
    CS(1);
    if (n) {
        DC(1); CS(0);
        for (size_t i = 0; i < n; ++i) spi_byte(d[i]);
        CS(1);
    }
}

static void dma_wait(void)
{
    if (!s_dma_busy) return;
    while (!(DMA1->LISR & DMA_LISR_TCIF2)) {}
    DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    s_dma_busy = false;
}

void lcd_bus_pixels_begin(void) { DC(1); CS(0); SPI3->CR1 |= SPI_CR1_CSTART; }

void lcd_bus_pixels(const uint8_t *rgb, size_t n)
{
    dma_wait();                                                   /* previous strip done */
    DMA1_Stream2->CR = 0; while (DMA1_Stream2->CR & DMA_SxCR_EN) {}
    DMAMUX1_Channel2->CCR = 62;                                   /* SPI3_TX */
    DMA1_Stream2->PAR = (uint32_t)&SPI3->TXDR;
    DMA1_Stream2->M0AR = (uint32_t)rgb;                           /* .d2_dma: non-cacheable */
    DMA1_Stream2->NDTR = (uint32_t)n;
    DMA1_Stream2->FCR = 0;
    DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    DMA1_Stream2->CR = (1u << DMA_SxCR_DIR_Pos) | DMA_SxCR_MINC | (3u << DMA_SxCR_PL_Pos) | DMA_SxCR_EN;
    s_dma_busy = true;
}

void lcd_bus_pixels_end(void)
{
    dma_wait();
    spi_wait_txc();
    CS(1);
}

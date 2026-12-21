/* fram.c — SPI FRAM on SPI2, as stock 1.10d.
 *   PB12 CS (output, pull-up, idle high), PB13 SCK / PB14 MISO / PB15 MOSI AF5
 *   (stock GPIO + SPI set-up 0x08012360: CFG1 = 0x40000007 -> /32, 8-bit;
 *   CFG2 = SSM | SSIOP | MASTER | MIDI 15, mode 0, MSB first).
 *   Commands as stock 0x08010c44 (write) / 0x08010c8c (read) / 0x08010cc4 (status):
 *   WREN 0x06 in its own CS frame, then WRITE 0x02 a15..8 a7..0 data...;
 *   READ 0x03 a15..8 a7..0 -> data...; 16-bit addresses (stock uses up to ~0x7A50,
 *   so the part is at least 32 KB). CS high is followed by a 5 us wait (0x08012464). */
#include "hal.h"

#define CS_LOW()  (GPIOB->BSRR = 1u << (12 + 16))
#define CS_HIGH() do { GPIOB->BSRR = 1u << 12; board_delay_us(5); } while (0)

static bool s_ok;

static uint8_t xfer(uint8_t b)
{
    SPI2->CR1 |= SPI_CR1_CSTART;
    *(volatile uint8_t *)&SPI2->TXDR = b;
    for (uint32_t t0 = DWT->CYCCNT; !(SPI2->SR & SPI_SR_TXC);)
        if (DWT->CYCCNT - t0 > clock_cpu_hz() / 20u) { s_ok = false; return 0xff; }
        /* 50 ms: one byte takes 2 us, but the SAI DMA IRQ can preempt for ~3 ms
         * (bench: a 1 ms limit failed an autosave during FT8 and left a bad CRC) */
    uint8_t r = 0xff;
    while (SPI2->SR & SPI_SR_RXP) r = *(volatile uint8_t *)&SPI2->RXDR;
    SPI2->IFCR = SPI_IFCR_OVRC | SPI_IFCR_UDRC | SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_MODFC;
    return r;
}

static void gpio_af5(uint32_t pin)
{
    GPIOB->MODER  = (GPIOB->MODER & ~(3u << (2 * pin))) | (2u << (2 * pin));
    GPIOB->PUPDR &= ~(3u << (2 * pin));
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xfu << ((pin - 8) * 4))) | (5u << ((pin - 8) * 4));
}

bool fram_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    GPIOB->BSRR = 1u << 12;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 24)) | (1u << 24);
    GPIOB->OSPEEDR |= 2u << 24;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << 24)) | (1u << 24);
    gpio_af5(13); gpio_af5(14); gpio_af5(15);
    RCC->APB1LENR |= RCC_APB1LENR_SPI2EN; (void)RCC->APB1LENR;

    SPI2->CR1 = 0;
    SPI2->CFG1 = 0; SPI2->CFG2 = 0; SPI2->IER = 0;
    SPI2->CFG1 = (4u << SPI_CFG1_MBR_Pos) | 7u;               /* /32, 8-bit (stock 0x40000007) */
    SPI2->CFG2 = SPI_CFG2_SSM | SPI_CFG2_SSIOP | SPI_CFG2_MASTER | (15u << SPI_CFG2_MIDI_Pos);
    SPI2->CR2 = 0;                                             /* TSIZE 0 */
    /* SSI stays 0: with SSIOP (SS active high) SSI = 1 would assert the internal SS
     * on a master -> mode fault, SPE cleared (bench: "FRAM not answering"). */
    SPI2->CR1 = SPI_CR1_SPE;
    s_ok = true;
    (void)xfer(0xff);                                          /* settle; detects a dead bus */
    return s_ok;
}

/* RDID (0x9F): Cypress/Fujitsu parts answer 7f.. or 04/c2 manufacturer + density;
 * returned for the log only (the layout does not depend on it). */
uint32_t fram_id(void)
{
    CS_LOW(); (void)xfer(0x9f);
    uint32_t id = 0;
    for (int i = 0; i < 4; ++i) id = id << 8 | xfer(0);
    CS_HIGH();
    return id;
}

bool fram_read(uint16_t addr, void *dst, uint32_t n)
{
    uint8_t *p = dst;
    s_ok = true;
    CS_LOW(); (void)xfer(0x03); (void)xfer((uint8_t)(addr >> 8)); (void)xfer((uint8_t)addr);
    while (n--) *p++ = xfer(0xff);
    CS_HIGH();
    return s_ok;
}

bool fram_write(uint16_t addr, const void *src, uint32_t n)
{
    const uint8_t *p = src;
    s_ok = true;
    CS_LOW(); (void)xfer(0x06); CS_HIGH();
    CS_LOW(); (void)xfer(0x02); (void)xfer((uint8_t)(addr >> 8)); (void)xfer((uint8_t)addr);
    while (n--) (void)xfer(*p++);
    CS_HIGH();
    return s_ok;
}

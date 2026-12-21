/* touch_i2c.c — I2C3 for the FT6x36 touch controller, as stock 1.10d:
 *   SCL PA8 / SDA PC9 (AF4, open drain), RST PC7, INT PC8 (input, pull-up),
 *   TIMINGR 0x40912732 (stock HAL init 0x0802089a), kernel clock = PCLK1.
 * Every wait has a timeout so a missing/stuck controller can never hang boot. */
#include "hal.h"
#include "ft6x36.h"

#define ADDR7 0x38u

static void pin_af_od(GPIO_TypeDef *p, uint32_t pin)
{
    p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(0xfu << ((pin & 7) * 4))) | (4u << ((pin & 7) * 4));
    p->OTYPER |= 1u << pin;
    p->PUPDR = (p->PUPDR & ~(3u << (2 * pin))) | (1u << (2 * pin));
    p->MODER = (p->MODER & ~(3u << (2 * pin))) | (2u << (2 * pin));
}

void touch_bus_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_I2C3EN; (void)RCC->APB1LENR;
    pin_af_od(GPIOA, 8); pin_af_od(GPIOC, 9);
    GPIOC->MODER = (GPIOC->MODER & ~(3u << 14)) | (1u << 14);              /* PC7 RST out */
    GPIOC->MODER &= ~(3u << 16);                                           /* PC8 INT in */
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << 16)) | (1u << 16);
    I2C3->CR1 = 0;
    I2C3->TIMINGR = 0x40912732u;
    I2C3->CR1 = I2C_CR1_PE;
}

static bool wait_flag(uint32_t flag)
{
    uint32_t t0 = board_millis();
    while (!(I2C3->ISR & flag)) {
        if (I2C3->ISR & I2C_ISR_NACKF) { I2C3->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF; return false; }
        if (board_millis() - t0 > 3) {                                     /* recover */
            I2C3->CR1 = 0; __DSB(); I2C3->CR1 = I2C_CR1_PE;
            return false;
        }
    }
    return true;
}

bool touch_i2c_read(uint8_t reg, uint8_t *val)
{
    I2C3->CR2 = (ADDR7 << 1) | (1u << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_TXIS)) return false;
    I2C3->TXDR = reg;
    if (!wait_flag(I2C_ISR_TC)) return false;
    I2C3->CR2 = (ADDR7 << 1) | I2C_CR2_RD_WRN | (1u << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_RXNE)) return false;
    *val = (uint8_t)I2C3->RXDR;
    if (!wait_flag(I2C_ISR_STOPF)) return false;
    I2C3->ICR = I2C_ICR_STOPCF;
    return true;
}

bool touch_i2c_write(uint8_t reg, uint8_t val)
{
    I2C3->CR2 = (ADDR7 << 1) | (2u << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_TXIS)) return false;
    I2C3->TXDR = reg;
    if (!wait_flag(I2C_ISR_TXIS)) return false;
    I2C3->TXDR = val;
    if (!wait_flag(I2C_ISR_STOPF)) return false;
    I2C3->ICR = I2C_ICR_STOPCF;
    return true;
}

void touch_reset_pin(bool high) { GPIOC->BSRR = high ? (1u << 7) : (1u << 23); }
bool touch_int_pin(void) { return (GPIOC->IDR >> 8) & 1u; }
void touch_delay_ms(uint32_t ms) { board_delay_ms(ms); }

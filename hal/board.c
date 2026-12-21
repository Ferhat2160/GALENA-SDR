/* board.c — GPIO + bit-banged buses, all timings/idle levels as stock 1.10d.
 *   MSI001  PA4 latch (idle LOW, pulse high after 24 bits), PA5 clk, PA7 data
 *   NAU88C22 PB6 CS (idle high), PB3 clk, PB5 data — 16-bit words
 *   ShiftReg PD10 latch (low during shift), PD13 clk, PD12 data — 8-bit
 * Each bus clocks data on the rising edge, 1 us half-period, 100 us after word. */
#include "hal.h"
#include "msi001.h"
#include "codec_nau88c22.h"
#include "frontend.h"

static volatile uint32_t s_ms;

static void mode(GPIO_TypeDef *p, uint32_t pin, uint32_t m)   /* 0 in,1 out,2 af,3 an */
{ p->MODER = (p->MODER & ~(3u << (2 * pin))) | (m << (2 * pin)); }
static void speed(GPIO_TypeDef *p, uint32_t pin, uint32_t s)
{ p->OSPEEDR = (p->OSPEEDR & ~(3u << (2 * pin))) | (s << (2 * pin)); }
static void af(GPIO_TypeDef *p, uint32_t pin, uint32_t a)
{ p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(0xfu << ((pin & 7) * 4))) | (a << ((pin & 7) * 4)); mode(p, pin, 2); speed(p, pin, 3); }
static void pull(GPIO_TypeDef *p, uint32_t pin, uint32_t u)   /* 0 none,1 up,2 down */
{ p->PUPDR = (p->PUPDR & ~(3u << (2 * pin))) | (u << (2 * pin)); }
static inline void set(GPIO_TypeDef *p, uint32_t pin, bool v) { p->BSRR = v ? (1u << pin) : (1u << (pin + 16)); }

void board_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT, n = us * (clock_cpu_hz() / 1000000u);
    while (DWT->CYCCNT - start < n) {}
}
void board_delay_ms(uint32_t ms) { while (ms--) board_delay_us(1000); }
uint32_t board_millis(void) { return s_ms; }

void SysTick_Handler(void) { s_ms++; app_tick_1khz(); usb_tick_1khz(); }

void board_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;           /* Cortex-M7: CYCCNT may stay locked without a debugger */
    DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN
                  | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN | RCC_AHB4ENR_GPIOHEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_D2SRAM1EN | RCC_AHB2ENR_D2SRAM2EN | RCC_AHB2ENR_D2SRAM3EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_SAI1EN;
    (void)RCC->APB2ENR;

    /* keep the 3.3 V rail on (PC6) first */
    set(GPIOC, 6, 1); mode(GPIOC, 6, 1);

    /* SAI1 PE2 MCLK, PE3 SD_B (IQ in), PE4 FS, PE5 SCK, PE6 SD_A (audio out): AF6 */
    for (uint32_t p = 2; p <= 6; ++p) af(GPIOE, p, 6);

    /* MSI001: PA4/PA5/PA7 outputs, all idle low (stock) */
    set(GPIOA, 4, 0); set(GPIOA, 5, 0); set(GPIOA, 7, 0);
    mode(GPIOA, 4, 1); mode(GPIOA, 5, 1); mode(GPIOA, 7, 1);
    /* codec: PB3/PB5/PB6 outputs, idle high (stock) */
    set(GPIOB, 3, 1); set(GPIOB, 5, 1); set(GPIOB, 6, 1);
    mode(GPIOB, 3, 1); mode(GPIOB, 5, 1); mode(GPIOB, 6, 1);
    /* shift register: PD10/PD12/PD13 outputs, idle low (stock) */
    set(GPIOD, 10, 0); set(GPIOD, 12, 0); set(GPIOD, 13, 0);
    mode(GPIOD, 10, 1); mode(GPIOD, 12, 1); mode(GPIOD, 13, 1);
    /* band switch lines PE10..PE15, preamp PE0, speaker enable PE1 */
    for (uint32_t p = 10; p <= 15; ++p) mode(GPIOE, p, 1);
    set(GPIOE, 0, 0); mode(GPIOE, 0, 1);
    set(GPIOE, 1, 0); mode(GPIOE, 1, 1);
    /* encoders PC0..PC3: inputs with pull-ups (PA1, the knob ladder, is set up by input.c) */
    for (uint32_t p = 0; p <= 3; ++p) { mode(GPIOC, p, 0); pull(GPIOC, p, 1); }

    SysTick_Config(clock_cpu_hz() / 1000u);
    NVIC_SetPriority(SysTick_IRQn, 2);
}

void board_speaker(bool on) { set(GPIOE, 1, on); }

/* ---- bus transports used by the portable drivers ------------------------- */
void msi001_write24(uint32_t w)
{
    set(GPIOA, 4, 0);
    for (int i = 23; i >= 0; --i) {
        set(GPIOA, 7, (w >> i) & 1u);
        set(GPIOA, 5, 0); board_delay_us(1);
        set(GPIOA, 5, 1); board_delay_us(1);
    }
    set(GPIOA, 7, 0);
    set(GPIOA, 4, 1);                 /* latch */
    set(GPIOA, 5, 0);
    board_delay_us(100);
    set(GPIOA, 4, 0);
}

void codec_write(uint8_t reg, uint16_t data)
{
    uint16_t w = (uint16_t)(((reg & 0x7fu) << 9) | (data & 0x1ffu));
    set(GPIOB, 6, 0);
    for (int i = 15; i >= 0; --i) {
        set(GPIOB, 5, (w >> i) & 1u);
        set(GPIOB, 3, 0); board_delay_us(1);
        set(GPIOB, 3, 1); board_delay_us(1);
    }
    set(GPIOB, 5, 0);
    set(GPIOB, 6, 1);
    set(GPIOB, 3, 0);
    board_delay_us(100);
}
void codec_delay_ms(uint32_t ms) { board_delay_ms(ms); }

void fe_sr_write(uint8_t b)
{
    set(GPIOD, 10, 0);
    for (int i = 7; i >= 0; --i) {
        set(GPIOD, 12, (b >> i) & 1u);
        set(GPIOD, 13, 0); board_delay_us(1);
        set(GPIOD, 13, 1); board_delay_us(1);
    }
    set(GPIOD, 12, 0);
    set(GPIOD, 10, 1);               /* latch */
    set(GPIOD, 13, 0);
    board_delay_us(100);
}
void fe_bpf_lines(uint8_t v)
{
    uint32_t setm = (uint32_t)(v & 0x3fu) << 10, clr = (~(uint32_t)v & 0x3fu) << 10;
    GPIOE->BSRR = setm | (clr << 16);
}
void fe_preamp(bool on) { set(GPIOE, 0, on); }
/* Stock holds the 3.3 V regulator on with PC6 (set first thing at 0x080093a0); the
 * power-off path releases it. On USB power the board may stay up: then we just stop. */
void board_power_off(void)
{
    __disable_irq();
    set(GPIOC, 6, 0);
    set(GPIOE, 1, 0);                                /* speaker amp off */
    /* If something else (USB VBUS) keeps the MCU powered, the radio only looks off:
     * keep feeding the watchdog, and restart when the power button is pressed again
     * (bench 2026-12-12: without this it needed a battery disconnect to come back). */
    while ((GPIOC->IDR >> 13) & 1u) { IWDG1->KR = 0xAAAA; }          /* wait for the release */
    for (uint32_t quiet = 0;;) {
        IWDG1->KR = 0xAAAA;
        board_delay_us(1000);
        if ((GPIOC->IDR >> 13) & 1u) { if (++quiet >= 50) NVIC_SystemReset(); }   /* 50 ms press */
        else quiet = 0;
    }
}
void fe_delay_us(uint32_t us) { board_delay_us(us); }

/* ---- MPU + caches ---------------------------------------------------------- */
void mpu_cache_init(void)
{
    __DMB();
    MPU->CTRL = 0;
    /* region 0: D2 SRAM 0x30000000, 256 KB, normal non-cacheable, shareable (DMA buffers) */
    MPU->RNR  = 0;
    MPU->RBAR = 0x30000000u;
    MPU->RASR = (1u << MPU_RASR_XN_Pos) | (3u << MPU_RASR_AP_Pos) | (1u << MPU_RASR_TEX_Pos)
              | (1u << MPU_RASR_S_Pos) | (0u << MPU_RASR_C_Pos) | (0u << MPU_RASR_B_Pos)
              | (17u << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk;          /* 2^(17+1) */
    MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
    __DSB(); __ISB();
    SCB_EnableICache();
    SCB_EnableDCache();
}

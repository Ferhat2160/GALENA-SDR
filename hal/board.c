/* board.c — GPIO + bit-banged buses, all timings/idle levels as stock 1.10d.
 *   MSI001  PA4 latch (idle LOW, pulse high after 24 bits), PA5 clk, PA7 data
 *   NAU88C22 PB6 CS (idle high), PB3 clk, PB5 data — 16-bit words
 *   ShiftReg PD10 latch (low during shift), PD13 clk, PD12 data — 8-bit
 * Each bus clocks data on the rising edge, 1 us half-period, 100 us after word. */
#include "hal.h"
#include <stdio.h>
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
/* Power off as stock 1.10d does it (0x08009904): the MCU is not switched off by
 * releasing PC6 (that only drops the 3.3 V rail: the screen goes dark but the CPU
 * keeps running from the battery, bench 2026-12-14). Stock waits for the button
 * release, resets the clock tree to HSI (0x08001830), releases every peripheral and
 * puts the MCU in Standby with wake-up pin 4 (PC13, the power button) armed: a
 * press wakes it through a reset, i.e. a normal boot.
 * The independent watchdog keeps counting in Standby (option byte default) and
 * would wake the radio ~8 s later: BKP8R marks the power-off, and
 * board_off_check() at the next boot sends a watchdog wake-up back to Standby,
 * where it then stays (the watchdog is not running after that reset).
 * Fallback: if the chip only reaches Stop (or does not sleep at all), the button
 * still restarts it: EXTI13 (PC13 rising) ends the WFI, and a press then resets
 * the MCU. The next boot logs which of the two happened, and what woke the CPU.
 * Bench 2026-12-14: with this sequence the radio reaches Standby ("power-on: from
 * Standby", CPUCR SBF). Two earlier tries did not: a SysTick left pending kept
 * the CPU awake, and with WFE + an EXTI event instead of WFI the D1 domain never
 * entered Standby. */
#define OFF_MAGIC 0x0FF0B007u

static bool pc13_pressed(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN; (void)RCC->AHB4ENR;
    return (GPIOC->IDR >> 13) & 1u;
}

__attribute__((noreturn)) void board_standby(void)
{
    __disable_irq();
    SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;
    /* a SysTick that fired while interrupts were off stays pending and would end
     * every WFI/WFE at once (first bench try: the CPU never slept) */
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (uint32_t i = 0; i < 8; ++i) { NVIC->ICER[i] = 0xffffffffu; NVIC->ICPR[i] = 0xffffffffu; }
    SCB_DisableDCache();
    SCB_DisableICache();

    /* clock tree back to HSI, PLLs and HSE off (stock 0x08001830), then leave the
     * VOS0 overdrive (clock.c sets it for 480 MHz) */
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CFGR = 0;
    while (RCC->CFGR & RCC_CFGR_SWS) {}
    RCC->CR &= 0xEAF6FFFFu;                          /* HSE, CSS, PLL1/2/3 off (stock mask) */
    RCC->D1CFGR = 0; RCC->D2CFGR = 0; RCC->D3CFGR = 0;
    RCC->CIER = 0;
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN; (void)RCC->APB4ENR;
    if (SYSCFG->PWRCR & SYSCFG_PWRCR_ODEN) {
        SYSCFG->PWRCR &= ~SYSCFG_PWRCR_ODEN;
        for (uint32_t t = 0; t < 100000u && !(PWR->D3CR & PWR_D3CR_VOSRDY); ++t) {}
    }
    /* fallback wake: EXTI13 <- PC13 rising, as an interrupt that is enabled in the
     * NVIC but masked by PRIMASK: it ends a WFI without running a handler */
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~(0xfu << 4)) | (2u << 4);
    EXTI->RTSR1 |= 1u << 13;
    EXTI_D1->EMR1 &= ~(1u << 13);
    EXTI_D1->PR1 = 1u << 13;
    EXTI_D1->IMR1 |= 1u << 13;
    NVIC->ICPR[EXTI15_10_IRQn >> 5] = 1u << (EXTI15_10_IRQn & 31);
    NVIC->ISER[EXTI15_10_IRQn >> 5] = 1u << (EXTI15_10_IRQn & 31);

    /* release every peripheral (stock clears all enables): D2 and D3 only enter
     * DStandby when the CPU has no peripheral allocated there */
    RCC->AHB3ENR = 0; RCC->AHB1ENR = 0; RCC->AHB2ENR = 0; RCC->AHB4ENR = 0;
    RCC->APB3ENR = 0; RCC->APB1LENR = 0; RCC->APB1HENR = 0; RCC->APB2ENR = 0; RCC->APB4ENR = 0;
    RCC->AHB3LPENR = 0; RCC->AHB1LPENR = 0; RCC->AHB2LPENR = 0; RCC->AHB4LPENR = 0;
    RCC->APB3LPENR = 0; RCC->APB1LLPENR = 0; RCC->APB1HLPENR = 0; RCC->APB2LPENR = 0; RCC->APB4LPENR = 0;
    __DSB();
    /* wake-up pin 4 = PC13: rising edge (pressed = high), no pull (stock mask 0xF000C0C0) */
    PWR->WKUPEPR &= ~PWR_WKUPEPR_WKUPEN4;
    PWR->WKUPCR = PWR_WKUPCR_WKUPC4;
    PWR->WKUPEPR = (PWR->WKUPEPR & 0xF000C0C0u) | PWR_WKUPEPR_WKUPEN4;
    PWR->CPUCR |= PWR_CPUCR_CSSF;                    /* clear the old Standby/Stop flags */
    PWR->CPUCR |= PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3;
    DBGMCU->CR = 0;                                  /* no debug clocks kept in low power */
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB(); __ISB();
    /* what ended the first WFI, for the boot log if Standby is not reached */
    uint32_t wakes = 0, icsr = 0, ispr = 0, pr = 0, cpucr = 0;
    for (;;) {
        __WFI();                                     /* Standby: never returns (wake = reset) */
        if (!wakes++) {
            icsr = SCB->ICSR; pr = EXTI_D1->PR1 | EXTI_D1->PR2 | EXTI_D1->PR3; cpucr = PWR->CPUCR;
            for (uint32_t i = 0; i < 8; ++i) if (NVIC->ISPR[i]) { ispr = (i << 28) | (NVIC->ISPR[i] & 0x0fffffffu); break; }
        }
        if (pc13_pressed()) {                        /* Stop or no sleep: the button restarts */
            RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; (void)RCC->APB4ENR;
            PWR->CR1 |= PWR_CR1_DBP;
            RTC->BKP9R = 0x57090000u | (cpucr & 0xffffu);
            RTC->BKP10R = wakes; RTC->BKP11R = icsr; RTC->BKP12R = ispr; RTC->BKP13R = pr;
            RTC->BKP14R = PWR->CPUCR;
            NVIC_SystemReset();
        }
        RCC->AHB4ENR = 0;
        EXTI_D1->PR1 = 1u << 13;
        NVIC->ICPR[EXTI15_10_IRQn >> 5] = 1u << (EXTI15_10_IRQn & 31);
    }
}

void board_power_off(void)
{
    __disable_irq();
    set(GPIOE, 1, 0);                                /* speaker amp off */
    set(GPIOC, 6, 0);                                /* 3.3 V rail off (screen, tuner, codec) */
    while ((GPIOC->IDR >> 13) & 1u) { IWDG1->KR = 0xAAAA; }          /* wait for the release */
    board_delay_ms(20);                              /* button bounce: no wake-up at once */
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; (void)RCC->APB4ENR;
    PWR->CR1 |= PWR_CR1_DBP;
    RTC->BKP8R = OFF_MAGIC;
    RTC->BKP9R = 0; RTC->BKP15R = 0;
    board_standby();
}

/* First thing at boot (backup domain access on, clocks at reset state). */
static char s_off_msg[200];
void board_off_check(void)
{
    if (RTC->BKP8R != OFF_MAGIC) return;
    bool pressed = (GPIOC->IDR >> 13) & 1u;
    if ((RCC->RSR & RCC_RSR_IWDG1RSTF) && !pressed) {
        RCC->RSR |= RCC_RSR_RMVF;                    /* not a hang: do not report it next boot */
        RTC->BKP15R++;                               /* watchdog wake-ups, for the boot log */
        board_standby();                             /* the watchdog woke us: stay off */
    }
    uint32_t cpucr = PWR->CPUCR, fb = RTC->BKP9R;
    RTC->BKP8R = 0; RTC->BKP9R = 0;
    if ((fb >> 16) == 0x5709u)
        snprintf(s_off_msg, sizeof s_off_msg, "power-on: button after power-off, Standby NOT reached: "
                 "%lu watchdog wake-ups, then %lu WFI returns, first: CPUCR 0x%04lx ICSR 0x%08lx ISPR 0x%08lx EXTI PR 0x%08lx; CPUCR at button 0x%04lx",
                 (unsigned long)RTC->BKP15R, (unsigned long)RTC->BKP10R, (unsigned long)(fb & 0xffffu), (unsigned long)RTC->BKP11R,
                 (unsigned long)RTC->BKP12R, (unsigned long)RTC->BKP13R, (unsigned long)(RTC->BKP14R & 0xffffu));
    else
        snprintf(s_off_msg, sizeof s_off_msg, "power-on: from %s after power-off (CPUCR 0x%04lx, %lu watchdog wake-ups)",
                 (cpucr & PWR_CPUCR_SBF) ? "Standby" : "an unknown state", (unsigned long)(cpucr & 0xffffu),
                 (unsigned long)RTC->BKP15R);
}
const char *board_off_report(void) { return s_off_msg[0] ? s_off_msg : NULL; }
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

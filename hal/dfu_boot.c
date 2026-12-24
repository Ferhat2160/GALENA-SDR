/* dfu_boot.c — enter the STM32 ROM USB DFU bootloader, as stock 1.10d does.
 *
 * Stock (1.10d), very early in main, before the clock tree is set up:
 *   0x080092fc  PC6 (3V3_ON power hold) and PE1 (Vspk_ON) made outputs
 *   0x080093a0  PC6 high (and PD9), then a ~250 ms busy wait (0x08002cfc, 250)
 *   0x080093c8  PE1 high (speaker amplifier on)
 *   0x08007a34  PA1 -> input (no pull set by stock), read once: LOW (button
 *               held) -> 0x0800e2ac
 *   0x0800e2ac  cpsid; SysTick->CTRL = 0; RCC de-init (0x08001830); NVIC
 *               ICER/ICPR[0..4] = ~0; cpsie; MSP = *(0x1FF09800);
 *               jump *(0x1FF09804)   (ROM system memory, AN2606)
 * The manual's gesture ("hold the volume encoder while switching on") is this
 * PA1 test. PA1 is a resistor ladder (both knob buttons, see input.c); only the
 * volume knob pulls it below the digital threshold. No pull-up here, as stock:
 * a pull-up would shift the ladder. Must read low three times 10 ms apart.
 *
 * Software request (new, not in stock): dfu_reboot() stores a magic word in
 * RTC backup register 0 and resets; dfu_boot_check() then jumps from the same
 * clean post-reset state as the button path. UNVERIFIED on the bench. */
#include "hal.h"

#define SYSMEM_BASE 0x1FF09800u              /* stock literal at 0x0800e2ec */
#define DFU_MAGIC   0xDF00B007u

static void bkp_access(void)
{
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; (void)RCC->APB4ENR;
    PWR->CR1 |= PWR_CR1_DBP;
    for (int i = 0; i < 1000 && !(PWR->CR1 & PWR_CR1_DBP); ++i) {}
}

static void cycle_counter_on(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;                  /* Cortex-M7: unlock DWT when no debugger set it up */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void wait_ms(uint32_t ms)             /* runs before clock_init: core on HSI 64 MHz */
{
    uint32_t start = DWT->CYCCNT, n = ms * 64000u;
    while (DWT->CYCCNT - start < n) {}
}

__attribute__((noreturn)) static void jump_to_rom(void)
{
    __disable_irq();
    SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;
    for (uint32_t i = 0; i < 8; ++i) { NVIC->ICER[i] = 0xffffffffu; NVIC->ICPR[i] = 0xffffffffu; }
    /* the clock tree is still at its reset state (HSI), as in stock's path */
    __enable_irq();
    __DSB(); __ISB();
    uint32_t sp = *(volatile uint32_t *)SYSMEM_BASE, pc = *(volatile uint32_t *)(SYSMEM_BASE + 4u);
    __set_MSP(sp);
    ((void (*)(void))pc)();
    for (;;) {}
}

static char s_reads[6] = "- - -";                /* digital PA1 samples, for the boot log */
const char *dfu_boot_pa1_reads(void) { return s_reads; }

void dfu_boot_check(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN; (void)RCC->AHB4ENR;
    bkp_access();
    board_off_check();                       /* powered off and woken by the watchdog: back to Standby */
    /* power hold first, so the radio stays on in the bootloader (stock 0x080093a0) */
    GPIOC->BSRR = 1u << 6;
    GPIOC->MODER = (GPIOC->MODER & ~(3u << 12)) | (1u << 12);

    if (RTC->BKP0R == DFU_MAGIC) {
        RTC->BKP0R = 0;
        jump_to_rom();
    }

    GPIOA->MODER &= ~(3u << 2);                                   /* PA1 input, no pull (stock) */
    GPIOA->PUPDR &= ~(3u << 2);
    cycle_counter_on();
    wait_ms(250);                                                 /* stock: 250 */
    int low = 0;
    for (int i = 0; i < 3; ++i) {
        bool hi = GPIOA->IDR & (1u << 1);
        s_reads[2 * i] = hi ? '1' : '0';
        if (!hi) low++;
        if (i < 2) wait_ms(10);
    }
    if (low == 3) jump_to_rom();
}

void dfu_reboot(void)
{
    bkp_access();
    RTC->BKP0R = DFU_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

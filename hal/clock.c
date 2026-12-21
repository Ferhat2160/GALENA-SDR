/* clock.c — clock tree matching stock 1.10d (recovered at 0x08007a4a..0x08007b1a
 * and PLL2 routine 0x0800786c). */
#include "hal.h"

static uint32_t s_cpu_hz = 64000000u;
uint32_t clock_cpu_hz(void) { return s_cpu_hz; }
static uint32_t s_sys_hz;                                      /* PLL1 sysclk, 0 while the core runs from HSI */
static unsigned s_step;

/* step: D1CPRE (core), HPRE (AHB/AXI), PPRE (all APB). AHB <= 240 MHz and APB <= 120 MHz in every step. */
static const struct { uint8_t d1, hpre, ppre; } STEPS[3] = { { 0x0, 0x8, 0x4 }, { 0x8, 0x0, 0x4 }, { 0x9, 0x0, 0x0 } };

static void bus_set(unsigned d1, unsigned hpre, unsigned ppre)
{
    RCC->D1CFGR = (d1 << RCC_D1CFGR_D1CPRE_Pos) | (hpre << RCC_D1CFGR_HPRE_Pos) | (ppre << RCC_D1CFGR_D1PPRE_Pos);
    RCC->D2CFGR = (ppre << RCC_D2CFGR_D2PPRE1_Pos) | (ppre << RCC_D2CFGR_D2PPRE2_Pos);
    RCC->D3CFGR = (ppre << RCC_D3CFGR_D3PPRE_Pos);
    (void)RCC->D3CFGR;
}

bool clock_set_speed(unsigned step)
{
    if (step > 2 || !s_sys_hz) return false;
    __disable_irq();
    while (s_step != step) {                                   /* one step at a time, buses never above their limits */
        const unsigned nx = s_step < step ? s_step + 1 : s_step - 1;
        if (nx > s_step) {                                     /* slower: core first, then the bus dividers */
            bus_set(STEPS[nx].d1, STEPS[s_step].hpre, STEPS[s_step].ppre);
            bus_set(STEPS[nx].d1, STEPS[nx].hpre, STEPS[nx].ppre);
        } else {                                               /* faster: bus dividers first, then the core */
            bus_set(STEPS[s_step].d1, STEPS[nx].hpre, STEPS[nx].ppre);
            bus_set(STEPS[nx].d1, STEPS[nx].hpre, STEPS[nx].ppre);
        }
        s_step = nx;
    }
    const uint32_t d1 = STEPS[step].d1;
    s_cpu_hz = d1 == 0 ? s_sys_hz : s_sys_hz >> (d1 - 7u);     /* 0x8 -> /2, 0x9 -> /4 */
    SystemCoreClock = s_cpu_hz;
    SysTick->LOAD = s_cpu_hz / 1000u - 1u; SysTick->VAL = 0;
    __enable_irq();
    return true;
}

/* Every start-up wait has a timeout, so a dead TCXO or a PLL that will not lock
 * cannot hang the radio before the watchdog runs. The waits are timed with the
 * DWT cycle counter at the HSI's 64 MHz (the core runs on HSI until the switch).
 * The 22 MHz TCXO (X1) also drives the MSI001's reference, so a dead TCXO means no
 * reception: the fallback keeps the CPU, display, USB console and DFU working.
 *   HSE fails      -> the PLLs run from HSI / 32 = 2 MHz, the same reference as
 *                     HSE / 11, so every MCU clock is the same, only less accurate
 *                     (CLOCK_TEST_NO_HSE only leaves HSEON off: the TCXO and tuner
 *                     keep running, so that test does not show a real failure)
 *   PLL fails      -> retried from HSI; if that fails too, the core stays on HSI
 *                     64 MHz without PLLs (no SAI clock: no audio, console only)
 *   others         -> noted and continued */
static uint32_t s_fail;
static uint32_t s_t0;

static void tmo_start(void) { s_t0 = DWT->CYCCNT; }
/* true once us microseconds (at the 64 MHz HSI) have passed since tmo_start() */
static bool tmo(uint32_t us) { return DWT->CYCCNT - s_t0 > us * 64u; }
#define WAIT(cond, us, flag) do { tmo_start(); while (!(cond)) if (tmo(us)) { s_fail |= (flag); break; } } while (0)

uint32_t clock_failures(void) { return s_fail; }

const char *clock_report(void)
{
    if (s_fail & CLOCK_FAIL_PLL_HSI) return "oscillator: PLL did not lock - core on HSI 64 MHz, no audio (console only)";
    if (s_fail & CLOCK_FAIL_HSE)     return "oscillator: TCXO (HSE) did not start - running from HSI; the tuner shares the TCXO, so no reception (console and display only)";
    if (s_fail & CLOCK_FAIL_PLL)     return "oscillator: PLL did not lock from the TCXO - running from HSI, timing accuracy reduced";
    if (s_fail)                      return "oscillator: a start-up step timed out (power/flash/switch/HSI48) - continuing";
    return "oscillator: TCXO and PLLs ok";
}

/* PLL1 (CPU) and PLL2 (SAI) from src (0 HSI, 2 HSE) with divider m: a 2 MHz reference */
static bool plls_start(uint32_t src, uint32_t m, uint32_t n1)
{
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON);
    WAIT(!(RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY)), 1000u, CLOCK_FAIL_OTHER);
    RCC->PLLCKSELR = (src << RCC_PLLCKSELR_PLLSRC_Pos)
                   | (m << RCC_PLLCKSELR_DIVM1_Pos)
                   | (m << RCC_PLLCKSELR_DIVM2_Pos)
                   | (0u  << RCC_PLLCKSELR_DIVM3_Pos);
    RCC->PLLCFGR = (1u << RCC_PLLCFGR_PLL1RGE_Pos)            /* 2-4 MHz, wide VCO */
                 | RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN
                 | (1u << RCC_PLLCFGR_PLL2RGE_Pos)
                 | RCC_PLLCFGR_DIVP2EN;
    RCC->PLL1DIVR = ((n1 - 1u) << RCC_PLL1DIVR_N1_Pos) | ((2u - 1u) << RCC_PLL1DIVR_P1_Pos)
                  | ((8u - 1u) << RCC_PLL1DIVR_Q1_Pos) | ((2u - 1u) << RCC_PLL1DIVR_R1_Pos);
    RCC->PLL1FRACR = 0;
    /* PLL2: 2 MHz * 512 / 25 = 40.96 MHz = 256 * 160 kHz (VCO 1024 MHz, as stock) */
    RCC->PLL2DIVR = ((512u - 1u) << RCC_PLL2DIVR_N2_Pos) | ((25u - 1u) << RCC_PLL2DIVR_P2_Pos)
                  | ((2u - 1u) << RCC_PLL2DIVR_Q2_Pos) | ((2u - 1u) << RCC_PLL2DIVR_R2_Pos);
    RCC->PLL2FRACR = 0;
    RCC->CR |= RCC_CR_PLL1ON | RCC_CR_PLL2ON;
    tmo_start();                                               /* lock takes ~100 us */
    while ((RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY)) != (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY))
        if (tmo(10000u)) return false;
    return true;
}

void clock_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;            /* cycle counter for the timeouts */
    DWT->LAR = 0xC5ACCE55u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Rev Y (0x1003) silicon is limited to 400 MHz; rev V runs 480 MHz in VOS0. */
    const bool rev_y = ((DBGMCU->IDCODE >> 16) & 0xffffu) == 0x1003u;
    const uint32_t n1 = rev_y ? 400u : 480u;

    /* Power: LDO, VOS1, then VOS0 via ODEN on rev V */
    PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_SCUEN | PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
    WAIT(PWR->CSR1 & PWR_CSR1_ACTVOSRDY, 10000u, CLOCK_FAIL_OTHER);
    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | (3u << PWR_D3CR_VOS_Pos);
    WAIT(PWR->D3CR & PWR_D3CR_VOSRDY, 10000u, CLOCK_FAIL_OTHER);
    if (!rev_y) {
        RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN; (void)RCC->APB4ENR;
        SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN;
        WAIT(PWR->D3CR & PWR_D3CR_VOSRDY, 10000u, CLOCK_FAIL_OTHER);
    }

    /* HSE: stock sets HSEON, then writes HSEBYP after ready (ignored), i.e. the
     * TCXO is used in oscillator mode. Do the same. */
#ifndef CLOCK_TEST_NO_HSE                                     /* bench test of the fallback */
    RCC->CR |= RCC_CR_HSEON;
#endif
    WAIT(RCC->CR & RCC_CR_HSERDY, 100000u, CLOCK_FAIL_HSE);    /* 100 ms; a TCXO is ready in ~1 ms */

    /* Flash: 4 WS, WRHIGHFREQ=2 for 240 MHz AXI */
    FLASH->ACR = (FLASH->ACR & ~(FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ))
               | FLASH_ACR_LATENCY_4WS | (2u << FLASH_ACR_WRHIGHFREQ_Pos);
    WAIT((FLASH->ACR & FLASH_ACR_LATENCY) == FLASH_ACR_LATENCY_4WS, 1000u, CLOCK_FAIL_OTHER);

    /* PLLs from a 2 MHz reference: HSE / 11 (the TCXO), else HSI 64 MHz / 32 */
    bool pll = false;
    if (!(s_fail & CLOCK_FAIL_HSE)) {
        pll = plls_start(2u, 11u, n1);
        if (!pll) s_fail |= CLOCK_FAIL_PLL;
    }
    if (!pll) {
        RCC->CR &= ~RCC_CR_HSEON;
        pll = plls_start(0u, 32u, n1);
        if (!pll) { s_fail |= CLOCK_FAIL_PLL_HSI; RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON); }
    }

    /* Bus dividers: CPU /1, AXI/AHB /2, APB /2 */
    RCC->D1CFGR = (0u << RCC_D1CFGR_D1CPRE_Pos) | (0x8u << RCC_D1CFGR_HPRE_Pos) | (0x4u << RCC_D1CFGR_D1PPRE_Pos);
    RCC->D2CFGR = (0x4u << RCC_D2CFGR_D2PPRE1_Pos) | (0x4u << RCC_D2CFGR_D2PPRE2_Pos);
    RCC->D3CFGR = (0x4u << RCC_D3CFGR_D3PPRE_Pos);
    if (pll) {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | (3u << RCC_CFGR_SW_Pos);
        WAIT(((RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos) == 3u, 1000u, CLOCK_FAIL_OTHER);
    }

    /* Kernel clocks: SAI1 <- PLL2P (stock), USB <- HSI48 (stock) */
    RCC->D2CCIP1R = (RCC->D2CCIP1R & ~RCC_D2CCIP1R_SAI1SEL) | (1u << RCC_D2CCIP1R_SAI1SEL_Pos);
    RCC->CR |= RCC_CR_HSI48ON;
    WAIT(RCC->CR & RCC_CR_HSI48RDY, 10000u, CLOCK_FAIL_OTHER);
    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | (3u << RCC_D2CCIP2R_USBSEL_Pos);

    /* the clock actually running (SWS 3: PLL1, else HSI) */
    s_cpu_hz = ((RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos) == 3u ? n1 * 1000000u : 64000000u;
    SystemCoreClock = s_cpu_hz;
    s_sys_hz = s_cpu_hz == n1 * 1000000u ? s_cpu_hz : 0;
}

/* fault.c — crash and hang recovery (ours; stock behaviour not traced).
 *
 * - Hard/Mem/Bus/Usage faults: record PC, LR, CFSR, HFSR, fault address in RTC backup
 *   registers BKP2..BKP7, then reset. The next boot logs them (fault_report()).
 * - Independent watchdog IWDG1 (~8 s), fed by the main loop. A system reset stops it
 *   (bench 2026-12-12: the ROM DFU bootloader stayed up >6 s after `dfu` from a
 *   boot with the watchdog running), so DFU entry is unaffected.
 * - Stack high-water mark: the free stack is painted at boot; fault_stack_used()
 *   reports the deepest use seen.
 * Bench 2026-12-12: the radio hung once (no USB task, no CAT reply) during FT8 with
 * the default handler's endless loop; it needed a power cycle. This makes the next
 * one reset itself and say where it happened. */
#include "hal.h"
#include <stdio.h>

#define FAULT_MAGIC 0xFA017000u

static void bkp(void) { RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN; (void)RCC->APB4ENR; PWR->CR1 |= PWR_CR1_DBP; }

__attribute__((used)) void fault_record(uint32_t *frame, uint32_t exc)
{
    bkp();
    RTC->BKP2R = FAULT_MAGIC | (exc & 0xffu);
    RTC->BKP3R = frame[6];                         /* stacked PC */
    RTC->BKP4R = frame[5];                         /* stacked LR */
    RTC->BKP5R = SCB->CFSR;
    RTC->BKP6R = SCB->HFSR;
    RTC->BKP7R = (SCB->CFSR & 0x8000u) ? SCB->BFAR : (SCB->CFSR & 0x80u) ? SCB->MMFAR : 0;
    __DSB();
    NVIC_SystemReset();
}

#define FAULT_ENTRY(name) \
    __attribute__((naked)) void name(void) { \
        __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n mrs r1, ipsr\n b fault_record\n"); }
FAULT_ENTRY(HardFault_Handler)
FAULT_ENTRY(MemManage_Handler)
FAULT_ENTRY(BusFault_Handler)
FAULT_ENTRY(UsageFault_Handler)

static char s_why[160];
static bool s_crashed;

bool fault_last_crashed(void) { return s_crashed; }

const char *fault_report(void)
{
    bkp();
    uint32_t rsr = RCC->RSR;
    const char *cause = (rsr & RCC_RSR_IWDG1RSTF) ? "watchdog (hang)" : (rsr & RCC_RSR_SFTRSTF) ? "software reset" :
                        (rsr & RCC_RSR_BORRSTF) ? "power on / brown-out" : (rsr & RCC_RSR_PINRSTF) ? "reset pin" : "other";
    s_crashed = (rsr & RCC_RSR_IWDG1RSTF) != 0;
    RCC->RSR |= RCC_RSR_RMVF;
    if ((RTC->BKP2R & 0xffffff00u) == FAULT_MAGIC) {
        snprintf(s_why, sizeof s_why, "last reset: FAULT (exception %lu) at PC %08lx LR %08lx CFSR %08lx HFSR %08lx addr %08lx",
                 (unsigned long)(RTC->BKP2R & 0xffu), (unsigned long)RTC->BKP3R, (unsigned long)RTC->BKP4R,
                 (unsigned long)RTC->BKP5R, (unsigned long)RTC->BKP6R, (unsigned long)RTC->BKP7R);
        RTC->BKP2R = 0;
        s_crashed = true;
    } else {
        snprintf(s_why, sizeof s_why, "last reset: %s", cause);
    }
    return s_why;
}

/* ---- watchdog ---- */
void wdg_start(void)
{
    IWDG1->KR = 0xCCCC;
    IWDG1->KR = 0x5555;
    IWDG1->PR = 5;                                   /* LSI ~32 kHz / 128 */
    IWDG1->RLR = 2000;                               /* ~8 s */
    for (uint32_t t = 0; IWDG1->SR && t < 1000000u; ++t) {}
    IWDG1->KR = 0xAAAA;
}
void wdg_kick(void) { IWDG1->KR = 0xAAAA; }

/* ---- stack high-water mark ---- */
extern uint32_t _ebss, _estack;
#define PAINT 0x5AC0FFEEu
void stack_paint(void)
{
    uint32_t sp; __asm volatile("mov %0, sp" : "=r"(sp));
    for (uint32_t *p = &_ebss; (uint32_t)p < sp - 64u; ++p) *p = PAINT;
}
uint32_t fault_stack_used(void)
{
    const uint32_t *p = &_ebss;
    while (p < &_estack && *p == PAINT) ++p;
    return (uint32_t)((uintptr_t)&_estack - (uintptr_t)p);
}
uint32_t fault_stack_size(void) { return (uint32_t)((uintptr_t)&_estack - (uintptr_t)&_ebss); }

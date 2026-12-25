/* input.c — encoders, encoder push button, power button. Configuration as stock
 * 1.10d (0x0800f778): PC0..PC3 inputs with pull-up, SYSCFG EXTICR1 = port C for
 * lines 0..3, EXTI rising+falling, CPU interrupt mask set; handlers clear the
 * pending bit and run the quadrature table on the pin pair.
 *   ENC1 (tuning, "ENC_FREQ")  PC0/PC1 -> EXTI0/1
 *   ENC2 (volume, "ENC_VOL")   PC2/PC3 -> EXTI2/3
 *   ENC_BUT  PA1  knob-button resistor ladder, read by ADC1 channel 17 as stock
 *                 (init 0x080095b0, read 0x08009700, decode 0x08009748). Analog, no pull.
 *   WAKEUP   PC13 (SW3 power button on the schematic; stock saves settings when it
 *                  reads high, 0x0800f6f0). Read-only here: no power-off yet. */
#include "hal.h"
#include "encoder.h"

encoder_t g_enc_tune, g_enc_vol;

static uint8_t ab(int pair) { return (uint8_t)((GPIOC->IDR >> (pair * 2)) & 3u); }

void input_init(bool rev1, bool rev2)
{
    for (uint32_t p = 0; p <= 3; ++p) {
        GPIOC->MODER &= ~(3u << (2 * p));
        GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << (2 * p))) | (1u << (2 * p));
    }
    knob_adc_init();                                                                       /* PA1 */
    GPIOC->MODER &= ~(3u << 26); GPIOC->PUPDR &= ~(3u << 26);                              /* PC13 */
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN; (void)RCC->APB4ENR;
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~0xffffu) | 0x2222u;                         /* lines 0..3 <- port C */
    enc_init(&g_enc_tune, ab(0), rev1);
    enc_init(&g_enc_vol,  ab(1), rev2);
    EXTI->RTSR1 |= 0xfu; EXTI->FTSR1 |= 0xfu;
    EXTI_D1->PR1 = 0xfu;
    EXTI_D1->IMR1 |= 0xfu;
    const IRQn_Type irq[4] = { EXTI0_IRQn, EXTI1_IRQn, EXTI2_IRQn, EXTI3_IRQn };
    for (int i = 0; i < 4; ++i) { NVIC_SetPriority(irq[i], 4); NVIC_EnableIRQ(irq[i]); }
}

static void handle(uint32_t line)
{
    if (!(EXTI_D1->PR1 & (1u << line))) return;
    EXTI_D1->PR1 = 1u << line;
    if (line < 2) enc_edge(&g_enc_tune, ab(0)); else enc_edge(&g_enc_vol, ab(1));
}
void EXTI0_IRQHandler(void) { handle(0); }
void EXTI1_IRQHandler(void) { handle(1); }
void EXTI2_IRQHandler(void) { handle(2); }
void EXTI3_IRQHandler(void) { handle(3); }

int32_t input_take(encoder_t *e)
{
    __disable_irq();
    int32_t d = enc_take_detents_f(e, board_millis());
    __enable_irq();
    return d;
}
/* ADC1 for the knob ladder, register values as stock 1.10d 0x080095b0 / 0x08009700:
 * CKMODE = 3 (hclk/4), regulator on, BOOST = 1, 16-bit, oversampling x65 >> 6
 * (CFGR2 0x004000C1), channel 17 single-ended, 810.5-cycle sampling, calibrated.
 * Stock re-initialises the ADC around every read (it shares it with the battery
 * channel 16); here it is set up once and only channel 17 is converted. */
static bool s_adc_ok;

static bool wait_set(volatile uint32_t *r, uint32_t m, bool want)
{
    for (uint32_t t0 = DWT->CYCCNT; (DWT->CYCCNT - t0) < clock_cpu_hz() / 100u;)   /* 10 ms */
        if (((*r & m) != 0) == want) return true;
    return false;
}

void knob_adc_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->PUPDR &= ~(3u << 2);
    GPIOA->MODER |= 3u << 2;                                    /* PA1 analog */
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN; (void)RCC->AHB1ENR;
    ADC12_COMMON->CCR |= 3u << ADC_CCR_CKMODE_Pos;
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    board_delay_us(20);                                         /* stock waits 10 */
    ADC1->CR |= 1u << 8;                                        /* BOOST = 01 (stock) */
    ADC1->IER = 0;
    ADC1->ISR = 0x3ffu;
    ADC1->CFGR &= ~0x1fu;                                       /* 16-bit, no DMA */
    ADC1->CFGR2 = 0x004000C1u;
    ADC1->PCSEL = (1u << 17) | (1u << 16);                      /* knobs + battery */
    GPIOA->PUPDR &= ~3u;
    GPIOA->MODER |= 3u;                                         /* PA0 analog (stock MODER |= 0xF) */
    ADC1->DIFSEL &= ~(3u << 16);
    ADC1->SMPR2 |= (7u << 21) | (7u << 18);                    /* channels 17, 16 */
    ADC1->SQR1 = 17u << 6;                                     /* 1 conversion: ch17 */
    ADC1->CR |= ADC_CR_ADCAL;
    bool ok = wait_set(&ADC1->CR, ADC_CR_ADCAL, false);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    s_adc_ok = ok && wait_set(&ADC1->ISR, ADC_ISR_ADRDY, true);
}

/* Wait for a flag for up to 100 ms. The audio interrupt (62 % of the time at half CPU speed, in blocks of
 * several ms) can keep this loop from running while the conversion is long finished; 10 ms was too short, and
 * a conversion left behind by a time-out made the next read return the previous channel's value (the battery
 * read the knob and the other way round). The flags stay set until the data register is read, so waiting
 * longer is harmless. */
static bool adc_wait(volatile uint32_t *r, uint32_t m, bool want)
{
    for (uint32_t t0 = DWT->CYCCNT; (DWT->CYCCNT - t0) < clock_cpu_hz() / 10u;)
        if (((*r & m) != 0) == want) return true;
    return false;
}

/* one conversion (~1-2 ms with stock's oversampling); 0xffff if the ADC is not ready */
static uint16_t adc_convert(uint32_t ch)
{
    if (!s_adc_ok) return 0xffffu;
    if ((ADC1->CR & ADC_CR_ADSTART) && !adc_wait(&ADC1->CR, ADC_CR_ADSTART, false)) return 0xffffu;   /* one still running */
    if (ADC1->ISR & ADC_ISR_EOC) (void)ADC1->DR;                                  /* a result nobody took */
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->SQR1 = ch << 6;
    ADC1->CR |= ADC_CR_ADSTART;
    if (!adc_wait(&ADC1->ISR, ADC_ISR_EOC, true)) return 0xffffu;
    return (uint16_t)ADC1->DR;
}
bool input_power_button(void) { return (GPIOC->IDR >> 13) & 1u; }

uint16_t knob_adc_read(void) { return adc_convert(17); }

/* Battery: PA0 = ADC1 channel 16 (stock 0x08009460 converts channel 16 with the same
 * ADC set-up). Divider 1:2 (schematic: R36 10k from BAT, R34 10k to GND). */
uint16_t battery_adc_read(void) { return adc_convert(16); }
uint32_t battery_mv(uint16_t raw) { return (uint32_t)raw * 3300u * 2u / 65535u; }


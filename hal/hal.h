/* hal.h — Malahit DSP1 board support (STM32H743VIT6). Register-level CMSIS. */
#ifndef HAL_H
#define HAL_H
#include <stdint.h>
#include <stdbool.h>
#include "stm32h7xx.h"

/* ---- clocks (hal/clock.c) ----
 * HSE 22 MHz TCXO, PLL1 M11 N480 P2 -> 480 MHz (400 MHz on rev Y silicon)
 * PLL2 M11 N512 P25 -> 40.96 MHz -> SAI1 kernel -> Fs = 160 kHz (stock 1.10d)
 * USB from HSI48 (stock). */
#define HAL_SAI_FS_HZ 160000u
void     clock_init(void);
/* start-up steps that timed out (clock_init carries on with a fallback) */
#define CLOCK_FAIL_HSE     1u   /* TCXO did not start: PLLs from HSI */
#define CLOCK_FAIL_PLL     2u   /* PLLs did not lock from the TCXO: PLLs from HSI */
#define CLOCK_FAIL_PLL_HSI 4u   /* PLLs did not lock from HSI either: core on HSI, no PLLs */
#define CLOCK_FAIL_OTHER   8u   /* a power, flash, switch or HSI48 step */
uint32_t    clock_failures(void);
const char *clock_report(void);
uint32_t clock_cpu_hz(void);
/* CPU speed step: 0 = full (PLL1 sysclk), 1 = 1/2, 2 = 1/4. Only the core divider and the bus
 * dividers change (AHB 1/2 sysclk or less, APB 1/4 sysclk), so the PLLs, SAI, SPI, I2C and USB keep their clocks.
 * False if the PLL is not running (core on HSI) or the step is invalid. */
bool     clock_set_speed(unsigned step);

/* ---- board (hal/board.c) ---- */
void     board_init(void);           /* GPIO for every confirmed pin */
void     board_delay_us(uint32_t us);/* DWT cycle counter */
void     board_delay_ms(uint32_t ms);
uint32_t board_millis(void);
void     board_speaker(bool on);     /* PE1 Vspk_ON */
void     mpu_cache_init(void);       /* I/D cache on, D2 SRAM DMA region non-cacheable */

/* SysTick 1 kHz hook (app) */
void     app_tick_1khz(void);

/* ---- SAI1 + DMA2 (hal/sai_dma.c) ---- */
#define SAI_FRAMES 2048u             /* per DMA buffer (stock NDTR 4096 halfwords) */
/* Called from the RX DMA IRQ with the IQ buffer just filled (L=Q, R=I) and the
 * TX buffer that is free to be refilled with audio (stereo int16). */
void     app_sai_block(const int16_t *iq, int16_t *audio_out, uint32_t frames);
void     sai_dma_start(void);        /* stock order: DMA, then SAI B (slave), then SAI A */

/* ---- display + touch (hal/lcd_bus.c, hal/touch_i2c.c) ---- */
void     lcd_bus_init(void);
void     lcd_backlight(uint8_t percent);
void     touch_bus_init(void);

/* ---- input (hal/input.c) ---- */
#include "encoder.h"
extern encoder_t g_enc_tune, g_enc_vol;
void     input_init(bool reverse_tune, bool reverse_vol);
int32_t  input_take(encoder_t *e);          /* detents since last call, IRQ-safe */
void     knob_adc_init(void);                /* PA1 = ADC1 ch17 (knob-button ladder) */
uint16_t knob_adc_read(void);               /* 16-bit; classify with knob_code() */
bool     input_power_button(void);          /* PC13, high = pressed (bench 2026-12-12) */
uint16_t battery_adc_read(void);            /* PA0 = ADC1 ch16 */
uint32_t battery_mv(uint16_t raw);          /* assumed 1:2 divider (unverified) */

/* ---- FRAM (hal/fram.c), RTC (hal/rtc.c), power ---- */
bool     fram_init(void);
uint32_t fram_id(void);
bool     fram_read(uint16_t addr, void *dst, uint32_t n);
bool     fram_write(uint16_t addr, const void *src, uint32_t n);
bool     rtc_start(void);                   /* LSE + RTC as stock; false = no LSE */
bool     rtc_read_ms(int64_t *utc_ms);      /* false = calendar never set */
bool     rtc_write_ms(int64_t utc_ms);    /* to the ms; time of day without a date -> 2001-01-01 */
bool     rtc_ok(void);
/* ---- crash/hang recovery (hal/fault.c) ---- */
bool     fault_last_crashed(void);         /* after fault_report(): last reset was a fault or the watchdog */
const char *fault_report(void);             /* last reset cause / recorded fault; clears it */
unsigned long heap_unclaimed(void);          /* heap above the current break (syscalls.c) */
void     wdg_start(void);                   /* IWDG ~8 s */
void     wdg_kick(void);
void     stack_paint(void);
uint32_t fault_stack_used(void);
uint32_t fault_stack_size(void);
/* ---- USB audio test boot (hal/usb_audio.c) ---- */
extern bool g_usb_audio;
void     usb_audio_boot_check(void);       /* before usb_init: one-shot flag -> audio layout + IWDG */
void     usb_audio_test_reboot(void);
void     usb_audio_enable(void);
bool     usb_host_active(void);             /* enumerated and not suspended: the host powers the bus */
void     usb_audio_push(const int16_t *lr, uint32_t frames, const float *audio, uint32_t n);
void     usb_audio_stats(uint32_t *iq_under, uint32_t *iq_over, uint32_t *au_under, uint32_t *au_over, bool *iq_on, bool *au_on);                      /* LSE running */
void     board_power_off(void);             /* 3.3 V rail off, then MCU Standby; wake on the power button (stock) */
void     board_standby(void);               /* Standby now, wake-up pin 4 (PC13) armed */
void     board_off_check(void);             /* boot: a watchdog wake-up after power-off goes back to Standby */
const char *board_off_report(void);         /* boot log line after a power-off, or NULL */

/* ---- DFU bootloader entry (hal/dfu_boot.c) ---- */
void     dfu_boot_check(void);       /* first thing in main: PA1 held (or dfu_reboot) -> ROM DFU */
void     dfu_reboot(void);           /* restart straight into the ROM DFU bootloader */
const char *dfu_boot_pa1_reads(void);/* "1 1 1": what the power-on check read */

/* ---- USB serial log + console (hal/usb_cdc.c) ---- */
void     usb_init(void);             /* after board_init (needs SysTick) */
void     usb_tick_1khz(void);        /* from SysTick */
void     usb_log_write(const char *s, unsigned n);
bool     usb_take_request(int *cmd, int32_t *arg, int32_t *arg2);   /* console radio command (ui/console.h cmd_t) */
void     usb_cat_publish(uint32_t hz, int ts_mode, int smeter, int af); /* values CAT reads report */
#endif

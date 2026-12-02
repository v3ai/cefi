/* hw.h - board hardware for the engine core. Platform code. */
#ifndef HW_H
#define HW_H

#include <stdint.h>
#include <stddef.h>

void     hw_outputs_safe(void);       /* every output low, driver enable released */
int      hw_clock_init(void);         /* 168 MHz; returns 0 if the crystal failed (HSI used) */
void     hw_init(void);               /* GPIO, timer, ADC (after the clock) */
uint32_t hw_us(void);                 /* free-running microseconds */
void     hw_adc(uint16_t *out);       /* latest conversion of each analog input, CE_AN_* order */
void     hw_out(int idx, int on);     /* engine output CE_OUT_* */
void     hw_engine_outs_off(void);
void     hw_map_outputs(const uint8_t *inj_pin, const uint8_t *ign_pin, int ncyl);
int      hw_in(int ch);               /* 0 crank, 1 cam pin level */
void     hw_trigger_start(void);      /* enable the crank/cam and timer interrupts */
void     hw_timer_arm(void);          /* re-arm the output timer for the queue head */
void     hw_drivers(int on);           /* the low-side drivers' shared enable */
void     hw_leds(int run, int comm, int warn, int err);
void     hw_wdg_start(void);
void     hw_wdg_feed(void);
/* periph.c */
#include "ce_can.h"
void     hw_periph_init(void);
void     hw_aux(const p_s32 *duty10, const p_u32 *hz);   /* CE_AUX_* pins, PWM or on/off */
void     hw_pwm_irq(void);
uint32_t hw_din(void);                /* CE_DIN_* levels */
void     hw_knock_window(int pos, int on);
void     hw_knock_poll(void);
int      hw_can_init(void);
int      hw_can_rx(ce_can_frame *f);
void     hw_can_tx(const ce_can_frame *f);
void     hw_can_poll(void);
int      hw_sd_init(void);
int      hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf);
int      hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf);
void     hw_wbo_uart(int on);
int      hw_wbo_getc(void);
void     hw_wbo_putc(int c);
void     hw_wbo_pins(int boot0, int nrst);
void     hw_reboot(int dfu);
void     hw_dfu_check(void);
/* tune storage: load returns 1 if a valid tune was found */
int      hw_tune_load(uint8_t *page, size_t n);
int      hw_tune_save(const uint8_t *page, size_t n);

#endif

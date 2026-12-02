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
int      hw_in(int ch);               /* 0 crank, 1 cam pin level */
void     hw_trigger_start(void);      /* enable the crank/cam and timer interrupts */
void     hw_timer_arm(void);          /* re-arm the output timer for the queue head */
void     hw_relays(int pump, int fan, int main_relay, int cel, int drivers);
void     hw_leds(int run, int comm, int warn, int err);
void     hw_wdg_start(void);
void     hw_wdg_feed(void);
/* tune storage: load returns 1 if a valid tune was found */
int      hw_tune_load(uint8_t *page, size_t n);
int      hw_tune_save(const uint8_t *page, size_t n);

#endif

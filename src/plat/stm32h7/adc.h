/* adc.h - power-up of an H7 ADC (ADCv4), shared by hw.c (ADC1) and periph.c (ADC3), and
 * the timer clock. Platform code. */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/* From deep power-down to enabled and ready: regulator, boost for a 12.5..25 MHz kernel
   clock (the ADC clock is set to 16 MHz by the caller), linearity calibration, ADEN.
   Needs the microsecond timer (TIM2) running. Returns 1 when ADRDY came. */
int adc_power_up(uint32_t base);

/* the APB1 timer clock in MHz (clock.c): 200, or 32 when PLL1 did not start and the core runs on the HSI */
uint32_t h7_tim_mhz(void);

#endif

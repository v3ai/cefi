/* adc.h - power-up of an H7 ADC (ADCv4), shared by hw.c (ADC1) and periph.c (ADC3).
 * Platform code. */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/* From deep power-down to enabled and ready: regulator, boost for a 12.5..25 MHz kernel
   clock (the ADC clock is set to 16 MHz by the caller), linearity calibration, ADEN.
   Needs the microsecond timer (TIM2) running. Returns 1 when ADRDY came. */
int adc_power_up(uint32_t base);

#endif

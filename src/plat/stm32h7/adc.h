/* adc.h - power-up of an H7 ADC (ADCv4), shared by hw.c (ADC1) and periph.c (ADC3), and
 * h7_ram_kept. Platform code. */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/* From deep power-down to enabled and ready: regulator, boost for a 12.5..25 MHz kernel
   clock (the ADC clock is set to 16 MHz by the caller), linearity calibration, ADEN.
   Needs the microsecond timer (TIM2) running. Returns 1 when ADRDY came. */
int adc_power_up(uint32_t base);

/* 1 if RAM survived the reset that started this run (not a power-on or brown-out reset):
   the no-init words may be read. periph.c. */
int h7_ram_kept(void);

/* flash.c: initialise the flash scan guard's no-init words (first start after power-on) */
void h7_scan_guard_init(void);

#endif

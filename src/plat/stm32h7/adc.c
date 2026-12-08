/* adc.c - power-up sequence of an STM32H743 ADC, from ST RM0433 and ChibiOS's ADCv4
 * driver (adc_lld_vreg_on, adc_lld_calibrate, adc_lld_analog_on). Platform code (C99). */
/* Adapted from ChibiOS (C) Giovanni Di Sirio, Apache License 2.0, as vendored in rusEFI at
 * 4185dc5: os/hal/ports/STM32/LLD/ADCv4/hal_adc_lld.c and hal_adc_lld.h. */
#include "stm32h7.h"
#include "hw.h"
#include "adc.h"

int adc_power_up(uint32_t base)
{
    uint32_t t;

    ADC_CR(base) = (1u << 28) | (2u << 8);         /* out of deep power-down: ADVREGEN; BOOST 12.5..25 MHz */
    for (t = hw_us(); hw_us() - t < 25u; )         /* regulator start-up, 10 us */
        ;
    ADC_CR(base) |= (1u << 16) | (1u << 31);       /* ADCALLIN + ADCAL: linearity calibration, single-ended */
    for (t = hw_us(); (ADC_CR(base) & (1u << 31)) && hw_us() - t < 100000u; )
        ;
    ADC_ISR(base) = 1u;                            /* clear ADRDY */
    ADC_CR(base) |= 1u;                            /* ADEN */
    for (t = hw_us(); !(ADC_ISR(base) & 1u) && hw_us() - t < 100000u; )
        ;
    return (ADC_ISR(base) & 1u) != 0u;
}

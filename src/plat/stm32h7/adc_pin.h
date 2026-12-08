/* adc_pin.h - the pin of each ADC input channel of the STM32H743 (ST DS12110 pin
 * definition table; RM0433 ADC chapter), as { port, bit } for pin tables.
 * H743_ADC1_PINS: ADC1 INP0..INP19. INP0 and INP1 are the analog-only pads PA0_C and
 * PA1_C: no GPIO to set up (port 0). INP2 and INP6 (PF11, PF12) are on ADC1 only; the
 * others are shared with ADC2.
 * H743_ADC3_PINS: ADC3 INP0..INP16 (INP0 and INP1 are the analog-only pads PC2_C, PC3_C).
 * Included by hw.c and by the host test of the board header (tests/test_board_proteus_h7.c),
 * which defines GPIOx as stand-in numbers. */
#ifndef ADC_PIN_H
#define ADC_PIN_H

#define H743_ADC1_PINS { \
    { 0, 0 }, { 0, 0 }, { GPIOF, 11 }, { GPIOA, 6 }, { GPIOC, 4 }, \
    { GPIOB, 1 }, { GPIOF, 12 }, { GPIOA, 7 }, { GPIOC, 5 }, { GPIOB, 0 }, \
    { GPIOC, 0 }, { GPIOC, 1 }, { GPIOC, 2 }, { GPIOC, 3 }, { GPIOA, 2 }, \
    { GPIOA, 3 }, { GPIOA, 0 }, { GPIOA, 1 }, { GPIOA, 4 }, { GPIOA, 5 } }

#define H743_ADC3_PINS { \
    { 0, 0 }, { 0, 0 }, { GPIOF, 9 }, { GPIOF, 7 }, { GPIOF, 5 }, \
    { GPIOF, 3 }, { GPIOF, 10 }, { GPIOF, 8 }, { GPIOF, 6 }, { GPIOF, 4 }, \
    { GPIOC, 0 }, { GPIOC, 1 }, { GPIOC, 2 }, { GPIOH, 2 }, { GPIOH, 3 }, \
    { GPIOH, 4 }, { GPIOH, 5 } }

#endif

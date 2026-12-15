/* board.h - rusEFI NUCLEO-F767ZI (nucleo_f767: STM32F767ZI, 2 MB flash, Ethernet), the dev
 * board rusEFI runs its hardware CI on. rusEFI's board defines only the LEDs, the Ethernet
 * pads and the 3.3 V ADC reference / MAP input of setNucleoHardwareCiConfiguration()
 * (config/boards/nucleo_f429/board_configuration.cpp, nucleo_f767/hardware_ci_configuration.h);
 * its default engine is MINIMAL_PINS, which assigns no output, input or sensor. So the pin
 * map below, beyond the LEDs and the MAP channel, is cefi's own bench wiring: pins on the
 * Zio / morpho headers that the board does not otherwise use (not the LEDs PB0 / PB7 / PB14,
 * not the Ethernet pads PA1 PA2 PA7 PB13 PC1 PC4 PC5 PG11 PG13, not the ST-LINK UART PD8 /
 * PD9, USB PA11 / PA12 / PA9 / PA10, SWD PA13 / PA14). Not run on a board. Included through
 * board_cfg.h.
 *
 * Outputs as the tune numbers them (all active high): 1..4 injectors PE2 PE3 PE4 PE5,
 * 5..8 coils PE6 PE8 PE10 PE12, 9..12 spare PE9 PE11 PE13 PE14. */
#ifndef BOARD_NUCLEO_F767_H
#define BOARD_NUCLEO_F767_H

#define BOARD_NAME   "nucleo-f767"
/* the ST-LINK supplies an 8 MHz clock on the bypassed HSE (rusEFI STM32_HSE_BYPASS); cefi
   measures the clock anyway */
#define BOARD_HSE_HZ 8000000u

#define BOARD_OUTS { \
    { GPIOE, 2 }, { GPIOE, 3 }, { GPIOE, 4 }, { GPIOE, 5 }, \
    { GPIOE, 6 }, { GPIOE, 8 }, { GPIOE, 10 }, { GPIOE, 12 }, \
    { GPIOE, 9 }, { GPIOE, 11 }, { GPIOE, 13 }, { GPIOE, 14 } }

#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 0; (c)->pin_mainrly = 0; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_ls7 = 0; (c)->pin_tach = 0; \
        (c)->an_div = 1000; (c)->vbat_div = 1000; \
    } while (0)

/* crank / cam / VSS / flex on PC6..PC9 (SDMMC pins, free on the Nucleo) */
#define PIN_CRANK   { GPIOC, 6 }
#define PIN_CAM     { GPIOC, 7 }
#define PIN_VSS     { GPIOC, 8 }
#define PIN_FLEX    { GPIOC, 9 }

/* CAN1 on PD0 / PD1 (Zio CN9) */
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs: getCommsLedPin PB7 (LD2 blue), getRunningLedPin PB0 (LD1 green), no warning LED,
   LED_CRITICAL_ERROR_BRAIN_PIN PB14 (LD3 red); active high */
#define PIN_LED_RUN  { GPIOB, 0 }
#define PIN_LED_COMM { GPIOB, 7 }
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  { GPIOB, 14 }

/* ADC1 (3.3 V reference; the Zio analog pins): VBAT = VIGN PA3 (channel 3, A0); TPS PC2 (12);
   MAP PC3 (13, rusEFI's CI MAP channel EFI_ADC_13); CLT PC0 (10, A1); IAT PA0 (0); AFR PB1
   (9); AUX1..3 PA4 / PA5 / PA6 (4, 5, 6) */
#define BOARD_ADC_CH { 3, 3, 12, 13, 10, 0, 9, 4, 5, 6 }

/* STATIC_BOARD_ID_NUCLEO_F767 0xF000 + 31 */
#define BOARD_STATIC_ID 0xF01Fu

#endif

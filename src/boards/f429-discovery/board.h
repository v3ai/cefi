/* board.h - rusEFI f429-discovery: the STM32F429I-Discovery (STM32F429ZIT6, 8 MHz
 * crystal, 2 MB flash, LCD and SDRAM). rusEFI sets no engine pins on it (default engine
 * MINIMAL_PINS); what its board configuration, board.mk and ChibiOS board.h fix is the
 * running LED (PG13, LD3 green), the error LED (PG14, LD4 red), and USB: the OTG_HS core
 * in full speed mode on PB14/PB15 (alternate function 12; cefi's OTG_HS support is
 * BOARD_USB_HS). The outputs and inputs below are cefi's choice, from the pins the board's
 * ChibiOS board.h leaves unnamed ("PINn"), none used by the LCD, SDRAM, MEMS, touch panel,
 * USB or LEDs. Few analog pins are free on this board: only PA5 and PC3 reach ADC1 without
 * a peripheral on them, so the sensor inputs share those two. Not yet run on a board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "f429-discovery"
#define BOARD_HSE_HZ 8000000u
#define BOARD_USB_HS 1

/* outputs (cefi's choice, all active high):
    1..4 injectors PE2..PE5, 5..8 ignition PE6, PD4, PD5, PD7, 9 idle valve PB4,
    10 fuel pump PB7, 11 main relay PG2, 12 fan PG3 */
#define BOARD_OUTS { \
    { GPIOE, 2 }, { GPIOE, 3 }, { GPIOE, 4 }, { GPIOE, 5 }, \
    { GPIOE, 6 }, { GPIOD, 4 }, { GPIOD, 5 }, { GPIOD, 7 }, \
    { GPIOB, 4 }, { GPIOB, 7 }, { GPIOG, 2 }, { GPIOG, 3 } }

#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->pin_iacv = 9; (c)->pin_fp = 10; (c)->pin_mainrly = 11; (c)->pin_fan = 12; \
        (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_ac = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
    } while (0)

/* inputs (cefi's choice): crank PC11, cam PC12 */
#define PIN_CRANK   { GPIOC, 11 }   /* EXTI11 */
#define PIN_CAM     { GPIOC, 12 }   /* EXTI12 */

/* LEDs: rusEFI getRunningLedPin PG13, LED_CRITICAL_ERROR_BRAIN_PIN PG14 */
#define PIN_LED_RUN  { GPIOG, 13 }
#define PIN_LED_COMM PIN_NONE
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  { GPIOG, 14 }

/* ADC1: only PA5 (IN5) and PC3 (IN13) are free; TPS, MAP and VBAT on PC3, CLT, IAT and
   AFR on PA5, VIGN and the aux inputs share them too (cefi's choice) */
#define BOARD_ADC_CH { 13, 13, 13, 13, 5, 5, 5, 5, 13, 5 }

#endif

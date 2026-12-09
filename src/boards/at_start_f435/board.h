/* board.h - rusEFI at_start_f435: Artery's AT-START-F435 evaluation board (AT32F435ZMT7,
 * 4032 KB flash, 8 MHz crystal). rusEFI sets no engine pins on it (default engine
 * MINIMAL_PINS); what its board configuration, board.mk and ChibiOS's AT_START_F435
 * board.h fix is the LEDs (comms PD15 LED4 green, running PD14 LED3 yellow, error PD13
 * LED2; LED_PIN_MODE=OM_INVERTED: active low), USB OTG1 on PA11/PA12 (alternate function
 * 10), CAN1 on PD0/PD1, the 8 MHz crystal (no bypass), no SD card. The outputs and inputs
 * below are cefi's choice, all on Arduino or ZIO header pins the ChibiOS board file names
 * and does not give another job. Not yet run on a board (docs/AT32F435.md).
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "at_start_f435"
#define BOARD_HSE_HZ 8000000u
#define BOARD_FLASH_KB 4032u        /* AT32F435ZMT7: the tune is in the last 128 KB */
#define BOARD_LED_ACTIVE_LOW 1

/* outputs (cefi's choice, all active high):
    1..4 injectors: Arduino D2 PF15, D3 PE13, D4 PF14, D5 PE11
    5..8 ignition:  D6 PE9, D7 PF13, D8 PF12, ZIO D41 PE7
    9 idle valve ZIO D42 PE8, 10 fuel pump D40 PE10, 11 main relay D39 PE12, 12 fan D38 PE14 */
#define BOARD_OUTS { \
    { GPIOF, 15 }, { GPIOE, 13 }, { GPIOF, 14 }, { GPIOE, 11 }, \
    { GPIOE, 9 }, { GPIOF, 13 }, { GPIOF, 12 }, { GPIOE, 7 }, \
    { GPIOE, 8 }, { GPIOE, 10 }, { GPIOE, 12 }, { GPIOE, 14 } }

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

/* inputs (cefi's choice): crank Arduino D0 PG9, cam D1 PG14 */
#define PIN_CRANK   { GPIOG, 9 }    /* EXTI9 */
#define PIN_CAM     { GPIOG, 14 }   /* EXTI14 */

/* CAN1 on PD0 (RX) / PD1 (TX) */
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs: rusEFI getRunningLedPin PD14, getCommsLedPin PD15, error LED PD13; active low */
#define PIN_LED_RUN  { GPIOD, 14 }
#define PIN_LED_COMM { GPIOD, 15 }
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  { GPIOD, 13 }

/* ADC1 channels (cefi's choice): VBAT PC2 (IN12), VIGN PC3 (A2, IN13), TPS PC0 (A1, IN10),
   MAP PA3 (A0, IN3), CLT PB1 (A6, IN9), IAT PA5 (D13, IN5), AFR PA6 (D12, IN6), AUX1 PA7
   (D11, IN7), AUX2 PA4 (IN4), AUX3 PC1 (IN11) */
#define BOARD_ADC_CH { 12, 13, 10, 3, 9, 5, 6, 7, 4, 11 }

#endif

/* board.h - rusEFI nucleo_f429: the NUCLEO-F429ZI (STM32F429ZIT6, 2 MB flash). rusEFI
 * sets no engine pins on it (default engine MINIMAL_PINS); what its board configuration
 * and board.mk fix is the LEDs (running PB0, comms PB7, error PB14), that the
 * Ethernet pins are reserved (PG11, PG13, PB13, PC4, PC5, PA7, PA2, PC1, PA1), and,
 * from ChibiOS's ST_NUCLEO144_F429ZI board.h, the 8 MHz clock from the ST-LINK (HSE
 * bypass) and USB OTG_FS on PA11/PA12. The outputs and inputs below are cefi's choice,
 * all on Arduino or ZIO header pins that are not Ethernet, LED, USB or ST-LINK pins.
 * Not yet run on a board. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "nucleo_f429"
#define BOARD_HSE_HZ 8000000u
#define BOARD_HSE_BYPASS 1          /* the 8 MHz comes from the ST-LINK's MCO */

/* outputs (cefi's choice, all active high):
    1..4  injectors 1..4  Arduino D2 PF15, D3 PE13, D4 PF14, D5 PE11
    5..8  ignition 1..4   D6 PE9, D7 PF13, D8 PF12, D9 PD15
    9 idle valve D10 PD14, 10 fuel pump PE14 (ZIO D38), 11 main relay PE12 (D39),
    12 fan PE10 (D40) */
#define BOARD_OUTS { \
    { GPIOF, 15 }, { GPIOE, 13 }, { GPIOF, 14 }, { GPIOE, 11 }, \
    { GPIOE, 9 }, { GPIOF, 13 }, { GPIOF, 12 }, { GPIOD, 15 }, \
    { GPIOD, 14 }, { GPIOE, 14 }, { GPIOE, 12 }, { GPIOE, 10 } }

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

/* inputs (cefi's choice): crank ZIO D49 PG2, cam D50 PG3 */
#define PIN_CRANK   { GPIOG, 2 }    /* EXTI2 */
#define PIN_CAM     { GPIOG, 3 }    /* EXTI3 */

/* CAN1 on ZIO D67 PD0 (RX) / D66 PD1 (TX), as the ChibiOS board file names them */
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs: rusEFI getRunningLedPin PB0, getCommsLedPin PB7, LED_CRITICAL_ERROR_BRAIN_PIN PB14 */
#define PIN_LED_RUN  { GPIOB, 0 }
#define PIN_LED_COMM { GPIOB, 7 }
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  { GPIOB, 14 }

/* ADC1 channels (cefi's choice, header pins A0..A7 and D13..D12): VBAT PC2 (A7, IN12),
   VIGN PC3 (A2, IN13), TPS PC0 (A1, IN10), MAP PA3 (A0, IN3), CLT PB1 (A6, IN9), IAT PA5
   (D13, IN5), AFR PA6 (D12, IN6), AUX1 PA4 (D24, IN4), AUX2 PA0 (D32, IN0), AUX3 PB1 */
#define BOARD_ADC_CH { 12, 13, 10, 3, 9, 5, 6, 4, 0, 9 }

#endif

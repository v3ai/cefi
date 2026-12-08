/* board.h - the rusEFI Proteus pinout on an STM32H743 (LQFP176 or BGA with the same pin
 * names). rusEFI has no Proteus H7 board: its H7 boards are the uaEFI H723 build and
 * Atlas (H743, meta-info disabled), and the Proteus is built for the F4 (F429) and F7
 * only. So this is not hardware that exists: it is the Proteus F4 pin map (rusEFI's
 * firmware/config/boards/proteus_meta.h, proteus/connectors/{black35,black23,white35}.yaml,
 * proteus/board_configuration.cpp, knock_config.h; see ../proteus-f4/board.h) with every
 * function moved to the H7's pins and channel numbers, as a reference board for the H7
 * platform port (src/plat/stm32h7) and for what a real H7 Proteus would be. The F4's
 * pins keep their names on the H743: GPIO ports, EXTI lines, CAN1 on PD0/PD1 (AF9),
 * SPI3 on PC10..12 (AF6) are the same; the ADC input numbers are not (below).
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "proteus-h7"
/* rusEFI measures the Proteus crystal at boot instead of naming it; so does cefi.
   This value is only used if that measurement fails. */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high):
    1..16  low side 1..16  (black35 3,15,4,16,5,6,7,19,8,20,9,21,10,11,12,23)
   17..28  ignition 1..12  (logic-level coil outputs, black35 35,34,22,33,32,31..25)
   29..32  high side 1..4  (black35 2,1,13,14) */
#define BOARD_OUTS { \
    { GPIOD, 7 }, { GPIOG, 9 }, { GPIOG, 10 }, { GPIOG, 11 }, \
    { GPIOG, 12 }, { GPIOG, 13 }, { GPIOG, 14 }, { GPIOB, 4 }, \
    { GPIOB, 5 }, { GPIOB, 6 }, { GPIOB, 7 }, { GPIOB, 8 }, \
    { GPIOB, 9 }, { GPIOE, 0 }, { GPIOE, 1 }, { GPIOE, 2 }, \
    { GPIOD, 4 }, { GPIOD, 3 }, { GPIOC, 9 }, { GPIOC, 8 }, \
    { GPIOC, 7 }, { GPIOG, 8 }, { GPIOG, 7 }, { GPIOG, 6 }, \
    { GPIOG, 5 }, { GPIOG, 4 }, { GPIOG, 3 }, { GPIOG, 2 }, \
    { GPIOA, 9 }, { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 14 } }

/* Factory tune on this board: injector n on low side n, coil n on ignition n; fuel
   pump LS10, fan LS11, main relay LS12 (rusEFI's Proteus defaults); idle LS13, VVT
   LS14, boost LS15, alternator LS16 (cefi's choice: the flyback-protected outputs);
   no CEL, A/C, tach or spare by default. Battery sense divider 9.2 (rusEFI). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(17 + k_); \
        } \
        (c)->pin_fp = 10; (c)->pin_fan = 11; (c)->pin_mainrly = 12; \
        (c)->pin_iacv = 13; (c)->pin_vvt = 14; (c)->pin_boost = 15; (c)->pin_alt = 16; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->vbat_div = 9200; \
    } while (0)

/* inputs: Hall / conditioned digital inputs on the black 23-pin connector.
   rusEFI's default trigger input is Digital 1 (PC6); Digital 2 is labelled "for
   instance Hall type CAM" and Digital 3 "for instance VSS". VR sensors go through the
   board's VR conditioners to PE7 / PE8, which cefi does not use yet. */
#define PIN_CRANK   { GPIOC, 6 }    /* Digital 1, black23-10, EXTI6 */
#define PIN_CAM     { GPIOE, 11 }   /* Digital 2, black23-1,  EXTI11 */
#define PIN_VSS     { GPIOE, 12 }   /* Digital 3, black23-2,  EXTI12 */
#define PIN_FLEX    { GPIOE, 13 }   /* Digital 5, black23-9,  EXTI13 (cefi's choice) */
#define PIN_SW_CLU  { GPIOE, 14 }   /* Digital 4, black23-3 (cefi's choice) */
#define PIN_SW_AC   { GPIOE, 15 }   /* Digital 6, black23-11 (cefi's choice) */
#define PIN_KNOCK   { GPIOF, 4 }    /* knock 1: ADC3_INP9 */
#define BOARD_KNOCK_CH 9u

/* SD card on SPI3 (C10/C11/C12, CS D2); CAN1 on D0 (RX) / D1 (TX) */
#define BOARD_SD_SPI 3
#define PIN_SD_SCK  { GPIOC, 10 }
#define PIN_SD_MISO { GPIOC, 11 }
#define PIN_SD_MOSI { GPIOC, 12 }
#define PIN_SD_CS   { GPIOD, 2 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs (rusEFI: error PE3, comms PE4, running PE5, warning PE6); assumed active high */
#define PIN_LED_RUN  { GPIOE, 5 }
#define PIN_LED_COMM { GPIOE, 4 }
#define PIN_LED_WARN { GPIOE, 6 }
#define PIN_LED_ERR  { GPIOE, 3 }

/* ADC1 channels in the core's CE_AN_* order: the same pins as the Proteus F4 (rusEFI's
   Proteus defaults), with the H743's ADC1_INPn numbers (not the F4's ADC_INn):
   VBAT and VIGN: battery sense PA7 (INP7); TPS: AV2 PC1 (INP11); MAP: AV1 PC0 (INP10);
   CLT: AT3 PB0 (INP9); IAT: AT2 PC5 (INP8); AFR: AV10 PA5 (INP19);
   AUX1..3: AV3 PC2 (INP12), AV4 PC3 (INP13), AV5 PA0 (INP16; PA0_C is INP0).
   Analog inputs divide by 1.56 and the thermistor inputs have 2.7k pull-ups, as on
   miata-ecus, so the factory sensor calibration applies. */
#define BOARD_ADC_CH { 7, 7, 11, 10, 9, 8, 19, 12, 13, 16 }

#endif

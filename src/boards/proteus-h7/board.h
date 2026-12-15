/* board.h - rusEFI Proteus on an STM32H743 (LQFP176 or BGA with the same pin names).
 * Translated from the rusEFI files named below (config/boards/proteus) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * rusEFI builds the Proteus for the H7 too: firmware/config/boards/proteus/board.mk has an
 * ARCH_STM32H7 branch (STATIC_BOARD_ID_PROTEUS_H7, prepend_proteus_h7.txt, ADC3 knock and
 * software knock off "doesn't work on H7 yet"), though it has no meta-info env, so rusEFI's
 * CI does not build it. The pin map is the Proteus F4 one (rusEFI's
 * firmware/config/boards/proteus_meta.h, proteus/connectors/{black35,black23,white35}.yaml,
 * proteus/board_configuration.cpp, knock_config.h; see ../proteus-f4/board.h) with every
 * function moved to the H7's channel numbers: GPIO ports, EXTI lines, CAN1 on PD0/PD1 (AF9),
 * SPI3 on PC10..12 (AF6) are the F4's, the ADC input numbers are not (below); this is the
 * reference board of the H7 platform port (src/plat/stm32h7).
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "proteus-h7"
#define BOARD_NTC_PULLUP 2700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm), as the Proteus F4 */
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
        (c)->adcVcc = 3.3f;           /* proteus board configuration */ \
        (c)->clt_bias_resistor = 2700; (c)->iat_bias_resistor = 2700;     /* PROTEUS_DEFAULT_AT_PULLUP */ \
        (c)->knock_on = 1;            /* proteus_boardDefaultConfiguration: enableSoftwareKnock */ \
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
#define PIN_KNOCK   { GPIOF, 4 }    /* knock 1: ADC3_INP9 (rusEFI knock_config.h: KNOCK_ADC_CH1 9 on H7) */
#define BOARD_KNOCK_CH 9u
#define PIN_KNOCK2  { GPIOF, 5 }    /* knock 2: ADC3_INP4 (KNOCK_ADC_CH2 4); cefi has one knock input */
#define BOARD_KNOCK2_CH 4u

/* SD card on SPI3 (C10/C11/C12, CS D2); CAN1 on D0 (RX) / D1 (TX) */
#define BOARD_SD_SPI 3
#define PIN_SD_SCK  { GPIOC, 10 }
#define PIN_SD_MISO { GPIOC, 11 }
#define PIN_SD_MOSI { GPIOC, 12 }
#define PIN_SD_CS   { GPIOD, 2 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* Wiring that cefi has no driver for yet, as data (board_configuration.cpp, white35.yaml,
   black23.yaml); BOARD_WIRING_PINS lists them for the host pin-conflict test. */
/* two TLE9201 H-bridges, setupTLE9201IncludingStepper(PWM, DIR, DISABLE): ETB 1 (D12, D10,
   D11, white35), ETB 2 (D13, D9, D8); the second also drives the SBC-style stepper IAC */
#define PIN_ETB1_PWM { GPIOD, 12 }
#define PIN_ETB1_DIR { GPIOD, 10 }
#define PIN_ETB1_DIS { GPIOD, 11 }
#define PIN_ETB2_PWM { GPIOD, 13 }
#define PIN_ETB2_DIR { GPIOD, 9 }
#define PIN_ETB2_DIS { GPIOD, 8 }
/* the second CAN bus (FDCAN2 AF9: PB12 RX, PB13 TX) */
#define PIN_CAN2_RX { GPIOB, 12 }
#define PIN_CAN2_TX { GPIOB, 13 }
/* SPI5, enabled by rusEFI on every build except the F4 (MAX31855 EGT on the F7 build) */
#define PIN_SPI5_SCK  { GPIOF, 7 }
#define PIN_SPI5_MISO { GPIOF, 8 }
#define PIN_SPI5_MOSI { GPIOF, 9 }
/* LPS25 barometer on I2C: lps25BaroSensorScl PB10, lps25BaroSensorSda PB11 (I2C2 AF4) */
#define BOARD_I2C     2                      /* I2C2, AF4 */
#define PIN_I2C_SCL { GPIOB, 10 }
#define PIN_I2C_SDA { GPIOB, 11 }
/* the two VR conditioners' outputs (MAX9926, PROTEUS_VR_1/2); trigger or cam from the tune */
#define PIN_VR1 { GPIOE, 7 }
#define PIN_VR2 { GPIOE, 8 }
#define BOARD_WIRING_PINS { \
    PIN_ETB1_PWM, PIN_ETB1_DIR, PIN_ETB1_DIS, PIN_ETB2_PWM, PIN_ETB2_DIR, PIN_ETB2_DIS, \
    PIN_CAN2_RX, PIN_CAN2_TX, PIN_SPI5_SCK, PIN_SPI5_MISO, PIN_SPI5_MOSI, \
    PIN_I2C_SCL, PIN_I2C_SDA, PIN_VR1, PIN_VR2, PIN_KNOCK2 }

/* the Lua script page: rusEFI's LUA_SCRIPT_SIZE for this board (prepend_proteus_h7.txt) */
#define BOARD_LUA_SIZE 13500

/* LEDs (rusEFI: error PE3, comms PE4, running PE5, warning PE6); active high (board.mk sets
   no LED_PIN_MODE, so rusEFI's default OM_DEFAULT) */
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

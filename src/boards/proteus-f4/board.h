/* board.h - rusEFI Proteus, F4 build (rusEFI builds it for the STM32F429; STM32F407
 * parts behave the same for everything here). Pin map from rusEFI's
 * firmware/config/boards/proteus_meta.h, proteus/connectors/{black35,black23,white35}.yaml,
 * proteus/board_configuration.cpp, board.mk and knock_config.h. The rusEFI side is
 * the reference: where cefi picks a default rusEFI does not set (idle, VVT, boost,
 * alternator outputs, switch inputs), it says so below. Not yet run on a Proteus.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "proteus-f4"
#define BOARD_NTC_PULLUP 2700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm); engine presets'
                                   thermistor curves run with it */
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
   board's VR conditioners to PE7 / PE8: build the board "proteus-f4-vr" (a header that
   includes this one) to take crank and cam from them. */
#define PIN_CRANK   { GPIOC, 6 }    /* Digital 1, black23-10, EXTI6 (TIM3_CH1 would do for BOARD_TRIG_ICU 1) */
#define PIN_CAM     { GPIOE, 11 }   /* Digital 2, black23-1,  EXTI11 (TIM1_CH2) */
#define PIN_VSS     { GPIOE, 12 }   /* Digital 3, black23-2,  EXTI12 */
#define PIN_FLEX    { GPIOE, 13 }   /* Digital 5, black23-9,  EXTI13 (cefi's choice) */
#define PIN_SW_CLU  { GPIOE, 14 }   /* Digital 4, black23-3 (cefi's choice) */
#define PIN_SW_AC   { GPIOE, 15 }   /* Digital 6, black23-11 (cefi's choice) */
#define PIN_KNOCK   { GPIOF, 4 }    /* knock 1: ADC3_IN14 */
#define BOARD_KNOCK_CH 14u

/* SD card on SPI3 (C10/C11/C12, CS D2); CAN1 on D0 (RX) / D1 (TX) */
#define BOARD_SD_SPI 3
#define PIN_SD_SCK  { GPIOC, 10 }
#define PIN_SD_MISO { GPIOC, 11 }
#define PIN_SD_MOSI { GPIOC, 12 }
#define PIN_SD_CS   { GPIOD, 2 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* TunerStudio on USART2, PD5 TX / PD6 RX (rusEFI board.mk: TS_PRIMARY_UxART_PORT=UARTD2,
   EFI_CONSOLE_TX_BRAIN_PIN=D5, EFI_CONSOLE_RX_BRAIN_PIN=D6). Speed: the tune's
   uartConsoleSerialSpeed. */
#define BOARD_TS_UART1 { 2u, { GPIOD, 5 }, { GPIOD, 6 } }

/* LEDs (rusEFI: error PE3, comms PE4, running PE5, warning PE6); assumed active high */
#define PIN_LED_RUN  { GPIOE, 5 }
#define PIN_LED_COMM { GPIOE, 4 }
#define PIN_LED_WARN { GPIOE, 6 }
#define PIN_LED_ERR  { GPIOE, 3 }

/* ADC1 channels in the core's CE_AN_* order (rusEFI's Proteus defaults):
   VBAT and VIGN: battery sense PA7 (IN7); TPS: AV2 PC1 (IN11); MAP: AV1 PC0 (IN10);
   CLT: AT3 PB0 (IN8); IAT: AT2 PC5 (IN15); AFR: AV10 PA5 (IN5);
   AUX1..3: AV3 PC2 (IN12), AV4 PC3 (IN13), AV5 PA0 (IN0).
   Analog inputs divide by 1.56 and the thermistor inputs have 2.7k pull-ups, as on
   miata-ecus, so the factory sensor calibration applies. */
#define BOARD_ADC_CH { 7, 7, 11, 10, 8, 15, 5, 12, 13, 0 }

#endif

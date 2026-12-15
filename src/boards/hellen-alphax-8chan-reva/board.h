/* board.h - AlphaX 8chan rev A (rusEFI firmware/config/boards/hellen/alphax-8chan-revA), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/alphax-8chan-revA/board_configuration.cpp,
 * hellen/alphax-8chan-revA/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-alphax-8chan-reva"
#define BOARD_NTC_PULLUP 4700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm); engine presets'
                                   thermistor curves run with it */
/* rusEFI measures the crystal at boot; so does cefi (used only if that fails) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 G7   injector 1
    2 G8   injector 2
    3 D11  injector 3
    4 D10  injector 4
    5 D9   injector 5 (8chan-C 29C)
    6 F12  injector 6 (8chan-C 28C)
    7 F13  injector 7 (8chan-C 27C)
    8 F14  injector 8 (8chan-C 26C)
    9 C13  ignition 1
   10 E5   ignition 2
   11 E4   ignition 3
   12 E3   ignition 4
   13 E2   ignition 5 (8chan-C 21C)
   14 B8   ignition 6 (8chan-C 20C)
   15 B9   ignition 7 (8chan-C 19C)
   16 E6   ignition 8 (8chan-C 18C)
   17 A8   fuel pump
   18 G12  main relay
   19 G2   fan
   20 G6   tach
   21 D15  VVT
   22 D3   10D 10D - LS 7
   23 A9   11D 11D - LS 8
   24 G13  12D 12D - NOS
   25 C7   13D 13D - Boost
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOA, 8 }, { GPIOG, 12 }, { GPIOG, 2 }, { GPIOG, 6 }, \
    { GPIOD, 15 }, { GPIOD, 3 }, { GPIOA, 9 }, { GPIOG, 13 }, \
    { GPIOC, 7 } }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]; a rusEFI "unassigned" slot
   takes the next unused injector or coil output); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   4700 ohm NTC pull-ups (board configuration). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        (c)->inj_pin[0] = 1; \
        (c)->inj_pin[1] = 2; \
        (c)->inj_pin[2] = 3; \
        (c)->inj_pin[3] = 4; \
        (c)->inj_pin[4] = 5; \
        (c)->inj_pin[5] = 6; \
        (c)->inj_pin[6] = 7; \
        (c)->inj_pin[7] = 8; \
        (c)->ign_pin[0] = 9; \
        (c)->ign_pin[1] = 10; \
        (c)->ign_pin[2] = 11; \
        (c)->ign_pin[3] = 12; \
        (c)->ign_pin[4] = 13; \
        (c)->ign_pin[5] = 14; \
        (c)->ign_pin[6] = 15; \
        (c)->ign_pin[7] = 16; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 21; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 17; (c)->pin_mainrly = 18; (c)->pin_ac = 0; (c)->pin_fan = 19; \
        (c)->pin_cel = 0; (c)->pin_tach = 20; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        CE_SETB(c, boardUseTempPullUp, 1);   /* the board default: boardUseTempPullUp = true */ \
        HELLEN_TUNE(c, 4700); \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* rusEFI's base: IM_SEQUENTIAL */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOA, 10 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* triggerInputPins[1] */
#define PIN_KNOCK   { GPIOF, 7 }    /* software knock: ADC3 channel 5 (rusEFI knock_config.h) */
#define BOARD_KNOCK_CH 5u

/* SD card on SPI2 (rusEFI hellen_logic.h) */
#define BOARD_SD_SPI 2
#define PIN_SD_SCK  { GPIOB, 13 }
#define PIN_SD_MISO { GPIOB, 14 }
#define PIN_SD_MOSI { GPIOB, 15 }
#define PIN_SD_CS   { GPIOB, 12 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs (hellen module): rusEFI drives them inverted (LED_PIN_MODE OM_INVERTED), low = on */
#define BOARD_LEDS_INVERTED 1
#define PIN_LED_RUN  { GPIOG, 1 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOG, 0 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 0, 8, 14, 7 }

/* board switches (alphax-8chan-revA/board_configuration.cpp, alphax_8chan_revA_boardInitHardware), each set from its
   tune bit (Board control dialogs): the CLT / IAT pull-ups are switched in by H144_OUT_IO4 (PG5, alphaTempPullUp), high =
   in circuit, the board default (boardUseTempPullUp = true) the 4700 ohm NTC tables assume, so driven high from reset;
   the crank pull-up (OUT_IO5, PD2), the tach pull-up (OUT_IO6, PG11), the 2-step pull-down (OUT_IO7, PG3), the cam
   pull-down (OUT_IO8, PG4) and the D2 / D3 / D4 pull-downs (the SPI3 SCK / MISO / MOSI pins PC10 / PC11 / PC12), all off
   in rusEFI's default tune, are driven low from reset. rusEFI leaves the cam VR and D5 switches of this revision out. */
#define BOARD_INIT_HIGH { { GPIOG, 5 } }
#define BOARD_SAFE_LOW { { GPIOD, 2 }, { GPIOG, 11 }, { GPIOG, 3 }, { GPIOG, 4 }, { GPIOC, 10 }, { GPIOC, 11 }, \
    { GPIOC, 12 } }
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOG, 5, CE_B(c, boardUseTempPullUp));      /* OUT_IO4 */ \
        W(GPIOD, 2, CE_B(c, boardUseCrankPullUp));     /* OUT_IO5 */ \
        W(GPIOG, 11, CE_B(c, boardUseTachPullUp));     /* OUT_IO6 */ \
        W(GPIOG, 3, CE_B(c, boardUse2stepPullDown));   /* OUT_IO7 */ \
        W(GPIOG, 4, CE_B(c, boardUseCamPullDown));     /* OUT_IO8 */ \
        W(GPIOC, 10, CE_B(c, boardUseD2PullDown));     /* SPI3 SCK */ \
        W(GPIOC, 11, CE_B(c, boardUseD3PullDown));     /* SPI3 MISO */ \
        W(GPIOC, 12, CE_B(c, boardUseD4PullDown));     /* SPI3 MOSI */ \
    } while (0)

/* power-management enable: rusEFI setHellenEnPin(H144_OUT_IO3) (G14) high at start-up
   (enableBoardOnStartUp); cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOG, 14 }

#endif

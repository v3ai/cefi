/* board.h - AlphaX 2chan (rusEFI firmware/config/boards/hellen/alphax-2chan), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/alphax-2chan/board_configuration.cpp,
 * hellen/alphax-2chan/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-alphax-2chan"
#define BOARD_NTC_PULLUP 4700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm); engine presets'
                                   thermistor curves run with it */
/* rusEFI measures the crystal at boot; so does cefi (used only if that fails) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 G7   injector 1
    2 G8   injector 2
    3 D11  injector 3 (alphax-2chan-aux X2)
    4 D10  injector 4 (alphax-2chan-aux X4)
    5 C13  ignition 1
    6 E5   ignition 3
    7 E4   ignition 3 (alphax-2chan-aux X8)
    8 E3   ignition 4 (alphax-2chan-aux X6)
    9 C6   fuel pump
   10 C8   fan
   11 C7   tach
   12 D9   X9 Aux9 - HS1
   13 F12  X10 Aux10 - HS2
   14 D13  C8 ___ - Idle
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOC, 6 }, { GPIOC, 8 }, { GPIOC, 7 }, { GPIOD, 9 }, \
    { GPIOF, 12 }, { GPIOD, 13 } }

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
        (c)->inj_pin[2] = 0; \
        (c)->inj_pin[3] = 0; \
        (c)->inj_pin[4] = 3; \
        (c)->inj_pin[5] = 4; \
        (c)->ign_pin[0] = 5; \
        (c)->ign_pin[1] = 0; \
        (c)->ign_pin[2] = 6; \
        (c)->ign_pin[3] = 0; \
        (c)->ign_pin[4] = 7; \
        (c)->ign_pin[5] = 8; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 9; (c)->pin_mainrly = 0; (c)->pin_ac = 0; (c)->pin_fan = 10; \
        (c)->pin_cel = 0; (c)->pin_tach = 11; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 200; (c)->map_p0 = 200; (c)->map_v1 = 4800; (c)->map_p1 = 4000; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        CE_SETB(c, boardUseTempPullUp, 1);   /* the board default: boardUseTempPullUp = true */ \
        HELLEN_TUNE(c, 4700); \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* rusEFI's base: IM_SEQUENTIAL */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* triggerInputPins[1] */
#define PIN_KNOCK   { GPIOF, 7 }    /* software knock: ADC3 channel 5 (rusEFI knock_config.h) */
#define BOARD_KNOCK_CH 5u

/* SD card on SPI1 (rusEFI hellen_logic.h) */
#define BOARD_SD_SPI 1
#define PIN_SD_SCK  { GPIOB, 3 }
#define PIN_SD_MISO { GPIOB, 4 }
#define PIN_SD_MOSI { GPIOB, 5 }
#define PIN_SD_CS   { GPIOB, 6 }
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
   (Hellen standard analog inputs; MAP sensor MT_MPXH6400) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 1, 8, 14, 7 }

/* board switches (alphax-2chan/board_configuration.cpp, alphax_2chan_boardInitHardware), each set from its tune bit
   (Board control dialogs): the CLT / IAT pull-ups are switched in by H144_OUT_IO4 (PG5, alphaTempPullUp), high = in
   circuit, the board default (boardUseTempPullUp = true) the 4700 ohm NTC tables assume, so driven high from reset; the
   tach pull-up (OUT_IO1, PD3), the crank +/- pull-ups (OUT_IO2 / OUT_IO5, PA9 / PD2), the 2-step pull-down (OUT_IO7,
   PG3) and the cam pull-down (OUT_IO8, PG4), all off in rusEFI's default tune, are driven low from reset. */
#define BOARD_INIT_HIGH { { GPIOG, 5 } }
#define BOARD_SAFE_LOW { { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 2 }, { GPIOG, 3 }, { GPIOG, 4 } }
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOD, 3, CE_B(c, boardUseTachPullUp));      /* OUT_IO1 */ \
        W(GPIOG, 5, CE_B(c, boardUseTempPullUp));      /* OUT_IO4 */ \
        W(GPIOA, 9, CE_B(c, boardUseCrankPullUp));     /* OUT_IO2: crank + */ \
        W(GPIOD, 2, CE_B(c, boardUseCrankPullUp));     /* OUT_IO5: crank - */ \
        W(GPIOG, 3, CE_B(c, boardUse2stepPullDown));   /* OUT_IO7 */ \
        W(GPIOG, 4, CE_B(c, boardUseCamPullDown));     /* OUT_IO8 */ \
    } while (0)

/* power-management enable: only the mega-module revisions are supported. rusEFI setHellenMegaEnPin() (mega-module revisions; before them rusEFI uses H144_OUT_IO3 = G14) drives H144_GP8 = MM100_GP8 (E10, PWR_EN)
   high at start-up (enableBoardOnStartUp); cefi drives it high in hw_init; on the older revisions
   that is not the enable (rusEFI picks G14 from the board ID at run time), so they need a variant with PIN_PWR_EN { GPIOG, 14 } */
#define PIN_PWR_EN  { GPIOE, 10 }

#endif

/* board.h - AlphaX 4chan (F4) (rusEFI firmware/config/boards/hellen/alphax-4chan), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/alphax-4chan/board_configuration.cpp,
 * hellen/alphax-4chan/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-alphax-4chan"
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
    5 D9   injector 5 (alphax-4chan-aux X2)
    6 F12  injector 6 (alphax-4chan-aux X4)
    7 C13  ignition 1
    8 E5   ignition 2
    9 E4   ignition 3
   10 E3   ignition 4
   11 E2   ignition 5 (alphax-4chan-aux X6)
   12 B8   ignition 6 (alphax-4chan-aux X8)
   13 A8   fuel pump
   14 G12  main relay
   15 G2   fan
   16 G10  tach
   17 B9   VVT
   18 C7   boost
   19 D15  X9 Aux9 - High1 legacy F2
   20 D12  X10 Aux10 - High2 legacy F4
   21 G6   A4old A4 - Tachometer legacy up to
   22 D13  C8 C8 - Idle
   23 G11  E2 E2 - Out NOS
   24 C9   F1 F1 - Idle2
   25 E6   F4g F4 - VVT#2 rev G
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOA, 8 }, { GPIOG, 12 }, { GPIOG, 2 }, { GPIOG, 10 }, \
    { GPIOB, 9 }, { GPIOC, 7 }, { GPIOD, 15 }, { GPIOD, 12 }, \
    { GPIOG, 6 }, { GPIOD, 13 }, { GPIOG, 11 }, { GPIOC, 9 }, \
    { GPIOE, 6 } }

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
        (c)->ign_pin[0] = 7; \
        (c)->ign_pin[1] = 8; \
        (c)->ign_pin[2] = 9; \
        (c)->ign_pin[3] = 10; \
        (c)->ign_pin[4] = 11; \
        (c)->ign_pin[5] = 12; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 17; (c)->pin_boost = 18; (c)->pin_alt = 0; \
        (c)->pin_fp = 13; (c)->pin_mainrly = 14; (c)->pin_ac = 0; (c)->pin_fan = 15; \
        (c)->pin_cel = 0; (c)->pin_tach = 16; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 200; (c)->map_p0 = 200; (c)->map_v1 = 4800; (c)->map_p1 = 4000; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        CE_SETB(c, boardUseTempPullUp, 1);   /* the board default: boardUseTempPullUp = true */ \
        HELLEN_TUNE(c, 4700); \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* rusEFI's base: IM_SEQUENTIAL */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     PIN_NONE
#define PIN_FLEX    { GPIOA, 7 }    /* connector main E7 */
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
#define BOARD_ADC_CH { 5, 5, 4, 2, 12, 13, 1, 8, 14, 7 }

/* board switches (alphax-4chan/board_configuration.cpp, alphax_4chan_boardInitHardware, the mega-module pin set), each
   set from its tune bit (Board control dialogs): the CLT / IAT pull-ups are switched in by H144_OUT_IO4 (PG5,
   alphaTempPullUp), high = in circuit, the board default (boardUseTempPullUp = true) the 4700 ohm NTC tables assume, so
   driven high from reset; the tach pull-up (OUT_IO1, PD3), the crank +/- pull-ups (OUT_IO2 / OUT_IO5, PA9 / PD2), the
   2-step pull-down (OUT_IO7, PG3), the cam pull-down (GP_IO4, PG9), the cam VR pull-up (OUT_IO9, PG13) and the D3 / D4 /
   D5 pull-downs (OUT_IO8 PG4, LS_7 PF13, LS_8 PF14), all off in rusEFI's default tune, are driven low from reset. The
   D2 pull-down (OUT_IO13, PG6) is output 21 too: low from reset as an output, it follows boardUseD2PullDown while
   output 21 has no job (none in the factory tune); with one the platform leaves the pin to the output (hw.c
   ctl_write, as the F7's). */
#define BOARD_INIT_HIGH { { GPIOG, 5 } }
#define BOARD_SAFE_LOW { { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 2 }, { GPIOG, 3 }, { GPIOG, 9 }, { GPIOG, 13 }, \
    { GPIOG, 4 }, { GPIOF, 13 }, { GPIOF, 14 } }
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOD, 3, CE_B(c, boardUseTachPullUp));      /* OUT_IO1 */ \
        W(GPIOG, 5, CE_B(c, boardUseTempPullUp));      /* OUT_IO4 */ \
        W(GPIOA, 9, CE_B(c, boardUseCrankPullUp));     /* OUT_IO2: crank + */ \
        W(GPIOD, 2, CE_B(c, boardUseCrankPullUp));     /* OUT_IO5: crank - */ \
        W(GPIOG, 3, CE_B(c, boardUse2stepPullDown));   /* OUT_IO7 */ \
        W(GPIOG, 9, CE_B(c, boardUseCamPullDown));     /* GP_IO4 */ \
        W(GPIOG, 13, CE_B(c, boardUseCamVrPullUp));    /* OUT_IO9 */ \
        W(GPIOG, 6, CE_B(c, boardUseD2PullDown));      /* OUT_IO13 (output 21) */ \
        W(GPIOG, 4, CE_B(c, boardUseD3PullDown));      /* OUT_IO8 */ \
        W(GPIOF, 13, CE_B(c, boardUseD4PullDown));     /* LS_7 */ \
        W(GPIOF, 14, CE_B(c, boardUseD5PullDown));     /* LS_8 */ \
    } while (0)

/* power-management enable: only the mega-module revisions are supported. rusEFI setHellenMegaEnPin() (rev G and newer; up to rev F rusEFI uses H144_OUT_IO3 = G14) drives H144_GP8 = MM100_GP8 (E10, PWR_EN)
   high at start-up (enableBoardOnStartUp); cefi drives it high in hw_init; on the older revisions
   that is not the enable (rusEFI picks G14 from the board ID at run time), so they need a variant with PIN_PWR_EN { GPIOG, 14 } */
#define PIN_PWR_EN  { GPIOE, 10 }

#endif

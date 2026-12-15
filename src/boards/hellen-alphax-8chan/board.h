/* board.h - AlphaX 8chan (F4) (rusEFI firmware/config/boards/hellen/alphax-8chan), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/alphax-8chan/board_configuration.cpp,
 * hellen/alphax-8chan/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-alphax-8chan"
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
    5 D9   injector 5 (8chan-D 5D)
    6 F12  injector 6 (8chan-D 6D)
    7 F13  injector 7 (8chan-D 7D)
    8 F14  injector 8 (8chan-D 13D)
    9 H5   injector 9 (8chan-D 19D)
   10 H4   injector 10 (8chan-D 26D)
   11 H3   injector 11 (8chan-D 25D)
   12 H2   injector 12 (8chan-D 24D)
   13 C13  ignition 1
   14 E5   ignition 2
   15 E4   ignition 3
   16 E3   ignition 4
   17 E2   ignition 5 (8chan-C 14C)
   18 B8   ignition 6 (8chan-C 28C)
   19 B9   ignition 7 (8chan-C 21C)
   20 E6   ignition 8 (8chan-C 15C)
   21 C10  ignition 9 (8chan-C 29C)
   22 C11  ignition 10 (8chan-C 23C)
   23 C12  ignition 11 (8chan-C 30C)
   24 A15  ignition 12 (8chan-C 31C)
   25 D4   main relay
   26 D12  5C 5C - High Side 1
   27 A9   6C 6C - High Side 2
   28 D3   7C 7C - High Side 3
   29 G14  8C 8C - Low Side 3
   30 G5   9C 9C - Low Side 4
   31 D2   17C 17C - Low Side 5
   32 G11  25C 25C - Low Side 6
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOH, 5 }, { GPIOH, 4 }, { GPIOH, 3 }, { GPIOH, 2 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOC, 10 }, { GPIOC, 11 }, { GPIOC, 12 }, { GPIOA, 15 }, \
    { GPIOD, 4 }, { GPIOD, 12 }, { GPIOA, 9 }, { GPIOD, 3 }, \
    { GPIOG, 14 }, { GPIOG, 5 }, { GPIOD, 2 }, { GPIOG, 11 } }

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
        (c)->inj_pin[8] = 9; \
        (c)->inj_pin[9] = 10; \
        (c)->inj_pin[10] = 11; \
        (c)->inj_pin[11] = 12; \
        (c)->ign_pin[0] = 13; \
        (c)->ign_pin[1] = 14; \
        (c)->ign_pin[2] = 15; \
        (c)->ign_pin[3] = 16; \
        (c)->ign_pin[4] = 17; \
        (c)->ign_pin[5] = 18; \
        (c)->ign_pin[6] = 19; \
        (c)->ign_pin[7] = 20; \
        (c)->ign_pin[8] = 21; \
        (c)->ign_pin[9] = 22; \
        (c)->ign_pin[10] = 23; \
        (c)->ign_pin[11] = 24; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 0; (c)->pin_mainrly = 25; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        CE_SETB(c, boardUseTempPullUp, 1);   /* the board default: boardUseTempPullUp = true */ \
        HELLEN_TUNE(c, 4700); \
        (c)->adcVcc = 3.0f;    /* rusEFI's default: this board's configuration does not call setHellenAnalogDividers */ \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* rusEFI's base: IM_SEQUENTIAL */ \
        (c)->vvt_cam_mode1 = 1; (c)->vvt_cam_mode2 = 1;   /* vvtMode[0], [1] VVT_SINGLE_TOOTH */ \
        (c)->vvt_cam_in1 = 1; (c)->vvt_cam_in2 = 1; (c)->vvt_cam_in3 = 1; (c)->vvt_cam_in4 = 1; \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOA, 10 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOE, 12 }    /* camInputs[0] */
#define PIN_CAM2    { GPIOE, 13 }    /* camInputs[1] MM176_IN_D2 */
#define PIN_CAM3    { GPIOE, 14 }    /* camInputs[2] MM176_IN_D3 */
#define PIN_CAM4    { GPIOE, 15 }    /* camInputs[3] MM176_IN_D4 */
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
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 7 }

/* board switches (alphax-8chan/board_configuration.cpp, alphax_8chan_boardInitHardware), each set from its tune bit
   (Board control dialogs): the CLT / IAT pull-ups are switched in by MM176_OUT_IO12 (PA8, tempPullUp), high = in
   circuit, the board default (boardUseTempPullUp = true) the 4700 ohm NTC tables assume, so driven high from reset; the
   crank pull-up (MM176_GP16, PH7), the Hall 1-5 pull-downs (MM176_OUT_IO10 PG12, MM176_GP21..GP24 PI11..PI8) and the
   flex pull-down (MM176_GP25, PI4), all off in rusEFI's default tune, are driven low from reset. */
#define BOARD_INIT_HIGH { { GPIOA, 8 } }
#define BOARD_SAFE_LOW { { GPIOH, 7 }, { GPIOG, 12 }, { GPIOI, 11 }, { GPIOI, 10 }, { GPIOI, 9 }, { GPIOI, 8 }, \
    { GPIOI, 4 } }
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOH, 7, CE_B(c, boardUseCrankPullUp));     /* GP16 */ \
        W(GPIOG, 12, CE_B(c, boardUseH1PullDown));     /* OUT_IO10 */ \
        W(GPIOI, 11, CE_B(c, boardUseH2PullDown));     /* GP21 */ \
        W(GPIOI, 10, CE_B(c, boardUseH3PullDown));     /* GP22 */ \
        W(GPIOI, 9, CE_B(c, boardUseH4PullDown));      /* GP23 */ \
        W(GPIOI, 8, CE_B(c, boardUseH5PullDown));      /* GP24 */ \
        W(GPIOI, 4, CE_B(c, boardUseFlexPullDown));    /* GP25 */ \
        W(GPIOA, 8, CE_B(c, boardUseTempPullUp));      /* OUT_IO12 */ \
    } while (0)

/* power-management enable: rusEFI setHellenEnPin(MM176_EN_PIN) drives MM176_GP8 = H144_GP8 (E10, PWR_EN)
   high at start-up (enableBoardOnStartUp); cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOE, 10 }

#endif

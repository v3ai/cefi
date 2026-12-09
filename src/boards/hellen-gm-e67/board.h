/* board.h - Hellen GM E67 (rusEFI firmware/config/boards/hellen/hellen-gm-e67), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen-gm-e67/board_configuration.cpp,
 * hellen/hellen-gm-e67/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"
#include "../../core/ce_etype.h"

#define BOARD_NAME   "hellen-gm-e67"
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
    5 D9   injector 5
    6 F12  injector 6
    7 F13  injector 7
    8 F14  injector 8
    9 C13  ignition 1
   10 E5   ignition 2
   11 E4   ignition 3
   12 E3   ignition 4
   13 E2   ignition 5
   14 B8   ignition 6
   15 B9   ignition 7
   16 E6   ignition 8
   17 D2   fuel pump
   18 G14  main relay
   19 A8   fan
   20 G4   check-engine lamp
   21 D15  tach
   22 C9   boost
   23 D13  alternator
   24 G2   U12 C1-12 Check Engine
   25 G11  U26 C1-26 - Starter Relay
   26 D14  U39 C1-39 - VSS Output
   27 G13  G16 C3-16 - Coolant Pump
   28 D3   J4_4_broken2 J4_5 Error Light
   29 C12  J7_1 J7_1 AUX
   30 C11  J7_2 J7_2 AUX
   31 C10  J7_3 J7_3 AUX
   32 A15  J7_4 J7_4 AUX
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOD, 2 }, { GPIOG, 14 }, { GPIOA, 8 }, { GPIOG, 4 }, \
    { GPIOD, 15 }, { GPIOC, 9 }, { GPIOD, 13 }, { GPIOG, 2 }, \
    { GPIOG, 11 }, { GPIOD, 14 }, { GPIOG, 13 }, { GPIOD, 3 }, \
    { GPIOC, 12 }, { GPIOC, 11 }, { GPIOC, 10 }, { GPIOA, 15 } }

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
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 22; (c)->pin_alt = 23; \
        (c)->pin_fp = 17; (c)->pin_mainrly = 18; (c)->pin_ac = 0; (c)->pin_fan = 19; \
        (c)->pin_cel = 20; (c)->pin_tach = 21; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        /* hellen_gm_e67_boardDefaultConfiguration() calls setGmLs4(): the LS4 V8 (rusEFI engine \
           type 27, GM_SBC_GEN4) is this board's factory engine (after the sensor inputs, \
           as in rusEFI: its MAP and TPS win); the board's own settings follow */ \
        (void)ce_etype_preset((c), 27, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* injectionMode = IM_SEQUENTIAL */ \
        (c)->trigger_invert = 1;      /* invertPrimaryTriggerSignal = true */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOF, 4 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOF, 6 }    /* camInputs[0] */
#define PIN_VSS     { GPIOF, 11 }    /* connector grey G66 */
#define PIN_SW_CLU  { GPIOE, 13 }    /* clutchDownPin */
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
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 1, 8, 14, 7 }

#endif

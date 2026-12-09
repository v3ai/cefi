/* board.h - Hellen 121 VAG (rusEFI firmware/config/boards/hellen/hellen121vag), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen121vag/board_configuration.cpp,
 * hellen/hellen121vag/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h / hellen_original_mcu_meta.h (H176_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen121vag"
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
    5 D9   injector 5 (main 113a)
    6 F12  injector 6 (main 112a)
    7 F13  injector 7 (main 19a)
    8 F14  injector 8 (main 24a)
    9 I8   ignition 1
   10 E5   ignition 2
   11 E4   ignition 3
   12 E3   ignition 4
   13 E2   ignition 5 (main 103a)
   14 I5   ignition 6 (main 110a)
   15 I6   ignition 7 (main 8a)
   16 I7   ignition 8 (main 95a)
   17 H14  fuel pump
   18 I2   main relay
   19 D12  fan
   20 G4   check-engine lamp
   21 D15  tach
   22 G5   idle valve
   23 D2   auxP7 ___ output
   24 G11  auxP8 ___ output
   25 C9   18a 18 - VVT2 B1
   26 I0   22a 22 - VVT1 1
   27 D13  37 37 - TACH
   28 A9   104a 104 Wastegate
   29 D14  105a_legacy 105 - IDLE rev A,B
   30 G3   115a 115 - VVT1_2
   31 C8   120a 120 - VVT2 B2
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOI, 8 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOI, 5 }, { GPIOI, 6 }, { GPIOI, 7 }, \
    { GPIOH, 14 }, { GPIOI, 2 }, { GPIOD, 12 }, { GPIOG, 4 }, \
    { GPIOD, 15 }, { GPIOG, 5 }, { GPIOD, 2 }, { GPIOG, 11 }, \
    { GPIOC, 9 }, { GPIOI, 0 }, { GPIOD, 13 }, { GPIOA, 9 }, \
    { GPIOD, 14 }, { GPIOG, 3 }, { GPIOC, 8 } }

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
        (c)->pin_iacv = 22; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 17; (c)->pin_mainrly = 18; (c)->pin_ac = 0; (c)->pin_fan = 19; \
        (c)->pin_cel = 20; (c)->pin_tach = 21; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 400; (c)->map_p0 = 200; (c)->map_v1 = 4650; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        /* hellen121_vag_boardDefaultConfiguration (rusEFI sets these in the board, engine type \
           71 HELLEN_121_VAG_4_CYL applies nothing): globalTriggerAngleOffset 93 (cefi's \
           trigger_offset has the sign reversed, 0.1 degree), vvtMode[0] VVT_BOSCH_QUICK_START \
           on cam input 1, MAP Bosch 2.5 bar (above), knock, coils; fuelReferencePressure 300 \
           without a compensation mode */ \
        (c)->trigger_offset = -930; \
        (c)->vvt_cam_mode1 = 5; (c)->vvt_cam_in1 = 1; \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* camInputs[0] */
#define PIN_VSS     { GPIOF, 11 }    /* connector main 54a */
#define PIN_KNOCK   { GPIOF, 7 }    /* software knock: ADC3 channel 5 (rusEFI knock_config.h) */
#define BOARD_KNOCK_CH 5u

/* SD card on SPI3 (rusEFI hellen_logic.h) */
#define BOARD_SD_SPI 3
#define PIN_SD_SCK  { GPIOC, 10 }
#define PIN_SD_MISO { GPIOC, 11 }
#define PIN_SD_MOSI { GPIOC, 12 }
#define PIN_SD_CS   { GPIOA, 15 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs (hellen module): rusEFI drives them inverted (LED_PIN_MODE OM_INVERTED), low = on */
#define BOARD_LEDS_INVERTED 1
#define PIN_LED_RUN  { GPIOH, 9 }
#define PIN_LED_COMM { GPIOH, 10 }
#define PIN_LED_WARN { GPIOH, 11 }
#define PIN_LED_ERR  { GPIOH, 8 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_BOSCH_2_5) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 1, 8, 14, 7 }

#endif

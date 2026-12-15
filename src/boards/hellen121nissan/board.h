/* board.h - Hellen 121 Nissan (rusEFI firmware/config/boards/hellen/hellen121nissan), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen121nissan/board_configuration.cpp,
 * hellen/hellen121nissan/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen121nissan"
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
    7 C13  ignition 1
    8 E5   ignition 2
    9 E4   ignition 3
   10 E3   ignition 4
   11 E2   ignition 5
   12 B8   ignition 6
   13 D12  fuel pump
   14 G14  main relay
   15 C8   aux2 2 Aux Low 3
   16 C7   aux3 3 Aux Low 2
   17 C6   aux8 8 Aux Low 1
   18 F13  10a 10 - VTC Left
   19 F14  11a 11 - VTC Right
   20 D3   29a 29 - VIAS
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOD, 12 }, { GPIOG, 14 }, { GPIOC, 8 }, { GPIOC, 7 }, \
    { GPIOC, 6 }, { GPIOF, 13 }, { GPIOF, 14 }, { GPIOD, 3 } }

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
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 13; (c)->pin_mainrly = 14; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 4445; \
        (c)->inj_flow = 296; \
        HELLEN_TUNE(c, 4700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->ign_mode = CE_IGN_COP;   /* ignitionMode = IM_INDIVIDUAL_COILS */ \
        (c)->inj_mode = CE_INJ_SEQ;   /* injectionMode = IM_SEQUENTIAL */ \
        (c)->load_mode = CE_LOAD_ALPHAN;   /* fuelAlgorithm = LM_ALPHA_N */ \
        (c)->crank_rpm = 400;         /* cranking.rpm */ \
        (c)->fan_on = 850; (c)->fan_off = 810;   /* fanOn/OffTemperature 85/81 */ \
        (c)->fanOnTemperature = 85; (c)->fanOffTemperature = 81; \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* camInputs[0] */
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
#define PIN_LED_RUN  { GPIOG, 1 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOG, 0 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 0, 8, 14, 7 }

#endif

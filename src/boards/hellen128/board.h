/* board.h - Hellen 128 Mercedes (rusEFI firmware/config/boards/hellen/hellen128), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen128/board_configuration.cpp,
 * hellen/hellen128/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h / hellen_original_mcu_meta.h (H176_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen128"
#define BOARD_NTC_PULLUP 2700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm); engine presets'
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
    9 I8   ignition 1
   10 E5   ignition 2
   11 E4   ignition 3
   12 E3   ignition 4
   13 E2   ignition 5
   14 I5   ignition 6
   15 I6   ignition 7
   16 I7   ignition 8
   17 D15  fuel pump
   18 D12  fan
   19 I1   P19 P19_OUT_LOW11
   20 H15  P34 P34_OUT_LOW8
   21 I0   P35 P35_OUT_LOW9
   22 C9   P33 P33_PWM5
   23 A8   P18 P18_OUT_PP2
   24 H14  C21 C21 - Evap Purge Control
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOI, 8 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOI, 5 }, { GPIOI, 6 }, { GPIOI, 7 }, \
    { GPIOD, 15 }, { GPIOD, 12 }, { GPIOI, 1 }, { GPIOH, 15 }, \
    { GPIOI, 0 }, { GPIOC, 9 }, { GPIOA, 8 }, { GPIOH, 14 } }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]; a rusEFI "unassigned" slot
   takes the next unused injector or coil output); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   2700 ohm NTC pull-ups (board configuration). */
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
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 17; (c)->pin_mainrly = 0; (c)->pin_ac = 0; (c)->pin_fan = 18; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 2700); \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* camInputs[0] */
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
#define PIN_LED_RUN  { GPIOH, 9 }
#define PIN_LED_COMM { GPIOH, 10 }
#define PIN_LED_WARN { GPIOH, 11 }
#define PIN_LED_ERR  { GPIOH, 8 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 0, 8, 14, 7 }

#endif

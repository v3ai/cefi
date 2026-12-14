/* board.h - Hellen 81 (rusEFI firmware/config/boards/hellen/hellen81), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen81/board_configuration.cpp,
 * hellen/hellen81/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h / hellen_original_mcu_meta.h (H176_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen81"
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
    5 D9   injector 5 (main 30)
    6 F12  injector 6 (main 25)
    7 F13  injector 7 (main 72)
    8 F14  injector 8 (main 73)
    9 I8   ignition 1
   10 E5   ignition 2
   11 E4   ignition 3
   12 E3   ignition 4
   13 E2   ignition 5 (main 24)
   14 B8   ignition 6 (main 23)
   15 B9   ignition 7 (main 22)
   16 E6   ignition 8 (main 21)
   17 G2   fuel pump
   18 I2   main relay
   19 D12  fan
   20 D14  tach
   21 D15  10 10 - OUT_FUEL
   22 H13  11 11 - OUT_HIGH
   23 A9   28 28 - OUT_O2H2
   24 G4   31 31 - OUT_CE
   25 G3   46 46 - OUT_CANIST
   26 H14  48 48 - OUT_O2H
   27 I1   49 49 - OUT_HEATER
   28 I0   50 50 - OUT_STARTER
   29 D13  60 60 - OUT_IO
   30 C9   64 64 - OUT_COIL_B2
   31 C8   65 65 - OUT_COIL_B1
   32 C7   66 66 - OUT_COIL_A2
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOI, 8 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOG, 2 }, { GPIOI, 2 }, { GPIOD, 12 }, { GPIOD, 14 }, \
    { GPIOD, 15 }, { GPIOH, 13 }, { GPIOA, 9 }, { GPIOG, 4 }, \
    { GPIOG, 3 }, { GPIOH, 14 }, { GPIOI, 1 }, { GPIOI, 0 }, \
    { GPIOD, 13 }, { GPIOC, 9 }, { GPIOC, 8 }, { GPIOC, 7 } }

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
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 17; (c)->pin_mainrly = 18; (c)->pin_ac = 0; (c)->pin_fan = 19; \
        (c)->pin_cel = 0; (c)->pin_tach = 20; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* camInputs[0] */
#define PIN_VSS     { GPIOF, 11 }    /* connector main 59 */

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
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 7 }

#endif

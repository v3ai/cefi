/* board.h - Hellen small CAN board (rusEFI firmware/config/boards/hellen/small-can-board), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/small-can-board/board_configuration.cpp,
 * hellen/small-can-board/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_mm64_meta.h (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-small-can-board"
#define BOARD_NTC_PULLUP 0      /* rusEFI's small-can-board does not call setDefaultHellenAtPullUps: no forced
                                   pull-up, a preset's own curve pull-up is used */
/* rusEFI measures the crystal at boot; so does cefi (used only if that fails) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 B7   A7 ___ - Low Side
    2 C8   A8 ___ - Low Side
    3 C9   B8 ___ - Low Side
    4 A8   C8 ___ - Low Side
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOB, 7 }, { GPIOC, 8 }, { GPIOC, 9 }, { GPIOA, 8 } }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]; a rusEFI "unassigned" slot
   takes the next unused injector or coil output); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   4700 ohm NTC pull-ups (rusEFI's Hellen default (HELLEN_DEFAULT_AT_PULLUP)). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 0; (c)->pin_mainrly = 0; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   PIN_NONE   /* no trigger input on this board */
#define PIN_CAM     PIN_NONE

/* SD card on SPI3 (rusEFI hellen_logic.h) */
#define BOARD_SD_SPI 3
#define PIN_SD_SCK  { GPIOB, 3 }
#define PIN_SD_MISO { GPIOB, 4 }
#define PIN_SD_MOSI { GPIOC, 12 }
#define PIN_SD_CS   { GPIOD, 2 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOB, 8 }
#define PIN_CAN_TX  { GPIOB, 9 }

/* LEDs (hellen module): rusEFI drives them inverted (LED_PIN_MODE OM_INVERTED), low = on */
#define BOARD_LEDS_INVERTED 1
#define PIN_LED_COMM { GPIOB, 1 }
#define PIN_LED_ERR  { GPIOB, 0 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 11, 11, 4, 10, 12, 13, 0, 8, 14, 7 }

/* power-management enable: rusEFI setHellen64MegaEnPin() drives MM64_GP1 (C13) high at start-up
   (enableBoardOnStartUp); cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOC, 13 }

#endif

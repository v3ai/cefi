/* board.h - Hellen Miata NB1 (rusEFI firmware/config/boards/hellen/hellenMiataNB1), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellenMiataNB1/board_configuration.cpp,
 * hellen/hellenMiataNB1/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-miata-nb1"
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
    5 C13  ignition 1
    6 E5   ignition 3
    7 G2   fuel pump
    8 I2   main relay
    9 D12  fan
   10 G11  A/C relay
   11 G4   check-engine lamp
   12 D13  tach
   13 D14  idle valve
   14 F12  boost
   15 D15  alternator
   16 A9   fan 2
   17 G12  1Q 1Q - Aternator Warning Lamp
   18 D3   1U 1U - O2H
   19 G13  3V 3V - O2H2
   20 D9   4E 4E - VVT
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOG, 2 }, { GPIOI, 2 }, \
    { GPIOD, 12 }, { GPIOG, 11 }, { GPIOG, 4 }, { GPIOD, 13 }, \
    { GPIOD, 14 }, { GPIOF, 12 }, { GPIOD, 15 }, { GPIOA, 9 }, \
    { GPIOG, 12 }, { GPIOD, 3 }, { GPIOG, 13 }, { GPIOD, 9 } }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]; a rusEFI "unassigned" slot
   takes the next unused injector or coil output); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   4700 ohm NTC pull-ups (board configuration). */
#define BOARD_TUNE_BOARD(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        (c)->inj_pin[0] = 1; \
        (c)->inj_pin[1] = 2; \
        (c)->inj_pin[2] = 3; \
        (c)->inj_pin[3] = 4; \
        (c)->ign_pin[0] = 5; \
        (c)->ign_pin[1] = 6; \
        (c)->ign_pin[2] = 6; \
        (c)->ign_pin[3] = 5; \
        (c)->pin_iacv = 13; (c)->pin_vvt = 0; (c)->pin_boost = 14; (c)->pin_alt = 15; \
        (c)->pin_fp = 7; (c)->pin_mainrly = 8; (c)->pin_ac = 10; (c)->pin_fan = 9; \
        (c)->pin_cel = 11; (c)->pin_tach = 12; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        /* rusEFI's setBoardDefaultConfiguration: software knock on, ignition mode coils */ \
        (c)->knock_on = 1; \
        (c)->ign_mode = CE_IGN_COP; \
    } while (0)

/* The factory tune: the board's settings, then the car (rusEFI: the board callback, then the
   engine type's function). BOARD_TUNE_BOARD alone is the board without a car: what
   ce_etype_apply (a rusEFI engine type picked in TunerStudio) runs, as rusEFI's
   setBoardDefaultConfiguration sets no car. The year preset keeps the board's calibration,
   pins (not the knock enable: the board tune sets it again). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        BOARD_TUNE_BOARD(c); \
        (void)ce_cfg_preset((c), CE_PRESET_NB1); \
        (c)->knock_on = 1;            /* the board enables software knock; a preset resets it */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOA, 6 }    /* camInputs[0] */
#define PIN_VSS     { GPIOF, 11 }    /* connector main 2D */
#define PIN_FLEX    { GPIOE, 12 }    /* connector main 4B */
#define PIN_SW_AC   { GPIOC, 5 }    /* acSwitch */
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

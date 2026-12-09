/* board.h - Hellen 112-17 (rusEFI firmware/config/boards/hellen/hellen-112-17), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen-112-17/board_configuration.cpp,
 * hellen/hellen-112-17/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_mm100_meta.h (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-112-17"
#define BOARD_NTC_PULLUP 4700   /* CLT/IAT pull-up the rusEFI board forces after every load (ohm); engine presets'
                                   thermistor curves run with it */
/* rusEFI measures the crystal at boot; so does cefi (used only if that fails) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 D3   injector 1
    2 A9   injector 2
    3 D11  injector 3
    4 D10  injector 4
    5 C13  ignition 1
    6 E5   ignition 2
    7 E4   ignition 3
    8 E3   ignition 4
    9 C9   fuel pump
   10 E6   main relay
   11 D2   A01 ___ low side 1.5A output
   12 D15  A02 ___ low side 1.5A output
   13 D13  A28 ___ Tach Output
   14 C6   A29 ___ Fuel Consumption Output
   15 C7   A31 ___ Relay Output
   16 B9   A40 ___ Relay Output
   17 C8   A41 ___ Engine Radiator Fan
   18 E2   A51 ___ relay output
   19 B8   A52 ___ relay output
   20 A8   B35 ___ Low Side Output
   21 D12  B46 ___ low side 1.5A output
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOC, 9 }, { GPIOE, 6 }, { GPIOD, 2 }, { GPIOD, 15 }, \
    { GPIOD, 13 }, { GPIOC, 6 }, { GPIOC, 7 }, { GPIOB, 9 }, \
    { GPIOC, 8 }, { GPIOE, 2 }, { GPIOB, 8 }, { GPIOA, 8 }, \
    { GPIOD, 12 } }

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
        (c)->ign_pin[0] = 5; \
        (c)->ign_pin[1] = 6; \
        (c)->ign_pin[2] = 7; \
        (c)->ign_pin[3] = 8; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 9; (c)->pin_mainrly = 10; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250; \
        HELLEN_TUNE(c, 4700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->fps_comp = 1;            /* injectorCompensationMode = ICM_FixedRailPressure, */ \
        (c)->fps_ref = 3000; (c)->fps_rail = 3000;   /* fuelReferencePressure 300 kPa (rusEFI default) */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOE, 12 }    /* camInputs[0] */
#define PIN_VSS     { GPIOE, 13 }    /* vehicleSpeedSensorInputPin */
#define PIN_KNOCK   { GPIOF, 7 }    /* software knock: ADC3 channel 5 (rusEFI hellen_knock_config.h) */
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
#define PIN_LED_RUN  { GPIOD, 7 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOD, 4 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 7 }

/* power-management enable: rusEFI setHellenMegaEnPin() drives H144_GP8 = MM100_GP8 (E10, PWR_EN)
   high at start-up (enableBoardOnStartUp); cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOE, 10 }

#endif

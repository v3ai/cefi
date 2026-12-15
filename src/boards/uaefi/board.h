/* board.h - uaEFI (rusEFI firmware/config/boards/hellen/uaefi), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/uaefi/board_configuration.cpp and mega-uaefi.cpp,
 * hellen/uaefi/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_mm100_meta.h (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "uaefi"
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
    5 D2   injector 5
    6 A8   injector 6
    7 C13  ignition 1
    8 E5   ignition 2
    9 E4   ignition 3
   10 E3   ignition 4
   11 E2   ignition 5
   12 B8   ignition 6
   13 C6   fuel pump
   14 B9   main relay
   15 E6   fan
   16 D15  B7 ___ VVT1 or Low Side output 
   17 D13  B17 ___ Low Side output 3 or inj
   18 D12  B18 ___ VVT2 or Idle or Low Side
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 2 }, { GPIOA, 8 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOC, 6 }, { GPIOB, 9 }, { GPIOE, 6 }, { GPIOD, 15 }, \
    { GPIOD, 13 }, { GPIOD, 12 } }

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
        (c)->pin_fp = 13; (c)->pin_mainrly = 14; (c)->pin_ac = 0; (c)->pin_fan = 15; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250; \
        HELLEN_TUNE(c, 4700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->fps_comp = 1;            /* injectorCompensationMode = ICM_FixedRailPressure, */ \
        (c)->fps_ref = 3000; (c)->fps_rail = 3000;   /* fuelReferencePressure 300 kPa (rusEFI default) */ \
        (c)->binarySerialRxPin = 54;  /* setHellenUart2: D5 (CE_TSCH_PIN(3, 5)), the secondary TunerStudio UART */ \
        (c)->binarySerialTxPin = 55;  /* D6 */ \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOE, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOE, 12 }    /* camInputs[0] */
#define PIN_CAM2    { GPIOE, 13 }    /* camInputs[1] HALL2 */
#define PIN_VSS     { GPIOE, 14 }    /* vehicleSpeedSensorInputPin */
#define PIN_KNOCK   { GPIOA, 2 }    /* software knock: ADC3 channel 2 (rusEFI knock_config.h) */
#define BOARD_KNOCK_CH 2u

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

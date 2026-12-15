/* board.h - Hellen Honda K (rusEFI firmware/config/boards/hellen/hellen-honda-k), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen-honda-k/board_configuration.cpp,
 * hellen/hellen-honda-k/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../core/ce_etype.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen-honda-k"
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
    6 E5   ignition 2
    7 E4   ignition 3
    8 E3   ignition 4
    9 G6   fuel pump
   10 G14  main relay
   11 A8   fan
   12 D9   A/C relay
   13 G3   check-engine lamp
   14 G12  tach
   15 F12  idle valve
   16 C9   VVT
   17 D2   auxhigh1 AuxHigh1
   18 G2   auxpp1 AuxPP1
   19 F14  B7 ___ Lockout Solenoid
   20 G11  B15 ___ VTEC/VTS Output
   21 G13  B18 ___ Alternator Control
   22 D14  B21 ___ - EVAP
   23 F13  B22 ___ Intake Runner
   24 D12  C11 ___ Aux Low 3
   25 D15  C12 ___ Aux Low 2
   26 C7   C13 ___ Aux Low 1
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOG, 6 }, { GPIOG, 14 }, { GPIOA, 8 }, { GPIOD, 9 }, \
    { GPIOG, 3 }, { GPIOG, 12 }, { GPIOF, 12 }, { GPIOC, 9 }, \
    { GPIOD, 2 }, { GPIOG, 2 }, { GPIOF, 14 }, { GPIOG, 11 }, \
    { GPIOG, 13 }, { GPIOD, 14 }, { GPIOF, 13 }, { GPIOD, 12 }, \
    { GPIOD, 15 }, { GPIOC, 7 } }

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
        (c)->pin_iacv = 15; (c)->pin_vvt = 16; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 9; (c)->pin_mainrly = 10; (c)->pin_ac = 12; (c)->pin_fan = 11; \
        (c)->pin_cel = 13; (c)->pin_tach = 14; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 500; (c)->map_p0 = 114; (c)->map_v1 = 4800; (c)->map_p1 = 1707; \
        HELLEN_TUNE(c, 4700); \
        (c)->adcVcc = 3.0f;    /* rusEFI's default: this board's configuration does not call setHellenAnalogDividers */ \
        /* hellen_honda_k_boardDefaultConfiguration() calls setHondaK() (rusEFI engine type 90): the K24, \
           its 12+1 crank wheel and its two cams, synced on the exhaust cam (PIN_CAM2), are this board's \
           factory engine; the board's own settings follow */ \
        (void)ce_etype_preset((c), 90, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV); \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250;       /* setTPS1Calibration(100, 650) */ \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        CE_SETB((c), enableKline, 1); /* the K-line to the body computer: kLineBaudRate 9600, hondaKcltGaugeAdder 50 */ \
        (c)->kLineBaudRate = 9600; \
        (c)->hondaKcltGaugeAdder = 50; \
        CE_SETB((c), verboseKLine, 0); \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOF, 9 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOF, 8 }    /* camInputs[0] */
#define PIN_CAM2    { GPIOF, 10 }    /* camInputs[1] (exhaust) */
#define PIN_VSS     { GPIOF, 11 }    /* vehicleSpeedSensorInputPin */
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
   (Hellen standard analog inputs; MAP sensor MT_CUSTOM) */
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 7 }

/* power-management enable: rusEFI setHellenMegaEnPin() drives H144_GP8 = MM100_GP8 (E10, PWR_EN)
   high at start-up (enableBoardOnStartUp); cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOE, 10 }

#endif

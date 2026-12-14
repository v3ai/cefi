/* board.h - Hellen 154 Hyundai (F4) (rusEFI firmware/config/boards/hellen/hellen154hyundai), STM32F4 build.
 * Pin map from rusEFI at 4185dc5: hellen/hellen154hyundai/board_configuration.cpp,
 * hellen/hellen154hyundai/connectors/ (the yaml files), and the Hellen module headers boards/hellen_meta.h and
 * hellen_meta.h (H144_* names) (module pins), hellen_logic.h (SD, CAN, pull-ups). Not yet run on the board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen154hyundai"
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
    9 G13  fuel pump
   10 G14  main relay
   11 G3   fan
   12 D12  check-engine lamp
   13 C8   wg_pwm wg_pwm
   14 C9   wg_dir wg_dir
   15 G6   wg_dis wg_dis
   16 B7   X2 X2 AuxLS3
   17 D14  X3 X3 AuxLS2
   18 B3   X8 X8 AuxLS1
   19 D3   P66 Aux ___
   20 A9   P67 Aux ___
   21 G5   P68 Aux ___
   22 F13  K47 ___ BK1 Wastegate Solenoid
   23 D9   K66 VVT1
   24 F12  K68 VVT2
   25 D15  K86 Tacho
   26 G12  K87 K87 AC Relay
   27 G4   K88 Fan Relay HI
   (the pins above are the MCU pins rusEFI names; the connector pin of each is in its
   connectors/ (the yaml files)) */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOG, 13 }, { GPIOG, 14 }, { GPIOG, 3 }, { GPIOD, 12 }, \
    { GPIOC, 8 }, { GPIOC, 9 }, { GPIOG, 6 }, { GPIOB, 7 }, \
    { GPIOD, 14 }, { GPIOB, 3 }, { GPIOD, 3 }, { GPIOA, 9 }, \
    { GPIOG, 5 }, { GPIOF, 13 }, { GPIOD, 9 }, { GPIOF, 12 }, \
    { GPIOD, 15 }, { GPIOG, 12 }, { GPIOG, 4 } }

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
        (c)->pin_fp = 9; (c)->pin_mainrly = 10; (c)->pin_ac = 0; (c)->pin_fan = 11; \
        (c)->pin_cel = 12; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        (c)->vvt_cam_mode1 = 1; (c)->vvt_cam_in1 = 1;   /* vvtMode[0], [1] VVT_SINGLE_TOOTH */ \
        (c)->vvt_cam_mode2 = 1; (c)->vvt_cam_in2 = 1; \
    } while (0)

/* inputs (each on its own EXTI line number). rusEFI picks the trigger pins by board ID at run
   time (hellen154hyundai/board_configuration.cpp): this header targets revisions C and D
   (H144_IN_SENS2 = F4 crank, H144_IN_SENS3 = F5 cam); the first revision, which has no board ID,
   uses H144_IN_CRANK = B1 and H144_IN_CAM = A6 instead: change PIN_CRANK/PIN_CAM to
   { GPIOB, 1 } / { GPIOA, 6 } for it. */
#define PIN_CRANK   { GPIOF, 4 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOF, 5 }    /* camInputs[0] */
#define PIN_CAM2    { GPIOA, 7 }    /* camInputs[1] H144_ORIGINAL_MCU_IN_D_AUX4 (exhaust) */
#define PIN_VSS     { GPIOF, 11 }    /* vehicleSpeedSensorInputPin */
#define PIN_SW_AC   { GPIOF, 9 }    /* acSwitch */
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
   (Hellen standard analog inputs; MAP sensor MT_MPX4250). The standard AUX3 (channel 7, A7) is the
   exhaust cam input on this board: AUX3 reads AUX2's channel. */
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 14 }

#endif

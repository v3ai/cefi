/* board.h - rusEFI uaEFI PRO (hellen/uaefi, meta-info-uaefi_pro.env: STM32F7 on the MM100
 * module, 2 MB flash). The same PCB as the F4 uaEFI (src/boards/uaefi):
 * the pins, the output numbers and the factory tune here are that board's, so a tune moves
 * between the two. Pin map from rusEFI at 4185dc5: hellen/uaefi/board_configuration.cpp and
 * ../uaefi121/mega-uaefi.cpp, board.mk, connectors/ (the yaml files) and the Hellen MM100
 * names in hellen/mm100.h (hellen_mm100_meta.h). Not yet run on the board. Included through
 * board_cfg.h.
 *
 * Differences from the F4 header: the platform (src/plat/stm32f7, selected by `plat`), the
 * fixed board ID (rusEFI skips the Hellen ID detection on uaEFI), and the data the F4 header
 * leaves out: the two TLE9201 ETB bridges, the MAX31855 thermocouple chip's SPI3 pins and the
 * VR-threshold PWM pin, so the pin-conflict check sees them. rusEFI also runs CAN2 (PB12 /
 * PB13) and CAN3 (PD12 / PD13) here; cefi runs CAN1. */
#ifndef BOARD_UAEFI_PRO_H
#define BOARD_UAEFI_PRO_H

#include "../shared/smart.h"
#include "../hellen/mm100.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "uaefi-pro"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() in the uaefi boardConfigOverrides */
#define BOARD_LUA_SIZE 48000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's uaefi/prepend_uaefi_pro.txt */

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
   18 D12  B18 ___ VVT2 or Idle or Low Side */
#define BOARD_OUTS { \
    { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 2 }, { GPIOA, 8 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOC, 6 }, { GPIOB, 9 }, { GPIOE, 6 }, { GPIOD, 15 }, \
    { GPIOD, 13 }, { GPIOD, 12 } }

/* setUaefiBoardDefaultETBPins: setupTLE9201IncludingStepper(PWM3 control, PWM4 direction,
   SPI2_MISO disable) and (PWM5, SPI2_MOSI, USB1ID) */
#define BOARD_ETBS { \
    { MM100_OUT_PWM3, MM100_OUT_PWM4, MM100_SPI2_MISO }, \
    { MM100_OUT_PWM5, MM100_SPI2_MOSI, MM100_USB1ID } }

/* MAX31855 on SPI3 (CS PA15, SCK PC10, MISO PC11; MOSI PC12 is the DIAG_5VP_PIN input); the
   VR threshold PWM (PWM6); UART2 (TunerStudio serial); the accelerometer CS2 */
#define BOARD_EXTRA_PINS MM100_SPI3_CS, MM100_SPI3_SCK, MM100_SPI3_MISO, MM100_SPI3_MOSI, \
    MM100_OUT_PWM6, MM100_UART2_RX, MM100_UART2_TX, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { MM100_SPI3_CS, HELLEN_ACCEL_CS }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]); aux outputs as rusEFI's board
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
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOE, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOE, 12 }    /* camInputs[0] */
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

/* fixed board ID (HW_HELLEN_SKIP_BOARD_TYPE): BOARD_ID_UAEFI_B */
#define BOARD_STATIC_ID 302u

#endif

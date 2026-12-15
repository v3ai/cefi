/* board.h - rusEFI alphaX 8chan, F7 build (hellen/alphax-8chan, meta-info-alphax-8chan_f7.env:
 * STM32F7 on the mega176 module). The same PCB as the F4 build (src/boards/
 * hellen-alphax-8chan): the pins, the output numbers and the factory tune here are that
 * board's, so a tune moves between the two. Pin map from rusEFI at 4185dc5:
 * hellen/alphax-8chan/board_configuration.cpp, board.mk, connectors/ (the yaml files) and the
 * MM176 names in hellen/mm176.h (hellen_mm176_meta.h). Not yet run on the board. Included
 * through board_cfg.h.
 *
 * Differences from the F4 header: the platform (src/plat/stm32f7, selected by `plat`), and the
 * data the F4 header leaves out: the two TLE9201 ETB bridges, the board-switched pull-downs and
 * the VR-threshold PWM pins, so the pin-conflict check sees them. */
#ifndef BOARD_ALPHAX_8CHAN_F7_H
#define BOARD_ALPHAX_8CHAN_F7_H

#include "../shared/smart.h"
#include "../hellen/mm176.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "alphax-8chan-f7"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() (hellenMegaModule) in alphax_8chan_boardConfigOverrides */
#define BOARD_LUA_SIZE 49000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's alphax-8chan/prepend_alphax-8chan_f7.txt */

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 G7   injector 1
    2 G8   injector 2
    3 D11  injector 3
    4 D10  injector 4
    5 D9   injector 5 (8chan-D 5D)
    6 F12  injector 6 (8chan-D 6D)
    7 F13  injector 7 (8chan-D 7D)
    8 F14  injector 8 (8chan-D 13D)
    9 H5   injector 9 (8chan-D 19D)
   10 H4   injector 10 (8chan-D 26D)
   11 H3   injector 11 (8chan-D 25D)
   12 H2   injector 12 (8chan-D 24D)
   13 C13  ignition 1
   14 E5   ignition 2
   15 E4   ignition 3
   16 E3   ignition 4
   17 E2   ignition 5 (8chan-C 14C)
   18 B8   ignition 6 (8chan-C 28C)
   19 B9   ignition 7 (8chan-C 21C)
   20 E6   ignition 8 (8chan-C 15C)
   21 C10  ignition 9 (8chan-C 29C)
   22 C11  ignition 10 (8chan-C 23C)
   23 C12  ignition 11 (8chan-C 30C)
   24 A15  ignition 12 (8chan-C 31C)
   25 D4   main relay
   26 D12  5C 5C - High Side 1
   27 A9   6C 6C - High Side 2
   28 D3   7C 7C - High Side 3
   29 G14  8C 8C - Low Side 3
   30 G5   9C 9C - Low Side 4
   31 D2   17C 17C - Low Side 5
   32 G11  25C 25C - Low Side 6 */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOH, 5 }, { GPIOH, 4 }, { GPIOH, 3 }, { GPIOH, 2 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOC, 10 }, { GPIOC, 11 }, { GPIOC, 12 }, { GPIOA, 15 }, \
    { GPIOD, 4 }, { GPIOD, 12 }, { GPIOA, 9 }, { GPIOD, 3 }, \
    { GPIOG, 14 }, { GPIOG, 5 }, { GPIOD, 2 }, { GPIOG, 11 } }

/* set8chanDefaultETBPins: setupTLE9201IncludingStepper(PWM9, GP6, GP7) and
   (PWM18, GP10, GP11) */
#define BOARD_ETBS { \
    { MM176_OUT_PWM9, MM176_GP6, MM176_GP7 }, { MM176_OUT_PWM18, MM176_GP10, MM176_GP11 } }

/* board-switched pull-downs (alphax_8chan_boardInitHardware): crank GP16, Hall 1 OUT_IO10,
   Hall 2..5 GP21..GP24, flex GP25; temp pull-up OUT_IO12; VR threshold PWM11 / PWM12;
   accelerometer CS2 */
/* ADC_MUX_PIN (hellen-common-mega144/176.mk): driven low from reset = the base ADC channels,
   which are the only ones cefi reads (the +16 pseudo-channels are not) */
#define BOARD_SAFE_LOW { HELLEN_ADC_MUX_PIN, MM176_GP16, MM176_OUT_IO10, MM176_GP21, MM176_GP22, \
    MM176_GP23, MM176_GP24, MM176_GP25 }
/* The board switches follow the tune's boardUse... bits (page 2, BOARD_CONTROLS): the pins below
   have rusEFI's defaults from reset until the tune is read.
   rusEFI's 8chan default: boardUseTempPullUp = true (OUT_IO12 high: the CLT/IAT pull-ups are in
   circuit, which HELLEN_TUNE 4700 assumes); crank, Hall 1..5 and flex pull-downs off. */
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOH, 7, CE_B(c, boardUseCrankPullUp));     /* GP16 */ \
        W(GPIOG, 12, CE_B(c, boardUseH1PullDown));     /* OUT_IO10 */ \
        W(GPIOI, 11, CE_B(c, boardUseH2PullDown));     /* GP21 */ \
        W(GPIOI, 10, CE_B(c, boardUseH3PullDown));     /* GP22 */ \
        W(GPIOI, 9, CE_B(c, boardUseH4PullDown));      /* GP23 */ \
        W(GPIOI, 8, CE_B(c, boardUseH5PullDown));      /* GP24 */ \
        W(GPIOI, 4, CE_B(c, boardUseFlexPullDown));    /* GP25 */ \
        W(GPIOA, 8, CE_B(c, boardUseTempPullUp));      /* OUT_IO12 */ \
    } while (0)
#define BOARD_INIT_HIGH { MM176_OUT_IO12 }
#define BOARD_EXTRA_PINS HELLEN_ADC_MUX_PIN, MM176_GP16, MM176_OUT_IO10, MM176_GP21, MM176_GP22, MM176_GP23, \
    MM176_GP24, MM176_GP25, MM176_OUT_IO12, MM176_OUT_PWM11, MM176_OUT_PWM12, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { HELLEN_ACCEL_CS }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   4700 ohm NTC pull-ups (board configuration). 4 cylinders 1-3-4-2, coil on plug. */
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
        (c)->inj_pin[8] = 9; \
        (c)->inj_pin[9] = 10; \
        (c)->inj_pin[10] = 11; \
        (c)->inj_pin[11] = 12; \
        (c)->ign_pin[0] = 13; \
        (c)->ign_pin[1] = 14; \
        (c)->ign_pin[2] = 15; \
        (c)->ign_pin[3] = 16; \
        (c)->ign_pin[4] = 17; \
        (c)->ign_pin[5] = 18; \
        (c)->ign_pin[6] = 19; \
        (c)->ign_pin[7] = 20; \
        (c)->ign_pin[8] = 21; \
        (c)->ign_pin[9] = 22; \
        (c)->ign_pin[10] = 23; \
        (c)->ign_pin[11] = 24; \
        (c)->ign_mode = CE_IGN_COP; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 0; (c)->pin_mainrly = 25; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        CE_SETB(c, boardUseTempPullUp, 1); \
    } while (0)

/* inputs (each on its own EXTI line number) */
#define PIN_CRANK   { GPIOA, 10 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     { GPIOE, 12 }    /* camInputs[0] */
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
#define PIN_LED_RUN  { GPIOG, 1 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOG, 0 }

/* ADC1 channels in the core's CE_AN_* order: VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3
   (Hellen standard analog inputs; MAP sensor MT_MPX4250) */
#define BOARD_ADC_CH { 5, 5, 4, 10, 12, 13, 0, 8, 14, 7 }

/* power-management enable: rusEFI setHellenEnPin(MM176_EN_PIN) drives MM176_GP8 = H144_GP8
   (E10, PWR_EN) high at start-up; cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOE, 10 }

/* STATIC_BOARD_ID_ALPHAX_8CHAN = 0xF000 + 11 (rusEFI reads the Hellen resistors first and
   falls back to this: this board does not set HW_HELLEN_SKIP_BOARD_TYPE) */
#define BOARD_STATIC_ID 0xF00Bu
#define BOARD_HELLEN_ID_PINS HELLEN_ID_PINS_144

#endif

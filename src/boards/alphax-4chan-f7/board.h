/* board.h - rusEFI alphaX 4chan, F7 build (hellen/alphax-4chan, meta-info-alphax-4chan_f7.env:
 * STM32F7 on the mega144 module). The same PCB as the F4 build (src/boards/
 * hellen-alphax-4chan): the pins, the output numbers and the factory tune here are that
 * board's, so a tune moves between the two. Pin map from rusEFI at 4185dc5:
 * hellen/alphax-4chan/board_configuration.cpp (the current revision: is_F_OrOlder() is false),
 * board.mk, connectors/ (the yaml files) and the Hellen module names in hellen/h144.h
 * (hellen_meta.h). Not yet run on the board. Included through board_cfg.h.
 *
 * Differences from the F4 header: the platform (src/plat/stm32f7, selected by `plat`), a fixed
 * board ID (rusEFI skips the Hellen ID detection on the F7: boot must be under 350 ms), and the
 * data the F4 header leaves out: the TLE9201 ETB bridge, the board-switched pull-ups and the
 * VR-threshold PWM pins, so the pin-conflict check sees them. */
#ifndef BOARD_ALPHAX_4CHAN_F7_H
#define BOARD_ALPHAX_4CHAN_F7_H

#include "../shared/smart.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "alphax-4chan-f7"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() in alphax_4chan_ConfigOverrides */

/* outputs as the tune numbers them (all active high), in the order: injectors, coils,
   the pins rusEFI gives a job by default, then the other outputs of the connector:
    1 G7   injector 1
    2 G8   injector 2
    3 D11  injector 3
    4 D10  injector 4
    5 D9   injector 5 (alphax-4chan-aux X2)
    6 F12  injector 6 (alphax-4chan-aux X4)
    7 C13  ignition 1
    8 E5   ignition 2
    9 E4   ignition 3
   10 E3   ignition 4
   11 E2   ignition 5 (alphax-4chan-aux X6)
   12 B8   ignition 6 (alphax-4chan-aux X8)
   13 A8   fuel pump
   14 G12  main relay
   15 G2   fan
   16 G10  tach
   17 B9   VVT
   18 C7   boost
   19 D15  X9 Aux9 - High1 legacy F2
   20 D12  X10 Aux10 - High2 legacy F4
   21 G6   A4old A4 - Tachometer legacy up to
   22 D13  C8 C8 - Idle
   23 G11  E2 E2 - Out NOS
   24 C9   F1 F1 - Idle2
   25 E6   F4g F4 - VVT#2 rev G */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOA, 8 }, { GPIOG, 12 }, { GPIOG, 2 }, { GPIOG, 10 }, \
    { GPIOB, 9 }, { GPIOC, 7 }, { GPIOD, 15 }, { GPIOD, 12 }, \
    { GPIOG, 6 }, { GPIOD, 13 }, { GPIOG, 11 }, { GPIOC, 9 }, \
    { GPIOE, 6 } }

/* setupTLE9201(PWM2 control, GP_IO1 direction, GP_IO2 disable); the F4 header leaves the ETB
   pins out. The pins are C6, D4, D7 (PC6 is not an output slot here). */
#define BOARD_ETBS { { H144_OUT_PWM2, H144_GP_IO1, H144_GP_IO2 } }

/* the board-switched pull-ups / pull-downs (alphax_4chan_boardInitHardware): tach OUT_IO1,
   temp OUT_IO4, crank +/- OUT_IO2 / OUT_IO5, 2-step OUT_IO7, cam VR OUT_IO9, cam GP_IO4,
   D3 OUT_IO8, D4 LS_7, D5 LS_8; VR threshold PWMs PWM6 / PWM4; accelerometer CS2. Not listed:
   the D2 pull-down on OUT_IO13 (G6), which is also output 21 ("A4old", the tach of revisions up
   to F that rusEFI no longer detects): the factory tune leaves output 21 unassigned. */
/* ADC_MUX_PIN (hellen-common-mega144/176.mk): driven low from reset = the base ADC channels,
   which are the only ones cefi reads (the +16 pseudo-channels are not) */
#define BOARD_SAFE_LOW { HELLEN_ADC_MUX_PIN, H144_OUT_IO1, H144_OUT_IO2, H144_OUT_IO5, \
    H144_OUT_IO7, H144_OUT_IO9, H144_GP_IO4, H144_OUT_IO8, H144_LS_7, H144_LS_8 }
/* The board switches follow the tune's boardUse... bits (page 2, BOARD_CONTROLS): the pins below
   have rusEFI's defaults from reset until the tune is read.
   rusEFI's 4chan default: boardUseTempPullUp = true (OUT_IO4 high: the CLT/IAT pull-ups are in
   circuit, which HELLEN_TUNE 4700 assumes); tach, crank, 2-step, cam, cam VR and D2..D5 off. The D2
   pull-down (OUT_IO13) shares its pin with output 21: the platform leaves a pin with an
   output's job to the output. */
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOD, 3, CE_B(c, boardUseTachPullUp));      /* OUT_IO1 */ \
        W(GPIOG, 5, CE_B(c, boardUseTempPullUp));      /* OUT_IO4 */ \
        W(GPIOA, 9, CE_B(c, boardUseCrankPullUp));     /* OUT_IO2: crank + */ \
        W(GPIOD, 2, CE_B(c, boardUseCrankPullUp));     /* OUT_IO5: crank - */ \
        W(GPIOG, 3, CE_B(c, boardUse2stepPullDown));   /* OUT_IO7 */ \
        W(GPIOG, 9, CE_B(c, boardUseCamPullDown));     /* GP_IO4 */ \
        W(GPIOG, 13, CE_B(c, boardUseCamVrPullUp));    /* OUT_IO9 */ \
        W(GPIOG, 6, CE_B(c, boardUseD2PullDown));      /* OUT_IO13 */ \
        W(GPIOG, 4, CE_B(c, boardUseD3PullDown));      /* OUT_IO8 */ \
        W(GPIOF, 13, CE_B(c, boardUseD4PullDown));     /* LS_7 */ \
        W(GPIOF, 14, CE_B(c, boardUseD5PullDown));     /* LS_8 */ \
    } while (0)
#define BOARD_INIT_HIGH { H144_OUT_IO4 }
#define BOARD_EXTRA_PINS HELLEN_ADC_MUX_PIN, H144_OUT_IO1, H144_OUT_IO4, H144_OUT_IO2, H144_OUT_IO5, \
    H144_OUT_IO7, H144_OUT_IO9, H144_GP_IO4, H144_OUT_IO8, H144_LS_7, \
    H144_LS_8, H144_OUT_PWM6, H144_OUT_PWM4, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { HELLEN_ACCEL_CS }

/* Factory tune on this board: injector n / coil n as rusEFI assigns them by default
   (cylinder n = n-th pin of injectionPins[] / ignitionPins[]); aux outputs as rusEFI's board
   configuration names them (0 = rusEFI leaves the job unassigned). Analog scaling:
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V reference,
   4700 ohm NTC pull-ups (board configuration). 4 cylinders 1-3-4-2, coil on plug
   (IM_INDIVIDUAL_COILS); the on-board MAP is an MPXH6400 (rusEFI map.sensor.type). */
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
        (c)->ign_mode = CE_IGN_COP; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 17; (c)->pin_boost = 18; (c)->pin_alt = 0; \
        (c)->pin_fp = 13; (c)->pin_mainrly = 14; (c)->pin_ac = 0; (c)->pin_fan = 15; \
        (c)->pin_cel = 0; (c)->pin_tach = 16; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 200; (c)->map_p0 = 200; (c)->map_v1 = 4800; (c)->map_p1 = 4000; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        CE_SETB(c, boardUseTempPullUp, 1); \
    } while (0)

/* inputs (each on its own EXTI line number); rusEFI sets no cam input */
#define PIN_CRANK   { GPIOB, 1 }    /* rusEFI triggerInputPins[0] */
#define PIN_CAM     PIN_NONE
#define PIN_FLEX    { GPIOA, 7 }    /* connector main E7 */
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
   (Hellen standard analog inputs; MAP sensor MT_MPXH6400) */
/* Deviation from the F4 header: its AUX3 is channel 7 (PA7), the pin PIN_FLEX reads as a digital
   input (connector E7) - one pin cannot be both; AUX3 is PC5 (channel 15, H144_IN_AUX4_ANALOG)
   here, found by the pin-conflict test. */
#define BOARD_ADC_CH { 5, 5, 4, 2, 12, 13, 1, 8, 14, 15 }

/* power-management enable: rusEFI setHellenMegaEnPin() (rev G and newer) drives H144_GP8
   (E10, PWR_EN) high at start-up; cefi drives it high in hw_init */
#define PIN_PWR_EN  { GPIOE, 10 }

/* fixed board ID (HW_HELLEN_SKIP_BOARD_TYPE on the F7): STATIC_BOARD_ID_ALPHAX_4CHAN_F7
   = 0xF000 + 10 */
#define BOARD_STATIC_ID 0xF00Au

#endif

/* board.h - rusEFI alphaX Gold (hellen/alphax-gold: STM32F7 on the mega144 module).
 * Pin map from rusEFI firmware/config/boards/hellen/alphax-gold/board_configuration.cpp,
 * board.mk, connectors/ and the Hellen mega-module names in hellen/h144.h, at 4185dc5.
 * Not yet run on a board. Included through board_cfg.h.
 *
 * Eight injector and eight ignition channels: the injectors are on four TLE9104 chips
 * (SPI2 for diagnostics; the chip selects are the SPI3 pins C10/C11/C12/A15, EN is PA10,
 * RESN is PB12), driven through their direct inputs, two TLE9201 ETB bridges.
 *
 * Outputs as the tune numbers them (active high; the TLE9104 inputs are active low, which the
 * platform turns round, smart.h CHIP_LOW_ON):
 *    1.. 4  TLE9104 #0 OUT_0..3: injector 1..4 (direct pins LS_1..LS_4)
 *    5.. 8  TLE9104 #1 OUT_0..3: LS_5..LS_8 pins; rusEFI wires injector 8,7,6,5 to
 *           OUT_0..3, so injector 5 is output 8 and injector 8 is output 5
 *    9..12  TLE9104 #2 OUT_0..3: AUX LS2, AUX LS1, (IO3), tach  (OUT_IO1..4)
 *   13..16  TLE9104 #3 OUT_0..3: AUX LS5, AUX LS3, AUX LS4, main relay  (OUT_IO5..8)
 *   17..24  ignition 1..8 (IGN_1..IGN_8) */
#ifndef BOARD_ALPHAX_GOLD_H
#define BOARD_ALPHAX_GOLD_H

#include "../shared/smart.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "alphax-gold"
#define BOARD_NTC_PULLUP 2700   /* forced after every load: setDefaultHellenAtPullUps(2700) in alphax_gold_boardConfigOverrides */

#define BOARD_OUTS { \
    H144_LS_1, H144_LS_2, H144_LS_3, H144_LS_4, \
    H144_LS_5, H144_LS_6, H144_LS_7, H144_LS_8, \
    H144_OUT_IO1, H144_OUT_IO2, H144_OUT_IO3, H144_OUT_IO4, \
    H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO7, H144_OUT_IO8, \
    H144_IGN_1, H144_IGN_2, H144_IGN_3, H144_IGN_4, \
    H144_IGN_5, H144_IGN_6, H144_IGN_7, H144_IGN_8 }

#define BOARD_SMART_OUTS { \
    { 1, CHIP_TLE9104, 0, 0, 1 }, { 2, CHIP_TLE9104, 0, 1, 1 }, \
    { 3, CHIP_TLE9104, 0, 2, 1 }, { 4, CHIP_TLE9104, 0, 3, 1 }, \
    { 5, CHIP_TLE9104, 1, 0, 1 }, { 6, CHIP_TLE9104, 1, 1, 1 }, \
    { 7, CHIP_TLE9104, 1, 2, 1 }, { 8, CHIP_TLE9104, 1, 3, 1 }, \
    { 9, CHIP_TLE9104, 2, 0, 1 }, { 10, CHIP_TLE9104, 2, 1, 1 }, \
    { 11, CHIP_TLE9104, 2, 2, 1 }, { 12, CHIP_TLE9104, 2, 3, 1 }, \
    { 13, CHIP_TLE9104, 3, 0, 1 }, { 14, CHIP_TLE9104, 3, 1, 1 }, \
    { 15, CHIP_TLE9104, 3, 2, 1 }, { 16, CHIP_TLE9104, 3, 3, 1 } }

/* SPI2 (H_SPI2_*), the four chip selects on the SPI3 pins; one EN (PA10) and one RESN
   (PB12) for all four (the driver must not toggle them per chip, rusEFI board comment) */
#define BOARD_CHIPS { \
    { CHIP_TLE9104, 0, 2, H_SPI3_SCK, H144_USB1ID, H_SPI2_CS, PIN_NONE, \
      IO4(H144_LS_1, H144_LS_2, H144_LS_3, H144_LS_4) }, \
    { CHIP_TLE9104, 1, 2, H_SPI3_MISO, H144_USB1ID, H_SPI2_CS, PIN_NONE, \
      IO4(H144_LS_5, H144_LS_6, H144_LS_7, H144_LS_8) }, \
    { CHIP_TLE9104, 2, 2, H_SPI3_MOSI, H144_USB1ID, H_SPI2_CS, PIN_NONE, \
      IO4(H144_OUT_IO1, H144_OUT_IO2, H144_OUT_IO3, H144_OUT_IO4) }, \
    { CHIP_TLE9104, 3, 2, H_SPI3_CS, H144_USB1ID, H_SPI2_CS, PIN_NONE, \
      IO4(H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO7, H144_OUT_IO8) } }
#define BOARD_CHIPS_SPI 2
#define PIN_CHIPS_SCK  H_SPI2_SCK
#define PIN_CHIPS_MISO H_SPI2_MISO
#define PIN_CHIPS_MOSI H_SPI2_MOSI

/* the chips the firmware has (ce_chips.h): build.sh passes these lines to every translation unit, so plain digits */
#define CE_CHIPS_N_TLE9104 4
#define CE_CHIPS_HAVE_TLE8888 0
#define CE_CHIPS_HAVE_MC33810 0
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 0

/* setupTLE9201IncludingStepper: (PWM1 control, PWM6 direction, PWM5 disable) and
   (PWM2, PWM4, PWM3) */
#define BOARD_ETBS { \
    { H144_OUT_PWM1, H144_OUT_PWM6, H144_OUT_PWM5 }, \
    { H144_OUT_PWM2, H144_OUT_PWM4, H144_OUT_PWM3 } }

/* the SPI2 bus; the board-switched pull-ups (temp GP_IO3, knock 1/2 GP_IO4/GP_IO5, tach
   select OUT_IO9, Hall 1..4 OUT_IO10..13, Hall 5/6 GP_IO2/GP_IO1); the VR threshold PWMs
   (vrThreshold pins PWM7, PWM8); the accelerometer CS2 */
/* ADC_MUX_PIN (hellen-common-mega144/176.mk): driven low from reset = the base ADC channels,
   which are the only ones cefi reads (the +16 pseudo-channels are not) */
#define BOARD_SAFE_LOW { HELLEN_ADC_MUX_PIN, H144_GP_IO4, H144_GP_IO5, H144_OUT_IO9, H144_OUT_IO10, \
    H144_OUT_IO12, H144_OUT_IO13, H144_GP_IO2, H144_GP_IO1 }
/* The board switches follow the tune's boardEn... / boardSel... bits (page 2, BOARD_CONTROLS): the
   pins below have rusEFI's defaults from reset until the tune is read. rusEFI's Gold default:
   boardEnTempPullUp = true (GP_IO3 high: the CLT/IAT pull-ups are in circuit) and
   boardEnHall2PullUp = true (OUT_IO11 high); knock 1/2, tach select and the other Halls off.
   EN and RESN of the four TLE9104 are high from reset too. */
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOG, 10, CE_B(c, boardEnTempPullUp));      /* GP_IO3 */ \
        W(GPIOG, 9, CE_B(c, boardEnKnock1PullUp));     /* GP_IO4 */ \
        W(GPIOG, 15, CE_B(c, boardEnKnock2PullUp));    /* GP_IO5 */ \
        W(GPIOG, 13, CE_B(c, boardSelTachPullUp));     /* OUT_IO9 */ \
        W(GPIOG, 12, CE_B(c, boardEnHall1PullUp));     /* OUT_IO10 */ \
        W(GPIOG, 2, CE_B(c, boardEnHall2PullUp));      /* OUT_IO11 */ \
        W(GPIOA, 8, CE_B(c, boardEnHall3PullUp));      /* OUT_IO12 */ \
        W(GPIOG, 6, CE_B(c, boardEnHall4PullUp));      /* OUT_IO13 */ \
        W(GPIOD, 7, CE_B(c, boardEnHall5PullUp));      /* GP_IO2 */ \
        W(GPIOD, 4, CE_B(c, boardEnHall6PullUp));      /* GP_IO1 */ \
    } while (0)
#define BOARD_INIT_HIGH { H144_GP_IO3, H144_OUT_IO11, H144_USB1ID, H_SPI2_CS }
#define BOARD_EXTRA_PINS HELLEN_ADC_MUX_PIN, H_SPI2_MOSI, H_SPI2_MISO, H_SPI2_SCK, H144_GP_IO3, H144_GP_IO4, \
    H144_GP_IO5, H144_OUT_IO9, H144_OUT_IO10, H144_OUT_IO11, H144_OUT_IO12, H144_OUT_IO13, \
    H144_GP_IO2, H144_GP_IO1, H144_OUT_PWM7, H144_OUT_PWM8, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { H_SPI3_SCK, H_SPI3_MISO, H_SPI3_MOSI, H_SPI3_CS, HELLEN_ACCEL_CS }
#define PIN_PWR_EN   HELLEN_PWR_EN

/* Factory tune (rusEFI: 8 cylinders, 1-8-7-2-6-5-4-3, coil on plug, main relay on TLE9104
   #3 OUT_3): injector n on output n except 5..8 reversed as rusEFI wires them, coil n on
   ignition n (outputs 17..24), tach on TLE9104 #2 OUT_3 (the chip output the connector
   labels OUT_TACH). Injection mode sequential is cefi's choice. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->inj_pin[4 + k_] = (p_u8)(8 - k_); \
        } \
        for (k_ = 0; k_ < 8; k_++) \
            (c)->ign_pin[k_] = (p_u8)(17 + k_); \
        (c)->cylinders = 8; \
        (c)->firing_order[0] = 1; (c)->firing_order[1] = 8; (c)->firing_order[2] = 7; \
        (c)->firing_order[3] = 2; (c)->firing_order[4] = 6; (c)->firing_order[5] = 5; \
        (c)->firing_order[6] = 4; (c)->firing_order[7] = 3; \
        (c)->ign_mode = CE_IGN_COP; (c)->inj_mode = CE_INJ_SEQ; \
        (c)->pin_mainrly = 16; (c)->pin_tach = 12; \
        (c)->pin_fp = 0; (c)->pin_fan = 0; (c)->pin_iacv = 0; (c)->pin_vvt = 0; \
        (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_ac = 0; (c)->pin_cel = 0; \
        (c)->pin_ls7 = 0; \
        (c)->map_v0 = 200; (c)->map_p0 = 200; (c)->map_v1 = 4800; (c)->map_p1 = 4000; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 2700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        CE_SETB(c, boardEnTempPullUp, 1); \
        CE_SETB(c, boardEnHall2PullUp, 1); \
    } while (0)

/* inputs: triggerInputPins[0] = H144_IN_VSS ("VR input 3, MAX9924"), camInputs[0] =
   H144_IN_MAP1_DIGITAL (PC0; the on-board MAP is not used, the external MAP is O2S2) */
#define PIN_CRANK   H144_IN_VSS         /* PF11, EXTI11 */
#define PIN_CAM     H144_IN_MAP1_DIGITAL /* PC0, EXTI0 */
#define PIN_KNOCK   HELLEN_KNOCK_PIN
#define BOARD_KNOCK_CH HELLEN_KNOCK_CH

#define BOARD_CAN   1
#define PIN_CAN_RX  H144_CAN_RX
#define PIN_CAN_TX  H144_CAN_TX
#define BOARD_SD_SPI HELLEN_SD_SPI
#define PIN_SD_SCK  H_SPI1_SCK
#define PIN_SD_MISO H_SPI1_MISO
#define PIN_SD_MOSI H_SPI1_MOSI
#define PIN_SD_CS   H_SPI1_CS1

#define PIN_LED_RUN  H144_LED2_GREEN
#define PIN_LED_COMM H144_LED3_BLUE
#define PIN_LED_WARN H144_LED4_YELLOW
#define PIN_LED_ERR  H144_LED1_RED

/* ADC1: VBAT = VIGN H144_IN_VBATT (PA5); TPS PA4; MAP = H144_IN_O2S2 (PA1, the external MAP
   sensor rusEFI selects, MPXH6400); CLT PC2; IAT PC3; AFR H144_IN_O2S (PA0; rusEFI has none);
   AUX1 PPS1 PA3; AUX2 H144_IN_MAP3 (PA2); AUX3 H144_IN_AUX1_ANALOG (PB0). TPS2 / PPS2 are
   rusEFI's multiplexed channels 19/20, which cefi does not read. Temperature pull-ups are
   2.7k on this board (setDefaultHellenAtPullUps(2700)): HELLEN_AT_PULLUP_OHM is 4.7k elsewhere. */
#define BOARD_ADC_CH { H144_IN_VBATT, H144_IN_VBATT, H144_IN_TPS, H144_IN_O2S2, \
    H144_IN_CLT, H144_IN_IAT, H144_IN_O2S, H144_IN_PPS, H144_IN_MAP3, H144_IN_AUX1_ANALOG }

/* board ID is fixed (HW_HELLEN_SKIP_BOARD_TYPE): STATIC_BOARD_ID_ALPHAX_GOLD 0xF000 + 54 */
#define BOARD_STATIC_ID 0xF036u

#endif

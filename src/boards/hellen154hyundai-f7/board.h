/* board.h - rusEFI Hellen 154 Hyundai, F7 build (hellen/hellen154hyundai_f7: STM32F7 on the
 * mega144 module, revision D and later). Pin map from rusEFI
 * firmware/config/boards/hellen/hellen154hyundai_f7/board_configuration.cpp, board.mk,
 * connectors/ and hellen/h144.h, at 4185dc5. Not yet run on a board. Included through
 * board_cfg.h.
 *
 * One MC33810 (SPI3, chip select PD13, enable PG9) drives four injectors and four coil
 * pre-drivers from direct MCU pins; two TLE9201 ETB bridges (throttle and wastegate) share
 * SPI3.
 *
 * Outputs as the tune numbers them (all active high), rusEFI's output list order:
 *    1.. 4  MC33810 OUT_0..3: injectors 1..4 (direct pins LS_1..LS_4)
 *    5, 6   LS_5, LS_6 (VVT 1, VVT 2), 7 LS_7 (K47 wastegate solenoid)
 *    8      OUT_IO7 fan relay low, 9 OUT_IO3 main relay, 10 OUT_IO9 fuel pump
 *   11      OUT_IO10 A/C relay, 12 OUT_IO8 fan relay high
 *   13..16  MC33810 GD_0..3: coils 1..4 (direct pins OUT_IO4, OUT_IO5, OUT_IO6, OUT_IO11)
 *   17      OUT_PWM8 (MIL) */
#ifndef BOARD_HELLEN154HYUNDAI_F7_H
#define BOARD_HELLEN154HYUNDAI_F7_H

#include "../shared/smart.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "hellen154hyundai-f7"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() (hellenMegaModule) in hellen154hyundai_f7_boardConfigOverrides */
#define BOARD_LUA_SIZE 15000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's hellen154hyundai_f7/prepend.txt */

#define BOARD_OUTS { \
    H144_LS_1, H144_LS_2, H144_LS_3, H144_LS_4, H144_LS_5, H144_LS_6, H144_LS_7, \
    H144_OUT_IO7, H144_OUT_IO3, H144_OUT_IO9, H144_OUT_IO10, H144_OUT_IO8, \
    H144_OUT_IO4, H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO11, H144_OUT_PWM8 }

#define BOARD_SMART_OUTS { \
    { 1, CHIP_MC33810, 0, 0, 1 }, { 2, CHIP_MC33810, 0, 1, 1 }, \
    { 3, CHIP_MC33810, 0, 2, 1 }, { 4, CHIP_MC33810, 0, 3, 1 }, \
    { 13, CHIP_MC33810, 0, 4, 1 }, { 14, CHIP_MC33810, 0, 5, 1 }, \
    { 15, CHIP_MC33810, 0, 6, 1 }, { 16, CHIP_MC33810, 0, 7, 1 } }

/* mc33810 config of the rusEFI board: SPI3 (PC10 SCK, PC11 MISO, PC12 MOSI), CS PD13
   (= H144_OUT_PWM1), EN PG9 (H144_GP_IO4, active low: high until the driver has set the chip up),
   sck PC10. The bus runs at 1/128 of 54 MHz with CPHA 0, as the rusEFI board sets it. */
#define BOARD_CHIPS { \
    { CHIP_MC33810, 0, 3, H144_OUT_PWM1, H144_GP_IO4, PIN_NONE, H_SPI3_SCK, \
      IO8(H144_LS_1, H144_LS_2, H144_LS_3, H144_LS_4, \
          H144_OUT_IO4, H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO11) } }
#define BOARD_CHIPS_SPI 3
#define PIN_CHIPS_SCK  H_SPI3_SCK
#define PIN_CHIPS_MISO H_SPI3_MISO
#define PIN_CHIPS_MOSI H_SPI3_MOSI
#define BOARD_CHIPS_BR 6u
#define BOARD_CHIPS_CPHA 0u

/* the chips the firmware has (ce_chips.h): build.sh passes these lines to every translation unit, so plain digits */
#define CE_CHIPS_N_TLE9104 0
#define CE_CHIPS_HAVE_TLE8888 0
#define CE_CHIPS_HAVE_MC33810 1
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 0

/* TLE9201 bridges: setupTLE9201(PWM2 control, PWM3 direction, OUT_IO12 disable) and
   (PWM4, PWM5, OUT_IO13); stepperDcInvertedPins is set. Their SPI3 chip selects: PA15 for the
   throttle, GP_IO6 (PD8, "spi3-cs-wg") for the wastegate */
#define BOARD_ETBS { \
    { H144_OUT_PWM2, H144_OUT_PWM3, H144_OUT_IO12 }, { H144_OUT_PWM4, H144_OUT_PWM5, H144_OUT_IO13 } }

/* SPI3 MISO / MOSI / ETB chip select, the wastegate chip select, brake pedal input
   (H144_IN_RES3), accelerometer CS2 */
/* ADC_MUX_PIN (hellen-common-mega144/176.mk): driven low from reset = the base ADC channels,
   which are the only ones cefi reads (the +16 pseudo-channels are not) */
#define BOARD_SAFE_LOW { HELLEN_ADC_MUX_PIN }
#define BOARD_EXTRA_PINS HELLEN_ADC_MUX_PIN, H_SPI3_MISO, H_SPI3_MOSI, H_SPI3_CS, H144_GP_IO6, H144_IN_RES3, \
    HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { H144_OUT_PWM1, H_SPI3_CS, H144_GP_IO6, HELLEN_ACCEL_CS }
/* "Force 3.3V PWR_EN as MC33810 is powered from this power line" */
#define PIN_PWR_EN   HELLEN_PWR_EN

/* Factory tune (HELLEN_154_HYUNDAI_COUPE_BK2's board part): injector n on MC33810 OUT n-1,
   coil n on GD n-1, fuel pump OUT_IO9, fan OUT_IO7, main relay OUT_IO3, A/C relay OUT_IO10
   (K87), MIL OUT_PWM8; 4 cylinders 1-3-4-2, coil on plug. rusEFI sets injectors, coils,
   fuel pump, fan, main relay and MIL only. Deviations (cefi choices from the output-list
   labels, rusEFI sets none of them): A/C relay K87 on OUT_IO10, VVT 1 on LS_5 and VVT 2 on
   LS_6 (spare slot). The boost slot is left 0: BK2 uses the ETB as the wastegate
   (etbFunctions[1] = DC_Wastegate); the LS_7 "K47 BK1 wastegate solenoid" is not the BK2
   default. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(13 + k_); \
        } \
        (c)->ign_mode = CE_IGN_COP; \
        (c)->pin_vvt = 5; (c)->pin_ls7 = 6; (c)->pin_boost = 0; (c)->pin_fan = 8; \
        (c)->pin_mainrly = 9; (c)->pin_fp = 10; (c)->pin_ac = 11; (c)->pin_cel = 17; \
        (c)->pin_iacv = 0; (c)->pin_alt = 0; (c)->pin_tach = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
    } while (0)

/* inputs: triggerInputPins[0] = H144_IN_D_1, camInputs = H144_IN_D_2 (intake) and
   H144_IN_D_3 (exhaust), vehicleSpeedSensorInputPin = H144_IN_D_4; the A/C switch is
   H144_IN_RES1, the clutch-up switch H144_IN_RES2 */
#define PIN_CRANK   H144_IN_D_1         /* PE12, EXTI12 */
#define PIN_CAM     H144_IN_D_2         /* PE13, EXTI13 */
#define PIN_VSS     H144_IN_D_4         /* PE15, EXTI15 */
#define PIN_SW_AC   H144_IN_RES1        /* PF9 */
#define PIN_SW_CLU  H144_IN_RES2        /* PF10 */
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

/* ADC1: VBAT = VIGN PA5; TPS PA4; MAP H144_IN_MAP1 (PC0); CLT PC2; IAT PC3; AFR PA0 (rusEFI:
   none); AUX1 PPS1 PA3; AUX2 H144_IN_AUX1_ANALOG (PB0); AUX3 H144_IN_AUX2_ANALOG (PC4).
   TPS2 / PPS2 / the oil temperature (H144_IN_AT2 = 28) are multiplexed channels. */
#define BOARD_ADC_CH { H144_IN_VBATT, H144_IN_VBATT, H144_IN_TPS, H144_IN_MAP1, \
    H144_IN_CLT, H144_IN_IAT, H144_IN_O2S, H144_IN_PPS, H144_IN_AUX1_ANALOG, \
    H144_IN_AUX2_ANALOG }

/* STATIC_BOARD_ID_HELLEN_154_HYUNDAI 0xF000 + 19; rusEFI reads the Hellen resistors first */
#define BOARD_STATIC_ID 0xF013u
#define BOARD_HELLEN_ID_PINS HELLEN_ID_PINS_144

#endif

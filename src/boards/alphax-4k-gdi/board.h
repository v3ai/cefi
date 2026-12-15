/* board.h - rusEFI alphaX 4K-GDI (hellen/alphax-4K-GDI: STM32F7 on the mega144 module).
 * Pin map from rusEFI firmware/config/boards/hellen/alphax-4K-GDI/board_configuration.cpp,
 * connectors/gdi-A.yaml and gdi-B.yaml, board.mk and the Hellen mega-module names in
 * hellen/h144.h (hellen_meta.h), at 4185dc5. Not yet run on a board. Included through
 * board_cfg.h.
 *
 * A GDI board: four low-side injector outputs for port injection, four TLE9104 smart
 * low-side chips (SPI2, direct inputs on the OUT_IO pins), an MC33816 for the direct
 * injectors and the high-pressure pump (not in cefi yet), one TLE9201 ETB bridge.
 *
 * Outputs as the tune numbers them (active high; the TLE9104 inputs are active low, which the
 * platform turns round, smart.h CHIP_LOW_ON):
 *    1.. 4  LS 1..4 (rusEFI's default injectors, LS_1..LS_4)
 *    5      LS 6 (rusEFI's hpfpValvePin), 6 LS 5 (free)
 *    7..10  ignition 1..4 (IGN_1..IGN_4)
 *   11..14  TLE9104 #0 OUT_0..3: port injector 1..4   (direct pins OUT_IO1..4)
 *   15..18  TLE9104 #1 OUT_0..3: main relay, fuel pump, fan 1, fan 2 (OUT_IO5..8)
 *   19..22  TLE9104 #2 OUT_0..3: VVT 1..4 (OUT_IO9..12)
 *   23..24  TLE9104 #3 OUT_0..1: wastegate solenoid, A/C (OUT_IO13, GP_IO7) */
#ifndef BOARD_ALPHAX_4KGDI_H
#define BOARD_ALPHAX_4KGDI_H

#include "../shared/smart.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "alphax-4k-gdi"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() in alphax_4kgdi_boardConfigOverrides */
#define BOARD_LUA_SIZE 26000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's alphax-4K-GDI/prepend.txt */

#define BOARD_OUTS { \
    H144_LS_1, H144_LS_2, H144_LS_3, H144_LS_4, H144_LS_6, H144_LS_5, \
    H144_IGN_1, H144_IGN_2, H144_IGN_3, H144_IGN_4, \
    H144_OUT_IO1, H144_OUT_IO2, H144_OUT_IO3, H144_OUT_IO4, \
    H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO7, H144_OUT_IO8, \
    H144_OUT_IO9, H144_OUT_IO10, H144_OUT_IO11, H144_OUT_IO12, \
    H144_OUT_IO13, H144_GP_IO7 }

/* the TLE9104 channels: slot, kind, chip, channel, direct */
#define BOARD_SMART_OUTS { \
    { 11, CHIP_TLE9104, 0, 0, 1 }, { 12, CHIP_TLE9104, 0, 1, 1 }, \
    { 13, CHIP_TLE9104, 0, 2, 1 }, { 14, CHIP_TLE9104, 0, 3, 1 }, \
    { 15, CHIP_TLE9104, 1, 0, 1 }, { 16, CHIP_TLE9104, 1, 1, 1 }, \
    { 17, CHIP_TLE9104, 1, 2, 1 }, { 18, CHIP_TLE9104, 1, 3, 1 }, \
    { 19, CHIP_TLE9104, 2, 0, 1 }, { 20, CHIP_TLE9104, 2, 1, 1 }, \
    { 21, CHIP_TLE9104, 2, 2, 1 }, { 22, CHIP_TLE9104, 2, 3, 1 }, \
    { 23, CHIP_TLE9104, 3, 0, 1 }, { 24, CHIP_TLE9104, 3, 1, 1 } }

/* chips on SPI2 (H_SPI2_* = PB13/14/15), 16-bit frames, rusEFI tle9104_cfg[] / mc33816
   settings. TLE9104 EN (PE0, UART8_RX) and RESN (PE1, UART8_TX) are driven high by the
   rusEFI board code and shared by the four chips (the driver's own en/resn are Unassigned):
   here from reset (BOARD_INIT_HIGH), and by the first TLE9104 driver. Nothing drives the
   MC33816 yet: it is held in reset and deselected (BOARD_SAFE_LOW, BOARD_SAFE_HIGH). */
#define BOARD_CHIPS { \
    { CHIP_TLE9104, 0, 2, H144_GP_IO1, H144_UART8_RX, H144_UART8_TX, PIN_NONE, \
      IO4(H144_OUT_IO1, H144_OUT_IO2, H144_OUT_IO3, H144_OUT_IO4) }, \
    { CHIP_TLE9104, 1, 2, H144_GP_IO2, H144_UART8_RX, H144_UART8_TX, PIN_NONE, \
      IO4(H144_OUT_IO5, H144_OUT_IO6, H144_OUT_IO7, H144_OUT_IO8) }, \
    { CHIP_TLE9104, 2, 2, H144_GP_IO3, H144_UART8_RX, H144_UART8_TX, PIN_NONE, \
      IO4(H144_OUT_IO9, H144_OUT_IO10, H144_OUT_IO11, H144_OUT_IO12) }, \
    { CHIP_TLE9104, 3, 2, H144_GP_IO4, H144_UART8_RX, H144_UART8_TX, PIN_NONE, \
      IO2(H144_OUT_IO13, H144_GP_IO7) }, \
    { CHIP_MC33816, 0, 2, H_SPI2_CS, H144_LS_7, H144_LS_8, H144_IN_RES3, IO0 } }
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

/* TLE9201 ETB: setupTLE9201(PWM H144_OUT_PWM2, dir H144_OUT_PWM3, disable H144_OUT_PWM1);
   its two SPI-mode chip selects GP_IO5 / GP_IO6 are held high by the board */
#define BOARD_ETBS { { H144_OUT_PWM2, H144_OUT_PWM3, H144_OUT_PWM1 } }

/* every other pin the board drives or reads that is not in a list above (pin-conflict
   check): the SPI2 bus, the ETB chip selects, the temperature pull-up switch (USB1ID),
   the accelerometer CS2. The chip and ETB pins are in BOARD_CHIPS / BOARD_ETBS. */
/* ADC_MUX_PIN (hellen-common-mega144/176.mk): driven low from reset = the base ADC channels,
   which are the only ones cefi reads (the +16 pseudo-channels are not) */
#define BOARD_SAFE_LOW { HELLEN_ADC_MUX_PIN, H144_USB1ID, H144_LS_7, H144_LS_8 }
#define BOARD_INIT_HIGH { H144_UART8_RX, H144_UART8_TX }
/* Deviation / rusEFI quirk: rusEFI sets boardUseTempPullUp = true here but never writes the
   "Temp PullUp" pin (tempPullUp.initPin on USB1ID only), so OutputPin leaves it LOW; cefi
   does the same (BOARD_SAFE_LOW) and the CLT/IAT pull-up switch is off, exactly as on a rusEFI
   4K-GDI. HELLEN_TUNE 4700 below is rusEFI's resistor value for when the switch is on. */
#define BOARD_EXTRA_PINS HELLEN_ADC_MUX_PIN, H_SPI2_MOSI, H_SPI2_MISO, H_SPI2_SCK, H144_GP_IO5, H144_GP_IO6, \
    H144_USB1ID, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { H144_GP_IO1, H144_GP_IO2, H144_GP_IO3, H144_GP_IO4, \
    H144_GP_IO5, H144_GP_IO6, H_SPI2_CS, HELLEN_ACCEL_CS }
#define PIN_PWR_EN   HELLEN_PWR_EN

/* Factory tune: port injector 1..4 on LS 1..4, coil n on ignition n; rusEFI sets the TLE9104
   outputs for main relay (#1 OUT_0), fuel pump, fan and VVT 1 (intake, #2 OUT_0) and the
   hpfp valve on LS 6 (spare slot). Deviations: fan 2 (#1 OUT_3) is not carried over (one fan
   output in cefi), and boost (#3 OUT_0) and A/C (#3 OUT_1) are cefi choices: rusEFI sets no
   such pins, they are the next free TLE9104 outputs. Hellen analog divider. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(7 + k_); \
        } \
        (c)->pin_mainrly = 15; (c)->pin_fp = 16; (c)->pin_fan = 17; \
        (c)->pin_vvt = 19; (c)->pin_boost = 23; (c)->pin_ac = 24; (c)->pin_ls7 = 5; \
        (c)->pin_iacv = 0; (c)->pin_alt = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_TUNE(c, 4700); \
        CE_SETB(c, boardUseTempPullUp, 1); /* no BOARD_CONTROLS: see the quirk above */ \
    } while (0)

/* inputs (default config: triggerInputPins[0] = H144_IN_CRANK "max9924 is the safer
   default", camInputs = H144_IN_SENS1 and SENS2; cefi has one cam input) */
#define PIN_CRANK   H144_IN_CRANK       /* PB1, EXTI1 */
#define PIN_CAM     H144_IN_SENS1       /* PF3, EXTI3 (Digital Input 1) */
#define PIN_VSS     H144_IN_VSS         /* PF11, EXTI11 */
#define PIN_FLEX    H144_IN_SENS4       /* PF6, EXTI6 (Digital Input / flex fuel) */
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

/* ADC1 in the core's CE_AN_* order: VBAT = VIGN = H144_IN_VBATT (PA5); TPS PA4; MAP
   H144_IN_MAP1 (PC0); CLT PC2; IAT PC3; AFR O2S (PA0); AUX1 PPS1 (PA3); AUX2 high pressure
   fuel H144_IN_MAP3 (PA2); AUX3 low pressure fuel H144_IN_AUX4_ANALOG (PC5). The second TPS
   and PPS (H144_IN_TPS2, H144_IN_PPS2) are rusEFI's multiplexed channels 19/20 behind
   ADC_MUX_PIN PF2, which cefi does not read. */
#define BOARD_ADC_CH { H144_IN_VBATT, H144_IN_VBATT, H144_IN_TPS, H144_IN_MAP1, \
    H144_IN_CLT, H144_IN_IAT, H144_IN_O2S, H144_IN_PPS, H144_IN_MAP3, H144_IN_AUX4_ANALOG }

/* Hellen board ID: detected from the PF0 / PF1 resistors (this board has no static ID,
   rusEFI's hellen board.mk 4K-GDI: BOARD_ID_GDI4CHAN_A 303 / _B 311 are what it reads) */
#define BOARD_HELLEN_ID_PINS HELLEN_ID_PINS_144

#endif

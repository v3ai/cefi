/* board_cfg.h - what an STM32F7 board header provides, and defaults for the optional
 * parts. Platform code (C99). The board header is src/boards/<name>/board.h, chosen
 * with BOARD=<name> ./build.sh fw.
 *
 * Required in board.h:
 *   BOARD_NAME          "name"
 *   BOARD_HSE_HZ        the crystal, used if measuring it at start-up fails
 *   BOARD_OUTS          { pin, ... }  every switchable output, numbered 1..n in the
 *                       tune (inj_pin, ign_pin, pin_* settings); all active high, except a slot
 *                       BOARD_SMART_OUTS names as a TLE9104 channel (its input is active low)
 *   PIN_CRANK, PIN_CAM  trigger inputs (each on its own EXTI line number)
 *   BOARD_ADC_CH        ADC1 channel for each CE_AN_* input (VBAT, VIGN, TPS, MAP, CLT,
 *                       IAT, AFR, AUX1..3); a channel may appear twice
 *   BOARD_TUNE_DEFAULTS(c)  statements adjusting the factory tune (ce_cfg *c) to the
 *                       board: output numbers, dividers
 * Optional:
 *   BOARD_NTC_PULLUP    the thermistor pull-up in ohm that rusEFI's board forces (see below)
 *   BOARD_TUNE_BOARD(c) the board's part of the tune without a car preset; default
 *                       BOARD_TUNE_DEFAULTS
 *   BOARD_LUA_SIZE      the bytes of the Lua script page, plain digits, a multiple of 4: rusEFI's
 *                       LUA_SCRIPT_SIZE of the board (default 8192; build.sh: CE_PAGE3_SIZE of every unit
 *                       of the firmware, its own .ini and the heap the linker asks for)
 *   BOARD_SAFE_LOW      { pin, ... }  more pins to drive low from reset (LEDs, enables)
 *   BOARD_SAFE_HIGH     { pin, ... }  pins to drive high from reset: chip selects of SPI
 *                       devices that must stay deselected (Hellen: TLE9104 CS, accelerometer CS2)
 *   BOARD_INIT_HIGH     { pin, ... }  control pins rusEFI drives high from its defaults (board-switched
 *                       pull-ups): high from reset, like BOARD_SAFE_HIGH but not chip selects
 *   BOARD_CONTROLS(c, W)  W(port, bit, level) for each board switch the tune sets (pull-ups and
 *                       pull-downs): written when a checked tune is taken over
 *   BOARD_CHIPS, BOARD_SMART_OUTS, BOARD_CHIPS_SPI, PIN_CHIPS_SCK/MISO/MOSI, CE_CHIPS_*
 *                       the smart driver chips (src/boards/shared/smart.h, chips.c); BOARD_CHIPS_BR and
 *                       BOARD_CHIPS_CPHA: the bus divider and phase when not /16 and 1. Without
 *                       BOARD_CHIPS_SPI the chips are data only (nothing starts them)
 *   PIN_PWR_EN          Hellen "megaEn" peripheral power enable: low from reset and in a
 *                       fault, driven high by hw_init
 *   BOARD_LEDS_INVERTED 1  the LEDs light when the pin is low (Hellen: rusEFI LED_PIN_MODE=OM_INVERTED)
 *   PIN_DRV_EN          open-drain driver enable, low = drivers on
 *   PIN_LED_RUN/COMM/WARN/ERR
 *   PIN_CAM2, PIN_CAM3, PIN_CAM4   cam inputs 2-4 (bank 1 exhaust, bank 2 intake, bank 2
 *                       exhaust; EXTI, both edges, each on its own line number)
 *   PIN_VSS, PIN_FLEX   frequency inputs (EXTI, rising edges)
 *   PIN_SW_AC, PIN_SW_CLU, PIN_N2O  switch inputs
 *   PIN_KNOCK, BOARD_KNOCK_CH        knock input on ADC3
 *   BOARD_CAN 1 or 2, PIN_CAN_RX, PIN_CAN_TX
 *   BOARD_SD_SPI 1, 2 or 3, PIN_SD_SCK/MISO/MOSI/CS
 *   BOARD_HAS_WBO 1, PIN_WBO_TX/RX/BOOT0/NRST   on-board wideband on USART3
 *   BOARD_TS_CAN 1      TunerStudio over CAN too (needs BOARD_CAN), ids 0x710 / 0x720
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "stm32f7.h"

typedef struct pin { uint32_t port; uint8_t bit; } pin;
#define PIN_NONE { 0u, 0u }

#include "board.h"

/* BOARD_TUNE_BOARD(c): the board's part of BOARD_TUNE_DEFAULTS alone, without a car (rusEFI's
   setBoardDefaultConfiguration; ce_etype_apply runs it before an engine type's preset) */
#ifndef BOARD_TUNE_BOARD
#define BOARD_TUNE_BOARD(c) BOARD_TUNE_DEFAULTS(c)
#endif
#ifndef BOARD_SAFE_LOW
#define BOARD_SAFE_LOW { PIN_NONE }
#endif
#ifndef BOARD_SAFE_HIGH
#define BOARD_SAFE_HIGH { PIN_NONE }
#endif
#if defined(BOARD_CHIPS) && defined(BOARD_CHIPS_SPI)
#define HW_HAVE_CHIPS 1          /* chips.c runs them */
#endif
#ifndef BOARD_INIT_HIGH
#define BOARD_INIT_HIGH { PIN_NONE }
#endif
#ifndef PIN_PWR_EN
#define PIN_PWR_EN PIN_NONE
#endif
/* BOARD_NTC_PULLUP: the CLT/IAT pull-up (ohm) rusEFI's board forces after every configuration
   load (Hellen and uaEFI 4700, microRusEFI 2700, Proteus 2700); 0 = the board forces none
   (ce_etype_apply then takes the preset's own pull-up) */
#ifndef BOARD_NTC_PULLUP
#define BOARD_NTC_PULLUP 0
#endif
/* BOARD_NTC_VSUP_MV: the open-circuit voltage (mV) that pull-up is fed from (default 5000):
   with BOARD_NTC_PULLUP the Thevenin source of a loaded front end (see ce_etype.h) */
#ifndef BOARD_NTC_VSUP_MV
#define BOARD_NTC_VSUP_MV 5000
#endif
#if BOARD_NTC_VSUP_MV > 5000 || BOARD_NTC_PULLUP > 80000
#error "BOARD_NTC_VSUP_MV must be <= 5000 and BOARD_NTC_PULLUP <= 80000"
#endif
#ifndef BOARD_LEDS_INVERTED
#define BOARD_LEDS_INVERTED 0
#endif
#ifndef PIN_DRV_EN
#define PIN_DRV_EN PIN_NONE
#endif
#ifndef PIN_LED_RUN
#define PIN_LED_RUN PIN_NONE
#endif
#ifndef PIN_LED_COMM
#define PIN_LED_COMM PIN_NONE
#endif
#ifndef PIN_LED_WARN
#define PIN_LED_WARN PIN_NONE
#endif
#ifndef PIN_LED_ERR
#define PIN_LED_ERR PIN_NONE
#endif
#ifndef PIN_CAM2
#define PIN_CAM2 PIN_NONE
#endif
#ifndef PIN_CAM3
#define PIN_CAM3 PIN_NONE
#endif
#ifndef PIN_CAM4
#define PIN_CAM4 PIN_NONE
#endif
#ifndef PIN_VSS
#define PIN_VSS PIN_NONE
#endif
#ifndef PIN_FLEX
#define PIN_FLEX PIN_NONE
#endif
#ifndef PIN_SW_AC
#define PIN_SW_AC PIN_NONE
#endif
#ifndef PIN_SW_CLU
#define PIN_SW_CLU PIN_NONE
#endif
#ifndef PIN_N2O
#define PIN_N2O PIN_NONE
#endif
#ifndef PIN_KNOCK
#define PIN_KNOCK PIN_NONE
#define BOARD_KNOCK_CH 0u
#endif
#ifndef BOARD_CAN
#define BOARD_CAN 0
#endif
#ifndef BOARD_SD_SPI
#define BOARD_SD_SPI 0
#endif
#ifndef BOARD_HAS_WBO
#define BOARD_HAS_WBO 0
#endif
#ifndef BOARD_TS_CAN
#define BOARD_TS_CAN 0          /* TunerStudio over CAN (rusEFI EFI_CAN_SERIAL, ISO-TP) */
#endif

/* the tune lives in the last two flash sectors of the part, found at run time (flash_geom.h); the
   code stays below them (stm32f767.ld: FLASH is 768K, stm32f746.ld 512K) */

#endif

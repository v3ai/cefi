/* board_cfg.h - what an STM32F4 board header provides, and defaults for the optional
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
 *   BOARD_TUNE_BOARD(c) the board's part of the tune without a car preset (a board whose
 *                       BOARD_TUNE_DEFAULTS applies a car: the Hellen Miata boards); default
 *                       BOARD_TUNE_DEFAULTS
 *   BOARD_SAFE_LOW      { pin, ... }  more pins to drive low from reset (LEDs, enables)
 *   BOARD_SAFE_HIGH     { pin, ... }  pins to drive high from reset: chip selects of SPI
 *                       devices that must stay deselected (TLE9104/TLE8888 CS, accelerometer CS2)
 *   BOARD_INIT_HIGH     { pin, ... }  control pins rusEFI drives high from its defaults (board-switched
 *                       pull-ups, chip enables): high from reset, like BOARD_SAFE_HIGH but not chip selects
 *   BOARD_CONTROLS(c, W)  W(port, bit, level) for each board switch the tune sets (pull-up and
 *                       supply selects): written when a checked tune is taken over
 *   BOARD_CHIPS, BOARD_SMART_OUTS, BOARD_CHIPS_SPI, PIN_CHIPS_SCK/MISO/MOSI, CE_CHIPS_*
 *                       the smart driver chips (src/boards/shared/smart.h, chips.c)
 *   PIN_DRV_EN          open-drain driver enable, low = drivers on
 *   PIN_PWR_EN          board power-management enable (rusEFI setHellenEnPin/MegaEnPin:
 *                       PWR_EN, E10 on the Hellen mega modules): driven high in hw_init
 *   PIN_LED_RUN/COMM/WARN/ERR
 *   PIN_CAM2, PIN_CAM3, PIN_CAM4   cam inputs 2-4 (bank 1 exhaust, bank 2 intake, bank 2
 *                       exhaust; EXTI, both edges, each on its own line number)
 *   BOARD_LEDS_INVERTED 1   the LEDs light when the pin is low (rusEFI's Hellen boards)
 *   PIN_VSS, PIN_FLEX   frequency inputs (EXTI, rising edges)
 *   PIN_SW_AC, PIN_SW_CLU, PIN_N2O  switch inputs
 *   PIN_KNOCK, BOARD_KNOCK_CH        knock input on ADC3
 *   BOARD_CAN 1 or 2, PIN_CAN_RX, PIN_CAN_TX
 *   BOARD_SD_SPI 1, 2 or 3, PIN_SD_SCK/MISO/MOSI/CS
 *   BOARD_HAS_WBO 1, PIN_WBO_TX/RX/BOOT0/NRST   on-board wideband on USART3
 *   BOARD_TS_CAN 1      TunerStudio over CAN too (needs BOARD_CAN), ids 0x710 / 0x720
 *   BOARD_HSE_BYPASS    the oscillator pin carries a clock, not a crystal (Nucleo boards)
 *   BOARD_USB_HS 1      USB on the OTG_HS core in full speed mode, PB14/PB15 (F429 Discovery)
 *   BOARD_TRIG_ICU 1    crank and cam edges timestamped by a timer's input capture instead
 *                       of EXTI (icu.c): needs the pins on a timer channel (ce_icu.c has the
 *                       table); a pin that has none stays on EXTI. BOARD_TRIG_ICU_FILTER
 *                       0..15 is the capture input filter (ICxF), default 0
 *   BOARD_ADC_MCU 1     add the MCU temperature and Vref to the ADC scan for rusEFI's internalMcuTemperature and
 *                       internalVref channels (default 0, they read 0:
 *                       it lengthens the scan from about 74 us to about 121 us at 21 MHz)
 *   BOARD_RTC_HZ        the RTC's clock if not the 32 kHz LSI
 *   BOARD_BOR_LEVEL     0..3 (CE_BOR_*): program the brown-out reset level into the option
 *                       bytes at start-up (rusEFI does level 1); default: leave it alone
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "stm32f4.h"

typedef struct pin { uint32_t port; uint8_t bit; } pin;
#define PIN_NONE { 0u, 0u }

#include "board.h"

/* BOARD_TUNE_BOARD(c): the board's part of BOARD_TUNE_DEFAULTS alone, without a car (rusEFI's
   setBoardDefaultConfiguration; ce_etype_apply runs it before an engine type's preset) */
#ifndef BOARD_TUNE_BOARD
#define BOARD_TUNE_BOARD(c) BOARD_TUNE_DEFAULTS(c)
#endif
/* BOARD_NTC_PULLUP: the CLT/IAT pull-up (ohm) rusEFI's board forces after every configuration
   load (Hellen and uaEFI 4700, hellen88bmw/hellen128 and Proteus 2700); 0 = the board forces
   none (ce_etype_apply then takes the preset's own pull-up) */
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
#ifndef BOARD_SAFE_LOW
#define BOARD_SAFE_LOW { PIN_NONE }
#endif
#ifndef BOARD_SAFE_HIGH
#define BOARD_SAFE_HIGH { PIN_NONE }
#endif
#ifdef BOARD_CHIPS
#define HW_HAVE_CHIPS 1          /* chips.c runs them */
#endif
#ifndef BOARD_INIT_HIGH
#define BOARD_INIT_HIGH { PIN_NONE }
#endif
#ifndef PIN_DRV_EN
#define PIN_DRV_EN PIN_NONE
#endif
#ifndef PIN_PWR_EN
#define PIN_PWR_EN PIN_NONE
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

/* the tune lives in flash sectors 10 and 11 (128 KB each at 0x080C0000 and 0x080E0000, in bank 1 on
   2 MB parts), two copies as in rusEFI (ce_store.h, "two sectors"); the code stays below them
   (stm32f405vg.ld: FLASH is 768K). Sector 11 alone was the tune of the first firmware. */
#ifndef TUNE_SECTOR_A
#define TUNE_SECTOR_A   10u
#define TUNE_ADDR_A     0x080C0000u
#define TUNE_SECTOR_B   11u
#define TUNE_ADDR_B     0x080E0000u
#define TUNE_SIZE       0x20000u
#endif

/* the MCU's temperature sensor and reference in the ADC scan (rusEFI's "aux" ADC groups, stm32_adc_v2.cpp): off unless the
   board asks, since the longer scan also slows the MAP averaging's samples */
#ifndef BOARD_ADC_MCU
#define BOARD_ADC_MCU 0
#endif

#endif

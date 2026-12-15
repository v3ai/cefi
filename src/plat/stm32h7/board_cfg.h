/* board_cfg.h - what an STM32H7 board header provides, and defaults for the optional
 * parts. Platform code (C99). The board header is src/boards/<name>/board.h, chosen
 * with BOARD=<name> ./build.sh fw. Same contract as ../stm32f4/board_cfg.h; the
 * differences are listed here.
 *
 * Required in board.h:
 *   BOARD_NAME          "name"
 *   BOARD_HSE_HZ        the crystal, used if measuring it at start-up fails
 *   BOARD_OUTS          { pin, ... }  every switchable output, numbered 1..n in the
 *                       tune (inj_pin, ign_pin, pin_* settings); all active high
 *   PIN_CRANK, PIN_CAM  trigger inputs (each on its own EXTI line number)
 *   BOARD_ADC_CH        ADC1 channel (the H7's ADCx_INPn number, NOT the F4's) for each
 *                       CE_AN_* input (VBAT, VIGN, TPS, MAP, CLT, IAT, AFR, AUX1..3); a
 *                       channel may appear twice. Channels 0 and 1 are the analog-only
 *                       pads PA0_C / PA1_C; the pin of each channel is in adc1_pin[] in hw.c.
 *   BOARD_TUNE_DEFAULTS(c)  statements adjusting the factory tune (ce_cfg *c) to the
 *                       board: output numbers, dividers
 * Optional, all as on the F4:
 *   BOARD_SAFE_LOW, PIN_DRV_EN, PIN_LED_RUN/COMM/WARN/ERR, PIN_CAM2..4, PIN_VSS, PIN_FLEX,
 *   PIN_SW_AC, PIN_SW_CLU, PIN_N2O
 *   PIN_KNOCK, BOARD_KNOCK_CH   knock input on ADC3 (the pin, and its ADC3_INPn number)
 *   BOARD_CAN 1 or 2 (FDCAN1/2), PIN_CAN_RX, PIN_CAN_TX
 *   BOARD_SD_SPI 1, 2 or 3, PIN_SD_SCK/MISO/MOSI/CS
 *   BOARD_HAS_WBO 1, PIN_WBO_TX/RX/BOOT0/NRST   on-board wideband on USART3
 *   BOARD_SAFE_HIGH     { pin, ... }  pins to drive high from reset (chip selects of devices that
 *                       share a bus with the SD card, as rusEFI's hellenMegaAccelerometerPreInitCS2Pin)
 *   PIN_PWR_EN          the board's peripheral power enable: low from reset (and in a fault),
 *                       high once the hardware is set up (the Hellen MM100's PWR_EN pin)
 *   BOARD_LEDS_INVERTED 1   the LEDs light when their pin is low (rusEFI OM_INVERTED; the F4 and F7 name)
 *   BOARD_NTC_PULLUP    the thermistor pull-up in ohm that rusEFI's board forces, BOARD_NTC_VSUP_MV its supply
 *                       (as ../stm32f4/board_cfg.h)
 *   BOARD_TUNE_BOARD(c) the board's part of the tune without a car preset; default BOARD_TUNE_DEFAULTS
 *   BOARD_INIT_HIGH     { pin, ... }  control pins rusEFI drives high from its defaults: high from reset
 *   BOARD_CONTROLS(c, W)  W(port, bit, level) for each board switch the tune sets: written when a checked
 *                       tune is taken over (as ../stm32f4/board_cfg.h)
 *   BOARD_TS_CAN 1      TunerStudio over CAN too (needs BOARD_CAN), ids 0x710 / 0x720
 * Not on this platform yet: BOARD_CHIPS (the smart driver chips' SPI is the F4's and F7's), BOARD_ETH,
 * BOARD_WIFI_SPI, BOARD_TS_UART1/2 (tsuart.h).
 *   BOARD_HSE_FIXED     (defined, any value) the crystal is BOARD_HSE_HZ: it is not measured against the HSI (rusEFI's
 *                       ENABLE_AUTO_DETECT_HSE=FALSE with STM32_HSECLK, uaEFI H7)
 *   BOARD_LUA_SIZE      the Lua script page's size, rusEFI's LUA_SCRIPT_SIZE for the board (default 8192)
 * Optional wiring data, not used by the platform yet (what a smart chip or peripheral
 * driver needs, see docs/BOARDS.md): PIN_ETBn_PWM/DIR/DIS (TLE9201 bridges),
 * PIN_CANn_RX/TX, PIN_SPIn_SCK/MISO/MOSI, PIN_I2C_SCL/SDA with BOARD_I2C n (the I2C
 * instance of those two pins), PIN_KNOCK2, BOARD_WIRING_PINS
 * (every such pin as a list, for the host pin-conflict test).
 * The STM32H743 (2 MB flash in two banks, LDO supply) and, with -DSTM32H723xx (the `plat`
 * file of the board names h723, build.sh), the STM32H723 (1 MB flash in one bank, one USB
 * OTG, no SRAM3, its ADC3 is another peripheral: no knock input, a board that names
 * PIN_KNOCK is refused below) are supported.
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "stm32h7.h"

typedef struct pin { uint32_t port; uint8_t bit; } pin;
#define PIN_NONE { 0u, 0u }

#include "board.h"

#ifdef BOARD_CHIPS
#error "the STM32H7 platform has no smart driver chip SPI yet (chips.c is the F4's and the F7's): remove BOARD_CHIPS"
#endif
/* BOARD_TUNE_BOARD(c): the board's part of BOARD_TUNE_DEFAULTS alone, without a car (rusEFI's
   setBoardDefaultConfiguration; ce_etype_apply runs it before an engine type's preset) */
#ifndef BOARD_TUNE_BOARD
#define BOARD_TUNE_BOARD(c) BOARD_TUNE_DEFAULTS(c)
#endif
/* BOARD_NTC_PULLUP: the CLT/IAT pull-up (ohm) rusEFI's board forces after every configuration load;
   0 = none (ce_etype_apply then takes the preset's own); BOARD_NTC_VSUP_MV: the voltage it is fed from */
#ifndef BOARD_NTC_PULLUP
#define BOARD_NTC_PULLUP 0
#endif
#ifndef BOARD_NTC_VSUP_MV
#define BOARD_NTC_VSUP_MV 5000
#endif
#if BOARD_NTC_VSUP_MV > 5000 || BOARD_NTC_PULLUP > 80000
#error "BOARD_NTC_VSUP_MV must be <= 5000 and BOARD_NTC_PULLUP <= 80000"
#endif
#ifndef BOARD_LEDS_INVERTED
#define BOARD_LEDS_INVERTED 0
#endif
#ifndef BOARD_INIT_HIGH
#define BOARD_INIT_HIGH { PIN_NONE }
#endif
#ifndef BOARD_TS_CAN
#define BOARD_TS_CAN 0          /* TunerStudio over CAN (rusEFI EFI_CAN_SERIAL, ISO-TP) */
#endif

#if defined(STM32H723xx) && defined(PIN_KNOCK)
#error "the H723's ADC3 is not the H743's (RM0468): the knock input is not supported there"
#endif

#ifndef BOARD_SAFE_LOW
#define BOARD_SAFE_LOW { PIN_NONE }
#endif
#ifndef BOARD_SAFE_HIGH
#define BOARD_SAFE_HIGH { PIN_NONE }
#endif
#ifndef PIN_PWR_EN
#define PIN_PWR_EN PIN_NONE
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


/* The tune lives in the last two flash sectors, 128 KB each, two copies as in rusEFI (ce_store.h,
   "two sectors"). A 256-bit flash word can be programmed once only, so a record is padded to whole
   32-byte words and every word is written exactly once (ce_store2_map.fw). */
#ifndef TUNE_SECTOR_A
#ifdef STM32H723xx
/* The H723's 1 MB flash is one bank of eight 128 KB sectors: the tune is in sectors 6 and 7 and the
   code gets the 768 KB below them (stm32h723.ld). There is no second bank to read from while one is
   erased, so an erase stalls the CPU (and with it the engine interrupts), as on the F4; a burn waits
   for the engine to stop (main.c). */
#define TUNE_BANK       1u
#define TUNE_ADDR_A     0x080C0000u
#define TUNE_ADDR_B     0x080E0000u
#else
/* The H743: sectors 6 and 7 of bank 2. The code is linked into bank 1 (the first 1 MB), so erasing and
   programming bank 2 never stalls the CPU (read-while-write between banks). */
#define TUNE_BANK       2u
#define TUNE_ADDR_A     0x081C0000u
#define TUNE_ADDR_B     0x081E0000u
#endif
#define TUNE_SECTOR_A   6u
#define TUNE_SECTOR_B   7u
#define TUNE_SIZE       0x20000u
#endif

#endif

/* board_cfg.h - what an STM32F4 board header provides, and defaults for the optional
 * parts. Platform code (C99). The board header is src/boards/<name>/board.h, chosen
 * with BOARD=<name> ./build.sh fw.
 *
 * Required in board.h:
 *   BOARD_NAME          "name"
 *   BOARD_HSE_HZ        the crystal, used if measuring it at start-up fails
 *   BOARD_OUTS          { pin, ... }  every switchable output, numbered 1..n in the
 *                       tune (inj_pin, ign_pin, pin_* settings); all active high
 *   PIN_CRANK, PIN_CAM  trigger inputs (each on its own EXTI line number)
 *   BOARD_ADC_CH        ADC1 channel for each CE_AN_* input (VBAT, VIGN, TPS, MAP, CLT,
 *                       IAT, AFR, AUX1..3); a channel may appear twice
 *   BOARD_TUNE_DEFAULTS(c)  statements adjusting the factory tune (ce_cfg *c) to the
 *                       board: output numbers, dividers
 * Optional:
 *   BOARD_SAFE_LOW      { pin, ... }  more pins to drive low from reset (LEDs, enables)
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

#include "stm32f4.h"

typedef struct pin { uint32_t port; uint8_t bit; } pin;
#define PIN_NONE { 0u, 0u }

#include "board.h"

#ifndef BOARD_SAFE_LOW
#define BOARD_SAFE_LOW { PIN_NONE }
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

#endif

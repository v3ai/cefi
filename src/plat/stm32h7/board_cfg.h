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
 *   BOARD_SAFE_LOW, PIN_DRV_EN, PIN_LED_RUN/COMM/WARN/ERR, PIN_VSS, PIN_FLEX,
 *   PIN_SW_AC, PIN_SW_CLU, PIN_N2O
 *   PIN_KNOCK, BOARD_KNOCK_CH   knock input on ADC3 (the pin, and its ADC3_INPn number)
 *   BOARD_CAN 1 or 2 (FDCAN1/2), PIN_CAN_RX, PIN_CAN_TX
 *   BOARD_SD_SPI 1, 2 or 3, PIN_SD_SCK/MISO/MOSI/CS
 *   BOARD_HAS_WBO 1, PIN_WBO_TX/RX/BOOT0/NRST   on-board wideband on USART3
 * Only the STM32H743 (2 MB flash, LDO supply) is supported: the H723's flash is one
 * 1 MB bank, its ADC3 differs and it has other RAM maps (docs/PARITY.md).
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "stm32h7.h"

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

/* The tune lives in the last flash sector, 128 KB at 0x081E0000: sector 7 of bank 2.
   The code is linked into bank 1 (the first 1 MB), so erasing and programming bank 2
   never stalls the CPU (read-while-write between banks) and the engine interrupts
   keep running during a burn. A 256-bit flash word can be programmed once only, so a
   record is padded to whole 32-byte words and every word is written exactly once. */
#ifndef TUNE_SECTOR
#define TUNE_BANK       2u
#define TUNE_SECTOR     7u
#define TUNE_ADDR       0x081E0000u
#define TUNE_SIZE       0x20000u
#endif

#endif

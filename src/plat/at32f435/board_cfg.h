/* board_cfg.h - what an AT32F435 board header provides, and defaults for the optional
 * parts. A copy of src/plat/stm32f4/board_cfg.h with BOARD_FLASH_KB (required), BOARD_NO_USB
 * and BOARD_LEDS_INVERTED added, and without BOARD_SD_SPI (not ported), BOARD_HSE_BYPASS
 * and BOARD_USB_HS. Platform code (C99). The board header is src/boards/<name>/board.h, chosen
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
 *   BOARD_FLASH_KB      the part's flash size in KB (4032, 1024, 448, 256): the tune is stored
 *                       in the last 128 KB, the code must end below it (build.sh checks)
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
 *   BOARD_HAS_WBO 1, PIN_WBO_TX/RX/BOOT0/NRST   on-board wideband on USART3
 *   BOARD_NO_USB 1      no USB wired out: the tuner link is not started
 *   BOARD_LEDS_INVERTED 1   the LEDs light when the pin is low
 *   BOARD_TRIG_ICU 1    crank and cam edges timestamped by a timer's input capture instead of EXTI
 *                       (icu.c; same pin table as the STM32F4: unverified on hardware);
 *                       BOARD_TRIG_ICU_FILTER 0..15 is the capture input filter, default 0
 *   BOARD_RTC_HZ        the ERTC's clock if not the 40 kHz LICK
 */
#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "at32f435.h"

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
#ifndef BOARD_LEDS_INVERTED
#define BOARD_LEDS_INVERTED 0
#endif
#ifndef BOARD_NO_USB
#define BOARD_NO_USB 0
#endif

/* the tune lives in the last 2 x 128 KB of the flash, two copies as in rusEFI (ce_store.h, "two
   sectors"), whatever the part's flash size (hw.c: ce_at32_tune_region); the code stays below it
   (build.sh checks the image) */
#ifndef TUNE_SIZE
#define TUNE_SIZE       0x20000u
#endif

#endif

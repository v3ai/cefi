/* board.h - miata-ecus daughterboard (STM32F405VGT6; STM32F407VGT6 up to rev 0.11).
 * Pin map from the miata-ecus repository, firmware/board/miata_pins.h and its README
 * (rev 0.8+ LED and driver layout). Every low-side driver input goes through a 5 V
 * level shifter whose shared output enable (PA8, open drain, active low) is pulled up
 * on the board: the drivers are off through reset and boot until the firmware pulls
 * PA8 low. */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f4.h"

typedef struct pin { uint32_t port; uint8_t bit; } pin;

#define HSE_HZ 8000000u

/* engine outputs 1..8 as the tune's inj_pin / ign_pin number them: INJ1..4, IGN1..4
   (all active high) */
#define BOARD_ENGINE_OUTS { \
    { GPIOB, 7 }, { GPIOB, 6 }, { GPIOB, 5 }, { GPIOB, 4 }, \
    { GPIOE, 1 }, { GPIOE, 0 }, { GPIOB, 9 }, { GPIOB, 8 } }

/* other low-side outputs (active high), all driven low unless used */
#define PIN_IACV    { GPIOB, 3 }
#define PIN_VVT     { GPIOD, 7 }
#define PIN_BOOST   { GPIOD, 6 }
#define PIN_ALT     { GPIOD, 5 }
#define PIN_FP      { GPIOC, 14 }   /* backup-domain pin; LSE must stay off */
#define PIN_MAINRLY { GPIOC, 13 }   /* backup-domain pin */
#define PIN_AC      { GPIOE, 6 }
#define PIN_FAN     { GPIOE, 5 }
#define PIN_CEL     { GPIOE, 4 }    /* rev 0.10+: not behind the driver enable */
#define PIN_TACH    { GPIOE, 3 }
#define PIN_LS7     { GPIOE, 2 }
#define PIN_DRV_EN  { GPIOA, 8 }    /* open drain, low = drivers enabled */

/* the auxiliary pins in the core's CE_AUX_* order */
#define BOARD_AUX_OUTS { PIN_IACV, PIN_VVT, PIN_BOOST, PIN_ALT, PIN_FP, PIN_MAINRLY, \
                         PIN_AC, PIN_FAN, PIN_CEL, PIN_LS7 }

/* inputs */
#define PIN_CRANK   { GPIOE, 7 }    /* HALL1: NA CAS SGT / NB CKP, EXTI7 */
#define PIN_CAM     { GPIOE, 8 }    /* HALL2: NA CAS SGC / NB CMP, EXTI8 */
#define PIN_VSS     { GPIOE, 9 }    /* SW1: vehicle speed, EXTI9 */
#define PIN_SW_AC   { GPIOE, 10 }   /* SW2: A/C request, low = on (pull-up R21, rev 0.12+) */
#define PIN_SW_CLU  { GPIOE, 11 }   /* SW3: clutch switch, low = pressed (R22) */
#define PIN_FLEX    { GPIOC, 6 }    /* flex fuel sensor, EXTI6 */
#define PIN_N2O     { GPIOC, 7 }    /* nitrous arming switch, high = armed */
#define PIN_KNOCK_ADC 3u            /* PA3, ADC123_IN3, after the board's knock amplifier */

/* SD card on SPI2 (AF5); CAN2 (AF9) 500 kbit/s; wideband F103 on USART3 (AF7) */
#define PIN_SD_SCK  { GPIOB, 10 }
#define PIN_SD_MISO { GPIOB, 14 }
#define PIN_SD_MOSI { GPIOB, 15 }
#define PIN_SD_CS   { GPIOD, 13 }
#define PIN_CAN_RX  { GPIOB, 12 }
#define PIN_CAN_TX  { GPIOB, 13 }
#define PIN_WBO_TX  { GPIOD, 8 }
#define PIN_WBO_RX  { GPIOD, 9 }
#define PIN_WBO_BOOT0 { GPIOD, 10 }
#define PIN_WBO_NRST  { GPIOD, 11 }

/* LEDs, active high */
#define PIN_LED_RUN  { GPIOD, 12 }
#define PIN_LED_COMM { GPIOC, 8 }
#define PIN_LED_WARN { GPIOC, 9 }
#define PIN_LED_ERR  { GPIOD, 15 }

/* ADC1 channels in the core's CE_AN_* order:
   VBAT PA1, VIGN PA2, TPS PA4, MAP PA5, CLT PA6, IAT PA7, AFR PC4, AUX1 PC5, AUX2 PB0, AUX3 PB1 */
#define BOARD_ADC_CH { 1, 2, 4, 5, 6, 7, 14, 15, 8, 9 }

/* the tune lives in flash sector 11 (128 KB at 0x080E0000); the code stays below it */
#define TUNE_SECTOR     11u
#define TUNE_ADDR       0x080E0000u
#define TUNE_SIZE       0x20000u

#endif
